/*
 * SM8850 AudioReach SPF / GPR playback driver for Xiaomi 17 (pudding).
 *
 * Replaces legacy APR (AFE/ADM/ASM in drivers/board/sound.c) with AudioReach SPF
 * GPR messaging (include/board/spf_gpr.h) over GLINK channel "adsp_apps", driving
 * Primary TDM (TLMM GPIO 122 BCLK, 125 WS, 123 SD0, 124 SD1) into the dual Cirrus
 * Logic CS35L43 amplifiers (drivers/board/speaker_cs35l43.c).
 *
 * Audio path:
 *   Darwin CoreAudio (/dev/hakios-audio, board/audio.c)
 *     -> lockless ring buffer -> feeder thread
 *     -> speaker protection guard (board/guard.c: 200 Hz HPF, 3-timescale power guard, peak limiter)
 *     -> SMMU audio-stream <0x1001 0x80> mapped at IOVA 0x20000000 (above SM8850 CNSS
 *        reserved range [0x0, 0x18000000); DSP address 0x00000001_20000000)
 *     -> GPR DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2
 *     -> SPF Graph: WR_SHARED_MEM_EP (0x4001) -> MFC (0x4002) -> PRI_TDM_RX_0 (0x4003)
 *     -> Dual CS35L43 amplifiers (0x40 Bottom, 0x42 Top) with hardware VPBR + -30 dB ceiling.
 *
 * Boot-args:
 *   sound=1         configure Primary TDM pins (GPIO 122..125) + request 3.072 MHz BCLK
 *                   via PRM; verify BCLK/WS toggle on pins; hold sound_secs then restore
 *   sound=2         + map SMMU shared ring + open/prepare/start SPF playback graph + stream
 *                   1 kHz -20 dBFS test tone while CS35L43 amplifiers stay muted/off
 *   sound=3         + prepare/start dual CS35L43 amps + fade smoothly to sound_below (default
 *                   240 = -30 dB) while polling amp health; fade out & stop cleanly
 *   sound=4         full Darwin /dev/hakios-audio sink through guard.c + auto start/stop amps
 *   sound_below=N   hardware ceiling in eighths of a dB below 0 dBFS (default 240 = -30 dB)
 *   sound_secs=N    duration for sound=1..3 (default 3, capped at 3 for tones)
 *   sound_gain=N    pre-guard gain in eighths of a dB (default & max 96 = 12 dB)
 *   sound_ep_mod=X  optional override for TDM sink module ID (default MODULE_ID_TDM_SINK)
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/OSAtomic.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/board/audio.h>
#include <sys/board/spf_gpr.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "kernel.h"
#include "smmu.h"
#include "cache.h"
#include "board.h"
#include "log.h"
#include "time.h"

extern lck_mtx_t hakios_smmu_lock;
extern kern_return_t kernel_thread_start_priority(thread_continue_t, void *, integer_t, thread_t *);

static LCK_GRP_DECLARE(spf_sound_lck_grp, "hakios-sound-spf");
static LCK_MTX_DECLARE(spf_sound_lock, &spf_sound_lck_grp);

static uint32_t sound_level;
static uint32_t sound_secs = 3;
static uint32_t sound_below = 64;       /* default -8.0 dB ceiling (HaloDSP protects speakers) */
static uint32_t sound_pause_ms = 500;
static uint32_t sound_gain = 0;         /* 0 dB software gain: CS35L43 HaloDSP runs stock protection/EQ */
static uint32_t sound_guard_as = UINT32_MAX;
static uint32_t sound_ep_mod = MODULE_ID_TDM_SINK;
static uint32_t sound_use_pcm_cnv = 1;  /* PCM_CNV required on SM8850 (MFC leaves SD0 flat) */
static uint32_t sound_clk_active_id;
static char last_op[96] = "idle";

HAKIOS_DEFINE_SAY(true)

#define HAKIOS_MMIO_EXACT
#include "mmio.h"

/* ---- SPF Playback Graph IDs & Audio Format Constants --------------------------------------- */

#define SPF_SG_PB_STREAM                0x4001u
#define SPF_SG_PB_DEV                   0x4002u
#define SPF_CONT_PB_STREAM              0x5001u
#define SPF_CONT_PB_DEV                 0x5002u
#define SPF_IID_WR_SHMEM_EP             0x6001u
#define SPF_IID_MFC                     0x6002u
#define SPF_IID_TDM_SINK                0x6003u

#define SPF_RATE                        48000u
#define SPF_CHANNELS                    2u
#define SPF_SLOTS                       2u
#define SPF_SLOT_BITS                   32u
#define SPF_BCLK_HZ                     (SPF_RATE * SPF_SLOTS * SPF_SLOT_BITS)  /* 3,072,000 Hz */
#define SPF_GPR_TIMEOUT_MS              1000u
#define SPF_WRITE_TOKEN_BASE            0x80000000u

/* SMMU audio shared memory layout: IOVA 0x20000000 avoids SM8850 audio_cnss_resv_region [0, 0x18000000) */
#define SPF_AUDIO_IOVA_BASE             0x20000000ull
#define SPF_PERIODS                     8u
#define SPF_PERIOD_FRAMES               960u    /* 20 ms at 48 kHz */
#define SPF_PERIOD_BYTES                (SPF_PERIOD_FRAMES * HAKIOS_AUDIO_FRAME)
#define SPF_PB_BYTES                    (SPF_PERIODS * 4096u)
#define SPF_MIC_BYTES                   (16u * 4096u)
#define SPF_OOB_OFFSET                  (SPF_PB_BYTES + SPF_MIC_BYTES)
#define SPF_OOB_BYTES                   4096u
#define SPF_SHARED_BYTES                (SPF_PB_BYTES + SPF_MIC_BYTES + SPF_OOB_BYTES)

/* ---- Pure TLV / GPR Packet Builders (also host-tested in workbench/cs35l43_spf_test.c) ----- */

struct spf_buf {
	uint8_t *data;
	uint32_t cap;
	uint32_t len;
	bool overflow;
};

static inline uint32_t
spf_align8(uint32_t n)
{
	return (n + 7u) & ~7u;
}

static void
spf_buf_init(struct spf_buf *b, void *mem, uint32_t cap)
{
	b->data = (uint8_t *)mem;
	b->cap = cap;
	b->len = 0;
	b->overflow = false;
	bzero(mem, cap);
}

static void *
spf_buf_reserve(struct spf_buf *b, uint32_t bytes)
{
	void *p;

	if (b->overflow || bytes > b->cap - b->len) {
		b->overflow = true;
		return NULL;
	}
	p = b->data + b->len;
	b->len += bytes;
	return p;
}

static void
spf_buf_put_u32(struct spf_buf *b, uint32_t v)
{
	uint32_t *p = (uint32_t *)spf_buf_reserve(b, sizeof(v));

	if (p != NULL) {
		*p = v;
	}
}

static void
spf_buf_put_bytes(struct spf_buf *b, const void *src, uint32_t bytes)
{
	void *p = spf_buf_reserve(b, bytes);

	if (p != NULL && bytes != 0) {
		memcpy(p, src, bytes);
	}
}

static void
spf_buf_pad8(struct spf_buf *b, uint32_t base_offset)
{
	uint32_t delta = b->len - base_offset;
	uint32_t pad = spf_align8(delta) - delta;

	if (pad != 0) {
		(void)spf_buf_reserve(b, pad);
	}
}

static void
spf_buf_put_prop_u32(struct spf_buf *b, uint32_t prop_id, uint32_t val)
{
	struct apm_prop_data p = { .prop_id = prop_id, .prop_size = sizeof(uint32_t) };

	spf_buf_put_bytes(b, &p, sizeof(p));
	spf_buf_put_u32(b, val);
}

static uint32_t
spf_param_begin(struct spf_buf *b, uint32_t miid, uint32_t param_id)
{
	uint32_t off = b->len;
	struct apm_module_param_data hdr = {
		.module_instance_id = miid,
		.param_id = param_id,
		.param_size = 0,
		.error_code = 0,
	};

	spf_buf_put_bytes(b, &hdr, sizeof(hdr));
	return off;
}

static void
spf_param_end(struct spf_buf *b, uint32_t hdr_off)
{
	if (b->overflow || b->len < hdr_off + sizeof(struct apm_module_param_data)) {
		return;
	}
	/* Match Linux audioreach.c: pad to 8-byte boundary and store the aligned param_size. */
	spf_buf_pad8(b, hdr_off + (uint32_t)sizeof(struct apm_module_param_data));
	if (b->overflow) {
		return;
	}
	uint32_t payload_bytes = b->len - hdr_off - (uint32_t)sizeof(struct apm_module_param_data);
	struct apm_module_param_data hdr;

	memcpy(&hdr, b->data + hdr_off, sizeof(hdr));
	hdr.param_size = payload_bytes;
	memcpy(b->data + hdr_off, &hdr, sizeof(hdr));
}

/*
 * Build APM_CMD_GRAPH_OPEN payload for SM8850 48kHz stereo playback:
 *   SG_PB_STREAM (CONT_PB_STREAM): WR_SHARED_MEM_EP (0x4001) -> MFC/PCM_CNV (0x4002)
 *   SG_PB_DEV    (CONT_PB_DEV):    PRI_TDM_RX_0 sink (0x4003)
 * Returns total payload bytes (0 on overflow).
 */
static uint32_t
spf_build_playback_graph_open(uint8_t *out, uint32_t cap, uint32_t mid_mod_id, uint32_t ep_mod_id)
{
	struct spf_buf b;
	struct apm_cmd_header cmd = { 0 };
	uint32_t p_off;

	spf_buf_init(&b, out, cap);
	spf_buf_put_bytes(&b, &cmd, sizeof(cmd));

	/* 1. APM_PARAM_ID_SUB_GRAPH_CONFIG (2 subgraphs: stream + device) */
	p_off = spf_param_begin(&b, GPR_APM_MODULE_IID, APM_PARAM_ID_SUB_GRAPH_CONFIG);
	spf_buf_put_u32(&b, 2);
	{
		struct apm_sub_graph_cfg_hdr sg0 = { SPF_SG_PB_STREAM, 3 };
		struct apm_sub_graph_cfg_hdr sg1 = { SPF_SG_PB_DEV, 3 };

		spf_buf_put_bytes(&b, &sg0, sizeof(sg0));
		spf_buf_put_prop_u32(&b, APM_SUB_GRAPH_PROP_ID_PERF_MODE, APM_SG_PERF_MODE_LOW_LATENCY);
		spf_buf_put_prop_u32(&b, APM_SUB_GRAPH_PROP_ID_DIRECTION, APM_SUB_GRAPH_DIRECTION_RX);
		spf_buf_put_prop_u32(&b, APM_SUB_GRAPH_PROP_ID_SCENARIO_ID, APM_SUB_GRAPH_SID_AUDIO_PLAYBACK);

		spf_buf_put_bytes(&b, &sg1, sizeof(sg1));
		spf_buf_put_prop_u32(&b, APM_SUB_GRAPH_PROP_ID_PERF_MODE, APM_SG_PERF_MODE_LOW_LATENCY);
		spf_buf_put_prop_u32(&b, APM_SUB_GRAPH_PROP_ID_DIRECTION, APM_SUB_GRAPH_DIRECTION_RX);
		spf_buf_put_prop_u32(&b, APM_SUB_GRAPH_PROP_ID_SCENARIO_ID, APM_SUB_GRAPH_SID_AUDIO_PLAYBACK);
	}
	spf_param_end(&b, p_off);

	/* 2. APM_PARAM_ID_CONTAINER_CONFIG (2 containers: PP stream + EP device) */
	p_off = spf_param_begin(&b, GPR_APM_MODULE_IID, APM_PARAM_ID_CONTAINER_CONFIG);
	spf_buf_put_u32(&b, 2);
	{
		static const struct {
			uint32_t id;
			uint32_t cap_id;
			uint32_t pos;
		} conts[2] = {
			{ SPF_CONT_PB_STREAM, APM_CONTAINER_CAP_ID_PP, APM_CONT_GRAPH_POS_STREAM },
			{ SPF_CONT_PB_DEV,    APM_CONTAINER_CAP_ID_EP, APM_CONT_GRAPH_POS_GLOBAL_DEV },
		};

		for (unsigned i = 0; i < 2; i++) {
			struct apm_container_cfg_hdr ch = { conts[i].id, 5 };
			struct apm_prop_data cap_prop = { APM_CONTAINER_PROP_ID_CAPABILITY_LIST, 8 };

			spf_buf_put_bytes(&b, &ch, sizeof(ch));
			spf_buf_put_bytes(&b, &cap_prop, sizeof(cap_prop));
			spf_buf_put_u32(&b, 1);
			spf_buf_put_u32(&b, conts[i].cap_id);
			spf_buf_put_prop_u32(&b, APM_CONTAINER_PROP_ID_GRAPH_POS, conts[i].pos);
			spf_buf_put_prop_u32(&b, APM_CONTAINER_PROP_ID_STACK_SIZE, 8192);
			spf_buf_put_prop_u32(&b, APM_CONTAINER_PROP_ID_PROC_DOMAIN, APM_PROC_DOMAIN_ID_ADSP);
			spf_buf_put_prop_u32(&b, APM_CONTAINER_PROP_ID_HEAP_ID, APM_CONT_HEAP_DEFAULT);
		}
	}
	spf_param_end(&b, p_off);

	/* 3. APM_PARAM_ID_MODULE_LIST (2 container groups, 3 modules total) */
	p_off = spf_param_begin(&b, GPR_APM_MODULE_IID, APM_PARAM_ID_MODULE_LIST);
	spf_buf_put_u32(&b, 2);
	{
		struct apm_mod_list_hdr ml0 = { SPF_SG_PB_STREAM, SPF_CONT_PB_STREAM, 2 };
		struct apm_module_obj m0 = { MODULE_ID_WR_SHARED_MEM_EP, SPF_IID_WR_SHMEM_EP };
		struct apm_module_obj m1 = { mid_mod_id, SPF_IID_MFC };
		struct apm_mod_list_hdr ml1 = { SPF_SG_PB_DEV, SPF_CONT_PB_DEV, 1 };
		struct apm_module_obj m2 = { ep_mod_id, SPF_IID_TDM_SINK };

		spf_buf_put_bytes(&b, &ml0, sizeof(ml0));
		spf_buf_put_bytes(&b, &m0, sizeof(m0));
		spf_buf_put_bytes(&b, &m1, sizeof(m1));
		spf_buf_put_bytes(&b, &ml1, sizeof(ml1));
		spf_buf_put_bytes(&b, &m2, sizeof(m2));
	}
	spf_param_end(&b, p_off);

	/* 4. APM_PARAM_ID_MODULE_PROP (port counts for each of the 3 modules) */
	p_off = spf_param_begin(&b, GPR_APM_MODULE_IID, APM_PARAM_ID_MODULE_PROP);
	spf_buf_put_u32(&b, 3);
	{
		static const struct {
			uint32_t iid;
			uint32_t max_ip;
			uint32_t max_op;
		} props[3] = {
			{ SPF_IID_WR_SHMEM_EP, 0, 1 },
			{ SPF_IID_MFC,         1, 1 },
			{ SPF_IID_TDM_SINK,    1, 0 },
		};

		for (unsigned i = 0; i < 3; i++) {
			struct apm_module_prop_cfg_hdr mh = { props[i].iid, 1 };
			struct apm_prop_data pd = { APM_MODULE_PROP_ID_PORT_INFO, sizeof(struct apm_module_prop_port_info) };
			struct apm_module_prop_port_info pi = { props[i].max_ip, props[i].max_op };

			spf_buf_put_bytes(&b, &mh, sizeof(mh));
			spf_buf_put_bytes(&b, &pd, sizeof(pd));
			spf_buf_put_bytes(&b, &pi, sizeof(pi));
		}
	}
	spf_param_end(&b, p_off);

	/* 5. APM_PARAM_ID_MODULE_CONN (0x4001:1 -> 0x4002:2 -> 0x4003:2) */
	p_off = spf_param_begin(&b, GPR_APM_MODULE_IID, APM_PARAM_ID_MODULE_CONN);
	spf_buf_put_u32(&b, 2);
	{
		struct apm_module_conn_obj c0 = { SPF_IID_WR_SHMEM_EP, AR_PORT_ID_OUTPUT_0, SPF_IID_MFC, AR_PORT_ID_INPUT_0 };
		struct apm_module_conn_obj c1 = { SPF_IID_MFC, AR_PORT_ID_OUTPUT_0, SPF_IID_TDM_SINK, AR_PORT_ID_INPUT_0 };

		spf_buf_put_bytes(&b, &c0, sizeof(c0));
		spf_buf_put_bytes(&b, &c1, sizeof(c1));
	}
	spf_param_end(&b, p_off);

	if (b.overflow) {
		return 0;
	}
	cmd.payload_size = b.len - (uint32_t)sizeof(cmd);
	memcpy(out, &cmd, sizeof(cmd));
	return b.len;
}

static uint32_t
spf_build_sg_list_cmd(uint8_t *out, uint32_t cap, const uint32_t *sg_ids, uint32_t count)
{
	struct spf_buf b;
	struct apm_cmd_header cmd = { 0 };
	uint32_t p_off;

	spf_buf_init(&b, out, cap);
	spf_buf_put_bytes(&b, &cmd, sizeof(cmd));
	p_off = spf_param_begin(&b, GPR_APM_MODULE_IID, APM_PARAM_ID_SUB_GRAPH_LIST);
	spf_buf_put_u32(&b, count);
	for (uint32_t i = 0; i < count; i++) {
		spf_buf_put_u32(&b, sg_ids[i]);
	}
	spf_param_end(&b, p_off);
	if (b.overflow) {
		return 0;
	}
	cmd.payload_size = b.len - (uint32_t)sizeof(cmd);
	memcpy(out, &cmd, sizeof(cmd));
	return b.len;
}

/* ---- MMIO Block Helper & Primary TDM Pins (TLMM GPIO 122..125) ----------------------------- */

struct spf_block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static uint32_t
spf_rd(struct spf_block *b, uint32_t offset)
{
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	return rd(b->base + offset);
}

static void
spf_wr(struct spf_block *b, const char *name, uint32_t offset, uint32_t value)
{
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	snprintf(last_op, sizeof(last_op), "wr %s %s (%#x) <- %#x", b->name, name, b->phys + offset, value);
	wr(b->base + offset, value);
}

static struct spf_block tlmm_blk = { "tlmm", 0, 0x100000, 0 };
#define TDM_GPIO_CFG(n)                 (0x1000u * (n))
#define TDM_GPIO_IO(n)                  (0x1000u * (n) + 4u)
#define TDM_CFG_8MA                     (3u << 6)
#define TDM_CFG_OUTPUT                  (1u << 9)

static struct {
	unsigned pin;
	const char *label;
	uint32_t cfg;
	uint32_t io;
	uint32_t saved_cfg;
	uint32_t saved_io;
} tdm_pin_cfg[4] = {
	/* Match Xiaomi 17 DT tdm0 pin groups & pandora_adsp.c: func 1, 8 mA, no pull, no CFG_OUTPUT (LPASS drives). */
	{ 122, "BCLK (i2s0_sck)",   TDM_CFG_8MA, 0, 0, 0 },
	{ 125, "WS (i2s0_ws)",      TDM_CFG_8MA, 0, 0, 0 },
	{ 123, "SD0 (i2s0_data0)",  TDM_CFG_8MA, 0, 0, 0 },
	{ 124, "SD1 (i2s0_data1)",  TDM_CFG_8MA, 0, 0, 0 },
};
static uint8_t tdm_func = 1;
static bool tdm_pins_active;

static void
tdm_pins_on(void)
{
	const struct hakios_board *b = hakios_board();

	if (b != NULL && b->speaker.sound_pin[0] != b->speaker.sound_pin[1]) {
		for (unsigned i = 0; i < 4; i++) {
			tdm_pin_cfg[i].pin = b->speaker.sound_pin[i];
		}
		if (b->speaker.sound_function != 0) {
			tdm_func = b->speaker.sound_function;
		}
	}
	for (unsigned i = 0; i < 4; i++) {
		tdm_pin_cfg[i].saved_cfg = spf_rd(&tlmm_blk, TDM_GPIO_CFG(tdm_pin_cfg[i].pin));
		tdm_pin_cfg[i].saved_io = spf_rd(&tlmm_blk, TDM_GPIO_IO(tdm_pin_cfg[i].pin));
	}
	tdm_pins_active = true;
	for (unsigned i = 0; i < 4; i++) {
		uint32_t v = (tdm_pin_cfg[i].saved_cfg & ~0x3ffu) | tdm_pin_cfg[i].cfg | ((uint32_t)tdm_func << 2);

		if (v & (1u << 11)) {
			v |= (1u << 12); /* eGPIO: claim for TLMM as Linux pinctrl-msm / pandora_adsp.c */
		}
		spf_wr(&tlmm_blk, tdm_pin_cfg[i].label, TDM_GPIO_CFG(tdm_pin_cfg[i].pin), v);
	}
}

static void
tdm_pins_off(void)
{
	if (!tdm_pins_active) {
		return;
	}
	for (unsigned i = 0; i < 4; i++) {
		spf_wr(&tlmm_blk, tdm_pin_cfg[i].label, TDM_GPIO_CFG(tdm_pin_cfg[i].pin), tdm_pin_cfg[i].saved_cfg);
		spf_wr(&tlmm_blk, tdm_pin_cfg[i].label, TDM_GPIO_IO(tdm_pin_cfg[i].pin), tdm_pin_cfg[i].saved_io & 2u);
	}
	tdm_pins_active = false;
}

static void
tdm_pin_activity(unsigned pin, const char *label, uint32_t *changes, uint32_t *ones)
{
	uint32_t last = spf_rd(&tlmm_blk, TDM_GPIO_IO(pin)) & 1u;
	uint64_t t0 = now_us();

	*changes = 0;
	*ones = 0;
	for (uint32_t i = 0; i < 20000; i++) {
		uint32_t cur = rd(tlmm_blk.base + TDM_GPIO_IO(pin)) & 1u;

		*changes += (cur != last);
		*ones += cur;
		last = cur;
	}
	say("sound-spf: gpio%u (%s): %u toggles, %u ones in 20000 reads (%llu us)\n",
	    pin, label, *changes, *ones, now_us() - t0);
}

static bool
tdm_clock_running(void)
{
	uint32_t bclk_ch = 0, bclk_ones = 0, ws_ch = 0, ws_ones = 0;

	tdm_pin_activity(tdm_pin_cfg[0].pin, tdm_pin_cfg[0].label, &bclk_ch, &bclk_ones);
	tdm_pin_activity(tdm_pin_cfg[1].pin, tdm_pin_cfg[1].label, &ws_ch, &ws_ones);
	return bclk_ch > 100 && ws_ch > 4;
}

/* ---- Shared SMMU Context (apps_smmu @ 0x15000000, audio-stream <0x1001 0x80>) -------------- */

static struct spf_block smmu_glb = { "apps_smmu", 0, 0x2000, 0 };
static struct spf_block smmu_pg2 = { "apps_smmu_pg2", 0, 0x1000, 0 };
static struct spf_block smmu_cb  = { "apps_smmu_cb", 0, 0x1000, 0 };

#define SPF_SMMU_SCTLR_ON               (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 8 | 1u << 12)
#define SPF_AUDIO_PTE                   (3ull | 1ull << 6 | 2ull << 8 | 1ull << 10 | 1ull << 11)

static struct {
	bool found, on, passed;
	uint32_t page, pages, match, context, old_smr, old_s2cr, old_sctlr;
	vm_offset_t tables;
	uint32_t users;
} spf_smmu;

static vm_offset_t spf_buf_va;
static uint64_t spf_buf_dsp_addr;

static uint16_t
spf_audio_sid(void)
{
	const struct hakios_board *b = hakios_board();

	return (b != NULL && b->smmu.audio_stream[0] != 0) ? b->smmu.audio_stream[0] : 0x1001u;
}

static uint16_t
spf_audio_sid_mask(void)
{
	const struct hakios_board *b = hakios_board();

	return (b != NULL && b->smmu.audio_stream[0] != 0) ? b->smmu.audio_stream[1] : 0x80u;
}

static bool
spf_smmu_find(void)
{
	bool used[256] = { false };
	uint32_t scr0 = spf_rd(&smmu_glb, SMMU_SCR0);
	uint32_t idr0 = spf_rd(&smmu_glb, SMMU_IDR0);
	uint32_t idr1 = spf_rd(&smmu_glb, SMMU_IDR1);
	uint32_t matches = idr0 & 0xffu, contexts = idr1 & 0xffu;
	uint16_t sid = spf_audio_sid();

	if (scr0 & (1u << 3)) {
		say("sound-spf: SMMU 16-bit stream IDs unsupported\n");
		return false;
	}
	spf_smmu.page = (idr1 >> 31) ? 0x10000u : 0x1000u;
	spf_smmu.pages = 2u << ((idr1 >> 28) & 7u);
	if (2u * spf_smmu.pages * spf_smmu.page != 0x100000u) {
		say("sound-spf: unexpected SMMU geometry (2 x %u x %#x)\n", spf_smmu.pages, spf_smmu.page);
		return false;
	}
	spf_smmu.match = ~0u;
	for (uint32_t n = 0; n < matches && SMMU_SMR(n) < 0xc00u; n++) {
		uint32_t smr = spf_rd(&smmu_glb, SMMU_SMR(n));
		uint32_t s2cr = spf_rd(&smmu_glb, SMMU_S2CR(n));
		uint32_t stream = smr & 0x7fffu, mask = (smr >> 16) & 0x7fffu;

		if (smr >> 31) {
			used[s2cr & 0xffu] = true;
			if (((stream ^ sid) & ~mask) == 0) {
				if (((s2cr >> 16) & 3u) == 1u) {
					spf_smmu.passed = true;
					return true;
				}
				say("sound-spf: SMR %u already maps audio SID %#x (s2cr=%#x)\n", n, sid, s2cr);
				return false;
			}
		} else if (spf_smmu.match == ~0u) {
			spf_smmu.match = n;
			spf_smmu.old_smr = smr;
			spf_smmu.old_s2cr = s2cr;
		}
	}
	for (spf_smmu.context = 0; spf_smmu.context < contexts && used[spf_smmu.context]; spf_smmu.context++) {
	}
	if (spf_smmu.match == ~0u || spf_smmu.context >= contexts) {
		say("sound-spf: no free SMMU match register or context bank\n");
		return false;
	}
	smmu_pg2.phys = smmu_glb.phys + spf_smmu.page;
	if (smmu_cb.phys != smmu_glb.phys + (spf_smmu.pages + spf_smmu.context) * spf_smmu.page) {
		smmu_cb.phys = smmu_glb.phys + (spf_smmu.pages + spf_smmu.context) * spf_smmu.page;
		smmu_cb.base = 0;
	}
	spf_smmu.old_sctlr = spf_rd(&smmu_cb, SMMU_CB_SCTLR);
	if (spf_smmu.old_sctlr & 1u) {
		say("sound-spf: SMMU context %u already active\n", spf_smmu.context);
		return false;
	}
	spf_smmu.found = true;
	return true;
}

static void
spf_smmu_off(void)
{
	if (!spf_smmu.on) {
		return;
	}
	spf_wr(&smmu_glb, "smr", SMMU_SMR(spf_smmu.match), spf_smmu.old_smr);
	spf_wr(&smmu_glb, "s2cr", SMMU_S2CR(spf_smmu.match), spf_smmu.old_s2cr);
	spf_wr(&smmu_cb, "sctlr", SMMU_CB_SCTLR, spf_smmu.old_sctlr);
	(void)spf_rd(&smmu_glb, SMMU_SMR(spf_smmu.match));
	spf_smmu.on = false;
	spf_smmu.found = false;
}

static bool
spf_smmu_on(void)
{
	uint64_t *l1, *l2, *l3, ttbr0;
	uint32_t smr_val = (1u << 31) | ((uint32_t)spf_audio_sid_mask() << 16) | spf_audio_sid();

	if (spf_smmu.tables == 0 &&
	    kmem_alloc(kernel_map, &spf_smmu.tables, 3 * 4096, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	        VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		spf_smmu.tables = 0;
		return false;
	}
	l1 = (uint64_t *)spf_smmu.tables;
	l2 = (uint64_t *)(spf_smmu.tables + 4096);
	l3 = (uint64_t *)(spf_smmu.tables + 8192);
	l1[(SPF_AUDIO_IOVA_BASE >> 30) & 0x1ffu] = kvtophys((vm_offset_t)l2) | 3ull;
	l2[(SPF_AUDIO_IOVA_BASE >> 21) & 0x1ffu] = kvtophys((vm_offset_t)l3) | 3ull;
	for (unsigned p = 0; p < SPF_SHARED_BYTES / 4096u; p++) {
		l3[((SPF_AUDIO_IOVA_BASE >> 12) & 0x1ffu) + p] = kvtophys(spf_buf_va + 4096u * p) | SPF_AUDIO_PTE;
	}
	hakios_cache_flush(spf_smmu.tables, spf_smmu.tables + 3 * 4096);
	ttbr0 = kvtophys(spf_smmu.tables) | ((uint64_t)spf_smmu.context << 48);

	spf_wr(&smmu_cb, "sctlr", SMMU_CB_SCTLR, 0);
	spf_wr(&smmu_pg2, "cba2r", SMMU_CBA2R(spf_smmu.context), SMMU_CBA2R_64_BIT);
	spf_wr(&smmu_pg2, "cbar", SMMU_CBAR(spf_smmu.context), SMMU_CBAR_STAGE_1);
	spf_wr(&smmu_cb, "tcr2", SMMU_CB_TCR2, SMMU_TCR2);
	spf_wr(&smmu_cb, "tcr", SMMU_CB_TCR, SMMU_TCR_39_BITS);
	spf_wr(&smmu_cb, "ttbr0_lo", SMMU_CB_TTBR0, (uint32_t)ttbr0);
	spf_wr(&smmu_cb, "ttbr0_hi", SMMU_CB_TTBR0 + 4, (uint32_t)(ttbr0 >> 32));
	spf_wr(&smmu_cb, "ttbr1_lo", SMMU_CB_TTBR1, 0);
	spf_wr(&smmu_cb, "ttbr1_hi", SMMU_CB_TTBR1 + 4, 0);
	spf_wr(&smmu_cb, "mair0", SMMU_CB_MAIR0, SMMU_MAIR0);
	spf_wr(&smmu_cb, "mair1", SMMU_CB_MAIR1, 0);
	spf_wr(&smmu_cb, "fsr", SMMU_CB_FSR, SMMU_FSR_ALL);
	spf_wr(&smmu_cb, "tlbiasid", SMMU_CB_TLBIASID, spf_smmu.context);
	spf_wr(&smmu_cb, "tlbsync", SMMU_CB_TLBSYNC, 1);
	for (unsigned ms = 0; spf_rd(&smmu_cb, SMMU_CB_TLBSTATUS) & 1u; ms++) {
		if (ms >= 100) {
			say("sound-spf: SMMU TLBSYNC timeout\n");
			return false;
		}
		sleep_ms(1);
	}
	spf_wr(&smmu_cb, "sctlr", SMMU_CB_SCTLR, SPF_SMMU_SCTLR_ON);
	spf_smmu.on = true;
	spf_wr(&smmu_glb, "s2cr", SMMU_S2CR(spf_smmu.match), spf_smmu.context);
	spf_wr(&smmu_glb, "smr", SMMU_SMR(spf_smmu.match), smr_val);
	if (spf_rd(&smmu_glb, SMMU_SMR(spf_smmu.match)) != smr_val ||
	    (spf_rd(&smmu_cb, SMMU_CB_SCTLR) & 1u) == 0) {
		say("sound-spf: SMMU register verification failed\n");
		spf_smmu_off();
		return false;
	}
	say("sound-spf: SMMU ctx %u maps %u KB at IOVA %#llx (SID %#x mask %#x)\n",
	    spf_smmu.context, SPF_SHARED_BYTES / 1024u, SPF_AUDIO_IOVA_BASE,
	    spf_audio_sid(), spf_audio_sid_mask());
	return true;
}

static bool
spf_shared_get(unsigned user)
{
	const struct hakios_board *b = hakios_board();
	uint64_t sid_bits = (uint64_t)(spf_audio_sid() & 0xfu) << 32;

	if (b == NULL || b->smmu.apps == 0) {
		return false;
	}
	smmu_glb.phys = b->smmu.apps;
	if (spf_smmu.users == 0) {
		if (spf_buf_va == 0 &&
		    kmem_alloc(kernel_map, &spf_buf_va, SPF_SHARED_BYTES, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
		        VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			spf_buf_va = 0;
			return false;
		}
		if (!spf_smmu.found && !spf_smmu.passed && !spf_smmu_find()) {
			return false;
		}
		if (!spf_smmu.passed && !spf_smmu.on && !spf_smmu_on()) {
			spf_smmu.found = false;
			return false;
		}
		spf_buf_dsp_addr = spf_smmu.passed ? (kvtophys(spf_buf_va) | sid_bits) : (SPF_AUDIO_IOVA_BASE | sid_bits);
	}
	spf_smmu.users |= (1u << user);
	return true;
}

static void
spf_shared_put(unsigned user)
{
	if ((spf_smmu.users & (1u << user)) == 0) {
		return;
	}
	spf_smmu.users &= ~(1u << user);
	if (spf_smmu.users == 0) {
		spf_smmu_off();
	}
}

bool
hakios_spf_dsp_memory(uintptr_t *memory, uint64_t *dsp_address, uint32_t *bytes)
{
	bool ok;

	lck_mtx_lock(&hakios_smmu_lock);
	ok = spf_shared_get(1);
	lck_mtx_unlock(&hakios_smmu_lock);
	if (ok) {
		*memory = spf_buf_va + SPF_PB_BYTES;
		*dsp_address = spf_buf_dsp_addr + SPF_PB_BYTES;
		*bytes = SPF_MIC_BYTES;
	}
	return ok;
}

void
hakios_spf_dsp_memory_put(void)
{
	lck_mtx_lock(&hakios_smmu_lock);
	spf_shared_put(1);
	lck_mtx_unlock(&hakios_smmu_lock);
}

/* ---- GPR Control & Data Helpers ------------------------------------------------------------ */

static bool
spf_gpr_cmd(const char *what, uint32_t dest_port, uint32_t opcode, const void *payload,
    uint32_t payload_len, uint32_t expected_rsp, struct hakios_gpr_reply *out_reply)
{
	struct hakios_gpr_reply local;
	struct hakios_gpr_reply *rep = out_reply != NULL ? out_reply : &local;
	int err;

	snprintf(last_op, sizeof(last_op), "GPR %s (op=%#x dst=%#x)", what, opcode, dest_port);
	err = hakios_adsp_gpr_call(HAKIOS_GPR_PORT_PB_CTRL, dest_port, 0, opcode,
	    payload, payload_len, SPF_GPR_TIMEOUT_MS, rep);
	if (err != 0) {
		say("sound-spf: %s failed (err=%d)\n", what, err);
		return false;
	}
	if (rep->hdr.opcode == GPR_BASIC_RSP_RESULT && rep->payload_len >= sizeof(struct hakios_gpr_basic_rsp)) {
		struct hakios_gpr_basic_rsp br;

		memcpy(&br, rep->payload, sizeof(br));
		if (br.status != 0) {
			say("sound-spf: %s REFUSED: %s (%#x, rsp_op=%#x)\n",
			    what, hakios_ar_status_name(br.status), br.status, br.opcode);
			return false;
		}
		if (expected_rsp != 0 && expected_rsp != GPR_BASIC_RSP_RESULT) {
			say("sound-spf: %s got BASIC_RSP_RESULT instead of %#x\n", what, expected_rsp);
			return false;
		}
		return true;
	}
	if (expected_rsp != 0 && rep->hdr.opcode == expected_rsp) {
		if (expected_rsp == PRM_CMD_RSP_REQUEST_HW_RSC || expected_rsp == PRM_CMD_RSP_RELEASE_HW_RSC) {
			uint32_t w0 = 0, w1 = 0, st = 0;

			if (rep->payload_len >= 4) {
				memcpy(&w0, rep->payload, 4);
			}
			if (rep->payload_len >= 8) {
				/*
				 * PRM_CMD_RSP_{REQUEST,RELEASE}_HW_RSC carries { param_id, status }
				 * (matches Linux q6prm.c prm_callback() reading result->status = w1).
				 */
				memcpy(&w1, rep->payload + 4, 4);
				st = w1;
			} else if (rep->payload_len >= 4) {
				st = w0;
			}
			if (st != 0) {
				say("sound-spf: %s PRM_RSP error: %s (%#x, len=%u w0=%#x w1=%#x)\n",
				    what, hakios_ar_status_name(st), st, rep->payload_len, w0, w1);
				return false;
			}
		}
		return true;
	}
	{
		uint32_t w0 = 0, w1 = 0;

		if (rep->payload_len >= 4) {
			memcpy(&w0, rep->payload, 4);
		}
		if (rep->payload_len >= 8) {
			memcpy(&w1, rep->payload + 4, 4);
		}
		say("sound-spf: %s unexpected reply opcode %#x (len=%u w0=%#x w1=%#x)\n",
		    what, rep->hdr.opcode, rep->payload_len, w0, w1);
	}
	return false;
}

/* PRM HW clock + LPASS core vote (Linux q6prm.c: 16B apm_cmd_header + PARAM_ID_RSC_HW_CORE/AUDIO_HW_CLK) */
static bool prm_core_voted, prm_tdm_clk_on;

static bool
spf_prm_core(bool enable)
{
	struct prm_cmd_hw_core_req req = {
		.cmd_hdr = {
			.payload_address_lsw = 0,
			.payload_address_msw = 0,
			.mem_map_handle = 0,
			.payload_size = sizeof(struct prm_cmd_hw_core_req) - sizeof(struct apm_cmd_header),
		},
		.param_data = {
			.module_instance_id = GPR_PRM_MODULE_IID,
			.param_id = PARAM_ID_RSC_HW_CORE,
			.param_size = sizeof(uint32_t),
			.error_code = 0,
		},
		.hw_clk_id = PRM_LPASS_HW_CORE_ID_LPASS,
	};
	uint32_t op = enable ? PRM_CMD_REQUEST_HW_RSC : PRM_CMD_RELEASE_HW_RSC;
	uint32_t rsp = enable ? PRM_CMD_RSP_REQUEST_HW_RSC : PRM_CMD_RSP_RELEASE_HW_RSC;

	return spf_gpr_cmd(enable ? "PRM LPASS core on" : "PRM LPASS core off",
	    GPR_PRM_MODULE_IID, op, &req, sizeof(req), rsp, NULL);
}

static bool
spf_prm_tdm_clk_id(uint32_t clk_id, bool enable)
{
	if (enable) {
		struct prm_cmd_hw_clk_req req = {
			.cmd_hdr = {
				.payload_address_lsw = 0,
				.payload_address_msw = 0,
				.mem_map_handle = 0,
				.payload_size = sizeof(struct prm_cmd_hw_clk_req) - sizeof(struct apm_cmd_header),
			},
			.param_data = {
				.module_instance_id = GPR_PRM_MODULE_IID,
				.param_id = PARAM_ID_RSC_AUDIO_HW_CLK,
				.param_size = sizeof(uint32_t) + sizeof(struct prm_audio_hw_clk_cfg),
				.error_code = 0,
			},
			.num_clock_id = 1,
			.clk = {
				.clock_id = clk_id,
				.clock_freq = SPF_BCLK_HZ,
				.clock_attri = LPASS_CLK_ATTR_COUPLE_NO,
				.clock_root = LPASS_CLK_ROOT_DEFAULT,
			},
		};

		return spf_gpr_cmd("PRM PRI_TDM_IBIT 3.072MHz on",
		    GPR_PRM_MODULE_IID, PRM_CMD_REQUEST_HW_RSC, &req, sizeof(req),
		    PRM_CMD_RSP_REQUEST_HW_RSC, NULL);
	}
	struct prm_cmd_hw_clk_rel_req rel = {
		.cmd_hdr = {
			.payload_address_lsw = 0,
			.payload_address_msw = 0,
			.mem_map_handle = 0,
			.payload_size = sizeof(struct prm_cmd_hw_clk_rel_req) - sizeof(struct apm_cmd_header),
		},
		.param_data = {
			.module_instance_id = GPR_PRM_MODULE_IID,
			.param_id = PARAM_ID_RSC_AUDIO_HW_CLK,
			.param_size = sizeof(uint32_t) + sizeof(struct prm_audio_hw_clk_rel_cfg),
			.error_code = 0,
		},
		.num_clock_id = 1,
		.clk = { .clock_id = clk_id },
	};

	return spf_gpr_cmd("PRM PRI_TDM_IBIT off",
	    GPR_PRM_MODULE_IID, PRM_CMD_RELEASE_HW_RSC, &rel, sizeof(rel),
	    PRM_CMD_RSP_RELEASE_HW_RSC, NULL);
}

static bool
spf_clocks_on(void)
{
	if (!spf_prm_core(true)) {
		return false;
	}
	prm_core_voted = true;
	if (spf_prm_tdm_clk_id(LPASS_CLK_ID_PRI_TDM_IBIT, true)) {
		sound_clk_active_id = LPASS_CLK_ID_PRI_TDM_IBIT;
		prm_tdm_clk_on = true;
		say("sound-spf: PRM clock %#x (PRI_TDM_IBIT) enabled at %u Hz\n",
		    sound_clk_active_id, SPF_BCLK_HZ);
		return true;
	}
	if (spf_prm_tdm_clk_id(LPASS_CLK_ID_PRI_MI2S_IBIT, true)) {
		sound_clk_active_id = LPASS_CLK_ID_PRI_MI2S_IBIT;
		prm_tdm_clk_on = true;
		say("sound-spf: PRM fallback clock %#x (PRI_MI2S_IBIT) enabled at %u Hz\n",
		    sound_clk_active_id, SPF_BCLK_HZ);
		return true;
	}
	return false;
}

static void
spf_clocks_off(void)
{
	if (prm_tdm_clk_on) {
		(void)spf_prm_tdm_clk_id(sound_clk_active_id, false);
		prm_tdm_clk_on = false;
	}
	/*
	 * Keep PRM_LPASS_HW_CORE_ID_LPASS held while ADSP stays up: releasing it on
	 * SM8850 lets ADSP attempt LPASS Audio Island entry, which panics in
	 * systemcache.c ("Island SCID 12 is not configured"). TrustZone shuts ADSP down cleanly.
	 */
}

/* ---- APM Playback Graph Open / Configure / Prepare / Start / Stop / Close ------------------ */

static bool spf_mapped, spf_graph_open, spf_graph_started;
static uint32_t spf_mem_handle;
static volatile uint32_t spf_returned_mask;
static volatile uint32_t spf_written_done, spf_write_errors;
static volatile bool spf_stopping;

static bool
spf_pb_data_rx(const struct hakios_gpr_hdr *hdr, const void *payload, uint32_t payload_len, __unused void *ctx)
{
	uint32_t token = hdr->token;

	if ((token & SPF_WRITE_TOKEN_BASE) == 0) {
		return false;
	}
	if (hdr->opcode == DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2) {
		if (payload_len >= sizeof(struct data_cmd_rsp_wr_sh_mem_ep_data_buffer_done_v2)) {
			struct data_cmd_rsp_wr_sh_mem_ep_data_buffer_done_v2 rsp;

			memcpy(&rsp, payload, sizeof(rsp));
			if (rsp.data_status != 0) {
				OSIncrementAtomic((volatile SInt32 *)&spf_write_errors);
			}
		}
		OSIncrementAtomic((volatile SInt32 *)&spf_written_done);
		OSBitOrAtomic(1u << (token & 31u), &spf_returned_mask);
		thread_wakeup((event_t)&spf_returned_mask);
		return true;
	}
	if (hdr->opcode == GPR_BASIC_RSP_RESULT) {
		OSIncrementAtomic((volatile SInt32 *)&spf_write_errors);
		OSIncrementAtomic((volatile SInt32 *)&spf_written_done);
		OSBitOrAtomic(1u << (token & 31u), &spf_returned_mask);
		thread_wakeup((event_t)&spf_returned_mask);
		return true;
	}
	return false;
}

static bool
spf_apm_send_cmd(const char *what, uint32_t dest_port, uint32_t opcode, const uint8_t *pkt, uint32_t len)
{
	if (len <= sizeof(struct apm_cmd_header)) {
		return false;
	}
	/*
	 * ADSP adsp_apps remote GLINK intents are ~128 B: send any APM command whose
	 * GPR wire size exceeds 100 B via Out-Of-Band shared memory (40 B on the wire).
	 */
	if (len + HAKIOS_GPR_HDR_SIZE > 100u && spf_mapped) {
		uint32_t oob_sz = len - (uint32_t)sizeof(struct apm_cmd_header);
		uint64_t oob_dsp = spf_buf_dsp_addr + SPF_OOB_OFFSET;
		struct apm_cmd_header oob_hdr = {
			.payload_address_lsw = (uint32_t)oob_dsp,
			.payload_address_msw = (uint32_t)(oob_dsp >> 32),
			.mem_map_handle = spf_mem_handle,
			.payload_size = oob_sz,
		};

		if (oob_sz > SPF_OOB_BYTES) {
			return false;
		}
		memcpy((void *)(spf_buf_va + SPF_OOB_OFFSET), pkt + sizeof(struct apm_cmd_header), oob_sz);
		hakios_cache_clean(spf_buf_va + SPF_OOB_OFFSET, spf_buf_va + SPF_OOB_OFFSET + spf_align8(oob_sz));
		say("sound-spf: sending %s OOB (%u B at %#llx, handle %#x)\n",
		    what, oob_sz, oob_dsp, spf_mem_handle);
		return spf_gpr_cmd(what, dest_port, opcode, &oob_hdr, sizeof(oob_hdr), 0, NULL);
	}
	return spf_gpr_cmd(what, dest_port, opcode, pkt, len, 0, NULL);
}

static bool
spf_set_one_param(const char *what, uint32_t dest_port, uint32_t miid, uint32_t pid,
    const void *data, uint32_t data_len, bool exact_param_size)
{
	uint8_t pkt[256];
	struct spf_buf b;
	struct apm_cmd_header cmd = { 0 };
	struct apm_module_param_data hdr = { miid, pid, exact_param_size ? data_len : spf_align8(data_len), 0 };

	spf_buf_init(&b, pkt, sizeof(pkt));
	spf_buf_put_bytes(&b, &cmd, sizeof(cmd));
	spf_buf_put_bytes(&b, &hdr, sizeof(hdr));
	spf_buf_put_bytes(&b, data, data_len);
	spf_buf_pad8(&b, (uint32_t)sizeof(cmd) + (uint32_t)sizeof(hdr));
	if (b.overflow) {
		return false;
	}
	cmd.payload_size = b.len - (uint32_t)sizeof(cmd);
	memcpy(pkt, &cmd, sizeof(cmd));
	return spf_apm_send_cmd(what, dest_port, APM_CMD_SET_CFG, pkt, b.len);
}

static bool
spf_graph_up(void)
{
	uint8_t pkt[1024];
	uint32_t len;
	struct hakios_gpr_reply rep;
	static const uint32_t sgs[2] = { SPF_SG_PB_STREAM, SPF_SG_PB_DEV };

	/* 1. Map shared PCM ring buffer + OOB command page into APM */
	{
		struct {
			struct apm_cmd_shared_mem_map_regions hdr;
			struct apm_shared_map_region_payload reg;
		} __attribute__((packed)) map = {
			.hdr = { APM_MEMORY_MAP_SHMEM8_4K_POOL, 1, 0 },
			.reg = {
				.shm_addr_lsw = (uint32_t)spf_buf_dsp_addr,
				.shm_addr_msw = (uint32_t)(spf_buf_dsp_addr >> 32),
				.mem_size_bytes = SPF_SHARED_BYTES,
			},
		};

		if (!spf_gpr_cmd("APM SHARED_MEM_MAP", GPR_APM_MODULE_IID, APM_CMD_SHARED_MEM_MAP_REGIONS,
		        &map, sizeof(map), APM_CMD_RSP_SHARED_MEM_MAP_REGIONS, &rep) ||
		    rep.payload_len < sizeof(struct apm_cmd_rsp_shared_mem_map_regions)) {
			return false;
		}
		memcpy(&spf_mem_handle, rep.payload, sizeof(spf_mem_handle));
		spf_mapped = true;
		say("sound-spf: mapped %u KB at DSP %#llx -> handle %#x\n",
		    SPF_SHARED_BYTES / 1024u, spf_buf_dsp_addr, spf_mem_handle);
	}

	/* 2. APM_CMD_GRAPH_OPEN (WR_SH_MEM_EP -> MFC -> PRI_TDM_RX_0) */
	len = spf_build_playback_graph_open(pkt, sizeof(pkt),
	    sound_use_pcm_cnv ? MODULE_ID_PCM_CNV : MODULE_ID_MFC, sound_ep_mod);
	if (!spf_apm_send_cmd("APM GRAPH_OPEN", GPR_APM_MODULE_IID, APM_CMD_GRAPH_OPEN, pkt, len)) {
		return false;
	}
	spf_graph_open = true;

	/* 3. APM_CMD_SET_CFG for PRI_TDM_RX_0 sink (0x6003) + MFC/PCM_CNV (0x6002), one param at a time */
	{
		struct param_id_hw_ep_mf ep_mf = { SPF_RATE, SPF_SLOT_BITS, SPF_CHANNELS, DATA_FORMAT_FIXED_POINT };
		struct param_id_hw_ep_frame_size_factor fsf = { 1 };
		struct param_id_hw_ep_power_mode_cfg pmode = { 0 };
		struct param_id_tdm_intf_cfg tdm_cfg = {
			.lpaif_type = LPAIF_INTF_TYPE_LPAIF,
			.intf_idx = TDM_INTF_TYPE_PRIMARY,
			.sync_src = TDM_SYNC_SRC_INTERNAL,
			.ctrl_data_out_enable = TDM_CTRL_DATA_OE_ENABLE,
			.active_slot_mask = 0x3u,
			.nslots_per_frame = SPF_SLOTS,
			.slot_width = SPF_SLOT_BITS,
			.sync_mode = TDM_SYNC_MODE_SHORT,
			.ctrl_invert_sync_pulse = TDM_SYNC_NORMAL,
			.ctrl_sync_data_delay = TDM_DATA_DELAY_1_BCLK,
			.reserved = 0,
		};

		if (!spf_set_one_param("SET_CFG HW_EP_MF", GPR_APM_MODULE_IID, SPF_IID_TDM_SINK,
		        PARAM_ID_HW_EP_MF_CFG, &ep_mf, sizeof(ep_mf), true) ||
		    !spf_set_one_param("SET_CFG HW_EP_FSF", GPR_APM_MODULE_IID, SPF_IID_TDM_SINK,
		        PARAM_ID_HW_EP_FRAME_SIZE_FACTOR, &fsf, sizeof(fsf), true) ||
		    !spf_set_one_param("SET_CFG HW_EP_PMODE", GPR_APM_MODULE_IID, SPF_IID_TDM_SINK,
		        PARAM_ID_HW_EP_POWER_MODE_CFG, &pmode, sizeof(pmode), true)) {
			return false;
		}
		if (!spf_set_one_param("SET_CFG TDM_INTF", GPR_APM_MODULE_IID, SPF_IID_TDM_SINK,
		        PARAM_ID_TDM_INTF_CFG, &tdm_cfg, sizeof(tdm_cfg), true) &&
		    !spf_set_one_param("SET_CFG TDM_INTF (pad32)", GPR_APM_MODULE_IID, SPF_IID_TDM_SINK,
		        PARAM_ID_TDM_INTF_CFG, &tdm_cfg, sizeof(tdm_cfg), false)) {
			return false;
		}

		if (sound_use_pcm_cnv) {
			struct {
				struct media_format_hdr hdr;
				struct payload_pcm_output_format_cfg pcm;
			} __attribute__((packed)) mf = {
				.hdr = { DATA_FORMAT_FIXED_POINT, MEDIA_FMT_ID_PCM, 18u },
				.pcm = {
					.bit_width = 32,
					.alignment = PCM_LSB_ALIGNED,
					.bits_per_sample = 32,
					.q_factor = 31,
					.endianness = PCM_LITTLE_ENDIAN,
					.interleaved = PCM_DEINTERLEAVED_UNPACKED,
					.reserved = 0,
					.num_channels = SPF_CHANNELS,
					.channel_mapping = { PCM_CHANNEL_FL, PCM_CHANNEL_FR, 0, 0 },
				},
			};

			if (!spf_set_one_param("SET_CFG PCM_CNV", GPR_APM_MODULE_IID, SPF_IID_MFC,
			        PARAM_ID_PCM_OUTPUT_FORMAT_CFG, &mf, 30u, true)) {
				return false;
			}
		} else {
			struct param_id_mfc_media_format_2ch mfc_out = {
				.sample_rate = SPF_RATE,
				.bit_width = 32,
				.num_channels = SPF_CHANNELS,
				.channel_mapping = { PCM_CHANNEL_FL, PCM_CHANNEL_FR },
			};

			if (!spf_set_one_param("SET_CFG MFC_OUT (exact12)", GPR_APM_MODULE_IID, SPF_IID_MFC,
			        PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT, &mfc_out, sizeof(mfc_out), true) &&
			    !spf_set_one_param("SET_CFG MFC_OUT (pad16)", GPR_APM_MODULE_IID, SPF_IID_MFC,
			        PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT, &mfc_out, sizeof(mfc_out), false)) {
				return false;
			}
		}
	}

	/* 4. APM_CMD_SET_CFG (PARAM_ID_MEDIA_FORMAT) on WR_SHARED_MEM_EP */
	{
		struct {
			struct media_format_hdr hdr;
			struct payload_media_fmt_pcm pcm;
		} __attribute__((packed)) mf = {
			.hdr = { DATA_FORMAT_FIXED_POINT, MEDIA_FMT_ID_PCM, 18u },
			.pcm = {
				.sample_rate = SPF_RATE,
				.bit_width = 16,
				.alignment = PCM_LSB_ALIGNED,
				.bits_per_sample = 16,
				.q_factor = 15,
				.endianness = PCM_LITTLE_ENDIAN,
				.num_channels = SPF_CHANNELS,
				.channel_mapping = { PCM_CHANNEL_FL, PCM_CHANNEL_FR, 0, 0 },
			},
		};

		if (!spf_set_one_param("WR_SH_MEM_EP SET_CFG MEDIA_FORMAT", GPR_APM_MODULE_IID,
		        SPF_IID_WR_SHMEM_EP, PARAM_ID_MEDIA_FORMAT, &mf, 30u, true) &&
		    !spf_set_one_param("WR_SH_MEM_EP SET_CFG MEDIA_FORMAT (direct)", SPF_IID_WR_SHMEM_EP,
		        SPF_IID_WR_SHMEM_EP, PARAM_ID_MEDIA_FORMAT, &mf, sizeof(mf), false)) {
			return false;
		}
	}

	/* 5. APM_CMD_GRAPH_PREPARE + APM_CMD_GRAPH_START */
	len = spf_build_sg_list_cmd(pkt, sizeof(pkt), sgs, 2);
	if (len == 0 ||
	    !spf_gpr_cmd("APM GRAPH_PREPARE", GPR_APM_MODULE_IID, APM_CMD_GRAPH_PREPARE, pkt, len, 0, NULL) ||
	    !spf_gpr_cmd("APM GRAPH_START", GPR_APM_MODULE_IID, APM_CMD_GRAPH_START, pkt, len, 0, NULL)) {
		return false;
	}
	spf_graph_started = true;
	say("sound-spf: SPF playback graph STARTED! Post-start TDM check: %s\n",
	    tdm_clock_running() ? "RUNNING (BCLK+WS)" : "BCLK ONLY");
	return true;
}

static void
spf_graph_down(void)
{
	uint8_t pkt[128];
	uint32_t len;
	static const uint32_t sgs[2] = { SPF_SG_PB_STREAM, SPF_SG_PB_DEV };

	if (spf_graph_started) {
		len = spf_build_sg_list_cmd(pkt, sizeof(pkt), sgs, 2);
		if (len != 0) {
			(void)spf_gpr_cmd("APM GRAPH_STOP", GPR_APM_MODULE_IID, APM_CMD_GRAPH_STOP, pkt, len, 0, NULL);
		}
		spf_graph_started = false;
	}
	if (spf_graph_open) {
		len = spf_build_sg_list_cmd(pkt, sizeof(pkt), sgs, 2);
		if (len != 0) {
			(void)spf_gpr_cmd("APM GRAPH_CLOSE", GPR_APM_MODULE_IID, APM_CMD_GRAPH_CLOSE, pkt, len, 0, NULL);
		}
		spf_graph_open = false;
	}
	if (spf_mapped) {
		struct apm_cmd_shared_mem_unmap_regions unmap = { .mem_map_handle = spf_mem_handle };

		(void)spf_gpr_cmd("APM SHARED_MEM_UNMAP", GPR_APM_MODULE_IID, APM_CMD_SHARED_MEM_UNMAP_REGIONS,
		    &unmap, sizeof(unmap), 0, NULL);
		spf_mapped = false;
	}
}

static bool
spf_write_period(unsigned period)
{
	uint64_t addr = spf_buf_dsp_addr + 4096ull * period;
	struct data_cmd_wr_sh_mem_ep_data_buffer_v2 wr_cmd = {
		.data_buf_addr_lsw = (uint32_t)addr,
		.data_buf_addr_msw = (uint32_t)(addr >> 32),
		.data_mem_map_handle = spf_mem_handle,
		.data_buf_size = SPF_PERIOD_BYTES,
		.timestamp_lsw = 0,
		.timestamp_msw = 0,
		.flags = 0,
		.md_buf_addr_lsw = 0,
		.md_buf_addr_msw = 0,
		.md_mem_map_handle = 0,
		.md_buf_size = 0,
	};

	return hakios_adsp_gpr_send(HAKIOS_GPR_PORT_PB_DATA, SPF_IID_WR_SHMEM_EP,
	    SPF_WRITE_TOKEN_BASE | period, DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2,
	    &wr_cmd, sizeof(wr_cmd)) == 0;
}

/* ---- 1 kHz -20 dBFS Test Tone (sound=2 / sound=3) ------------------------------------------ */

static const int16_t spf_tone_1khz[48] = {
	0, 428, 848, 1254, 1638, 1995, 2317, 2600, 2838, 3028, 3165, 3249,
	3277, 3249, 3165, 3028, 2838, 2600, 2317, 1995, 1638, 1254, 848, 428,
	0, -428, -848, -1254, -1638, -1995, -2317, -2600, -2838, -3028, -3165, -3249,
	-3277, -3249, -3165, -3028, -2838, -2600, -2317, -1995, -1638, -1254, -848, -428,
};
static uint32_t spf_tone_pos;

static void
spf_fill_tone(unsigned period, bool silent)
{
	int16_t *dst = (int16_t *)(spf_buf_va + 4096u * period);

	for (unsigned f = 0; f < SPF_PERIOD_FRAMES; f++) {
		int16_t s = silent ? 0 : spf_tone_1khz[spf_tone_pos++ % 48u];

		dst[2 * f] = s;
		dst[2 * f + 1] = s;
	}
	hakios_cache_clean((uintptr_t)dst, (uintptr_t)dst + SPF_PERIOD_BYTES);
}

static bool
spf_play_tone(uint32_t ms, bool with_amps)
{
	uint64_t t0, last_health;
	uint32_t sent = 0, done0 = spf_written_done;
	bool ok = true, finished = false, checked_sd0 = false;

	spf_returned_mask = 0;
	spf_tone_pos = 0;
	for (unsigned p = 0; p < SPF_PERIODS; p++) {
		spf_fill_tone(p, false);
	}
	t0 = last_health = now_us();
	for (unsigned p = 0; p < SPF_PERIODS; p++) {
		if (!spf_write_period(p)) {
			say("sound-spf: period %u initial write failed\n", p);
			return false;
		}
		sent++;
	}
	for (;;) {
		uint32_t back = spf_returned_mask;
		uint64_t now = now_us();

		if (!checked_sd0 && now - t0 >= 300000ull) {
			uint32_t sd0_ch = 0, sd0_ones = 0, sd1_ch = 0, sd1_ones = 0;

			checked_sd0 = true;
			tdm_pin_activity(tdm_pin_cfg[2].pin, tdm_pin_cfg[2].label, &sd0_ch, &sd0_ones);
			tdm_pin_activity(tdm_pin_cfg[3].pin, tdm_pin_cfg[3].label, &sd1_ch, &sd1_ones);
			say("sound-spf: mid-tone TDM data check: SD0=%s (%u) SD1=%s (%u)\n",
			    sd0_ch > 10 ? "LIVE" : "FLAT", sd0_ch, sd1_ch > 10 ? "LIVE" : "FLAT", sd1_ch);
			if (with_amps) {
				hakios_speaker_cs35l43_log_levels("mid-tone");
			}
		}

		if (back != 0) {
			OSBitAndAtomic(~back, &spf_returned_mask);
			for (unsigned p = 0; p < SPF_PERIODS; p++) {
				if ((back & (1u << p)) == 0 || finished) {
					continue;
				}
				spf_fill_tone(p, false);
				if (!spf_write_period(p)) {
					ok = false;
					finished = true;
					break;
				}
				sent++;
			}
		}
		if (!finished && (now - t0 >= (uint64_t)ms * 1000ull || spf_stopping)) {
			finished = true;
		}
		if (finished && (spf_written_done - done0) >= sent) {
			break;
		}
		if (now - t0 > (uint64_t)ms * 1000ull + 2000000ull) {
			say("sound-spf: DSP drain timeout (%u of %u periods returned)\n", spf_written_done - done0, sent);
			ok = false;
			break;
		}
		if (with_amps && now - last_health >= 200000ull) {
			last_health = now;
			if (!hakios_speaker_cs35l43_healthy()) {
				ok = false;
				finished = true;
			}
		}
		sleep_ms(2);
	}
	say("sound-spf: tone done: sent=%u returned=%u errors=%u (%s)\n",
	    sent, spf_written_done - done0, spf_write_errors, with_amps ? "amps active" : "amps muted");
	return ok;
}

/* ---- sound=4: Darwin /dev/hakios-audio Sink + guard.c + CS35L43 Watcher -------------------- */

#define SPF_RING_FRAMES                 32768u
#define SPF_SILENCE_THRESH              8u
#define SPF_QUIET_OFF_US                15000000ull     /* keep amps awake 15 s between UI sounds */

static int16_t spf_ring[SPF_RING_FRAMES * 2u];
static volatile uint32_t spf_ring_head, spf_ring_tail;
static volatile uint64_t spf_last_sound_us;
static volatile bool spf_feeder_runs, spf_watcher_runs, spf_cut_off;

static uint32_t
spf_darwin_sink(const int16_t *frames, uint32_t count)
{
	uint32_t head = spf_ring_head;
	uint32_t room = SPF_RING_FRAMES - (head - spf_ring_tail);
	uint32_t taken = count < room ? count : room;
	bool audible = false;

	for (uint32_t i = 0; i < taken; i++) {
		int16_t l = frames[2u * i], r = frames[2u * i + 1u];
		uint32_t al = (uint32_t)(l < 0 ? -(int32_t)l : l);
		uint32_t ar = (uint32_t)(r < 0 ? -(int32_t)r : r);

		spf_ring[2u * ((head + i) % SPF_RING_FRAMES)] = l;
		spf_ring[2u * ((head + i) % SPF_RING_FRAMES) + 1u] = r;
		audible |= (al > SPF_SILENCE_THRESH || ar > SPF_SILENCE_THRESH);
	}
	OSMemoryBarrier();
	spf_ring_head = head + taken;
	if (audible) {
		spf_last_sound_us = now_us();
	}
	return taken;
}

static void
spf_fill_darwin_period(unsigned period)
{
	int16_t *dst = (int16_t *)(spf_buf_va + 4096u * period);
	uint32_t tail = spf_ring_tail;
	uint32_t avail = spf_ring_head - tail;
	uint32_t n = avail < SPF_PERIOD_FRAMES ? avail : SPF_PERIOD_FRAMES;
	uint32_t kept = spf_cut_off ? 0 : n;

	OSMemoryBarrier();
	for (uint32_t i = 0; i < kept; i++) {
		dst[2u * i] = spf_ring[2u * ((tail + i) % SPF_RING_FRAMES)];
		dst[2u * i + 1u] = spf_ring[2u * ((tail + i) % SPF_RING_FRAMES) + 1u];
	}
	bzero(dst + 2u * kept, (SPF_PERIOD_FRAMES - kept) * HAKIOS_AUDIO_FRAME);
	OSMemoryBarrier();
	spf_ring_tail = tail + n;

	/* Route EVERY period through board/guard.c speaker protection. */
	hakios_guard_process(dst, SPF_PERIOD_FRAMES);
	OSMemoryBarrier();
	if (kept != 0 && spf_cut_off) {
		bzero(dst, SPF_PERIOD_BYTES);
		kept = 0;
	}
	if (kept != 0 && hakios_audio_recording_fed()) {
		hakios_audio_record_fed(dst, kept);
	}
	hakios_cache_clean((uintptr_t)dst, (uintptr_t)dst + SPF_PERIOD_BYTES);
}

static void
spf_feeder_thread(__unused void *param, __unused wait_result_t result)
{
	uint32_t unsent = 0;

	thread_set_thread_name(current_thread(), "hakios-sound-spf-feeder");
	spf_returned_mask = 0;
	for (unsigned p = 0; p < SPF_PERIODS; p++) {
		spf_fill_darwin_period(p);
		if (!spf_write_period(p)) {
			unsent |= (1u << p);
		}
	}
	while (!spf_stopping) {
		uint32_t back = spf_returned_mask, due;

		if (back != 0) {
			OSBitAndAtomic(~back, &spf_returned_mask);
		}
		due = (back | unsent) & ((1u << SPF_PERIODS) - 1u);
		if (due != 0) {
			for (unsigned p = 0; p < SPF_PERIODS; p++) {
				if (due & (1u << p)) {
					spf_fill_darwin_period(p);
					if (spf_write_period(p)) {
						unsent &= ~(1u << p);
					} else {
						unsent |= (1u << p);
					}
				}
			}
			if (unsent == 0 && spf_returned_mask != 0) {
				continue;
			}
		}
		uint64_t deadline;
		clock_interval_to_deadline(2, NSEC_PER_MSEC, &deadline);
		assert_wait_deadline((event_t)&spf_returned_mask, THREAD_UNINT, deadline);
		if (spf_returned_mask != 0 || spf_stopping) {
			clear_wait(current_thread(), THREAD_AWAKENED);
		} else {
			thread_block(THREAD_CONTINUE_NULL);
		}
	}
	spf_feeder_runs = false;
	thread_terminate(current_thread());
}

static void
spf_guard_set_level(uint32_t lvl_below)
{
	hakios_guard_attenuation(lvl_below < sound_guard_as ? lvl_below : sound_guard_as);
}

static void
spf_watch_loop(void)
{
	bool amps_on = false, given_up = false, muted = false;
	uint64_t last_health = 0;
	uint32_t vol_gen = 0, extra_below = 0;

	spf_guard_set_level(sound_below);
	while (!spf_stopping) {
		uint64_t now = now_us();
		uint32_t extra_now = 0, gen_now = 0;
		bool muted_now = false;
		if (hakios_audio_volume(&extra_now, &muted_now, &gen_now) && gen_now != vol_gen) {
			vol_gen = gen_now;
			extra_below = extra_now;
			muted = muted_now;
			if (muted) {
				hakios_guard_attenuation(HAKIOS_GUARD_SILENT);
				if (amps_on) {
					hakios_speaker_cs35l43_standby();
					amps_on = false;
				}
			} else if (amps_on && !hakios_speaker_cs35l43_volume(sound_below + extra_below, 1)) {
				spf_cut_off = true;
				hakios_guard_attenuation(HAKIOS_GUARD_SILENT);
				amps_on = false;
				given_up = true;
			} else if (!given_up) {
				spf_guard_set_level(sound_below + extra_below);
			}
		}
		if (!amps_on && !given_up && !muted) {
			if (!hakios_speaker_cs35l43_start() ||
			    !hakios_speaker_cs35l43_volume(sound_below + extra_below, 1)) {
				say("sound-spf: CS35L43 start failed; switching to silence\n");
				spf_cut_off = true;
				hakios_guard_attenuation(HAKIOS_GUARD_SILENT);
				given_up = true;
			} else {
				amps_on = true;
				last_health = now_us();
				say("sound-spf: CS35L43 amps UP (below=%u = -%u.%03u dB)\n",
				    sound_below + extra_below, (sound_below + extra_below) / 8u,
				    ((sound_below + extra_below) % 8u) * 125u);
			}
		} else if (amps_on && now - last_health >= 200000ull) {
			last_health = now;
			if (!hakios_speaker_cs35l43_healthy()) {
				spf_cut_off = true;
				hakios_guard_attenuation(HAKIOS_GUARD_SILENT);
				amps_on = false;
				given_up = true;
			}
		}
		sleep_ms(20);
	}
	hakios_guard_attenuation(HAKIOS_GUARD_SILENT);
	spf_watcher_runs = false;
}

/* ---- Top-Level Lifecycle (hakios_sound_spf_dsp_up / down / quiesce) ------------------------ */

static bool spf_running, spf_taken_down;

static void
spf_take_down(void)
{
	spf_stopping = true;
	thread_wakeup((event_t)&spf_returned_mask);
	if (sound_level >= 4) {
		hakios_audio_set_sink("nothing", NULL);
	}
	for (unsigned ms = 0; ms < 3000 && (spf_feeder_runs || spf_watcher_runs); ms++) {
		sleep_ms(1);
	}
	lck_mtx_lock(&spf_sound_lock);
	if (spf_running && !spf_taken_down) {
		spf_taken_down = true;
		hakios_speaker_cs35l43_stop();
		spf_graph_down();
		spf_clocks_off();
		tdm_pins_off();
		lck_mtx_lock(&hakios_smmu_lock);
		spf_shared_put(0);
		lck_mtx_unlock(&hakios_smmu_lock);
		hakios_adsp_gpr_unregister(HAKIOS_GPR_PORT_PB_DATA);
		say("sound-spf: stopped and restored cleanly\n");
	}
	lck_mtx_unlock(&spf_sound_lock);
}

static void
spf_sound_thread(__unused void *param, __unused wait_result_t result)
{
	bool ok = false;

	lck_mtx_lock(&spf_sound_lock);
	if (spf_taken_down || !hakios_adsp_gpr_ready()) {
		say("sound-spf: ADSP GPR not ready; aborting\n");
		lck_mtx_unlock(&spf_sound_lock);
		thread_terminate(current_thread());
	}
	say("sound-spf: starting level=%u (sound_below=%u = -%u.%03u dB)\n",
	    sound_level, sound_below, sound_below / 8u, (sound_below % 8u) * 125u);

	if (sound_level >= 2) {
		lck_mtx_lock(&hakios_smmu_lock);
		ok = spf_shared_get(0);
		lck_mtx_unlock(&hakios_smmu_lock);
		if (!ok) {
			goto out;
		}
		ok = false;
		if (hakios_adsp_gpr_register(HAKIOS_GPR_PORT_PB_DATA, spf_pb_data_rx, NULL) != 0) {
			say("sound-spf: GPR RX callback registration failed\n");
			goto out;
		}
	}

	tdm_pins_on();
	if (!spf_clocks_on()) {
		goto out;
	}
	sleep_ms(20);
	say("sound-spf: PRI_TDM clock check: %s\n", tdm_clock_running() ? "RUNNING" : "NO TOGGLE");
	if (sound_level == 1) {
		for (uint32_t ms = 0; ms < sound_secs * 1000u && !spf_stopping; ms += 10) {
			sleep_ms(10);
		}
		ok = true;
		goto out;
	}
	if (!spf_graph_up()) {
		goto out;
	}
	if (sound_level == 4) {
		thread_t feeder;

		if (spf_stopping) {
			goto out;
		}
		/* Prepare dual CS35L43 amps once while PRI_TDM clock is live so wake-up takes ~5 ms. */
		if (!hakios_speaker_cs35l43_prepare()) {
			say("sound-spf: CS35L43 prepare failed; continuing silent\n");
			spf_cut_off = true;
		}
		spf_feeder_runs = true;
		if (kernel_thread_start_priority(spf_feeder_thread, NULL, 95 /* MAXPRI_KERNEL */, &feeder) != KERN_SUCCESS) {
			spf_feeder_runs = false;
			goto out;
		}
		thread_deallocate(feeder);
		spf_watcher_runs = true;
		hakios_audio_set_sink("Xiaomi 17 CS35L43 (AudioReach SPF, board/sound_spf.c)", spf_darwin_sink);
		lck_mtx_unlock(&spf_sound_lock);
		spf_watch_loop();
		thread_terminate(current_thread());
	}
	if (sound_level >= 3) {
		if (!hakios_speaker_cs35l43_prepare() || !hakios_speaker_cs35l43_start() ||
		    !hakios_speaker_cs35l43_volume(sound_below, 50)) {
			goto out;
		}
	}
	ok = spf_play_tone(sound_secs * 1000u, sound_level >= 3);
out:
	lck_mtx_unlock(&spf_sound_lock);
	spf_take_down();
	say("sound-spf: level %u %s (last=%s)\n", sound_level, ok ? "DONE" : "FAILED", last_op);
	thread_terminate(current_thread());
}

void
hakios_sound_spf_dsp_up(void)
{
	thread_t thread;
	const struct hakios_board *b = hakios_board();

	if (!PE_parse_boot_argn("sound", &sound_level, sizeof(sound_level)) || sound_level == 0) {
		return;
	}
	if (b == NULL || b->pins.tlmm == 0 || b->smmu.apps == 0) {
		say("sound-spf: disabled: board TLMM/SMMU missing\n");
		sound_level = 0;
		return;
	}
	tlmm_blk.phys = b->pins.tlmm;
	smmu_glb.phys = b->smmu.apps;
	if (sound_level > 4) {
		sound_level = 4;
	}
	PE_parse_boot_argn("sound_secs", &sound_secs, sizeof(sound_secs));
	PE_parse_boot_argn("sound_below", &sound_below, sizeof(sound_below));
	if (sound_below > HAKIOS_AUDIO_BELOW_MOST) {
		sound_below = HAKIOS_AUDIO_BELOW_MOST;
	}
	PE_parse_boot_argn("sound_pause", &sound_pause_ms, sizeof(sound_pause_ms));
	PE_parse_boot_argn("sound_guard_as", &sound_guard_as, sizeof(sound_guard_as));
	PE_parse_boot_argn("sound_gain", &sound_gain, sizeof(sound_gain));
	if (sound_gain > HAKIOS_GUARD_MAX_GAIN) {
		sound_gain = HAKIOS_GUARD_MAX_GAIN;
	}
	PE_parse_boot_argn("sound_ep_mod", &sound_ep_mod, sizeof(sound_ep_mod));
	PE_parse_boot_argn("sound_use_pcm_cnv", &sound_use_pcm_cnv, sizeof(sound_use_pcm_cnv));
	hakios_guard_configure(false, sound_gain); /* HaloDSP handles stock speaker EQ & excursion protection */
	if (sound_level >= 2 && sound_level <= 3 && sound_secs > 3) {
		sound_secs = 3;
	}
	spf_running = true;
	spf_taken_down = false;
	spf_stopping = false;
	if (kernel_thread_start(spf_sound_thread, NULL, &thread) != KERN_SUCCESS) {
		spf_running = false;
		return;
	}
	thread_deallocate(thread);
}

void
hakios_sound_spf_dsp_down(void)
{
	if (spf_running) {
		spf_take_down();
	}
}

void
hakios_sound_spf_quiesce(void)
{
	hakios_speaker_cs35l43_quiesce();
}
