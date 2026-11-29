/*
 * SM8850 WCD939x Microphone Capture Driver over VA SoundWire Master v2.0 + AudioReach SPF GPR.
 *
 * Verified from Xiaomi 17 (pudding) live device tree (phone.dts), live Android regmap dump
 * (wcd939x_tx_regmap.txt), mixer_paths_canoe_mtp.xml, and resourcemanager_canoe_mtp.xml:
 *   - tx_macro:          0x06ae0000 (no child tx_swr_master on SM8850!)
 *   - va_macro:          0x07660000
 *   - va_swr_master:     0x07630000 (swr2, SWRM v2.0 = 0x02000000; NO HCTL reg;
 *                        interrupts shifted to 0x5000 status / 0x5004 cpu_en / 0x5008 clear!)
 *   - lpi_pinctrl:       0x07760000 (23 pins, stride 0x1000; per-pin slew at bit 11!)
 *   - VA/TX SWR pins:    LPI GPIOs 0 (CLK), 1 (DATA0), 2 (DATA1), 14 (DATA2)
 *                        (func1, 4 mA, per-pin slew=1, CLK bias-disable, DATA bias-bus-hold)
 *   - WCD939x reset:     TLMM GPIO 161 (active-high, 16 mA)
 *   - WCD939x TX slave:  48-bit SoundWire dev ID 0x000e01170223 (DIGITAL_CHIP_ID2 0x3403 == 0x0e)
 *   - Primary mic path:  bot-main-mic (mixer_paths_canoe_mtp.xml): AMIC1 -> ADC2 (gain 6) ->
 *                        SWRM_TX1_CH3 -> TX DEC2 (SWR_MIC2) -> CODEC_DMA-LPAIF_RXTX-TX-3 (48kHz S16_LE mono)
 *   - AudioReach GPR:    PRM votes (LPASS_CORE + DCODEC) + 19.2 MHz clocks (0x30c/0x30d/0x307);
 *                        APM capture graph: CODEC_DMA_SOURCE (0x5001) -> PCM_CNV (0x5002) ->
 *                        RD_SHARED_MEM_EP (0x5003), streaming into /dev/hakios-mic for Darwin CoreAudio.
 *
 * Boot-args:
 *   mic=1        PRM clocks/votes -> read-only survey of tx_macro, va_macro, va_swr_master,
 *                LPI pins 0/1/2/14, TLMM GPIO 161 -> release clocks/votes
 *   mic=2        release WCD939x reset GPIO 161 + SWRM v2.0 init + enumerate 0x000e01170223
 *                + read DIGITAL_CHIP_ID0..3 & live regmap comparison -> cleanly undo all
 *   mic=3        full bot-main-mic + AudioReach GPR capture -> 1 s RMS/peak/dBFS report for mic_secs
 *   mic=4        expose /dev/hakios-mic (48 kHz mono S16_LE) for Darwin HakiosAudio.driver "Codec"
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/OSAtomic.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/board/audio.h>
#include <sys/board/spf_gpr.h>

#include "kernel.h"
#include "cache.h"
#include "board.h"
#include "log.h"
#include "time.h"

static LCK_GRP_DECLARE(wcd_mic_lck_grp, "hakios-mic-wcd939x");
static LCK_MTX_DECLARE(wcd_mic_lock, &wcd_mic_lck_grp);

HAKIOS_DEFINE_SAY(true)

#define HAKIOS_MMIO_EXACT
#include "mmio.h"

/* ---- SM8850 LPASS Hardware Map (verified from phone.dts) ----------------------------------- */

#define SM8850_TX_MACRO_PHYS            0x06ae0000u
#define SM8850_VA_MACRO_PHYS            0x07660000u
#define SM8850_VA_SWR_PHYS              0x07630000u
#define SM8850_VA_SWR_SIZE              0x6000u         /* covers SWRM v2.0 IRQ regs at 0x5000..0x500c */
#define SM8850_LPI_PHYS                 0x07760000u
#define SM8850_LPI_SIZE                 0x10000u
#define SM8850_WCD939X_RESET_GPIO       161u

/* LPI pinctrl v2 per-pin register bits (stride 0x1000) */
#define LPI_PIN_PULL_NONE               0u
#define LPI_PIN_PULL_KEEPER             2u
#define LPI_PIN_FUNC(f)                 (((uint32_t)(f) & 0xfu) << 2)
#define LPI_PIN_DRV_4MA                 (1u << 6)
#define LPI_PIN_SLEW_SHIFT              11u
#define LPI_PIN_SLEW_MASK               (3u << LPI_PIN_SLEW_SHIFT)
#define LPI_PIN_SLEW_1                  (1u << LPI_PIN_SLEW_SHIFT)
#define LPI_PIN_CFG_MASK                (0x3ffu | LPI_PIN_SLEW_MASK)

/* TX & VA macro clock/decimator offsets */
#define MACRO_MCLK_CONTROL              0x000u
#define MACRO_FS_CNT_CONTROL            0x004u
#define MACRO_SWR_CONTROL               0x008u
#define MACRO_TOP_CFG0                  0x080u
#define MACRO_SWR_CTRL                  0x088u
#define MACRO_FREQ_MCLK                 0x090u
#define TX_SWR_AMIC0_CTL                0x0d0u
#define TX_ADC_MUX2_CFG0                0x110u
#define TX_ADC_MUX2_CFG1                0x114u
#define TX2_PATH_CTL                    0x500u
#define TX2_PATH_CFG0                   0x504u
#define TX2_VOL_CTL                     0x50cu
#define TX2_PATH_SEC2                   0x518u

/* Qualcomm SoundWire Master v2.0 register offsets (Linux drivers/soundwire/qcom.c) */
#define SWRM_COMP_HW_VERSION            0x0000u
#define SWRM_COMP_CFG                   0x0004u
#define SWRM_COMP_SW_RESET              0x0008u
#define SWRM_COMP_STATUS                0x0014u
#define SWRM_LINK_MANAGER_EE            0x0018u
#define SWRM_EE_CPU                     1u
#define SWRM_COMP_PARAMS                0x0100u
#define SWRM_COMP_MASTER_ID             0x0104u
#define SWRM_V1_INTERRUPT_STATUS        0x0200u
#define SWRM_V1_INTERRUPT_EN            0x0204u
#define SWRM_V1_INTERRUPT_CLEAR         0x0208u
#define SWRM_V1_CPU1_INTERRUPT_EN       0x0210u
#define SWRM_CMD_FIFO_WR_CMD            0x0300u
#define SWRM_CMD_FIFO_RD_CMD            0x0304u
#define SWRM_CMD_FIFO_STATUS            0x030cu
#define SWRM_CMD_FIFO_CFG               0x0314u
#define SWRM_CMD_FIFO_RD_FIFO           0x0318u
#define SWRM_ENUMERATOR_CFG             0x0500u
#define SWRM_ENUMERATOR_STATUS          0x0504u
#define SWRM_ENUMERATOR_SLV_ID_1(m)     (0x0530u + 8u * (m))
#define SWRM_ENUMERATOR_SLV_ID_2(m)     (0x0534u + 8u * (m))
#define SWRM_MCP_FRAME_CTRL_BANK(m)     (0x101cu + 0x40u * (m))
#define SWRM_DP_PORT_CTRL_BANK(n, m)    (0x1024u + 0x100u * (n) + 0x40u * (m))
#define SWRM_DP_PORT_CTRL_2_BANK(n, m)  (0x1028u + 0x100u * (n) + 0x40u * (m))
#define SWRM_DP_PORT_HCTRL_BANK(n, m)   (0x1034u + 0x100u * (n) + 0x40u * (m))
#define SWRM_DP_SAMPLECTRL2_BANK(n, m)  (0x103cu + 0x100u * (n) + 0x40u * (m))
#define SWRM_MCP_BUS_CTRL               0x1044u
#define SWRM_MCP_CFG                    0x1048u
#define SWRM_MCP_STATUS                 0x104cu
#define SWRM_MCP_SLV_STATUS             0x1090u
#define SWRM_V2_0_INTERRUPT_STATUS      0x5000u
#define SWRM_V2_0_INTERRUPT_CPU_EN      0x5004u
#define SWRM_V2_0_INTERRUPT_CLEAR       0x5008u
#define SWRM_V2_0_CMD_FIFO_WR_CMD       0x5020u
#define SWRM_V2_0_CMD_FIFO_RD_CMD       0x5024u
#define SWRM_V2_0_CMD_FIFO_RD_FIFO      0x5040u
#define SWRM_V2_0_CMD_FIFO_STATUS       0x5050u
#define SWRM_V2_0_CLK_CTRL              0x5060u
#define SWRM_V2_0_CLK_CTRL_CLK_START    1u
#define SWRM_V2_0_LINK_STATUS           0x5064u

#define SWRM_VERSION_2_0_0              0x02000000u
#define SWRM_INTERRUPT_MASK_DEFAULT     0x1fdfdu
#define SWR_BUS_HZ                      9600000u
#define SWR_ROWS                        50u
#define SWR_COLUMNS                     2u
#define SWR_FRAME_SYNC_HZ               4000u

/* WCD939x TX SoundWire slave (verified from phone.dts + wcd939x_tx_regmap.txt) */
#define WCD939X_TX_SLAVE_ID             0x000e01170223ull
#define WCD939X_CHIP_ID2_EXPECTED       0x0eu
#define WCD939X_ANA_BIAS                0x3001u /* live dump: 0x80 */
#define WCD939X_ANA_TX_CH1              0x300eu /* live dump: 0x26 */
#define WCD939X_ANA_TX_CH2              0x300fu /* live dump: 0x06 */
#define WCD939X_ANA_MICB1               0x3022u /* live dump: 0x23 (2750 mV) */
#define WCD939X_ANA_MICB2               0x3023u /* live dump: 0x23 */
#define WCD939X_ANA_MICB3               0x3025u /* live dump: 0x23 */
#define WCD939X_ANA_MICB4               0x3026u /* live dump: 0x23 */
#define WCD939X_BIAS_VBG_FINE_ADJ       0x3029u /* live dump: 0xa5 */
#define WCD939X_MICB1_TEST_CTL_1        0x306bu /* live dump: 0xfa */
#define WCD939X_MICB1_TEST_CTL_2        0x306cu
#define WCD939X_SLEEP_CTL               0x3103u /* live dump: 0x18 */
#define WCD939X_DIGITAL_CHIP_ID0        0x3401u /* live dump: 0x00 */
#define WCD939X_DIGITAL_CHIP_ID1        0x3402u /* live dump: 0x01 */
#define WCD939X_DIGITAL_CHIP_ID2        0x3403u /* live dump: 0x0e */
#define WCD939X_DIGITAL_CHIP_ID3        0x3404u /* live dump: 0x01 */
#define WCD939X_SWR_TX_CLK_RATE         0x3405u
#define WCD939X_CDC_ANA_CLK_CTL         0x3408u
#define WCD939X_CDC_DIG_CLK_CTL         0x3409u /* live dump: 0xf0 */
#define WCD939X_CDC_TX_ANA_MODE_0_1     0x3410u
#define WCD939X_CDC_ANA_TX_CLK_CTL      0x3417u /* live dump: 0x1e */
#define WCD939X_CDC_REQ_CTL             0x3457u /* live dump: 0x01 */
#define WCD939X_CDC_DMIC_CTL            0x345bu /* live dump: 0x06 */
#define WCD939X_TX_REQ_FB_CTL_0         0x34d0u /* live dump: 0x88 */

#define SWRS_SCP_INT_STATUS_MASK_1      0x0041u
#define SWRS_SCP_CONTROL                0x0044u
#define SWRS_SCP_DEVICE_ID_0            0x0050u
#define SWRS_SCP_DEVICE_ID_1            0x0051u
#define SWRS_SCP_FRAME_CTRL_BANK(m)     (0x0060u + 0x10u * (m))
#define SWRS_SCP_HOST_CLK_DIV2_BANK(m)  (0x00e0u + 0x10u * (m))
#define SWRS_DP_CH_EN_BANK(n, m)        (0x0120u + 0x100u * (n) + 0x10u * (m))
#define SWRS_DP_SMP_CTRL1_BANK(n, m)    (0x0122u + 0x100u * (n) + 0x10u * (m))
#define SWRS_DP_SMP_CTRL2_BANK(n, m)    (0x0123u + 0x100u * (n) + 0x10u * (m))
#define SWRS_DP_OFF_CTRL1_BANK(n, m)    (0x0124u + 0x100u * (n) + 0x10u * (m))
#define SWRS_DP_OFF_CTRL2_BANK(n, m)    (0x0125u + 0x100u * (n) + 0x10u * (m))
#define SWRS_DP_LANE_CTRL_BANK(n, m)    (0x0128u + 0x100u * (n) + 0x10u * (m))

/* AudioReach Capture Graph IDs & Ring Layout */
#define CAP_SG_DEV                      0x4011u
#define CAP_SG_STREAM                   0x4012u
#define CAP_CONT_DEV                    0x5011u
#define CAP_CONT_STREAM                 0x5012u
#define CAP_IID_CODEC_DMA_SRC           0x6011u
#define CAP_IID_PCM_CNV                 0x6012u
#define CAP_IID_RD_SHMEM_EP             0x6013u

#define CAP_RATE                        48000u
#define CAP_PERIODS                     8u
#define CAP_PERIOD_FRAMES               960u    /* 20 ms mono */
#define CAP_PERIOD_BYTES                (CAP_PERIOD_FRAMES * 2u)
#define CAP_READ_TOKEN_BASE             0x90000000u
#define CAP_GPR_TIMEOUT_MS              1000u

#define MIC_RING_FRAMES                 16384u
#define MIC_RING_KEEP                   1920u   /* 40 ms */
#define MIC_RING_MOST                   4800u   /* 100 ms */

/* ---- MMIO Blocks & Driver State ------------------------------------------------------------ */

struct mic_block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static struct mic_block blk_tx_macro = { "tx_macro", SM8850_TX_MACRO_PHYS, 0x1000u, 0 };
static struct mic_block blk_va_macro = { "va_macro", SM8850_VA_MACRO_PHYS, 0x1000u, 0 };
static struct mic_block blk_va_swr   = { "va_swr_master", SM8850_VA_SWR_PHYS, SM8850_VA_SWR_SIZE, 0 };
static struct mic_block blk_lpi      = { "lpi_pinctrl", SM8850_LPI_PHYS, SM8850_LPI_SIZE, 0 };
static struct mic_block blk_tlmm     = { "tlmm", 0, 0x100000u, 0 };

static const uint8_t swr_va_pins[4] = { 0, 1, 2, 14 };  /* CLK, DATA0, DATA1, DATA2 */
static unsigned codec_reset_gpio = SM8850_WCD939X_RESET_GPIO;

static uint32_t mic_level;
static uint32_t mic_secs = 10;
static uint32_t mic_lpaif = LPAIF_INTF_TYPE_LPAIF_RXTX;
static uint32_t mic_intf = CODEC_DMA_INTF_IDX_TX_3;
static uint32_t mic_mask = 0x4u;
static uint32_t mic_direct;
static bool mic_running, mic_broken, swrm_is_v2;
static volatile bool mic_stopping;
static char mic_last_op[96] = "idle";

static uint32_t
mb_rd(struct mic_block *b, uint32_t off)
{
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	return rd(b->base + off);
}

static bool
mb_wr_check(struct mic_block *b, const char *name, uint32_t off, uint32_t val, uint32_t mask)
{
	uint32_t back;

	if (mic_broken) {
		return false;
	}
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	snprintf(mic_last_op, sizeof(mic_last_op), "%s %s (%#x) <- %#x", b->name, name, b->phys + off, val);
	wr(b->base + off, val);
	back = rd(b->base + off);
	if (mask != 0 && (back & mask) != (val & mask)) {
		say("mic-wcd939x: %s %s (%#x) wrote %#x read %#x (mask %#x): STOPPING\n",
		    b->name, name, b->phys + off, val, back, mask);
		mic_broken = true;
		return false;
	}
	return true;
}

static bool
mb_bits(struct mic_block *b, const char *name, uint32_t off, uint32_t mask, uint32_t val)
{
	uint32_t cur = mb_rd(b, off);

	return mb_wr_check(b, name, off, (cur & ~mask) | (val & mask), mask);
}

/* ---- GPR PRM Clocks & Votes ---------------------------------------------------------------- */

static bool prm_lpass_on, prm_dcodec_on, prm_tx_core_on, prm_tx_npl_on, prm_va_core_on, prm_va_npl_on, prm_rx_tx_on;

static bool
cap_gpr_cmd(const char *what, uint32_t dest_port, uint32_t opcode, const void *payload,
    uint32_t payload_len, uint32_t expected_rsp, struct hakios_gpr_reply *out_reply)
{
	struct hakios_gpr_reply local;
	struct hakios_gpr_reply *rep = out_reply != NULL ? out_reply : &local;
	int err;

	snprintf(mic_last_op, sizeof(mic_last_op), "GPR %s (op=%#x)", what, opcode);
	err = hakios_adsp_gpr_call(HAKIOS_GPR_PORT_CAP_CTRL, dest_port, 0, opcode,
	    payload, payload_len, CAP_GPR_TIMEOUT_MS, rep);
	if (err != 0) {
		say("mic-wcd939x: %s failed (err=%d)\n", what, err);
		return false;
	}
	if (rep->hdr.opcode == GPR_BASIC_RSP_RESULT && rep->payload_len >= sizeof(struct hakios_gpr_basic_rsp)) {
		struct hakios_gpr_basic_rsp br;

		memcpy(&br, rep->payload, sizeof(br));
		if (br.status != 0) {
			say("mic-wcd939x: %s REFUSED: %s (%#x, rsp_op=%#x)\n",
			    what, hakios_ar_status_name(br.status), br.status, br.opcode);
			return false;
		}
		if (expected_rsp != 0 && expected_rsp != GPR_BASIC_RSP_RESULT) {
			say("mic-wcd939x: %s got BASIC_RSP_RESULT instead of %#x\n", what, expected_rsp);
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
				say("mic-wcd939x: %s PRM_RSP error: %s (%#x, len=%u w0=%#x w1=%#x)\n",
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
		say("mic-wcd939x: %s unexpected reply opcode %#x (len=%u w0=%#x w1=%#x)\n",
		    what, rep->hdr.opcode, rep->payload_len, w0, w1);
	}
	return false;
}

static bool
cap_prm_core(uint32_t core_id, bool enable)
{
	struct prm_cmd_hw_core_req req = {
		.cmd_hdr = {
			.payload_address_lsw = 0,
			.payload_address_msw = 0,
			.mem_map_handle = 0,
			.payload_size = sizeof(struct prm_cmd_hw_core_req) - sizeof(struct apm_cmd_header),
		},
		.param_data = { GPR_PRM_MODULE_IID, PARAM_ID_RSC_HW_CORE, sizeof(uint32_t), 0 },
		.hw_clk_id = core_id,
	};

	return cap_gpr_cmd(enable ? "PRM core on" : "PRM core off", GPR_PRM_MODULE_IID,
	    enable ? PRM_CMD_REQUEST_HW_RSC : PRM_CMD_RELEASE_HW_RSC, &req, sizeof(req),
	    enable ? PRM_CMD_RSP_REQUEST_HW_RSC : PRM_CMD_RSP_RELEASE_HW_RSC, NULL);
}

static bool
cap_prm_clk(uint32_t clk_id, bool enable)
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
				GPR_PRM_MODULE_IID, PARAM_ID_RSC_AUDIO_HW_CLK,
				sizeof(uint32_t) + sizeof(struct prm_audio_hw_clk_cfg), 0
			},
			.num_clock_id = 1,
			.clk = {
				.clock_id = clk_id,
				.clock_freq = 19200000u,
				.clock_attri = LPASS_CLK_ATTR_COUPLE_NO,
				.clock_root = LPASS_CLK_ROOT_DEFAULT,
			},
		};

		return cap_gpr_cmd("PRM mclk on", GPR_PRM_MODULE_IID,
		    PRM_CMD_REQUEST_HW_RSC, &req, sizeof(req),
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
			GPR_PRM_MODULE_IID, PARAM_ID_RSC_AUDIO_HW_CLK,
			sizeof(uint32_t) + sizeof(struct prm_audio_hw_clk_rel_cfg), 0
		},
		.num_clock_id = 1,
		.clk = { .clock_id = clk_id },
	};

	return cap_gpr_cmd("PRM mclk off", GPR_PRM_MODULE_IID,
	    PRM_CMD_RELEASE_HW_RSC, &rel, sizeof(rel),
	    PRM_CMD_RSP_RELEASE_HW_RSC, NULL);
}

static bool
lpass_clocks_on(void)
{
	if (!cap_prm_core(PRM_LPASS_HW_CORE_ID_LPASS, true)) {
		return false;
	}
	prm_lpass_on = true;
	if (!cap_prm_core(PRM_LPASS_HW_CORE_ID_DCODEC, true)) {
		return false;
	}
	prm_dcodec_on = true;
	if (!cap_prm_clk(LPASS_CLK_ID_VA_CORE_MCLK, true)) {
		return false;
	}
	prm_va_core_on = true;
	if (!cap_prm_clk(LPASS_CLK_ID_VA_CORE_NPL_MCLK, true)) {
		return false;
	}
	prm_va_npl_on = true;
	if (!cap_prm_clk(LPASS_CLK_ID_TX_CORE_MCLK, true)) {
		return false;
	}
	prm_tx_core_on = true;
	if (!cap_prm_clk(LPASS_CLK_ID_TX_CORE_NPL_MCLK, true)) {
		return false;
	}
	prm_tx_npl_on = true;
	if (cap_prm_clk(LPASS_CLK_ID_RX_CORE_TX_MCLK, true)) {
		prm_rx_tx_on = true;
	}
	return true;
}

static void
lpass_clocks_off(void)
{
	if (prm_rx_tx_on) {
		(void)cap_prm_clk(LPASS_CLK_ID_RX_CORE_TX_MCLK, false);
		prm_rx_tx_on = false;
	}
	if (prm_tx_npl_on) {
		(void)cap_prm_clk(LPASS_CLK_ID_TX_CORE_NPL_MCLK, false);
		prm_tx_npl_on = false;
	}
	if (prm_tx_core_on) {
		(void)cap_prm_clk(LPASS_CLK_ID_TX_CORE_MCLK, false);
		prm_tx_core_on = false;
	}
	if (prm_va_npl_on) {
		(void)cap_prm_clk(LPASS_CLK_ID_VA_CORE_NPL_MCLK, false);
		prm_va_npl_on = false;
	}
	if (prm_va_core_on) {
		(void)cap_prm_clk(LPASS_CLK_ID_VA_CORE_MCLK, false);
		prm_va_core_on = false;
	}
	if (prm_dcodec_on) {
		(void)cap_prm_core(PRM_LPASS_HW_CORE_ID_DCODEC, false);
		prm_dcodec_on = false;
	}
	/* Keep PRM_LPASS_HW_CORE_ID_LPASS voted while ADSP stays up to avoid Island SCID 12 panic. */
}

/* ---- Reset GPIO 161 & LPI Pins 0/1/2/14 (per-pin slew bit 11) ------------------------------ */

static uint32_t saved_rst_cfg, saved_rst_io;
static bool rst_taken;
static uint32_t saved_lpi_cfg[4], saved_lpi_io[4];
static bool lpi_taken;

static void
mic_ro_survey(void)
{
	uint32_t hw_ver = mb_rd(&blk_va_swr, SWRM_COMP_HW_VERSION);
	uint32_t irq_off = hw_ver >= SWRM_VERSION_2_0_0 ? SWRM_V2_0_INTERRUPT_STATUS : SWRM_V1_INTERRUPT_STATUS;

	say("mic-wcd939x: survey: tx_macro MCLK=%#x FS=%#x SWR=%#x; va_macro MCLK=%#x FS=%#x TOP=%#x\n",
	    mb_rd(&blk_tx_macro, MACRO_MCLK_CONTROL), mb_rd(&blk_tx_macro, MACRO_FS_CNT_CONTROL),
	    mb_rd(&blk_tx_macro, MACRO_SWR_CONTROL), mb_rd(&blk_va_macro, MACRO_MCLK_CONTROL),
	    mb_rd(&blk_va_macro, MACRO_FS_CNT_CONTROL), mb_rd(&blk_va_macro, MACRO_TOP_CFG0));
	say("mic-wcd939x: survey: va_swr_master(%#x) VER=%#x CFG=%#x STAT=%#x PARAMS=%#x MID=%#x IRQ(%#x)=%#x SLV=%#x\n",
	    blk_va_swr.phys, hw_ver, mb_rd(&blk_va_swr, SWRM_COMP_CFG), mb_rd(&blk_va_swr, SWRM_COMP_STATUS),
	    mb_rd(&blk_va_swr, SWRM_COMP_PARAMS), mb_rd(&blk_va_swr, SWRM_COMP_MASTER_ID),
	    irq_off, mb_rd(&blk_va_swr, irq_off), mb_rd(&blk_va_swr, SWRM_MCP_SLV_STATUS));
	for (unsigned i = 0; i < 4; i++) {
		uint32_t p = swr_va_pins[i];

		say("mic-wcd939x: survey: LPI gpio%u cfg=%#x io=%#x (slew=%u)\n",
		    p, mb_rd(&blk_lpi, 0x1000u * p), mb_rd(&blk_lpi, 0x1000u * p + 4u),
		    (mb_rd(&blk_lpi, 0x1000u * p) >> LPI_PIN_SLEW_SHIFT) & 3u);
	}
	say("mic-wcd939x: survey: TLMM reset gpio%u cfg=%#x io=%#x\n",
	    codec_reset_gpio, mb_rd(&blk_tlmm, 0x1000u * codec_reset_gpio),
	    mb_rd(&blk_tlmm, 0x1000u * codec_reset_gpio + 4u));
}

static bool
wcd_reset_release(void)
{
	uint32_t cfg_off = 0x1000u * codec_reset_gpio;
	uint32_t io_off = cfg_off + 4u;

	saved_rst_cfg = mb_rd(&blk_tlmm, cfg_off);
	saved_rst_io = mb_rd(&blk_tlmm, io_off);
	rst_taken = true;
	/* Active-high 16 mA reset pulse (low >= 20 us, then high). */
	if (!mb_wr_check(&blk_tlmm, "wcd_reset low", io_off, 0, 2u) ||
	    !mb_wr_check(&blk_tlmm, "wcd_reset cfg 16mA out", cfg_off, 0x3c0u, 0x3ffu)) {
		return false;
	}
	spin_us(30);
	if (!mb_wr_check(&blk_tlmm, "wcd_reset high", io_off, 2u, 2u)) {
		return false;
	}
	spin_us(30);
	return true;
}

static void
wcd_reset_restore(void)
{
	if (!rst_taken) {
		return;
	}
	uint32_t cfg_off = 0x1000u * codec_reset_gpio;
	uint32_t io_off = cfg_off + 4u;

	mic_broken = false;
	(void)mb_wr_check(&blk_tlmm, "wcd_reset low", io_off, 0, 2u);
	(void)mb_wr_check(&blk_tlmm, "wcd_reset cfg restore", cfg_off, saved_rst_cfg, 0x3ffu);
	(void)mb_wr_check(&blk_tlmm, "wcd_reset io restore", io_off, saved_rst_io & 2u, 2u);
	rst_taken = false;
}

static bool
lpi_swr_pins_on(void)
{
	for (unsigned i = 0; i < 4; i++) {
		uint32_t off = 0x1000u * swr_va_pins[i];

		saved_lpi_cfg[i] = mb_rd(&blk_lpi, off);
		saved_lpi_io[i] = mb_rd(&blk_lpi, off + 4u);
	}
	lpi_taken = true;
	for (unsigned i = 0; i < 4; i++) {
		uint32_t off = 0x1000u * swr_va_pins[i];
		uint32_t pull = (i == 0) ? LPI_PIN_PULL_NONE : LPI_PIN_PULL_KEEPER;
		uint32_t cfg = (saved_lpi_cfg[i] & ~LPI_PIN_CFG_MASK) | pull | LPI_PIN_FUNC(1) |
		               LPI_PIN_DRV_4MA | LPI_PIN_SLEW_1;

		if (!mb_wr_check(&blk_lpi, "swr pin cfg", off, cfg, LPI_PIN_CFG_MASK) ||
		    !mb_wr_check(&blk_lpi, "swr pin io", off + 4u, 0, 2u)) {
			return false;
		}
	}
	return true;
}

static void
lpi_swr_pins_restore(void)
{
	if (!lpi_taken) {
		return;
	}
	mic_broken = false;
	for (unsigned i = 0; i < 4; i++) {
		uint32_t off = 0x1000u * swr_va_pins[i];

		(void)mb_wr_check(&blk_lpi, "swr pin restore", off, saved_lpi_cfg[i], LPI_PIN_CFG_MASK);
		(void)mb_wr_check(&blk_lpi, "swr io restore", off + 4u, saved_lpi_io[i], 2u);
	}
	lpi_taken = false;
}

/* ---- VA/TX Macro Clocks & SWRM v2.0 Master (0x07630000) ------------------------------------ */

static bool macro_clks_on, swrm_on;
static uint8_t swr_rd_id, swr_wr_id, wcd_dev_num;

static bool
va_tx_macro_clocks_on(void)
{
	macro_clks_on = true;
	return mb_bits(&blk_va_macro, "VA MCLK_CONTROL", MACRO_MCLK_CONTROL, 0x01, 0x01) &&
	       mb_bits(&blk_va_macro, "VA FS_CNT_CONTROL", MACRO_FS_CNT_CONTROL, 0x03, 0x03) &&
	       mb_bits(&blk_va_macro, "VA FS_CNT_CONTROL", MACRO_FS_CNT_CONTROL, 0x03, 0x01) &&
	       mb_bits(&blk_va_macro, "VA TOP_CFG0", MACRO_TOP_CFG0, 0x02, 0x02) &&
	       mb_bits(&blk_va_macro, "VA SWR_CONTROL reset", MACRO_SWR_CONTROL, 0x02, 0x02) &&
	       mb_bits(&blk_va_macro, "VA SWR_CONTROL clk", MACRO_SWR_CONTROL, 0x01, 0x01) &&
	       mb_bits(&blk_va_macro, "VA SWR_CONTROL unreset", MACRO_SWR_CONTROL, 0x02, 0x00) &&
	       mb_wr_check(&blk_tx_macro, "TX FREQ_MCLK", MACRO_FREQ_MCLK, 1, 0) &&
	       mb_bits(&blk_tx_macro, "TX MCLK_CONTROL", MACRO_MCLK_CONTROL, 0x01, 0x01) &&
	       mb_bits(&blk_tx_macro, "TX FS_CNT_CONTROL clr", MACRO_FS_CNT_CONTROL, 0x03, 0x03) &&
	       mb_bits(&blk_tx_macro, "TX FS_CNT_CONTROL on", MACRO_FS_CNT_CONTROL, 0x03, 0x01);
}

static void
va_tx_macro_clocks_off(void)
{
	if (!macro_clks_on) {
		return;
	}
	mic_broken = false;
	(void)mb_bits(&blk_tx_macro, "TX FS_CNT off", MACRO_FS_CNT_CONTROL, 0x01, 0x00);
	(void)mb_bits(&blk_tx_macro, "TX MCLK off", MACRO_MCLK_CONTROL, 0x01, 0x00);
	(void)mb_bits(&blk_va_macro, "VA SWR clk off", MACRO_SWR_CONTROL, 0x01, 0x00);
	(void)mb_bits(&blk_va_macro, "VA TOP_CFG0 off", MACRO_TOP_CFG0, 0x02, 0x00);
	(void)mb_bits(&blk_va_macro, "VA FS_CNT off", MACRO_FS_CNT_CONTROL, 0x03, 0x00);
	(void)mb_bits(&blk_va_macro, "VA MCLK off", MACRO_MCLK_CONTROL, 0x01, 0x00);
	macro_clks_on = false;
}

static bool
va_swrm_v2_on(void)
{
	uint32_t ver = mb_rd(&blk_va_swr, SWRM_COMP_HW_VERSION);
	uint32_t ssp = SWR_BUS_HZ * 2u / (SWR_ROWS * SWR_COLUMNS * SWR_FRAME_SYNC_HZ);
	uint32_t cfg, link_reg;
	bool linked = false;

	swrm_is_v2 = (ver >= SWRM_VERSION_2_0_0);
	link_reg = swrm_is_v2 ? SWRM_V2_0_LINK_STATUS : SWRM_COMP_STATUS;
	swrm_on = true;
	say("mic-wcd939x: va_swr_master HW version %#x (%s)\n", ver, swrm_is_v2 ? "SWRM v2.0" : "SWRM v1.x");

	if (!mb_wr_check(&blk_va_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0) ||
	    !mb_wr_check(&blk_va_swr, "COMP_SW_RESET2", SWRM_COMP_SW_RESET, 1, 0)) {
		return false;
	}
	cfg = (mb_rd(&blk_va_swr, SWRM_MCP_CFG) & ~0x3e0000u) | (0x1fu << 17);
	if (!mb_wr_check(&blk_va_swr, "MCP_FRAME_CTRL_BANK0", SWRM_MCP_FRAME_CTRL_BANK(0),
	        (1u << 3) | ((ssp - 1u) << 16), 0xffffffffu) ||
	    !mb_wr_check(&blk_va_swr, "ENUMERATOR_CFG", SWRM_ENUMERATOR_CFG, 1, 1) ||
	    !mb_wr_check(&blk_va_swr, "MCP_CFG", SWRM_MCP_CFG, cfg, 0x3e0000u)) {
		return false;
	}
	/* Match mainline Linux drivers/soundwire/qcom.c qcom_swrm_init() for SWRM v2.0+ vs v1.x */
	if (swrm_is_v2) {
		if (!mb_wr_check(&blk_va_swr, "LINK_MANAGER_EE", SWRM_LINK_MANAGER_EE, SWRM_EE_CPU, 0) ||
		    !mb_wr_check(&blk_va_swr, "V2_0_CLK_CTRL", SWRM_V2_0_CLK_CTRL, SWRM_V2_0_CLK_CTRL_CLK_START, 0)) {
			return false;
		}
	} else {
		if (!mb_wr_check(&blk_va_swr, "MCP_BUS_CTRL", SWRM_MCP_BUS_CTRL, 2, 0)) {
			return false;
		}
	}
	if (!mb_wr_check(&blk_va_swr, "CMD_FIFO_CFG", SWRM_CMD_FIFO_CFG, 0x80000007u, 0xffu) ||
	    !mb_wr_check(&blk_va_swr, "COMP_CFG en", SWRM_COMP_CFG, 1, 0) ||
	    !mb_wr_check(&blk_va_swr, "COMP_CFG pulse", SWRM_COMP_CFG, 2, 0)) {
		return false;
	}
	if (swrm_is_v2) {
		if (!mb_wr_check(&blk_va_swr, "V2_IRQ_CLEAR", SWRM_V2_0_INTERRUPT_CLEAR, 0xffffffffu, 0) ||
		    !mb_wr_check(&blk_va_swr, "V2_IRQ_CPU_EN", SWRM_V2_0_INTERRUPT_CPU_EN, SWRM_INTERRUPT_MASK_DEFAULT, 0)) {
			return false;
		}
	} else {
		if (!mb_wr_check(&blk_va_swr, "V1_IRQ_CLEAR", SWRM_V1_INTERRUPT_CLEAR, 0xffffffffu, 0) ||
		    !mb_wr_check(&blk_va_swr, "V1_IRQ_EN", SWRM_V1_INTERRUPT_EN, SWRM_INTERRUPT_MASK_DEFAULT, 0) ||
		    !mb_wr_check(&blk_va_swr, "V1_CPU1_IRQ_EN", SWRM_V1_CPU1_INTERRUPT_EN, SWRM_INTERRUPT_MASK_DEFAULT, 0)) {
			return false;
		}
	}
	if (!mb_wr_check(&blk_va_swr, "COMP_CFG on", SWRM_COMP_CFG, 3, 0)) {
		return false;
	}
	for (unsigned i = 0; i < 100 && !linked; i++) {
		linked = (mb_rd(&blk_va_swr, link_reg) & 1u) != 0;
		if (!linked) {
			spin_us(510);
		}
	}
	say("mic-wcd939x: SoundWire link %s (LINK_STATUS=%#x COMP_STATUS=%#x IRQ=%#x)\n",
	    linked ? "UP" : "FAILED",
	    mb_rd(&blk_va_swr, link_reg), mb_rd(&blk_va_swr, SWRM_COMP_STATUS),
	    mb_rd(&blk_va_swr, swrm_is_v2 ? SWRM_V2_0_INTERRUPT_STATUS : SWRM_V1_INTERRUPT_STATUS));
	return linked;
}

static void
va_swrm_v2_off(void)
{
	if (!swrm_on) {
		return;
	}
	mic_broken = false;
	(void)mb_wr_check(&blk_va_swr, "COMP_CFG off", SWRM_COMP_CFG, 0, 0);
	if (swrm_is_v2) {
		(void)mb_wr_check(&blk_va_swr, "V2_IRQ_CPU_EN off", SWRM_V2_0_INTERRUPT_CPU_EN, 0, 0);
	} else {
		(void)mb_wr_check(&blk_va_swr, "V1_IRQ_EN off", SWRM_V1_INTERRUPT_EN, 0, 0);
	}
	(void)mb_wr_check(&blk_va_swr, "COMP_SW_RESET", SWRM_COMP_SW_RESET, 1, 0);
	swrm_on = false;
}

static bool
swr_write_reg(uint8_t dev, uint16_t reg, uint8_t val, uint8_t id)
{
	uint32_t cmd = reg | ((uint32_t)id << 16) | ((uint32_t)dev << 20) | ((uint32_t)val << 24);
	uint32_t st_reg = swrm_is_v2 ? SWRM_V2_0_CMD_FIFO_STATUS : SWRM_CMD_FIFO_STATUS;
	uint32_t wr_reg = swrm_is_v2 ? SWRM_V2_0_CMD_FIFO_WR_CMD : SWRM_CMD_FIFO_WR_CMD;

	for (unsigned i = 0; i < 20 && ((mb_rd(&blk_va_swr, st_reg) >> 8) & 0x1fu) >= 16u; i++) {
		spin_us(500);
	}
	wr(blk_va_swr.base + wr_reg, cmd);
	spin_us(155);
	return true;
}

static bool
swr_read_reg(uint8_t dev, uint16_t reg, uint8_t *val)
{
	uint32_t ans = 0;
	uint32_t st_reg = swrm_is_v2 ? SWRM_V2_0_CMD_FIFO_STATUS : SWRM_CMD_FIFO_STATUS;
	uint32_t rd_cmd = swrm_is_v2 ? SWRM_V2_0_CMD_FIFO_RD_CMD : SWRM_CMD_FIFO_RD_CMD;
	uint32_t rd_fifo = swrm_is_v2 ? SWRM_V2_0_CMD_FIFO_RD_FIFO : SWRM_CMD_FIFO_RD_FIFO;

	swr_rd_id = (uint8_t)(swr_rd_id < 14 ? swr_rd_id + 1 : 0);
	wr(blk_va_swr.base + rd_cmd,
	    reg | ((uint32_t)swr_rd_id << 16) | ((uint32_t)dev << 20) | (1u << 24));
	spin_us(255);
	for (unsigned tries = 0; tries < 4; tries++) {
		for (unsigned i = 0; i < 20 && ((mb_rd(&blk_va_swr, st_reg) >> 16) & 0x1fu) == 0; i++) {
			spin_us(500);
		}
		ans = mb_rd(&blk_va_swr, rd_fifo);
		if (((ans >> 8) & 0xfu) == swr_rd_id) {
			*val = (uint8_t)ans;
			return true;
		}
		spin_us(505);
	}
	return false;
}

static bool
wcd_put(uint16_t reg, uint8_t val, uint8_t check)
{
	uint8_t back = 0;

	if (mic_broken) {
		return false;
	}
	swr_wr_id = (uint8_t)(swr_wr_id < 14 ? swr_wr_id + 1 : 0);
	swr_write_reg(wcd_dev_num, reg, val, swr_wr_id);
	if (check == 0) {
		return true;
	}
	if (!swr_read_reg(wcd_dev_num, reg, &back) || (back & check) != (val & check)) {
		say("mic-wcd939x: WCD939x reg %#06x <- %#04x read back %#04x (mask %#04x)\n", reg, val, back, check);
		mic_broken = true;
		return false;
	}
	return true;
}

static bool
wcd_bits(uint16_t reg, uint8_t mask, uint8_t val)
{
	uint8_t cur = 0;

	if (mic_broken || !swr_read_reg(wcd_dev_num, reg, &cur)) {
		mic_broken = true;
		return false;
	}
	return (cur & mask) == (val & mask) || wcd_put(reg, (uint8_t)((cur & ~mask) | (val & mask)), mask);
}

static uint8_t
wcd939x_wait_enum(void)
{
	for (unsigned ms = 0; ms < 200; ms++) {
		for (uint8_t d = 1; d <= 11; d++) {
			uint64_t id = ((uint64_t)mb_rd(&blk_va_swr, SWRM_ENUMERATOR_SLV_ID_2(d)) << 32) |
			              mb_rd(&blk_va_swr, SWRM_ENUMERATOR_SLV_ID_1(d));
			uint32_t st = (mb_rd(&blk_va_swr, SWRM_MCP_SLV_STATUS) >> (2u * d)) & 3u;

			if ((id & 0xffffffffffffull) == WCD939X_TX_SLAVE_ID && (st == 1u || st == 2u)) {
				say("mic-wcd939x: enumerated WCD939x TX slave dev=%u ID=%#014llx status=%u (%u ms)\n",
				    d, id & 0xffffffffffffull, st, ms);
				return d;
			}
		}
		sleep_ms(1);
	}
	say("mic-wcd939x: WCD939x TX slave 0x000e01170223 not found (SLV_STATUS=%#x)\n",
	    mb_rd(&blk_va_swr, SWRM_MCP_SLV_STATUS));
	return 0;
}

static bool
wcd939x_verify_chip_id(void)
{
	uint8_t id[4] = { 0 }, scp0 = 0, scp1 = 0;

	if (!swr_read_reg(wcd_dev_num, WCD939X_DIGITAL_CHIP_ID0, &id[0]) ||
	    !swr_read_reg(wcd_dev_num, WCD939X_DIGITAL_CHIP_ID1, &id[1]) ||
	    !swr_read_reg(wcd_dev_num, WCD939X_DIGITAL_CHIP_ID2, &id[2]) ||
	    !swr_read_reg(wcd_dev_num, WCD939X_DIGITAL_CHIP_ID3, &id[3])) {
		say("mic-wcd939x: failed to read DIGITAL_CHIP_ID0..3\n");
		return false;
	}
	(void)swr_read_reg(wcd_dev_num, SWRS_SCP_DEVICE_ID_0, &scp0);
	(void)swr_read_reg(wcd_dev_num, SWRS_SCP_DEVICE_ID_1, &scp1);
	say("mic-wcd939x: CHIP_ID=%02x %02x %02x %02x (live=00 01 0e 01) SCP=%02x %02x\n",
	    id[0], id[1], id[2], id[3], scp0, scp1);
	return id[2] == WCD939X_CHIP_ID2_EXPECTED;
}

/* Initialize WCD939x bias, MICB1 (2750 mV = 0x23), and bot-main-mic (AMIC1 -> ADC2, gain 6). */
static bool
wcd939x_adc_init(void)
{
	const uint8_t micb_2750mv = 0x23u;      /* (2750 - 1000) / 50 = 35 = 0x23 (matches live dump) */

	if (!wcd_bits(WCD939X_ANA_MICB1, 0x3fu, micb_2750mv) ||
	    !wcd_bits(WCD939X_ANA_MICB2, 0x3fu, micb_2750mv) ||
	    !wcd_bits(WCD939X_ANA_MICB3, 0x3fu, micb_2750mv) ||
	    !wcd_bits(WCD939X_ANA_MICB4, 0x3fu, micb_2750mv) ||
	    !wcd_bits(WCD939X_SLEEP_CTL, 0x18u, 0x18u) ||
	    !wcd_bits(WCD939X_BIAS_VBG_FINE_ADJ, 0xffu, 0xa5u) ||
	    !wcd_bits(WCD939X_ANA_BIAS, 0x80u, 0x80u)) {
		return false;
	}
	sleep_ms(10);
	/* Configure bot-main-mic: MICB1 on, ADC2 (CH2_AMIC1) LP mode, gain 6, TX_REQ_FB_CTL = 0x88. */
	return wcd_bits(WCD939X_TX_REQ_FB_CTL_0, 0xffu, 0x88u) &&
	       wcd_bits(WCD939X_CDC_DIG_CLK_CTL, 0xf0u, 0xf0u) &&
	       wcd_bits(WCD939X_CDC_ANA_TX_CLK_CTL, 0x1eu, 0x1eu) &&
	       wcd_bits(WCD939X_MICB1_TEST_CTL_1, 0xe0u, 0xe0u) &&
	       wcd_bits(WCD939X_MICB1_TEST_CTL_2, 0x01u, 0x01u) &&
	       wcd_bits(WCD939X_ANA_MICB1, 0xc0u, 0x40u) &&
	       wcd_bits(WCD939X_ANA_TX_CH2, 0x1fu, 6u) &&
	       wcd_bits(WCD939X_CDC_ANA_CLK_CTL, 0x18u, 0x18u) &&
	       wcd_bits(WCD939X_CDC_REQ_CTL, 0x03u, 0x01u) &&
	       wcd_bits(WCD939X_CDC_TX_ANA_MODE_0_1, 0xf0u, 0x50u);
}

static bool
wcd939x_swr_datapath_on(void)
{
	uint8_t cur = 0, bank;
	uint32_t frame;

	if (!swr_read_reg(wcd_dev_num, SWRS_SCP_CONTROL, &cur)) {
		return false;
	}
	bank = (cur & 0x40u) ? 0u : 1u;
	if (!wcd_bits(WCD939X_SWR_TX_CLK_RATE, bank ? 0xf0u : 0x0fu, 0u)) {
		return false;
	}
	bank = (mb_rd(&blk_va_swr, SWRM_MCP_STATUS) & 1u) ? 0u : 1u;

	/* Configure codec DP1 (SWRM_TX1_CH3 = channel mask 0x04 for bot-main-mic ADC2) + master port 2 (phone.dts swr2). */
	swr_wr_id = (uint8_t)(swr_wr_id < 14 ? swr_wr_id + 1 : 0);
	swr_write_reg(0xf, SWRS_SCP_HOST_CLK_DIV2_BANK(bank), 0x01, swr_wr_id);
	swr_write_reg(wcd_dev_num, SWRS_DP_CH_EN_BANK(0, bank), 0x04, swr_wr_id);
	swr_write_reg(wcd_dev_num, SWRS_DP_SMP_CTRL1_BANK(0, bank), 3, swr_wr_id);
	swr_write_reg(wcd_dev_num, SWRS_DP_SMP_CTRL2_BANK(0, bank), 0, swr_wr_id);
	swr_write_reg(wcd_dev_num, SWRS_DP_OFF_CTRL1_BANK(0, bank), 0, swr_wr_id);
	swr_write_reg(wcd_dev_num, SWRS_DP_OFF_CTRL2_BANK(0, bank), 0, swr_wr_id);
	swr_write_reg(wcd_dev_num, SWRS_DP_LANE_CTRL_BANK(0, bank), 1, swr_wr_id);

	if (!mb_wr_check(&blk_va_swr, "DP_PORT_CTRL", SWRM_DP_PORT_CTRL_BANK(2, bank),
	        (0x04u << 24) | 7u, 0xffffffffu) ||
	    !mb_wr_check(&blk_va_swr, "DP_SAMPLECTRL2", SWRM_DP_SAMPLECTRL2_BANK(2, bank), 0, 0xffu) ||
	    !mb_wr_check(&blk_va_swr, "DP_PORT_CTRL_2", SWRM_DP_PORT_CTRL_2_BANK(2, bank), 1, 0xffu) ||
	    !mb_wr_check(&blk_va_swr, "DP_PORT_HCTRL", SWRM_DP_PORT_HCTRL_BANK(2, bank), 0xf0u, 0)) {
		return false;
	}
	frame = (mb_rd(&blk_va_swr, SWRM_MCP_FRAME_CTRL_BANK(bank)) & ~0xff07ffu) | (1u << 3) | 7u | (5u << 16);
	if (!mb_wr_check(&blk_va_swr, "MCP_FRAME_CTRL", SWRM_MCP_FRAME_CTRL_BANK(bank), frame, 0xff07ffu)) {
		return false;
	}
	/* Broadcast bank switch. */
	swr_write_reg(0xf, SWRS_SCP_FRAME_CTRL_BANK(bank), (1u << 3) | 7u, 0xf);
	sleep_ms(10);
	return (mb_rd(&blk_va_swr, SWRM_MCP_STATUS) & 1u) == bank;
}

static bool dec2_enabled;

static bool
tx_dec2_on(void)
{
	dec2_enabled = true;
	/* Route SWR_MIC2 -> TX DEC2 (bot-main-mic per mixer_paths_canoe_mtp.xml, Linux lpass-tx-macro.c), muted initially. */
	return mb_bits(&blk_tx_macro, "TX_SWR_CTRL", MACRO_SWR_CTRL, 0x01, 0x01) &&
	       mb_bits(&blk_tx_macro, "TX_ADC_MUX2_CFG0", TX_ADC_MUX2_CFG0, 0x0f, 0x02) &&
	       mb_bits(&blk_tx_macro, "TX_ADC_MUX2_CFG1", TX_ADC_MUX2_CFG1, 0x03, 0x01) &&
	       mb_bits(&blk_tx_macro, "TX2_PATH_CTL mute+en+48k", TX2_PATH_CTL, 0x3f, 0x34) &&
	       mb_bits(&blk_tx_macro, "TX2_PATH_CFG0", TX2_PATH_CFG0, 0x8f, 0x04) &&
	       mb_wr_check(&blk_tx_macro, "TX2_VOL_CTL (102)", TX2_VOL_CTL, 18u, 0xffu);
}

static void
tx_dec2_off(void)
{
	if (!dec2_enabled) {
		return;
	}
	mic_broken = false;
	(void)mb_bits(&blk_tx_macro, "TX2_PATH_CTL off", TX2_PATH_CTL, 0x30, 0x10);
	dec2_enabled = false;
}

/* ---- AudioReach GPR Capture Graph & Data Ring ---------------------------------------------- */

static uintptr_t cap_mem_va;
static uint64_t cap_mem_dsp;
static uint32_t cap_mem_bytes, cap_mem_handle;
static bool cap_mem_taken, cap_mapped, cap_graph_open, cap_graph_started;
static volatile uint32_t cap_ready_mask, cap_reads_done, cap_read_errors;
static uint32_t cap_read_sizes[CAP_PERIODS];

static bool
cap_data_rx(const struct hakios_gpr_hdr *hdr, const void *payload, uint32_t payload_len, __unused void *ctx)
{
	uint32_t token = hdr->token;
	uint32_t idx = token & 31u;

	if ((token & CAP_READ_TOKEN_BASE) == 0 || idx >= CAP_PERIODS) {
		return false;
	}
	if (hdr->opcode == DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_DONE_V2) {
		struct data_cmd_rsp_rd_sh_mem_ep_data_buffer_done_v2 rsp = { 0 };
		uint32_t copy_len = payload_len < sizeof(rsp) ? payload_len : (uint32_t)sizeof(rsp);

		if (copy_len >= 40u) {
			memcpy(&rsp, payload, copy_len);
		}
		if (cap_reads_done < 3u) {
			say("mic-wcd939x: RD_DONE[%u] len=%u status=%#x size=%u flags=%#x frames=%u lsw=%#x\n",
			    idx, payload_len, rsp.status, rsp.data_size, rsp.flags, rsp.num_frames,
			    rsp.data_buf_addr_lsw);
		}
		if (rsp.status != 0) {
			OSIncrementAtomic((volatile SInt32 *)&cap_read_errors);
			cap_read_sizes[idx] = 0;
		} else {
			cap_read_sizes[idx] = rsp.data_size;
		}
		OSIncrementAtomic((volatile SInt32 *)&cap_reads_done);
		OSBitOrAtomic(1u << idx, &cap_ready_mask);
		return true;
	}
	if (hdr->opcode == GPR_BASIC_RSP_RESULT) {
		cap_read_sizes[idx] = 0;
		OSIncrementAtomic((volatile SInt32 *)&cap_read_errors);
		OSIncrementAtomic((volatile SInt32 *)&cap_reads_done);
		OSBitOrAtomic(1u << idx, &cap_ready_mask);
		return true;
	}
	return false;
}

static inline uint32_t
cap_align8(uint32_t n)
{
	return (n + 7u) & ~7u;
}

static uint32_t
cap_append_param(uint8_t *buf, uint32_t cap, uint32_t off, uint32_t miid, uint32_t pid,
    const void *data, uint32_t data_len)
{
	uint32_t aligned = cap_align8(data_len);
	uint32_t total = (uint32_t)sizeof(struct apm_module_param_data) + aligned;
	struct apm_module_param_data hdr = { miid, pid, aligned, 0 };

	if (off == 0 || off + total > cap) {
		return 0;
	}
	memcpy(buf + off, &hdr, sizeof(hdr));
	if (data_len != 0) {
		memcpy(buf + off + sizeof(hdr), data, data_len);
	}
	return off + total;
}

static bool
cap_apm_send_cmd(const char *what, uint32_t dest_port, uint32_t opcode, const uint8_t *pkt, uint32_t len)
{
	if (len <= sizeof(struct apm_cmd_header)) {
		return false;
	}
	if (len + HAKIOS_GPR_HDR_SIZE > 100u && cap_mapped && cap_mem_bytes >= (CAP_PERIODS + 1u) * 4096u) {
		uint32_t oob_off = CAP_PERIODS * 4096u;
		uint32_t oob_sz = len - (uint32_t)sizeof(struct apm_cmd_header);
		uint64_t oob_dsp = cap_mem_dsp + oob_off;
		struct apm_cmd_header oob_hdr = {
			.payload_address_lsw = (uint32_t)oob_dsp,
			.payload_address_msw = (uint32_t)(oob_dsp >> 32),
			.mem_map_handle = cap_mem_handle,
			.payload_size = oob_sz,
		};

		if (oob_sz > 4096u) {
			return false;
		}
		memcpy((void *)(cap_mem_va + oob_off), pkt + sizeof(struct apm_cmd_header), oob_sz);
		hakios_cache_clean(cap_mem_va + oob_off, cap_mem_va + oob_off + cap_align8(oob_sz));
		return cap_gpr_cmd(what, dest_port, opcode, &oob_hdr, sizeof(oob_hdr), 0, NULL);
	}
	return cap_gpr_cmd(what, dest_port, opcode, pkt, len, 0, NULL);
}

static bool
cap_set_one_param(const char *what, uint32_t miid, uint32_t pid, const void *data, uint32_t data_len)
{
	uint8_t pkt[256];
	struct apm_cmd_header cmd = { 0 };
	uint32_t aligned = cap_align8(data_len);
	struct apm_module_param_data hdr = { miid, pid, data_len, 0 };
	uint32_t total = (uint32_t)sizeof(cmd) + (uint32_t)sizeof(hdr) + aligned;

	if (total > sizeof(pkt)) {
		return false;
	}
	bzero(pkt, total);
	cmd.payload_size = total - (uint32_t)sizeof(cmd);
	memcpy(pkt, &cmd, sizeof(cmd));
	memcpy(pkt + sizeof(cmd), &hdr, sizeof(hdr));
	if (data_len != 0) {
		memcpy(pkt + sizeof(cmd) + sizeof(hdr), data, data_len);
	}
	return cap_apm_send_cmd(what, GPR_APM_MODULE_IID, APM_CMD_SET_CFG, pkt, total);
}

static bool
cap_graph_up(void)
{
	uint8_t pkt[1024];
	struct hakios_gpr_reply rep;
	static const uint32_t sgs[2] = { CAP_SG_DEV, CAP_SG_STREAM };

	if (!hakios_spf_dsp_memory(&cap_mem_va, &cap_mem_dsp, &cap_mem_bytes) ||
	    cap_mem_bytes < CAP_PERIODS * 4096u) {
		say("mic-wcd939x: failed to acquire shared SPF SMMU capture memory\n");
		return false;
	}
	cap_mem_taken = true;
	if (hakios_adsp_gpr_register(HAKIOS_GPR_PORT_CAP_DATA, cap_data_rx, NULL) != 0) {
		return false;
	}

	/* 1. APM_CMD_SHARED_MEM_MAP_REGIONS (map full capture window incl. OOB command page) */
	{
		struct {
			struct apm_cmd_shared_mem_map_regions hdr;
			struct apm_shared_map_region_payload reg;
		} __attribute__((packed)) map = {
			.hdr = { APM_MEMORY_MAP_SHMEM8_4K_POOL, 1, 0 },
			.reg = { (uint32_t)cap_mem_dsp, (uint32_t)(cap_mem_dsp >> 32), cap_mem_bytes },
		};

		if (!cap_gpr_cmd("APM CAP SHARED_MEM_MAP", GPR_APM_MODULE_IID, APM_CMD_SHARED_MEM_MAP_REGIONS,
		        &map, sizeof(map), APM_CMD_RSP_SHARED_MEM_MAP_REGIONS, &rep) ||
		    rep.payload_len < sizeof(cap_mem_handle)) {
			return false;
		}
		memcpy(&cap_mem_handle, rep.payload, sizeof(cap_mem_handle));
		cap_mapped = true;
	}

	/* 2. APM_CMD_GRAPH_OPEN (CODEC_DMA_SOURCE -> PCM_CNV -> RD_SHARED_MEM_EP) */
	{
		struct apm_cmd_header cmd = { 0 };
		uint32_t off = (uint32_t)sizeof(cmd);
		struct {
			uint32_t n;
			struct {
				struct apm_sub_graph_cfg_hdr h;
				struct apm_prop_data p0; uint32_t v0;
				struct apm_prop_data p1; uint32_t v1;
				struct apm_prop_data p2; uint32_t v2;
			} sg[2];
		} __attribute__((packed)) sg_cfg = {
			.n = 2,
			.sg = {
				{ { CAP_SG_DEV, 3 },
				  { APM_SUB_GRAPH_PROP_ID_PERF_MODE, 4 }, APM_SG_PERF_MODE_LOW_LATENCY,
				  { APM_SUB_GRAPH_PROP_ID_DIRECTION, 4 }, APM_SUB_GRAPH_DIRECTION_TX,
				  { APM_SUB_GRAPH_PROP_ID_SCENARIO_ID, 4 }, APM_SUB_GRAPH_SID_AUDIO_RECORD },
				{ { CAP_SG_STREAM, 3 },
				  { APM_SUB_GRAPH_PROP_ID_PERF_MODE, 4 }, APM_SG_PERF_MODE_LOW_LATENCY,
				  { APM_SUB_GRAPH_PROP_ID_DIRECTION, 4 }, APM_SUB_GRAPH_DIRECTION_TX,
				  { APM_SUB_GRAPH_PROP_ID_SCENARIO_ID, 4 }, APM_SUB_GRAPH_SID_AUDIO_RECORD },
			},
		};
		struct {
			uint32_t n;
			struct {
				struct apm_container_cfg_hdr h;
				struct apm_prop_data pc; uint32_t nc; uint32_t cap;
				struct apm_prop_data pp; uint32_t pos;
				struct apm_prop_data ps; uint32_t stack;
				struct apm_prop_data pd; uint32_t dom;
				struct apm_prop_data ph; uint32_t heap;
			} c[2];
		} __attribute__((packed)) cont_cfg = {
			.n = 2,
			.c = {
				{ { CAP_CONT_DEV, 5 },
				  { APM_CONTAINER_PROP_ID_CAPABILITY_LIST, 8 }, 1, APM_CONTAINER_CAP_ID_EP,
				  { APM_CONTAINER_PROP_ID_GRAPH_POS, 4 }, APM_CONT_GRAPH_POS_GLOBAL_DEV,
				  { APM_CONTAINER_PROP_ID_STACK_SIZE, 4 }, 8192,
				  { APM_CONTAINER_PROP_ID_PROC_DOMAIN, 4 }, APM_PROC_DOMAIN_ID_ADSP,
				  { APM_CONTAINER_PROP_ID_HEAP_ID, 4 }, APM_CONT_HEAP_DEFAULT },
				{ { CAP_CONT_STREAM, 5 },
				  { APM_CONTAINER_PROP_ID_CAPABILITY_LIST, 8 }, 1, APM_CONTAINER_CAP_ID_PP,
				  { APM_CONTAINER_PROP_ID_GRAPH_POS, 4 }, APM_CONT_GRAPH_POS_STREAM,
				  { APM_CONTAINER_PROP_ID_STACK_SIZE, 4 }, 8192,
				  { APM_CONTAINER_PROP_ID_PROC_DOMAIN, 4 }, APM_PROC_DOMAIN_ID_ADSP,
				  { APM_CONTAINER_PROP_ID_HEAP_ID, 4 }, APM_CONT_HEAP_DEFAULT },
			},
		};
		struct {
			uint32_t n;
			struct apm_mod_list_hdr l0; struct apm_module_obj m0;
			struct apm_mod_list_hdr l1; struct apm_module_obj m1; struct apm_module_obj m2;
		} __attribute__((packed)) mod_list = {
			.n = 2,
			.l0 = { CAP_SG_DEV, CAP_CONT_DEV, 1 },
			.m0 = { MODULE_ID_CODEC_DMA_SOURCE, CAP_IID_CODEC_DMA_SRC },
			.l1 = { CAP_SG_STREAM, CAP_CONT_STREAM, 2 },
			.m1 = { MODULE_ID_PCM_ENC, CAP_IID_PCM_CNV },
			.m2 = { MODULE_ID_RD_SHARED_MEM_EP, CAP_IID_RD_SHMEM_EP },
		};
		struct {
			uint32_t n;
			struct {
				struct apm_module_prop_cfg_hdr h;
				struct apm_prop_data p;
				struct apm_module_prop_port_info pi;
			} mp[3];
		} __attribute__((packed)) mod_prop = {
			.n = 3,
			.mp = {
				{ { CAP_IID_CODEC_DMA_SRC, 1 }, { APM_MODULE_PROP_ID_PORT_INFO, 8 }, { 0, 1 } },
				{ { CAP_IID_PCM_CNV,       1 }, { APM_MODULE_PROP_ID_PORT_INFO, 8 }, { 1, 1 } },
				{ { CAP_IID_RD_SHMEM_EP,   1 }, { APM_MODULE_PROP_ID_PORT_INFO, 8 }, { 1, 0 } },
			},
		};
		struct {
			uint32_t n;
			struct apm_module_conn_obj conn[2];
		} __attribute__((packed)) mod_conn = {
			.n = 2,
			.conn = {
				{ CAP_IID_CODEC_DMA_SRC, AR_PORT_ID_OUTPUT_0, CAP_IID_PCM_CNV, AR_PORT_ID_INPUT_0 },
				{ CAP_IID_PCM_CNV, AR_PORT_ID_OUTPUT_0, CAP_IID_RD_SHMEM_EP, AR_PORT_ID_INPUT_0 },
			},
		};

		bzero(pkt, sizeof(pkt));
		off = cap_append_param(pkt, sizeof(pkt), off, GPR_APM_MODULE_IID, APM_PARAM_ID_SUB_GRAPH_CONFIG, &sg_cfg, sizeof(sg_cfg));
		off = cap_append_param(pkt, sizeof(pkt), off, GPR_APM_MODULE_IID, APM_PARAM_ID_CONTAINER_CONFIG, &cont_cfg, sizeof(cont_cfg));
		if (mic_direct) {
			struct {
				uint32_t n;
				struct apm_mod_list_hdr l0; struct apm_module_obj m0;
				struct apm_mod_list_hdr l1; struct apm_module_obj m1;
			} __attribute__((packed)) ml_dir = {
				.n = 2,
				.l0 = { CAP_SG_DEV, CAP_CONT_DEV, 1 },
				.m0 = { MODULE_ID_CODEC_DMA_SOURCE, CAP_IID_CODEC_DMA_SRC },
				.l1 = { CAP_SG_STREAM, CAP_CONT_STREAM, 1 },
				.m1 = { MODULE_ID_RD_SHARED_MEM_EP, CAP_IID_RD_SHMEM_EP },
			};
			struct {
				uint32_t n;
				struct {
					struct apm_module_prop_cfg_hdr h;
					struct apm_prop_data p;
					struct apm_module_prop_port_info pi;
				} mp[2];
			} __attribute__((packed)) mp_dir = {
				.n = 2,
				.mp = {
					{ { CAP_IID_CODEC_DMA_SRC, 1 }, { APM_MODULE_PROP_ID_PORT_INFO, 8 }, { 0, 1 } },
					{ { CAP_IID_RD_SHMEM_EP,   1 }, { APM_MODULE_PROP_ID_PORT_INFO, 8 }, { 1, 0 } },
				},
			};
			struct {
				uint32_t n;
				struct apm_module_conn_obj conn[1];
			} __attribute__((packed)) mc_dir = {
				.n = 1,
				.conn = {
					{ CAP_IID_CODEC_DMA_SRC, AR_PORT_ID_OUTPUT_0, CAP_IID_RD_SHMEM_EP, AR_PORT_ID_INPUT_0 },
				},
			};
			off = cap_append_param(pkt, sizeof(pkt), off, GPR_APM_MODULE_IID, APM_PARAM_ID_MODULE_LIST, &ml_dir, sizeof(ml_dir));
			off = cap_append_param(pkt, sizeof(pkt), off, GPR_APM_MODULE_IID, APM_PARAM_ID_MODULE_PROP, &mp_dir, sizeof(mp_dir));
			off = cap_append_param(pkt, sizeof(pkt), off, GPR_APM_MODULE_IID, APM_PARAM_ID_MODULE_CONN, &mc_dir, sizeof(mc_dir));
		} else {
			off = cap_append_param(pkt, sizeof(pkt), off, GPR_APM_MODULE_IID, APM_PARAM_ID_MODULE_LIST, &mod_list, sizeof(mod_list));
			off = cap_append_param(pkt, sizeof(pkt), off, GPR_APM_MODULE_IID, APM_PARAM_ID_MODULE_PROP, &mod_prop, sizeof(mod_prop));
			off = cap_append_param(pkt, sizeof(pkt), off, GPR_APM_MODULE_IID, APM_PARAM_ID_MODULE_CONN, &mod_conn, sizeof(mod_conn));
		}
		if (off == 0) {
			return false;
		}
		cmd.payload_size = off - (uint32_t)sizeof(cmd);
		memcpy(pkt, &cmd, sizeof(cmd));
		if (!cap_apm_send_cmd("APM CAP GRAPH_OPEN", GPR_APM_MODULE_IID, APM_CMD_GRAPH_OPEN, pkt, off)) {
			return false;
		}
		cap_graph_open = true;
	}

	/* 3. Configure CODEC_DMA_SOURCE (TX_CODEC_DMA_TX_3, 48kHz mono S16_LE) + PCM_CNV + RD_SH_MEM_EP */
	{
		struct param_id_codec_dma_intf_cfg dma_cfg = {
			.lpaif_type = mic_lpaif,
			.intf_idx = mic_intf,
			.active_channels_mask = mic_mask,
		};
		struct param_id_hw_ep_mf ep_mf = { CAP_RATE, 16, 1, DATA_FORMAT_FIXED_POINT };
		struct param_id_hw_ep_frame_size_factor fsf = { 1 };
		struct param_id_hw_ep_power_mode_cfg pmode = { 0 }; /* Linux audioreach.c default for HEAP_DEFAULT */
		struct param_id_rd_sh_mem_cfg rd_cfg = { 1, 0 };    /* deliver as soon as 1 frame arrives */
		struct {
			struct media_format_hdr hdr;
			struct payload_pcm_output_format_cfg pcm;
		} __attribute__((packed)) mf = {
			.hdr = { DATA_FORMAT_FIXED_POINT, MEDIA_FMT_ID_PCM, sizeof(struct payload_pcm_output_format_cfg) },
			.pcm = {
				.bit_width = 16,
				.alignment = PCM_LSB_ALIGNED,
				.bits_per_sample = 16,
				.q_factor = 15,
				.endianness = PCM_LITTLE_ENDIAN,
				.interleaved = PCM_INTERLEAVED,
				.reserved = 0,
				.num_channels = 1,
				.channel_mapping = { PCM_CHANNEL_FL, 0, 0, 0 },
			},
		};

		say("mic-wcd939x: CAP cfg lpaif=%u intf=%u mask=%#x direct=%u rx_tx_clk=%u\n",
		    mic_lpaif, mic_intf, mic_mask, mic_direct, prm_rx_tx_on ? 1u : 0u);
		if (!cap_set_one_param("CAP SET_CFG HW_EP_MF", CAP_IID_CODEC_DMA_SRC,
		        PARAM_ID_HW_EP_MF_CFG, &ep_mf, sizeof(ep_mf)) ||
		    !cap_set_one_param("CAP SET_CFG HW_EP_FSF", CAP_IID_CODEC_DMA_SRC,
		        PARAM_ID_HW_EP_FRAME_SIZE_FACTOR, &fsf, sizeof(fsf)) ||
		    !cap_set_one_param("CAP SET_CFG HW_EP_PMODE", CAP_IID_CODEC_DMA_SRC,
		        PARAM_ID_HW_EP_POWER_MODE_CFG, &pmode, sizeof(pmode)) ||
		    !cap_set_one_param("CAP SET_CFG CODEC_DMA_INTF", CAP_IID_CODEC_DMA_SRC,
		        PARAM_ID_CODEC_DMA_INTF_CFG, &dma_cfg, sizeof(dma_cfg)) ||
		    (!mic_direct && !cap_set_one_param("CAP SET_CFG PCM_CNV", CAP_IID_PCM_CNV,
		        PARAM_ID_PCM_OUTPUT_FORMAT_CFG, &mf, sizeof(mf))) ||
		    !cap_set_one_param("CAP SET_CFG RD_SH_MEM_CFG", CAP_IID_RD_SHMEM_EP,
		        PARAM_ID_RD_SH_MEM_CFG, &rd_cfg, sizeof(rd_cfg))) {
			return false;
		}
	}

	/* 4. GRAPH_PREPARE + GRAPH_START */
	{
		struct apm_cmd_header cmd = { 0 };
		struct { uint32_t n; uint32_t id[2]; } __attribute__((packed)) sgl = { 2, { sgs[0], sgs[1] } };
		uint32_t off = cap_append_param(pkt, sizeof(pkt), (uint32_t)sizeof(cmd),
		    GPR_APM_MODULE_IID, APM_PARAM_ID_SUB_GRAPH_LIST, &sgl, sizeof(sgl));

		bzero(pkt, sizeof(cmd));
		if (off == 0) {
			return false;
		}
		cmd.payload_size = off - (uint32_t)sizeof(cmd);
		memcpy(pkt, &cmd, sizeof(cmd));
		if (!cap_gpr_cmd("APM CAP PREPARE", GPR_APM_MODULE_IID, APM_CMD_GRAPH_PREPARE, pkt, off, 0, NULL) ||
		    !cap_gpr_cmd("APM CAP START", GPR_APM_MODULE_IID, APM_CMD_GRAPH_START, pkt, off, 0, NULL)) {
			return false;
		}
		cap_graph_started = true;
	}
	return true;
}

static void
cap_graph_down(void)
{
	uint8_t pkt[128];
	struct apm_cmd_header cmd = { 0 };
	struct { uint32_t n; uint32_t id[2]; } __attribute__((packed)) sgl = { 2, { CAP_SG_DEV, CAP_SG_STREAM } };
	uint32_t off;

	bzero(pkt, sizeof(pkt));
	off = cap_append_param(pkt, sizeof(pkt), (uint32_t)sizeof(cmd),
	    GPR_APM_MODULE_IID, APM_PARAM_ID_SUB_GRAPH_LIST, &sgl, sizeof(sgl));
	cmd.payload_size = off - (uint32_t)sizeof(cmd);
	memcpy(pkt, &cmd, sizeof(cmd));

	if (cap_graph_started && off != 0) {
		(void)cap_gpr_cmd("APM CAP STOP", GPR_APM_MODULE_IID, APM_CMD_GRAPH_STOP, pkt, off, 0, NULL);
		cap_graph_started = false;
	}
	if (cap_graph_open && off != 0) {
		(void)cap_gpr_cmd("APM CAP CLOSE", GPR_APM_MODULE_IID, APM_CMD_GRAPH_CLOSE, pkt, off, 0, NULL);
		cap_graph_open = false;
	}
	if (cap_mapped) {
		struct apm_cmd_shared_mem_unmap_regions unmap = { cap_mem_handle };

		(void)cap_gpr_cmd("APM CAP UNMAP", GPR_APM_MODULE_IID, APM_CMD_SHARED_MEM_UNMAP_REGIONS,
		    &unmap, sizeof(unmap), 0, NULL);
		cap_mapped = false;
	}
	hakios_adsp_gpr_unregister(HAKIOS_GPR_PORT_CAP_DATA);
	if (cap_mem_taken) {
		hakios_spf_dsp_memory_put();
		cap_mem_taken = false;
	}
}

static bool
cap_queue_read(unsigned period)
{
	uint64_t addr = cap_mem_dsp + 4096ull * period;
	struct data_cmd_rd_sh_mem_ep_data_buffer_v2 rd_cmd = {
		.buf_addr_lsw = (uint32_t)addr,
		.buf_addr_msw = (uint32_t)(addr >> 32),
		.mem_map_handle = cap_mem_handle,
		.buf_size = CAP_PERIOD_BYTES,
		.md_buf_addr_lsw = 0,
		.md_buf_addr_msw = 0,
		.md_mem_map_handle = 0,
		.md_buf_size = 0,
	};

	return hakios_adsp_gpr_send(HAKIOS_GPR_PORT_CAP_DATA, CAP_IID_RD_SHMEM_EP,
	    CAP_READ_TOKEN_BASE | period, DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2,
	    &rd_cmd, sizeof(rd_cmd)) == 0;
}

/* ---- /dev/hakios-mic Darwin Capture Device (mic=4) ----------------------------------------- */

static int16_t *mic_ring;
static volatile uint64_t mic_ring_wr;
static uint64_t mic_ring_rd;
static bool mic_ring_primed;
static volatile uint32_t mic_darwin_open;

static void
mic_ring_push(const int16_t *samples, uint32_t count)
{
	uint64_t at = mic_ring_wr;

	for (uint32_t i = 0; i < count; i++) {
		mic_ring[(at + i) % MIC_RING_FRAMES] = samples[i];
	}
	__atomic_store_n(&mic_ring_wr, at + count, __ATOMIC_RELEASE);
}

static int
wcd_mic_dev_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	mic_darwin_open = 1;
	return 0;
}

static int
wcd_mic_dev_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	mic_darwin_open = 0;
	return 0;
}

static int
wcd_mic_dev_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint64_t wr_pos = __atomic_load_n(&mic_ring_wr, __ATOMIC_ACQUIRE);
	uint64_t avail, want;
	int err;

	if (mic_ring == NULL || uio_resid(uio) < 2) {
		return 0;
	}
	want = (uint64_t)uio_resid(uio) / 2u;
	avail = wr_pos - mic_ring_rd;
	if (avail > MIC_RING_MOST) {
		mic_ring_rd = wr_pos - MIC_RING_KEEP;
		avail = MIC_RING_KEEP;
	}
	if (!mic_ring_primed && avail < MIC_RING_KEEP) {
		return 0;
	}
	mic_ring_primed = (avail >= want);
	while (want > 0 && avail > 0) {
		uint64_t at = mic_ring_rd % MIC_RING_FRAMES;
		uint64_t n = want < avail ? want : avail;

		if (n > MIC_RING_FRAMES - at) {
			n = MIC_RING_FRAMES - at;
		}
		err = uiomove((caddr_t)&mic_ring[at], (int)(n * 2u), uio);
		if (err != 0) {
			return err;
		}
		mic_ring_rd += n;
		want -= n;
		avail -= n;
	}
	return 0;
}

static const struct cdevsw wcd_mic_cdevsw = {
	.d_open = wcd_mic_dev_open, .d_close = wcd_mic_dev_close, .d_read = wcd_mic_dev_read,
	.d_write = eno_rdwrt, .d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset,
	.d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0,
};

/* ---- Capture Loop, Teardown & Thread Entry ------------------------------------------------- */

static bool
mic_capture_loop(bool for_darwin)
{
	uint64_t t0 = now_us(), heard_us = t0, squares = 0;
	uint32_t frames = 0, sec = 0, peak = 0;
	unsigned next = 0;
	bool unmuted = false;

	cap_ready_mask = 0;
	cap_reads_done = 0;
	cap_read_errors = 0;
	for (unsigned p = 0; p < CAP_PERIODS; p++) {
		if (!cap_queue_read(p)) {
			return false;
		}
	}
	while (!mic_stopping && !mic_broken) {
		uint64_t now = now_us();
		uint64_t elapsed_ms = (now - t0) / 1000ull;

		if (!unmuted && elapsed_ms >= 200) {
			unmuted = mb_bits(&blk_tx_macro, "TX2_PATH_CTL unmute", TX2_PATH_CTL, 0x10, 0x00);
		}
		if (for_darwin ? !mic_darwin_open : elapsed_ms >= (uint64_t)mic_secs * 1000ull) {
			break;
		}
		if (now - heard_us > 1500000ull) {
			say("mic-wcd939x: capture timeout (no samples in 1.5 s, done=%u err=%u)\n",
			    cap_reads_done, cap_read_errors);
			return false;
		}
		if ((cap_ready_mask & (1u << next)) == 0) {
			sleep_ms(2);
			continue;
		}
		OSBitAndAtomic(~(1u << next), &cap_ready_mask);
		{
			int16_t *samples = (int16_t *)(cap_mem_va + 4096u * next);
			uint32_t got = cap_read_sizes[next] / 2u;

			hakios_cache_invalidate((uintptr_t)samples, (uintptr_t)samples + CAP_PERIOD_BYTES);
			if (got > CAP_PERIOD_FRAMES) {
				got = CAP_PERIOD_FRAMES;
			}
			if (got > 0) {
				heard_us = now;
			}
			for (uint32_t i = 0; i < got; i++) {
				int32_t v = samples[i];
				uint32_t a = (uint32_t)(v < 0 ? -v : v);

				squares += (uint64_t)((int64_t)v * v);
				if (a > peak) {
					peak = a;
				}
			}
			frames += got;
			if (for_darwin && mic_ring != NULL) {
				mic_ring_push(samples, got);
			}
			if (hakios_audio_recording_mic()) {
				int16_t stereo[480];

				for (uint32_t i = 0; i < got; i += 240) {
					uint32_t n = (got - i < 240u) ? (got - i) : 240u;

					for (uint32_t j = 0; j < n; j++) {
						stereo[2u * j] = stereo[2u * j + 1u] = samples[i + j];
					}
					hakios_audio_record_fed(stereo, n);
				}
			}
		}
		if (!cap_queue_read(next)) {
			return false;
		}
		next = (next + 1u) % CAP_PERIODS;
		if (frames >= CAP_RATE) {
			uint64_t ms2 = squares / frames;
			uint32_t rms = 0;

			while ((uint64_t)(rms + 1u) * (rms + 1u) <= ms2) {
				rms++;
			}
			sec++;
			if (!for_darwin || sec <= 3 || sec % 30 == 0) {
				say("mic-wcd939x: sec %u: frames=%u rms=%u peak=%u reads=%u err=%u\n",
				    sec, frames, rms, peak, cap_reads_done, cap_read_errors);
			}
			frames = 0;
			peak = 0;
			squares = 0;
		}
	}
	return !mic_broken;
}

static void
mic_undo_all(void)
{
	cap_graph_down();
	tx_dec2_off();
	va_swrm_v2_off();
	va_tx_macro_clocks_off();
	lpi_swr_pins_restore();
	wcd_reset_restore();
	lpass_clocks_off();
}

static bool
mic_path_up(void)
{
	if (!lpass_clocks_on()) {
		return false;
	}
	if (!wcd_reset_release() || !lpi_swr_pins_on() || !va_tx_macro_clocks_on() || !va_swrm_v2_on()) {
		return false;
	}
	sleep_ms(5);
	wcd_dev_num = wcd939x_wait_enum();
	if (wcd_dev_num == 0) {
		return false;
	}
	swr_write_reg(0xf, SWRS_SCP_INT_STATUS_MASK_1, 0x04, 0xf);
	sleep_ms(10);
	if (!wcd939x_verify_chip_id()) {
		return false;
	}
	if (mic_level < 3) {
		return true;
	}
	if (!wcd939x_adc_init() || !tx_dec2_on() || !wcd939x_swr_datapath_on()) {
		return false;
	}
	say("mic-wcd939x: path ready (TX MCLK=%#x FS=%#x SWR=%#x DEC2=%#x SWRM_MCP=%#x)\n",
	    mb_rd(&blk_tx_macro, MACRO_MCLK_CONTROL), mb_rd(&blk_tx_macro, MACRO_FS_CNT_CONTROL),
	    mb_rd(&blk_tx_macro, MACRO_SWR_CTRL), mb_rd(&blk_tx_macro, TX2_PATH_CTL),
	    mb_rd(&blk_va_swr, SWRM_MCP_STATUS));
	return cap_graph_up();
}

static void
wcd_mic_thread(__unused void *param, __unused wait_result_t result)
{
	say("mic-wcd939x: starting level=%u (va_swr=%#x reset=gpio%u)\n",
	    mic_level, blk_va_swr.phys, codec_reset_gpio);

	if (mic_level == 4) {
		int major = cdevsw_add(-1, &wcd_mic_cdevsw);

		mic_ring = kalloc_data(MIC_RING_FRAMES * sizeof(int16_t), Z_WAITOK | Z_ZERO);
		if (mic_ring == NULL || major < 0 ||
		    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-mic") == NULL) {
			say("mic-wcd939x: failed to create /dev/hakios-mic\n");
			mic_running = false;
			thread_terminate(current_thread());
		}
		say("mic-wcd939x: /dev/hakios-mic ready for Darwin capture\n");
		while (!mic_stopping) {
			if (!mic_darwin_open) {
				sleep_ms(20);
				continue;
			}
			lck_mtx_lock(&wcd_mic_lock);
			if (!mic_stopping) {
				mic_broken = false;
				mic_ring_primed = false;
				mic_ring_rd = __atomic_load_n(&mic_ring_wr, __ATOMIC_ACQUIRE);
				if (mic_path_up()) {
					(void)mic_capture_loop(true);
				}
				mic_undo_all();
			}
			lck_mtx_unlock(&wcd_mic_lock);
			sleep_ms(200);
		}
	} else {
		lck_mtx_lock(&wcd_mic_lock);
		if (!mic_stopping && hakios_adsp_gpr_ready()) {
			if (mic_level == 1) {
				if (lpass_clocks_on()) {
					sleep_ms(10);
					mic_ro_survey();
				}
			} else {
				bool ok = mic_path_up() && (mic_level < 3 || mic_capture_loop(false));

				say("mic-wcd939x: level %u %s (last=%s)\n", mic_level, ok ? "DONE" : "STOPPED", mic_last_op);
			}
			mic_undo_all();
		}
		lck_mtx_unlock(&wcd_mic_lock);
	}
	mic_running = false;
	thread_terminate(current_thread());
}

void
hakios_mic_wcd939x_dsp_up(void)
{
	thread_t thread;
	const struct hakios_board *b = hakios_board();

	if (!PE_parse_boot_argn("mic", &mic_level, sizeof(mic_level)) || mic_level == 0) {
		return;
	}
	if (b == NULL || b->pins.tlmm == 0) {
		say("mic-wcd939x: disabled: TLMM base unavailable\n");
		mic_level = 0;
		return;
	}
	blk_tlmm.phys = b->pins.tlmm;
	if (b->mic.wired && b->mic.codec_reset != 0) {
		codec_reset_gpio = b->mic.codec_reset;
	}
	if (mic_level > 4) {
		mic_level = 4;
	}
	PE_parse_boot_argn("mic_secs", &mic_secs, sizeof(mic_secs));
	PE_parse_boot_argn("mic_lpaif", &mic_lpaif, sizeof(mic_lpaif));
	PE_parse_boot_argn("mic_intf", &mic_intf, sizeof(mic_intf));
	PE_parse_boot_argn("mic_mask", &mic_mask, sizeof(mic_mask));
	PE_parse_boot_argn("mic_direct", &mic_direct, sizeof(mic_direct));
	if (mic_secs < 1) {
		mic_secs = 1;
	} else if (mic_secs > 600) {
		mic_secs = 600;
	}
	mic_stopping = false;
	mic_broken = false;
	mic_running = true;
	if (kernel_thread_start(wcd_mic_thread, NULL, &thread) != KERN_SUCCESS) {
		mic_running = false;
		return;
	}
	thread_deallocate(thread);
}

void
hakios_mic_wcd939x_dsp_down(void)
{
	mic_stopping = true;
	if (mic_running) {
		lck_mtx_lock(&wcd_mic_lock);
		mic_undo_all();
		lck_mtx_unlock(&wcd_mic_lock);
	}
}

void
hakios_mic_wcd939x_quiesce(void)
{
	if (blk_tlmm.base != 0) {
		/* Pull WCD939x reset GPIO 161 LOW without sleeping. */
		wr(blk_tlmm.base + 0x1000u * codec_reset_gpio + 4u, 0);
	}
}
