/*
 * Synaptics TouchComm (v1/v2, with Xiaomi THP 0xc0 capacitance-delta fallback) touch controller
 * over Qualcomm GENI SPI in GPI-DMA mode, as a source of touches for /dev/hakios-touch
 * (sys/board/input.h).
 *
 * Where the serial engine, GPI DMA block, SMMU streams, GCC clocks, TLMM pins and RPMh I/O
 * supply are comes from the SoC file (clocks { }, pins { }, smmu { }, rpmh { }) and the board
 * file (touch-tcm { }), on a board that lists "touch-synaptics-tcm".
 *
 * Boot arguments:
 *   touchscreen=1    bring up clocks, RPMh IOVDD, GPI DMA, AVDD, reset, TouchComm identify and poll
 *   touchscreen=-1   look only: log GCC, TLMM and SE state without powering or resetting the IC
 *   touch_flip=N     bit 0 mirrors X, bit 1 mirrors Y
 *   tcm_thp=N        1 (default): keep THP 0xc0 fallback alongside 0x11 touch reports; 0: disable 0xc0
 *   tcm_thp_thr=N    capacitance delta threshold for THP finger peak detection (default 200)
 *   tcm_thp_swap=N   1: transpose THP grid axes (default 0)
 *   tcm_trace=1      log the first 40 finger landings
 */
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "board.h"
#include "kernel.h"
#include "log.h"

static bool leaving, busy, started;

HAKIOS_DEFINE_SAY(!__atomic_load_n(&leaving, __ATOMIC_SEQ_CST) && ml_get_interrupts_enabled())

#include "mmio.h"
#include "time.h"
#include "cmd_db.h"

#define wait_ms(ms)     hakios_wait_ms((ms), __atomic_load_n(&leaving, __ATOMIC_SEQ_CST))

/* GENI serial engine registers */
#define SE_FORCE_DEFAULT 0x020u
#define SE_OUTPUT_CTRL   0x024u
#define SE_CGC_CTRL      0x028u
#define SE_STATUS        0x040u
#define SE_M_CLK_CFG     0x048u
#define SE_IF_DISABLE    0x064u
#define SE_FW_REV        0x068u
#define SE_CLK_SEL       0x07cu
#define SE_DMA_MODE      0x258u
#define SE_SPI_WORD_LEN  0x268u
#define SE_M_IRQ         0x610u
#define SE_M_IRQ_EN      0x614u
#define SE_M_IRQ_CLR     0x618u
#define SE_S_IRQ_EN      0x644u
#define SE_S_IRQ_CLR     0x648u
#define SE_TX_STATUS     0x800u
#define SE_RX_STATUS     0x804u
#define SE_DMA_TX_CLR    0xc44u
#define SE_DMA_RX_CLR    0xd44u
#define SE_GSI_EVENT_EN  0xe18u
#define SE_IRQ_EN        0xe1cu
#define SE_HW_PARAM0     0xe24u
#define SE_HW_PARAM1     0xe28u
#define SE_HW_EVENTS     0xe30u

#define TCM_SPI_DIV      2u             /* 19.2 MHz XO / 2 = 9.6 MHz */
#define TCM_XFER_MAX     4096u          /* TX 0x2000..0x2fff, RX 0x3000..0x3fff */
#define TCM_DMA_SIZE     0x4000u        /* 16 KiB (single arm64 page) */
#define TCM_EV_OFF       0x0000u
#define TCM_RING_OFF(k)  (0x1000u + 0x400u * (k))
#define TCM_TXB_OFF      0x2000u
#define TCM_RXB_OFF      0x3000u
#define TCM_RING_LEN     64u
#define TCM_EVRING_LEN   256u

#define GPI_CH(k)        (0x0000u + 0x80u * (k))
#define GPI_EV           0x1000u
#define GPI_CHDB(k)      (0x2000u + 8u * (k))
#define GPI_EVDB         0x2100u
#define GPI_GPII         0x3000u

/* TouchComm protocol */
#define TC_MARKER          0xa5u
#define TC_PAD             0x5au
#define TC_CONTINUED       0x03u
#define TC_OK              0x01u
#define TC_NO_REPORT       0x04u
#define TC_ACK             0x07u
#define TC_IDENTIFY        0x10u
#define TC_TOUCH           0x11u
#define TC_THP_FRAME       0xc0u
#define CMD_IDENTIFY       0x02u
#define CMD_ENABLE_REPORT  0x05u
#define CMD_DISABLE_REPORT 0x06u
#define CMD_V2_ACK         0x07u
#define CMD_V2_RETRY       0x08u
#define CMD_V2_GET_REPORT  0x0au
#define CMD_APP_INFO       0x20u
#define CMD_GET_TOUCH_CFG  0x25u

#define TCM_MSG_MAX        4000u
#define TCM_MAX_CONTACTS   10u

/* RPMh RSC v2 / v3+ register layout (SM8850 RSC v4.3 uses v3 layout) */
struct tcm_rsc_layout {
	uint32_t wait, control, status, enable, msgid, addr, data, cmd_status, cmd_stride;
};
static const struct tcm_rsc_layout rsc_v2 = { 0x10, 0x14, 0x18, 0x1c, 0x30, 0x34, 0x38, 0x3c, 20 };
static const struct tcm_rsc_layout rsc_v3 = { 0x20, 0x24, 0x28, 0x2c, 0x34, 0x38, 0x3c, 0x40, 24 };
#define RSC_TCS_STRIDE     0x2a0u
#define RSC_ACTIVE_N       3u
#define RSC_DRV            2u
#define RSC_WRITE_ACK      (8u | (1u << 8) | (1u << 16))

static struct {
	vm_offset_t gcc, se, tlmm, smmu, gpi, rsc, cmd_db, dma;
	uint64_t dma_pa;
	unsigned wp[2], evrp;
	bool gpi_open, pins_saved, powered, dead;
	uint32_t saved_cfg[7], saved_io[7];
	uint8_t saved_pins[7];
	unsigned saved_count;
	uint32_t io_supply_addr;

	unsigned level, version, seq;
	bool crc;
	unsigned max_rd, max_wr;
	unsigned max_x, max_y, max_objects;
	unsigned panel_x, panel_y;
	unsigned rows, cols;

	bool thp;
	uint32_t thp_thr, thp_swap, flip, trace;
	uint64_t last_ic_touch;

	uint8_t msg[TCM_MSG_MAX];
	unsigned msg_len;
	uint8_t config[256];
	unsigned config_len;

	uint32_t active;
	int px[TCM_MAX_CONTACTS], py[TCM_MAX_CONTACTS];
	uint32_t hx[TCM_MAX_CONTACTS], hy[TCM_MAX_CONTACTS];
	uint32_t codes_seen[8];
	unsigned reports, touch_reports, thp_logs, trace_logs;
} tcm;

static uint8_t tcm_xfer_buf[TCM_XFER_MAX + 8];
static int tcm_wait_chan;
static bool looking_only;

#define CFG     (&hakios_board()->touch_tcm)
#define TLMM_OFF(n) ((uint32_t)(n) * 0x1000u)

static bool
tcm_begin(void)
{
	__atomic_store_n(&busy, true, __ATOMIC_SEQ_CST);
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
		return false;
	}
	return true;
}

static void
tcm_done(void)
{
	__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
}

static void
tcm_wait_us(uint32_t us)
{
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		spin_us(us);
	} else {
		delay(us);
	}
}

static void
tcm_sleep_until(uint64_t deadline)
{
	(void)assert_wait_deadline_with_leeway(&tcm_wait_chan, THREAD_UNINT,
	    TIMEOUT_URGENCY_SYS_CRITICAL, deadline, 0);
	thread_block(THREAD_CONTINUE_NULL);
}

static bool
tcm_wait_clear(vm_offset_t base, uint32_t off, uint32_t mask, unsigned us)
{
	for (unsigned i = 0; i < us; i++) {
		if (!(rd(base + off) & mask)) {
			return true;
		}
		tcm_wait_us(1);
	}
	return false;
}

/* ---- TLMM pins (preserves SM8850 EGPIO bits [12:11]) ------------------------------------------- */

static void
tcm_gpio(unsigned pin, unsigned func, unsigned pull, unsigned ma, int out)
{
	if (out >= 0) {
		wr(tcm.tlmm + TLMM_OFF(pin) + 4, out ? 2u : 0u);
	}
	uint32_t ctl = rd(tcm.tlmm + TLMM_OFF(pin)) & ~0x3ffu;
	ctl |= (pull & 3u) | ((func & 0xfu) << 2) | (((ma / 2u - 1u) & 7u) << 6) | (out >= 0 ? 0x200u : 0u);
	if (ctl & (1u << 11)) {
		ctl |= 1u << 12;        /* EGPIO_PRESENT -> keep pin with TLMM */
	}
	wr(tcm.tlmm + TLMM_OFF(pin), ctl);
}

static void
tcm_pins_save(void)
{
	if (tcm.pins_saved) {
		return;
	}
	tcm.saved_count = 0;
	for (unsigned i = 0; i < 4; i++) {
		tcm.saved_pins[tcm.saved_count++] = CFG->bus_pin[i];
	}
	tcm.saved_pins[tcm.saved_count++] = CFG->reset;
	tcm.saved_pins[tcm.saved_count++] = CFG->interrupt;
	if (CFG->analog_enable >= 0) {
		tcm.saved_pins[tcm.saved_count++] = (uint8_t)CFG->analog_enable;
	}
	for (unsigned i = 0; i < tcm.saved_count; i++) {
		unsigned p = tcm.saved_pins[i];
		tcm.saved_cfg[i] = rd(tcm.tlmm + TLMM_OFF(p));
		tcm.saved_io[i] = rd(tcm.tlmm + TLMM_OFF(p) + 4);
	}
	tcm.pins_saved = true;
}

static void
tcm_pins_dump(const char *when)
{
	say("synaptics_tcm: pins %s: miso(%u)=%#x/%u mosi(%u)=%#x/%u clk(%u)=%#x/%u cs(%u)=%#x/%u "
	    "rst(%u)=%#x/%u irq(%u)=%#x/%u",
	    when,
	    CFG->bus_pin[0], rd(tcm.tlmm + TLMM_OFF(CFG->bus_pin[0])), rd(tcm.tlmm + TLMM_OFF(CFG->bus_pin[0]) + 4) & 3u,
	    CFG->bus_pin[1], rd(tcm.tlmm + TLMM_OFF(CFG->bus_pin[1])), rd(tcm.tlmm + TLMM_OFF(CFG->bus_pin[1]) + 4) & 3u,
	    CFG->bus_pin[2], rd(tcm.tlmm + TLMM_OFF(CFG->bus_pin[2])), rd(tcm.tlmm + TLMM_OFF(CFG->bus_pin[2]) + 4) & 3u,
	    CFG->bus_pin[3], rd(tcm.tlmm + TLMM_OFF(CFG->bus_pin[3])), rd(tcm.tlmm + TLMM_OFF(CFG->bus_pin[3]) + 4) & 3u,
	    CFG->reset, rd(tcm.tlmm + TLMM_OFF(CFG->reset)), rd(tcm.tlmm + TLMM_OFF(CFG->reset) + 4) & 3u,
	    CFG->interrupt, rd(tcm.tlmm + TLMM_OFF(CFG->interrupt)), rd(tcm.tlmm + TLMM_OFF(CFG->interrupt) + 4) & 3u);
	if (CFG->analog_enable >= 0) {
		unsigned a = (unsigned)CFG->analog_enable;
		say(" avdd(%u)=%#x/%u\n", a, rd(tcm.tlmm + TLMM_OFF(a)), rd(tcm.tlmm + TLMM_OFF(a) + 4) & 3u);
	} else {
		say("\n");
	}
}

/* ---- GCC clocks -------------------------------------------------------------------------------- */

static bool
tcm_clk_on(uint32_t cbcr)
{
	return !(rd(tcm.gcc + cbcr) & 0x80000000u);
}

static int
tcm_clocks_enable(void)
{
	uint32_t vote_bits = 0;
	for (unsigned i = 0; i < 5; i++) {
		vote_bits |= 1u << CFG->vote[i];
	}
	wr(tcm.gcc + CFG->vote_register, rd(tcm.gcc + CFG->vote_register) | vote_bits);
	uint32_t branches[4] = { CFG->m_ahb_clock, CFG->s_ahb_clock, CFG->core_clock, CFG->core2x_clock };
	for (unsigned i = 0; i < 4; i++) {
		for (unsigned t = 0; t < 10000 && !tcm_clk_on(branches[i]); t++) {
			tcm_wait_us(1);
		}
		if (!tcm_clk_on(branches[i])) {
			say("synaptics_tcm: GCC branch %#x stayed off (val=%#x vote=%#x)\n",
			    branches[i], rd(tcm.gcc + branches[i]), rd(tcm.gcc + CFG->vote_register));
			return EIO;
		}
	}
	uint32_t r = CFG->se_rcg;
	unsigned level = 0;
	if (rd(tcm.gcc + r + 0x14) & 1u) {
		while (level < 8 && (rd(tcm.gcc + r + 0x1c + 4 * level) & 0x371fu) != 1u) {
			level++;
		}
		if (level == 8) {
			say("synaptics_tcm: no XO DFS level in RCG %#x\n", r);
			return EIO;
		}
	} else {
		uint32_t cfg = (rd(tcm.gcc + r + 4) & ~(0x371fu | (1u << 20))) | 1u;
		wr(tcm.gcc + r + 4, cfg);
		wr(tcm.gcc + r, rd(tcm.gcc + r) | 1u);
		if (!tcm_wait_clear(tcm.gcc + r, 0, 1u, 5000)) {
			say("synaptics_tcm: RCG %#x update timeout\n", r);
			return EIO;
		}
	}
	tcm.level = level;
	return 0;
}

/* ---- RPMh IOVDD supply (v2 and v3/v4.3 RSC) ---------------------------------------------------- */

static bool
tcm_rsc_sync(uint32_t off, uint32_t v)
{
	wr(tcm.rsc + off, v);
	for (unsigned i = 0; i < 1000; i++) {
		if (rd(tcm.rsc + off) == v) {
			return true;
		}
		tcm_wait_us(1);
	}
	return false;
}

static int
tcm_rpmh_send(const uint32_t *addrs, const uint32_t *vals, unsigned count)
{
	const struct hakios_board *board = hakios_board();
	bool locking = !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST);
	uint32_t id = rd(tcm.rsc + 0), config = rd(tcm.rsc + 0x0c);
	unsigned major = (id >> 16) & 0xffu;
	unsigned ntcs = (config >> (6u * RSC_DRV)) & 0x3fu;
	unsigned ncpt = (config >> 27) & 0x1fu;
	const struct tcm_rsc_layout *L = major >= 3 ? &rsc_v3 : (major == 2 ? &rsc_v2 : NULL);

	if (L == NULL || ntcs < RSC_ACTIVE_N || ntcs > 16 || ncpt < count || ncpt > 16) {
		say("synaptics_tcm: RSC v%u layout unusable (tcs=%u ncpt=%u)\n", major, ntcs, ncpt);
		return ENODEV;
	}
	if (locking) {
		hakios_rpmh_lock();
	}
	uint32_t tcs = board->rpmh.tcs_offset;
	uint32_t irq_st = rd(tcm.rsc + tcs + 4);
	int chosen = -1, fallback = -1;
	say("synaptics_tcm: RSC id=%#x (v%u.%u) cfg=%#x tcs=%u ncpt=%u irq_st=%#x\n",
	    id, major, (id >> 8) & 0xffu, config, ntcs, ncpt, irq_st);
	for (unsigned t = 0; t < RSC_ACTIVE_N; t++) {
		uint32_t b = tcs + t * RSC_TCS_STRIDE;
		uint32_t st = rd(tcm.rsc + b + L->status);
		uint32_t ctl = rd(tcm.rsc + b + L->control);
		uint32_t en = rd(tcm.rsc + b + L->enable);
		uint32_t wt = rd(tcm.rsc + b + L->wait);
		say("synaptics_tcm: ACTIVE TCS%u st=%#x ctl=%#x en=%#x wt=%#x\n", t, st, ctl, en, wt);
		if (st != 0 && st != 0xffffffffu) {
			if (fallback < 0) {
				fallback = (int)t;
			}
			if (chosen < 0 && ctl == 0 && en == 0 && wt == 0 && !(irq_st & (1u << t))) {
				chosen = (int)t;
			}
		}
	}
	if (chosen < 0) {
		chosen = fallback;
	}
	if (chosen < 0) {
		if (locking) {
			hakios_rpmh_unlock();
		}
		say("synaptics_tcm: no idle ACTIVE TCS in RSC\n");
		return EBUSY;
	}
	unsigned t = (unsigned)chosen;
	uint32_t b = tcs + t * RSC_TCS_STRIDE, bit = 1u << t;
	uint32_t irq_en = rd(tcm.rsc + tcs);
	int err = 0;
	if (!tcm_rsc_sync(tcs, irq_en & ~bit)) {
		err = EIO;
		goto out;
	}
	/* Clear any leftover UEFI RscDxe state on this idle TCS (as board/rpmh.h does) */
	wr(tcm.rsc + b + L->control, rd(tcm.rsc + b + L->control) & ~(1u << 24));
	wr(tcm.rsc + b + L->control, rd(tcm.rsc + b + L->control) & ~(1u << 16));
	wr(tcm.rsc + b + L->enable, 0);
	wr(tcm.rsc + b + L->wait, 0);
	wr(tcm.rsc + tcs + 8, bit);
	for (unsigned c = 0; c < count; c++) {
		uint32_t cmd = b + c * L->cmd_stride;
		if (!tcm_rsc_sync(cmd + L->msgid, RSC_WRITE_ACK) ||
		    !tcm_rsc_sync(cmd + L->addr, addrs[c]) ||
		    !tcm_rsc_sync(cmd + L->data, vals[c])) {
			err = EIO;
			goto out;
		}
	}
	uint32_t mask = (1u << count) - 1u;
	if (!tcm_rsc_sync(b + L->wait, mask) || !tcm_rsc_sync(b + L->enable, mask) ||
	    !tcm_rsc_sync(b + L->control, 0) || !tcm_rsc_sync(b + L->control, 1u << 16)) {
		err = EIO;
		goto out;
	}
	wr(tcm.rsc + b + L->control, (1u << 16) | (1u << 24));
	bool done = false;
	for (unsigned us = 0; us < 100000 && !done; us++) {
		bool all = true;
		for (unsigned c = 0; c < count; c++) {
			uint32_t cs = rd(tcm.rsc + b + L->cmd_status + c * L->cmd_stride);
			all &= cs != 0xffffffffu && (cs & 0x10100u) == 0x10100u;
		}
		done = all && rd(tcm.rsc + b + L->status) != 0;
		if (!done) {
			tcm_wait_us(1);
		}
	}
	(void)tcm_rsc_sync(b + L->control, 1u << 16);
	(void)tcm_rsc_sync(b + L->control, 0);
	(void)tcm_rsc_sync(b + L->enable, 0);
	(void)tcm_rsc_sync(b + L->wait, 0);
	wr(tcm.rsc + tcs + 8, bit);
	(void)tcm_rsc_sync(tcs, irq_en);
	if (!done) {
		err = ETIMEDOUT;
	}
out:
	if (locking) {
		hakios_rpmh_unlock();
	}
	return err;
}

static int
tcm_iovdd_on(void)
{
	const struct hakios_board *board = hakios_board();
	if (CFG->io_supply == NULL || CFG->io_supply[0] == '\0') {
		return 0;
	}
	tcm.rsc = ml_io_map(board->rpmh.rsc, 0x10000);
	tcm.cmd_db = ml_io_map_wcomb(board->rpmh.cmd_db, board->rpmh.cmd_db_size);
	if (tcm.rsc == 0 || tcm.cmd_db == 0) {
		return ENOMEM;
	}
	const struct cmd_db_header *db = (const struct cmd_db_header *)tcm.cmd_db;
	if (!hakios_cmd_db_valid(db)) {
		say("synaptics_tcm: invalid cmd-db magic\n");
		return ENODEV;
	}
	uint32_t addr = hakios_cmd_db_address(db, board->rpmh.cmd_db_size, CFG->io_supply);
	if (addr == 0 || ((addr >> 16) & 0xfu) != 4u) {
		say("synaptics_tcm: RPMh regulator %s not found (addr=%#x)\n", CFG->io_supply, addr);
		return ENODEV;
	}
	uint32_t addrs[3] = { addr + 0, addr + 8, addr + 4 };
	uint32_t vals[3] = { 1800, 7, 1 };
	int err = tcm_rpmh_send(addrs, vals, 3);
	say("synaptics_tcm: RPMh %s (addr=%#x) 1800 mV -> %d\n", CFG->io_supply, addr, err);
	if (err == 0) {
		tcm.io_supply_addr = addr;
	}
	return err;
}

static void
tcm_iovdd_off(void)
{
	if (tcm.io_supply_addr == 0 || tcm.rsc == 0) {
		return;
	}
	uint32_t addr = tcm.io_supply_addr + 4, off = 0;
	tcm.io_supply_addr = 0;
	(void)tcm_rpmh_send(&addr, &off, 1);
}

/* ---- SMMU stream match + GPI DMA --------------------------------------------------------------- */

static void
tcm_dma_sync(uint32_t off, uint32_t len)
{
	vm_offset_t from = (tcm.dma + off) & ~(vm_offset_t)63u;
	vm_offset_t end = (tcm.dma + off + len + 63u) & ~(vm_offset_t)63u;
	FlushPoC_DcacheRegion(from, (size_t)(end - from));
	__asm__ volatile("dsb sy" ::: "memory");
}

static uint32_t
tcm_gstate(uint32_t ctx)
{
	return (rd(tcm.gpi + ctx) >> 20) & 0xfu;
}

static bool
tcm_gpi_cmd(uint32_t reg, uint32_t v, uint32_t ctx, uint32_t want)
{
	wr(tcm.gpi + GPI_GPII + reg, v);
	for (unsigned i = 0; i < 50000; i++) {
		uint32_t st = tcm_gstate(ctx);
		if (st == want) {
			wr(tcm.gpi + GPI_GPII + 0xa0, rd(tcm.gpi + GPI_GPII + 0x90));
			wr(tcm.gpi + GPI_GPII + 0xa4, rd(tcm.gpi + GPI_GPII + 0x94));
			return true;
		}
		if (st == 0xfu) {
			break;
		}
		tcm_wait_us(1);
	}
	say("synaptics_tcm: GPI cmd %#x -> state %#x (want %u), errlog %#x\n",
	    v, tcm_gstate(ctx), want, rd(tcm.gpi + GPI_GPII + 0x200));
	return false;
}

static int
tcm_smmu_setup(void)
{
	uint16_t sids[2] = { CFG->gpi_stream, CFG->qup_stream };
	uint16_t ufs_sid = CFG->ufs_stream;
	uint32_t scr0 = rd(tcm.smmu + 0x000);
	uint32_t idr0 = rd(tcm.smmu + 0x020);
	uint32_t idr1 = rd(tcm.smmu + 0x024);
	uint32_t nsmr = idr0 & 0xffu;
	bool wide = (scr0 & (1u << 3)) != 0;

	say("synaptics_tcm: SMMU scr0=%#x idr0=%#x idr1=%#x nsmr=%u wide=%d\n",
	    scr0, idr0, idr1, nsmr, wide);
	if ((scr0 & 1u) != 0 || (scr0 & (1u << 10)) == 0) {
		say("synaptics_tcm: SMMU %s; DMA passes without SMR programming\n",
		    (scr0 & 1u) ? "disabled" : "bypasses unmatched streams");
		return 0;
	}

	uint32_t s2cr = 0;
	bool found_ufs = false, found_any = false;
	unsigned logged = 0;
	for (unsigned i = 0; i < nsmr && (0x800 + 4 * i) < 0xc00; i++) {
		uint32_t smr = rd(tcm.smmu + 0x800 + 4 * i);
		uint32_t cur_s2cr = rd(tcm.smmu + 0xc00 + 4 * i);
		bool valid = wide ? ((cur_s2cr & (1u << 10)) != 0) : ((smr & 0x80000000u) != 0);
		if (!valid) {
			continue;
		}
		if (logged++ < 12) {
			say("synaptics_tcm: SMMU active SMR%u smr=%#x s2cr=%#x\n", i, smr, cur_s2cr);
		}
		uint32_t mask = wide ? 0xffffu : 0x7fffu;
		uint32_t type = (cur_s2cr >> 16) & 3u;
		if ((((uint32_t)ufs_sid ^ smr) & ~(smr >> 16) & mask) == 0 && type <= 1u) {
			s2cr = cur_s2cr;
			found_ufs = true;
		} else if (!found_ufs && !found_any && type <= 1u) {
			s2cr = cur_s2cr;
			found_any = true;
		}
	}
	if (!found_ufs && !found_any) {
		s2cr = (1u << 16) | (wide ? (1u << 10) : 0u);   /* S2CR TYPE=1 (BYPASS) */
		say("synaptics_tcm: no existing bypass/UEFI SMR; trying S2CR BYPASS %#x\n", s2cr);
	} else {
		say("synaptics_tcm: using template S2CR %#x (%s)\n", s2cr, found_ufs ? "UFS" : "existing active SMR");
	}
	for (unsigned j = 0; j < 2; j++) {
		unsigned i, freei = ~0u;
		uint32_t mask = wide ? 0xffffu : 0x7fffu;
		for (i = 0; i < nsmr && (0x800 + 4 * i) < 0xc00; i++) {
			uint32_t smr = rd(tcm.smmu + 0x800 + 4 * i);
			uint32_t cur_s2cr = rd(tcm.smmu + 0xc00 + 4 * i);
			bool valid = wide ? ((cur_s2cr & (1u << 10)) != 0) : ((smr & 0x80000000u) != 0);
			if (!valid) {
				if (freei == ~0u) {
					freei = i;
				}
				continue;
			}
			if ((((uint32_t)sids[j] ^ smr) & ~(smr >> 16) & mask) == 0) {
				break;
			}
		}
		if (i < nsmr && (0x800 + 4 * i) < 0xc00) {
			say("synaptics_tcm: SMMU sid %#x already matched by SMR %u (S2CR %#x)\n",
			    sids[j], i, rd(tcm.smmu + 0xc00 + 4 * i));
			continue;
		}
		if (freei == ~0u) {
			say("synaptics_tcm: no free SMMU SMR for sid %#x\n", sids[j]);
			return ENOSPC;
		}
		wr(tcm.smmu + 0xc00 + 4 * freei, s2cr | (wide ? (1u << 10) : 0u));
		wr(tcm.smmu + 0x800 + 4 * freei, (wide ? 0u : 0x80000000u) | sids[j]);
		say("synaptics_tcm: SMMU SMR %u = sid %#x -> smr=%#x s2cr=%#x\n",
		    freei, sids[j], rd(tcm.smmu + 0x800 + 4 * freei), rd(tcm.smmu + 0xc00 + 4 * freei));
	}
	return 0;
}

static void
tcm_gpi_stop(void)
{
	if (!tcm.gpi_open || tcm.gpi == 0) {
		return;
	}
	for (unsigned k = 0; k < 2; k++) {
		if (tcm_gstate(GPI_CH(k)) == 2) {
			(void)tcm_gpi_cmd(0x08, (2u << 24) | k, GPI_CH(k), 3);
		}
		if (tcm_gstate(GPI_CH(k))) {
			(void)tcm_gpi_cmd(0x08, (9u << 24) | k, GPI_CH(k), 1);
			wr(tcm.gpi + GPI_GPII + 0x08, (10u << 24) | k);
			tcm_wait_us(500);
		}
	}
	if (tcm_gstate(GPI_EV)) {
		(void)tcm_gpi_cmd(0x10, 9u << 24, GPI_EV, 1);
		wr(tcm.gpi + GPI_GPII + 0x10, 10u << 24);
		tcm_wait_us(500);
	}
	tcm.gpi_open = false;
}

static int
tcm_gpi_init(void)
{
	uint32_t lo = (uint32_t)tcm.dma_pa, hi = (uint32_t)(tcm.dma_pa >> 32);

	for (unsigned k = 0; k < 2; k++) {
		if (tcm_gstate(GPI_CH(k)) == 2) {
			(void)tcm_gpi_cmd(0x08, (2u << 24) | k, GPI_CH(k), 3);
		}
		if (tcm_gstate(GPI_CH(k))) {
			(void)tcm_gpi_cmd(0x08, (9u << 24) | k, GPI_CH(k), 1);
			wr(tcm.gpi + GPI_GPII + 0x08, (10u << 24) | k);
			tcm_wait_us(1000);
		}
	}
	if (tcm_gstate(GPI_EV)) {
		(void)tcm_gpi_cmd(0x10, 9u << 24, GPI_EV, 1);
		wr(tcm.gpi + GPI_GPII + 0x10, 10u << 24);
		tcm_wait_us(1000);
	}
	bzero((void *)tcm.dma, TCM_DMA_SIZE);
	tcm_dma_sync(0, TCM_DMA_SIZE);
	wr(tcm.gpi + GPI_GPII + 0x88, 0x4f);
	wr(tcm.gpi + GPI_GPII + 0xb8, 1);
	wr(tcm.gpi + GPI_GPII + 0x98, 3);
	wr(tcm.gpi + GPI_GPII + 0x9c, 1);
	wr(tcm.gpi + GPI_GPII + 0x108, 1);
	wr(tcm.gpi + GPI_GPII + 0x120, 0xf);
	wr(tcm.gpi + GPI_GPII + 0x188, 0);
	wr(tcm.gpi + GPI_GPII + 0x18c, 0);
	wr(tcm.gpi + GPI_GPII + 0x400, 0);
	wr(tcm.gpi + GPI_GPII + 0x404, 0);
	wr(tcm.gpi + GPI_GPII + 0x180, 1);
	wr(tcm.gpi + GPI_GPII + 0x200, 0);
	if (!tcm_gpi_cmd(0x10, 0, GPI_EV, 1)) {
		return EIO;
	}
	wr(tcm.gpi + GPI_EV + 0x00, 0x10010002u);
	wr(tcm.gpi + GPI_EV + 0x04, TCM_EVRING_LEN * 16);
	wr(tcm.gpi + GPI_EV + 0x08, lo + TCM_EV_OFF);
	wr(tcm.gpi + GPI_EV + 0x0c, hi);
	wr(tcm.gpi + GPI_EVDB + 4, hi);
	for (uint32_t o = 0x20; o <= 0x34; o += 4) {
		wr(tcm.gpi + GPI_EV + o, 0);
	}
	tcm.evrp = 0;
	wr(tcm.gpi + GPI_EVDB, lo + TCM_EV_OFF + TCM_EVRING_LEN * 16 - 16);
	for (unsigned k = 0; k < 2; k++) {
		if (!tcm_gpi_cmd(0x08, k, GPI_CH(k), 1)) {
			return EIO;
		}
		wr(tcm.gpi + GPI_CH(k) + 0x00, k ? 0x10000002u : 0x1000000au);
		wr(tcm.gpi + GPI_CH(k) + 0x04, TCM_RING_LEN * 16);
		wr(tcm.gpi + GPI_CH(k) + 0x08, lo + TCM_RING_OFF(k));
		wr(tcm.gpi + GPI_CH(k) + 0x0c, hi);
		wr(tcm.gpi + GPI_CHDB(k) + 4, hi);
		/* SCRATCH_0: pair channel, protocol 1 (SPI), SE 0 */
		wr(tcm.gpi + GPI_CH(k) + 0x60, k ? 0x00000010u : 0x00010010u);
		wr(tcm.gpi + GPI_CH(k) + 0x64, 0);
		wr(tcm.gpi + GPI_CH(k) + 0x68, 0);
		wr(tcm.gpi + GPI_CH(k) + 0x6c, 0);
		wr(tcm.gpi + GPI_CH(k) + 0x5c, 1);
		tcm.wp[k] = 0;
	}
	for (unsigned k = 0; k < 2; k++) {
		if (!tcm_gpi_cmd(0x08, (1u << 24) | k, GPI_CH(k), 2)) {
			return EIO;
		}
	}
	tcm.gpi_open = true;
	return 0;
}

static int
tcm_se_init(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t fw = rd(tcm.se + SE_FW_REV);
	if (((fw >> 8) & 0xffu) != 1u) {
		say("synaptics_tcm: SE firmware %#x is not SPI\n", fw);
		return ENODEV;
	}
	if (rd(tcm.se + SE_STATUS) & 1u) {
		say("synaptics_tcm: SE busy (status=%#x)\n", rd(tcm.se + SE_STATUS));
		return EBUSY;
	}
	wr(tcm.se + SE_GSI_EVENT_EN, 0);
	wr(tcm.se + SE_M_IRQ_CLR, 0xffffffffu);
	wr(tcm.se + SE_S_IRQ_CLR, 0xffffffffu);
	wr(tcm.se + SE_DMA_TX_CLR, 0xffffffffu);
	wr(tcm.se + SE_DMA_RX_CLR, 0xffffffffu);
	wr(tcm.se + SE_CGC_CTRL, rd(tcm.se + SE_CGC_CTRL) | 0x7fu);
	wr(tcm.se + SE_HW_EVENTS, rd(tcm.se + SE_HW_EVENTS) | 0xfu);
	wr(tcm.se + SE_OUTPUT_CTRL, 0x7fu);
	wr(tcm.se + SE_FORCE_DEFAULT, 1);
	wr(tcm.se + SE_IRQ_EN, 0);
	wr(tcm.se + SE_M_IRQ_EN, rd(tcm.se + SE_M_IRQ_EN) &
	    ~((1u << 0) | (1u << 26) | (1u << 27) | (1u << 30)));
	wr(tcm.se + SE_S_IRQ_EN, rd(tcm.se + SE_S_IRQ_EN) & ~1u);
	wr(tcm.se + SE_DMA_MODE, 1);
	wr(tcm.se + SE_GSI_EVENT_EN, rd(tcm.se + SE_GSI_EVENT_EN) | 0xfu);

	uint32_t gpi_pa = CFG->gpi - CFG->gpi_ee_offset + 0x20000u + 0x4000u * CFG->gpii;
	tcm.smmu = ml_io_map(board->smmu.apps, 0x1000);
	tcm.gpi = ml_io_map(gpi_pa, 0x4000);
	if (tcm.smmu == 0 || tcm.gpi == 0) {
		return ENOMEM;
	}
	int err = tcm_smmu_setup();
	if (err != 0) {
		return err;
	}
	if (kmem_alloc_contig(kernel_map, &tcm.dma, TCM_DMA_SIZE, PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		say("synaptics_tcm: failed to allocate DMA page\n");
		return ENOMEM;
	}
	tcm.dma_pa = kvtophys(tcm.dma);
	if (tcm.dma_pa == 0 || tcm.dma_pa + TCM_DMA_SIZE > (1ULL << 36)) {
		say("synaptics_tcm: DMA PA %#llx outside 36-bit SMMU window\n", tcm.dma_pa);
		return ENOMEM;
	}
	if ((err = tcm_gpi_init()) != 0) {
		return err;
	}
	say("synaptics_tcm: SE SPI over GPII %u (pa=%#x), DMA pa=%#llx, DFS level %u, %u kHz\n",
	    CFG->gpii, gpi_pa, tcm.dma_pa, tcm.level, 19200u / TCM_SPI_DIV);
	return 0;
}

static void
tcm_tre(unsigned k, uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3)
{
	uint32_t off = TCM_RING_OFF(k) + 16 * tcm.wp[k];
	volatile uint32_t *t = (volatile uint32_t *)(tcm.dma + off);
	t[0] = d0;
	t[1] = d1;
	t[2] = d2;
	t[3] = d3;
	tcm_dma_sync(off, 16);
	tcm.wp[k] = (tcm.wp[k] + 1) % TCM_RING_LEN;
}

static void
tcm_ring_db(unsigned k)
{
	__asm__ volatile("dsb sy" ::: "memory");
	wr(tcm.gpi + GPI_CHDB(k), (uint32_t)tcm.dma_pa + TCM_RING_OFF(k) + 16 * tcm.wp[k]);
}

static int
tcm_gpi_wait(unsigned want)
{
	unsigned seen = 0;
	for (unsigned us = 0; us < 50000; us++) {
		uint32_t hw = rd(tcm.gpi + GPI_EV + 0x10);
		bool bad = false;
		while (hw != (uint32_t)tcm.dma_pa + TCM_EV_OFF + 16 * tcm.evrp) {
			uint32_t off = TCM_EV_OFF + 16 * tcm.evrp;
			tcm_dma_sync(off, 16);
			volatile uint32_t *e = (volatile uint32_t *)(tcm.dma + off);
			uint32_t d2 = e[2], d3 = e[3];
			tcm.evrp = (tcm.evrp + 1) % TCM_EVRING_LEN;
			unsigned code = d2 >> 24, type = (d3 >> 16) & 0xffu, ch = d3 >> 24;
			if (code == 16 || type == 0xffu || ch >= 2) {
				bad = true;
				say("synaptics_tcm: GPI error event %#x %#x\n", d2, d3);
			} else if (type == 0x22u && code == 2u) {
				seen |= 1u << ch;
			}
		}
		wr(tcm.gpi + GPI_EVDB, (uint32_t)tcm.dma_pa + TCM_EV_OFF +
		    16 * ((tcm.evrp + TCM_EVRING_LEN - 1) % TCM_EVRING_LEN));
		wr(tcm.gpi + GPI_GPII + 0xc0, 1);
		if (bad) {
			return EIO;
		}
		if ((seen & want) == want) {
			return 0;
		}
		tcm_wait_us(1);
	}
	return ETIMEDOUT;
}

static int
tcm_spi(const uint8_t *tx, uint8_t *rx, unsigned n)
{
	if (tcm.dead || n == 0 || n > TCM_XFER_MAX) {
		return EIO;
	}
	uint8_t *txb = (uint8_t *)(tcm.dma + TCM_TXB_OFF);
	uint8_t *rxb = (uint8_t *)(tcm.dma + TCM_RXB_OFF);
	if (tx != NULL) {
		memcpy(txb, tx, n);
	} else {
		memset(txb, 0xff, n);
	}
	tcm_dma_sync(TCM_TXB_OFF, n);
	tcm_dma_sync(TCM_RXB_OFF, n);
	uint32_t hi = (uint32_t)(tcm.dma_pa >> 32);
	tcm_tre(1, (uint32_t)tcm.dma_pa + TCM_RXB_OFF, hi, n, 0x00100200u);
	tcm_tre(0, 0x03000004u, 0, (tcm.level << 16) | TCM_SPI_DIV, 0x00220001u);
	tcm_tre(0, 3u, 0, n, 0x00200801u);
	tcm_tre(0, (uint32_t)tcm.dma_pa + TCM_TXB_OFF, hi, n, 0x00100200u);
	tcm_ring_db(1);
	tcm_ring_db(0);
	int err = tcm_gpi_wait(3u);
	if (err != 0) {
		static unsigned fails;
		if (fails++ < 10) {
			say("synaptics_tcm: SPI GPI err %d (n=%u) ch0=%#x ch1=%#x errlog=%#x\n",
			    err, n, rd(tcm.gpi + GPI_CH(0)), rd(tcm.gpi + GPI_CH(1)),
			    rd(tcm.gpi + GPI_GPII + 0x200));
		}
		if (tcm_gpi_init() != 0) {
			tcm.dead = true;
		}
		return err;
	}
	tcm_dma_sync(TCM_RXB_OFF, n);
	if (rx != NULL) {
		memcpy(rx, rxb, n);
	}
	return 0;
}

/* ---- TouchComm v1 / v2 protocol ---------------------------------------------------------------- */

static uint8_t
tc_crc6(const uint8_t *p, unsigned bits)
{
	static const uint16_t table[16] = {
		0, 268, 536, 788, 1072, 1340, 1576, 1828,
		2144, 2412, 2680, 2932, 3152, 3420, 3656, 3908
	};
	uint16_t r = 0x3f << 2;
	for (; bits > 8; bits -= 8) {
		r ^= *p++;
		r = (uint16_t)((r << 4) ^ table[(r >> 4) & 0xf]);
		r = (uint16_t)((r << 4) ^ table[(r >> 4) & 0xf]);
	}
	if (bits > 0) {
		uint16_t x = *p;
		while (bits--) {
			if (x & 0x80) {
				r ^= 0x80;
			}
			x <<= 1;
			r <<= 1;
			if (r & 0x100) {
				r ^= 0x03 << 2;
			}
		}
	}
	return (uint8_t)((r >> 2) & 0x3f);
}

static uint16_t
tc_crc16(const uint8_t *p, unsigned n, uint16_t r)
{
	while (n--) {
		r ^= (uint16_t)(*p++ << 8);
		for (int i = 0; i < 8; i++) {
			r = (r & 0x8000) ? (uint16_t)((r << 1) ^ 0x1021) : (uint16_t)(r << 1);
		}
	}
	return r;
}

static unsigned
le16(const uint8_t *p)
{
	return (unsigned)p[0] | ((unsigned)p[1] << 8);
}

static void
tc_hex(const char *what, const uint8_t *p, unsigned n)
{
	say("synaptics_tcm: %s (%u):", what, n);
	for (unsigned i = 0; i < n && i < 32; i++) {
		say(" %02x", p[i]);
	}
	say("%s\n", n > 32 ? " ..." : "");
}

static int
tc1_read(uint8_t *code)
{
	uint8_t h[4];
	int err = tcm_spi(NULL, h, 4);
	if (err != 0) {
		return err;
	}
	if (h[0] != TC_MARKER) {
		return EIO;
	}
	unsigned len = le16(h + 2);
	*code = h[1];
	tcm.msg_len = 0;
	if (len == 0) {
		return 0;
	}
	if (len > TCM_MSG_MAX || len + 6 > TCM_XFER_MAX) {
		return EIO;
	}
	unsigned n = 2 + len + 1 + (tcm.crc ? 2 : 0);
	if ((err = tcm_spi(NULL, tcm_xfer_buf, n)) != 0) {
		return err;
	}
	if (tcm_xfer_buf[0] != TC_MARKER || tcm_xfer_buf[1] != TC_CONTINUED) {
		return EIO;
	}
	memcpy(tcm.msg, tcm_xfer_buf + 2, len);
	tcm.msg_len = len;
	return 0;
}

static int
tc1_write(uint8_t cmd, const uint8_t *pl, unsigned n)
{
	uint8_t b[64];
	if (n + 5 > sizeof(b)) {
		return EINVAL;
	}
	b[0] = cmd;
	b[1] = (uint8_t)n;
	b[2] = (uint8_t)(n >> 8);
	if (n != 0) {
		memcpy(b + 3, pl, n);
	}
	unsigned size = n + 3;
	if (tcm.crc) {
		uint16_t c = tc_crc16(b, size, 0xffff);
		b[size++] = (uint8_t)c;
		b[size++] = (uint8_t)(c >> 8);
	}
	return tcm_spi(b, NULL, size);
}

static int
tc2_write(uint8_t cmd, const uint8_t *pl, unsigned n, bool resend)
{
	uint8_t b[64];
	if (n + 6 > sizeof(b)) {
		return EINVAL;
	}
	if (resend) {
		tcm.seq--;
	}
	b[0] = cmd;
	b[1] = (uint8_t)n;
	b[2] = (uint8_t)(n >> 8);
	b[3] = (uint8_t)((tcm.seq++ & 1u) << 6);
	b[3] |= tc_crc6(b, 26);
	unsigned size = 4;
	if (n != 0) {
		memcpy(b + 4, pl, n);
		size += n;
		uint16_t c = tc_crc16(b, size, 0xffff);
		b[size++] = (uint8_t)(c >> 8);
		b[size++] = (uint8_t)c;
	}
	return tcm_spi(b, NULL, size);
}

static int
tc2_response(uint8_t *code)
{
	uint8_t h[4];
	int err = tcm_spi(NULL, h, 4);
	if (err != 0) {
		return err;
	}
	if (tc_crc6(h, 32) != 0) {
		return EIO;
	}
	unsigned len = le16(h + 1), off = 0, retries = 0;
	*code = h[0];
	tcm.msg_len = 0;
	if (len > TCM_MSG_MAX) {
		return EIO;
	}
	bool retry = false;
	while (off < len) {
		unsigned room = (tcm.max_rd ? tcm.max_rd : 256) - 6;
		unsigned chunk = len - off;
		if (chunk > room) {
			chunk = room;
		}
		if ((err = tc2_write(retry ? CMD_V2_RETRY : CMD_V2_ACK, NULL, 0, false)) != 0 ||
		    (err = tcm_spi(NULL, tcm_xfer_buf, chunk + 6)) != 0) {
			return err;
		}
		if (tc_crc6(tcm_xfer_buf, 32) != 0 || tc_crc16(tcm_xfer_buf, chunk + 6, 0xffff) != 0) {
			if (++retries > 5) {
				return EIO;
			}
			retry = true;
			continue;
		}
		retry = false;
		retries = 0;
		memcpy(tcm.msg + off, tcm_xfer_buf + 4, chunk);
		off += chunk;
	}
	tcm.msg_len = len;
	return 0;
}

static int
tc2_exchange(uint8_t cmd, const uint8_t *pl, unsigned n, uint8_t *code)
{
	int err = 0;
	for (unsigned tries = 0; tries < 5; tries++) {
		if ((err = tc2_write(cmd, pl, n, tries > 0)) != 0) {
			return err;
		}
		tcm_wait_us(200);
		err = tc2_response(code);
		if (err == 0 && *code != 0x08 && *code != 0xfe) {
			return 0;
		}
		tcm_wait_us(1000);
	}
	return err ? err : EIO;
}

static int
tc_read(uint8_t *code)
{
	return tcm.version == 1 ? tc1_read(code) : tc2_exchange(CMD_V2_GET_REPORT, NULL, 0, code);
}

static void tc_touch_report(const uint8_t *r, unsigned n);
static void tc_thp_frame(const uint8_t *f, unsigned n);

static void
tc_report(uint8_t code)
{
	tcm.reports++;
	if (code == TC_TOUCH) {
		tcm.touch_reports++;
		tc_touch_report(tcm.msg, tcm.msg_len);
		return;
	}
	if (code == TC_THP_FRAME && tcm.thp) {
		tc_thp_frame(tcm.msg, tcm.msg_len);
	}
	if (!(tcm.codes_seen[code >> 5] & (1u << (code & 31)))) {
		tcm.codes_seen[code >> 5] |= 1u << (code & 31);
		say("synaptics_tcm: first report %#x (len=%u)\n", code, tcm.msg_len);
	}
}

static int
tc_command(uint8_t cmd, const uint8_t *pl, unsigned n, uint8_t *resp)
{
	uint8_t code = 0;
	int err;

	if (tcm.version == 1) {
		err = tc1_write(cmd, pl, n);
	} else {
		err = tc2_exchange(cmd, pl, n, &code);
		if (err == 0 && code != TC_ACK && code < TC_IDENTIFY) {
			*resp = code;
			return code == TC_OK ? 0 : EIO;
		}
		if (err == 0 && code == TC_IDENTIFY && cmd == CMD_IDENTIFY) {
			*resp = code;
			return 0;
		}
		if (err == 0 && code >= TC_IDENTIFY) {
			tc_report(code);
		}
	}
	if (err != 0) {
		return err;
	}
	for (unsigned t = 0; t < 300 && !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST); t++) {
		wait_ms(10);
		if ((err = tc_read(&code)) != 0) {
			continue;
		}
		if (code == 0 || code == TC_NO_REPORT || code == TC_ACK) {
			continue;
		}
		if (code >= TC_IDENTIFY) {
			if (code == TC_IDENTIFY && cmd == CMD_IDENTIFY) {
				*resp = code;
				return 0;
			}
			tc_report(code);
			continue;
		}
		*resp = code;
		return code == TC_OK ? 0 : EIO;
	}
	say("synaptics_tcm: command %#x timed out\n", cmd);
	return ETIMEDOUT;
}

static int
tc_identify_parse(void)
{
	if (tcm.msg_len < 24) {
		tc_hex("identify too short", tcm.msg, tcm.msg_len);
		return EIO;
	}
	char part[17];
	memcpy(part, tcm.msg + 2, 16);
	part[16] = '\0';
	for (unsigned i = 0; i < 16; i++) {
		if (part[i] && (part[i] < 0x20 || part[i] > 0x7e)) {
			part[i] = '?';
		}
	}
	tcm.max_wr = le16(tcm.msg + 22);
	tcm.max_rd = tcm.msg_len >= 26 ? le16(tcm.msg + 24) : 0;
	if (tcm.max_rd && tcm.max_rd < 16) {
		tcm.max_rd = 0;
	}
	if (tcm.max_rd > TCM_XFER_MAX) {
		tcm.max_rd = TCM_XFER_MAX;
	}
	uint32_t build = tcm.msg[18] | ((uint32_t)tcm.msg[19] << 8) |
	    ((uint32_t)tcm.msg[20] << 16) | ((uint32_t)tcm.msg[21] << 24);
	say("synaptics_tcm: identify: TouchComm v%u ver %u mode %#x part \"%s\" build %u max_wr %u max_rd %u\n",
	    tcm.version, tcm.msg[0], tcm.msg[1], part, build, tcm.max_wr, tcm.max_rd);
	if (tcm.msg[1] != 0x01) {
		say("synaptics_tcm: not in application firmware (mode %#x)\n", tcm.msg[1]);
		return ENODEV;
	}
	return 0;
}

static int
tc_detect(void)
{
	uint8_t h[4], code = 0;
	int err = tcm_spi(NULL, h, 4);
	if (err != 0) {
		return err;
	}
	tc_hex("first header", h, 4);
	if (h[0] == TC_MARKER) {
		tcm.version = 1;
		tcm.crc = true;
		if (h[1] == TC_IDENTIFY) {
			unsigned len = le16(h + 2);
			unsigned n = 2 + len + 3;
			if (len < 24 || len > 64) {
				return EIO;
			}
			if ((err = tcm_spi(NULL, tcm_xfer_buf, n)) != 0) {
				return err;
			}
			if (tcm_xfer_buf[0] != TC_MARKER || tcm_xfer_buf[1] != TC_CONTINUED) {
				return EIO;
			}
			memcpy(tcm.msg, tcm_xfer_buf + 2, len);
			tcm.msg_len = len;
			tcm.crc = !(tcm_xfer_buf[2 + len + 1] == TC_PAD && tcm_xfer_buf[2 + len + 2] == TC_PAD);
		} else {
			tcm.crc = false;
			if ((err = tc_command(CMD_IDENTIFY, NULL, 0, &code)) != 0) {
				return err;
			}
		}
		say("synaptics_tcm: TouchComm v1 (CRC %s)\n", tcm.crc ? "on" : "off");
	} else if (tc_crc6(h, 32) == 0 && !(h[0] == 0 && h[1] == 0 && h[2] == 0)) {
		tcm.version = 2;
		if ((err = tc_command(CMD_IDENTIFY, NULL, 0, &code)) != 0) {
			return err;
		}
		say("synaptics_tcm: TouchComm v2\n");
	} else {
		say("synaptics_tcm: no TouchComm header (%02x %02x %02x %02x)\n", h[0], h[1], h[2], h[3]);
		return ENODEV;
	}
	return tc_identify_parse();
}

static int
tc_setup(void)
{
	uint8_t code = 0;
	int err;

	if ((err = tc_command(CMD_APP_INFO, NULL, 0, &code)) != 0) {
		say("synaptics_tcm: app_info failed %d (code %#x)\n", err, code);
		return err;
	}
	if (tcm.msg_len < 38) {
		return EIO;
	}
	tcm.max_x = le16(tcm.msg + 32);
	tcm.max_y = le16(tcm.msg + 34);
	tcm.max_objects = le16(tcm.msg + 36);
	tcm.rows = tcm.msg_len >= 44 ? le16(tcm.msg + 40) : CFG->rows;
	tcm.cols = tcm.msg_len >= 44 ? le16(tcm.msg + 42) : CFG->cols;
	say("synaptics_tcm: app_info: ver %u max %u x %u objects %u image %u x %u\n",
	    le16(tcm.msg), tcm.max_x, tcm.max_y, tcm.max_objects, tcm.rows, tcm.cols);
	if (tcm.max_objects == 0 || tcm.max_objects > TCM_MAX_CONTACTS) {
		tcm.max_objects = TCM_MAX_CONTACTS;
	}
	if (tcm.max_x == 0 || tcm.max_y == 0) {
		return EIO;
	}
	if ((err = tc_command(CMD_GET_TOUCH_CFG, NULL, 0, &code)) != 0) {
		say("synaptics_tcm: touch_config failed %d (code %#x)\n", err, code);
		return err;
	}
	tcm.config_len = tcm.msg_len < sizeof(tcm.config) ? tcm.msg_len : sizeof(tcm.config);
	memcpy(tcm.config, tcm.msg, tcm.config_len);
	if (tcm.config_len == 0) {
		return EIO;
	}
	uint8_t r = TC_THP_FRAME;
	if (!tcm.thp) {
		err = tc_command(CMD_DISABLE_REPORT, &r, 1, &code);
		say("synaptics_tcm: disable report %#x -> %d (code %#x)\n", r, err, code);
	}
	r = TC_TOUCH;
	err = tc_command(CMD_ENABLE_REPORT, &r, 1, &code);
	say("synaptics_tcm: enable report %#x -> %d (code %#x)%s\n",
	    r, err, code, tcm.thp ? " (THP 0xc0 fallback active)" : "");
	return 0;
}

/* ---- Contact delivery to /dev/hakios-touch (0..65535 normalized) ------------------------------- */

static void
tcm_deliver(uint32_t mask, const int *px, const int *py)
{
	/* Lift contacts that disappeared first */
	for (unsigned id = 0; id < TCM_MAX_CONTACTS; id++) {
		uint32_t bit = 1u << id;
		if ((tcm.active & bit) && !(mask & bit)) {
			hakios_touch_post(HAKIOS_TOUCH_UP, id, tcm.hx[id], tcm.hy[id]);
		}
	}
	for (unsigned id = 0; id < TCM_MAX_CONTACTS; id++) {
		uint32_t bit = 1u << id;
		if (!(mask & bit)) {
			continue;
		}
		int x_clamped = px[id] < 0 ? 0 : (px[id] > (int)tcm.panel_x ? (int)tcm.panel_x : px[id]);
		int y_clamped = py[id] < 0 ? 0 : (py[id] > (int)tcm.panel_y ? (int)tcm.panel_y : py[id]);
		uint32_t hx = (uint32_t)((uint64_t)x_clamped * 65535u / (tcm.panel_x ? tcm.panel_x : 1u));
		uint32_t hy = (uint32_t)((uint64_t)y_clamped * 65535u / (tcm.panel_y ? tcm.panel_y : 1u));
		if (tcm.flip & 1u) {
			hx = 65535u - hx;
		}
		if (tcm.flip & 2u) {
			hy = 65535u - hy;
		}
		if (!(tcm.active & bit)) {
			if (tcm.trace && tcm.trace_logs < 40) {
				tcm.trace_logs++;
				say("synaptics_tcm: finger %u down at %d,%d -> %u,%u\n", id, x_clamped, y_clamped, hx, hy);
			}
			hakios_touch_post(HAKIOS_TOUCH_DOWN, id, hx, hy);
		} else if (tcm.hx[id] != hx || tcm.hy[id] != hy) {
			hakios_touch_post(HAKIOS_TOUCH_MOVE, id, hx, hy);
		}
		tcm.px[id] = x_clamped;
		tcm.py[id] = y_clamped;
		tcm.hx[id] = hx;
		tcm.hy[id] = hy;
	}
	tcm.active = mask;
}

static unsigned
tc_bits(const uint8_t *r, unsigned n, unsigned off, unsigned bits)
{
	if (bits == 0 || bits > 32 || off + bits > n * 8) {
		return 0;
	}
	unsigned out = 0, done = 0;
	while (done < bits) {
		unsigned bo = off % 8, take = 8 - bo;
		if (take > bits - done) {
			take = bits - done;
		}
		out |= ((unsigned)(r[off / 8] >> bo) & (0xffu >> (8 - take))) << done;
		off += take;
		done += take;
	}
	return out;
}

static void
tc_touch_report(const uint8_t *r, unsigned n)
{
	unsigned status[TCM_MAX_CONTACTS] = { 0 }, xs[TCM_MAX_CONTACTS] = { 0 }, ys[TCM_MAX_CONTACTS] = { 0 };
	unsigned idx = 0, off = 0, obj = 0, next = 0, objects = 0, active_objects = 0;
	unsigned end_of_foreach = 0;
	bool active_only = false, have_count = false;

	while (idx < tcm.config_len) {
		uint8_t c = tcm.config[idx++];
		unsigned bits, v;
		switch (c) {
		case 0x00:
			goto done;
		case 0x01:
			obj = 0;
			next = idx;
			active_only = true;
			break;
		case 0x02:
			obj = 0;
			next = idx;
			active_only = false;
			break;
		case 0x03:
			end_of_foreach = idx;
			if (active_only) {
				if (have_count) {
					objects++;
					obj++;
					if (objects < active_objects) {
						idx = next;
					}
				} else if (off < n * 8) {
					obj++;
					idx = next;
				}
			} else {
				obj++;
				if (obj < tcm.max_objects) {
					idx = next;
				}
			}
			break;
		case 0x04:
			off = (off + 7) / 8 * 8;
			break;
		default:
			if (idx >= tcm.config_len) {
				goto done;
			}
			bits = tcm.config[idx++];
			v = tc_bits(r, n, off, bits);
			off += bits;
			if (c == 0x06) {
				obj = v;
			} else if (obj < TCM_MAX_CONTACTS && c == 0x07) {
				status[obj] = v;
			} else if (obj < TCM_MAX_CONTACTS && c == 0x08) {
				xs[obj] = v;
			} else if (obj < TCM_MAX_CONTACTS && c == 0x09) {
				ys[obj] = v;
			} else if (c == 0x18) {
				active_objects = v;
				have_count = true;
				if (v == 0) {
					if (end_of_foreach == 0) {
						goto done;
					}
					idx = end_of_foreach;
				}
			}
			break;
		}
		if (obj > 64) {
			break;
		}
	}
done:;
	uint32_t mask = 0;
	int px[TCM_MAX_CONTACTS], py[TCM_MAX_CONTACTS];
	for (unsigned id = 0; id < TCM_MAX_CONTACTS; id++) {
		if (status[id] < 1 || status[id] > 5) {
			continue;
		}
		mask |= 1u << id;
		px[id] = (int)((uint64_t)xs[id] * tcm.panel_x / (tcm.max_x + 1));
		py[id] = (int)((uint64_t)ys[id] * tcm.panel_y / (tcm.max_y + 1));
	}
	if (mask != 0) {
		tcm.last_ic_touch = mach_absolute_time();
	}
	if (mask != tcm.active && tcm.touch_reports <= 20) {
		say("synaptics_tcm: report %u: fingers %#x (first %u,%u raw)\n",
		    tcm.touch_reports, mask, xs[0], ys[0]);
	}
	tcm_deliver(mask, px, py);
}

static void
tc_thp_frame(const uint8_t *f, unsigned n)
{
	unsigned rows = tcm.rows, cols = tcm.cols, cells = rows * cols;
	if (rows == 0 || cols == 0 || n < 64 + 2 * cells) {
		return;
	}
	const uint8_t *d = f + 64;
#define THP(r, c) ((int)(int16_t)(d[2 * ((r) * cols + (c))] | (d[2 * ((r) * cols + (c)) + 1] << 8)))
	int thr = (int)tcm.thp_thr, found = 0, fx[TCM_MAX_CONTACTS], fy[TCM_MAX_CONTACTS];
	for (unsigned r = 0; r < rows && found < (int)TCM_MAX_CONTACTS; r++) {
		for (unsigned c = 0; c < cols && found < (int)TCM_MAX_CONTACTS; c++) {
			int v = THP(r, c);
			if (v < thr) {
				continue;
			}
			bool peak = true;
			long sw = 0, sr = 0, sc = 0;
			for (int dr = -1; dr <= 1; dr++) {
				for (int dc = -1; dc <= 1; dc++) {
					int rr = (int)r + dr, cc = (int)c + dc;
					if (rr < 0 || cc < 0 || rr >= (int)rows || cc >= (int)cols) {
						continue;
					}
					int w = THP(rr, cc);
					if (w > v || (w == v && (dr < 0 || (dr == 0 && dc < 0)))) {
						peak = false;
					}
					w -= thr / 2;
					if (w > 0) {
						sw += w;
						sr += (long)w * (2 * rr + 1);
						sc += (long)w * (2 * cc + 1);
					}
				}
			}
			if (!peak || sw == 0) {
				continue;
			}
			long rpos = sr * 8 / sw, cpos = sc * 8 / sw;
			long xc = tcm.thp_swap ? cpos : rpos, yc = tcm.thp_swap ? rpos : cpos;
			unsigned xn = tcm.thp_swap ? cols : rows, yn = tcm.thp_swap ? rows : cols;
			fx[found] = (int)(xc * (long)tcm.panel_x / ((long)xn * 16));
			fy[found] = (int)(yc * (long)tcm.panel_y / ((long)yn * 16));
			if (tcm.thp_logs < 20) {
				say("synaptics_tcm: THP peak (%u,%u) val=%d -> panel %d,%d\n", r, c, v, fx[found], fy[found]);
			}
			found++;
		}
	}
#undef THP
	if (tcm.thp_logs < 20 && (found || tcm.active)) {
		tcm.thp_logs++;
	}
	uint64_t recent;
	nanoseconds_to_absolutetime(300 * NSEC_PER_MSEC, &recent);
	if (tcm.last_ic_touch && mach_absolute_time() - tcm.last_ic_touch < recent) {
		return;
	}
	uint32_t mask = 0, used = 0;
	int px[TCM_MAX_CONTACTS], py[TCM_MAX_CONTACTS];
	for (unsigned id = 0; id < TCM_MAX_CONTACTS; id++) {
		if (!(tcm.active & (1u << id))) {
			continue;
		}
		int best = -1;
		long bd = 200L * 200L;
		for (int k = 0; k < found; k++) {
			if (used & (1u << k)) {
				continue;
			}
			long dx = fx[k] - tcm.px[id], dy = fy[k] - tcm.py[id], dd = dx * dx + dy * dy;
			if (dd < bd) {
				bd = dd;
				best = k;
			}
		}
		if (best >= 0) {
			used |= 1u << best;
			mask |= 1u << id;
			px[id] = fx[best];
			py[id] = fy[best];
		}
	}
	for (int k = 0; k < found; k++) {
		if (used & (1u << k)) {
			continue;
		}
		for (unsigned id = 0; id < TCM_MAX_CONTACTS; id++) {
			if (!(mask & (1u << id)) && !(tcm.active & (1u << id))) {
				mask |= 1u << id;
				px[id] = fx[k];
				py[id] = fy[k];
				break;
			}
		}
	}
	tcm_deliver(mask, px, py);
}

/* ---- Power down / bring-up / polling thread ---------------------------------------------------- */

static void
tcm_power_off(void)
{
	tcm_gpi_stop();
	if (!tcm.powered) {
		return;
	}
	if (tcm.tlmm != 0) {
		tcm_gpio(CFG->reset, 0, 0, 2, 0);
		if (CFG->analog_enable >= 0) {
			tcm_gpio((unsigned)CFG->analog_enable, 0, 0, 2, 0);
		}
		if (tcm.pins_saved) {
			for (unsigned i = 0; i < tcm.saved_count; i++) {
				unsigned p = tcm.saved_pins[i];
				if (p != CFG->reset) {
					wr(tcm.tlmm + TLMM_OFF(p) + 4, tcm.saved_io[i] & 2u);
				}
				wr(tcm.tlmm + TLMM_OFF(p), tcm.saved_cfg[i]);
			}
		}
	}
	tcm_iovdd_off();
	tcm.powered = false;
	say("synaptics_tcm: powered off and GPI closed\n");
}

static int
tcm_ic_start(void)
{
	tcm_gpio(CFG->reset, 0, 0, 2, 0);
	wait_ms(10);
	tcm_gpio(CFG->reset, 0, 0, 2, 1);
	wait_ms(200);
	tcm.active = 0;
	int err = tc_detect();
	return err != 0 ? err : tc_setup();
}

static void
synaptics_tcm_thread(__unused void *parameter, __unused wait_result_t result)
{
	const struct hakios_board *board = hakios_board();

	tcm.panel_x = CFG->max_x ? CFG->max_x : 1220;
	tcm.panel_y = CFG->max_y ? CFG->max_y : 2656;
	tcm.gcc = ml_io_map(board->clocks.gcc, 0x1f0000);
	tcm.tlmm = ml_io_map(board->pins.tlmm, 0x100000);
	tcm.se = ml_io_map(CFG->serial_engine, 0x4000);
	if (tcm.gcc == 0 || tcm.tlmm == 0 || tcm.se == 0) {
		say("synaptics_tcm: failed to map GCC/TLMM/SE\n");
		thread_terminate(current_thread());
		return;
	}
	if (!tcm_begin()) {
		thread_terminate(current_thread());
		return;
	}
	tcm_pins_dump("before");
	if (looking_only) {
		say("synaptics_tcm: touchscreen=-1: SE fw=%#x if_disable=%#x status=%#x; nothing changed\n",
		    rd(tcm.se + SE_FW_REV), rd(tcm.se + SE_IF_DISABLE), rd(tcm.se + SE_STATUS));
		tcm_done();
		thread_terminate(current_thread());
		return;
	}
	int err = tcm_clocks_enable();
	if (err != 0) {
		say("synaptics_tcm: clocks failed %d\n", err);
		goto fail;
	}
	say("synaptics_tcm: SE fw=%#x if_disable=%#x status=%#x\n",
	    rd(tcm.se + SE_FW_REV), rd(tcm.se + SE_IF_DISABLE), rd(tcm.se + SE_STATUS));
	if ((err = tcm_iovdd_on()) != 0) {
		goto fail;
	}
	if ((err = tcm_se_init()) != 0) {
		goto fail;
	}
	tcm_pins_save();
	tcm.powered = true;
	tcm_gpio(CFG->reset, 0, 0, 2, 0);
	tcm_gpio(CFG->interrupt, 0, 0, 2, -1);
	for (unsigned i = 0; i < 4; i++) {
		/* MISO/MOSI/CLK pull-down, CS pull-up */
		tcm_gpio(CFG->bus_pin[i], CFG->bus_function, i == 3 ? 3u : 1u, 6, -1);
	}
	if (CFG->analog_enable >= 0) {
		tcm_gpio((unsigned)CFG->analog_enable, 0, 0, 2, 1);
	}
	wait_ms(50);
	if ((err = tcm_ic_start()) != 0) {
		say("synaptics_tcm: TouchComm startup failed %d\n", err);
		goto fail;
	}
	tcm_pins_dump("ready");
	say("synaptics_tcm: ready (%u x %u), polling gpio%u\n", tcm.panel_x, tcm.panel_y, CFG->interrupt);
	tcm_done();

	uint64_t active_abs, idle_abs, recent_abs, next = mach_absolute_time(), last_irq = 0;
	nanoseconds_to_absolutetime(4 * NSEC_PER_MSEC, &active_abs);
	nanoseconds_to_absolutetime(8 * NSEC_PER_MSEC, &idle_abs);
	nanoseconds_to_absolutetime(150 * NSEC_PER_MSEC, &recent_abs);
	unsigned errors = 0, polls = 0, bad = 0;

	while (tcm_begin()) {
		uint64_t now = mach_absolute_time();
		if (++polls % 15000u == 0) {
			say("synaptics_tcm: %u reports (%u touch), %u errors\n",
			    tcm.reports, tcm.touch_reports, errors);
		}
		for (unsigned k = 0; k < 4 && !(rd(tcm.tlmm + TLMM_OFF(CFG->interrupt) + 4) & 1u); k++) {
			uint8_t code = 0;
			last_irq = now;
			if ((err = tc_read(&code)) != 0) {
				if ((++errors % 100u) == 1) {
					say("synaptics_tcm: read error %d (%u)\n", err, errors);
				}
				if (tcm.active != 0) {
					tcm_deliver(0, NULL, NULL);
				}
				if (++bad >= 20) {
					bad = 0;
					err = tcm_ic_start();
					say("synaptics_tcm: IC reset after read errors -> %d\n", err);
				}
				break;
			}
			bad = 0;
			if (code >= TC_IDENTIFY) {
				tc_report(code);
			} else if (code == 0 || code == TC_NO_REPORT) {
				break;
			}
		}
		if (tcm.dead) {
			tcm_deliver(0, NULL, NULL);
			tcm_power_off();
			tcm_done();
			break;
		}
		tcm_done();
		uint64_t period = (tcm.active || now - last_irq < recent_abs) ? active_abs : idle_abs;
		next += period;
		now = mach_absolute_time();
		if (next <= now) {
			next = now + period;
		}
		tcm_sleep_until(next);
	}
	thread_terminate(current_thread());
	return;

fail:
	tcm_power_off();
	tcm_done();
	thread_terminate(current_thread());
}

void
hakios_synaptics_tcm_quiesce(void)
{
	__atomic_store_n(&leaving, true, __ATOMIC_SEQ_CST);
	if (!__atomic_load_n(&started, __ATOMIC_SEQ_CST)) {
		return;
	}
	for (unsigned i = 0; i < 2000 && __atomic_load_n(&busy, __ATOMIC_SEQ_CST); i++) {
		spin_us(10);
	}
	tcm_power_off();
}

void
hakios_synaptics_tcm_init(void)
{
	const struct hakios_board *board = hakios_board();
	int32_t enabled = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || enabled == 0) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_TOUCH_SYNAPTICS_TCM) ||
	    board->touch_tcm.serial_engine == 0 || board->touch_tcm.gpi == 0 ||
	    board->pins.tlmm == 0 || board->clocks.gcc == 0 || board->smmu.apps == 0) {
		say("synaptics_tcm: disabled: board lacks touch-tcm { } or SoC blocks\n");
		return;
	}
	looking_only = enabled < 0;
	tcm.thp = true;
	tcm.thp_thr = 200;
	uint32_t thp_arg = 1;
	if (PE_parse_boot_argn("tcm_thp", &thp_arg, sizeof(thp_arg))) {
		tcm.thp = thp_arg != 0;
	}
	(void)PE_parse_boot_argn("tcm_thp_thr", &tcm.thp_thr, sizeof(tcm.thp_thr));
	(void)PE_parse_boot_argn("tcm_thp_swap", &tcm.thp_swap, sizeof(tcm.thp_swap));
	(void)PE_parse_boot_argn("touch_flip", &tcm.flip, sizeof(tcm.flip));
	(void)PE_parse_boot_argn("tcm_trace", &tcm.trace, sizeof(tcm.trace));
	__atomic_store_n(&started, true, __ATOMIC_SEQ_CST);
	if (kernel_thread_start(synaptics_tcm_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
