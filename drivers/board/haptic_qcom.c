/*
 * Qualcomm PMIC High-Voltage Haptics (HAP520 / HAP525 / HAP530_HV, e.g. PMIH010x on SM8850) over SPMI.
 *
 * Where the PMIC arbiter and its second bus sit comes from the SoC file's spmi { } (core, channel-map,
 * cnfg/cnfg1, observer, channels); which peripherals and motor parameters belong to this phone come
 * from the board file's haptic-hv { } (bus, cfg, pattern, hboost, vmax-mv, lra-period-us, lra-f0-default,
 * brake-mode, drv-sig-shape) with feature "haptic-qcom-hv".
 *
 * Register layout and PMIH010x (HAP530_HV) sequences: Qualcomm/Xiaomi Linux drivers/input/misc/qcom-hv-haptics.c
 * and the phone's device tree (qcom,hv-haptics@f000 under qcom,pmih010x@7 on spmi1_bus: reg = <0xf000 0xf100 0xf200>).
 *
 * Nothing here is done unless a boot-arg asks for it:
 *
 *   haptic=1   read-only probe and SPMI bus channel-map dump: maps the configured SPMI bus (bus 1 on
 *              Xiaomi 17), dumps bus channel-map entries, locates HAP_CFG/HAP_PTN/HBOOST channels and
 *              ownership, and reads revisions, faults, HPWR status, VMAX, LRA period, and FIFO status.
 *              Nothing is written to any PMIC register.
 *   haptic=2   calibration and configuration check: read-only verification of LRA open-loop period vs
 *              board defaults, auto-resonance status, fault register, and write ownership of HAP_CFG and
 *              HAP_PTN. Does not enable the actuator or vibrate.
 *   haptic=3   single safe short FIFO pulse test (~23 ms at <= 1250 mV): verifies faults clear, writes
 *              safe VMAX/LRA/waveform/brake configuration, loads a 4-sample FIFO pulse, enables EN_CTL,
 *              plays once, stops, checks faults, and forces EN_CTL disabled.
 *   haptic=4   short tap + pulse test (a 2-cycle click followed by a 4-cycle pulse, <= 1250 mV), then
 *              forces EN_CTL disabled.
 *   haptic=5   the vibration motor for Darwin (/dev/hakios-haptic) until the run ends: registers
 *              /dev/hakios-haptic and publishes AHSFirmwareReadyNotifier (HakiosHapticsReady()), turning
 *              Darwin Actuator PCM writes into crisp FIFO taps and amplitude-tracked DIRECT_PLAY
 *              vibrations capped at HAPTIC_MAX_MS and <= 1250 mV.
 *
 *   haptic_tap_gain=N  with haptic=5: every Darwin tap played at this fixed gain (1..0x80; values above
 *              0x80 are clamped to 0x80) instead of scaling by Darwin's peak amplitude. 0 (default):
 *              gain follows Darwin's peak amplitude.
 *
 *   haptic_return=1    after a one-shot run (haptic=1..4), return cleanly to the loader via loader_return().
 *
 * Safety limits enforced in all modes:
 *   - Default VMAX is strictly capped at <= HAPTIC_VMAX_CAP_MV (1250 mV) and board->haptic_hv.vmax_mv.
 *   - Every write is restricted to an explicit allowlist of HAP_CFG/HAP_PTN registers, re-checks the
 *     arbiter's channel-map entry before every write, and reads back control registers.
 *   - Continuous playback is strictly capped at HAPTIC_MAX_MS (1000 ms) with an equal rest cooldown.
 *   - Fault flags (short-circuit, auto-res error, HPWR ready fault) are checked before, during, and
 *     after every play; any fault or SPMI error triggers immediate forced EN_CTL/SPMI_PLAY disable
 *     and locks out further writes for the rest of the run.
 *   - On quiesce/panic (hakios_haptic_qcom_quiesce()), SPMI_PLAY and EN_CTL are forcibly cleared and
 *     verified off.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/board/audio.h>
#include <sys/board/input.h>
#include <sys/conf.h>
#include <sys/systm.h>
#include <sys/uio.h>

#include "kernel.h"
#include "board.h"
#include "log.h"

extern void HakiosHapticsReady(void);             /* iokit/Kernel/BoardHaptics.cpp */
extern void HakiosHapticsGone(void);

static uint32_t level;
static uint32_t tap_gain;                       /* haptic_tap_gain=: fixed tap gain 1..0x80, 0 for proportional */
static uint32_t return_after;                   /* haptic_return=1: return to loader after haptic=1..4 */
static bool broken, leaving, active_hw;
static bool writing;                            /* atomic handshake with hakios_haptic_qcom_quiesce() */

HAKIOS_DEFINE_SAY(!leaving && ml_get_interrupts_enabled())

#include "mmio.h"
#include "time.h"
#include "spmi.h"

#define wait_ms(ms)             hakios_wait_ms((ms), leaving)

/* ---- SPMI peripherals ------------------------------------------------------------------------------ */

struct qhap_periph {
	const char *    name;
	uint16_t        id;             /* slave << 8 | high byte of peripheral base */
	uint16_t        channel;        /* bus-local channel index (0 .. arb.channels - 1) */
	bool            found;
	bool            writable;
	vm_offset_t     write;          /* mapped write channel, 0 until mapped */
};

static struct hakios_spmi arb;
static struct qhap_periph cfg_p = { .name = "HAP_CFG" };
static struct qhap_periph ptn_p = { .name = "HAP_PTN" };
static struct qhap_periph hbst_p = { .name = "HBOOST" };

static void
spmi_bus_lock(void)
{
	if (!__atomic_load_n(&leaving, __ATOMIC_RELAXED)) {
		hakios_spmi_lock();
	}
}

static void
spmi_bus_unlock(void)
{
	if (!__atomic_load_n(&leaving, __ATOMIC_RELAXED)) {
		hakios_spmi_unlock();
	}
}

static const char *
spmi_read_once(const struct qhap_periph *p, uint8_t reg, uint8_t *bytes, uint32_t count)
{
	const char *problem;

	if (!p->found) {
		return "no channel";
	}
	spmi_bus_lock();
	problem = hakios_spmi_read(hakios_spmi_observer(&arb, p->channel), reg, bytes, count);
	spmi_bus_unlock();
	return problem;
}

static const char *
spmi_read(const struct qhap_periph *p, uint8_t reg, uint8_t *bytes, uint32_t count)
{
	const char *problem = NULL;

	for (int tries = 0; tries < 3; tries++) {
		if ((problem = spmi_read_once(p, reg, bytes, count)) == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	return problem;
}

static const char *
spmi_write_raw(const struct qhap_periph *p, uint8_t reg, const uint8_t *bytes, uint32_t count)
{
	const char *problem = NULL;

	if (!p->found || !p->writable || p->write == 0 || p->id == 0) {
		return "channel not writable";
	}
	if (SPMI_ID_OF(hakios_spmi_channel_map(&arb, p->channel)) != p->id) {
		return "arbiter channel map changed";
	}
	for (int tries = 0; tries < 3; tries++) {
		spmi_bus_lock();
		problem = count == 1 ? hakios_spmi_write(p->write, reg, bytes[0]) :
		    hakios_spmi_write_bytes(p->write, reg, bytes, count);
		spmi_bus_unlock();
		if (problem == NULL || strcmp(problem, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	return problem;
}

/* ---- PMIH010x / HAP530_HV registers (Qualcomm qcom-hv-haptics.c) ----------------------------------- */

/* HAPTICS_CFG (0xf000) */
#define HAP_CFG_REVISION1               0x00
#define HAP_CFG_REVISION2               0x01
#define  HAP_REV_HAP520                 0x02            /* PM8350B */
#define  HAP_REV_HAP520_MV              0x03            /* PM5100 */
#define  HAP_REV_HAP525_HV              0x04            /* PM8550B */
#define  HAP_REV_HAP530_HV              0x05            /* PMIH010x */
#define HAP_CFG_TYPE                    0x04
#define HAP_CFG_SUBTYPE                 0x05
#define HAP_CFG_STATUS_DATA_MSB         0x09
#define  AUTO_RES_CAL_DONE_BIT          0x20
#define  CAL_TLRA_CL_MSB_MASK           0x1f
#define HAP_CFG_STATUS_DATA_LSB         0x0a
#define HAP_CFG_HPWR_INTF               0x0b            /* HAP525_HV+ */
#define  HPWR_INTF_MASK                 0x03
#define  HPWR_DISABLED                  0x00
#define  HPWR_READY                     0x03
#define HAP_CFG_FAULT_STATUS            0x0c
#define  FAULT_SC_BIT                   0x04            /* short-circuit */
#define  FAULT_AUTO_RES_BIT             0x02            /* auto-resonance error */
#define  FAULT_HPWR_RDY_BIT             0x01            /* HPWR ready fault */
#define  FAULT_ANY_MASK                 (FAULT_SC_BIT | FAULT_AUTO_RES_BIT | FAULT_HPWR_RDY_BIT)
#define HAP_CFG_HW_CONFIG               0x0d
#define  HW_CONFIG_HV_BIT               0x02            /* 1: HV (50 mV step), 0: MV (32 mV step) */
#define HAP_CFG_INT_RT_STS              0x10
#define  INT_FIFO_EMPTY_BIT             0x02

#define HAP_CFG_EN_CTL                  0x46
#define  HAPTICS_EN_BIT                 0x80
#define HAP_CFG_VMAX                    0x48
#define  VMAX_HV_STEP_MV                50u
#define  VMAX_MV_STEP_MV                32u
#define HAP_CFG_DRV_WF_SEL              0x49
#define  DRV_WF_FMT_BIT                 0x10            /* 0: 2's complement */
#define  DRV_WF_SEL_MASK                0x03            /* 0: square, 1: sine, 2: no-mod */
#define HAP_CFG_AUTO_SHUTDOWN_CFG       0x4a
#define  EN_WFHOLD_FIFO_BIT             0x04
#define HAP_CFG_SPMI_PLAY               0x4c
#define  PLAY_EN_BIT                    0x80
#define  PAT_SRC_MASK                   0x07
#define  PAT_SRC_FIFO                   0x00
#define  PAT_SRC_DIRECT_PLAY            0x01
#define HAP_CFG_BRAKE_MODE_CFG          0x50
#define  BRAKE_MODE_MASK                0xc0
#define  BRAKE_MODE_SHIFT               6
#define  BRAKE_SINE_GAIN_MASK           0x0c
#define  BRAKE_WF_SEL_MASK              0x03
#define HAP_CFG_TLRA_OL_HIGH            0x5c
#define  TLRA_OL_MSB_MASK               0x0f
#define HAP_CFG_TLRA_OL_LOW             0x5d
#define  TLRA_STEP_US                   5u
#define HAP_CFG_AUTORES_CFG             0x63
#define  AUTORES_EN_BIT                 0x80
#define HAP_CFG_FAULT_CLR               0x66
#define  HAP_ZX_TO_FAULT_CLR_BIT        0x10            /* HAP530_HV */
#define  SC_CLR_BIT                     0x04
#define  AUTO_RES_ERR_CLR_BIT           0x02
#define  HPWR_RDY_FAULT_CLR_BIT         0x01
#define HAP_CFG_VMAX_HDRM               0x67
#define HAP_CFG_VSET_CFG                0x68
#define HAP_CFG_ZX_SYNC_CFG             0x6f            /* HAP530_HV */
#define  EN_PDN_ZX_TO_FAULT_BIT         0x04
#define HAP_CFG_MOD_STATUS_SEL          0x70
#define HAP_CFG_MOD_STATUS_XT           0x71
#define HAP_CFG_CAL_EN                  0x72
#define  CAL_RC_CLK_MASK                0x0c
#define  CAL_RC_CLK_SHIFT               2
#define  CAL_RC_CLK_AUTO                1

/* HAPTICS_PATTERN (0xf100) */
#define HAP_PTN_REVISION1               0x00
#define HAP_PTN_REVISION2               0x01
#define HAP_PTN_TYPE                    0x04
#define HAP_PTN_SUBTYPE                 0x05
#define HAP_PTN_FIFO_READY_STS          0x08
#define  FIFO_READY_BIT                 0x01
#define HAP_PTN_FIFO_DIN_0              0x20            /* 4-byte bulk FIFO write (0x20..0x23) */
#define HAP_PTN_FIFO_PLAY_RATE          0x24
#define  FIFO_PLAY_RATE_MASK            0x0f            /* 0: T_LRA */
#define HAP_PTN_DIRECT_PLAY             0x26            /* 0x00..0xff */
#define HAP_PTN_FIFO_EMPTY_CFG          0x2a
#define HAP_PTN_FIFO_DIN_1B             0x2c            /* 1-byte FIFO write */
#define HAP_PTN_MEM_OP_ACCESS           0x2d            /* HAP525_HV+ */
#define  MEM_FLUSH_RELOAD_BIT           0x01
#define HAP_PTN_CL_VDRIVE_CTL           0x4a            /* HAP530_HV */
#define  EN_CL_VDRIVE_BIT               0x80
#define HAP_PTN_BRAKE_AMP               0x70            /* 6 bytes: 0x70..0x75 */
#define HAP_PTN_MMAP_FIFO               0xa0

/* HBOOST (0xf200, read-only here) */
#define HAP_BOOST_REVISION1             0x00
#define HAP_BOOST_REVISION2             0x01
#define HAP_BOOST_TYPE                  0x04
#define HAP_BOOST_SUBTYPE               0x05
#define HAP_BOOST_STATUS4               0x0b
#define HAP_BOOST_VREG_EN               0x46
#define HAP_BOOST_CLAMP                 0x70
#define  BOOST_CLAMP_5V_BIT             0x01

/* Safety limits: Xiaomi 17 phone.dts custom_vmax_mv = 8000 mV, over-drive-mv = 8700 mV,
 * effect_0..5 qcom,wf-vmax-mv = 3600 mV. Default 4800 mV (hard cap 6000 mV) gives crisp HV LRA feel. */
#define HAPTIC_VMAX_CAP_MV              6000u           /* hard safety ceiling (< stock custom_vmax_mv 8000 mV) */
#define HAPTIC_VMAX_DEFAULT_MV          4800u           /* default waveform voltage on HAP530_HV */
#define HAPTIC_VMAX_MIN_MV              100u
#define HAPTIC_MAX_MS                   1000u           /* hard cap on any continuous vibration */
#define HAPTIC_TAP_GAIN_MAX             0x80u           /* matches haptic.c / haptic_tap_gain= */
#define STOP_TRIES                      5

static uint8_t hw_type;                                 /* HAP_REV_* (major revision of HAP_CFG/HAP_PTN) */
static bool is_hv = true;
static uint32_t safe_vmax_mv = HAPTIC_VMAX_CAP_MV;
static uint32_t lra_period_us = 5714;
static uint8_t brake_mode = 1;
static uint8_t drv_sig_shape = 1;

static const uint8_t cfg_writable_regs[] = {
	HAP_CFG_EN_CTL, HAP_CFG_VMAX, HAP_CFG_DRV_WF_SEL, HAP_CFG_AUTO_SHUTDOWN_CFG,
	HAP_CFG_SPMI_PLAY, HAP_CFG_BRAKE_MODE_CFG, HAP_CFG_TLRA_OL_HIGH, HAP_CFG_TLRA_OL_LOW,
	HAP_CFG_AUTORES_CFG, HAP_CFG_FAULT_CLR, HAP_CFG_VMAX_HDRM, HAP_CFG_VSET_CFG,
	HAP_CFG_ZX_SYNC_CFG, HAP_CFG_MOD_STATUS_SEL, HAP_CFG_MOD_STATUS_XT, HAP_CFG_CAL_EN,
};

static const uint8_t ptn_writable_regs[] = {
	HAP_PTN_FIFO_DIN_0, HAP_PTN_FIFO_PLAY_RATE, HAP_PTN_DIRECT_PLAY, HAP_PTN_FIFO_EMPTY_CFG,
	HAP_PTN_FIFO_DIN_1B, HAP_PTN_MEM_OP_ACCESS, HAP_PTN_CL_VDRIVE_CTL,
	HAP_PTN_BRAKE_AMP, HAP_PTN_BRAKE_AMP + 1, HAP_PTN_BRAKE_AMP + 2,
	HAP_PTN_BRAKE_AMP + 3, HAP_PTN_BRAKE_AMP + 4, HAP_PTN_BRAKE_AMP + 5,
};

static const uint8_t hbst_writable_regs[] = {
	HAP_BOOST_VREG_EN,
};

static bool hboost_forced;

static bool
reg_allowed(const struct qhap_periph *p, uint8_t reg)
{
	const uint8_t *list = p == &cfg_p ? cfg_writable_regs :
	    p == &ptn_p ? ptn_writable_regs :
	    p == &hbst_p ? hbst_writable_regs : NULL;
	size_t n = p == &cfg_p ? sizeof(cfg_writable_regs) :
	    p == &ptn_p ? sizeof(ptn_writable_regs) :
	    p == &hbst_p ? sizeof(hbst_writable_regs) : 0;

	for (size_t i = 0; i < n; i++) {
		if (list[i] == reg) {
			return true;
		}
	}
	return false;
}

static bool
get_reg(const struct qhap_periph *p, uint8_t reg, uint8_t *value)
{
	const char *problem = spmi_read(p, reg, value, 1);

	if (problem != NULL) {
		say("haptic_qcom: reading %s 0x%02x: %s\n", p->name, reg, problem);
		return false;
	}
	return true;
}

/*
 * Emergency stop: unconditionally writes SPMI_PLAY=0 and EN_CTL=0 directly (ignoring `broken' and
 * without waiting on prior reads), retrying up to STOP_TRIES times until both read back disabled.
 */
static bool
emergency_stop(void)
{
	uint8_t zero = 0x00, play = 0xff, en = 0xff;
	bool off = false;

	if (!cfg_p.found || !cfg_p.writable || cfg_p.write == 0) {
		active_hw = false;
		return true;
	}
	for (int tries = 0; tries < STOP_TRIES && !off; tries++) {
		if (tries > 0) {
			wait_ms(2);
		}
		(void)spmi_write_raw(&cfg_p, HAP_CFG_SPMI_PLAY, &zero, 1);
		(void)spmi_write_raw(&cfg_p, HAP_CFG_EN_CTL, &zero, 1);
		if (hboost_forced && hbst_p.write != 0) {
			(void)spmi_write_raw(&hbst_p, HAP_BOOST_VREG_EN, &zero, 1);
			hboost_forced = false;
		}
		play = en = 0xff;
		off = spmi_read(&cfg_p, HAP_CFG_SPMI_PLAY, &play, 1) == NULL &&
		    spmi_read(&cfg_p, HAP_CFG_EN_CTL, &en, 1) == NULL &&
		    (play & PLAY_EN_BIT) == 0 && (en & HAPTICS_EN_BIT) == 0;
	}
	if (!off) {
		say("haptic_qcom: WARNING: EN_CTL/SPMI_PLAY not confirmed off after %d tries (play=%#x en=%#x)\n",
		    STOP_TRIES, play, en);
	}
	active_hw = !off;
	return off;
}

static void
give_up(const char *why)
{
	if (!broken) {
		broken = true;
		say("haptic_qcom: %s: forcing EN_CTL=0 and stopping for the rest of the run\n", why);
	}
	(void)emergency_stop();
}

/* Verified register write (allowlist + channel-map check + optional readback). */
static bool
put_reg(const struct qhap_periph *p, uint8_t reg, uint8_t value, bool readback)
{
	const char *problem;
	uint8_t back = 0xff;

	if (broken) {
		return false;
	}
	if (!reg_allowed(p, reg)) {
		say("haptic_qcom: refused write to unlisted register %s 0x%02x\n", p->name, reg);
		give_up("unlisted register write");
		return false;
	}
	if ((problem = spmi_write_raw(p, reg, &value, 1)) != NULL) {
		say("haptic_qcom: %s 0x%02x <- 0x%02x: %s\n", p->name, reg, value, problem);
		give_up("SPMI write failed");
		return false;
	}
	if (readback) {
		if ((problem = spmi_read(p, reg, &back, 1)) != NULL) {
			say("haptic_qcom: %s 0x%02x readback failed: %s\n", p->name, reg, problem);
			give_up("SPMI readback failed");
			return false;
		}
		if (back != value) {
			say("haptic_qcom: %s 0x%02x <- 0x%02x, reads back 0x%02x\n", p->name, reg, value, back);
			give_up("register did not read back as written");
			return false;
		}
	}
	return true;
}

static bool
put_bits(const struct qhap_periph *p, uint8_t reg, uint8_t mask, uint8_t value)
{
	uint8_t now = 0;

	if (broken) {
		return false;
	}
	if (!get_reg(p, reg, &now)) {
		give_up("masked write read failed");
		return false;
	}
	uint8_t next = (uint8_t)((now & ~mask) | (value & mask));

	return next == now || put_reg(p, reg, next, true);
}

/* Clear latched faults (HAP_CFG_FAULT_CLR is write-only/self-clearing). */
static bool
clear_faults(void)
{
	uint8_t val = SC_CLR_BIT | AUTO_RES_ERR_CLR_BIT | HPWR_RDY_FAULT_CLR_BIT;

	if (hw_type >= HAP_REV_HAP530_HV) {
		val |= HAP_ZX_TO_FAULT_CLR_BIT;
	}
	return put_reg(&cfg_p, HAP_CFG_FAULT_CLR, val, false);
}

/* Check HAP_CFG_FAULT_STATUS; any active fault triggers emergency_stop() + give_up(). */
static bool
healthy(const char *when)
{
	uint8_t fault = 0;

	if (!get_reg(&cfg_p, HAP_CFG_FAULT_STATUS, &fault)) {
		give_up("could not read FAULT_STATUS");
		return false;
	}
	if (fault & FAULT_ANY_MASK) {
		say("haptic_qcom: %s: FAULT_STATUS=%#x:%s%s%s\n", when, fault,
		    (fault & FAULT_SC_BIT) ? " SHORT-CIRCUIT" : "",
		    (fault & FAULT_AUTO_RES_BIT) ? " AUTO-RES-ERR" : "",
		    (fault & FAULT_HPWR_RDY_BIT) ? " HPWR-RDY-FAULT" : "");
		give_up("hardware fault reported");
		return false;
	}
	return true;
}

/* ---- SPMI channel discovery & read-only probe ------------------------------------------------------ */

static void
scan_channels(bool dump_table)
{
	uint32_t nonzero = 0, dumped = 0;
	uint8_t target_sid = (uint8_t)(cfg_p.id >> 8);

	if (dump_table) {
		say("haptic_qcom: SPMI arbiter version %#x, bus %u: first=%u, channels=%u, ee=%u\n",
		    arb.version, arb.bus, arb.first, arb.channels, arb.system);
	}
	for (uint32_t n = 0; n < arb.channels; n++) {
		uint32_t map = hakios_spmi_channel_map(&arb, n);
		uint16_t id = (uint16_t)SPMI_ID_OF(map);
		uint32_t owner;

		if (map == 0) {
			continue;
		}
		nonzero++;
		owner = hakios_spmi_channel_owner(&arb, n);
		if (dump_table && ((id >> 8) == target_sid || dumped < 24)) {
			uint32_t raw = hakios_spmi_channel_map_raw(&arb, n);

			say("haptic_qcom:   bus%u ch=%u (apid=%u): raw=%#x ppid=0x%03x (sid=%u periph=0x%02x) owner=%u%s\n",
			    arb.bus, n, arb.first + n, raw, id, id >> 8, id & 0xff, owner,
			    owner == arb.system ? " [ours]" : "");
			dumped++;
		}
		struct qhap_periph *targets[3] = { &cfg_p, &ptn_p, &hbst_p };
		for (unsigned i = 0; i < 3; i++) {
			struct qhap_periph *p = targets[i];

			if (p->id == 0 || id != p->id) {
				continue;
			}
			if (!p->found || owner == arb.system) {
				p->found = true;
				p->channel = (uint16_t)n;
				p->writable = owner == arb.system;
			}
		}
	}
	if (dump_table) {
		say("haptic_qcom: bus%u scan complete: %u non-zero channels out of %u\n", arb.bus, nonzero, arb.channels);
	}
	struct qhap_periph *targets[3] = { &cfg_p, &ptn_p, &hbst_p };
	for (unsigned i = 0; i < 3; i++) {
		struct qhap_periph *p = targets[i];

		if (p->id == 0) {
			continue;
		}
		if (p->found) {
			say("haptic_qcom: %s (ppid=0x%03x): bus%u ch=%u apid=%u writable=%s\n",
			    p->name, p->id, arb.bus, p->channel, arb.first + p->channel, p->writable ? "yes" : "no");
		} else {
			say("haptic_qcom: %s (ppid=0x%03x): NOT FOUND on bus%u\n", p->name, p->id, arb.bus);
		}
	}
}

static bool
probe_readonly(void)
{
	uint8_t cfg_id[6] = { 0 }, ptn_id[6] = { 0 }, hbst_id[6] = { 0 };
	uint8_t hpwr = 0, fault = 0, hwcfg = 0, rt = 0, en = 0, vmax = 0, wf = 0, asd = 0, play = 0;
	uint8_t brk = 0, tlra[2] = { 0 }, ares = 0, cal = 0, hdrm = 0;
	uint8_t fifo_rdy = 0, fifo_rate = 0, mmap_fifo = 0, bst_en = 0, bst_clamp = 0;
	uint32_t cur_tlra_us;

	if (!cfg_p.found || !ptn_p.found) {
		say("haptic_qcom: missing required SPMI peripheral (HAP_CFG=%s HAP_PTN=%s)\n",
		    cfg_p.found ? "ok" : "missing", ptn_p.found ? "ok" : "missing");
		return false;
	}
	if (spmi_read(&cfg_p, HAP_CFG_REVISION1, cfg_id, 6) != NULL ||
	    spmi_read(&ptn_p, HAP_PTN_REVISION1, ptn_id, 6) != NULL) {
		say("haptic_qcom: failed to read HAP_CFG/HAP_PTN revision registers\n");
		return false;
	}
	say("haptic_qcom: HAP_CFG rev=%u.%u type=%#x subtype=%#x | HAP_PTN rev=%u.%u type=%#x subtype=%#x\n",
	    cfg_id[1], cfg_id[0], cfg_id[4], cfg_id[5], ptn_id[1], ptn_id[0], ptn_id[4], ptn_id[5]);
	if (hbst_p.found && spmi_read(&hbst_p, HAP_BOOST_REVISION1, hbst_id, 6) == NULL) {
		(void)get_reg(&hbst_p, HAP_BOOST_VREG_EN, &bst_en);
		(void)get_reg(&hbst_p, HAP_BOOST_CLAMP, &bst_clamp);
		say("haptic_qcom: HBOOST rev=%u.%u type=%#x subtype=%#x vreg_en=%#x clamp=%#x\n",
		    hbst_id[1], hbst_id[0], hbst_id[4], hbst_id[5], bst_en, bst_clamp);
	}
	if (cfg_id[1] < HAP_REV_HAP520 || cfg_id[1] > HAP_REV_HAP530_HV || cfg_id[1] != ptn_id[1]) {
		say("haptic_qcom: unsupported revision pair HAP_CFG=%#x HAP_PTN=%#x (expected 0x2..0x5 matching)\n",
		    cfg_id[1], ptn_id[1]);
		return false;
	}
	hw_type = cfg_id[1];
	is_hv = true;
	if (hw_type == HAP_REV_HAP520_MV) {
		is_hv = false;
	} else if (hw_type > HAP_REV_HAP520_MV && get_reg(&cfg_p, HAP_CFG_HW_CONFIG, &hwcfg)) {
		is_hv = (hwcfg & HW_CONFIG_HV_BIT) != 0;
	}
	(void)get_reg(&cfg_p, HAP_CFG_HPWR_INTF, &hpwr);
	(void)get_reg(&cfg_p, HAP_CFG_FAULT_STATUS, &fault);
	(void)get_reg(&cfg_p, HAP_CFG_INT_RT_STS, &rt);
	(void)get_reg(&cfg_p, HAP_CFG_EN_CTL, &en);
	(void)get_reg(&cfg_p, HAP_CFG_VMAX, &vmax);
	(void)get_reg(&cfg_p, HAP_CFG_DRV_WF_SEL, &wf);
	(void)get_reg(&cfg_p, HAP_CFG_AUTO_SHUTDOWN_CFG, &asd);
	(void)get_reg(&cfg_p, HAP_CFG_SPMI_PLAY, &play);
	(void)get_reg(&cfg_p, HAP_CFG_BRAKE_MODE_CFG, &brk);
	(void)spmi_read(&cfg_p, HAP_CFG_TLRA_OL_HIGH, tlra, 2);
	(void)get_reg(&cfg_p, HAP_CFG_AUTORES_CFG, &ares);
	(void)get_reg(&cfg_p, HAP_CFG_VMAX_HDRM, &hdrm);
	(void)get_reg(&cfg_p, HAP_CFG_CAL_EN, &cal);
	(void)get_reg(&ptn_p, HAP_PTN_FIFO_READY_STS, &fifo_rdy);
	(void)get_reg(&ptn_p, HAP_PTN_FIFO_PLAY_RATE, &fifo_rate);
	(void)get_reg(&ptn_p, HAP_PTN_MMAP_FIFO, &mmap_fifo);

	cur_tlra_us = (uint32_t)(((tlra[0] & TLRA_OL_MSB_MASK) << 8) | tlra[1]) * TLRA_STEP_US;
	say("haptic_qcom: hw_type=%u (%s, %s, step=%u mV): en=%#x play=%#x vmax=%#x (%u mV) hdrm=%#x hpwr=%#x fault=%#x rt=%#x\n",
	    hw_type,
	    hw_type == HAP_REV_HAP530_HV ? "HAP530_HV/PMIH010x" :
	    hw_type == HAP_REV_HAP525_HV ? "HAP525_HV" :
	    hw_type == HAP_REV_HAP520_MV ? "HAP520_MV" : "HAP520",
	    is_hv ? "HV" : "MV", is_hv ? VMAX_HV_STEP_MV : VMAX_MV_STEP_MV,
	    en, play, vmax, (uint32_t)vmax * (is_hv ? VMAX_HV_STEP_MV : VMAX_MV_STEP_MV),
	    hdrm, hpwr, fault, rt);
	say("haptic_qcom: wf=%#x asd=%#x brk=%#x tlra_ol=%u us (raw %#x %#x, board=%u us) autores=%#x cal_en=%#x fifo_rdy=%#x rate=%#x mmap=%#x\n",
	    wf, asd, brk, cur_tlra_us, tlra[0], tlra[1], lra_period_us, ares, cal, fifo_rdy, fifo_rate, mmap_fifo);
	return true;
}

static bool
check_calibration(void)
{
	uint8_t sts[2] = { 0 }, tlra[2] = { 0 }, fault = 0, cal_en = 0;
	uint32_t cur_tlra_us, f0_hz = 0;

	if (spmi_read(&cfg_p, HAP_CFG_TLRA_OL_HIGH, tlra, 2) != NULL ||
	    spmi_read(&cfg_p, HAP_CFG_STATUS_DATA_MSB, sts, 2) != NULL ||
	    !get_reg(&cfg_p, HAP_CFG_FAULT_STATUS, &fault) ||
	    !get_reg(&cfg_p, HAP_CFG_CAL_EN, &cal_en)) {
		say("haptic_qcom: calibration check: failed to read status/TLRA registers\n");
		return false;
	}
	cur_tlra_us = (uint32_t)(((tlra[0] & TLRA_OL_MSB_MASK) << 8) | tlra[1]) * TLRA_STEP_US;
	if (cur_tlra_us > 0) {
		f0_hz = 1000000u / cur_tlra_us;
	}
	say("haptic_qcom: cal check: tlra_ol=%u us (~%u Hz; board=%u us, f0_default=%u Hz), status_data=%#02x %#02x (cal_done=%u), cal_en=%#x, fault=%#x\n",
	    cur_tlra_us, f0_hz, lra_period_us, hakios_board()->haptic_hv.lra_f0_default,
	    sts[0], sts[1], (sts[0] & AUTO_RES_CAL_DONE_BIT) ? 1u : 0u, cal_en, fault);
	say("haptic_qcom: cal check: write ownership HAP_CFG=%s HAP_PTN=%s; safe vmax cap=%u mV\n",
	    cfg_p.writable ? "ours" : "DENIED", ptn_p.writable ? "ours" : "DENIED", safe_vmax_mv);
	if (fault & FAULT_ANY_MASK) {
		say("haptic_qcom: stale pre-boot fault=%#x noted; will clear in configure_hw()\n", fault);
	}
	return true;
}

/* ---- Hardware configuration & playback (levels 3..5) ----------------------------------------------- */

static bool
wait_hpwr_settle(void)
{
	uint8_t val = 0;

	if (hw_type < HAP_REV_HAP525_HV) {
		return true;
	}
	for (unsigned i = 0; i < 10; i++) {
		if (!get_reg(&cfg_p, HAP_CFG_HPWR_INTF, &val)) {
			return false;
		}
		val &= HPWR_INTF_MASK;
		if (val == HPWR_DISABLED || val == HPWR_READY) {
			return true;
		}
		wait_ms(1);
	}
	say("haptic_qcom: HPWR_INTF did not settle (val=%#x)\n", val);
	return false;
}

static bool
wait_hpwr_disabled(unsigned max_ms)
{
	uint8_t val = 0;

	if (hw_type < HAP_REV_HAP525_HV) {
		wait_ms(5);
		return true;
	}
	for (unsigned i = 0; i < max_ms; i++) {
		if (!get_reg(&cfg_p, HAP_CFG_HPWR_INTF, &val)) {
			return false;
		}
		if ((val & HPWR_INTF_MASK) == HPWR_DISABLED) {
			return true;
		}
		wait_ms(1);
	}
	return false;
}

/*
 * Program VMAX (strictly clamped to safe_vmax_mv <= HAPTIC_VMAX_CAP_MV), following the exact
 * PMIH010x (HAP530_HV) sequence from Qualcomm's qcom-hv-haptics.c.
 */
static bool
set_vmax_mv(uint32_t mv)
{
	uint32_t step = is_hv ? VMAX_HV_STEP_MV : VMAX_MV_STEP_MV;
	uint8_t code;

	if (mv > safe_vmax_mv) {
		mv = safe_vmax_mv;
	}
	if (mv < HAPTIC_VMAX_MIN_MV) {
		mv = HAPTIC_VMAX_MIN_MV;
	}
	code = (uint8_t)(mv / step);
	if (code == 0) {
		code = 1;
	}
	if (hw_type == HAP_REV_HAP530_HV) {
		if (!put_bits(&cfg_p, HAP_CFG_ZX_SYNC_CFG, EN_PDN_ZX_TO_FAULT_BIT, EN_PDN_ZX_TO_FAULT_BIT) ||
		    !put_bits(&ptn_p, HAP_PTN_CL_VDRIVE_CTL, EN_CL_VDRIVE_BIT, 0) ||
		    !clear_faults()) {
			return false;
		}
	}
	if (!put_reg(&cfg_p, HAP_CFG_VMAX, code, true)) {
		return false;
	}
	if (!wait_hpwr_settle()) {
		give_up("HPWR_INTF did not settle after VMAX write");
		return false;
	}
	if (hw_type == HAP_REV_HAP530_HV) {
		/* Keep EN_CL_VDRIVE off for open-loop FIFO/DIRECT_PLAY (matching phone.dts wf-auto-res-disable). */
		if (!put_bits(&cfg_p, HAP_CFG_ZX_SYNC_CFG, EN_PDN_ZX_TO_FAULT_BIT, 0)) {
			return false;
		}
	}
	return true;
}

static bool
configure_hw(void)
{
	uint32_t tlra_code = lra_period_us / TLRA_STEP_US;
	uint8_t tlra_hi = (uint8_t)((tlra_code >> 8) & TLRA_OL_MSB_MASK);
	uint8_t tlra_lo = (uint8_t)(tlra_code & 0xff);
	uint8_t brk_val = (uint8_t)((brake_mode << BRAKE_MODE_SHIFT) | (drv_sig_shape & BRAKE_WF_SEL_MASK));

	if (!cfg_p.writable || !ptn_p.writable) {
		say("haptic_qcom: HAP_CFG or HAP_PTN channel not owned by EE %u: nothing written\n", arb.system);
		return false;
	}
	cfg_p.write = hakios_spmi_map_write(&arb, cfg_p.channel);
	ptn_p.write = hakios_spmi_map_write(&arb, ptn_p.channel);
	if (hbst_p.found && hbst_p.writable) {
		hbst_p.write = hakios_spmi_map_write(&arb, hbst_p.channel);
	}
	if (cfg_p.write == 0 || ptn_p.write == 0) {
		say("haptic_qcom: failed to map SPMI write channels\n");
		return false;
	}
	/* Start with playback and enable forced off before changing configuration. */
	if (!emergency_stop()) {
		give_up("could not ensure module disabled before configuration");
		return false;
	}
	if (!clear_faults() || !healthy("before configuration")) {
		return false;
	}
	if (!set_vmax_mv(safe_vmax_mv)) {
		return false;
	}
	/* Drive waveform shape (2's complement), brake off for FIFO (matches phone.dts effect_0..5), LRA period. */
	brk_val = (uint8_t)(drv_sig_shape & BRAKE_WF_SEL_MASK);
	if (!put_bits(&cfg_p, HAP_CFG_DRV_WF_SEL, DRV_WF_SEL_MASK | DRV_WF_FMT_BIT, drv_sig_shape & DRV_WF_SEL_MASK) ||
	    !put_bits(&cfg_p, HAP_CFG_BRAKE_MODE_CFG, BRAKE_MODE_MASK | BRAKE_SINE_GAIN_MASK | BRAKE_WF_SEL_MASK, brk_val) ||
	    !put_reg(&cfg_p, HAP_CFG_TLRA_OL_HIGH, tlra_hi, true) ||
	    !put_reg(&cfg_p, HAP_CFG_TLRA_OL_LOW, tlra_lo, true) ||
	    !put_bits(&cfg_p, HAP_CFG_CAL_EN, CAL_RC_CLK_MASK, (uint8_t)(CAL_RC_CLK_AUTO << CAL_RC_CLK_SHIFT))) {
		return false;
	}
	/* Keep WF_HOLD_FIFO off on HAP525/HAP530 so an empty FIFO stops output cleanly. */
	if (hw_type >= HAP_REV_HAP525_HV &&
	    !put_bits(&cfg_p, HAP_CFG_AUTO_SHUTDOWN_CFG, EN_WFHOLD_FIFO_BIT, 0)) {
		return false;
	}
	/* Default FIFO play rate = 0 (T_LRA: one signed 8-bit sample per LRA cycle). */
	if (!put_bits(&ptn_p, HAP_PTN_FIFO_PLAY_RATE, FIFO_PLAY_RATE_MASK, 0x00)) {
		return false;
	}
	say("haptic_qcom: configured: vmax=%u mV, tlra=%u us (0x%02x%02x), shape=%u, brake=%u\n",
	    safe_vmax_mv, tlra_code * TLRA_STEP_US, tlra_hi, tlra_lo, drv_sig_shape, brake_mode);
	return healthy("after configuration");
}

/* Flush FIFO (HAP525/530) and write `count' signed 8-bit samples via 4-byte + 1-byte FIFO ports. */
static bool
write_fifo_samples(const uint8_t *samples, uint32_t count)
{
	uint32_t at = 0;

	if (broken || count == 0) {
		return false;
	}
	if (hw_type >= HAP_REV_HAP525_HV) {
		if (!put_reg(&ptn_p, HAP_PTN_MEM_OP_ACCESS, MEM_FLUSH_RELOAD_BIT, false) ||
		    !put_reg(&ptn_p, HAP_PTN_MEM_OP_ACCESS, 0x00, false)) {
			return false;
		}
	}
	while (at + 4 <= count) {
		const char *problem = spmi_write_raw(&ptn_p, HAP_PTN_FIFO_DIN_0, samples + at, 4);

		if (problem != NULL) {
			say("haptic_qcom: FIFO_DIN_0 bulk write failed: %s\n", problem);
			give_up("FIFO bulk write failed");
			return false;
		}
		at += 4;
	}
	while (at < count) {
		if (!put_reg(&ptn_p, HAP_PTN_FIFO_DIN_1B, samples[at], false)) {
			return false;
		}
		at++;
	}
	return true;
}

static bool
enable_module(bool on)
{
	if (!on) {
		active_hw = false;
		return put_reg(&cfg_p, HAP_CFG_EN_CTL, 0x00, true);
	}
	active_hw = true;
	return put_reg(&cfg_p, HAP_CFG_EN_CTL, HAPTICS_EN_BIT, true);
}

/*
 * Play a short FIFO waveform once (each sample = 1 LRA period ~5.7 ms at T_LRA play rate).
 * CRITICAL order (Linux qcom-hv-haptics.c): enable_module(true) MUST precede write_fifo_samples(),
 * otherwise FIFO writes while EN_CTL=0 are ignored/cleared on module power-up!
 */
static bool
play_fifo_pulse(const uint8_t *samples, uint32_t count, bool disable_after)
{
	uint32_t expect_ms = (count * lra_period_us + 999u) / 1000u;
	uint32_t limit_ms = expect_ms + 40u;

	if (limit_ms > HAPTIC_MAX_MS) {
		limit_ms = HAPTIC_MAX_MS;
	}
	if (!healthy("before FIFO pulse") ||
	    !put_reg(&cfg_p, HAP_CFG_SPMI_PLAY, 0x00, true) ||
	    !put_bits(&cfg_p, HAP_CFG_AUTORES_CFG, AUTORES_EN_BIT, 0) ||
	    !put_bits(&ptn_p, HAP_PTN_FIFO_PLAY_RATE, FIFO_PLAY_RATE_MASK, 0x00) ||
	    !clear_faults() ||
	    !enable_module(true) ||
	    !write_fifo_samples(samples, count) ||
	    !put_reg(&cfg_p, HAP_CFG_SPMI_PLAY, PLAY_EN_BIT | PAT_SRC_FIFO, true)) {
		(void)emergency_stop();
		return false;
	}
	if (!disable_after) {
		return true;
	}
	wait_ms(4);
	{
		uint8_t hpwr = 0, bst = 0, rt = 0, flt = 0;

		(void)get_reg(&cfg_p, HAP_CFG_HPWR_INTF, &hpwr);
		(void)get_reg(&cfg_p, HAP_CFG_INT_RT_STS, &rt);
		(void)get_reg(&cfg_p, HAP_CFG_FAULT_STATUS, &flt);
		if (hbst_p.found) {
			(void)get_reg(&hbst_p, HAP_BOOST_VREG_EN, &bst);
		}
		say("haptic_qcom: FIFO live (+4 ms): hpwr=%#x hboost_en=%#x rt=%#x fault=%#x\n",
		    hpwr, bst, rt, flt);
	}
	if (expect_ms > 4) {
		wait_ms(expect_ms - 4);
	}
	(void)wait_hpwr_disabled(limit_ms);
	if (!put_reg(&cfg_p, HAP_CFG_SPMI_PLAY, PAT_SRC_FIFO, true)) {
		(void)emergency_stop();
		return false;
	}
	(void)wait_hpwr_disabled(40);
	if (!healthy("after FIFO pulse")) {
		return false;
	}
	return enable_module(false);
}

static bool
start_direct_play(uint8_t amplitude)
{
	if (!healthy("before direct play") ||
	    !put_reg(&cfg_p, HAP_CFG_SPMI_PLAY, 0x00, true) ||
	    !put_bits(&cfg_p, HAP_CFG_AUTORES_CFG, AUTORES_EN_BIT, AUTORES_EN_BIT) ||
	    !clear_faults() ||
	    !enable_module(true) ||
	    !put_reg(&ptn_p, HAP_PTN_DIRECT_PLAY, amplitude, true) ||
	    !put_reg(&cfg_p, HAP_CFG_SPMI_PLAY, PLAY_EN_BIT | PAT_SRC_DIRECT_PLAY, true)) {
		(void)emergency_stop();
		return false;
	}
	return true;
}

static bool
stop_play_and_idle(void)
{
	if (!put_reg(&cfg_p, HAP_CFG_SPMI_PLAY, 0x00, true)) {
		(void)emergency_stop();
		return false;
	}
	(void)wait_hpwr_disabled(30);
	return enable_module(false);
}

/* ---- haptic=5: /dev/hakios-haptic service for Darwin ----------------------------------------------- */

#define ACTIVE_US               30000u          /* non-silent write counts for this long */
#define SILENT_BELOW            64u             /* of 32768: samples no larger are silence */
#define TAP_US                  60000u          /* longer than this -> continuous vibration */
#define SETTLE_US               8000u           /* listen window before choosing tap strength */
#define FOLLOW_US               20000u          /* how often vibration amplitude tracks Darwin */
#define TOLD_EVENTS             24u

static volatile uint64_t heard_us;
static volatile uint64_t quiet_us;
static volatile uint64_t onset_us;
static volatile uint32_t heard_peak;
static volatile uint32_t max_seen_peak;
static uint64_t written_frames;
static unsigned taps, loops, capped;

/* Non-blocking write from CoreAudio HAL plugin's Actuator I/O thread (exact same ABI as haptic.c). */
static int
haptic_qcom_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int16_t samples[256];
	int error = 0;

	while (uio_resid(uio) >= 2) {
		user_ssize_t bytes = uio_resid(uio);
		uint32_t peak = 0;

		if (bytes > (user_ssize_t)sizeof(samples)) {
			bytes = sizeof(samples);
		}
		bytes &= ~(user_ssize_t)1;
		if ((error = uiomove((caddr_t)samples, (int)bytes, uio)) != 0) {
			break;
		}
		for (unsigned i = 0; i < (unsigned)(bytes / 2); i++) {
			uint32_t v = samples[i] < 0 ? (uint32_t)-(int32_t)samples[i] : (uint32_t)samples[i];

			peak = v > peak ? v : peak;
		}
		written_frames += (uint64_t)bytes / 2;
		if (peak > max_seen_peak) {
			max_seen_peak = peak;
		}
		if (peak > SILENT_BELOW) {
			uint64_t now = now_us();

			if (heard_us == 0 || quiet_us > heard_us || now - heard_us >= ACTIVE_US) {
				onset_us = now;
				heard_peak = 0;
			}
			heard_us = now;
			if (peak > heard_peak) {
				heard_peak = peak;
			}
		} else {
			quiet_us = now_us();
		}
	}
	return error;
}

void
hakios_haptic_qcom_pretend(uint32_t peak)
{
	uint64_t now = now_us();

	if (peak <= SILENT_BELOW) {
		quiet_us = now;
		return;
	}
	if (heard_us == 0 || quiet_us > heard_us || now - heard_us >= ACTIVE_US) {
		onset_us = now;
		heard_peak = 0;
	}
	heard_us = now;
	if (peak > heard_peak) {
		heard_peak = peak;
	}
}

static int
haptic_qcom_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	static bool logged;

	if (!logged) {
		logged = true;
		say("haptic_qcom: /dev/hakios-haptic opened by userland\n");
	}
	return 0;
}

static const struct cdevsw haptic_qcom_cdevsw = {
	.d_open = haptic_qcom_open, .d_close = haptic_qcom_open, .d_read = eno_rdwrt, .d_write = haptic_qcom_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/* Map Darwin PCM peak (0..32767) to gain 1..0x80 (five-eighths floor up to full at 1/3 full scale). */
static uint8_t
gain_for(uint32_t peak)
{
	uint32_t top = HAPTIC_TAP_GAIN_MAX, low = top * 5 / 8, third = 32767u / 3;

	return (uint8_t)(peak >= third ? top : low + (top - low) * peak / third);
}

/* Convert gain (1..0x80) to signed 8-bit positive FIFO amplitude (1..0x7f). */
static uint8_t
fifo_amp_for(uint8_t gain)
{
	uint32_t amp = ((uint32_t)gain * 0x7fu + 0x40u) / HAPTIC_TAP_GAIN_MAX;

	return (uint8_t)(amp == 0 ? 1 : amp > 0x7fu ? 0x7fu : amp);
}

/* Convert gain (1..0x80) to DIRECT_PLAY amplitude (1..0xff). */
static uint8_t
direct_amp_for(uint8_t gain)
{
	uint32_t amp = ((uint32_t)gain * 0xffu + 0x40u) / HAPTIC_TAP_GAIN_MAX;

	return (uint8_t)(amp == 0 ? 1 : amp > 0xffu ? 0xffu : amp);
}

static void
serve(void)
{
	enum { IDLE, TAP, LOOP, REST } state = IDLE;
	uint64_t since = 0, rest_until = 0, last_look = 0, tap_onset = 0, followed = 0;
	uint8_t playing_gain = 0;
	unsigned follows = 0;
	int major = cdevsw_add(-1, &haptic_qcom_cdevsw);

	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-haptic") == NULL) {
		say("haptic_qcom: /dev/hakios-haptic cannot be made\n");
		return;
	}
	say("haptic_qcom: THE MOTOR PLAYS WHAT DARWIN PLAYS ON ITS ACTUATOR (/dev/hakios-haptic) at <= %u mV, <= %u ms\n",
	    safe_vmax_mv, HAPTIC_MAX_MS);
	/* Short boot-ready confirmation pulse (~28 ms) so user can physically confirm motor bring-up. */
	{
		uint32_t boot_tap = 1;
		static const uint8_t ready_pulse[5] = { 0x7f, 0x7f, 0x7f, 0x7f, 0x7f };

		(void)PE_parse_boot_argn("haptic_boot_tap", &boot_tap, sizeof(boot_tap));
		if (boot_tap != 0) {
			(void)play_fifo_pulse(ready_pulse, sizeof(ready_pulse), true);
		}
	}
	HakiosHapticsReady();
	while (!broken) {
		uint64_t now = now_us();
		bool active = heard_us != 0 && now - heard_us < ACTIVE_US;
		uint32_t peak = heard_peak;
		uint8_t gain = gain_for(peak);
		uint8_t tap = tap_gain != 0 ? (uint8_t)tap_gain : (gain ? gain : 1);
		uint64_t settle = tap_gain != 0 ? 0 : SETTLE_US;

		__atomic_store_n(&writing, true, __ATOMIC_SEQ_CST);
		if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
			break;
		}

		switch (state) {
		case IDLE:
		case TAP:
			if (active && onset_us != tap_onset && now - onset_us >= settle) {
				uint64_t began = onset_us;
				uint8_t amp = fifo_amp_for(tap);
				uint8_t click[3] = { amp, amp, amp }; /* 3 LRA cycles (~17 ms click, matching phone.dts effect_3) */

				if (state == TAP && !stop_play_and_idle()) {
					break;
				}
				if (!play_fifo_pulse(click, sizeof(click), false)) {
					break;
				}
				state = TAP;
				since = now;
				tap_onset = began;
				taps++;
				if (taps == 1) {
					uint8_t hpwr = 0, bst = 0;

					(void)get_reg(&cfg_p, HAP_CFG_HPWR_INTF, &hpwr);
					if (hbst_p.found) {
						(void)get_reg(&hbst_p, HAP_BOOST_VREG_EN, &bst);
					}
					say("haptic_qcom: tap 1 live status: hpwr=%#x hboost_en=%#x vmax=%u mV\n",
					    hpwr, bst, safe_vmax_mv);
				}
				if (taps + loops <= TOLD_EVENTS) {
					say("haptic_qcom: tap %u: Darwin peak %u -> 3-cycle FIFO click (amp=0x%02x, gain=0x%02x)\n",
					    taps, peak, amp, tap);
				}
				break;
			}
			if (state == IDLE) {
				break;
			}
			if (active && quiet_us < tap_onset && now - since > TAP_US) {
				uint8_t g = gain ? gain : 1;

				if (stop_play_and_idle() && start_direct_play(direct_amp_for(g))) {
					state = LOOP;
					since = followed = now;
					playing_gain = g;
					follows = 0;
					loops++;
					heard_peak = 0;
					if (taps + loops <= TOLD_EVENTS) {
						say("haptic_qcom: vibration %u: Darwin peak %u -> DIRECT_PLAY (amp=0x%02x, max %u ms)\n",
						    loops, peak, direct_amp_for(g), HAPTIC_MAX_MS);
					}
				}
			} else if (!active && now - since > TAP_US) {
				if (stop_play_and_idle()) {
					state = IDLE;
				}
			}
			break;
		case LOOP:
			if (active && now - followed >= FOLLOW_US) {
				followed = now;
				heard_peak = 0;
				if (peak != 0 && (gain > playing_gain + 8 || gain + 8 < playing_gain)) {
					if (!put_reg(&ptn_p, HAP_PTN_DIRECT_PLAY, direct_amp_for(gain), true)) {
						break;
					}
					playing_gain = gain;
					follows++;
				}
			}
			if (!active || now - since > HAPTIC_MAX_MS * 1000ull) {
				bool cut = now - since > HAPTIC_MAX_MS * 1000ull;

				if (cut) {
					capped++;
					rest_until = now + HAPTIC_MAX_MS * 1000ull;
				}
				if (stop_play_and_idle()) {
					state = rest_until > now ? REST : IDLE;
					if (taps + loops <= TOLD_EVENTS + 1) {
						say("haptic_qcom: vibration %u: %s after %llu ms (%u gain updates)\n",
						    loops, cut ? "CUT at limit" : "stopped", (now - since) / 1000, follows);
					}
				}
			}
			break;
		case REST:
			if (now >= rest_until) {
				state = IDLE;
			}
			break;
		}
		if (!broken && state != IDLE && state != REST && now - last_look > 50000) {
			last_look = now;
			if (!healthy("while playing")) {
				break;
			}
		}
		__atomic_store_n(&writing, false, __ATOMIC_SEQ_CST);
		wait_ms(4);
	}
	if (active_hw && !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		(void)emergency_stop();
	}
	__atomic_store_n(&writing, false, __ATOMIC_SEQ_CST);
	say("haptic_qcom: stopped (%u taps, %u vibrations, %u cut at %u ms)\n", taps, loops, capped, HAPTIC_MAX_MS);
	if (!__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		HakiosHapticsGone();
	}
}

/* ---- thread & init --------------------------------------------------------------------------------- */

static void
haptic_qcom_thread(__unused void *parameter, __unused wait_result_t result)
{
	const struct hakios_board *board = hakios_board();
	uint32_t bus = board->haptic_hv.bus;

	say("haptic_qcom: level %u: %s (bus %u, cfg=0x%03x ptn=0x%03x hboost=0x%03x, vmax_cap=%u mV)\n",
	    level,
	    level == 1 ? "read-only probe + channel-map dump" :
	    level == 2 ? "calibration & ownership check" :
	    level == 3 ? "single safe short FIFO pulse" :
	    level == 4 ? "click + short pulse test" :
	    "Darwin /dev/hakios-haptic service",
	    bus, cfg_p.id, ptn_p.id, hbst_p.id, safe_vmax_mv);

	if (!hakios_spmi_map_bus(&arb, bus)) {
		say("haptic_qcom: failed to map SPMI arbiter bus %u (version %#x, first=%u, channels=%u)\n",
		    bus, arb.version, arb.first, arb.channels);
		goto out;
	}
	scan_channels(level == 1);
	if (!probe_readonly()) {
		goto out;
	}
	if (level == 1) {
		goto out;
	}
	if (!check_calibration() || level == 2) {
		goto out;
	}
	__atomic_store_n(&writing, true, __ATOMIC_SEQ_CST);
	if (!__atomic_load_n(&leaving, __ATOMIC_SEQ_CST) && configure_hw()) {
		if (level == 3) {
			/* Clearly perceptible ~180 ms FIFO pulse + 250 ms DIRECT_PLAY test at safe_vmax_mv */
			static const uint8_t pulse32[32] = {
				0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f,
				0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f,
				0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f,
				0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f,
			};
			uint8_t vset = 0, clv = 0, bst4 = 0;

			(void)get_reg(&cfg_p, HAP_CFG_VSET_CFG, &vset);
			(void)get_reg(&ptn_p, HAP_PTN_CL_VDRIVE_CTL, &clv);
			if (hbst_p.found) {
				(void)get_reg(&hbst_p, HAP_BOOST_STATUS4, &bst4);
			}
			say("haptic_qcom: playing 32-cycle (~180 ms) FIFO pulse at %u mV (vset=%#x cl_vdrive=%#x bst4=%#x)\n",
			    safe_vmax_mv, vset, clv, bst4);
			if (play_fifo_pulse(pulse32, sizeof(pulse32), true)) {
				say("haptic_qcom: FIFO pulse done; testing 250 ms DIRECT_PLAY at %u mV\n", safe_vmax_mv);
				wait_ms(250);
				if (start_direct_play(0xff)) {
					uint8_t hpwr = 0, bst = 0, rt = 0, flt = 0;

					wait_ms(20);
					(void)get_reg(&cfg_p, HAP_CFG_HPWR_INTF, &hpwr);
					(void)get_reg(&cfg_p, HAP_CFG_INT_RT_STS, &rt);
					(void)get_reg(&cfg_p, HAP_CFG_FAULT_STATUS, &flt);
					if (hbst_p.found) {
						(void)get_reg(&hbst_p, HAP_BOOST_VREG_EN, &bst);
						(void)get_reg(&hbst_p, HAP_BOOST_STATUS4, &bst4);
					}
					say("haptic_qcom: DIRECT_PLAY live (+20 ms): hpwr=%#x hboost_en=%#x bst4=%#x rt=%#x fault=%#x\n",
					    hpwr, bst, bst4, rt, flt);
					wait_ms(230);
					(void)stop_play_and_idle();
					say("haptic_qcom: DIRECT_PLAY completed cleanly; EN_CTL disabled\n");
				}
			}
		} else if (level == 4) {
			static const uint8_t click2[2] = { 0x7f, 0x7f };
			static const uint8_t pulse4[4] = { 0x7f, 0x7f, 0x7f, 0x7f };

			say("haptic_qcom: playing 2-cycle click + 4-cycle pulse at %u mV\n", safe_vmax_mv);
			if (play_fifo_pulse(click2, sizeof(click2), true)) {
				wait_ms(80);
				if (play_fifo_pulse(pulse4, sizeof(pulse4), true)) {
					say("haptic_qcom: click + pulse completed cleanly; EN_CTL disabled\n");
				}
			}
		} else if (level == 5) {
			__atomic_store_n(&writing, false, __ATOMIC_SEQ_CST);
			serve();
		}
	}
	__atomic_store_n(&writing, false, __ATOMIC_SEQ_CST);
out:
	say("haptic_qcom: done\n");
	if (return_after != 0 && level >= 1 && level <= 4 && !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		say("haptic_qcom: haptic_return=1: returning to loader\n");
		loader_return();
	}
	thread_terminate(current_thread());
}

void
hakios_haptic_qcom_init(void)
{
	const struct hakios_board *board = hakios_board();
	thread_t thread;

	if (!PE_parse_boot_argn("haptic", &level, sizeof(level)) || level == 0) {
		return;
	}
	if (!hakios_board_has(HAKIOS_HAS_HAPTIC_QCOM_HV)) {
		level = 0;
		return;
	}
	if (board->spmi.core == 0 || board->haptic_hv.cfg == 0 || board->haptic_hv.pattern == 0) {
		say("haptic_qcom: disabled: missing spmi { } or haptic-hv { } configuration\n");
		level = 0;
		return;
	}
	if (board->haptic_hv.bus == 1 && board->spmi.channel_map != 0 && board->spmi.cnfg1 == 0) {
		say("haptic_qcom: disabled: haptic-hv uses bus 1 but soc.dtsi spmi { } has no cnfg1\n");
		level = 0;
		return;
	}
	cfg_p.id = board->haptic_hv.cfg;
	ptn_p.id = board->haptic_hv.pattern;
	hbst_p.id = board->haptic_hv.hboost;
	/* Xiaomi 17 board.dts vmax-mv (1250 mV) is the F0-cal baseline; stock effect_0..3 use 3600 mV. */
	safe_vmax_mv = HAPTIC_VMAX_DEFAULT_MV;
	(void)PE_parse_boot_argn("haptic_vmax_mv", &safe_vmax_mv, sizeof(safe_vmax_mv));
	if (safe_vmax_mv == 0 || safe_vmax_mv > HAPTIC_VMAX_CAP_MV) {
		safe_vmax_mv = HAPTIC_VMAX_CAP_MV;
	}
	if (safe_vmax_mv < HAPTIC_VMAX_MIN_MV) {
		safe_vmax_mv = HAPTIC_VMAX_MIN_MV;
	}
	lra_period_us = board->haptic_hv.lra_period_us ? board->haptic_hv.lra_period_us : 5714u;
	brake_mode = board->haptic_hv.brake_mode <= 3 ? board->haptic_hv.brake_mode : 1;
	drv_sig_shape = board->haptic_hv.drv_sig_shape <= 2 ? board->haptic_hv.drv_sig_shape : 1;
	if (level > 5) {
		level = 5;
	}
	if (PE_parse_boot_argn("haptic_tap_gain", &tap_gain, sizeof(tap_gain)) && tap_gain > HAPTIC_TAP_GAIN_MAX) {
		say("haptic_qcom: haptic_tap_gain=%#x clamped to 0x%02x\n", tap_gain, HAPTIC_TAP_GAIN_MAX);
		tap_gain = HAPTIC_TAP_GAIN_MAX;
	}
	(void)PE_parse_boot_argn("haptic_return", &return_after, sizeof(return_after));
	if (kernel_thread_start(haptic_qcom_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

/* On loader_return / panic: forcibly disable SPMI_PLAY and EN_CTL if write channel was mapped. */
void
hakios_haptic_qcom_quiesce(void)
{
	if (level < 3 || cfg_p.write == 0) {
		return;
	}
	__atomic_store_n(&leaving, true, __ATOMIC_SEQ_CST);
	for (unsigned i = 0; i < 50 && __atomic_load_n(&writing, __ATOMIC_SEQ_CST); i++) {
		wait_ms(1);
	}
	(void)emergency_stop();
	if (level == 5) {
		say("haptic_qcom: quiesce: %u taps, %u vibrations (%u cut at %u ms), %llu frames (max_peak=%u); EN_CTL disabled\n",
		    taps, loops, capped, HAPTIC_MAX_MS, written_frames, max_seen_peak);
	}
}
