/*
 * SM8850 (Kaanapali / Xiaomi 17 "pudding") Titan Camera stepped bring-up driver.
 *
 * Implements Phase P6 Milestones M6.1 & M6.2 as a standalone board driver:
 *   - SM8850 GCC camera clocks (0x00100000), cambistmclkcc (0x01760000), and camcc (0x0956d000)
 *   - PM8010@c / PM8010@d camera PMICs over SPMI v8 bus 1 (hakios_spmi_map_bus(&arb, 1))
 *     with transparent RPMh VRM fallback when an LDO channel is owned by AOP/RPMh
 *   - Bit-banged I2C/CCI over TLMM (i2c_gpio.h) preserving SM8850 EGPIO bits [12:11]
 *   - Standalone CSIPHY TPG (cam_csiphy_tpg13@93fd000, qcom,cam-tpg104) -> CSID-lite0
 *     (0x092d3000, qcom,csid-lite1080) -> VFE-lite0 (0x092dc000, qcom,vfe-lite1080) -> DDR
 *     via Apps SMMU stream 0x1c00/0x0
 *
 * Nothing is done unless boot-arg cam8850=N asks for it:
 *   cam8850=1  pure read-only survey (GCC, cambistmclkcc, camcc GDSCs/clocks, SPMI-1 pm8010@c/@d
 *              channel map & LDO state, RPMh cmd_db rails, SMMU 0x1c00, target sensor GPIOs).
 *              Zero registers are written.
 *   cam8850=2  M6.1: power up target sensor (default slot 2: Ultra-Wide OV50M40 @ 0x36) using exact
 *              parsed Android voltages & sequence, enable 19.2 MHz XO MCLK, read and verify 16-bit
 *              Chip ID over bit-banged I2C, and cleanly power down in reverse order.
 *   cam8850=3  M6.2a: bring up camcc + SMMU SID 0x1c00 + TPG13 (RAW10 color bars) -> CSID-lite0
 *              RDI0 -> VFE-lite0 BUS_WR WM0 -> contiguous DDR frame capture, then full teardown.
 *
 *   cam8850_slot=N    select sensor slot 0..3 (default 2 = cam-sensor2 Ultra-Wide OV50M40)
 *   cam8850_return=1  after cam8850=1..3 completes, return cleanly to loader via loader_return()
 *
 * Safety limits enforced in all modes:
 *   - Never exceeds parsed Android sensor voltages ([min_mv, max_mv] from phone.dts & .bin).
 *   - PM8010 SPMI-1 writes restricted to VSET_LB/VSET_UB/MODE_CTL/EN_CTL of LDO1..7, channel-map
 *     re-verified before every write, every write read back, and VREG_READY/OCP checked.
 *   - Any readback mismatch, OCP fault, timeout, or I2C failure immediately rolls back every rail,
 *     MCLK, reset pin, clock, GDSC, and SMMU entry in reverse order and locks out further writes.
 *   - hakios_camera_sm8850_quiesce() performs panic/exit-safe teardown without sleeping on locks.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#if defined(__has_include)
#  if __has_include(<sys/board/camera_sm8850.h>)
#    include <sys/board/camera_sm8850.h>
#  else
#    include "../../include/board/camera_sm8850.h"
#  endif
#else
#  include <sys/board/camera_sm8850.h>
#endif

#include "board.h"
#include "cache.h"
#include "kernel.h"
#include "log.h"
#include "smmu.h"

static uint32_t cam8850_level;
static uint32_t cam8850_slot = 2u;              /* default: cam-sensor2 (Ultra-Wide OV50M40) */
static uint32_t cam8850_return;
static bool cam8850_broken;
static bool cam8850_leaving;

HAKIOS_DEFINE_SAY(!cam8850_leaving && ml_get_interrupts_enabled())

#include "mmio.h"
#include "time.h"
#include "cmd_db.h"
#include "rpmh.h"
#include "spmi.h"

#define cam8850_wait_ms(ms)     hakios_wait_ms((ms), cam8850_leaving)

static vm_offset_t tlmm_base;
#define HAKIOS_TLMM             tlmm_base
#include "tlmm.h"

/* ---- Decoded Xiaomi 17 (pudding) Sensor Table (verified from phone.dts + V6.0.7 .bin) -------------- */

static const struct cam8850_sensor_desc cam8850_sensors[4] = {
	/* Slot 0: Rear Wide — OmniVision OVX9500 (3-trio C-PHY, CCI0 m1) */
	{
		.slot = 0, .name = "wide", .chip = "OVX9500", .module_name = "pudding_sunny_ovx9500_wide_i",
		.i2c_addr_7b = 0x10u, .sda_gpio = 111u, .scl_gpio = 112u, .reset_gpio = 106u,
		.mclk_idx = 5u, .mclk_gpio = 94u, .mclk_hz = 19200000u,
		.id_reg = 0x300au, .id_expected = 0x5650u, .id_mask = 0xffffu,
		.csiphy_idx = 3u, .lanes = 3u, .is_cphy = true, .lane_assign = 0x0210u, .settle = 31u,
		.pwr_count = 8u,
		.pwr = {
			{ CAM8850_PWR_RPMH_VRM,   "BOB2",    "B2B_E0", 0, 0, 0,    3296, 2640, 3296, 2, 2 },
			{ CAM8850_PWR_GPIO_REG,   "VANA",    NULL,     0, 0, 148,  2800, 2800, 2800, 0, 0 },
			{ CAM8850_PWR_PM8010_LDO, "VIO",     "L5M_E1", CAM8850_PM8010_M_SID, 5, 0, 1800, 1200, 1800, 1, 0 },
			{ CAM8850_PWR_RPMH_VRM,   "VDIG",    "L1F_E0", 0, 0, 0,    1112, 1112, 1112, 1, 0 },
			{ CAM8850_PWR_GPIO_REG,   "CUSTOM1", NULL,     0, 0, 116,  1800, 1800, 1800, 1, 0 },
			{ CAM8850_PWR_RESET,      "RESET",   NULL,     0, 0, 106,  0,    0,    0,    1, 1 },
			{ CAM8850_PWR_RPMH_VRM,   "VAF",     "L2B_E0", 0, 0, 0,    3304, 3304, 3304, 1, 0 },
			{ CAM8850_PWR_MCLK,       "MCLK5",   NULL,     0, 0, 94,   0,    0,    0,    8, 0 },
		},
	},
	/* Slot 1: Front — OmniVision OV50M40 (4-lane D-PHY, QUPv3 SE9 I2C) */
	{
		.slot = 1, .name = "front", .chip = "OV50M40", .module_name = "pudding_sunny_ov50m_front_i",
		.i2c_addr_7b = 0x10u, .sda_gpio = 4u, .scl_gpio = 5u, .reset_gpio = 7u,
		.mclk_idx = 4u, .mclk_gpio = 93u, .mclk_hz = 19200000u,
		.id_reg = 0x300bu, .id_expected = 0x504du, .id_mask = 0xffffu,
		.csiphy_idx = 4u, .lanes = 4u, .is_cphy = false, .lane_assign = 0x3210u, .settle = 28u,
		.pwr_count = 7u,
		.pwr = {
			{ CAM8850_PWR_RPMH_VRM,   "BOB2",    "B2B_E0", 0, 0, 0, 3296, 2640, 3296, 2, 2 },
			{ CAM8850_PWR_PM8010_LDO, "VAF",     "L7M_E1", CAM8850_PM8010_M_SID, 7, 0, 2800, 2800, 2800, 1, 1 },
			{ CAM8850_PWR_PM8010_LDO, "VANA",    "L3M_E1", CAM8850_PM8010_M_SID, 3, 0, 2800, 2800, 2900, 1, 1 },
			{ CAM8850_PWR_PM8010_LDO, "VIO",     "L5M_E1", CAM8850_PM8010_M_SID, 5, 0, 1800, 1200, 1800, 1, 1 },
			{ CAM8850_PWR_PM8010_LDO, "VDIG",    "L1M_E1", CAM8850_PM8010_M_SID, 1, 0, 1100, 1000, 1100, 1, 1 },
			{ CAM8850_PWR_MCLK,       "MCLK4",   NULL,     0, 0, 93, 0,   0,    0,    1, 1 },
			{ CAM8850_PWR_RESET,      "RESET",   NULL,     0, 0, 7,  0,   0,    0,   10, 1 },
		},
	},
	/* Slot 2: Rear Ultra-Wide — OmniVision OV50M40 (SIMPLEST 4-lane D-PHY target for M6.1/M6.2!) */
	{
		.slot = 2, .name = "ultra", .chip = "OV50M40", .module_name = "pudding_sunny_ov50m_ultra_i",
		.i2c_addr_7b = 0x36u, .sda_gpio = 0u, .scl_gpio = 1u, .reset_gpio = 3u,
		.mclk_idx = 2u, .mclk_gpio = 91u, .mclk_hz = 19200000u,
		.id_reg = 0x300bu, .id_expected = 0x504du, .id_mask = 0xffffu,
		.csiphy_idx = 2u, .lanes = 4u, .is_cphy = false, .lane_assign = 0x3210u, .settle = 26u,
		.pwr_count = 6u,
		.pwr = {
			{ CAM8850_PWR_RPMH_VRM,   "BOB2",    "B2B_E0", 0, 0, 0, 3296, 2640, 3296, 2, 2 },
			{ CAM8850_PWR_PM8010_LDO, "VANA",    "L6M_E1", CAM8850_PM8010_M_SID, 6, 0, 2800, 2800, 2800, 1, 0 },
			{ CAM8850_PWR_PM8010_LDO, "VIO",     "L5M_E1", CAM8850_PM8010_M_SID, 5, 0, 1800, 1200, 1800, 1, 0 },
			{ CAM8850_PWR_PM8010_LDO, "VDIG",    "L2M_E1", CAM8850_PM8010_M_SID, 2, 0, 1104, 1096, 1104, 1, 0 },
			{ CAM8850_PWR_MCLK,       "MCLK2",   NULL,     0, 0, 91, 0,   0,    0,    1, 1 },
			{ CAM8850_PWR_RESET,      "RESET",   NULL,     0, 0, 3,  0,   0,    0,   10, 1 },
		},
	},
	/* Slot 3: Rear Telephoto — Samsung S5KJN5 (3-trio C-PHY, CCI0 m0) */
	{
		.slot = 3, .name = "tele", .chip = "S5KJN5", .module_name = "pudding_sunny_s5kjn5_tele_i",
		.i2c_addr_7b = 0x2du, .sda_gpio = 109u, .scl_gpio = 110u, .reset_gpio = 105u,
		.mclk_idx = 3u, .mclk_gpio = 92u, .mclk_hz = 19200000u,
		.id_reg = 0x0000u, .id_expected = 0x38e5u, .id_mask = 0xffffu,
		.csiphy_idx = 1u, .lanes = 3u, .is_cphy = true, .lane_assign = 0x0210u, .settle = 46u,
		.pwr_count = 8u,
		.pwr = {
			{ CAM8850_PWR_RPMH_VRM,   "BOB2",    "B2B_E0",  0, 0, 0,   3296, 2640, 3296, 2, 2 },
			{ CAM8850_PWR_RPMH_VRM,   "VAF",     "L16B_E0", 0, 0, 0,   3104, 3104, 3104, 10, 1 },
			{ CAM8850_PWR_PM8010_LDO, "VIO",     "L5M_E1",  CAM8850_PM8010_M_SID, 5, 0, 1800, 1200, 1800, 1, 0 },
			{ CAM8850_PWR_PM8010_LDO, "CUSTOM1", "L4M_E1",  CAM8850_PM8010_M_SID, 4, 0, 1800, 1800, 1800, 1, 1 },
			{ CAM8850_PWR_GPIO_REG,   "VANA",    NULL,      0, 0, 113, 2200, 2200, 2200, 1, 1 },
			{ CAM8850_PWR_RPMH_VRM,   "VDIG",    "L18B_E0", 0, 0, 0,   1000, 1000, 1000, 1, 1 },
			{ CAM8850_PWR_RESET,      "RESET",   NULL,      0, 0, 105, 0,    0,    0,    1, 0 },
			{ CAM8850_PWR_MCLK,       "MCLK3",   NULL,      0, 0, 92,  0,    0,    0,    8, 1 },
		},
	},
};

/* ---- Hardware Handles & Runtime State -------------------------------------------------------------- */

static vm_offset_t gcc_base, bist_base, camcc_base;
static vm_offset_t tpg_base, csid_base, vfe_base;
static vm_offset_t rsc_base, smmu_base, smmu_second, smmu_context;
static const struct cmd_db_header *cmd_db_base;

struct pm8010_chan {
	uint16_t    ppid;
	uint16_t    channel;
	uint8_t     owner;
	bool        found;
	bool        writable;
	vm_offset_t write;
};

static struct hakios_spmi spmi1;
static bool spmi1_mapped;
static struct pm8010_chan pm8010_m_ldo[CAM8850_PM8010_LDO_COUNT + 1]; /* [1..7] */
static struct pm8010_chan pm8010_n_ldo[CAM8850_PM8010_LDO_COUNT + 1];
static struct pm8010_chan pm8010_m_ecid, pm8010_n_ecid;

/* Active power/clock tracking for guaranteed reverse-order rollback & panic quiesce */
static const struct cam8850_sensor_desc *active_sensor;
static bool step_active[CAM8850_MAX_PWR_STEPS];
static bool step_used_spmi[CAM8850_MAX_PWR_STEPS];
static uint32_t saved_gpio_cfg[CAM8850_MAX_PWR_STEPS];
static uint32_t saved_gpio_io[CAM8850_MAX_PWR_STEPS];
static uint8_t active_steps_reached;

static bool rpmh_mmcx_voted, rpmh_xo_voted;
static bool gcc_ahb_on, gcc_xo_on, gcc_hf_axi_on, gcc_sf_axi_on, gcc_bist_ahb_on;
static bool camcc_crit_on, camcc_gdsc_clk_on, camcc_sleep_clk_on, camcc_drv_xo_on, camcc_drv_ahb_on, camcc_core_ahb_on;
static bool bist_sleep_on, bist_mclk_on, bist_mclk_root_forced;
static uint8_t active_mclk_idx;
static uint32_t saved_mclk_cfg_rcgr;
static bool titan_gdsc_on;
static bool camcc_clocks_on;
static bool tpg_running, csid_running, vfe_running;

/* SMMU & DDR frame capture state */
#define CAM8850_IOVA_BASE       0x40000000ULL
#define CAM8850_HDR_BYTES       4096u
#define CAM8850_FRAME_SLOTS     2u
#define CAM8850_SMMU_SCTLR_ON   ((1u << 0) | (1u << 1) | (1u << 2) | (1u << 5) | (1u << 8) | (1u << 12))
#define CAM8850_SMMU_PTE        (3ULL | (1ULL << 6) | (2ULL << 8) | (1ULL << 10) | (1ULL << 11))

struct cam8850_frame_header {
	char        magic[8];       /* "RWCAM001" */
	uint32_t    width, height;
	uint32_t    stride;
	uint32_t    format;         /* 1 = MIPI RAW10 packed */
	uint32_t    bayer;          /* 0 = RGGB (TPG), 3 = BGGR */
	uint32_t    frames;
	uint32_t    frame_bytes;
	uint32_t    source;         /* 0 = TPG, 1 = sensor */
	char        sensor[16];
	uint32_t    last;
};

extern uint64_t loader_recording[3];
extern lck_mtx_t hakios_smmu_lock;
extern void hakios_spmi_lock(void);
extern void hakios_spmi_unlock(void);
extern void hakios_rpmh_lock(void);
extern void hakios_rpmh_unlock(void);

static vm_offset_t frame_buf, smmu_pt_buf;
static uint64_t frame_buf_bytes;
static uint32_t smmu_match = ~0u, smmu_ctx_n, smmu_old_smr, smmu_old_s2cr;
static bool smmu_active, smmu_match_taken;

static void
give_up(const char *why)
{
	if (!cam8850_broken) {
		cam8850_broken = true;
		say("cam8850: FAULT: %s — halting writes and rolling back\n", why);
	}
}

/* ---- Lock Wrappers (panic/quiesce safe) ------------------------------------------------------------ */

static void
spmi_lock(void)
{
	if (!__atomic_load_n(&cam8850_leaving, __ATOMIC_RELAXED)) {
		hakios_spmi_lock();
	}
}

static void
spmi_unlock(void)
{
	if (!__atomic_load_n(&cam8850_leaving, __ATOMIC_RELAXED)) {
		hakios_spmi_unlock();
	}
}

static void
rpmh_lock(void)
{
	if (!__atomic_load_n(&cam8850_leaving, __ATOMIC_RELAXED)) {
		hakios_rpmh_lock();
	}
}

static void
rpmh_unlock(void)
{
	if (!__atomic_load_n(&cam8850_leaving, __ATOMIC_RELAXED)) {
		hakios_rpmh_unlock();
	}
}

/* ---- SM8850 EGPIO-Claiming TLMM Helpers (pinctrl-msm.c: BIT(11)=PRESENT, BIT(12)=1 -> APPS) -------- */

static void
tlmm_cfg_claim_apps(unsigned pin, uint32_t new_cfg)
{
	uint32_t cur = rd(GPIO_CFG(pin));
	uint32_t egpio = (cur & CAM8850_TLMM_EGPIO_PRESENT) ?
	    (CAM8850_TLMM_EGPIO_PRESENT | CAM8850_TLMM_EGPIO_ENABLE) : 0u;

	wr(GPIO_CFG(pin), (new_cfg & ~CAM8850_TLMM_EGPIO_MASK) | egpio);
}

static void
tlmm_output_safe(unsigned pin, bool high, unsigned pull, unsigned ma)
{
	wr(GPIO_IO(pin), high ? 2u : 0u);
	tlmm_cfg_claim_apps(pin, pull | CFG_DRIVE_MA(ma) | CFG_OUTPUT);
}

static void
tlmm_func_safe(unsigned pin, unsigned func, unsigned pull, unsigned ma)
{
	tlmm_cfg_claim_apps(pin, pull | CFG_FUNCTION(func) | CFG_DRIVE_MA(ma));
}

static void
tlmm_restore_pin(unsigned pin, uint32_t cfg, uint32_t io)
{
	wr(GPIO_IO(pin), io & 2u);
	wr(GPIO_CFG(pin), cfg);
}

/* ---- MMIO Map Helpers ------------------------------------------------------------------------------ */

static bool
map_core_blocks(void)
{
	const struct hakios_board *b = hakios_board();
	uint32_t gcc_phys = (b != NULL && b->clocks.gcc != 0) ? b->clocks.gcc : (uint32_t)CAM8850_GCC_PHYS;
	uint32_t tlmm_phys = (b != NULL && b->pins.tlmm != 0) ? b->pins.tlmm : 0x0f100000u;

	if (gcc_base == 0) {
		gcc_base = ml_io_map(gcc_phys, CAM8850_GCC_SIZE);
	}
	if (tlmm_base == 0) {
		tlmm_base = ml_io_map(tlmm_phys, TLMM_SIZE);
	}
	if (bist_base == 0) {
		bist_base = ml_io_map(CAM8850_BIST_MCLK_PHYS, CAM8850_BIST_MCLK_SIZE);
	}
	if (camcc_base == 0) {
		camcc_base = ml_io_map(CAM8850_CAMCC_PHYS, CAM8850_CAMCC_SIZE);
	}
	if (rsc_base == 0 && b != NULL && b->rpmh.rsc != 0) {
		rsc_base = ml_io_map(b->rpmh.rsc, 0x10000UL);
	}
	if (cmd_db_base == NULL && b != NULL && b->rpmh.cmd_db != 0 && b->rpmh.cmd_db_size != 0) {
		cmd_db_base = (const struct cmd_db_header *)ml_io_map_unmappable(b->rpmh.cmd_db, b->rpmh.cmd_db_size, VM_WIMG_WCOMB);
	}
	if (smmu_base == 0 && b != NULL && b->smmu.apps != 0) {
		smmu_base = ml_io_map(b->smmu.apps, 0x1000UL);
	}
	return gcc_base != 0 && tlmm_base != 0 && bist_base != 0 && camcc_base != 0;
}

static bool
map_tpg_blocks(void)
{
	if (tpg_base == 0) {
		tpg_base = ml_io_map(CAM8850_TPG13_PHYS, CAM8850_TPG13_SIZE);
	}
	if (csid_base == 0) {
		csid_base = ml_io_map(CAM8850_CSID_LITE0_PHYS, CAM8850_CSID_LITE0_SIZE);
	}
	if (vfe_base == 0) {
		vfe_base = ml_io_map(CAM8850_VFE_LITE0_PHYS, CAM8850_VFE_LITE0_SIZE);
	}
	return tpg_base != 0 && csid_base != 0 && vfe_base != 0;
}

/* ---- RPMh ARC & VRM Helpers ------------------------------------------------------------------------ */

static uint32_t
rpmh_lookup_addr(const char *name, uint16_t *levels, unsigned max, unsigned *count)
{
	const struct hakios_board *b = hakios_board();

	if (cmd_db_base == NULL || b == NULL || name == NULL) {
		if (count != NULL) {
			*count = 0;
		}
		return 0;
	}
	return hakios_cmd_db_levels(cmd_db_base, b->rpmh.cmd_db_size, name, levels, max, count);
}

static bool
rpmh_send_cmds(const uint32_t *addrs, const uint32_t *vals, unsigned count)
{
	const struct hakios_board *b = hakios_board();
	const char *err;

	if (b == NULL || rsc_base == 0 || b->rpmh.tcs_offset == 0) {
		return false;
	}
	rpmh_lock();
	err = hakios_rpmh_send_rsc(rsc_base, b->rpmh.tcs_offset, addrs, vals, count);
	rpmh_unlock();
	if (err != NULL) {
		say("cam8850: RPMh send failed: %s\n", err);
		return false;
	}
	return true;
}

static bool
rpmh_vote_arc(const char *name, uint16_t min_level, bool on)
{
	uint16_t levels[16];
	unsigned count = 0;
	uint32_t addr = rpmh_lookup_addr(name, levels, 16, &count);
	uint32_t val = 0;

	if (addr == 0) {
		say("cam8850: RPMh resource %s not in cmd_db\n", name);
		return false;
	}
	if (on) {
		bool found = false;
		for (unsigned i = 0; i < count; i++) {
			if (levels[i] >= min_level) {
				val = i;
				found = true;
				break;
			}
		}
		if (!found) {
			val = count > 0 ? count - 1u : 1u;
		}
	}
	return rpmh_send_cmds(&addr, &val, 1u);
}

static bool
rpmh_vrm_rail(const char *name, uint16_t mv, bool on)
{
	uint32_t base = rpmh_lookup_addr(name, NULL, 0, NULL);
	uint32_t addrs[3], vals[3];

	if (base == 0) {
		say("cam8850: RPMh VRM %s not in cmd_db\n", name);
		return false;
	}
	if (on) {
		addrs[0] = base + CAM8850_VRM_VOLTAGE_OFF;
		vals[0] = mv;
		addrs[1] = base + CAM8850_VRM_MODE_OFF;
		vals[1] = PM8010_MODE_NPM;
		addrs[2] = base + CAM8850_VRM_ENABLE_OFF;
		vals[2] = 1u;
		return rpmh_send_cmds(addrs, vals, 3u);
	}
	addrs[0] = base + CAM8850_VRM_ENABLE_OFF;
	vals[0] = 0u;
	return rpmh_send_cmds(addrs, vals, 1u);
}

/* ---- SPMI-1 PM8010@c / PM8010@d Access ------------------------------------------------------------- */

static void
spmi1_scan_pm8010(void)
{
	if (!spmi1_mapped) {
		spmi1_mapped = hakios_spmi_map_bus(&spmi1, CAM8850_SPMI_BUS);
	}
	if (!spmi1_mapped) {
		say("cam8850: SPMI bus 1 not available (spmi.cnfg1 or v8 arbiter missing)\n");
		return;
	}
	for (uint32_t i = 1; i <= CAM8850_PM8010_LDO_COUNT; i++) {
		pm8010_m_ldo[i] = (struct pm8010_chan){ .ppid = PM8010_PPID(CAM8850_PM8010_M_SID, PM8010_PERIPH_LDO(i)) };
		pm8010_n_ldo[i] = (struct pm8010_chan){ .ppid = PM8010_PPID(CAM8850_PM8010_N_SID, PM8010_PERIPH_LDO(i)) };
	}
	pm8010_m_ecid = (struct pm8010_chan){ .ppid = PM8010_PPID(CAM8850_PM8010_M_SID, PM8010_PERIPH_ECID) };
	pm8010_n_ecid = (struct pm8010_chan){ .ppid = PM8010_PPID(CAM8850_PM8010_N_SID, PM8010_PERIPH_ECID) };

	for (uint32_t ch = 0; ch < spmi1.channels; ch++) {
		uint16_t id = (uint16_t)SPMI_ID_OF(hakios_spmi_channel_map(&spmi1, ch));
		uint8_t owner = (uint8_t)hakios_spmi_channel_owner(&spmi1, ch);
		struct pm8010_chan *dst = NULL;

		if (id == pm8010_m_ecid.ppid) {
			dst = &pm8010_m_ecid;
		} else if (id == pm8010_n_ecid.ppid) {
			dst = &pm8010_n_ecid;
		} else {
			for (uint32_t i = 1; i <= CAM8850_PM8010_LDO_COUNT; i++) {
				if (id == pm8010_m_ldo[i].ppid) {
					dst = &pm8010_m_ldo[i];
					break;
				}
				if (id == pm8010_n_ldo[i].ppid) {
					dst = &pm8010_n_ldo[i];
					break;
				}
			}
		}
		if (dst != NULL && (!dst->found || owner == spmi1.system)) {
			dst->found = true;
			dst->channel = (uint16_t)ch;
			dst->owner = owner;
			dst->writable = (owner == spmi1.system);
		}
	}
}

static struct pm8010_chan *
pm8010_ldo_chan(uint8_t sid, uint8_t ldo)
{
	if (ldo < 1u || ldo > CAM8850_PM8010_LDO_COUNT) {
		return NULL;
	}
	if (sid == CAM8850_PM8010_M_SID) {
		return &pm8010_m_ldo[ldo];
	}
	if (sid == CAM8850_PM8010_N_SID) {
		return &pm8010_n_ldo[ldo];
	}
	return NULL;
}

static const char *
pm8010_spmi_read(const struct pm8010_chan *c, uint8_t reg, uint8_t *buf, uint32_t count)
{
	const char *err = NULL;

	if (!spmi1_mapped || c == NULL || !c->found) {
		return "no spmi-1 channel";
	}
	for (int tries = 0; tries < 3; tries++) {
		spmi_lock();
		err = hakios_spmi_read(hakios_spmi_observer(&spmi1, c->channel), reg, buf, count);
		spmi_unlock();
		if (err == NULL || strcmp(err, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	return err;
}

/* Strict allowlist + channel-map re-check + readback verification for PM8010 LDO registers */
static bool
pm8010_spmi_write_verified(struct pm8010_chan *c, uint8_t reg, uint8_t val, bool force)
{
	const char *err = NULL;
	uint8_t back = 0xffu;
	bool allowed = (reg == PM8010_REG_VSET_LB || reg == PM8010_REG_VSET_UB ||
	                reg == PM8010_REG_MODE_CTL || reg == PM8010_REG_EN_CTL);

	if ((cam8850_broken && !force) || !allowed || !spmi1_mapped || c == NULL || !c->found || !c->writable) {
		if (!force) {
			give_up(!allowed ? "disallowed pm8010 register" : "pm8010 spmi-1 channel not writable");
		}
		return false;
	}
	if (SPMI_ID_OF(hakios_spmi_channel_map(&spmi1, c->channel)) != c->ppid) {
		if (!force) {
			give_up("spmi-1 channel map changed under pm8010");
		}
		return false;
	}
	if (c->write == 0) {
		c->write = hakios_spmi_map_write(&spmi1, c->channel);
		if (c->write == 0) {
			if (!force) {
				give_up("cannot map pm8010 spmi-1 write channel");
			}
			return false;
		}
	}
	for (int tries = 0; tries < 3; tries++) {
		spmi_lock();
		err = hakios_spmi_write(c->write, reg, val);
		spmi_unlock();
		if (err == NULL || strcmp(err, SPMI_SAYS_DROPPED) != 0) {
			break;
		}
	}
	if (err != NULL) {
		say("cam8850: pm8010 ppid=%#x reg=%#x <- %#x failed: %s\n", c->ppid, reg, val, err);
		if (!force) {
			give_up("pm8010 spmi-1 write error");
		}
		return false;
	}
	err = pm8010_spmi_read(c, reg, &back, 1u);
	if (err != NULL || back != val) {
		say("cam8850: pm8010 ppid=%#x reg=%#x <- %#x readback mismatch (got %#x, err=%s)\n",
		    c->ppid, reg, val, back, err ? err : "none");
		if (!force) {
			give_up("pm8010 spmi-1 readback mismatch");
		}
		return false;
	}
	return true;
}

static bool
pm8010_ldo_enable_spmi(const struct cam8850_pwr_step *st)
{
	struct pm8010_chan *c = pm8010_ldo_chan(st->pm8010_sid, st->pm8010_ldo);
	uint16_t sel = 0, actual_mv = 0;
	uint8_t vlb = 0, vub = 0, status = 0;

	if (!pm8010_ldo_mv_to_selector(st->pm8010_ldo, st->target_mv, st->min_mv, st->max_mv, &sel, &actual_mv)) {
		say("cam8850: %s: invalid PM8010 LDO%u voltage %u mV (allowed %u..%u mV)\n",
		    st->label, st->pm8010_ldo, st->target_mv, st->min_mv, st->max_mv);
		give_up("sensor rail voltage outside Android bounds");
		return false;
	}
	pm8010_ldo_encode_vset(actual_mv, &vlb, &vub);
	if (!pm8010_spmi_write_verified(c, PM8010_REG_VSET_LB, vlb, false) ||
	    !pm8010_spmi_write_verified(c, PM8010_REG_VSET_UB, vub, false) ||
	    !pm8010_spmi_write_verified(c, PM8010_REG_MODE_CTL, PM8010_MODE_NPM, false) ||
	    !pm8010_spmi_write_verified(c, PM8010_REG_EN_CTL, PM8010_EN_CTL_ENABLE, false)) {
		return false;
	}
	for (unsigned tries = 0; tries < 20; tries++) {
		spin_us(50);
		if (pm8010_spmi_read(c, PM8010_REG_STATUS1, &status, 1u) != NULL) {
			give_up("pm8010 STATUS1 read failed");
			return false;
		}
		if (status & PM8010_STATUS1_OCP) {
			say("cam8850: %s (PM8010 LDO%u) OVER-CURRENT (status=%#x)\n", st->label, st->pm8010_ldo, status);
			(void)pm8010_spmi_write_verified(c, PM8010_REG_EN_CTL, 0u, true);
			give_up("pm8010 LDO over-current fault");
			return false;
		}
		if (status & PM8010_STATUS1_VREG_READY) {
			say("cam8850: %s (PM8010@%x LDO%u) ON @ %u mV (sel=%u, status=%#x)\n",
			    st->label, st->pm8010_sid, st->pm8010_ldo, actual_mv, sel, status);
			return true;
		}
	}
	say("cam8850: %s (PM8010@%x LDO%u) VREG_READY timeout (status=%#x)\n",
	    st->label, st->pm8010_sid, st->pm8010_ldo, status);
	(void)pm8010_spmi_write_verified(c, PM8010_REG_EN_CTL, 0u, true);
	give_up("pm8010 LDO not ready");
	return false;
}

static void
pm8010_ldo_disable_spmi(const struct cam8850_pwr_step *st)
{
	struct pm8010_chan *c = pm8010_ldo_chan(st->pm8010_sid, st->pm8010_ldo);

	if (c != NULL && c->found && c->writable) {
		if (pm8010_spmi_write_verified(c, PM8010_REG_EN_CTL, 0u, true)) {
			say("cam8850: %s (PM8010@%x LDO%u) OFF (SPMI-1)\n", st->label, st->pm8010_sid, st->pm8010_ldo);
		}
	}
}

/* ---- Clocks & GDSC Helpers (GCC, cambistmclkcc, camcc) --------------------------------------------- */

static bool
wait_mmio_bits(vm_offset_t base, uint32_t off, uint32_t mask, uint32_t want, uint32_t timeout_us)
{
	for (uint32_t waited = 0; waited <= timeout_us; waited += 10u) {
		if ((rd(base + off) & mask) == want) {
			return true;
		}
		spin_us(10);
	}
	return false;
}

static bool
cbcr_enable_opts(vm_offset_t base, uint32_t off, const char *name, bool *track, bool skip_halt)
{
	uint32_t v = rd(base + off);
	uint32_t after;

	if (v & CAM8850_CBCR_ENABLE) {
		return true;                    /* already enabled by firmware — leave enabled on teardown */
	}
	wr(base + off, v | CAM8850_CBCR_ENABLE);
	after = rd(base + off);
	if (!(after & CAM8850_CBCR_ENABLE)) {
		if (!(after & CAM8850_CBCR_CLK_OFF)) {
			return true;            /* branch already running (CLK_OFF==0) with HW-owned enable bit (e.g. cam_cc_core_ahb=0x8000000) */
		}
		say("cam8850: %s (%#x) enable did not read back (%#x)\n", name, off, after);
		give_up("clock branch enable readback mismatch");
		return false;
	}
	*track = true;
	if (skip_halt) {
		/* BRANCH_HALT_SKIP / HWCG branches (e.g. gcc_camera_hf_axi_clk, critical_cbcrs) keep CLK_OFF until downstream traffic */
		spin_us(10);
		return true;
	}
	if (!wait_mmio_bits(base, off, CAM8850_CBCR_CLK_OFF, 0u, 1000u)) {
		say("cam8850: %s (%#x) CLK_OFF stayed set (%#x)\n", name, off, rd(base + off));
		give_up("clock branch stuck off");
		return false;
	}
	return true;
}

static bool
cbcr_enable(vm_offset_t base, uint32_t off, const char *name, bool *track)
{
	return cbcr_enable_opts(base, off, name, track, false);
}

static void
cbcr_disable(vm_offset_t base, uint32_t off, bool *track)
{
	if (*track) {
		wr(base + off, rd(base + off) & ~CAM8850_CBCR_ENABLE);
		*track = false;
	}
}

static bool
rcg_set_xo_opts(vm_offset_t base, uint32_t cmd_off, const char *name, uint32_t *saved_cfg, bool hw_clk_ctrl, bool keep_root_en)
{
	uint32_t cfg_off = cmd_off + 4u;
	uint32_t orig_cfg = rd(base + cfg_off);
	uint32_t want_mask = 0x371fu | CAM8850_RCG_CFG_HW_CLK_CTRL;
	uint32_t want_val = 1u | (hw_clk_ctrl ? CAM8850_RCG_CFG_HW_CLK_CTRL : 0u);
	uint32_t new_cfg;

	if (saved_cfg != NULL) {
		*saved_cfg = orig_cfg;
	}
	/* Follow Linux clk_rcg2_enable(): force root ON, write CFG (P_BI_TCXO=0, pre_div=1, optional HW_CLK_CTRL), update */
	wr(base + cmd_off, rd(base + cmd_off) | CAM8850_RCG_CMD_ROOT_EN);
	if (!wait_mmio_bits(base, cmd_off, CAM8850_RCG_CMD_ROOT_OFF, 0u, 500u)) {
		say("cam8850: RCG %s (%#x) force-root ROOT_OFF stayed set (cmd=%#x cfg=%#x)\n",
		    name, cmd_off, rd(base + cmd_off), orig_cfg);
	}

	new_cfg = (orig_cfg & ~want_mask) | want_val;
	wr(base + cfg_off, new_cfg);
	if ((rd(base + cfg_off) & want_mask) != want_val) {
		if (!keep_root_en) {
			wr(base + cmd_off, rd(base + cmd_off) & ~CAM8850_RCG_CMD_ROOT_EN);
		}
		say("cam8850: RCG %s cfg (%#x) readback mismatch (got %#x want %#x)\n",
		    name, cfg_off, rd(base + cfg_off), new_cfg);
		give_up("RCG cfg readback mismatch");
		return false;
	}
	wr(base + cmd_off, rd(base + cmd_off) | CAM8850_RCG_CMD_UPDATE);
	if (!wait_mmio_bits(base, cmd_off, CAM8850_RCG_CMD_UPDATE, 0u, 1000u)) {
		if (!keep_root_en) {
			wr(base + cmd_off, rd(base + cmd_off) & ~CAM8850_RCG_CMD_ROOT_EN);
		}
		say("cam8850: RCG %s cmd (%#x) update timeout (cmd=%#x cfg=%#x)\n",
		    name, cmd_off, rd(base + cmd_off), rd(base + cfg_off));
		give_up("RCG update timeout");
		return false;
	}
	if (!keep_root_en) {
		wr(base + cmd_off, rd(base + cmd_off) & ~CAM8850_RCG_CMD_ROOT_EN);
	}
	return true;
}

static bool
rcg_set_xo(vm_offset_t base, uint32_t cmd_off, const char *name, uint32_t *saved_cfg, bool hw_clk_ctrl)
{
	return rcg_set_xo_opts(base, cmd_off, name, saved_cfg, hw_clk_ctrl, false);
}

/* cambistmclkcc@1760000 is independent of camcc/titan_top_gdsc (only needs xo.lvl + gcc_camera_xo + gcc_cam_bist_mclk_ahb) */
static bool
bist_mclk_prereq_up(void)
{
	if (!rpmh_xo_voted && cmd_db_base != NULL && rsc_base != 0) {
		if (rpmh_vote_arc("xo.lvl", 3u, true)) {
			rpmh_xo_voted = true;
		}
	}
	return cbcr_enable(gcc_base, CAM8850_GCC_CAMERA_XO_CBCR, "gcc_camera_xo", &gcc_xo_on) &&
	    cbcr_enable(gcc_base, CAM8850_GCC_BIST_MCLK_AHB_CBCR, "gcc_cam_bist_mclk_ahb", &gcc_bist_ahb_on);
}

static bool
subsystem_prereq_up(bool need_axi)
{
	if (!rpmh_mmcx_voted && cmd_db_base != NULL && rsc_base != 0) {
		if (rpmh_vote_arc("mmcx.lvl", 128u, true)) {
			rpmh_mmcx_voted = true;
		}
	}
	if (!rpmh_xo_voted && cmd_db_base != NULL && rsc_base != 0) {
		if (rpmh_vote_arc("xo.lvl", 3u, true)) {
			rpmh_xo_voted = true;
		}
	}
	if (!cbcr_enable(gcc_base, CAM8850_GCC_CAMERA_AHB_CBCR, "gcc_camera_ahb", &gcc_ahb_on) ||
	    !cbcr_enable(gcc_base, CAM8850_GCC_CAMERA_XO_CBCR, "gcc_camera_xo", &gcc_xo_on)) {
		return false;
	}
	if (need_axi) {
		/* gcc-kaanapali.c: gcc_camera_hf_axi_clk & gcc_camera_sf_axi_clk are BRANCH_HALT_SKIP + hwcg_bit=1 */
		if (!cbcr_enable_opts(gcc_base, CAM8850_GCC_CAMERA_HF_AXI_CBCR, "gcc_camera_hf_axi", &gcc_hf_axi_on, true) ||
		    !cbcr_enable_opts(gcc_base, CAM8850_GCC_CAMERA_SF_AXI_CBCR, "gcc_camera_sf_axi", &gcc_sf_axi_on, true)) {
			return false;
		}
	}
	/* camcc-canoe.ko probe critical_cbcrs (0x21308/0x21364/0x21368/0x21390/0x21398 + 0x212f4=0xc1) */
	if (!cbcr_enable_opts(camcc_base, CAM8850_CAMCC_CAMNOC_CRIT_CBCR, "cam_cc_camnoc_crit", &camcc_crit_on, true) ||
	    !cbcr_enable_opts(camcc_base, CAM8850_CAMCC_GDSC_CBCR, "cam_cc_gdsc", &camcc_gdsc_clk_on, true) ||
	    !cbcr_enable_opts(camcc_base, CAM8850_CAMCC_SLEEP_CBCR, "cam_cc_sleep", &camcc_sleep_clk_on, true) ||
	    !cbcr_enable_opts(camcc_base, CAM8850_CAMCC_DRV_XO_CBCR, "cam_cc_drv_xo", &camcc_drv_xo_on, true) ||
	    !cbcr_enable_opts(camcc_base, CAM8850_CAMCC_DRV_AHB_CBCR, "cam_cc_drv_ahb", &camcc_drv_ahb_on, true)) {
		return false;
	}
	wr(camcc_base + CAM8850_CAMCC_CAMNOC_CTRL, 0xc1u);
	/* cam_cc_titan_top_gdsc (0x21334; POLL_CFG_GDSCR at 0x21338 BIT(16) = GDSC_POWER_UP_COMPLETE) */
	if (!(rd(camcc_base + CAM8850_CAMCC_TITAN_TOP_CFG_GDSCR) & CAM8850_CFG_GDSCR_PWR_UP_DONE)) {
		uint32_t g = rd(camcc_base + CAM8850_CAMCC_TITAN_TOP_GDSCR);
		wr(camcc_base + CAM8850_CAMCC_TITAN_TOP_GDSCR, g & ~CAM8850_GDSCR_SW_COLLAPSE);
		if ((rd(camcc_base + CAM8850_CAMCC_TITAN_TOP_GDSCR) & CAM8850_GDSCR_SW_COLLAPSE) != 0u) {
			give_up("titan_top_gdsc SW_COLLAPSE clear failed");
			return false;
		}
		titan_gdsc_on = true;
		if (!wait_mmio_bits(camcc_base, CAM8850_CAMCC_TITAN_TOP_CFG_GDSCR, CAM8850_CFG_GDSCR_PWR_UP_DONE,
		    CAM8850_CFG_GDSCR_PWR_UP_DONE, 1000u)) {
			say("cam8850: titan_top_gdsc PWR_ON timeout (gdscr=%#x cfg=%#x)\n",
			    rd(camcc_base + CAM8850_CAMCC_TITAN_TOP_GDSCR),
			    rd(camcc_base + CAM8850_CAMCC_TITAN_TOP_CFG_GDSCR));
			give_up("titan_top_gdsc power-on timeout");
			return false;
		}
		say("cam8850: titan_top_gdsc ON (gdscr=%#x cfg=%#x)\n",
		    rd(camcc_base + CAM8850_CAMCC_TITAN_TOP_GDSCR),
		    rd(camcc_base + CAM8850_CAMCC_TITAN_TOP_CFG_GDSCR));
	}
	return true;
}

static void
subsystem_prereq_down(void)
{
	if (titan_gdsc_on) {
		wr(camcc_base + CAM8850_CAMCC_TITAN_TOP_GDSCR,
		    rd(camcc_base + CAM8850_CAMCC_TITAN_TOP_GDSCR) | CAM8850_GDSCR_SW_COLLAPSE);
		(void)wait_mmio_bits(camcc_base, CAM8850_CAMCC_TITAN_TOP_CFG_GDSCR, CAM8850_CFG_GDSCR_PWR_DN_DONE,
		    CAM8850_CFG_GDSCR_PWR_DN_DONE, 500u);
		titan_gdsc_on = false;
	}
	cbcr_disable(camcc_base, CAM8850_CAMCC_DRV_AHB_CBCR, &camcc_drv_ahb_on);
	cbcr_disable(camcc_base, CAM8850_CAMCC_DRV_XO_CBCR, &camcc_drv_xo_on);
	cbcr_disable(camcc_base, CAM8850_CAMCC_SLEEP_CBCR, &camcc_sleep_clk_on);
	cbcr_disable(camcc_base, CAM8850_CAMCC_GDSC_CBCR, &camcc_gdsc_clk_on);
	cbcr_disable(camcc_base, CAM8850_CAMCC_CAMNOC_CRIT_CBCR, &camcc_crit_on);
	cbcr_disable(gcc_base, CAM8850_GCC_CAMERA_SF_AXI_CBCR, &gcc_sf_axi_on);
	cbcr_disable(gcc_base, CAM8850_GCC_CAMERA_HF_AXI_CBCR, &gcc_hf_axi_on);
	cbcr_disable(gcc_base, CAM8850_GCC_BIST_MCLK_AHB_CBCR, &gcc_bist_ahb_on);
	cbcr_disable(gcc_base, CAM8850_GCC_CAMERA_XO_CBCR, &gcc_xo_on);
	cbcr_disable(gcc_base, CAM8850_GCC_CAMERA_AHB_CBCR, &gcc_ahb_on);
	if (rpmh_xo_voted) {
		(void)rpmh_vote_arc("xo.lvl", 0u, false);
		rpmh_xo_voted = false;
	}
	if (rpmh_mmcx_voted) {
		(void)rpmh_vote_arc("mmcx.lvl", 0u, false);
		rpmh_mmcx_voted = false;
	}
}

static bool
mclk_xo_up(uint8_t idx, uint16_t gpio, uint32_t *saved_cfg, uint32_t *saved_io)
{
	uint32_t cmd_off = CAM8850_BIST_MCLK_CMD_RCGR(idx);
	uint32_t cfg_off = CAM8850_BIST_MCLK_CFG_RCGR(idx);
	uint32_t cbcr_off = CAM8850_BIST_MCLK_CBCR(idx);

	bist_mclk_root_forced = false;
	/* Live Xiaomi 17 Wave 6 proved cambistmclkcc MCLK2 requires titan_top_gdsc + CMD_ROOT_EN */
	if (!subsystem_prereq_up(false) || !bist_mclk_prereq_up()) {
		return false;
	}
	if (!cbcr_enable_opts(bist_base, CAM8850_BIST_SLEEP_CBCR, "cam_bist_mclk_sleep", &bist_sleep_on, true)) {
		return false;
	}
	if (!rcg_set_xo_opts(bist_base, cmd_off, "cam_bist_mclk", &saved_mclk_cfg_rcgr, true, true)) {
		return false;
	}
	bist_mclk_root_forced = true;
	if (!cbcr_enable(bist_base, cbcr_off, "cam_bist_mclk_cbcr", &bist_mclk_on)) {
		say("cam8850: MCLK%u debug: cmd=%#x cfg=%#x cbcr=%#x sleep=%#x\n", idx,
		    rd(bist_base + cmd_off), rd(bist_base + cfg_off), rd(bist_base + cbcr_off),
		    rd(bist_base + CAM8850_BIST_SLEEP_CBCR));
		return false;
	}
	active_mclk_idx = idx;
	*saved_cfg = rd(GPIO_CFG(gpio));
	*saved_io = rd(GPIO_IO(gpio));
	tlmm_func_safe(gpio, 1u, PULL_NONE, 4u);        /* func 1 = cam_asc_mclk2 / cam_mclk, 4 mA */
	say("cam8850: MCLK%u ON @ 19.2 MHz (XO) on GPIO %u (cmd=%#x cfg=%#x cbcr=%#x)\n", idx, gpio,
	    rd(bist_base + cmd_off), rd(bist_base + cfg_off), rd(bist_base + cbcr_off));
	return true;
}

static void
mclk_xo_down(uint8_t idx, uint16_t gpio, uint32_t saved_cfg, uint32_t saved_io)
{
	tlmm_restore_pin(gpio, saved_cfg, saved_io);
	cbcr_disable(bist_base, CAM8850_BIST_MCLK_CBCR(idx), &bist_mclk_on);
	wr(bist_base + CAM8850_BIST_MCLK_CMD_RCGR(idx),
	    rd(bist_base + CAM8850_BIST_MCLK_CMD_RCGR(idx)) | CAM8850_RCG_CMD_ROOT_EN);
	wr(bist_base + CAM8850_BIST_MCLK_CFG_RCGR(idx), saved_mclk_cfg_rcgr);
	wr(bist_base + CAM8850_BIST_MCLK_CMD_RCGR(idx),
	    rd(bist_base + CAM8850_BIST_MCLK_CMD_RCGR(idx)) | CAM8850_RCG_CMD_UPDATE);
	(void)wait_mmio_bits(bist_base, CAM8850_BIST_MCLK_CMD_RCGR(idx), CAM8850_RCG_CMD_UPDATE, 0u, 500u);
	wr(bist_base + CAM8850_BIST_MCLK_CMD_RCGR(idx),
	    rd(bist_base + CAM8850_BIST_MCLK_CMD_RCGR(idx)) & ~CAM8850_RCG_CMD_ROOT_EN);
	bist_mclk_root_forced = false;
	cbcr_disable(bist_base, CAM8850_BIST_SLEEP_CBCR, &bist_sleep_on);
	say("cam8850: MCLK%u OFF\n", idx);
}

/* ---- Sensor Power-Up / Reverse Power-Down & Rollback ----------------------------------------------- */

static void
sensor_power_down_rollback(void)
{
	const struct cam8850_sensor_desc *s = active_sensor;
	uint8_t count = 0;

	if (s == NULL || active_steps_reached == 0u) {
		return;
	}
	(void)cam8850_teardown_step_index(s, active_steps_reached, 0u, &count);
	for (uint8_t k = 0; k < count; k++) {
		uint8_t idx = cam8850_teardown_step_index(s, active_steps_reached, k, NULL);
		const struct cam8850_pwr_step *st;

		if (idx >= s->pwr_count || !step_active[idx]) {
			continue;
		}
		st = &s->pwr[idx];
		switch (st->kind) {
		case CAM8850_PWR_MCLK:
			mclk_xo_down(s->mclk_idx, st->gpio, saved_gpio_cfg[idx], saved_gpio_io[idx]);
			break;
		case CAM8850_PWR_RESET:
			tlmm_output_safe(st->gpio, false, PULL_NONE, 2u);
			tlmm_restore_pin(st->gpio, saved_gpio_cfg[idx], saved_gpio_io[idx]);
			say("cam8850: %s (GPIO %u) LOW & restored\n", st->label, st->gpio);
			break;
		case CAM8850_PWR_GPIO_REG:
			tlmm_output_safe(st->gpio, false, PULL_NONE, 2u);
			tlmm_restore_pin(st->gpio, saved_gpio_cfg[idx], saved_gpio_io[idx]);
			say("cam8850: %s (GPIO %u) OFF\n", st->label, st->gpio);
			break;
		case CAM8850_PWR_PM8010_LDO:
			if (step_used_spmi[idx]) {
				pm8010_ldo_disable_spmi(st);
			} else if (st->rpmh_name != NULL) {
				(void)rpmh_vrm_rail(st->rpmh_name, 0u, false);
				say("cam8850: %s (%s) OFF (RPMh VRM)\n", st->label, st->rpmh_name);
			}
			break;
		case CAM8850_PWR_RPMH_VRM:
			if (st->rpmh_name != NULL) {
				(void)rpmh_vrm_rail(st->rpmh_name, 0u, false);
				say("cam8850: %s (%s) OFF (RPMh VRM)\n", st->label, st->rpmh_name);
			}
			break;
		default:
			break;
		}
		step_active[idx] = false;
		step_used_spmi[idx] = false;
		if (st->dn_delay_ms != 0u) {
			cam8850_wait_ms(st->dn_delay_ms);
		}
	}
	active_steps_reached = 0u;
	active_sensor = NULL;
	subsystem_prereq_down();
}

static bool
sensor_power_up(const struct cam8850_sensor_desc *s)
{
	active_sensor = s;
	active_steps_reached = 0u;
	for (unsigned i = 0; i < CAM8850_MAX_PWR_STEPS; i++) {
		step_active[i] = false;
		step_used_spmi[i] = false;
	}
	/* Hold RESET low cleanly before raising any power rail */
	uint32_t reset_saved_cfg = rd(GPIO_CFG(s->reset_gpio));
	uint32_t reset_saved_io = rd(GPIO_IO(s->reset_gpio));
	tlmm_output_safe(s->reset_gpio, false, PULL_NONE, 2u);

	for (uint8_t i = 0; i < s->pwr_count; i++) {
		const struct cam8850_pwr_step *st = &s->pwr[i];
		bool ok = false;

		if (cam8850_broken) {
			break;
		}
		switch (st->kind) {
		case CAM8850_PWR_RPMH_VRM:
			if (st->target_mv < st->min_mv || st->target_mv > st->max_mv) {
				give_up("RPMh VRM voltage outside Android bounds");
				break;
			}
			ok = rpmh_vrm_rail(st->rpmh_name, st->target_mv, true);
			if (ok) {
				say("cam8850: %s (%s) ON @ %u mV (RPMh VRM)\n", st->label, st->rpmh_name, st->target_mv);
			}
			break;
		case CAM8850_PWR_PM8010_LDO: {
			struct pm8010_chan *c = pm8010_ldo_chan(st->pm8010_sid, st->pm8010_ldo);
			uint16_t sel = 0, actual_mv = 0;
			bool has_vrm = (st->rpmh_name != NULL && rpmh_lookup_addr(st->rpmh_name, NULL, 0, NULL) != 0u);

			if (!pm8010_ldo_mv_to_selector(st->pm8010_ldo, st->target_mv, st->min_mv, st->max_mv, &sel, &actual_mv)) {
				give_up("PM8010 LDO voltage outside hardware/Android bounds");
				break;
			}
			/*
			 * On SM8850 (pudding), all pm8010@c LDOs (L1M_E1..L7M_E1) are managed by RPMh VRM.
			 * Prefer RPMh VRM whenever present in cmd_db (writing SPMI-1 chnls directly for VRM
			 * rails triggers XPU SError on live silicon), and use SPMI-1 observer only for RO verify.
			 */
			if (has_vrm) {
				ok = rpmh_vrm_rail(st->rpmh_name, actual_mv, true);
				if (ok) {
					uint8_t vset[2] = { 0, 0 }, en = 0, sts = 0;
					if (c != NULL && c->found &&
					    pm8010_spmi_read(c, PM8010_REG_VSET_LB, vset, 2u) == NULL &&
					    pm8010_spmi_read(c, PM8010_REG_EN_CTL, &en, 1u) == NULL &&
					    pm8010_spmi_read(c, PM8010_REG_STATUS1, &sts, 1u) == NULL) {
						uint16_t rb_mv = (uint16_t)((uint16_t)vset[1] << 8 | vset[0]);
						say("cam8850: %s (%s) ON @ %u mV (RPMh VRM; spmi1 vset=%u mV en=%#x sts=%#x)\n",
						    st->label, st->rpmh_name, actual_mv, rb_mv, en, sts);
					} else {
						say("cam8850: %s (%s) ON @ %u mV (RPMh VRM)\n",
						    st->label, st->rpmh_name, actual_mv);
					}
				}
			} else if (c != NULL && c->found && c->writable) {
				ok = pm8010_ldo_enable_spmi(st);
				step_used_spmi[i] = ok;
			} else {
				give_up("PM8010 LDO has neither RPMh VRM nor SPMI-1 write ownership");
			}
			break;
		}
		case CAM8850_PWR_GPIO_REG:
			saved_gpio_cfg[i] = rd(GPIO_CFG(st->gpio));
			saved_gpio_io[i] = rd(GPIO_IO(st->gpio));
			tlmm_output_safe(st->gpio, true, PULL_NONE, 2u);
			ok = true;
			say("cam8850: %s (GPIO %u) ON @ %u mV\n", st->label, st->gpio, st->target_mv);
			break;
		case CAM8850_PWR_MCLK:
			ok = mclk_xo_up(s->mclk_idx, st->gpio, &saved_gpio_cfg[i], &saved_gpio_io[i]);
			break;
		case CAM8850_PWR_RESET:
			saved_gpio_cfg[i] = reset_saved_cfg;
			saved_gpio_io[i] = reset_saved_io;
			tlmm_output_safe(st->gpio, true, PULL_NONE, 2u);
			ok = true;
			say("cam8850: %s (GPIO %u) HIGH\n", st->label, st->gpio);
			break;
		default:
			break;
		}
		if (!ok) {
			/* Restore reset pin if we failed before the RESET step */
			if (active_steps_reached == 0u) {
				tlmm_restore_pin(s->reset_gpio, reset_saved_cfg, reset_saved_io);
			} else {
				bool had_reset = false;
				for (uint8_t r = 0; r < active_steps_reached; r++) {
					if (s->pwr[r].kind == CAM8850_PWR_RESET) {
						had_reset = true;
					}
				}
				if (!had_reset) {
					tlmm_restore_pin(s->reset_gpio, reset_saved_cfg, reset_saved_io);
				}
			}
			sensor_power_down_rollback();
			return false;
		}
		step_active[i] = true;
		active_steps_reached = (uint8_t)(i + 1u);
		if (st->up_delay_ms != 0u) {
			cam8850_wait_ms(st->up_delay_ms);
		}
	}
	return true;
}

/* ---- SM8850 EGPIO-Aware Bit-Banged I2C/CCI 16-bit Register Read ------------------------------------ */

/*
 * Standard i2c_gpio.h writes bare CFG_PULL_UP | CFG_OUTPUT, which clears BIT(12) (EGPIO_ENABLE) on
 * SM8850 EGPIO-capable pins (GPIO 0/1/4/5) and hands them to the remote/AON subsystem (pinctrl-msm.c).
 * Preserve BIT(11) and assert BIT(12)=1 (APPS ownership) on every open-drain transition, then restore
 * the exact original GPIO_CFG/GPIO_IO after each transaction.
 */
struct cam_i2c_bus {
	unsigned sda, scl;
	uint32_t sda_egpio, scl_egpio;
	uint32_t found_cfg[2], found_io[2];
};

static inline void
cam_i2c_half_bit(void)
{
	spin_us(5);                             /* <= 100 kHz */
}

static inline void
cam_i2c_line(unsigned pin, uint32_t egpio, bool high)
{
	wr(GPIO_IO(pin), 0u);
	wr(GPIO_CFG(pin), egpio | CFG_PULL_UP | (high ? 0u : CFG_OUTPUT));
}

static inline bool
cam_i2c_level(unsigned pin)
{
	return (rd(GPIO_IO(pin)) & 1u) != 0u;
}

static void
cam_i2c_give_back(const struct cam_i2c_bus *b)
{
	wr(GPIO_IO(b->sda), b->found_io[0] & 2u);
	wr(GPIO_IO(b->scl), b->found_io[1] & 2u);
	wr(GPIO_CFG(b->sda), b->found_cfg[0]);
	wr(GPIO_CFG(b->scl), b->found_cfg[1]);
}

static void
cam_i2c_start(const struct cam_i2c_bus *b)
{
	cam_i2c_line(b->sda, b->sda_egpio, true);
	cam_i2c_line(b->scl, b->scl_egpio, true);
	cam_i2c_half_bit();
	cam_i2c_line(b->sda, b->sda_egpio, false);
	cam_i2c_half_bit();
	cam_i2c_line(b->scl, b->scl_egpio, false);
	cam_i2c_half_bit();
}

static void
cam_i2c_stop(const struct cam_i2c_bus *b)
{
	cam_i2c_line(b->sda, b->sda_egpio, false);
	cam_i2c_half_bit();
	cam_i2c_line(b->scl, b->scl_egpio, true);
	cam_i2c_half_bit();
	cam_i2c_line(b->sda, b->sda_egpio, true);
	cam_i2c_half_bit();
}

static bool
cam_i2c_bit(const struct cam_i2c_bus *b, bool out)
{
	bool in;

	cam_i2c_line(b->sda, b->sda_egpio, out);
	cam_i2c_half_bit();
	cam_i2c_line(b->scl, b->scl_egpio, true);
	for (unsigned stretched = 0; !cam_i2c_level(b->scl) && stretched < 100u; stretched++) {
		cam_i2c_half_bit();
	}
	cam_i2c_half_bit();
	in = cam_i2c_level(b->sda);
	cam_i2c_line(b->scl, b->scl_egpio, false);
	return in;
}

static bool
cam_i2c_write(const struct cam_i2c_bus *b, uint8_t byte)
{
	for (int bit = 7; bit >= 0; bit--) {
		(void)cam_i2c_bit(b, ((byte >> bit) & 1u) != 0u);
	}
	return !cam_i2c_bit(b, true);
}

static uint8_t
cam_i2c_read(const struct cam_i2c_bus *b, bool more)
{
	uint8_t byte = 0;

	for (int bit = 7; bit >= 0; bit--) {
		byte = (uint8_t)((byte << 1) | (cam_i2c_bit(b, true) ? 1u : 0u));
	}
	(void)cam_i2c_bit(b, !more);
	return byte;
}

static bool
cam_i2c_take(struct cam_i2c_bus *b)
{
	b->found_cfg[0] = rd(GPIO_CFG(b->sda));
	b->found_cfg[1] = rd(GPIO_CFG(b->scl));
	b->found_io[0] = rd(GPIO_IO(b->sda));
	b->found_io[1] = rd(GPIO_IO(b->scl));
	b->sda_egpio = (b->found_cfg[0] & CAM8850_TLMM_EGPIO_PRESENT) ? CAM8850_TLMM_EGPIO_MASK : 0u;
	b->scl_egpio = (b->found_cfg[1] & CAM8850_TLMM_EGPIO_PRESENT) ? CAM8850_TLMM_EGPIO_MASK : 0u;
	cam_i2c_line(b->sda, b->sda_egpio, true);
	cam_i2c_line(b->scl, b->scl_egpio, true);
	cam_i2c_half_bit();
	if (cam_i2c_level(b->sda) && cam_i2c_level(b->scl)) {
		return true;
	}
	/* Attempt 9-clock SDA unwedge */
	for (unsigned clk = 1u; cam_i2c_level(b->scl) && !cam_i2c_level(b->sda) && clk <= 9u; clk++) {
		cam_i2c_line(b->scl, b->scl_egpio, false);
		cam_i2c_half_bit();
		cam_i2c_line(b->scl, b->scl_egpio, true);
		cam_i2c_half_bit();
		if (cam_i2c_level(b->sda)) {
			cam_i2c_stop(b);
			if (cam_i2c_level(b->scl) && cam_i2c_level(b->sda)) {
				say("cam8850: I2C bus (GPIO %u/%u) unwedged after %u clocks\n", b->sda, b->scl, clk);
				return true;
			}
		}
	}
	cam_i2c_give_back(b);
	say("cam8850: I2C bus (GPIO %u/%u) stuck low (cfg=%#x/%#x io=%#x/%#x)\n",
	    b->sda, b->scl, rd(GPIO_CFG(b->sda)), rd(GPIO_CFG(b->scl)),
	    rd(GPIO_IO(b->sda)), rd(GPIO_IO(b->scl)));
	return false;
}

static bool
sensor_i2c_read16(const struct cam8850_sensor_desc *s, uint16_t reg, uint16_t *out)
{
	struct cam_i2c_bus bus = { .sda = s->sda_gpio, .scl = s->scl_gpio };
	uint8_t hi = 0, lo = 0;
	bool ok = false;

	if (!cam_i2c_take(&bus)) {
		return false;
	}
	cam_i2c_start(&bus);
	if (cam_i2c_write(&bus, (uint8_t)(s->i2c_addr_7b << 1)) &&
	    cam_i2c_write(&bus, (uint8_t)(reg >> 8)) &&
	    cam_i2c_write(&bus, (uint8_t)(reg & 0xffu))) {
		cam_i2c_start(&bus);
		if (cam_i2c_write(&bus, (uint8_t)((s->i2c_addr_7b << 1) | 1u))) {
			hi = cam_i2c_read(&bus, true);
			lo = cam_i2c_read(&bus, false);
			ok = true;
		}
	}
	cam_i2c_stop(&bus);
	cam_i2c_give_back(&bus);
	if (ok) {
		*out = (uint16_t)(((uint16_t)hi << 8) | lo);
	}
	return ok;
}

static void
sensor_i2c_scan_diag(const struct cam8850_sensor_desc *s)
{
	struct cam_i2c_bus bus = { .sda = s->sda_gpio, .scl = s->scl_gpio };
	unsigned found = 0;

	if (!cam_i2c_take(&bus)) {
		return;
	}
	say("cam8850: I2C active cfg: SDA(%u)=%#x/%#x SCL(%u)=%#x/%#x — scanning 0x08..0x77:\n",
	    s->sda_gpio, rd(GPIO_CFG(s->sda_gpio)), rd(GPIO_IO(s->sda_gpio)),
	    s->scl_gpio, rd(GPIO_CFG(s->scl_gpio)), rd(GPIO_IO(s->scl_gpio)));
	for (uint8_t addr = 0x08u; addr <= 0x77u; addr++) {
		cam_i2c_start(&bus);
		if (cam_i2c_write(&bus, (uint8_t)(addr << 1))) {
			say("cam8850:   I2C ACK at 7b %#04x (8b %#04x)\n", addr, (unsigned)(addr << 1));
			found++;
		}
		cam_i2c_stop(&bus);
	}
	cam_i2c_give_back(&bus);
	if (found == 0u) {
		say("cam8850:   I2C scan found 0 responding addresses\n");
	}
}

/* ---- Mode 1: Pure Read-Only Survey (zero writes) --------------------------------------------------- */

static void
survey_pm8010(const char *tag, struct pm8010_chan *ecid, struct pm8010_chan *ldos)
{
	if (ecid->found) {
		uint8_t rev[4] = { 0 };
		const char *err = pm8010_spmi_read(ecid, PM8010_REG_REV1, rev, 4u);
		say("cam8850: %s ECID ppid=%#x ch=%u owner=%u rev=%02x.%02x err=%s\n",
		    tag, ecid->ppid, ecid->channel, ecid->owner, rev[0], rev[1], err ? err : "ok");
	}
	for (uint32_t i = 1; i <= CAM8850_PM8010_LDO_COUNT; i++) {
		struct pm8010_chan *c = &ldos[i];
		uint8_t sts = 0, vset[2] = { 0, 0 }, mode = 0, en = 0;

		if (!c->found) {
			continue;
		}
		if (pm8010_spmi_read(c, PM8010_REG_STATUS1, &sts, 1u) == NULL &&
		    pm8010_spmi_read(c, PM8010_REG_VSET_LB, vset, 2u) == NULL &&
		    pm8010_spmi_read(c, PM8010_REG_MODE_CTL, &mode, 1u) == NULL &&
		    pm8010_spmi_read(c, PM8010_REG_EN_CTL, &en, 1u) == NULL) {
			uint16_t mv = (uint16_t)((uint16_t)vset[1] << 8 | vset[0]);
			say("cam8850: %s LDO%u ppid=%#x ch=%u owner=%u%s: vset=%u mV en=%#x mode=%#x sts=%#x\n",
			    tag, i, c->ppid, c->channel, c->owner, c->writable ? "(HLOS)" : "(AOP)",
			    mv, en, mode, sts);
		}
	}
}

static void
run_survey(const struct cam8850_sensor_desc *s)
{
	uint32_t gcc_ahb = rd(gcc_base + CAM8850_GCC_CAMERA_AHB_CBCR);
	uint32_t gcc_hf = rd(gcc_base + CAM8850_GCC_CAMERA_HF_AXI_CBCR);
	uint32_t gcc_sf = rd(gcc_base + CAM8850_GCC_CAMERA_SF_AXI_CBCR);
	uint32_t gcc_xo = rd(gcc_base + CAM8850_GCC_CAMERA_XO_CBCR);
	uint32_t gcc_bist = rd(gcc_base + CAM8850_GCC_BIST_MCLK_AHB_CBCR);

	say("cam8850: [cam8850=1] READ-ONLY survey (target slot %u: %s %s @ 7b %#x)\n",
	    s->slot, s->name, s->chip, s->i2c_addr_7b);
	say("cam8850: GCC: ahb=%#x hf_axi=%#x sf_axi=%#x xo=%#x bist_mclk_ahb=%#x\n",
	    gcc_ahb, gcc_hf, gcc_sf, gcc_xo, gcc_bist);

	if (!(gcc_bist & CAM8850_CBCR_CLK_OFF)) {
		say("cam8850: cambistmclkcc: sleep=%#x mclk%u cmd=%#x cfg=%#x cbcr=%#x gate_probe=%#x/%#x\n",
		    rd(bist_base + CAM8850_BIST_SLEEP_CBCR), s->mclk_idx,
		    rd(bist_base + CAM8850_BIST_MCLK_CMD_RCGR(s->mclk_idx)),
		    rd(bist_base + CAM8850_BIST_MCLK_CFG_RCGR(s->mclk_idx)),
		    rd(bist_base + CAM8850_BIST_MCLK_CBCR(s->mclk_idx)),
		    rd(bist_base + 0x4100u), rd(bist_base + 0x410cu));
	} else {
		say("cam8850: cambistmclkcc: AHB clock off (skipped MMIO read to avoid bus stall)\n");
	}

	if (!(gcc_ahb & CAM8850_CBCR_CLK_OFF)) {
		say("cam8850: camcc: titan_top gdscr=%#x cfg=%#x top_ahb=%#x ife_lite=%#x csid=%#x\n",
		    rd(camcc_base + CAM8850_CAMCC_TITAN_TOP_GDSCR),
		    rd(camcc_base + CAM8850_CAMCC_TITAN_TOP_CFG_GDSCR),
		    rd(camcc_base + CAM8850_CAMCC_CAM_TOP_AHB_CBCR),
		    rd(camcc_base + CAM8850_CAMCC_IFE_LITE_CBCR),
		    rd(camcc_base + CAM8850_CAMCC_IFE_LITE_CSID_CBCR));
	} else {
		say("cam8850: camcc: GCC camera AHB off (skipped MMIO read to avoid bus stall)\n");
	}

	spmi1_scan_pm8010();
	if (spmi1_mapped) {
		say("cam8850: SPMI-1 arbiter v%#x first=%u channels=%u ee=%u\n",
		    spmi1.version, spmi1.first, spmi1.channels, spmi1.system);
		survey_pm8010("pm8010@c", &pm8010_m_ecid, pm8010_m_ldo);
		survey_pm8010("pm8010@d", &pm8010_n_ecid, pm8010_n_ldo);
	}

	say("cam8850: GPIOs: SDA(gpio%u)=%#x/%#x SCL(gpio%u)=%#x/%#x RST(gpio%u)=%#x/%#x MCLK(gpio%u)=%#x\n",
	    s->sda_gpio, rd(GPIO_CFG(s->sda_gpio)), rd(GPIO_IO(s->sda_gpio)),
	    s->scl_gpio, rd(GPIO_CFG(s->scl_gpio)), rd(GPIO_IO(s->scl_gpio)),
	    s->reset_gpio, rd(GPIO_CFG(s->reset_gpio)), rd(GPIO_IO(s->reset_gpio)),
	    s->mclk_gpio, rd(GPIO_CFG(s->mclk_gpio)));
}

/* ---- Mode 2: M6.1 Sensor Power-Up + 19.2 MHz MCLK + I2C Chip ID + Reverse Power-Down --------------- */

static bool
run_sensor_id_probe(const struct cam8850_sensor_desc *s)
{
	uint16_t chip_id = 0;
	bool matched = false;

	say("cam8850: [cam8850=2] probing slot %u (%s %s @ 7b %#x, expect %#04x @ %#04x)\n",
	    s->slot, s->name, s->chip, s->i2c_addr_7b, s->id_expected, s->id_reg);
	spmi1_scan_pm8010();
	if (!sensor_power_up(s)) {
		say("cam8850: power-up failed for slot %u (%s)\n", s->slot, s->name);
		return false;
	}
	say("cam8850: pre-I2C GPIOs: SDA(%u)=%#x/%#x SCL(%u)=%#x/%#x RST(%u)=%#x/%#x MCLK(%u)=%#x\n",
	    s->sda_gpio, rd(GPIO_CFG(s->sda_gpio)), rd(GPIO_IO(s->sda_gpio)),
	    s->scl_gpio, rd(GPIO_CFG(s->scl_gpio)), rd(GPIO_IO(s->scl_gpio)),
	    s->reset_gpio, rd(GPIO_CFG(s->reset_gpio)), rd(GPIO_IO(s->reset_gpio)),
	    s->mclk_gpio, rd(GPIO_CFG(s->mclk_gpio)));
	if (sensor_i2c_read16(s, s->id_reg, &chip_id)) {
		matched = ((chip_id & s->id_mask) == s->id_expected);
		say("cam8850: slot %u (%s %s) @ %#x reg %#04x -> chip_id=%#04x (expected %#04x: %s)\n",
		    s->slot, s->name, s->chip, s->i2c_addr_7b, s->id_reg, chip_id, s->id_expected,
		    matched ? "MATCH" : "MISMATCH");
	} else {
		say("cam8850: slot %u (%s %s) @ %#x I2C read NACK\n", s->slot, s->name, s->chip, s->i2c_addr_7b);
		sensor_i2c_scan_diag(s);
	}
	sensor_power_down_rollback();
	return matched;
}

/* ---- Mode 3: M6.2a CSIPHY TPG -> CSID-lite0 -> VFE-lite0 -> DDR (SMMU 0x1c00) ---------------------- */

static bool
smmu_ife_up(uint64_t bytes)
{
	const struct hakios_board *b = hakios_board();
	uint16_t sid = (b != NULL && b->smmu.camera_stream[0] != 0) ? b->smmu.camera_stream[0] : CAM8850_SMMU_IFE_SID;
	uint16_t mask = (b != NULL && b->smmu.camera_stream[0] != 0) ? b->smmu.camera_stream[1] : CAM8850_SMMU_IFE_MASK;
	uint32_t idr0, idr1, pages_sz, num_pages;
	bool used[256] = { false };
	uint64_t *root, *l2, ttbr0;
	uint32_t thirds = (uint32_t)((bytes + 0x1fffffULL) >> 21);
	uint32_t npages = (uint32_t)(bytes >> 12);

	if (smmu_base == 0 || b == NULL || b->smmu.apps == 0) {
		give_up("apps SMMU not configured");
		return false;
	}
	lck_mtx_lock(&hakios_smmu_lock);
	idr0 = rd(smmu_base + SMMU_IDR0);
	idr1 = rd(smmu_base + SMMU_IDR1);
	pages_sz = (idr1 >> 31) ? 0x10000u : 0x1000u;
	num_pages = 2u << ((idr1 >> 28) & 7u);

	smmu_match = ~0u;
	for (uint32_t n = 0; n < (idr0 & 0xffu) && SMMU_SMR(n) < 0xc00u; n++) {
		uint32_t smr = rd(smmu_base + SMMU_SMR(n));
		uint32_t s2cr = rd(smmu_base + SMMU_S2CR(n));

		if (smr >> 31) {
			used[s2cr & 0xffu] = true;
			if ((((smr & 0x7fffu) ^ sid) & ~(((smr >> 16) & 0x7fffu) | mask)) == 0u) {
				lck_mtx_unlock(&hakios_smmu_lock);
				give_up("SMMU stream 0x1c00 already claimed");
				return false;
			}
		} else if (smmu_match == ~0u) {
			smmu_match = n;
			smmu_old_smr = smr;
			smmu_old_s2cr = s2cr;
		}
	}
	for (smmu_ctx_n = 0; smmu_ctx_n < (idr1 & 0xffu) && used[smmu_ctx_n]; smmu_ctx_n++) {
	}
	if (smmu_match == ~0u || smmu_ctx_n >= (idr1 & 0xffu)) {
		lck_mtx_unlock(&hakios_smmu_lock);
		give_up("no free SMMU SMR/context");
		return false;
	}
	smmu_second = ml_io_map(b->smmu.apps + pages_sz, 0x1000UL);
	smmu_context = ml_io_map(b->smmu.apps + (uint64_t)(num_pages + smmu_ctx_n) * pages_sz, 0x1000UL);
	if (smmu_second == 0 || smmu_context == 0 || (rd(smmu_context + SMMU_CB_SCTLR) & 1u)) {
		lck_mtx_unlock(&hakios_smmu_lock);
		give_up("SMMU context busy or unmappable");
		return false;
	}
	if (kmem_alloc(kernel_map, &smmu_pt_buf, (2u + thirds) * 4096u,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		lck_mtx_unlock(&hakios_smmu_lock);
		give_up("no memory for SMMU page tables");
		return false;
	}
	root = (uint64_t *)smmu_pt_buf;
	l2 = (uint64_t *)(smmu_pt_buf + 4096u);
	root[(CAM8850_IOVA_BASE >> 30) & 0x1ffu] = kvtophys((vm_offset_t)l2) | 3ULL;
	for (uint32_t t = 0; t < thirds; t++) {
		uint64_t *l3 = (uint64_t *)(smmu_pt_buf + (2u + t) * 4096u);
		l2[((CAM8850_IOVA_BASE >> 21) & 0x1ffu) + t] = kvtophys((vm_offset_t)l3) | 3ULL;
		for (uint32_t p = 0; p < 512u && t * 512u + p < npages; p++) {
			l3[p] = kvtophys(frame_buf + 4096ULL * (t * 512u + p)) | CAM8850_SMMU_PTE;
		}
	}
	hakios_cache_flush(smmu_pt_buf, smmu_pt_buf + (2u + thirds) * 4096u);
	ttbr0 = kvtophys(smmu_pt_buf) | ((uint64_t)smmu_ctx_n << 48);

	wr(smmu_context + SMMU_CB_SCTLR, 0u);
	wr(smmu_second + SMMU_CBA2R(smmu_ctx_n), SMMU_CBA2R_64_BIT);
	wr(smmu_second + SMMU_CBAR(smmu_ctx_n), SMMU_CBAR_STAGE_1);
	wr(smmu_context + SMMU_CB_TCR2, SMMU_TCR2);
	wr(smmu_context + SMMU_CB_TCR, SMMU_TCR_39_BITS);
	wr(smmu_context + SMMU_CB_TTBR0, (uint32_t)ttbr0);
	wr(smmu_context + SMMU_CB_TTBR0 + 4u, (uint32_t)(ttbr0 >> 32));
	wr(smmu_context + SMMU_CB_TTBR1, 0u);
	wr(smmu_context + SMMU_CB_TTBR1 + 4u, 0u);
	wr(smmu_context + SMMU_CB_MAIR0, SMMU_MAIR0);
	wr(smmu_context + SMMU_CB_MAIR1, 0u);
	wr(smmu_context + SMMU_CB_FSR, SMMU_FSR_ALL);
	wr(smmu_context + SMMU_CB_TLBIASID, smmu_ctx_n);
	wr(smmu_context + SMMU_CB_TLBSYNC, 1u);
	if (!wait_mmio_bits(smmu_context, SMMU_CB_TLBSTATUS, 1u, 0u, 10000u)) {
		lck_mtx_unlock(&hakios_smmu_lock);
		give_up("SMMU TLB sync timeout");
		return false;
	}
	wr(smmu_context + SMMU_CB_SCTLR, CAM8850_SMMU_SCTLR_ON);
	smmu_active = true;
	smmu_match_taken = true;
	wr(smmu_base + SMMU_S2CR(smmu_match), smmu_ctx_n);
	wr(smmu_base + SMMU_SMR(smmu_match), (1u << 31) | ((uint32_t)mask << 16) | sid);
	lck_mtx_unlock(&hakios_smmu_lock);
	say("cam8850: SMMU SID %#x/%#x -> ctx %u (SMR %u, IOVA %#llx, %llu KB)\n",
	    sid, mask, smmu_ctx_n, smmu_match, CAM8850_IOVA_BASE, bytes >> 10);
	return true;
}

static void
smmu_ife_down(void)
{
	if (!smmu_active && !smmu_match_taken) {
		return;
	}
	if (smmu_active) {
		uint32_t fsr = rd(smmu_context + SMMU_CB_FSR);
		uint32_t gfsr = rd(smmu_base + SMMU_SGFSR);
		if ((fsr & SMMU_FSR_ALL) != 0u || gfsr != 0u) {
			say("cam8850: SMMU FAULT ctx=%u fsr=%#x gfsr=%#x\n", smmu_ctx_n, fsr, gfsr);
		}
	}
	if (!__atomic_load_n(&cam8850_leaving, __ATOMIC_RELAXED)) {
		lck_mtx_lock(&hakios_smmu_lock);
	}
	if (smmu_match_taken) {
		wr(smmu_base + SMMU_SMR(smmu_match), smmu_old_smr);
		wr(smmu_base + SMMU_S2CR(smmu_match), smmu_old_s2cr);
	}
	if (smmu_active) {
		wr(smmu_context + SMMU_CB_SCTLR, 0u);
		wr(smmu_context + SMMU_CB_TLBIASID, smmu_ctx_n);
		wr(smmu_context + SMMU_CB_TLBSYNC, 1u);
	}
	if (!__atomic_load_n(&cam8850_leaving, __ATOMIC_RELAXED)) {
		lck_mtx_unlock(&hakios_smmu_lock);
	}
	smmu_active = false;
	smmu_match_taken = false;
	smmu_match = ~0u;
}

/* camcc-canoe.ko: ALL 7 TPG RCGs have hw_clk_ctrl=1, flags=0x2 (CFG_HW_CLK_CTRL_MASK BIT(20)) */
static const struct { uint32_t off; const char *name; bool hw_clk_ctrl; } camcc_tpg_rcgs[] = {
	{ CAM8850_CAMCC_XO_CMD_RCGR,            "cam_cc_xo_src",            true },
	{ CAM8850_CAMCC_SLOW_AHB_CMD_RCGR,      "cam_cc_slow_ahb_src",      true },
	{ CAM8850_CAMCC_FAST_AHB_CMD_RCGR,      "cam_cc_fast_ahb_src",      true },
	{ CAM8850_CAMCC_CAMNOC_RT_AXI_CMD_RCGR, "cam_cc_camnoc_rt_axi_src", true },
	{ CAM8850_CAMCC_CPHY_RX_CMD_RCGR,       "cam_cc_cphy_rx_src",       true },
	{ CAM8850_CAMCC_IFE_LITE_CSID_CMD_RCGR, "cam_cc_ife_lite_csid_src", true },
	{ CAM8850_CAMCC_IFE_LITE_CMD_RCGR,      "cam_cc_ife_lite_src",      true },
};

static const struct { uint32_t off; const char *name; bool skip_halt; } camcc_tpg_cbcrs[] = {
	{ CAM8850_CAMCC_CORE_AHB_CBCR,          "cam_cc_core_ahb",          true },  /* BRANCH_HALT_DELAY */
	{ CAM8850_CAMCC_CAM_TOP_AHB_CBCR,       "cam_cc_cam_top_ahb",       false },
	{ CAM8850_CAMCC_CAM_TOP_FAST_AHB_CBCR,  "cam_cc_cam_top_fast_ahb",  false },
	{ CAM8850_CAMCC_CAMNOC_XO_CBCR,         "cam_cc_camnoc_xo",         false },
	{ CAM8850_CAMCC_CAMNOC_RT_AXI_CBCR,     "cam_cc_camnoc_rt_axi",     false },
	{ CAM8850_CAMCC_CSID_CSIPHY_RX_CBCR,    "cam_cc_csid_csiphy_rx",    false },
	{ CAM8850_CAMCC_IFE_LITE_AHB_CBCR,      "cam_cc_ife_lite_ahb",      false },
	{ CAM8850_CAMCC_IFE_LITE_CSID_CBCR,     "cam_cc_ife_lite_csid",     false },
	{ CAM8850_CAMCC_IFE_LITE_CPHY_RX_CBCR,  "cam_cc_ife_lite_cphy_rx",  false },
	{ CAM8850_CAMCC_IFE_LITE_CBCR,          "cam_cc_ife_lite",          false },
	{ CAM8850_CAMCC_CAMNOC_RT_IFE_LITE_CBCR,"cam_cc_camnoc_rt_ife_lite",false },
};

static bool camcc_tpg_cbcr_set[sizeof(camcc_tpg_cbcrs) / sizeof(camcc_tpg_cbcrs[0])];

static bool
camcc_tpg_clocks_up(void)
{
	for (unsigned i = 0; i < sizeof(camcc_tpg_rcgs) / sizeof(camcc_tpg_rcgs[0]); i++) {
		if (!rcg_set_xo(camcc_base, camcc_tpg_rcgs[i].off, camcc_tpg_rcgs[i].name, NULL,
		    camcc_tpg_rcgs[i].hw_clk_ctrl)) {
			return false;
		}
	}
	for (unsigned i = 0; i < sizeof(camcc_tpg_cbcrs) / sizeof(camcc_tpg_cbcrs[0]); i++) {
		camcc_tpg_cbcr_set[i] = false;
		if (!cbcr_enable_opts(camcc_base, camcc_tpg_cbcrs[i].off, camcc_tpg_cbcrs[i].name,
		    &camcc_tpg_cbcr_set[i], camcc_tpg_cbcrs[i].skip_halt)) {
			return false;
		}
		if (camcc_tpg_cbcrs[i].off == CAM8850_CAMCC_CORE_AHB_CBCR) {
			camcc_core_ahb_on = camcc_tpg_cbcr_set[i];
			spin_us(200);           /* BRANCH_HALT_DELAY */
		}
	}
	camcc_clocks_on = true;
	say("cam8850: camcc TPG clocks ON (top_ahb=%#x rt_axi=%#x ife_lite=%#x csid=%#x)\n",
	    rd(camcc_base + CAM8850_CAMCC_CAM_TOP_AHB_CBCR),
	    rd(camcc_base + CAM8850_CAMCC_CAMNOC_RT_AXI_CBCR),
	    rd(camcc_base + CAM8850_CAMCC_IFE_LITE_CBCR),
	    rd(camcc_base + CAM8850_CAMCC_IFE_LITE_CSID_CBCR));
	return true;
}

static void
camcc_tpg_clocks_down(void)
{
	if (camcc_base == 0) {
		return;
	}
	for (int i = (int)(sizeof(camcc_tpg_cbcrs) / sizeof(camcc_tpg_cbcrs[0])) - 1; i >= 0; i--) {
		cbcr_disable(camcc_base, camcc_tpg_cbcrs[i].off, &camcc_tpg_cbcr_set[i]);
	}
	camcc_core_ahb_on = false;
	camcc_clocks_on = false;
}

static bool
blk_write_checked(vm_offset_t base, uint32_t off, uint32_t val, const char *blk, bool check)
{
	wr(base + off, val);
	hakios_barrier();
	if (check && rd(base + off) != val) {
		say("cam8850: %s %#x <- %#x readback %#x\n", blk, off, val, rd(base + off));
		give_up("camera block register readback mismatch");
		return false;
	}
	return true;
}

static void
tpg_pipeline_down(void)
{
	if (tpg_running && tpg_base != 0) {
		wr(tpg_base + CAM8850_TPG_CTRL, 0u);
		wr(tpg_base + CAM8850_TPG_CLEAR, 1u);
		tpg_running = false;
	}
	if (csid_running && csid_base != 0) {
		wr(csid_base + CAM8850_CSID_BUF_DONE_MASK, 0u);
		wr(csid_base + CAM8850_CSID_RDI0_IRQ_MASK, 0u);
		wr(csid_base + CAM8850_CSID_RDI0_CTRL, 0u);     /* Gen3: stop RDI0 */
		wr(csid_base + CAM8850_CSID_RDI0_CFG0, rd(csid_base + CAM8850_CSID_RDI0_CFG0) & ~(1u << 31));
		wr(csid_base + CAM8850_CSID_CSI2_RX_CFG0, 0u);
		csid_running = false;
	}
	if (vfe_running && vfe_base != 0) {
		wr(vfe_base + CAM8850_VFE_BUS_WM0_CFG, 0u);
		if (csid_base != 0) {
			wr(csid_base + CAM8850_CSID_RUP_AUP_CMD, CAM8850_CSID_RUP_AUP_RDI0);
		}
		spin_us(500);
		vfe_running = false;
	}
	smmu_ife_down();
	camcc_tpg_clocks_down();
	subsystem_prereq_down();
}

static bool
run_tpg_capture(void)
{
	struct cam8850_tpg_plan plan;
	struct cam8850_frame_header *hdr;
	bool got_frame = false;

	if (!cam8850_build_tpg_plan(&plan, 1280u, 960u, 0u, 4u, false)) {
		return false;
	}
	say("cam8850: [cam8850=3] TPG13 -> CSID-lite0 -> VFE-lite0 -> DDR (%ux%u RAW10, stride %u)\n",
	    plan.width, plan.height, plan.stride);
	if (!map_tpg_blocks()) {
		give_up("cannot map TPG/CSID-lite0/VFE-lite0");
		return false;
	}

	frame_buf_bytes = round_page(CAM8850_HDR_BYTES + (uint64_t)CAM8850_FRAME_SLOTS * plan.frame_bytes);
	if (kmem_alloc_contig(kernel_map, &frame_buf, frame_buf_bytes, PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		give_up("no contiguous DDR for TPG frame buffer");
		return false;
	}
	hdr = (struct cam8850_frame_header *)frame_buf;
	memcpy(hdr->magic, "RWCAM001", 8);
	hdr->width = plan.width;
	hdr->height = plan.height;
	hdr->stride = plan.stride;
	hdr->format = 1u;
	hdr->bayer = 0u;
	hdr->frame_bytes = plan.frame_bytes;
	hdr->source = 0u;
	strlcpy(hdr->sensor, "SM8850-TPG104", sizeof(hdr->sensor));
	hakios_cache_flush(frame_buf, frame_buf + frame_buf_bytes);
	loader_recording[0] = kvtophys(frame_buf);
	loader_recording[1] = frame_buf_bytes;
	loader_recording[2] = (uint64_t)frame_buf;

	if (!subsystem_prereq_up(true) || !camcc_tpg_clocks_up() || !smmu_ife_up(frame_buf_bytes)) {
		tpg_pipeline_down();
		return false;
	}

	say("cam8850: TPG13 ver=%#x, CSID-lite0 ver=%#x, VFE-lite0 bus=%#x\n",
	    rd(tpg_base + CAM8850_TPG_HW_VERSION),
	    rd(csid_base + CAM8850_CSID_HW_VERSION),
	    rd(vfe_base + CAM8850_VFE_BUS_HW_VERSION));

	/* Reset CSID-lite0 Gen3 (0x3000000a, camss-csid-gen3.c): RST_CFG(0x0c) + RST_CMD(0x10) */
	wr(csid_base + CAM8850_CSID_TOP_IRQ_CLEAR, 1u);
	wr(csid_base + CAM8850_CSID_IRQ_CMD, CAM8850_CSID_IRQ_CMD_CLEAR);
	wr(csid_base + CAM8850_CSID_TOP_IRQ_MASK, 1u);
	wr(csid_base + CAM8850_CSID_BUF_DONE_CLEAR, 0x3u);
	wr(csid_base + CAM8850_CSID_IRQ_CMD, CAM8850_CSID_IRQ_CMD_CLEAR);
	wr(csid_base + CAM8850_CSID_BUF_DONE_MASK, 0x3u);
	wr(csid_base + CAM8850_CSID_RST_CFG, CAM8850_CSID_RST_MODE | CAM8850_CSID_RST_LOCATION);
	wr(csid_base + CAM8850_CSID_RST_CMD, CAM8850_CSID_SELECT_HW_RST | CAM8850_CSID_SELECT_IRQ_RST);
	if (!wait_mmio_bits(csid_base, CAM8850_CSID_TOP_IRQ_STATUS, 1u, 1u, 100000u)) {
		say("cam8850: CSID-lite0 Gen3 reset timeout (rst_cfg=%#x rst_cmd=%#x top_irq=%#x)\n",
		    rd(csid_base + CAM8850_CSID_RST_CFG),
		    rd(csid_base + CAM8850_CSID_RST_CMD),
		    rd(csid_base + CAM8850_CSID_TOP_IRQ_STATUS));
		give_up("CSID-lite0 reset timeout");
		tpg_pipeline_down();
		return false;
	}
	wr(csid_base + CAM8850_CSID_TOP_IRQ_CLEAR, 1u);
	wr(csid_base + CAM8850_CSID_IRQ_CMD, CAM8850_CSID_IRQ_CMD_CLEAR);
	say("cam8850: CSID-lite0 Gen3 reset OK\n");

	/* Configure VFE-lite0 Gen3 BUS_WR WM0 -> SMMU IOVA (camss-vfe-gen3.c: addr>>8, frame_incr>>8) */
	if (!blk_write_checked(vfe_base, CAM8850_VFE_BUS_CGC_OVD, 0x7ffffffu, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_TEST_CTRL, 0u, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_IRQ_CLEAR0, 0xffffffffu, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_IRQ_CLEAR1, 0xffffffffu, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_IRQ_CLEAR_GLOB, 1u, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_IMAGE_CFG0, 0xffffu, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_IMAGE_CFG2, 0xffffu, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_PACKER_CFG, 0u, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_FDROP_PER, 0u, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_FDROP_PAT, 1u, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_IRQ_SUB_PER, 0u, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_IRQ_SUB_PAT, 1u, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_MMU_PREF, 1u, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_MMU_MAX_OFF, 0xffffffffu, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_IRQ_MASK1, 1u, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_IMAGE_ADDR, (uint32_t)((CAM8850_IOVA_BASE + CAM8850_HDR_BYTES) >> 8), "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_FRAME_INCR, plan.frame_bytes >> 8, "VFE", false) ||
	    !blk_write_checked(vfe_base, CAM8850_VFE_BUS_WM0_CFG, CAM8850_VFE_WM_CFG_EN | CAM8850_VFE_WM_CFG_MODE_FRAME, "VFE", false)) {
		tpg_pipeline_down();
		return false;
	}
	vfe_running = true;

	/* Configure CSID-lite0 Gen3 RX + RDI0 (camss-csid-gen3.c) and trigger RUP/AUP */
	if (!blk_write_checked(csid_base, CAM8850_CSID_RDI0_CFG0, plan.csid_rdi0_cfg0, "CSID", false) ||
	    !blk_write_checked(csid_base, CAM8850_CSID_RDI0_CFG1, plan.csid_rdi0_cfg1, "CSID", false) ||
	    !blk_write_checked(csid_base, CAM8850_CSID_RDI0_IRQ_SUB_PER, 0u, "CSID", false) ||
	    !blk_write_checked(csid_base, CAM8850_CSID_RDI0_IRQ_SUB_PAT, 1u, "CSID", false) ||
	    !blk_write_checked(csid_base, CAM8850_CSID_RDI0_CTRL, 0u, "CSID", false) ||
	    !blk_write_checked(csid_base, CAM8850_CSID_RDI0_CFG0, plan.csid_rdi0_cfg0 | (1u << 31), "CSID", false) ||
	    !blk_write_checked(csid_base, CAM8850_CSID_CSI2_RX_CFG0, plan.csid_rx_cfg0, "CSID", false) ||
	    !blk_write_checked(csid_base, CAM8850_CSID_CSI2_RX_CFG1, plan.csid_rx_cfg1, "CSID", false) ||
	    !blk_write_checked(csid_base, CAM8850_CSID_RDI0_CTRL, 1u, "CSID", false) ||
	    !blk_write_checked(csid_base, CAM8850_CSID_RUP_AUP_CMD, CAM8850_CSID_RUP_AUP_RDI0, "CSID", false)) {
		tpg_pipeline_down();
		return false;
	}
	csid_running = true;

	/* Program standalone TPG13 (ver 0x20040000 = v2.0.x, camss-tpg-gen1.c) and start color-bar stream */
	if (!blk_write_checked(tpg_base, CAM8850_TPG_VC0_GAIN_CFG, 0u, "TPG", false) ||
	    !blk_write_checked(tpg_base, CAM8850_TPG_VC0_CFG0, plan.tpg_vc0_cfg0, "TPG", false) ||
	    !blk_write_checked(tpg_base, CAM8850_TPG_VC0_LFSR_SEED, 0x12345678u, "TPG", false) ||
	    !blk_write_checked(tpg_base, CAM8850_TPG_VC0_HBI_CFG, plan.tpg_vc0_hbi, "TPG", false) ||
	    !blk_write_checked(tpg_base, CAM8850_TPG_VC0_VBI_CFG, plan.tpg_vc0_vbi, "TPG", false) ||
	    !blk_write_checked(tpg_base, CAM8850_TPG_VC0_COLOR_BARS_CFG, plan.tpg_vc0_color_bars, "TPG", false) ||
	    !blk_write_checked(tpg_base, CAM8850_TPG_VC0_DT0_CFG0, plan.tpg_vc0_dt0_cfg0, "TPG", false) ||
	    !blk_write_checked(tpg_base, CAM8850_TPG_VC0_DT0_CFG1, plan.tpg_vc0_dt0_cfg1, "TPG", false) ||
	    !blk_write_checked(tpg_base, CAM8850_TPG_VC0_DT0_CFG2, plan.tpg_vc0_dt0_cfg2, "TPG", false) ||
	    !blk_write_checked(tpg_base, CAM8850_TPG_CTRL, plan.tpg_ctrl, "TPG", false)) {
		tpg_pipeline_down();
		return false;
	}
	tpg_running = true;

	for (unsigned ms = 0; ms < 1000u; ms += 50u) {
		cam8850_wait_ms(50u);
		if ((rd(csid_base + CAM8850_CSID_BUF_DONE_STATUS) & 0x3u) != 0u ||
		    (rd(vfe_base + CAM8850_VFE_BUS_IRQ_STATUS1) & 1u) != 0u) {
			hdr->frames = 1u;
			got_frame = true;
			say("cam8850: TPG frame captured by CSID-lite0/VFE-lite0 WM0 after %u ms\n", ms + 50u);
			break;
		}
	}
	say("cam8850: TPG status=%#x CSID buf_done=%#x rx_irq=%#x rdi0_irq=%#x pkts=%u VFE bus_irq1=%#x viol=%#x\n",
	    rd(tpg_base + CAM8850_TPG_HW_STATUS),
	    rd(csid_base + CAM8850_CSID_BUF_DONE_STATUS),
	    rd(csid_base + CAM8850_CSID_CSI2_RX_IRQ_STATUS),
	    rd(csid_base + CAM8850_CSID_RDI0_IRQ_STATUS),
	    rd(csid_base + CAM8850_CSID_CSI2_RX_PKTS),
	    rd(vfe_base + CAM8850_VFE_BUS_IRQ_STATUS1),
	    rd(vfe_base + CAM8850_VFE_BUS_VIOLATION));
	tpg_pipeline_down();

	hakios_cache_flush(frame_buf, frame_buf + CAM8850_HDR_BYTES + 64u);
	{
		const uint8_t *px = (const uint8_t *)(frame_buf + CAM8850_HDR_BYTES);
		say("cam8850: frame[0..7]=%02x %02x %02x %02x %02x %02x %02x %02x (frames=%u)\n",
		    px[0], px[1], px[2], px[3], px[4], px[5], px[6], px[7], hdr->frames);
	}
	hakios_cache_clean(frame_buf, frame_buf + CAM8850_HDR_BYTES);
	return got_frame;
}

/* ---- Public Entrypoints ---------------------------------------------------------------------------- */

static void
cam8850_worker(void *arg __unused, wait_result_t wait __unused)
{
	const struct cam8850_sensor_desc *s = &cam8850_sensors[cam8850_slot < 4u ? cam8850_slot : 2u];

	thread_set_thread_name(current_thread(), "cam8850");
	if (!map_core_blocks()) {
		say("cam8850: failed to map SM8850 camera MMIO blocks\n");
		goto done;
	}
	if (cam8850_level == 1u) {
		run_survey(s);
	} else if (cam8850_level == 2u) {
		(void)run_sensor_id_probe(s);
	} else if (cam8850_level == 3u) {
		(void)run_tpg_capture();
	}
done:
	if (cam8850_return != 0u && !__atomic_load_n(&cam8850_leaving, __ATOMIC_ACQUIRE)) {
		say("cam8850: returning to loader (cam8850_return=1)\n");
		loader_return();
	}
	thread_terminate(current_thread());
}

void
hakios_camera_sm8850_quiesce(void)
{
	__atomic_store_n(&cam8850_leaving, true, __ATOMIC_RELEASE);
	tpg_pipeline_down();
	sensor_power_down_rollback();
}

void
hakios_camera_sm8850_init(void)
{
	thread_t t = NULL;

	if (!PE_parse_boot_argn("cam8850", &cam8850_level, sizeof(cam8850_level)) || cam8850_level == 0u) {
		return;
	}
	(void)PE_parse_boot_argn("cam8850_slot", &cam8850_slot, sizeof(cam8850_slot));
	if (cam8850_slot >= 4u) {
		cam8850_slot = 2u;
	}
	(void)PE_parse_boot_argn("cam8850_return", &cam8850_return, sizeof(cam8850_return));
	if (cam8850_level > 3u) {
		say("cam8850: unsupported mode cam8850=%u (valid: 1..3)\n", cam8850_level);
		return;
	}
	if (kernel_thread_start(cam8850_worker, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	}
}
