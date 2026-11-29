/*
 * Host unit tests for SM8850 Titan Camera driver (drivers/board/camera_sm8850.c &
 * include/board/camera_sm8850.h):
 *   1. pm8010_voltage_math       — PM8010 NLDO502 / PLDO502LN / PLDO502 voltage-to-selector math,
 *                                  VSET_LB/VSET_UB encoding, and strict Android ceiling enforcement
 *   2. survey_readonly           — cam8850=1 pure read-only survey (zero writes to SPMI-1/TLMM/MMIO)
 *   3. sensor_power_and_id       — cam8850=2 full power-up sequence, 19.2 MHz XO MCLK2, bit-banged
 *                                  I2C 16-bit Chip ID read (0x504d @ 0x300b), exact reverse-order
 *                                  power-down, and SM8850 EGPIO bits [12:11] preservation
 *   4. readback_failure_rollback — PM8010 EN_CTL readback mismatch + OCP fault rollback verifies
 *                                  immediate abort, zero MCLK/RESET asserted, and reverse teardown
 *   5. tpg_capture_and_teardown  — cam8850=3 TPG104 register setup, CSID-lite0 RDI0, VFE-lite0 WM0,
 *                                  SMMU SID 0x1c00 mapping & cleanup, and reverse teardown
 *   6. quiesce_mid_active        — emergency hakios_camera_sm8850_quiesce() powers down active rails,
 *                                  MCLK, RESET, TPG/CSID/VFE, and restores SMMU without deadlocking
 *
 *   camera_sm8850_test [SCENARIO]   (no args: lists scenarios if run via workbench/run.sh, or pass
 *                                    "all" to run every scenario in one process)
 */
#include <pthread.h>
#include <unistd.h>

#include "fakekernel.h"
#include "spmi_model.h"
#include "tlmm_model.h"
#include "rsc_model.h"

extern char log_text[];

static pthread_mutex_t spmi_bus_lck = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t rpmh_bus_lck = PTHREAD_MUTEX_INITIALIZER;
void hakios_spmi_lock(void) { pthread_mutex_lock(&spmi_bus_lck); }
void hakios_spmi_unlock(void) { pthread_mutex_unlock(&spmi_bus_lck); }
void hakios_rpmh_lock(void) { pthread_mutex_lock(&rpmh_bus_lck); }
void hakios_rpmh_unlock(void) { pthread_mutex_unlock(&rpmh_bus_lck); }
struct fake_lock hakios_smmu_lock = { PTHREAD_MUTEX_INITIALIZER };

uint64_t loader_recording[3];
static unsigned loader_return_calls;
void loader_return(void) { loader_return_calls++; }

vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused) { return phys; }
vm_offset_t ml_io_map_unmappable(vm_offset_t phys, vm_size_t size __unused, unsigned int flags __unused) { return phys; }
uint64_t kvtophys(vm_offset_t va) { return va; }

int
kmem_alloc(void *map, vm_offset_t *address, vm_size_t size, int flags, int tag)
{
	return kmem_alloc_contig(map, address, size, PAGE_MASK, 0, 0, flags, tag);
}

/* Forward MMIO hooks for HAKIOS_MMIO_TEST */
static uint32_t test_mmio_rd(vm_offset_t address);
static void test_mmio_wr(vm_offset_t address, uint32_t value);
uint32_t hakios_test_rd(vm_offset_t address) { return test_mmio_rd(address); }
void hakios_test_wr(vm_offset_t address, uint32_t value) { test_mmio_wr(address, value); }

/* Keep fakekernel's own rd/wr for spmi_model/tlmm_model */
#pragma GCC diagnostic ignored "-Wformat"
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#include "board/camera_sm8850.c"
#undef printf
#include "cmd_db_image.h"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

/* ---- Sparse MMIO Register Bank for GCC / cambistmclkcc / camcc / SMMU / TPG / CSID / VFE ----------- */

#define MMIO_CELLS 4096
static struct { vm_offset_t addr; uint32_t val; } mmio_cells[MMIO_CELLS];
static unsigned mmio_write_count;
static uint32_t tcs_base_addr;

static uint32_t *
mmio_cell(vm_offset_t addr)
{
	unsigned idx = (unsigned)((addr >> 2) * 2654435761u) % MMIO_CELLS;

	while (mmio_cells[idx].addr != 0 && mmio_cells[idx].addr != addr) {
		idx = (idx + 1u) % MMIO_CELLS;
	}
	mmio_cells[idx].addr = addr;
	return &mmio_cells[idx].val;
}

/* ---- 16-bit I2C OV50M40 Sensor Simulator on GPIO 0 (SDA) / GPIO 1 (SCL) ---------------------------- */

static struct {
	bool        enabled;
	uint8_t     addr_7b;
	uint16_t    chip_id;
	bool        active, reading, was_sda, was_scl, sda_low;
	unsigned    phase;          /* 0=addr, 1=reg_hi, 2=reg_lo, 3=read_hi, 4=read_lo */
	unsigned    bit;
	uint8_t     shift, out;
	uint16_t    reg_addr;
	unsigned    reads;
} i2c_ov50m;

static void
ov50m_lines(void)
{
	/* Real SM8850 TLMM EGPIO: when BIT(11) EGPIO_PRESENT=1, APPS owns pin iff BIT(12) EGPIO_ENABLE=1 */
	bool sda_apps = !(model.cfg[0] & CAM8850_TLMM_EGPIO_PRESENT) || (model.cfg[0] & CAM8850_TLMM_EGPIO_ENABLE);
	bool scl_apps = !(model.cfg[1] & CAM8850_TLMM_EGPIO_PRESENT) || (model.cfg[1] & CAM8850_TLMM_EGPIO_ENABLE);
	bool soc_sda_low = sda_apps && (model.cfg[0] & (1u << 9)) && !(model.io[0] & 2u);
	bool soc_scl_low = scl_apps && (model.cfg[1] & (1u << 9)) && !(model.io[1] & 2u);

	model.input[0] = !(soc_sda_low || i2c_ov50m.sda_low);
	model.input[1] = !soc_scl_low;
}

static void
ov50m_on_gpio_write(void)
{
	bool sda, scl;

	ov50m_lines();
	if (!i2c_ov50m.enabled) {
		i2c_ov50m.was_sda = model.input[0];
		i2c_ov50m.was_scl = model.input[1];
		return;
	}
	sda = model.input[0];
	scl = model.input[1];

	if (scl && i2c_ov50m.was_scl && i2c_ov50m.was_sda && !sda) {
		/* START / repeated START */
		i2c_ov50m.active = true;
		i2c_ov50m.phase = 0;
		i2c_ov50m.bit = 0;
		i2c_ov50m.shift = 0;
		i2c_ov50m.reading = false;
		i2c_ov50m.sda_low = false;
	} else if (scl && i2c_ov50m.was_scl && !i2c_ov50m.was_sda && sda) {
		/* STOP */
		i2c_ov50m.active = false;
		i2c_ov50m.sda_low = false;
	} else if (scl && !i2c_ov50m.was_scl && i2c_ov50m.active) {
		if (i2c_ov50m.bit < 8 && !i2c_ov50m.reading) {
			i2c_ov50m.shift = (uint8_t)((i2c_ov50m.shift << 1) | (sda ? 1u : 0u));
		}
		i2c_ov50m.bit++;
	} else if (!scl && i2c_ov50m.was_scl && i2c_ov50m.active) {
		if (i2c_ov50m.bit == 8) {
			if (!i2c_ov50m.reading) {
				bool ack = false;
				if (i2c_ov50m.phase == 0) {
					ack = ((i2c_ov50m.shift >> 1) == i2c_ov50m.addr_7b);
					if (ack && (i2c_ov50m.shift & 1u)) {
						i2c_ov50m.phase = 3;
					} else if (ack) {
						i2c_ov50m.phase = 1;
					}
				} else if (i2c_ov50m.phase == 1) {
					i2c_ov50m.reg_addr = (uint16_t)((uint16_t)i2c_ov50m.shift << 8);
					i2c_ov50m.phase = 2;
					ack = true;
				} else if (i2c_ov50m.phase == 2) {
					i2c_ov50m.reg_addr |= i2c_ov50m.shift;
					ack = true;
				}
				i2c_ov50m.active = ack;
				i2c_ov50m.sda_low = ack;
			} else {
				i2c_ov50m.sda_low = false;
			}
		} else if (i2c_ov50m.bit == 9) {
			i2c_ov50m.bit = 0;
			i2c_ov50m.shift = 0;
			i2c_ov50m.sda_low = false;
			if (i2c_ov50m.phase == 3) {
				i2c_ov50m.reading = true;
				i2c_ov50m.out = (i2c_ov50m.reg_addr == 0x300bu) ? (uint8_t)(i2c_ov50m.chip_id >> 8) : 0x00u;
				i2c_ov50m.phase = 4;
				i2c_ov50m.sda_low = !(i2c_ov50m.out & 0x80u);
				i2c_ov50m.reads++;
			} else if (i2c_ov50m.phase == 4) {
				i2c_ov50m.out = (i2c_ov50m.reg_addr == 0x300bu) ? (uint8_t)(i2c_ov50m.chip_id & 0xffu) : 0x00u;
				i2c_ov50m.phase = 5;
				i2c_ov50m.sda_low = !(i2c_ov50m.out & 0x80u);
			} else if (i2c_ov50m.phase >= 5) {
				i2c_ov50m.active = false;
			}
		} else if (i2c_ov50m.reading) {
			i2c_ov50m.sda_low = !((i2c_ov50m.out << i2c_ov50m.bit) & 0x80u);
		}
	}
	ov50m_lines();
	i2c_ov50m.was_sda = model.input[0];
	i2c_ov50m.was_scl = model.input[1];
}

/* ---- Event Trace Log for Ordering Verification ----------------------------------------------------- */

#define TRACE_MAX 64
static char trace_events[TRACE_MAX][32];
static unsigned trace_count;

static void
trace_add(const char *ev)
{
	if (trace_count < TRACE_MAX) {
		snprintf(trace_events[trace_count++], sizeof(trace_events[0]), "%s", ev);
	}
}

/* ---- PM8010 SPMI-1 Peripherals --------------------------------------------------------------------- */

static struct spmi_peripheral pm8010_ecid_p = { .id = PM8010_PPID(0x0c, PM8010_PERIPH_ECID), .bus = 1 };
static struct spmi_peripheral pm8010_ldo2_p = { .id = PM8010_PPID(0x0c, PM8010_PERIPH_LDO(2)), .bus = 1 };
static struct spmi_peripheral pm8010_ldo5_p = { .id = PM8010_PPID(0x0c, PM8010_PERIPH_LDO(5)), .bus = 1 };
static struct spmi_peripheral pm8010_ldo6_p = { .id = PM8010_PPID(0x0c, PM8010_PERIPH_LDO(6)), .bus = 1 };
static struct spmi_peripheral bus0_dummy_p  = { .id = PM8010_PPID(0x0c, PM8010_PERIPH_LDO(6)), .bus = 0 };

static bool inject_ldo2_readback_fail;
static bool inject_ldo5_ocp_fault;

static void
pm8010_ldo_written(struct spmi_peripheral *p, uint8_t reg, uint8_t val)
{
	uint8_t ldo = (uint8_t)((p->id & 0xffu) - 0x40u + 1u);

	if (inject_ldo2_readback_fail && ldo == 2u && reg == PM8010_REG_EN_CTL && val != 0u) {
		/* Corrupt readback on EN_CTL to trigger readback failure rollback */
		p->reg[reg] = 0x00u;
		return;
	}
	p->reg[reg] = val;
	if (reg == PM8010_REG_EN_CTL) {
		char tag[32];
		snprintf(tag, sizeof(tag), "LDO%u_%s", ldo, (val & PM8010_EN_CTL_ENABLE) ? "ON" : "OFF");
		trace_add(tag);
		if (val & PM8010_EN_CTL_ENABLE) {
			if (inject_ldo5_ocp_fault && ldo == 5u) {
				p->reg[PM8010_REG_STATUS1] = PM8010_STATUS1_OCP;
			} else {
				p->reg[PM8010_REG_STATUS1] = PM8010_STATUS1_VREG_READY | (p->reg[PM8010_REG_MODE_CTL] & 7u);
			}
		} else {
			p->reg[PM8010_REG_STATUS1] = 0u;
		}
	}
}

/* ---- Board & MMIO Router --------------------------------------------------------------------------- */

static struct hakios_board test_board;
static uint32_t rpmh_b2b_addr, rpmh_l2m_addr, rpmh_l5m_addr, rpmh_l6m_addr;
static uint32_t rpmh_mmcx_addr, rpmh_xo_addr;
static uint32_t vrm_last_mv[8];
static uint32_t vrm_last_en[8];
static bool gdsc_seen_critical_cbcrs;
static unsigned csid_reset_steps;
static unsigned tpg_frames_triggered;

static uint32_t
test_mmio_rd(vm_offset_t addr)
{
	if (spmi_model_has(addr)) {
		return spmi_model_rd(addr);
	}
	if (addr >= model.base && addr < model.base + TLMM_SIZE) {
		return tlmm_model_rd(addr);
	}
	if (test_board.rpmh.rsc != 0 && addr >= test_board.rpmh.rsc && addr < test_board.rpmh.rsc + 0x10000UL) {
		if (addr == test_board.rpmh.rsc + RSC_DRV_ID) {
			return 0x00020000u; /* RSC v2 layout matching rsc_model.h */
		}
		return rsc_model_rd(addr);
	}
	/* SMMU IDR0 / IDR1 */
	if (addr == test_board.smmu.apps + SMMU_IDR0) {
		return 32u;             /* 32 SMRs */
	}
	if (addr == test_board.smmu.apps + SMMU_IDR1) {
		return (1u << 28) | 8u; /* 4K pages, 4 global pages, 8 contexts */
	}
	if (addr == CAM8850_TPG13_PHYS + CAM8850_TPG_HW_VERSION) {
		return 0x20040000u; /* Live Xiaomi 17 silicon: TPG_HW_VER_2_0_x */
	}
	if (addr == CAM8850_CSID_LITE0_PHYS + CAM8850_CSID_HW_VERSION) {
		return 0x3000000au; /* Live Xiaomi 17 silicon: CSID Gen3 */
	}
	if (addr == CAM8850_VFE_LITE0_PHYS + CAM8850_VFE_BUS_HW_VERSION) {
		return 0x20070000u; /* Live Xiaomi 17 silicon: VFE Gen3 BUS_WR */
	}
	return *mmio_cell(addr);
}

static void
test_mmio_wr(vm_offset_t addr, uint32_t val)
{
	if (spmi_model_has(addr)) {
		spmi_model_wr(addr, val);
		return;
	}
	if (addr >= model.base && addr < model.base + TLMM_SIZE) {
		uint32_t pin = (uint32_t)(addr - model.base) / 0x1000u;
		uint32_t reg = (uint32_t)(addr - model.base) % 0x1000u;
		uint32_t prev_io = model.io[pin];
		tlmm_model_wr(addr, val);
		if (pin == 3u && reg == 0u && (val & CFG_OUTPUT) && (model.io[3] & 2u) &&
		    (!(val & CAM8850_TLMM_EGPIO_PRESENT) || (val & CAM8850_TLMM_EGPIO_ENABLE))) {
			trace_add("RESET_HIGH");
		} else if (pin == 3u && reg == 4u && (prev_io & 2u) && !(val & 2u) &&
		    (!(model.cfg[3] & CAM8850_TLMM_EGPIO_PRESENT) || (model.cfg[3] & CAM8850_TLMM_EGPIO_ENABLE))) {
			trace_add("RESET_LOW");
		}
		return;
	}
	if (test_board.rpmh.rsc != 0 && addr >= test_board.rpmh.rsc && addr < test_board.rpmh.rsc + 0x10000UL) {
		unsigned before_trig = rsc.triggers;
		rsc_model_wr(addr, val);
		if (rsc.triggers > before_trig) {
			for (unsigned c = 0; c < COMMANDS; c++) {
				if (!(rsc.enabled & (1u << c))) {
					continue;
				}
				uint32_t a = rsc.address[c];
				uint32_t d = rsc.data[c];
				if (a == rpmh_b2b_addr + CAM8850_VRM_ENABLE_OFF) {
					vrm_last_en[0] = d;
					trace_add(d ? "BOB2_ON" : "BOB2_OFF");
				} else if (a == rpmh_b2b_addr + CAM8850_VRM_VOLTAGE_OFF) {
					vrm_last_mv[0] = d;
				} else if (rpmh_l6m_addr != 0 && a == rpmh_l6m_addr + CAM8850_VRM_VOLTAGE_OFF) {
					vrm_last_mv[6] = d;
					pm8010_ldo_encode_vset((uint16_t)d, &pm8010_ldo6_p.reg[PM8010_REG_VSET_LB], &pm8010_ldo6_p.reg[PM8010_REG_VSET_UB]);
				} else if (rpmh_l6m_addr != 0 && a == rpmh_l6m_addr + CAM8850_VRM_ENABLE_OFF) {
					vrm_last_en[6] = d;
					pm8010_ldo6_p.reg[PM8010_REG_EN_CTL] = d ? PM8010_EN_CTL_ENABLE : 0u;
					pm8010_ldo6_p.reg[PM8010_REG_STATUS1] = d ? (PM8010_STATUS1_VREG_READY | PM8010_MODE_NPM) : 0u;
					trace_add(d ? "LDO6_ON" : "LDO6_OFF");
				} else if (rpmh_l5m_addr != 0 && a == rpmh_l5m_addr + CAM8850_VRM_VOLTAGE_OFF) {
					vrm_last_mv[5] = d;
					pm8010_ldo_encode_vset((uint16_t)d, &pm8010_ldo5_p.reg[PM8010_REG_VSET_LB], &pm8010_ldo5_p.reg[PM8010_REG_VSET_UB]);
				} else if (rpmh_l5m_addr != 0 && a == rpmh_l5m_addr + CAM8850_VRM_ENABLE_OFF) {
					vrm_last_en[5] = d;
					pm8010_ldo5_p.reg[PM8010_REG_EN_CTL] = d ? PM8010_EN_CTL_ENABLE : 0u;
					pm8010_ldo5_p.reg[PM8010_REG_STATUS1] = d ? (PM8010_STATUS1_VREG_READY | PM8010_MODE_NPM) : 0u;
					trace_add(d ? "LDO5_ON" : "LDO5_OFF");
				} else if (rpmh_l2m_addr != 0 && a == rpmh_l2m_addr + CAM8850_VRM_VOLTAGE_OFF) {
					vrm_last_mv[2] = d;
					pm8010_ldo_encode_vset((uint16_t)d, &pm8010_ldo2_p.reg[PM8010_REG_VSET_LB], &pm8010_ldo2_p.reg[PM8010_REG_VSET_UB]);
				} else if (rpmh_l2m_addr != 0 && a == rpmh_l2m_addr + CAM8850_VRM_ENABLE_OFF) {
					vrm_last_en[2] = d;
					pm8010_ldo2_p.reg[PM8010_REG_EN_CTL] = d ? PM8010_EN_CTL_ENABLE : 0u;
					pm8010_ldo2_p.reg[PM8010_REG_STATUS1] = d ? (PM8010_STATUS1_VREG_READY | PM8010_MODE_NPM) : 0u;
					trace_add(d ? "LDO2_ON" : "LDO2_OFF");
				}
			}
		}
		return;
	}

	mmio_write_count++;
	*mmio_cell(addr) = val;

	/*
	 * Model GCC HWCG BRANCH_HALT_SKIP clocks (gcc_camera_hf_axi, gcc_camera_sf_axi):
	 * on real SM8850 silicon, CLK_OFF (bit 31) stays SET (0x88200001) after BIT(0) enable!
	 */
	if (addr == CAM8850_GCC_PHYS + CAM8850_GCC_CAMERA_HF_AXI_CBCR ||
	    addr == CAM8850_GCC_PHYS + CAM8850_GCC_CAMERA_SF_AXI_CBCR) {
		*mmio_cell(addr) = (val & ~CAM8850_CBCR_CLK_OFF) | CAM8850_CBCR_CLK_OFF | 0x08200000u;
	} else if (addr == CAM8850_GCC_PHYS + CAM8850_GCC_CAMERA_AHB_CBCR ||
	    addr == CAM8850_GCC_PHYS + CAM8850_GCC_CAMERA_XO_CBCR ||
	    addr == CAM8850_GCC_PHYS + CAM8850_GCC_BIST_MCLK_AHB_CBCR ||
	    addr == CAM8850_BIST_MCLK_PHYS + CAM8850_BIST_SLEEP_CBCR ||
	    addr == CAM8850_BIST_MCLK_PHYS + CAM8850_BIST_MCLK_CBCR(2)) {
		if (val & CAM8850_CBCR_ENABLE) {
			/* Real SM8850 silicon: cambistmclkcc mclk2 requires CFG_HW_CLK_CTRL BIT(20) AND titan_top_gdsc ON */
			if (addr == CAM8850_BIST_MCLK_PHYS + CAM8850_BIST_MCLK_CBCR(2) &&
			    (!(*mmio_cell(CAM8850_BIST_MCLK_PHYS + CAM8850_BIST_MCLK_CFG_RCGR(2)) & CAM8850_RCG_CFG_HW_CLK_CTRL) ||
			     (*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_TITAN_TOP_GDSCR) & CAM8850_GDSCR_SW_COLLAPSE))) {
				*mmio_cell(addr) = val | CAM8850_CBCR_CLK_OFF;
			} else {
				*mmio_cell(addr) = val & ~CAM8850_CBCR_CLK_OFF;
			}
		} else {
			*mmio_cell(addr) = (val & ~CAM8850_CBCR_ENABLE) | CAM8850_CBCR_CLK_OFF;
		}
		if (addr == CAM8850_BIST_MCLK_PHYS + CAM8850_BIST_MCLK_CBCR(2)) {
			trace_add((val & CAM8850_CBCR_ENABLE) ? "MCLK2_ON" : "MCLK2_OFF");
		}
	}
	if (addr >= CAM8850_CAMCC_PHYS && addr < CAM8850_CAMCC_PHYS + CAM8850_CAMCC_SIZE) {
		uint32_t off = (uint32_t)(addr - CAM8850_CAMCC_PHYS);
		if (off == CAM8850_CAMCC_TITAN_TOP_GDSCR) {
			if (!(val & CAM8850_GDSCR_SW_COLLAPSE)) {
				/* Verify camcc critical CBCRs + 0x212f4=0xc1 were programmed BEFORE uncollapsing titan_top_gdsc */
				gdsc_seen_critical_cbcrs =
				    ((*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_CAMNOC_CRIT_CBCR) & CAM8850_CBCR_ENABLE) != 0u) &&
				    ((*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_GDSC_CBCR) & CAM8850_CBCR_ENABLE) != 0u) &&
				    ((*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_SLEEP_CBCR) & CAM8850_CBCR_ENABLE) != 0u) &&
				    ((*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_DRV_XO_CBCR) & CAM8850_CBCR_ENABLE) != 0u) &&
				    ((*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_DRV_AHB_CBCR) & CAM8850_CBCR_ENABLE) != 0u) &&
				    (*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_CAMNOC_CTRL) == 0xc1u);
			}
			/* Exact live Xiaomi 17 POLL_CFG_GDSCR values: 0x04070000 (BIT(16) UP) vs 0x04088000 (BIT(15) DN) */
			*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_TITAN_TOP_CFG_GDSCR) =
			    (val & CAM8850_GDSCR_SW_COLLAPSE) ? (0x04080000u | CAM8850_CFG_GDSCR_PWR_DN_DONE) :
			    (0x04060000u | CAM8850_CFG_GDSCR_PWR_UP_DONE);
		} else if (off == CAM8850_CAMCC_CORE_AHB_CBCR) {
			/* Exact live Xiaomi 17 silicon: cam_cc_core_ahb (0x21348) reads 0x08000000 (CLK_OFF=0, bit0 HW-owned) */
			*mmio_cell(addr) = 0x08000000u;
		} else if (off == CAM8850_CAMCC_CAMNOC_CTRL) {
			*mmio_cell(addr) = val;
		} else if (off == CAM8850_CAMCC_XO_CMD_RCGR ||
		           off == CAM8850_CAMCC_SLOW_AHB_CMD_RCGR ||
		           off == CAM8850_CAMCC_FAST_AHB_CMD_RCGR ||
		           off == CAM8850_CAMCC_CAMNOC_RT_AXI_CMD_RCGR ||
		           off == CAM8850_CAMCC_CPHY_RX_CMD_RCGR ||
		           off == CAM8850_CAMCC_IFE_LITE_CSID_CMD_RCGR ||
		           off == CAM8850_CAMCC_IFE_LITE_CMD_RCGR) {
			*mmio_cell(addr) = (val & ~CAM8850_RCG_CMD_UPDATE) & ~((val & CAM8850_RCG_CMD_ROOT_EN) ? CAM8850_RCG_CMD_ROOT_OFF : 0u);
		} else {
			*mmio_cell(addr) = (val & CAM8850_CBCR_ENABLE) ? (val & ~CAM8850_CBCR_CLK_OFF) :
			    (val | CAM8850_CBCR_CLK_OFF);
		}
	}
	if (addr == CAM8850_BIST_MCLK_PHYS + CAM8850_BIST_MCLK_CMD_RCGR(2)) {
		*mmio_cell(addr) = (val & ~CAM8850_RCG_CMD_UPDATE) & ~((val & CAM8850_RCG_CMD_ROOT_EN) ? CAM8850_RCG_CMD_ROOT_OFF : 0u);
	}
	if (addr == CAM8850_CSID_LITE0_PHYS + CAM8850_CSID_RST_CMD &&
	    val == (CAM8850_CSID_SELECT_HW_RST | CAM8850_CSID_SELECT_IRQ_RST) &&
	    *mmio_cell(CAM8850_CSID_LITE0_PHYS + CAM8850_CSID_RST_CFG) ==
	        (CAM8850_CSID_RST_MODE | CAM8850_CSID_RST_LOCATION)) {
		csid_reset_steps++;
		*mmio_cell(CAM8850_CSID_LITE0_PHYS + CAM8850_CSID_TOP_IRQ_STATUS) |= 1u;
	}
	if (addr == CAM8850_CSID_LITE0_PHYS + CAM8850_CSID_TOP_IRQ_CLEAR && (val & 1u)) {
		*mmio_cell(CAM8850_CSID_LITE0_PHYS + CAM8850_CSID_TOP_IRQ_STATUS) &= ~1u;
	}
	if (addr == CAM8850_TPG13_PHYS + CAM8850_TPG_CTRL && (val & CAM8850_TPG_CTRL_TEST_EN)) {
		tpg_frames_triggered++;
		*mmio_cell(CAM8850_CSID_LITE0_PHYS + CAM8850_CSID_BUF_DONE_STATUS) = (1u << 1);
		*mmio_cell(CAM8850_VFE_LITE0_PHYS + CAM8850_VFE_BUS_IRQ_STATUS1) = 1u;
		*mmio_cell(CAM8850_CSID_LITE0_PHYS + CAM8850_CSID_CSI2_RX_PKTS) = 960u;
		if (frame_buf != 0) {
			uint8_t *px = (uint8_t *)(frame_buf + CAM8850_HDR_BYTES);
			px[0] = 0xde; px[1] = 0xad; px[2] = 0xbe; px[3] = 0xef;
		}
	}
}

static void
setup_pudding_env_opts(bool vrm_for_pm8010)
{
	memset(&test_board, 0, sizeof(test_board));
	memset(mmio_cells, 0, sizeof(mmio_cells));
	memset(&spmi, 0, sizeof(spmi));
	memset(&model, 0, sizeof(model));
	memset(&rsc, 0, sizeof(rsc));
	memset(&i2c_ov50m, 0, sizeof(i2c_ov50m));
	memset(vrm_last_mv, 0, sizeof(vrm_last_mv));
	memset(vrm_last_en, 0, sizeof(vrm_last_en));
	pthread_mutex_init(&spmi.lock, NULL);

	trace_count = 0;
	mmio_write_count = 0;
	loader_return_calls = 0;
	tpg_frames_triggered = 0;
	gdsc_seen_critical_cbcrs = false;
	csid_reset_steps = 0;
	inject_ldo2_readback_fail = false;
	inject_ldo5_ocp_fault = false;

	/* Reset driver statics */
	cam8850_level = 0;
	cam8850_slot = 2;
	cam8850_return = 0;
	cam8850_broken = false;
	cam8850_leaving = false;
	gcc_base = bist_base = camcc_base = tpg_base = csid_base = vfe_base = 0;
	tlmm_base = rsc_base = smmu_base = smmu_second = smmu_context = 0;
	cmd_db_base = NULL;
	spmi1_mapped = false;
	active_sensor = NULL;
	active_steps_reached = 0;
	rpmh_mmcx_voted = rpmh_xo_voted = false;
	gcc_ahb_on = gcc_xo_on = gcc_hf_axi_on = gcc_sf_axi_on = gcc_bist_ahb_on = false;
	camcc_crit_on = camcc_gdsc_clk_on = camcc_sleep_clk_on = camcc_drv_xo_on = camcc_drv_ahb_on = camcc_core_ahb_on = false;
	bist_sleep_on = bist_mclk_on = bist_mclk_root_forced = titan_gdsc_on = camcc_clocks_on = false;
	memset(camcc_tpg_cbcr_set, 0, sizeof(camcc_tpg_cbcr_set));
	tpg_running = csid_running = vfe_running = false;
	frame_buf = smmu_pt_buf = 0;
	smmu_active = smmu_match_taken = false;
	smmu_match = ~0u;

	/* Populate cmd_db image with B2B_E0, mmcx.lvl, xo.lvl (and optionally L2M_E1/L5M_E1/L6M_E1) */
	empty();
	rpmh_b2b_addr = 0x30100u;
	rpmh_l2m_addr = vrm_for_pm8010 ? 0x30120u : 0u;
	rpmh_l5m_addr = vrm_for_pm8010 ? 0x30150u : 0u;
	rpmh_l6m_addr = vrm_for_pm8010 ? 0x30160u : 0u;
	rpmh_mmcx_addr = 0x30200u;
	rpmh_xo_addr = 0x30300u;
	{
		static const uint16_t mmcx_lvls[] = { 0, 64, 128, 192, 256 };
		static const uint16_t xo_lvls[] = { 0, 1, 2, 3 };
		const struct resource arcs[] = {
			{ "mmcx.lvl", rpmh_mmcx_addr, mmcx_lvls, sizeof(mmcx_lvls) },
			{ "xo.lvl",   rpmh_xo_addr,   xo_lvls,   sizeof(xo_lvls) },
		};
		const struct resource vrms_full[] = {
			{ "B2B_E0", rpmh_b2b_addr, NULL, 0 },
			{ "L2M_E1", rpmh_l2m_addr, NULL, 0 },
			{ "L5M_E1", rpmh_l5m_addr, NULL, 0 },
			{ "L6M_E1", rpmh_l6m_addr, NULL, 0 },
		};
		const struct resource vrms_bob_only[] = {
			{ "B2B_E0", rpmh_b2b_addr, NULL, 0 },
		};
		slave(0, CMD_DB_ARC, arcs, 2);
		slave(1, CMD_DB_VRM, vrm_for_pm8010 ? vrms_full : vrms_bob_only, vrm_for_pm8010 ? 4 : 1);
	}

	test_board.name = "pudding";
	test_board.soc = "sm8850";
	test_board.clocks.gcc = (uint32_t)CAM8850_GCC_PHYS;
	test_board.pins.tlmm = 0x0f100000u;
	test_board.spmi.core = 0x0c400000u;
	test_board.spmi.channel_map = 0x0c403000u;
	test_board.spmi.cnfg = 0x0c42a000u;
	test_board.spmi.cnfg1 = 0x0c43b000u;
	test_board.spmi.observer = 0x0c4c0000u;
	test_board.spmi.channels = 0x0c900000u;
	test_board.spmi.ee = 0u;
	test_board.rpmh.cmd_db = 0x81c60000u;
	test_board.rpmh.cmd_db_size = SIZE;
	test_board.rpmh.rsc = 0x18920000u;
	test_board.rpmh.tcs_offset = 0x0d00u;
	test_board.smmu.apps = 0x15000000u;
	test_board.smmu.camera_stream[0] = CAM8850_SMMU_IFE_SID;
	test_board.smmu.camera_stream[1] = CAM8850_SMMU_IFE_MASK;
	found = &test_board;
	cmd_db_base = DB;

	/* Configure SPMI v8 dual-bus model: bus 0 = 16 channels, bus 1 = 16 channels */
	spmi.version = 0x80000000u;
	spmi.core = test_board.spmi.core;
	spmi.channel_map = test_board.spmi.channel_map;
	spmi.cnfg = test_board.spmi.cnfg;
	spmi.cnfg1 = test_board.spmi.cnfg1;
	spmi.observer = test_board.spmi.observer;
	spmi.channels = test_board.spmi.channels;
	spmi.ee = 0u;
	spmi.bus_channels[0] = 16u;
	spmi.bus_channels[1] = 16u;

	memset(pm8010_ecid_p.reg, 0, sizeof(pm8010_ecid_p.reg));
	memset(pm8010_ldo2_p.reg, 0, sizeof(pm8010_ldo2_p.reg));
	memset(pm8010_ldo5_p.reg, 0, sizeof(pm8010_ldo5_p.reg));
	memset(pm8010_ldo6_p.reg, 0, sizeof(pm8010_ldo6_p.reg));
	pm8010_ecid_p.reg[0] = 0x01; pm8010_ecid_p.reg[1] = 0x02;
	pm8010_ldo2_p.written = pm8010_ldo_written;
	pm8010_ldo5_p.written = pm8010_ldo_written;
	pm8010_ldo6_p.written = pm8010_ldo_written;
	pm8010_ldo2_p.writes = pm8010_ldo5_p.writes = pm8010_ldo6_p.writes = 0;
	bus0_dummy_p.writes = 0;

	spmi_channel(4u, &bus0_dummy_p, 0u);            /* bus 0 decoy with same PPID as LDO6 */
	spmi_channel(16u + 1u, &pm8010_ecid_p, 0u);     /* bus 1 ch 1 */
	spmi_channel(16u + 2u, &pm8010_ldo2_p, 0u);     /* bus 1 ch 2 */
	spmi_channel(16u + 5u, &pm8010_ldo5_p, 0u);     /* bus 1 ch 5 */
	spmi_channel(16u + 6u, &pm8010_ldo6_p, 0u);     /* bus 1 ch 6 */

	/* TLMM model matching live Xiaomi 17 boot state: GPIO 0/1/3 are EGPIO-present with BIT(12)=0 (remote/AON) */
	tlmm_model_at(test_board.pins.tlmm);
	model.cfg[0] = CAM8850_TLMM_EGPIO_PRESENT | PULL_UP;
	model.cfg[1] = CAM8850_TLMM_EGPIO_PRESENT | PULL_UP;
	model.cfg[3] = CAM8850_TLMM_EGPIO_PRESENT | PULL_DOWN;
	model.cfg[91] = PULL_DOWN;
	model.input[0] = true;
	model.input[1] = true;
	model.after_write = ov50m_on_gpio_write;

	i2c_ov50m.enabled = true;
	i2c_ov50m.addr_7b = 0x36u;
	i2c_ov50m.chip_id = 0x504du;
	i2c_ov50m.was_sda = true;
	i2c_ov50m.was_scl = true;

	/* RSC model at rsc + tcs_offset */
	tcs_base_addr = test_board.rpmh.rsc + test_board.rpmh.tcs_offset;
	rsc.base = tcs_base_addr;

	/* Initialize GCC camera CBCRs as off (CLK_OFF bit 31 set) */
	*mmio_cell(CAM8850_GCC_PHYS + CAM8850_GCC_CAMERA_AHB_CBCR) = CAM8850_CBCR_CLK_OFF;
	*mmio_cell(CAM8850_GCC_PHYS + CAM8850_GCC_CAMERA_HF_AXI_CBCR) = CAM8850_CBCR_CLK_OFF;
	*mmio_cell(CAM8850_GCC_PHYS + CAM8850_GCC_CAMERA_SF_AXI_CBCR) = CAM8850_CBCR_CLK_OFF;
	*mmio_cell(CAM8850_GCC_PHYS + CAM8850_GCC_CAMERA_XO_CBCR) = CAM8850_CBCR_CLK_OFF;
	*mmio_cell(CAM8850_GCC_PHYS + CAM8850_GCC_BIST_MCLK_AHB_CBCR) = CAM8850_CBCR_CLK_OFF;
	*mmio_cell(CAM8850_BIST_MCLK_PHYS + CAM8850_BIST_SLEEP_CBCR) = CAM8850_CBCR_CLK_OFF;
	*mmio_cell(CAM8850_BIST_MCLK_PHYS + CAM8850_BIST_MCLK_CBCR(2)) = CAM8850_CBCR_CLK_OFF;
	*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_TITAN_TOP_GDSCR) = CAM8850_GDSCR_SW_COLLAPSE;
	*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_TITAN_TOP_CFG_GDSCR) = 0x04080000u | CAM8850_CFG_GDSCR_PWR_DN_DONE;
	*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_CORE_AHB_CBCR) = 0x08000000u;
}

static void
setup_pudding_env(void)
{
	setup_pudding_env_opts(true);
}

/* ---- Scenario 1: PM8010 Voltage-to-Selector & VSET Math -------------------------------------------- */

static void
test_pm8010_voltage_math(void)
{
	uint16_t sel = 0, mv = 0;
	uint8_t lb = 0, ub = 0;

	/* LDO1/2 NLDO502: 528..1544 mV step 8 mV */
	CHECK(pm8010_ldo_mv_to_selector(2, 1096, 1096, 1104, &sel, &mv) && sel == 71u && mv == 1096u,
	    "LDO2 1096 mV -> sel=71, mv=1096 (got sel=%u mv=%u)", sel, mv);
	CHECK(pm8010_ldo_mv_to_selector(1, 1100, 1000, 1100, &sel, &mv) && sel == 71u && mv == 1096u,
	    "LDO1 1100 mV capped at max 1100 -> floor 1096 mV sel=71 (got sel=%u mv=%u)", sel, mv);
	CHECK(pm8010_ldo_selector_to_mv(2, 71u) == 1096u, "selector 71 -> 1096 mV");
	CHECK(!pm8010_ldo_mv_to_selector(2, 1200, 1096, 1104, &sel, &mv), "LDO2 over-voltage 1200 > max 1104 rejected");
	CHECK(!pm8010_ldo_mv_to_selector(2, 520, 500, 1544, &sel, &mv), "LDO2 below hardware min 528 rejected");

	/* LDO3/4 PLDO502LN: range 0 (1800..2200 step 200) & range 1 (2608..3040 step 16) */
	CHECK(pm8010_ldo_mv_to_selector(4, 1800, 1800, 1800, &sel, &mv) && sel == 0u && mv == 1800u,
	    "LDO4 1800 mV -> sel=0");
	CHECK(pm8010_ldo_mv_to_selector(3, 2800, 2800, 2900, &sel, &mv) && sel == 15u && mv == 2800u,
	    "LDO3 2800 mV -> sel=15 (2608 + 12*16)");
	CHECK(!pm8010_ldo_mv_to_selector(3, 2400, 1800, 3040, &sel, &mv), "LDO3 gap voltage 2400 mV rejected");

	/* LDO5/6/7 PLDO502: 1504..3544 mV step 8 mV */
	CHECK(pm8010_ldo_mv_to_selector(5, 1800, 1200, 1800, &sel, &mv) && sel == 37u && mv == 1800u,
	    "LDO5 1800 mV -> sel=37");
	CHECK(pm8010_ldo_mv_to_selector(6, 2800, 2800, 2800, &sel, &mv) && sel == 162u && mv == 2800u,
	    "LDO6 2800 mV -> sel=162");
	CHECK(!pm8010_ldo_mv_to_selector(6, 2808, 2800, 2800, &sel, &mv), "LDO6 over-voltage 2808 > 2800 rejected");
	CHECK(!pm8010_ldo_mv_to_selector(8, 1800, 1800, 1800, &sel, &mv), "LDO8 invalid index rejected");

	/* VSET_LB / VSET_UB encoding */
	pm8010_ldo_encode_vset(2800u, &lb, &ub);
	CHECK(lb == 0xf0u && ub == 0x0au, "2800 mV = 0x0af0 -> LB=0xf0 UB=0x0a (got %#x %#x)", lb, ub);
	pm8010_ldo_encode_vset(1096u, &lb, &ub);
	CHECK(lb == 0x48u && ub == 0x04u, "1096 mV = 0x0448 -> LB=0x48 UB=0x04 (got %#x %#x)", lb, ub);
}

/* ---- Scenario 2: cam8850=1 Pure Read-Only Survey --------------------------------------------------- */

static void
test_survey_readonly(void)
{
	setup_pudding_env();
	CHECK(map_core_blocks(), "core MMIO mapped");
	run_survey(&cam8850_sensors[2]);

	CHECK(spmi1_mapped && spmi1.first == 16u && spmi1.channels == 16u, "SPMI-1 mapped (first=16 ch=16)");
	CHECK(pm8010_m_ldo[2].found && pm8010_m_ldo[5].found && pm8010_m_ldo[6].found, "pm8010@c LDO2/5/6 discovered on bus 1");
	CHECK(spmi.writes == 0u, "survey made ZERO SPMI writes (got %u)", spmi.writes);
	CHECK(model.writes == 0u, "survey made ZERO TLMM writes (got %u)", model.writes);
	CHECK(rsc.writes == 0u, "survey made ZERO RPMh RSC writes (got %u)", rsc.writes);
	CHECK(mmio_write_count == 0u, "survey made ZERO MMIO writes (got %u)", mmio_write_count);
	CHECK(spmi.elsewhere == 0u && spmi.past_the_table == 0u, "zero stray SPMI accesses");
}

/* ---- Scenario 3: cam8850=2 Power-Up + MCLK2 + I2C Chip ID + Reverse Power-Down --------------------- */

static void
test_sensor_power_and_id(void)
{
	static const char *expected_trace[] = {
		"BOB2_ON", "LDO6_ON", "LDO5_ON", "LDO2_ON", "MCLK2_ON", "RESET_HIGH",
		"MCLK2_OFF", "RESET_LOW", "LDO2_OFF", "LDO5_OFF", "LDO6_OFF", "BOB2_OFF",
	};

	setup_pudding_env();
	CHECK(map_core_blocks(), "core MMIO mapped");
	CHECK(run_sensor_id_probe(&cam8850_sensors[2]), "OV50M40 Chip ID 0x504d matched over bit-banged I2C");
	CHECK(!cam8850_broken, "no fault flagged");
	CHECK(i2c_ov50m.reads == 1u, "I2C sensor read once (got %u)", i2c_ov50m.reads);
	CHECK(bus0_dummy_p.writes == 0u, "SPMI bus 0 untouched (isolated from bus 1)");
	/* Real Xiaomi 17 rule: VRM-managed PM8010 LDOs MUST NOT issue direct SPMI-1 writes (avoids XPU SError) */
	CHECK(spmi.writes == 0u, "zero direct SPMI-1 writes when RPMh VRM handles PM8010 LDOs (got %u)", spmi.writes);
	CHECK(vrm_last_mv[6] == 2800u && vrm_last_mv[5] == 1800u && vrm_last_mv[2] == 1104u,
	    "RPMh VRM voltages exact (L6=%u L5=%u L2=%u)", vrm_last_mv[6], vrm_last_mv[5], vrm_last_mv[2]);
	CHECK(vrm_last_en[0] == 0u && vrm_last_en[6] == 0u && vrm_last_en[5] == 0u && vrm_last_en[2] == 0u,
	    "all RPMh VRM rails disabled after probe");
	/* cambistmclkcc MCLK2 requires titan_top_gdsc ON while active and must cleanly collapse it on teardown */
	CHECK(gdsc_seen_critical_cbcrs, "cam8850=2 brought up titan_top_gdsc with camcc critical CBCRs");
	CHECK((*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_TITAN_TOP_GDSCR) & CAM8850_GDSCR_SW_COLLAPSE) != 0u,
	    "cam8850=2 collapsed titan_top_gdsc on teardown");

	/* Verify exact power-up and reverse power-down ordering */
	CHECK(trace_count == sizeof(expected_trace) / sizeof(expected_trace[0]),
	    "exact 12 power-up/down trace events (got %u)", trace_count);
	for (unsigned i = 0; i < trace_count && i < sizeof(expected_trace) / sizeof(expected_trace[0]); i++) {
		CHECK(strcmp(trace_events[i], expected_trace[i]) == 0,
		    "trace[%u]: expected %s, got %s", i, expected_trace[i], trace_events[i]);
	}

	/* Verify SM8850 EGPIO pins (0/1/3) claimed APPS while active and restored original boot config on teardown */
	CHECK(model.cfg[0] == (CAM8850_TLMM_EGPIO_PRESENT | PULL_UP), "GPIO 0 restored (got %#x)", model.cfg[0]);
	CHECK(model.cfg[1] == (CAM8850_TLMM_EGPIO_PRESENT | PULL_UP), "GPIO 1 restored (got %#x)", model.cfg[1]);
	CHECK(model.cfg[3] == (CAM8850_TLMM_EGPIO_PRESENT | PULL_DOWN), "GPIO 3 restored (got %#x)", model.cfg[3]);
	CHECK(model.cfg[91] == PULL_DOWN, "GPIO 91 restored (got %#x)", model.cfg[91]);
	CHECK(spmi.elsewhere == 0u && rsc.elsewhere == 0u && model.elsewhere == 0u, "zero stray bus accesses");
}

/* ---- Scenario 4: Readback Failure & OCP Fault Rollback (SPMI-1 Direct Fallback Path) --------------- */

static void
test_readback_failure_rollback(void)
{
	/* Case A: LDO2 EN_CTL readback mismatch -> must roll back LDO5, LDO6, BOB2 in reverse order */
	setup_pudding_env_opts(false);
	inject_ldo2_readback_fail = true;
	CHECK(map_core_blocks(), "core MMIO mapped");
	CHECK(!run_sensor_id_probe(&cam8850_sensors[2]), "probe fails on LDO2 readback mismatch");
	CHECK(cam8850_broken, "fault latch set on readback mismatch");
	CHECK(pm8010_ldo2_p.reg[PM8010_REG_EN_CTL] == 0u && pm8010_ldo5_p.reg[PM8010_REG_EN_CTL] == 0u &&
	    pm8010_ldo6_p.reg[PM8010_REG_EN_CTL] == 0u, "all LDOs disabled after readback rollback");
	CHECK(i2c_ov50m.reads == 0u, "I2C never touched after power failure");
	CHECK(trace_count == 6u &&
	    strcmp(trace_events[0], "BOB2_ON") == 0 &&
	    strcmp(trace_events[1], "LDO6_ON") == 0 &&
	    strcmp(trace_events[2], "LDO5_ON") == 0 &&
	    strcmp(trace_events[3], "LDO5_OFF") == 0 &&
	    strcmp(trace_events[4], "LDO6_OFF") == 0 &&
	    strcmp(trace_events[5], "BOB2_OFF") == 0,
	    "exact reverse rollback order on LDO2 failure (count=%u)", trace_count);

	/* Case B: LDO5 over-current fault -> must disable LDO5 immediately and roll back LDO6 + BOB2 */
	setup_pudding_env_opts(false);
	inject_ldo5_ocp_fault = true;
	CHECK(map_core_blocks(), "core MMIO mapped");
	CHECK(!run_sensor_id_probe(&cam8850_sensors[2]), "probe fails on LDO5 OCP fault");
	CHECK(cam8850_broken, "fault latch set on OCP");
	CHECK(pm8010_ldo5_p.reg[PM8010_REG_EN_CTL] == 0u && pm8010_ldo6_p.reg[PM8010_REG_EN_CTL] == 0u,
	    "LDO5 and LDO6 both disabled after OCP rollback");
}

/* ---- Scenario 5: cam8850=3 TPG104 -> CSID-lite0 -> VFE-lite0 -> DDR + Clean Teardown --------------- */

static void
test_tpg_capture_and_teardown(void)
{
	struct cam8850_tpg_plan plan;

	/* Pure TPG plan verification (TPG104 v2.0.x + CSID Gen3) */
	CHECK(cam8850_build_tpg_plan(&plan, 1280u, 960u, 0u, 4u, false), "TPG plan built");
	CHECK(plan.stride == 1600u && plan.frame_bytes == 1600u * 960u, "RAW10 stride=1600");
	CHECK(plan.tpg_ctrl == (CAM8850_TPG_CTRL_TEST_EN | (3u << 4)), "TPG_CTRL v2.0.x 4-lane D-PHY (0x31)");
	CHECK(plan.tpg_vc0_dt0_cfg0 == ((1280u << 16) | 960u) && plan.tpg_vc0_dt0_cfg1 == 0x2bu, "TPG DT0 RAW10 1280x960");
	CHECK(plan.tpg_vc0_dt0_cfg2 == (5u | (0xbeu << 4) | (2u << 20)), "TPG DT0_CFG2 RAW10 packed");
	CHECK((plan.csid_rx_cfg0 & (CAM8850_CSI2_RX_TPG_MUX_EN | CAM8850_CSI2_RX_TPG_MUX_SEL(1u))) ==
	    (CAM8850_CSI2_RX_TPG_MUX_EN | CAM8850_CSI2_RX_TPG_MUX_SEL(1u)), "CSID TPG mux + sel=1 enabled");
	CHECK(!cam8850_build_tpg_plan(&plan, 0u, 960u, 0u, 4u, false), "invalid zero width rejected");

	setup_pudding_env();
	CHECK(map_core_blocks(), "core MMIO mapped");
	CHECK(run_tpg_capture(), "TPG frame capture succeeded even with HWCG hf_axi/sf_axi CLK_OFF stuck set");
	CHECK(gdsc_seen_critical_cbcrs, "camcc critical CBCRs enabled BEFORE titan_top_gdsc uncollapse");
	CHECK(csid_reset_steps == 1u, "CSID-lite0 Gen3 reset ran (RST_CFG=0x11 + RST_CMD=0x5, got %u)", csid_reset_steps);
	CHECK(*mmio_cell(CAM8850_CSID_LITE0_PHYS + CAM8850_CSID_RUP_AUP_CMD) ==
	    CAM8850_CSID_RUP_AUP_RDI0, "CSID Gen3 RUP/AUP latch triggered (0x100010)");
	CHECK(tpg_frames_triggered == 1u, "TPG started once");
	CHECK(loader_recording[0] != 0 && loader_recording[1] >= CAM8850_HDR_BYTES + 1600u * 960u, "DDR buffer recorded");
	/* Verify clean teardown */
	CHECK(*mmio_cell(CAM8850_TPG13_PHYS + CAM8850_TPG_CTRL) == 0u, "TPG_CTRL cleared on teardown");
	CHECK(*mmio_cell(CAM8850_VFE_LITE0_PHYS + CAM8850_VFE_BUS_WM0_CFG) == 0u, "VFE WM0 disabled on teardown");
	CHECK(*mmio_cell(CAM8850_CSID_LITE0_PHYS + CAM8850_CSID_CSI2_RX_CFG0) == 0u, "CSID RX disabled on teardown");
	CHECK(*mmio_cell(test_board.smmu.apps + SMMU_SMR(0)) == 0u, "SMMU SMR restored on teardown");
	CHECK((*mmio_cell(CAM8850_CAMCC_PHYS + CAM8850_CAMCC_TITAN_TOP_GDSCR) & CAM8850_GDSCR_SW_COLLAPSE) != 0u,
	    "titan_top_gdsc collapsed on teardown");
	CHECK(!tpg_running && !csid_running && !vfe_running && !smmu_active && !titan_gdsc_on, "all pipeline flags cleared");
}

/* ---- Scenario 6: Panic/Exit Quiesce Mid-Active ----------------------------------------------------- */

static void
test_quiesce_mid_active(void)
{
	setup_pudding_env();
	CHECK(map_core_blocks(), "core MMIO mapped");
	spmi1_scan_pm8010();
	CHECK(sensor_power_up(&cam8850_sensors[2]), "sensor powered up");
	CHECK(pm8010_ldo6_p.reg[PM8010_REG_EN_CTL] == PM8010_EN_CTL_ENABLE &&
	    pm8010_ldo5_p.reg[PM8010_REG_EN_CTL] == PM8010_EN_CTL_ENABLE &&
	    pm8010_ldo2_p.reg[PM8010_REG_EN_CTL] == PM8010_EN_CTL_ENABLE, "LDOs active before quiesce");

	hakios_camera_sm8850_quiesce();

	CHECK(pm8010_ldo6_p.reg[PM8010_REG_EN_CTL] == 0u &&
	    pm8010_ldo5_p.reg[PM8010_REG_EN_CTL] == 0u &&
	    pm8010_ldo2_p.reg[PM8010_REG_EN_CTL] == 0u, "all PM8010 LDOs forced off by quiesce");
	CHECK(!bist_mclk_on && !titan_gdsc_on && active_sensor == NULL, "MCLK, GDSC, and sensor state cleared by quiesce");
}

/* ---- Main Scenario Runner -------------------------------------------------------------------------- */

static const struct { const char *name; void (*fn)(void); } scenarios[] = {
	{ "pm8010_voltage_math",       test_pm8010_voltage_math },
	{ "survey_readonly",           test_survey_readonly },
	{ "sensor_power_and_id",       test_sensor_power_and_id },
	{ "readback_failure_rollback", test_readback_failure_rollback },
	{ "tpg_capture_and_teardown",  test_tpg_capture_and_teardown },
	{ "quiesce_mid_active",        test_quiesce_mid_active },
};

int
main(int argc, char **argv)
{
	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	if (strcmp(argv[1], "all") == 0) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			scenarios[i].fn();
		}
		return failures == 0 ? 0 : 1;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].fn();
			return failures == 0 ? 0 : 1;
		}
	}
	fprintf(stderr, "unknown scenario: %s\n", argv[1]);
	return 2;
}
