/*
 * Host unit tests for SM8850 PCIe0 RC + WCN786x (17cb:110e) + MHI/BHI/BHIE + IPCR + GICv3 ITS
 * (drivers/board/pcie_qcom.c and drivers/board/mhi_bhi.c).
 *
 *   pcie_mhi_test SCENARIO
 *
 * Compiles under -std=gnu11 -Wall -Wextra -Werror with AddressSanitizer + UBSan via fakekernel.h.
 */
#include <pthread.h>
#include <unistd.h>

#include "fakekernel.h"
#include "cmd_db_image.h"

extern char log_text[];

static pthread_mutex_t rpmh_bus_lck = PTHREAD_MUTEX_INITIALIZER;
void hakios_rpmh_lock(void) { pthread_mutex_lock(&rpmh_bus_lck); }
void hakios_rpmh_unlock(void) { pthread_mutex_unlock(&rpmh_bus_lck); }

static unsigned loader_return_calls;
void loader_return(void) { loader_return_calls++; }

const uint8_t *
hakios_image_file(const char *dir __unused, const char *name __unused, uint64_t *size __unused, int *disk_out __unused)
{
	return NULL;
}

/* Forward declarations for MMIO model hooked by HAKIOS_MMIO_TEST. */
uint32_t hakios_test_rd(vm_offset_t address);
void hakios_test_wr(vm_offset_t address, uint32_t value);
vm_offset_t ml_io_map(vm_offset_t phys, vm_size_t size __unused);
vm_offset_t ml_io_map_wcomb(vm_offset_t phys, vm_size_t size __unused);

#pragma GCC diagnostic ignored "-Wformat"
#define KERNEL 1
#define HAKIOS_MMIO_TEST 1
#include "board/board.c"
#include "board/mhi_bhi.c"
#include "board/pcie_qcom.c"

static int failures;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; fprintf(stderr, "FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
	fprintf(stderr, __VA_ARGS__); fprintf(stderr, "\n"); } } while (0)

/* ---- SM8850 PCIe0 + RPMh + TLMM + SMMU + ITS Register Model ------------------------------------ */

enum {
	EVT_EP_CMD_OFF = 1,
	EVT_IATU_OFF,
	EVT_LTSSM_OFF,
	EVT_PERST_LOW,
	EVT_WLAN_EN_LOW,
	EVT_PHY_PD,
	EVT_TCSR_OFF,
	EVT_GCC_OFF,
	EVT_RAIL_ON,
	EVT_RAIL_OFF,
};

struct trace_event {
	uint32_t kind;
	uint32_t arg;
};

static struct {
	/* GCC state */
	uint32_t gdsc;
	uint32_t phy_gdsc;
	uint32_t gdsc_collapse;
	uint32_t vote0, vote8, vote10, vote18;
	uint32_t pipe_mux;
	uint32_t aux_rcg[2], phy_aux_rcg[2], rchng_rcg[2];
	uint32_t bcr_core, bcr_phy, bcr_nocsr;
	bool     inject_slv_axi_stuck;
	bool     vendor_dbi64_only;
	bool     pipe_voted_before_bcr;

	/* TCSR RefClk */
	uint32_t tcsr_clkref;

	/* TLMM GPIOs (indexed by pin 0..255) */
	uint32_t gpio_cfg[256];
	uint32_t gpio_io[256];

	/* PARF */
	uint32_t parf_sys_ctrl;
	uint32_t parf_pm_ctrl;
	uint32_t parf_phy_ctrl;
	uint32_t parf_mhi_clk;
	uint32_t parf_axi_halt;
	uint32_t parf_ltssm;
	uint32_t parf_dbi_lo, parf_dbi_hi;
	uint32_t parf_atu_lo, parf_atu_hi;
	uint32_t parf_slv_lo, parf_slv_hi;
	uint32_t parf_dev_type;
	uint32_t parf_bdf_sid_cfg;
	uint32_t parf_bdf_sid[256];

	/* QMP v4.5 PHY */
	uint32_t phy_regs[0x2000 / 4];
	uint32_t phy_writes;
	bool     phy_started;

	/* DWC RC DBI & iATU & EP CFG0 & EP BAR0 */
	uint32_t dbi_regs[0x1000 / 4];
	uint32_t atu_regs[0x1000 / 4];
	uint32_t ep_cfg[0x100 / 4];
	bool     bar0_sizing_lo;
	bool     bar0_sizing_hi;
	uint32_t ep_bar0_lo;
	uint32_t ep_bar0_hi;
	uint32_t bar0_regs[0x400 / 4];

	/* APPS SMMU */
	uint32_t smmu_smr[16];
	uint32_t smmu_s2cr[16];
	uint32_t smmu_cbar[8];
	uint32_t smmu_cba2r[8];
	uint32_t smmu_cb_sctlr[8];

	/* RPMh RSC v3 */
	uint32_t rsc_tcs[0x200 / 4];
	uint32_t rpmh_on_order[16];
	unsigned rpmh_on_count;
	uint32_t rpmh_off_order[16];
	unsigned rpmh_off_count;

	/* Counters & chronological trace */
	unsigned total_writes;
	unsigned unclocked_pcie_accesses;
	struct trace_event trace[128];
	unsigned trace_count;
} hw;

static void
trace_push(uint32_t kind, uint32_t arg)
{
	if (hw.trace_count < (unsigned)(sizeof(hw.trace) / sizeof(hw.trace[0]))) {
		hw.trace[hw.trace_count].kind = kind;
		hw.trace[hw.trace_count].arg = arg;
		hw.trace_count++;
	}
}

static bool
hw_mmio_clocks_on(void)
{
	return !hw.inject_slv_axi_stuck &&
	       (hw.gdsc & GCC_GDSC_PWR_ON) != 0u &&
	       (hw.vote8 & 0x0fu) == 0x0fu;
}

static void
hw_reset(void)
{
	const struct hakios_board *b;

	memset(&hw, 0, sizeof(hw));
	memset(&pcie, 0, sizeof(pcie));
	pcie_leaving = false;
	pcie_active = false;
	loader_return_calls = 0u;
	log_text[0] = '\0';

	board = "pudding";
	b = hakios_board();
	CHECK(b != NULL, "pudding board present");

	/* Build realistic SM8850 RPMh cmd_db with all WCN786x + PHY VRM rails. */
	empty();
	{
		static const struct resource vrms[] = {
			{ "L2G_E0", 0x40010, NULL, 0 },
			{ "L3G_E0", 0x40020, NULL, 0 },
			{ "S1J_E1", 0x40030, NULL, 0 },
			{ "S2J_E1", 0x40040, NULL, 0 },
			{ "S8F_E0", 0x40050, NULL, 0 },
			{ "S7F_E0", 0x40060, NULL, 0 },
			{ "L6K_E1", 0x40070, NULL, 0 },
			{ "L3K_E1", 0x40080, NULL, 0 },
			{ "C1A_E0", 0x40090, NULL, 0 },
			{ "L1D_E0", 0x400a0, NULL, 0 },
			{ "L3D_E0", 0x400b0, NULL, 0 },
		};
		slave(0, CMD_DB_VRM, vrms, (unsigned)(sizeof(vrms) / sizeof(vrms[0])));
	}

	/* Initial hardware power-off state: GDSCs collapsed, clocks off, PARF BDF->SID bypassed. */
	hw.gdsc_collapse = (1u << 0) | (1u << 2);
	hw.gdsc = GCC_GDSC_SW_COLLAPSE;
	hw.phy_gdsc = GCC_GDSC_SW_COLLAPSE;
	hw.pipe_mux = 2u;
	hw.parf_bdf_sid_cfg = 1u;
	/* Mark EGPIO_PRESENT (bit 11) on WLAN_EN & PERST to verify SM8850 EGPIO bit 12 preservation. */
	hw.gpio_cfg[PCIE_QCOM_GPIO_WLAN_EN] = (1u << 11);
	hw.gpio_cfg[PCIE_QCOM_GPIO_PERST] = (1u << 11);
	hw.phy_regs[QPHY_SM8850_PCS_STATUS / 4] = QPHY_SM8850_PCS_PHYSTATUS_BIT;

	/* Root Complex 17cb:0123 */
	hw.dbi_regs[0] = ((uint32_t)PCIE_DEVICE_SM8850_RC << 16) | PCIE_VENDOR_QCOM;
	hw.dbi_regs[2] = 0x06040001u;
	hw.dbi_regs[3] = 0x00010000u;
	hw.dbi_regs[DBI_LINK_CAP / 4] = 0x00000023u;            /* Gen3 x2 */
	hw.dbi_regs[DBI_LINK_CTL_STS / 4] = (2u << 20) | (3u << 16);

	/* WCN786x Peach Endpoint 17cb:110e with 2 MiB 64-bit BAR0 */
	hw.ep_cfg[0] = ((uint32_t)PCIE_DEVICE_WCN786X_PEACH << 16) | PCIE_VENDOR_QCOM;
	hw.ep_cfg[2] = 0x02800001u;
	hw.ep_cfg[3] = 0x00000000u;
	hw.ep_cfg[4] = 0x00000004u;                             /* 64-bit MEM BAR0 */
	hw.ep_cfg[13] = 0x00000040u;                            /* Cap ptr = 0x40 */
	hw.ep_cfg[0x40 / 4] = 0x00805005u;                      /* MSI cap (64-bit) -> next 0x50 */
	hw.ep_cfg[0x50 / 4] = 0x00000010u;                      /* PCIe cap -> end */
	hw.ep_bar0_lo = 0x00000004u;

	/* Endpoint BAR0 MHI/BHI/TCSR registers */
	hw.bar0_regs[MHI_REG_REGLEN / 4] = 0x00000400u;
	hw.bar0_regs[MHI_REG_VER / 4] = 0x01000000u;
	hw.bar0_regs[MHI_REG_CHDBOFF / 4] = 0x00000100u;
	hw.bar0_regs[MHI_REG_ERDBOFF / 4] = 0x00000180u;
	hw.bar0_regs[MHI_REG_BHIOFF / 4] = 0x00000200u;
	hw.bar0_regs[MHI_REG_BHIEOFF / 4] = 0x00000300u;
	hw.bar0_regs[MHI_TCSR_SOC_HW_VERSION / 4] = 0x00000200u; /* Peach v2 */
	hw.bar0_regs[(0x200u + BHI_REG_EXECENV) / 4] = MHI_EE_PBL;
}

vm_offset_t
ml_io_map(vm_offset_t phys, vm_size_t size __unused)
{
	return phys;
}

vm_offset_t
ml_io_map_wcomb(vm_offset_t phys, vm_size_t size __unused)
{
	if (phys == 0x81c60000UL) {
		return (vm_offset_t)DB;
	}
	return phys;
}

static uint32_t
gcc_cbcr_val(uint32_t off)
{
	if (off == GCC_SM8850_PCIE0_SLV_AXI_CBCR) {
		if (hw.inject_slv_axi_stuck) {
			return GCC_CBCR_CLK_OFF;
		}
		return (hw.vote8 & (1u << 0)) ? 0u : GCC_CBCR_CLK_OFF;
	}
	if (off == GCC_SM8850_PCIE0_MSTR_AXI_CBCR) {
		return (hw.vote8 & (1u << 1)) ? 0u : GCC_CBCR_CLK_OFF;
	}
	if (off == GCC_SM8850_PCIE0_CFG_AHB_CBCR) {
		return (hw.vote8 & (1u << 2)) ? 0u : GCC_CBCR_CLK_OFF;
	}
	if (off == GCC_SM8850_PCIE0_AUX_CBCR) {
		return (hw.vote8 & (1u << 3)) ? 0u : GCC_CBCR_CLK_OFF;
	}
	if (off == GCC_SM8850_PCIE0_PIPE_CBCR) {
		return ((hw.vote8 & (1u << 4)) && hw.phy_started) ? 0u : GCC_CBCR_CLK_OFF;
	}
	if (off == GCC_SM8850_PCIE0_PHY_AUX_CBCR) {
		return (hw.vote18 & (1u << 31)) ? 0u : GCC_CBCR_CLK_OFF;
	}
	return GCC_CBCR_CLK_OFF;
}

uint32_t
hakios_test_rd(vm_offset_t address)
{
	/* GCC (0x00100000..0x002fffff) */
	if (address >= PCIE_QCOM_GCC_PHYS && address < PCIE_QCOM_GCC_PHYS + PCIE_QCOM_GCC_SIZE) {
		uint32_t off = (uint32_t)(address - PCIE_QCOM_GCC_PHYS);

		switch (off) {
		case GCC_SM8850_PCIE0_GDSC:      return hw.gdsc;
		case GCC_SM8850_PCIE0_PHY_GDSC:  return hw.phy_gdsc;
		case GCC_SM8850_GDSC_COLLAPSE:   return hw.gdsc_collapse;
		case GCC_SM8850_APCS_VOTE0:      return hw.vote0;
		case GCC_SM8850_APCS_VOTE8:      return hw.vote8;
		case GCC_SM8850_APCS_VOTE10:     return hw.vote10;
		case GCC_SM8850_APCS_VOTE18:     return hw.vote18;
		case GCC_SM8850_PCIE0_PIPE_MUX:  return hw.pipe_mux;
		case GCC_SM8850_PCIE0_AUX_RCG:   return hw.aux_rcg[0];
		case GCC_SM8850_PCIE0_AUX_RCG + 4u: return hw.aux_rcg[1];
		case GCC_SM8850_PCIE0_PHY_AUX_RCG: return hw.phy_aux_rcg[0];
		case GCC_SM8850_PCIE0_PHY_AUX_RCG + 4u: return hw.phy_aux_rcg[1];
		case GCC_SM8850_PCIE0_RCHNG_RCG: return hw.rchng_rcg[0];
		case GCC_SM8850_PCIE0_RCHNG_RCG + 4u: return hw.rchng_rcg[1];
		default: return gcc_cbcr_val(off);
		}
	}

	/* TCSR RefClk */
	if (address == PCIE_QCOM_TCSR_CLKREF_PAGE + PCIE_QCOM_TCSR_CLKREF_OFF) {
		return hw.tcsr_clkref;
	}

	/* TLMM */
	if (address >= PCIE_QCOM_TLMM_PHYS && address < PCIE_QCOM_TLMM_PHYS + PCIE_QCOM_TLMM_SIZE) {
		uint32_t off = (uint32_t)(address - PCIE_QCOM_TLMM_PHYS);
		uint32_t pin = off / 0x1000u;

		if (pin < 256u) {
			return (off % 0x1000u) == 0u ? hw.gpio_cfg[pin] : hw.gpio_io[pin];
		}
		return 0u;
	}

	/* RPMh RSC v3 (0x18920000) */
	if (address >= 0x18920000UL && address < 0x18930000UL) {
		uint32_t off = (uint32_t)(address - 0x18920000UL);

		if (off == RSC_DRV_ID) {
			return 0x00030000u;                     /* RSC v3 */
		}
		if (off >= 0xd00u && off < 0xf00u) {
			uint32_t toff = off - 0xd00u;

			if (toff == 0x28u) {
				return 1u;                      /* TCS idle */
			}
			if (toff == TCS_IRQ_STATUS) {
				return 1u;                      /* TCS completion ready */
			}
			return hw.rsc_tcs[toff / 4u];
		}
		return 0u;
	}

	/* APPS SMMU (0x15000000) */
	if (address >= PCIE_QCOM_APPS_SMMU_PHYS && address < PCIE_QCOM_APPS_SMMU_PHYS + PCIE_QCOM_APPS_SMMU_SIZE) {
		uint32_t off = (uint32_t)(address - PCIE_QCOM_APPS_SMMU_PHYS);

		if (off == SMMU_IDR0) {
			return 16u;                             /* 16 SMRs */
		}
		if (off == SMMU_IDR1) {
			return (2u << 28) | 8u;                 /* 8 global pages, 8 context banks */
		}
		if (off >= 0x800u && off < 0x840u) {
			return hw.smmu_smr[(off - 0x800u) / 4u];
		}
		if (off >= 0xc00u && off < 0xc40u) {
			return hw.smmu_s2cr[(off - 0xc00u) / 4u];
		}
		if (off >= 0x1000u && off < 0x1020u) {
			return hw.smmu_cbar[(off - 0x1000u) / 4u];
		}
		if (off >= 0x1800u && off < 0x1820u) {
			return hw.smmu_cba2r[(off - 0x1800u) / 4u];
		}
		if (off >= 0x8000u && off < 0x10000u) {
			uint32_t bank = (off - 0x8000u) / 0x1000u;

			if (bank < 8u && (off % 0x1000u) == 0u) {
				return hw.smmu_cb_sctlr[bank];
			}
		}
		return 0u;
	}

	/* GICv3 ITS (0x17040000) */
	if (address >= PCIE_QCOM_GIC_ITS_PHYS && address < PCIE_QCOM_GIC_ITS_PHYS + PCIE_QCOM_GIC_ITS_SIZE) {
		uint32_t off = (uint32_t)(address - PCIE_QCOM_GIC_ITS_PHYS);

		if (off == GITS_REG_CTLR) {
			return GITS_CTLR_QUIESCENT;
		}
		if (off == GITS_REG_IIDR) {
			return 0x0102043bu;                     /* ARM GIC-600/700 ITS */
		}
		if (off == GITS_REG_TYPER) {
			/* ITT=8B (7<<4), IDbits=16 (15<<8), Devbits=16 (15<<13), PTA=1 (1<<19) */
			return (7u << 4) | (15u << 8) | (15u << 13) | (1u << 19);
		}
		return 0u;
	}

	/* PARF / PHY / DBI / ATU / CFG0 / BAR0: trap any access while GCC clocks are halted! */
	if (address >= PCIE_QCOM_PARF_PHYS && address < PCIE_QCOM_PARF_PHYS + PCIE_QCOM_PARF_SIZE) {
		uint32_t off = (uint32_t)(address - PCIE_QCOM_PARF_PHYS);

		if (!hw_mmio_clocks_on()) {
			hw.unclocked_pcie_accesses++;
			return 0xffffffffu;
		}
		switch (off) {
		case PARF_SYS_CTRL:                 return hw.parf_sys_ctrl;
		case PARF_PM_CTRL:                  return hw.parf_pm_ctrl;
		case PARF_PHY_CTRL:                 return hw.parf_phy_ctrl;
		case PARF_MHI_CLOCK_RESET_CTRL:     return hw.parf_mhi_clk;
		case PARF_AXI_MSTR_WR_ADDR_HALT_V2: return hw.parf_axi_halt;
		case PARF_LTSSM:                    return hw.parf_ltssm;
		case PARF_DBI_BASE_ADDR:            return hw.parf_dbi_lo;
		case PARF_DBI_BASE_ADDR_HI:         return hw.parf_dbi_hi;
		case PARF_ATU_BASE_ADDR:            return hw.parf_atu_lo;
		case PARF_ATU_BASE_ADDR_HI:         return hw.parf_atu_hi;
		case PARF_SLV_ADDR_SPACE_SIZE:      return hw.parf_slv_lo;
		case PARF_SLV_ADDR_SPACE_SIZE_HI:   return hw.parf_slv_hi;
		case PARF_DEVICE_TYPE:              return hw.parf_dev_type;
		case PARF_BDF_TO_SID_CFG:           return hw.parf_bdf_sid_cfg;
		default:
			if (off >= 0x2000u && off < 0x2400u) {
				return hw.parf_bdf_sid[(off - 0x2000u) / 4u];
			}
			return 0u;
		}
	}

	if (address >= PCIE_QCOM_PHY_PHYS && address < PCIE_QCOM_PHY_PHYS + PCIE_QCOM_PHY_SIZE) {
		if (!hw_mmio_clocks_on()) {
			hw.unclocked_pcie_accesses++;
			return 0xffffffffu;
		}
		return hw.phy_regs[(address - PCIE_QCOM_PHY_PHYS) / 4u];
	}

	{
		uint64_t dbi_base = hw.vendor_dbi64_only ? PCIE_QCOM_VENDOR_DBI_PHYS : PCIE_QCOM_DBI_PHYS;
		uint64_t atu_base = hw.vendor_dbi64_only ? PCIE_QCOM_VENDOR_ATU_PHYS : PCIE_QCOM_ATU_PHYS;
		uint64_t cfg_base = hw.vendor_dbi64_only ? (PCIE_QCOM_VENDOR_DBI_PHYS + 0x100000ULL) : PCIE_QCOM_CFG0_PHYS;

		if (hw.vendor_dbi64_only && address >= PCIE_QCOM_DBI_PHYS && address < PCIE_QCOM_DBI_PHYS + PCIE_QCOM_DBI_SIZE) {
			return 0xffffffffu;
		}
		if (address >= dbi_base && address < dbi_base + PCIE_QCOM_DBI_SIZE) {
			uint32_t off = (uint32_t)(address - dbi_base);

			if (!hw_mmio_clocks_on()) {
				hw.unclocked_pcie_accesses++;
				return 0xffffffffu;
			}
			/* Require valid PARF_SLV_ADDR_SPACE_SIZE_HI == 0x80000000 for DBI decode! */
			if (hw.parf_slv_hi != 0x80000000u) {
				return 0xffffffffu;
			}
			if (off == DBI_PORT_DEBUG0) {
				return (hw.parf_ltssm & PARF_LTSSM_EN) ? PARF_LTSSM_L0 : 0u;
			}
			if (off == DBI_PORT_DEBUG1) {
				return (hw.parf_ltssm & PARF_LTSSM_EN) ? (1u << 4) : 0u;
			}
			return hw.dbi_regs[off / 4u];
		}

		if (address >= atu_base && address < atu_base + PCIE_QCOM_ATU_SIZE) {
			if (!hw_mmio_clocks_on()) {
				hw.unclocked_pcie_accesses++;
				return 0xffffffffu;
			}
			return hw.atu_regs[(address - atu_base) / 4u];
		}

		if (address >= cfg_base && address < cfg_base + 0x100u) {
			uint32_t off = (uint32_t)(address - cfg_base);

			if (!hw_mmio_clocks_on()) {
				hw.unclocked_pcie_accesses++;
				return 0xffffffffu;
			}
			if ((hw.atu_regs[IATU_REGION_CTRL2 / 4u] & IATU_CTRL2_ENABLE) == 0u) {
				return 0xffffffffu;
			}
			if (off == DBI_BAR0_LO) {
				return hw.bar0_sizing_lo ? 0xffe00004u : hw.ep_bar0_lo;
			}
			if (off == DBI_BAR0_HI) {
				return hw.bar0_sizing_hi ? 0xffffffffu : hw.ep_bar0_hi;
			}
			return hw.ep_cfg[off / 4u];
		}
	}

	if (address >= 0x40400000UL && address < 0x40400400UL) {
		if (!hw_mmio_clocks_on()) {
			hw.unclocked_pcie_accesses++;
			return 0xffffffffu;
		}
		return hw.bar0_regs[(address - 0x40400000UL) / 4u];
	}

	return 0u;
}

void
hakios_test_wr(vm_offset_t address, uint32_t value)
{
	hw.total_writes++;

	/* GCC */
	if (address >= PCIE_QCOM_GCC_PHYS && address < PCIE_QCOM_GCC_PHYS + PCIE_QCOM_GCC_SIZE) {
		uint32_t off = (uint32_t)(address - PCIE_QCOM_GCC_PHYS);

		switch (off) {
		case GCC_SM8850_GDSC_COLLAPSE:
			if ((value & ((1u << 0) | (1u << 2))) != 0u && (hw.gdsc_collapse & ((1u << 0) | (1u << 2))) == 0u) {
				trace_push(EVT_GCC_OFF, value);
			}
			hw.gdsc_collapse = value;
			if ((value & (1u << 0)) == 0u) {
				hw.gdsc = GCC_GDSC_PWR_ON;
			} else {
				hw.gdsc = GCC_GDSC_SW_COLLAPSE;
			}
			if ((value & (1u << 2)) == 0u) {
				hw.phy_gdsc = GCC_GDSC_PWR_ON;
			} else {
				hw.phy_gdsc = GCC_GDSC_SW_COLLAPSE;
			}
			break;
		case GCC_SM8850_PCIE0_GDSC:
			hw.gdsc = (value & GCC_GDSC_SW_COLLAPSE) ? GCC_GDSC_SW_COLLAPSE : GCC_GDSC_PWR_ON;
			break;
		case GCC_SM8850_PCIE0_PHY_GDSC:
			hw.phy_gdsc = (value & GCC_GDSC_SW_COLLAPSE) ? GCC_GDSC_SW_COLLAPSE : GCC_GDSC_PWR_ON;
			break;
		case GCC_SM8850_APCS_VOTE0:  hw.vote0 = value; break;
		case GCC_SM8850_APCS_VOTE8:  hw.vote8 = value; break;
		case GCC_SM8850_APCS_VOTE10: hw.vote10 = value; break;
		case GCC_SM8850_APCS_VOTE18: hw.vote18 = value; break;
		case GCC_SM8850_PCIE0_PIPE_MUX: hw.pipe_mux = value; break;
		case GCC_SM8850_PCIE0_AUX_RCG: hw.aux_rcg[0] = value & ~1u; break;
		case GCC_SM8850_PCIE0_AUX_RCG + 4u: hw.aux_rcg[1] = value; break;
		case GCC_SM8850_PCIE0_PHY_AUX_RCG: hw.phy_aux_rcg[0] = value & ~1u; break;
		case GCC_SM8850_PCIE0_PHY_AUX_RCG + 4u: hw.phy_aux_rcg[1] = value; break;
		case GCC_SM8850_PCIE0_RCHNG_RCG: hw.rchng_rcg[0] = value & ~1u; break;
		case GCC_SM8850_PCIE0_RCHNG_RCG + 4u: hw.rchng_rcg[1] = value; break;
		case GCC_SM8850_PCIE0_BCR:
			if (value == 1u && (hw.vote8 & GCC_VOTE8_PCIE0_PIPE_BIT) != 0u) {
				hw.pipe_voted_before_bcr = true;
			}
			hw.bcr_core = value;
			break;
		case GCC_SM8850_PCIE0_PHY_BCR: hw.bcr_phy = value; break;
		case GCC_SM8850_PCIE0_NOCSR_PHY_BCR: hw.bcr_nocsr = value; break;
		default: break;
		}
		return;
	}

	/* TCSR RefClk */
	if (address == PCIE_QCOM_TCSR_CLKREF_PAGE + PCIE_QCOM_TCSR_CLKREF_OFF) {
		if ((hw.tcsr_clkref & 1u) != 0u && (value & 1u) == 0u) {
			trace_push(EVT_TCSR_OFF, 0u);
		}
		hw.tcsr_clkref = value;
		return;
	}

	/* TLMM */
	if (address >= PCIE_QCOM_TLMM_PHYS && address < PCIE_QCOM_TLMM_PHYS + PCIE_QCOM_TLMM_SIZE) {
		uint32_t off = (uint32_t)(address - PCIE_QCOM_TLMM_PHYS);
		uint32_t pin = off / 0x1000u;

		if (pin < 256u) {
			if ((off % 0x1000u) == 0u) {
				hw.gpio_cfg[pin] = value;
			} else {
				uint32_t prev = hw.gpio_io[pin];

				hw.gpio_io[pin] = value;
				if (pin == PCIE_QCOM_GPIO_PERST && (prev & 2u) != 0u && (value & 2u) == 0u) {
					trace_push(EVT_PERST_LOW, pin);
				}
				if (pin == PCIE_QCOM_GPIO_WLAN_EN && (prev & 2u) != 0u && (value & 2u) == 0u) {
					trace_push(EVT_WLAN_EN_LOW, pin);
				}
			}
		}
		return;
	}

	/* RPMh RSC v3 trigger capture */
	if (address >= 0x18920d00UL && address < 0x18920f00UL) {
		uint32_t toff = (uint32_t)(address - 0x18920d00UL);

		hw.rsc_tcs[toff / 4u] = value;
		if (toff == 0x24u && (value & TCS_CONTROL_TRIGGER) != 0u) {
			uint32_t en = hw.rsc_tcs[0x2cu / 4u];

			for (unsigned i = 0; i < 16u; i++) {
				if ((en & (1u << i)) == 0u) {
					continue;
				}
				uint32_t cmd_addr = hw.rsc_tcs[(0x34u + 24u * i + 4u) / 4u];
				uint32_t cmd_data = hw.rsc_tcs[(0x34u + 24u * i + 8u) / 4u];

				/* Track VRM enable (+4) transitions in exact order. */
				if ((cmd_addr & 0xfu) == 4u) {
					uint32_t base_addr = cmd_addr & ~0xfu;

					if (cmd_data == 1u && hw.rpmh_on_count < 16u) {
						hw.rpmh_on_order[hw.rpmh_on_count++] = base_addr;
						trace_push(EVT_RAIL_ON, base_addr);
					} else if (cmd_data == 0u && hw.rpmh_off_count < 16u) {
						hw.rpmh_off_order[hw.rpmh_off_count++] = base_addr;
						trace_push(EVT_RAIL_OFF, base_addr);
					}
				}
			}
		}
		return;
	}

	/* APPS SMMU */
	if (address >= PCIE_QCOM_APPS_SMMU_PHYS && address < PCIE_QCOM_APPS_SMMU_PHYS + PCIE_QCOM_APPS_SMMU_SIZE) {
		uint32_t off = (uint32_t)(address - PCIE_QCOM_APPS_SMMU_PHYS);

		if (off >= 0x800u && off < 0x840u) {
			hw.smmu_smr[(off - 0x800u) / 4u] = value;
		} else if (off >= 0xc00u && off < 0xc40u) {
			hw.smmu_s2cr[(off - 0xc00u) / 4u] = value;
		} else if (off >= 0x1000u && off < 0x1020u) {
			hw.smmu_cbar[(off - 0x1000u) / 4u] = value;
		} else if (off >= 0x1800u && off < 0x1820u) {
			hw.smmu_cba2r[(off - 0x1800u) / 4u] = value;
		} else if (off >= 0x8000u && off < 0x10000u) {
			uint32_t bank = (off - 0x8000u) / 0x1000u;

			if (bank < 8u && (off % 0x1000u) == 0u) {
				hw.smmu_cb_sctlr[bank] = value;
			}
		}
		return;
	}

	/* PARF */
	if (address >= PCIE_QCOM_PARF_PHYS && address < PCIE_QCOM_PARF_PHYS + PCIE_QCOM_PARF_SIZE) {
		uint32_t off = (uint32_t)(address - PCIE_QCOM_PARF_PHYS);

		if (!hw_mmio_clocks_on()) {
			hw.unclocked_pcie_accesses++;
			return;
		}
		switch (off) {
		case PARF_SYS_CTRL:                 hw.parf_sys_ctrl = value; break;
		case PARF_PM_CTRL:                  hw.parf_pm_ctrl = value; break;
		case PARF_PHY_CTRL:                 hw.parf_phy_ctrl = value; break;
		case PARF_MHI_CLOCK_RESET_CTRL:     hw.parf_mhi_clk = value; break;
		case PARF_AXI_MSTR_WR_ADDR_HALT_V2: hw.parf_axi_halt = value; break;
		case PARF_LTSSM:
			if ((hw.parf_ltssm & PARF_LTSSM_EN) != 0u && (value & PARF_LTSSM_EN) == 0u) {
				trace_push(EVT_LTSSM_OFF, 0u);
			}
			hw.parf_ltssm = value;
			break;
		case PARF_DBI_BASE_ADDR:            hw.parf_dbi_lo = value; break;
		case PARF_DBI_BASE_ADDR_HI:         hw.parf_dbi_hi = value; break;
		case PARF_ATU_BASE_ADDR:            hw.parf_atu_lo = value; break;
		case PARF_ATU_BASE_ADDR_HI:         hw.parf_atu_hi = value; break;
		case PARF_SLV_ADDR_SPACE_SIZE:      hw.parf_slv_lo = value; break;
		case PARF_SLV_ADDR_SPACE_SIZE_HI:   hw.parf_slv_hi = value; break;
		case PARF_DEVICE_TYPE:              hw.parf_dev_type = value; break;
		case PARF_BDF_TO_SID_CFG:           hw.parf_bdf_sid_cfg = value; break;
		default:
			if (off >= 0x2000u && off < 0x2400u) {
				hw.parf_bdf_sid[(off - 0x2000u) / 4u] = value;
			}
			break;
		}
		return;
	}

	/* QMP v4.5 PHY */
	if (address >= PCIE_QCOM_PHY_PHYS && address < PCIE_QCOM_PHY_PHYS + PCIE_QCOM_PHY_SIZE) {
		uint32_t off = (uint32_t)(address - PCIE_QCOM_PHY_PHYS);

		if (!hw_mmio_clocks_on()) {
			hw.unclocked_pcie_accesses++;
			return;
		}
		hw.phy_regs[off / 4u] = value;
		hw.phy_writes++;
		if (off == QPHY_SM8850_PCS_START_CTRL && value == 0x03u) {
			hw.phy_started = true;
			hw.phy_regs[QPHY_SM8850_PCS_STATUS / 4u] &= ~QPHY_SM8850_PCS_PHYSTATUS_BIT;
		} else if (off == QPHY_SM8850_PCS_POWER_DOWN && value == 0x00u) {
			hw.phy_started = false;
			hw.phy_regs[QPHY_SM8850_PCS_STATUS / 4u] |= QPHY_SM8850_PCS_PHYSTATUS_BIT;
			trace_push(EVT_PHY_PD, 0u);
		}
		return;
	}

	/* DWC DBI / iATU / EP CFG0 (both 32-bit kaanapali.dtsi and 64-bit phone.dts windows) */
	{
		uint64_t dbi_base = hw.vendor_dbi64_only ? PCIE_QCOM_VENDOR_DBI_PHYS : PCIE_QCOM_DBI_PHYS;
		uint64_t atu_base = hw.vendor_dbi64_only ? PCIE_QCOM_VENDOR_ATU_PHYS : PCIE_QCOM_ATU_PHYS;
		uint64_t cfg_base = hw.vendor_dbi64_only ? (PCIE_QCOM_VENDOR_DBI_PHYS + 0x100000ULL) : PCIE_QCOM_CFG0_PHYS;

		if (address >= dbi_base && address < dbi_base + PCIE_QCOM_DBI_SIZE) {
			if (!hw_mmio_clocks_on()) {
				hw.unclocked_pcie_accesses++;
				return;
			}
			hw.dbi_regs[(address - dbi_base) / 4u] = value;
			return;
		}
		if (address >= atu_base && address < atu_base + PCIE_QCOM_ATU_SIZE) {
			uint32_t off = (uint32_t)(address - atu_base);

			if (!hw_mmio_clocks_on()) {
				hw.unclocked_pcie_accesses++;
				return;
			}
			if (off == IATU_REGION_CTRL2 && (hw.atu_regs[off / 4u] & IATU_CTRL2_ENABLE) != 0u && value == 0u) {
				trace_push(EVT_IATU_OFF, 0u);
			}
			hw.atu_regs[off / 4u] = value;
			return;
		}
		if (address >= cfg_base && address < cfg_base + 0x100u) {
			uint32_t off = (uint32_t)(address - cfg_base);

			if (!hw_mmio_clocks_on()) {
				hw.unclocked_pcie_accesses++;
				return;
			}
			if (off == DBI_BAR0_LO) {
				if (value == 0xffffffffu) {
					hw.bar0_sizing_lo = true;
				} else {
					hw.bar0_sizing_lo = false;
					hw.ep_bar0_lo = value;
				}
				return;
			}
			if (off == DBI_BAR0_HI) {
				if (value == 0xffffffffu) {
					hw.bar0_sizing_hi = true;
				} else {
					hw.bar0_sizing_hi = false;
					hw.ep_bar0_hi = value;
				}
				return;
			}
			if (off == DBI_COMMAND && (hw.ep_cfg[1] & PCI_CMD_BUS_MASTER) != 0u && (value & PCI_CMD_BUS_MASTER) == 0u) {
				trace_push(EVT_EP_CMD_OFF, value);
			}
			hw.ep_cfg[off / 4u] = value;
			return;
		}
	}

	/* EP BAR0 */
	if (address >= 0x40400000UL && address < 0x40400400UL) {
		if (!hw_mmio_clocks_on()) {
			hw.unclocked_pcie_accesses++;
			return;
		}
		hw.bar0_regs[(address - 0x40400000UL) / 4u] = value;
	}
}

static void
wait_worker_done(void)
{
	for (unsigned i = 0; i < 400u && !logged("pcie0: done"); i++) {
		usleep(2000);
	}
}

static int
trace_index_of(uint32_t kind)
{
	for (unsigned i = 0; i < hw.trace_count; i++) {
		if (hw.trace[i].kind == kind) {
			return (int)i;
		}
	}
	return -1;
}

/* ---- Scenario 1: iATU Math & BDF->SID CRC-8 ---------------------------------------------------- */

static void
iatu_and_sid_math(void)
{
	struct pcie_iatu_region r;
	uint8_t slot = 0u;
	uint32_t entry = 0u;

	CHECK(pcie_qcom_bdf_crc8(0x0000u) == 0x00u, "CRC-8(0x0000) == 0x00");
	CHECK(pcie_qcom_bdf_crc8(0x0100u) == 0x15u, "CRC-8(0x0100) == 0x15 (got %#x)", pcie_qcom_bdf_crc8(0x0100u));
	CHECK(pcie_qcom_bdf_to_sid_entry(0x0100u, 0x1401u, 0x1400u, &slot, &entry), "EP BDF->SID valid");
	CHECK(slot == 0x15u && entry == 0x01000100u, "slot=%#x entry=%#x", slot, entry);
	CHECK(!pcie_qcom_bdf_to_sid_entry(0x0100u, 0x13ffu, 0x1400u, &slot, &entry), "rejects sid < sid_base");

	CHECK(pcie_qcom_compute_iatu_cfg0(0u, PCIE_QCOM_CFG0_PHYS, PCIE_QCOM_CFG0_SIZE, 1u, 0u, 0u, &r), "CFG0 valid");
	CHECK(r.ctrl1 == IATU_TYPE_CFG0 && r.ctrl2 == IATU_CTRL2_ENABLE, "CFG0 ctrl");
	CHECK(r.lwr_base == 0x40100000u && r.upper_base == 0u, "CFG0 base");
	CHECK(r.lwr_limit == 0x401fffffu && r.upper_limit == 0u, "CFG0 limit");
	CHECK(r.lwr_target == 0x01000000u && r.upper_target == 0u, "CFG0 target BDF 01:00.0");

	CHECK(pcie_qcom_compute_iatu_mem(1u, 0x0410100000ULL, 0x0410100000ULL, 0x00200000ULL, &r), "64-bit MEM valid");
	CHECK(r.ctrl1 == IATU_TYPE_MEM && r.upper_base == 4u && r.lwr_base == 0x10100000u, "64-bit base split");
	CHECK(r.upper_limit == 4u && r.lwr_limit == 0x102fffffu && r.upper_target == 4u, "64-bit limit/target split");

	/* Invalid / overflow bounds */
	CHECK(!pcie_qcom_compute_iatu_cfg0(0u, 0x40100001ULL, 0x1000u, 1u, 0u, 0u, &r), "reject misaligned base");
	CHECK(!pcie_qcom_compute_iatu_cfg0(0u, 0x40100000ULL, 0u, 1u, 0u, 0u, &r), "reject zero size");
	CHECK(!pcie_qcom_compute_iatu_cfg0(0u, 0x40100000ULL, 0x1000u, 1u, 32u, 0u, &r), "reject dev>=32");
	CHECK(!pcie_qcom_compute_iatu_mem(1u, UINT64_MAX - 0xfffULL, 0x40400000ULL, 0x2000ULL, &r), "reject wrap");
}

/* ---- Scenario 2: PCI Config Space Parsing & BAR0 Sizing ---------------------------------------- */

static void
pci_config_and_bar_sizing(void)
{
	uint32_t rc[16] = { 0 }, ep[16] = { 0 }, bad[16];
	struct pcie_pci_ident id;
	struct pcie_bar_layout bar;
	uint32_t rp_mem = 0u;

	rc[0] = 0x012317cbu;
	rc[1] = 0x00100007u;
	rc[2] = 0x06040001u;
	rc[3] = 0x00010000u;
	rc[13] = 0x00000040u;
	CHECK(pcie_qcom_parse_config_header(rc, &id), "parse RC 17cb:0123");
	CHECK(id.vendor_id == 0x17cbu && id.device_id == 0x0123u && id.base_class == 0x06u && id.subclass == 0x04u,
	    "RC fields %04x:%04x class=%02x:%02x", id.vendor_id, id.device_id, id.base_class, id.subclass);

	ep[0] = 0x110e17cbu;
	ep[1] = 0x00100006u;
	ep[2] = 0x02800001u;
	ep[3] = 0x00000000u;
	ep[13] = 0x00000040u;
	CHECK(pcie_qcom_parse_config_header(ep, &id), "parse EP 17cb:110e");
	CHECK(id.vendor_id == 0x17cbu && id.device_id == 0x110eu && id.base_class == 0x02u && id.header_type == 0u,
	    "EP fields %04x:%04x", id.vendor_id, id.device_id);

	memset(bad, 0xff, sizeof(bad));
	CHECK(!pcie_qcom_parse_config_header(bad, &id), "reject all-ones PCI config");

	CHECK(pcie_qcom_size_bar(0x00000004u, 0xffe00004u, 0xffffffffu, PCIE_QCOM_MEM_PHYS, PCIE_QCOM_MEM_SIZE, &bar),
	    "size 2 MiB 64-bit BAR0");
	CHECK(bar.is_64bit && bar.size == 0x200000ULL && bar.phys_base == 0x40400000ULL,
	    "BAR0 base=%#llx size=%#llx", (unsigned long long)bar.phys_base, (unsigned long long)bar.size);
	CHECK(pcie_qcom_rp_mem_base_limit(bar.phys_base, bar.size, &rp_mem), "RP MEM base/limit valid");
	CHECK(rp_mem == 0x40504040u, "RP MEM reg=%#x (expected 0x40504040)", rp_mem);

	CHECK(!pcie_qcom_size_bar(0x00000001u, 0xffffff01u, 0xffffffffu, PCIE_QCOM_MEM_PHYS, PCIE_QCOM_MEM_SIZE, &bar),
	    "reject I/O BAR");
	CHECK(!pcie_qcom_size_bar(0x00000004u, 0xf0000004u, 0xffffffffu, PCIE_QCOM_MEM_PHYS, PCIE_QCOM_MEM_SIZE, &bar),
	    "reject 256 MiB BAR exceeding 61 MiB window");
}

/* ---- Scenario 3: Read-Only Survey (pcie_wifi=1) ------------------------------------------------ */

static void
survey_readonly_zero_writes(void)
{
	hw_reset();
	boot_args = "pcie_wifi=1 pcie_return=1";
	hakios_pcie_qcom_init();
	wait_worker_done();

	CHECK(hw.total_writes == 0u, "zero hardware writes in pcie_wifi=1 (got %u)", hw.total_writes);
	CHECK(hw.unclocked_pcie_accesses == 0u, "zero accesses to unclocked PARF/PHY (%u)", hw.unclocked_pcie_accesses);
	CHECK(logged("cmd_db VRM L2G_E0"), "survey logged L2G_E0");
	CHECK(logged("cmd_db VRM C1A_E0"), "survey logged C1A_E0");
	CHECK(logged("survey GIC ITS"), "survey probed GICv3 ITS");
	CHECK(logged("bus hang prevented"), "survey skipped unclocked PARF/PHY safely");
	CHECK(loader_return_calls == 1u, "pcie_return=1 invoked loader_return (%u)", loader_return_calls);
}

/* ---- Scenario 4: Full Bring-Up & Exact Reverse Power-Down Ordering ----------------------------- */

static void
bringup_and_clean_powerdown(void)
{
	int i_ep, i_iatu, i_ltssm, i_perst, i_wlan, i_phy, i_tcsr, i_gcc, i_rail_off;

	hw_reset();
	boot_args = "pcie_wifi=2 pcie_return=1";
	hakios_pcie_qcom_init();
	wait_worker_done();

	CHECK(hw.unclocked_pcie_accesses == 0u, "zero unclocked PARF/PHY accesses (%u)", hw.unclocked_pcie_accesses);
	CHECK(hw.pipe_voted_before_bcr, "PIPE clock voted on TCXO before PCIE0_BCR reset pulse");
	CHECK(hw.parf_slv_lo == 0u && hw.parf_slv_hi == 0x80000000u,
	    "PARF_SLV_ADDR_SPACE_SIZE_V2 = 0 / 0x80000000 (got %#x / %#x)", hw.parf_slv_lo, hw.parf_slv_hi);
	CHECK(hw.parf_sys_ctrl == 0u, "PARF_SYS_CTRL clean (no bogus bits: %#x)", hw.parf_sys_ctrl);
	CHECK(hw.phy_writes >= 199u, "replayed all 199 SM8850 QMP PHY writes (%u)", hw.phy_writes);
	CHECK(logged("Root Complex 17cb:0123"), "identified RC 17cb:0123: %s", log_text);
	CHECK(logged("WCN786x found: vid=0x17cb did=0x110e bar0=0x40400000 (size=0x200000)"),
	    "enumerated WCN786x 17cb:110e BAR0: %s", log_text);
	CHECK(hw.parf_bdf_sid[0x15] == 0x01000100u && (hw.parf_bdf_sid_cfg & 1u) == 0u,
	    "PARF BDF->SID programmed (slot 0x15=%#x cfg=%#x)", hw.parf_bdf_sid[0x15], hw.parf_bdf_sid_cfg);
	CHECK((hw.gpio_cfg[PCIE_QCOM_GPIO_WLAN_EN] & (1u << 12)) != 0u, "SM8850 EGPIO bit 12 preserved on WLAN_EN");
	CHECK((hw.gpio_cfg[PCIE_QCOM_GPIO_PERST] & (1u << 12)) != 0u, "SM8850 EGPIO bit 12 preserved on PERST");

	/* Post-teardown hardware state must be completely quiesced. */
	CHECK((hw.gpio_io[PCIE_QCOM_GPIO_PERST] & 2u) == 0u, "PERST# asserted LOW after power-down");
	CHECK((hw.gpio_io[PCIE_QCOM_GPIO_WLAN_EN] & 2u) == 0u, "WLAN_EN LOW after power-down");
	CHECK((hw.parf_ltssm & PARF_LTSSM_EN) == 0u, "LTSSM disabled after power-down");
	CHECK((hw.tcsr_clkref & 1u) == 0u, "TCSR RefClk gated after power-down");
	CHECK(hw.vote8 == 0u && hw.vote0 == 0u && hw.vote10 == 0u && hw.vote18 == 0u,
	    "all GCC APCS votes cleared after power-down");
	CHECK(hw.smmu_smr[0] == 0u, "SMMU SID 0x1401 slot cleared after power-down");
	CHECK(loader_return_calls == 1u, "pcie_return=1 invoked loader_return after power-down");

	/* Verify exact reverse RPMh rail disable order. */
	CHECK(hw.rpmh_on_count == 11u && hw.rpmh_off_count == 11u,
	    "all 11 voted rails enabled & disabled (%u / %u)", hw.rpmh_on_count, hw.rpmh_off_count);
	for (unsigned i = 0; i < hw.rpmh_on_count && i < hw.rpmh_off_count; i++) {
		uint32_t expected = hw.rpmh_on_order[hw.rpmh_on_count - 1u - i];

		CHECK(hw.rpmh_off_order[i] == expected,
		    "rail power-down[%u] = %#x (expected reverse %#x)", i, hw.rpmh_off_order[i], expected);
	}

	/* Verify strict power-down stage ordering. */
	i_ep = trace_index_of(EVT_EP_CMD_OFF);
	i_iatu = trace_index_of(EVT_IATU_OFF);
	i_ltssm = trace_index_of(EVT_LTSSM_OFF);
	i_perst = trace_index_of(EVT_PERST_LOW);
	i_wlan = trace_index_of(EVT_WLAN_EN_LOW);
	i_phy = trace_index_of(EVT_PHY_PD);
	i_tcsr = trace_index_of(EVT_TCSR_OFF);
	i_gcc = trace_index_of(EVT_GCC_OFF);
	i_rail_off = trace_index_of(EVT_RAIL_OFF);
	CHECK(i_ep >= 0 && i_ep < i_iatu && i_iatu < i_ltssm && i_ltssm < i_perst &&
	    i_perst < i_wlan && i_wlan < i_phy && i_phy < i_tcsr && i_tcsr < i_gcc && i_gcc < i_rail_off,
	    "power-down order: ep=%d iatu=%d ltssm=%d perst=%d wlan=%d phy=%d tcsr=%d gcc=%d rail=%d",
	    i_ep, i_iatu, i_ltssm, i_perst, i_wlan, i_phy, i_tcsr, i_gcc, i_rail_off);
}

/* ---- Scenario 5: Halted GCC Clock Aborts Before Any PARF/PHY MMIO ------------------------------ */

static void
clock_halt_prevents_bus_hang(void)
{
	hw_reset();
	hw.inject_slv_axi_stuck = true;
	boot_args = "pcie_wifi=2";
	hakios_pcie_qcom_init();
	wait_worker_done();

	CHECK(hw.unclocked_pcie_accesses == 0u, "zero PARF/PHY/DBI touches when clock halted (%u)", hw.unclocked_pcie_accesses);
	CHECK(hw.phy_writes == 0u, "zero PHY writes when clock halted (%u)", hw.phy_writes);
	CHECK(logged("stays halted"), "logged halted clock abort: %s", log_text);
	CHECK(hw.rpmh_on_count > 0u && hw.rpmh_off_count == hw.rpmh_on_count,
	    "rolled back all %u rails cleanly on clock-halt failure (off=%u)", hw.rpmh_on_count, hw.rpmh_off_count);
	CHECK((hw.gpio_io[PCIE_QCOM_GPIO_WLAN_EN] & 2u) == 0u, "WLAN_EN rolled back LOW");
	CHECK((hw.tcsr_clkref & 1u) == 0u, "TCSR RefClk rolled back OFF");
}

/* ---- Scenario 6: MHI / BHI / BHIE + IPCR/QMI + GICv3 ITS --------------------------------------- */

struct sim_mhi_dev {
	uint32_t regs[0x400 / 4];
	uint8_t *ctx_va;
	uint64_t ctx_pa;
	uint8_t *ipcr_va;
	uint64_t ipcr_pa;
	uint32_t ev0_idx;
	uint32_t ev1_idx;
	bool     inject_bhi_err;
	bool     inject_rddm;
	uint8_t  loopback_rx[256];
	uint32_t loopback_len;
	bool     loopback_pending;
};

static void
sim_push_event(struct sim_mhi_dev *d, uint32_t ring_idx, uint64_t ptr, uint32_t dw2, uint32_t dw3)
{
	uint32_t ev_off = MHI_MAX_CHANNELS * MHI_CTX_BYTES + ring_idx * MHI_CTX_BYTES;
	uint8_t *ec = d->ctx_va + ev_off;
	uint64_t base = get_le64(ec + 12);
	uint64_t len = get_le64(ec + 20);
	uint32_t elems = (uint32_t)(len / MHI_TRE_BYTES);
	uint32_t *idxp = ring_idx == 0u ? &d->ev0_idx : &d->ev1_idx;
	uint8_t *ring_va = d->ctx_va + (size_t)(base - d->ctx_pa);
	struct hakios_mhi_tre ev = { .ptr = ptr, .dword2 = dw2, .dword3 = dw3 };
	uint64_t new_rp;

	write_tre(ring_va, *idxp, &ev);
	*idxp = (*idxp + 1u) % elems;
	new_rp = base + (uint64_t)(*idxp) * MHI_TRE_BYTES;
	put_le64(ec + 28, new_rp);
}

static uint32_t
sim_mhi_rd32(void *ctx, uint32_t reg)
{
	struct sim_mhi_dev *d = (struct sim_mhi_dev *)ctx;

	return reg < sizeof(d->regs) ? d->regs[reg / 4u] : 0xffffffffu;
}

static void
sim_mhi_wr32(void *ctx, uint32_t reg, uint32_t val)
{
	struct sim_mhi_dev *d = (struct sim_mhi_dev *)ctx;
	uint32_t bhi = d->regs[MHI_REG_BHIOFF / 4u];
	uint32_t bhie = d->regs[MHI_REG_BHIEOFF / 4u];

	if (reg < sizeof(d->regs)) {
		d->regs[reg / 4u] = val;
	}
	/* BHI SBL doorbell */
	if (reg == bhi + BHI_REG_IMGTXDB) {
		if (d->inject_bhi_err) {
			d->regs[(bhi + BHI_REG_ERRCODE) / 4u] = 0xdead0001u;
			d->regs[(bhi + BHI_REG_STATUS) / 4u] = (MHI_BHI_XFER_ERROR << 30) | val;
		} else {
			d->regs[(bhi + BHI_REG_STATUS) / 4u] = (MHI_BHI_XFER_SUCCESS << 30) | val;
			d->regs[MHI_REG_STATUS / 4u] = MHI_STATUS_READY | ((uint32_t)MHI_STATE_READY << MHI_STATE_SHIFT);
		}
		return;
	}
	/* MHI_CTRL: host requests M0 -> transition to SBL */
	if (reg == MHI_REG_CTRL) {
		if ((val & MHI_CTRL_RESET) != 0u) {
			d->regs[MHI_REG_CTRL / 4u] &= ~MHI_CTRL_RESET;
			d->regs[MHI_REG_STATUS / 4u] = 0u;
		} else if (((val >> MHI_STATE_SHIFT) & MHI_STATE_MASK) == MHI_STATE_M0) {
			d->regs[MHI_REG_STATUS / 4u] = MHI_STATUS_READY | ((uint32_t)MHI_STATE_M0 << MHI_STATE_SHIFT);
			d->regs[(bhi + BHI_REG_EXECENV) / 4u] = d->inject_rddm ? MHI_EE_RDDM : MHI_EE_SBL;
		}
		return;
	}
	/* BHIE full image doorbell -> AMSS Mission Mode */
	if (reg == bhie + BHIE_REG_TXVECDB) {
		d->regs[(bhie + BHIE_REG_TXVECSTATUS) / 4u] = (MHI_BHI_XFER_SUCCESS << 30) | (val & MHI_BHI_SEQ_MASK);
		d->regs[(bhi + BHI_REG_EXECENV) / 4u] = MHI_EE_AMSS;
		return;
	}
	/* Command Ring doorbell (HIGH then LOW -> LOW commits) -> complete START_CHAN on Event Ring 0 */
	if (reg == MHI_REG_CRDB_LOWER && d->ctx_va != NULL) {
		sim_push_event(d, 0u, 0u, (MHI_EV_CC_SUCCESS << 24), MHI_TRE_TYPE(MHI_PKT_TYPE_CMD_COMP_EVENT));
		return;
	}
	/* IPCR TX channel 20 doorbell (HIGH then LOW -> LOW commits) -> echo payload back into RX ch 21 */
	if (reg == d->regs[MHI_REG_CHDBOFF / 4u] + 8u * MHI_CHAN_IPCR_OUT && d->ipcr_va != NULL) {
		struct hakios_mhi_tre tx_tre;
		uint32_t ring_stride = align_up_u32(MHI_IPCR_RING_ELEMENTS * MHI_TRE_BYTES, 4096u);
		uint8_t *tx_ring_va = d->ipcr_va;
		uint8_t *rx_ring_va = d->ipcr_va + ring_stride;
		struct hakios_mhi_tre rx_tre;
		uint32_t pkt_len;

		read_tre(tx_ring_va, 0u, &tx_tre);
		read_tre(rx_ring_va, 0u, &rx_tre);
		pkt_len = tx_tre.dword2 & 0xffffu;
		memcpy(d->ipcr_va + (size_t)(rx_tre.ptr - d->ipcr_pa),
		       d->ipcr_va + (size_t)(tx_tre.ptr - d->ipcr_pa), pkt_len);
		/* Post TX completion + RX completion on Event Ring 1 */
		sim_push_event(d, 1u, d->ipcr_pa, (MHI_EV_CC_EOT << 24) | pkt_len,
		    MHI_TRE_TYPE(MHI_PKT_TYPE_TX_EVENT) | (MHI_CHAN_IPCR_OUT << 24));
		sim_push_event(d, 1u, d->ipcr_pa + ring_stride, (MHI_EV_CC_EOT << 24) | pkt_len,
		    MHI_TRE_TYPE(MHI_PKT_TYPE_TX_EVENT) | (MHI_CHAN_IPCR_IN << 24));
	}
}

static void
sim_mhi_sleep(void *ctx __unused, uint32_t us __unused)
{
}

static void
mhi_bhi_bhie_and_ipcr(void)
{
	/* 1. BHIE scatter-gather table construction */
	uint64_t seg_pas[16];
	struct hakios_bhie_vec_entry table[16];
	uint32_t count;
	const uint32_t fw_sz = 7u * 1024u * 1024u + 12345u; /* 7 MiB + 12345 B -> 15 segments of 512 KiB */

	for (unsigned i = 0; i < 16u; i++) {
		seg_pas[i] = 0x90000000ULL + (uint64_t)i * MHI_BHIE_DEFAULT_SEG_SIZE;
	}
	count = hakios_mhi_bhie_build_table(table, 16u, seg_pas, 16u, fw_sz, MHI_BHIE_DEFAULT_SEG_SIZE);
	CHECK(count == 15u, "BHIE 15 segments for 7 MiB + 12345 B (got %u)", count);
	CHECK(table[0].addr == 0x90000000ULL && table[0].size == MHI_BHIE_DEFAULT_SEG_SIZE, "BHIE seg 0");
	CHECK(table[14].addr == seg_pas[14] && table[14].size == 12345ULL, "BHIE tail seg=%llu", (unsigned long long)table[14].size);
	CHECK(hakios_mhi_bhie_build_table(table, 14u, seg_pas, 16u, fw_sz, MHI_BHIE_DEFAULT_SEG_SIZE) == 0u,
	    "reject undersized BHIE table");
	seg_pas[3] = 0u;
	CHECK(hakios_mhi_bhie_build_table(table, 16u, seg_pas, 16u, fw_sz, MHI_BHIE_DEFAULT_SEG_SIZE) == 0u,
	    "reject zero segment PA");

	/* 1b. WCN786x Peach TME-supported FBC BHIE table (skips 512 KiB SBL in amss20.bin = 7319616 B) */
	{
		const uint32_t peach_amss_sz = 7319616u - MHI_BHI_SBL_MAX_SIZE; /* 6795328 B = 13 segs */

		for (unsigned i = 0; i < 16u; i++) {
			seg_pas[i] = 0xb9000000ULL + (uint64_t)i * MHI_BHIE_DEFAULT_SEG_SIZE;
		}
		count = hakios_mhi_bhie_build_table(table, 16u, &seg_pas[1], 13u, peach_amss_sz,
		    MHI_BHIE_DEFAULT_SEG_SIZE);
		CHECK(count == 13u, "Peach TME BHIE 13 segs after skipping 512 KiB SBL (got %u)", count);
		CHECK(table[0].addr == seg_pas[1] && table[0].size == MHI_BHIE_DEFAULT_SEG_SIZE,
		    "Peach TME BHIE seg 0 starts at seg_pas[1]");
		CHECK(table[12].addr == seg_pas[13] && table[12].size == 503872ULL,
		    "Peach TME BHIE tail seg=%llu", (unsigned long long)table[12].size);
	}

	/* 2. Peach v1 vs v2 firmware selection */
	{
		struct hakios_mhi_fw_names n1, n2;

		hakios_mhi_fw_names(0x00000100u, &n1);
		hakios_mhi_fw_names(0x00000200u, &n2);
		CHECK(strcmp(n1.amss, "amss.bin") == 0 && strcmp(n1.sbl_tmel, "tmel_peach_10.elf") == 0, "Peach v1 names");
		CHECK(strcmp(n2.amss, "amss20.bin") == 0 && strcmp(n2.sbl_tmel, "tmel_peach_20.elf") == 0, "Peach v2 names");
	}

	/* 3. Full MHI boot (PBL -> BHI SBL -> READY -> M0 -> BHIE -> MISSION_MODE) + IPCR send/recv */
	{
		struct sim_mhi_dev dev;
		struct hakios_mhi_ctx mhi;
		struct hakios_mhi_io io = { sim_mhi_rd32, sim_mhi_wr32, sim_mhi_sleep, &dev, sizeof(dev.regs) };
		uint32_t ctx_sz = hakios_mhi_context_area_size();
		uint32_t ipcr_sz = hakios_mhi_ipcr_area_size();
		uint8_t *ctx_mem = calloc(1, ctx_sz);
		uint8_t *ipcr_mem = calloc(1, ipcr_sz);
		static const uint8_t qmi_req[] = { 0x01, 0x02, 0x34, 0x00, 0xaa, 0xbb, 0xcc, 0xdd };
		uint8_t rx_buf[64] = { 0 };
		int sent, got;

		memset(&dev, 0, sizeof(dev));
		dev.regs[MHI_REG_REGLEN / 4u] = sizeof(dev.regs);
		dev.regs[MHI_REG_VER / 4u] = 0x01000000u;
		dev.regs[MHI_REG_CHDBOFF / 4u] = 0x100u;
		dev.regs[MHI_REG_ERDBOFF / 4u] = 0x180u;
		dev.regs[MHI_REG_BHIOFF / 4u] = 0x200u;
		dev.regs[MHI_REG_BHIEOFF / 4u] = 0x300u;
		dev.regs[MHI_TCSR_SOC_HW_VERSION / 4u] = 0x200u;
		dev.regs[(0x200u + BHI_REG_EXECENV) / 4u] = MHI_EE_PBL;
		dev.ctx_va = ctx_mem;
		dev.ctx_pa = 0x88000000ULL;
		dev.ipcr_va = ipcr_mem;
		dev.ipcr_pa = 0x89000000ULL;

		CHECK(hakios_mhi_open(&mhi, &io) == 0, "mhi_open ok");
		CHECK(hakios_mhi_init_contexts(&mhi, ctx_mem, dev.ctx_pa, ctx_sz), "mhi_init_contexts ok");
		CHECK(hakios_mhi_boot_run(&mhi, 0u, 0x90000000ULL, MHI_BHI_SBL_MAX_SIZE,
		    0x91000000ULL, 15u * (uint32_t)sizeof(struct hakios_bhie_vec_entry), 0x1234u, 200u),
		    "mhi_boot_run reached MISSION_MODE (phase=%s err=%s)",
		    hakios_mhi_phase_name(mhi.phase), hakios_mhi_err_name(mhi.error));
		CHECK(mhi.phase == MHI_PHASE_MISSION_MODE && mhi.ee == MHI_EE_AMSS, "MHI in AMSS MISSION_MODE");

		CHECK(hakios_mhi_ipcr_open(&mhi, ipcr_mem, dev.ipcr_pa, ipcr_sz, 100u), "IPCR ch 20/21 opened");
		{
			const uint8_t *cc20 = ctx_mem + MHI_CHAN_IPCR_OUT * MHI_CTX_BYTES;
			const uint8_t *cc21 = ctx_mem + MHI_CHAN_IPCR_IN * MHI_CTX_BYTES;

			CHECK(get_le32(cc20 + 0) == (MHI_CHSTATE_ENABLED | (2u << 8)) &&
			      get_le32(cc20 + 4) == MHI_CHTYPE_OUTBOUND && get_le32(cc20 + 8) == 1u,
			    "IPCR ch20 chan_ctxt matches mhi.ko layout (%#x/%#x/%#x)",
			    get_le32(cc20 + 0), get_le32(cc20 + 4), get_le32(cc20 + 8));
			CHECK(get_le32(cc21 + 0) == (MHI_CHSTATE_ENABLED | (2u << 8)) &&
			      get_le32(cc21 + 4) == MHI_CHTYPE_INBOUND && get_le32(cc21 + 8) == 1u,
			    "IPCR ch21 chan_ctxt matches mhi.ko layout (%#x/%#x/%#x)",
			    get_le32(cc21 + 0), get_le32(cc21 + 4), get_le32(cc21 + 8));
		}
		sent = hakios_mhi_ipcr_send(&mhi, qmi_req, (uint32_t)sizeof(qmi_req), 100u);
		CHECK(sent == (int)sizeof(qmi_req), "IPCR send returned %d", sent);
		got = hakios_mhi_ipcr_recv(&mhi, rx_buf, (uint32_t)sizeof(rx_buf), 100u);
		CHECK(got == (int)sizeof(qmi_req) && memcmp(rx_buf, qmi_req, sizeof(qmi_req)) == 0,
		    "IPCR recv round-trip matched (%d bytes)", got);
		CHECK(hakios_mhi_reset(&mhi, 20u), "clean MHI reset succeeded");

		/* BHI transfer error path */
		dev.inject_bhi_err = true;
		dev.regs[(0x200u + BHI_REG_EXECENV) / 4u] = MHI_EE_PBL;
		CHECK(hakios_mhi_open(&mhi, &io) == 0 && hakios_mhi_init_contexts(&mhi, ctx_mem, dev.ctx_pa, ctx_sz), "reopen");
		CHECK(!hakios_mhi_boot_run(&mhi, 0u, 0x90000000ULL, 4096u, 0x91000000ULL, 16u, 1u, 50u),
		    "BHI error fails boot");
		CHECK(mhi.error == MHI_ERR_BHI_XFER && mhi.errcode == 0xdead0001u,
		    "captured BHI error=%s code=%#x", hakios_mhi_err_name(mhi.error), mhi.errcode);

		free(ctx_mem);
		free(ipcr_mem);
	}

	/* 4. GICv3 ITS MSI command plan for SM8850 PCIe0 EP DeviceID 0x1401 */
	{
		struct hakios_gic_its_msi_plan plan;

		CHECK(hakios_gic_its_build_msi_plan(PCIE_QCOM_GIC_ITS_PHYS, PCIE_QCOM_SID_EP,
		    0x8a000000ULL, 0x17080000ULL, 0u, GITS_LPI_BASE_DEFAULT, 32u, &plan),
		    "build 32-vector GICv3 ITS plan");
		CHECK(plan.translater_pa == 0x17050040ULL, "GITS_TRANSLATER == 0x17050040 (%#llx)",
		    (unsigned long long)plan.translater_pa);
		CHECK(plan.cmd_count == 36u, "MAPC + MAPD + 32*MAPTI + INVALL + SYNC = 36 (%u)", plan.cmd_count);
		CHECK((plan.cmds[0].dw[0] & 0xffu) == GITS_CMD_MAPC, "cmd[0] MAPC");
		CHECK((plan.cmds[1].dw[0] & 0xffu) == GITS_CMD_MAPD && (plan.cmds[1].dw[0] >> 32) == 0x1401u &&
		    plan.cmds[1].dw[1] == 4u, "cmd[1] MAPD dev=0x1401 size_bits=4 (32 events)");
		CHECK((plan.cmds[2].dw[0] & 0xffu) == GITS_CMD_MAPTI && (plan.cmds[2].dw[1] >> 32) == 8192u,
		    "cmd[2] MAPTI ev0 -> LPI 8192");
		CHECK((plan.cmds[33].dw[0] & 0xffu) == GITS_CMD_MAPTI && (plan.cmds[33].dw[1] & 0xffffffffu) == 31u &&
		    (plan.cmds[33].dw[1] >> 32) == 8223u, "cmd[33] MAPTI ev31 -> LPI 8223");
		CHECK((plan.cmds[34].dw[0] & 0xffu) == GITS_CMD_INVALL, "cmd[34] INVALL");
		CHECK((plan.cmds[35].dw[0] & 0xffu) == GITS_CMD_SYNC, "cmd[35] SYNC");
		CHECK(!hakios_gic_its_build_msi_plan(PCIE_QCOM_GIC_ITS_PHYS, PCIE_QCOM_SID_EP,
		    0x8a000001ULL, 0x17080000ULL, 0u, GITS_LPI_BASE_DEFAULT, 32u, &plan),
		    "reject unaligned ITT PA");
	}
}

/* ---- Scenario 7: SM8850 Vendor 64-bit dm_core (0x04_0000_0000) / iATU (0x04_1000_0000) Fallback - */

static void
dbi64_vendor_window_fallback(void)
{
	hw_reset();
	hw.vendor_dbi64_only = true;
	boot_args = "pcie_wifi=2 pcie_return=1";
	hakios_pcie_qcom_init();
	wait_worker_done();

	CHECK(hw.unclocked_pcie_accesses == 0u, "zero unclocked accesses (%u)", hw.unclocked_pcie_accesses);
	CHECK(hw.parf_dbi_hi == 4u && hw.parf_dbi_lo == 0u, "reprogrammed PARF DBI to 0x400000000 (%#x:%#x)",
	    hw.parf_dbi_hi, hw.parf_dbi_lo);
	CHECK(hw.parf_atu_hi == 4u && hw.parf_atu_lo == 0x10000000u, "reprogrammed PARF ATU to 0x410000000 (%#x:%#x)",
	    hw.parf_atu_hi, hw.parf_atu_lo);
	CHECK(logged("DBI32=0xffffffff -> probed vendor DBI64(0x400000000)=0x12317cb"), "logged DBI64 fallback: %s", log_text);
	CHECK(logged("Root Complex 17cb:0123"), "identified RC 17cb:0123 over DBI64");
	CHECK(logged("WCN786x found: vid=0x17cb did=0x110e bar0=0x40400000 (size=0x200000)"),
	    "enumerated WCN786x 17cb:110e + 32-bit BAR0 over DBI64/ATU64");
	CHECK(hw.rpmh_on_count == 11u && hw.rpmh_off_count == 11u, "clean reverse power-down after DBI64");
	CHECK(loader_return_calls == 1u, "loader_return called once");
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "iatu_and_sid_math", iatu_and_sid_math },
		{ "pci_config_and_bar_sizing", pci_config_and_bar_sizing },
		{ "survey_readonly_zero_writes", survey_readonly_zero_writes },
		{ "bringup_and_clean_powerdown", bringup_and_clean_powerdown },
		{ "clock_halt_prevents_bus_hang", clock_halt_prevents_bus_hang },
		{ "mhi_bhi_bhie_and_ipcr", mhi_bhi_bhie_and_ipcr },
		{ "dbi64_vendor_window_fallback", dbi64_vendor_window_fallback },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			fprintf(stderr, "%-32s %s\n", argv[1], failures ? "FAILED" : "ok");
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
