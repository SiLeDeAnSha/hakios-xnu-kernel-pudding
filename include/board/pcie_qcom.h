/*
 * SM8850 (Kaanapali / Xiaomi 17 "pudding") PCIe0 Root Complex + WCN786x (Peach, 17cb:110e) bring-up.
 *
 * All SM8850 register offsets and hardware constants are verified against Xiaomi 17 phone.dts,
 * upstream Linux gcc-kaanapali.c, tcsrcc-kaanapali.c, pcie-qcom.c, and phy-qcom-qmp-pcie.c.
 *
 * Pure data structures and math helpers declared here have no XNU-only dependencies so host unit
 * tests (workbench/pcie_mhi_test.c) can validate iATU math, PCI config/BAR parsing, and BDF->SID
 * CRC-8 encoding directly.
 */
#ifndef _SYS_BOARD_PCIE_QCOM_H
#define _SYS_BOARD_PCIE_QCOM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- SM8850 (pudding) Physical MMIO Map (phone.dts & kaanapali.dtsi) --------------------------- */

#define PCIE_QCOM_GCC_PHYS              0x00100000ULL
#define PCIE_QCOM_GCC_SIZE              0x00200000ULL
#define PCIE_QCOM_TLMM_PHYS             0x0f100000ULL
#define PCIE_QCOM_TLMM_SIZE             0x00100000ULL
#define PCIE_QCOM_PARF_PHYS             0x01c00000ULL
#define PCIE_QCOM_PARF_SIZE             0x00003000ULL
#define PCIE_QCOM_PHY_PHYS              0x01c06000ULL
#define PCIE_QCOM_PHY_SIZE              0x00002000ULL
#define PCIE_QCOM_SM_PHYS               0x01d07000ULL
#define PCIE_QCOM_SM_SIZE               0x00007000ULL
#define PCIE_QCOM_TCSR_CLKREF_PAGE      0x01fd5000ULL
#define PCIE_QCOM_TCSR_CLKREF_OFF       0x00000044u     /* 0x01fd5044: BIT(0) = tcsr_pcie_0_clkref_en */
#define PCIE_QCOM_APPS_SMMU_PHYS        0x15000000ULL
#define PCIE_QCOM_APPS_SMMU_SIZE        0x00100000ULL
#define PCIE_QCOM_GIC_ITS_PHYS          0x17040000ULL
#define PCIE_QCOM_GIC_ITS_SIZE          0x00020000ULL

/*
 * DBI / ELBI / ATU / Config / 32-bit MEM layout programmed via PARF_DBI_BASE / PARF_ATU_BASE.
 * Matches mainline kaanapali.dtsi (< 4 GB clean layout). Vendor Android DT places dm_core at
 * 0x04_0000_0000 and iatu at 0x04_1000_0000 (documented below for reference).
 */
#define PCIE_QCOM_DBI_PHYS              0x40000000ULL
#define PCIE_QCOM_DBI_SIZE              0x00001000ULL
#define PCIE_QCOM_ELBI_OFF              0x00000f20u
#define PCIE_QCOM_ATU_PHYS              0x40001000ULL
#define PCIE_QCOM_ATU_SIZE              0x00001000ULL
#define PCIE_QCOM_CFG0_PHYS             0x40100000ULL
#define PCIE_QCOM_CFG0_SIZE             0x00100000ULL
#define PCIE_QCOM_IO_PHYS               0x40200000ULL
#define PCIE_QCOM_IO_SIZE               0x00100000ULL
#define PCIE_QCOM_MEM_PHYS              0x40300000ULL
#define PCIE_QCOM_MEM_SIZE              0x03d00000ULL   /* 61 MiB: 0x40300000..0x43ffffff */

#define PCIE_QCOM_VENDOR_DBI_PHYS       0x0400000000ULL
#define PCIE_QCOM_VENDOR_ELBI_PHYS      0x0400000f20ULL
#define PCIE_QCOM_VENDOR_ATU_PHYS       0x0410000000ULL

/* ---- SM8850 SMMU Stream IDs & TLMM GPIOs ------------------------------------------------------- */

#define PCIE_QCOM_SID_BASE              0x1400u
#define PCIE_QCOM_SID_RC                0x1400u
#define PCIE_QCOM_SID_EP                0x1401u
#define PCIE_QCOM_BDF_RC                0x0000u
#define PCIE_QCOM_BDF_EP                0x0100u

#define PCIE_QCOM_GPIO_WLAN_EN          16u
#define PCIE_QCOM_GPIO_SW_CTRL          18u
#define PCIE_QCOM_GPIO_WLAN_SW_CTRL     19u
#define PCIE_QCOM_GPIO_PERST            102u
#define PCIE_QCOM_GPIO_CLKREQ           103u
#define PCIE_QCOM_GPIO_WAKE             104u
#define PCIE_QCOM_GPIO_HOST_SOL         204u
#define PCIE_QCOM_GPIO_DEV_SOL          205u

/* ---- Verified PCI Vendor / Device IDs (Xiaomi 17 runtime) -------------------------------------- */

#define PCIE_VENDOR_QCOM                0x17cbu
#define PCIE_DEVICE_SM8850_RC           0x0123u
#define PCIE_DEVICE_WCN786X_PEACH       0x110eu

/* ---- SM8850 GCC PCIe0 Offsets (gcc-kaanapali.c) ------------------------------------------------ */

#define GCC_SM8850_APCS_VOTE0           0x52000u        /* aggre_noc(12), ddrss_qtb(19), cfg_noc(20), phy_rchng(22) */
#define GCC_SM8850_APCS_VOTE8           0x52008u        /* slv_axi(0), mstr_axi(1), cfg_ahb(2), aux(3), pipe(4), q2a(5), sf(6) */
#define GCC_SM8850_APCS_VOTE10          0x52010u        /* qmip_pcie_ahb(19) */
#define GCC_SM8850_APCS_VOTE18          0x52018u        /* pcie_0_phy_aux(31) */
#define GCC_SM8850_GDSC_COLLAPSE        0x5214cu        /* BIT(0)=pcie_0_gdsc, BIT(2)=pcie_0_phy_gdsc */

#define GCC_SM8850_PCIE0_BCR            0x6b000u
#define GCC_SM8850_PCIE0_GDSC           0x6b004u
#define GCC_SM8850_PCIE0_QMIP_AHB_CBCR  0x6b018u
#define GCC_SM8850_PCIE0_SLV_Q2A_CBCR   0x6b01cu
#define GCC_SM8850_PCIE0_SLV_AXI_CBCR   0x6b020u
#define GCC_SM8850_PCIE0_MSTR_AXI_CBCR  0x6b030u
#define GCC_SM8850_PCIE0_CFG_AHB_CBCR   0x6b040u
#define GCC_SM8850_PCIE0_AUX_CBCR       0x6b044u
#define GCC_SM8850_PCIE0_PHY_AUX_CBCR   0x6b054u        /* new separate branch on SM8850 */
#define GCC_SM8850_PCIE0_PIPE_CBCR      0x6b064u        /* shifted from 0x6b054 on SM8750 */
#define GCC_SM8850_PCIE0_PHY_RCHNG_CBCR 0x6b074u        /* shifted from 0x6b064 on SM8750 */
#define GCC_SM8850_PCIE0_RCHNG_RCG      0x6b078u        /* CMD +0, CFG +4 */
#define GCC_SM8850_PCIE0_PIPE_MUX       0x6b090u        /* 0=PHY pipe, 2=bi_tcxo */
#define GCC_SM8850_PCIE0_AUX_RCG        0x6b094u        /* CMD +0, CFG +4 */
#define GCC_SM8850_PCIE0_PHY_AUX_RCG    0x6b0acu        /* CMD +0, CFG +4 */

#define GCC_SM8850_CFG_NOC_ANOC_CBCR    0x10050u
#define GCC_SM8850_CNOC_PCIE_SF_CBCR    0x10058u
#define GCC_SM8850_AGGRE_NOC_PCIE_CBCR  0x10068u
#define GCC_SM8850_DDRSS_PCIE_QTB_CBCR  0x1007cu

#define GCC_SM8850_PCIE0_PHY_GDSC       0x6c000u
#define GCC_SM8850_PCIE0_LINK_DOWN_BCR  0x6c014u
#define GCC_SM8850_PCIE0_PHY_BCR        0x6c01cu
#define GCC_SM8850_PCIE0_NOCSR_PHY_BCR  0x6c020u
#define GCC_SM8850_PCIE0_PHY_COM_BCR    0x6c028u

#define GCC_VOTE0_PCIE0_MASK            ((1u << 12) | (1u << 19) | (1u << 20) | (1u << 22))
#define GCC_VOTE8_PCIE0_PRE_PIPE_MASK   ((1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 5) | (1u << 6))
#define GCC_VOTE8_PCIE0_PIPE_BIT        (1u << 4)
#define GCC_VOTE10_PCIE0_MASK           (1u << 19)
#define GCC_VOTE18_PCIE0_MASK           (1u << 31)
#define GCC_GDSC_PWR_ON                 (1u << 31)
#define GCC_GDSC_SW_COLLAPSE            (1u << 0)
#define GCC_CBCR_CLK_OFF                (1u << 31)

/* ---- PARF / DWC / iATU / QMP v4.5 PHY Offsets -------------------------------------------------- */

#define PARF_SYS_CTRL                   0x0000u
#define PARF_PM_CTRL                    0x0020u
#define PARF_PHY_CTRL                   0x0040u
#define PARF_MHI_CLOCK_RESET_CTRL       0x0174u
#define PARF_AXI_MSTR_WR_ADDR_HALT_V2   0x01a8u
#define PARF_Q2A_FLUSH                  0x01acu
#define PARF_LTSSM                      0x01b0u         /* BIT(8) = LTSSM_EN, [5:0] = LTSSM state (0x11 = L0) */
#define PARF_DBI_BASE_ADDR              0x0350u
#define PARF_DBI_BASE_ADDR_HI           0x0354u
#define PARF_SLV_ADDR_SPACE_SIZE        0x0358u
#define PARF_SLV_ADDR_SPACE_SIZE_HI     0x035cu
#define PARF_ATU_BASE_ADDR              0x0634u
#define PARF_ATU_BASE_ADDR_HI           0x0638u
#define PARF_DEVICE_TYPE                0x1000u         /* 0x4 = Root Complex */
#define PARF_BDF_TO_SID_TABLE_N(i)      (0x2000u + 4u * (uint32_t)(i))
#define PARF_BDF_TO_SID_CFG             0x2c00u         /* BIT(0) = bypass (clear to enable LUT) */
#define PARF_CLKREQ_OVERRIDE            0x2c48u

#define PARF_LTSSM_EN                   (1u << 8)
#define PARF_LTSSM_STATE_MASK           0x3fu
#define PARF_LTSSM_L0                   0x11u
#define PARF_DEVICE_TYPE_RC             0x4u

/* QMP Gen3x2 v4.5 (0x4b0) PCS registers (phone.dts: PCS base +0x1000) */
#define QPHY_SM8850_PCS_SW_RESET        0x1400u
#define QPHY_SM8850_PCS_STATUS          0x1414u         /* BIT(7) = PHYSTATUS (0 = PHY ready) */
#define QPHY_SM8850_PCS_STATUS_ALT      0x0414u         /* diagnostic mirror logged on bring-up */
#define QPHY_SM8850_PCS_POWER_DOWN      0x1440u
#define QPHY_SM8850_PCS_START_CTRL      0x1444u
#define QPHY_SM8850_PCS_PHYSTATUS_BIT   (1u << 7)

/* Synopsys DesignWare DBI Root Port registers */
#define DBI_VENDOR_DEVICE_ID            0x000u
#define DBI_COMMAND                     0x004u
#define DBI_CLASS_REV                   0x008u
#define DBI_HEADER_TYPE                 0x00cu
#define DBI_BAR0_LO                     0x010u
#define DBI_BAR0_HI                     0x014u
#define DBI_BUS_NUMBERS                 0x018u
#define DBI_MEM_BASE_LIMIT              0x020u
#define DBI_CAP_PTR                     0x034u
#define DBI_LINK_CAP                    0x07cu
#define DBI_LINK_CTL_STS                0x080u
#define DBI_DEV_CTL2                    0x098u
#define DBI_LINK_CTL2                   0x0a0u
#define DBI_PORT_LINK_CTRL              0x710u
#define DBI_PORT_DEBUG0                 0x728u          /* [5:0] = LTSSM state (0x11 = L0) */
#define DBI_PORT_DEBUG1                 0x72cu          /* BIT(4) = XMLH link up */
#define DBI_LINK_WIDTH_SPEED_CTRL       0x80cu
#define DBI_MISC_CONTROL_1              0x8bcu          /* BIT(0) = DBI_RO_WR_EN */

#define PCI_CMD_IO                      (1u << 0)
#define PCI_CMD_MEM                     (1u << 1)
#define PCI_CMD_BUS_MASTER              (1u << 2)
#define PCI_CAP_ID_MSI                  0x05u
#define PCI_CAP_ID_EXP                  0x10u

/* Unrolled DWC iATU outbound region N register offsets */
#define IATU_OUTBOUND_BASE(n)           ((uint32_t)(n) * 0x200u)
#define IATU_REGION_CTRL1               0x00u
#define IATU_REGION_CTRL2               0x04u
#define IATU_LWR_BASE_ADDR              0x08u
#define IATU_UPPER_BASE_ADDR            0x0cu
#define IATU_LIMIT_ADDR                 0x10u
#define IATU_LWR_TARGET_ADDR            0x14u
#define IATU_UPPER_TARGET_ADDR          0x18u
#define IATU_UPPER_LIMIT_ADDR           0x20u

#define IATU_TYPE_MEM                   0x0u
#define IATU_TYPE_IO                    0x2u
#define IATU_TYPE_CFG0                  0x4u
#define IATU_TYPE_CFG1                  0x5u
#define IATU_CTRL2_ENABLE               (1u << 31)

/* ---- Pure Data Structures & Testable Helpers --------------------------------------------------- */

struct pcie_iatu_region {
	uint32_t region;
	uint32_t ctrl1;
	uint32_t ctrl2;
	uint32_t lwr_base;
	uint32_t upper_base;
	uint32_t lwr_limit;
	uint32_t upper_limit;
	uint32_t lwr_target;
	uint32_t upper_target;
};

struct pcie_pci_ident {
	uint16_t vendor_id;
	uint16_t device_id;
	uint16_t command;
	uint16_t status;
	uint8_t  rev_id;
	uint8_t  prog_if;
	uint8_t  subclass;
	uint8_t  base_class;
	uint8_t  header_type;
	uint8_t  cap_ptr;
};

struct pcie_bar_layout {
	uint64_t phys_base;
	uint64_t size;
	bool     is_64bit;
	bool     prefetchable;
};

struct pcie_qcom_endpoint {
	bool     link_up;
	bool     bar0_mapped;
	uint16_t rc_vendor_id;
	uint16_t rc_device_id;
	uint16_t ep_vendor_id;
	uint16_t ep_device_id;
	uint8_t  link_speed;            /* 1=Gen1, 2=Gen2, 3=Gen3 */
	uint8_t  link_width;            /* 1=x1, 2=x2 */
	uint16_t smmu_sid;
	uint64_t bar0_phys;
	uint64_t bar0_size;
	uintptr_t bar0_va;
	uintptr_t cfg0_va;
	uint32_t soc_hw_version;
};

/*
 * CRC-8 (polynomial 0x07, init 0x00) over big-endian 16-bit BDF, matching Linux
 * pcie-qcom.c qcom_pcie_config_sid_1_9_0(): BDF 0x0000 -> 0x00, BDF 0x0100 -> 0x15.
 */
uint8_t pcie_qcom_bdf_crc8(uint16_t bdf);

/* Encode a PARF_BDF_TO_SID_TABLE_N entry: (bdf << 16) | ((sid - sid_base) << 8). */
bool pcie_qcom_bdf_to_sid_entry(uint16_t bdf, uint16_t sid, uint16_t sid_base,
    uint8_t *slot_out, uint32_t *entry_out);

/* Compute iATU outbound CFG0 or MEM region register values; returns false on invalid/overflow args. */
bool pcie_qcom_compute_iatu_cfg0(uint32_t region, uint64_t cpu_base, uint64_t size,
    uint8_t bus, uint8_t dev, uint8_t func, struct pcie_iatu_region *out);
bool pcie_qcom_compute_iatu_mem(uint32_t region, uint64_t cpu_base, uint64_t pci_target,
    uint64_t size, struct pcie_iatu_region *out);

/* Parse standard 64-byte PCI Type 0/1 config header from 16 little-endian 32-bit words. */
bool pcie_qcom_parse_config_header(const uint32_t cfg_dwords[16], struct pcie_pci_ident *out);

/* Decode BAR0 size from readback mask (after writing 0xffffffff) and place inside [win_base, win_base+win_size). */
bool pcie_qcom_size_bar(uint32_t raw_bar0, uint32_t mask_lo, uint32_t mask_hi,
    uint64_t win_base, uint64_t win_size, struct pcie_bar_layout *out);

/* Compute Root Port MEM Base/Limit register (DBI + 0x20) for [base, base + size - 1]. */
bool pcie_qcom_rp_mem_base_limit(uint64_t base, uint64_t size, uint32_t *reg_out);

/* ---- Kernel Driver Lifecycle ------------------------------------------------------------------- */

void hakios_pcie_qcom_init(void);
void hakios_pcie_qcom_quiesce(void);
bool hakios_pcie_qcom_get_endpoint(struct pcie_qcom_endpoint *out);

#endif /* _SYS_BOARD_PCIE_QCOM_H */
