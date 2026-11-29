/*
 * SM8850 (Kaanapali / Xiaomi 17 "pudding") PCIe0 Root Complex + WCN786x (Peach, 17cb:110e) driver.
 *
 * Implements Phase P5 Milestones M5.1 & M5.2 with safe stepped bring-up and guaranteed clean
 * power-down / quiesce on exit, failure, or panic:
 *
 *   pcie_wifi=1   pure read-only survey: GCC PCIe0 GDSCs/votes/CBCRs/RCGs, TCSR RefClk gate,
 *                 TLMM GPIOs (16/18/19/102/103/104 incl. SM8850 EGPIO bits), RPMh cmd_db lookup
 *                 for all WCN786x rails (L2G_E0, L3G_E0, S1J_E1, S2J_E1, S7F_E0, S8F_E0, L6K_E1,
 *                 L3K_E1, C1A_E0) + PHY analog rails, APPS SMMU SID 0x1400/0x1401, GICv3 ITS
 *                 capability probe. Never touches PARF/PHY/DBI unless GCC clocks are unhalted.
 *                 Zero hardware writes.
 *   pcie_wifi=2   full link bring-up & enumeration: power WCN786x rails + RF clock via RPMh,
 *                 drive WLAN_EN (GPIO 16) + PERST# (GPIO 102) preserving EGPIO bits [12:11],
 *                 enable SM8850 GCC PCIe0 GDSCs/RCGs/votes + TCSR 100 MHz RefClk, verify CBCR
 *                 halt bits clear before any PARF/PHY/DBI MMIO, replay exact 199-triplet SM8850
 *                 QMP Gen3x2 v4.5 (0x4b0) PHY table from phone.dts, switch PIPE mux to PHY,
 *                 wait PHYSTATUS (0x1414 BIT(7) == 0), configure DWC RC (17cb:0123), train LTSSM
 *                 to L0, program PARF BDF->SID LUT (0x0100 -> slot 0x15 -> SID 0x1401) + SMMU
 *                 bypass, configure iATU CFG0/MEM windows, enumerate WCN786x EP (17cb:110e) and
 *                 2 MiB 64-bit BAR0, read MHI/BHI/TCSR_SOC_HW_VERSION, then cleanly power down
 *                 (unless pcie_keep=1).
 *   pcie_wifi=3   all of pcie_wifi=2 plus MHI/BHI/BHIE firmware upload (tmel_peach_20.elf /
 *                 amss20.bin from ramdisk image into low-DMA < 4 GB), polling-mode MISSION_MODE
 *                 wait, and MHI IPCR/QMI channel 20/21 open + probe.
 *
 *   pcie_gen=1..3 optional link speed cap (default 0 = Gen3 hardware max)
 *   pcie_keep=1   keep link & endpoint powered after pcie_wifi=2..3 (quiesce still powers down)
 *   pcie_return=1 after one-shot pcie_wifi=1..3 (and clean power-down), return cleanly to loader.
 *
 * Hard safety rules:
 *   - Every poll is strictly bounded by a finite timeout.
 *   - Never read or write PARF/PHY/DBI/ATU while required GCC CBCR CLK_OFF bits are set.
 *   - Every power-on step records state so rollback and hakios_pcie_qcom_quiesce() undo only
 *     what this driver enabled, in strict reverse order.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/board/mhi_bhi.h>
#include <sys/board/pcie_qcom.h>
#include <sys/systm.h>

#include "board.h"
#include "cmd_db.h"
#include "kernel.h"
#include "log.h"

static uint32_t pcie_level;
static uint32_t pcie_return_after;
static uint32_t pcie_keep;
static uint32_t pcie_gen_cap;
static bool pcie_leaving;
static bool pcie_active;

HAKIOS_DEFINE_SAY(!pcie_leaving && ml_get_interrupts_enabled())

#define HAKIOS_MMIO_SYNC 1
#include "mmio.h"
#include "smmu.h"
#include "time.h"

/* RPMh polling helper must spin, never sleep, during panic/quiesce. */
static void
pcie_wait_us(uint32_t us)
{
	if (__atomic_load_n(&pcie_leaving, __ATOMIC_RELAXED) || !ml_get_interrupts_enabled()) {
		spin_us(us);
	} else {
		sleep_us(us);
	}
}

static void
pcie_wait_ms(uint32_t ms)
{
	if (__atomic_load_n(&pcie_leaving, __ATOMIC_RELAXED) || !ml_get_interrupts_enabled()) {
		spin_us(ms * 1000u);
	} else {
		sleep_ms(ms);
	}
}

#define sleep_us pcie_wait_us
#include "rpmh.h"
#undef sleep_us

extern void hakios_rpmh_lock(void);
extern void hakios_rpmh_unlock(void);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

/* ---- Pure Testable Math & Config Parsing Helpers ----------------------------------------------- */

uint8_t
pcie_qcom_bdf_crc8(uint16_t bdf)
{
	uint8_t bytes[2] = { (uint8_t)(bdf >> 8), (uint8_t)(bdf & 0xffu) };
	uint8_t crc = 0u;

	for (unsigned i = 0; i < 2u; i++) {
		crc ^= bytes[i];
		for (unsigned bit = 0; bit < 8u; bit++) {
			if (crc & 0x80u) {
				crc = (uint8_t)((crc << 1) ^ 0x07u);
			} else {
				crc = (uint8_t)(crc << 1);
			}
		}
	}
	return crc;
}

bool
pcie_qcom_bdf_to_sid_entry(uint16_t bdf, uint16_t sid, uint16_t sid_base,
    uint8_t *slot_out, uint32_t *entry_out)
{
	uint32_t offset;

	if (slot_out == NULL || entry_out == NULL || sid < sid_base) {
		return false;
	}
	offset = (uint32_t)(sid - sid_base);
	if (offset > 0xffu) {
		return false;
	}
	*slot_out = pcie_qcom_bdf_crc8(bdf);
	*entry_out = ((uint32_t)bdf << 16) | (offset << 8);
	return true;
}

bool
pcie_qcom_compute_iatu_cfg0(uint32_t region, uint64_t cpu_base, uint64_t size,
    uint8_t bus, uint8_t dev, uint8_t func, struct pcie_iatu_region *out)
{
	uint64_t limit, target;

	if (out == NULL || size == 0u || (cpu_base & 0xfffu) != 0u || dev >= 32u || func >= 8u) {
		return false;
	}
	if (size - 1u > UINT64_MAX - cpu_base) {
		return false;
	}
	limit = cpu_base + size - 1u;
	target = ((uint64_t)bus << 24) | ((uint64_t)dev << 19) | ((uint64_t)func << 16);

	out->region = region;
	out->ctrl1 = IATU_TYPE_CFG0;
	out->ctrl2 = IATU_CTRL2_ENABLE;
	out->lwr_base = (uint32_t)cpu_base;
	out->upper_base = (uint32_t)(cpu_base >> 32);
	out->lwr_limit = (uint32_t)limit;
	out->upper_limit = (uint32_t)(limit >> 32);
	out->lwr_target = (uint32_t)target;
	out->upper_target = 0u;
	return true;
}

bool
pcie_qcom_compute_iatu_mem(uint32_t region, uint64_t cpu_base, uint64_t pci_target,
    uint64_t size, struct pcie_iatu_region *out)
{
	uint64_t limit;

	if (out == NULL || size == 0u || (cpu_base & 0xfffu) != 0u || (pci_target & 0xfffu) != 0u) {
		return false;
	}
	if (size - 1u > UINT64_MAX - cpu_base || size - 1u > UINT64_MAX - pci_target) {
		return false;
	}
	limit = cpu_base + size - 1u;

	out->region = region;
	out->ctrl1 = IATU_TYPE_MEM;
	out->ctrl2 = IATU_CTRL2_ENABLE;
	out->lwr_base = (uint32_t)cpu_base;
	out->upper_base = (uint32_t)(cpu_base >> 32);
	out->lwr_limit = (uint32_t)limit;
	out->upper_limit = (uint32_t)(limit >> 32);
	out->lwr_target = (uint32_t)pci_target;
	out->upper_target = (uint32_t)(pci_target >> 32);
	return true;
}

bool
pcie_qcom_parse_config_header(const uint32_t cfg_dwords[16], struct pcie_pci_ident *out)
{
	uint32_t id, cmdsts, class_rev, hdr;

	if (cfg_dwords == NULL || out == NULL) {
		return false;
	}
	id = cfg_dwords[0];
	if (id == 0u || id == 0xffffffffu) {
		return false;
	}
	cmdsts = cfg_dwords[1];
	class_rev = cfg_dwords[2];
	hdr = cfg_dwords[3];

	out->vendor_id = (uint16_t)(id & 0xffffu);
	out->device_id = (uint16_t)(id >> 16);
	out->command = (uint16_t)(cmdsts & 0xffffu);
	out->status = (uint16_t)(cmdsts >> 16);
	out->rev_id = (uint8_t)(class_rev & 0xffu);
	out->prog_if = (uint8_t)((class_rev >> 8) & 0xffu);
	out->subclass = (uint8_t)((class_rev >> 16) & 0xffu);
	out->base_class = (uint8_t)((class_rev >> 24) & 0xffu);
	out->header_type = (uint8_t)((hdr >> 16) & 0x7fu);
	out->cap_ptr = (uint8_t)(cfg_dwords[13] & 0xfcu);
	return out->vendor_id != 0xffffu && out->vendor_id != 0x0000u;
}

bool
pcie_qcom_size_bar(uint32_t raw_bar0, uint32_t mask_lo, uint32_t mask_hi,
    uint64_t win_base, uint64_t win_size, struct pcie_bar_layout *out)
{
	bool is_64;
	uint64_t mask, size, aligned;

	if (out == NULL || win_size == 0u) {
		return false;
	}
	/* Reject I/O BAR (bit 0 == 1) and all-ones / zero mask. */
	if ((raw_bar0 & 1u) != 0u || mask_lo == 0u || mask_lo == 0xffffffffu) {
		return false;
	}
	is_64 = ((raw_bar0 >> 1) & 3u) == 2u;
	if (is_64) {
		mask = ((uint64_t)mask_hi << 32) | (uint64_t)(mask_lo & ~0xfu);
	} else {
		mask = 0xffffffff00000000ULL | (uint64_t)(mask_lo & ~0xfu);
	}
	size = ~mask + 1ULL;
	/* Size must be a non-zero power of two within [4 KiB, win_size]. */
	if (size < 4096ULL || size > win_size || (size & (size - 1ULL)) != 0ULL) {
		return false;
	}
	aligned = (win_base + size - 1ULL) & ~(size - 1ULL);
	if (aligned < win_base || aligned - win_base > win_size - size) {
		return false;
	}

	out->phys_base = aligned;
	out->size = size;
	out->is_64bit = is_64;
	out->prefetchable = (raw_bar0 & (1u << 3)) != 0u;
	return true;
}

bool
pcie_qcom_rp_mem_base_limit(uint64_t base, uint64_t size, uint32_t *reg_out)
{
	uint64_t limit;

	if (reg_out == NULL || size == 0u || base > 0xffffffffULL || size - 1ULL > 0xffffffffULL - base) {
		return false;
	}
	limit = base + size - 1ULL;
	*reg_out = (uint32_t)(((base >> 16) & 0xfff0u) | ((uint32_t)limit & 0xfff00000u));
	return true;
}

/* ---- SM8850 (pudding) QMP Gen3x2 v4.5 (0x4b0) PHY Init Table (phone.dts L27345) ---------------- */

struct pcie_phy_reg {
	uint16_t off;
	uint8_t  val;
	uint8_t  delay_us;
};

static const struct pcie_phy_reg sm8850_qmp_phy_seq[] = {
	{ 0x1440, 0x03, 0 }, { 0x0030, 0x1b, 0 }, { 0x0034, 0x14, 0 }, { 0x007c, 0x00, 0 }, { 0x0080, 0x40, 0 }, { 0x0084, 0x00, 0 },
	{ 0x00b4, 0x04, 0 }, { 0x00e0, 0x05, 0 }, { 0x00e4, 0x00, 0 }, { 0x00f4, 0x07, 0 }, { 0x00f8, 0x1f, 0 }, { 0x0058, 0x90, 0 },
	{ 0x0118, 0x02, 0 }, { 0x011c, 0x0d, 0 }, { 0x0148, 0x53, 0 }, { 0x014c, 0x54, 0 }, { 0x02dc, 0x0b, 0 }, { 0x02ec, 0x04, 0 },
	{ 0x02f0, 0x05, 0 }, { 0x02f4, 0x15, 0 }, { 0x0370, 0x00, 0 }, { 0x0378, 0x89, 0 }, { 0x03b4, 0x2d, 0 }, { 0x0128, 0x20, 0 },
	{ 0x03d8, 0x1c, 0 }, { 0x03dc, 0x2f, 0 }, { 0x03e0, 0x84, 0 }, { 0x02b8, 0x01, 0 }, { 0x02bc, 0x05, 0 }, { 0x02c4, 0x00, 0 },
	{ 0x02c8, 0x00, 0 }, { 0x02b4, 0x00, 0 }, { 0x0258, 0x40, 0 }, { 0x025c, 0x42, 0 }, { 0x0284, 0x18, 0 }, { 0x0298, 0x12, 0 },
	{ 0x02ac, 0x18, 0 }, { 0x0418, 0xc2, 0 }, { 0x041c, 0xc2, 0 }, { 0x0420, 0x18, 0 }, { 0x0428, 0x0f, 0 }, { 0x0434, 0x62, 0 },
	{ 0x0460, 0xe4, 0 }, { 0x0464, 0x63, 0 }, { 0x0468, 0xd8, 0 }, { 0x046c, 0x99, 0 }, { 0x0470, 0x67, 0 }, { 0x0484, 0xa4, 0 },
	{ 0x0488, 0xa4, 0 }, { 0x048c, 0x28, 0 }, { 0x0490, 0x9f, 0 }, { 0x0494, 0x48, 0 }, { 0x0498, 0x24, 0 }, { 0x051c, 0x01, 0 },
	{ 0x0520, 0x00, 0 }, { 0x0578, 0x00, 0 }, { 0x057c, 0x08, 0 }, { 0x0580, 0x88, 0 }, { 0x031c, 0xff, 0 }, { 0x0320, 0xff, 0 },
	{ 0x0308, 0x30, 0 }, { 0x030c, 0x03, 0 }, { 0x0398, 0x1f, 0 }, { 0x039c, 0x1f, 0 }, { 0x03a0, 0x0d, 0 }, { 0x0830, 0x1b, 0 },
	{ 0x0834, 0x14, 0 }, { 0x087c, 0x00, 0 }, { 0x0880, 0x40, 0 }, { 0x0884, 0x00, 0 }, { 0x08b4, 0x04, 0 }, { 0x08e0, 0x05, 0 },
	{ 0x08e4, 0x00, 0 }, { 0x08f4, 0x07, 0 }, { 0x08f8, 0x1f, 0 }, { 0x0858, 0x90, 0 }, { 0x0918, 0x02, 0 }, { 0x091c, 0x0d, 0 },
	{ 0x0948, 0x53, 0 }, { 0x094c, 0x54, 0 }, { 0x0adc, 0x0b, 0 }, { 0x0aec, 0x04, 0 }, { 0x0af0, 0x05, 0 }, { 0x0af4, 0x15, 0 },
	{ 0x0b70, 0x00, 0 }, { 0x0b78, 0x89, 0 }, { 0x0bb4, 0x2d, 0 }, { 0x0928, 0x20, 0 }, { 0x0bd8, 0x1c, 0 }, { 0x0bdc, 0x2f, 0 },
	{ 0x0be0, 0x84, 0 }, { 0x0ab8, 0x01, 0 }, { 0x0abc, 0x05, 0 }, { 0x0ac4, 0x00, 0 }, { 0x0ac8, 0x00, 0 }, { 0x0ab4, 0x00, 0 },
	{ 0x0a58, 0x40, 0 }, { 0x0a5c, 0x42, 0 }, { 0x0a84, 0x18, 0 }, { 0x0a98, 0x12, 0 }, { 0x0aac, 0x18, 0 }, { 0x0c18, 0xc2, 0 },
	{ 0x0c1c, 0xc2, 0 }, { 0x0c20, 0x18, 0 }, { 0x0c28, 0x0f, 0 }, { 0x0c34, 0x62, 0 }, { 0x0c60, 0xe4, 0 }, { 0x0c64, 0x63, 0 },
	{ 0x0c68, 0xd8, 0 }, { 0x0c6c, 0x99, 0 }, { 0x0c70, 0x67, 0 }, { 0x0c84, 0xa4, 0 }, { 0x0c88, 0xa4, 0 }, { 0x0c8c, 0x28, 0 },
	{ 0x0c90, 0x9f, 0 }, { 0x0c94, 0x48, 0 }, { 0x0c98, 0x24, 0 }, { 0x0d1c, 0x01, 0 }, { 0x0d20, 0x00, 0 }, { 0x0d78, 0x00, 0 },
	{ 0x0d7c, 0x08, 0 }, { 0x0d80, 0x88, 0 }, { 0x0b1c, 0xff, 0 }, { 0x0b20, 0xff, 0 }, { 0x0b08, 0x30, 0 }, { 0x0b0c, 0x03, 0 },
	{ 0x0b98, 0x1f, 0 }, { 0x0b9c, 0x1f, 0 }, { 0x0ba0, 0x0d, 0 }, { 0x1000, 0x93, 0 }, { 0x1004, 0x01, 0 }, { 0x1010, 0x06, 0 },
	{ 0x1014, 0x16, 0 }, { 0x1018, 0x36, 0 }, { 0x101c, 0x04, 0 }, { 0x1020, 0x0a, 0 }, { 0x1024, 0x1a, 0 }, { 0x1028, 0x34, 0 },
	{ 0x1030, 0x55, 0 }, { 0x1034, 0x55, 0 }, { 0x1038, 0x01, 0 }, { 0x103c, 0x01, 0 }, { 0x1060, 0xf8, 0 }, { 0x1064, 0x01, 0 },
	{ 0x1070, 0x06, 0 }, { 0x1074, 0x16, 0 }, { 0x1078, 0x36, 0 }, { 0x107c, 0x0a, 0 }, { 0x1080, 0x04, 0 }, { 0x1084, 0x0d, 0 },
	{ 0x1088, 0x41, 0 }, { 0x1090, 0xab, 0 }, { 0x1094, 0xaa, 0 }, { 0x1098, 0x01, 0 }, { 0x109c, 0x00, 0 }, { 0x10bc, 0x0a, 0 },
	{ 0x10c0, 0x01, 0 }, { 0x10cc, 0x62, 0 }, { 0x10d0, 0x02, 0 }, { 0x10dc, 0x14, 0 }, { 0x10e0, 0x90, 0 }, { 0x10e4, 0x82, 0 },
	{ 0x10f4, 0x0f, 0 }, { 0x1110, 0x08, 0 }, { 0x1120, 0x46, 0 }, { 0x1124, 0x04, 0 }, { 0x1140, 0x14, 0 }, { 0x1164, 0x34, 0 },
	{ 0x1170, 0xa0, 0 }, { 0x1174, 0x16, 0 }, { 0x1184, 0x88, 0 }, { 0x1188, 0x04, 0 }, { 0x1198, 0x0f, 0 }, { 0x12b4, 0x02, 0 },
	{ 0x1570, 0x17, 0 }, { 0x1578, 0x2e, 0 }, { 0x1590, 0xcc, 0 }, { 0x15b8, 0x40, 0 }, { 0x15dc, 0x04, 0 }, { 0x15e0, 0x02, 0 },
	{ 0x1818, 0xc0, 0 }, { 0x15f8, 0x00, 0 }, { 0x15fc, 0x22, 0 }, { 0x180c, 0x1d, 0 }, { 0x181c, 0xc1, 0 }, { 0x1890, 0x00, 0 },
	{ 0x18a0, 0x16, 0 }, { 0x18f0, 0x27, 0 }, { 0x18f4, 0x27, 0 }, { 0x1908, 0x02, 0 }, { 0x195c, 0x2e, 0 }, { 0x197c, 0x03, 0 },
	{ 0x1984, 0x28, 0 }, { 0x198c, 0x00, 0 }, { 0x19ac, 0x02, 0 }, { 0x19c0, 0x02, 0 }, { 0x19d0, 0x1f, 0 }, { 0x1400, 0x00, 0 },
	{ 0x1444, 0x03, 0 },
};

/* ---- WCN786x RPMh Supply Table & GCC Clock Branch Table ---------------------------------------- */

struct pcie_rail_desc {
	const char *name;
	uint16_t    mv;                 /* 0 for clock enable-only VRM (C1A_E0) */
	uint8_t     mode;               /* 7 = HPM for LDOs; 0 = omit mode write for SMPS/clocks */
	bool        required;
};

static const struct pcie_rail_desc wcn786x_rails[] = {
	{ "L2G_E0", 1800, 7, true  },   /* vdd-wlan-aon 1.800 V */
	{ "L3G_E0", 1200, 7, true  },   /* vdd-wlan-io12 1.200 V */
	{ "S1J_E1",  892, 0, true  },   /* vdd-wlan-cx 0.892 V (0.892..1.000 V) */
	{ "S2J_E1",  892, 0, true  },   /* vdd-wlan-dig 0.892 V (0.892..1.000 V) */
	{ "S8F_E0", 1876, 0, true  },   /* vdd-wlan-rfa1 1.876 V (1.876..2.000 V) */
	{ "S7F_E0", 1328, 0, true  },   /* vdd-wlan-rfa2 1.328 V (1.328..1.340 V) */
	{ "L6K_E1", 1800, 7, false },   /* BT/antenna switch LDO */
	{ "L3K_E1", 1200, 7, false },   /* vdd-wlan-ant-share */
	{ "C1A_E0",    0, 0, true  },   /* RFXO clock (rpmhcc 0x06) */
};
#define WCN_RAIL_COUNT          ((unsigned)(sizeof(wcn786x_rails) / sizeof(wcn786x_rails[0])))

struct pcie_clk_branch {
	const char *name;
	uint32_t    cbcr;
	bool        needed_for_mmio;
};

static const struct pcie_clk_branch sm8850_pcie_branches[] = {
	{ "slv_axi",   GCC_SM8850_PCIE0_SLV_AXI_CBCR,   true  },
	{ "mstr_axi",  GCC_SM8850_PCIE0_MSTR_AXI_CBCR,  true  },
	{ "cfg_ahb",   GCC_SM8850_PCIE0_CFG_AHB_CBCR,   true  },
	{ "aux",       GCC_SM8850_PCIE0_AUX_CBCR,       true  },
	{ "phy_aux",   GCC_SM8850_PCIE0_PHY_AUX_CBCR,   false },
	{ "pipe",      GCC_SM8850_PCIE0_PIPE_CBCR,      false },
	{ "slv_q2a",   GCC_SM8850_PCIE0_SLV_Q2A_CBCR,   false },
	{ "cnoc_sf",   GCC_SM8850_CNOC_PCIE_SF_CBCR,    false },
	{ "aggre_noc", GCC_SM8850_AGGRE_NOC_PCIE_CBCR,  false },
	{ "ddrss_qtb", GCC_SM8850_DDRSS_PCIE_QTB_CBCR,  false },
	{ "cfg_anoc",  GCC_SM8850_CFG_NOC_ANOC_CBCR,    false },
	{ "phy_rchng", GCC_SM8850_PCIE0_PHY_RCHNG_CBCR, false },
	{ "qmip_ahb",  GCC_SM8850_PCIE0_QMIP_AHB_CBCR,  false },
};
#define PCIE_BRANCH_COUNT       ((unsigned)(sizeof(sm8850_pcie_branches) / sizeof(sm8850_pcie_branches[0])))

/* ---- Driver Hardware State (tracked for exact reverse rollback & quiesce) ---------------------- */

static struct {
	vm_offset_t gcc;
	vm_offset_t tlmm;
	vm_offset_t tcsr;
	vm_offset_t rsc;
	vm_offset_t cmd_db;
	vm_offset_t smmu;
	vm_offset_t its;
	vm_offset_t parf;
	vm_offset_t phy;
	vm_offset_t dbi;
	vm_offset_t atu;
	vm_offset_t cfg0;
	vm_offset_t bar0;

	/* Resolved RPMh addresses and which rails we actually turned on */
	uint32_t    rail_addr[WCN_RAIL_COUNT];
	uint32_t    rails_on_mask;
	uint32_t    phy_rail_addr[2];   /* L1D_E0, L3D_E0 */
	uint32_t    phy_rails_on_mask;

	/* Saved GCC / TCSR / TLMM / SMMU state for clean restore */
	uint32_t    added_vote0;
	uint32_t    added_vote8;
	uint32_t    added_vote10;
	uint32_t    added_vote18;
	uint32_t    uncollapsed_gdsc;
	bool        tcsr_enabled_by_us;
	bool        phy_powered;
	bool        ltssm_enabled;
	bool        iatu_enabled;
	bool        ep_cmd_enabled;
	bool        wlan_en_driven;
	bool        perst_driven;
	bool        smmu_installed;
	uint32_t    smmu_slot;

	struct pcie_qcom_endpoint ep;
	struct hakios_mhi_ctx     mhi;
	bool                      mhi_opened;
} pcie;

/* ---- Low-Level Register Helpers ---------------------------------------------------------------- */

static bool
wait_mask_clear(vm_offset_t reg, uint32_t mask, uint32_t tries, uint32_t step_us)
{
	for (uint32_t i = 0; i < tries; i++) {
		if ((rd(reg) & mask) == 0u) {
			return true;
		}
		pcie_wait_us(step_us);
	}
	return (rd(reg) & mask) == 0u;
}

static bool
wait_mask_set(vm_offset_t reg, uint32_t mask, uint32_t tries, uint32_t step_us)
{
	for (uint32_t i = 0; i < tries; i++) {
		if ((rd(reg) & mask) == mask) {
			return true;
		}
		pcie_wait_us(step_us);
	}
	return (rd(reg) & mask) == mask;
}

/* SM8850 TLMM helper preserving EGPIO bits [12:11] (per synaptics_tcm.c & phone.dts). */
static void
pcie_gpio_cfg(unsigned pin, unsigned func, unsigned pull, unsigned ma, int out)
{
	vm_offset_t base = pcie.tlmm + 0x1000UL * pin;
	uint32_t ctl;

	if (out >= 0) {
		wr(base + 4u, out ? 2u : 0u);
	}
	ctl = rd(base) & ~0x3ffu;
	ctl |= (pull & 3u) | ((func & 0xfu) << 2) | (((ma / 2u - 1u) & 7u) << 6) | (out >= 0 ? (1u << 9) : 0u);
	if ((ctl & (1u << 11)) != 0u) {
		ctl |= (1u << 12);      /* EGPIO_PRESENT -> keep pin owned by AP TLMM */
	}
	wr(base, ctl);
	if (out >= 0) {
		wr(base + 4u, out ? 2u : 0u);
	}
}

static void
pcie_gpio_drive(unsigned pin, bool high)
{
	wr(pcie.tlmm + 0x1000UL * pin + 4u, high ? 2u : 0u);
}

static bool
pcie_mmio_clocks_running(void)
{
	for (unsigned i = 0; i < PCIE_BRANCH_COUNT; i++) {
		if (sm8850_pcie_branches[i].needed_for_mmio &&
		    (rd(pcie.gcc + sm8850_pcie_branches[i].cbcr) & GCC_CBCR_CLK_OFF) != 0u) {
			return false;
		}
	}
	return true;
}

static bool
pcie_rpmh_send(const uint32_t *addr, const uint32_t *data, unsigned count)
{
	const struct hakios_board *b = hakios_board();
	uint32_t tcs_off = (b != NULL && b->rpmh.tcs_offset != 0u) ? b->rpmh.tcs_offset : 0xd00u;
	const char *problem;
	bool spin_only = __atomic_load_n(&pcie_leaving, __ATOMIC_RELAXED) || !ml_get_interrupts_enabled();

	if (pcie.rsc == 0) {
		return false;
	}
	if (!spin_only) {
		hakios_rpmh_lock();
	}
	problem = hakios_rpmh_send_rsc(pcie.rsc, tcs_off, addr, data, count);
	if (!spin_only) {
		hakios_rpmh_unlock();
	}
	if (problem != NULL) {
		say("pcie0: RPMh: %s\n", problem);
		return false;
	}
	return true;
}

/* ---- Map Base Blocks & Resolve RPMh cmd_db ----------------------------------------------------- */

static bool
pcie_map_base(void)
{
	const struct hakios_board *b = hakios_board();
	vm_offset_t gcc_phys = (b != NULL && b->clocks.gcc != 0u) ? (vm_offset_t)b->clocks.gcc : (vm_offset_t)PCIE_QCOM_GCC_PHYS;
	vm_offset_t tlmm_phys = (b != NULL && b->pins.tlmm != 0u) ? (vm_offset_t)b->pins.tlmm : (vm_offset_t)PCIE_QCOM_TLMM_PHYS;
	vm_offset_t rsc_phys = (b != NULL && b->rpmh.rsc != 0u) ? (vm_offset_t)b->rpmh.rsc : 0x18920000UL;
	vm_offset_t db_phys = (b != NULL && b->rpmh.cmd_db != 0u) ? (vm_offset_t)b->rpmh.cmd_db : 0x81c60000UL;
	vm_size_t db_size = (b != NULL && b->rpmh.cmd_db_size != 0u) ? (vm_size_t)b->rpmh.cmd_db_size : 0x20000UL;
	vm_offset_t smmu_phys = (b != NULL && b->smmu.apps != 0u) ? (vm_offset_t)b->smmu.apps : (vm_offset_t)PCIE_QCOM_APPS_SMMU_PHYS;

	if (pcie.gcc == 0) {
		pcie.gcc = ml_io_map(gcc_phys, (vm_size_t)PCIE_QCOM_GCC_SIZE);
	}
	if (pcie.tlmm == 0) {
		pcie.tlmm = ml_io_map(tlmm_phys, (vm_size_t)PCIE_QCOM_TLMM_SIZE);
	}
	if (pcie.tcsr == 0) {
		pcie.tcsr = ml_io_map((vm_offset_t)PCIE_QCOM_TCSR_CLKREF_PAGE, 0x1000UL);
	}
	if (pcie.rsc == 0) {
		pcie.rsc = ml_io_map(rsc_phys, 0x10000UL);
	}
	if (pcie.cmd_db == 0) {
		pcie.cmd_db = ml_io_map_wcomb(db_phys, db_size);
	}
	if (pcie.smmu == 0) {
		pcie.smmu = ml_io_map(smmu_phys, (vm_size_t)PCIE_QCOM_APPS_SMMU_SIZE);
	}
	if (pcie.its == 0) {
		pcie.its = ml_io_map((vm_offset_t)PCIE_QCOM_GIC_ITS_PHYS, (vm_size_t)PCIE_QCOM_GIC_ITS_SIZE);
	}
	return pcie.gcc != 0 && pcie.tlmm != 0 && pcie.tcsr != 0;
}

static bool
pcie_resolve_cmd_db(bool verbose)
{
	const struct hakios_board *b = hakios_board();
	uint32_t db_size = (b != NULL && b->rpmh.cmd_db_size != 0u) ? b->rpmh.cmd_db_size : 0x20000u;
	const struct cmd_db_header *db = (const struct cmd_db_header *)pcie.cmd_db;
	bool ok = true;

	if (!hakios_cmd_db_valid(db)) {
		say("pcie0: RPMh cmd_db invalid\n");
		return false;
	}
	for (unsigned i = 0; i < WCN_RAIL_COUNT; i++) {
		const struct cmd_db_entry *e = hakios_cmd_db_find(db, db_size, wcn786x_rails[i].name, CMD_DB_VRM, NULL);

		pcie.rail_addr[i] = e != NULL ? e->address : 0u;
		if (verbose) {
			say("pcie0: cmd_db VRM %-8s -> %#x (%u mV%s)\n", wcn786x_rails[i].name, pcie.rail_addr[i],
			    wcn786x_rails[i].mv, wcn786x_rails[i].required ? ", req" : ", opt");
		}
		if (wcn786x_rails[i].required && pcie.rail_addr[i] == 0u) {
			ok = false;
		}
	}
	{
		static const char *const phy_names[2] = { "L1D_E0", "L3D_E0" };

		for (unsigned i = 0; i < 2u; i++) {
			const struct cmd_db_entry *e = hakios_cmd_db_find(db, db_size, phy_names[i], CMD_DB_VRM, NULL);

			pcie.phy_rail_addr[i] = e != NULL ? e->address : 0u;
			if (verbose) {
				say("pcie0: cmd_db PHY %-8s -> %#x\n", phy_names[i], pcie.phy_rail_addr[i]);
			}
		}
	}
	return ok;
}

/* ---- Read-Only Survey (pcie_wifi=1) ------------------------------------------------------------ */

static uint32_t
its_rd32_cb(void *ctx, uint32_t off)
{
	vm_offset_t base = *(vm_offset_t *)ctx;

	return rd(base + off);
}

static void
pcie_survey_readonly(void)
{
	uint32_t gdsc, phy_gdsc, collapse, v0, v8, v10, v18;
	uint32_t off_mask = 0u;
	struct hakios_gic_its_info its_info;

	gdsc = rd(pcie.gcc + GCC_SM8850_PCIE0_GDSC);
	phy_gdsc = rd(pcie.gcc + GCC_SM8850_PCIE0_PHY_GDSC);
	collapse = rd(pcie.gcc + GCC_SM8850_GDSC_COLLAPSE);
	v0 = rd(pcie.gcc + GCC_SM8850_APCS_VOTE0);
	v8 = rd(pcie.gcc + GCC_SM8850_APCS_VOTE8);
	v10 = rd(pcie.gcc + GCC_SM8850_APCS_VOTE10);
	v18 = rd(pcie.gcc + GCC_SM8850_APCS_VOTE18);

	for (unsigned i = 0; i < PCIE_BRANCH_COUNT; i++) {
		if ((rd(pcie.gcc + sm8850_pcie_branches[i].cbcr) & GCC_CBCR_CLK_OFF) != 0u) {
			off_mask |= (1u << i);
		}
	}
	say("pcie0: survey GCC GDSCs=%#x/%#x collapse=%#x votes=%#x/%#x/%#x/%#x off_mask=%#x tcsr_clkref=%#x\n",
	    gdsc, phy_gdsc, collapse, v0, v8, v10, v18, off_mask, rd(pcie.tcsr + PCIE_QCOM_TCSR_CLKREF_OFF));
	say("pcie0: survey RCGs pipe_mux=%#x aux=%#x/%#x phy_aux=%#x/%#x rchng=%#x/%#x\n",
	    rd(pcie.gcc + GCC_SM8850_PCIE0_PIPE_MUX),
	    rd(pcie.gcc + GCC_SM8850_PCIE0_AUX_RCG), rd(pcie.gcc + GCC_SM8850_PCIE0_AUX_RCG + 4u),
	    rd(pcie.gcc + GCC_SM8850_PCIE0_PHY_AUX_RCG), rd(pcie.gcc + GCC_SM8850_PCIE0_PHY_AUX_RCG + 4u),
	    rd(pcie.gcc + GCC_SM8850_PCIE0_RCHNG_RCG), rd(pcie.gcc + GCC_SM8850_PCIE0_RCHNG_RCG + 4u));
	say("pcie0: survey GPIOs wlan_en(%u)=%#x/%u sw_ctrl(%u)=%#x/%u wl_cx(%u)=%#x/%u perst(%u)=%#x/%u clkreq(%u)=%#x/%u wake(%u)=%#x/%u\n",
	    PCIE_QCOM_GPIO_WLAN_EN, rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_WLAN_EN), rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_WLAN_EN + 4u) & 3u,
	    PCIE_QCOM_GPIO_SW_CTRL, rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_SW_CTRL), rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_SW_CTRL + 4u) & 3u,
	    PCIE_QCOM_GPIO_WLAN_SW_CTRL, rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_WLAN_SW_CTRL), rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_WLAN_SW_CTRL + 4u) & 3u,
	    PCIE_QCOM_GPIO_PERST, rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_PERST), rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_PERST + 4u) & 3u,
	    PCIE_QCOM_GPIO_CLKREQ, rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_CLKREQ), rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_CLKREQ + 4u) & 3u,
	    PCIE_QCOM_GPIO_WAKE, rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_WAKE), rd(pcie.tlmm + 0x1000UL * PCIE_QCOM_GPIO_WAKE + 4u) & 3u);

	(void)pcie_resolve_cmd_db(true);

	if (pcie.smmu != 0) {
		uint32_t idr0 = rd(pcie.smmu + SMMU_IDR0);
		uint32_t idr1 = rd(pcie.smmu + SMMU_IDR1);
		uint32_t count = MIN(idr0 & 0xffu, 128u);
		int rc_slot = -1, ep_slot = -1;

		for (uint32_t i = 0; i < count; i++) {
			uint32_t smr = rd(pcie.smmu + SMMU_SMR(i));

			if ((smr & (1u << 31)) == 0u) {
				continue;
			}
			uint32_t mask = (smr >> 16) & 0x7fffu;

			if (((smr ^ PCIE_QCOM_SID_RC) & 0x7fffu & ~mask) == 0u) {
				rc_slot = (int)i;
			}
			if (((smr ^ PCIE_QCOM_SID_EP) & 0x7fffu & ~mask) == 0u) {
				ep_slot = (int)i;
			}
		}
		say("pcie0: survey SMMU idr0=%#x idr1=%#x sid_rc(0x1400)=slot:%d sid_ep(0x1401)=slot:%d\n",
		    idr0, idr1, rc_slot, ep_slot);
	}

	if (pcie.its != 0 && hakios_gic_its_probe(its_rd32_cb, &pcie.its, &its_info)) {
		say("pcie0: survey GIC ITS iidr=%#x ctlr=%#x devbits=%u idbits=%u itt=%uB pta=%u\n",
		    its_info.iidr, its_info.ctlr, its_info.devbits, its_info.idbits,
		    its_info.itt_entry_bytes, its_info.pta ? 1u : 0u);
	}

	/* Never touch PARF/PHY unless GCC clocks are ALREADY unhalted. */
	if (pcie_mmio_clocks_running()) {
		if (pcie.parf == 0) {
			pcie.parf = ml_io_map((vm_offset_t)PCIE_QCOM_PARF_PHYS, (vm_size_t)PCIE_QCOM_PARF_SIZE);
		}
		if (pcie.phy == 0) {
			pcie.phy = ml_io_map((vm_offset_t)PCIE_QCOM_PHY_PHYS, (vm_size_t)PCIE_QCOM_PHY_SIZE);
		}
		if (pcie.parf != 0 && pcie.phy != 0) {
			say("pcie0: survey PARF dev_type=%#x ltssm=%#x bdf_sid_cfg=%#x PHY sts1414=%#x sts414=%#x\n",
			    rd(pcie.parf + PARF_DEVICE_TYPE), rd(pcie.parf + PARF_LTSSM),
			    rd(pcie.parf + PARF_BDF_TO_SID_CFG),
			    rd(pcie.phy + QPHY_SM8850_PCS_STATUS), rd(pcie.phy + QPHY_SM8850_PCS_STATUS_ALT));
		}
	} else {
		say("pcie0: survey PARF/PHY skipped (GCC PCIe0 clocks halted — bus hang prevented)\n");
	}
}

/* ---- SMMU SID 0x1401 Pass-Through & Removal ---------------------------------------------------- */

static bool
pcie_smmu_bypass_sid(uint16_t sid)
{
	uint32_t idr0, idr1, count, banks, pages, bank, cb;
	uint32_t free_slot = ~0u;

	if (pcie.smmu == 0) {
		return false;
	}
	idr0 = rd(pcie.smmu + SMMU_IDR0);
	idr1 = rd(pcie.smmu + SMMU_IDR1);
	count = MIN(idr0 & 0xffu, 128u);
	banks = idr1 & 0xffu;
	pages = 1u << (((idr1 >> 28) & 7u) + 1u);
	if ((idr1 >> 31) != 0u || banks < 2u || pages > 128u) {
		return false;
	}
	bank = banks - 1u;
	cb = (pages + bank) * 0x1000u;

	for (uint32_t i = 0; i < count; i++) {
		uint32_t smr = rd(pcie.smmu + SMMU_SMR(i));

		if ((smr & (1u << 31)) == 0u) {
			if (free_slot == ~0u) {
				free_slot = i;
			}
			continue;
		}
		uint32_t mask = (smr >> 16) & 0x7fffu;

		if (((smr ^ sid) & 0x7fffu & ~mask) == 0u) {
			uint32_t s2cr = rd(pcie.smmu + SMMU_S2CR(i));
			bool ok = (((s2cr >> 16) & 3u) == 1u) ||
			          ((s2cr & 0xffu) == bank && (rd(pcie.smmu + cb) & 1u) == 0u);
			say("pcie0: SMMU sid=%#x already matched slot=%u s2cr=%#x (%s)\n", sid, i, s2cr, ok ? "pass" : "translating");
			return ok;
		}
	}
	if (free_slot == ~0u || (rd(pcie.smmu + cb) & 1u) != 0u) {
		return false;
	}
	/* Configure last context bank as untranslating pass-through (compatible with Qualcomm hypervisor). */
	if (rd(pcie.smmu + 0x1000u + SMMU_CBAR(bank)) != 0x10000u ||
	    rd(pcie.smmu + 0x1000u + SMMU_CBA2R(bank)) != SMMU_CBA2R_64_BIT) {
		wr(pcie.smmu + cb + SMMU_CB_SCTLR, 0u);
		wr(pcie.smmu + 0x1000u + SMMU_CBA2R(bank), SMMU_CBA2R_64_BIT);
		wr(pcie.smmu + 0x1000u + SMMU_CBAR(bank), 0x10000u);
	}
	wr(pcie.smmu + SMMU_S2CR(free_slot), bank);
	wr(pcie.smmu + SMMU_SMR(free_slot), (1u << 31) | (uint32_t)sid);
	if (rd(pcie.smmu + SMMU_SMR(free_slot)) != ((1u << 31) | (uint32_t)sid)) {
		return false;
	}
	pcie.smmu_installed = true;
	pcie.smmu_slot = free_slot;
	say("pcie0: SMMU sid=%#x pass-through installed (slot=%u bank=%u)\n", sid, free_slot, bank);
	return true;
}

static void
pcie_smmu_release(void)
{
	if (!pcie.smmu_installed || pcie.smmu == 0) {
		return;
	}
	wr(pcie.smmu + SMMU_SMR(pcie.smmu_slot), 0u);
	wr(pcie.smmu + SMMU_S2CR(pcie.smmu_slot), 0u);
	pcie.smmu_installed = false;
}

/* ---- Clean Reverse Power-Down & Quiesce -------------------------------------------------------- */

static void
pcie_power_down(void)
{
	/* 1. Reset MHI and disable endpoint Bus Master / Memory Decode so no DMA/MSI can fire. */
	if (pcie.mhi_opened && pcie.ep.link_up) {
		(void)hakios_mhi_reset(&pcie.mhi, 20u);
		pcie.mhi_opened = false;
	}
	if (pcie.ep_cmd_enabled && pcie.cfg0 != 0 && pcie_mmio_clocks_running()) {
		uint32_t cmd = rd(pcie.cfg0 + DBI_COMMAND);

		if (cmd != 0xffffffffu) {
			wr(pcie.cfg0 + DBI_COMMAND, cmd & ~(PCI_CMD_IO | PCI_CMD_MEM | PCI_CMD_BUS_MASTER));
		}
		pcie.ep_cmd_enabled = false;
	}

	/* 2. Disable iATU regions. */
	if (pcie.iatu_enabled && pcie.atu != 0 && pcie_mmio_clocks_running()) {
		wr(pcie.atu + IATU_OUTBOUND_BASE(1) + IATU_REGION_CTRL2, 0u);
		wr(pcie.atu + IATU_OUTBOUND_BASE(0) + IATU_REGION_CTRL2, 0u);
		pcie.iatu_enabled = false;
	}

	/* 3. Disable LTSSM before asserting PERST#. */
	if (pcie.ltssm_enabled && pcie.parf != 0 && pcie_mmio_clocks_running()) {
		wr(pcie.parf + PARF_LTSSM, rd(pcie.parf + PARF_LTSSM) & ~PARF_LTSSM_EN);
		pcie.ltssm_enabled = false;
	}
	pcie.ep.link_up = false;

	/* 4. Assert PERST# LOW (reset WCN786x PCIe) and wait 1 ms. */
	if (pcie.perst_driven && pcie.tlmm != 0) {
		pcie_gpio_drive(PCIE_QCOM_GPIO_PERST, false);
		pcie_wait_us(1000u);
		pcie.perst_driven = false;
	}

	/* 5. Assert WLAN_EN LOW (power down WCN786x PMU). */
	if (pcie.wlan_en_driven && pcie.tlmm != 0) {
		pcie_gpio_drive(PCIE_QCOM_GPIO_WLAN_EN, false);
		pcie_wait_us(1000u);
		pcie.wlan_en_driven = false;
	}

	/* 6. Power down QMP PHY and park PIPE mux back on TCXO. */
	if (pcie.phy_powered && pcie.phy != 0 && pcie_mmio_clocks_running()) {
		wr(pcie.phy + QPHY_SM8850_PCS_SW_RESET, 0x01u);
		wr(pcie.phy + QPHY_SM8850_PCS_POWER_DOWN, 0x00u);
		pcie.phy_powered = false;
	}
	if (pcie.gcc != 0 && (pcie.added_vote8 & GCC_VOTE8_PCIE0_PIPE_BIT) != 0u) {
		wr(pcie.gcc + GCC_SM8850_PCIE0_PIPE_MUX, (rd(pcie.gcc + GCC_SM8850_PCIE0_PIPE_MUX) & ~3u) | 2u);
	}

	/* 7. Gate TCSR 100 MHz RefClk if we enabled it. */
	if (pcie.tcsr_enabled_by_us && pcie.tcsr != 0) {
		wr(pcie.tcsr + PCIE_QCOM_TCSR_CLKREF_OFF, rd(pcie.tcsr + PCIE_QCOM_TCSR_CLKREF_OFF) & ~1u);
		pcie.tcsr_enabled_by_us = false;
	}

	/* 8. Gate GCC APCS clock votes we added and collapse GDSCs we uncollapsed. */
	if (pcie.gcc != 0) {
		if (pcie.added_vote18 != 0u) {
			wr(pcie.gcc + GCC_SM8850_APCS_VOTE18, rd(pcie.gcc + GCC_SM8850_APCS_VOTE18) & ~pcie.added_vote18);
			pcie.added_vote18 = 0u;
		}
		if (pcie.added_vote10 != 0u) {
			wr(pcie.gcc + GCC_SM8850_APCS_VOTE10, rd(pcie.gcc + GCC_SM8850_APCS_VOTE10) & ~pcie.added_vote10);
			pcie.added_vote10 = 0u;
		}
		if (pcie.added_vote8 != 0u) {
			wr(pcie.gcc + GCC_SM8850_APCS_VOTE8, rd(pcie.gcc + GCC_SM8850_APCS_VOTE8) & ~pcie.added_vote8);
			pcie.added_vote8 = 0u;
		}
		if (pcie.added_vote0 != 0u) {
			wr(pcie.gcc + GCC_SM8850_APCS_VOTE0, rd(pcie.gcc + GCC_SM8850_APCS_VOTE0) & ~pcie.added_vote0);
			pcie.added_vote0 = 0u;
		}
		if (pcie.uncollapsed_gdsc != 0u) {
			wr(pcie.gcc + GCC_SM8850_GDSC_COLLAPSE, rd(pcie.gcc + GCC_SM8850_GDSC_COLLAPSE) | pcie.uncollapsed_gdsc);
			pcie.uncollapsed_gdsc = 0u;
		}
	}

	/* 9. Release SMMU stream slot we installed. */
	pcie_smmu_release();

	/* 10. Disable WCN786x RF clock and RPMh rails in exact reverse order. */
	for (int i = (int)WCN_RAIL_COUNT - 1; i >= 0; i--) {
		if ((pcie.rails_on_mask & (1u << (unsigned)i)) == 0u) {
			continue;
		}
		uint32_t addr = pcie.rail_addr[i] + 4u;
		uint32_t val = 0u;

		(void)pcie_rpmh_send(&addr, &val, 1u);
		pcie.rails_on_mask &= ~(1u << (unsigned)i);
	}
	for (int i = 1; i >= 0; i--) {
		if ((pcie.phy_rails_on_mask & (1u << (unsigned)i)) == 0u) {
			continue;
		}
		uint32_t addr = pcie.phy_rail_addr[i] + 4u;
		uint32_t val = 0u;

		(void)pcie_rpmh_send(&addr, &val, 1u);
		pcie.phy_rails_on_mask &= ~(1u << (unsigned)i);
	}

	pcie_active = false;
	say("pcie0: clean power-down complete\n");
}

/* ---- Link Bring-Up & Enumeration (pcie_wifi=2) ------------------------------------------------- */

static bool
pcie_rails_on(void)
{
	/* Optional PCIe PHY analog rails (L1D_E0 1.2V, L3D_E0 0.88V) if present in cmd_db. */
	static const uint16_t phy_mv[2] = { 1200u, 880u };

	for (unsigned i = 0; i < 2u; i++) {
		if (pcie.phy_rail_addr[i] == 0u) {
			continue;
		}
		uint32_t addr[3] = { pcie.phy_rail_addr[i], pcie.phy_rail_addr[i] + 4u, pcie.phy_rail_addr[i] + 8u };
		uint32_t val[3] = { phy_mv[i], 1u, 7u };

		pcie.phy_rails_on_mask |= (1u << i);
		if (!pcie_rpmh_send(addr, val, 3u)) {
			return false;
		}
	}

	/* WCN786x supplies + RFXO clock (C1A_E0) in strict sequence. */
	for (unsigned i = 0; i < WCN_RAIL_COUNT; i++) {
		if (pcie.rail_addr[i] == 0u) {
			if (wcn786x_rails[i].required) {
				say("pcie0: missing required RPMh rail %s\n", wcn786x_rails[i].name);
				return false;
			}
			continue;
		}
		pcie.rails_on_mask |= (1u << i);
		if (wcn786x_rails[i].mv == 0u) {
			/* RF clock enable-only VRM (C1A_E0). */
			uint32_t addr = pcie.rail_addr[i] + 4u;
			uint32_t val = 1u;

			if (!pcie_rpmh_send(&addr, &val, 1u)) {
				return false;
			}
		} else {
			uint32_t addr[3] = { pcie.rail_addr[i], pcie.rail_addr[i] + 4u, pcie.rail_addr[i] + 8u };
			uint32_t val[3] = { wcn786x_rails[i].mv, 1u, wcn786x_rails[i].mode };
			unsigned cnt = wcn786x_rails[i].mode != 0u ? 3u : 2u;

			if (!pcie_rpmh_send(addr, val, cnt)) {
				return false;
			}
		}
		pcie_wait_ms(1u);
	}
	say("pcie0: WCN786x RPMh rails + C1A_E0 enabled (mask=%#x)\n", pcie.rails_on_mask);
	return true;
}

static bool
pcie_clocks_and_resets_on(void)
{
	uint32_t old_collapse, want_collapse;

	/* 1. Uncollapse GCC_PCIE_0_GDSC (BIT(0)) and GCC_PCIE_0_PHY_GDSC (BIT(2)) and wait PWR_ON. */
	old_collapse = rd(pcie.gcc + GCC_SM8850_GDSC_COLLAPSE);
	want_collapse = (1u << 0) | (1u << 2);
	pcie.uncollapsed_gdsc = old_collapse & want_collapse;
	wr(pcie.gcc + GCC_SM8850_GDSC_COLLAPSE, old_collapse & ~want_collapse);
	wr(pcie.gcc + GCC_SM8850_PCIE0_GDSC, rd(pcie.gcc + GCC_SM8850_PCIE0_GDSC) & ~GCC_GDSC_SW_COLLAPSE);
	wr(pcie.gcc + GCC_SM8850_PCIE0_PHY_GDSC, rd(pcie.gcc + GCC_SM8850_PCIE0_PHY_GDSC) & ~GCC_GDSC_SW_COLLAPSE);

	if (!wait_mask_set(pcie.gcc + GCC_SM8850_PCIE0_GDSC, GCC_GDSC_PWR_ON, 200u, 50u) ||
	    !wait_mask_set(pcie.gcc + GCC_SM8850_PCIE0_PHY_GDSC, GCC_GDSC_PWR_ON, 200u, 50u)) {
		say("pcie0: GDSCs did not power on (%#x / %#x)\n",
		    rd(pcie.gcc + GCC_SM8850_PCIE0_GDSC), rd(pcie.gcc + GCC_SM8850_PCIE0_PHY_GDSC));
		return false;
	}

	/* 2. Park PIPE mux on TCXO (2) and program SM8850 RCGs: aux=TCXO, phy_aux=TCXO, rchng=100 MHz (GPLL0_EVEN/3). */
	wr(pcie.gcc + GCC_SM8850_PCIE0_PIPE_MUX, (rd(pcie.gcc + GCC_SM8850_PCIE0_PIPE_MUX) & ~3u) | 2u);

	wr(pcie.gcc + GCC_SM8850_PCIE0_AUX_RCG + 4u, 0u);
	wr(pcie.gcc + GCC_SM8850_PCIE0_AUX_RCG, rd(pcie.gcc + GCC_SM8850_PCIE0_AUX_RCG) | 1u);
	(void)wait_mask_clear(pcie.gcc + GCC_SM8850_PCIE0_AUX_RCG, 1u, 100u, 10u);

	wr(pcie.gcc + GCC_SM8850_PCIE0_PHY_AUX_RCG + 4u, 0u);
	wr(pcie.gcc + GCC_SM8850_PCIE0_PHY_AUX_RCG, rd(pcie.gcc + GCC_SM8850_PCIE0_PHY_AUX_RCG) | 1u);
	(void)wait_mask_clear(pcie.gcc + GCC_SM8850_PCIE0_PHY_AUX_RCG, 1u, 100u, 10u);

	wr(pcie.gcc + GCC_SM8850_PCIE0_RCHNG_RCG + 4u, (6u << 8) | 5u);
	wr(pcie.gcc + GCC_SM8850_PCIE0_RCHNG_RCG, rd(pcie.gcc + GCC_SM8850_PCIE0_RCHNG_RCG) | 1u);
	(void)wait_mask_clear(pcie.gcc + GCC_SM8850_PCIE0_RCHNG_RCG, 1u, 100u, 10u);

	/* 3. Assert APCS clock votes across all 4 SM8850 vote registers (incl. PIPE on TCXO before BCR pulse). */
	{
		uint32_t vote8_all = GCC_VOTE8_PCIE0_PRE_PIPE_MASK | GCC_VOTE8_PCIE0_PIPE_BIT;
		uint32_t cur0 = rd(pcie.gcc + GCC_SM8850_APCS_VOTE0);
		uint32_t cur8 = rd(pcie.gcc + GCC_SM8850_APCS_VOTE8);
		uint32_t cur10 = rd(pcie.gcc + GCC_SM8850_APCS_VOTE10);
		uint32_t cur18 = rd(pcie.gcc + GCC_SM8850_APCS_VOTE18);

		pcie.added_vote0 = GCC_VOTE0_PCIE0_MASK & ~cur0;
		pcie.added_vote8 = vote8_all & ~cur8;
		pcie.added_vote10 = GCC_VOTE10_PCIE0_MASK & ~cur10;
		pcie.added_vote18 = GCC_VOTE18_PCIE0_MASK & ~cur18;

		wr(pcie.gcc + GCC_SM8850_APCS_VOTE0, cur0 | GCC_VOTE0_PCIE0_MASK);
		wr(pcie.gcc + GCC_SM8850_APCS_VOTE8, cur8 | vote8_all);
		wr(pcie.gcc + GCC_SM8850_APCS_VOTE10, cur10 | GCC_VOTE10_PCIE0_MASK);
		wr(pcie.gcc + GCC_SM8850_APCS_VOTE18, cur18 | GCC_VOTE18_PCIE0_MASK);
	}

	/* 4. Enable 100 MHz differential RefClk via TCSR (0x01fd5044 BIT(0)). */
	{
		uint32_t clkref = rd(pcie.tcsr + PCIE_QCOM_TCSR_CLKREF_OFF);

		if ((clkref & 1u) == 0u) {
			pcie.tcsr_enabled_by_us = true;
			wr(pcie.tcsr + PCIE_QCOM_TCSR_CLKREF_OFF, clkref | 1u);
		}
		pcie_wait_us(200u);
	}

	/* 5. HARD SAFETY CHECK: wait for core MMIO CBCR halt bits to clear BEFORE any PARF/PHY/DBI read/write! */
	for (unsigned i = 0; i < PCIE_BRANCH_COUNT; i++) {
		if (!sm8850_pcie_branches[i].needed_for_mmio) {
			continue;
		}
		if (!wait_mask_clear(pcie.gcc + sm8850_pcie_branches[i].cbcr, GCC_CBCR_CLK_OFF, 200u, 50u)) {
			say("pcie0: required GCC clock %s stays halted (%#x) — aborting before MMIO\n",
			    sm8850_pcie_branches[i].name, rd(pcie.gcc + sm8850_pcie_branches[i].cbcr));
			return false;
		}
	}

	/* 6. Pulse PCIe0 core and PHY BCR resets (1 ms assert/deassert with PIPE on TCXO; ensure aux BCRs clear). */
	wr(pcie.gcc + GCC_SM8850_PCIE0_LINK_DOWN_BCR, 0u);
	wr(pcie.gcc + GCC_SM8850_PCIE0_PHY_COM_BCR, 0u);
	wr(pcie.gcc + GCC_SM8850_PCIE0_BCR, 1u);
	wr(pcie.gcc + GCC_SM8850_PCIE0_NOCSR_PHY_BCR, 1u);
	wr(pcie.gcc + GCC_SM8850_PCIE0_PHY_BCR, 1u);
	pcie_wait_us(1000u);
	wr(pcie.gcc + GCC_SM8850_PCIE0_BCR, 0u);
	wr(pcie.gcc + GCC_SM8850_PCIE0_NOCSR_PHY_BCR, 0u);
	wr(pcie.gcc + GCC_SM8850_PCIE0_PHY_BCR, 0u);
	pcie_wait_us(1000u);
	return true;
}

static bool
pcie_program_iatu(const struct pcie_iatu_region *r)
{
	vm_offset_t base = pcie.atu + IATU_OUTBOUND_BASE(r->region);

	wr(base + IATU_LWR_BASE_ADDR, r->lwr_base);
	wr(base + IATU_UPPER_BASE_ADDR, r->upper_base);
	wr(base + IATU_LIMIT_ADDR, r->lwr_limit);
	wr(base + IATU_UPPER_LIMIT_ADDR, r->upper_limit);
	wr(base + IATU_LWR_TARGET_ADDR, r->lwr_target);
	wr(base + IATU_UPPER_TARGET_ADDR, r->upper_target);
	wr(base + IATU_REGION_CTRL1, r->ctrl1);
	wr(base + IATU_REGION_CTRL2, r->ctrl2);
	return wait_mask_set(base + IATU_REGION_CTRL2, IATU_CTRL2_ENABLE, 100u, 10u);
}

static bool
pcie_bringup_link(void)
{
	uint32_t rc_cfg[16], ep_cfg[16];
	struct pcie_pci_ident rc_id, ep_id;
	struct pcie_iatu_region r_cfg0, r_mem;
	struct pcie_bar_layout bar0;
	uint32_t raw_bar0, mask_lo, mask_hi, rp_mem_reg = 0u;
	uint32_t d0 = 0u, d1 = 0u;
	uint8_t sid_slot = 0u;
	uint32_t sid_entry = 0u;
	uint64_t cfg0_phys = PCIE_QCOM_CFG0_PHYS;
	bool phy_ok, link_ok = false;

	if (!pcie_resolve_cmd_db(false)) {
		return false;
	}
	pcie_active = true;

	/* Step 1: Power WCN786x RPMh rails + C1A_E0 RF clock. */
	if (!pcie_rails_on()) {
		return false;
	}
	pcie_wait_ms(5u);

	/* Step 2: Configure GPIOs (preserving EGPIO bits [12:11]): PERST# LOW, CLKREQ func 1, WLAN_EN pulse -> HIGH. */
	pcie.perst_driven = true;
	pcie_gpio_cfg(PCIE_QCOM_GPIO_PERST, 0u, 1u, 2u, 0);
	pcie_gpio_cfg(PCIE_QCOM_GPIO_CLKREQ, 1u, 3u, 2u, -1);
	pcie_gpio_cfg(PCIE_QCOM_GPIO_WAKE, 0u, 3u, 2u, -1);
	pcie_gpio_cfg(PCIE_QCOM_GPIO_SW_CTRL, 1u, 1u, 2u, -1);
	pcie_gpio_cfg(PCIE_QCOM_GPIO_WLAN_SW_CTRL, 1u, 1u, 2u, -1);

	pcie.wlan_en_driven = true;
	pcie_gpio_cfg(PCIE_QCOM_GPIO_WLAN_EN, 0u, 3u, 16u, 0);
	pcie_wait_ms(10u);
	pcie_gpio_drive(PCIE_QCOM_GPIO_WLAN_EN, true);
	pcie_wait_ms(20u);

	/* Step 3: Enable SM8850 GCC PCIe0 GDSCs, RCGs, APCS votes, TCSR RefClk, and verify CBCRs unhalted. */
	if (!pcie_clocks_and_resets_on()) {
		return false;
	}

	/* Step 4: Map PARF / PHY / DBI / ATU / CFG0 now that GCC clocks are verified running. */
	if (pcie.parf == 0) {
		pcie.parf = ml_io_map((vm_offset_t)PCIE_QCOM_PARF_PHYS, (vm_size_t)PCIE_QCOM_PARF_SIZE);
	}
	if (pcie.phy == 0) {
		pcie.phy = ml_io_map((vm_offset_t)PCIE_QCOM_PHY_PHYS, (vm_size_t)PCIE_QCOM_PHY_SIZE);
	}
	if (pcie.dbi == 0) {
		pcie.dbi = ml_io_map((vm_offset_t)PCIE_QCOM_DBI_PHYS, (vm_size_t)PCIE_QCOM_DBI_SIZE);
	}
	if (pcie.atu == 0) {
		pcie.atu = ml_io_map((vm_offset_t)PCIE_QCOM_ATU_PHYS, (vm_size_t)PCIE_QCOM_ATU_SIZE);
	}
	if (pcie.cfg0 == 0) {
		pcie.cfg0 = ml_io_map((vm_offset_t)PCIE_QCOM_CFG0_PHYS, (vm_size_t)PCIE_QCOM_CFG0_SIZE);
	}
	if (pcie.parf == 0 || pcie.phy == 0 || pcie.dbi == 0 || pcie.atu == 0 || pcie.cfg0 == 0) {
		say("pcie0: failed to map PCIe MMIO windows\n");
		return false;
	}

	/*
	 * Step 5: PARF pre-PHY configuration (IP v2.7+ / Kaanapali).
	 * Critical: PARF_SLV_ADDR_SPACE_SIZE_V2 (+0x358/+0x35c) takes 0 low and 0x80000000 high
	 * (matching Linux pcie-qcom.c & SM8750 bring-up), and PARF_SYS_CTRL only clears BIT(29).
	 */
	wr(pcie.parf + PARF_DEVICE_TYPE, PARF_DEVICE_TYPE_RC);
	wr(pcie.parf + PARF_PHY_CTRL, rd(pcie.parf + PARF_PHY_CTRL) & ~1u);
	wr(pcie.parf + PARF_DBI_BASE_ADDR, (uint32_t)PCIE_QCOM_DBI_PHYS);
	wr(pcie.parf + PARF_DBI_BASE_ADDR_HI, (uint32_t)(PCIE_QCOM_DBI_PHYS >> 32));
	wr(pcie.parf + PARF_ATU_BASE_ADDR, (uint32_t)PCIE_QCOM_ATU_PHYS);
	wr(pcie.parf + PARF_ATU_BASE_ADDR_HI, (uint32_t)(PCIE_QCOM_ATU_PHYS >> 32));
	wr(pcie.parf + PARF_SLV_ADDR_SPACE_SIZE, 0u);
	wr(pcie.parf + PARF_SLV_ADDR_SPACE_SIZE_HI, 0x80000000u);
	wr(pcie.parf + PARF_SYS_CTRL, rd(pcie.parf + PARF_SYS_CTRL) & ~(1u << 29));
	wr(pcie.parf + PARF_MHI_CLOCK_RESET_CTRL, rd(pcie.parf + PARF_MHI_CLOCK_RESET_CTRL) | (1u << 4));
	wr(pcie.parf + PARF_PM_CTRL, rd(pcie.parf + PARF_PM_CTRL) & ~(1u << 5));
	wr(pcie.parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2, rd(pcie.parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2) | (1u << 31));
	wr(pcie.parf + PARF_Q2A_FLUSH, 0u);

	/* Step 6: Replay exact 199-triplet SM8850 QMP Gen3x2 v4.5 PHY sequence (SW_RESET/START after PIPE mux). */
	pcie.phy_powered = true;
	for (unsigned i = 0; i < (unsigned)(sizeof(sm8850_qmp_phy_seq) / sizeof(sm8850_qmp_phy_seq[0])); i++) {
		uint16_t off = sm8850_qmp_phy_seq[i].off;

		if (off == QPHY_SM8850_PCS_SW_RESET || off == QPHY_SM8850_PCS_START_CTRL) {
			continue;
		}
		wr(pcie.phy + off, sm8850_qmp_phy_seq[i].val);
		if (sm8850_qmp_phy_seq[i].delay_us != 0u) {
			pcie_wait_us(sm8850_qmp_phy_seq[i].delay_us);
		}
	}

	/* Switch PIPE mux from TCXO (2) -> PHY PIPE (0), then deassert SW_RESET and start PHY. */
	wr(pcie.gcc + GCC_SM8850_PCIE0_PIPE_MUX, rd(pcie.gcc + GCC_SM8850_PCIE0_PIPE_MUX) & ~3u);
	wr(pcie.phy + QPHY_SM8850_PCS_SW_RESET, 0x00u);
	wr(pcie.phy + QPHY_SM8850_PCS_START_CTRL, 0x03u);
	pcie_wait_us(1000u);

	phy_ok = wait_mask_clear(pcie.phy + QPHY_SM8850_PCS_STATUS, QPHY_SM8850_PCS_PHYSTATUS_BIT, 500u, 100u);
	say("pcie0: QMP PHY %s (sts1414=%#x sts414=%#x pipe_cbcr=%#x)\n",
	    phy_ok ? "READY" : "TIMEOUT",
	    rd(pcie.phy + QPHY_SM8850_PCS_STATUS),
	    rd(pcie.phy + QPHY_SM8850_PCS_STATUS_ALT),
	    rd(pcie.gcc + GCC_SM8850_PCIE0_PIPE_CBCR));
	if (!phy_ok) {
		return false;
	}

	say("pcie0: PARF dev_type=%#x sys=%#x pm=%#x phy=%#x dbi=%#x/%#x atu=%#x/%#x slv=%#x/%#x ltssm=%#x\n",
	    rd(pcie.parf + PARF_DEVICE_TYPE), rd(pcie.parf + PARF_SYS_CTRL), rd(pcie.parf + PARF_PM_CTRL),
	    rd(pcie.parf + PARF_PHY_CTRL),
	    rd(pcie.parf + PARF_DBI_BASE_ADDR_HI), rd(pcie.parf + PARF_DBI_BASE_ADDR),
	    rd(pcie.parf + PARF_ATU_BASE_ADDR_HI), rd(pcie.parf + PARF_ATU_BASE_ADDR),
	    rd(pcie.parf + PARF_SLV_ADDR_SPACE_SIZE_HI), rd(pcie.parf + PARF_SLV_ADDR_SPACE_SIZE),
	    rd(pcie.parf + PARF_LTSSM));

	/*
	 * Step 7: Configure DWC Root Complex & verify RC Vendor/Device ID (expect 17cb:0123).
	 * Try 32-bit 0x40000000 (kaanapali.dtsi) first; if SM8850 NOC only decodes the vendor
	 * phone.dts 64-bit dm_core (0x04_0000_0000) / iatu (0x04_1000_0000) aperture, switch
	 * seamlessly to it.
	 */
	rc_cfg[0] = rd(pcie.dbi);
	if (rc_cfg[0] == 0xffffffffu || rc_cfg[0] == 0u) {
		vm_offset_t dbi64 = ml_io_map((vm_offset_t)PCIE_QCOM_VENDOR_DBI_PHYS, (vm_size_t)PCIE_QCOM_DBI_SIZE);
		vm_offset_t atu64 = ml_io_map((vm_offset_t)PCIE_QCOM_VENDOR_ATU_PHYS, (vm_size_t)PCIE_QCOM_ATU_SIZE);
		vm_offset_t cfg64 = ml_io_map((vm_offset_t)(PCIE_QCOM_VENDOR_DBI_PHYS + 0x100000ULL),
		    (vm_size_t)PCIE_QCOM_CFG0_SIZE);

		wr(pcie.parf + PARF_DBI_BASE_ADDR, (uint32_t)PCIE_QCOM_VENDOR_DBI_PHYS);
		wr(pcie.parf + PARF_DBI_BASE_ADDR_HI, (uint32_t)(PCIE_QCOM_VENDOR_DBI_PHYS >> 32));
		wr(pcie.parf + PARF_ATU_BASE_ADDR, (uint32_t)PCIE_QCOM_VENDOR_ATU_PHYS);
		wr(pcie.parf + PARF_ATU_BASE_ADDR_HI, (uint32_t)(PCIE_QCOM_VENDOR_ATU_PHYS >> 32));
		pcie_wait_us(100u);
		if (dbi64 != 0 && atu64 != 0 && cfg64 != 0) {
			uint32_t id64 = rd(dbi64);

			say("pcie0: DBI32=%#x -> probed vendor DBI64(0x400000000)=%#x\n", rc_cfg[0], id64);
			if (id64 != 0xffffffffu && id64 != 0u) {
				pcie.dbi = dbi64;
				pcie.atu = atu64;
				pcie.cfg0 = cfg64;
				cfg0_phys = PCIE_QCOM_VENDOR_DBI_PHYS + 0x100000ULL;
			}
		}
	}
	for (unsigned i = 0; i < 16u; i++) {
		rc_cfg[i] = rd(pcie.dbi + i * 4u);
	}
	if (!pcie_qcom_parse_config_header(rc_cfg, &rc_id)) {
		say("pcie0: invalid Root Complex DBI header (%#x)\n", rc_cfg[0]);
		return false;
	}
	pcie.ep.rc_vendor_id = rc_id.vendor_id;
	pcie.ep.rc_device_id = rc_id.device_id;
	say("pcie0: Root Complex %04x:%04x (class %02x%02x%02x)\n",
	    rc_id.vendor_id, rc_id.device_id, rc_id.base_class, rc_id.subclass, rc_id.prog_if);

	wr(pcie.dbi + DBI_MISC_CONTROL_1, rd(pcie.dbi + DBI_MISC_CONTROL_1) | 1u);
	wr(pcie.dbi + DBI_CLASS_REV, (rd(pcie.dbi + DBI_CLASS_REV) & 0xffu) | 0x06040000u);
	wr(pcie.dbi + DBI_BUS_NUMBERS, 0x00010100u);
	wr(pcie.dbi + DBI_COMMAND, rd(pcie.dbi + DBI_COMMAND) | PCI_CMD_IO | PCI_CMD_MEM | PCI_CMD_BUS_MASTER);
	wr(pcie.dbi + DBI_LINK_CTL_STS, rd(pcie.dbi + DBI_LINK_CTL_STS) & ~3u); /* disable ASPM L0s/L1 */
	if (pcie_gen_cap >= 1u && pcie_gen_cap <= 3u) {
		wr(pcie.dbi + DBI_LINK_CAP, (rd(pcie.dbi + DBI_LINK_CAP) & ~0xfu) | pcie_gen_cap);
		wr(pcie.dbi + DBI_LINK_CTL2, (rd(pcie.dbi + DBI_LINK_CTL2) & ~0xfu) | pcie_gen_cap);
	}
	wr(pcie.dbi + DBI_MISC_CONTROL_1, rd(pcie.dbi + DBI_MISC_CONTROL_1) & ~1u);

	/* Step 8: Deassert PERST# HIGH (after 100 ms reset hold), enable PARF LTSSM, and poll for L0 (500 ms). */
	pcie_wait_ms(100u);
	pcie_gpio_drive(PCIE_QCOM_GPIO_PERST, true);
	pcie_wait_us(1000u);

	pcie.ltssm_enabled = true;
	wr(pcie.parf + PARF_LTSSM, rd(pcie.parf + PARF_LTSSM) | PARF_LTSSM_EN);
	for (uint32_t ms = 0; ms < 500u; ms++) {
		d0 = rd(pcie.dbi + DBI_PORT_DEBUG0);
		d1 = rd(pcie.dbi + DBI_PORT_DEBUG1);
		if ((d1 & (1u << 4)) != 0u && (d0 & PARF_LTSSM_STATE_MASK) == PARF_LTSSM_L0) {
			link_ok = true;
			break;
		}
		pcie_wait_ms(1u);
	}
	if (!link_ok) {
		say("pcie0: link training timeout (LTSSM=%#x debug1=%#x parf_ltssm=%#x)\n",
		    d0 & PARF_LTSSM_STATE_MASK, d1, rd(pcie.parf + PARF_LTSSM));
		return false;
	}
	{
		uint32_t lnk = rd(pcie.dbi + DBI_LINK_CTL_STS);

		pcie.ep.link_up = true;
		pcie.ep.link_speed = (uint8_t)((lnk >> 16) & 0xfu);
		pcie.ep.link_width = (uint8_t)((lnk >> 20) & 0x3fu);
		say("pcie0: link UP Gen%u x%u (LTSSM=%#x)\n", pcie.ep.link_speed, pcie.ep.link_width,
		    d0 & PARF_LTSSM_STATE_MASK);
	}

	/* Step 9: MANDATORY PARF BDF->SID LUT + APPS SMMU SID 0x1401 before any endpoint DMA/MSI. */
	for (uint32_t i = 0; i < 256u; i++) {
		wr(pcie.parf + PARF_BDF_TO_SID_TABLE_N(i), 0u);
	}
	if (pcie_qcom_bdf_to_sid_entry(PCIE_QCOM_BDF_EP, PCIE_QCOM_SID_EP, PCIE_QCOM_SID_BASE, &sid_slot, &sid_entry)) {
		wr(pcie.parf + PARF_BDF_TO_SID_TABLE_N(sid_slot), sid_entry);
		wr(pcie.parf + PARF_BDF_TO_SID_CFG, rd(pcie.parf + PARF_BDF_TO_SID_CFG) & ~1u);
		pcie.ep.smmu_sid = PCIE_QCOM_SID_EP;
		say("pcie0: BDF->SID slot=%#x entry=%#x cfg=%#x\n", sid_slot, sid_entry, rd(pcie.parf + PARF_BDF_TO_SID_CFG));
	}
	(void)pcie_smmu_bypass_sid(PCIE_QCOM_SID_EP);

	/* Step 10: Program iATU Outbound Region 0 (CFG0 -> Bus 1 Dev 0 Fn 0) and read WCN786x EP ID. */
	if (!pcie_qcom_compute_iatu_cfg0(0u, cfg0_phys, PCIE_QCOM_CFG0_SIZE, 1u, 0u, 0u, &r_cfg0) ||
	    !pcie_program_iatu(&r_cfg0)) {
		say("pcie0: iATU CFG0 setup failed\n");
		return false;
	}
	pcie.iatu_enabled = true;
	pcie_wait_us(100u);

	for (unsigned i = 0; i < 16u; i++) {
		ep_cfg[i] = rd(pcie.cfg0 + i * 4u);
	}
	if (!pcie_qcom_parse_config_header(ep_cfg, &ep_id)) {
		say("pcie0: no endpoint response at 01:00.0 (id=%#x)\n", ep_cfg[0]);
		return false;
	}
	pcie.ep.ep_vendor_id = ep_id.vendor_id;
	pcie.ep.ep_device_id = ep_id.device_id;
	pcie.ep.cfg0_va = (uintptr_t)pcie.cfg0;
	say("pcie0: Endpoint 01:00.0 = %04x:%04x (class %02x%02x%02x)\n",
	    ep_id.vendor_id, ep_id.device_id, ep_id.base_class, ep_id.subclass, ep_id.prog_if);
	if (ep_id.vendor_id != PCIE_VENDOR_QCOM) {
		say("pcie0: unexpected vendor %04x (expected %04x)\n", ep_id.vendor_id, PCIE_VENDOR_QCOM);
		return false;
	}

	/* Step 11: Size & place 64-bit BAR0 inside 32-bit MEM window [0x40300000, 0x44000000). */
	raw_bar0 = rd(pcie.cfg0 + DBI_BAR0_LO);
	wr(pcie.cfg0 + DBI_BAR0_LO, 0xffffffffu);
	wr(pcie.cfg0 + DBI_BAR0_HI, 0xffffffffu);
	mask_lo = rd(pcie.cfg0 + DBI_BAR0_LO);
	mask_hi = rd(pcie.cfg0 + DBI_BAR0_HI);
	if (!pcie_qcom_size_bar(raw_bar0, mask_lo, mask_hi, PCIE_QCOM_MEM_PHYS, PCIE_QCOM_MEM_SIZE, &bar0) ||
	    !pcie_qcom_rp_mem_base_limit(bar0.phys_base, bar0.size, &rp_mem_reg)) {
		say("pcie0: BAR0 sizing failed (raw=%#x mask=%#x/%#x)\n", raw_bar0, mask_hi, mask_lo);
		return false;
	}

	wr(pcie.cfg0 + DBI_BAR0_LO, (uint32_t)bar0.phys_base | (bar0.is_64bit ? 4u : 0u));
	wr(pcie.cfg0 + DBI_BAR0_HI, (uint32_t)(bar0.phys_base >> 32));
	wr(pcie.dbi + DBI_MEM_BASE_LIMIT, rp_mem_reg);

	if (!pcie_qcom_compute_iatu_mem(1u, bar0.phys_base, bar0.phys_base, bar0.size, &r_mem) ||
	    !pcie_program_iatu(&r_mem)) {
		say("pcie0: iATU MEM setup failed\n");
		return false;
	}
	pcie.ep_cmd_enabled = true;
	wr(pcie.cfg0 + DBI_COMMAND, rd(pcie.cfg0 + DBI_COMMAND) | PCI_CMD_MEM | PCI_CMD_BUS_MASTER);
	pcie_wait_us(100u);

	{
		vm_size_t map_len = (vm_size_t)(bar0.size > 0x100000ULL ? 0x100000ULL : bar0.size);

		pcie.bar0 = ml_io_map((vm_offset_t)bar0.phys_base, map_len);
		if (pcie.bar0 == 0) {
			say("pcie0: failed to map BAR0 at %#llx\n", (unsigned long long)bar0.phys_base);
			return false;
		}
		pcie.ep.bar0_mapped = true;
		pcie.ep.bar0_phys = bar0.phys_base;
		pcie.ep.bar0_size = bar0.size;
		pcie.ep.bar0_va = (uintptr_t)pcie.bar0;
		say("pcie0: WCN786x found: vid=%#06x did=%#06x bar0=%#llx (size=%#llx)\n",
		    ep_id.vendor_id, ep_id.device_id,
		    (unsigned long long)bar0.phys_base, (unsigned long long)bar0.size);
	}

	/* Probe MHI/BHI identification registers over BAR0 (read-only). */
	{
		uint32_t reglen = rd(pcie.bar0 + MHI_REG_REGLEN);
		uint32_t ver = rd(pcie.bar0 + MHI_REG_VER);
		uint32_t bhi = rd(pcie.bar0 + MHI_REG_BHIOFF);
		uint32_t bhie = rd(pcie.bar0 + MHI_REG_BHIEOFF);
		uint32_t soc = rd(pcie.bar0 + MHI_TCSR_SOC_HW_VERSION);
		uint32_t ee = (bhi >= 0x100u && bhi < 0x100000u - 0x40u) ? rd(pcie.bar0 + bhi + BHI_REG_EXECENV) : 0xffffffffu;

		pcie.ep.soc_hw_version = soc;
		say("pcie0: MHI reglen=%#x ver=%#x bhi=%#x bhie=%#x ee=%u soc_hw_ver=%#x\n",
		    reglen, ver, bhi, bhie, ee, soc);
	}
	return true;
}

/* ---- MHI/BHI/BHIE Firmware Upload & IPCR Bring-Up (pcie_wifi=3) -------------------------------- */

static uint32_t
bar0_rd32_cb(void *ctx, uint32_t reg)
{
	vm_offset_t base = *(vm_offset_t *)ctx;

	return rd(base + reg);
}

static void
bar0_wr32_cb(void *ctx, uint32_t reg, uint32_t val)
{
	vm_offset_t base = *(vm_offset_t *)ctx;

	wr(base + reg, val);
}

static void
bar0_sleep_cb(void *ctx __unused, uint32_t us)
{
	pcie_wait_us(us);
}

static void
pcie_configure_ep_msi_sink(uint64_t sink_pa)
{
	uint8_t cap = (uint8_t)(rd(pcie.cfg0 + DBI_CAP_PTR) & 0xfcu);

	for (unsigned guard = 0; cap >= 0x40u && guard < 48u; guard++) {
		uint32_t w = rd(pcie.cfg0 + cap);
		uint8_t id = (uint8_t)(w & 0xffu);
		uint8_t next = (uint8_t)((w >> 8) & 0xfcu);

		if (id == PCI_CAP_ID_EXP) {
			/* Keep ASPM off while loading firmware. */
			wr(pcie.cfg0 + cap + 0x10u, rd(pcie.cfg0 + cap + 0x10u) & ~3u);
		} else if (id == PCI_CAP_ID_MSI) {
			bool is64 = ((w >> 16) & 0x80u) != 0u;

			wr(pcie.cfg0 + cap + 4u, (uint32_t)sink_pa);
			if (is64) {
				wr(pcie.cfg0 + cap + 8u, (uint32_t)(sink_pa >> 32));
				wr(pcie.cfg0 + cap + 0x0cu, 0u);
			} else {
				wr(pcie.cfg0 + cap + 8u, 0u);
			}
			/* Enable MSI with 4/32 vectors in polling sink mode. */
			wr(pcie.cfg0 + cap, (w & 0xffffu) | ((((w >> 16) & ~0x70u) | 0x20u | 1u) << 16));
		}
		cap = next;
	}
}

/*
 * Device-GRE / write-combined DMA-safe zero & copy helpers.
 * XNU's bzero/memset/memcpy emit arm64 `dc zva` or unaligned SIMD stores, which trap with
 * Alignment Fault (ESR 0x96000061) on ml_io_map_wcomb() (Device-GRE) mappings.
 */
static void
pcie_dma_zero(vm_offset_t dst_va, size_t len)
{
	volatile uint8_t *p = (volatile uint8_t *)dst_va;

	while (len != 0u && (((uintptr_t)p) & 7u) != 0u) {
		*p++ = 0u;
		len--;
	}
	{
		volatile uint64_t *p64 = (volatile uint64_t *)(uintptr_t)p;

		while (len >= 8u) {
			*p64++ = 0ULL;
			len -= 8u;
		}
		p = (volatile uint8_t *)(uintptr_t)p64;
	}
	while (len != 0u) {
		*p++ = 0u;
		len--;
	}
#if defined(__arm64__) || defined(__aarch64__)
	__asm__ volatile ("dsb sy" ::: "memory");
#endif
}

static void
pcie_dma_copy(vm_offset_t dst_va, const uint8_t *src, size_t len)
{
	volatile uint8_t *d = (volatile uint8_t *)dst_va;

	while (len != 0u && (((uintptr_t)d) & 7u) != 0u) {
		*d++ = *src++;
		len--;
	}
	if ((((uintptr_t)src) & 7u) == 0u) {
		volatile uint64_t *d64 = (volatile uint64_t *)(uintptr_t)d;
		const uint64_t *s64 = (const uint64_t *)(uintptr_t)src;

		while (len >= 8u) {
			*d64++ = *s64++;
			len -= 8u;
		}
		d = (volatile uint8_t *)(uintptr_t)d64;
		src = (const uint8_t *)(uintptr_t)s64;
	} else if ((((uintptr_t)src) & 3u) == 0u) {
		volatile uint32_t *d32 = (volatile uint32_t *)(uintptr_t)d;
		const uint32_t *s32 = (const uint32_t *)(uintptr_t)src;

		while (len >= 4u) {
			*d32++ = *s32++;
			len -= 4u;
		}
		d = (volatile uint8_t *)(uintptr_t)d32;
		src = (const uint8_t *)(uintptr_t)s32;
	}
	while (len != 0u) {
		*d++ = *src++;
		len--;
	}
#if defined(__arm64__) || defined(__aarch64__)
	__asm__ volatile ("dsb sy" ::: "memory");
#endif
}

/*
 * WCN786x Peach (17cb:110e) MHI/BHI/BHIE firmware upload (pcie_wifi=3).
 *
 * Verified directly against Xiaomi 17 vendor_boot_b.img mhi.ko (mhi_fw_load_handler):
 *   Peach uses `tme_supported_image = true` with FBC `amss20.bin` (SBL ELF at 0..0x80000,
 *   Mission Mode AMSS ELF at +0x80000). BHI downloads the first 512 KiB SBL while ee=0 (PBL),
 *   and once SBL enters ee=1 + M0, BHIE TXVEC MUST skip sbl_size (0x80000) and start directly
 *   at the AMSS ELF (`seg_pas[1..]`, `fw_size - 0x80000`).
 */
static bool
pcie_boot_mhi_firmware(void)
{
	struct hakios_mhi_io io = {
		.read32   = bar0_rd32_cb,
		.write32  = bar0_wr32_cb,
		.sleep_us = bar0_sleep_cb,
		.ctx      = &pcie.bar0,
		.bar_size = (uint32_t)(pcie.ep.bar0_size > 0x100000ULL ? 0x100000ULL : pcie.ep.bar0_size),
	};
	struct hakios_mhi_fw_names fw_names;
	uint64_t low_pa = 0u, low_mb = 0u;
	uint64_t fw_size = 0u;
	const uint8_t *fw_bytes;
	vm_offset_t dma_va;
	uint64_t dma_pa, dma_len, dma_cur = 0u;
	uint64_t seg_pas[32];
	uint32_t seg_count, table_entries, bhie_img_size;
	const uint64_t *bhie_seg_pas;
	uint32_t bhie_seg_count;
	bool tme_skip_sbl;
	struct hakios_bhie_vec_entry *table_va;
	uint64_t table_pa, ctx_pa, sink_pa, ipcr_pa;
	uint8_t *ctx_va, *ipcr_va;
	uint32_t ctx_need, ipcr_need;

	if (!pcie.ep.bar0_mapped || pcie.bar0 == 0) {
		return false;
	}
	if (hakios_mhi_open(&pcie.mhi, &io) != 0) {
		say("pcie0: MHI open failed (%s)\n", hakios_mhi_err_name(pcie.mhi.error));
		return false;
	}
	pcie.mhi_opened = true;
	hakios_mhi_fw_names(pcie.mhi.soc_hw_ver, &fw_names);

	/* Look up Peach firmware in ramdisk image (prefer amss20.bin, fallback tmel_peach_20.elf). */
	fw_bytes = hakios_image_file("fw/peach", fw_names.amss, &fw_size, NULL);
	if (fw_bytes == NULL) {
		fw_bytes = hakios_image_file("fw", fw_names.amss, &fw_size, NULL);
	}
	if (fw_bytes == NULL) {
		fw_bytes = hakios_image_file("fw", fw_names.sbl_tmel, &fw_size, NULL);
	}
	if (fw_bytes == NULL || fw_size == 0u || fw_size > (16u << 20)) {
		say("pcie0: MHI firmware %s not found in ramdisk image (skipping upload)\n", fw_names.amss);
		return false;
	}

	if (!PE_parse_boot_argn("lowdma", &low_pa, sizeof(low_pa)) ||
	    !PE_parse_boot_argn("lowdma_mb", &low_mb, sizeof(low_mb)) ||
	    low_pa == 0u || low_mb < 16u || low_pa + (low_mb << 20) > 0x100000000ULL) {
		say("pcie0: lowdma/lowdma_mb < 4 GB required for MHI DMA\n");
		return false;
	}
	dma_pa = low_pa + (4ULL << 20);
	dma_len = (low_mb - 4ULL) << 20;
	dma_va = ml_io_map_wcomb((vm_offset_t)dma_pa, (vm_size_t)dma_len);
	if (dma_va == 0) {
		return false;
	}

	seg_count = (uint32_t)((fw_size + MHI_BHIE_DEFAULT_SEG_SIZE - 1u) / MHI_BHIE_DEFAULT_SEG_SIZE);
	if (seg_count == 0u || seg_count > 32u) {
		return false;
	}
	for (uint32_t i = 0; i < seg_count; i++) {
		/* Align the physical address (dma_pa + seg_off), not just the offset, to 512 KiB. */
		uint64_t aligned_pa = (dma_pa + dma_cur + MHI_BHIE_DEFAULT_SEG_SIZE - 1u) &
		                      ~(uint64_t)(MHI_BHIE_DEFAULT_SEG_SIZE - 1u);
		uint64_t seg_off = aligned_pa - dma_pa;
		uint32_t chunk = (uint32_t)MIN((uint64_t)MHI_BHIE_DEFAULT_SEG_SIZE, fw_size - (uint64_t)i * MHI_BHIE_DEFAULT_SEG_SIZE);

		if (seg_off + MHI_BHIE_DEFAULT_SEG_SIZE > dma_len) {
			return false;
		}
		seg_pas[i] = aligned_pa;
		pcie_dma_zero(dma_va + (vm_offset_t)seg_off, MHI_BHIE_DEFAULT_SEG_SIZE);
		pcie_dma_copy(dma_va + (vm_offset_t)seg_off, fw_bytes + (size_t)i * MHI_BHIE_DEFAULT_SEG_SIZE, chunk);
		dma_cur = seg_off + MHI_BHIE_DEFAULT_SEG_SIZE;
	}

	ctx_need = hakios_mhi_context_area_size();
	ipcr_need = hakios_mhi_ipcr_area_size();
	dma_cur = (dma_cur + 4095ULL) & ~4095ULL;
	if (dma_cur + 4096u + 4096u + ctx_need + ipcr_need > dma_len) {
		return false;
	}

	table_pa = dma_pa + dma_cur;
	table_va = (struct hakios_bhie_vec_entry *)(dma_va + (vm_offset_t)dma_cur);
	pcie_dma_zero(dma_va + (vm_offset_t)dma_cur, 4096u);
	dma_cur += 4096u;

	sink_pa = dma_pa + dma_cur;
	pcie_dma_zero(dma_va + (vm_offset_t)dma_cur, 4096u);
	dma_cur += 4096u;

	ctx_pa = dma_pa + dma_cur;
	ctx_va = (uint8_t *)(dma_va + (vm_offset_t)dma_cur);
	dma_cur += ctx_need;

	ipcr_pa = dma_pa + dma_cur;
	ipcr_va = (uint8_t *)(dma_va + (vm_offset_t)dma_cur);

	/*
	 * TME-supported FBC images on WCN786x Peach (17cb:110e) carry the SBL ELF in [0..512 KiB)
	 * and the Mission Mode AMSS ELF starting at +0x80000: skip SBL in the BHIE TXVEC table.
	 */
	tme_skip_sbl = (pcie.ep.ep_device_id == PCIE_DEVICE_WCN786X_PEACH) &&
	               (seg_count > 1u) && (fw_size > MHI_BHI_SBL_MAX_SIZE) &&
	               (fw_bytes[MHI_BHI_SBL_MAX_SIZE + 0u] == 0x7fu) &&
	               (fw_bytes[MHI_BHI_SBL_MAX_SIZE + 1u] == 'E') &&
	               (fw_bytes[MHI_BHI_SBL_MAX_SIZE + 2u] == 'L') &&
	               (fw_bytes[MHI_BHI_SBL_MAX_SIZE + 3u] == 'F');
	if (tme_skip_sbl) {
		bhie_seg_pas = &seg_pas[1];
		bhie_seg_count = seg_count - 1u;
		bhie_img_size = (uint32_t)(fw_size - MHI_BHI_SBL_MAX_SIZE);
	} else {
		bhie_seg_pas = seg_pas;
		bhie_seg_count = seg_count;
		bhie_img_size = (uint32_t)fw_size;
	}

	table_entries = hakios_mhi_bhie_build_table(table_va, 4096u / (uint32_t)sizeof(*table_va),
	    bhie_seg_pas, bhie_seg_count, bhie_img_size, MHI_BHIE_DEFAULT_SEG_SIZE);
	if (table_entries == 0u) {
		return false;
	}
#if defined(__arm64__) || defined(__aarch64__)
	__asm__ volatile ("dsb sy" ::: "memory");
#endif

	pcie_configure_ep_msi_sink(sink_pa);
	if (!hakios_mhi_init_contexts(&pcie.mhi, ctx_va, ctx_pa, ctx_need)) {
		return false;
	}

	say("pcie0: MHI booting %s (%llu bytes, tme_skip_sbl=%u, bhie=%u bytes/%u segs, sink=%#llx)\n",
	    fw_names.amss, (unsigned long long)fw_size, tme_skip_sbl ? 1u : 0u,
	    bhie_img_size, table_entries, (unsigned long long)sink_pa);
	if (!hakios_mhi_boot_run(&pcie.mhi, 0u,
	    seg_pas[0], (uint32_t)MIN((uint64_t)MHI_BHI_SBL_MAX_SIZE, fw_size),
	    table_pa, table_entries * (uint32_t)sizeof(*table_va), 0x5eedu, 10000u)) {
		uint32_t bhi = pcie.mhi.bhi_off;
		uint32_t bhie = pcie.mhi.bhie_off;

		say("pcie0: MHI boot failed at %s (%s, ee=%u state=%u ver=%#x sts=%#x bhi_sts=%#x err=%#x dbg=%#x/%#x/%#x txvec=%#x ev=%u)\n",
		    hakios_mhi_phase_name(pcie.mhi.failed_phase),
		    hakios_mhi_err_name(pcie.mhi.error),
		    pcie.mhi.ee, pcie.mhi.state,
		    rd(pcie.bar0 + MHI_REG_VER), rd(pcie.bar0 + MHI_REG_STATUS),
		    rd(pcie.bar0 + bhi + BHI_REG_STATUS), rd(pcie.bar0 + bhi + BHI_REG_ERRCODE),
		    rd(pcie.bar0 + bhi + BHI_REG_ERRDBG1), rd(pcie.bar0 + bhi + BHI_REG_ERRDBG2),
		    rd(pcie.bar0 + bhi + BHI_REG_ERRDBG3), rd(pcie.bar0 + bhie + BHIE_REG_TXVECSTATUS),
		    pcie.mhi.total_events);
		return false;
	}
	say("pcie0: MHI MISSION_MODE reached (ee=%u state=%u ver=%#x chdb=%#x erdb=%#x events=%u)\n",
	    pcie.mhi.ee, pcie.mhi.state, rd(pcie.bar0 + MHI_REG_VER),
	    pcie.mhi.chdb_off, pcie.mhi.erdb_off, pcie.mhi.total_events);

	if (!hakios_mhi_ipcr_open(&pcie.mhi, ipcr_va, ipcr_pa, ipcr_need, 2000u)) {
		say("pcie0: MHI IPCR channels 20/21 open failed (ch=%u cmd_comp=%u last_cc=%u ev=%u last_ev=%#x/%#x st=%u)\n",
		    pcie.mhi.failed_ch, pcie.mhi.cmd_completions, pcie.mhi.last_cmd_cc,
		    pcie.mhi.total_events, pcie.mhi.last_ev_dw2, pcie.mhi.last_ev_dw3,
		    hakios_mhi_read_state(&pcie.mhi));
		return false;
	}
	say("pcie0: MHI IPCR/QMI channels 20/21 ready (cmd_comp=%u ev=%u chdb=%#x erdb=%#x)\n",
	    pcie.mhi.cmd_completions, pcie.mhi.total_events, pcie.mhi.chdb_off, pcie.mhi.erdb_off);
	return true;
}

/* ---- Worker Thread & Public Lifecycle ---------------------------------------------------------- */

static void
pcie_qcom_worker(void *arg __unused, wait_result_t wr_arg __unused)
{
	thread_set_thread_name(current_thread(), "pcie0-wcn786x");

	if (!pcie_map_base()) {
		say("pcie0: base MMIO map failed\n");
		goto done;
	}

	if (pcie_level == 1u) {
		pcie_survey_readonly();
	} else if (pcie_level >= 2u) {
		bool ok = pcie_bringup_link();

		if (ok && pcie_level >= 3u) {
			ok = pcie_boot_mhi_firmware();
		}
		if (!ok || pcie_keep == 0u) {
			pcie_power_down();
		}
	}

done:
	say("pcie0: done (pcie_wifi=%u)\n", pcie_level);
	if (pcie_return_after != 0u && !__atomic_load_n(&pcie_leaving, __ATOMIC_RELAXED)) {
		if (pcie_active) {
			pcie_power_down();
		}
		loader_return();
	}
	(void)thread_terminate(current_thread());
}

void
hakios_pcie_qcom_init(void)
{
	thread_t th = NULL;

	pcie_level = 0u;
	pcie_return_after = 0u;
	pcie_keep = 0u;
	pcie_gen_cap = 0u;

	if (!PE_parse_boot_argn("pcie_wifi", &pcie_level, sizeof(pcie_level)) || pcie_level == 0u) {
		return;
	}
	(void)PE_parse_boot_argn("pcie_return", &pcie_return_after, sizeof(pcie_return_after));
	(void)PE_parse_boot_argn("pcie_keep", &pcie_keep, sizeof(pcie_keep));
	(void)PE_parse_boot_argn("pcie_gen", &pcie_gen_cap, sizeof(pcie_gen_cap));

	if (kernel_thread_start(pcie_qcom_worker, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}

void
hakios_pcie_qcom_quiesce(void)
{
	__atomic_store_n(&pcie_leaving, true, __ATOMIC_RELEASE);
	if (pcie_active) {
		pcie_power_down();
	}
}

bool
hakios_pcie_qcom_get_endpoint(struct pcie_qcom_endpoint *out)
{
	if (out == NULL || !pcie.ep.link_up) {
		return false;
	}
	*out = pcie.ep;
	return true;
}
