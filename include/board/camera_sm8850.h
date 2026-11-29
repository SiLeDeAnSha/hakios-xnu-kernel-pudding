/*
 * SM8850 (Kaanapali / Xiaomi 17 "pudding") Titan Camera standalone bring-up header.
 *
 * Verified against:
 *   - Xiaomi 17 device tree dump (phone.dts) & Android getprop.txt
 *   - Real Xiaomi 17 /odm/lib64/camera/com.qti.sensormodule.pudding_*.bin (Parameter Parser V6.0.7)
 *   - Upstream Linux drivers/clk/qcom/{gcc,cambistmclkcc,camcc}-kaanapali.c
 *   - Upstream Linux drivers/regulator/qcom-rpmh-regulator.c (pm8010_vreg_data)
 *   - Upstream Linux drivers/media/platform/qcom/camss/{camss-tpg-gen1,camss-csid-gen3}.c
 *
 * Pure C header (no XNU-only includes) so host unit tests (workbench/camera_sm8850_test.c) can
 * validate PM8010 voltage/selector math, power-up/down ordering, and TPG/CSID register planning.
 */
#ifndef _SYS_BOARD_CAMERA_SM8850_H_
#define _SYS_BOARD_CAMERA_SM8850_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- SM8850 Camera Physical Bases (verified from pudding phone.dts) -------------------------------- */

#define CAM8850_GCC_PHYS                0x00100000UL
#define CAM8850_GCC_SIZE                0x001f0000UL
#define CAM8850_BIST_MCLK_PHYS          0x01760000UL    /* cambistmclkcc@1760000 */
#define CAM8850_BIST_MCLK_SIZE          0x00006000UL
#define CAM8850_CAMCC_PHYS              0x0956d000UL    /* camcc@956d000 */
#define CAM8850_CAMCC_SIZE              0x00080000UL
#define CAM8850_TPG13_PHYS              0x093fd000UL    /* cam_csiphy_tpg13@93fd000 (qcom,cam-tpg104, phy-id 0) */
#define CAM8850_TPG13_SIZE              0x00000400UL
#define CAM8850_CSID_LITE0_PHYS         0x092d3000UL    /* cam_csid_lite0@92d3000 (qcom,csid-lite1080) */
#define CAM8850_CSID_LITE0_SIZE         0x00003880UL
#define CAM8850_VFE_LITE0_PHYS          0x092dc000UL    /* cam_vfe_lite0@92dc000 (qcom,vfe-lite1080, BUS_WR) */
#define CAM8850_VFE_LITE0_SIZE          0x00009000UL
#define CAM8850_CSIPHY2_PHYS            0x09527000UL    /* csiphy2@9527000 (cam-sensor2 Ultra-Wide OV50M40) */
#define CAM8850_CSIPHY2_SIZE            0x00002000UL
#define CAM8850_SMMU_IFE_SID            0x1c00u         /* msm_cam_smmu_ife: iommus = <&apps_smmu 0x1c00 0x0> */
#define CAM8850_SMMU_IFE_MASK           0x0000u

/* ---- GCC Camera Clock Offsets (gcc-kaanapali.c) ---------------------------------------------------- */

#define CAM8850_GCC_CAMERA_BCR          0x26000u
#define CAM8850_GCC_CAMERA_AHB_CBCR     0x26004u
#define CAM8850_GCC_CAMERA_HF_AXI_CBCR  0x26014u
#define CAM8850_GCC_CAMERA_SF_AXI_CBCR  0x26028u
#define CAM8850_GCC_CAMERA_XO_CBCR      0x2603cu
#define CAM8850_GCC_BIST_MCLK_AHB_CBCR  0xa0004u        /* required before touching cambistmclkcc@1760000 */

/* ---- cambistmclkcc@1760000 Offsets (cambistmclkcc-kaanapali.c) ------------------------------------- */

#define CAM8850_BIST_SLEEP_CBCR         0x40e0u         /* SM8850 offset (was 0x40f8 on SM8750) */
#define CAM8850_BIST_MCLK_CMD_RCGR(n)   (0x4000u + 0x1cu * (uint32_t)(n))
#define CAM8850_BIST_MCLK_CFG_RCGR(n)   (0x4004u + 0x1cu * (uint32_t)(n))
#define CAM8850_BIST_MCLK_M(n)          (0x4008u + 0x1cu * (uint32_t)(n))
#define CAM8850_BIST_MCLK_N(n)          (0x400cu + 0x1cu * (uint32_t)(n))
#define CAM8850_BIST_MCLK_D(n)          (0x4010u + 0x1cu * (uint32_t)(n))
#define CAM8850_BIST_MCLK_CBCR(n)       (0x4018u + 0x1cu * (uint32_t)(n))

/* ---- camcc@956d000 Offsets (camcc-kaanapali.c) ----------------------------------------------------- */

#define CAM8850_CAMCC_TITAN_TOP_GDSCR       0x21334u    /* PD 5: SW_COLLAPSE bit 0 */
#define CAM8850_CAMCC_TITAN_TOP_CFG_GDSCR   0x21338u    /* POLL_CFG_GDSCR: PWR_ON bit 31 */
#define CAM8850_CAMCC_TFE0_GDSCR            0x21004u
#define CAM8850_CAMCC_TFE1_GDSCR            0x21080u
#define CAM8850_CAMCC_TFE2_GDSCR            0x210e4u

#define CAM8850_CAMCC_CORE_AHB_CBCR         0x21348u    /* BRANCH_HALT_DELAY */
#define CAM8850_CAMCC_XO_CMD_RCGR           0x2134cu    /* P_BI_TCXO = 0 */
#define CAM8850_CAMCC_GDSC_CBCR             0x21364u
#define CAM8850_CAMCC_SLEEP_CBCR            0x21368u
#define CAM8850_CAMCC_CAM_TOP_FAST_AHB_CBCR 0x2136cu
#define CAM8850_CAMCC_CAM_TOP_AHB_CBCR      0x2137cu
#define CAM8850_CAMCC_DRV_XO_CBCR           0x21390u
#define CAM8850_CAMCC_DRV_AHB_CBCR          0x21398u
#define CAM8850_CAMCC_CAMNOC_CTRL           0x212f4u    /* camcc-canoe.ko probe writes 0xc1 */
#define CAM8850_CAMCC_CAMNOC_CRIT_CBCR      0x21308u    /* camcc-canoe.ko probe critical CBCR */
#define CAM8850_CAMCC_CAMNOC_XO_CBCR        0x2130cu

#define CAM8850_CAMCC_FAST_AHB_CMD_RCGR     0x200dcu    /* parent of cam_top_fast_ahb */
#define CAM8850_CAMCC_SLOW_AHB_CMD_RCGR     0x20100u
#define CAM8850_CAMCC_CPHY_RX_CMD_RCGR      0x21064u
#define CAM8850_CAMCC_CSID_CSIPHY_RX_CBCR   0x20020u
#define CAM8850_CAMCC_CSI2PHYTIMER_CMD_RCGR 0x20044u
#define CAM8850_CAMCC_CSI2PHYTIMER_CBCR     0x2005cu
#define CAM8850_CAMCC_CSIPHY2_CBCR          0x20060u

#define CAM8850_CAMCC_IFE_LITE_CMD_RCGR     0x21144u
#define CAM8850_CAMCC_IFE_LITE_CBCR         0x2115cu
#define CAM8850_CAMCC_CAMNOC_RT_IFE_LITE_CBCR 0x2116cu
#define CAM8850_CAMCC_IFE_LITE_CSID_CMD_RCGR 0x21170u
#define CAM8850_CAMCC_IFE_LITE_CSID_CBCR    0x21188u
#define CAM8850_CAMCC_IFE_LITE_CPHY_RX_CBCR 0x21198u
#define CAM8850_CAMCC_IFE_LITE_AHB_CBCR     0x2119cu

#define CAM8850_CAMCC_CAMNOC_RT_AXI_CMD_RCGR 0x212ccu
#define CAM8850_CAMCC_CAMNOC_RT_AXI_CBCR    0x212e4u
#define CAM8850_CAMCC_CAMNOC_NRT_AXI_CBCR   0x212f8u

#define CAM8850_CBCR_ENABLE                 (1u << 0)
#define CAM8850_CBCR_CLK_OFF                (1u << 31)
#define CAM8850_RCG_CMD_UPDATE              (1u << 0)
#define CAM8850_RCG_CMD_ROOT_EN             (1u << 1)
#define CAM8850_RCG_CMD_ROOT_OFF            (1u << 31)
#define CAM8850_RCG_CFG_HW_CLK_CTRL         (1u << 20)
#define CAM8850_GDSCR_SW_COLLAPSE           (1u << 0)
#define CAM8850_GDSCR_PWR_ON                (1u << 31)
#define CAM8850_CFG_GDSCR_PWR_DN_DONE       (1u << 15)  /* Linux gdsc.c GDSC_POWER_DOWN_COMPLETE */
#define CAM8850_CFG_GDSCR_PWR_UP_DONE       (1u << 16)  /* Linux gdsc.c GDSC_POWER_UP_COMPLETE */

/* SM8850 TLMM EGPIO bits (pinctrl-msm.c): BIT(11)=EGPIO_PRESENT, BIT(12)=EGPIO_ENABLE (1=APPS, 0=REMOTE/AON) */
#define CAM8850_TLMM_EGPIO_PRESENT          (1u << 11)
#define CAM8850_TLMM_EGPIO_ENABLE           (1u << 12)
#define CAM8850_TLMM_EGPIO_MASK             (CAM8850_TLMM_EGPIO_PRESENT | CAM8850_TLMM_EGPIO_ENABLE)

/* ---- PM8010 Camera PMICs on SPMI-1 (pm8010@c = pm8010_m, pm8010@d = pm8010_n) ---------------------- */

#define CAM8850_SPMI_BUS                    1u
#define CAM8850_PM8010_M_SID                0x0cu
#define CAM8850_PM8010_N_SID                0x0du
#define CAM8850_PM8010_LDO_COUNT            7u

#define PM8010_PERIPH_ECID                  0x01u
#define PM8010_PERIPH_TEMP_ALARM            0x24u
#define PM8010_PERIPH_LDO(n)                ((uint8_t)(0x40u + ((n) - 1u)))     /* n = 1..7 -> 0x40..0x46 */
#define PM8010_PPID(sid, periph)            ((uint16_t)(((uint16_t)(sid) << 8) | (uint16_t)(periph)))

/* PMIC5 LDO register offsets within each LDO peripheral (0x4000..0x4600) */
#define PM8010_REG_REV1                     0x00u
#define PM8010_REG_REV2                     0x01u
#define PM8010_REG_TYPE                     0x04u       /* expected 0x21 (LDO) */
#define PM8010_REG_SUBTYPE                  0x05u
#define PM8010_REG_STATUS1                  0x08u
#define  PM8010_STATUS1_VREG_READY          0x80u
#define  PM8010_STATUS1_OCP                 0x20u
#define  PM8010_STATUS1_MODE_MASK           0x07u
#define PM8010_REG_VSET_LB                  0x40u       /* direct mV LSB (aligned to hardware step) */
#define PM8010_REG_VSET_UB                  0x41u       /* direct mV MSB */
#define PM8010_REG_MODE_CTL                 0x45u
#define  PM8010_MODE_LPM                    0x04u
#define  PM8010_MODE_NPM                    0x07u
#define PM8010_REG_EN_CTL                   0x46u
#define  PM8010_EN_CTL_ENABLE               0x80u

/* RPMh VRM register offsets relative to cmd_db base address (Qualcomm VRM ABI) */
#define CAM8850_VRM_VOLTAGE_OFF             0x00u       /* mV */
#define CAM8850_VRM_ENABLE_OFF              0x04u       /* 0 or 1 */
#define CAM8850_VRM_MODE_OFF                0x08u       /* PMIC5 mode (4=LPM, 7=NPM) */

enum pm8010_ldo_class {
	PM8010_CLASS_INVALID   = 0,
	PM8010_CLASS_NLDO502   = 1,     /* LDO1, LDO2: 528..1544 mV, step 8 mV (sel 0..127) */
	PM8010_CLASS_PLDO502LN = 2,     /* LDO3, LDO4: 1800..2200 mV (step 200, sel 0..2) & 2608..3040 mV (step 16, sel 3..30) */
	PM8010_CLASS_PLDO502   = 3,     /* LDO5..LDO7: 1504..3544 mV, step 8 mV (sel 0..255) */
};

static inline enum pm8010_ldo_class
pm8010_ldo_class_of(uint8_t ldo)
{
	if (ldo == 1u || ldo == 2u) {
		return PM8010_CLASS_NLDO502;
	}
	if (ldo == 3u || ldo == 4u) {
		return PM8010_CLASS_PLDO502LN;
	}
	if (ldo >= 5u && ldo <= 7u) {
		return PM8010_CLASS_PLDO502;
	}
	return PM8010_CLASS_INVALID;
}

/*
 * Convert selector index back to hardware output voltage in mV (0 if invalid).
 */
static inline uint16_t
pm8010_ldo_selector_to_mv(uint8_t ldo, uint16_t sel)
{
	switch (pm8010_ldo_class_of(ldo)) {
	case PM8010_CLASS_NLDO502:
		return sel <= 127u ? (uint16_t)(528u + sel * 8u) : 0u;
	case PM8010_CLASS_PLDO502LN:
		if (sel <= 2u) {
			return (uint16_t)(1800u + sel * 200u);
		}
		if (sel <= 30u) {
			return (uint16_t)(2608u + (sel - 3u) * 16u);
		}
		return 0u;
	case PM8010_CLASS_PLDO502:
		return sel <= 255u ? (uint16_t)(1504u + sel * 8u) : 0u;
	default:
		return 0u;
	}
}

/*
 * Convert requested voltage in mV (clamped strictly inside [min_mv, max_mv] from Android DT/.bin)
 * to a PM8010 hardware selector and aligned output voltage (rounding up to the nearest hardware
 * step without ever exceeding max_mv; falls back to floor step if ceil exceeds max_mv while floor
 * stays >= min_mv). Returns false if out of range or unsupported by the LDO class.
 */
static inline bool
pm8010_ldo_mv_to_selector(uint8_t ldo, uint16_t target_mv, uint16_t min_mv, uint16_t max_mv,
    uint16_t *sel_out, uint16_t *actual_mv_out)
{
	uint16_t sel = 0, mv = 0;

	if (min_mv == 0u || min_mv > max_mv || target_mv < min_mv || target_mv > max_mv) {
		return false;
	}
	switch (pm8010_ldo_class_of(ldo)) {
	case PM8010_CLASS_NLDO502:
		if (target_mv < 528u || target_mv > 1544u) {
			return false;
		}
		sel = (uint16_t)((target_mv - 528u + 7u) / 8u);
		mv = pm8010_ldo_selector_to_mv(ldo, sel);
		if (mv > max_mv && sel > 0u) {
			sel--;
			mv = pm8010_ldo_selector_to_mv(ldo, sel);
		}
		break;
	case PM8010_CLASS_PLDO502LN:
		if (target_mv >= 1800u && target_mv <= 2200u) {
			sel = (uint16_t)((target_mv - 1800u + 199u) / 200u);
			mv = pm8010_ldo_selector_to_mv(ldo, sel);
			if (mv > max_mv && sel > 0u) {
				sel--;
				mv = pm8010_ldo_selector_to_mv(ldo, sel);
			}
		} else if (target_mv >= 2608u && target_mv <= 3040u) {
			sel = (uint16_t)(3u + (target_mv - 2608u + 15u) / 16u);
			mv = pm8010_ldo_selector_to_mv(ldo, sel);
			if (mv > max_mv && sel > 3u) {
				sel--;
				mv = pm8010_ldo_selector_to_mv(ldo, sel);
			}
		} else {
			return false;
		}
		break;
	case PM8010_CLASS_PLDO502:
		if (target_mv < 1504u || target_mv > 3544u) {
			return false;
		}
		sel = (uint16_t)((target_mv - 1504u + 7u) / 8u);
		mv = pm8010_ldo_selector_to_mv(ldo, sel);
		if (mv > max_mv && sel > 0u) {
			sel--;
			mv = pm8010_ldo_selector_to_mv(ldo, sel);
		}
		break;
	default:
		return false;
	}
	if (mv == 0u || mv < min_mv || mv > max_mv) {
		return false;
	}
	if (sel_out != NULL) {
		*sel_out = sel;
	}
	if (actual_mv_out != NULL) {
		*actual_mv_out = mv;
	}
	return true;
}

/* Encode PMIC5 VSET_LB (0x40) / VSET_UB (0x41) bytes for an already-validated mV value. */
static inline void
pm8010_ldo_encode_vset(uint16_t mv, uint8_t *vset_lb, uint8_t *vset_ub)
{
	*vset_lb = (uint8_t)(mv & 0xffu);
	*vset_ub = (uint8_t)((mv >> 8) & 0xffu);
}

/* ---- Standalone CSIPHY TPG (qcom,cam-tpg104 @ 0x093fd000, live HW ver 0x20040000 = v2.0.x) --------- */

#define CAM8850_TPG_HW_VERSION          0x000u
#define CAM8850_TPG_HW_STATUS           0x004u
#define CAM8850_TPG_VC0_GAIN_CFG        0x060u
#define CAM8850_TPG_CTRL                0x064u
#define  CAM8850_TPG_CTRL_TEST_EN       (1u << 0)
#define  CAM8850_TPG_CTRL_PHY_CPHY      (1u << 3)       /* camss-tpg-gen1.c: BIT(3) PHY_SEL (0=D-PHY, 1=C-PHY) */
#define  CAM8850_TPG_CTRL_LANES_SHIFT   4u              /* (lanes - 1) in [5:4] */
#define  CAM8850_TPG_CTRL_VC_DT_SHIFT   6u              /* [8:6] VC_DT_PATTERN_ID */
#define CAM8850_TPG_VC0_CFG0            0x068u          /* [4:0] VC, [9:8] num_active_dt, [31:16] num_frames (0=continuous) */
#define CAM8850_TPG_VC0_LFSR_SEED       0x06cu
#define CAM8850_TPG_VC0_HBI_CFG         0x070u          /* horizontal blanking cycles */
#define CAM8850_TPG_VC0_VBI_CFG         0x074u          /* vertical blanking lines */
#define CAM8850_TPG_VC0_COLOR_BARS_CFG  0x078u          /* [13:8] ROTATE_PERIOD (0xa standard) */
#define CAM8850_TPG_VC0_DT0_CFG0        0x07cu          /* [31:16] frame_width, [15:0] frame_height */
#define CAM8850_TPG_VC0_DT0_CFG1        0x080u          /* [5:0] MIPI CSI-2 data type (0x2b = RAW10) */
#define CAM8850_TPG_VC0_DT0_CFG2        0x084u          /* v2.0.x: [3:0] payload_mode (5=color bars), [19:4] user (0xbe), [23:20] encode (2=RAW10) */
#define CAM8850_TPG_CLEAR               0x1f4u

/* ---- CSID-lite0 (qcom,csid-lite1080 @ 0x092d3000, live HW ver 0x3000000a = Gen3) ------------------- */

#define CAM8850_CSID_HW_VERSION         0x000u
#define CAM8850_CSID_CFG0               0x004u
#define CAM8850_CSID_RST_CFG            0x00cu          /* Gen3: BIT(0)=RST_MODE | BIT(4)=RST_LOCATION */
#define  CAM8850_CSID_RST_MODE          (1u << 0)
#define  CAM8850_CSID_RST_LOCATION      (1u << 4)
#define CAM8850_CSID_RST_CMD            0x010u          /* Gen3: BIT(0)=SELECT_HW_RST | BIT(2)=SELECT_IRQ_RST */
#define  CAM8850_CSID_SELECT_HW_RST     (1u << 0)
#define  CAM8850_CSID_SELECT_IRQ_RST    (1u << 2)
#define CAM8850_CSID_IRQ_CMD            0x014u
#define  CAM8850_CSID_IRQ_CMD_CLEAR     0x001u
#define CAM8850_CSID_RUP_AUP_CMD        0x018u          /* Gen3: (BIT(4)|BIT(20)) << rdi latches CSID+VFE */
#define  CAM8850_CSID_RUP_AUP_RDI0      ((1u << 4) | (1u << 20))
#define CAM8850_CSID_TOP_IRQ_STATUS     0x07cu
#define CAM8850_CSID_TOP_IRQ_MASK       0x080u
#define CAM8850_CSID_TOP_IRQ_CLEAR      0x084u
#define CAM8850_CSID_BUF_DONE_STATUS    0x08cu          /* Gen3: BIT(1) = RDI0 buf done */
#define CAM8850_CSID_BUF_DONE_MASK      0x090u
#define CAM8850_CSID_BUF_DONE_CLEAR     0x094u
#define CAM8850_CSID_CSI2_RX_IRQ_STATUS 0x09cu
#define CAM8850_CSID_CSI2_RX_IRQ_MASK   0x0a0u
#define CAM8850_CSID_CSI2_RX_IRQ_CLEAR  0x0a4u
#define CAM8850_CSID_RDI0_IRQ_STATUS    0x0ecu          /* Gen3: CSID_CSI2_RDIN_IRQ_STATUS(0) */
#define CAM8850_CSID_RDI0_IRQ_MASK      0x0f0u
#define CAM8850_CSID_RDI0_IRQ_CLEAR     0x0f4u
#define CAM8850_CSID_CSI2_RX_CFG0       0x200u
#define  CAM8850_CSI2_RX_TPG_MUX_EN     (1u << 27)
#define  CAM8850_CSI2_RX_TPG_MUX_SEL(n) (((uint32_t)(n) & 3u) << 28)
#define CAM8850_CSID_CSI2_RX_CFG1       0x204u
#define CAM8850_CSID_CSI2_RX_PKTS       0x260u
#define CAM8850_CSID_RDI0_CFG0          0x500u
#define CAM8850_CSID_RDI0_CTRL          0x504u          /* Gen3: RDI_CTRL at +0x504 */
#define CAM8850_CSID_RDI0_CFG1          0x510u          /* Gen3: RDI_CFG1 at +0x510 */
#define CAM8850_CSID_RDI0_IRQ_SUB_PAT   0x548u          /* Gen3: IRQ_SUBSAMPLE_PATTERN at +0x548 */
#define CAM8850_CSID_RDI0_IRQ_SUB_PER   0x54cu          /* Gen3: IRQ_SUBSAMPLE_PERIOD at +0x54c */
#define CAM8850_CSID_RDI0_STATUS        0x550u

/* VFE-lite0 BUS_WR offsets (base = 0x092dc000, live HW ver 0x20070000 = Gen3) */
#define CAM8850_VFE_BUS_HW_VERSION      0x0000u
#define CAM8850_VFE_BUS_CGC_OVD         0x0008u         /* Gen3: WM_CGC_OVERRIDE at +0x08 */
#define CAM8850_VFE_BUS_IRQ_MASK0       0x0024u
#define CAM8850_VFE_BUS_IRQ_MASK1       0x0028u
#define CAM8850_VFE_BUS_IRQ_CLEAR0      0x0030u
#define CAM8850_VFE_BUS_IRQ_CLEAR1      0x0034u
#define CAM8850_VFE_BUS_IRQ_STATUS0     0x003cu
#define CAM8850_VFE_BUS_IRQ_STATUS1     0x0040u
#define CAM8850_VFE_BUS_IRQ_CLEAR_GLOB  0x0048u
#define CAM8850_VFE_BUS_VIOLATION       0x0064u
#define CAM8850_VFE_BUS_TEST_CTRL       0x00dcu
#define CAM8850_VFE_BUS_WM0_CFG         0x0200u
#define  CAM8850_VFE_WM_CFG_EN          (1u << 0)
#define  CAM8850_VFE_WM_CFG_MODE_FRAME  (1u << 16)
#define CAM8850_VFE_BUS_WM0_IMAGE_ADDR  0x0204u         /* Gen3 (VFE 780+): IOVA >> 8 */
#define CAM8850_VFE_BUS_WM0_FRAME_INCR  0x0208u         /* Gen3 (VFE 780+): frame_bytes >> 8 */
#define CAM8850_VFE_BUS_WM0_IMAGE_CFG0  0x020cu
#define CAM8850_VFE_BUS_WM0_IMAGE_CFG2  0x0214u         /* stride */
#define CAM8850_VFE_BUS_WM0_PACKER_CFG  0x0218u
#define CAM8850_VFE_BUS_WM0_IRQ_SUB_PER 0x0230u
#define CAM8850_VFE_BUS_WM0_IRQ_SUB_PAT 0x0234u
#define CAM8850_VFE_BUS_WM0_FDROP_PER   0x0238u
#define CAM8850_VFE_BUS_WM0_FDROP_PAT   0x023cu
#define CAM8850_VFE_BUS_WM0_BURST_LIM   0x0240u
#define CAM8850_VFE_BUS_WM0_STATUS0     0x0250u
#define CAM8850_VFE_BUS_WM0_MMU_PREF    0x0260u
#define CAM8850_VFE_BUS_WM0_MMU_MAX_OFF 0x0264u
#define CAM8850_VFE_BUS_REG_UPDATE      0x0090u

#define CAM8850_MIPI_DT_RAW10           0x2bu
#define CAM8850_RAW10_STRIDE(w)         ((((uint32_t)(w) * 10u) / 8u + 15u) & ~15u)

/* ---- Sensor Power Sequence & Slot Table (parsed from pudding sensormodule V6.0.7 .bin) ------------- */

enum cam8850_pwr_kind {
	CAM8850_PWR_NONE        = 0,
	CAM8850_PWR_RPMH_VRM    = 1,    /* RPMh VRM rail (e.g. B2B_E0, L1F_E0, L2B_E0, L16B_E0, L18B_E0) */
	CAM8850_PWR_PM8010_LDO  = 2,    /* PM8010@c LDO1..7 on SPMI-1 (SPMI-1 direct if EE0-owned, else RPMh VRM) */
	CAM8850_PWR_GPIO_REG    = 3,    /* Fixed GPIO-switched regulator */
	CAM8850_PWR_MCLK        = 4,    /* cambistmclkcc 19.2 MHz XO MCLK + TLMM pin func 1 */
	CAM8850_PWR_RESET       = 5,    /* Sensor RESET GPIO (active-high run) */
};

struct cam8850_pwr_step {
	enum cam8850_pwr_kind   kind;
	const char *            label;          /* e.g. "BOB2", "VANA", "VIO", "VDIG", "MCLK2", "RESET" */
	const char *            rpmh_name;      /* RPMh cmd_db VRM resource name (e.g. "B2B_E0", "L6M_E1") */
	uint8_t                 pm8010_sid;     /* 0x0c (pm8010_m) or 0x0d (pm8010_n), 0 if not PM8010 */
	uint8_t                 pm8010_ldo;     /* 1..7 if PM8010 LDO */
	uint16_t                gpio;           /* TLMM GPIO for GPIO_REG / RESET / MCLK */
	uint16_t                target_mv;      /* parsed Android nominal mV */
	uint16_t                min_mv;         /* phone.dts rgltr-min-voltage / 1000 */
	uint16_t                max_mv;         /* phone.dts rgltr-max-voltage / 1000 (HARD CEILING!) */
	uint16_t                up_delay_ms;    /* parsed .bin power-up delay */
	uint16_t                dn_delay_ms;    /* parsed .bin power-down delay */
};

#define CAM8850_MAX_PWR_STEPS   8u

struct cam8850_sensor_desc {
	uint8_t                 slot;           /* 0..3 matching qcom,cam-sensorN */
	const char *            name;           /* "wide", "front", "ultra", "tele" */
	const char *            chip;           /* "OVX9500", "OV50M40", "S5KJN5" */
	const char *            module_name;    /* installed Sunny module name */
	uint8_t                 i2c_addr_7b;    /* 7-bit I2C slave address */
	uint8_t                 sda_gpio;
	uint8_t                 scl_gpio;
	uint8_t                 reset_gpio;
	uint8_t                 mclk_idx;       /* cambistmclkcc MCLK index (2..5) */
	uint8_t                 mclk_gpio;
	uint32_t                mclk_hz;        /* 19200000 */
	uint16_t                id_reg;
	uint16_t                id_expected;
	uint16_t                id_mask;
	uint8_t                 csiphy_idx;
	uint8_t                 lanes;          /* 4 D-PHY lanes or 3 C-PHY trios */
	bool                    is_cphy;
	uint16_t                lane_assign;    /* 0x3210 D-PHY, 0x0210 C-PHY */
	uint8_t                 settle;
	uint8_t                 pwr_count;
	struct cam8850_pwr_step pwr[CAM8850_MAX_PWR_STEPS];
};

/* Pure TPG register programming plan (testable without MMIO hardware) */
struct cam8850_tpg_plan {
	uint32_t width;
	uint32_t height;
	uint32_t stride;
	uint32_t frame_bytes;
	uint32_t vc;
	uint32_t dt;
	uint32_t lanes;
	bool     is_cphy;
	uint32_t tpg_ctrl;
	uint32_t tpg_vc0_cfg0;
	uint32_t tpg_vc0_hbi;
	uint32_t tpg_vc0_vbi;
	uint32_t tpg_vc0_color_bars;
	uint32_t tpg_vc0_dt0_cfg0;
	uint32_t tpg_vc0_dt0_cfg1;
	uint32_t tpg_vc0_dt0_cfg2;
	uint32_t csid_rx_cfg0;
	uint32_t csid_rx_cfg1;
	uint32_t csid_rdi0_cfg0;
	uint32_t csid_rdi0_cfg1;
};

static inline bool
cam8850_build_tpg_plan(struct cam8850_tpg_plan *p, uint32_t width, uint32_t height, uint32_t vc, uint32_t lanes, bool is_cphy)
{
	if (p == NULL || width == 0u || height == 0u || (width & 3u) != 0u || lanes == 0u || lanes > 4u || vc > 31u) {
		return false;
	}
	p->width = width;
	p->height = height;
	p->stride = CAM8850_RAW10_STRIDE(width);
	p->frame_bytes = p->stride * height;
	p->vc = vc;
	p->dt = CAM8850_MIPI_DT_RAW10;
	p->lanes = lanes;
	p->is_cphy = is_cphy;
	/* TPG104 v2.0.x registers (camss-tpg-gen1.c): continuous color bars, RAW10, D-PHY/C-PHY */
	p->tpg_ctrl = CAM8850_TPG_CTRL_TEST_EN | (is_cphy ? CAM8850_TPG_CTRL_PHY_CPHY : 0u) |
	    ((lanes - 1u) << CAM8850_TPG_CTRL_LANES_SHIFT);
	p->tpg_vc0_cfg0 = (vc & 0x1fu);                 /* 0 frames = continuous, 1 DT (num_active_dt = 0) */
	p->tpg_vc0_hbi = 0x884u;                        /* 545% HBI per camss-tpg-gen1.c */
	p->tpg_vc0_vbi = (height * 10u) / 100u;         /* 10% VBI per camss-tpg-gen1.c */
	p->tpg_vc0_color_bars = (0xau << 8);            /* ROTATE_PERIOD = 0xa */
	p->tpg_vc0_dt0_cfg0 = (width << 16) | (height & 0xffffu);
	p->tpg_vc0_dt0_cfg1 = CAM8850_MIPI_DT_RAW10;
	p->tpg_vc0_dt0_cfg2 = 5u | (0xbeu << 4) | (2u << 20);   /* COLOR_BARS(5) + user 0xbe + RAW10 encode(2)@[23:20] */
	/* CSID-lite1080 Gen3 (camss-csid-gen3.c): TPG mux enabled, TPG_MUX_SEL=1 (phy_id 0 + 1), 4 lanes, map 0x3210 */
	p->csid_rx_cfg0 = (lanes - 1u) | (0x3210u << 4) | ((uint32_t)is_cphy << 24) |
	    CAM8850_CSI2_RX_TPG_MUX_SEL(1u) | CAM8850_CSI2_RX_TPG_MUX_EN;
	p->csid_rx_cfg1 = 1u | (vc > 3u ? (1u << 2) : 0u);      /* ECC correction enabled */
	/* RDI0 Gen3: TIMESTAMP_EN|STB_SEL, PAYLOAD_ONLY(0xf), RAW10 DT, VC (bit 31 EN set separately) */
	p->csid_rdi0_cfg0 = (1u << 6) | (1u << 8) | (0xfu << 12) | (CAM8850_MIPI_DT_RAW10 << 16) | ((vc & 0x1fu) << 22);
	p->csid_rdi0_cfg1 = (1u << 15) | (1u << 10) | (1u << 8) | (1u << 7) | (1u << 6) | (1u << 5); /* MIPI|PIX_STORE|DROP/CROP */
	return true;
}

/*
 * Return the power-down step index for teardown step `k' (0 .. count-1).
 * Notice that in Qualcomm CamX .bin sequences, MCLK is stopped immediately before RESET is pulled
 * low, followed by all rails in strict reverse order of power-up (highest-index rail down to BOB2).
 */
static inline uint8_t
cam8850_teardown_step_index(const struct cam8850_sensor_desc *s, uint8_t up_reached, uint8_t k, uint8_t *out_count)
{
	uint8_t order[CAM8850_MAX_PWR_STEPS];
	uint8_t n = 0;

	if (s == NULL || up_reached == 0u) {
		if (out_count != NULL) {
			*out_count = 0u;
		}
		return 0xffu;
	}
	if (up_reached > s->pwr_count) {
		up_reached = s->pwr_count;
	}
	/* 1. Stop MCLK first if already enabled (avoids clocking an unpowered/resetting sensor) */
	for (int i = (int)up_reached - 1; i >= 0; i--) {
		if (s->pwr[i].kind == CAM8850_PWR_MCLK) {
			order[n++] = (uint8_t)i;
		}
	}
	/* 2. Pull RESET low next if already asserted high */
	for (int i = (int)up_reached - 1; i >= 0; i--) {
		if (s->pwr[i].kind == CAM8850_PWR_RESET) {
			order[n++] = (uint8_t)i;
		}
	}
	/* 3. Disable all remaining power rails in strict reverse power-up order (VDIG -> VIO -> VANA -> BOB2) */
	for (int i = (int)up_reached - 1; i >= 0; i--) {
		if (s->pwr[i].kind != CAM8850_PWR_MCLK && s->pwr[i].kind != CAM8850_PWR_RESET) {
			order[n++] = (uint8_t)i;
		}
	}
	if (out_count != NULL) {
		*out_count = n;
	}
	return k < n ? order[k] : 0xffu;
}

/* Public driver entrypoints (called from drivers.c / loader_return.c once wired) */
void hakios_camera_sm8850_init(void);
void hakios_camera_sm8850_quiesce(void);

#endif /* _SYS_BOARD_CAMERA_SM8850_H_ */
