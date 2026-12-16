/*
 * Qualcomm Adreno Gen8 (SM8850 / Kaanapali, Adreno 840v2, chip 0x44050a01 -> 0x44050a31) GPU driver
 * for HakiOS / XNU arm64, implementing the HakiosGPU backend (iokit/Kernel/BoardGPU.cpp) for Mesa
 * Freedreno / Metal.
 *
 * Boot arguments:
 *   gpu=1            full bring-up (levels 1..15), keep GPU on, start HakiosGPU + DCVS governor
 *   adreno=N         staged bring-up up to level N (1..15)
 *   adreno_keep=1    keep GPU on after adreno=14/15 and start HakiosGPU
 *   adreno_return=1  cleanly stop GPU after staged test and return to xnuloader
 *   gpu_perf=N       pin OPP level 1..18 (disables DCVS)
 *   gpu_recover=1    reset and re-initialize CP on GPU hang
 *
 * Firmware files loaded from the RAM disk (/fw/):
 *   gen80200_gmu.bin, gen80200_sqe.fw, gen80200_zap.mbn
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>

#include "board.h"
#include "cmd_db.h"
#include "gen8_regs.h"
#include "kernel.h"
#include "log.h"
#include "scm.h"

/* Route driver logs to xnuloader's live log buffer as well as the kernel console (safe with IRQs off). */
#define printf hakios_say

extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void HakiosGPUStart(void);
extern void HakiosGPUStop(void);
extern void hakios_tl(const char *format, ...) __printflike(1, 2);
extern uint32_t gpu_va;
extern uint32_t gpu_log;
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge,
    void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_mask(uint32_t intid);
extern void gic_v3_spi_detach(uint32_t intid);

/* Public entry points delegated from drivers/board/adreno.c when HAKIOS_HAS_GPU_GEN8 is set. */
void hakios_gen8_init(void);
void hakios_gen8_stop(void);
void hakios_gen8_quiesce(void);
void hakios_gen8_minute(void);
uint32_t hakios_gen8_core_mhz(void);
bool hakios_gen8_ready(void);
bool hakios_gen8_parameter(uint32_t which, uint64_t *value);
uint64_t hakios_gen8_address(uint64_t size);
void hakios_gen8_address_free(uint64_t address, uint64_t size);
void hakios_gen8_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most,
    uint64_t *lost, uint32_t *refused);
bool hakios_gen8_map(uint64_t address, uint64_t phys, bool read_only);
bool hakios_gen8_map_range(uint64_t address, uint64_t phys, uint64_t bytes, bool read_only);
void hakios_gen8_mapped(void);
bool hakios_gen8_unmap(uint64_t address, uint64_t size);
void hakios_gen8_unmap_defer(uint64_t address, uint64_t size);
bool hakios_gen8_unmap_flush(void);
void hakios_gen8_to_memory(void *start, uint64_t size);
uint32_t hakios_gen8_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count);
bool hakios_gen8_done(uint32_t fence);
bool hakios_gen8_wait(uint32_t fence, uint64_t timeout_ms);
uint32_t hakios_gen8_last(void);
void hakios_gen8_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7]);
void hakios_gen8_stats(uint32_t *mhz, uint64_t *irqs, uint32_t *busy_pct);
void hakios_gen8_report(const char *why);
bool hakios_gen8_recover(void);
void hakios_gen8_gpu_stop(void);

/* ---- SM8850 (Kaanapali / Canoe) GPU hardware constants ------------------------------------------------ */

#define GCC_GPU_CFG_AHB                 0x71004u        /* gcc_gpu_cfg_ahb_clk CBCR */
#define GCC_GEMNOC_GFX                  0x71010u        /* gcc_gpu_gemnoc_gfx_clk CBCR */
#define GCC_GPLL0_VOTE                  0x52000u        /* APCS PLL vote; bits 15/16: GPU votes */

#define GPUCC_SIZE                      0x9800u
#define GPUCC_SMMU_VOTE                 0x7000u         /* gpu_cc_..._smmu vote clock CBCR */
#define GPUCC_CX_GDSCR                  0x9080u
#define GPUCC_CX_GDS_HW                 0x9094u
#define GPUCC_AHB                       0x90bcu
#define GPUCC_CX_GMU                    0x90d4u
#define GPUCC_CXO                       0x90e4u
#define GPUCC_HUB_CX_INT                0x90e8u
#define GPUCC_GMU_RCG                   0x9318u
#define GPUCC_HUB_RCG                   0x93f0u

#define CBCR_CLK_OFF                    (1u << 31)
#define CBCR_CLK_ENABLE                 (1u << 0)
#define GDSCR_PWR_ON                    (1u << 31)
#define GDSCR_SW_COLLAPSE               (1u << 0)

#define SMMU_SIZE                       0x40000u
#define SMMU_SCR0                       0x000u
#define SMMU_ID0                        0x020u
#define SMMU_ID1                        0x024u
#define SMMU_ID2                        0x028u
#define SMMU_SGFSR                      0x048u
#define SMMU_SMR(n)                     (0x800u + 4u * (n))
#define SMMU_S2CR(n)                    (0xc00u + 4u * (n))
#define SMMU_S2CR_FAULT                 (2u << 16)

#define GMU_SIZE                        0x68000u
#define GPU_SIZE                        0x40000u
#define GMU_REG(dw)                     (gen8_gpu_pa + 4u * (dw) - gen8_gmu_pa)

/* SCM GPU init registers call */
#define SCM_SVC_GPU                     0x28u
#define SCM_GPU_INIT_REGS               0x01u
#define GPU_ALWAYS_EN_REQ               (1u << 0)
#define GPU_TSENSE_EN_REQ               (1u << 3)
#define PAS_GPU                         13u
#define GPU_ZAP_PA                      0x9959a000ull
#define GPU_ZAP_SIZE                    0x2000ull

/* SMMU bank/slot assignments (matching Qualcomm qsmmu-v500 on SM8850) */
#define GMU_SID                         5u
#define GMU_BANK                        1u
#define GMU_ASID                        1u
#define GMU_SLOT                        2u
#define GMU_TABLE_PAGES                 64u
#define GPU_SID                         0u
#define GPU_BANK                        0u
#define GPU_ASID                        2u
#define GPU_SLOT                        3u
#define GPU_TABLE_PAGES                 2048u           /* 8 MiB -> covers ~4 GiB of 4K pages */
#define GPU_INPUT_BITS                  36u
#define GPU_ACTLR                       0x32bu

/* GMU registers (dword offsets from GPU base) */
#define GMU_CM3_ITCM_START              0x1b400u
#define GMU_CM3_DTCM_START              0x1c400u
#define GMU_CORE_FW_VERSION             0x1d3f8u
#define GMU_ICACHE_CONFIG               0x1f400u
#define GMU_DCACHE_CONFIG               0x1f401u
#define GMU_SYS_BUS_CONFIG              0x1f40fu
#define GMU_MRC_GBIF_QOS_CTRL           0x1f50bu
#define GMU_PWR_CLK_STATUS              0x1f7e8u
#define GMU_RPMH_POWER_STATE            0x1f7e9u
#define GMU_CX_FAL_INTF                 0x1f7ecu
#define GMU_CX_FALNEXT_INTF             0x1f7edu
#define GMU_CM3_SYSRESET                0x1f800u
#define GMU_CM3_BOOT_CONFIG             0x1f801u
#define GMU_CM3_FW_INIT_RESULT          0x1f81cu
#define GMU_CM3_CFG                     0x1f82du
#define GMU_HFI_CTRL_STATUS             0x1f980u
#define GMU_HFI_QTBL_INFO               0x1f984u
#define GMU_HFI_QTBL_ADDR               0x1f985u
#define GMU_HFI_CTRL_INIT               0x1f986u
#define GMU_GMU2HOST_INTR_CLR           0x1f991u
#define GMU_GMU2HOST_INTR_INFO          0x1f992u
#define GMU_GMU2HOST_INTR_MASK          0x1f993u
#define GMU_HOST2GMU_INTR_SET           0x1f994u
#define GMU_GENERAL_8                   0x1f9c8u
#define GMU_GENERAL_9                   0x1f9c9u
#define GMU_GENERAL_10                  0x1f9cau
#define GMU_POWER_COUNTER_ENABLE_A8     0x1fc10u
#define GMU_POWER_COUNTER_SELECT_XO0    0x1fc40u
#define GMU_POWER_COUNTER_XO0_L         0x1fca0u
#define GMU_POWER_COUNTER_XO0_H         0x1fca1u
#define GMU_AO_HOST_INTR_STATUS         0x23b05u
#define GMU_AO_GPU_CX_BUSY_STATUS       0x23b0cu
#define GMU_AO_GPU_CX_BUSY_MASK         0x23b0eu
#define GMU_AHB_FENCE_RANGE_0           0x23b11u
#define GMU_AHB_FENCE_STATUS            0x23b13u
#define GMU_DTCM_BASE                   0x10004000u
#define GMU_CHIPID                      0x08020100u     /* a6xx_catalog.c for chip 0x44050a01 */

#define GBIF_CX_CONFIG                  0x3c00u
#define GBIF_QSB_SIDE0                  0x3c03u
#define GBIF_HALT                       0x3c45u
#define GBIF_HALT_ACK                   0x3c46u

/* HFI constants */
#define HFI_QUEUE_DWORDS                1024u
#define HFI_H2F_MSG_BW_TABLE            3u
#define HFI_H2F_MSG_START               10u
#define HFI_H2F_MSG_CORE_FW_START       14u
#define HFI_H2F_MSG_TABLE               15u
#define HFI_H2F_MSG_GX_BW_PERF_VOTE     30u
#define HFI_H2F_MSG_PREPARE_SLUMBER     33u
#define HFI_F2H_MSG_ERROR               100u
#define HFI_TABLE_GPU_PERF              1u
#define BCM_CMD(commit, valid, x, y) \
	(((uint32_t)(commit) << 30) | ((uint32_t)(valid) << 29) | (((uint32_t)(x) & 0x3fffu) << 14) | ((uint32_t)(y) & 0x3fffu))

/* GPU VA layout & scratch offsets */
#define GEN8_VA_START                   0x20000000ull
#define GEN8_VA_SIZE                    0xe0000000ull   /* 3.5 GiB below 4 GiB */
#define GEN8_VA_GRANULE                 0x10000ull      /* 64 KiB alignment */
#define GEN8_MEMPTRS_OFF                0x100u          /* +0 rptr, +4 fence, +8 bv_rptr, +12 bv_fence */
#define GEN8_TIMES_OFF                  0x400u          /* 64 pairs of 64-bit timestamps (1024 bytes) */
#define GEN8_TIMES_COUNT                64u
#define GEN8_PWRLIST_OFF                0x800u          /* zeroed power-up list */
#define GEN8_RING_BYTES                 0x8000u         /* 8192 dwords */
#define GEN8_RING_WORDS                 (GEN8_RING_BYTES / 4u)
#define GEN8_GMEM_BYTES                 (18u << 20)
#define GEN8_GMEM_BASE                  (64ull << 20)
#define GEN8_UCHE_TRAP_BASE             0x1fffffffff000ull
#define GEN8_RECOVERIES_MAX             64u

/* Aperture helpers */
#define CP_APERTURE_PIPE(p)             ((uint32_t)(p) << 12)
#define PIPE_NONE                       0u
#define PIPE_BR                         1u
#define PIPE_BV                         2u

/* DCVS constants (SM8850 qcom,gpu-pwrlevels-1; 8 ms tick with thermally balanced idle/active floors) */
#define DCVS_TICK_MS                    8u              /* match 120 Hz refresh cadence */
#define DCVS_INITIAL                    3u              /* 222 MHz / BW 1 cool idle start */
#define DCVS_ACTIVE_FLOOR               5u              /* 338 MHz / BW 2 active floor (override via gpu_floor=) */
#define DCVS_BOOST_MIN_HZ               578000000u      /* 578 MHz / BW 3 touch-wakeup burst floor */
#define DCVS_BOOST_NS                   (100ull * NSEC_PER_MSEC)
#define DCVS_IDLE_NS                    (150ull * NSEC_PER_MSEC)
#define DCVS_CEILING_NS                 (32ull * NSEC_PER_MSEC)

/* SM8850 GPU GICv3 SPI interrupt (phone.dts msm_gpu: SPI 0x12c = 300 -> GIC INTID 332, level-high) */
#define GEN8_GPU_IRQ_INTID              (32u + 0x12cu)
#define GEN8_RBBM_INT_MASK_DEFAULT      0x33d283c2u

/* ---- OPP & BW tables (verified from Xiaomi 17 phone.dts qcom,gpu-pwrlevels-1 / speed-bin 0xfc) -------- */

static const struct { uint32_t hz, level; uint8_t bw; } gen8_gpu_opps[] = {
	{  160000000, 0x032,  1 }, {  191000000, 0x033,  1 }, {  222000000, 0x034,  1 },
	{  282000000, 0x036,  2 }, {  342000000, 0x038,  2 }, {  382000000, 0x03c,  2 },
	{  422000000, 0x040,  3 }, {  461000000, 0x04c,  3 }, {  500000000, 0x050,  3 },
	{  578000000, 0x080,  3 }, {  646000000, 0x090,  5 }, {  726000000, 0x0c0,  5 },
	{  826000000, 0x0e0,  7 }, {  902000000, 0x100,  7 }, { 1000000000, 0x180,  9 },
	{ 1050000000, 0x1a0,  9 }, { 1100000000, 0x1b0, 11 }, { 1200000000, 0x1c0, 11 },
};
static const struct { uint32_t hz, level; } gen8_gmu_opps[] = {
	{ 475000000, 0x38 }, { 575000000, 0x40 }, { 700000000, 0x80 }, { 750000000, 0x100 },
};
static const uint32_t gen8_ddr_kbps[] = {
	0, 2136718, 5285156, 6074218, 6672899, 8171875, 10687500, 12449218, 14398437, 16500000, 18671875, 20832031,
};
static const struct { const char *name; uint32_t buswidth; bool fixed; uint32_t perfmode; } gen8_bcms[] = {
	{ "SH0", 16, false, 0 }, { "MC0", 4, false, 0 }, { "ACV", 0, true, 1u << 2 },
};
#define NGPU_OPP                        (1u + (unsigned)(sizeof(gen8_gpu_opps) / sizeof(gen8_gpu_opps[0])))
#define NGMU_OPP                        (1u + (unsigned)(sizeof(gen8_gmu_opps) / sizeof(gen8_gmu_opps[0])))
#define NBW_LVL                         ((unsigned)(sizeof(gen8_ddr_kbps) / sizeof(gen8_ddr_kbps[0])))
#define NBCM                            ((unsigned)(sizeof(gen8_bcms) / sizeof(gen8_bcms[0])))

/* ---- A840 hw_init register tables (a6xx_catalog.c / gen8_reg.h) --------------------------------------- */

struct gen8_pipe_reg {
	uint32_t off, val, pipes;
};
static const struct gen8_pipe_reg a840_nonctxt[] = {
	{ 0x00814, 0x00000101, 0x1 },   /* CP_SMMU_STREAM_ID_LPAC */
	{ 0x08702, 0x00000800, 0x6 },   /* GRAS_DBG_ECO_CNTL */
	{ 0x08600, 0x00200000, 0x6 },   /* GRAS_TSEFE_DBG_ECO_CNTL */
	{ 0x09e0a, 0x00000001, 0x6 },   /* PC_AUTO_VERTEX_STRIDE */
	{ 0x09e0d, 0x10010000, 0x6 },   /* PC_VIS_STREAM_CNTL */
	{ 0x09e64, 0x00000002, 0x6 },   /* PC_CONTEXT_SWITCH_STABILIZE_CNTL_1 */
	{ 0x09e50, 0x00000003, 0x6 },   /* PC_CHICKEN_BITS_1 */
	{ 0x09f20, 0x00000200, 0x6 },   /* PC_CHICKEN_BITS_2 */
	{ 0x09e22, 0x00500000, 0x6 },   /* PC_CHICKEN_BITS_3 */
	{ 0x09e23, 0x00500050, 0x6 },   /* PC_CHICKEN_BITS_4 */
	{ 0x08e01, 0x00000020, 0x6 },   /* RB_RBP_CNTL */
	{ 0x08e07, 0x00000068, 0x2 },   /* RB_CCU_CNTL */
	{ 0x08e06, 0x00002200, 0x2 },   /* RB_CCU_DBG_ECO_CNTL */
	{ 0x08e09, 0x12000000, 0x2 },   /* RB_GC_GMEM_PROTECT */
	{ 0x08f01, 0x00000007, 0x2 },   /* RB_RESOLVE_PREFETCH_CNTL */
	{ 0x08f02, 0x00004000, 0x2 },   /* RB_CMP_DBG_ECO_CNTL */
	{ 0x00440, 0x00000001, 0x1 },   /* RBBM_NC_MODE_CNTL */
	{ 0x005ec, 0x00000001, 0x1 },   /* RBBM_SLICE_NC_MODE_CNTL */
	{ 0x0007d, 0x70809060, 0x1 },   /* RBBM_POWER_UP_RESET_SW_OVERRIDE */
	{ 0x0007e, 0x30000000, 0x1 },   /* RBBM_POWER_UP_RESET_SW_BV_OVERRIDE */
	{ 0x00010, 0x00000030, 0x1 },   /* RBBM_WAIT_IDLE_CLOCKS_CNTL */
	{ 0x00011, 0x00000030, 0x1 },   /* RBBM_WAIT_IDLE_CLOCKS_CNTL2 */
	{ 0x0002f, 0x0fffffff, 0x1 },   /* RBBM_INTERFACE_HANG_INT_CNTL */
	{ 0x00008, 0x22122212, 0x1 },   /* RBBM_GBIF_CLIENT_QOS_CNTL */
	{ 0x0009d, 0x00000040, 0x1 },   /* RBBM_CGC_P2S_CNTL */
	{ 0x0ae03, 0x05000000, 0x1 },   /* SP_CHICKEN_BITS */
	{ 0x0ae05, 0x00000008, 0x1 },   /* SP_SS_CHICKEN_BITS_0 */
	{ 0x0ae09, 0x00c21800, 0x1 },   /* SP_CHICKEN_BITS_2 */
	{ 0x0ae0a, 0x00300000, 0x1 },   /* SP_CHICKEN_BITS_3 */
	{ 0x0ae0b, 0x00000002, 0x1 },   /* SP_CHICKEN_BITS_4 */
	{ 0x0ae0f, 0x0000003f, 0x1 },   /* SP_PERFCTR_SHADER_MASK */
	{ 0x0ae6c, 0x00004000, 0x1 },   /* SP_HLSQ_DBG_ECO_CNTL */
	{ 0x0ae73, 0x00020000, 0x1 },   /* SP_HLSQ_DBG_ECO_CNTL_1 */
	{ 0x0ae74, 0x01000000, 0x1 },   /* SP_HLSQ_DBG_ECO_CNTL_2 */
	{ 0x0ae76, 0x00000080, 0x1 },   /* SP_HLSQ_DBG_ECO_CNTL_3 */
	{ 0x0ae6b, 0x00000080, 0x1 },   /* SP_HLSQ_TIMEOUT_THRESHOLD_DP */
	{ 0x0ae6d, 0x0001ff00, 0x1 },   /* SP_READ_SEL */
	{ 0x0b600, 0x10100000, 0x1 },   /* TPL1_DBG_ECO_CNTL */
	{ 0x0b602, 0x04000720, 0x1 },   /* TPL1_DBG_ECO_CNTL1 */
	{ 0x00e01, 0x80080000, 0x1 },   /* UCHE_MODE_CNTL */
	{ 0x00f01, 0x00001000, 0x1 },   /* UCHE_CCHE_MODE_CNTL */
	{ 0x00f02, 0x00000800, 0x1 },   /* UCHE_CCHE_CACHE_WAYS */
	{ 0x00e12, 0x010240e0, 0x1 },   /* UCHE_GBIF_GX_CONFIG */
	{ 0x00e10, 0x00000020, 0x1 },   /* UCHE_VARB_IDLE_TIMEOUT */
	{ 0x0a600, 0x00008000, 0x6 },   /* VFD_DBG_ECO_CNTL */
	{ 0x0a639, 0x00500050, 0x6 },   /* VFD_CB_BV_THRESHOLD */
	{ 0x0a63a, 0x00600060, 0x6 },   /* VFD_CB_BR_THRESHOLD */
	{ 0x0a63b, 0x00200020, 0x6 },   /* VFD_CB_BUSY_REQ_CNT */
	{ 0x0a63c, 0x00000020, 0x6 },   /* VFD_CB_LP_REQ_CNT */
	{ 0x09741, 0x00000001, 0x6 },   /* VPC_FLATSHADE_MODE_CNTL */
};

#define PROT_RO(r, l)                   ((((uint32_t)(l) & 0x3fffu) << 18) | ((uint32_t)(r) & 0x3ffffu))
#define PROT_NA(r, l)                   ((1u << 31) | PROT_RO(r, l))
static const uint32_t a840_protect[] = {
	PROT_RO(0x00008, 0x039b), PROT_RO(0x003b4, 0x008b), PROT_NA(0x00440, 0x001f),
	PROT_RO(0x00580, 0x005f), PROT_NA(0x005e0, 0x011f), PROT_RO(0x0074a, 0x0005),
	PROT_RO(0x00759, 0x001b), PROT_NA(0x00775, 0x000a), PROT_RO(0x00789, 0x0000),
	PROT_RO(0x0078c, 0x0013), PROT_NA(0x00800, 0x0029), PROT_NA(0x00837, 0x00af),
	PROT_RO(0x008e7, 0x00c9), PROT_NA(0x008ec, 0x00c3), PROT_NA(0x009b1, 0x0250),
	PROT_NA(0x00c07, 0x0008), PROT_RO(0x00ce0, 0x0001), PROT_RO(0x00df0, 0x0000),
	PROT_NA(0x00df1, 0x0000), PROT_NA(0x00e01, 0x0000), PROT_NA(0x00e03, 0x1fff),
	PROT_NA(0x03c00, 0x00c5), PROT_RO(0x03cc6, 0x0039), PROT_NA(0x03d00, 0x1fff),
	PROT_NA(0x08600, 0x01ff), PROT_NA(0x08e00, 0x00ff), PROT_RO(0x08f00, 0x0000),
	PROT_NA(0x08f01, 0x01be), PROT_NA(0x09600, 0x01ff), PROT_RO(0x0981a, 0x02e5),
	PROT_NA(0x09e00, 0x01ff), PROT_NA(0x0a600, 0x01ff), PROT_NA(0x0a82e, 0x0000),
	PROT_NA(0x0ae00, 0x0000), PROT_NA(0x0ae02, 0x0004), PROT_NA(0x0ae08, 0x0006),
	PROT_NA(0x0ae10, 0x00bf), PROT_RO(0x0aed0, 0x002f), PROT_NA(0x0af00, 0x027f),
	PROT_NA(0x0b600, 0x1fff), PROT_NA(0x0dc00, 0x1fff), PROT_RO(0x0fc00, 0x1fff),
	PROT_NA(0x18400, 0x003f), PROT_RO(0x18440, 0x013f), PROT_NA(0x18580, 0x1fff),
	PROT_NA(0x1b400, 0x1fff), PROT_NA(0x1f400, 0x0477), PROT_RO(0x1f878, 0x0507),
	PROT_NA(0x1f930, 0x0329), PROT_NA(0x1fd80, 0x1fff), PROT_NA(0x27800, 0x007f),
	PROT_RO(0x27880, 0x0385), PROT_NA(0x27882, 0x0009), PROT_NA(0x27c06, 0x0000),
};

static const uint32_t a8xx_bicubic[20] = {
	0x00000000, 0x3fe05ff4, 0x3fa0ebee, 0x3f5193ed, 0x3f0243f0, 0x00000000, 0x3fd093e8, 0x3f4133dc,
	0x3ea1dfdb, 0x3e0283e0, 0x0000ac2b, 0x0000f01d, 0x00114412, 0x0021980a, 0x0051ec05, 0x0000380e,
	0x3ff09001, 0x3fc10bfa, 0x3f9193f7, 0x3f7227f7,
};

/* ---- Driver state ------------------------------------------------------------------------------------- */

struct gen8_buf {
	const char *name;
	uint64_t iova, bytes;
	unsigned perm;                  /* bit0 R, bit1 W, bit2 X, bit3 Priv */
	vm_offset_t va;
	uint64_t pa;
};

#define GEN8_PERM_R                     (1u << 0)
#define GEN8_PERM_W                     (1u << 1)
#define GEN8_PERM_X                     (1u << 2)
#define GEN8_PERM_PRIV                  (1u << 3)

static struct gen8_buf gmu_bufs[] = {
	{ "icache", 0x00004000u, 0x00ffc000u, GEN8_PERM_R | GEN8_PERM_W | GEN8_PERM_X | GEN8_PERM_PRIV, 0, 0 },
	{ "dummy",  0x60000000u, 0x00004000u, GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
	{ "log",    0x60004000u, 0x00004000u, GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
	{ "hfi",    0x60008000u, 0x00004000u, GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
	{ "debug",  0x60400000u, 0x00007000u, GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
};
#define GMU_NBUFS                       ((unsigned)(sizeof(gmu_bufs) / sizeof(gmu_bufs[0])))

static struct gen8_buf gpu_bufs[] = {
	{ "ring",    0x00100000u, GEN8_RING_BYTES, GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
	{ "sqe",     0x00200000u, 0x00020000u,     GEN8_PERM_R | GEN8_PERM_X, 0, 0 },
	{ "scratch", 0x00300000u, 0x00001000u,     GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
	{ "ib",      0x00400000u, 0x00001000u,     GEN8_PERM_R | GEN8_PERM_W, 0, 0 },
};
#define GPU_NBUFS                       ((unsigned)(sizeof(gpu_bufs) / sizeof(gpu_bufs[0])))

struct gen8_smmu_ctx {
	vm_offset_t tva;
	uint64_t tpa;
	unsigned tpages, tnext;
	unsigned in_bits, out_bits, start_level;
	unsigned bank, asid, slot, sid;
	uint32_t cb;
	uint32_t id0;
	bool active;
	bool dirty_any;
	uint64_t dirty_bits[GPU_TABLE_PAGES / 64u];
};

static uint32_t gen8_gcc_pa, gen8_gpu_pa, gen8_gmu_pa, gen8_gpucc_pa, gen8_cx_misc_pa, gen8_rscc_pa, gen8_smmu_pa, gen8_qfprom_pa;
static vm_offset_t gen8_gcc71, gen8_gcc52, gen8_gpucc, gen8_smmu_va, gen8_gmu, gen8_gpu, gen8_gbif;
static const struct cmd_db_header *gen8_cmd_db;
static uint32_t gen8_cmd_db_size;
static struct gen8_smmu_ctx gmu_smmu, gpu_smmu;

static bool gen8_kept;
static bool gen8_cx_up;
static bool gen8_gmu_up;
static bool gen8_oob_held;
static bool gen8_core_up;
static bool gen8_zap_up;
static bool gen8_need_ctx_reset;
static uint32_t gen8_chip_id = 0x44050a31u;
static uint32_t gen8_speed_bin = 0xfcu;
static uint32_t gen8_cur_perf = DCVS_INITIAL;
static uint32_t gen8_ring_wptr;
static uint32_t gen8_ring_flushed_wptr;
static uint32_t gen8_fence;
static uint32_t gen8_hfi_seq;
static uint32_t gen8_timed;
static uint64_t gen8_ticks;
static uint32_t gen8_timed_count;
static uint32_t gen8_timed_by[7];
static uint32_t gen8_gpu_exact = 0;     /* default 0: omit trailing CP_WAIT_FOR_IDLE (boot-arg gpu_exact=1 restores) */
static uint32_t gen8_gpu_pre_wfi = 1;   /* boot-arg gpu_pre_wfi=0: test skipping leading CP_WAIT_FOR_IDLE */
static uint32_t gen8_gpu_ifpc = 0;      /* default 0: OOB held steady, skip redundant per-submit IFPC marker */
static uint32_t gen8_gpu_irq_en = 1;    /* boot-arg gpu_irq=0: disable GIC SPI 332 completion interrupt */
static uint32_t gen8_gpu_recover;
static uint32_t gen8_recoveries;
static uint32_t gen8_faults;

/* GPU completion IRQ & wait channel state */
static int gen8_fence_chan;
static volatile uint32_t gen8_irq_active;
static volatile uint64_t gen8_irq_count;
static volatile uint32_t gen8_irq_stuck;
static uint32_t gen8_rbbm_int_mask = GEN8_RBBM_INT_MASK_DEFAULT;
static volatile uint32_t gen8_dcvs_busy_pct;

/* VA free-list allocator (matches adreno.c semantics) */
static struct { uint64_t start, size; } gen8_va_free[1024];
static unsigned gen8_va_free_count;
static uint64_t gen8_va_used, gen8_va_lost;
static uint32_t gen8_va_live, gen8_va_refused;
static unsigned gen8_va_holes_max;

/* DCVS thread state */
static LCK_GRP_DECLARE(gen8_hfi_grp, "gen8_hfi");
static LCK_MTX_DECLARE(gen8_hfi_lock, &gen8_hfi_grp);
static int gen8_dcvs_chan;
static uint32_t gen8_dcvs_kick;
static volatile uint32_t gen8_dcvs_stop;
static volatile uint32_t gen8_dcvs_running;
static uint64_t gen8_last_submit_abs;

/* ---- Low-level MMIO, cache, delay helpers ------------------------------------------------------------- */

static inline uint32_t
g8_rd(vm_offset_t base, uint32_t off)
{
	uint32_t v = *(volatile uint32_t *)(base + off);
	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}

static inline void
g8_wr(vm_offset_t base, uint32_t off, uint32_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(base + off) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}

static inline void
g8_wr64(vm_offset_t base, uint32_t off, uint64_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint64_t *)(base + off) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}

static inline uint32_t
gmu_rd(uint32_t dw)
{
	return g8_rd(gen8_gmu, GMU_REG(dw));
}

static inline void
gmu_wr(uint32_t dw, uint32_t v)
{
	g8_wr(gen8_gmu, GMU_REG(dw), v);
}

static inline uint32_t
gr(uint32_t dw)
{
	return g8_rd(gen8_gpu, 4u * dw);
}

static inline void
gw(uint32_t dw, uint32_t v)
{
	g8_wr(gen8_gpu, 4u * dw, v);
}

static inline void
gw64(uint32_t dw, uint64_t v)
{
	gw(dw, (uint32_t)v);
	gw(dw + 1, (uint32_t)(v >> 32));
}

static inline void
gw_pipe(uint32_t pipe, uint32_t dw, uint32_t v)
{
	gw(G8_CP_APERTURE_CNTL_HOST, CP_APERTURE_PIPE(pipe));
	gw(dw, v);
}

static inline uint32_t
gr_pipe(uint32_t pipe, uint32_t dw)
{
	gw(G8_CP_APERTURE_CNTL_HOST, CP_APERTURE_PIPE(pipe));
	return gr(dw);
}

static void
g8_cache_sync(vm_offset_t va, uint64_t len)
{
	if (va != 0 && len != 0) {
		vm_offset_t from = va & ~(vm_offset_t)63;
		vm_offset_t end = (va + (vm_offset_t)len + 63) & ~(vm_offset_t)63;
		FlushPoC_DcacheRegion(from, (size_t)(end - from));
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint32_t
g8_poll(vm_offset_t base, uint32_t off, uint32_t mask, uint32_t want, unsigned us, bool *ok)
{
	uint32_t v = g8_rd(base, off);
	for (unsigned t = 0; (v & mask) != want && t < us; t += 10) {
		delay(10);
		v = g8_rd(base, off);
	}
	*ok = (v & mask) == want;
	return v;
}

static vm_offset_t
g8_contig(uint64_t bytes, uint64_t *pa)
{
	vm_offset_t va = 0;
	if (kmem_alloc_contig(kernel_map, &va, (vm_size_t)bytes, PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return 0;
	}
	*pa = kvtophys(va);
	g8_cache_sync(va, bytes);
	return va;
}

/* ---- PM4 packet helpers ------------------------------------------------------------------------------- */

static inline uint32_t
pm4_parity(uint32_t v)
{
	return (0x9669u >> (0xfu & (v ^ (v >> 4) ^ (v >> 8) ^ (v >> 12) ^ (v >> 16) ^ (v >> 20) ^ (v >> 24) ^
	    (v >> 28)))) & 1u;
}

static inline uint32_t
pkt4(uint32_t reg, uint32_t cnt)
{
	return 0x40000000u | cnt | (pm4_parity(cnt) << 7) | ((reg & 0x3ffffu) << 8) | (pm4_parity(reg) << 27);
}

static inline uint32_t
pkt7(uint32_t op, uint32_t cnt)
{
	return 0x70000000u | cnt | (pm4_parity(cnt) << 15) | ((op & 0x7fu) << 16) | (pm4_parity(op) << 23);
}

static inline void
ring_put(uint32_t v)
{
	((uint32_t *)gpu_bufs[0].va)[gen8_ring_wptr] = v;
	gen8_ring_wptr = (gen8_ring_wptr + 1u) % GEN8_RING_WORDS;
}

static void
ring_put_n(uint32_t op, const uint32_t *p, uint32_t n)
{
	ring_put(pkt7(op, n));
	for (uint32_t i = 0; i < n; i++) {
		ring_put(p[i]);
	}
}

static void
ring_kick(bool verbose)
{
	/* Flush only the ring dwords written since the previous kick instead of all 32 KiB. */
	uint32_t from = gen8_ring_flushed_wptr;
	uint32_t to = gen8_ring_wptr;
	if (to > from) {
		g8_cache_sync(gpu_bufs[0].va + 4ull * from, 4ull * (to - from));
	} else if (to < from) {
		g8_cache_sync(gpu_bufs[0].va + 4ull * from, 4ull * (GEN8_RING_WORDS - from));
		if (to > 0) {
			g8_cache_sync(gpu_bufs[0].va, 4ull * to);
		}
	}
	gen8_ring_flushed_wptr = to;

	unsigned tries = 0;
	do {
		gw(G8_CP_RB_WPTR, gen8_ring_wptr);
		__asm__ volatile ("dsb sy" ::: "memory");
		if (!(gmu_rd(GMU_AHB_FENCE_STATUS) & 1u)) {
			break;
		}
		delay(10);
	} while (++tries < 200);
	if (verbose || tries > 0) {
		printf("adreno-gen8: WPTR %u%s (fence_status %08x)\n", gen8_ring_wptr,
		    tries ? " after fence retries" : "", gmu_rd(GMU_AHB_FENCE_STATUS));
	}
}

static bool
ring_idle(unsigned ms, bool verbose)
{
	uint32_t rptr = 0, st = 0;
	for (unsigned t = 0; t < ms * 10; t++) {
		rptr = gr(G8_CP_RB_RPTR);
		st = gr(G8_RBBM_STATUS);
		if (rptr == gen8_ring_wptr && !(st & ~1u)) {
			break;
		}
		delay(100);
	}
	g8_cache_sync(gpu_bufs[2].va, 0x200);
	if (verbose || rptr != gen8_ring_wptr || (st & ~1u)) {
		const uint32_t *scratch = (const uint32_t *)gpu_bufs[2].va;
		printf("adreno-gen8: rptr %u (mem %u, bv %u) wptr %u rbbm %08x int %08x cx_busy %08x sqe %08x cp_int %08x\n",
		    rptr, scratch[GEN8_MEMPTRS_OFF / 4], gr(G8_CP_RB_RPTR_BV), gen8_ring_wptr, st,
		    gr(G8_RBBM_INT_0_STATUS), gmu_rd(GMU_AO_GPU_CX_BUSY_STATUS), gr(G8_CP_SQE_STATUS_PIPE),
		    gr(G8_CP_INTERRUPT_STATUS_GLOBAL));
	}
	return rptr == gen8_ring_wptr && !(st & ~1u);
}

/* ---- Self-contained ARM SMMUv2 4K stage-1 engine (qsmmu-v500) ----------------------------------------- */

static int
smmu_width_code(unsigned bits)
{
	switch (bits) {
	case 32: return 0;
	case 36: return 1;
	case 40: return 2;
	case 42: return 3;
	case 44: return 4;
	case 48: return 5;
	default: return -1;
	}
}

static uint64_t
smmu_leaf_attr(unsigned perm)
{
	/* MAIR0 = 0x0000ff44: attr idx 0 = 0x44 (normal non-cacheable), SH=2 (outer shareable), AF=1, nG=1, page=3 */
	uint64_t attr = (1ull << 11) | (1ull << 10) | (2ull << 8) | 3ull;
	if (!(perm & GEN8_PERM_PRIV)) {
		attr |= 1ull << 6;              /* AP[1]: unprivileged */
	}
	if (!(perm & GEN8_PERM_W)) {
		attr |= 1ull << 7;              /* AP[2]: read-only */
	}
	if (!(perm & GEN8_PERM_X)) {
		attr |= 3ull << 53;             /* UXN | PXN */
	}
	return attr;
}

static inline void
smmu_mark_dirty(struct gen8_smmu_ctx *c, const void *ptr)
{
	uintptr_t off = (uintptr_t)ptr - (uintptr_t)c->tva;
	unsigned page = (unsigned)(off >> 12);
	if (page < c->tpages && page < GPU_TABLE_PAGES) {
		c->dirty_bits[page >> 6] |= 1ull << (page & 63u);
		c->dirty_any = true;
	}
}

static void
smmu_flush_dirty(struct gen8_smmu_ctx *c)
{
	if (!c->dirty_any) {
		return;
	}
	unsigned max_words = (c->tpages + 63u) / 64u;
	if (max_words > (unsigned)(sizeof(c->dirty_bits) / sizeof(c->dirty_bits[0]))) {
		max_words = (unsigned)(sizeof(c->dirty_bits) / sizeof(c->dirty_bits[0]));
	}
	unsigned run_start = 0, run_len = 0;
	for (unsigned w = 0; w < max_words; w++) {
		uint64_t bits = c->dirty_bits[w];
		c->dirty_bits[w] = 0;
		if (bits == 0) {
			if (run_len != 0) {
				FlushPoC_DcacheRegion(c->tva + (vm_offset_t)run_start * 0x1000u,
				    (size_t)run_len * 0x1000u);
				run_len = 0;
			}
			continue;
		}
		if (bits == ~0ull) {
			unsigned p = w * 64u;
			unsigned n = (p + 64u <= c->tpages) ? 64u : (c->tpages - p);
			if (run_len != 0 && run_start + run_len == p) {
				run_len += n;
			} else {
				if (run_len != 0) {
					FlushPoC_DcacheRegion(c->tva + (vm_offset_t)run_start * 0x1000u,
					    (size_t)run_len * 0x1000u);
				}
				run_start = p;
				run_len = n;
			}
			continue;
		}
		while (bits != 0) {
			unsigned b = (unsigned)__builtin_ctzll(bits);
			bits &= bits - 1ull;
			unsigned p = w * 64u + b;
			if (p >= c->tpages) {
				break;
			}
			if (run_len != 0 && run_start + run_len == p) {
				run_len++;
			} else {
				if (run_len != 0) {
					FlushPoC_DcacheRegion(c->tva + (vm_offset_t)run_start * 0x1000u,
					    (size_t)run_len * 0x1000u);
				}
				run_start = p;
				run_len = 1;
			}
		}
	}
	if (run_len != 0) {
		FlushPoC_DcacheRegion(c->tva + (vm_offset_t)run_start * 0x1000u, (size_t)run_len * 0x1000u);
	}
	c->dirty_any = false;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static bool
smmu_tlb_sync(struct gen8_smmu_ctx *c, bool all)
{
	__asm__ volatile ("dsb sy" ::: "memory");
	g8_wr(gen8_smmu_va, c->cb + (all ? 0x618u : 0x610u), all ? 0u : c->asid);
	g8_wr(gen8_smmu_va, c->cb + 0x7f0u, 1u);
	__asm__ volatile ("dsb sy" ::: "memory");
	/* Fast spin first (SM8850 TLBSYNC usually completes in 1-2 us), then 10 us poll up to 10 ms. */
	for (unsigned s = 0; s < 32; s++) {
		if ((g8_rd(gen8_smmu_va, c->cb + 0x7f4u) & 1u) == 0u) {
			__asm__ volatile ("dsb sy" ::: "memory");
			return true;
		}
	}
	bool ok = false;
	(void)g8_poll(gen8_smmu_va, c->cb + 0x7f4u, 1u, 0u, 10000, &ok);
	__asm__ volatile ("dsb sy" ::: "memory");
	return ok;
}

static uint64_t *
smmu_walk_l3(struct gen8_smmu_ctx *c, uint64_t iova, bool alloc)
{
	uint64_t *t = (uint64_t *)c->tva;
	for (unsigned level = c->start_level; level < 3; level++) {
		unsigned shift = 39u - 9u * level;
		unsigned width = (level == c->start_level) ? (c->in_bits - shift) : 9u;
		uint64_t *e = &t[(iova >> shift) & ((1u << width) - 1u)];
		if (*e == 0) {
			if (!alloc) {
				return NULL;
			}
			if (c->tnext >= c->tpages) {
				printf("adreno-gen8: SMMU bank %u table pool full (%u pages) at iova %#llx\n",
				    c->bank, c->tpages, iova);
				return NULL;
			}
			*e = (c->tpa + 0x1000ull * c->tnext++) | 3ull;
			smmu_mark_dirty(c, e);
		}
		t = (uint64_t *)(c->tva + ((*e & 0xfffffffff000ull) - c->tpa));
	}
	return t;
}

static bool
smmu_map_4k(struct gen8_smmu_ctx *c, uint64_t iova, uint64_t pa, uint64_t attr)
{
	if ((iova | pa) & 0xfffu) {
		return false;
	}
	if (iova >= (1ull << c->in_bits)) {
		return false;
	}
	bool clear = (pa == 0 && attr == 0);
	uint64_t *l3 = smmu_walk_l3(c, iova, !clear);
	if (l3 == NULL) {
		return clear;
	}
	uint64_t *leaf = &l3[(iova >> 12) & 511u];
	uint64_t val = clear ? 0ull : (pa | attr);
	if (*leaf != val) {
		*leaf = val;
		smmu_mark_dirty(c, leaf);
	}
	return true;
}

static bool
smmu_map_range_4k(struct gen8_smmu_ctx *c, uint64_t iova, uint64_t pa, uint64_t bytes, uint64_t attr)
{
	if ((iova | pa | bytes) & 0xfffu) {
		return false;
	}
	if (bytes == 0) {
		return true;
	}
	if (iova >= (1ull << c->in_bits) || bytes > (1ull << c->in_bits) - iova) {
		return false;
	}
	bool clear = (pa == 0 && attr == 0);
	uint64_t done = 0;
	while (done < bytes) {
		uint64_t cur_va = iova + done;
		unsigned idx = (unsigned)((cur_va >> 12) & 511u);
		unsigned chunk = 512u - idx;
		uint64_t rem_pages = (bytes - done) >> 12;
		if (chunk > rem_pages) {
			chunk = (unsigned)rem_pages;
		}
		uint64_t *l3 = smmu_walk_l3(c, cur_va, !clear);
		if (l3 == NULL) {
			if (!clear) {
				return false;
			}
			done += (uint64_t)chunk << 12;
			continue;
		}
		bool touched = false;
		if (clear) {
			for (unsigned k = 0; k < chunk; k++) {
				if (l3[idx + k] != 0ull) {
					l3[idx + k] = 0ull;
					touched = true;
				}
			}
		} else {
			uint64_t cur_pa = pa + done;
			for (unsigned k = 0; k < chunk; k++) {
				l3[idx + k] = (cur_pa + ((uint64_t)k << 12)) | attr;
			}
			touched = true;
		}
		if (touched) {
			smmu_mark_dirty(c, &l3[idx]);
		}
		done += (uint64_t)chunk << 12;
	}
	return true;
}

static uint64_t
smmu_translate(const struct gen8_smmu_ctx *c, uint64_t iova)
{
	if (!c->active || iova >= (1ull << c->in_bits)) {
		return 0;
	}
	const uint64_t *t = (const uint64_t *)c->tva;
	for (unsigned level = c->start_level; level < 3; level++) {
		unsigned shift = 39u - 9u * level;
		unsigned width = (level == c->start_level) ? (c->in_bits - shift) : 9u;
		uint64_t e = t[(iova >> shift) & ((1u << width) - 1u)];
		if ((e & 3ull) != 3ull) {
			return 0;
		}
		t = (const uint64_t *)(c->tva + ((e & 0xfffffffff000ull) - c->tpa));
	}
	uint64_t leaf = t[(iova >> 12) & 511u];
	if ((leaf & 3ull) != 3ull) {
		return 0;
	}
	return (leaf & 0xfffffffff000ull) | (iova & 0xfffu);
}

static void
smmu_ctx_down(struct gen8_smmu_ctx *c)
{
	if (!c->active || !gen8_smmu_va) {
		return;
	}
	/* Detach stream first so masters fault instead of bypassing translation. */
	g8_wr(gen8_smmu_va, SMMU_S2CR(c->slot), SMMU_S2CR_FAULT);
	g8_wr(gen8_smmu_va, SMMU_SMR(c->slot), 0);
	g8_wr(gen8_smmu_va, c->cb + 0x00u, 0);
	(void)smmu_tlb_sync(c, true);
	c->active = false;
}

static bool
smmu_ctx_up(const char *who, struct gen8_smmu_ctx *c, const struct gen8_buf *bufs, unsigned nbufs,
    unsigned bank, unsigned asid, unsigned slot, unsigned sid, unsigned tpages, unsigned want_in)
{
	if (!gen8_smmu_va) {
		gen8_smmu_va = ml_io_map(gen8_smmu_pa, SMMU_SIZE);
		if (!gen8_smmu_va) {
			printf("adreno-gen8: SMMU window not mapped\n");
			return false;
		}
	}
	uint32_t id0 = g8_rd(gen8_smmu_va, SMMU_ID0);
	uint32_t id1 = g8_rd(gen8_smmu_va, SMMU_ID1);
	uint32_t id2 = g8_rd(gen8_smmu_va, SMMU_ID2);
	static const uint8_t oas_tbl[16] = { 32, 36, 40, 42, 44, 48 };
	static const uint8_t ubs_tbl[16] = { 32, 36, 40, 42, 44, 49, 64 };
	unsigned oas = ((id2 >> 4) & 15u) < 6 ? oas_tbl[(id2 >> 4) & 15u] : 0;
	if (oas > 40) {
		oas = 40;
	}
	unsigned ubs = ((id2 >> 8) & 15u) < 7 ? ubs_tbl[(id2 >> 8) & 15u] : 32;
	unsigned in_bits = want_in <= ubs ? want_in : 32;
	int oas_code = smmu_width_code(oas);
	if (oas_code < 0) {
		printf("adreno-gen8: %s unsupported OAS %u (id2 %08x)\n", who, oas, id2);
		return false;
	}

	if (!c->tva) {
		c->tva = g8_contig((uint64_t)tpages * 0x1000ull, &c->tpa);
		if (!c->tva) {
			printf("adreno-gen8: %s SMMU table pool (%u pages) alloc failed\n", who, tpages);
			return false;
		}
		c->tpages = tpages;
	} else {
		bzero((void *)c->tva, (size_t)c->tpages * 0x1000u);
		g8_cache_sync(c->tva, (uint64_t)c->tpages * 0x1000ull);
	}
	c->tnext = 1;                   /* page 0 is root table */
	c->in_bits = in_bits;
	c->out_bits = oas;
	c->start_level = 4u - (in_bits - 12u + 8u) / 9u;
	c->bank = bank;
	c->asid = asid;
	c->slot = slot;
	c->sid = sid;
	c->id0 = id0;
	bzero(c->dirty_bits, sizeof(c->dirty_bits));
	c->dirty_any = false;

	/* Map initial static buffers */
	for (unsigned i = 0; i < nbufs; i++) {
		uint64_t attr = smmu_leaf_attr(bufs[i].perm);
		if ((bufs[i].pa >> oas) != 0) {
			printf("adreno-gen8: %s %s pa %#llx exceeds %u-bit OAS\n", who, bufs[i].name, bufs[i].pa, oas);
			return false;
		}
		if (!smmu_map_range_4k(c, bufs[i].iova, bufs[i].pa, bufs[i].bytes, attr)) {
			return false;
		}
	}
	smmu_flush_dirty(c);

	uint64_t page = (id1 & (1u << 31)) ? 0x10000ull : 0x1000ull;
	uint64_t numpage = 1ull << (((id1 >> 28) & 7u) + 1u);
	uint64_t gr1 = page;
	uint64_t cb = (numpage + bank) * page;
	if (cb + 0x1000ull > SMMU_SIZE) {
		printf("adreno-gen8: %s context bank %u out of range\n", who, bank);
		return false;
	}
	c->cb = (uint32_t)cb;

	/* Clean any stale stream/bank state from a previous run before programming. */
	uint32_t sctlr_was = g8_rd(gen8_smmu_va, c->cb);
	if (sctlr_was & 1u) {
		printf("adreno-gen8: %s bank %u was enabled (%08x): disabling stale bank\n", who, bank, sctlr_was);
		g8_wr(gen8_smmu_va, SMMU_S2CR(slot), SMMU_S2CR_FAULT);
		g8_wr(gen8_smmu_va, SMMU_SMR(slot), 0);
		g8_wr(gen8_smmu_va, c->cb, 0);
		(void)smmu_tlb_sync(c, true);
	}

	/* Program bank registers in ArmSmmu4KProgramDisabledContext exact order */
	uint32_t cbar = 0x1f300u;
	uint32_t cba2r = 1u;
	uint32_t tcr2 = (7u << 15) | (1u << 4) | (uint32_t)oas_code;
	uint32_t tcr = (2u << 30) | (1u << 23) | 0x2000u | (64u - in_bits);
	uint64_t ttbr0 = ((uint64_t)asid << 48) | c->tpa;
	uint64_t ttbr1 = ((uint64_t)asid << 48);
	uint32_t mair0 = 0x0000ff44u;
	uint32_t sctlr = 0x1067u;

	g8_wr(gen8_smmu_va, c->cb + 0x04u, GPU_ACTLR);          /* ACTLR */
	g8_wr(gen8_smmu_va, c->cb + 0x00u, 0);                  /* SCTLR = 0 */
	g8_wr(gen8_smmu_va, (uint32_t)(gr1 + 0x800u + bank * 4u), cba2r);
	g8_wr(gen8_smmu_va, (uint32_t)(gr1 + bank * 4u), cbar);
	g8_wr(gen8_smmu_va, c->cb + 0x10u, tcr2);
	g8_wr(gen8_smmu_va, c->cb + 0x30u, tcr);
	g8_wr64(gen8_smmu_va, c->cb + 0x20u, ttbr0);
	g8_wr64(gen8_smmu_va, c->cb + 0x28u, ttbr1);
	g8_wr(gen8_smmu_va, c->cb + 0x38u, mair0);
	g8_wr(gen8_smmu_va, c->cb + 0x3cu, 0);
	g8_wr(gen8_smmu_va, c->cb + 0x58u, 0xffffffffu);        /* clear FSR */
	if (!smmu_tlb_sync(c, false)) {
		printf("adreno-gen8: %s bank %u pre-enable TLB sync timed out\n", who, bank);
		return false;
	}
	g8_wr(gen8_smmu_va, c->cb + 0x00u, sctlr);
	uint32_t rb_sctlr = g8_rd(gen8_smmu_va, c->cb + 0x00u);
	uint32_t rb_fsr = g8_rd(gen8_smmu_va, c->cb + 0x58u);
	if (!(rb_sctlr & 1u)) {
		printf("adreno-gen8: %s bank %u failed to enable (sctlr %08x fsr %08x)\n", who, bank, rb_sctlr, rb_fsr);
		return false;
	}

	/* Route SID via SMR/S2CR (handle EXIDS bit 8 of ID0) */
	bool exids = ((id0 >> 8) & 1u) != 0;
	uint32_t smr_val = (exids ? 0u : (1u << 31)) | (sid & 0xffffu);
	uint32_t s2cr_val = bank | (exids ? (1u << 10) : 0u);
	g8_wr(gen8_smmu_va, SMMU_S2CR(slot), SMMU_S2CR_FAULT);
	g8_wr(gen8_smmu_va, SMMU_SMR(slot), smr_val);
	g8_wr(gen8_smmu_va, SMMU_S2CR(slot), s2cr_val);

	c->active = true;
	printf("adreno-gen8: %s SMMU bank %u slot %u sid %#x up (in %u oas %u tables %u sctlr %08x smr %08x s2cr %08x)\n",
	    who, bank, slot, sid, in_bits, oas, c->tnext, rb_sctlr,
	    g8_rd(gen8_smmu_va, SMMU_SMR(slot)), g8_rd(gen8_smmu_va, SMMU_S2CR(slot)));
	return true;
}

/* ---- HFI transport ------------------------------------------------------------------------------------ */

static inline uint32_t *
hfi_q(unsigned q)
{
	return (uint32_t *)gmu_bufs[3].va + 6u + 12u * q;
}

static bool
hfi_send(uint32_t id, uint32_t *msg, uint32_t dwords, bool verbose)
{
	lck_mtx_lock(&gen8_hfi_lock);
	uint32_t *cq = hfi_q(0), *rq = hfi_q(1);
	uint32_t *cdata = (uint32_t *)(gmu_bufs[3].va + 0x1000u);
	uint32_t *rdata = (uint32_t *)(gmu_bufs[3].va + 0x2000u);
	uint32_t seq = (++gen8_hfi_seq) % 0xfffu;
	if (seq == 0) {
		seq = ++gen8_hfi_seq;
	}
	msg[0] = (seq << 20) | (dwords << 8) | id;

	g8_cache_sync((vm_offset_t)cq, 48);
	uint32_t w = cq[11], r = cq[10];
	uint32_t space = (r - w - 1u) & (HFI_QUEUE_DWORDS - 1u);
	if (space < dwords) {
		printf("adreno-gen8: HFI cmd queue full (r %u w %u)\n", r, w);
		lck_mtx_unlock(&gen8_hfi_lock);
		return false;
	}
	for (uint32_t i = 0; i < dwords; i++) {
		cdata[w] = msg[i];
		w = (w + 1u) % HFI_QUEUE_DWORDS;
	}
	for (; w % 4u; w = (w + 1u) % HFI_QUEUE_DWORDS) {
		cdata[w] = 0xfafafafau;
	}
	g8_cache_sync((vm_offset_t)cdata, 0x1000);
	cq[11] = w;
	g8_cache_sync((vm_offset_t)cq, 48);
	gmu_wr(GMU_HOST2GMU_INTR_SET, 1u);

	for (unsigned tries = 0; tries < 8; tries++) {
		bool ok = false;
		uint32_t info = g8_poll(gen8_gmu, GMU_REG(GMU_GMU2HOST_INTR_INFO), 1u, 1u, 1000000, &ok);
		if (!ok) {
			g8_cache_sync((vm_offset_t)cq, 48);
			uint32_t *dq = hfi_q(2);
			g8_cache_sync((vm_offset_t)dq, 48);
			printf("adreno-gen8: HFI id %u seq %u timeout (intr %08x cmd r %u w %u dbg r %u w %u)\n",
			    id, seq, info, cq[10], cq[11], dq[10], dq[11]);
			if (dq[10] != dq[11]) {
				uint32_t *ddata = (uint32_t *)(gmu_bufs[3].va + 0x3000u);
				g8_cache_sync((vm_offset_t)ddata, 0x1000);
				printf("adreno-gen8:   DBGQ[%u]: %08x %08x %08x %08x\n", dq[10],
				    ddata[dq[10] % HFI_QUEUE_DWORDS], ddata[(dq[10] + 1u) % HFI_QUEUE_DWORDS],
				    ddata[(dq[10] + 2u) % HFI_QUEUE_DWORDS], ddata[(dq[10] + 3u) % HFI_QUEUE_DWORDS]);
			}
			lck_mtx_unlock(&gen8_hfi_lock);
			return false;
		}
		gmu_wr(GMU_GMU2HOST_INTR_CLR, 1u);
		for (;;) {
			g8_cache_sync((vm_offset_t)rq, 48);
			g8_cache_sync((vm_offset_t)rdata, 0x1000);
			uint32_t ri = rq[10];
			if (ri == rq[11]) {
				rq[8] = 1u;
				g8_cache_sync((vm_offset_t)rq, 48);
				break;
			}
			uint32_t resp[19] = { 0 };
			uint32_t hdr = rdata[ri], size = (hdr >> 8) & 0xffu;
			if (size == 0 || size > 19) {
				printf("adreno-gen8: HFI bad resp size %u (hdr %08x)\n", size, hdr);
				lck_mtx_unlock(&gen8_hfi_lock);
				return false;
			}
			for (uint32_t i = 0; i < size; i++) {
				resp[i] = rdata[ri];
				ri = (ri + 1u) % HFI_QUEUE_DWORDS;
			}
			ri = ((ri + 3u) & ~3u) % HFI_QUEUE_DWORDS;
			rq[10] = ri;
			g8_cache_sync((vm_offset_t)rq, 48);
			if ((resp[0] & 0xffu) == HFI_F2H_MSG_ERROR) {
				printf("adreno-gen8: HFI fw error code %u (%08x %08x)\n", resp[1], resp[2], resp[3]);
				continue;
			}
			uint32_t rseq = (resp[1] >> 20) & 0xfffu;
			if (verbose || resp[2] != 0) {
				printf("adreno-gen8: HFI resp %08x for %08x err %u\n", resp[0], resp[1], resp[2]);
			}
			if (rseq != seq) {
				continue;
			}
			bool good = (resp[2] == 0);
			lck_mtx_unlock(&gen8_hfi_lock);
			return good;
		}
	}
	lck_mtx_unlock(&gen8_hfi_lock);
	return false;
}

static bool
gmu_vote_perf(uint32_t perf, uint32_t bw, bool verbose)
{
	uint32_t vote[4] = { 0, 1u, perf, bw };
	return hfi_send(HFI_H2F_MSG_GX_BW_PERF_VOTE, vote, 4, verbose);
}

static bool
gmu_oob_set(void)
{
	bool ok = false;
	gmu_wr(GMU_HOST2GMU_INTR_SET, 1u << 30);
	(void)g8_poll(gen8_gmu, GMU_REG(GMU_GMU2HOST_INTR_INFO), 1u << 31, 1u << 31, 100000, &ok);
	gmu_wr(GMU_GMU2HOST_INTR_CLR, 1u << 31);
	if (ok) {
		gen8_oob_held = true;
	}
	return ok;
}

static void
gmu_oob_clear(void)
{
	if (gen8_gmu && gen8_oob_held) {
		gmu_wr(GMU_HOST2GMU_INTR_SET, 1u << 31);
		gen8_oob_held = false;
	}
}

/* ---- Bring-up stages (Levels 1..15) ------------------------------------------------------------------- */

static bool
gen8_branch_on(uint32_t cbcr, const char *name)
{
	bool ok = false;
	uint32_t v = g8_rd(gen8_gpucc, cbcr);
	if ((v & CBCR_CLK_ENABLE) && !(v & CBCR_CLK_OFF)) {
		return true;
	}
	g8_wr(gen8_gpucc, cbcr, v | CBCR_CLK_ENABLE);
	v = g8_poll(gen8_gpucc, cbcr, CBCR_CLK_OFF, 0, 500, &ok);
	if (!ok) {
		printf("adreno-gen8: %s failed to turn on (%08x)\n", name, v);
	}
	return ok;
}

static bool
gen8_level1(void)
{
	const struct hakios_board *b = hakios_board();
	gen8_gcc_pa = b->clocks.gcc;
	gen8_gpu_pa = b->adreno.gpu;
	gen8_gmu_pa = b->adreno.gmu;
	gen8_gpucc_pa = b->adreno.gpucc;
	gen8_cx_misc_pa = b->adreno.cx_misc;
	gen8_rscc_pa = b->adreno.rscc;
	gen8_smmu_pa = b->adreno.smmu;
	gen8_qfprom_pa = b->adreno.qfprom;

	gen8_cmd_db_size = b->rpmh.cmd_db_size;
	gen8_cmd_db = (const struct cmd_db_header *)ml_io_map_wcomb(b->rpmh.cmd_db, gen8_cmd_db_size);
	gen8_gcc71 = ml_io_map(gen8_gcc_pa + (GCC_GPU_CFG_AHB & ~0xfffu), 0x1000);
	gen8_gcc52 = ml_io_map(gen8_gcc_pa + (GCC_GPLL0_VOTE & ~0xfffu), 0x1000);
	if (!gen8_cmd_db || !gen8_gcc71 || !gen8_gcc52) {
		printf("adreno-gen8: L1: failed to map cmd-db or GCC\n");
		return false;
	}

	/* Read speed-bin fuse (qfprom + 0x142, bits 3..11) */
	if (gen8_qfprom_pa) {
		vm_offset_t qf = ml_io_map(gen8_qfprom_pa, 0x1000);
		if (qf) {
			uint32_t w = g8_rd(qf, 0x140);
			uint32_t bin = (w >> 19) & 0x1ffu;      /* byte 0x142 bits 3..11 = word 0x140 bits 19..27 */
			if (bin != 0) {
				gen8_speed_bin = bin;
			}
			printf("adreno-gen8: L1: qfprom[0x140]=%08x speed_bin=%#x\n", w, gen8_speed_bin);
		}
	}

	uint32_t cfg_ahb = g8_rd(gen8_gcc71, GCC_GPU_CFG_AHB & 0xfffu);
	uint32_t gemnoc = g8_rd(gen8_gcc71, GCC_GEMNOC_GFX & 0xfffu);
	uint32_t gpll0 = g8_rd(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu);
	printf("adreno-gen8: L1: GCC cfg_ahb=%08x gemnoc=%08x gpll0=%08x\n", cfg_ahb, gemnoc, gpll0);
	if (!(cfg_ahb & CBCR_CLK_ENABLE)) {
		g8_wr(gen8_gcc71, GCC_GPU_CFG_AHB & 0xfffu, cfg_ahb | CBCR_CLK_ENABLE);
		bool ok = false;
		cfg_ahb = g8_poll(gen8_gcc71, GCC_GPU_CFG_AHB & 0xfffu, CBCR_CLK_OFF, 0, 500, &ok);
		if (!ok) {
			printf("adreno-gen8: L1: gcc_gpu_cfg_ahb failed (%08x)\n", cfg_ahb);
			return false;
		}
	}

	gen8_gpucc = ml_io_map(gen8_gpucc_pa, GPUCC_SIZE);
	if (!gen8_gpucc) {
		printf("adreno-gen8: L1: GPUCC not mapped\n");
		return false;
	}
	printf("adreno-gen8: L1: GPUCC cx_gdscr=%08x hw=%08x ahb=%08x cx_gmu=%08x smmu_vote=%08x\n",
	    g8_rd(gen8_gpucc, GPUCC_CX_GDSCR), g8_rd(gen8_gpucc, GPUCC_CX_GDS_HW),
	    g8_rd(gen8_gpucc, GPUCC_AHB), g8_rd(gen8_gpucc, GPUCC_CX_GMU),
	    g8_rd(gen8_gpucc, GPUCC_SMMU_VOTE));
	return true;
}

static void
gen8_cx_collapse(void)
{
	if (!gen8_gpucc) {
		return;
	}
	uint32_t g = g8_rd(gen8_gpucc, GPUCC_CX_GDSCR);
	if (!(g & GDSCR_PWR_ON) && !(g8_rd(gen8_gpucc, GPUCC_CX_GDS_HW) & GDSCR_PWR_ON)) {
		gen8_cx_up = false;
		return;
	}
	/* Clear our branch votes and collapse CX GDSC so GMU/SMMU power-cycle cleanly. */
	g8_wr(gen8_gpucc, GPUCC_SMMU_VOTE, g8_rd(gen8_gpucc, GPUCC_SMMU_VOTE) & ~CBCR_CLK_ENABLE);
	g8_wr(gen8_gpucc, GPUCC_AHB, g8_rd(gen8_gpucc, GPUCC_AHB) & ~CBCR_CLK_ENABLE);
	g8_wr(gen8_gpucc, GPUCC_CX_GDSCR, g | GDSCR_SW_COLLAPSE);
	bool off = false;
	uint32_t hw = g8_poll(gen8_gpucc, GPUCC_CX_GDS_HW, GDSCR_PWR_ON, 0, 50000, &off);
	printf("adreno-gen8: CX collapse: gdscr=%08x hw=%08x (%s)\n",
	    g8_rd(gen8_gpucc, GPUCC_CX_GDSCR), hw, off ? "OFF" : "STILL ON");
	delay(2000);
	gen8_cx_up = !off;
}

static bool
gen8_level2(void)
{
	uint32_t g = g8_rd(gen8_gpucc, GPUCC_CX_GDSCR);
	if ((g & GDSCR_PWR_ON) || (g8_rd(gen8_gpucc, GPUCC_CX_GDS_HW) & GDSCR_PWR_ON)) {
		printf("adreno-gen8: L2: CX already on (%08x): resetting stale GMU/SMMU/RSCC and collapsing CX\n", g);
		if (!gen8_gmu) {
			gen8_gmu = ml_io_map(gen8_gmu_pa, GMU_SIZE);
		}
		if (!gen8_smmu_va) {
			gen8_smmu_va = ml_io_map(gen8_smmu_pa, SMMU_SIZE);
		}
		if (gen8_branch_on(GPUCC_AHB, "gpu_cc_ahb") && gen8_gmu) {
			gmu_wr(GMU_HOST2GMU_INTR_SET, 1u << 31);
			gmu_wr(GMU_CM3_SYSRESET, 1u);
			gmu_wr(GMU_HFI_CTRL_INIT, 0u);
		}
		if (gen8_branch_on(GPUCC_SMMU_VOTE, "gpu_cc_smmu_vote") && gen8_smmu_va) {
			uint32_t id1 = g8_rd(gen8_smmu_va, SMMU_ID1);
			uint64_t page = (id1 & (1u << 31)) ? 0x10000ull : 0x1000ull;
			uint64_t numpage = 1ull << (((id1 >> 28) & 7u) + 1u);
			g8_wr(gen8_smmu_va, SMMU_S2CR(GMU_SLOT), SMMU_S2CR_FAULT);
			g8_wr(gen8_smmu_va, SMMU_SMR(GMU_SLOT), 0);
			g8_wr(gen8_smmu_va, SMMU_S2CR(GPU_SLOT), SMMU_S2CR_FAULT);
			g8_wr(gen8_smmu_va, SMMU_SMR(GPU_SLOT), 0);
			g8_wr(gen8_smmu_va, (uint32_t)((numpage + GMU_BANK) * page), 0);
			g8_wr(gen8_smmu_va, (uint32_t)((numpage + GPU_BANK) * page), 0);
		}
		gen8_cx_collapse();
		g = g8_rd(gen8_gpucc, GPUCC_CX_GDSCR);
	}
	if (!(g & GDSCR_PWR_ON)) {
		bool ok = false;
		g8_wr(gen8_gpucc, GPUCC_CX_GDSCR, g & ~GDSCR_SW_COLLAPSE);
		uint32_t hw = g8_poll(gen8_gpucc, GPUCC_CX_GDS_HW, GDSCR_PWR_ON, GDSCR_PWR_ON, 2000, &ok);
		if (!ok) {
			printf("adreno-gen8: L2: CX GDSC failed (gdscr=%08x hw=%08x)\n",
			    g8_rd(gen8_gpucc, GPUCC_CX_GDSCR), hw);
			return false;
		}
	}
	if (!gen8_branch_on(GPUCC_AHB, "gpu_cc_ahb") || !gen8_branch_on(GPUCC_SMMU_VOTE, "gpu_cc_smmu_vote")) {
		return false;
	}
	gen8_cx_up = true;
	printf("adreno-gen8: L2: CX powered on (gdscr=%08x ahb=%08x smmu=%08x)\n",
	    g8_rd(gen8_gpucc, GPUCC_CX_GDSCR), g8_rd(gen8_gpucc, GPUCC_AHB), g8_rd(gen8_gpucc, GPUCC_SMMU_VOTE));
	return true;
}

static bool
gen8_level3(void)
{
	uint32_t v = g8_rd(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu);
	g8_wr(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu, v | (1u << 15) | (1u << 16));
	delay(50);

	uint64_t ans = 0;
	int st = hakios_scm_call(SCM_64 | SCM_SIP | SCM_CALL(SCM_SVC_GPU, SCM_GPU_INIT_REGS),
	    SCM_ONE_VALUE, GPU_ALWAYS_EN_REQ | GPU_TSENSE_EN_REQ, 0, 0, &ans);
	printf("adreno-gen8: L3: GPLL0=%08x SCM GPU_INIT_REGS -> st=%d ans=%#llx\n",
	    g8_rd(gen8_gcc52, GCC_GPLL0_VOTE & 0xfffu), st, ans);
	return st == 0;
}

static bool
gen8_alloc_bufs(const char *who, struct gen8_buf *bufs, unsigned n)
{
	for (unsigned i = 0; i < n; i++) {
		if (bufs[i].va == 0) {
			bufs[i].va = g8_contig(bufs[i].bytes, &bufs[i].pa);
			if (!bufs[i].va) {
				printf("adreno-gen8: %s %s (%#llx bytes) alloc failed\n", who, bufs[i].name, bufs[i].bytes);
				return false;
			}
		} else {
			bzero((void *)bufs[i].va, (size_t)bufs[i].bytes);
			g8_cache_sync(bufs[i].va, bufs[i].bytes);
		}
	}
	return true;
}

static bool
gen8_level4(void)
{
	return gen8_alloc_bufs("GMU", gmu_bufs, GMU_NBUFS) &&
	       smmu_ctx_up("GMU", &gmu_smmu, gmu_bufs, GMU_NBUFS, GMU_BANK, GMU_ASID, GMU_SLOT, GMU_SID,
	           GMU_TABLE_PAGES, 32);
}

static struct gen8_buf *
gmu_buf_for(uint32_t addr, uint32_t size)
{
	for (unsigned i = 0; i < GMU_NBUFS; i++) {
		if (addr >= gmu_bufs[i].iova && size <= gmu_bufs[i].bytes &&
		    addr - gmu_bufs[i].iova <= gmu_bufs[i].bytes - size) {
			return &gmu_bufs[i];
		}
	}
	return NULL;
}

static bool
gmu_fw_load(const uint8_t *fw, uint64_t len)
{
	unsigned itcm = 0, dtcm = 0, mem = 0, bad = 0;
	for (uint64_t off = 0; off + 16 <= len;) {
		uint32_t h[4];
		memcpy(h, fw + off, 16);
		uint32_t addr = h[0], size = h[1];
		const uint8_t *data = fw + off + 16;
		if (size > len - off - 16) {
			printf("adreno-gen8: GMU fw block at %#llx overflows (%#x)\n", off, size);
			return false;
		}
		off += 16 + (uint64_t)size;
		if (size == 0) {
			continue;
		}
		bool tcm = addr < 0x4000u || (addr >= GMU_DTCM_BASE && addr - GMU_DTCM_BASE < 0x4000u);
		if (tcm) {
			if (size < 4) {
				continue;
			}
			if ((size & 3u) || (addr & 3u)) {
				printf("adreno-gen8: GMU fw unaligned TCM block %#x+%#x\n", addr, size);
				return false;
			}
			uint32_t reg = addr < 0x4000u ? (GMU_CM3_ITCM_START + (addr >> 2)) :
			    (GMU_CM3_DTCM_START + ((addr - GMU_DTCM_BASE) >> 2));
			for (uint32_t k = 0; k < size / 4u; k++) {
				uint32_t w;
				memcpy(&w, data + 4u * k, 4);
				gmu_wr(reg + k, w);
			}
			for (uint32_t k = 0; k < size / 4u; k++) {
				uint32_t w;
				memcpy(&w, data + 4u * k, 4);
				if (gmu_rd(reg + k) != w) {
					bad++;
				}
			}
			if (addr < 0x4000u) {
				itcm += size;
			} else {
				dtcm += size;
			}
			continue;
		}
		struct gen8_buf *b = gmu_buf_for(addr, size);
		if (!b) {
			printf("adreno-gen8: GMU fw block %#x+%#x matches no buffer\n", addr, size);
			return false;
		}
		memcpy((void *)(b->va + (addr - b->iova)), data, size);
		g8_cache_sync(b->va + (addr - b->iova), size);
		mem += size;
	}
	printf("adreno-gen8: L5: GMU fw loaded (ITCM %#x DTCM %#x mem %#x bad %u ver %08x)\n",
	    itcm, dtcm, mem, bad, gmu_rd(GMU_CORE_FW_VERSION));
	return bad == 0;
}

static void
gmu_hfi_table_init(void)
{
	struct gen8_buf *h = &gmu_bufs[3];
	uint32_t *t = (uint32_t *)h->va;
	bzero(t, (size_t)h->bytes);
	t[0] = 0;
	t[1] = 24u + 3u * 48u;
	t[2] = 24u >> 2;
	t[3] = 48u >> 2;
	t[4] = 3u;
	t[5] = 3u;
	for (uint32_t q = 0; q < 3; q++) {
		uint32_t *qh = t + 6u + 12u * q;
		qh[0] = 1u;
		qh[1] = (uint32_t)h->iova + 0x1000u * (q + 1u);
		qh[2] = (10u << 8) | q;
		qh[3] = 0x1000u >> 2;
		qh[6] = 1u;
		qh[7] = 1u;
		qh[8] = 1u;
	}
	g8_cache_sync(h->va, h->bytes);
	gen8_hfi_seq = 0;
}

static bool
gen8_level5(void)
{
	if (!gen8_gmu) {
		gen8_gmu = ml_io_map(gen8_gmu_pa, GMU_SIZE);
	}
	if (!gen8_gbif) {
		gen8_gbif = ml_io_map(gen8_gpu_pa + GBIF_CX_CONFIG * 4u, 0x1000);
	}
	if (!gen8_gmu || !gen8_gbif) {
		printf("adreno-gen8: L5: failed to map GMU or GBIF\n");
		return false;
	}

	/* Ensure GMU CM3 is held in reset before loading firmware (handles dirty reboot/return). */
	if (gmu_rd(GMU_CM3_SYSRESET) != 1u) {
		printf("adreno-gen8: L5: GMU was running, asserting CM3 reset\n");
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		gmu_wr(GMU_HFI_CTRL_INIT, 0u);
		delay(1000);
	}

	uint64_t fwlen = 0;
	const uint8_t *fw = hakios_image_file("fw", "gen80200_gmu.bin", &fwlen, NULL);
	if (!fw || fwlen < 32) {
		printf("adreno-gen8: L5: fw/gen80200_gmu.bin missing in RAM disk\n");
		return false;
	}

	gmu_wr(GMU_CX_FALNEXT_INTF, 1u);
	gmu_wr(GMU_CX_FAL_INTF, 1u);
	if (!gmu_fw_load(fw, fwlen)) {
		return false;
	}
	gmu_hfi_table_init();
	gmu_wr(GMU_CM3_FW_INIT_RESULT, 0);
	gmu_wr(GMU_CM3_BOOT_CONFIG, 0x02u);
	gmu_wr(GMU_HFI_QTBL_ADDR, (uint32_t)gmu_bufs[3].iova);
	gmu_wr(GMU_HFI_QTBL_INFO, 1u);
	gmu_wr(GMU_AHB_FENCE_RANGE_0, (1u << 31) | (0x32u << 18) | 0x8c0u);
	gmu_wr(GMU_CM3_CFG, 0x4052u);
	gmu_wr(GMU_GENERAL_10, GMU_CHIPID);
	gmu_wr(GMU_GENERAL_8, ((uint32_t)gmu_bufs[2].iova & 0xfffff000u) |
	    ((uint32_t)(gmu_bufs[2].bytes / 0x1000u - 1u) & 0xffu));
	for (uint32_t i = 0; i < 4; i++) {
		g8_wr(gen8_gbif, 4u * (GBIF_QSB_SIDE0 + i - GBIF_CX_CONFIG), 0x00071e20u);
	}
	g8_wr(gen8_gbif, 0, 0x20023000u);
	g8_wr(gen8_gbif, 0, 0x20023000u);
	gmu_wr(GMU_MRC_GBIF_QOS_CTRL, 0x33u);
	gmu_wr(GMU_SYS_BUS_CONFIG, 1u);
	gmu_wr(GMU_ICACHE_CONFIG, 1u);
	gmu_wr(GMU_DCACHE_CONFIG, 1u);

	uint32_t ver = gmu_rd(GMU_CORE_FW_VERSION);
	uint32_t mask = ver <= 0x20010004u ? 0xffffffffu : 0x1ffu;
	uint32_t want = ver <= 0x20010004u ? 0xbabefaceu : 0x100u;
	gmu_wr(GMU_CM3_SYSRESET, 1u);
	gmu_wr(GMU_GENERAL_9, 0u);
	gmu_wr(GMU_CM3_SYSRESET, 0u);
	bool ok = false;
	uint32_t r = g8_poll(gen8_gmu, GMU_REG(GMU_CM3_FW_INIT_RESULT), mask, want, 100000, &ok);
	if (!ok) {
		printf("adreno-gen8: L5: GMU boot timed out (result=%08x ao_irq=%08x)\n",
		    r, gmu_rd(GMU_AO_HOST_INTR_STATUS));
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		return false;
	}
	gen8_gmu_up = true;

	gmu_wr(GMU_HFI_CTRL_INIT, 1u);
	r = g8_poll(gen8_gmu, GMU_REG(GMU_HFI_CTRL_STATUS), 1u, 1u, 10000, &ok);
	printf("adreno-gen8: L5: GMU booted (fw_init=%08x hfi_status=%08x %s)\n",
	    gmu_rd(GMU_CM3_FW_INIT_RESULT), r, ok ? "READY" : "NOT READY");
	return ok;
}

static unsigned
gen8_cmd_db_levels(const char *res, uint16_t *out, unsigned max)
{
	unsigned count = 0;
	if (!hakios_cmd_db_levels(gen8_cmd_db, gen8_cmd_db_size, res, out, max, &count)) {
		return 0;
	}
	return count;
}

static bool
gen8_arc_vote(uint32_t level, const uint16_t *pri, unsigned np, const uint16_t *sec, unsigned ns, uint32_t *vote)
{
	unsigned p = 0, s = 0, j;
	for (j = 0; j < np; j++) {
		if (pri[j] >= level) {
			p = j;
			break;
		}
	}
	if (j == np) {
		return false;
	}
	for (j = 0; j < ns; j++) {
		if (sec[j] >= level) {
			s = j;
			break;
		} else if (sec[j]) {
			s = j;
		}
	}
	*vote = ((uint32_t)pri[p] << 16) | (s << 8) | p;
	return true;
}

static bool
gen8_level6(void)
{
	uint16_t gfx[32], gmxc[32], mx[32], cx[32];
	unsigned ngfx = gen8_cmd_db_levels("gfx.lvl", gfx, 32);
	unsigned ngmxc = gen8_cmd_db_levels("gmxc.lvl", gmxc, 32);
	unsigned nmx = gen8_cmd_db_levels("mx.lvl", mx, 32);
	unsigned ncx = gen8_cmd_db_levels("cx.lvl", cx, 32);
	const uint16_t *sec = ngmxc ? gmxc : mx;
	unsigned nsec = ngmxc ? ngmxc : nmx;
	if (!ngfx || !nmx || !ncx || !nsec) {
		printf("adreno-gen8: L6: cmd-db missing levels (gfx=%u gmxc=%u mx=%u cx=%u)\n", ngfx, ngmxc, nmx, ncx);
		return false;
	}

	static uint32_t msg[7 + 3 * NGPU_OPP + 2 * NGMU_OPP];
	uint32_t *g = msg + 5;
	bzero(msg, sizeof(msg));
	msg[1] = 0;
	msg[2] = HFI_TABLE_GPU_PERF;
	msg[3] = NGPU_OPP;
	msg[4] = 3u;
	for (unsigned i = 0; i < NGPU_OPP; i++) {
		uint32_t level = i ? gen8_gpu_opps[i - 1].level : 0;
		uint32_t gxv = 0, dep = 0xffffffffu;
		if (!gen8_arc_vote(level, gfx, ngfx, sec, nsec, &gxv)) {
			printf("adreno-gen8: L6: gfx level %#x not in cmd-db\n", level);
			return false;
		}
		if (i) {
			unsigned j;
			for (j = 0; j < nmx && mx[j] < level; j++) {
			}
			if (j == nmx) {
				printf("adreno-gen8: L6: mx level %#x not in cmd-db\n", level);
				return false;
			}
			dep = (0x3fffu << 14) | (j << 8) | 0xffu;
		}
		g[3u * i] = gxv;
		g[3u * i + 1u] = dep;
		g[3u * i + 2u] = i ? (gen8_gpu_opps[i - 1].hz / 1000u) : 0u;
	}
	uint32_t *c = g + 3u * NGPU_OPP;
	c[0] = NGMU_OPP;
	c[1] = 2u;
	for (unsigned i = 0; i < NGMU_OPP; i++) {
		uint32_t level = i ? gen8_gmu_opps[i - 1].level : 0;
		uint32_t cxv = 0;
		if (!gen8_arc_vote(level, cx, ncx, mx, nmx, &cxv)) {
			printf("adreno-gen8: L6: cx level %#x not in cmd-db\n", level);
			return false;
		}
		c[2u + 2u * i] = cxv;
		c[3u + 2u * i] = i ? (gen8_gmu_opps[i - 1].hz / 1000u) : 0u;
	}

	bool ok = hfi_send(HFI_H2F_MSG_TABLE, msg, (uint32_t)(sizeof(msg) / 4u), true);
	printf("adreno-gen8: L6: HFI perf table (%u GPU + %u GMU opps) %s\n", NGPU_OPP - 1, NGMU_OPP - 1,
	    ok ? "ACKED" : "FAILED");
	return ok;
}

static bool
gen8_level7(void)
{
	static uint32_t bw[160];
	uint32_t *cnoc_addrs = bw + 6, *cnoc_data = bw + 12, *ddr_addrs = bw + 24, *ddr_data = bw + 32;
	uint32_t unit[NBCM], width[NBCM], vcd[NBCM];
	bzero(bw, sizeof(bw));
	for (unsigned j = 0; j < NBCM; j++) {
		unsigned slave = 0, len = 0;
		const struct cmd_db_entry *e = hakios_cmd_db_find(gen8_cmd_db, gen8_cmd_db_size, gen8_bcms[j].name, CMD_DB_ANY, &slave);
		const uint8_t *aux = e ? hakios_cmd_db_data(gen8_cmd_db, gen8_cmd_db_size, slave, e, &len) : NULL;
		if (!e || !aux || len < 8) {
			printf("adreno-gen8: L7: cmd-db %s missing\n", gen8_bcms[j].name);
			return false;
		}
		memcpy(&unit[j], aux, 4);
		width[j] = (uint32_t)(aux[4] | ((uint32_t)aux[5] << 8));
		vcd[j] = aux[6];
		ddr_addrs[j] = e->address;
	}
	for (unsigned i = 0; i < NBW_LVL; i++) {
		for (unsigned j = 0; j < NBCM; j++) {
			bool commit = (j == NBCM - 1) || (vcd[j] != vcd[j + 1]);
			uint32_t v;
			if (!gen8_ddr_kbps[i]) {
				v = BCM_CMD(commit, 0, 0, 0);
			} else if (gen8_bcms[j].fixed) {
				v = BCM_CMD(commit, 1, 0, gen8_bcms[j].perfmode);
			} else {
				uint64_t peak = (uint64_t)gen8_ddr_kbps[i] * width[j] / gen8_bcms[j].buswidth;
				peak = peak * 1000ull / unit[j];
				uint32_t vote = (uint32_t)MAX(1ull, MIN(peak, 0x3fffull));
				v = BCM_CMD(commit, 1, vote, vote);
			}
			ddr_data[8u * i + j] = v;
		}
	}
	bw[1] = NBW_LVL;
	bw[3] = NBCM;
	for (unsigned j = 0; j < NBCM; j++) {
		if (ddr_data[j] & (1u << 30)) {
			bw[5] |= 1u << j;
		}
	}
	uint32_t cn0 = hakios_cmd_db_address(gen8_cmd_db, gen8_cmd_db_size, "CN0");
	if (cn0 == 0) {
		printf("adreno-gen8: L7: cmd-db CN0 missing\n");
		return false;
	}
	cnoc_addrs[0] = cn0;
	bw[2] = 1u;
	cnoc_data[0] = BCM_CMD(1, 0, 0, 0);
	cnoc_data[6] = BCM_CMD(1, 1, 0, 1);
	bw[4] = 1u;

	if (!hfi_send(HFI_H2F_MSG_BW_TABLE, bw, 160, true)) {
		printf("adreno-gen8: L7: HFI BW table FAILED\n");
		return false;
	}
	uint32_t fw_start[2] = { 0, 0 }, start[1] = { 0 };
	if (!hfi_send(HFI_H2F_MSG_CORE_FW_START, fw_start, 2, true)) {
		printf("adreno-gen8: L7: HFI CORE_FW_START FAILED\n");
		return false;
	}
	if (!hfi_send(HFI_H2F_MSG_START, start, 1, true)) {
		printf("adreno-gen8: L7: HFI START FAILED\n");
		return false;
	}
	printf("adreno-gen8: L7: HFI started (pwr_clk=%08x rpmh=%08x)\n",
	    gmu_rd(GMU_PWR_CLK_STATUS), gmu_rd(GMU_RPMH_POWER_STATE));
	return true;
}

static bool
gen8_level8(void)
{
	if (!gen8_gpu) {
		gen8_gpu = ml_io_map(gen8_gpu_pa, GPU_SIZE);
		if (!gen8_gpu) {
			printf("adreno-gen8: L8: GPU window not mapped\n");
			return false;
		}
	}
	gmu_wr(GMU_GMU2HOST_INTR_CLR, ~0u);
	gmu_wr(GMU_GMU2HOST_INTR_MASK, ~(1u << 23));

	uint32_t perf = DCVS_INITIAL;
	(void)PE_parse_boot_argn("gpu_perf", &perf, sizeof(perf));
	perf = MAX(1u, MIN(perf, NGPU_OPP - 1u));
	uint32_t bwi = gen8_gpu_opps[perf - 1].bw;
	if (!gmu_vote_perf(perf, bwi, true)) {
		printf("adreno-gen8: L8: GX perf vote failed\n");
		return false;
	}
	gen8_cur_perf = perf;
	if (!gmu_oob_set()) {
		printf("adreno-gen8: L8: OOB GPU_SET not acked\n");
		return false;
	}
	bool ok = false;
	uint32_t st = g8_poll(gen8_gmu, GMU_REG(GMU_PWR_CLK_STATUS), 3u, 0u, 100000, &ok);
	if (!ok) {
		printf("adreno-gen8: L8: GX still off (pwr_clk=%08x)\n", st);
		gmu_oob_clear();
		return false;
	}
	uint32_t rbbm = gr(G8_RBBM_STATUS);
	printf("adreno-gen8: L8: GX ON at %u MHz (pwr_clk=%08x rbbm_status=%08x)\n",
	    gen8_gpu_opps[perf - 1].hz / 1000000u, st, rbbm);
	gmu_oob_clear();
	return true;
}

static bool
gen8_level9(void)
{
	uint64_t len = 0;
	const uint8_t *sqe = hakios_image_file("fw", "gen80200_sqe.fw", &len, NULL);
	if (!sqe || len <= 4 || len - 4 > gpu_bufs[1].bytes) {
		printf("adreno-gen8: L9: fw/gen80200_sqe.fw missing or bad size (%llu)\n", len);
		return false;
	}
	if (!gen8_alloc_bufs("GPU", gpu_bufs, GPU_NBUFS)) {
		return false;
	}
	memcpy((void *)gpu_bufs[1].va, sqe + 4, (size_t)(len - 4));
	g8_cache_sync(gpu_bufs[1].va, gpu_bufs[1].bytes);
	printf("adreno-gen8: L9: SQE %llu bytes loaded at iova %#llx\n", len - 4, gpu_bufs[1].iova);
	return smmu_ctx_up("GPU", &gpu_smmu, gpu_bufs, GPU_NBUFS, GPU_BANK, GPU_ASID, GPU_SLOT, GPU_SID,
	    GPU_TABLE_PAGES, GPU_INPUT_BITS);
}

static bool
gen8_cp_start(bool do_self_test)
{
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	gw(GBIF_HALT, 0);
	(void)gr(GBIF_HALT);
	gw(G8_RBBM_GBIF_HALT, 0);
	(void)gr(G8_RBBM_GBIF_HALT);
	/* Do not write RBBM_SECVID_TSB_* here: reset default is 0, and once TZ authenticates
	 * PAS_GPU on a first run it locks SECVID_TSB so EL1 writes trigger an XPU reset. */

	static const uint32_t pipes[] = { 1, 2, 4, 5, 6, 7 };
	for (unsigned i = 0; i < sizeof(pipes) / sizeof(pipes[0]); i++) {
		gw_pipe(pipes[i], G8_CP_APRIV_CNTL_PIPE, pipes[i] == 1 ? 0x6fu : 0x0fu);
	}
	gw(G8_CP_APERTURE_CNTL_HOST, 0);

	gw64(G8_CP_SQE_INSTR_BASE, gpu_bufs[1].iova);
	gw64(G8_CP_RB_BASE, gpu_bufs[0].iova);
	gw(G8_CP_RB_CNTL, 0x20cu);
	gw64(G8_CP_RB_RPTR_ADDR, gpu_bufs[2].iova + GEN8_MEMPTRS_OFF);
	gw64(G8_CP_RB_RPTR_ADDR_BV, gpu_bufs[2].iova + GEN8_MEMPTRS_OFF + 8u);
	gw(G8_CP_SQE_CNTL, 1u);
	delay(1000);

	gen8_ring_wptr = 0;
	gen8_ring_flushed_wptr = 0;
	ring_put(pkt7(0x17, 1));                /* CP_THREAD_CONTROL */
	ring_put(0x08000000u);                  /* concurrent binning off */
	ring_put(pkt7(0x48, 7));                /* CP_ME_INIT */
	ring_put(0x0000014bu);
	ring_put(0x00000003u);
	ring_put(0x20000000u);
	ring_put(0x00000002u);
	ring_put((uint32_t)(gpu_bufs[2].iova + GEN8_PWRLIST_OFF));
	ring_put(0u);
	ring_put(0x80000000u);
	ring_kick(do_self_test);
	if (!ring_idle(1000, do_self_test)) {
		printf("adreno-gen8: CP_ME_INIT timed out\n");
		return false;
	}
	gen8_core_up = true;
	if (!do_self_test) {
		return true;
	}

	ring_put(pkt7(0x3d, 3));                /* CP_MEM_WRITE */
	ring_put((uint32_t)gpu_bufs[2].iova);
	ring_put(0u);
	ring_put(0xc0ffee00u);
	ring_put(pkt7(0x12, 0));                /* CP_WAIT_MEM_WRITES */
	ring_kick(true);
	bool idle = ring_idle(1000, true);
	g8_cache_sync(gpu_bufs[2].va, 64);
	uint32_t v = ((const volatile uint32_t *)gpu_bufs[2].va)[0];
	printf("adreno-gen8: L10: CP_ME_INIT + secure CP_MEM_WRITE -> %08x (%s)\n",
	    v, (idle && v == 0xc0ffee00u) ? "OK" : "FAIL");
	return idle && v == 0xc0ffee00u;
}

static bool
gen8_level10(void)
{
	if (!gmu_oob_set()) {
		printf("adreno-gen8: L10: OOB GPU_SET failed\n");
		return false;
	}
	bool ok = gen8_cp_start(true);
	gmu_oob_clear();
	return ok;
}

/* Load single-file ELF MBN (gen80200_zap.mbn) via TrustZone PAS 13 into GPU_ZAP_PA (0x9959a000). */
static bool
gen8_zap_load_auth(void)
{
	uint64_t len = 0;
	const uint8_t *mbn = hakios_image_file("fw", "gen80200_zap.mbn", &len, NULL);
	if (!mbn || len < 52 + 3 * 32 || memcmp(mbn, "\177ELF\1\1", 6) != 0) {
		printf("adreno-gen8: L11: fw/gen80200_zap.mbn missing or invalid ELF\n");
		return false;
	}
	uint32_t phoff = 0;
	memcpy(&phoff, mbn + 28, 4);
	uint16_t phentsize = (uint16_t)(mbn[42] | ((uint16_t)mbn[43] << 8));
	uint16_t phnum = (uint16_t)(mbn[44] | ((uint16_t)mbn[45] << 8));
	if (phentsize != 32 || phnum < 3 || phoff + (uint64_t)phnum * 32u > len) {
		printf("adreno-gen8: L11: zap.mbn bad phdr table\n");
		return false;
	}

	struct { uint32_t type, off, va, pa, fsz, msz, flags, align; } ph[16];
	if (phnum > 16) {
		return false;
	}
	memcpy(ph, mbn + phoff, (size_t)phnum * 32u);

	int hash_idx = -1;
	uint64_t min_pa = ~0ull, max_pa = 0;
	for (unsigned i = 0; i < phnum; i++) {
		uint32_t segtype = (ph[i].flags >> 24) & 7u;
		if (segtype == 2u && hash_idx < 0) {
			hash_idx = (int)i;
		}
		if (ph[i].type == 1u && segtype != 2u && ph[i].msz != 0) {
			if (ph[i].pa < min_pa) {
				min_pa = ph[i].pa;
			}
			uint64_t end = ((uint64_t)ph[i].pa + ph[i].msz + 0xfffu) & ~0xfffull;
			if (end > max_pa) {
				max_pa = end;
			}
		}
	}
	if (hash_idx < 0 || min_pa >= max_pa || max_pa - min_pa > GPU_ZAP_SIZE) {
		printf("adreno-gen8: L11: zap.mbn bad segments (hash=%d range=%#llx..%#llx)\n", hash_idx, min_pa, max_pa);
		return false;
	}
	uint32_t hdr_bytes = phoff + (uint32_t)phnum * 32u;
	uint32_t hash_bytes = ph[hash_idx].fsz;
	uint64_t meta_bytes = (uint64_t)hdr_bytes + hash_bytes;
	if (ph[hash_idx].off + (uint64_t)hash_bytes > len || meta_bytes > 0x4000u) {
		printf("adreno-gen8: L11: zap.mbn hash segment out of bounds\n");
		return false;
	}

	/*
	 * Do not call SCM_PAS_SHUTDOWN(PAS_GPU): on SM8850 TrustZone keeps PAS 13
	 * authenticated for the boot lifetime and protects GPU_ZAP_PA with XPU.
	 * On a second kernel run within the same boot, PAS_INIT_IMAGE returns non-zero;
	 * skip touching GPU_ZAP_PA and let CP_SET_SECURE_MODE 0 verify non-secure access.
	 */
	uint64_t ans = 0;

	/* Contiguous metadata buffer: [ELF header + phdrs] + [hash segment] */
	uint64_t meta_pa = 0;
	vm_offset_t meta_va = g8_contig(0x4000u, &meta_pa);
	if (!meta_va) {
		return false;
	}
	memcpy((void *)meta_va, mbn, hdr_bytes);
	memcpy((void *)(meta_va + hdr_bytes), mbn + ph[hash_idx].off, hash_bytes);
	g8_cache_sync(meta_va, meta_bytes);

	int st = hakios_scm_call(SCM_64 | SCM_SIP | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER,
	    PAS_GPU, meta_pa, 0, &ans);
	printf("adreno-gen8: L11: PAS_INIT_IMAGE -> st=%d ans=%#llx\n", st, ans);
	if (st != 0 || ans != 0) {
		printf("adreno-gen8: L11: PAS_GPU already authenticated by TZ; reusing\n");
		gen8_zap_up = true;
		return true;
	}

	st = hakios_scm_call(SCM_64 | SCM_SIP | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES,
	    PAS_GPU, GPU_ZAP_PA, max_pa - min_pa, &ans);
	printf("adreno-gen8: L11: PAS_MEM_SETUP(%#llx, %#llx) -> st=%d ans=%#llx\n",
	    GPU_ZAP_PA, max_pa - min_pa, st, ans);
	if (st != 0 || ans != 0) {
		printf("adreno-gen8: L11: PAS_GPU region busy in TZ; reusing\n");
		gen8_zap_up = true;
		return true;
	}

	volatile uint8_t *zap_mem = (volatile uint8_t *)ml_io_map_wcomb((vm_offset_t)GPU_ZAP_PA, (vm_size_t)GPU_ZAP_SIZE);
	if (!zap_mem) {
		return false;
	}
	/* Byte-wise writes on write-combined I/O mapping (bzero's dc zva faults on Device/WCOMB memory). */
	for (uint64_t k = 0; k < max_pa - min_pa; k++) {
		zap_mem[k] = 0;
	}
	for (unsigned i = 0; i < phnum; i++) {
		uint32_t segtype = (ph[i].flags >> 24) & 7u;
		if (ph[i].type == 1u && segtype != 2u && ph[i].fsz != 0) {
			if (ph[i].off + (uint64_t)ph[i].fsz > len) {
				return false;
			}
			uint64_t dst_off = (uint64_t)ph[i].pa - min_pa;
			const uint8_t *src = mbn + ph[i].off;
			for (uint32_t k = 0; k < ph[i].fsz; k++) {
				zap_mem[dst_off + k] = src[k];
			}
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");

	st = hakios_scm_call(SCM_64 | SCM_SIP | SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_GPU, 0, 0, &ans);
	printf("adreno-gen8: L11: PAS_AUTH_AND_RESET -> st=%d ans=%#llx\n", st, ans);
	if (st != 0 || ans != 0) {
		return false;
	}
	gen8_zap_up = true;
	return true;
}

static bool
gen8_level11(void)
{
	if (!gmu_oob_set()) {
		return false;
	}
	bool ok = gen8_zap_load_auth();
	if (ok) {
		ring_put(pkt7(0x66, 1));        /* CP_SET_SECURE_MODE 0 */
		ring_put(0u);
		ring_kick(true);
		ok = ring_idle(1000, true);
		if (ok) {
			ring_put(pkt7(0x3d, 3));
			ring_put((uint32_t)(gpu_bufs[2].iova + 4u));
			ring_put(0u);
			ring_put(0x5ec0ff00u);
			ring_put(pkt7(0x12, 0));
			ring_kick(true);
			ok = ring_idle(1000, true);
			g8_cache_sync(gpu_bufs[2].va, 64);
			uint32_t v = ((const volatile uint32_t *)gpu_bufs[2].va)[1];
			printf("adreno-gen8: L11: non-secure CP_MEM_WRITE -> %08x (%s)\n",
			    v, (ok && v == 0x5ec0ff00u) ? "OK" : "FAIL");
			ok = ok && (v == 0x5ec0ff00u);
		}
	}
	gmu_oob_clear();
	return ok;
}

static bool
gen8_level12(void)
{
	if (!gmu_oob_set()) {
		return false;
	}
	uint32_t *ib = (uint32_t *)gpu_bufs[3].va;
	ib[0] = pkt7(0x3d, 3);
	ib[1] = (uint32_t)(gpu_bufs[2].iova + 8u);
	ib[2] = 0u;
	ib[3] = 0x1b000012u;
	g8_cache_sync(gpu_bufs[3].va, 64);

	ring_put(pkt7(0x3f, 3));                /* CP_INDIRECT_BUFFER */
	ring_put((uint32_t)gpu_bufs[3].iova);
	ring_put(0u);
	ring_put(4u);
	ring_put(pkt7(0x12, 0));
	ring_kick(true);
	bool idle = ring_idle(1000, true);
	g8_cache_sync(gpu_bufs[2].va, 64);
	uint32_t v = ((const volatile uint32_t *)gpu_bufs[2].va)[2];
	printf("adreno-gen8: L12: CP_INDIRECT_BUFFER -> %08x (%s)\n", v, (idle && v == 0x1b000012u) ? "OK" : "FAIL");
	gmu_oob_clear();
	return idle && v == 0x1b000012u;
}

static void
gen8_ring_time(uint32_t fence, uint32_t end)
{
	uint64_t addr = gpu_bufs[2].iova + GEN8_TIMES_OFF + 16ull * (fence % GEN8_TIMES_COUNT) + 8ull * end;
	ring_put(pkt7(0x3e, 3));                /* CP_REG_TO_MEM */
	ring_put(G8_CP_ALWAYS_ON_COUNTER | (2u << 18) | (1u << 30));
	ring_put((uint32_t)addr);
	ring_put((uint32_t)(addr >> 32));
}

static uint32_t
gen8_submit_framed(const uint64_t *ib, const uint32_t *dwords, uint32_t n, uint32_t thread, bool reset, bool verbose)
{
	const uint64_t mem = gpu_bufs[2].iova + GEN8_MEMPTRS_OFF;
	const uint64_t fence_addr = mem + 4u, bv_addr = mem + 12u;
	if (++gen8_fence == 0) {
		gen8_fence = 1;
	}
	const uint32_t seq = gen8_fence;
	uint32_t v;

	v = 0x80000001u; ring_put_n(0x17, &v, 1);       /* CP_THREAD_CONTROL SYNC|BR */
	if (reset) {
		const uint32_t wait[4] = { 0, (uint32_t)fence_addr, (uint32_t)(fence_addr >> 32), seq - 1u };
		ring_put_n(0x14, wait, 4);              /* CP_WAIT_TIMESTAMP */
		v = 0x80000003u; ring_put_n(0x17, &v, 1);
		v = 0xfu; ring_put_n(0x1f, &v, 1);      /* CP_RESET_CONTEXT_STATE */
		v = 0x80000003u; ring_put_n(0x17, &v, 1);
		v = 0x26u; ring_put_n(0x46, &v, 1);     /* LRZ_FLUSH_INVALIDATE */
		v = 0x80000001u; ring_put_n(0x17, &v, 1);
		ring_put(pkt4(G8_RBBM_PERFCTR_SRAM_INIT_CMD, 1));
		ring_put(1u);
		ring_put(pkt4(G8_RBBM_SLICE_PERFCTR_SRAM_INIT_CMD, 1));
		ring_put(1u);
		v = 0x31u; ring_put_n(0x46, &v, 1);     /* CACHE_INVALIDATE */
		const uint32_t sram[6] = { 3u, G8_RBBM_PERFCTR_SRAM_INIT_STATUS, 0u, 1u, 1u, 0u };
		ring_put_n(0x3c, sram, 6);              /* CP_WAIT_REG_MEM */
	}
	gen8_ring_time(seq, 0);
	v = 0x32u; ring_put_n(0x46, &v, 1);             /* CACHE_FLUSH7 */
	v = 0x33u; ring_put_n(0x46, &v, 1);             /* CACHE_INVALIDATE7 */
	if (gen8_gpu_pre_wfi) {
		ring_put_n(0x26, NULL, 0);              /* CP_WAIT_FOR_IDLE */
	}
	ring_put_n(0x17, &thread, 1);
	if (gen8_gpu_ifpc || !gen8_oob_held) {
		v = 0x101u; ring_put_n(0x65, &v, 1);    /* CP_SET_MARKER: IFPC off */
	}
	for (uint32_t i = 0; i < n; i++) {
		const uint32_t ibp[3] = { (uint32_t)ib[i], (uint32_t)(ib[i] >> 32), dwords[i] };
		ring_put_n(0x3f, ibp, 3);               /* CP_INDIRECT_BUFFER */
	}
	if (gen8_gpu_exact) {
		ring_put_n(0x26, NULL, 0);              /* CP_WAIT_FOR_IDLE */
	}
	v = 1u; ring_put_n(0x17, &v, 1);                /* BR */
	gen8_ring_time(seq, 1);
	ring_put(pkt4(G8_CP_SCRATCH_GLOBAL(2), 1));
	ring_put(seq);
	v = 0x18u; ring_put_n(0x46, &v, 1);             /* CCU_INVALIDATE_DEPTH */
	v = 0x19u; ring_put_n(0x46, &v, 1);             /* CCU_INVALIDATE_COLOR */
	v = 2u; ring_put_n(0x17, &v, 1);                /* BV */
	const uint32_t bvw[4] = { 0x31u | (1u << 27), (uint32_t)bv_addr, (uint32_t)(bv_addr >> 32), seq };
	ring_put_n(0x46, bvw, 4);                       /* BV timestamp */
	v = 1u; ring_put_n(0x17, &v, 1);                /* BR */
	const uint32_t bvwait[4] = { 0u, (uint32_t)bv_addr, (uint32_t)(bv_addr >> 32), seq };
	ring_put_n(0x14, bvwait, 4);                    /* BR waits for BV */
	const uint32_t fw[4] = { 0x31u | (1u << 27) | (1u << 31), (uint32_t)fence_addr, (uint32_t)(fence_addr >> 32), seq };
	ring_put_n(0x46, fw, 4);                        /* ring timestamp + IRQ */
	v = 3u; ring_put_n(0x17, &v, 1);                /* BOTH */
	if (gen8_gpu_ifpc || !gen8_oob_held) {
		v = 0x100u; ring_put_n(0x65, &v, 1);    /* IFPC on */
	}
	ring_kick(verbose);
	return seq;
}

static bool
gen8_level13(void)
{
	if (!gmu_oob_set()) {
		return false;
	}
	static const uint32_t threads[2] = { 1u, 3u };
	bool ok = true;
	for (unsigned k = 0; k < 2 && ok; k++) {
		uint32_t *ib = (uint32_t *)(gpu_bufs[3].va + 0x100u * k);
		uint64_t target = gpu_bufs[2].iova + 0x20u + 4u * k;
		ib[0] = pkt7(0x3d, 3);
		ib[1] = (uint32_t)target;
		ib[2] = (uint32_t)(target >> 32);
		ib[3] = 0x13130000u + k;
		g8_cache_sync(gpu_bufs[3].va + 0x100u * k, 64);

		uint64_t ibva = gpu_bufs[3].iova + 0x100u * k;
		uint32_t ibdw = 4u;
		uint32_t seq = gen8_submit_framed(&ibva, &ibdw, 1, threads[k], k == 0, true);
		bool done = false;
		for (unsigned t = 0; t < 10000; t++) {
			if (hakios_gen8_done(seq)) {
				done = true;
				break;
			}
			delay(100);
		}
		g8_cache_sync(gpu_bufs[2].va, 64);
		uint32_t w = ((const volatile uint32_t *)gpu_bufs[2].va)[8u + k];
		printf("adreno-gen8: L13: framed %s fence %u -> %s word=%08x\n",
		    k ? "BOTH" : "BR", seq, done ? "OK" : "TIMEOUT", w);
		ok = done && (w == 0x13130000u + k);
	}
	gmu_oob_clear();
	return ok;
}

static void
gen8_hw_init_rest(void)
{
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	gw(G8_RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffffu);
	gw64(0xf08u, GEN8_GMEM_BASE);           /* UCHE_CCHE_GC_GMEM_RANGE_MIN */
	gw64(0xae10u, GEN8_GMEM_BASE);          /* SP_HLSQ_GC_GMEM_RANGE_MIN */
	gw64(0xe08u, GEN8_UCHE_TRAP_BASE);      /* UCHE_TRAP_BASE */
	gw64(0xe06u, GEN8_UCHE_TRAP_BASE);      /* UCHE_WRITE_THRU_BASE */
	gw64(0xf06u, GEN8_UCHE_TRAP_BASE);      /* UCHE_CCHE_TRAP_BASE */
	gw64(0xf04u, GEN8_UCHE_TRAP_BASE);      /* UCHE_CCHE_WRITE_THRU_BASE */
	gw(G8_RBBM_PERFCTR_CNTL, 1u);
	gw(G8_RBBM_SLICE_PERFCTR_CNTL, 1u);
	gw(G8_CP_PERFCTR_CP_SEL(0), 1u);

	/* UBWC 6.0 (highest_bank_bit=16, swizzle levels 2+3) */
	gw_pipe(PIPE_BV, 0x8700u, 0x60u);       /* GRAS_NC_MODE_CNTL */
	gw_pipe(PIPE_BR, 0x8700u, 0x60u);
	gw_pipe(PIPE_BR, 0x8e08u, 0x46u);       /* RB_CCU_NC_MODE_CNTL */
	gw_pipe(PIPE_BR, 0x8f00u, 0x28046u);    /* RB_CMP_NC_MODE_CNTL */
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	gw(0xae02u, 0x26u);                     /* SP_NC_MODE_CNTL */
	gw(0xb604u, 0x06u);                     /* TPL1_NC_MODE_CNTL */

	for (unsigned i = 0; i < 20; i++) {
		gw(0xb606u + i, a8xx_bicubic[i]);
	}
	gw(0xe11u, (1u << 7) | 1u);             /* UCHE_CLIENT_PF */

	for (uint32_t pipe = PIPE_NONE; pipe <= PIPE_BV; pipe++) {
		gw(G8_CP_APERTURE_CNTL_HOST, CP_APERTURE_PIPE(pipe));
		for (unsigned i = 0; i < sizeof(a840_nonctxt) / sizeof(a840_nonctxt[0]); i++) {
			if (a840_nonctxt[i].pipes & (1u << pipe)) {
				gw(a840_nonctxt[i].off, a840_nonctxt[i].val);
			}
		}
	}
	gw(G8_CP_APERTURE_CNTL_HOST, 0);

	gw(G8_RBBM_INTERFACE_HANG_INT_CNTL, (1u << 30) | 0xcfffffu);
	gw(G8_RBBM_SLICE_INTERFACE_HANG_INT_CNTL, 1u << 30);

	const uint32_t cntl = 0xffff000bu;
	const unsigned nprot = (unsigned)(sizeof(a840_protect) / sizeof(a840_protect[0]));
	gw_pipe(PIPE_BR, G8_CP_PROTECT_CNTL_PIPE, cntl);
	gw_pipe(PIPE_BV, G8_CP_PROTECT_CNTL_PIPE, cntl);
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	for (unsigned i = 0; i < nprot; i++) {
		gw(G8_CP_PROTECT_GLOBAL(i), a840_protect[i]);
	}
	gw_pipe(PIPE_BR, G8_CP_PROTECT_PIPE(15), a840_protect[nprot - 1]);
	gw_pipe(PIPE_BV, G8_CP_PROTECT_PIPE(15), a840_protect[nprot - 1]);

	gw_pipe(PIPE_BR, 0x8e50u, 1u);          /* RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE */
	static const uint32_t pipes[] = { 1, 2, 4, 5, 6, 7 };
	for (unsigned i = 0; i < sizeof(pipes) / sizeof(pipes[0]); i++) {
		gw_pipe(pipes[i], G8_CP_INTERRUPT_STATUS_MASK_PIPE, 0x7e83f7fu);
		gw_pipe(pipes[i], G8_CP_HW_FAULT_STATUS_MASK_PIPE, 0x77fu);
	}
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	gw(G8_CP_INTERRUPT_STATUS_MASK_GLOBAL, 0x7f007fu);
	gw(G8_RBBM_INT_0_MASK, 0x33d283c2u);

	gw_pipe(PIPE_BR, 0x8e09u, 0x12000000u); /* RB_GC_GMEM_PROTECT */
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	gw(GBIF_CX_CONFIG, gr(GBIF_CX_CONFIG) & ~1u);

	/* Read slice count from CX_MISC_SLICE_ENABLE_FINAL (0x87 * 4) -> 0x44050a31 */
	uint32_t slices = g8_rd(gen8_gmu, gen8_cx_misc_pa + 0x87u * 4u - gen8_gmu_pa) & 7u;
	gen8_chip_id = 0x44050a01u | ((uint32_t)__builtin_popcount(slices) << 4);
	printf("adreno-gen8: L15: a8xx hw_init complete (slices=%x chip_id=%#x ubwc_sp=%#x ubwc_tpl1=%#x)\n",
	    slices, gen8_chip_id, gr(0xae02u), gr(0xb604u));
}

/* ---- GPU completion IRQ (SM8850 GICv3 SPI 0x12c -> INTID 332, level-high) ----------------------------- */

static void
gen8_irq_handler(__unused void *context, uint32_t intid)
{
	if (!__atomic_load_n(&gen8_irq_active, __ATOMIC_ACQUIRE) || !gen8_gpu) {
		gic_v3_spi_mask(intid);
		return;
	}
	uint32_t st = gr(G8_RBBM_INT_0_STATUS);
	gw(G8_RBBM_INT_CLEAR_CMD, st ? st : 0xffffffffu);
	/* Guard level-triggered SPI against any sticky error status bit causing an interrupt storm. */
	uint32_t after = gr(G8_RBBM_INT_0_STATUS) & gen8_rbbm_int_mask;
	if (after != 0) {
		gen8_rbbm_int_mask &= ~after;
		gw(G8_RBBM_INT_0_MASK, gen8_rbbm_int_mask);
		if (__atomic_add_fetch(&gen8_irq_stuck, 1u, __ATOMIC_RELAXED) >= 64u) {
			gic_v3_spi_mask(intid);
			__atomic_store_n(&gen8_irq_active, 0u, __ATOMIC_RELEASE);
		}
	}
	__atomic_add_fetch(&gen8_irq_count, 1ull, __ATOMIC_RELAXED);
	thread_wakeup((event_t)&gen8_fence_chan);
}

static void
gen8_irq_attach(void)
{
	if (!gen8_gpu_irq_en || !gen8_gpu || __atomic_load_n(&gen8_irq_active, __ATOMIC_ACQUIRE)) {
		return;
	}
	gen8_rbbm_int_mask = GEN8_RBBM_INT_MASK_DEFAULT;
	__atomic_store_n(&gen8_irq_count, 0ull, __ATOMIC_RELAXED);
	__atomic_store_n(&gen8_irq_stuck, 0u, __ATOMIC_RELAXED);
	gw(G8_RBBM_INT_CLEAR_CMD, 0xffffffffu);
	gw(G8_RBBM_INT_0_MASK, gen8_rbbm_int_mask);
	__atomic_store_n(&gen8_irq_active, 1u, __ATOMIC_RELEASE);
	kern_return_t kr = gic_v3_spi_attach(GEN8_GPU_IRQ_INTID, false, gen8_irq_handler, NULL);
	if (kr != KERN_SUCCESS) {
		__atomic_store_n(&gen8_irq_active, 0u, __ATOMIC_RELEASE);
		printf("adreno-gen8: GIC SPI %u attach failed (%d), using adaptive polling\n",
		    GEN8_GPU_IRQ_INTID, kr);
		return;
	}
	printf("adreno-gen8: GIC SPI %u (kgsl_3d0_irq) attached (mask %08x)\n",
	    GEN8_GPU_IRQ_INTID, gen8_rbbm_int_mask);
}

static void
gen8_irq_detach(void)
{
	if (__atomic_exchange_n(&gen8_irq_active, 0u, __ATOMIC_ACQ_REL)) {
		gic_v3_spi_detach(GEN8_GPU_IRQ_INTID);
	}
	thread_wakeup((event_t)&gen8_fence_chan);
}

/* ---- DCVS frequency governor (8 ms tick, 160..1200 MHz) ----------------------------------------------- */

static uint64_t
gen8_busy_ticks(void)
{
	uint32_t hi = gmu_rd(GMU_POWER_COUNTER_XO0_H), lo = gmu_rd(GMU_POWER_COUNTER_XO0_L);
	uint32_t hi2 = gmu_rd(GMU_POWER_COUNTER_XO0_H);
	if (hi2 != hi) {
		lo = gmu_rd(GMU_POWER_COUNTER_XO0_L);
	}
	return ((uint64_t)hi2 << 32) | lo;
}

static uint32_t
gen8_level_for(uint64_t hz, uint32_t top)
{
	uint32_t l = 1;
	while (l < top && gen8_gpu_opps[l - 1].hz < hz) {
		l++;
	}
	return l;
}

static void
gen8_dcvs_thread(void *arg, wait_result_t result)
{
	(void)arg;
	(void)result;
	thread_set_thread_name(current_thread(), "hakios-gpu-dcvs");
	uint32_t top = NGPU_OPP - 1u, cur = gen8_cur_perf;
	uint32_t active_floor = DCVS_ACTIVE_FLOOR;
	(void)PE_parse_boot_argn("gpu_perf_max", &top, sizeof(top));
	(void)PE_parse_boot_argn("gpu_floor", &active_floor, sizeof(active_floor));
	top = MAX(1u, MIN(top, NGPU_OPP - 1u));
	active_floor = MAX(1u, MIN(active_floor, top));

	gmu_wr(GMU_AO_GPU_CX_BUSY_MASK, 0xff000000u);
	gmu_wr(GMU_POWER_COUNTER_SELECT_XO0, (gmu_rd(GMU_POWER_COUNTER_SELECT_XO0) & ~0xffu) | (1u << 5));
	gmu_wr(GMU_POWER_COUNTER_ENABLE_A8, 1u);

	const uint32_t initial = MIN(DCVS_INITIAL, top);
	if (cur != initial && gmu_vote_perf(initial, gen8_gpu_opps[initial - 1].bw, false)) {
		cur = initial;
		gen8_cur_perf = cur;
	}
	printf("adreno-gen8: DCVS active (%u..%u MHz, initial %u MHz, active_floor %u MHz, tick %u ms)\n",
	    gen8_gpu_opps[0].hz / 1000000u, gen8_gpu_opps[top - 1].hz / 1000000u,
	    gen8_gpu_opps[cur - 1].hz / 1000000u, gen8_gpu_opps[active_floor - 1].hz / 1000000u, DCVS_TICK_MS);

	uint64_t last_busy = gen8_busy_ticks(), last_t = mach_absolute_time(), idle_since = last_t;
	uint64_t run_ns = 0, boost_until = 0, boost_hz = 0, active_until = 0;
	uint32_t last_fence = gen8_fence;
	uint32_t down = 0, hold = 0, zero_busy_ticks = 0;
	bool xo0_warned = false;

	while (!__atomic_load_n(&gen8_dcvs_stop, __ATOMIC_ACQUIRE)) {
		uint64_t deadline;
		clock_interval_to_deadline(DCVS_TICK_MS, NSEC_PER_MSEC, &deadline);
		(void)assert_wait_deadline(&gen8_dcvs_chan, THREAD_UNINT, deadline);
		thread_block(THREAD_CONTINUE_NULL);
		if (__atomic_load_n(&gen8_dcvs_stop, __ATOMIC_ACQUIRE) || !gen8_kept) {
			break;
		}
		uint64_t busy = gen8_busy_ticks(), t = mach_absolute_time(), ns = 0, now_ns = 0;
		absolutetime_to_nanoseconds(t - last_t, &ns);
		uint64_t busy_ns = MIN(ns, (busy - last_busy) * 625ull / 12ull);
		last_busy = busy;
		last_t = t;
		if (ns == 0) {
			continue;
		}
		uint32_t fnow = gen8_fence;
		uint32_t submits = fnow - last_fence;
		last_fence = fnow;
		bool pending = !hakios_gen8_done(fnow);
		bool active = (busy_ns > 0) || (submits > 0) || pending;
		uint32_t busy_pct = (uint32_t)((busy_ns * 100ull) / ns);
		__atomic_store_n(&gen8_dcvs_busy_pct, busy_pct, __ATOMIC_RELAXED);

		absolutetime_to_nanoseconds(t, &now_ns);
		if (submits > 0 || pending) {
			active_until = now_ns + 80ull * NSEC_PER_MSEC;
		}
		if (__atomic_exchange_n(&gen8_dcvs_kick, 0, __ATOMIC_RELAXED)) {
			boost_hz = MAX(2ull * gen8_gpu_opps[cur - 1].hz, (uint64_t)DCVS_BOOST_MIN_HZ);
			boost_until = now_ns + DCVS_BOOST_NS;
		}

		uint32_t floor_lvl = 1u;
		if (now_ns < active_until) {
			floor_lvl = MAX(floor_lvl, active_floor);
		}
		if (now_ns < boost_until) {
			floor_lvl = MAX(floor_lvl, gen8_level_for(boost_hz, top));
		}

		/*
		 * Fallback if GMU XO0 busy counter reads 0 under active submission load:
		 * scale up by submission rate so the GPU can never stay pinned at low OPP.
		 */
		if (busy_ns == 0 && submits >= 3u) {
			if (++zero_busy_ticks >= 4u && !xo0_warned) {
				xo0_warned = true;
				printf("adreno-gen8: DCVS note: XO0 busy counter 0 under %u submits/%llu ms, using submit-rate boost\n",
				    submits, ns / NSEC_PER_MSEC);
			}
		} else if (busy_ns > 0) {
			zero_busy_ticks = 0;
		}

		uint64_t need = busy_ns * gen8_gpu_opps[cur - 1].hz * 2ull / ns;
		run_ns = (busy_ns * 100ull >= ns * 88ull) ? (run_ns + ns) : 0;
		uint32_t want = cur;
		if (busy_ns * 100ull > ns * 82ull || run_ns >= DCVS_CEILING_NS) {
			want = top;
		} else if (zero_busy_ticks >= 2u && submits >= 8u) {
			want = MAX(want, MIN(12u, top));        /* 726 MHz / BW 5 */
		} else if (zero_busy_ticks >= 2u && submits >= 4u) {
			want = MAX(want, MIN(9u, top));         /* 528 MHz / BW 3 */
		} else if (gen8_level_for(need * 12ull / 10ull, top) > cur) {
			want = gen8_level_for(need * 12ull / 10ull, top);
		} else if (active) {
			if (cur > floor_lvl && need * 10ull <= (uint64_t)gen8_gpu_opps[cur - 2].hz * 7ull) {
				if (++down >= 6u + hold) {
					want = cur - 1u;
				}
			} else {
				down = 0;
			}
		} else {
			uint64_t idle_ns = 0;
			absolutetime_to_nanoseconds(t - idle_since, &idle_ns);
			if (idle_ns >= DCVS_IDLE_NS && cur != initial) {
				want = initial;
			}
		}
		if (active) {
			idle_since = t;
		}
		want = MAX(want, floor_lvl);
		if (want != cur) {
			if (gmu_vote_perf(want, gen8_gpu_opps[want - 1].bw, false)) {
				hold = want > cur ? 2u : 0u;
				cur = want;
				gen8_cur_perf = cur;
			}
			down = 0;
		}
	}
	__atomic_store_n(&gen8_dcvs_running, 0, __ATOMIC_RELEASE);
	(void)thread_terminate(current_thread());
	thread_block(THREAD_CONTINUE_NULL);
}

/* ---- Shutdown & quiesce ------------------------------------------------------------------------------- */

static void
gen8_block_stop(void)
{
	gen8_irq_detach();
	/* Stop DCVS thread first */
	if (__atomic_load_n(&gen8_dcvs_running, __ATOMIC_ACQUIRE)) {
		__atomic_store_n(&gen8_dcvs_stop, 1, __ATOMIC_RELEASE);
		thread_wakeup(&gen8_dcvs_chan);
		for (unsigned t = 0; t < 100 && __atomic_load_n(&gen8_dcvs_running, __ATOMIC_ACQUIRE); t++) {
			IOSleep(5);
		}
	}
	if (gen8_core_up && gen8_gpu && gen8_gmu && !(gmu_rd(GMU_PWR_CLK_STATUS) & 3u)) {
		bool ok = false;
		/* Drain pending GBIF transactions, then lift GBIF_HALT immediately so GMU can read HFI slumber. */
		gw(GBIF_HALT, 1u);
		(void)g8_poll(gen8_gpu, 4u * GBIF_HALT_ACK, 1u, 1u, 5000, &ok);
		gw(GBIF_HALT, 2u);
		(void)g8_poll(gen8_gpu, 4u * GBIF_HALT_ACK, 2u, 2u, 5000, &ok);
		gw(GBIF_HALT, 0u);
		(void)gr(GBIF_HALT);
		gen8_core_up = false;
	}
	if (gen8_gmu) {
		gmu_wr(GMU_HOST2GMU_INTR_SET, 1u << 31);
		gen8_oob_held = false;
	}
	if (gen8_gmu_up && gen8_gmu) {
		uint32_t slumber[3] = { 0, 0, 0 };
		bool sl_ok = hfi_send(HFI_H2F_MSG_PREPARE_SLUMBER, slumber, 3, true);
		bool ok = false;
		uint32_t busy = g8_poll(gen8_gmu, GMU_REG(GMU_AO_GPU_CX_BUSY_STATUS), 1u << 23, 0, 100000, &ok);
		uint32_t rscc_busy = gen8_rscc_pa ? g8_rd(gen8_gmu, (gen8_rscc_pa - gen8_gmu_pa) + 4u * 0x101u) : 0u;
		printf("adreno-gen8: slumber %s (busy=%08x pwr_clk=%08x rpmh=%08x rscc_busy=%08x)\n",
		    sl_ok ? "ACKED" : "TIMEOUT", busy, gmu_rd(GMU_PWR_CLK_STATUS), gmu_rd(GMU_RPMH_POWER_STATE), rscc_busy);
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		gmu_wr(GMU_HFI_CTRL_INIT, 0u);
		gen8_gmu_up = false;
	}
	smmu_ctx_down(&gpu_smmu);
	smmu_ctx_down(&gmu_smmu);
	gen8_zap_up = false;
	gen8_cx_collapse();
}

void
hakios_gen8_quiesce(void)
{
	if (__atomic_exchange_n(&gen8_irq_active, 0u, __ATOMIC_ACQ_REL)) {
		gic_v3_spi_mask(GEN8_GPU_IRQ_INTID);
	}
	if (!gen8_cx_up) {
		return;
	}
	if (gen8_core_up && gen8_gpu && gen8_gmu && !(gmu_rd(GMU_PWR_CLK_STATUS) & 3u)) {
		gw(GBIF_HALT, 3u);
		gw(G8_RBBM_GBIF_HALT, 1u);
		gw(G8_CP_SQE_CNTL, 0u);
		gen8_core_up = false;
	}
	if (gen8_gmu_up && gen8_gmu) {
		gmu_wr(GMU_CM3_SYSRESET, 1u);
		gen8_gmu_up = false;
	}
	smmu_ctx_down(&gpu_smmu);
	smmu_ctx_down(&gmu_smmu);
}

void
hakios_gen8_gpu_stop(void)
{
	if (!gen8_kept) {
		return;
	}
	gen8_kept = false;
	uint32_t waited = 0;
	while (!hakios_gen8_done(gen8_fence) && waited < 5000) {
		delay(100);
		waited++;
	}
	printf("adreno-gen8: stopping GPU (%s after %u us)\n",
	    hakios_gen8_done(gen8_fence) ? "idle" : "busy", waited * 100u);
	gen8_block_stop();
}

void
hakios_gen8_stop(void)
{
	if (gen8_kept) {
		HakiosGPUStop();
	}
}

void
hakios_gen8_minute(void)
{
	if (!gen8_kept) {
		return;
	}
	uint32_t fsr = g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x58u);
	if (fsr & 0xc00001feu) {
		printf("adreno-gen8: SMMU fault fsr=%08x far=%08x%08x fsynr0=%08x\n", fsr,
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x64u),
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x60u),
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x68u));
		g8_wr(gen8_smmu_va, gpu_smmu.cb + 0x58u, fsr);
		gen8_faults++;
	}
}

uint32_t
hakios_gen8_core_mhz(void)
{
	if (!gen8_kept || gen8_cur_perf == 0 || gen8_cur_perf >= NGPU_OPP) {
		return 0;
	}
	return gen8_gpu_opps[gen8_cur_perf - 1].hz / 1000000u;
}

/* ---- HakiosGPU backend (BoardGPU.cpp contract) -------------------------------------------------------- */

bool
hakios_gen8_ready(void)
{
	return gen8_kept;
}

bool
hakios_gen8_parameter(uint32_t which, uint64_t *value)
{
	switch (which) {
	case 0x01:                              /* GPU_ID */
	case 0x08:                              /* PP_PGTABLE */
	case 0x0a:                              /* SUSPENDS */
	case 0x11:                              /* RAYTRACING */
		*value = 0;
		return true;
	case 0x02:                              /* GMEM_SIZE (18 MiB) */
		*value = GEN8_GMEM_BYTES;
		return true;
	case 0x03:                              /* CHIP_ID (0x44050a31 | speed_bin << 32) */
		*value = (uint64_t)gen8_chip_id | ((uint64_t)gen8_speed_bin << 32);
		return true;
	case 0x04:                              /* MAX_FREQ (1200 MHz) */
		*value = gen8_gpu_opps[NGPU_OPP - 2].hz;
		return true;
	case 0x05:                              /* TIMESTAMP */
		if (gen8_kept && gen8_gpu) {
			uint32_t hi = gr(G8_CP_ALWAYS_ON_COUNTER + 1u);
			uint32_t lo = gr(G8_CP_ALWAYS_ON_COUNTER);
			uint32_t hi2 = gr(G8_CP_ALWAYS_ON_COUNTER + 1u);
			if (hi2 != hi) {
				lo = gr(G8_CP_ALWAYS_ON_COUNTER);
			}
			*value = ((uint64_t)hi2 << 32) | lo;
		} else {
			*value = mach_absolute_time();
		}
		return true;
	case 0x06:                              /* GMEM_BASE (64 MiB on A840) */
		*value = GEN8_GMEM_BASE;
		return true;
	case 0x07:                              /* PRIORITIES */
		*value = 1;
		return true;
	case 0x09:                              /* FAULTS */
		*value = gen8_faults;
		return true;
	case 0x10:                              /* HIGHEST_BANK_BIT */
		*value = 16;
		return true;
	case 0x12:                              /* UBWC_SWIZZLE (levels 2 & 3) */
		*value = 6;
		return true;
	case 0x13:                              /* MACROTILE_MODE */
		*value = 1;
		return true;
	case 0x0e:                              /* VA_START */
	case 0x0f:                              /* VA_SIZE */
		if (gpu_va == 0) {
			return false;
		}
		*value = (which == 0x0e) ? GEN8_VA_START : GEN8_VA_SIZE;
		return true;
	default:
		return false;
	}
}

static uint64_t
gen8_va_span(uint64_t size)
{
	uint64_t rounded = (size + GEN8_VA_GRANULE - 1ull) & ~(GEN8_VA_GRANULE - 1ull);
	return gpu_va >= 2 ? (rounded + GEN8_VA_GRANULE) : rounded;
}

uint64_t
hakios_gen8_address(uint64_t size)
{
	if (size == 0 || size > UINT64_MAX - 2ull * GEN8_VA_GRANULE) {
		gen8_va_refused++;
		return 0;
	}
	size = gen8_va_span(size);
	for (unsigned i = 0; i < gen8_va_free_count; i++) {
		if (gen8_va_free[i].size >= size) {
			uint64_t addr = gen8_va_free[i].start;
			gen8_va_free[i].start += size;
			gen8_va_free[i].size -= size;
			if (gen8_va_free[i].size == 0) {
				memmove(&gen8_va_free[i], &gen8_va_free[i + 1],
				    (--gen8_va_free_count - i) * sizeof(gen8_va_free[0]));
			}
			gen8_va_used += size;
			gen8_va_live++;
			return addr;
		}
	}
	gen8_va_refused++;
	return 0;
}

void
hakios_gen8_address_free(uint64_t address, uint64_t size)
{
	unsigned at;
	size = gen8_va_span(size);
	for (at = 0; at < gen8_va_free_count && gen8_va_free[at].start < address; at++) {
	}
	if ((at > 0 && gen8_va_free[at - 1].start + gen8_va_free[at - 1].size > address) ||
	    (at < gen8_va_free_count && address + size > gen8_va_free[at].start)) {
		printf("adreno-gen8: double free of VA %#llx (%#llx)\n", address, size);
		return;
	}
	gen8_va_used -= size;
	gen8_va_live--;
	if (at > 0 && gen8_va_free[at - 1].start + gen8_va_free[at - 1].size == address) {
		gen8_va_free[at - 1].size += size;
		if (at < gen8_va_free_count && address + size == gen8_va_free[at].start) {
			gen8_va_free[at - 1].size += gen8_va_free[at].size;
			memmove(&gen8_va_free[at], &gen8_va_free[at + 1],
			    (--gen8_va_free_count - at) * sizeof(gen8_va_free[0]));
		}
	} else if (at < gen8_va_free_count && address + size == gen8_va_free[at].start) {
		gen8_va_free[at].start = address;
		gen8_va_free[at].size += size;
	} else if (gen8_va_free_count < sizeof(gen8_va_free) / sizeof(gen8_va_free[0])) {
		memmove(&gen8_va_free[at + 1], &gen8_va_free[at],
		    (gen8_va_free_count++ - at) * sizeof(gen8_va_free[0]));
		gen8_va_free[at].start = address;
		gen8_va_free[at].size = size;
	} else {
		gen8_va_lost += size;
	}
	if (gen8_va_free_count > gen8_va_holes_max) {
		gen8_va_holes_max = gen8_va_free_count;
	}
}

void
hakios_gen8_space(uint64_t *used, uint32_t *live, uint64_t *largest, unsigned *holes, unsigned *most,
    uint64_t *lost, uint32_t *refused)
{
	*largest = 0;
	for (unsigned i = 0; i < gen8_va_free_count; i++) {
		if (gen8_va_free[i].size > *largest) {
			*largest = gen8_va_free[i].size;
		}
	}
	*used = gen8_va_used;
	*live = gen8_va_live;
	*holes = gen8_va_free_count;
	*most = gen8_va_holes_max;
	*lost = gen8_va_lost;
	*refused = gen8_va_refused;
}

bool
hakios_gen8_map(uint64_t address, uint64_t phys, bool read_only)
{
	if (!gpu_smmu.active) {
		return false;
	}
	uint64_t attr = smmu_leaf_attr(GEN8_PERM_R | (read_only ? 0u : GEN8_PERM_W));
	return smmu_map_4k(&gpu_smmu, address, phys, attr);
}

bool
hakios_gen8_map_range(uint64_t address, uint64_t phys, uint64_t bytes, bool read_only)
{
	if (!gpu_smmu.active) {
		return false;
	}
	uint64_t attr = smmu_leaf_attr(GEN8_PERM_R | (read_only ? 0u : GEN8_PERM_W));
	return smmu_map_range_4k(&gpu_smmu, address, phys, bytes, attr);
}

void
hakios_gen8_mapped(void)
{
	smmu_flush_dirty(&gpu_smmu);
}

void
hakios_gen8_unmap_defer(uint64_t address, uint64_t size)
{
	if (!gpu_smmu.active || size == 0) {
		return;
	}
	(void)smmu_map_range_4k(&gpu_smmu, address, 0, size, 0);
}

bool
hakios_gen8_unmap_flush(void)
{
	if (!gpu_smmu.active) {
		return true;
	}
	smmu_flush_dirty(&gpu_smmu);
	if (!gen8_kept) {
		return true;
	}
	if (!smmu_tlb_sync(&gpu_smmu, false)) {
		printf("adreno-gen8: SMMU batched TLB sync failed\n");
		return false;
	}
	return true;
}

bool
hakios_gen8_unmap(uint64_t address, uint64_t size)
{
	if (!gpu_smmu.active) {
		return true;
	}
	(void)smmu_map_range_4k(&gpu_smmu, address, 0, size, 0);
	smmu_flush_dirty(&gpu_smmu);
	if (!gen8_kept) {
		return true;
	}
	if (!smmu_tlb_sync(&gpu_smmu, false)) {
		printf("adreno-gen8: SMMU TLB sync failed on unmap %#llx..%#llx\n", address, address + size);
		return false;
	}
	return true;
}

void
hakios_gen8_to_memory(void *start, uint64_t size)
{
	g8_cache_sync((vm_offset_t)start, size);
}

bool
hakios_gen8_done(uint32_t fence)
{
	if (fence == 0) {
		return true;
	}
	volatile uint32_t *mem = (volatile uint32_t *)(gpu_bufs[2].va + GEN8_MEMPTRS_OFF);
	g8_cache_sync((vm_offset_t)mem, 16);
	return (int32_t)(mem[1] - fence) >= 0;
}

/*
 * Wait for `fence` without holding gGPULock:
 *  1) Brief 80 us spin catches sub-0.1 ms GPU submits with zero scheduler wakeup overhead.
 *  2) When GIC SPI 332 (kgsl_3d0_irq) is attached, sleep race-free on gen8_fence_chan with a
 *     2 ms safety slice until deadline; otherwise fall back to adaptive polling (50 -> 200 us).
 */
bool
hakios_gen8_wait(uint32_t fence, uint64_t timeout_ms)
{
	if (fence == 0 || hakios_gen8_done(fence)) {
		return true;
	}
	if (timeout_ms == 0 || !gen8_kept) {
		return false;
	}
	uint64_t began = mach_absolute_time(), patience = 0;
	nanoseconds_to_absolutetime(timeout_ms * NSEC_PER_MSEC, &patience);
	uint64_t end = began + patience;

	/* Fast spin up to ~80 us for tiny submissions */
	for (unsigned s = 0; s < 8; s++) {
		delay(10);
		if (hakios_gen8_done(fence)) {
			return true;
		}
		if (mach_absolute_time() >= end || !gen8_kept) {
			return hakios_gen8_done(fence);
		}
	}

	uint64_t slice_ticks = 0;
	nanoseconds_to_absolutetime(2ull * NSEC_PER_MSEC, &slice_ticks);
	unsigned poll_us = 50;

	for (;;) {
		uint64_t now = mach_absolute_time();
		if (now >= end || !gen8_kept) {
			return hakios_gen8_done(fence);
		}
		if (__atomic_load_n(&gen8_irq_active, __ATOMIC_ACQUIRE)) {
			uint64_t slice = (now + slice_ticks < end) ? (now + slice_ticks) : end;
			(void)assert_wait_deadline((event_t)&gen8_fence_chan, THREAD_UNINT, slice);
			if (hakios_gen8_done(fence) || !gen8_kept) {
				clear_wait(current_thread(), THREAD_AWAKENED);
				return hakios_gen8_done(fence);
			}
			thread_block(THREAD_CONTINUE_NULL);
			if (hakios_gen8_done(fence)) {
				return true;
			}
		} else {
			delay_for_interval(poll_us, NSEC_PER_USEC);
			if (hakios_gen8_done(fence)) {
				return true;
			}
			if (poll_us < 200) {
				poll_us = MIN(200u, poll_us * 2u);
			}
		}
	}
}

void
hakios_gen8_stats(uint32_t *mhz, uint64_t *irqs, uint32_t *busy_pct)
{
	if (mhz != NULL) {
		*mhz = hakios_gen8_core_mhz();
	}
	if (irqs != NULL) {
		*irqs = __atomic_load_n(&gen8_irq_count, __ATOMIC_RELAXED);
	}
	if (busy_pct != NULL) {
		*busy_pct = __atomic_load_n(&gen8_dcvs_busy_pct, __ATOMIC_RELAXED);
	}
}

uint32_t
hakios_gen8_last(void)
{
	return gen8_fence;
}

static void
gen8_collect_times(void)
{
	volatile uint64_t *times = (volatile uint64_t *)(gpu_bufs[2].va + GEN8_TIMES_OFF);
	volatile uint32_t *mem = (volatile uint32_t *)(gpu_bufs[2].va + GEN8_MEMPTRS_OFF);
	g8_cache_sync(gpu_bufs[2].va, 4096);
	uint32_t done = mem[1];
	if (done - gen8_timed > GEN8_TIMES_COUNT) {
		gen8_timed = done - GEN8_TIMES_COUNT;
	}
	while (gen8_timed != done) {
		uint32_t slot = ++gen8_timed % GEN8_TIMES_COUNT;
		if (gen8_timed != 0 && times[2u * slot + 1u] > times[2u * slot]) {
			static const uint32_t under[6] = { 1920, 4800, 9600, 19200, 38400, 76800 };
			uint64_t ticks = times[2u * slot + 1u] - times[2u * slot];
			unsigned by = 0;
			if (gpu_log) {
				hakios_tl("tl: q %u took %llu from %llu\n", gen8_timed,
				    ticks * 10ull / 192ull, times[2u * slot] * 10ull / 192ull);
			}
			while (by < 6 && ticks >= under[by]) {
				by++;
			}
			gen8_timed_by[by]++;
			gen8_ticks += ticks;
			gen8_timed_count++;
		}
	}
}

void
hakios_gen8_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	gen8_collect_times();
	*microseconds = gen8_ticks * 10ull / 192ull;
	*submissions = gen8_timed_count;
	memcpy(by, gen8_timed_by, sizeof(gen8_timed_by));
	bzero(gen8_timed_by, sizeof(gen8_timed_by));
	gen8_ticks = 0;
	gen8_timed_count = 0;
}

uint32_t
hakios_gen8_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	if (!gen8_kept || count == 0 || count > GEN8_RING_WORDS / 8u) {
		return 0;
	}
	const uint32_t wanted = 128u + 4u * count;
	uint32_t room = 0;
	for (unsigned i = 0; i < 20000; i++) {
		room = (gr(G8_CP_RB_RPTR) + GEN8_RING_WORDS - gen8_ring_wptr - 1u) % GEN8_RING_WORDS;
		if (room >= wanted) {
			break;
		}
		delay(100);
	}
	if (room < wanted) {
		return 0;
	}
	/* Avoid flushing the 4 KiB scratch timestamp page on every single submit; harvest before ring wrap. */
	if (gpu_log || (uint32_t)(gen8_fence - gen8_timed) >= 48u) {
		gen8_collect_times();
	}

	/*
	 * Linux upstream a7xx_submit / a8xx_submit always executes userland IBs on BOTH (BR | BV = 3):
	 * Mesa 26.2.5 Gallium Freedreno A8xx begins IBs with CP_SET_MARKER (0x70e30001) and synchronizes
	 * BR and BV inside the IB; running BR-only (1) leaves BV idle and stalls BR at its first BV sync.
	 */
	uint32_t seq = gen8_submit_framed(addresses, words, count, 3u, gen8_need_ctx_reset, false);
	gen8_need_ctx_reset = false;

	/* Wake DCVS governor after an idle gap (>= 25 ms) so touch-to-motion boosts immediately */
	uint64_t now = mach_absolute_time(), gap = 0;
	if (gen8_last_submit_abs != 0) {
		absolutetime_to_nanoseconds(now - gen8_last_submit_abs, &gap);
		if (gap >= 25ull * NSEC_PER_MSEC) {
			__atomic_store_n(&gen8_dcvs_kick, 1, __ATOMIC_RELAXED);
			thread_wakeup(&gen8_dcvs_chan);
		}
	}
	gen8_last_submit_abs = now;
	return seq;
}

void
hakios_gen8_report(const char *why)
{
	if (!gen8_kept) {
		hakios_tl("adreno-gen8: %s: GPU already stopped\n", why);
		return;
	}
	g8_cache_sync(gpu_bufs[2].va, 0x200);
	const uint32_t *mem = (const uint32_t *)(gpu_bufs[2].va + GEN8_MEMPTRS_OFF);
	hakios_tl("adreno-gen8: %s: fence issued %u done %u bv %u; rptr %u bv_rptr %u wptr %u; "
	    "rbbm %08x int0 %08x cp_int %08x\n",
	    why, gen8_fence, mem[1], mem[3], gr(G8_CP_RB_RPTR), gr(G8_CP_RB_RPTR_BV), gen8_ring_wptr,
	    gr(G8_RBBM_STATUS), gr(G8_RBBM_INT_0_STATUS), gr(G8_CP_INTERRUPT_STATUS_GLOBAL));
	for (uint32_t pipe = PIPE_BR; pipe <= PIPE_BV; pipe++) {
		gw(G8_CP_APERTURE_CNTL_HOST, CP_APERTURE_PIPE(pipe));
		hakios_tl("adreno-gen8:   %s IB1 %08x%08x rem %u init %u; IB2 %08x%08x rem %u; fault %08x int %08x sqe %08x prot %08x\n",
		    pipe == PIPE_BR ? "BR" : "BV",
		    gr(G8_CP_IB1_BASE + 1), gr(G8_CP_IB1_BASE), gr(G8_CP_IB1_REM_SIZE), gr(G8_CP_IB1_INIT_SIZE),
		    gr(G8_CP_IB2_BASE + 1), gr(G8_CP_IB2_BASE), gr(G8_CP_IB2_REM_SIZE),
		    gr(G8_CP_HW_FAULT_STATUS_PIPE), gr(G8_CP_INTERRUPT_STATUS_PIPE), gr(G8_CP_SQE_STATUS_PIPE),
		    gr(G8_CP_PROTECT_STATUS_PIPE));
	}
	gw(G8_CP_APERTURE_CNTL_HOST, 0);
	uint32_t fsr = g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x58u);
	if (fsr & 0xc00001feu) {
		hakios_tl("adreno-gen8:   SMMU fault fsr=%08x far=%08x%08x fsynr0=%08x\n", fsr,
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x64u),
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x60u),
		    g8_rd(gen8_smmu_va, gpu_smmu.cb + 0x68u));
		g8_wr(gen8_smmu_va, gpu_smmu.cb + 0x58u, fsr);
	}
	gen8_faults++;
}

bool
hakios_gen8_recover(void)
{
	/*
	 * On SM8850 (Adreno 840v2), asserting RBBM_SW_RESET_CMD and restarting CP after
	 * TrustZone has locked PAS 13 triggers a SoC-level reset. Report the fault cleanly
	 * via hakios_gen8_report() without resetting the host.
	 */
	if (!gen8_kept || !gen8_gpu_recover || gen8_recoveries >= GEN8_RECOVERIES_MAX) {
		return false;
	}
	gen8_recoveries++;
	printf("adreno-gen8: in-place CP reset unsupported after PAS 13 lock on SM8850 (attempt %u)\n", gen8_recoveries);
	return false;
}

/* ---- Main initialization entry point ------------------------------------------------------------------ */

void
hakios_gen8_init(void)
{
	uint32_t level = 0, gpu_arg = 0, keep = 0, ret_after = 0;

	if (!hakios_board_has(HAKIOS_HAS_GPU_GEN8)) {
		return;
	}
	if (!PE_parse_boot_argn("adreno", &level, sizeof(level))) {
		if (!(PE_parse_boot_argn("gpu", &gpu_arg, sizeof(gpu_arg)) && gpu_arg != 0)) {
			return;
		}
		level = 15;
		keep = 1;
	}
	if (level == 0) {
		return;
	}
	if (level > 15) {
		level = 15;
	}
	(void)PE_parse_boot_argn("adreno_keep", &keep, sizeof(keep));
	(void)PE_parse_boot_argn("adreno_return", &ret_after, sizeof(ret_after));
	(void)PE_parse_boot_argn("gpu_exact", &gen8_gpu_exact, sizeof(gen8_gpu_exact));
	(void)PE_parse_boot_argn("gpu_pre_wfi", &gen8_gpu_pre_wfi, sizeof(gen8_gpu_pre_wfi));
	(void)PE_parse_boot_argn("gpu_ifpc", &gen8_gpu_ifpc, sizeof(gen8_gpu_ifpc));
	(void)PE_parse_boot_argn("gpu_irq", &gen8_gpu_irq_en, sizeof(gen8_gpu_irq_en));
	(void)PE_parse_boot_argn("gpu_log", &gpu_log, sizeof(gpu_log));
	(void)PE_parse_boot_argn("gpu_recover", &gen8_gpu_recover, sizeof(gen8_gpu_recover));
	(void)PE_parse_boot_argn("gpu_va", &gpu_va, sizeof(gpu_va));

	printf("adreno-gen8: starting SM8850 Adreno 840v2 bring-up (target level %u, keep=%u, exact=%u pre_wfi=%u ifpc=%u irq=%u)\n",
	    level, keep, gen8_gpu_exact, gen8_gpu_pre_wfi, gen8_gpu_ifpc, gen8_gpu_irq_en);

	bool ok = gen8_level1();
	if (ok && level >= 2) ok = gen8_level2();
	if (ok && level >= 3) ok = gen8_level3();
	if (ok && level >= 4) ok = gen8_level4();
	if (ok && level >= 5) ok = gen8_level5();
	if (ok && level >= 6) ok = gen8_level6();
	if (ok && level >= 7) ok = gen8_level7();
	if (ok && level >= 8) ok = gen8_level8();
	if (ok && level >= 9) ok = gen8_level9();
	if (ok && level >= 10) ok = gen8_level10();
	if (ok && level >= 11) ok = gen8_level11();
	if (ok && level >= 12) ok = gen8_level12();
	if (ok && level >= 13) ok = gen8_level13();

	if (ok && level >= 14) {
		ok = gmu_oob_set();
		if (ok && level >= 15) {
			gen8_hw_init_rest();
		}
		if (ok) {
			/* L14 live dynamic map + translate + ml_phys_read_word + framed IB + unmap self-test */
			uint64_t dyn_pa = 0;
			vm_offset_t dyn_va = g8_contig(0x1000u, &dyn_pa);
			if (dyn_va && hakios_gen8_map(GEN8_VA_START, dyn_pa, false)) {
				hakios_gen8_mapped();
				uint32_t *ib = (uint32_t *)dyn_va;
				uint64_t target = gpu_bufs[2].iova + 0x28u;
				ib[0] = pkt7(0x3d, 3);
				ib[1] = (uint32_t)target;
				ib[2] = (uint32_t)(target >> 32);
				ib[3] = 0x1414cafeu;
				g8_cache_sync(dyn_va, 64);
				uint64_t tr = smmu_translate(&gpu_smmu, GEN8_VA_START);
				uint32_t w0 = tr ? ml_phys_read_word(tr) : 0;
				uint64_t ibva = GEN8_VA_START;
				uint32_t ibdw = 4u;
				uint32_t seq = gen8_submit_framed(&ibva, &ibdw, 1, 1u, false, false);
				bool done = false;
				for (unsigned t = 0; t < 10000; t++) {
					if (hakios_gen8_done(seq)) {
						done = true;
						break;
					}
					delay(100);
				}
				g8_cache_sync(gpu_bufs[2].va, 64);
				uint32_t got = ((const volatile uint32_t *)gpu_bufs[2].va)[10];
				gen8_kept = true;
				bool unm = hakios_gen8_unmap(GEN8_VA_START, 0x1000u);
				gen8_kept = false;
				printf("adreno-gen8: L14: dyn map %#llx->%#llx w0=%08x fence=%u done=%u word=%08x unmap=%u\n",
				    GEN8_VA_START, tr, w0, seq, done, got, unm);
				ok = done && got == 0x1414cafeu && unm;
			} else {
				printf("adreno-gen8: L14: dyn map failed\n");
				ok = false;
			}
		}
	}

	if (ok && level >= 14 && keep) {
		gen8_va_free[0].start = GEN8_VA_START;
		gen8_va_free[0].size = GEN8_VA_SIZE;
		gen8_va_free_count = 1;
		gen8_va_used = gen8_va_lost = 0;
		gen8_va_live = gen8_va_refused = 0;
		gen8_va_holes_max = 1;

		/* Zero scratch fence/timestamps (keep power-up list zeroed) */
		bzero((void *)gpu_bufs[2].va, 0x800);
		g8_cache_sync(gpu_bufs[2].va, 0x800);
		gen8_fence = 0;
		gen8_timed = 0;
		gen8_need_ctx_reset = true;
		gen8_kept = true;
		gen8_irq_attach();

		/* Start DCVS unless gpu_perf pinned a fixed OPP */
		uint32_t fixed = 0;
		if (!PE_parse_boot_argn("gpu_perf", &fixed, sizeof(fixed))) {
			__atomic_store_n(&gen8_dcvs_stop, 0, __ATOMIC_RELEASE);
			__atomic_store_n(&gen8_dcvs_running, 1, __ATOMIC_RELEASE);
			thread_t dcvs = NULL;
			if (kernel_thread_start(gen8_dcvs_thread, NULL, &dcvs) == KERN_SUCCESS) {
				thread_deallocate(dcvs);
			} else {
				__atomic_store_n(&gen8_dcvs_running, 0, __ATOMIC_RELEASE);
			}
		}

		printf("adreno-gen8: READY (chip %#x, GMEM %u MiB @ %#llx, VA %#llx+%#llx) -> starting HakiosGPU\n",
		    gen8_chip_id, GEN8_GMEM_BYTES >> 20, GEN8_GMEM_BASE, GEN8_VA_START, GEN8_VA_SIZE);
		HakiosGPUStart();
		return;
	}

	printf("adreno-gen8: bring-up %s at target level %u (not kept)\n", ok ? "PASSED" : "FAILED", level);
	gen8_block_stop();
	if (ret_after) {
		printf("adreno-gen8: returning to loader (adreno_return=1)\n");
		loader_return();
	}
}
