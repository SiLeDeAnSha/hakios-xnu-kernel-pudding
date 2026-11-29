/*
 * Qualcomm MHI MMIO + BHI / BHIE firmware boot + IPCR/QMI channel transport + GICv3 ITS scaffolding.
 *
 * Targets WCN786x (Peach, PCI 17cb:110e) over PCIe0 BAR0 on SM8850 (Xiaomi 17 "pudding").
 * Runs in polling mode first (MSI-sink page, zero GIC ITS dependency) while also providing
 * verified ARM GICv3 ITS (0x17040000, GITS_TRANSLATER 0x17050040) register probe and 32-byte
 * ITS command packet encoders (MAPC/MAPD/MAPTI/INVALL/SYNC) for DeviceID 0x1401.
 *
 * Pure standard C types so host unit tests (workbench/pcie_mhi_test.c) compile and exercise
 * every state transition, BHIE scatter-gather table builder, IPCR send/recv path, and ITS command
 * encoder under -Wall -Wextra -Werror and sanitizers.
 */
#ifndef _SYS_BOARD_MHI_BHI_H
#define _SYS_BOARD_MHI_BHI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- MHI Core MMIO Registers (relative to BAR0) ------------------------------------------------ */

#define MHI_REG_REGLEN                  0x000u
#define MHI_REG_VER                     0x008u
#define MHI_REG_CFG                     0x010u
#define MHI_REG_CHDBOFF                 0x018u
#define MHI_REG_ERDBOFF                 0x020u
#define MHI_REG_BHIOFF                  0x028u
#define MHI_REG_BHIEOFF                 0x02cu
#define MHI_REG_CTRL                    0x038u
#define MHI_REG_STATUS                  0x048u
#define MHI_REG_CCABAP_LOWER            0x058u
#define MHI_REG_CCABAP_HIGHER           0x05cu
#define MHI_REG_ECABAP_LOWER            0x060u
#define MHI_REG_ECABAP_HIGHER           0x064u
#define MHI_REG_CRCBAP_LOWER            0x068u
#define MHI_REG_CRCBAP_HIGHER           0x06cu
#define MHI_REG_CRDB_LOWER              0x070u
#define MHI_REG_CRDB_HIGHER             0x074u
#define MHI_REG_CTRLBASE_LOWER          0x080u
#define MHI_REG_CTRLBASE_HIGHER         0x084u
#define MHI_REG_CTRLLIMIT_LOWER         0x088u
#define MHI_REG_CTRLLIMIT_HIGHER        0x08cu
#define MHI_REG_DATABASE_LOWER          0x098u
#define MHI_REG_DATABASE_HIGHER         0x09cu
#define MHI_REG_DATALIMIT_LOWER         0x0a0u
#define MHI_REG_DATALIMIT_HIGHER        0x0a4u

/* Peach / WCN786x SoC hardware version register in BAR0 (major >= 2 -> amss20.bin / tmel_peach_20.elf) */
#define MHI_TCSR_SOC_HW_VERSION         0x224u
#define MHI_SOC_HW_VER_MAJOR(v)         (((v) >> 8) & 0xfu)
#define MHI_SOC_HW_VER_MINOR(v)         ((v) & 0xfu)

#define MHI_CTRL_RESET                  (1u << 1)
#define MHI_STATUS_READY                (1u << 0)
#define MHI_STATUS_SYSERR               (1u << 2)
#define MHI_STATE_SHIFT                 8u
#define MHI_STATE_MASK                  0xffu

/* ---- BHI Registers (relative to MHI_REG_BHIOFF) ------------------------------------------------ */

#define BHI_REG_VERSION_LO              0x00u
#define BHI_REG_VERSION_HI              0x04u
#define BHI_REG_IMGADDR_LOW             0x08u
#define BHI_REG_IMGADDR_HIGH            0x0cu
#define BHI_REG_IMGSIZE                 0x10u
#define BHI_REG_IMGTXDB                 0x18u
#define BHI_REG_INTVEC                  0x20u
#define BHI_REG_EXECENV                 0x28u
#define BHI_REG_STATUS                  0x2cu
#define BHI_REG_ERRCODE                 0x30u
#define BHI_REG_ERRDBG1                 0x34u
#define BHI_REG_ERRDBG2                 0x38u
#define BHI_REG_ERRDBG3                 0x3cu

/* ---- BHIE Registers (relative to MHI_REG_BHIEOFF) ---------------------------------------------- */

#define BHIE_REG_TXVECADDR_LOW          0x2cu
#define BHIE_REG_TXVECADDR_HIGH         0x30u
#define BHIE_REG_TXVECSIZE              0x34u
#define BHIE_REG_TXVECDB                0x3cu
#define BHIE_REG_TXVECSTATUS            0x44u
#define BHIE_REG_RXVECADDR_LOW          0x60u
#define BHIE_REG_RXVECADDR_HIGH         0x64u
#define BHIE_REG_RXVECSIZE              0x68u
#define BHIE_REG_RXVECDB                0x70u
#define BHIE_REG_RXVECSTATUS            0x78u

#define MHI_BHI_SEQ_MASK                0x3fffffffu
#define MHI_BHI_STATUS_SHIFT            30u
#define MHI_BHI_XFER_RESET              0u
#define MHI_BHI_XFER_PENDING            1u
#define MHI_BHI_XFER_SUCCESS            2u
#define MHI_BHI_XFER_ERROR              3u

/* ---- MHI States, Execution Environments, Phases & Errors --------------------------------------- */

enum hakios_mhi_state {
	MHI_STATE_RESET  = 0x00u,
	MHI_STATE_READY  = 0x01u,
	MHI_STATE_M0     = 0x02u,
	MHI_STATE_M1     = 0x03u,
	MHI_STATE_M2     = 0x04u,
	MHI_STATE_M3     = 0x05u,
	MHI_STATE_BHI    = 0x07u,
	MHI_STATE_SYSERR = 0xffu,
};

enum hakios_mhi_ee {
	MHI_EE_PBL   = 0u,
	MHI_EE_SBL   = 1u,
	MHI_EE_AMSS  = 2u,              /* Mission Mode */
	MHI_EE_RDDM  = 3u,              /* RAM Dump Download Mode (crash) */
	MHI_EE_WFW   = 4u,              /* WLAN Firmware Mission Mode */
	MHI_EE_PTHRU = 5u,
	MHI_EE_EDL   = 6u,
	MHI_EE_FP    = 7u,
};

enum hakios_mhi_phase {
	MHI_PHASE_IDLE = 0,
	MHI_PHASE_RESETTING,
	MHI_PHASE_SBL_LOADING,
	MHI_PHASE_WAIT_READY,
	MHI_PHASE_NEED_CONTEXTS,
	MHI_PHASE_WAIT_SBL,
	MHI_PHASE_IMAGE_LOADING,
	MHI_PHASE_WAIT_MISSION,
	MHI_PHASE_MISSION_MODE,
	MHI_PHASE_FAILED,
};

enum hakios_mhi_err {
	MHI_ERR_NONE = 0,
	MHI_ERR_LAYOUT,
	MHI_ERR_NOT_PBL,
	MHI_ERR_BHI_XFER,
	MHI_ERR_BHIE_XFER,
	MHI_ERR_SYSERR,
	MHI_ERR_TIMEOUT,
	MHI_ERR_BAD_STATE,
	MHI_ERR_RDDM,
	MHI_ERR_NO_SPACE,
	MHI_ERR_BAD_ARG,
};

/* ---- MHI Contexts, Ring Elements & IPCR Channels (QMI/QRTR) ------------------------------------ */

#define MHI_CTX_BYTES                   44u
#define MHI_MAX_CHANNELS                128u
#define MHI_EVENT_RINGS                 2u
#define MHI_CMD_RING_ELEMENTS           8u
#define MHI_EV0_ELEMENTS                32u
#define MHI_EV1_ELEMENTS                256u
#define MHI_TRE_BYTES                   16u

/* Standard Qualcomm WLAN MHI IPCR (IPC Router / QRTR / QMI) channels */
#define MHI_CHAN_IPCR_OUT               20u             /* Host -> Target (TX) */
#define MHI_CHAN_IPCR_IN                21u             /* Target -> Host (RX) */
#define MHI_IPCR_RING_ELEMENTS          16u
#define MHI_IPCR_BUF_SIZE               4096u

#define MHI_CHSTATE_DISABLED            0u
#define MHI_CHSTATE_ENABLED             1u
#define MHI_CHTYPE_OUTBOUND             1u
#define MHI_CHTYPE_INBOUND              2u
#define MHI_ERSTYPE_VALID               1u
#define MHI_ERSTYPE_EVENT               1u

/* Ring Element (TRE / CRE / ERE) type codes in dword3 bits [23:16] (Linux mhi/common.h) */
#define MHI_PKT_TYPE_TRANSFER           2u
#define MHI_PKT_TYPE_NOOP_CMD           1u
#define MHI_PKT_TYPE_RESET_CHAN_CMD     16u
#define MHI_PKT_TYPE_STOP_CHAN_CMD      17u
#define MHI_PKT_TYPE_START_CHAN_CMD     18u
#define MHI_PKT_TYPE_STATE_CHANGE_EVENT 32u             /* 0x20 */
#define MHI_PKT_TYPE_CMD_COMP_EVENT     33u             /* 0x21 */
#define MHI_PKT_TYPE_TX_EVENT           34u             /* 0x22 */
#define MHI_PKT_TYPE_EE_EVENT           64u             /* 0x40 */

#define MHI_TRE_FLAG_CHAIN              (1u << 0)
#define MHI_TRE_FLAG_IEOB               (1u << 8)
#define MHI_TRE_FLAG_IEOT               (1u << 9)
#define MHI_TRE_FLAG_BEI                (1u << 10)
#define MHI_TRE_TYPE(t)                 (((uint32_t)(t) & 0xffu) << 16)
#define MHI_TRE_GET_TYPE(dw3)           (((dw3) >> 16) & 0xffu)
#define MHI_TRE_GET_CHID(dw3)           (((dw3) >> 24) & 0xffu)
#define MHI_EV_GET_CODE(dw2)            (((dw2) >> 24) & 0xffu)
#define MHI_EV_GET_LEN(dw2)             ((dw2) & 0xffffu)
#define MHI_EV_CC_SUCCESS               1u
#define MHI_EV_CC_EOT                   2u
#define MHI_EV_CC_EOB                   4u

#define MHI_BHIE_DEFAULT_SEG_SIZE       (512u * 1024u)
#define MHI_BHI_SBL_MAX_SIZE            (512u * 1024u)

/* One BHIE scatter-gather vector entry (little-endian DMA layout read by WCN786x). */
struct hakios_bhie_vec_entry {
	uint64_t addr;
	uint64_t size;
};

/* One 16-byte MHI ring element (Transfer / Command / Event). */
struct hakios_mhi_tre {
	uint64_t ptr;
	uint32_t dword2;
	uint32_t dword3;
};

struct hakios_mhi_io {
	uint32_t (*read32)(void *ctx, uint32_t reg);
	void     (*write32)(void *ctx, uint32_t reg, uint32_t val);
	void     (*sleep_us)(void *ctx, uint32_t us);
	void     *ctx;
	uint32_t bar_size;              /* mapped BAR0 bytes; 0 -> read MHI_REG_REGLEN */
};

struct hakios_mhi_ring {
	uint8_t  *va;
	uint64_t  pa;
	uint32_t  elements;
	uint32_t  wp_idx;               /* host write index */
	uint32_t  rp_idx;               /* host read / completion index */
};

struct hakios_mhi_ipcr_state {
	bool                   opened;
	struct hakios_mhi_ring tx_ring;
	struct hakios_mhi_ring rx_ring;
	uint8_t               *tx_buf_va;
	uint64_t               tx_buf_pa;
	uint8_t               *rx_buf_va;
	uint64_t               rx_buf_pa;
	uint32_t               buf_size;
	uint32_t               tx_completions;
	uint32_t               rx_ready_count;
	uint32_t               rx_ready_len[MHI_IPCR_RING_ELEMENTS];
	uint32_t               rx_ready_slot[MHI_IPCR_RING_ELEMENTS];
	uint32_t               rx_head;
	uint32_t               rx_tail;
};

struct hakios_mhi_ctx {
	struct hakios_mhi_io         io;
	uint32_t                     reglen;
	uint32_t                     version;
	uint32_t                     chdb_off;
	uint32_t                     erdb_off;
	uint32_t                     bhi_off;
	uint32_t                     bhie_off;
	uint32_t                     soc_hw_ver;

	/* Boot state machine */
	enum hakios_mhi_phase        phase;
	enum hakios_mhi_phase        failed_phase;
	enum hakios_mhi_err          error;
	uint32_t                     ee;
	uint32_t                     state;
	uint32_t                     seq;
	uint32_t                     msi_vector;
	uint32_t                     errcode;
	uint32_t                     last_status;
	uint64_t                     sbl_pa;
	uint32_t                     sbl_size;
	uint64_t                     table_pa;
	uint32_t                     table_size;

	/* Context arrays & event/command rings (DMA memory < 4 GB) */
	uint8_t                     *ctx_va;
	uint64_t                     ctx_pa;
	uint32_t                     ctx_bytes;
	uint32_t                     ev_ctx_off;
	uint32_t                     cmd_ctx_off;
	struct hakios_mhi_ring       ev_ring[MHI_EVENT_RINGS];
	struct hakios_mhi_ring       cmd_ring;
	uint64_t                     ev_acked_rp[MHI_EVENT_RINGS];
	uint32_t                     cmd_completions;
	uint32_t                     last_cmd_cc;
	uint32_t                     total_events;
	uint32_t                     last_ev_dw2;
	uint32_t                     last_ev_dw3;
	uint32_t                     failed_ch;

	/* IPCR / QMI channels 20 (TX) & 21 (RX) */
	struct hakios_mhi_ipcr_state ipcr;
};

struct hakios_mhi_fw_names {
	const char *sbl_tmel;           /* e.g. "tmel_peach_20.elf" */
	const char *amss;               /* e.g. "amss20.bin" */
	const char *phy_ucode;          /* e.g. "phy_ucode20.elf" */
	const char *aux_ucode;          /* e.g. "aux_ucode20.elf" */
};

/* ---- ARM GICv3 ITS MSI Scaffolding (0x17040000, GITS_TRANSLATER 0x17050040) -------------------- */

#define GITS_REG_CTLR                   0x00000u
#define GITS_REG_IIDR                   0x00004u
#define GITS_REG_TYPER                  0x00008u
#define GITS_REG_CBASER                 0x00080u
#define GITS_REG_CWRITER                0x00088u
#define GITS_REG_CREADR                 0x00090u
#define GITS_REG_BASER(n)               (0x00100u + 8u * (uint32_t)(n))
#define GITS_REG_TRANSLATER             0x10040u

#define GITS_CTLR_ENABLED               (1u << 0)
#define GITS_CTLR_QUIESCENT             (1u << 31)

#define GITS_CMD_MAPD                   0x08u
#define GITS_CMD_MAPC                   0x09u
#define GITS_CMD_MAPTI                  0x0au
#define GITS_CMD_INVALL                 0x0du
#define GITS_CMD_SYNC                   0x05u

#define GITS_LPI_BASE_DEFAULT           8192u
#define GITS_MSI_VECTORS_MAX            32u

struct hakios_gic_its_cmd {
	uint64_t dw[4];
};

struct hakios_gic_its_info {
	uint32_t ctlr;
	uint32_t iidr;
	uint64_t typer;
	uint8_t  devbits;
	uint8_t  idbits;
	uint8_t  itt_entry_bytes;
	bool     pta;                   /* true: target is Redistributor PA; false: PE number */
	bool     enabled;
};

struct hakios_gic_its_msi_plan {
	uint64_t                  translater_pa;        /* e.g. 0x17050040 */
	uint32_t                  device_id;            /* e.g. 0x1401 */
	uint32_t                  lpi_base;             /* e.g. 8192 */
	uint32_t                  vector_count;         /* e.g. 32 */
	uint16_t                  collection_id;
	uint32_t                  cmd_count;
	struct hakios_gic_its_cmd cmds[GITS_MSI_VECTORS_MAX + 4u];
};

/* ---- MHI / BHI / BHIE / IPCR / ITS Function Prototypes ----------------------------------------- */

/* Select Peach v1 vs v2 firmware filenames from TCSR_SOC_HW_VERSION. */
void hakios_mhi_fw_names(uint32_t soc_hw_ver, struct hakios_mhi_fw_names *out);

/* Probe & validate MHI/BHI/BHIE register offsets inside BAR0. Returns 0 on success, -1 on error. */
int hakios_mhi_open(struct hakios_mhi_ctx *m, const struct hakios_mhi_io *io);
uint32_t hakios_mhi_read_ee(struct hakios_mhi_ctx *m);
uint32_t hakios_mhi_read_state(struct hakios_mhi_ctx *m);
uint32_t hakios_mhi_read_soc_hw_ver(struct hakios_mhi_ctx *m);

/*
 * Build a BHIE scatter-gather vector table for an image of `image_size` bytes split into
 * `segment_size` chunks located at `seg_pas[]`. Returns entry count (> 0), or 0 on error.
 */
uint32_t hakios_mhi_bhie_build_table(struct hakios_bhie_vec_entry *table, uint32_t max_entries,
    const uint64_t *seg_pas, uint32_t seg_count, uint32_t image_size, uint32_t segment_size);

/*
 * Minimum DMA bytes required for hakios_mhi_init_contexts() (channel/event/cmd contexts +
 * event rings 0 & 1 + command ring).
 */
uint32_t hakios_mhi_context_area_size(void);

/* Program MHI Channel/Event/Command context arrays into DMA buffer and MHI MMIO registers. */
bool hakios_mhi_init_contexts(struct hakios_mhi_ctx *m, void *ctx_va, uint64_t ctx_pa, uint32_t ctx_bytes);

/* Non-blocking MHI boot state machine. */
enum hakios_mhi_phase hakios_mhi_boot_begin(struct hakios_mhi_ctx *m, uint32_t msi_vector,
    uint64_t sbl_pa, uint32_t sbl_size, uint64_t table_pa, uint32_t table_size, uint32_t seq);
enum hakios_mhi_phase hakios_mhi_boot_step(struct hakios_mhi_ctx *m);
enum hakios_mhi_phase hakios_mhi_boot_contexts_done(struct hakios_mhi_ctx *m);
enum hakios_mhi_phase hakios_mhi_boot_timeout(struct hakios_mhi_ctx *m);

/* Bounded polling runner: drives PBL -> BHI SBL -> READY -> contexts -> M0 -> BHIE -> MISSION_MODE. */
bool hakios_mhi_boot_run(struct hakios_mhi_ctx *m, uint32_t msi_vector,
    uint64_t sbl_pa, uint32_t sbl_size, uint64_t table_pa, uint32_t table_size,
    uint32_t seq, uint32_t timeout_ms);

/* Poll event rings in polling mode, acknowledge processed entries, and update ERDB doorbells. */
uint32_t hakios_mhi_events_poll(struct hakios_mhi_ctx *m);

/* Clean host MHI reset (bounded timeout). Returns true if RESET bit cleared. */
bool hakios_mhi_reset(struct hakios_mhi_ctx *m, uint32_t timeout_ms);

/*
 * MHI IPCR/QMI channels 20 (TX) and 21 (RX) over polling mode.
 * `dma_va`/`dma_pa` must provide at least hakios_mhi_ipcr_area_size() bytes below 4 GB.
 */
uint32_t hakios_mhi_ipcr_area_size(void);
bool hakios_mhi_ipcr_open(struct hakios_mhi_ctx *m, void *dma_va, uint64_t dma_pa,
    uint32_t dma_bytes, uint32_t timeout_ms);
int hakios_mhi_ipcr_send(struct hakios_mhi_ctx *m, const void *data, uint32_t len, uint32_t timeout_ms);
int hakios_mhi_ipcr_recv(struct hakios_mhi_ctx *m, void *buf, uint32_t max_len, uint32_t timeout_ms);

/* Read-only GICv3 ITS capability probe and 32-byte ITS command packet encoders. */
bool hakios_gic_its_probe(uint32_t (*rd32)(void *ctx, uint32_t off), void *ctx,
    struct hakios_gic_its_info *out);
void hakios_gic_its_cmd_mapc(struct hakios_gic_its_cmd *cmd, uint16_t icid, uint64_t rd_target, bool valid);
void hakios_gic_its_cmd_mapd(struct hakios_gic_its_cmd *cmd, uint32_t device_id, uint64_t itt_pa,
    uint8_t size_bits, bool valid);
void hakios_gic_its_cmd_mapti(struct hakios_gic_its_cmd *cmd, uint32_t device_id, uint32_t event_id,
    uint32_t intid, uint16_t icid);
void hakios_gic_its_cmd_invall(struct hakios_gic_its_cmd *cmd, uint16_t icid);
void hakios_gic_its_cmd_sync(struct hakios_gic_its_cmd *cmd, uint64_t rd_target);
bool hakios_gic_its_build_msi_plan(uint64_t its_phys, uint32_t device_id, uint64_t itt_pa,
    uint64_t rd_target, uint16_t icid, uint32_t lpi_base, uint32_t vector_count,
    struct hakios_gic_its_msi_plan *out);

const char *hakios_mhi_phase_name(enum hakios_mhi_phase phase);
const char *hakios_mhi_err_name(enum hakios_mhi_err err);

#endif /* _SYS_BOARD_MHI_BHI_H */
