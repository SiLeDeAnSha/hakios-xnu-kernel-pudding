/*
 * AudioReach SPF / GPR (Generic Packet Router) protocol and transport interface
 * between the ADSP GLINK driver (drivers/board/adsp.c, channel "adsp_apps") and
 * SM8850 audio clients (drivers/board/sound_spf.c, drivers/board/mic_wcd939x.c).
 *
 * Wire structures and opcodes match Linux sound/soc/qcom/qdsp6/{audioreach.h,q6prm.h}
 * and include/linux/soc/qcom/apr.h. Self-contained so host tests in workbench/ can
 * include it directly without XNU kernel headers.
 */
#ifndef _SYS_HAKIOS_SPF_GPR_H_
#define _SYS_HAKIOS_SPF_GPR_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- GPR Transport Constants --------------------------------------------------------------- */

#define HAKIOS_GPR_CHANNEL_NAME         "adsp_apps"
#define HAKIOS_GPR_PKT_VER              0u
#define HAKIOS_GPR_HDR_WORDS            6u      /* 6 x 32-bit words = 24 bytes */
#define HAKIOS_GPR_HDR_SIZE             24u
#define HAKIOS_GPR_MAX_PAYLOAD          1536u   /* covers APM_CMD_GRAPH_OPEN TLV payloads */
#define HAKIOS_GPR_MAX_REPLY_PAYLOAD    512u
#define HAKIOS_GPR_MAX_CLIENTS          16u

/* GPR domain IDs */
#define GPR_DOMAIN_ID_MODEM             1u
#define GPR_DOMAIN_ID_ADSP              2u
#define GPR_DOMAIN_ID_APPS              3u
#define GPR_DOMAIN_ID_SDSP              4u
#define GPR_DOMAIN_ID_CDSP              5u

/* Static ADSP module instance IDs (dest_port) */
#define GPR_APM_MODULE_IID              1u
#define GPR_PRM_MODULE_IID              2u
#define GPR_AMDB_MODULE_IID             3u
#define GPR_VCPM_MODULE_IID             4u

/* Reserved HakiOS APPS client src_port assignments */
#define HAKIOS_GPR_PORT_ADSP_CORE       0x1000u /* adsp.c step 11 SPF state probe */
#define HAKIOS_GPR_PORT_PB_CTRL         0x1001u /* sound_spf.c APM/PRM control */
#define HAKIOS_GPR_PORT_CAP_CTRL        0x1002u /* mic_wcd939x.c APM/PRM control */
#define HAKIOS_GPR_PORT_PB_DATA         0x2001u /* sound_spf.c WR_SH_MEM_EP stream */
#define HAKIOS_GPR_PORT_CAP_DATA        0x2002u /* mic_wcd939x.c RD_SH_MEM_EP stream */

/* Standard GPR header (24 bytes, little-endian, matching Linux struct gpr_hdr) */
struct hakios_gpr_hdr {
	uint32_t version:4;     /* 0 (HAKIOS_GPR_PKT_VER) */
	uint32_t hdr_size:4;    /* 6 (HAKIOS_GPR_HDR_WORDS) */
	uint32_t pkt_size:24;   /* total bytes: 24 + payload_len */
	uint32_t dest_domain:8; /* GPR_DOMAIN_ID_ADSP = 2 */
	uint32_t src_domain:8;  /* GPR_DOMAIN_ID_APPS = 3 */
	uint32_t reserved:16;   /* 0 */
	uint32_t src_port;
	uint32_t dest_port;
	uint32_t token;
	uint32_t opcode;
} __attribute__((packed));

_Static_assert(sizeof(struct hakios_gpr_hdr) == HAKIOS_GPR_HDR_SIZE, "hakios_gpr_hdr must be 24 bytes");

static inline void
hakios_gpr_hdr_init(struct hakios_gpr_hdr *hdr, uint32_t src_port, uint32_t dest_port,
    uint32_t token, uint32_t opcode, uint32_t payload_len)
{
	hdr->version = HAKIOS_GPR_PKT_VER;
	hdr->hdr_size = HAKIOS_GPR_HDR_WORDS;
	hdr->pkt_size = (HAKIOS_GPR_HDR_SIZE + payload_len) & 0xffffffu;
	hdr->dest_domain = GPR_DOMAIN_ID_ADSP;
	hdr->src_domain = GPR_DOMAIN_ID_APPS;
	hdr->reserved = 0;
	hdr->src_port = src_port;
	hdr->dest_port = dest_port;
	hdr->token = token;
	hdr->opcode = opcode;
}

/* Basic response payload for GPR_BASIC_RSP_RESULT (0x02001005) */
struct hakios_gpr_basic_rsp {
	uint32_t opcode;
	uint32_t status;        /* 0 = AR_EOK */
} __attribute__((packed));

/* Synchronous call reply buffer filled by hakios_adsp_gpr_call() */
struct hakios_gpr_reply {
	struct hakios_gpr_hdr hdr;
	uint32_t payload_len;
	uint8_t  payload[HAKIOS_GPR_MAX_REPLY_PAYLOAD];
};

/* ---- GPR / APM / PRM / DATA Opcodes -------------------------------------------------------- */

#define GPR_BASIC_RSP_RESULT                            0x02001005u

/* APM (Audio Processing Manager, dest_port = GPR_APM_MODULE_IID) */
#define APM_CMD_GRAPH_OPEN                              0x01001000u
#define APM_CMD_GRAPH_PREPARE                           0x01001001u
#define APM_CMD_GRAPH_START                             0x01001002u
#define APM_CMD_GRAPH_STOP                              0x01001003u
#define APM_CMD_GRAPH_CLOSE                             0x01001004u
#define APM_CMD_GRAPH_FLUSH                             0x01001005u
#define APM_CMD_SET_CFG                                 0x01001006u
#define APM_CMD_GET_CFG                                 0x01001007u
#define APM_CMD_SHARED_MEM_MAP_REGIONS                  0x0100100Cu
#define APM_CMD_SHARED_MEM_UNMAP_REGIONS                0x0100100Du
#define APM_CMD_GET_SPF_STATE                           0x01001021u

#define APM_CMD_RSP_SHARED_MEM_MAP_REGIONS              0x02001001u
#define APM_CMD_RSP_GET_SPF_STATE                       0x02001007u
#define APM_SPF_STATE_READY                             1u

/* PRM (Platform Resource Manager, dest_port = GPR_PRM_MODULE_IID) */
#define PRM_CMD_REQUEST_HW_RSC                          0x0100100Fu
#define PRM_CMD_RELEASE_HW_RSC                          0x01001010u
#define PRM_CMD_RSP_REQUEST_HW_RSC                      0x02001002u
#define PRM_CMD_RSP_RELEASE_HW_RSC                      0x02001003u

#define PARAM_ID_RSC_LPASS_CORE                         0x0800102Bu
#define PARAM_ID_RSC_AUDIO_HW_CLK                       0x0800102Cu
#define PARAM_ID_RSC_HW_CORE                            0x08001032u

/* PRM HW Core IDs (Linux sound/soc/qcom/qdsp6/q6prm.h) */
#define PRM_LPASS_HW_CORE_ID_LPASS                      1u
#define PRM_LPASS_HW_CORE_ID_DCODEC                     2u

/* PRM Clock IDs (Linux q6prm.h + Qualcomm prm_api.h + phone.dts audio-ref-clk) */
#define LPASS_CLK_ID_PRI_MI2S_IBIT                      0x100u
#define LPASS_CLK_ID_PRI_TDM_IBIT                       0x200u
#define LPASS_CLK_ID_VA_CORE_MCLK                       0x307u
#define LPASS_CLK_ID_VA_CORE_NPL_MCLK                   0x308u
#define LPASS_CLK_ID_TX_CORE_MCLK                       0x30Cu
#define LPASS_CLK_ID_TX_CORE_NPL_MCLK                   0x30Du
#define LPASS_CLK_ID_RX_CORE_MCLK                       0x30Eu
#define LPASS_CLK_ID_RX_CORE_NPL_MCLK                   0x30Fu
#define LPASS_CLK_ID_RX_CORE_TX_MCLK                    0x312u
#define LPASS_CLK_ATTR_COUPLE_NO                        1u
#define LPASS_CLK_ATTR_INVERT_COUPLE_NO                 4u
#define LPASS_CLK_ROOT_DEFAULT                          0u

/* APM Graph Configuration Parameter IDs */
#define APM_PARAM_ID_CONTAINER_CONFIG                   0x08001000u
#define APM_PARAM_ID_SUB_GRAPH_CONFIG                   0x08001001u
#define APM_PARAM_ID_MODULE_LIST                        0x08001002u
#define APM_PARAM_ID_MODULE_PROP                        0x08001003u
#define APM_PARAM_ID_MODULE_CONN                        0x08001004u
#define APM_PARAM_ID_SUB_GRAPH_LIST                     0x08001005u

/* Subgraph properties */
#define APM_SUB_GRAPH_PROP_ID_PERF_MODE                 0x0800100Eu
#define APM_SUB_GRAPH_PROP_ID_DIRECTION                 0x0800100Fu
#define APM_SUB_GRAPH_PROP_ID_SCENARIO_ID               0x08001010u

#define APM_SG_PERF_MODE_LOW_POWER                      1u
#define APM_SG_PERF_MODE_LOW_LATENCY                    2u
#define APM_SUB_GRAPH_DIRECTION_TX                      1u
#define APM_SUB_GRAPH_DIRECTION_RX                      2u
#define APM_SUB_GRAPH_SID_AUDIO_PLAYBACK                1u
#define APM_SUB_GRAPH_SID_AUDIO_RECORD                  2u
#define APM_SUB_GRAPH_SID_AUDIO_VOICE_CALL              3u

/* Container properties */
#define APM_CONTAINER_PROP_ID_CAPABILITY_LIST           0x08001011u
#define APM_CONTAINER_PROP_ID_GRAPH_POS                 0x08001012u
#define APM_CONTAINER_PROP_ID_STACK_SIZE                0x08001013u
#define APM_CONTAINER_PROP_ID_PROC_DOMAIN               0x08001014u
#define APM_CONTAINER_PROP_ID_HEAP_ID                   0x08001174u

#define APM_CONT_HEAP_DEFAULT                           1u
#define APM_CONT_HEAP_LOW_POWER                         2u

/*
 * SM8850 AudioReach SPF container capability IDs (verified from Xiaomi 17 Mi_acdb_cal.acdb):
 *   0x0B001000 = SC (Specialized Container)
 *   0x0B001001 = GC (Generic Container — hosts WR_SHMEM_EP, MFC, TDM_SINK, CODEC_DMA_SRC)
 */
#define APM_CONTAINER_CAP_ID_SC                         0x0B001000u
#define APM_CONTAINER_CAP_ID_GC                         0x0B001001u
#define APM_CONTAINER_CAP_ID_PP                         APM_CONTAINER_CAP_ID_GC
#define APM_CONTAINER_CAP_ID_EP                         APM_CONTAINER_CAP_ID_GC
#define APM_CONT_GRAPH_POS_STREAM                       1u
#define APM_CONT_GRAPH_POS_PER_STR_PER_DEV              2u
#define APM_CONT_GRAPH_POS_STR_DEV                      3u
#define APM_CONT_GRAPH_POS_GLOBAL_DEV                   4u
#define APM_PROC_DOMAIN_ID_ADSP                         2u

/* Module properties */
#define APM_MODULE_PROP_ID_PORT_INFO                    0x08001015u

/* AudioReach Module IDs (verified against Linux audioreach.h & Xiaomi 17 Mi_acdb_cal.acdb) */
#define MODULE_ID_WR_SHARED_MEM_EP                      0x07001000u
#define MODULE_ID_RD_SHARED_MEM_EP                      0x07001001u
#define MODULE_ID_PCM_CNV                               0x07001003u
#define MODULE_ID_PCM_ENC                               0x07001004u
#define MODULE_ID_PCM_DEC                               0x07001005u
#define MODULE_ID_I2S_SINK                              0x0700100Au
#define MODULE_ID_I2S_SOURCE                            0x0700100Bu
#define MODULE_ID_TDM_SINK                              0x0700100Eu
#define MODULE_ID_TDM_SOURCE                            0x0700100Fu
#define MODULE_ID_MFC                                   0x07001015u
#define MODULE_ID_DATA_LOGGING                          0x0700101Au
#define MODULE_ID_CODEC_DMA_SINK                        0x07001023u
#define MODULE_ID_CODEC_DMA_SOURCE                      0x07001024u
#define MODULE_ID_AUDIO_IF_SINK                         0x0700117Cu

/* Module Parameter IDs (verified against Linux audioreach.h & Xiaomi 17 Mi_acdb_cal.acdb) */
#define PARAM_ID_RD_SH_MEM_CFG                          0x08001007u
#define PARAM_ID_PCM_OUTPUT_FORMAT_CFG                  0x08001008u
#define PARAM_ID_MEDIA_FORMAT                           0x0800100Cu
#define PARAM_ID_HW_EP_MF_CFG                           0x08001017u
#define PARAM_ID_HW_EP_FRAME_SIZE_FACTOR                0x08001018u
#define PARAM_ID_I2S_INTF_CFG                           0x08001019u
#define PARAM_ID_TDM_INTF_CFG                           0x0800101Bu
#define PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT                0x08001024u
#define PARAM_ID_CODEC_DMA_INTF_CFG                     0x08001063u
#define PARAM_ID_HW_EP_POWER_MODE_CFG                   0x08001176u
#define PARAM_ID_HW_EP_DMA_DATA_ALIGN                   0x08001233u

/* Shared memory endpoint data commands/responses (Linux audioreach.h) */
#define DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER               0x04001000u
#define DATA_CMD_WR_SH_MEM_EP_MEDIA_FORMAT              0x04001001u
#define DATA_CMD_WR_SH_MEM_EP_EOS                       0x04001002u
#define DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER               0x04001003u
#define DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2            0x0400100Au
#define DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2            0x0400100Bu
#define DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE      0x05001000u
#define DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_DONE      0x05001002u
#define DATA_CMD_RSP_WR_SH_MEM_EP_DATA_BUFFER_DONE_V2   0x05001004u
#define DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_DONE_V2   0x05001005u

/* Media format constants */
#define DATA_FORMAT_FIXED_POINT                         1u
#define MEDIA_FMT_ID_PCM                                0x09001000u
#define PCM_LSB_ALIGNED                                 1u
#define PCM_MSB_ALIGNED                                 2u
#define PCM_LITTLE_ENDIAN                               1u
#define PCM_INTERLEAVED                                 1u
#define PCM_DEINTERLEAVED_UNPACKED                      3u
#define PCM_CHANNEL_FL                                  1u
#define PCM_CHANNEL_FR                                  2u
#define PCM_CHANNEL_C                                   3u

/* Shared memory pool IDs */
#define APM_MEMORY_MAP_SHMEM8_4K_POOL                   3u

/* LPAIF types and interface indices (Linux audioreach.h) */
#define LPAIF_INTF_TYPE_LPAIF                           0u
#define LPAIF_INTF_TYPE_LPAIF_RXTX                      1u
#define LPAIF_INTF_TYPE_LPAIF_WSA                       2u
#define LPAIF_INTF_TYPE_LPAIF_VA                        3u
#define LPAIF_INTF_TYPE_LPAIF_AXI                       4u

#define I2S_INTF_TYPE_PRIMARY                           0u
#define I2S_SD0                                         1u
#define I2S_WS_SRC_INTERNAL                             1u

#define TDM_INTF_TYPE_PRIMARY                           0u
#define TDM_SYNC_SRC_INTERNAL                           1u
#define TDM_CTRL_DATA_OE_ENABLE                         1u
#define TDM_SYNC_MODE_SHORT                             1u
#define TDM_SYNC_NORMAL                                 0u
#define TDM_SYNC_INVERT                                 1u
#define TDM_DATA_DELAY_1_BCLK                           1u

#define CODEC_DMA_INTF_IDX_TX_0                         1u
#define CODEC_DMA_INTF_IDX_TX_3                         4u

/* Standard AudioReach module port IDs */
#define AR_PORT_ID_OUTPUT_0                             1u
#define AR_PORT_ID_INPUT_0                              2u

/* ---- Packed AudioReach Wire Structures ----------------------------------------------------- */

struct apm_cmd_header {
	uint32_t payload_address_lsw;
	uint32_t payload_address_msw;
	uint32_t mem_map_handle;
	uint32_t payload_size;
} __attribute__((packed));

struct apm_module_param_data {
	uint32_t module_instance_id;
	uint32_t param_id;
	uint32_t param_size;
	uint32_t error_code;
} __attribute__((packed));

struct apm_prop_data {
	uint32_t prop_id;
	uint32_t prop_size;
} __attribute__((packed));

struct apm_cmd_shared_mem_map_regions {
	uint16_t mem_pool_id;
	uint16_t num_regions;
	uint32_t property_flag;
} __attribute__((packed));

struct apm_shared_map_region_payload {
	uint32_t shm_addr_lsw;
	uint32_t shm_addr_msw;
	uint32_t mem_size_bytes;
} __attribute__((packed));

struct apm_cmd_rsp_shared_mem_map_regions {
	uint32_t mem_map_handle;
} __attribute__((packed));

struct apm_cmd_shared_mem_unmap_regions {
	uint32_t mem_map_handle;
} __attribute__((packed));

struct apm_cmd_rsp_get_spf_state {
	uint32_t status;
} __attribute__((packed));

struct prm_audio_hw_clk_cfg {
	uint32_t clock_id;
	uint32_t clock_freq;
	uint32_t clock_attri;
	uint32_t clock_root;
} __attribute__((packed));

struct prm_audio_hw_clk_rel_cfg {
	uint32_t clock_id;
} __attribute__((packed));

/*
 * All PRM_CMD_REQUEST_HW_RSC / PRM_CMD_RELEASE_HW_RSC payloads begin with the
 * 16-byte apm_cmd_header (matching Linux q6prm.c audioreach_alloc_cmd_pkt()).
 */
struct prm_cmd_hw_clk_req {
	struct apm_cmd_header cmd_hdr;
	struct apm_module_param_data param_data;
	uint32_t num_clock_id;
	struct prm_audio_hw_clk_cfg clk;
} __attribute__((packed));

struct prm_cmd_hw_clk_rel_req {
	struct apm_cmd_header cmd_hdr;
	struct apm_module_param_data param_data;
	uint32_t num_clock_id;
	struct prm_audio_hw_clk_rel_cfg clk;
} __attribute__((packed));

struct prm_cmd_hw_core_req {
	struct apm_cmd_header cmd_hdr;
	struct apm_module_param_data param_data;
	uint32_t hw_clk_id;
} __attribute__((packed));

struct apm_sub_graph_cfg_hdr {
	uint32_t sub_graph_id;
	uint32_t num_sub_graph_prop;
} __attribute__((packed));

struct apm_container_cfg_hdr {
	uint32_t container_id;
	uint32_t num_prop;
} __attribute__((packed));

struct apm_mod_list_hdr {
	uint32_t sub_graph_id;
	uint32_t container_id;
	uint32_t num_modules;
} __attribute__((packed));

struct apm_module_obj {
	uint32_t module_id;
	uint32_t instance_id;
} __attribute__((packed));

struct apm_module_conn_obj {
	uint32_t src_mod_inst_id;
	uint32_t src_mod_op_port_id;
	uint32_t dst_mod_inst_id;
	uint32_t dst_mod_ip_port_id;
} __attribute__((packed));

struct apm_module_prop_cfg_hdr {
	uint32_t instance_id;
	uint32_t num_props;
} __attribute__((packed));

struct apm_module_prop_port_info {
	uint32_t max_ip_port;
	uint32_t max_op_port;
} __attribute__((packed));

struct param_id_hw_ep_mf {
	uint32_t sample_rate;
	uint16_t bit_width;
	uint16_t num_channels;
	uint32_t data_format;
} __attribute__((packed));

struct param_id_hw_ep_frame_size_factor {
	uint32_t frame_size_factor;
} __attribute__((packed));

struct param_id_i2s_intf_cfg {
	uint32_t lpaif_type;
	uint32_t intf_idx;
	uint16_t sd_line_idx;
	uint16_t ws_src;
} __attribute__((packed));

/* Verified byte-for-byte against Xiaomi 17 Mi_acdb_cal.acdb (28 B, <IIHHIHHHHHH) */
struct param_id_tdm_intf_cfg {
	uint32_t lpaif_type;
	uint32_t intf_idx;
	uint16_t sync_src;
	uint16_t ctrl_data_out_enable;
	uint32_t active_slot_mask;
	uint16_t nslots_per_frame;
	uint16_t slot_width;
	uint16_t sync_mode;
	uint16_t ctrl_invert_sync_pulse;
	uint16_t ctrl_sync_data_delay;
	uint16_t reserved;
} __attribute__((packed));

struct param_id_rd_sh_mem_cfg {
	uint32_t num_frames_per_buffer;
	uint32_t metadata_control_flags;
} __attribute__((packed));

struct param_id_codec_dma_intf_cfg {
	uint32_t lpaif_type;
	uint32_t intf_idx;
	uint32_t active_channels_mask;
} __attribute__((packed));

struct param_id_hw_ep_power_mode_cfg {
	uint32_t power_mode;
} __attribute__((packed));

struct param_id_mfc_media_format_2ch {
	uint32_t sample_rate;
	uint16_t bit_width;
	uint16_t num_channels;
	uint16_t channel_mapping[2];
} __attribute__((packed));

struct media_format_hdr {
	uint32_t data_format;
	uint32_t fmt_id;
	uint32_t payload_size;
} __attribute__((packed));

struct payload_pcm_output_format_cfg {
	uint16_t bit_width;
	uint16_t alignment;
	uint16_t bits_per_sample;
	uint16_t q_factor;
	uint16_t endianness;
	uint16_t interleaved;
	uint16_t reserved;
	uint16_t num_channels;
	uint8_t  channel_mapping[4];    /* padded to 4-byte boundary for 1..4 channels */
} __attribute__((packed));

struct payload_media_fmt_pcm {
	uint32_t sample_rate;
	uint16_t bit_width;
	uint16_t alignment;
	uint16_t bits_per_sample;
	uint16_t q_factor;
	uint16_t endianness;
	uint16_t num_channels;
	uint8_t  channel_mapping[4];    /* padded to 4-byte boundary for 1..4 channels */
} __attribute__((packed));

struct data_cmd_wr_sh_mem_ep_data_buffer_v2 {
	uint32_t data_buf_addr_lsw;
	uint32_t data_buf_addr_msw;
	uint32_t data_mem_map_handle;
	uint32_t data_buf_size;
	uint32_t timestamp_lsw;
	uint32_t timestamp_msw;
	uint32_t flags;
	uint32_t md_buf_addr_lsw;
	uint32_t md_buf_addr_msw;
	uint32_t md_mem_map_handle;
	uint32_t md_buf_size;
} __attribute__((packed));

struct data_cmd_rsp_wr_sh_mem_ep_data_buffer_done_v2 {
	uint32_t data_buf_addr_lsw;
	uint32_t data_buf_addr_msw;
	uint32_t data_mem_map_handle;
	uint32_t data_status;
	uint32_t md_buf_addr_lsw;
	uint32_t md_buf_addr_msw;
	uint32_t md_mem_map_handle;
	uint32_t md_status;
} __attribute__((packed));

struct data_cmd_rd_sh_mem_ep_data_buffer_v2 {
	uint32_t buf_addr_lsw;
	uint32_t buf_addr_msw;
	uint32_t mem_map_handle;
	uint32_t buf_size;
	uint32_t md_buf_addr_lsw;
	uint32_t md_buf_addr_msw;
	uint32_t md_mem_map_handle;
	uint32_t md_buf_size;
} __attribute__((packed));

struct data_cmd_rsp_rd_sh_mem_ep_data_buffer_done_v2 {
	uint32_t status;
	uint32_t data_buf_addr_lsw;
	uint32_t data_buf_addr_msw;
	uint32_t data_mem_map_handle;
	uint32_t data_size;
	uint32_t offset;
	uint32_t timestamp_lsw;
	uint32_t timestamp_msw;
	uint32_t flags;
	uint32_t num_frames;
	uint32_t md_buf_addr_lsw;
	uint32_t md_buf_addr_msw;
	uint32_t md_mem_map_handle;
	uint32_t md_size;
	uint32_t md_status;
} __attribute__((packed));

_Static_assert(sizeof(struct apm_cmd_header) == 16, "apm_cmd_header must be 16 bytes");
_Static_assert(sizeof(struct apm_module_param_data) == 16, "apm_module_param_data must be 16 bytes");
_Static_assert(sizeof(struct prm_cmd_hw_core_req) == 36, "prm_cmd_hw_core_req must be 36 bytes");
_Static_assert(sizeof(struct prm_cmd_hw_clk_req) == 52, "prm_cmd_hw_clk_req must be 52 bytes");
_Static_assert(sizeof(struct prm_cmd_hw_clk_rel_req) == 40, "prm_cmd_hw_clk_rel_req must be 40 bytes");
_Static_assert(sizeof(struct param_id_tdm_intf_cfg) == 28, "tdm_intf_cfg must be 28 bytes");
_Static_assert(sizeof(struct param_id_rd_sh_mem_cfg) == 8, "rd_sh_mem_cfg must be 8 bytes");
_Static_assert(sizeof(struct param_id_mfc_media_format_2ch) == 12, "mfc_media_format_2ch must be 12 bytes");
_Static_assert(sizeof(struct payload_pcm_output_format_cfg) == 20, "pcm_output_format_cfg must be 20 bytes");
_Static_assert(sizeof(struct data_cmd_wr_sh_mem_ep_data_buffer_v2) == 44, "wr_sh_mem_ep_v2 must be 44 bytes");
_Static_assert(sizeof(struct data_cmd_rd_sh_mem_ep_data_buffer_v2) == 32, "rd_sh_mem_ep_v2 must be 32 bytes");

/* AudioReach / AR error status names */
static inline const char *
hakios_ar_status_name(uint32_t status)
{
	static const char *const names[] = {
		"AR_EOK", "AR_EFAILED", "AR_EBADPARAM", "AR_EUNSUPPORTED",
		"AR_EVERSION", "AR_EUNEXPECTED", "AR_EPANIC", "AR_ENORESOURCE",
		"AR_EHANDLE", "AR_EALREADY", "AR_ENOTREADY", "AR_EPENDING",
		"AR_EBUSY", "AR_EABORTED", "AR_EPREEMPTED", "AR_ECONTINUE",
		"AR_EIMMEDIATE", "AR_ENOTIMPL", "AR_ENEEDMORE", "AR_ENOMEMORY",
		"AR_ENOTEXIST", "AR_ETERMINATED", "AR_ETIMEOUT",
	};

	return status < sizeof(names) / sizeof(names[0]) ? names[status] : "AR_EUNKNOWN";
}

/* ---- ADSP GLINK "adsp_apps" GPR Transport API (implemented by drivers/board/adsp.c) -------- */

/*
 * Callback invoked on adsp.c's GLINK RX thread when a GPR packet arrives for a
 * registered client src_port (matching hdr->dest_port). Must not sleep.
 * Return true if consumed.
 */
typedef bool (*hakios_gpr_rx_t)(const struct hakios_gpr_hdr *hdr, const void *payload,
    uint32_t payload_len, void *ctx);

/* True once GLINK "adsp_apps" is open and APM_CMD_GET_SPF_STATE reported SPF_READY (1). */
bool hakios_adsp_gpr_ready(void);

/*
 * Send one GPR packet on GLINK "adsp_apps" (src_domain=APPS, dest_domain=ADSP).
 * Returns 0 on success, negative errno on failure (-ENODEV, -EMSGSIZE, -EIO).
 */
int hakios_adsp_gpr_send(uint32_t src_port, uint32_t dest_port, uint32_t token,
    uint32_t opcode, const void *payload, uint32_t payload_len);

/* Send a pre-built GPR packet (including its 24-byte hakios_gpr_hdr). */
int hakios_adsp_gpr_send_raw(const void *pkt, uint32_t len);

/* Register/unregister an RX callback for packets addressed to dest_port == src_port. */
int hakios_adsp_gpr_register(uint32_t src_port, hakios_gpr_rx_t cb, void *ctx);
void hakios_adsp_gpr_unregister(uint32_t src_port);

/*
 * Synchronous GPR request/response helper: sends one packet (assigning a fresh non-zero
 * token if token == 0) and waits up to timeout_ms for a reply with matching token.
 * Returns 0 on reply received (copying into *reply if non-NULL), negative errno on error/timeout.
 */
int hakios_adsp_gpr_call(uint32_t src_port, uint32_t dest_port, uint32_t token,
    uint32_t opcode, const void *payload, uint32_t payload_len,
    uint32_t timeout_ms, struct hakios_gpr_reply *reply);

/* ---- SM8850 P3 Audio / Speaker / Mic Module Hooks ------------------------------------------ */

/* Dual CS35L43 smart speaker amplifiers (drivers/board/speaker_cs35l43.c) */
void hakios_speaker_cs35l43_init(void);
bool hakios_speaker_cs35l43_prepare(void);
bool hakios_speaker_cs35l43_start(void);
bool hakios_speaker_cs35l43_volume(uint32_t below_eighths_db, uint32_t step_ms);
bool hakios_speaker_cs35l43_healthy(void);
void hakios_speaker_cs35l43_log_levels(const char *when);
void hakios_speaker_cs35l43_standby(void);
void hakios_speaker_cs35l43_stop(void);
void hakios_speaker_cs35l43_quiesce(void);

/* AudioReach SPF playback driver (drivers/board/sound_spf.c) */
void hakios_sound_spf_dsp_up(void);
void hakios_sound_spf_dsp_down(void);
void hakios_sound_spf_quiesce(void);
bool hakios_spf_dsp_memory(uintptr_t *memory, uint64_t *dsp_address, uint32_t *bytes);
void hakios_spf_dsp_memory_put(void);

/* WCD939x over VA SoundWire v2.0 + AudioReach capture driver (drivers/board/mic_wcd939x.c) */
void hakios_mic_wcd939x_dsp_up(void);
void hakios_mic_wcd939x_dsp_down(void);
void hakios_mic_wcd939x_quiesce(void);

#endif /* _SYS_HAKIOS_SPF_GPR_H_ */
