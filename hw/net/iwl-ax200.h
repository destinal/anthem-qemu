/*
 * Intel Wi-Fi 6 AX200 model: the host interface, as the driver uses it.
 * Offsets, bits and layouts were taken from what the Linux iwlwifi driver reads and writes.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_NET_IWL_AX200_H
#define HW_NET_IWL_AX200_H

/* identity: MAC type CC (0x34 in bits 4..15), A0 step; RF "HR2" (type 0x10a) */
#define IWL_AX200_HW_REV                0x00000340
#define IWL_AX200_RF_ID                 0x0010a100

/* the CNVi parts (Wi-Fi 6 AX201/AX101/AX203): the MAC is in the chipset, the radio a CRF module. MAC type Qu (0x33,
 * B0 or C0 step) or QuZ (0x35); the driver builds the firmware name from these and the RF type (iwl-drv.c):
 * Qu-b0-hr-b0, Qu-c0-hr-b0, QuZ-a0-hr-b0. RF HR2 (0x10a, the 2x2 AX201/AX203) or HR1 (0x10c, the 1x1 AX101) */
#define IWL_QU_B0_HW_REV                0x00000331
#define IWL_QU_C0_HW_REV                0x00000332
#define IWL_QUZ_A0_HW_REV               0x00000351
#define IWL_RF_ID_HR2_B0                0x0010a100
#define IWL_RF_ID_HR1_B0                0x0010c100

/* CSR */
#define CSR_HW_IF_CONFIG_REG            0x000
#define CSR_INT                         0x008
#define CSR_INT_MASK                    0x00c
#define CSR_FH_INT_STATUS               0x010
#define CSR_RESET                       0x020
#define CSR_GP_CNTRL                    0x024
#define CSR_HW_REV                      0x028
#define CSR_CTXT_INFO_BA                0x040
#define CSR_UCODE_DRV_GP1               0x054
#define CSR_UCODE_DRV_GP1_SET           0x058
#define CSR_UCODE_DRV_GP1_CLEAR         0x05c
#define CSR_UCODE_DRV_GP2               0x060
#define CSR_MBOX_SET_REG                0x088
#define CSR_HW_RF_ID                    0x09c
#define CSR_GIO_REG                     0x03c
#define CSR_GIO_REG_VAL_L0S_DISABLED    BIT(1)
#define CSR_GIO_CHICKEN_BITS            0x100
#define CSR_GIO_CHICKEN_BITS_L1A_NO_L0S_RX BIT(23)
#define CSR_DBG_HPET_MEM_REG            0x240
#define CSR_DBG_HPET_MEM_REG_VAL        0xffff0000
#define CSR_HW_IF_CONFIG_REG_HAP_WAKE   BIT(19)
#define CSR_LTR_LONG_VAL_AD             0x0d4   /* discrete parts: the boot-time LTR; integrated ones use HPM_* */
#define CSR_DBG_LINK_PWR_MGMT_REG       0x250
#define CSR_MAC_ADDR0_OTP               0x380
#define CSR_MAC_ADDR1_OTP               0x384
#define CSR_MAC_ADDR0_STRAP             0x388
#define CSR_MAC_ADDR1_STRAP             0x38c

#define CSR_HW_IF_CONFIG_REG_PCI_OWN_SET        0x00400000
#define CSR_RESET_REG_FLAG_FORCE_NMI            0x00000002
#define CSR_RESET_REG_FLAG_SW_RESET             0x00000080
#define CSR_RESET_REG_FLAG_MASTER_DISABLED      0x00000100
#define CSR_RESET_REG_FLAG_STOP_MASTER          0x00000200
#define CSR_GP_CNTRL_REG_FLAG_MAC_CLOCK_READY   0x00000001
#define CSR_GP_CNTRL_REG_FLAG_INIT_DONE         0x00000004
#define CSR_GP_CNTRL_REG_FLAG_MAC_ACCESS_REQ    0x00000008
#define CSR_GP_CNTRL_REG_FLAG_GOING_TO_SLEEP    0x00000010
#define CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW     0x08000000

/* HBUS: indirect access to peripheral registers and device memory, TX write pointers */
#define HBUS_TARG_MEM_RADDR             0x40c
#define HBUS_TARG_MEM_WADDR             0x410
#define HBUS_TARG_MEM_WDAT              0x418
#define HBUS_TARG_MEM_RDAT              0x41c
#define HBUS_TARG_PRPH_WADDR            0x444
#define HBUS_TARG_PRPH_RADDR            0x448
#define HBUS_TARG_PRPH_WDAT             0x44c
#define HBUS_TARG_PRPH_RDAT             0x450
#define HBUS_TARG_WRPTR                 0x460

/* peripheral registers an integrated (CNVi) part's driver writes for the boot-time LTR (iwl-prph.h) */
#define HPM_UMAC_LTR                    0xa03480
#define HPM_MAC_LTR_CSR                 0xa0348c
/* the 22000 driver masks peripheral addresses to 20 bits */
#define PRPH(a)                         ((a) & 0xfffff)
#define HPM_DEBUG                       0xa03440
#define HPM_DEBUG_PERSISTENCE_BIT       BIT(12)
#define PREG_PRPH_WPROT_22000           0xa04d00
#define HPM_HIPM_GEN_CFG                0xa03458
#define HPM_HIPM_GEN_CFG_CR_PG_EN       BIT(0)
#define HPM_HIPM_GEN_CFG_CR_SLP_EN      BIT(1)
#define HPM_HIPM_GEN_CFG_CR_FORCE_ACTIVE BIT(10)
#define RFH_GEN_STATUS                  0xa09808
#define RFH_GEN_STATUS_RXF_DMA_IDLE     0x80000000
#define RFH_RXF_DMA_CFG                 0xa09820
#define UREG_CHICK                      0xa05c00
#define UREG_CHICK_MSIX_ENABLE          BIT(25)
#define UREG_CPU_INIT_RUN               0xa05c44

/* RX: free-buffer write index per queue */
#define RFH_Q0_FRBDCB_WIDX_TRG          0x1c80

/* MSI-X (vector table at 0x2000, PBA at 0x3000 in the same BAR) */
#define CSR_MSIX_FH_INT_CAUSES_AD       0x2800
#define CSR_MSIX_FH_INT_MASK_AD         0x2804
#define CSR_MSIX_HW_INT_CAUSES_AD       0x2808
#define CSR_MSIX_HW_INT_MASK_AD         0x280c
#define CSR_MSIX_AUTOMASK_ST_AD         0x2810
#define CSR_MSIX_RX_IVAR(q)             (0x2880 + (q))
#define CSR_MSIX_IVAR(i)                (0x2890 + (i))
#define MSIX_HW_CAUSE_ALIVE             0
#define MSIX_HW_CAUSE_CT_KILL           6
#define MSIX_HW_CAUSE_RF_KILL           7
#define MSIX_FH_CAUSE_FH_ERR            21
#define MSIX_HW_CAUSE_SW_ERR            25      /* the firmware asserted (MSIX_HW_INT_CAUSES_REG_SW_ERR) */

/* RX packets */
#define FH_RSCSR_FRAME_INVALID          0x55550000
#define FH_RSCSR_FRAME_ALIGN            0x40
#define FH_RSCSR_RXQ_POS                16
#define SEQ_RX_FRAME                    0x8000

/* TX: "long" TFDs of 25 buffer pointers */
#define IWL_TFH_NUM_TBS                 25
#define IWL_TFD_SIZE                    256

/* context info control flags */
#define CTXT_INFO_RB_CB_SIZE            0x00f0
#define CTXT_INFO_RB_SIZE               0x1e00
#define CTXT_INFO_TFD_FORMAT_LONG       0x0100

/* command groups and ids */
#define LEGACY_GROUP                    0x00
#define LONG_GROUP                      0x01
#define SYSTEM_GROUP                    0x02
#define MAC_CONF_GROUP                  0x03
#define PHY_OPS_GROUP                   0x04
#define DATA_PATH_GROUP                 0x05
#define SCAN_GROUP                      0x06
#define NAN_GROUP                       0x07
#define LOCATION_GROUP                  0x08
#define PROT_OFFLOAD_GROUP              0x0b
#define REGULATORY_AND_NVM_GROUP        0x0c
#define DEBUG_GROUP                     0x0f

#define WIDE(g, c)                      (((g) << 8) | (c))
#define UCODE_ALIVE_NTFY                0x01
#define INIT_COMPLETE_NOTIF             0x04
#define NVM_ACCESS_COMPLETE             0x00
#define NVM_GET_INFO                    0x02
#define SCAN_REQ_UMAC                   0x0d
#define SCAN_ABORT_UMAC                 0x0e
#define SCAN_COMPLETE_UMAC              0x0f
#define REPLY_RX_MPDU_CMD               0xc1
#define TX_CMD                          0x1c
#define TXPATH_FLUSH                    0x1e
#define STATISTICS_CMD                  0x9c
#define STATISTICS_NOTIFICATION         0x9d
#define SCD_QUEUE_CONFIG_CMD            0x17    /* DATA_PATH_GROUP */
#define SEC_KEY_CMD                     0x18    /* DATA_PATH_GROUP */
#define SESSION_PROTECTION_CMD          0x05    /* MAC_CONF_GROUP */
#define MCC_CHUB_UPDATE_CMD             0xc9    /* the firmware learned the country */
#define CT_KILL_NOTIFICATION            0xfe    /* PHY_OPS_GROUP */
#define SOC_CONFIGURATION_CMD           0x01    /* SYSTEM_GROUP */
#define SOC_CONFIG_CMD_FLAGS_DISCRETE   BIT(0)
#define SOC_CONFIG_CMD_FLAGS_LOW_LATENCY BIT(1)
#define SOC_FLAGS_LTR_APPLY_DELAY_MASK  0xc
#define SESSION_PROTECTION_NOTIF        0xfb    /* MAC_CONF_GROUP */

/* SCD_QUEUE_CONFIG_CMD operations */
#define IWL_SCD_QUEUE_ADD               0
#define IWL_SCD_QUEUE_REMOVE            1
#define IWL_SCD_QUEUE_MODIFY            2

/* TX command: offload_assist holds the MAC header size in 16-bit words and whether the transport put 2 bytes of
 * padding after it; flags say whether the firmware is to encrypt */
#define TX_CMD_OFFLD_L4_EN              BIT(6)
#define TX_CMD_OFFLD_MH_SIZE_POS        8
#define TX_CMD_OFFLD_MH_SIZE_MASK       0x1f
#define TX_CMD_OFFLD_PAD                BIT(13)
#define IWL_TX_FLAGS_CMD_RATE           BIT(0)
#define IWL_TX_FLAGS_ENCRYPT_DIS        BIT(1)
#define TX_STATUS_SUCCESS               0x01
#define TX_STATUS_FAIL_LONG_LIMIT       0x83
#define TX_STATUS_FAIL_DRAIN_FLOW       0x85
#define IWL_MGMT_TID                    15
#define ETH_TYPE_EAPOL                  0x888e
#define FW_CTXT_ACTION_ADD              1
#define FW_CTXT_ACTION_MODIFY           2
#define FW_CTXT_ACTION_REMOVE           3

/* SEC_KEY_CMD key flags */
#define IWL_SEC_KEY_FLAG_CIPHER_MASK    0x07
#define IWL_SEC_KEY_FLAG_CIPHER_CCMP    0x02
#define IWL_SEC_KEY_FLAG_NO_TX          0x08
#define IWL_SEC_KEY_FLAG_MCAST_KEY      0x40
#define IWL_RX_MPDU_STATUS_SEC_MASK     (0x7 << 8)
#define IEEE80211_CCMP_HDR_LEN          8
#define IEEE80211_CCMP_MIC_LEN          8

/* SCAN_REQ_UMAC versions 14..17: uid, ooc priority, 36 bytes of general parameters, then the channel
 * parameters (flags, count, 2 bytes) and 8-byte channel entries (flags, channel number, ...) */
#define SCAN_REQ_MAX_OUT_OFF            20      /* max_out_of_time[2], suspend_time[2] */
#define SCAN_REQ_COUNT_OFF              45
#define SCAN_REQ_CHANNELS_OFF           48
#define SCAN_REQ_DIRECT_SSID_OFF        1132    /* probe_params.direct_scan[0] (v17 layout) */
#define SCAN_MAX_CHANNELS               67
#define IWL_SCAN_OFFLOAD_COMPLETED      1
#define IWL_SCAN_OFFLOAD_ABORTED        2

/* RX */
#define IWL_RX_DESC_SIZE_V1             48
#define IWL_RX_MPDU_MFLG2_HDR_LEN_MASK  0x1f
#define IWL_RX_MPDU_MFLG2_PAD           0x20
#define IWL_RX_MPDU_STATUS_CRC_OK       BIT(0)
#define IWL_RX_MPDU_STATUS_OVERRUN_OK   BIT(1)
#define IWL_RX_MPDU_STATUS_SRC_STA_FOUND BIT(2)
#define IWL_RX_MPDU_STATUS_MIC_OK       BIT(6)
#define IWL_RX_MPDU_STATUS_SEC_CCM      (0x2 << 8)
#define IWL_RX_MPDU_STATUS_DECRYPTED    BIT(11)
#define IWL_RX_REORDER_DATA_INVALID_BAID 0x7f
#define PHY_BAND_5                      0
#define PHY_BAND_24                     1
#define RATE_MCS_ANT_POS                14
#define RATE_MCS_MOD_TYPE_CCK           (0 << 8)
#define RATE_MCS_MOD_TYPE_LEGACY_OFDM   (1 << 8)

/* NVM */
#define IWL_NVM_NUM_CHANNELS_EXT        51
#define NVM_CHANNEL_VALID               BIT(0)
#define NVM_CHANNEL_IBSS                BIT(1)
#define NVM_CHANNEL_ACTIVE              BIT(3)
#define NVM_CHANNEL_RADAR               BIT(4)
#define NVM_CHANNEL_20MHZ               BIT(8)
#define NVM_CHANNEL_40MHZ               BIT(9)
#define NVM_CHANNEL_80MHZ               BIT(10)
#define NVM_CHANNEL_160MHZ              BIT(11)
#define NVM_MAC_SKU_FLAGS_BAND_2_4_ENABLED  BIT(0)
#define NVM_MAC_SKU_FLAGS_BAND_5_2_ENABLED  BIT(1)
#define NVM_MAC_SKU_FLAGS_802_11N_ENABLED   BIT(2)
#define NVM_MAC_SKU_FLAGS_802_11AC_ENABLED  BIT(3)
#define NVM_MAC_SKU_FLAGS_802_11AX_ENABLED  BIT(4)
#define IWL_ALIVE_STATUS_OK             0xcafe

/* layouts */
typedef struct QEMU_PACKED IwlCtxtInfo {
    uint16_t mac_id;
    uint16_t version;
    uint16_t size;
    uint16_t reserved;
    uint32_t control_flags;
    uint32_t control_reserved;
    uint64_t reserved0;
    uint64_t free_rbd_addr;
    uint64_t used_rbd_addr;
    uint64_t status_wr_ptr;
    uint64_t cmd_queue_addr;
    uint8_t cmd_queue_size;
    uint8_t hcmd_reserved[7];
    uint32_t reserved1[4];
    uint8_t dump_cfg[16];
    uint8_t edbg_cfg[16];
    uint8_t pnvm_cfg[16];
    uint32_t reserved2[16];
    uint64_t umac_img[64];
    uint64_t lmac_img[64];
    uint64_t virtual_img[64];
    uint32_t reserved3[16];
} IwlCtxtInfo;
QEMU_BUILD_BUG_ON(sizeof(IwlCtxtInfo) != 1792);

typedef struct QEMU_PACKED IwlLmacAlive {
    uint32_t ucode_major;
    uint32_t ucode_minor;
    uint8_t ver_subtype;
    uint8_t ver_type;
    uint8_t mac;
    uint8_t opt;
    uint32_t timestamp;
    uint32_t error_event_table_ptr;
    uint32_t log_event_table_ptr;
    uint32_t cpu_register_ptr;
    uint32_t dbgm_config_ptr;
    uint32_t alive_counter_ptr;
    uint32_t scd_base_ptr;
    uint32_t st_fwrd_addr;
    uint32_t st_fwrd_size;
} IwlLmacAlive;

typedef struct QEMU_PACKED IwlUmacAlive {
    uint32_t umac_major;
    uint32_t umac_minor;
    uint32_t error_info_addr;
    uint32_t dbg_print_buff_addr;
} IwlUmacAlive;

/* UCODE_ALIVE_NTFY version 6 */
typedef struct QEMU_PACKED IwlAliveNtfV6 {
    uint16_t status;
    uint16_t flags;
    IwlLmacAlive lmac[2];
    IwlUmacAlive umac;
    uint32_t sku_id[3];
    uint64_t imr_base;
    uint32_t imr_size;
    uint32_t imr_enabled;
} IwlAliveNtfV6;
QEMU_BUILD_BUG_ON(sizeof(IwlAliveNtfV6) != 144);

/* NVM_GET_INFO response, version 4 */
typedef struct QEMU_PACKED IwlNvmGetInfoRspV4 {
    uint32_t flags;
    uint16_t nvm_version;
    uint8_t board_type;
    uint8_t n_hw_addrs;
    uint32_t mac_sku_flags;
    uint32_t tx_chains;
    uint32_t rx_chains;
    uint32_t lar_enabled;
    uint32_t n_channels;
    uint32_t channel_profile[110];
} IwlNvmGetInfoRspV4;
QEMU_BUILD_BUG_ON(sizeof(IwlNvmGetInfoRspV4) != 468);

/* REPLY_RX_MPDU_CMD descriptor, "v1" (22000 family) */
typedef struct QEMU_PACKED IwlRxMpduDesc {
    uint16_t mpdu_len;
    uint8_t mac_flags1;
    uint8_t mac_flags2;
    uint8_t amsdu_info;
    uint16_t phy_info;
    uint8_t mac_phy_band;
    uint16_t raw_csum;
    uint16_t l3l4_flags;
    uint32_t status;
    uint32_t reorder_data;
    uint32_t rss_hash;
    uint32_t filter_match;
    uint32_t rate_n_flags;
    uint8_t energy_a;
    uint8_t energy_b;
    uint8_t channel;
    uint8_t mac_context;
    uint32_t gp2_on_air_rise;
    uint64_t tsf_on_air_rise;
} IwlRxMpduDesc;
QEMU_BUILD_BUG_ON(sizeof(IwlRxMpduDesc) != 48);

typedef struct QEMU_PACKED IwlUmacScanComplete {
    uint32_t uid;
    uint8_t last_schedule;
    uint8_t last_iter;
    uint8_t status;
    uint8_t ebs_status;
    uint32_t time_from_last_iter;
    uint32_t reserved;
} IwlUmacScanComplete;

/* SCD_QUEUE_CONFIG_CMD version 3: an operation word, then per operation */
typedef struct QEMU_PACKED IwlScdQueueCfgCmd {
    uint32_t operation;
    union {
        struct QEMU_PACKED {
            uint32_t sta_mask;
            uint8_t tid;
            uint8_t reserved[3];
            uint32_t flags;
            uint32_t cb_size;           /* queue of 1 << (cb_size + 3) TFDs */
            uint64_t bc_dram_addr;
            uint64_t tfdq_dram_addr;
        } add;
        struct QEMU_PACKED {
            uint32_t sta_mask;
            uint32_t tid;
        } remove;
        struct QEMU_PACKED {
            uint32_t old_sta_mask;
            uint32_t tid;
            uint32_t new_sta_mask;
        } modify;
    } u;
} IwlScdQueueCfgCmd;
QEMU_BUILD_BUG_ON(sizeof(IwlScdQueueCfgCmd) != 36);

/* the answer to an ADD; the driver insists on exactly these 8 bytes */
typedef struct QEMU_PACKED IwlTxQueueCfgRsp {
    uint16_t queue_number;
    uint16_t flags;
    uint16_t write_pointer;
    uint16_t reserved;
} IwlTxQueueCfgRsp;
QEMU_BUILD_BUG_ON(sizeof(IwlTxQueueCfgRsp) != 8);

/* TX command of the 22000 family (TX_CMD versions 7..9), followed by the MAC header */
typedef struct QEMU_PACKED IwlTxCmdGen2 {
    uint16_t len;                       /* the whole 802.11 frame: header and payload */
    uint16_t offload_assist;
    uint32_t flags;
    uint32_t pn_low;
    uint16_t pn_high;
    uint16_t aux_info;
    uint32_t rate_n_flags;
} IwlTxCmdGen2;
QEMU_BUILD_BUG_ON(sizeof(IwlTxCmdGen2) != 20);

/* TX_CMD response (notification version 7) for a single frame: one status, then the scheduler's SSN */
typedef struct QEMU_PACKED IwlTxResp {
    uint8_t frame_count;
    uint8_t bt_kill_count;
    uint8_t failure_rts;
    uint8_t failure_frame;
    uint32_t initial_rate;
    uint16_t wireless_media_time;
    uint8_t pa_status;
    uint8_t pa_integ_res[9];
    uint16_t measurement_req_id;
    uint8_t reduced_tpc;
    uint8_t reserved;
    uint32_t tfd_info;
    uint16_t seq_ctl;
    uint16_t byte_cnt;
    uint8_t tlc_info;
    uint8_t ra_tid;                     /* station in bits 4..7, TID in 0..3 */
    uint16_t frame_ctrl;
    uint16_t tx_queue;
    uint16_t reserved2;
    uint16_t status;
    uint16_t sequence;
    uint32_t scd_ssn;                   /* the TFD index after the last one done */
} IwlTxResp;
QEMU_BUILD_BUG_ON(sizeof(IwlTxResp) != 48);

/* TXPATH_FLUSH version 2: a station's queues (TIDs) to empty; the answer lists them with their read pointers */
#define IWL_TX_FLUSH_QUEUE_RSP          16
typedef struct QEMU_PACKED IwlTxPathFlushCmd {
    uint32_t sta_id;
    uint16_t tid_mask;
    uint16_t reserved;
} IwlTxPathFlushCmd;

typedef struct QEMU_PACKED IwlTxPathFlushRsp {
    uint16_t sta_id;
    uint16_t num_flushed_queues;
    struct QEMU_PACKED {
        uint16_t tid;
        uint16_t queue_num;
        uint16_t read_before_flush;
        uint16_t read_after_flush;
    } queues[IWL_TX_FLUSH_QUEUE_RSP];
} IwlTxPathFlushRsp;
QEMU_BUILD_BUG_ON(sizeof(IwlTxPathFlushRsp) != 132);

/* STATISTICS_NOTIFICATION version 15, "operational" (the answer to STATISTICS_CMD, whose own reply is empty) */
#define IWL_STATS_MAC_COUNT             4
#define IWL_STATS_PHY_COUNT             3
#define IWL_STATS_STA_COUNT             16
#define FW_STATISTICS_OPERATIONAL       0
#define IWL_STATISTICS_FLG_CLEAR        1
typedef struct QEMU_PACKED IwlStatsOperNtfyV15 {
    uint8_t type;
    uint8_t version;
    uint16_t size;
    uint32_t flags;
    struct QEMU_PACKED {
        uint32_t beacon_filter_average_energy;
        uint32_t air_time;
        uint32_t beacon_counter;
        uint32_t beacon_average_energy;
        uint32_t beacon_rssi_a;
        uint32_t beacon_rssi_b;
        uint32_t rx_bytes;
    } per_mac[IWL_STATS_MAC_COUNT];
    struct QEMU_PACKED {
        uint32_t channel_load;
        uint32_t channel_load_by_us;
        uint32_t channel_load_not_by_us;
        uint32_t clt;
        uint32_t act;
        uint32_t elp;
        uint32_t rx_detected_per_ch_width[5];
        uint32_t success_per_ch_width[5];
        uint32_t fail_per_ch_width[5];
        uint32_t last_tx_ch_width_indx;
    } per_phy[IWL_STATS_PHY_COUNT];
    uint32_t per_sta_average_energy[IWL_STATS_STA_COUNT];
    uint64_t rx_time;
    uint64_t tx_time;
    uint64_t on_time_rf;
    uint64_t on_time_scan;
} IwlStatsOperNtfyV15;
QEMU_BUILD_BUG_ON(sizeof(IwlStatsOperNtfyV15) != 480);

/* SEC_KEY_CMD version 1 */
typedef struct QEMU_PACKED IwlSecKeyCmd {
    uint32_t action;
    union {
        struct QEMU_PACKED {
            uint32_t sta_mask;
            uint32_t key_id;
            uint32_t key_flags;
            uint8_t key[32];
            uint8_t tkip_mic_rx_key[8];
            uint8_t tkip_mic_tx_key[8];
            uint64_t rx_seq;
            uint64_t tx_seq;
        } add;
        struct QEMU_PACKED {
            uint32_t old_sta_mask;
            uint32_t new_sta_mask;
            uint32_t key_id;
            uint32_t key_flags;
        } modify;
        struct QEMU_PACKED {
            uint32_t sta_mask;
            uint32_t key_id;
            uint32_t key_flags;
        } remove;
    } u;
} IwlSecKeyCmd;
QEMU_BUILD_BUG_ON(sizeof(IwlSecKeyCmd) != 80);

typedef struct QEMU_PACKED IwlSessionProtCmd {
    uint32_t id_and_color;
    uint32_t action;
    uint32_t conf_id;
    uint32_t duration_tu;
    uint32_t repetition_count;
    uint32_t interval;
} IwlSessionProtCmd;
QEMU_BUILD_BUG_ON(sizeof(IwlSessionProtCmd) != 24);

typedef struct QEMU_PACKED IwlSessionProtNotif {
    uint32_t mac_link_id;
    uint32_t status;
    uint32_t start;
    uint32_t conf_id;
} IwlSessionProtNotif;
QEMU_BUILD_BUG_ON(sizeof(IwlSessionProtNotif) != 16);

/* a host command as read from the command queue */
typedef struct IwlHcmd {
    uint8_t cmd;
    uint8_t group;
    uint8_t version;
    uint16_t seq;
    uint16_t len;
    const uint8_t *data;
} IwlHcmd;

#endif
