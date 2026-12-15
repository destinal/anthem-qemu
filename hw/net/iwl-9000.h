/*
 * Intel Wireless-AC 9260 / 9560 / 9462 / 9461 model ("9000" family): the parts of the host interface that differ
 * from the AX200's (iwl-ax200.h, which this file builds on): the gen1 PCIe transport (firmware download through
 * the FH service channel, driver-programmed RX and TX queues, 128-byte TFDs) and the firmware API of
 * iwlwifi-9260-th-b0-jf-b0-46.ucode / iwlwifi-9000-pu-b0-jf-b0-46.ucode.
 * Offsets, bits and layouts were taken from what the Linux iwlwifi driver reads and writes.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_NET_IWL_9000_H
#define HW_NET_IWL_9000_H

#include "iwl-ax200.h"

/* identity: MAC type "TH" (0x32, discrete 9260) or "PU" (0x31, CNVi 9560/9462), step B; RF "JF2", step B */
#define IWL_9260_HW_REV                 0x00000321
#define IWL_9560_HW_REV                 0x00000312
#define IWL_JF2_RF_ID                   0x00105110
#define IWL_JF1_RF_ID                   0x00108110

/* CSR: direct (non-prph) FH registers of the gen1 transport */
#define CSR_INT_BIT_FH_TX               BIT(27)
#define FH_TFDIB_CTRL0_REG(ch)          (0x1900 + 8 * (ch))
#define FH_TFDIB_CTRL1_REG(ch)          (0x1904 + 8 * (ch))
#define FH_KW_MEM_ADDR_REG              0x197c
#define FH_SRVC_CHNL                    9
#define FH_SRVC_CHNL_SRAM_ADDR_REG      0x19c8          /* channel 9 */
#define FH_MEM_CBBC_0_15                0x19d0          /* TFD ring base >> 8, per queue */
#define FH_UCODE_LOAD_STATUS            0x1af0
#define FH_MEM_CBBC_20_31               0x1b20
#define FH_MEM_CBBC_16_19               0x1bf0
#define FH_TCSR_CHNL_TX_CONFIG_REG(ch)  (0x1d00 + 0x20 * (ch))
#define FH_TCSR_TX_CONFIG_DMA_ENABLE    0x80000000u
#define FH_TSSR_TX_STATUS_REG           0x1eb0          /* bits 16..: channel idle */

/* peripheral registers, as the driver's 20-bit addresses (iwl_write_prph masks them) */
#define RFH_Q_FRBDCB_BA_LSB(q)          PRPH(0xa08000 + (q) * 8)
#define RFH_Q_URBDCB_BA_LSB(q)          PRPH(0xa08100 + (q) * 8)
#define RFH_Q_URBD_STTS_WPTR_LSB(q)     PRPH(0xa08200 + (q) * 8)
#define RFH_RXF_RXQ_ACTIVE              PRPH(0xa0980c)
#define RXF_DMA_IDLE                    BIT(31)
#define SCD_SRAM_BASE_ADDR              PRPH(0xa02c00)
#define SCD_TXFACT                      PRPH(0xa02c10)  /* the scheduler's TX FIFOs, a bit each */
#define SCD_DRAM_BASE_ADDR              PRPH(0xa02c08)  /* the byte-count table >> 10 */
#define WFMP_MAC_ADDR_0                 PRPH(0xa03080)
#define WFMP_MAC_ADDR_1                 PRPH(0xa03084)
#define IWL_9000_SCD_BASE               0x0080cc00      /* what the ALIVE and the register say (any SRAM address) */

/* interrupts without MSI-X: CSR_INT and its mask, or the interrupt cause table (ICT) in host memory: 1024 le32
 * entries, bits 0..7 of CSR_INT in bits 0..7 and bits 24..31 in bits 8..15 */
#define CSR_DRAM_INT_TBL_REG            0x0a0
#define CSR_DRAM_INT_TBL_ENABLE         BIT(31)
#define ICT_COUNT                       1024
#define CSR_INT_BIT_FH_RX               BIT(31)
#define CSR_INT_BIT_ALIVE               BIT(0)

/* MSI-X: FH causes other than RX queues; the firmware download is done when "D2S channel 0" fires */
#define MSIX_FH_CAUSE_D2S_CH0           16
#define MSIX_FH_CAUSE_FH_ERR            21
#define MSIX_HW_CAUSE_CT_KILL           6
#define MSIX_HW_CAUSE_RF_KILL           7
#define CSR_INT_BIT_HW_ERR              BIT(29)
#define UREG_CHICK_MSI_ENABLE           BIT(24)

/* TX: "gen1" TFDs of 20 buffer pointers: 3 reserved bytes, the count, then (le32 low address, le16 high 4 bits of
 * the address | length << 4) */
#define IWL_GEN1_NUM_TBS                20
#define IWL_GEN1_TFD_SIZE               128
#define IWL_GEN1_TXQS                   32
#define IWL_GEN1_NUM_QUEUES             31      /* the scheduler's; the write pointer register has room for 32 */
#define IWL_GEN1_TXQ_SIZE               256
#define IWL_GEN1_CMD_WINDOW             32      /* commands a driver keeps in flight at most (IWL_CMD_QUEUE_SIZE) */
/* the byte-count table: per queue 256 le16 entries and a second copy of the first 64 */
#define IWL_GEN1_BC_DUP                 64
#define IWL_GEN1_BC_ENTRIES             (IWL_GEN1_TXQ_SIZE + IWL_GEN1_BC_DUP)

/* firmware API (legacy commands arrive in LONG_GROUP, as the wide-header API has them) */
#define PHY_CONFIGURATION_CMD           0x6a
#define CALIB_RES_NOTIF_PHY_DB          0x6b
#define ADD_STA_KEY                     0x17
#define ADD_STA                         0x18
#define REMOVE_STA                      0x19
#define SCD_QUEUE_CFG                   0x1d
#define TIME_EVENT_CMD                  0x29
#define TIME_EVENT_NOTIFICATION         0x2a
#define NVM_ACCESS_CMD                  0x88
#define MCC_UPDATE_CMD                  0xc8
#define SHARED_MEM_CFG_CMD              0x00    /* SYSTEM_GROUP */
#define TRIGGER_RX_QUEUES_NOTIF_CMD     0x02    /* DATA_PATH_GROUP */
#define RX_QUEUES_NOTIFICATION          0xff    /* DATA_PATH_GROUP */

#define PHY_CONTEXT_CMD                 0x08
#define TXPATH_FLUSH                    0x1e
#define CT_KILL_NOTIFICATION            0xfe    /* PHY_OPS_GROUP */
#define MAC_CONTEXT_CMD                 0x28
#define BINDING_CONTEXT_CMD             0x2b
#define LQ_CMD                          0x4e
#define FW_PAGING_BLOCK_CMD             0x4f
#define PHY_DB_CMD                      0x6c
#define DQA_ENABLE_CMD                  0x00    /* DATA_PATH_GROUP */

#define TX_STATUS_FAIL_DRAIN_FLOW       0x85
#define TX_STATUS_FAIL_FIFO_FLUSHED     0x8e

#define ADD_STA_SUCCESS                 1
#define ADD_STA_MODIFY_NON_EXISTING_STA 8
#define STA_MODIFY_QUEUES               BIT(7)
#define STA_FLG_DRAIN_FLOW              BIT(12)
#define IWL_MAX_TID_COUNT               8       /* the "TID" of management frames; data without QoS is TID 0 */
#define FW_PAGING_BLOCKS                33      /* block 0 is the code-signing block, then up to 32 of 32 KiB */
#define IWL_PHY_DB_CFG                  1
#define IWL_PHY_DB_CALIB_NCH            2
#define IWL_PHY_DB_CALIB_CHG_PAPD       4       /* per channel group, its number (le16) first */
#define IWL_PHY_DB_CALIB_CHG_TXP        5
#define TE_V2_NOTIF_HOST_EVENT_START    BIT(0)
#define TE_V2_NOTIF_HOST_EVENT_END      BIT(1)

/* NVM sections, as NVM_ACCESS_CMD reads them */
#define NVM_SECTION_TYPE_SW             1
#define NVM_SECTION_TYPE_REGULATORY     3
#define NVM_SECTION_TYPE_CALIBRATION    4
#define NVM_SECTION_TYPE_HW_9000        10
#define NVM_SECTION_TYPE_MAC_OVERRIDE   11
#define NVM_SECTION_TYPE_PHY_SKU        12
#define NVM_NUM_SECTIONS                13
#define NVM_VERSION_JF                  0x0a1d
#define NVM_LAR_OFFSET_OLD              0x4c7   /* words into the regulatory section (NVM version < 0xe39) */
#define NVM_LAR_ENABLED                 0x7

/* the umac scan request, version 8: 52 bytes of header, 52 channel slots of 8 bytes, the "tail" (schedules, the
 * probe request, then the SSIDs for directed probes) */
#define SCAN_V8_UID_OFF                 4
#define SCAN_V8_GEN_FLAGS_OFF           12
#define SCAN_V8_GEN_FLAGS_PASSIVE       BIT(3)
#define SCAN_V8_MAX_OUT_OFF             24
#define SCAN_V8_SUSPEND_OFF             32
#define SCAN_V8_COUNT_OFF               49
#define SCAN_V8_CHANNELS_OFF            52
#define SCAN_V8_DIRECT_SSID_OFF         1008
#define SCAN_V8_NUM_CHANNELS            52

/* key flags of ADD_STA_KEY */
#define STA_KEY_FLG_EN_MSK              0x07
#define STA_KEY_FLG_CCM                 0x02
#define STA_KEY_FLG_KEYID_POS           8
#define STA_KEY_NOT_VALID               BIT(11)
#define STA_KEY_MULTICAST               BIT(14)

/* TX command flags and security control, version 6 */
#define TX_CMD_FLG_MH_PAD               BIT(20)
#define TX_CMD_SEC_MSK                  0x07
#define TX_CMD_SEC_WEP                  0x01
#define TX_CMD_SEC_CCM                  0x02
#define TX_CMD_SEC_TKIP                 0x03
#define TX_CMD_SEC_KEY_FROM_TABLE       0x10

#define TX_CMD_FLG_STA_RATE             BIT(4)

/* rates, version 1 format: 1 Mb/s CCK or 6 Mb/s OFDM, antenna A */
#define RATE_MCS_CCK_MSK_V1             BIT(9)
#define RATE_MCS_ANT_MSK_V1             (3 << 14)
#define RATE_MCS_HT_VHT_MSK_V1          (BIT(8) | BIT(26))
#define RATE_MCS_ANT_A_V1               BIT(14)
#define IWL_RATE_1M_PLCP                10
#define IWL_RATE_6M_PLCP                13

typedef struct QEMU_PACKED IwlAliveNtfV3 {
    uint16_t status;
    uint16_t flags;
    IwlLmacAlive lmac;
    IwlUmacAlive umac;
} IwlAliveNtfV3;
QEMU_BUILD_BUG_ON(sizeof(IwlAliveNtfV3) != 68);

typedef struct QEMU_PACKED IwlNvmAccessCmd {
    uint8_t op_code;                    /* 0 read, 1 write */
    uint8_t target;
    uint16_t type;
    uint16_t offset;
    uint16_t length;
} IwlNvmAccessCmd;

typedef struct QEMU_PACKED IwlScdTxqCfgCmd {
    uint8_t token;
    uint8_t sta_id;
    uint8_t tid;
    uint8_t scd_queue;
    uint8_t action;                     /* 0 disable, 1 enable, 2 change the TID */
    uint8_t aggregate;
    uint8_t tx_fifo;
    uint8_t window;
    uint16_t ssn;
    uint16_t reserved;
} IwlScdTxqCfgCmd;
QEMU_BUILD_BUG_ON(sizeof(IwlScdTxqCfgCmd) != 12);

typedef struct QEMU_PACKED IwlAddStaKeyV1 {
    uint8_t sta_id;
    uint8_t key_offset;
    uint16_t key_flags;
    uint8_t key[32];
    uint8_t rx_secur_seq_cnt[16];
    uint8_t tkip[12];
} IwlAddStaKeyV1;
QEMU_BUILD_BUG_ON(sizeof(IwlAddStaKeyV1) != 64);

/* LQ_CMD: the rates the firmware falls through, one per attempt */
#define LQ_MAX_RETRY_NUM                16
typedef struct QEMU_PACKED IwlLqCmd {
    uint8_t sta_id;
    uint8_t reduced_tpc;
    uint16_t control;
    uint8_t flags;                      /* bits 1..3: a number the driver gives the table, back in the TX response */
    uint8_t mimo_delim;
    uint8_t single_stream_ant_msk;
    uint8_t dual_stream_ant_msk;
    uint8_t initial_rate_index[4];
    uint16_t agg_time_limit;
    uint8_t agg_disable_start_th;
    uint8_t agg_frame_cnt_limit;
    uint32_t reserved2;
    uint32_t rs_table[LQ_MAX_RETRY_NUM];
    uint32_t ss_params;
} IwlLqCmd;
QEMU_BUILD_BUG_ON(sizeof(IwlLqCmd) != 88);

typedef struct QEMU_PACKED IwlPhyCtxCmdV1 {
    uint32_t id_and_color;
    uint32_t action;
    uint32_t apply_time;
    uint32_t tx_param_color;
    uint32_t channel;
    uint8_t band;                       /* 1: 2.4 GHz, 0: 5 GHz */
    uint8_t width;
    uint8_t ctrl_pos;
    uint8_t reserved;
    uint32_t txchain_info;
    uint32_t rxchain_info;              /* valid antennas in bits 1..3, their number in 10..11 and 12..13 */
    uint32_t acquisition_data;
    uint32_t dsp_cfg_flags;
} IwlPhyCtxCmdV1;
QEMU_BUILD_BUG_ON(sizeof(IwlPhyCtxCmdV1) != 40);

typedef struct QEMU_PACKED IwlMacCtxCmd {
    uint32_t id_and_color;
    uint32_t action;
    uint32_t mac_type;
    uint32_t tsf_id;
    uint8_t node_addr[6];
    uint16_t reserved1;
    uint8_t bssid_addr[6];
    uint16_t reserved2;
    uint32_t cck_rates;
    uint32_t ofdm_rates;
    uint32_t protection_flags;
    uint32_t cck_short_preamble;
    uint32_t short_slot;
    uint32_t filter_flags;
    uint32_t qos_flags;
    struct QEMU_PACKED {
        uint16_t cw_min;
        uint16_t cw_max;
        uint8_t aifsn;
        uint8_t fifos_mask;
        uint16_t edca_txop;
    } ac[5];
    uint32_t is_assoc;
    uint32_t dtim_time;
    uint64_t dtim_tsf;
    uint32_t bi;
    uint32_t reserved3;
    uint32_t dtim_interval;
    uint32_t data_policy;
    uint32_t listen_interval;
    uint32_t assoc_id;
    uint32_t assoc_beacon_arrive_time;
    uint32_t reserved4;                 /* the union's other members are larger */
} IwlMacCtxCmd;
QEMU_BUILD_BUG_ON(sizeof(IwlMacCtxCmd) != 148);

typedef struct QEMU_PACKED IwlAddStaCmd {
    uint8_t add_modify;
    uint8_t awake_acs;
    uint16_t tid_disable_tx;
    uint32_t mac_id_n_color;
    uint8_t addr[6];
    uint16_t reserved2;
    uint8_t sta_id;
    uint8_t modify_mask;
    uint16_t reserved3;
    uint32_t station_flags;
    uint32_t station_flags_msk;
    uint8_t add_immediate_ba_tid;
    uint8_t remove_immediate_ba_tid;
    uint16_t add_immediate_ba_ssn;
    uint16_t sleep_tx_count;
    uint8_t sleep_state_flags;
    uint8_t station_type;
    uint16_t assoc_id;
    uint16_t beamform_flags;
    uint32_t tfd_queue_msk;
    uint16_t rx_ba_window;
    uint8_t sp_length;
    uint8_t uapsd_acs;
} IwlAddStaCmd;
QEMU_BUILD_BUG_ON(sizeof(IwlAddStaCmd) != 48);

typedef struct QEMU_PACKED IwlTimeEventCmd {
    uint32_t id_and_color;
    uint32_t action;
    uint32_t id;                        /* the type of event */
    uint32_t apply_time;
    uint32_t max_delay;
    uint32_t depends_on;
    uint32_t interval;
    uint32_t duration;                  /* TU */
    uint8_t repeat;
    uint8_t max_frags;
    uint16_t policy;                    /* which notifications the driver wants */
} IwlTimeEventCmd;
QEMU_BUILD_BUG_ON(sizeof(IwlTimeEventCmd) != 36);

typedef struct QEMU_PACKED IwlTimeEventResp {
    uint32_t status;                    /* 0: success */
    uint32_t id;
    uint32_t unique_id;
    uint32_t id_and_color;
} IwlTimeEventResp;

typedef struct QEMU_PACKED IwlTimeEventNotif {
    uint32_t timestamp;
    uint32_t session_id;
    uint32_t unique_id;
    uint32_t id_and_color;
    uint32_t action;
    uint32_t status;
} IwlTimeEventNotif;
QEMU_BUILD_BUG_ON(sizeof(IwlTimeEventNotif) != 24);

/* TX command, version 6, followed by the MAC header */
typedef struct QEMU_PACKED IwlTxCmdV6 {
    uint16_t len;                       /* MAC header, CCMP header and payload; not the padding */
    uint16_t offload_assist;
    uint32_t tx_flags;
    uint32_t scratch;
    uint32_t rate_n_flags;
    uint8_t sta_id;
    uint8_t sec_ctl;
    uint8_t initial_rate_index;
    uint8_t reserved2;
    uint8_t key[16];
    uint32_t reserved3;
    uint32_t life_time;
    uint32_t dram_lsb_ptr;
    uint8_t dram_msb_ptr;
    uint8_t rts_retry_limit;
    uint8_t data_retry_limit;
    uint8_t tid_tspec;
    uint16_t pm_frame_timeout;
    uint16_t reserved4;
} IwlTxCmdV6;
QEMU_BUILD_BUG_ON(sizeof(IwlTxCmdV6) != 56);

/* TX_CMD response, version 3 layout, for a single frame: one status, then the scheduler's SSN */
typedef struct QEMU_PACKED IwlTxRespV3 {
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
    uint16_t status;
    uint16_t sequence;
    uint32_t scd_ssn;                   /* the sequence number after the last frame done */
} IwlTxRespV3;
QEMU_BUILD_BUG_ON(sizeof(IwlTxRespV3) != 44);

/* STATISTICS_NOTIFICATION version 13 (the answer to STATISTICS_CMD itself here): all zero but the signal */
#define IWL_NOTIF_STATISTICS_SIZE       564
#define IWL_STATS_GENERAL_OFF           320
/* SHARED_MEM_CFG response (iwl_shared_mem_cfg_v2), sizes left 0 */
#define IWL_SHARED_MEM_CFG_SIZE         100

#endif
