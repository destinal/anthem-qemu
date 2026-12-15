/*
 * The Intel Wi-Fi "AX210 generation" host interface (Wi-Fi 6E AX210: Ty MAC; AX211: So MAC, both with the GF radio;
 * So with an HR radio is the 12th-generation AX201/AX203): what differs from the AX200 (iwl-ax200.h) at the PCIe
 * side, as the Linux iwlwifi driver reads and writes it. Included by iwl-ax200.c only.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_NET_IWL_GEN3_H
#define HW_NET_IWL_GEN3_H

/* identity: MAC type in bits 4..15 of CSR_HW_REV (Ty 0x42, So 0x37, SoF 0x43), RF type in bits 12..27 of
 * CSR_HW_RF_ID (GF 0x10d, HR2 0x10a) */
#define IWL_TY_HW_REV                   0x00000420
#define IWL_SO_HW_REV                   0x00000370
#define IWL_SOF_HW_REV                  0x00000430
#define IWL_MA_B0_HW_REV                0x00000441
#define IWL_RF_ID_GF_A0                 0x0010d000
#define IWL_RF_ID_HR2_B0_SO             0x0010a100

/* boot: the context information and the image loader (IML) the driver hands over, then the "auto function boot" bit
 * of CSR_HW_IF_CONFIG_REG; BSD's drivers write UREG_CPU_INIT_RUN as well */
#define CSR_CTXT_INFO_ADDR              0x118
#define CSR_IML_DATA_ADDR               0x120
#define CSR_IML_SIZE_ADDR               0x128
#define CSR_AUTO_FUNC_BOOT_ENA          BIT(1)
#define MSIX_HW_CAUSE_IML               1       /* the image loader is done (MSIX_HW_INT_CAUSES_REG_IML) */

/* the UMAC's peripheral registers sit 0x300000 above where the 22000 family has them */
#define UMAC_PRPH_GEN3                  0x300000
#define UREG_CPU_INIT_RUN               0xa05c44
#define UREG_DOORBELL_TO_ISR6           0xa05c04
#define UREG_DOORBELL_TO_ISR6_PNVM      BIT(20)
#define UREG_DOORBELL_TO_ISR6_RESET_HANDSHAKE (BIT(0) | BIT(1))
#define MSIX_HW_CAUSE_RESET_DONE        2       /* the firmware's answer to it (MSIX_HW_INT_CAUSES_REG_RESET_DONE) */

/* stopping the receive DMA before a reset (at the UMAC offset too), and its idle bit */
#define RFH_GEN_STATUS_AX210            0xa07824
#define RFH_RXF_DMA_CFG_AX210           0xa07880

/* the radio module's own id, for a card whose OTP leaves the RF type in CSR_HW_RF_ID zero: type in bits 0-11, slave
 * (CDB) in 19, step in 24-27; readable once the MAC owns the auxiliary interface */
#define SD_REG_VER_GEN2                 0xa2b800
#define WFPM_CTRL_REG                   0xa03030        /* UMAC offset */
#define WFPM_OTP_CFG1_ADDR              0xa03098        /* UMAC offset; bit 4: CDB */
#define WFPM_AUX_CTL_AUX_IF_MAC_OWNER   BIT(31)
#define PRPH_NO_ACCESS                  0xa5a5a5a2

/* prph scratch control flags: responses on the receive ring, command TFDs of 256 bytes, receive buffer size */
#define IWL_PRPH_SCRATCH_MTR_MODE       BIT(17)
#define IWL_PRPH_SCRATCH_MTR_FORMAT     (BIT(18) | BIT(19))
#define IWL_PRPH_SCRATCH_RB_SIZE_4K     BIT(16)
#define IWL_PRPH_SCRATCH_RB_SIZE_EXT_SHIFT 20

#define PNVM_INIT_COMPLETE_NTFY         0xfe    /* REGULATORY_AND_NVM_GROUP */

/* iwl_prph_scratch_ctrl_cfg up to the fields used here; the image map (umac, lmac, paging: 64 addresses each)
 * comes at byte 124 in every version of the structure seen so far */
typedef struct QEMU_PACKED IwlPrphScratchCtrl {
    uint16_t mac_id;
    uint16_t version;
    uint16_t size;
    uint16_t reserved;
    uint32_t control_flags;
    uint32_t control_flags_ext;
    uint64_t pnvm_base_addr;
    uint32_t pnvm_size;
    uint32_t pnvm_reserved;
    uint64_t hwm_base_addr;
    uint32_t hwm_size;
    uint32_t hwm_token;
    uint64_t free_rbd_addr;
    uint32_t rbd_reserved;
} IwlPrphScratchCtrl;
QEMU_BUILD_BUG_ON(sizeof(IwlPrphScratchCtrl) != 60);
#define IWL_PRPH_SCRATCH_DRAM_OFF       124

/* iwl_context_info_v2 (Linux) / iwx_context_info_gen3 (OpenBSD) */
typedef struct QEMU_PACKED IwlCtxtInfoV2 {
    uint16_t version;
    uint16_t size;
    uint32_t config;
    uint64_t prph_info_base_addr;
    uint64_t cr_head_idx_arr_base_addr;     /* RX queue 0: closed receive buffers (le16 count) */
    uint64_t tr_tail_idx_arr_base_addr;
    uint64_t cr_tail_idx_arr_base_addr;
    uint64_t tr_head_idx_arr_base_addr;
    uint16_t cr_idx_arr_size;
    uint16_t tr_idx_arr_size;
    uint64_t mtr_base_addr;                 /* the command queue's TFDs */
    uint64_t mcr_base_addr;                 /* RX queue 0: completion descriptors */
    uint16_t mtr_size;                      /* log2(TFDs) - 3 */
    uint16_t mcr_size;                      /* log2(receive buffers) */
    uint16_t mtr_doorbell_vec;
    uint16_t mcr_doorbell_vec;
    uint16_t mtr_msi_vec;
    uint16_t mcr_msi_vec;
    uint8_t mtr_opt_header_size;
    uint8_t mtr_opt_footer_size;
    uint8_t mcr_opt_header_size;
    uint8_t mcr_opt_footer_size;
    uint16_t msg_rings_ctrl_flags;
    uint16_t prph_info_msi_vec;
    uint64_t prph_scratch_base_addr;
    uint32_t prph_scratch_size;
    uint32_t reserved;
} IwlCtxtInfoV2;
QEMU_BUILD_BUG_ON(sizeof(IwlCtxtInfoV2) != 104);

/* receive ring entries: what the driver gives (a buffer and its tag) and what it gets back */
typedef struct QEMU_PACKED IwlRxTransferDesc {
    uint16_t rbid;
    uint16_t reserved[3];
    uint64_t addr;
} IwlRxTransferDesc;
QEMU_BUILD_BUG_ON(sizeof(IwlRxTransferDesc) != 16);

typedef struct QEMU_PACKED IwlRxCompletionDesc {
    uint32_t reserved1;
    uint16_t rbid;
    uint8_t flags;
    uint8_t reserved2[25];
} IwlRxCompletionDesc;
QEMU_BUILD_BUG_ON(sizeof(IwlRxCompletionDesc) != 32);

/* TX_CMD version 10: the fields are wider and in another order than the 22000 family's, with 8 reserved bytes at
 * the end; then the MAC header */
typedef struct QEMU_PACKED IwlTxCmdGen3 {
    uint16_t len;
    uint16_t flags;
    uint32_t offload_assist;
    uint32_t pn_low;
    uint16_t pn_high;
    uint16_t aux_info;
    uint32_t rate_n_flags;
    uint8_t reserved[8];
} IwlTxCmdGen3;
QEMU_BUILD_BUG_ON(sizeof(IwlTxCmdGen3) != 28);

/* REPLY_RX_MPDU_CMD descriptor, "v3" (notification version 5): the common 20 bytes, then */
typedef struct QEMU_PACKED IwlRxMpduDescV3 {
    uint16_t mpdu_len;
    uint8_t mac_flags1;
    uint8_t mac_flags2;
    uint8_t amsdu_info;
    uint16_t phy_info;
    uint8_t mac_phy_band;                   /* PHY band in bits 6..7 */
    uint16_t raw_csum;
    uint16_t l3l4_flags;
    uint32_t status;
    uint32_t reorder_data;
    uint32_t filter_match;
    uint32_t rss_hash;
    uint32_t partial_hash;
    uint16_t raw_xsum;
    uint16_t reserved_xsum;
    uint32_t rate_n_flags;
    uint8_t energy_a;
    uint8_t energy_b;
    uint8_t channel;
    uint8_t mac_context;
    uint32_t gp2_on_air_rise;
    uint64_t tsf_on_air_rise;
    uint32_t phy_data5;
    uint32_t reserved;
} IwlRxMpduDescV3;
QEMU_BUILD_BUG_ON(sizeof(IwlRxMpduDescV3) != 64);

/* SYSTEM_STATISTICS_CMD (version 1), which replaces STATISTICS_CMD in the firmware with the MLD API (-83 and up):
 * on demand, it answers with the operational notification (version 3), its part 1 (version 4) and an end marker */
#define SYSTEM_STATISTICS_CMD           0x0f    /* SYSTEM_GROUP */
#define SYSTEM_STATISTICS_END_NOTIF     0xfd    /* SYSTEM_GROUP */
#define STATISTICS_GROUP                0x10
#define STATISTICS_OPER_NOTIF           0x00
#define STATISTICS_OPER_PART1_NOTIF     0x01
#define IWL_STATS_CFG_FLG_ON_DEMAND     BIT(1)
#define IWL_STATS_LINKS                 4

typedef struct QEMU_PACKED IwlStatsOperV3 {
    uint32_t time_stamp;
    struct QEMU_PACKED {
        uint32_t beacon_filter_average_energy;
        uint32_t air_time;
        uint32_t beacon_counter;
        uint32_t beacon_average_energy;
        uint32_t beacon_rssi_a;
        uint32_t beacon_rssi_b;
        uint32_t rx_bytes;
    } per_link[IWL_STATS_LINKS];
    uint32_t per_phy[3][22];
    uint32_t per_sta_average_energy[16];
} IwlStatsOperV3;
QEMU_BUILD_BUG_ON(sizeof(IwlStatsOperV3) != 444);

typedef struct QEMU_PACKED IwlStatsOperPart1V4 {
    uint32_t time_stamp;
    struct QEMU_PACKED {
        uint64_t rx_time;
        uint64_t tx_time;
        uint32_t rx_action;
        uint32_t tx_action;
        uint32_t cca_defers;
        uint32_t beacon_filtered;
    } per_link[IWL_STATS_LINKS];
    uint32_t per_phy_crc_error_stats[3];
} IwlStatsOperPart1V4;
QEMU_BUILD_BUG_ON(sizeof(IwlStatsOperPart1V4) != 144);

/* what the device remembers about a gen3 boot */
typedef struct IwlGen3State {
    uint64_t ctxt_ba;
    uint64_t scratch_ba;
    uint32_t pnvm_size;                     /* bytes the driver pointed the firmware at, 0: none */
    bool pnvm_done;
    uint32_t sku_id[3];                     /* in ALIVE: which PNVM section is this card's */
    uint8_t split;                          /* the completion descriptor's flag: the packet goes on */
} IwlGen3State;

#endif
