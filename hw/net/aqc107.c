/*
 * Aquantia (Marvell) AQC107 "Atlantic" 10GBASE-T Ethernet controller (1d6a:07b1, B1 silicon), modelled at the
 * level its drivers use it.
 *
 * QEMU had no model of this chip. What the hardware does was taken from what the open drivers ask of it: Linux's
 * atlantic (drivers/net/ethernet/aquantia/atlantic, hw_atl_b0 + hw_atl_utils_fw2x) and OpenBSD's aq(4)
 * (sys/dev/pci/if_aq_pci.c 1.42). No code was copied from either; register names follow their names.
 *
 * The AQC107 runs its own firmware on an embedded MCP, and drivers talk to that firmware rather than to a PHY. We
 * do not run Marvell's firmware: this model answers its host interface the way a running FW 3.1.x does (the "FW
 * 2.x/3.x" API both drivers use for firmware major 2 and 3):
 *  - boot: the flash loader (FLB) path by default, or the ROM loader (RBL, boot-mode=rbl) reporting "firmware
 *    loaded from flash" (0xabba); MAC kickstart (0x404, daisy-chain status 0x704 bit 4), firmware version 0x18;
 *  - the MCP memory window: MIF command/address/data 0x200/0x208/0x20c (reads, B0-style writes, address
 *    auto-increment that B1 drivers poll for), and the B1 mailbox write path 0x328/0x32c + uP force interrupt
 *    (0x404 bit 1), with the RAM semaphore (0x3a8) the drivers take around it;
 *  - in that memory: the firmware mailbox (0x360: header, MSM statistics, PHY info, capabilities, settings
 *    address), the efuse shadow (0x364, MAC address at +160), the RPC/config area (0x334, RPC 0x338/0x33c) and the
 *    settings area;
 *  - control 0x368/0x36c (link rate mask, EEE/pause/link-drop/statistics/temperature/request toggles) answered in
 *    state 0x370/0x374, extended control 0x378 -> 0x37c; link comes up at the fastest common rate (property
 *    "speed", default 10000) after "link-delay-ms" and goes down on link drop, rate 0 or a netdev link-down.
 *
 * The data path (no firmware involved): 32 TX and 32 RX descriptor rings (16-byte descriptors), TX context
 * descriptors (VLAN insert, LSO), TX checksum offload and TSO through net_tx_pkt, RX filtering (unicast filter
 * table, promiscuous, broadcast, all-multicast), RSS (Toeplitz key + 64-entry redirection table), RX checksum
 * verification, VLAN strip, jumbo frames over several descriptors, per-ring interrupt mapping (0x2100..),
 * interrupt status/mask/auto-mask (0x2000/0x2050/0x2060/0x2070/0x2090), INTx, MSI, 32 MSI-X vectors in BAR2,
 * per-ring interrupt moderation timers (0x5a40/0x8980), the link interrupt (general map 3), global soft reset
 * (0x0 bit 15, honouring the per-block reset-disable bits), the DMA good packet/octet counters.
 *
 * Not modelled: LRO/RSC, header split, DCA, traffic-class scheduling and rate limits (stored, not enforced), PTP,
 * MACsec, wake-on-LAN (requests are acknowledged), the PHY behind MDIO, SMBus/SFP, FW 1.x and FW 4.x APIs,
 * host-loaded firmware (RBL 0xf1a7), UDP segmentation offload (QEMU's net_tx_pkt only does UFO).
 *
 * Atlantic 2 (AQ2: AQC113, AQC113C, AQC113CA, AQC113CS, AQC114CS, AQC115C, AQC116C) is the same device with an AQ2
 * device-id ("-device aqc113", or "aqc107,device-id=0x94c0"): the data path and interrupt block are shared, what
 * differs was taken from Linux's hw_atl2 and OpenBSD aq(4)'s AQ2 paths:
 *  - the "A2" firmware interface instead of FW 2.x/3.x: reboot request and boot status in 0x3040, the host request
 *    register 0xf00 (never set: the firmware is in flash), a 4 KiB input buffer at 0x12000 the host writes (MTU,
 *    MAC address, link control/options, request policy) and hands over by writing 1 to 0xe00 (taken at once, 0xe04
 *    stays 0), and a 4 KiB output buffer at 0x13000 the firmware writes between two equal transaction counter halves
 *    (version 1.3.31, interface B0, link status, link partner and device link capabilities, health monitors, the
 *    "B0" statistics, filter capabilities). A reboot request resets the MAC blocks and restarts the firmware;
 *  - receive filtering through tags and the action resolver table (0x14000, 128 entries, sections enabled in 0x6ff0)
 *    once 0x5104 bit 11 is set: unicast filter tags (0x5114 bits 27:22), broadcast tag (0x50f0), all-multicast,
 *    untagged and VLAN priority tags; the first enabled entry whose masked tag matches drops the frame, sends it to
 *    a queue, or to a traffic class whose queue comes from the AQ2 RSS redirection table (0x6200). The ethertype,
 *    VLAN filter, L3/L4 and flexible filter tags are not modelled (always 0), so entries that need them never match;
 *  - TX interrupt moderation per ring at 0x7c28 + 0x40 n; a 128 KiB BAR0.
 *
 * Copyright (c) 2026 the Anathema contributors
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "hw/pci/pcie.h"
#include "hw/pci/pcie_aer.h"
#include "qemu/range.h"
#include "system/system.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "net/net.h"
#include "net/eth.h"
#include "net/checksum.h"
#include "net_tx_pkt.h"
#include "net_rx_pkt.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_AQC107 "aqc107"
OBJECT_DECLARE_SIMPLE_TYPE(AQC107State, AQC107)

#define AQ1_MMIO_SIZE       (64 * KiB)
#define AQ2_MMIO_SIZE       (128 * KiB)
#define AQ_REGS_SIZE        AQ2_MMIO_SIZE
#define AQ_MSIX_BAR_SIZE    (4 * KiB)
#define AQ_BAR4_SIZE        (4 * MiB)
#define AQ_MSIX_VECS        32
#define AQ_MSIX_PBA         0x200
#define AQ_RINGS            32
#define AQ_MAX_FRAGS        256
#define AQ_MAX_FRAME        (16 * KiB)

/* global and MCP registers */
#define R_GLB_SOFT_RES      0x0000      /* bit 15 reset, bit 14 register reset disable */
#define R_GLB_ALIVE         0x0010
#define R_FW_VERSION        0x0018
#define R_MIF_ID            0x001c
#define R_MIF_CMD           0x0200      /* bit 15 execute, bit 14 write, bit 8 busy */
#define R_MIF_ADDR          0x0208
#define R_MIF_VAL           0x020c
#define R_MDIO_CMD          0x0284
#define R_SCRATCH(i)        (0x0300 + (i) * 4)
#define R_MBOXW_DATA        0x0328      /* B1 mailbox write: data */
#define R_MBOXW_ADDR        0x032c      /* B1 mailbox write: area | byte offset; scratch pad 11 */
#define R_RPC_ADDR          0x0334
#define R_RPC_CONTROL       0x0338
#define R_RPC_STATE         0x033c
#define R_MBOX_ADDR         0x0360
#define R_EFUSE_ADDR        0x0364
#define R_FW2X_CONTROL      0x0368
#define R_FW2X_CONTROL2     0x036c
#define R_FW2X_STATE        0x0370
#define R_FW2X_STATE2       0x0374
#define R_FW3X_EXT_CONTROL  0x0378
#define R_FW3X_EXT_STATE    0x037c
#define R_BOOT_EXIT_CODE    0x0388
#define R_GLB_CPU_SEM(i)    (0x03a0 + (i) * 4)
#define R_GLB_CTL2          0x0404      /* MCP control; bit 1 uP force interrupt */
#define R_DAISY_CHAIN       0x0704
#define R_PCI_CTL           0x1000
#define R_TS_CTL            0x3100
#define R_TS_DATA           0x3120
#define R_MPI_RESETCTRL     0x4000
#define R_MSM_CTL           0x4400
#define R_MSM_RD_DATA       0x4408

/* interrupts */
#define R_ISR               0x2000
#define R_ISCR              0x2050
#define R_IMSR              0x2060
#define R_IMCR              0x2070
#define R_IAMR              0x2090
#define R_IRQ_MAP(i)        (0x2100 + (i) / 2 * 4)
#define R_GEN_IRQ_MAP(i)    (0x2180 + (i) * 4)
#define R_INTR_CTRL         0x2300      /* bits 1:0 mode, bit 2 multivector, bit 29 reset disable, bit 31 reset */

/* RX */
#define R_RX_SYSCTL         0x5000
#define R_RPF_L2BC          0x5100      /* bit 0 broadcast enable, bit 3 promiscuous */
#define R_RPF_L2UC_LSW(i)   (0x5110 + (i) * 8)
#define R_RPF_L2UC_MSW(i)   (0x5114 + (i) * 8)
#define R_RPF_MCF(i)        (0x5250 + (i) * 4)
#define R_RPF_MCF_MASK      0x5270      /* bit 14 accept all multicast */
#define R_RPF_VLAN_TPID     0x5284
#define R_RSS_CTL1          0x54c0
#define R_RSS_KEY_ADDR      0x54d0
#define R_RSS_KEY_DATA      0x54d4
#define R_RSS_REDIR_ADDR    0x54e0
#define R_RSS_REDIR_DATA    0x54e4
#define R_RPO_HWCSUM        0x5580      /* bit 0 L4, bit 1 IPv4 */
#define R_RPB_RX            0x5700      /* bit 0 RX buffer enable */
#define R_RX_DESC_CACHE     0x5a00
#define R_RX_DESC_CACHE_DONE 0x5a10
#define R_RDM_INT           0x5a30      /* bit 2 write-back interrupt, bit 3 moderation */
#define R_RX_MOD(r)         (0x5a40 + (r) * 4)
#define R_RX_BASE_LO(r)     (0x5b00 + (r) * 0x20)
#define R_RX_BASE_HI(r)     (0x5b04 + (r) * 0x20)
#define R_RX_CTL(r)         (0x5b08 + (r) * 0x20)
#define R_RX_HEAD(r)        (0x5b0c + (r) * 0x20)
#define R_RX_TAIL(r)        (0x5b10 + (r) * 0x20)
#define R_RX_BUFSZ(r)       (0x5b18 + (r) * 0x20)
#define R_RX_DMA_GOOD_PKT   0x6800
#define R_RX_DMA_GOOD_OCT   0x6808
#define R_RX_DMA_DROP       0x6818
#define R_RPF_L2BC_TAG      0x50f0      /* AQ2: tag of broadcast frames, bits 5:0 */
#define R_RPF_NEW_CTRL      0x5104      /* AQ2: bit 11, tags and the action resolver decide */
#define R_RPF_VLAN_MODE     0x5280      /* bit 2 accept untagged */
#define R_A2_RSS_REDIR(tc, i) (0x6200 + ((tc) > 3) * 0x100 + (i) * 4)    /* 5 bits per TC, 4 TCs a word */
#define R_A2_ART_SECTIONS   0x6ff0      /* one bit per 8 action resolver entries */

/* TX */
#define R_TX_SYSCTL         0x7000
#define R_TPB_TX            0x7900      /* bit 0 TX buffer enable */
#define R_TDM_INT           0x7b40      /* bit 1 write-back interrupt, bit 4 moderation */
#define R_TX_BASE_LO(r)     (0x7c00 + (r) * 0x40)
#define R_TX_BASE_HI(r)     (0x7c04 + (r) * 0x40)
#define R_TX_CTL(r)         (0x7c08 + (r) * 0x40)
#define R_TX_HEAD(r)        (0x7c0c + (r) * 0x40)
#define R_TX_TAIL(r)        (0x7c10 + (r) * 0x40)
#define R_TX_HWB_LO(r)      (0x7c1c + (r) * 0x40)  /* head write-back address */
#define R_TX_HWB_HI(r)      (0x7c20 + (r) * 0x40)
#define R_TX_DMA_GOOD_PKT   0x8800
#define R_TX_DMA_GOOD_OCT   0x8808
#define R_TX_MOD(r)         (0x8980 + (r) * 4)
#define R_A2_TX_MOD(r)      (0x7c28 + (r) * 0x40)

/* AQ2 firmware interface */
#define R_A2_FPGA_VER       0x00f4
#define R_A2_HOST_FINISHED  0x0e00      /* host: bit 0, the input buffer is ready */
#define R_A2_MCP_FINISHED   0x0e04      /* firmware: bit 0, still taking it */
#define R_A2_HOST_REQ_INT   0x0f00      /* bit 0: the firmware asks to be loaded by the host */
#define R_A2_HOST_REQ_SET   0x0f04
#define R_A2_HOST_REQ_CLR   0x0f08
#define R_A2_MIF_BOOT       0x3040
#define A2_BOOT_REBOOT      (1u << 0)
#define A2_BOOT_STARTED     (1u << 24)
#define A2_BOOT_INIT_OK     (1u << 31)
/* bit 30: meaning unknown; neither open driver reads it, Apple's AQC113 class waits for it (with 31 and 24) */
#define A2_BOOT_BIT30       (1u << 30)
#define A2_IN               0x12000
#define A2_OUT              0x13000
#define A2_BUF_SIZE         0x1000
#define A2_ART_ENTRIES      128
#define R_A2_ART_TAG(i)     (0x14000 + (i) * 0x10)
#define R_A2_ART_MASK(i)    (0x14004 + (i) * 0x10)
#define R_A2_ART_ACTION(i)  (0x14008 + (i) * 0x10)
#define A2_ART_BASE         8           /* entries the firmware keeps for itself (reported in the filter caps) */

/* input buffer (host -> firmware) */
#define A2_IN_MTU           0x000
#define A2_IN_MAC           0x008
#define A2_IN_LINK_CONTROL  0x010       /* bits 3:0 mode: 1 active, 2 sleep proxy, 3 low power, 4 shutdown */
#define A2_IN_LINK_OPTIONS  0x018
#define A2_MODE_ACTIVE      1

/* output buffer (firmware -> host) */
#define A2_OUT_TID          0x000       /* transaction counters A (15:0) and B (31:16), equal when stable */
#define A2_OUT_VER_BUNDLE   0x004       /* major 7:0, minor 15:8, build 31:16 */
#define A2_OUT_VER_MAC      0x008
#define A2_OUT_VER_PHY      0x00c
#define A2_OUT_VER_IFACE    0x010       /* 0 = A0, 1 = B0 */
#define A2_OUT_LINK_STATUS  0x014       /* rate 7:4, pause tx 8, pause rx 9, EEE 10, full duplex 11 */
#define A2_OUT_MAC_HEALTH   0x610
#define A2_OUT_PHY_HEALTH   0x620
#define A2_OUT_DEV_LINK_CAPS 0x648
#define A2_OUT_LKP_LINK_CAPS 0x660
#define A2_OUT_STATS        0x700       /* B0 layout: 14 x u64, then the main loop counter */
#define A2_OUT_STATS_SIZE   116
#define A2_OUT_FILTER_CAPS  0x774

/* link options, device and partner capabilities: the same bit positions */
#define A2_LINK_UP          (1u << 0)
#define A2_LINK_RENEGOTIATE (1u << 1)
#define A2_RATE_10M         (1u << 8)
#define A2_RATE_100M        (1u << 9)
#define A2_RATE_1G          (1u << 10)
#define A2_RATE_2G5         (1u << 11)
#define A2_RATE_N2G5        (1u << 12)
#define A2_RATE_5G          (1u << 13)
#define A2_RATE_N5G         (1u << 14)
#define A2_RATE_10G         (1u << 15)
#define A2_PAUSE_RX         (1u << 24)
#define A2_PAUSE_TX         (1u << 25)

/* receive tags (input of the action resolver) and actions */
#define A2_TAG_UC_MASK      0x0000003fu
#define A2_TAG_ALLMC        0x00000040u
#define A2_TAG_UNTAG        0x00004000u
#define A2_TAG_PCP_SHIFT    29
#define A2_ACT_ENABLE       (1u << 0)
#define A2_ACT_RSS          (1u << 7)

#define RING_EN             0x80000000u
#define RING_LEN_MASK       0x00001ff8u
#define RING_PTR_MASK       0x00001fffu
#define RX_CTL_RESET        (1u << 25)
#define TX_CTL_RESET        (1u << 25)
#define TX_CTL_HWB          (1u << 28)  /* head write-back to memory */
#define RX_CTL_VLAN_STRIP   (1u << 29)
#define RESET_DIS           (1u << 29)

/* TX descriptor (buf_addr, ctl, ctl2) and context descriptor (rsvd, len, ctl, len2) */
#define TXD_TYPE_MASK       0x7
#define TXD_TYPE_TXD        0x1
#define TXD_TYPE_TXC        0x2
#define TXD_DD              (1u << 20)
#define TXD_EOP             (1u << 21)
#define TXD_CMD_VLAN        (1u << 22)
#define TXD_CMD_IPCSO       (1u << 24)
#define TXD_CMD_TUCSO       (1u << 25)
#define TXD_CMD_LSO         (1u << 26)
#define TXD_CMD_WB          (1u << 27)
#define TXD2_CTX_EN         (1u << 13)
#define TXD2_CTX_IDX        (1u << 12)
#define TXC_CTX_ID          (1u << 3)

/* RX write-back */
#define RXWB_TYPE_VLAN      (1u << 9)
#define RXWB_TYPE_V4_SUM    (1u << 19)
#define RXWB_TYPE_L4_SUM    (1u << 20)
#define RXWB_DD             (1u << 0)
#define RXWB_EOP            (1u << 1)
#define RXWB_V4_SUM_BAD     (1u << 3)
#define RXWB_L4_SUM_BAD     (1u << 4)
#define RXWB_L4_SUM_OK      (1u << 5)

/* firmware: where its structures sit in MCP memory */
#define FW_RAM_BASE         0x1fb00000u
#define FW_RAM_SIZE         0x4000u
#define FW_RPC_OFF          0x0000u     /* RPC / driver config area */
#define FW_MBOX_OFF         0x1000u
#define FW_SETTINGS_OFF     0x2000u
#define FW_EFUSE_OFF        0x3000u
#define FW_AREA_CONFIG      0x80000000u
#define FW_AREA_SETTINGS    0x20000000u

/* mailbox layout (FW 2.x/3.x fwHostInterface) */
#define MBOX_VERSION        0
#define MBOX_TID            4
#define MBOX_ERROR          8
#define MBOX_STATS          12          /* 16 x u32 MSM statistics */
#define MBOX_PHY_INFO1      76          /* fault code in bits 31:16 */
#define MBOX_PHY_INFO2      80          /* temperature (1/256 C) in 15:0, cable length 23:16 */
#define MBOX_CAPS_LO        132
#define MBOX_CAPS_HI        136
#define MBOX_SETTINGS_ADDR  268
#define MBOX_SETTINGS_LEN   272
#define MBOX_CAPS_EX        276
#define MBOX_SIZE           372
#define SETTINGS_SIZE       (39 * 4)

/* FW 2.x rate bits (0x368 / 0x370); 10M only for AQ2 links */
#define FW2X_RATE_10M       0x002
#define FW2X_RATE_100M      0x020
#define FW2X_RATE_1G        0x100
#define FW2X_RATE_2G5       0x200
#define FW2X_RATE_5G        0x400
#define FW2X_RATE_10G       0x800
#define FW2X_RATE_MASK      (FW2X_RATE_100M | FW2X_RATE_1G | FW2X_RATE_2G5 | FW2X_RATE_5G | FW2X_RATE_10G)
#define FW2X_CTRL2_LINK_DROP (1u << 22)
#define FW2X_CTRL2_STATISTICS (1u << 30)

/* capabilities this firmware reports (mailbox caps_lo / caps_hi) */
#define FW_CAPS_LO          ((1u << 5) | (1u << 8) | (1u << 9) | (1u << 10) | (1u << 11) | (1u << 12))
#define FW_CAPS_HI          ((1u << 3) | (1u << 4) | (1u << 8) | (1u << 9) | (1u << 10) | (1u << 11) | \
                             (1u << 12) | (1u << 18) | (1u << 19) | (1u << 22) | (1u << 23) | (1u << 24) | \
                             (1u << 30))

enum { STAT_UC, STAT_MC, STAT_BC, STAT_N };

typedef struct AQTxCtx {
    uint32_t ctl;
    uint32_t len2;
} AQTxCtx;

typedef struct AQModTimer {
    QEMUTimer *timer;
    int64_t first;          /* when the first un-signalled event happened, -1 if none */
} AQModTimer;

struct AQC107State {
    PCIDevice parent_obj;

    NICState *nic;
    NICConf conf;
    MemoryRegion mmio;
    MemoryRegion msix;
    MemoryRegion bar4;

    uint32_t regs[AQ_REGS_SIZE / 4];
    uint8_t fwram[FW_RAM_SIZE];
    uint32_t sem_taken;     /* bitmap of the 16 global CPU semaphores */
    uint32_t rss_key[10];
    uint16_t rss_redir[16];

    /* interrupts */
    uint32_t isr;
    uint32_t imr;
    uint32_t iamr;
    uint32_t amask;         /* vectors auto-masked since their last delivery */
    uint32_t pending;       /* events not yet signalled */
    bool intx_level;

    /* link as the firmware sees it */
    bool link_up;
    uint32_t link_rate;     /* FW2X_RATE_* when up */
    uint32_t link_target;   /* rate being negotiated, 0 if none */
    QEMUTimer *link_timer;
    QEMUBH *tx_bh;          /* TX runs after the doorbell, as DMA on a real chip does */
    uint32_t tx_kick;       /* rings whose tail moved */

    AQTxCtx txctx[AQ_RINGS][2];
    struct NetTxPkt *tx_pkt;
    struct NetRxPkt *rx_pkt;
    AQModTimer rx_mod[AQ_RINGS];
    AQModTimer tx_mod[AQ_RINGS];
    bool rx_blocked;

    /* AQ2 */
    bool aq2;               /* Atlantic 2: A2 firmware interface, action resolver */
    uint32_t chip_rates;    /* FW2X_RATE_* the chip can link at */
    uint32_t a2_link_ctl;   /* link control and options as the firmware took them at the last handover */
    uint32_t a2_link_opt;
    uint32_t a2_tid;
    uint32_t a2_loops;

    /* statistics the firmware reports in the mailbox / output buffer */
    uint64_t rx_pkts[STAT_N], rx_octs[STAT_N], tx_pkts[STAT_N], tx_octs[STAT_N];
    uint64_t rx_dma_pkts, rx_dma_octs, tx_dma_pkts, tx_dma_octs;
    uint32_t rx_drops;
    uint32_t mbox_tid;

    /* properties */
    uint16_t device_id;
    uint16_t subsys_id;
    uint32_t fw_version;
    uint32_t mif_id;
    uint32_t speed;
    uint32_t link_delay_ms;
    bool rbl;
};

static inline uint32_t rd(AQC107State *s, hwaddr a)
{
    return s->regs[a >> 2];
}

static inline void wr(AQC107State *s, hwaddr a, uint32_t v)
{
    s->regs[a >> 2] = v;
}

static bool aq_bus_master(AQC107State *s)
{
    return PCI_DEVICE(s)->config[PCI_COMMAND] & PCI_COMMAND_MASTER;
}

/* ---- MCP memory ---- */

static uint32_t fw_read32(AQC107State *s, uint32_t addr)
{
    uint32_t off = addr - FW_RAM_BASE;

    if (addr < FW_RAM_BASE || off > FW_RAM_SIZE - 4 || (off & 3)) {
        trace_aqc107_fw_bad_addr("read", addr);
        return 0;
    }
    return ldl_le_p(&s->fwram[off]);
}

static void fw_write32(AQC107State *s, uint32_t addr, uint32_t val)
{
    uint32_t off = addr - FW_RAM_BASE;

    if (addr < FW_RAM_BASE || off > FW_RAM_SIZE - 4 || (off & 3)) {
        trace_aqc107_fw_bad_addr("write", addr);
        return;
    }
    /* the mailbox and the efuse shadow belong to the firmware; the host only writes config and settings */
    if ((off >= FW_MBOX_OFF && off < FW_MBOX_OFF + MBOX_SIZE) || (off >= FW_EFUSE_OFF && off < FW_EFUSE_OFF + 0x200)) {
        trace_aqc107_fw_bad_addr("write to firmware-owned", addr);
        return;
    }
    stl_le_p(&s->fwram[off], val);
}

static inline void mbox_put(AQC107State *s, uint32_t off, uint32_t val)
{
    stl_le_p(&s->fwram[FW_MBOX_OFF + off], val);
}

static void fw_update_mbox_stats(AQC107State *s)
{
    /* msmStatistics: uprc mprc bprc erpt uptc mptc bptc erpr mbtc bbtc mbrc bbrc ubrc ubtc ptc prc */
    uint32_t st[16] = {
        s->rx_pkts[STAT_UC], s->rx_pkts[STAT_MC], s->rx_pkts[STAT_BC], 0,
        s->tx_pkts[STAT_UC], s->tx_pkts[STAT_MC], s->tx_pkts[STAT_BC], 0,
        s->tx_octs[STAT_MC], s->tx_octs[STAT_BC], s->rx_octs[STAT_MC], s->rx_octs[STAT_BC],
        s->rx_octs[STAT_UC], s->tx_octs[STAT_UC],
        s->tx_pkts[STAT_UC] + s->tx_pkts[STAT_MC] + s->tx_pkts[STAT_BC],
        s->rx_pkts[STAT_UC] + s->rx_pkts[STAT_MC] + s->rx_pkts[STAT_BC],
    };

    for (int i = 0; i < 16; i++) {
        mbox_put(s, MBOX_STATS + i * 4, st[i]);
    }
    mbox_put(s, MBOX_TID, ++s->mbox_tid);
}

/* What the firmware leaves in its memory once it has booted. */
static void fw_boot(AQC107State *s)
{
    const uint8_t *m = s->conf.macaddr.a;

    memset(s->fwram, 0, sizeof(s->fwram));
    s->mbox_tid = 0;
    mbox_put(s, MBOX_VERSION, s->fw_version);
    mbox_put(s, MBOX_PHY_INFO2, (3u << 16) | (40u * 256));  /* 3 m of cable, 40 C */
    mbox_put(s, MBOX_CAPS_LO, FW_CAPS_LO);
    mbox_put(s, MBOX_CAPS_HI, FW_CAPS_HI);
    mbox_put(s, MBOX_SETTINGS_ADDR, FW_RAM_BASE + FW_SETTINGS_OFF);
    mbox_put(s, MBOX_SETTINGS_LEN, SETTINGS_SIZE);
    mbox_put(s, MBOX_CAPS_EX, 1u << 0);                     /* LED control */
    fw_update_mbox_stats(s);
    /* efuse shadow: the MAC address at dword 40, byte-swapped as the drivers expect */
    stl_le_p(&s->fwram[FW_EFUSE_OFF + 160], (m[0] << 24) | (m[1] << 16) | (m[2] << 8) | m[3]);
    stl_le_p(&s->fwram[FW_EFUSE_OFF + 164], (m[4] << 24) | (m[5] << 16));

    wr(s, R_FW_VERSION, s->fw_version);
    wr(s, R_RPC_ADDR, FW_RAM_BASE + FW_RPC_OFF);
    wr(s, R_MBOX_ADDR, FW_RAM_BASE + FW_MBOX_OFF);
    wr(s, R_EFUSE_ADDR, FW_RAM_BASE + FW_EFUSE_OFF);
    wr(s, R_RPC_CONTROL, 0);
    wr(s, R_RPC_STATE, 0);
    wr(s, R_FW2X_CONTROL, 0);
    wr(s, R_FW2X_CONTROL2, 0);
    wr(s, R_FW2X_STATE, 0);
    wr(s, R_FW2X_STATE2, 0);
    wr(s, R_FW3X_EXT_CONTROL, 0);
    wr(s, R_FW3X_EXT_STATE, 0);
    wr(s, R_DAISY_CHAIN, 0x10);                 /* MAC kickstart done */
    wr(s, R_BOOT_EXIT_CODE, s->rbl ? 0xabba : 0);
    s->sem_taken = 0;
}

/* ---- AQ2 firmware ---- */

static inline uint32_t a2_in(AQC107State *s, uint32_t off)
{
    return rd(s, A2_IN + off);
}

static inline void a2_out(AQC107State *s, uint32_t off, uint32_t val)
{
    wr(s, A2_OUT + off, val);
}

/*
 * The firmware brackets its output buffer updates with the two transaction counter halves; under the BQL the host
 * never sees them differ, but a reader that compares counters before and after a block read sees the change.
 */
static void a2_out_commit(AQC107State *s)
{
    s->a2_tid = (s->a2_tid + 1) & 0xffff;
    a2_out(s, A2_OUT_TID, s->a2_tid | (s->a2_tid << 16));
}

static uint32_t a2_rates_to_fw2x(uint32_t o)
{
    return ((o & A2_RATE_10G) ? FW2X_RATE_10G : 0) |
           ((o & (A2_RATE_5G | A2_RATE_N5G)) ? FW2X_RATE_5G : 0) |
           ((o & (A2_RATE_2G5 | A2_RATE_N2G5)) ? FW2X_RATE_2G5 : 0) |
           ((o & A2_RATE_1G) ? FW2X_RATE_1G : 0) |
           ((o & A2_RATE_100M) ? FW2X_RATE_100M : 0) |
           ((o & A2_RATE_10M) ? FW2X_RATE_10M : 0);
}

static uint32_t fw2x_to_a2_rates(uint32_t r)
{
    return ((r & FW2X_RATE_10G) ? A2_RATE_10G : 0) |
           ((r & FW2X_RATE_5G) ? A2_RATE_5G | A2_RATE_N5G : 0) |
           ((r & FW2X_RATE_2G5) ? A2_RATE_2G5 | A2_RATE_N2G5 : 0) |
           ((r & FW2X_RATE_1G) ? A2_RATE_1G : 0) |
           ((r & FW2X_RATE_100M) ? A2_RATE_100M : 0) |
           ((r & FW2X_RATE_10M) ? A2_RATE_10M : 0);
}

/* link_status.link_rate: 10M 1, 100M 2, 1G 3, 2.5G 4, 5G 5, 10G 6 */
static uint32_t a2_rate_code(uint32_t rate)
{
    switch (rate) {
    case FW2X_RATE_10G:
        return 6;
    case FW2X_RATE_5G:
        return 5;
    case FW2X_RATE_2G5:
        return 4;
    case FW2X_RATE_1G:
        return 3;
    case FW2X_RATE_100M:
        return 2;
    case FW2X_RATE_10M:
        return 1;
    default:
        return 0;
    }
}

/* What the A2 firmware leaves in its buffers once it has booted. */
static void a2_fw_boot(AQC107State *s)
{
    const uint8_t *m = s->conf.macaddr.a;
    uint32_t v = s->fw_version;
    /* bundle version: major 7:0, minor 15:8, build 31:16 (the reverse of the AQ1 0x18 layout) */
    uint32_t bundle = (v >> 24) | (((v >> 16) & 0xff) << 8) | ((v & 0xffff) << 16);

    memset(&s->regs[A2_IN >> 2], 0, 2 * A2_BUF_SIZE);
    /* the permanent MAC address sits in the input buffer, where both drivers read it */
    wr(s, A2_IN + A2_IN_MAC, m[0] | (m[1] << 8) | (m[2] << 16) | ((uint32_t)m[3] << 24));
    wr(s, A2_IN + A2_IN_MAC + 4, m[4] | (m[5] << 8));
    s->a2_link_ctl = 0;
    s->a2_link_opt = 0;
    a2_out(s, A2_OUT_VER_BUNDLE, bundle);
    a2_out(s, A2_OUT_VER_MAC, bundle);
    a2_out(s, A2_OUT_VER_PHY, bundle);
    a2_out(s, A2_OUT_VER_IFACE, 1);                 /* B0: the statistics use the B0 layout */
    a2_out(s, A2_OUT_MAC_HEALTH, 1 | (40u << 8));   /* ready, 40 C */
    a2_out(s, A2_OUT_PHY_HEALTH, 1 | (40u << 8));
    a2_out(s, A2_OUT_DEV_LINK_CAPS, fw2x_to_a2_rates(s->chip_rates) | A2_PAUSE_RX | A2_PAUSE_TX);
    /*
     * filter capabilities: L2 filters from 0 (38), ethertype 16, VLAN 16, L3 v4/v6 8, L4 8, no flexible filters,
     * action resolver entries from A2_ART_BASE to the end (in units of 8)
     */
    a2_out(s, A2_OUT_FILTER_CAPS, (38u << 8) | (16u << 24));
    a2_out(s, A2_OUT_FILTER_CAPS + 4, (16u << 8) | (0x80u << 16) | (0x80u << 24));
    a2_out(s, A2_OUT_FILTER_CAPS + 8, 0x80u | ((A2_ART_BASE / 8) << 16) |
           ((uint32_t)(A2_ART_ENTRIES - A2_ART_BASE) / 8 << 24));
    s->a2_tid = 0;
    a2_out_commit(s);
    wr(s, R_A2_MIF_BOOT, A2_BOOT_STARTED | A2_BOOT_BIT30 | A2_BOOT_INIT_OK);
    wr(s, R_A2_HOST_REQ_INT, 0);
    wr(s, R_A2_MCP_FINISHED, 0);
    s->sem_taken = 0;
}

/* The B0 statistics block, read live: good, unicast, multicast and broadcast frames and octets. */
static uint32_t a2_stat_word(AQC107State *s, uint32_t off)
{
    uint64_t c[14] = {
        s->rx_octs[STAT_UC] + s->rx_octs[STAT_MC] + s->rx_octs[STAT_BC], 0,
        s->rx_pkts[STAT_UC] + s->rx_pkts[STAT_MC] + s->rx_pkts[STAT_BC], 0,
        s->rx_pkts[STAT_UC], s->rx_pkts[STAT_MC], s->rx_pkts[STAT_BC],
        s->tx_octs[STAT_UC] + s->tx_octs[STAT_MC] + s->tx_octs[STAT_BC], 0,
        s->tx_pkts[STAT_UC] + s->tx_pkts[STAT_MC] + s->tx_pkts[STAT_BC], 0,
        s->tx_pkts[STAT_UC], s->tx_pkts[STAT_MC], s->tx_pkts[STAT_BC],
    };

    if (off >= 112) {
        return ++s->a2_loops;                       /* main loop cycles */
    }
    return (off & 4) ? c[off / 8] >> 32 : (uint32_t)c[off / 8];
}

/* ---- interrupts ---- */

static void aq_update_irq(AQC107State *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint32_t deliver = s->pending & s->imr & ~s->amask;

    if (msix_enabled(d)) {
        for (int v = 0; deliver; v++, deliver >>= 1) {
            if (deliver & 1) {
                trace_aqc107_irq_msix(v, s->isr, s->imr);
                s->isr |= 1u << v;
                s->pending &= ~(1u << v);
                s->amask |= s->iamr & (1u << v);
                if (v < AQ_MSIX_VECS) {
                    msix_notify(d, v);
                }
            }
        }
        return;
    }
    if (msi_enabled(d)) {
        if (deliver) {
            trace_aqc107_irq_msi(deliver, s->isr, s->imr);
            s->isr |= deliver;
            s->pending &= ~deliver;
            s->amask |= s->iamr & deliver;
            msi_notify(d, 0);
        }
        return;
    }
    s->pending = 0;
    {
        bool level = (s->isr & s->imr & ~s->amask) != 0;

        if (level != s->intx_level) {
            trace_aqc107_irq_intx(level, s->isr, s->imr);
            s->intx_level = level;
            pci_set_irq(d, level);
        }
    }
}

static void aq_raise(AQC107State *s, unsigned vec)
{
    vec &= 31;
    s->isr |= 1u << vec;
    s->pending |= 1u << vec;
    aq_update_irq(s);
}

static int aq_rx_vec(AQC107State *s, int r)
{
    uint32_t m = rd(s, R_IRQ_MAP(r));

    if (r & 1) {
        return (m & (1u << 7)) ? (int)(m & 0x1f) : -1;
    }
    return (m & (1u << 15)) ? (int)((m >> 8) & 0x1f) : -1;
}

static int aq_tx_vec(AQC107State *s, int r)
{
    uint32_t m = rd(s, R_IRQ_MAP(r));

    if (r & 1) {
        return (m & (1u << 23)) ? (int)((m >> 16) & 0x1f) : -1;
    }
    return (m & (1u << 31)) ? (int)((m >> 24) & 0x1f) : -1;
}

/*
 * A completed write-back on a ring: interrupt now (write-back interrupts), or through the ring's moderation timer.
 * The minimum timer restarts with every event, the maximum bounds the wait from the first one; both count 2 us.
 */
static void aq_ring_event(AQC107State *s, int r, bool tx)
{
    uint32_t glob = rd(s, tx ? R_TDM_INT : R_RDM_INT);
    bool wb_irq = glob & (tx ? (1u << 1) : (1u << 2));
    bool mod_en = glob & (tx ? (1u << 4) : (1u << 3));
    uint32_t mod = rd(s, tx ? (s->aq2 ? R_A2_TX_MOD(r) : R_TX_MOD(r)) : R_RX_MOD(r));
    int vec = tx ? aq_tx_vec(s, r) : aq_rx_vec(s, r);
    AQModTimer *t = tx ? &s->tx_mod[r] : &s->rx_mod[r];
    uint32_t tmin = (mod >> 8) & 0xff, tmax = (mod >> 16) & 0x1ff;
    int64_t now, deadline;

    if (vec < 0) {
        return;
    }
    if (!mod_en || !(mod & (1u << 1)) || (!tmin && !tmax)) {
        if (wb_irq || mod_en) {
            aq_raise(s, vec);
        }
        return;
    }
    now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (t->first < 0) {
        t->first = now;
    }
    deadline = now + (int64_t)(tmin ? tmin : tmax) * 2000;
    if (tmax && deadline > t->first + (int64_t)tmax * 2000) {
        deadline = t->first + (int64_t)tmax * 2000;
    }
    timer_mod(t->timer, deadline);
}

static void aq_mod_fire(AQC107State *s, int r, bool tx)
{
    AQModTimer *t = tx ? &s->tx_mod[r] : &s->rx_mod[r];
    int vec = tx ? aq_tx_vec(s, r) : aq_rx_vec(s, r);

    t->first = -1;
    if (vec >= 0) {
        aq_raise(s, vec);
    }
}

/* ---- link ---- */

static uint32_t aq_partner_rates(AQC107State *s)
{
    switch (s->speed) {
    case 10:
        return FW2X_RATE_10M;
    case 100:
        return FW2X_RATE_10M | FW2X_RATE_100M;
    case 1000:
        return FW2X_RATE_10M | FW2X_RATE_100M | FW2X_RATE_1G;
    case 2500:
        return FW2X_RATE_10M | FW2X_RATE_100M | FW2X_RATE_1G | FW2X_RATE_2G5;
    case 5000:
        return FW2X_RATE_10M | FW2X_RATE_100M | FW2X_RATE_1G | FW2X_RATE_2G5 | FW2X_RATE_5G;
    default:
        return FW2X_RATE_10M | FW2X_RATE_MASK;
    }
}

/* A2 link status and link partner capabilities, from the model's link state */
static void a2_update_link_status(AQC107State *s)
{
    uint32_t st = 0, lkp = 0;

    if (s->link_up) {
        st = (a2_rate_code(s->link_rate) << 4) | (1u << 11) |
             ((s->a2_link_opt & A2_PAUSE_TX) ? 1u << 8 : 0) | ((s->a2_link_opt & A2_PAUSE_RX) ? 1u << 9 : 0);
        lkp = fw2x_to_a2_rates(aq_partner_rates(s)) | A2_PAUSE_RX | A2_PAUSE_TX;
    }
    a2_out(s, A2_OUT_LINK_STATUS, st);
    a2_out(s, A2_OUT_LKP_LINK_CAPS, lkp);
    a2_out_commit(s);
}

static void aq_link_irq(AQC107State *s)
{
    uint32_t m = rd(s, R_GEN_IRQ_MAP(3));

    if (m & (1u << 7)) {
        aq_raise(s, m & 0x1f);
    }
}

static void aq_set_link(AQC107State *s, uint32_t rate)
{
    bool up = rate != 0;

    if (up == s->link_up && rate == s->link_rate) {
        return;
    }
    s->link_up = up;
    s->link_rate = rate;
    if (s->aq2) {
        a2_update_link_status(s);
    } else {
        wr(s, R_FW2X_STATE, (rd(s, R_FW2X_STATE) & ~FW2X_RATE_MASK) | rate);
    }
    trace_aqc107_link(up, rate);
    aq_link_irq(s);
    if (up) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void aq_link_timer(void *opaque)
{
    AQC107State *s = opaque;

    if (s->link_target) {
        aq_set_link(s, s->link_target);
        s->link_target = 0;
    }
}

/*
 * The rates the host asks the firmware for: FW 2.x control 0x368 (unless link drop), or the A2 link options last
 * handed over (link up requested, mode active).
 */
static uint32_t aq_fw_wanted_rates(AQC107State *s)
{
    if (s->aq2) {
        if ((s->a2_link_ctl & 0xf) != A2_MODE_ACTIVE || !(s->a2_link_opt & A2_LINK_UP)) {
            return 0;
        }
        return a2_rates_to_fw2x(s->a2_link_opt);
    }
    if (rd(s, R_FW2X_CONTROL2) & FW2X_CTRL2_LINK_DROP) {
        return 0;
    }
    return rd(s, R_FW2X_CONTROL);
}

/* The firmware looks at what the host asks for and (re)negotiates. */
static void aq_fw_link_update(AQC107State *s)
{
    uint32_t want = aq_fw_wanted_rates(s) & aq_partner_rates(s) & s->chip_rates;
    uint32_t rate = 0;
    bool carrier = !qemu_get_queue(s->nic)->link_down;

    if (want && carrier) {
        rate = 1u << (31 - clz32(want));
    }
    if (!rate) {
        timer_del(s->link_timer);
        s->link_target = 0;
        aq_set_link(s, 0);
        return;
    }
    if (s->link_up && s->link_rate == rate) {
        return;
    }
    if (s->link_target == rate && timer_pending(s->link_timer)) {
        return;
    }
    if (s->link_up) {
        aq_set_link(s, 0);      /* renegotiating at another rate drops the link first */
    }
    s->link_target = rate;
    timer_mod(s->link_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->link_delay_ms);
}

static void aqc107_set_link_status(NetClientState *nc)
{
    AQC107State *s = qemu_get_nic_opaque(nc);

    aq_fw_link_update(s);
}

/* ---- resets ---- */

static void aq_reset_range(AQC107State *s, hwaddr lo, hwaddr hi)
{
    memset(&s->regs[lo >> 2], 0, hi - lo);
}

static void aq_reset_itr(AQC107State *s)
{
    aq_reset_range(s, 0x2000, 0x3000);
    s->isr = s->imr = s->iamr = s->amask = s->pending = 0;
    aq_update_irq(s);
}

static void aq_reset_rx(AQC107State *s)
{
    aq_reset_range(s, 0x5000, 0x7000);
    wr(s, R_RX_SYSCTL, RESET_DIS);
    wr(s, R_RPF_VLAN_TPID, 0x88a88100);
    wr(s, 0x6180, 0x80000000);                  /* RDM DCA enable */
    memset(s->rss_key, 0, sizeof(s->rss_key));
    memset(s->rss_redir, 0, sizeof(s->rss_redir));
    if (s->aq2) {
        aq_reset_range(s, R_A2_ART_TAG(0), R_A2_ART_TAG(A2_ART_ENTRIES));
    }
    for (int r = 0; r < AQ_RINGS; r++) {
        timer_del(s->rx_mod[r].timer);
        s->rx_mod[r].first = -1;
    }
    s->rx_blocked = false;
}

static void aq_reset_tx(AQC107State *s)
{
    aq_reset_range(s, 0x7000, 0x9000);
    wr(s, R_TX_SYSCTL, RESET_DIS);
    wr(s, R_TPB_TX, 1u << 5);                   /* clock gating on */
    wr(s, 0x8480, 0x80000000);                  /* TDM DCA enable */
    for (int r = 0; r < AQ_RINGS; r++) {
        timer_del(s->tx_mod[r].timer);
        s->tx_mod[r].first = -1;
    }
    memset(s->txctx, 0, sizeof(s->txctx));
    net_tx_pkt_reset(s->tx_pkt, net_tx_pkt_unmap_frag_pci, PCI_DEVICE(s));
}

/* Global software reset: every block whose reset-disable bit is clear, and the firmware restarts. */
static void aq_soft_reset(AQC107State *s)
{
    trace_aqc107_soft_reset(rd(s, R_RX_SYSCTL), rd(s, R_TX_SYSCTL), rd(s, R_INTR_CTRL), rd(s, R_MPI_RESETCTRL));
    if (!(rd(s, R_INTR_CTRL) & RESET_DIS)) {
        aq_reset_itr(s);
    }
    if (!(rd(s, R_RX_SYSCTL) & RESET_DIS)) {
        aq_reset_rx(s);
    }
    if (!(rd(s, R_TX_SYSCTL) & RESET_DIS)) {
        aq_reset_tx(s);
    }
    if (!(rd(s, R_MPI_RESETCTRL) & RESET_DIS)) {
        aq_reset_range(s, 0x4000, 0x5000);
        wr(s, R_MPI_RESETCTRL, RESET_DIS);
    }
    if (!(rd(s, R_PCI_CTL) & RESET_DIS)) {
        aq_reset_range(s, 0x1000, 0x2000);
        wr(s, R_PCI_CTL, RESET_DIS);
    }
    timer_del(s->link_timer);
    s->link_target = 0;
    if (s->aq2) {
        a2_fw_boot(s);
    } else {
        fw_boot(s);
    }
    aq_set_link(s, 0);
}

/*
 * A2 reboot request (0x3040 bit 0): the firmware restarts and resets the MAC on its way up. Linux's AQ2 code resets
 * the chip this way only (never through 0x0) on every interface up and then expects ring heads at 0, so the blocks
 * are reset whatever their reset-disable bits say.
 */
static void a2_fw_reboot(AQC107State *s, uint32_t val)
{
    trace_aqc107_a2_reboot(val);
    aq_reset_itr(s);
    aq_reset_rx(s);
    aq_reset_tx(s);
    aq_reset_range(s, 0x4000, 0x5000);
    wr(s, R_MPI_RESETCTRL, RESET_DIS);
    timer_del(s->link_timer);
    s->link_target = 0;
    a2_fw_boot(s);
    aq_set_link(s, 0);
}

/*
 * The host wrote 1 to 0xe00: the firmware takes the input buffer (the link control and options are what it acts
 * on; MTU, MAC address and request policy are kept but not enforced) and is done at once (0xe04 stays 0).
 */
static void a2_fw_host_finished(AQC107State *s)
{
    uint32_t opt = a2_in(s, A2_IN_LINK_OPTIONS);
    bool reneg = (opt & A2_LINK_RENEGOTIATE) && !(s->a2_link_opt & A2_LINK_RENEGOTIATE);

    s->a2_link_ctl = a2_in(s, A2_IN_LINK_CONTROL);
    s->a2_link_opt = opt;
    trace_aqc107_a2_fw_ack(s->a2_link_ctl, opt, a2_in(s, A2_IN_MTU));
    if (reneg && s->link_up) {
        aq_set_link(s, 0);      /* renegotiation drops the link; it comes back after link-delay-ms */
    }
    aq_fw_link_update(s);
    if (s->link_up) {
        a2_update_link_status(s);   /* pause bits follow the options */
    }
}

static void aqc107_reset(AQC107State *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    wr(s, R_GLB_SOFT_RES, 1u << 14);
    wr(s, R_MIF_ID, s->mif_id);
    wr(s, R_PCI_CTL, RESET_DIS);
    wr(s, R_MPI_RESETCTRL, RESET_DIS);
    wr(s, R_TS_CTL, 1);                         /* temperature sensor powered down */
    aq_reset_itr(s);
    aq_reset_rx(s);
    aq_reset_tx(s);
    timer_del(s->link_timer);
    s->link_target = 0;
    s->link_up = false;
    s->link_rate = 0;
    if (s->aq2) {
        a2_fw_boot(s);
    } else {
        fw_boot(s);
    }
    memset(s->rx_pkts, 0, sizeof(s->rx_pkts));
    memset(s->rx_octs, 0, sizeof(s->rx_octs));
    memset(s->tx_pkts, 0, sizeof(s->tx_pkts));
    memset(s->tx_octs, 0, sizeof(s->tx_octs));
    s->rx_dma_pkts = s->rx_dma_octs = s->tx_dma_pkts = s->tx_dma_octs = 0;
    s->rx_drops = 0;
    if (s->intx_level) {
        s->intx_level = false;
        pci_set_irq(PCI_DEVICE(s), 0);
    }
}

/* ---- TX ---- */

static int aq_stat_type(const uint8_t *dst)
{
    if (is_broadcast_ether_addr(dst)) {
        return STAT_BC;
    }
    return is_multicast_ether_addr(dst) ? STAT_MC : STAT_UC;
}

static void aq_tx_send(AQC107State *s, int r, uint32_t cmd, uint32_t ctl2)
{
    struct NetTxPkt *pkt = s->tx_pkt;
    AQTxCtx *ctx = &s->txctx[r][!!(ctl2 & TXD2_CTX_IDX)];
    bool use_ctx = ctl2 & TXD2_CTX_EN;
    size_t len;

    if (!net_tx_pkt_parse(pkt)) {
        trace_aqc107_tx_drop(r, "parse");
        return;
    }
    if ((cmd & TXD_CMD_VLAN) && use_ctx) {
        net_tx_pkt_setup_vlan_header(pkt, (ctx->ctl >> 4) & 0xffff);
    }
    if ((cmd & TXD_CMD_LSO) && use_ctx) {
        if (!net_tx_pkt_build_vheader(pkt, true, true, ctx->len2 >> 16)) {
            trace_aqc107_tx_drop(r, "lso");
            return;
        }
        net_tx_pkt_update_ip_checksums(pkt);
    } else {
        if ((cmd & TXD_CMD_TUCSO) && !net_tx_pkt_build_vheader(pkt, false, true, 0)) {
            trace_aqc107_tx_drop(r, "csum");
            return;
        }
        if (cmd & TXD_CMD_IPCSO) {
            net_tx_pkt_update_ip_hdr_checksum(pkt);
        }
    }
    len = net_tx_pkt_get_total_len(pkt);
    trace_aqc107_tx(r, len, cmd, ctl2);
    if (!s->link_up) {
        return;                 /* nothing on the wire without a link */
    }
    if (net_tx_pkt_send(pkt, qemu_get_queue(s->nic))) {
        int t;

        switch (net_tx_pkt_get_packet_type(pkt)) {
        case ETH_PKT_BCAST:
            t = STAT_BC;
            break;
        case ETH_PKT_MCAST:
            t = STAT_MC;
            break;
        default:
            t = STAT_UC;
            break;
        }
        s->tx_pkts[t]++;
        s->tx_octs[t] += len;
        s->tx_dma_pkts++;
        s->tx_dma_octs += len;
    }
}

/*
 * TX head write-back: the head index, as a 32-bit word, at the address in 0x7c1c/0x7c20 (Linux lists both in its
 * register dump and keeps a 4 KiB "txhwb" alignment; Apple's driver sets them with control bit 28 and reads its TX
 * completions from there instead of taking TX interrupts).
 */
static void aq_tx_head_wb(AQC107State *s, int r)
{
    uint64_t a = ((uint64_t)rd(s, R_TX_HWB_HI(r)) << 32) | rd(s, R_TX_HWB_LO(r));
    uint32_t head = rd(s, R_TX_HEAD(r)) & RING_PTR_MASK;

    if (!(rd(s, R_TX_CTL(r)) & TX_CTL_HWB) || !a || !aq_bus_master(s)) {
        return;
    }
    pci_dma_write(PCI_DEVICE(s), a, &(uint32_t){ cpu_to_le32(head) }, 4);
    trace_aqc107_tx_head_wb(r, head, a);
}

static void aq_tx_run(AQC107State *s, int r)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint32_t ctl = rd(s, R_TX_CTL(r));
    uint32_t size = ctl & RING_LEN_MASK;
    uint64_t base = ((uint64_t)rd(s, R_TX_BASE_HI(r)) << 32) | rd(s, R_TX_BASE_LO(r));
    uint32_t head = rd(s, R_TX_HEAD(r)) & RING_PTR_MASK;
    uint32_t tail = rd(s, R_TX_TAIL(r)) & RING_PTR_MASK;
    bool event = false;

    if (!(ctl & RING_EN) || !(rd(s, R_TPB_TX) & 1) || !size || !aq_bus_master(s)) {
        return;
    }
    if (tail >= size || head >= size) {
        trace_aqc107_tx_bad_ptr(r, head, tail, size);
        return;
    }
    while (head != tail) {
        /* find the end of the next frame first: a frame not yet complete up to the tail waits */
        uint32_t end = head, n = 0;
        uint32_t cmd = 0, ctl2 = 0;
        bool first = true, have_eop = false;
        uint8_t desc[16];

        while (end != tail) {
            pci_dma_read(d, base + end * 16, desc, 16);
            n++;
            end = (end + 1) % size;
            if ((ldl_le_p(desc + 8) & TXD_TYPE_MASK) == TXD_TYPE_TXD && (ldl_le_p(desc + 8) & TXD_EOP)) {
                have_eop = true;
                break;
            }
        }
        if (!have_eop) {
            break;
        }
        for (uint32_t i = 0; i < n; i++) {
            uint32_t idx = (head + i) % size;
            uint64_t buf;
            uint32_t c, c2;

            pci_dma_read(d, base + idx * 16, desc, 16);
            buf = ldq_le_p(desc);
            c = ldl_le_p(desc + 8);
            c2 = ldl_le_p(desc + 12);
            trace_aqc107_tx_desc(r, idx, buf, c, c2);
            if ((c & TXD_TYPE_MASK) == TXD_TYPE_TXC) {
                AQTxCtx *x = &s->txctx[r][!!(c & TXC_CTX_ID)];

                x->ctl = c;
                x->len2 = c2;
            } else if ((c & TXD_TYPE_MASK) == TXD_TYPE_TXD) {
                uint32_t blen = (c >> 4) & 0xffff;

                if (first) {
                    cmd = c;
                    ctl2 = c2;
                    first = false;
                }
                if (blen && !net_tx_pkt_add_raw_fragment_pci(s->tx_pkt, d, buf, blen)) {
                    trace_aqc107_tx_drop(r, "fragments");
                }
                if (c & TXD_EOP) {
                    aq_tx_send(s, r, cmd, ctl2);
                    net_tx_pkt_reset(s->tx_pkt, net_tx_pkt_unmap_frag_pci, d);
                }
            }
            if (c & TXD_CMD_WB) {
                uint32_t wb = c | TXD_DD;

                pci_dma_write(d, base + idx * 16 + 8, &wb, 4);
                event = true;
            }
        }
        head = end;
        wr(s, R_TX_HEAD(r), (rd(s, R_TX_HEAD(r)) & ~RING_PTR_MASK) | head);
        aq_tx_head_wb(s, r);
    }
    if (event) {
        aq_ring_event(s, r, true);
    }
}

/*
 * A real AQC107 fetches descriptors and frame data by DMA some time after the tail write, not inside the MMIO write:
 * TX runs from a bottom half, after the vCPU has left the doorbell write.
 */
static void aq_tx_bh(void *opaque)
{
    AQC107State *s = opaque;
    uint32_t kick = s->tx_kick;

    s->tx_kick = 0;
    for (int r = 0; kick; r++, kick >>= 1) {
        if (kick & 1) {
            aq_tx_run(s, r);
        }
    }
}

static void aq_tx_kick(AQC107State *s, int r)
{
    s->tx_kick |= 1u << r;
    qemu_bh_schedule(s->tx_bh);
}

/* ---- RX ---- */

/* all-multicast: the accept-all mask bit, or an enabled multicast filter (the 12-bit hash is not modelled) */
static bool aq_rx_allmulti(AQC107State *s)
{
    if (rd(s, R_RPF_MCF_MASK) & (1u << 14)) {
        return true;
    }
    for (int i = 0; i < 8; i++) {
        if (rd(s, R_RPF_MCF(i)) & 0x80000000u) {
            return true;
        }
    }
    return false;
}

/* AQ1 address filters: promiscuous, broadcast, all-multicast, the unicast table */
static bool aq_rx_accept(AQC107State *s, const uint8_t *dst)
{
    uint32_t l2bc = rd(s, R_RPF_L2BC);
    uint32_t lsw = (dst[2] << 24) | (dst[3] << 16) | (dst[4] << 8) | dst[5];
    uint32_t msw = (dst[0] << 8) | dst[1];

    if (l2bc & (1u << 3)) {
        return true;                            /* promiscuous */
    }
    if (is_broadcast_ether_addr(dst)) {
        return l2bc & 1;
    }
    if (is_multicast_ether_addr(dst) && aq_rx_allmulti(s)) {
        return true;
    }
    for (int i = 0; i < 38; i++) {
        uint32_t m = rd(s, R_RPF_L2UC_MSW(i));

        if ((m & 0x80000000u) && (m & 0xffff) == msw && rd(s, R_RPF_L2UC_LSW(i)) == lsw) {
            return ((m >> 16) & 7) != 0;        /* action 0 discards */
        }
    }
    return false;
}

/*
 * AQ2: the tag the RPF filters give a frame, the action resolver's input. Unicast filter tag (also for multicast
 * addresses in the unicast table) or the broadcast tag in bits 5:0, all-multicast bit 6, untagged bit 14, VLAN
 * priority 31:29. Ethertype, VLAN filter, L3/L4 and flexible filter tags are not modelled and stay 0.
 */
static uint32_t aq2_rx_tag(AQC107State *s, const uint8_t *l2)
{
    uint32_t lsw = (l2[2] << 24) | (l2[3] << 16) | (l2[4] << 8) | l2[5];
    uint32_t msw = (l2[0] << 8) | l2[1];
    uint32_t tpid = rd(s, R_RPF_VLAN_TPID);
    uint16_t et = lduw_be_p(l2 + 12);
    uint32_t tag = 0;

    if (is_broadcast_ether_addr(l2)) {
        if (rd(s, R_RPF_L2BC) & 1) {
            tag |= rd(s, R_RPF_L2BC_TAG) & A2_TAG_UC_MASK;
        }
    } else {
        for (int i = 0; i < 38; i++) {
            uint32_t m = rd(s, R_RPF_L2UC_MSW(i));

            if ((m & 0x80000000u) && (m & 0xffff) == msw && rd(s, R_RPF_L2UC_LSW(i)) == lsw) {
                tag |= (m >> 22) & A2_TAG_UC_MASK;
                break;
            }
        }
        if (is_multicast_ether_addr(l2) && aq_rx_allmulti(s)) {
            tag |= A2_TAG_ALLMC;
        }
    }
    if (et == (tpid & 0xffff) || et == (tpid >> 16)) {
        tag |= (uint32_t)(l2[14] >> 5) << A2_TAG_PCP_SHIFT;
    } else if (rd(s, R_RPF_VLAN_MODE) & (1u << 2)) {
        tag |= A2_TAG_UNTAG;
    }
    return tag;
}

/* AQ2: the first enabled action resolver entry whose masked tag matches; its action, or 0 if none matches. */
static uint32_t aq2_art_lookup(AQC107State *s, uint32_t tag)
{
    uint32_t sections = rd(s, R_A2_ART_SECTIONS) & 0xffff;

    for (int i = 0; i < A2_ART_ENTRIES; i++) {
        uint32_t act;

        if (!(sections & (1u << (i / 8)))) {
            i |= 7;
            continue;
        }
        act = rd(s, R_A2_ART_ACTION(i)) & 0x7ff;
        if ((act & A2_ACT_ENABLE) && !((tag ^ rd(s, R_A2_ART_TAG(i))) & rd(s, R_A2_ART_MASK(i)))) {
            trace_aqc107_a2_art(tag, i, act);
            return act;
        }
    }
    trace_aqc107_a2_art(tag, -1, 0);
    return 0;
}

/* RSS hash and type when RSS is on (0x54c0 bit 31); false otherwise */
static bool aq_rss_hash(AQC107State *s, uint32_t *hash, uint32_t *rss_type)
{
    bool ip4, ip6;
    EthL4HdrProto l4;
    NetRxPktRssType t;
    uint8_t key[40];

    *hash = 0;
    *rss_type = 0;
    if (!(rd(s, R_RSS_CTL1) & 0x80000000u)) {
        return false;
    }
    net_rx_pkt_get_protocols(s->rx_pkt, &ip4, &ip6, &l4);
    if (ip4) {
        t = l4 == ETH_L4_HDR_PROTO_TCP ? NetPktRssIpV4Tcp : NetPktRssIpV4;
        *rss_type = l4 == ETH_L4_HDR_PROTO_TCP ? 4 : 1;
    } else if (ip6) {
        t = l4 == ETH_L4_HDR_PROTO_TCP ? NetPktRssIpV6Tcp : NetPktRssIpV6;
        *rss_type = l4 == ETH_L4_HDR_PROTO_TCP ? 5 : 2;
    } else {
        return false;
    }
    /* the driver writes the key reversed, one big-endian word per address */
    for (int a = 0; a < 10; a++) {
        stl_be_p(&key[(9 - a) * 4], s->rss_key[a]);
    }
    *hash = net_rx_pkt_calc_rss_hash(s->rx_pkt, t, key);
    return true;
}

/* The ring a frame goes to, or -1 when the filters drop it. */
static int aq_rx_pick_ring(AQC107State *s, const uint8_t *l2, uint32_t *hash, uint32_t *rss_type)
{
    uint32_t ctl1 = rd(s, R_RSS_CTL1);
    bool rss = aq_rss_hash(s, hash, rss_type);
    unsigned bits, entry;

    if (s->aq2 && (rd(s, R_RPF_NEW_CTRL) & (1u << 11))) {
        uint32_t act = aq2_art_lookup(s, aq2_rx_tag(s, l2));
        uint32_t idx = (act >> 2) & 0x1f;

        if (act) {
            switch ((act >> 8) & 7) {
            case 0:
                return -1;                      /* drop */
            case 1:
                if (act & A2_ACT_RSS) {         /* traffic class: its queue from the AQ2 redirection table */
                    unsigned i = rss ? (*hash & 63) : 0;

                    return (rd(s, R_A2_RSS_REDIR(idx, i)) >> (5 * (idx & 3))) & 0x1f;
                }
                return idx;                     /* queue */
            default:
                break;                          /* unknown action: the AQ1 filters decide */
            }
        }
    }
    if (!aq_rx_accept(s, l2)) {
        return -1;
    }
    if (!rss) {
        return 0;
    }
    bits = ctl1 & 0xf;
    if (bits > 3) {
        bits = 3;
    }
    {
        unsigned i = *hash & 63, bit = i * 3;
        uint32_t w = s->rss_redir[bit / 16] | ((uint32_t)s->rss_redir[(bit / 16 + 1) & 15] << 16);

        entry = (w >> (bit % 16)) & 7;
    }
    return entry & ((1u << bits) - 1);
}

static uint32_t aq_rx_free(AQC107State *s, int r, uint32_t size)
{
    uint32_t head = rd(s, R_RX_HEAD(r)) & RING_PTR_MASK;
    uint32_t tail = rd(s, R_RX_TAIL(r)) & RING_PTR_MASK;

    if (head >= size || tail >= size) {
        return 0;
    }
    return (tail + size - head) % size;
}

static bool aqc107_can_receive(NetClientState *nc)
{
    AQC107State *s = qemu_get_nic_opaque(nc);

    return s->link_up && (rd(s, R_RPB_RX) & 1) && aq_bus_master(s);
}

static ssize_t aqc107_receive_iov(NetClientState *nc, const struct iovec *iov, int iovcnt)
{
    AQC107State *s = qemu_get_nic_opaque(nc);
    PCIDevice *d = PCI_DEVICE(s);
    size_t orig = iov_size(iov, iovcnt), size = orig;
    uint8_t minbuf[ETH_ZLEN];
    struct iovec miniov;
    uint8_t l2[ETH_HLEN + 4];
    uint32_t hash, rss_type, ctl, rsize, bufsz, need, head, type = 0, status = 0;
    uint16_t vlan = 0;
    bool ip4, ip6, strip;
    EthL4HdrProto l4;
    int r;
    uint64_t base;
    struct iovec *piov;
    size_t plen, done = 0, piov_off = 0;
    int t;

    if (!aqc107_can_receive(nc)) {
        return -1;
    }
    if (size < ETH_ZLEN) {
        iov_to_buf(iov, iovcnt, 0, minbuf, size);
        memset(minbuf + size, 0, ETH_ZLEN - size);
        miniov.iov_base = minbuf;
        miniov.iov_len = size = ETH_ZLEN;
        iov = &miniov;
        iovcnt = 1;
    }
    iov_to_buf(iov, iovcnt, 0, l2, sizeof(l2));
    t = aq_stat_type(l2);

    net_rx_pkt_unset_vhdr(s->rx_pkt);
    net_rx_pkt_set_packet_type(s->rx_pkt, get_eth_packet_type(PKT_GET_ETH_HDR(l2)));
    net_rx_pkt_set_protocols(s->rx_pkt, iov, iovcnt, 0);
    r = aq_rx_pick_ring(s, l2, &hash, &rss_type);
    if (r < 0) {
        trace_aqc107_rx_filtered(l2[0], l2[1], l2[2], l2[3], l2[4], l2[5]);
        return orig;
    }
    ctl = rd(s, R_RX_CTL(r));
    rsize = ctl & RING_LEN_MASK;
    if (!(ctl & RING_EN) || !rsize) {
        trace_aqc107_rx_drop(r, "ring disabled");
        s->rx_drops++;
        return orig;
    }
    strip = ctl & RX_CTL_VLAN_STRIP;
    net_rx_pkt_attach_iovec_ex(s->rx_pkt, iov, iovcnt, 0, strip ? 0 : -1,
                               rd(s, R_RPF_VLAN_TPID) & 0xffff, rd(s, R_RPF_VLAN_TPID) >> 16);
    plen = net_rx_pkt_get_total_len(s->rx_pkt);
    if (plen > AQ_MAX_FRAME) {
        trace_aqc107_rx_drop(r, "too long");
        s->rx_drops++;
        return orig;
    }
    bufsz = (rd(s, R_RX_BUFSZ(r)) & 0x1f) * 1024;
    if (!bufsz) {
        bufsz = 2048;
    }
    need = DIV_ROUND_UP(plen, bufsz);
    if (aq_rx_free(s, r, rsize) < need) {
        trace_aqc107_rx_blocked(r, rd(s, R_RX_HEAD(r)), rd(s, R_RX_TAIL(r)));
        s->rx_blocked = true;
        return 0;
    }

    /* descriptor write-back fields */
    net_rx_pkt_get_protocols(s->rx_pkt, &ip4, &ip6, &l4);
    type = rss_type;
    if (ip4) {
        type |= 0u << 4;
    } else if (ip6) {
        type |= 1u << 4;
    } else {
        type |= 3u << 4;
    }
    switch (l4) {
    case ETH_L4_HDR_PROTO_TCP:
        type |= 0u << 6;
        break;
    case ETH_L4_HDR_PROTO_UDP:
        type |= 1u << 6;
        break;
    case ETH_L4_HDR_PROTO_SCTP:
        type |= 2u << 6;
        break;
    default:
        type |= 3u << 6;
        break;
    }
    if (net_rx_pkt_is_vlan_stripped(s->rx_pkt)) {
        type |= RXWB_TYPE_VLAN;
        vlan = net_rx_pkt_get_vlan_tag(s->rx_pkt);
    }
    if (ip4 && (rd(s, R_RPO_HWCSUM) & 2)) {
        bool ok;

        if (net_rx_pkt_validate_l3_csum(s->rx_pkt, &ok)) {
            type |= RXWB_TYPE_V4_SUM;
            status |= ok ? 0 : RXWB_V4_SUM_BAD;
        }
    }
    if ((ip4 || ip6) && (l4 == ETH_L4_HDR_PROTO_TCP || l4 == ETH_L4_HDR_PROTO_UDP) &&
        (rd(s, R_RPO_HWCSUM) & 1)) {
        bool ok;

        if (net_rx_pkt_validate_l4_csum(s->rx_pkt, &ok)) {
            type |= RXWB_TYPE_L4_SUM;
            status |= ok ? RXWB_L4_SUM_OK : RXWB_L4_SUM_BAD;
        }
    }

    base = ((uint64_t)rd(s, R_RX_BASE_HI(r)) << 32) | rd(s, R_RX_BASE_LO(r));
    head = rd(s, R_RX_HEAD(r)) & RING_PTR_MASK;
    piov = net_rx_pkt_get_iovec(s->rx_pkt);
    for (uint32_t i = 0; i < need; i++) {
        uint8_t desc[16];
        uint64_t buf;
        size_t chunk = MIN(bufsz, plen - done), copied = 0;

        pci_dma_read(d, base + head * 16, desc, 16);
        buf = ldq_le_p(desc);
        while (copied < chunk) {
            size_t n = MIN(chunk - copied, piov->iov_len - piov_off);

            pci_dma_write(d, buf + copied, (uint8_t *)piov->iov_base + piov_off, n);
            copied += n;
            piov_off += n;
            if (piov_off == piov->iov_len) {
                piov++;
                piov_off = 0;
            }
        }
        done += chunk;
        stl_le_p(desc, type);
        stl_le_p(desc + 4, hash);
        stw_le_p(desc + 8, RXWB_DD | (i == need - 1 ? RXWB_EOP | status : 0));
        stw_le_p(desc + 10, plen);
        stw_le_p(desc + 12, 0);
        stw_le_p(desc + 14, vlan);
        pci_dma_write(d, base + head * 16, desc, 16);
        trace_aqc107_rx_desc(r, head, buf, ldl_le_p(desc), ldl_le_p(desc + 8), ldl_le_p(desc + 12));
        head = (head + 1) % rsize;
    }
    wr(s, R_RX_HEAD(r), (rd(s, R_RX_HEAD(r)) & ~RING_PTR_MASK) | head);
    trace_aqc107_rx(r, plen, type, status);
    s->rx_pkts[t]++;
    s->rx_octs[t] += plen;
    s->rx_dma_pkts++;
    s->rx_dma_octs += plen;
    aq_ring_event(s, r, false);
    return orig;
}

static void aq_rx_kick(AQC107State *s)
{
    if (s->rx_blocked || aqc107_can_receive(qemu_get_queue(s->nic))) {
        s->rx_blocked = false;
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

/* ---- firmware host interface ---- */

static void aq_fw_mif_cmd(AQC107State *s, uint32_t val)
{
    uint32_t addr = rd(s, R_MIF_ADDR);

    if (!(val & 0x8000)) {
        wr(s, R_MIF_CMD, val);
        return;
    }
    if (val & 0x4000) {
        fw_write32(s, addr, rd(s, R_MIF_VAL));
        trace_aqc107_fw_mif_write(addr, rd(s, R_MIF_VAL));
    } else {
        wr(s, R_MIF_VAL, fw_read32(s, addr));
        trace_aqc107_fw_mif_read(addr, rd(s, R_MIF_VAL));
    }
    wr(s, R_MIF_ADDR, addr + 4);
    wr(s, R_MIF_CMD, val & ~(0x8000u | 0x100u));
}

/* uP force interrupt: the firmware takes the B1 mailbox write left in 0x328/0x32c. */
static void aq_fw_force_intr(AQC107State *s)
{
    uint32_t a = rd(s, R_MBOXW_ADDR), area = a & 0xf0000000u, off = a & 0xffff;
    uint32_t base;

    if (area == FW_AREA_CONFIG) {
        base = FW_RAM_BASE + FW_RPC_OFF;
    } else if (area == FW_AREA_SETTINGS) {
        base = FW_RAM_BASE + FW_SETTINGS_OFF;
    } else {
        return;
    }
    fw_write32(s, base + off, rd(s, R_MBOXW_DATA));
    trace_aqc107_fw_mbox_write(area, off, rd(s, R_MBOXW_DATA));
    wr(s, R_MBOXW_ADDR, a & 0x0fffffffu);
}

static void aq_fw_control2(AQC107State *s, uint32_t val)
{
    uint32_t old = rd(s, R_FW2X_CONTROL2);

    wr(s, R_FW2X_CONTROL2, val);
    if ((old ^ val) & FW2X_CTRL2_STATISTICS) {
        fw_update_mbox_stats(s);
    }
    trace_aqc107_fw_control2(old, val);
    /* every request bit is acknowledged by mirroring it; pause/EEE state follows what was asked */
    wr(s, R_FW2X_STATE2, val);
    aq_fw_link_update(s);
}

/* ---- MMIO ---- */

static uint64_t aqc107_read(void *opaque, hwaddr addr, unsigned size)
{
    AQC107State *s = opaque;
    hwaddr a = addr & ~3;
    uint32_t v;

    switch (a) {
    case R_ISR:
        v = s->isr;
        break;
    case R_IMSR:
    case R_IMCR:
        v = s->imr;
        break;
    case R_IAMR:
        v = s->iamr;
        break;
    case R_GLB_CPU_SEM(0) ... R_GLB_CPU_SEM(15): {
        unsigned i = (a - R_GLB_CPU_SEM(0)) / 4;

        /* reading a free semaphore takes it and returns 1 */
        v = !(s->sem_taken & (1u << i));
        s->sem_taken |= 1u << i;
        break;
    }
    case R_RX_DESC_CACHE_DONE:
        v = 1;
        break;
    case R_TS_DATA:
        v = (rd(s, R_TS_CTL) & 1) ? 0 : (0xc0000000u | 0x6a0);
        break;
    case R_RX_DMA_GOOD_PKT:
        v = s->rx_dma_pkts;
        break;
    case R_RX_DMA_GOOD_PKT + 4:
        v = s->rx_dma_pkts >> 32;
        break;
    case R_RX_DMA_GOOD_OCT:
        v = s->rx_dma_octs;
        break;
    case R_RX_DMA_GOOD_OCT + 4:
        v = s->rx_dma_octs >> 32;
        break;
    case R_RX_DMA_DROP:
        v = s->rx_drops;
        break;
    case R_TX_DMA_GOOD_PKT:
        v = s->tx_dma_pkts;
        break;
    case R_TX_DMA_GOOD_PKT + 4:
        v = s->tx_dma_pkts >> 32;
        break;
    case R_TX_DMA_GOOD_OCT:
        v = s->tx_dma_octs;
        break;
    case R_TX_DMA_GOOD_OCT + 4:
        v = s->tx_dma_octs >> 32;
        break;
    default:
        if (s->aq2 && a >= A2_OUT + A2_OUT_STATS && a < A2_OUT + A2_OUT_STATS + A2_OUT_STATS_SIZE) {
            v = a2_stat_word(s, a - (A2_OUT + A2_OUT_STATS));
            break;
        }
        v = rd(s, a);
        break;
    }
    v >>= (addr & 3) * 8;
    if (size < 4) {
        v &= (1u << (size * 8)) - 1;
    }
    trace_aqc107_mmio_read(addr, size, v);
    return v;
}

static void aqc107_write(void *opaque, hwaddr addr, uint64_t val64, unsigned size)
{
    AQC107State *s = opaque;
    hwaddr a = addr & ~3;
    uint32_t val = val64;

    trace_aqc107_mmio_write(addr, size, val);
    if (size < 4) {
        unsigned sh = (addr & 3) * 8;
        uint32_t mask = ((1u << (size * 8)) - 1) << sh;

        val = (rd(s, a) & ~mask) | ((val << sh) & mask);
    }

    if (s->aq2) {
        switch (a) {
        case R_A2_HOST_FINISHED:
            if (val & 1) {
                a2_fw_host_finished(s);
            }
            return;
        case R_A2_MCP_FINISHED:
        case R_A2_HOST_REQ_INT:
        case R_A2_FPGA_VER:
            trace_aqc107_ro_write(a, val);
            return;
        case R_A2_HOST_REQ_SET:
            wr(s, R_A2_HOST_REQ_INT, rd(s, R_A2_HOST_REQ_INT) | val);
            return;
        case R_A2_HOST_REQ_CLR:
            wr(s, R_A2_HOST_REQ_INT, rd(s, R_A2_HOST_REQ_INT) & ~val);
            return;
        case R_A2_MIF_BOOT:
            /* only the reboot request is acted on; the boot status bits belong to the firmware */
            if (val & A2_BOOT_REBOOT) {
                a2_fw_reboot(s, val);
            }
            return;
        default:
            if (a >= A2_OUT && a < A2_OUT + A2_BUF_SIZE) {
                trace_aqc107_ro_write(a, val);
                return;
            }
            break;
        }
    }

    switch (a) {
    case R_GLB_SOFT_RES:
        wr(s, a, val & ~0x8000u);
        if (val & 0x8000u) {
            aq_soft_reset(s);
        }
        return;
    case R_FW_VERSION:
    case R_MIF_ID:
    case R_RPC_ADDR:
    case R_MBOX_ADDR:
    case R_EFUSE_ADDR:
    case R_FW2X_STATE:
    case R_FW2X_STATE2:
    case R_FW3X_EXT_STATE:
    case R_RPC_STATE:
    case R_DAISY_CHAIN:
    case R_RX_DESC_CACHE_DONE:
        trace_aqc107_ro_write(a, val);
        return;
    case R_MIF_CMD:
        aq_fw_mif_cmd(s, val);
        return;
    case R_GLB_CTL2:
        wr(s, a, val & ~2u);
        if (val & 2u) {
            aq_fw_force_intr(s);
        }
        trace_aqc107_fw_ctl2(val);
        return;
    case R_GLB_CPU_SEM(0) ... R_GLB_CPU_SEM(15):
        if (val & 1) {
            s->sem_taken &= ~(1u << ((a - R_GLB_CPU_SEM(0)) / 4));
        }
        return;
    case R_BOOT_EXIT_CODE:
        wr(s, a, val);
        return;
    case R_RPC_CONTROL:
        wr(s, a, val);
        /* the firmware answers every RPC at once, with no response payload */
        wr(s, R_RPC_STATE, val & 0xffff);
        trace_aqc107_fw_rpc(val & 0xffff, val >> 16, fw_read32(s, FW_RAM_BASE + FW_RPC_OFF));
        return;
    case R_FW2X_CONTROL:
        wr(s, a, val);
        trace_aqc107_fw_control(val);
        aq_fw_link_update(s);
        return;
    case R_FW2X_CONTROL2:
        aq_fw_control2(s, val);
        return;
    case R_FW3X_EXT_CONTROL:
        wr(s, a, val);
        wr(s, R_FW3X_EXT_STATE, val);
        return;
    case R_MSM_CTL:
        /* MAC statistics are reported through the mailbox; the indirect window reads 0 and never stays busy */
        if (val & (1u << 9)) {
            wr(s, R_MSM_RD_DATA, 0);
        }
        wr(s, a, val & ~((1u << 8) | (1u << 9) | (1u << 12)));
        return;
    case R_MDIO_CMD:
        wr(s, a, val & ~0x80000000u);
        return;
    case R_ISR:
    case R_ISCR:
        s->isr &= ~val;
        s->amask &= ~val;
        aq_update_irq(s);
        return;
    case R_IMSR:
        s->imr |= val;
        s->amask &= ~val;
        aq_update_irq(s);
        return;
    case R_IMCR:
        s->imr &= ~val;
        aq_update_irq(s);
        return;
    case R_IAMR:
        s->iamr = val;
        return;
    case R_INTR_CTRL:
        if (val & 0x80000000u) {
            /* interrupt block reset: self-clearing */
            uint32_t keep = val & ~0x80000000u;

            aq_reset_itr(s);
            wr(s, a, keep);
            trace_aqc107_irq_reset(keep);
            return;
        }
        wr(s, a, val);
        aq_update_irq(s);
        return;
    case R_RSS_KEY_ADDR:
        if (val & (1u << 5)) {
            s->rss_key[(val & 0x1f) % 10] = rd(s, R_RSS_KEY_DATA);
            val &= ~(1u << 5);
        }
        wr(s, a, val);
        return;
    case R_RSS_REDIR_ADDR:
        if (val & (1u << 4)) {
            s->rss_redir[val & 0xf] = rd(s, R_RSS_REDIR_DATA) & 0xffff;
            val &= ~(1u << 4);
        }
        wr(s, a, val);
        return;
    case R_RPB_RX:
        wr(s, a, val);
        aq_rx_kick(s);
        return;
    case R_TPB_TX:
        wr(s, a, val);
        s->tx_kick = ~0u;
        qemu_bh_schedule(s->tx_bh);
        return;
    default:
        break;
    }

    if (a >= R_RX_BASE_LO(0) && a < R_RX_BASE_LO(AQ_RINGS)) {
        int r = (a - R_RX_BASE_LO(0)) / 0x20;

        switch (a - R_RX_BASE_LO(r)) {
        case 0x0c:                  /* head: read-only */
            trace_aqc107_ro_write(a, val);
            return;
        case 0x08:
            if (val & RX_CTL_RESET) {
                wr(s, R_RX_HEAD(r), 0);
                val &= ~RX_CTL_RESET;
            }
            if ((val ^ rd(s, a)) & RING_EN) {
                trace_aqc107_ring(r, false, !!(val & RING_EN), val & RING_LEN_MASK);
            }
            wr(s, a, val);
            aq_rx_kick(s);
            return;
        case 0x10:
            wr(s, a, val);
            aq_rx_kick(s);
            return;
        }
        wr(s, a, val);
        return;
    }
    if (a >= R_TX_BASE_LO(0) && a < R_TX_BASE_LO(AQ_RINGS)) {
        int r = (a - R_TX_BASE_LO(0)) / 0x40;

        switch (a - R_TX_BASE_LO(r)) {
        case 0x0c:
            trace_aqc107_ro_write(a, val);
            return;
        case 0x08:
            if (val & TX_CTL_RESET) {
                wr(s, R_TX_HEAD(r), 0);
                net_tx_pkt_reset(s->tx_pkt, net_tx_pkt_unmap_frag_pci, PCI_DEVICE(s));
                val &= ~TX_CTL_RESET;
            }
            if ((val ^ rd(s, a)) & RING_EN) {
                trace_aqc107_ring(r, true, !!(val & RING_EN), val & RING_LEN_MASK);
                if (val & RING_EN) {
                    wr(s, a, val);
                    aq_tx_head_wb(s, r);
                }
            }
            wr(s, a, val);
            aq_tx_kick(s, r);
            return;
        case 0x10:
            wr(s, a, val);
            aq_tx_kick(s, r);
            return;
        }
        wr(s, a, val);
        return;
    }
    wr(s, a, val);
}

static const MemoryRegionOps aqc107_mmio_ops = {
    .read = aqc107_read,
    .write = aqc107_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t aqc107_bar4_read(void *opaque, hwaddr addr, unsigned size)
{
    trace_aqc107_bar4(addr, size, 0, false);
    return 0;
}

static void aqc107_bar4_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    trace_aqc107_bar4(addr, size, val, true);
}

static const MemoryRegionOps aqc107_bar4_ops = {
    .read = aqc107_bar4_read,
    .write = aqc107_bar4_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 8 },
};

/* ---- timers ---- */

static void aqc107_mod_cb(void *opaque)
{
    AQC107State *s = opaque;

    /* one callback serves all ring timers: fire every expired one */
    for (int r = 0; r < AQ_RINGS; r++) {
        if (s->rx_mod[r].first >= 0 && !timer_pending(s->rx_mod[r].timer)) {
            aq_mod_fire(s, r, false);
        }
        if (s->tx_mod[r].first >= 0 && !timer_pending(s->tx_mod[r].timer)) {
            aq_mod_fire(s, r, true);
        }
    }
}

/* ---- device ---- */

static NetClientInfo aqc107_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = aqc107_can_receive,
    .receive_iov = aqc107_receive_iov,
    .link_status_changed = aqc107_set_link_status,
};

static void aqc107_realize(PCIDevice *pdev, Error **errp)
{
    AQC107State *s = AQC107(pdev);
    DeviceState *dev = DEVICE(pdev);

    pdev->config[PCI_CACHE_LINE_SIZE] = 0x10;
    pdev->config[PCI_INTERRUPT_PIN] = 1;

    /*
     * Atlantic 2 ids end in 0xc0 (AQC113 0x04c0, AQC113C 0x14c0, AQC113CA 0x34c0, AQC113CS 0x94c0, AQC114CS 0x93c0,
     * AQC115C 0x12c0, AQC116C 0x11c0, the development id 0x00c0). The subsystem id defaults to 1d6a:0001 on the
     * AQ1 and to the device id on the AQ2: Apple's AQC107 personality matches "pci1d6a,1", so an AQ2 that kept it
     * would match Apple's AQC107 class as well as its AQC113 one.
     */
    s->aq2 = (s->device_id & 0xff) == 0xc0;
    pci_set_word(pdev->config + PCI_DEVICE_ID, s->device_id);
    pci_set_word(pdev->config + PCI_SUBSYSTEM_ID, s->subsys_id ? s->subsys_id : s->aq2 ? s->device_id : 0x0001);
    if (s->aq2) {
        pdev->config[PCI_REVISION_ID] = 0x03;
    }
    if (!s->fw_version) {
        s->fw_version = s->aq2 ? 0x0103001f : 0x03010079;   /* A2 FW 1.3.31, FW 3.1.121 */
    }
    switch (s->device_id) {
    case 0x93c0:                                            /* AQC114CS */
    case 0x08b1: case 0x88b1: case 0xd108: case 0x11b1: case 0x91b1:
        s->chip_rates = FW2X_RATE_10M | FW2X_RATE_100M | FW2X_RATE_1G | FW2X_RATE_2G5 | FW2X_RATE_5G;
        break;
    case 0x12c0:                                            /* AQC115C */
    case 0x09b1: case 0x89b1: case 0xd109: case 0x12b1: case 0x92b1:
        s->chip_rates = FW2X_RATE_10M | FW2X_RATE_100M | FW2X_RATE_1G | FW2X_RATE_2G5;
        break;
    case 0x11c0:                                            /* AQC116C */
        s->chip_rates = FW2X_RATE_10M | FW2X_RATE_100M | FW2X_RATE_1G;
        break;
    default:
        s->chip_rates = FW2X_RATE_10M | FW2X_RATE_MASK;
        break;
    }

    memory_region_init_io(&s->mmio, OBJECT(s), &aqc107_mmio_ops, s, "aqc107-mmio",
                          s->aq2 ? AQ2_MMIO_SIZE : AQ1_MMIO_SIZE);
    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64, &s->mmio);
    memory_region_init(&s->msix, OBJECT(s), "aqc107-msix", AQ_MSIX_BAR_SIZE);
    pci_register_bar(pdev, 2, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64, &s->msix);
    memory_region_init_io(&s->bar4, OBJECT(s), &aqc107_bar4_ops, s, "aqc107-bar4", AQ_BAR4_SIZE);
    pci_register_bar(pdev, 4, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64, &s->bar4);

    if (pcie_endpoint_cap_init(pdev, 0x40) < 0) {
        error_setg(errp, "aqc107: PCIe capability");
        return;
    }
    if (pci_pm_init(pdev, 0x80, errp) < 0) {
        return;
    }
    if (msix_init(pdev, AQ_MSIX_VECS, &s->msix, 2, 0, &s->msix, 2, AQ_MSIX_PBA, 0x90, errp) < 0) {
        return;
    }
    for (int i = 0; i < AQ_MSIX_VECS; i++) {
        msix_vector_use(pdev, i);
    }
    if (msi_init(pdev, 0xa0, 1, true, false, errp) < 0) {
        return;
    }
    if (pcie_aer_init(pdev, PCI_ERR_VER, 0x100, PCI_ERR_SIZEOF, errp) < 0) {
        return;
    }
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    {
        const uint8_t *m = s->conf.macaddr.a;

        pcie_dev_ser_num_init(pdev, 0x150, ((uint64_t)m[0] << 56) | ((uint64_t)m[1] << 48) |
                              ((uint64_t)m[2] << 40) | (0xfffeull << 24) | ((uint64_t)m[3] << 16) |
                              ((uint64_t)m[4] << 8) | m[5]);
    }
    s->nic = qemu_new_nic(&aqc107_net_info, &s->conf, object_get_typename(OBJECT(s)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);

    s->link_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, aq_link_timer, s);
    s->tx_bh = qemu_bh_new_guarded(aq_tx_bh, s, &dev->mem_reentrancy_guard);
    for (int r = 0; r < AQ_RINGS; r++) {
        s->rx_mod[r].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, aqc107_mod_cb, s);
        s->rx_mod[r].first = -1;
        s->tx_mod[r].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, aqc107_mod_cb, s);
        s->tx_mod[r].first = -1;
    }
    net_tx_pkt_init(&s->tx_pkt, AQ_MAX_FRAGS);
    net_rx_pkt_init(&s->rx_pkt);
}

static void aqc107_exit(PCIDevice *pdev)
{
    AQC107State *s = AQC107(pdev);

    timer_free(s->link_timer);
    qemu_bh_delete(s->tx_bh);
    for (int r = 0; r < AQ_RINGS; r++) {
        timer_free(s->rx_mod[r].timer);
        timer_free(s->tx_mod[r].timer);
    }
    net_tx_pkt_reset(s->tx_pkt, net_tx_pkt_unmap_frag_pci, pdev);
    net_tx_pkt_uninit(s->tx_pkt);
    net_rx_pkt_uninit(s->rx_pkt);
    qemu_del_nic(s->nic);
    msix_unuse_all_vectors(pdev);
    msix_uninit(pdev, &s->msix, &s->msix);
    msi_uninit(pdev);
    pcie_aer_exit(pdev);
    pcie_cap_exit(pdev);
}

static void aqc107_reset_hold(Object *obj, ResetType type)
{
    aqc107_reset(AQC107(obj));
}

static void aqc107_write_config(PCIDevice *pdev, uint32_t addr, uint32_t val, int len)
{
    AQC107State *s = AQC107(pdev);

    pci_default_write_config(pdev, addr, val, len);
    msix_write_config(pdev, addr, val, len);
    if (range_covers_byte(addr, len, PCI_COMMAND) && (pdev->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        aq_rx_kick(s);
    }
}

static const VMStateDescription vmstate_aq_mod = {
    .name = "aqc107-mod",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, AQModTimer),
        VMSTATE_INT64(first, AQModTimer),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_aq_txctx = {
    .name = "aqc107-txctx",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctl, AQTxCtx),
        VMSTATE_UINT32(len2, AQTxCtx),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_aqc107 = {
    .name = "aqc107",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, AQC107State),
        VMSTATE_MSIX(parent_obj, AQC107State),
        VMSTATE_UINT32_ARRAY(regs, AQC107State, AQ_REGS_SIZE / 4),
        VMSTATE_UINT8_ARRAY(fwram, AQC107State, FW_RAM_SIZE),
        VMSTATE_UINT32(sem_taken, AQC107State),
        VMSTATE_UINT32_ARRAY(rss_key, AQC107State, 10),
        VMSTATE_UINT16_ARRAY(rss_redir, AQC107State, 16),
        VMSTATE_UINT32(isr, AQC107State),
        VMSTATE_UINT32(imr, AQC107State),
        VMSTATE_UINT32(iamr, AQC107State),
        VMSTATE_UINT32(amask, AQC107State),
        VMSTATE_UINT32(pending, AQC107State),
        VMSTATE_BOOL(intx_level, AQC107State),
        VMSTATE_BOOL(link_up, AQC107State),
        VMSTATE_UINT32(link_rate, AQC107State),
        VMSTATE_UINT32(link_target, AQC107State),
        VMSTATE_TIMER_PTR(link_timer, AQC107State),
        VMSTATE_STRUCT_2DARRAY(txctx, AQC107State, AQ_RINGS, 2, 1, vmstate_aq_txctx, AQTxCtx),
        VMSTATE_STRUCT_ARRAY(rx_mod, AQC107State, AQ_RINGS, 1, vmstate_aq_mod, AQModTimer),
        VMSTATE_STRUCT_ARRAY(tx_mod, AQC107State, AQ_RINGS, 1, vmstate_aq_mod, AQModTimer),
        VMSTATE_BOOL(rx_blocked, AQC107State),
        VMSTATE_UINT64_ARRAY(rx_pkts, AQC107State, STAT_N),
        VMSTATE_UINT64_ARRAY(rx_octs, AQC107State, STAT_N),
        VMSTATE_UINT64_ARRAY(tx_pkts, AQC107State, STAT_N),
        VMSTATE_UINT64_ARRAY(tx_octs, AQC107State, STAT_N),
        VMSTATE_UINT32(a2_link_ctl, AQC107State),
        VMSTATE_UINT32(a2_link_opt, AQC107State),
        VMSTATE_UINT32(a2_tid, AQC107State),
        VMSTATE_UINT32(a2_loops, AQC107State),
        VMSTATE_UINT64(rx_dma_pkts, AQC107State),
        VMSTATE_UINT64(rx_dma_octs, AQC107State),
        VMSTATE_UINT64(tx_dma_pkts, AQC107State),
        VMSTATE_UINT64(tx_dma_octs, AQC107State),
        VMSTATE_UINT32(rx_drops, AQC107State),
        VMSTATE_UINT32(mbox_tid, AQC107State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property aqc107_properties[] = {
    DEFINE_NIC_PROPERTIES(AQC107State, conf),
    /* 0x07b1 AQC107; an id ending in 0xc0 makes it an Atlantic 2 (AQC113 family) */
    DEFINE_PROP_UINT16("device-id", AQC107State, device_id, 0x07b1),
    /* 0: 0x0001 on the AQ1, the device id on the AQ2 */
    DEFINE_PROP_UINT16("subsystem-id", AQC107State, subsys_id, 0),
    /* major << 24 | minor << 16 | build; 0: FW 3.1.121 on the AQ1, A2 FW 1.3.31 on the AQ2 */
    DEFINE_PROP_UINT32("fw-version", AQC107State, fw_version, 0),
    /* MIF ID low nibble: 0xa = B1 (production AQC107), 0x2 = B0 */
    DEFINE_PROP_UINT32("mif-id", AQC107State, mif_id, 0x0000000a),
    /* link partner speed in Mb/s: 10000, 5000, 2500, 1000, 100 or 10 (10 on the AQ2 only) */
    DEFINE_PROP_UINT32("speed", AQC107State, speed, 10000),
    DEFINE_PROP_UINT32("link-delay-ms", AQC107State, link_delay_ms, 100),
    /* boot through the ROM loader (boot exit code 0xabba) instead of the flash loader */
    DEFINE_PROP_BOOL("rbl", AQC107State, rbl, false),
};

static void aqc107_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->realize = aqc107_realize;
    k->exit = aqc107_exit;
    k->config_write = aqc107_write_config;
    k->vendor_id = 0x1d6a;
    k->device_id = 0x07b1;
    k->revision = 0x02;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    k->subsystem_vendor_id = 0x1d6a;
    k->subsystem_id = 0x0001;
    rc->phases.hold = aqc107_reset_hold;
    dc->desc = "Aquantia AQC107 10GBASE-T (Atlantic B1, FW 3.x interface; AQ2 with device-id=0x..c0)";
    dc->vmsd = &vmstate_aqc107;
    device_class_set_props(dc, aqc107_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static void aqc107_instance_init(Object *obj)
{
    AQC107State *s = AQC107(obj);

    device_add_bootindex_property(obj, &s->conf.bootindex, "bootindex", "/ethernet-phy@0", DEVICE(obj));
}

static const TypeInfo aqc107_info = {
    .name = TYPE_AQC107,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(AQC107State),
    .class_init = aqc107_class_init,
    .instance_init = aqc107_instance_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { }
    },
};

/* "aqc113": the same device with an AQC113 id by default (device-id still selects the other AQ2 parts) */
#define TYPE_AQC113 "aqc113"

static void aqc113_instance_init(Object *obj)
{
    AQC107(obj)->device_id = 0x04c0;
}

static void aqc113_class_init(ObjectClass *klass, const void *data)
{
    DEVICE_CLASS(klass)->desc = "Aquantia AQC113 10GBASE-T (Atlantic 2, A2 firmware interface)";
}

static const TypeInfo aqc113_info = {
    .name = TYPE_AQC113,
    .parent = TYPE_AQC107,
    .class_init = aqc113_class_init,
    .instance_init = aqc113_instance_init,
};

static void aqc107_register_types(void)
{
    type_register_static(&aqc107_info);
    type_register_static(&aqc113_info);
}

type_init(aqc107_register_types)
