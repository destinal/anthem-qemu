/*
 * QEMU Broadcom BCM57766 / BCM57765 / BCM57762 PCI Express gigabit Ethernet
 *
 * Copyright (c) 2026 The Anthem authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Written from what the Linux tg3 and OpenBSD bge(4) drivers do with the
 * BCM5776x ("57765 class") Tigon3 parts, so that those drivers and Apple's
 * AppleBCM5701Ethernet (tested only as a black box) can run on it.
 *
 * What is modelled (MODEL-bcm57766.md has the long version):
 *  - PCI 14e4:1686 (BCM57766 A1, chip id 0x57766001) by default; the
 *    "device-id" property gives 0x1682 (BCM57762) or 0x16b4 (BCM57765),
 *    both chip id 0x57785100 (57765 B0).  The chip id is read from the
 *    "gen 1.5" product id register at config 0xfc, as on the real parts;
 *  - BAR0 (64-bit, 64 KiB): registers 0x0000-0x7fff, with config space
 *    shadowed at 0x00-0xff and the low-priority mailboxes at 0x5800 aliased
 *    to the high-priority ones at 0x200; 0x8000-0xffff is the NIC SRAM
 *    window (base in config 0x7c).  Indirect register (0x78/0x80) and
 *    memory (0x7c/0x84) access through config space;
 *  - 128 KiB of NIC SRAM, and a "bootcode" that, after every core reset,
 *    answers the firmware mailbox handshake (0xb50), fills the NIC SRAM
 *    data area (0xb54..: signature, config, PHY id) and the MAC address
 *    mailbox (0xc14), and loads MAC_ADDR_0 from NVRAM;
 *  - a 256 KiB SPI flash (ST M45PE20) behind the NVRAM interface (and the
 *    old serial-EEPROM interface), holding a legacy-format image with valid
 *    CRCs, the MAC address at 0x7c, VPD at 0x100 and a bootcode version;
 *  - the internal BCM57765 gigabit PHY at MDIO address 1 (MI_COM), with the
 *    Broadcom shadow registers (aux control, misc shadow, DSP, clause-45
 *    MMD through regs 13/14) kept as storage, auto-negotiation that links at
 *    1000/full after "link-delay-ms", link change through MAC_STATUS /
 *    MAC_EVENT and the PHY interrupt registers;
 *  - one host send ring (RCB at SRAM 0x100), the standard receive producer
 *    ring (RCB at 0x2450) and receive return ring 0 (RCB at SRAM 0x200),
 *    the producer/consumer mailboxes, the 32/64/80-byte status block with
 *    tagged status, host coalescing (ticks and frame counts), one MSI vector
 *    with one-shot mode, INTx, the interrupt mailbox;
 *  - non-frame byte/word swap settings in GRC_MODE for descriptors and the
 *    status block;
 *  - TX: TCP/UDP checksum (IPv4 and IPv6), IPv4 header checksum, TSO (IPv4
 *    and IPv6) and VLAN tag insertion; RX: perfect (4 + 12 extended), hash
 *    and promiscuous filters, IP/TCP/UDP checksum results, VLAN stripping,
 *    the 4-byte FCS included in the length as the hardware does;
 *  - the clear-on-read MAC statistics registers (0x800-0x8ff).
 * Not modelled: jumbo and mini rings, more than one send/return ring, RSS,
 * MSI-X, the RX/TX CPUs (their registers are plain storage), APE/ASF, WoL,
 * PTP, the internal DMA test engines, loopback data paths.
 */

#include "qemu/osdep.h"
#include <zlib.h> /* for crc32 */
#include "qemu/units.h"
#include "qemu/range.h"
#include "qapi/error.h"
#include "hw/net/mii.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "hw/pci/pcie.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/dma.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "net/net.h"
#include "net/eth.h"
#include "net/checksum.h"
#include "system/system.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_BCM57766 "bcm57766"
OBJECT_DECLARE_SIMPLE_TYPE(BCM57766State, BCM57766)

#define BGE_MMIO_SIZE           0x10000
#define BGE_REGS_SIZE           0x8000
#define BGE_SRAM_SIZE           0x20000
#define BGE_SCRATCH_BASE        0x30000
#define BGE_SCRATCH_SIZE        0x10000
#define BGE_NVRAM_SIZE          (256 * KiB)
#define BGE_TXBUF_SIZE          (128 * KiB)
#define BGE_MAX_FRAME           9216    /* largest frame handled, VLAN and jumbo included */
#define PCI_VENDOR_ID_BROADCOM  0x14e4
#define BGE_BOOTCODE_NS         (5 * SCALE_MS)  /* bootcode run time after a core reset */

/* Broadcom-specific PCI configuration registers */
#define BGE_PCI_MISC_CTL        0x68
#define  MISC_CTL_CLEAR_INT      0x00000001
#define  MISC_CTL_MASK_INT       0x00000002
#define  MISC_CTL_BYTE_SWAP      0x00000004
#define  MISC_CTL_WORD_SWAP      0x00000008
#define  MISC_CTL_TAGGED_STATUS  0x00000200
#define BGE_PCI_DMA_RW_CTL      0x6c
#define BGE_PCI_PCISTATE        0x70
#define  PCISTATE_INT_NOT_ACTIVE 0x00000002
#define  PCISTATE_CONV_PCI       0x00000004
#define  PCISTATE_RO_MASK        0x0000001e
#define BGE_PCI_CLKCTL          0x74
#define BGE_PCI_REG_BASE        0x78
#define BGE_PCI_MEMWIN_BASE     0x7c
#define BGE_PCI_REG_DATA        0x80
#define BGE_PCI_MEMWIN_DATA     0x84
#define BGE_PCI_MISC_LOCAL_CTL  0x90
#define BGE_PCI_STD_PROD        0x98
#define BGE_PCI_RET_CONS        0xa0
#define BGE_PCI_GEN2_PRODID     0xf4
#define BGE_PCI_GEN15_PRODID    0xfc

/* Mailboxes (high priority, 64 bit each; the low word is what counts) */
#define MBOX_IRQ0               0x204
#define MBOX_RX_STD_PROD        0x26c
#define MBOX_RX_JUMBO_PROD      0x274
#define MBOX_RX_RET_CONS0       0x284
#define MBOX_TX_HOST_PROD0      0x304
#define MBOX_LP_BASE            0x5800  /* low priority alias of 0x200 */

/* MAC */
#define MAC_MODE                0x400
#define  MAC_MODE_RESET          0x00000001
#define  MAC_MODE_RXSTAT_CLEAR   0x00001000
#define  MAC_MODE_TXSTAT_CLEAR   0x00008000
#define MAC_STATUS              0x404
#define  MAC_STATUS_W1C          0x00c0141f
#define  MAC_STATUS_LNK_CHANGED  0x00001000
#define  MAC_STATUS_MI_COMPLETE  0x00400000
#define  MAC_STATUS_MI_INTR      0x00800000
#define MAC_EVENT               0x408
#define MAC_ADDR0_HI            0x410
#define MAC_MI_COM              0x44c
#define  MI_COM_CMD_WRITE        0x04000000
#define  MI_COM_CMD_READ         0x08000000
#define  MI_COM_READ_FAILED      0x10000000
#define  MI_COM_START_BUSY       0x20000000
#define MAC_MI_STAT             0x450
#define MAC_TX_MODE             0x45c
#define  TX_MODE_RESET           0x00000001
#define  TX_MODE_ENABLE          0x00000002
#define MAC_RX_MODE             0x468
#define  RX_MODE_RESET           0x00000001
#define  RX_MODE_ENABLE          0x00000002
#define  RX_MODE_PROMISC         0x00000100
#define  RX_MODE_KEEP_VLAN       0x00000400
#define MAC_HASH0               0x470
#define MAC_EXTADDR0_HI         0x530
#define MAC_STATS_BASE          0x800
#define MAC_STATS_END           0x900
#define  ST_TX_OCTETS            (0x00 / 4)
#define  ST_TX_UCAST             (0x6c / 4)
#define  ST_TX_MCAST             (0x70 / 4)
#define  ST_TX_BCAST             (0x74 / 4)
#define  ST_RX_OCTETS            (0x80 / 4)
#define  ST_RX_UCAST             (0x8c / 4)
#define  ST_RX_MCAST             (0x90 / 4)
#define  ST_RX_BCAST             (0x94 / 4)
#define  ST_RX_UNDERSIZE         (0xb8 / 4)

/* Receive list placement / BD initiator */
#define RCVLPC_CNT_START        0x2240
#define RCVLPC_CNT_END          0x2260
#define RCV_STD_RCB             0x2450  /* hi, lo, maxlen_flags, nicaddr */
#define  RCB_FLAG_DISABLED       0x00000002

/* Host coalescing */
#define HOSTCC_MODE             0x3c00
#define  HCC_RESET               0x00000001
#define  HCC_ENABLE              0x00000002
#define  HCC_NOW                 0x00000008
#define  HCC_64BYTE              0x00000080
#define  HCC_32BYTE              0x00000100
#define  HCC_VEC_NOW_MASK        0x0003e000
#define HOSTCC_RX_TICKS         0x3c08
#define HOSTCC_TX_TICKS         0x3c0c
#define HOSTCC_RX_FRAMES        0x3c10
#define HOSTCC_TX_FRAMES        0x3c14
#define HOSTCC_RX_FRAMES_INT    0x3c20
#define HOSTCC_TX_FRAMES_INT    0x3c24
#define HOSTCC_SBLK_ADDR        0x3c38

#define RX_CPU_MODE             0x5000
#define  CPU_MODE_HALT           0x00000400
#define CPMU_BASE               0x3600
#define CPMU_END                0x3800
#define CPMU_MUTEX_REQ          0x365c
#define CPMU_MUTEX_GNT          0x3660
#define MEMARB_MODE             0x4000
#define  MEMARB_ENABLE           0x00000002
#define MSGINT_MODE             0x6000
#define  MSGINT_ONE_SHOT_DIS     0x00000020

/* GRC */
#define GRC_MODE                0x6800
#define  GRC_MODE_BSWAP_NONFRM   0x00000002
#define  GRC_MODE_WSWAP_NONFRM   0x00000004
#define  GRC_MODE_BSWAP_DATA     0x00000010
#define  GRC_MODE_WSWAP_DATA     0x00000020
#define GRC_MISC_CFG            0x6804
#define  MISC_CFG_CORE_RESET     0x00000001
#define GRC_LOCAL_CTL           0x6808
#define  LCL_CLEARINT            0x00000002
#define  LCL_SETINT              0x00000004
#define GRC_TIMER               0x680c
#define GRC_RX_CPU_EVENT        0x6810
#define  RX_CPU_DRIVER_EVENT     0x00004000
#define GRC_EEPROM_ADDR         0x6838
#define  EEPROM_READ             0x80000000
#define  EEPROM_COMPLETE         0x40000000
#define  EEPROM_FSM_RESET        0x20000000
#define  EEPROM_START            0x02000000
#define GRC_EEPROM_DATA         0x683c

/* NVRAM */
#define NVRAM_CMD               0x7000
#define  NVCMD_RESET             0x00000001
#define  NVCMD_DONE              0x00000008
#define  NVCMD_GO                0x00000010
#define  NVCMD_WR                0x00000020
#define  NVCMD_ERASE             0x00000040
#define NVRAM_WRDATA            0x7008
#define NVRAM_ADDR              0x700c
#define NVRAM_RDDATA            0x7010
#define NVRAM_CFG1              0x7014
#define  NVCFG1_ST_M45PE20       0x02400002
#define NVRAM_SWARB             0x7020
#define NVRAM_PRESERVE_START    0x7000
#define NVRAM_PRESERVE_END      0x7100
#define PCIE_PRESERVE_START     0x7c00

/* NIC SRAM layout */
#define SRAM_SEND_RCB           0x0100
#define SRAM_RET_RCB            0x0200
#define SRAM_FW_MBOX            0x0b50
#define  FW_MBOX_MAGIC           0x4b657654
#define SRAM_DATA_SIG           0x0b54
#define SRAM_DATA_CFG           0x0b58
#define  DATA_CFG_LED_PHY1       0x00000004
#define  DATA_CFG_COPPER         0x00000010
#define SRAM_DATA_VER           0x0b5c
#define SRAM_DATA_PHY_ID        0x0b74
#define SRAM_ASF_STATUS_MBOX    0x0c00
#define SRAM_MAC_HI_MBOX        0x0c14
#define SRAM_MAC_LO_MBOX        0x0c18

/* Send BD flags */
#define TXD_TCPUDP_CSUM         0x0001
#define TXD_IP_CSUM             0x0002
#define TXD_END                 0x0004
#define TXD_VLAN                0x0040
#define TXD_COAL_NOW            0x0080
#define TXD_CPU_PRE_DMA         0x0100
#define TXD_CPU_POST_DMA        0x0200

/* Return BD flags and errors */
#define RXD_END                 0x0004
#define RXD_VLAN                0x0040
#define RXD_IP_CSUM             0x1000
#define RXD_TCPUDP_CSUM         0x2000
#define RXD_IS_TCP              0x4000
#define RXD_IPV6                0x8000
#define RXD_ERR_IP_CSUM_NOK     0x10000000  /* 5717-style error flag */

/* Status block */
#define SD_UPDATED              0x00000001
#define SD_LINK_CHG             0x00000002

/* PHY */
#define BGE_PHY_ADDR            1
#define PHY_ID1                 0x0362  /* BCM57765 internal GPHY */
#define PHY_ID2                 0x5e40
#define PHY_INT_LINKCHG         0x0002
#define PHY_MMD_ENTRIES         32
#define PHY_DSP_ENTRIES         32

#define R(off)                  (s->regs[(off) >> 2])

typedef struct {
    uint16_t dev;
    uint16_t addr;
    uint16_t val;
    bool used;
} BGEPhyKV;

struct BCM57766State {
    PCIDevice parent_obj;

    NICState *nic;
    NICConf conf;
    MemoryRegion mmio;

    uint16_t device_id;
    uint32_t link_delay_ms;
    uint32_t chipid;

    uint32_t regs[BGE_REGS_SIZE / 4];
    uint8_t *sram;
    uint8_t *scratch;
    uint8_t *nvram;

    /* Broadcom config registers */
    uint32_t misc_ctl;
    uint32_t dma_rw_ctl;
    uint32_t pcistate;
    uint32_t clkctl;
    uint32_t reg_base;
    uint32_t memwin_base;

    /* PHY */
    uint16_t phy[32];
    uint16_t auxctl[8];
    uint8_t auxctl_rdsel;
    uint16_t miscshdw[32];
    uint8_t miscshdw_sel;
    uint16_t dsp_addr;
    BGEPhyKV dsp[PHY_DSP_ENTRIES];
    uint16_t mmd_ctrl;
    uint16_t mmd_addr[32];
    BGEPhyKV mmd[PHY_MMD_ENTRIES];
    bool phy_an_busy;
    bool phy_link;
    QEMUTimer *an_timer;

    /* NVRAM arbitration */
    uint32_t swarb_req;

    /* interrupts and status block */
    uint32_t status_tag;
    bool status_written;
    bool int_asserted;
    bool oneshot_masked;
    bool link_chg_pending;
    uint32_t pend_rx;
    uint32_t pend_tx;
    QEMUTimer *coal_timer;
    QEMUTimer *boot_timer;
    QEMUTimer *fw_timer;

    /* ring state kept by the chip */
    uint32_t tx_cons;
    uint32_t rx_std_cons;
    uint32_t rx_ret_prod;

    uint32_t mstat[(MAC_STATS_END - MAC_STATS_BASE) / 4];
    int64_t timer_base_ns;

    uint8_t *txbuf;
};

/* ------------------------------------------------------------------ */
/* helpers                                                             */

static inline uint32_t sram_ld(BCM57766State *s, uint32_t off)
{
    return ldl_le_p(s->sram + (off & (BGE_SRAM_SIZE - 4)));
}

static inline void sram_st(BCM57766State *s, uint32_t off, uint32_t val)
{
    stl_le_p(s->sram + (off & (BGE_SRAM_SIZE - 4)), val);
}

static inline uint64_t bge_hostaddr(uint32_t hi, uint32_t lo)
{
    return ((uint64_t)hi << 32) | lo;
}

/*
 * Descriptors and the status block are "non-frame data".  Linux and
 * OpenBSD on little-endian hosts set WSWAP_NONFRM only, and then the
 * 32-bit fields are little-endian at their natural offsets; treat that as
 * the identity and derive the other settings from it.
 */
static void bge_nf_read(BCM57766State *s, dma_addr_t addr, uint32_t *w,
                        int nwords)
{
    uint8_t raw[128];
    bool wswap = !(R(GRC_MODE) & GRC_MODE_WSWAP_NONFRM);
    bool bswap = R(GRC_MODE) & GRC_MODE_BSWAP_NONFRM;
    int i;

    assert(nwords * 4 <= sizeof(raw) && !(nwords & 1));
    pci_dma_read(PCI_DEVICE(s), addr, raw, nwords * 4);
    for (i = 0; i < nwords; i++) {
        w[i] = ldl_le_p(raw + ((i * 4) ^ (wswap ? 4 : 0)));
        if (bswap) {
            w[i] = bswap32(w[i]);
        }
    }
}

static void bge_nf_write(BCM57766State *s, dma_addr_t addr,
                         const uint32_t *w, int nwords)
{
    uint8_t raw[128];
    bool wswap = !(R(GRC_MODE) & GRC_MODE_WSWAP_NONFRM);
    bool bswap = R(GRC_MODE) & GRC_MODE_BSWAP_NONFRM;
    int i;

    assert(nwords * 4 <= sizeof(raw) && !(nwords & 1));
    for (i = 0; i < nwords; i++) {
        stl_le_p(raw + ((i * 4) ^ (wswap ? 4 : 0)),
                 bswap ? bswap32(w[i]) : w[i]);
    }
    pci_dma_write(PCI_DEVICE(s), addr, raw, nwords * 4);
}

static bool bge_link_up(BCM57766State *s)
{
    return s->phy_link;
}

/* ------------------------------------------------------------------ */
/* interrupts, host coalescing and the status block                    */

static bool bge_int_masked(BCM57766State *s)
{
    return (R(MBOX_IRQ0) & 0x00ffffff) != 0 || s->oneshot_masked;
}

static void bge_update_intx(BCM57766State *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    bool level = s->int_asserted && !(s->misc_ctl & MISC_CTL_MASK_INT) &&
                 !msi_enabled(d);

    pci_set_irq(d, level);
}

static void bge_signal(BCM57766State *s, bool force)
{
    PCIDevice *d = PCI_DEVICE(s);
    bool masked = bge_int_masked(s);

    trace_bcm57766_irq(msi_enabled(d), masked, s->misc_ctl, force);
    if (masked && !force) {
        return;
    }
    s->int_asserted = true;
    if (msi_enabled(d)) {
        if (!(s->misc_ctl & MISC_CTL_MASK_INT)) {
            msi_notify(d, 0);
            if (!(R(MSGINT_MODE) & MSGINT_ONE_SHOT_DIS)) {
                s->oneshot_masked = true;
            }
        }
    }
    bge_update_intx(s);
}

static void bge_status_update(BCM57766State *s)
{
    uint32_t w[20] = { 0 };
    uint64_t addr = bge_hostaddr(R(HOSTCC_SBLK_ADDR), R(HOSTCC_SBLK_ADDR + 4));
    int nwords;

    timer_del(s->coal_timer);
    if (!(R(HOSTCC_MODE) & HCC_ENABLE) || !addr) {
        return;
    }
    s->status_tag = (s->status_tag + 1) & 0xff;
    w[0] = SD_UPDATED | (s->link_chg_pending ? SD_LINK_CHG : 0);
    w[1] = s->status_tag;
    w[2] = s->rx_std_cons << 16;
    w[4] = (s->tx_cons << 16) | s->rx_ret_prod;
    if (R(HOSTCC_MODE) & HCC_32BYTE) {
        nwords = 8;
    } else if (R(HOSTCC_MODE) & HCC_64BYTE) {
        nwords = 16;
    } else {
        nwords = 20;
    }
    bge_nf_write(s, addr, w, nwords);
    trace_bcm57766_status(s->status_tag, w[0], s->rx_std_cons,
                          s->rx_ret_prod, s->tx_cons);
    s->status_written = true;
    s->link_chg_pending = false;
    s->pend_rx = s->pend_tx = 0;
    bge_signal(s, false);
}

static void bge_coal_fire(void *opaque)
{
    bge_status_update(opaque);
}

static uint64_t bge_coal_delay_us(uint32_t pend, uint32_t ticks,
                                  uint32_t frames)
{
    if (!pend) {
        return UINT64_MAX;
    }
    if (ticks) {
        return ticks;
    }
    /* frame count only: do not let a lone frame wait forever */
    return frames ? 1000 : 0;
}

static void bge_event(BCM57766State *s, uint32_t rx, uint32_t tx, bool now)
{
    uint32_t maxrx, maxtx;
    uint64_t delay;
    bool masked;

    s->pend_rx += rx;
    s->pend_tx += tx;
    if (!(R(HOSTCC_MODE) & HCC_ENABLE)) {
        return;
    }
    if (now) {
        bge_status_update(s);
        return;
    }
    masked = bge_int_masked(s);
    maxrx = (masked && R(HOSTCC_RX_FRAMES_INT)) ? R(HOSTCC_RX_FRAMES_INT)
                                                 : R(HOSTCC_RX_FRAMES);
    maxtx = (masked && R(HOSTCC_TX_FRAMES_INT)) ? R(HOSTCC_TX_FRAMES_INT)
                                                 : R(HOSTCC_TX_FRAMES);
    if ((s->pend_rx && maxrx && s->pend_rx >= maxrx) ||
        (s->pend_tx && maxtx && s->pend_tx >= maxtx)) {
        bge_status_update(s);
        return;
    }
    delay = MIN(bge_coal_delay_us(s->pend_rx, R(HOSTCC_RX_TICKS), maxrx),
                bge_coal_delay_us(s->pend_tx, R(HOSTCC_TX_TICKS), maxtx));
    if (delay == 0) {
        bge_status_update(s);
    } else if (delay != UINT64_MAX && !timer_pending(s->coal_timer)) {
        timer_mod(s->coal_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay * 1000);
    }
}

/* MAC attention for a link change: status block bit plus an interrupt. */
static void bge_check_attn(BCM57766State *s)
{
    uint32_t pend = R(MAC_STATUS) & R(MAC_EVENT) &
                    (MAC_STATUS_LNK_CHANGED | MAC_STATUS_MI_INTR);

    if (pend) {
        s->link_chg_pending = true;
        bge_event(s, 0, 0, true);
    }
}

/* ------------------------------------------------------------------ */
/* PHY                                                                 */

static uint16_t *bge_kv(BGEPhyKV *t, int n, uint16_t dev, uint16_t addr,
                        bool create)
{
    int i, free = -1;

    for (i = 0; i < n; i++) {
        if (t[i].used && t[i].dev == dev && t[i].addr == addr) {
            return &t[i].val;
        }
        if (!t[i].used && free < 0) {
            free = i;
        }
    }
    if (!create) {
        return NULL;
    }
    if (free < 0) {
        free = n - 1;   /* full: recycle; these are scratch values */
    }
    t[free].used = true;
    t[free].dev = dev;
    t[free].addr = addr;
    t[free].val = 0;
    return &t[free].val;
}

static void bge_phy_defaults(BCM57766State *s)
{
    memset(s->phy, 0, sizeof(s->phy));
    s->phy[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_FD | MII_BMCR_SPEED1000;
    s->phy[MII_PHYID1] = PHY_ID1;
    s->phy[MII_PHYID2] = PHY_ID2;
    s->phy[MII_ANAR] = 0x01e1;
    s->phy[MII_CTRL1000] = 0x0300;
    s->phy[0x1b] = 0xffff;   /* all PHY interrupts masked */
    memset(s->auxctl, 0, sizeof(s->auxctl));
    s->auxctl[0] = 0x0400;
    s->auxctl_rdsel = 0;
    memset(s->miscshdw, 0, sizeof(s->miscshdw));
    s->miscshdw_sel = 0;
    memset(s->dsp, 0, sizeof(s->dsp));
    memset(s->mmd, 0, sizeof(s->mmd));
    memset(s->mmd_addr, 0, sizeof(s->mmd_addr));
    s->mmd_ctrl = 0;
    s->dsp_addr = 0;
}

/* Resolved speed (10/100/1000) and duplex of the current link. */
static void bge_phy_resolve(BCM57766State *s, int *speed, bool *fd)
{
    uint16_t bmcr = s->phy[MII_BMCR];

    if (bmcr & MII_BMCR_AUTOEN) {
        uint16_t anar = s->phy[MII_ANAR], gctl = s->phy[MII_CTRL1000];

        if (gctl & 0x0200) {
            *speed = 1000, *fd = true;
        } else if (gctl & 0x0100) {
            *speed = 1000, *fd = false;
        } else if (anar & 0x0100) {
            *speed = 100, *fd = true;
        } else if (anar & 0x0080) {
            *speed = 100, *fd = false;
        } else if (anar & 0x0040) {
            *speed = 10, *fd = true;
        } else {
            *speed = 10, *fd = false;
        }
    } else {
        *speed = (bmcr & MII_BMCR_SPEED1000) ? 1000 :
                 (bmcr & MII_BMCR_SPEED100) ? 100 : 10;
        *fd = bmcr & MII_BMCR_FD;
    }
}

static void bge_update_link(BCM57766State *s)
{
    NetClientState *nc = qemu_get_queue(s->nic);
    uint16_t bmcr = s->phy[MII_BMCR];
    bool up;

    if (bmcr & MII_BMCR_LOOPBACK) {
        up = true;
    } else {
        up = !nc->link_down && !(bmcr & (MII_BMCR_PDOWN | MII_BMCR_ISOLATE)) &&
             !s->phy_an_busy;
    }
    if (up == s->phy_link) {
        return;
    }
    s->phy_link = up;
    {
        int speed;
        bool fd;

        bge_phy_resolve(s, &speed, &fd);
        trace_bcm57766_link(up, speed, fd);
    }
    s->phy[0x1a] |= PHY_INT_LINKCHG;
    R(MAC_STATUS) |= MAC_STATUS_LNK_CHANGED;
    if (s->phy[0x1a] & ~s->phy[0x1b]) {
        R(MAC_STATUS) |= MAC_STATUS_MI_INTR;
    }
    bge_check_attn(s);
    if (up) {
        qemu_flush_queued_packets(nc);
    }
}

static void bge_an_done(void *opaque)
{
    BCM57766State *s = opaque;

    s->phy_an_busy = false;
    bge_update_link(s);
}

static void bge_phy_restart_an(BCM57766State *s)
{
    s->phy_an_busy = true;
    bge_update_link(s);
    timer_mod(s->an_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (int64_t)s->link_delay_ms * SCALE_MS);
}

static uint16_t bge_phy_read(BCM57766State *s, int reg)
{
    bool up = bge_link_up(s);
    int speed;
    bool fd;
    uint16_t val, *p;

    bge_phy_resolve(s, &speed, &fd);
    switch (reg) {
    case MII_BMSR:
        val = 0x7949 | (up ? (MII_BMSR_LINK_ST | MII_BMSR_AN_COMP) : 0);
        break;
    case MII_ANLPAR:
        val = up && (s->phy[MII_BMCR] & MII_BMCR_AUTOEN) ? 0x45e1 : 0;
        break;
    case MII_ANER:
        val = up ? 0x0001 : 0;
        break;
    case MII_STAT1000:
        val = up && (s->phy[MII_BMCR] & MII_BMCR_AUTOEN) ? 0x3c00 : 0;
        break;
    case MII_EXTSTAT:
        val = 0x3000;
        break;
    case 0x0e:  /* MMD address/data */
        if ((s->mmd_ctrl & 0xc000) == 0) {
            val = s->mmd_addr[s->mmd_ctrl & 0x1f];
        } else {
            uint16_t dev = s->mmd_ctrl & 0x1f;

            p = bge_kv(s->mmd, PHY_MMD_ENTRIES, dev, s->mmd_addr[dev], false);
            val = p ? *p : 0;
            if (s->mmd_ctrl & 0x8000) {
                s->mmd_addr[dev]++;
            }
        }
        break;
    case 0x15:  /* DSP read/write port */
        p = bge_kv(s->dsp, PHY_DSP_ENTRIES, 0, s->dsp_addr, false);
        val = p ? *p : 0;
        break;
    case 0x18:  /* aux control, shadowed */
        val = (s->auxctl[s->auxctl_rdsel] & ~7) | s->auxctl_rdsel;
        break;
    case 0x19:  /* aux status: AN complete, resolved speed, link */
        if (!up) {
            val = 0;
        } else {
            int code = speed == 1000 ? 6 : speed == 100 ? 3 : 1;

            if (fd) {
                code += (speed == 100) ? 2 : 1;
            }
            val = 0x8000 | (code << 8) | 0x0004;
        }
        break;
    case 0x1a:  /* interrupt status, clear on read */
        val = s->phy[0x1a];
        s->phy[0x1a] = 0;
        R(MAC_STATUS) &= ~MAC_STATUS_MI_INTR;
        break;
    case 0x1c:  /* misc shadow */
        val = (s->miscshdw[s->miscshdw_sel] & 0x3ff) | (s->miscshdw_sel << 10);
        break;
    default:
        val = s->phy[reg];
        break;
    }
    trace_bcm57766_phy_read(reg, val);
    return val;
}

static void bge_phy_write(BCM57766State *s, int reg, uint16_t val)
{
    uint16_t *p;

    trace_bcm57766_phy_write(reg, val);
    switch (reg) {
    case MII_BMCR: {
        uint16_t old = s->phy[MII_BMCR];

        if (val & MII_BMCR_RESET) {
            bge_phy_defaults(s);
            bge_phy_restart_an(s);
            return;
        }
        s->phy[MII_BMCR] = val & ~MII_BMCR_ANRESTART;
        if ((val & MII_BMCR_AUTOEN) &&
            ((val & MII_BMCR_ANRESTART) || !(old & MII_BMCR_AUTOEN) ||
             ((old & MII_BMCR_PDOWN) && !(val & MII_BMCR_PDOWN)))) {
            bge_phy_restart_an(s);
        } else {
            if (!(val & MII_BMCR_AUTOEN)) {
                timer_del(s->an_timer);
                s->phy_an_busy = false;
            }
            bge_update_link(s);
        }
        break;
    }
    case MII_BMSR:
    case MII_PHYID1:
    case MII_PHYID2:
    case MII_ANLPAR:
    case MII_ANER:
    case MII_STAT1000:
    case MII_EXTSTAT:
    case 0x19:
    case 0x1a:
        break;
    case 0x0d:
        s->mmd_ctrl = val;
        break;
    case 0x0e:
        if ((s->mmd_ctrl & 0xc000) == 0) {
            s->mmd_addr[s->mmd_ctrl & 0x1f] = val;
        } else {
            uint16_t dev = s->mmd_ctrl & 0x1f;

            *bge_kv(s->mmd, PHY_MMD_ENTRIES, dev, s->mmd_addr[dev], true) = val;
            if (s->mmd_ctrl & 0x8000) {
                s->mmd_addr[dev]++;
            }
        }
        break;
    case 0x15:
        *bge_kv(s->dsp, PHY_DSP_ENTRIES, 0, s->dsp_addr, true) = val;
        break;
    case 0x17:
        s->dsp_addr = val;
        break;
    case 0x18: {
        int sel = val & 7;

        if (sel == 7) {
            if (val & 0x8000) {
                s->auxctl[7] = val & 0x7ff8;
            } else {
                s->auxctl_rdsel = (val >> 12) & 7;
            }
        } else {
            s->auxctl[sel] = val & ~7;
            s->auxctl_rdsel = sel;
        }
        break;
    }
    case 0x1b:
        s->phy[0x1b] = val;
        if (s->phy[0x1a] & ~val) {
            R(MAC_STATUS) |= MAC_STATUS_MI_INTR;
        } else {
            R(MAC_STATUS) &= ~MAC_STATUS_MI_INTR;
        }
        break;
    case 0x1c: {
        int sel = (val >> 10) & 0x1f;

        if (val & 0x8000) {
            s->miscshdw[sel] = val & 0x3ff;
        } else {
            s->miscshdw_sel = sel;
        }
        break;
    }
    default:
        s->phy[reg] = val;
        break;
    }
    (void)p;
}

static void bge_mi_com(BCM57766State *s, uint32_t val)
{
    int phy = (val >> 21) & 0x1f;
    int reg = (val >> 16) & 0x1f;

    if (!(val & MI_COM_START_BUSY)) {
        R(MAC_MI_COM) = val;
        return;
    }
    val &= ~(MI_COM_START_BUSY | MI_COM_READ_FAILED);
    if (val & MI_COM_CMD_READ) {
        if (phy == BGE_PHY_ADDR) {
            val = (val & ~0xffff) | bge_phy_read(s, reg);
        } else {
            val = (val & ~0xffff) | 0xffff | MI_COM_READ_FAILED;
        }
    } else if (val & MI_COM_CMD_WRITE) {
        if (phy == BGE_PHY_ADDR) {
            bge_phy_write(s, reg, val & 0xffff);
        }
    }
    R(MAC_MI_COM) = val;
    R(MAC_STATUS) |= MAC_STATUS_MI_COMPLETE;
}

/* ------------------------------------------------------------------ */
/* NVRAM image                                                         */

static void bge_nvram_build(BCM57766State *s)
{
    static const char idstr[] = "Broadcom NetXtreme Gigabit Ethernet";
    static const char bcver[16] = "57766a-v1.39";
    uint8_t *nv = s->nvram;
    const uint8_t *mac = s->conf.macaddr.a;
    const uint32_t start = 0x08003800;
    int v, ro, i;
    uint8_t sum;
    const char *pn = s->device_id == 0x1682 ? "BCM957762A1" :
                     s->device_id == 0x16b4 ? "BCM957765B0" : "BCM957766A1";

    memset(nv, 0xff, BGE_NVRAM_SIZE);
    memset(nv, 0, 0x400);

    /* bootstrap header */
    stl_be_p(nv + 0x00, 0x669955aa);
    stl_be_p(nv + 0x04, start);          /* bootcode load address */
    stl_be_p(nv + 0x08, 0x00000040);     /* bootcode length, words */
    stl_be_p(nv + 0x0c, 0x00000200);     /* bootcode offset in NVRAM */
    stl_le_p(nv + 0x10, crc32(0, nv, 0x10));

    /* manufacturing block: MAC address, then its CRC */
    nv[0x7e] = mac[0];
    nv[0x7f] = mac[1];
    memcpy(nv + 0x80, mac + 2, 4);
    stl_le_p(nv + 0xfc, crc32(0, nv + 0x74, 0x88));

    /* VPD: identifier string, then a read-only section with PN and RV */
    v = 0x100;
    nv[v++] = 0x82;
    stw_le_p(nv + v, strlen(idstr));
    v += 2;
    memcpy(nv + v, idstr, strlen(idstr));
    v += strlen(idstr);
    ro = v;
    nv[v++] = 0x90;
    v += 2;                              /* length, filled below */
    nv[v++] = 'P';
    nv[v++] = 'N';
    nv[v++] = strlen(pn);
    memcpy(nv + v, pn, strlen(pn));
    v += strlen(pn);
    nv[v++] = 'R';
    nv[v++] = 'V';
    nv[v++] = 1;
    stw_le_p(nv + ro + 1, v + 1 - (ro + 3));
    for (sum = 0, i = 0x100; i < v; i++) {
        sum += nv[i];
    }
    nv[v++] = -sum;
    nv[v++] = 0x78;

    /* bootcode: a "new style" header pointing at its version string */
    stl_be_p(nv + 0x200, 0x0c000000 | ((start >> 2) & 0x03ffffff));
    stl_be_p(nv + 0x204, 0);
    stl_be_p(nv + 0x208, start + 0x20);
    memcpy(nv + 0x220, bcver, sizeof(bcver));
}

static uint32_t bge_nvram_word(BCM57766State *s, uint32_t addr)
{
    return ldl_be_p(s->nvram + (addr & (BGE_NVRAM_SIZE - 4)));
}

static void bge_nvram_cmd(BCM57766State *s, uint32_t val)
{
    uint32_t addr = R(NVRAM_ADDR) & (BGE_NVRAM_SIZE - 4);

    if (val & NVCMD_GO) {
        if (val & NVCMD_ERASE) {
            memset(s->nvram + (addr & ~0xffu), 0xff, 256);
        } else if (val & NVCMD_WR) {
            stl_be_p(s->nvram + addr, R(NVRAM_WRDATA));
        } else {
            R(NVRAM_RDDATA) = bge_nvram_word(s, addr);
        }
        trace_bcm57766_nvram(val, addr, R(NVRAM_RDDATA));
    }
    R(NVRAM_CMD) = (val & ~(NVCMD_GO | NVCMD_RESET)) | NVCMD_DONE;
}

static void bge_eeprom(BCM57766State *s, uint32_t val)
{
    uint32_t addr = val & 0xfffc;

    if (val & EEPROM_START) {
        if (val & EEPROM_READ) {
            R(GRC_EEPROM_DATA) = ldl_le_p(s->nvram + addr);
        } else {
            stl_le_p(s->nvram + addr, R(GRC_EEPROM_DATA));
        }
    }
    R(GRC_EEPROM_ADDR) = (val & ~(EEPROM_START | EEPROM_FSM_RESET)) |
                         EEPROM_COMPLETE;
}

/* ------------------------------------------------------------------ */
/* reset and the bootcode                                              */

static void bge_set_mac_regs(BCM57766State *s)
{
    const uint8_t *m = s->conf.macaddr.a;

    R(MAC_ADDR0_HI) = (m[0] << 8) | m[1];
    R(MAC_ADDR0_HI + 4) = ((uint32_t)m[2] << 24) | (m[3] << 16) |
                          (m[4] << 8) | m[5];
}

/* What the on-chip bootcode leaves behind after a reset. */
static void bge_bootcode(BCM57766State *s)
{
    const uint8_t *nv = s->nvram;

    sram_st(s, SRAM_FW_MBOX, ~FW_MBOX_MAGIC);
    sram_st(s, SRAM_DATA_SIG, FW_MBOX_MAGIC);
    sram_st(s, SRAM_DATA_CFG, DATA_CFG_COPPER | DATA_CFG_LED_PHY1);
    sram_st(s, SRAM_DATA_VER, 0x00030000);
    sram_st(s, SRAM_DATA_PHY_ID, (PHY_ID1 << 16) | PHY_ID2);
    sram_st(s, SRAM_MAC_HI_MBOX, 0x484b0000 | (nv[0x7e] << 8) | nv[0x7f]);
    sram_st(s, SRAM_MAC_LO_MBOX, ldl_be_p(nv + 0x80));
    R(MAC_ADDR0_HI) = (nv[0x7e] << 8) | nv[0x7f];
    R(MAC_ADDR0_HI + 4) = ldl_be_p(nv + 0x80);
    R(MEMARB_MODE) = MEMARB_ENABLE;
    R(NVRAM_CFG1) = NVCFG1_ST_M45PE20;
}

static void bge_core_reset(BCM57766State *s, bool power_on)
{
    uint32_t keep[BGE_REGS_SIZE / 4];
    int i;

    trace_bcm57766_core_reset(power_on);
    memcpy(keep, s->regs, sizeof(keep));
    memset(s->regs, 0, sizeof(s->regs));
    if (!power_on) {
        /* the CPMU and the PCIe core are not reset by a core-clock reset */
        for (i = CPMU_BASE; i < CPMU_END; i += 4) {
            s->regs[i >> 2] = keep[i >> 2];
        }
        for (i = PCIE_PRESERVE_START; i < BGE_REGS_SIZE; i += 4) {
            s->regs[i >> 2] = keep[i >> 2];
        }
    }
    memset(s->sram, 0, BGE_SRAM_SIZE);
    memset(s->mstat, 0, sizeof(s->mstat));

    s->misc_ctl = 0;
    s->dma_rw_ctl = 0x76180000;
    s->pcistate = PCISTATE_CONV_PCI | 0x60;
    s->clkctl = 0;
    s->reg_base = 0;
    s->memwin_base = 0;
    s->swarb_req = 0;

    timer_del(s->coal_timer);
    timer_del(s->fw_timer);
    s->status_tag = 0;
    s->status_written = false;
    s->int_asserted = false;
    s->oneshot_masked = false;
    s->link_chg_pending = false;
    s->pend_rx = s->pend_tx = 0;
    s->tx_cons = 0;
    s->rx_std_cons = 0;
    s->rx_ret_prod = 0;
    s->timer_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (power_on) {
        bge_nvram_build(s);
        bge_set_mac_regs(s);
        timer_del(s->boot_timer);
        bge_bootcode(s);
    } else {
        /*
         * The bootcode takes a while after a core reset.  Apple's driver
         * writes the firmware mailbox magic again after starting the reset
         * and then waits for the complement, so answering at once loses.
         */
        R(MEMARB_MODE) = MEMARB_ENABLE;
        R(NVRAM_CFG1) = NVCFG1_ST_M45PE20;
        timer_mod(s->boot_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  BGE_BOOTCODE_NS);
    }
    bge_update_intx(s);
}

/*
 * The RX CPU's code is not executed.  Apple's driver loads its own code into
 * the RX CPU scratchpad, releases the CPU and waits for the code to answer
 * the magic it left in the ASF status mailbox (0xc00) with its complement,
 * as the bootcode does at 0xb50.  Only that answer is modelled.
 */
static void bge_fw_started(void *opaque)
{
    BCM57766State *s = opaque;
    uint32_t v = sram_ld(s, SRAM_ASF_STATUS_MBOX);

    trace_bcm57766_rxcpu_start(R(RX_CPU_MODE + 0x1c), v);
    if (v == FW_MBOX_MAGIC) {
        sram_st(s, SRAM_ASF_STATUS_MBOX, ~FW_MBOX_MAGIC);
    }
}

static void bge_boot_done(void *opaque)
{
    BCM57766State *s = opaque;

    trace_bcm57766_bootcode_done(sram_ld(s, SRAM_FW_MBOX));
    bge_bootcode(s);
}

/* ------------------------------------------------------------------ */
/* transmit                                                            */

static uint32_t csum_add(uint32_t sum, const uint8_t *p, size_t len)
{
    return sum + net_checksum_add(len, (uint8_t *)p);
}

static uint16_t csum_fold(uint32_t sum)
{
    while (sum >> 16) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    return sum;
}

typedef struct {
    size_t l3;          /* offset of the IP header */
    size_t l4;          /* offset of the TCP/UDP header, 0 if none */
    int ipver;          /* 4, 6 or 0 */
    uint8_t proto;
    bool frag;
} BGEPktInfo;

static void bge_parse(const uint8_t *buf, size_t len, BGEPktInfo *pi)
{
    size_t off = 12;
    uint16_t type;

    memset(pi, 0, sizeof(*pi));
    if (len < 14) {
        return;
    }
    type = lduw_be_p(buf + off);
    while ((type == ETH_P_VLAN || type == ETH_P_DVLAN) && off + 6 <= len) {
        off += 4;
        type = lduw_be_p(buf + off);
    }
    off += 2;
    pi->l3 = off;
    if (type == ETH_P_IP && off + 20 <= len && (buf[off] >> 4) == 4) {
        size_t ihl = (buf[off] & 0xf) * 4;

        if (ihl < 20 || off + ihl > len) {
            return;
        }
        pi->ipver = 4;
        pi->proto = buf[off + 9];
        pi->frag = (lduw_be_p(buf + off + 6) & 0x3fff) != 0;
        pi->l4 = off + ihl;
    } else if (type == ETH_P_IPV6 && off + 40 <= len &&
               (buf[off] >> 4) == 6) {
        pi->ipver = 6;
        pi->proto = buf[off + 6];
        pi->l4 = off + 40;
    }
    if (pi->proto != IP_PROTO_TCP && pi->proto != IP_PROTO_UDP) {
        pi->l4 = 0;
    }
}

/* Ones-complement sum of the L4 pseudo header for l4len bytes of L4. */
static uint32_t bge_pseudo(const uint8_t *buf, const BGEPktInfo *pi,
                           uint32_t l4len)
{
    uint32_t sum = 0;

    if (pi->ipver == 4) {
        sum = csum_add(sum, buf + pi->l3 + 12, 8);
    } else {
        sum = csum_add(sum, buf + pi->l3 + 8, 32);
    }
    sum += pi->proto;
    sum += l4len & 0xffff;
    sum += l4len >> 16;
    return sum;
}

static size_t bge_l4_len(const uint8_t *buf, size_t len, const BGEPktInfo *pi)
{
    size_t end = len;

    if (pi->ipver == 4) {
        end = MIN(len, pi->l3 + lduw_be_p(buf + pi->l3 + 2));
    } else if (pi->ipver == 6) {
        end = MIN(len, pi->l3 + 40 + lduw_be_p(buf + pi->l3 + 4));
    }
    return end > pi->l4 ? end - pi->l4 : 0;
}

static void bge_tx_csum(uint8_t *buf, size_t len, bool ip, bool l4)
{
    BGEPktInfo pi;

    bge_parse(buf, len, &pi);
    if (ip && pi.ipver == 4) {
        size_t ihl = (buf[pi.l3] & 0xf) * 4;

        stw_be_p(buf + pi.l3 + 10, 0);
        stw_be_p(buf + pi.l3 + 10,
                 ~csum_fold(csum_add(0, buf + pi.l3, ihl)) & 0xffff);
    }
    if (l4 && pi.l4 && !pi.frag) {
        size_t l4len = bge_l4_len(buf, len, &pi);
        size_t coff = pi.l4 + (pi.proto == IP_PROTO_TCP ? 16 : 6);
        uint16_t c;

        if (coff + 2 > pi.l4 + l4len) {
            return;
        }
        stw_be_p(buf + coff, 0);
        c = ~csum_fold(csum_add(bge_pseudo(buf, &pi, l4len), buf + pi.l4,
                                l4len)) & 0xffff;
        if (pi.proto == IP_PROTO_UDP && c == 0) {
            c = 0xffff;
        }
        stw_be_p(buf + coff, c);
    }
}

static void bge_count_tx(BCM57766State *s, const uint8_t *buf, size_t len)
{
    s->mstat[ST_TX_OCTETS] += len + 4;
    if (is_broadcast_ether_addr(buf)) {
        s->mstat[ST_TX_BCAST]++;
    } else if (is_multicast_ether_addr(buf)) {
        s->mstat[ST_TX_MCAST]++;
    } else {
        s->mstat[ST_TX_UCAST]++;
    }
}

static void bge_xmit(BCM57766State *s, uint8_t *buf, size_t len,
                     bool vlan, uint16_t tag)
{
    uint8_t frame[BGE_MAX_FRAME + 64];

    if (vlan && len >= 12 && len + 4 <= sizeof(frame)) {
        memcpy(frame, buf, 12);
        stw_be_p(frame + 12, ETH_P_VLAN);
        stw_be_p(frame + 14, tag);
        memcpy(frame + 16, buf + 12, len - 12);
        buf = frame;
        len += 4;
    }
    bge_count_tx(s, buf, len);
    qemu_send_packet(qemu_get_queue(s->nic), buf, len);
}

static void bge_tso(BCM57766State *s, uint8_t *buf, size_t len,
                    uint32_t mss, bool vlan, uint16_t tag)
{
    BGEPktInfo pi;
    uint8_t seg[BGE_MAX_FRAME + 128];
    size_t thl, hdr, payload, off;
    uint32_t seq;
    uint16_t ipid = 0;
    uint8_t flags;
    int i;

    bge_parse(buf, len, &pi);
    if (!pi.l4 || pi.proto != IP_PROTO_TCP || pi.l4 + 20 > len) {
        bge_tx_csum(buf, len, true, true);
        bge_xmit(s, buf, len, vlan, tag);
        return;
    }
    thl = (buf[pi.l4 + 12] >> 4) * 4;
    hdr = pi.l4 + thl;
    if (thl < 20 || hdr > len || hdr + mss > sizeof(seg)) {
        qemu_log_mask(LOG_GUEST_ERROR, "bcm57766: bad TSO frame\n");
        return;
    }
    payload = len - hdr;
    seq = ldl_be_p(buf + pi.l4 + 4);
    flags = buf[pi.l4 + 13];
    if (pi.ipver == 4) {
        ipid = lduw_be_p(buf + pi.l3 + 4);
    }
    for (off = 0, i = 0; off < payload || i == 0; off += mss, i++) {
        size_t n = MIN(mss, payload - off);
        bool last = off + n >= payload;
        uint8_t f = flags;

        memcpy(seg, buf, hdr);
        memcpy(seg + hdr, buf + hdr + off, n);
        if (pi.ipver == 4) {
            stw_be_p(seg + pi.l3 + 2, (pi.l4 - pi.l3) + thl + n);
            stw_be_p(seg + pi.l3 + 4, ipid + i);
        } else {
            stw_be_p(seg + pi.l3 + 4, thl + n);
        }
        stl_be_p(seg + pi.l4 + 4, seq + off);
        if (!last) {
            f &= ~0x09;     /* FIN, PSH only on the last segment */
        }
        if (i) {
            f &= ~0x80;     /* CWR only on the first */
        }
        seg[pi.l4 + 13] = f;
        bge_tx_csum(seg, hdr + n, true, true);
        bge_xmit(s, seg, hdr + n, vlan, tag);
        if (last) {
            break;
        }
    }
}

static void bge_tx_process(BCM57766State *s)
{
    uint64_t base = bge_hostaddr(sram_ld(s, SRAM_SEND_RCB),
                                 sram_ld(s, SRAM_SEND_RCB + 4));
    uint32_t maxlen = sram_ld(s, SRAM_SEND_RCB + 8);
    uint32_t size = maxlen >> 16 ? maxlen >> 16 : 512;
    uint32_t prod = R(MBOX_TX_HOST_PROD0) % size;
    uint32_t frames = 0;
    bool now = false;

    if (!(R(MAC_TX_MODE) & TX_MODE_ENABLE) || (maxlen & RCB_FLAG_DISABLED) ||
        !base) {
        return;
    }
    while (s->tx_cons != prod) {
        uint32_t idx = s->tx_cons, first_flags = 0, mss = 0, vtag = 0;
        size_t len = 0;
        bool end = false, first = true;
        uint32_t bd[4];

        /* look for the end of the frame before consuming anything */
        while (idx != prod) {
            bge_nf_read(s, base + idx * 16, bd, 4);
            idx = (idx + 1) % size;
            if (bd[2] & TXD_END) {
                end = true;
                break;
            }
        }
        if (!end) {
            break;
        }
        idx = s->tx_cons;
        do {
            uint32_t blen;

            bge_nf_read(s, base + idx * 16, bd, 4);
            idx = (idx + 1) % size;
            blen = bd[2] >> 16;
            if (first) {
                first_flags = bd[2] & 0xffff;
                mss = (bd[3] >> 16) & 0x3fff;
                vtag = bd[3] & 0xffff;
                first = false;
            }
            if (bd[2] & TXD_COAL_NOW) {
                now = true;
            }
            if (len + blen <= BGE_TXBUF_SIZE) {
                pci_dma_read(PCI_DEVICE(s), bge_hostaddr(bd[0], bd[1]),
                             s->txbuf + len, blen);
                len += blen;
            }
        } while (!(bd[2] & TXD_END));
        s->tx_cons = idx;
        frames++;

        trace_bcm57766_tx(len, first_flags, mss, vtag);
        if (len < 14) {
            continue;
        }
        if (mss && (first_flags & (TXD_CPU_PRE_DMA | TXD_CPU_POST_DMA))) {
            /* large send; one that fits a single frame still gets checksums */
            bge_tso(s, s->txbuf, len, mss, first_flags & TXD_VLAN, vtag);
        } else {
            bge_tx_csum(s->txbuf, len, first_flags & TXD_IP_CSUM,
                        first_flags & TXD_TCPUDP_CSUM);
            bge_xmit(s, s->txbuf, len, first_flags & TXD_VLAN, vtag);
        }
    }
    if (frames) {
        bge_event(s, 0, frames, now);
    }
}

/* ------------------------------------------------------------------ */
/* receive                                                             */

static bool bge_rx_filter(BCM57766State *s, const uint8_t *buf)
{
    int i;

    if (R(MAC_RX_MODE) & RX_MODE_PROMISC) {
        return true;
    }
    if (is_broadcast_ether_addr(buf)) {
        return true;
    }
    if (is_multicast_ether_addr(buf)) {
        uint32_t bit = net_crc32_le(buf, ETH_ALEN) & 0x7f;

        return R(MAC_HASH0 + ((bit >> 5) << 2)) & (1u << (bit & 31));
    }
    for (i = 0; i < 16; i++) {
        uint32_t off = i < 4 ? MAC_ADDR0_HI + i * 8
                             : MAC_EXTADDR0_HI + (i - 4) * 8;
        uint32_t hi = R(off), lo = R(off + 4);

        if (buf[0] == ((hi >> 8) & 0xff) && buf[1] == (hi & 0xff) &&
            ldl_be_p(buf + 2) == lo) {
            return true;
        }
    }
    return false;
}

static void bge_std_ring(BCM57766State *s, uint64_t *base, uint32_t *size,
                         uint32_t *maxbuf, bool *ok)
{
    uint32_t maxlen = R(RCV_STD_RCB + 8);
    uint32_t n = maxlen >> 16;

    *base = bge_hostaddr(R(RCV_STD_RCB), R(RCV_STD_RCB + 4));
    /* 57765-class layout: ring size high, buffer size << 2 low */
    if (!n || (n & (n - 1)) || n > 2048) {
        n = 512;
    }
    *size = n;
    *maxbuf = (maxlen & 0xffff) >> 2;
    *ok = *base && !(maxlen & RCB_FLAG_DISABLED);
}

static void bge_ret_ring(BCM57766State *s, uint64_t *base, uint32_t *size,
                         bool *ok)
{
    uint32_t maxlen = sram_ld(s, SRAM_RET_RCB + 8);

    *base = bge_hostaddr(sram_ld(s, SRAM_RET_RCB), sram_ld(s, SRAM_RET_RCB + 4));
    *size = maxlen >> 16 ? maxlen >> 16 : 1024;
    *ok = *base && !(maxlen & RCB_FLAG_DISABLED);
}

static bool bge_rx_enabled(BCM57766State *s)
{
    PCIDevice *d = PCI_DEVICE(s);

    return (R(MAC_RX_MODE) & RX_MODE_ENABLE) && bge_link_up(s) &&
           (d->config[PCI_COMMAND] & PCI_COMMAND_MASTER);
}

static bool bge_rx_space(BCM57766State *s)
{
    uint64_t sb, rb;
    uint32_t ssize, rsize, maxbuf;
    bool sok, rok;

    bge_std_ring(s, &sb, &ssize, &maxbuf, &sok);
    bge_ret_ring(s, &rb, &rsize, &rok);
    if (!sok || !rok) {
        return false;
    }
    if (s->rx_std_cons == R(MBOX_RX_STD_PROD) % ssize) {
        return false;
    }
    return (s->rx_ret_prod + 1) % rsize != R(MBOX_RX_RET_CONS0) % rsize;
}

static bool bge_can_receive(NetClientState *nc)
{
    BCM57766State *s = qemu_get_nic_opaque(nc);

    /* frames for a disabled receiver are dropped in receive() */
    return !bge_rx_enabled(s) || bge_rx_space(s);
}

/*
 * Checksum results.  tg3 reads the 0xffff values; bge(4), which treats the
 * 57765 family like the 5717, reads the TCP/UDP flag as "good" and the IP
 * result from the error flags.  Setting the TCP/UDP flag only for a good sum
 * and IP_CSUM_NOK for a bad header sum is right for both.
 */
static void bge_rx_csum(const uint8_t *buf, size_t len, uint32_t *flags,
                        uint32_t *csums, uint32_t *err)
{
    BGEPktInfo pi;
    uint16_t ipc = 0, l4c = 0;

    bge_parse(buf, len, &pi);
    if (pi.ipver == 4) {
        size_t ihl = (buf[pi.l3] & 0xf) * 4;

        *flags |= RXD_IP_CSUM;
        ipc = csum_fold(csum_add(0, buf + pi.l3, ihl));
        if (ipc != 0xffff) {
            *err |= RXD_ERR_IP_CSUM_NOK;
        }
    } else if (pi.ipver == 6) {
        *flags |= RXD_IPV6;
    }
    if (pi.l4 && !pi.frag) {
        size_t l4len = bge_l4_len(buf, len, &pi);

        if (pi.proto == IP_PROTO_UDP && pi.ipver == 4 &&
            pi.l4 + 8 <= len && lduw_be_p(buf + pi.l4 + 6) == 0) {
            l4c = 0xffff;   /* no UDP checksum sent */
        } else {
            l4c = csum_fold(csum_add(bge_pseudo(buf, &pi, l4len),
                                     buf + pi.l4, l4len));
        }
        if (l4c == 0xffff) {
            *flags |= RXD_TCPUDP_CSUM;
            if (pi.proto == IP_PROTO_TCP) {
                *flags |= RXD_IS_TCP;
            }
        }
    }
    *csums = ((uint32_t)ipc << 16) | l4c;
}

static ssize_t bge_receive(NetClientState *nc, const uint8_t *data,
                           size_t size)
{
    BCM57766State *s = qemu_get_nic_opaque(nc);
    PCIDevice *d = PCI_DEVICE(s);
    uint8_t buf[BGE_MAX_FRAME + 64];
    uint64_t sbase, rbase;
    uint32_t ssize, rsize, maxbuf, sbd[8], rbd[8], flags = RXD_END, csums = 0;
    uint32_t vlan = 0, err = 0, bufsize, fcs;
    size_t len = size;
    bool sok, rok;

    if (!bge_rx_enabled(s)) {
        trace_bcm57766_rx_drop(size, "disabled");
        return size;
    }
    if (size < 14 || size > sizeof(buf) - 8) {
        trace_bcm57766_rx_drop(size, "size");
        return size;
    }
    if (!bge_rx_filter(s, data)) {
        return size;
    }
    if (!bge_rx_space(s)) {
        return 0;   /* queued until the driver posts buffers */
    }
    memcpy(buf, data, size);
    if (!(R(MAC_RX_MODE) & RX_MODE_KEEP_VLAN) &&
        lduw_be_p(buf + 12) == ETH_P_VLAN && len >= 18) {
        vlan = lduw_be_p(buf + 14);
        flags |= RXD_VLAN;
        memmove(buf + 12, buf + 16, len - 16);
        len -= 4;
    }
    if (len < 60) {
        memset(buf + len, 0, 60 - len);
        len = 60;
    }
    bge_rx_csum(buf, len, &flags, &csums, &err);
    fcs = crc32(0, buf, len);
    stl_le_p(buf + len, fcs);

    bge_std_ring(s, &sbase, &ssize, &maxbuf, &sok);
    bge_ret_ring(s, &rbase, &rsize, &rok);
    bge_nf_read(s, sbase + s->rx_std_cons * 32, sbd, 8);
    bufsize = sbd[2] & 0xffff;
    if (!bufsize || (maxbuf && maxbuf < bufsize)) {
        bufsize = maxbuf;
    }
    if (len + 4 > bufsize) {
        trace_bcm57766_rx_drop(len, "buffer too small");
        s->mstat[ST_RX_UNDERSIZE] += 0;
        return size;
    }
    pci_dma_write(d, bge_hostaddr(sbd[0], sbd[1]), buf, len + 4);

    rbd[0] = sbd[0];
    rbd[1] = sbd[1];
    rbd[2] = (sbd[2] & 0xffff0000) | (len + 4);
    rbd[3] = (sbd[3] & 0xffff0000) | flags;
    rbd[4] = csums;
    rbd[5] = err | vlan;
    rbd[6] = 0;
    rbd[7] = sbd[7];
    bge_nf_write(s, rbase + s->rx_ret_prod * 32, rbd, 8);
    trace_bcm57766_rx(len, s->rx_std_cons, s->rx_ret_prod, flags);

    s->rx_std_cons = (s->rx_std_cons + 1) % ssize;
    s->rx_ret_prod = (s->rx_ret_prod + 1) % rsize;

    s->mstat[ST_RX_OCTETS] += len + 4;
    if (is_broadcast_ether_addr(buf)) {
        s->mstat[ST_RX_BCAST]++;
    } else if (is_multicast_ether_addr(buf)) {
        s->mstat[ST_RX_MCAST]++;
    } else {
        s->mstat[ST_RX_UCAST]++;
    }
    bge_event(s, 1, 0, false);
    return size;
}

static void bge_flush_rx(BCM57766State *s)
{
    if (bge_rx_enabled(s) && bge_rx_space(s)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void bge_set_link_status(NetClientState *nc)
{
    bge_update_link(qemu_get_nic_opaque(nc));
}

/* ------------------------------------------------------------------ */
/* registers                                                           */

static uint32_t bge_cfg_read32(BCM57766State *s, uint32_t off);
static void bge_cfg_write32(BCM57766State *s, uint32_t off, uint32_t val);

static void bge_mbox_write(BCM57766State *s, uint32_t addr, uint32_t val)
{
    R(addr) = val;
    trace_bcm57766_mbox(addr, val);
    switch (addr) {
    case MBOX_IRQ0:
        s->oneshot_masked = false;
        if (val & 0x00ffffff) {
            s->int_asserted = false;
            bge_update_intx(s);
        } else if ((s->misc_ctl & MISC_CTL_TAGGED_STATUS) &&
                   s->status_written && (val >> 24) != s->status_tag) {
            /* the host acked an older tag: tell it about the newer one */
            bge_signal(s, false);
        } else {
            s->int_asserted = false;
            bge_update_intx(s);
        }
        break;
    case MBOX_RX_STD_PROD:
    case MBOX_RX_RET_CONS0:
        bge_flush_rx(s);
        break;
    case MBOX_TX_HOST_PROD0:
        bge_tx_process(s);
        break;
    default:
        break;
    }
}

/* Register value without read side effects. */
static uint32_t bge_reg_peek(BCM57766State *s, uint32_t addr)
{
    if (addr < 0x100) {
        return bge_cfg_read32(s, addr);
    }
    if (addr >= MBOX_LP_BASE && addr < MBOX_LP_BASE + 0x200) {
        addr -= MBOX_LP_BASE - 0x200;
    }
    switch (addr) {
    case GRC_TIMER:
        return (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->timer_base_ns) /
               1000;
    case NVRAM_SWARB:
        return (s->swarb_req << 12) | (s->swarb_req << 8);
    case CPMU_MUTEX_GNT:
        return R(CPMU_MUTEX_REQ);
    case GRC_LOCAL_CTL:
        return R(GRC_LOCAL_CTL) & ~(LCL_SETINT | LCL_CLEARINT);
    default:
        if (addr >= MAC_STATS_BASE && addr < MAC_STATS_END) {
            return s->mstat[(addr - MAC_STATS_BASE) >> 2];
        }
        return addr < BGE_REGS_SIZE ? R(addr) : 0;
    }
}

static uint32_t bge_reg_read(BCM57766State *s, uint32_t addr)
{
    uint32_t val;

    if (addr >= BGE_SCRATCH_BASE && addr < BGE_SCRATCH_BASE + BGE_SCRATCH_SIZE) {
        return ldl_le_p(s->scratch + (addr - BGE_SCRATCH_BASE));
    }
    if (addr >= BGE_REGS_SIZE) {
        return 0;
    }
    val = bge_reg_peek(s, addr);
    if (addr >= MAC_STATS_BASE && addr < MAC_STATS_END) {
        s->mstat[(addr - MAC_STATS_BASE) >> 2] = 0;   /* clear on read */
    } else if (addr >= RCVLPC_CNT_START && addr < RCVLPC_CNT_END) {
        R(addr) = 0;
    }
    if (addr >= 0x100) {
        trace_bcm57766_reg_read(addr, val);
    }
    return val;
}

static void bge_reg_write(BCM57766State *s, uint32_t addr, uint32_t val)
{
    uint32_t old;

    if (addr >= BGE_SCRATCH_BASE && addr < BGE_SCRATCH_BASE + BGE_SCRATCH_SIZE) {
        stl_le_p(s->scratch + (addr - BGE_SCRATCH_BASE), val);
        return;
    }
    if (addr >= BGE_REGS_SIZE) {
        return;
    }
    if (addr < 0x100) {
        bge_cfg_write32(s, addr, val);
        return;
    }
    if (addr >= MBOX_LP_BASE && addr < MBOX_LP_BASE + 0x200) {
        addr -= MBOX_LP_BASE - 0x200;
    }
    trace_bcm57766_reg_write(addr, val);
    if (addr >= 0x200 && addr < 0x400) {
        bge_mbox_write(s, addr, val);
        return;
    }
    old = R(addr);
    switch (addr) {
    case MAC_MODE:
        if (val & MAC_MODE_TXSTAT_CLEAR) {
            memset(s->mstat, 0, 0x80);
        }
        if (val & MAC_MODE_RXSTAT_CLEAR) {
            memset((uint8_t *)s->mstat + 0x80, 0, 0x80);
        }
        R(addr) = val & ~(MAC_MODE_RESET | MAC_MODE_TXSTAT_CLEAR |
                          MAC_MODE_RXSTAT_CLEAR);
        break;
    case MAC_STATUS:
        R(addr) &= ~(val & MAC_STATUS_W1C);
        break;
    case MAC_EVENT:
        R(addr) = val;
        if (val & ~old) {
            bge_check_attn(s);
        }
        break;
    case MAC_MI_COM:
        bge_mi_com(s, val);
        break;
    case MAC_TX_MODE:
        R(addr) = val & ~TX_MODE_RESET;
        if ((val & TX_MODE_ENABLE) && !(old & TX_MODE_ENABLE)) {
            bge_tx_process(s);
        }
        break;
    case MAC_RX_MODE:
        R(addr) = val & ~RX_MODE_RESET;
        bge_flush_rx(s);
        break;
    case HOSTCC_MODE:
        R(addr) = val & ~(HCC_RESET | HCC_NOW | HCC_VEC_NOW_MASK);
        if ((val & HCC_ENABLE) && (val & (HCC_NOW | HCC_VEC_NOW_MASK))) {
            bge_status_update(s);
        } else if ((val & HCC_ENABLE) && (s->pend_rx || s->pend_tx)) {
            bge_event(s, 0, 0, false);
        } else if (!(val & HCC_ENABLE)) {
            timer_del(s->coal_timer);
        }
        break;
    case GRC_MISC_CFG:
        if (val & MISC_CFG_CORE_RESET) {
            bge_core_reset(s, false);
        } else {
            R(addr) = val;
        }
        break;
    case GRC_LOCAL_CTL:
        R(addr) = val & ~(LCL_SETINT | LCL_CLEARINT);
        if (val & LCL_CLEARINT) {
            s->int_asserted = false;
            bge_update_intx(s);
        }
        if (val & LCL_SETINT) {
            bge_signal(s, true);
        }
        break;
    case RX_CPU_MODE:
        R(addr) = val;
        if ((old & CPU_MODE_HALT) && !(val & CPU_MODE_HALT)) {
            /* the RX CPU leaves halt: firmware loaded by the driver starts */
            timer_mod(s->fw_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      SCALE_MS);
        }
        break;
    case GRC_RX_CPU_EVENT:
        /* the RX CPU firmware acknowledges driver events at once */
        R(addr) = val & ~RX_CPU_DRIVER_EVENT;
        break;
    case GRC_EEPROM_ADDR:
        bge_eeprom(s, val);
        break;
    case NVRAM_CMD:
        bge_nvram_cmd(s, val);
        break;
    case NVRAM_SWARB:
        s->swarb_req |= val & 0xf;
        s->swarb_req &= ~((val >> 4) & 0xf);
        break;
    case NVRAM_RDDATA:
        break;
    default:
        if (addr >= MAC_STATS_BASE && addr < MAC_STATS_END) {
            break;
        }
        R(addr) = val;
        break;
    }
}

/* ------------------------------------------------------------------ */
/* config space                                                        */

static uint32_t bge_sram_win(BCM57766State *s, uint32_t off)
{
    return ((s->memwin_base & ~0x7fffu) + (off & 0x7fff)) & (BGE_SRAM_SIZE - 1);
}

static uint32_t bge_cfg_read32(BCM57766State *s, uint32_t off)
{
    PCIDevice *d = PCI_DEVICE(s);

    switch (off) {
    case BGE_PCI_MISC_CTL:
        return (s->chipid >= 0x10000 ? 0xf0000000 : s->chipid << 16) |
               (s->misc_ctl & 0xffff);
    case BGE_PCI_DMA_RW_CTL:
        return s->dma_rw_ctl;
    case BGE_PCI_PCISTATE:
        return (s->pcistate & ~PCISTATE_INT_NOT_ACTIVE) |
               (s->int_asserted ? 0 : PCISTATE_INT_NOT_ACTIVE);
    case BGE_PCI_CLKCTL:
        return s->clkctl;
    case BGE_PCI_REG_BASE:
        return s->reg_base;
    case BGE_PCI_MEMWIN_BASE:
        return s->memwin_base;
    case BGE_PCI_REG_DATA:
        return bge_reg_read(s, s->reg_base);
    case BGE_PCI_MEMWIN_DATA: {
        uint32_t v = sram_ld(s, s->memwin_base);

        trace_bcm57766_sram_read(s->memwin_base & (BGE_SRAM_SIZE - 4), v);
        return v;
    }
    case BGE_PCI_MISC_LOCAL_CTL:
        return bge_reg_peek(s, GRC_LOCAL_CTL);
    case BGE_PCI_STD_PROD:
    case BGE_PCI_STD_PROD + 4:
        return R(0x268 + off - BGE_PCI_STD_PROD);
    case BGE_PCI_RET_CONS:
    case BGE_PCI_RET_CONS + 4:
        return R(0x280 + off - BGE_PCI_RET_CONS);
    case BGE_PCI_GEN2_PRODID:
    case BGE_PCI_GEN15_PRODID:
        return s->chipid;
    default:
        return pci_get_long(d->config + off);
    }
}

static void bge_cfg_write32(BCM57766State *s, uint32_t off, uint32_t val)
{
    trace_bcm57766_cfg_write(off, val);
    switch (off) {
    case BGE_PCI_MISC_CTL:
        if (val & MISC_CTL_CLEAR_INT) {
            s->int_asserted = false;
        }
        if ((val ^ s->misc_ctl) & MISC_CTL_BYTE_SWAP) {
            qemu_log_mask(LOG_UNIMP, "bcm57766: register byte swap %s\n",
                          val & MISC_CTL_BYTE_SWAP ? "on" : "off");
        }
        s->misc_ctl = val & 0xffff & ~MISC_CTL_CLEAR_INT;
        bge_update_intx(s);
        break;
    case BGE_PCI_DMA_RW_CTL:
        s->dma_rw_ctl = val;
        break;
    case BGE_PCI_PCISTATE:
        s->pcistate = (s->pcistate & PCISTATE_RO_MASK) |
                      (val & ~PCISTATE_RO_MASK);
        break;
    case BGE_PCI_CLKCTL:
        s->clkctl = val;
        break;
    case BGE_PCI_REG_BASE:
        s->reg_base = val;
        break;
    case BGE_PCI_MEMWIN_BASE:
        s->memwin_base = val;
        break;
    case BGE_PCI_REG_DATA:
        bge_reg_write(s, s->reg_base, val);
        break;
    case BGE_PCI_MEMWIN_DATA:
        trace_bcm57766_sram_write(s->memwin_base, val);
        sram_st(s, s->memwin_base, val);
        break;
    case BGE_PCI_MISC_LOCAL_CTL:
        bge_reg_write(s, GRC_LOCAL_CTL, val);
        break;
    case BGE_PCI_STD_PROD:
    case BGE_PCI_STD_PROD + 4:
        bge_mbox_write(s, 0x268 + off - BGE_PCI_STD_PROD, val);
        break;
    case BGE_PCI_RET_CONS:
    case BGE_PCI_RET_CONS + 4:
        bge_mbox_write(s, 0x280 + off - BGE_PCI_RET_CONS, val);
        break;
    default:
        break;
    }
}

static bool bge_cfg_is_ours(uint32_t off)
{
    return (off >= BGE_PCI_MISC_CTL && off < 0xa8) || off >= 0xf4;
}

static uint32_t bge_config_read(PCIDevice *d, uint32_t addr, int len)
{
    BCM57766State *s = BCM57766(d);
    uint32_t off = addr & ~3u;

    if (addr < 0x100 && bge_cfg_is_ours(off)) {
        uint32_t v = bge_cfg_read32(s, off);

        v >>= (addr & 3) * 8;
        return len == 4 ? v : v & ((1u << (len * 8)) - 1);
    }
    return pci_default_read_config(d, addr, len);
}

static void bge_config_write(PCIDevice *d, uint32_t addr, uint32_t val,
                             int len)
{
    BCM57766State *s = BCM57766(d);
    uint32_t off = addr & ~3u;

    if (addr < 0x100 && bge_cfg_is_ours(off)) {
        uint32_t v = val;

        if (len < 4) {
            uint32_t shift = (addr & 3) * 8;
            uint32_t mask = ((1u << (len * 8)) - 1) << shift;
            uint32_t cur;

            /* data windows must not be read for a partial write */
            if (off == BGE_PCI_REG_DATA) {
                cur = bge_reg_peek(s, s->reg_base);
            } else {
                cur = bge_cfg_read32(s, off);
            }
            v = (cur & ~mask) | ((val << shift) & mask);
        }
        bge_cfg_write32(s, off, v);
        return;
    }
    pci_default_write_config(d, addr, val, len);
    if (range_covers_byte(addr, len, PCI_COMMAND) &&
        (d->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        bge_flush_rx(s);
    }
}

/* ------------------------------------------------------------------ */
/* BAR0                                                                */

static uint64_t bge_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    BCM57766State *s = opaque;
    uint32_t v;

    if (addr >= BGE_REGS_SIZE) {
        uint32_t off = bge_sram_win(s, addr);
        uint64_t r = 0;
        unsigned i;

        for (i = 0; i < size; i++) {
            r |= (uint64_t)s->sram[(off + i) & (BGE_SRAM_SIZE - 1)] << (i * 8);
        }
        trace_bcm57766_sram_read(off, r);
        return r;
    }
    if (addr < 0x100) {
        v = bge_cfg_read32(s, addr & ~3u);
        trace_bcm57766_cfg_read(addr & ~3u, v);
    } else {
        v = bge_reg_read(s, addr & ~3u);
    }
    v >>= (addr & 3) * 8;
    return size == 4 ? v : v & ((1u << (size * 8)) - 1);
}

static void bge_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                           unsigned size)
{
    BCM57766State *s = opaque;
    uint32_t a = addr & ~3u, v = val;

    if (addr >= BGE_REGS_SIZE) {
        uint32_t off = bge_sram_win(s, addr);
        unsigned i;

        trace_bcm57766_sram_write(off, val);
        for (i = 0; i < size; i++) {
            s->sram[(off + i) & (BGE_SRAM_SIZE - 1)] = val >> (i * 8);
        }
        return;
    }
    if (size < 4) {
        uint32_t shift = (addr & 3) * 8;
        uint32_t mask = ((1u << (size * 8)) - 1) << shift;

        v = (bge_reg_peek(s, a) & ~mask) | ((v << shift) & mask);
    }
    bge_reg_write(s, a, v);
}

static const MemoryRegionOps bge_mmio_ops = {
    .read = bge_mmio_read,
    .write = bge_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* ------------------------------------------------------------------ */
/* device                                                              */

static NetClientInfo net_bge_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = bge_can_receive,
    .receive = bge_receive,
    .link_status_changed = bge_set_link_status,
};

static void bge_realize(PCIDevice *d, Error **errp)
{
    BCM57766State *s = BCM57766(d);
    DeviceState *dev = DEVICE(d);
    uint8_t *mac;

    switch (s->device_id) {
    case 0x1686:            /* BCM57766 */
        s->chipid = 0x57766001;
        break;
    case 0x1682:            /* BCM57762 */
    case 0x16b4:            /* BCM57765 */
        s->chipid = 0x57785100;
        break;
    default:
        error_setg(errp, "bcm57766: device-id 0x%04x is not a BCM57762 "
                   "(0x1682), BCM57765 (0x16b4) or BCM57766 (0x1686)",
                   s->device_id);
        return;
    }
    pci_set_word(d->config + PCI_DEVICE_ID, s->device_id);
    pci_set_word(d->config + PCI_SUBSYSTEM_ID, s->device_id);
    d->config[PCI_REVISION_ID] = s->chipid & 0xff;

    d->config_read = bge_config_read;
    d->config_write = bge_config_write;
    d->config[PCI_INTERRUPT_PIN] = 1;
    d->config[PCI_CACHE_LINE_SIZE] = 0x10;

    memory_region_init_io(&s->mmio, OBJECT(s), &bge_mmio_ops, s,
                          "bcm57766-mmio", BGE_MMIO_SIZE);
    pci_register_bar(d, 0, PCI_BASE_ADDRESS_SPACE_MEMORY |
                     PCI_BASE_ADDRESS_MEM_TYPE_64 |
                     PCI_BASE_ADDRESS_MEM_PREFETCH, &s->mmio);

    /* the real parts' capability layout: PM 0x48, MSI 0x58, PCIe 0xac */
    if (pci_pm_init(d, 0x48, errp) < 0) {
        return;
    }
    if (msi_init(d, 0x58, 1, true, false, errp) < 0) {
        return;
    }
    if (pci_is_express(d) && pcie_endpoint_cap_init(d, 0xac) < 0) {
        error_setg(errp, "bcm57766: cannot add the PCIe capability");
        return;
    }

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    mac = s->conf.macaddr.a;
    if (pci_is_express(d)) {
        pcie_dev_ser_num_init(d, 0x100,
                              ((uint64_t)mac[0] << 56) | ((uint64_t)mac[1] << 48) |
                              ((uint64_t)mac[2] << 40) | 0xfffe000000ULL |
                              ((uint64_t)mac[3] << 16) | (mac[4] << 8) | mac[5]);
    }

    s->sram = g_malloc0(BGE_SRAM_SIZE);
    s->scratch = g_malloc0(BGE_SCRATCH_SIZE);
    s->nvram = g_malloc(BGE_NVRAM_SIZE);
    s->txbuf = g_malloc(BGE_TXBUF_SIZE);
    s->an_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bge_an_done, s);
    s->coal_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bge_coal_fire, s);
    s->boot_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bge_boot_done, s);
    s->fw_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bge_fw_started, s);

    s->nic = qemu_new_nic(&net_bge_info, &s->conf,
                          object_get_typename(OBJECT(d)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), mac);
    bge_nvram_build(s);
}

static void bge_exit(PCIDevice *d)
{
    BCM57766State *s = BCM57766(d);

    timer_free(s->an_timer);
    timer_free(s->coal_timer);
    timer_free(s->boot_timer);
    timer_free(s->fw_timer);
    g_free(s->sram);
    g_free(s->scratch);
    g_free(s->nvram);
    g_free(s->txbuf);
    qemu_del_nic(s->nic);
    msi_uninit(d);
    if (pci_is_express(d)) {
        pcie_cap_exit(d);
    }
}

static void bge_reset_hold(Object *obj, ResetType type)
{
    BCM57766State *s = BCM57766(obj);

    timer_del(s->an_timer);
    bge_phy_defaults(s);
    s->phy_link = false;
    s->phy_an_busy = false;
    bge_core_reset(s, true);
    bge_phy_restart_an(s);
}

static void bge_instance_init(Object *obj)
{
    BCM57766State *s = BCM57766(obj);

    device_add_bootindex_property(obj, &s->conf.bootindex,
                                  "bootindex", "/ethernet-phy@0",
                                  DEVICE(obj));
}

static const VMStateDescription vmstate_bge = {
    .name = "bcm57766",
    .unmigratable = 1,
};

static const Property bge_properties[] = {
    DEFINE_NIC_PROPERTIES(BCM57766State, conf),
    DEFINE_PROP_UINT16("device-id", BCM57766State, device_id, 0x1686),
    DEFINE_PROP_UINT32("link-delay-ms", BCM57766State, link_delay_ms, 100),
};

static void bge_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = bge_realize;
    k->exit = bge_exit;
    k->vendor_id = PCI_VENDOR_ID_BROADCOM;
    k->device_id = 0x1686;
    k->revision = 0x01;
    k->subsystem_vendor_id = PCI_VENDOR_ID_BROADCOM;
    k->subsystem_id = 0x1686;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    rc->phases.hold = bge_reset_hold;
    dc->desc = "Broadcom BCM57766/57765/57762 PCIe Gigabit Ethernet";
    dc->vmsd = &vmstate_bge;
    device_class_set_props(dc, bge_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo bge_info = {
    .name          = TYPE_BCM57766,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(BCM57766State),
    .class_init    = bge_class_init,
    .instance_init = bge_instance_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { },
    },
};

static void bge_register_types(void)
{
    type_register_static(&bge_info);
}

type_init(bge_register_types)
