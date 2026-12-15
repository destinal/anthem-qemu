/*
 * QEMU Qualcomm Atheros AR8171 / AR8161 / Killer E2200 family (AR816x/AR817x)
 * PCI Express gigabit Ethernet controller
 *
 * Copyright (c) 2026 The Anthem authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Written from what the Linux alx and FreeBSD alc(4) drivers do with the
 * chip; there is no public datasheet.  No other QEMU model is close, so this
 * is written from scratch.
 *
 * What is modelled (MODEL-ar8171.md has the long version):
 *  - PCI 1969:10a1 (AR8171) by default; the "device-id" property selects
 *    the AR8161 (0x1091), Killer E2200 (0xe091), E2400 (0xe0a1) or E2500
 *    (0xe0b1); revision 0x10 (AR816x rev B0);
 *  - BAR0, 256 KiB of 64-bit memory: the register file, with the PCI
 *    configuration space mirrored at 0x000-0x1ff as the drivers expect, and
 *    the MSI-X table (0x2000) and PBA (0x3000);
 *  - PCIe endpoint, power management, MSI and 16-vector MSI-X capabilities;
 *    per-queue MSI-X vectors through MSI_MAP_TBL1/2;
 *  - the station address loaded from the "OTP" (the QEMU MAC) at power-on
 *    and again on an SLD (TWSI/eFuse) reload request;
 *  - the internal gigabit PHY behind the MDIO register, clause-22 registers,
 *    the vendor debug registers (0x1d/0x1e) and the extended (MMD) registers
 *    through EXT_MDIO; auto-negotiation that links at 1000 Mbit/s full
 *    duplex, the PHY-specific status register 0x11 and the PHY interrupt
 *    (0x12/0x13) feeding ISR bit 12;
 *  - four TX priority rings of 16-byte TPDs, the RX free ring (RFD, 8-byte
 *    buffer addresses) and the RX return ring (RRD, 16 bytes) that the chip
 *    fills, frames spread over several RFDs when they do not fit one buffer;
 *  - TX checksum offload (the AR816x IP/TCP/UDP flags and the "custom"
 *    start/offset checksum), TSO (LSOv1 for IPv4, LSOv2 for IPv6) and VLAN
 *    tag insertion; RX checksum verification (RRD protocol id and error
 *    bits) and VLAN tag stripping;
 *  - unicast, broadcast, 64-bit multicast hash and promiscuous RX filters;
 *  - ISR/IMR with the "disable" bit 31, interrupt moderation timers,
 *    INTx, MSI and MSI-X;
 *  - the MAC statistics: read-to-clear MIB registers at 0x1700 and the SMB
 *    block DMA'd to the host (periodic SMB timer or DMA_CFG.SMB_NOW), and the
 *    CMB (TX consumer index written to the host);
 *  - MAC reset (MASTER bit 0) with the AR816x "RFD producer clears" handshake.
 * Not modelled: RSS (one RX queue), header split, wake-on-LAN, ASPM and the
 * PCIe/serdes/oscillator registers beyond storing them, EEPROM/flash.
 */

#include "qemu/osdep.h"
#include <zlib.h> /* for crc32 */
#include "qemu/units.h"
#include "qemu/range.h"
#include "qapi/error.h"
#include "hw/net/mii.h"

#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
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
#include "net_tx_pkt.h"
#include "system/system.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_AR8171 "ar8171"
OBJECT_DECLARE_SIMPLE_TYPE(AR8171State, AR8171)

#define PCI_VENDOR_ID_ATHEROS_L1    0x1969
#define AR_DEV_AR8161       0x1091
#define AR_DEV_AR8171       0x10a1
#define AR_DEV_E2200        0xe091
#define AR_DEV_E2400        0xe0a1
#define AR_DEV_E2500        0xe0b1
#define AR_PCI_REVISION     0x10    /* AR816x rev B0 (revision >> 3 == 2) */

#define AR_BAR0_SIZE        (256 * KiB)
#define AR_REGS_SIZE        0x2000
#define AR_MSIX_TABLE       0x2000
#define AR_MSIX_PBA         0x3000
#define AR_MSIX_VECTORS     16
#define AR_CFG_MIRROR       0x200   /* MMIO 0x000-0x1ff = PCI config space */

/* Capability layout of the real parts (Linux reads DEV_CTRL at 0x60). */
#define AR_CAP_PM           0x40
#define AR_CAP_MSI          0x48
#define AR_CAP_EXP          0x58
#define AR_CAP_MSIX         0x70

/* Registers (FreeBSD if_alcreg.h names, Linux reg.h names in comments). */
enum {
    R_EEPROM_LD     = 0x0204,   /* EFLD */
    R_SLD           = 0x0218,
    R_PDLL_TRNS1    = 0x1104,
    R_PM_CFG        = 0x12f8,   /* PMCTRL */
    R_MASTER        = 0x1400,
    R_IM_TIMER      = 0x1408,   /* IRQ_MODU_TIMER */
    R_GPHY_CFG      = 0x140c,   /* PHY_CTRL */
    R_IDLE_STATUS   = 0x1410,   /* MAC_STS */
    R_MDIO          = 0x1414,
    R_PHY_STATUS    = 0x1418,
    R_SERDES        = 0x1424,
    R_LPI_CTL       = 0x1440,
    R_EXT_MDIO      = 0x1448,   /* MDIO_EXTN */
    R_MAC_CFG       = 0x1480,   /* MAC_CTRL */
    R_PAR0          = 0x1488,   /* STAD0 */
    R_PAR1          = 0x148c,   /* STAD1 */
    R_MAR0          = 0x1490,   /* HASH_TBL0 */
    R_MAR1          = 0x1494,
    R_FRAME_SIZE    = 0x149c,   /* MTU */
    R_WOL_CFG       = 0x14a0,
    R_TD_PRI2_LO    = 0x14e0,
    R_TD_PRI3_LO    = 0x14e4,
    R_SRAM_RX_FIFO_LEN = 0x1524,
    R_SRAM_TX_FIFO_LEN = 0x152c,
    R_DMA_BLOCK     = 0x1534,   /* SRAM9 */
    R_RX_BASE_HI    = 0x1540,
    R_TX_BASE_HI    = 0x1544,
    R_SMB_BASE_HI   = 0x1548,
    R_SMB_BASE_LO   = 0x154c,
    R_RD0_HEAD_LO   = 0x1550,   /* RFD_ADDR_LO */
    R_RD_RING_CNT   = 0x1560,
    R_RX_BUF_SIZE   = 0x1564,
    R_RRD0_HEAD_LO  = 0x1568,
    R_RRD_RING_CNT  = 0x1578,
    R_TD_PRI1_LO    = 0x157c,
    R_TD_PRI0_LO    = 0x1580,
    R_TD_RING_CNT   = 0x1584,
    R_CMB_BASE_LO   = 0x1588,
    R_TXQ_CFG       = 0x1590,
    R_RXQ_CFG       = 0x15a0,
    R_DMA_CFG       = 0x15c0,
    R_SMB_STAT_TIMER = 0x15c4,
    R_CMB_TD_THRESH = 0x15c8,
    R_CMB_TX_TIMER  = 0x15cc,
    R_MSI_MAP_TBL1  = 0x15d0,
    R_MSI_ID_MAP    = 0x15d4,
    R_MSI_MAP_TBL2  = 0x15d8,
    R_RFD_PIDX      = 0x15e0,   /* MBOX_RD0_PROD_IDX, 16 bits */
    R_TPD_PIDX01    = 0x15f0,   /* PRI1 in 15..0, PRI0 in 31..16 */
    R_TPD_CIDX01    = 0x15f4,
    R_RFD_CIDX      = 0x15f8,   /* MBOX_RD01_CONS_IDX */
    R_ISR           = 0x1600,
    R_IMR           = 0x1604,
    R_TPD_PIDX23    = 0x1618,   /* PRI3 in 15..0, PRI2 in 31..16 */
    R_TPD_CIDX23    = 0x161c,
    R_MIB_BASE      = 0x1700,
    R_DRV           = 0x1804,
    R_CLK_GATING    = 0x1814,
    R_MSI_RETRANS   = 0x1920,
    R_MISC          = 0x19c0,
};

#define MIB_WORDS           50      /* struct smb: 24 RX, 25 TX, "updated" */
#define R_MIB_END           (R_MIB_BASE + 4 * MIB_WORDS)
enum {
    MIB_RX_OK = 0, MIB_RX_BCAST, MIB_RX_MCAST, MIB_RX_PAUSE, MIB_RX_CTRL,
    MIB_RX_FCS_ERR, MIB_RX_LEN_ERR, MIB_RX_BYTES, MIB_RX_RUNT, MIB_RX_FRAG,
    MIB_RX_64, MIB_RX_127, MIB_RX_255, MIB_RX_511, MIB_RX_1023, MIB_RX_1518,
    MIB_RX_MAX, MIB_RX_OV_SZ, MIB_RX_OV_RXF, MIB_RX_OV_RRD, MIB_RX_ALIGN,
    MIB_RX_BC_BYTES, MIB_RX_MC_BYTES, MIB_RX_ERR_ADDR,
    MIB_TX_OK, MIB_TX_BCAST, MIB_TX_MCAST, MIB_TX_PAUSE, MIB_TX_EXC_DEFER,
    MIB_TX_CTRL, MIB_TX_DEFER, MIB_TX_BYTES, MIB_TX_64, MIB_TX_127,
    MIB_TX_255, MIB_TX_511, MIB_TX_1023, MIB_TX_1518, MIB_TX_MAX,
    MIB_TX_SINGLE_COL, MIB_TX_MULTI_COL, MIB_TX_LATE_COL, MIB_TX_ABORT_COL,
    MIB_TX_UNDERRUN, MIB_TX_TRD_EOP, MIB_TX_LEN_ERR, MIB_TX_TRUNC,
    MIB_TX_BC_BYTES, MIB_TX_MC_BYTES, MIB_UPDATED,
};

/* MASTER */
#define MASTER_RESET            0x00000001u
#define MASTER_IM_TX_TIMER_ENB  0x00000400u     /* Linux IRQMOD1_EN */
#define MASTER_IM_RX_TIMER_ENB  0x00000800u     /* Linux IRQMOD2_EN */
#define MASTER_INTR_RD_CLR      0x00004000u
#define MASTER_CHIP_MASK        0x7fff0000u

/* GPHY_CFG */
#define GPHY_EXT_RESET          0x0001u         /* DSPRST_OUT: PHY running */
#define GPHY_PHY_IDDQ           0x0080u
#define GPHY_PWDOWN_HW          0x4000u

/* MDIO */
#define MDIO_DATA_MASK          0x0000ffffu
#define MDIO_REG_SHIFT          16
#define MDIO_OP_READ            0x00200000u
#define MDIO_OP_EXECUTE         0x00800000u
#define MDIO_OP_BUSY            0x08000000u
#define MDIO_MODE_EXT           0x40000000u

/* SLD / EEPROM_LD */
#define SLD_START               0x00000800u
#define SLD_PROGRESS            0x00001000u
#define EEPROM_LD_START         0x00000001u

/* MAC_CFG */
#define MAC_TX_ENB              0x00000001u
#define MAC_RX_ENB              0x00000002u
#define MAC_TX_AUTO_PAD         0x00000080u
#define MAC_VLAN_TAG_STRIP      0x00004000u
#define MAC_PROMISC             0x00008000u
#define MAC_ALLMULTI            0x02000000u
#define MAC_BCAST               0x04000000u

/* DMA_CFG */
#define DMA_CFG_CMB_ENB         0x00100000u
#define DMA_CFG_SMB_ENB         0x00200000u
#define DMA_CFG_SMB_DIS         0x01000000u
#define DMA_CFG_SMB_NOW         0x80000000u

#define TXQ_CFG_ENB             0x00000020u
#define RXQ_CFG_QUEUE0_ENB      0x80000000u
#define DMA_BLOCK_LOAD          0x00000001u

/* ISR / IMR */
#define INTR_SMB                0x00000001u
#define INTR_RD0_UNDERRUN       0x00000010u
#define INTR_TX_PKT1            0x00000020u
#define INTR_TX_PKT2            0x00000040u
#define INTR_TX_PKT3            0x00000080u
#define INTR_GPHY               0x00001000u
#define INTR_TX_PKT0            0x00008000u
#define INTR_RX_PKT0            0x00010000u
#define INTR_DIS_INT            0x80000000u

/* TPD word 1 */
#define TPD_CSUM_START_MASK     0x000000ffu     /* custom: start, 2-byte units */
#define TPD_L4HDR_OFF_MASK      0x000000ffu     /* byte units */
#define TPD_CUSTOM_CSUM         0x00000100u
#define TPD_IPCSUM              0x00000200u
#define TPD_TCPCSUM             0x00000400u
#define TPD_UDPCSUM             0x00000800u
#define TPD_LSO_EN              0x00001000u
#define TPD_LSO_V2              0x00002000u
#define TPD_INS_VLAN_TAG        0x00008000u
#define TPD_CSUM_OFF_SHIFT      18              /* custom: offset, 2-byte units */
#define TPD_MSS_SHIFT           18
#define TPD_MSS_MASK            0x1fffu
#define TPD_EOP                 0x80000000u

/* RRD */
#define RRD_NOR_SHIFT           16
#define RRD_SI_SHIFT            20
#define RRD_PID_SHIFT           16
#define RRD_ERR_L4              0x00004000u
#define RRD_ERR_IPV4            0x00008000u
#define RRD_VLAN_TAG            0x00010000u
#define RRD_OLD_PID_SHIFT       17
#define RRD_BCAST               0x04000000u
#define RRD_MCAST               0x08000000u
#define RRD_UPDATED             0x80000000u
enum {
    RRD_PID_NONIP = 0, RRD_PID_IPV4 = 1, RRD_PID_IPV6TCP = 2,
    RRD_PID_IPV4TCP = 3, RRD_PID_IPV6UDP = 4, RRD_PID_IPV4UDP = 5,
    RRD_PID_IPV6 = 6,
};

/* PHY: the internal Atheros gigabit PHY (FreeBSD atphy "F1", model 7). */
#define PHY_ID1                 0x004d
#define PHY_ID2                 0xd074
#define PHY_SSR                 0x11    /* PHY-specific status */
#define PHY_IER                 0x12
#define PHY_ISR                 0x13
#define PHY_DBG_ADDR            0x1d
#define PHY_DBG_DATA            0x1e
#define SSR_SPEED_1000          0x8000
#define SSR_SPEED_100           0x4000
#define SSR_DUPLEX              0x2000
#define SSR_RESOLVED            0x0800
#define SSR_LINK                0x0400
#define PHY_INT_LINK_UP         0x0400
#define PHY_INT_LINK_DOWN       0x0800
#define PHY_DBG_REGS            64
#define PHY_EXT_REGS            32

#define AR_AN_DELAY_NS          (300 * SCALE_MS)
#define AR_MAX_TX_DESC          64      /* TPDs in one frame before we give up */
#define AR_TXBUF_SIZE           (64 * KiB + 64)
#define AR_RXBUF_SIZE           (16 * KiB)
#define AR_MIN_FRAME            60
#define AR_MAX_RX_SEGS          15      /* RRD "number of RFDs" is 4 bits */

typedef struct AR8171PhyExt {
    uint16_t dev;
    uint16_t reg;
    uint16_t val;
} AR8171PhyExt;

struct AR8171State {
    PCIDevice parent_obj;

    NICState *nic;
    NICConf conf;
    MemoryRegion bar0;
    MemoryRegion mmio;

    uint16_t device_id;

    uint32_t regs[AR_REGS_SIZE / 4];
    uint32_t mib[MIB_WORDS];

    /* Interrupts */
    uint32_t isr;               /* includes INTR_DIS_INT */
    bool irq_level;
    bool vec_level[AR_MSIX_VECTORS];
    uint32_t im_pending;
    QEMUTimer *im_timer;
    QEMUTimer *smb_timer;

    /* DMA engine positions (the chip's internal consumers/producer) */
    uint16_t rfd_cons;
    uint16_t rrd_prod;
    uint16_t tpd_cons[4];

    /* PHY */
    uint16_t phy[32];
    uint16_t phy_dbg[PHY_DBG_REGS];
    AR8171PhyExt phy_ext[PHY_EXT_REGS];
    uint32_t phy_ext_n;
    uint16_t phy_isr;
    bool phy_an_done;
    bool link_reported;
    QEMUTimer *an_timer;

    uint8_t *txbuf;
    uint8_t *rxbuf;
    struct NetTxPkt *tx_pkt;
};

/* ------------------------------------------------------------------ */
/* Helpers */

static inline uint32_t ar_r(AR8171State *s, hwaddr r)
{
    return s->regs[r >> 2];
}

static inline void ar_w(AR8171State *s, hwaddr r, uint32_t v)
{
    s->regs[r >> 2] = v;
}

static bool ar_bus_master(AR8171State *s)
{
    return PCI_DEVICE(s)->config[PCI_COMMAND] & PCI_COMMAND_MASTER;
}

static void ar_mac_from_otp(AR8171State *s)
{
    const uint8_t *m = s->conf.macaddr.a;

    /* "00-0B-6A-F6-00-DC: STAD0=6AF600DC, STAD1=000B" */
    ar_w(s, R_PAR0, ldl_be_p(m + 2));
    ar_w(s, R_PAR1, lduw_be_p(m));
}

/* ------------------------------------------------------------------ */
/* Interrupts */

/* Which ISR bits a given MSI-X vector carries (MSI_MAP_TBL1/2). */
static int ar_msix_vector_of(AR8171State *s, int bit)
{
    uint32_t t1 = ar_r(s, R_MSI_MAP_TBL1), t2 = ar_r(s, R_MSI_MAP_TBL2);

    switch (bit) {
    case 16: case 17: case 18: case 19:         /* RX queues 0-3 */
        return (t1 >> ((bit - 16) * 4)) & 0xf;
    case 15:                                    /* TX queue 0 */
        return (t1 >> 16) & 0xf;
    case 5:                                     /* TX queue 1 */
        return (t1 >> 20) & 0xf;
    case 6:                                     /* TX queue 2 */
        return (t2 >> 16) & 0xf;
    case 7:                                     /* TX queue 3 */
        return (t2 >> 20) & 0xf;
    case 27: case 28: case 29: case 30:         /* RX queues 4-7 */
        return (t2 >> ((bit - 27) * 4)) & 0xf;
    default:
        return 0;                               /* everything else */
    }
}

static void ar_update_irq(AR8171State *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint32_t pend = s->isr & ar_r(s, R_IMR) & ~INTR_DIS_INT;
    bool level = pend && !(s->isr & INTR_DIS_INT);

    trace_ar8171_irq(s->isr, ar_r(s, R_IMR), level);

    if (msix_enabled(d)) {
        bool vl[AR_MSIX_VECTORS] = { false };
        int v;

        if (level) {
            for (int bit = 0; bit < 31; bit++) {
                if (pend & (1u << bit)) {
                    vl[ar_msix_vector_of(s, bit)] = true;
                }
            }
        }
        /*
         * One message when a vector gets a cause; Linux masks the vector,
         * clears ISR and unmasks it, so a cause that comes while it is masked
         * is left pending in the PBA and delivered on unmask.
         */
        for (v = 0; v < AR_MSIX_VECTORS; v++) {
            if (vl[v] && !s->vec_level[v]) {
                msix_notify(d, v);
            }
            s->vec_level[v] = vl[v];
        }
        pci_set_irq(d, 0);
    } else if (msi_enabled(d)) {
        if (level && !s->irq_level) {
            msi_notify(d, 0);
        }
        pci_set_irq(d, 0);
    } else {
        pci_set_irq(d, level);
    }
    s->irq_level = level;
}

static void ar_raise(AR8171State *s, uint32_t bits)
{
    s->isr |= bits;
    ar_update_irq(s);
}

/*
 * Interrupt moderation: MASTER bits 10/11 enable the two 16-bit halves of
 * IM_TIMER, in 2 us ticks.  Linux uses the low half (200 us), FreeBSD the
 * high half (100 us).  A completion starts the timer and the cause shows up
 * in ISR when it expires.
 */
static int64_t ar_moderation_ns(AR8171State *s)
{
    uint32_t m = ar_r(s, R_MASTER), t = ar_r(s, R_IM_TIMER);
    uint32_t ticks = 0;

    if (m & MASTER_IM_TX_TIMER_ENB) {
        ticks = MAX(ticks, t & 0xffff);
    }
    if (m & MASTER_IM_RX_TIMER_ENB) {
        ticks = MAX(ticks, t >> 16);
    }
    return (int64_t)ticks * 2000;
}

static void ar_raise_moderated(AR8171State *s, uint32_t bits)
{
    int64_t delay = ar_moderation_ns(s);

    if (!delay) {
        ar_raise(s, bits);
        return;
    }
    s->im_pending |= bits;
    if (!timer_pending(s->im_timer)) {
        timer_mod(s->im_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay);
    }
}

static void ar_im_fire(void *opaque)
{
    AR8171State *s = opaque;
    uint32_t bits = s->im_pending;

    s->im_pending = 0;
    if (bits) {
        ar_raise(s, bits);
    }
}

/* ------------------------------------------------------------------ */
/* Statistics: MIB registers and the SMB block */

static void ar_mib_size(AR8171State *s, int base, size_t len)
{
    int i = len <= 64 ? 0 : len <= 127 ? 1 : len <= 255 ? 2 : len <= 511 ? 3 :
            len <= 1023 ? 4 : len <= 1518 ? 5 : 6;

    s->mib[base + i]++;
}

static void ar_smb_dump(AR8171State *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    dma_addr_t a = ((uint64_t)ar_r(s, R_SMB_BASE_HI) << 32) |
                   ar_r(s, R_SMB_BASE_LO);
    uint32_t blk[MIB_WORDS];
    int i;

    if (!ar_bus_master(s) || !a) {
        return;
    }
    for (i = 0; i < MIB_WORDS; i++) {
        blk[i] = cpu_to_le32(s->mib[i]);
    }
    blk[MIB_UPDATED] = cpu_to_le32(1);
    pci_dma_write(d, a, blk, sizeof(blk));
    memset(s->mib, 0, sizeof(s->mib));
    trace_ar8171_smb(a);
    ar_raise(s, INTR_SMB);
}

static void ar_smb_arm(AR8171State *s)
{
    uint32_t dma = ar_r(s, R_DMA_CFG);
    uint32_t ticks = ar_r(s, R_SMB_STAT_TIMER) & 0xffffff;

    if ((dma & DMA_CFG_SMB_ENB) && !(dma & DMA_CFG_SMB_DIS) && ticks) {
        if (!timer_pending(s->smb_timer)) {
            timer_mod(s->smb_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                      (int64_t)ticks * 2000);
        }
    } else {
        timer_del(s->smb_timer);
    }
}

static void ar_smb_fire(void *opaque)
{
    AR8171State *s = opaque;

    ar_smb_dump(s);
    ar_smb_arm(s);
}

/* ------------------------------------------------------------------ */
/* PHY */

static bool ar_phy_powered(AR8171State *s)
{
    uint32_t g = ar_r(s, R_GPHY_CFG);

    return (g & GPHY_EXT_RESET) && !(g & (GPHY_PHY_IDDQ | GPHY_PWDOWN_HW));
}

/* Speed the link comes up at: what both sides advertise, or forced. */
static int ar_phy_speed(AR8171State *s, bool *fd)
{
    uint16_t bmcr = s->phy[MII_BMCR];

    if (bmcr & MII_BMCR_AUTOEN) {
        uint16_t gb = s->phy[MII_CTRL1000], an = s->phy[MII_ANAR];

        if (gb & MII_CTRL1000_FULL) {
            *fd = true;
            return 1000;
        }
        if (gb & MII_CTRL1000_HALF) {
            *fd = false;
            return 1000;
        }
        if (an & MII_ANAR_TXFD) {
            *fd = true;
            return 100;
        }
        if (an & MII_ANAR_TX) {
            *fd = false;
            return 100;
        }
        if (an & MII_ANAR_10FD) {
            *fd = true;
            return 10;
        }
        if (an & MII_ANAR_10) {
            *fd = false;
            return 10;
        }
        return 0;
    }
    *fd = bmcr & MII_BMCR_FD;
    if (bmcr & MII_BMCR_SPEED1000) {
        return 1000;
    }
    return (bmcr & MII_BMCR_SPEED100) ? 100 : 10;
}

static bool ar_link_up(AR8171State *s, int *speed, bool *fd)
{
    int sp;
    bool f;

    if (qemu_get_queue(s->nic)->link_down || !s->phy_an_done ||
        !ar_phy_powered(s) ||
        (s->phy[MII_BMCR] & (MII_BMCR_PDOWN | MII_BMCR_ISOLATE))) {
        return false;
    }
    sp = ar_phy_speed(s, &f);
    if (!sp) {
        return false;
    }
    if (speed) {
        *speed = sp;
    }
    if (fd) {
        *fd = f;
    }
    return true;
}

static void ar_phy_irq(AR8171State *s)
{
    if (s->phy_isr & s->phy[PHY_IER]) {
        ar_raise(s, INTR_GPHY);
    }
}

static void ar_update_link(AR8171State *s)
{
    int speed = 0;
    bool fd = false;
    bool up = ar_link_up(s, &speed, &fd);

    if (up != s->link_reported) {
        s->link_reported = up;
        trace_ar8171_link(up, speed, fd);
        s->phy_isr |= up ? PHY_INT_LINK_UP : PHY_INT_LINK_DOWN;
        ar_phy_irq(s);
    }
}

static void ar_phy_restart_an(AR8171State *s)
{
    s->phy_an_done = false;
    ar_update_link(s);
    timer_mod(s->an_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              AR_AN_DELAY_NS);
}

static void ar_an_done(void *opaque)
{
    AR8171State *s = opaque;

    s->phy_an_done = true;
    ar_update_link(s);
}

static void ar_phy_reset(AR8171State *s)
{
    uint16_t ier = s->phy[PHY_IER];
    bool keep_ier = s->phy[MII_PHYID1] == PHY_ID1;  /* not at power-on */

    memset(s->phy, 0, sizeof(s->phy));
    s->phy[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_FD | MII_BMCR_SPEED1000;
    s->phy[MII_PHYID1] = PHY_ID1;
    s->phy[MII_PHYID2] = PHY_ID2;
    s->phy[MII_ANAR] = MII_ANAR_PAUSE_ASYM | MII_ANAR_PAUSE | MII_ANAR_TXFD |
                       MII_ANAR_TX | MII_ANAR_10FD | MII_ANAR_10 |
                       MII_ANAR_CSMACD;
    s->phy[MII_CTRL1000] = MII_CTRL1000_FULL | MII_CTRL1000_HALF;
    s->phy[MII_EXTSTAT] = MII_EXTSTAT_1000T_FD | MII_EXTSTAT_1000T_HD;
    /* A soft (BMCR) reset leaves the vendor interrupt enables alone. */
    s->phy[PHY_IER] = keep_ier ? ier : 0;
    ar_phy_restart_an(s);
}

/* Full PHY reset (GPHY_CFG reset released, or power-on). */
static void ar_phy_power_on(AR8171State *s)
{
    s->phy[MII_PHYID1] = 0;
    memset(s->phy_dbg, 0, sizeof(s->phy_dbg));
    memset(s->phy_ext, 0, sizeof(s->phy_ext));
    s->phy_ext_n = 0;
    s->phy_isr = 0;
    ar_phy_reset(s);
}

static uint16_t ar_phy_read(AR8171State *s, int reg)
{
    int speed = 0;
    bool fd = false;
    bool up = ar_link_up(s, &speed, &fd);
    uint16_t v;

    switch (reg) {
    case MII_BMSR:
        v = MII_BMSR_100TX_FD | MII_BMSR_100TX_HD | MII_BMSR_10T_FD |
            MII_BMSR_10T_HD | MII_BMSR_EXTSTAT | MII_BMSR_MFPS |
            MII_BMSR_AUTONEG | MII_BMSR_EXTCAP;
        if (s->phy_an_done && (s->phy[MII_BMCR] & MII_BMCR_AUTOEN)) {
            v |= MII_BMSR_AN_COMP;
        }
        if (up) {
            v |= MII_BMSR_LINK_ST;
        }
        return v;
    case MII_ANLPAR:
        if (!up || !(s->phy[MII_BMCR] & MII_BMCR_AUTOEN)) {
            return 0;
        }
        /* The partner (slirp's "switch") offers everything, with pause. */
        return MII_ANLPAR_ACK | MII_ANLPAR_PAUSE | MII_ANLPAR_TXFD |
               MII_ANLPAR_TX | MII_ANLPAR_10FD | MII_ANLPAR_10 |
               MII_ANLPAR_CSMACD;
    case MII_ANER:
        return up ? MII_ANER_NWAY : 0;
    case MII_STAT1000:
        if (!up || !(s->phy[MII_BMCR] & MII_BMCR_AUTOEN)) {
            return 0;
        }
        return MII_STAT1000_FULL | MII_STAT1000_HALF | MII_STAT1000_LOK |
               MII_STAT1000_ROK;
    case PHY_SSR:
        if (!up) {
            return 0;
        }
        v = SSR_RESOLVED | SSR_LINK;
        v |= speed == 1000 ? SSR_SPEED_1000 : speed == 100 ? SSR_SPEED_100 : 0;
        v |= fd ? SSR_DUPLEX : 0;
        return v;
    case PHY_ISR:
        /* Read to clear; the MAC's GPHY cause goes with it. */
        v = s->phy_isr;
        s->phy_isr = 0;
        if (s->isr & INTR_GPHY) {
            s->isr &= ~INTR_GPHY;
            ar_update_irq(s);
        }
        return v;
    case PHY_DBG_DATA:
        return s->phy_dbg[s->phy[PHY_DBG_ADDR] % PHY_DBG_REGS];
    default:
        return s->phy[reg];
    }
}

static void ar_phy_write(AR8171State *s, int reg, uint16_t val)
{
    switch (reg) {
    case MII_BMCR:
        if (val & MII_BMCR_RESET) {
            /* The rest of the value applies once the reset is done. */
            ar_phy_reset(s);
            s->phy[MII_BMCR] = val & ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
            ar_phy_restart_an(s);
            return;
        }
        s->phy[MII_BMCR] = val & ~MII_BMCR_ANRESTART;
        if ((val & MII_BMCR_ANRESTART) || !(val & MII_BMCR_AUTOEN)) {
            ar_phy_restart_an(s);
        } else {
            ar_update_link(s);
        }
        return;
    case MII_BMSR:
    case MII_PHYID1:
    case MII_PHYID2:
    case MII_ANLPAR:
    case MII_ANER:
    case MII_STAT1000:
    case MII_EXTSTAT:
    case PHY_SSR:
    case PHY_ISR:
        return;
    case MII_ANAR:
    case MII_CTRL1000:
        s->phy[reg] = val;
        return;
    case PHY_IER:
        s->phy[reg] = val;
        ar_phy_irq(s);
        return;
    case PHY_DBG_DATA:
        s->phy_dbg[s->phy[PHY_DBG_ADDR] % PHY_DBG_REGS] = val;
        return;
    default:
        s->phy[reg] = val;
        return;
    }
}

static AR8171PhyExt *ar_phy_ext_find(AR8171State *s, uint16_t dev,
                                     uint16_t reg, bool create)
{
    uint32_t i;

    for (i = 0; i < s->phy_ext_n; i++) {
        if (s->phy_ext[i].dev == dev && s->phy_ext[i].reg == reg) {
            return &s->phy_ext[i];
        }
    }
    if (!create || s->phy_ext_n >= PHY_EXT_REGS) {
        return NULL;
    }
    s->phy_ext[s->phy_ext_n] = (AR8171PhyExt){ dev, reg, 0 };
    return &s->phy_ext[s->phy_ext_n++];
}

static uint16_t ar_phy_ext_read(AR8171State *s, uint16_t dev, uint16_t reg)
{
    AR8171PhyExt *e;

    /* Devices in package: PCS (3) and auto-negotiation (7). */
    if (reg == 5) {
        return (1 << 3) | (1 << 7);
    }
    if (reg == 6) {
        return 0;
    }
    e = ar_phy_ext_find(s, dev, reg, false);
    return e ? e->val : 0;
}

static void ar_phy_ext_write(AR8171State *s, uint16_t dev, uint16_t reg,
                             uint16_t val)
{
    AR8171PhyExt *e = ar_phy_ext_find(s, dev, reg, true);

    if (e) {
        e->val = val;
    }
}

/* MDIO commands complete at once: EXECUTE and BUSY are never seen set. */
static void ar_mdio(AR8171State *s, uint32_t v)
{
    int reg = (v >> MDIO_REG_SHIFT) & 0x1f;
    uint32_t ext = ar_r(s, R_EXT_MDIO);
    uint16_t dev = (ext >> 16) & 0x1f, ereg = ext & 0xffff;
    uint16_t data = v & MDIO_DATA_MASK;

    if (v & MDIO_OP_READ) {
        data = (v & MDIO_MODE_EXT) ? ar_phy_ext_read(s, dev, ereg)
                                   : ar_phy_read(s, reg);
    } else if (v & MDIO_MODE_EXT) {
        ar_phy_ext_write(s, dev, ereg, data);
    } else {
        ar_phy_write(s, reg, data);
    }
    trace_ar8171_mdio(!!(v & MDIO_OP_READ), !!(v & MDIO_MODE_EXT),
                      (v & MDIO_MODE_EXT) ? ereg : reg, data);
    ar_w(s, R_MDIO, (v & ~(MDIO_OP_EXECUTE | MDIO_OP_BUSY | MDIO_DATA_MASK)) |
         data);
}

/* ------------------------------------------------------------------ */
/* TX */

static bool ar_tx_enabled(AR8171State *s)
{
    return (ar_r(s, R_TXQ_CFG) & TXQ_CFG_ENB) &&
           (ar_r(s, R_MAC_CFG) & MAC_TX_ENB) && ar_bus_master(s);
}

static const hwaddr ar_tpd_lo[4] = {
    R_TD_PRI0_LO, R_TD_PRI1_LO, R_TD_PRI2_LO, R_TD_PRI3_LO
};
static const uint32_t ar_tx_intr[4] = {
    INTR_TX_PKT0, INTR_TX_PKT1, INTR_TX_PKT2, INTR_TX_PKT3
};

static uint16_t ar_tpd_pidx(AR8171State *s, int q)
{
    switch (q) {
    case 0:
        return ar_r(s, R_TPD_PIDX01) >> 16;
    case 1:
        return ar_r(s, R_TPD_PIDX01) & 0xffff;
    case 2:
        return ar_r(s, R_TPD_PIDX23) >> 16;
    default:
        return ar_r(s, R_TPD_PIDX23) & 0xffff;
    }
}

static void ar_set_tpd_cidx(AR8171State *s, int q, uint16_t v)
{
    hwaddr r = q < 2 ? R_TPD_CIDX01 : R_TPD_CIDX23;
    uint32_t cur = ar_r(s, r);

    if (q & 1) {
        cur = (cur & 0xffff0000u) | v;
    } else {
        cur = (cur & 0x0000ffffu) | ((uint32_t)v << 16);
    }
    ar_w(s, r, cur);
}

static void ar_tx_free_frag(void *context, void *base, size_t len)
{
}

/* Ones' complement sum from 'start' to the end, stored at 'off'. */
static void ar_tx_custom_csum(uint8_t *p, size_t len, size_t start,
                              size_t off)
{
    uint16_t c;

    if (start >= len || off + 2 > len) {
        return;
    }
    c = net_checksum_finish(net_checksum_add(len - start, p + start));
    stw_be_p(p + off, c);
}

/*
 * The AR816x checksum flags: IPCSUM rewrites the IPv4 header checksum;
 * TCPCSUM/UDPCSUM sum from the TPD's L4 header offset to the end of the IP
 * payload, including what the driver left in the checksum field.  FreeBSD
 * (and the BSD stacks generally) leave the pseudo-header sum there, so a
 * driver that does not would fail here as it would on a chip that relies on
 * it.
 */
static void ar_tx_flag_csum(uint8_t *p, size_t len, uint32_t w1)
{
    int l3 = ETH_HLEN, l4def, l4, off;
    size_t end;
    uint16_t et, c;

    if (len < ETH_HLEN + 20) {
        return;
    }
    et = lduw_be_p(p + 12);
    if (et == ETH_P_VLAN) {
        et = lduw_be_p(p + 16);
        l3 += 4;
    }
    if (et == ETH_P_IP) {
        int ihl = (p[l3] & 0xf) * 4;

        if (ihl < 20 || l3 + ihl > len) {
            return;
        }
        end = MIN(len, (size_t)l3 + lduw_be_p(p + l3 + 2));
        if (w1 & TPD_IPCSUM) {
            stw_be_p(p + l3 + 10, 0);
            stw_be_p(p + l3 + 10, net_raw_checksum(p + l3, ihl));
        }
        l4def = l3 + ihl;
    } else if (et == ETH_P_IPV6 && l3 + 40 <= len) {
        end = MIN(len, (size_t)l3 + 40 + lduw_be_p(p + l3 + 4));
        l4def = l3 + 40;
    } else {
        return;
    }
    if (!(w1 & (TPD_TCPCSUM | TPD_UDPCSUM))) {
        return;
    }
    l4 = (w1 & TPD_L4HDR_OFF_MASK) ? (int)(w1 & TPD_L4HDR_OFF_MASK) : l4def;
    off = l4 + ((w1 & TPD_TCPCSUM) ? 16 : 6);
    if (off + 2 > end) {
        return;
    }
    c = net_checksum_finish(net_checksum_add(end - l4, p + l4));
    if ((w1 & TPD_UDPCSUM) && !c) {
        c = 0xffff;
    }
    stw_be_p(p + off, c);
}

static void ar_tx_stats(AR8171State *s, const uint8_t *p, size_t len)
{
    s->mib[MIB_TX_OK]++;
    s->mib[MIB_TX_BYTES] += len;
    if (is_broadcast_ether_addr(p)) {
        s->mib[MIB_TX_BCAST]++;
        s->mib[MIB_TX_BC_BYTES] += len;
    } else if (is_multicast_ether_addr(p)) {
        s->mib[MIB_TX_MCAST]++;
        s->mib[MIB_TX_MC_BYTES] += len;
    }
    ar_mib_size(s, MIB_TX_64, len + 4);
}

/* Sends the frame gathered in txbuf; w1 is the first TPD's flags word. */
static void ar_tx_frame(AR8171State *s, size_t len, uint32_t w1,
                        uint16_t vtag)
{
    NetClientState *nc = qemu_get_queue(s->nic);
    uint8_t *p = s->txbuf;

    if (len < ETH_HLEN) {
        s->mib[MIB_TX_LEN_ERR]++;
        return;
    }
    if ((w1 & TPD_INS_VLAN_TAG) && len + 4 <= AR_TXBUF_SIZE) {
        memmove(p + 16, p + 12, len - 12);
        stw_be_p(p + 12, ETH_P_VLAN);
        stw_be_p(p + 14, vtag);
        len += 4;
    }

    if (w1 & TPD_LSO_EN) {
        uint32_t mss = (w1 >> TPD_MSS_SHIFT) & TPD_MSS_MASK;

        net_tx_pkt_reset(s->tx_pkt, ar_tx_free_frag, NULL);
        if (mss && net_tx_pkt_add_raw_fragment(s->tx_pkt, p, len) &&
            net_tx_pkt_parse(s->tx_pkt) &&
            net_tx_pkt_build_vheader(s->tx_pkt, true, true, mss)) {
            net_tx_pkt_update_ip_checksums(s->tx_pkt);
            trace_ar8171_tso(len, mss);
            net_tx_pkt_send(s->tx_pkt, nc);
            ar_tx_stats(s, p, len);
        } else {
            s->mib[MIB_TX_LEN_ERR]++;
        }
        net_tx_pkt_reset(s->tx_pkt, ar_tx_free_frag, NULL);
        return;
    }

    if (w1 & TPD_CUSTOM_CSUM) {
        ar_tx_custom_csum(p, len, (w1 & TPD_CSUM_START_MASK) * 2,
                          ((w1 >> TPD_CSUM_OFF_SHIFT) & 0xff) * 2);
    } else if (w1 & (TPD_IPCSUM | TPD_TCPCSUM | TPD_UDPCSUM)) {
        ar_tx_flag_csum(p, len, w1);
    }

    if (len < AR_MIN_FRAME && (ar_r(s, R_MAC_CFG) & MAC_TX_AUTO_PAD)) {
        memset(p + len, 0, AR_MIN_FRAME - len);
        len = AR_MIN_FRAME;
    }
    trace_ar8171_tx(len, w1);
    qemu_send_packet(nc, p, len);
    ar_tx_stats(s, p, len);
}

/* Sends every complete frame between the chip's consumer and the producer. */
static void ar_tx_ring(AR8171State *s, int q)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint32_t cnt = ar_r(s, R_TD_RING_CNT) & 0xffff;
    dma_addr_t base = ((uint64_t)ar_r(s, R_TX_BASE_HI) << 32) |
                      ar_r(s, ar_tpd_lo[q]);
    uint16_t prod, cons;
    bool sent = false;

    if (!ar_tx_enabled(s) || !cnt || !base) {
        return;
    }
    prod = ar_tpd_pidx(s, q) % cnt;
    cons = s->tpd_cons[q] % cnt;

    while (cons != prod) {
        uint16_t idx = cons;
        uint32_t w0 = 0, w1 = 0, first_w1 = 0, n;
        uint64_t addr = 0;
        uint16_t vtag = 0;
        size_t len = 0;
        bool eop = false, overflow = false;

        for (n = 0; idx != prod && n < AR_MAX_TX_DESC; n++) {
            dma_addr_t da = base + (dma_addr_t)idx * 16;
            uint32_t blen;

            ldl_le_pci_dma(d, da, &w0, MEMTXATTRS_UNSPECIFIED);
            ldl_le_pci_dma(d, da + 4, &w1, MEMTXATTRS_UNSPECIFIED);
            ldq_le_pci_dma(d, da + 8, &addr, MEMTXATTRS_UNSPECIFIED);
            idx = (idx + 1) % cnt;
            if (n == 0) {
                first_w1 = w1;
                vtag = bswap16(w0 >> 16);
                /* LSOv2: the first TPD carries only the packet length. */
                if ((w1 & (TPD_LSO_EN | TPD_LSO_V2)) ==
                    (TPD_LSO_EN | TPD_LSO_V2)) {
                    if (w1 & TPD_EOP) {
                        eop = true;
                        break;
                    }
                    continue;
                }
            }
            blen = w0 & 0xffff;
            if (len + blen > AR_TXBUF_SIZE - 4) {
                overflow = true;
            } else if (blen) {
                pci_dma_read(d, addr, s->txbuf + len, blen);
                len += blen;
            }
            if (w1 & TPD_EOP) {
                eop = true;
                break;
            }
        }
        if (!eop) {
            if (n >= AR_MAX_TX_DESC) {
                /* A frame with no end: drop what we have and move on. */
                s->mib[MIB_TX_UNDERRUN]++;
                cons = idx;
                continue;
            }
            break;      /* the driver has not posted the rest yet */
        }
        cons = idx;
        if (overflow) {
            s->mib[MIB_TX_TRUNC]++;
        } else {
            ar_tx_frame(s, len, first_w1, vtag);
        }
        sent = true;
    }

    if (cons != s->tpd_cons[q] || sent) {
        s->tpd_cons[q] = cons;
        ar_set_tpd_cidx(s, q, cons);
        if (q == 0 && (ar_r(s, R_DMA_CFG) & DMA_CFG_CMB_ENB)) {
            dma_addr_t cmb = ((uint64_t)ar_r(s, R_RX_BASE_HI) << 32) |
                             ar_r(s, R_CMB_BASE_LO);
            if (ar_r(s, R_CMB_BASE_LO)) {
                stl_le_pci_dma(d, cmb, cons, MEMTXATTRS_UNSPECIFIED);
            }
        }
        ar_raise_moderated(s, ar_tx_intr[q]);
    }
}

static void ar_tx_all(AR8171State *s)
{
    for (int q = 0; q < 4; q++) {
        ar_tx_ring(s, q);
    }
}

/* ------------------------------------------------------------------ */
/* RX */

static bool ar_rx_enabled(AR8171State *s)
{
    return (ar_r(s, R_MAC_CFG) & MAC_RX_ENB) &&
           (ar_r(s, R_RXQ_CFG) & RXQ_CFG_QUEUE0_ENB) && ar_bus_master(s);
}

static uint32_t ar_rfd_avail(AR8171State *s)
{
    uint32_t cnt = ar_r(s, R_RD_RING_CNT) & 0xfff;
    uint32_t prod = ar_r(s, R_RFD_PIDX) & 0xffff;

    if (!cnt) {
        return 0;
    }
    prod %= cnt;
    return (prod + cnt - s->rfd_cons % cnt) % cnt;
}

static uint32_t ar_rx_buf_size(AR8171State *s)
{
    uint32_t b = ar_r(s, R_RX_BUF_SIZE) & 0xffff;

    return b ? b : 1536;
}

static bool ar_can_receive(NetClientState *nc)
{
    AR8171State *s = qemu_get_nic_opaque(nc);

    if (!ar_rx_enabled(s)) {
        return true;    /* frames are dropped */
    }
    if (ar_rfd_avail(s)) {
        return true;
    }
    ar_raise(s, INTR_RD0_UNDERRUN);
    return false;
}

/* 0 to drop, else 1 (unicast), RRD_BCAST or RRD_MCAST. */
static uint32_t ar_rx_filter(AR8171State *s, const uint8_t *buf)
{
    uint32_t mac = ar_r(s, R_MAC_CFG);
    uint8_t own[ETH_ALEN];

    if (is_broadcast_ether_addr(buf)) {
        return (mac & (MAC_BCAST | MAC_PROMISC)) ? RRD_BCAST : 0;
    }
    if (is_multicast_ether_addr(buf)) {
        uint32_t crc = net_crc32(buf, ETH_ALEN);
        uint32_t h = ar_r(s, (crc >> 31) ? R_MAR1 : R_MAR0);

        if ((mac & (MAC_PROMISC | MAC_ALLMULTI)) ||
            (h & (1u << ((crc >> 26) & 0x1f)))) {
            return RRD_MCAST;
        }
        return 0;
    }
    stw_be_p(own, ar_r(s, R_PAR1));
    stl_be_p(own + 2, ar_r(s, R_PAR0));
    if (!memcmp(buf, own, ETH_ALEN) || (mac & MAC_PROMISC)) {
        return 1;
    }
    return 0;
}

static bool ar_l4_ok(uint8_t *p, size_t len, int l4off, int proto,
                     uint32_t pseudo, bool v4)
{
    if (v4 && proto == IP_PROTO_UDP && lduw_be_p(p + l4off + 6) == 0) {
        return true;    /* IPv4 UDP without a checksum */
    }
    pseudo += net_checksum_add(len - l4off, p + l4off);
    return net_checksum_finish(pseudo) == 0;
}

/*
 * The RRD protocol id (Linux word2 PID, FreeBSD's older 3-bit field in the
 * status word) and the IP/L4 checksum error bits, as the chip computes them
 * whether or not MAC_CFG.RXCSUM_ENB is set.
 */
static void ar_rx_csum(uint8_t *p, size_t len, uint32_t *pid, uint32_t *st)
{
    uint16_t et;
    int l3 = ETH_HLEN, l4, proto;
    uint32_t pseudo;

    *pid = RRD_PID_NONIP;
    if (len < ETH_HLEN + 20) {
        return;
    }
    et = lduw_be_p(p + 12);
    if (et == ETH_P_VLAN) {
        et = lduw_be_p(p + 16);
        l3 += 4;
    }
    if (et == ETH_P_IP) {
        int ihl = (p[l3] & 0xf) * 4;
        int tot = lduw_be_p(p + l3 + 2);

        *st |= 1u << RRD_OLD_PID_SHIFT;
        *pid = RRD_PID_IPV4;
        if (ihl < 20 || l3 + ihl > len || l3 + tot > len || tot < ihl) {
            *st |= RRD_ERR_IPV4;
            return;
        }
        if (net_raw_checksum(p + l3, ihl)) {
            *st |= RRD_ERR_IPV4;
        }
        if (lduw_be_p(p + l3 + 6) & 0x3fff) {
            return;     /* fragment: no L4 check */
        }
        proto = p[l3 + 9];
        l4 = l3 + ihl;
        len = l3 + tot;
        pseudo = net_checksum_add(8, p + l3 + 12) + proto + (len - l4);
        if (proto == IP_PROTO_TCP && len - l4 >= 20) {
            *pid = RRD_PID_IPV4TCP;
        } else if (proto == IP_PROTO_UDP && len - l4 >= 8) {
            *pid = RRD_PID_IPV4UDP;
        } else {
            return;
        }
        if (!ar_l4_ok(p, len, l4, proto, pseudo, true)) {
            *st |= RRD_ERR_L4;
        }
    } else if (et == ETH_P_IPV6) {
        int plen;

        *st |= (uint32_t)RRD_PID_IPV6 << RRD_OLD_PID_SHIFT;
        *pid = RRD_PID_IPV6;
        if (l3 + 40 > len) {
            return;
        }
        plen = lduw_be_p(p + l3 + 4);
        proto = p[l3 + 6];
        l4 = l3 + 40;
        if (l4 + plen > len) {
            return;
        }
        len = l4 + plen;
        pseudo = net_checksum_add(32, p + l3 + 8) + proto + plen;
        if (proto == IP_PROTO_TCP && plen >= 20) {
            *pid = RRD_PID_IPV6TCP;
        } else if (proto == IP_PROTO_UDP && plen >= 8) {
            *pid = RRD_PID_IPV6UDP;
        } else {
            return;
        }
        if (!ar_l4_ok(p, len, l4, proto, pseudo, false)) {
            *st |= RRD_ERR_L4;
        }
    }
}

static ssize_t ar_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    AR8171State *s = qemu_get_nic_opaque(nc);
    PCIDevice *d = PCI_DEVICE(s);
    uint32_t rfd_cnt = ar_r(s, R_RD_RING_CNT) & 0xfff;
    uint32_t rrd_cnt = ar_r(s, R_RRD_RING_CNT) & 0xfff;
    dma_addr_t rfd_base = ((uint64_t)ar_r(s, R_RX_BASE_HI) << 32) |
                          ar_r(s, R_RD0_HEAD_LO);
    dma_addr_t rrd_base = ((uint64_t)ar_r(s, R_RX_BASE_HI) << 32) |
                          ar_r(s, R_RRD0_HEAD_LO);
    uint32_t bufsz = ar_rx_buf_size(s);
    uint8_t *f = s->rxbuf;
    uint32_t cast, pid = 0, st = 0, w2 = 0, nsegs, len, off, i, idx;
    dma_addr_t rrd;

    if (!ar_rx_enabled(s) || size < ETH_HLEN || !rfd_cnt || !rrd_cnt) {
        return size;
    }
    /* FRAME_SIZE (Linux "MTU") counts the header, a VLAN tag and the FCS. */
    if (size > AR_RXBUF_SIZE - 8 ||
        (ar_r(s, R_FRAME_SIZE) && size > ar_r(s, R_FRAME_SIZE))) {
        s->mib[MIB_RX_OV_SZ]++;
        return size;
    }
    cast = ar_rx_filter(s, buf);
    if (!cast) {
        s->mib[MIB_RX_ERR_ADDR]++;
        return size;
    }

    memcpy(f, buf, size);
    len = size;
    if ((ar_r(s, R_MAC_CFG) & MAC_VLAN_TAG_STRIP) && len >= ETH_HLEN + 4 &&
        lduw_be_p(f + 12) == ETH_P_VLAN) {
        /* The tag is stored as it was on the wire (big-endian). */
        w2 |= bswap16(lduw_be_p(f + 14));
        st |= RRD_VLAN_TAG;
        memmove(f + 12, f + 16, len - 16);
        len -= 4;
    }
    if (len < AR_MIN_FRAME) {
        memset(f + len, 0, AR_MIN_FRAME - len);
        len = AR_MIN_FRAME;
    }
    ar_rx_csum(f, len, &pid, &st);
    /* The chip stores the FCS after the frame and counts it in the length. */
    stl_le_p(f + len, crc32(0, f, len));
    len += 4;

    nsegs = DIV_ROUND_UP(len, bufsz);
    if (nsegs > AR_MAX_RX_SEGS) {
        s->mib[MIB_RX_OV_SZ]++;
        return size;
    }
    if (ar_rfd_avail(s) < nsegs) {
        trace_ar8171_rx_no_rfd(s->rfd_cons, ar_r(s, R_RFD_PIDX) & 0xffff);
        ar_raise(s, INTR_RD0_UNDERRUN);
        return 0;       /* queued until the driver posts buffers */
    }

    idx = s->rfd_cons % rfd_cnt;
    for (i = 0, off = 0; i < nsegs; i++) {
        uint64_t a;
        uint32_t chunk = MIN(bufsz, len - off);

        ldq_le_pci_dma(d, rfd_base + (dma_addr_t)((idx + i) % rfd_cnt) * 8,
                       &a, MEMTXATTRS_UNSPECIFIED);
        pci_dma_write(d, a, f + off, chunk);
        off += chunk;
    }

    rrd = rrd_base + (dma_addr_t)(s->rrd_prod % rrd_cnt) * 16;
    w2 |= pid << RRD_PID_SHIFT;
    st |= len | (cast == 1 ? 0 : cast) | RRD_UPDATED;
    stl_le_pci_dma(d, rrd, (idx << RRD_SI_SHIFT) | (nsegs << RRD_NOR_SHIFT),
                   MEMTXATTRS_UNSPECIFIED);
    stl_le_pci_dma(d, rrd + 4, 0, MEMTXATTRS_UNSPECIFIED);
    stl_le_pci_dma(d, rrd + 8, w2, MEMTXATTRS_UNSPECIFIED);
    /* The status word with the "updated" bit goes last. */
    stl_le_pci_dma(d, rrd + 12, st, MEMTXATTRS_UNSPECIFIED);
    trace_ar8171_rx(s->rrd_prod % rrd_cnt, idx, nsegs, len, st);

    s->rfd_cons = (idx + nsegs) % rfd_cnt;
    s->rrd_prod = (s->rrd_prod + 1) % rrd_cnt;
    ar_w(s, R_RFD_CIDX, (ar_r(s, R_RFD_CIDX) & 0xffff0000u) | s->rfd_cons);

    s->mib[MIB_RX_OK]++;
    s->mib[MIB_RX_BYTES] += len - 4;
    if (cast == RRD_BCAST) {
        s->mib[MIB_RX_BCAST]++;
        s->mib[MIB_RX_BC_BYTES] += len - 4;
    } else if (cast == RRD_MCAST) {
        s->mib[MIB_RX_MCAST]++;
        s->mib[MIB_RX_MC_BYTES] += len - 4;
    }
    ar_mib_size(s, MIB_RX_64, len);

    ar_raise_moderated(s, INTR_RX_PKT0);
    return size;
}

static void ar_flush_rx(AR8171State *s)
{
    if (ar_rx_enabled(s) && ar_rfd_avail(s)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void ar_set_link_status(NetClientState *nc)
{
    AR8171State *s = qemu_get_nic_opaque(nc);

    ar_update_link(s);
}

/* ------------------------------------------------------------------ */
/* Register file */

/* DMA_BLOCK load: the chip latches the ring bases and starts from 0. */
static void ar_load_rings(AR8171State *s)
{
    s->rfd_cons = 0;
    s->rrd_prod = 0;
    memset(s->tpd_cons, 0, sizeof(s->tpd_cons));
    ar_w(s, R_TPD_CIDX01, 0);
    ar_w(s, R_TPD_CIDX23, 0);
    ar_w(s, R_RFD_CIDX, 0);
    trace_ar8171_load_rings();
}

/*
 * MASTER.RESET resets the MAC and its DMA engines: rings, mailboxes, queue
 * and MAC enables, interrupt state and the statistics.  The PHY, the PCIe
 * side and the ring/interrupt configuration registers are kept (Linux does
 * not rewrite MSI_MAP_TBL after a link-down reset).
 */
static void ar_mac_reset(AR8171State *s)
{
    trace_ar8171_mac_reset();
    timer_del(s->im_timer);
    timer_del(s->smb_timer);
    s->im_pending = 0;
    s->isr = 0;
    ar_w(s, R_IMR, 0);
    ar_w(s, R_MAC_CFG, 0);
    ar_w(s, R_TXQ_CFG, 0);
    ar_w(s, R_RXQ_CFG, 0);
    ar_w(s, R_DMA_CFG, 0);
    ar_w(s, R_RFD_PIDX, 0);         /* the AR816x reset handshake polls this */
    ar_w(s, R_TPD_PIDX01, 0);
    ar_w(s, R_TPD_PIDX23, 0);
    ar_w(s, R_WOL_CFG, 0);
    ar_load_rings(s);
    memset(s->mib, 0, sizeof(s->mib));
    ar_mac_from_otp(s);
    ar_update_irq(s);
}

static uint32_t ar_reg_read(AR8171State *s, hwaddr off)
{
    uint32_t v;

    if (off < AR_CFG_MIRROR) {
        return pci_get_long(PCI_DEVICE(s)->config + off);
    }
    switch (off) {
    case R_IDLE_STATUS:
        return 0;       /* everything is idle at once */
    case R_ISR:
        v = s->isr;
        if (ar_r(s, R_MASTER) & MASTER_INTR_RD_CLR) {
            s->isr &= INTR_DIS_INT;
            ar_update_irq(s);
        }
        return v;
    case R_PHY_STATUS:
        return ar_link_up(s, NULL, NULL) ? 1 : 0;
    default:
        break;
    }
    if (off >= R_MIB_BASE && off < R_MIB_END) {
        int i = (off - R_MIB_BASE) / 4;

        v = s->mib[i];
        s->mib[i] = 0;      /* read to clear */
        return v;
    }
    return ar_r(s, off);
}

static void ar_write_config(PCIDevice *d, uint32_t addr, uint32_t val,
                            int len);

static void ar_reg_write(AR8171State *s, hwaddr off, uint32_t val,
                         uint32_t mask)
{
    uint32_t old = ar_r(s, off);
    uint32_t v = (old & ~mask) | (val & mask);

    if (off < AR_CFG_MIRROR) {
        for (int i = 0; i < 4; i++) {
            if (mask & (0xffu << (i * 8))) {
                ar_write_config(PCI_DEVICE(s), off + i,
                                (val >> (i * 8)) & 0xff, 1);
            }
        }
        return;
    }
    if (off >= R_MIB_BASE && off < R_MIB_END) {
        return;
    }

    switch (off) {
    case R_SLD:
        ar_w(s, off, v & ~(SLD_START | SLD_PROGRESS));
        if (v & SLD_START) {
            /* TWSI/eFuse reload: the station address comes back. */
            ar_mac_from_otp(s);
            trace_ar8171_sld();
        }
        return;
    case R_EEPROM_LD:
        /* No EEPROM or flash: EXIST bits stay 0, a load ends at once. */
        ar_w(s, off, v & ~(EEPROM_LD_START | 0x00000720u));
        return;
    case R_MASTER:
        ar_w(s, off, (v & ~(MASTER_RESET | MASTER_CHIP_MASK)) |
             (old & MASTER_CHIP_MASK));
        if (v & MASTER_RESET) {
            ar_mac_reset(s);
        }
        return;
    case R_GPHY_CFG:
        ar_w(s, off, v);
        if (!(old & GPHY_EXT_RESET) && (v & GPHY_EXT_RESET)) {
            ar_phy_power_on(s);
        } else {
            ar_update_link(s);
        }
        return;
    case R_MDIO:
        ar_w(s, off, v);
        if (v & MDIO_OP_EXECUTE) {
            ar_mdio(s, v);
        }
        return;
    case R_MAC_CFG:
    case R_TXQ_CFG:
    case R_RXQ_CFG:
        ar_w(s, off, v);
        ar_tx_all(s);
        ar_flush_rx(s);
        return;
    case R_DMA_BLOCK:
        ar_w(s, off, v & ~DMA_BLOCK_LOAD);
        if (v & DMA_BLOCK_LOAD) {
            ar_load_rings(s);
        }
        return;
    case R_DMA_CFG:
        ar_w(s, off, v & ~DMA_CFG_SMB_NOW);
        if (v & DMA_CFG_SMB_NOW) {
            ar_smb_dump(s);
        }
        ar_smb_arm(s);
        return;
    case R_SMB_STAT_TIMER:
        ar_w(s, off, v);
        timer_del(s->smb_timer);
        ar_smb_arm(s);
        return;
    case R_RFD_PIDX:
        ar_w(s, off, v & 0xffff);
        ar_flush_rx(s);
        return;
    case R_TPD_PIDX01:
    case R_TPD_PIDX23: {
        int qlo = off == R_TPD_PIDX01 ? 1 : 3, qhi = qlo - 1;

        ar_w(s, off, v);
        if (mask & 0xffff0000u) {
            ar_tx_ring(s, qhi);
        }
        if (mask & 0x0000ffffu) {
            ar_tx_ring(s, qlo);
        }
        return;
    }
    case R_TPD_CIDX01:
    case R_TPD_CIDX23:
    case R_RFD_CIDX:
    case R_IDLE_STATUS:
    case R_PHY_STATUS:
        return;         /* read-only */
    case R_ISR: {
        /* Bits 30..0 are write-1-to-clear, bit 31 is the disable switch. */
        uint32_t clr = val & mask & ~INTR_DIS_INT;

        s->isr &= ~clr;
        if (mask & INTR_DIS_INT) {
            s->isr = (s->isr & ~INTR_DIS_INT) | (val & INTR_DIS_INT);
        }
        if ((clr & INTR_GPHY) && (s->phy_isr & s->phy[PHY_IER])) {
            s->isr |= INTR_GPHY;    /* level from the PHY */
        }
        ar_update_irq(s);
        return;
    }
    case R_IMR:
    case R_MSI_MAP_TBL1:
    case R_MSI_MAP_TBL2:
        ar_w(s, off, v);
        ar_update_irq(s);
        return;
    default:
        ar_w(s, off, v);
        return;
    }
}

static uint64_t ar_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    AR8171State *s = opaque;
    hwaddr a = addr & ~3;
    unsigned sh = (addr & 3) * 8;
    uint64_t v;

    v = ar_reg_read(s, a) >> sh;
    if (sh + size * 8 > 32) {
        v |= (uint64_t)ar_reg_read(s, a + 4) << (32 - sh);
    }
    v &= size == 8 ? UINT64_MAX : ((1ULL << (size * 8)) - 1);
    trace_ar8171_mmio_read(addr, size, v);
    return v;
}

static void ar_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    AR8171State *s = opaque;
    hwaddr a = addr & ~3;
    unsigned sh = (addr & 3) * 8;
    uint64_t m = size == 8 ? UINT64_MAX : ((1ULL << (size * 8)) - 1);

    trace_ar8171_mmio_write(addr, size, val);
    ar_reg_write(s, a, (uint32_t)(val << sh), (uint32_t)(m << sh));
    if (sh + size * 8 > 32) {
        ar_reg_write(s, a + 4, (uint32_t)(val >> (32 - sh)),
                     (uint32_t)(m >> (32 - sh)));
    }
}

static const MemoryRegionOps ar_mmio_ops = {
    .read = ar_mmio_read,
    .write = ar_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 8,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 4,
    },
};

/* ------------------------------------------------------------------ */
/* Device */

static void ar_reset_hold(Object *obj, ResetType type)
{
    AR8171State *s = AR8171(obj);
    PCIDevice *d = PCI_DEVICE(s);

    trace_ar8171_reset();
    timer_del(s->im_timer);
    timer_del(s->smb_timer);
    timer_del(s->an_timer);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->mib, 0, sizeof(s->mib));
    memset(s->vec_level, 0, sizeof(s->vec_level));
    s->isr = 0;
    s->irq_level = false;
    s->im_pending = 0;
    s->rfd_cons = 0;
    s->rrd_prod = 0;
    memset(s->tpd_cons, 0, sizeof(s->tpd_cons));

    ar_w(s, R_MASTER, ((uint32_t)AR_PCI_REVISION << 16) |
         ((uint32_t)(s->device_id & 0x7f) << 24));
    ar_w(s, R_GPHY_CFG, GPHY_EXT_RESET);        /* PHY out of reset */
    ar_w(s, R_SRAM_RX_FIFO_LEN, 15360 / 8);
    ar_w(s, R_SRAM_TX_FIFO_LEN, 15360 / 8);
    ar_w(s, R_FRAME_SIZE, 1522);
    ar_mac_from_otp(s);

    s->link_reported = false;
    ar_phy_power_on(s);
    pci_set_irq(d, 0);
}

static void ar_write_config(PCIDevice *d, uint32_t addr, uint32_t val,
                            int len)
{
    AR8171State *s = AR8171(d);

    pci_default_write_config(d, addr, val, len);

    if (range_covers_byte(addr, len, PCI_COMMAND) &&
        (d->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        ar_tx_all(s);
        ar_flush_rx(s);
    }
}

static NetClientInfo net_ar8171_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = ar_can_receive,
    .receive = ar_receive,
    .link_status_changed = ar_set_link_status,
};

static void ar_realize(PCIDevice *d, Error **errp)
{
    AR8171State *s = AR8171(d);
    DeviceState *dev = DEVICE(d);
    uint8_t *mac;
    int v;

    switch (s->device_id) {
    case AR_DEV_AR8161:
    case AR_DEV_AR8171:
    case AR_DEV_E2200:
    case AR_DEV_E2400:
    case AR_DEV_E2500:
        break;
    default:
        error_setg(errp, "ar8171: device-id 0x%04x is not an AR8161/AR8171/"
                   "E2200/E2400/E2500 (0x1091, 0x10a1, 0xe091, 0xe0a1, 0xe0b1)",
                   s->device_id);
        return;
    }
    pci_set_word(d->config + PCI_DEVICE_ID, s->device_id);
    pci_set_word(d->config + PCI_SUBSYSTEM_ID, s->device_id);

    d->config_write = ar_write_config;
    d->config[PCI_INTERRUPT_PIN] = 1;
    d->config[PCI_CACHE_LINE_SIZE] = 0x10;

    memory_region_init(&s->bar0, OBJECT(s), "ar8171-bar0", AR_BAR0_SIZE);
    memory_region_init_io(&s->mmio, OBJECT(s), &ar_mmio_ops, s,
                          "ar8171-mmio", AR_REGS_SIZE);
    memory_region_add_subregion(&s->bar0, 0, &s->mmio);
    pci_register_bar(d, 0, PCI_BASE_ADDRESS_SPACE_MEMORY |
                     PCI_BASE_ADDRESS_MEM_TYPE_64, &s->bar0);

    if (pci_pm_init(d, AR_CAP_PM, errp) < 0) {
        return;
    }
    if (msi_init(d, AR_CAP_MSI, 1, true, false, errp) < 0) {
        return;
    }
    if (pcie_endpoint_cap_v1_init(d, AR_CAP_EXP) < 0) {
        error_setg(errp, "ar8171: cannot add the PCIe capability");
        return;
    }
    if (msix_init(d, AR_MSIX_VECTORS, &s->bar0, 0, AR_MSIX_TABLE,
                  &s->bar0, 0, AR_MSIX_PBA, AR_CAP_MSIX, errp) < 0) {
        return;
    }
    for (v = 0; v < AR_MSIX_VECTORS; v++) {
        msix_vector_use(d, v);
    }

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    mac = s->conf.macaddr.a;
    pcie_dev_ser_num_init(d, 0x100,
                          ((uint64_t)mac[0] << 56) | ((uint64_t)mac[1] << 48) |
                          ((uint64_t)mac[2] << 40) | 0xfffe000000ULL |
                          ((uint64_t)mac[3] << 16) | (mac[4] << 8) | mac[5]);

    s->txbuf = g_malloc(AR_TXBUF_SIZE);
    s->rxbuf = g_malloc(AR_RXBUF_SIZE);
    net_tx_pkt_init(&s->tx_pkt, 1);

    s->an_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ar_an_done, s);
    s->im_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ar_im_fire, s);
    s->smb_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ar_smb_fire, s);

    s->nic = qemu_new_nic(&net_ar8171_info, &s->conf,
                          object_get_typename(OBJECT(d)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), mac);
}

static void ar_exit(PCIDevice *d)
{
    AR8171State *s = AR8171(d);

    timer_free(s->an_timer);
    timer_free(s->im_timer);
    timer_free(s->smb_timer);
    net_tx_pkt_uninit(s->tx_pkt);
    g_free(s->txbuf);
    g_free(s->rxbuf);
    qemu_del_nic(s->nic);
    for (int v = 0; v < AR_MSIX_VECTORS; v++) {
        msix_vector_unuse(d, v);
    }
    msix_uninit(d, &s->bar0, &s->bar0);
    msi_uninit(d);
    pcie_cap_exit(d);
}

static void ar_instance_init(Object *obj)
{
    AR8171State *s = AR8171(obj);

    device_add_bootindex_property(obj, &s->conf.bootindex,
                                  "bootindex", "/ethernet-phy@0",
                                  DEVICE(obj));
}

static const VMStateDescription vmstate_ar8171_phy_ext = {
    .name = "ar8171/phy-ext",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(dev, AR8171PhyExt),
        VMSTATE_UINT16(reg, AR8171PhyExt),
        VMSTATE_UINT16(val, AR8171PhyExt),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_ar8171 = {
    .name = "ar8171",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, AR8171State),
        VMSTATE_MSIX(parent_obj, AR8171State),
        VMSTATE_UINT32_ARRAY(regs, AR8171State, AR_REGS_SIZE / 4),
        VMSTATE_UINT32_ARRAY(mib, AR8171State, MIB_WORDS),
        VMSTATE_UINT32(isr, AR8171State),
        VMSTATE_BOOL(irq_level, AR8171State),
        VMSTATE_BOOL_ARRAY(vec_level, AR8171State, AR_MSIX_VECTORS),
        VMSTATE_UINT32(im_pending, AR8171State),
        VMSTATE_TIMER_PTR(im_timer, AR8171State),
        VMSTATE_TIMER_PTR(smb_timer, AR8171State),
        VMSTATE_UINT16(rfd_cons, AR8171State),
        VMSTATE_UINT16(rrd_prod, AR8171State),
        VMSTATE_UINT16_ARRAY(tpd_cons, AR8171State, 4),
        VMSTATE_UINT16_ARRAY(phy, AR8171State, 32),
        VMSTATE_UINT16_ARRAY(phy_dbg, AR8171State, PHY_DBG_REGS),
        VMSTATE_STRUCT_ARRAY(phy_ext, AR8171State, PHY_EXT_REGS, 1,
                             vmstate_ar8171_phy_ext, AR8171PhyExt),
        VMSTATE_UINT32(phy_ext_n, AR8171State),
        VMSTATE_UINT16(phy_isr, AR8171State),
        VMSTATE_BOOL(phy_an_done, AR8171State),
        VMSTATE_BOOL(link_reported, AR8171State),
        VMSTATE_TIMER_PTR(an_timer, AR8171State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property ar_properties[] = {
    DEFINE_NIC_PROPERTIES(AR8171State, conf),
    DEFINE_PROP_UINT16("device-id", AR8171State, device_id, AR_DEV_AR8171),
};

static void ar_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = ar_realize;
    k->exit = ar_exit;
    k->vendor_id = PCI_VENDOR_ID_ATHEROS_L1;
    k->device_id = AR_DEV_AR8171;
    k->revision = AR_PCI_REVISION;
    k->subsystem_vendor_id = PCI_VENDOR_ID_ATHEROS_L1;
    k->subsystem_id = AR_DEV_AR8171;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    rc->phases.hold = ar_reset_hold;
    dc->desc = "Qualcomm Atheros AR8171/AR8161/Killer E2200 PCIe Gigabit "
               "Ethernet";
    dc->vmsd = &vmstate_ar8171;
    device_class_set_props(dc, ar_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo ar8171_info = {
    .name          = TYPE_AR8171,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(AR8171State),
    .class_init    = ar_class_init,
    .instance_init = ar_instance_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { },
    },
};

static void ar8171_register_types(void)
{
    type_register_static(&ar8171_info);
}

type_init(ar8171_register_types)
