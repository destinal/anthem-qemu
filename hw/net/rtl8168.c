/*
 * QEMU Realtek RTL8168F/G/H (RTL8111F/G/H) PCI Express gigabit Ethernet
 * controller
 *
 * Copyright (c) 2026 The Anthem authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Written from Realtek's public RTL8111/8168 datasheets and from what the
 * Linux r8169 and OpenBSD re(4) drivers do with the chip.  QEMU's rtl8139
 * is a different (pre-C+ register map) chip and is not used here.
 *
 * What is modelled (see MODEL-rtl8111.md and MODEL-rtl8168h.md):
 *  - three chip revisions, chosen with the "hwrev" property (TxConfig bits
 *    30..20): 0x480 RTL8168F/8111F (the default; Linux RTL_GIGA_MAC_VER_35,
 *    OpenBSD RL_HWREV_8168F), 0x4c0 RTL8168G/8111G (VER_40, RL_HWREV_8168G)
 *    and 0x541 RTL8168H/8111H (VER_46, RL_HWREV_8168H);
 *  - on the G and H, the MAC OCP window (0xb0) and the PHY OCP window (0xb8)
 *    that Linux uses, with PHYAR mapped onto the same PHY OCP space for
 *    drivers that still use it (OpenBSD re(4)), and the RXDV gate (MISC
 *    bit 19) that closes the receive path until the driver opens it;
 *  - BAR0 I/O and BAR2 64-bit MMIO onto the same 256-byte register file,
 *    PCIe endpoint, power management and single-vector MSI capabilities;
 *  - the C+ normal- and high-priority TX rings and the RX ring with 16-byte
 *    descriptors and 64-bit DMA, frames spread over several RX descriptors
 *    when they do not fit one buffer;
 *  - the internal gigabit PHY behind PHYAR (page register 0x1f), with
 *    auto-negotiation that links at 1000 Mbit/s full duplex, PHYstatus 0x6c;
 *  - the MAC address in IDR0-5 and in the ERI (0xe0/0xe4) where r8169 reads
 *    it for this revision; ERI, EPHY, CSI and eFuse indirect registers;
 *  - IMR/ISR with MSI or INTx, the TCTR/TimerInt timer interrupt that
 *    OpenBSD uses for interrupt moderation;
 *  - unicast/broadcast/multicast-hash/promiscuous RX filters;
 *  - the tally counter dump (DTCCR);
 *  - TX IPv4/TCP/UDP (IPv4 and IPv6) checksum insertion, RX checksum
 *    verification, VLAN tag insertion and stripping;
 *  - large send (TSO) with descriptor format v2 (GTSENV4/GTSENV6), which
 *    Linux turns on by default for the 8168H.
 * Not modelled: the old large send format (LGSEND, 8169), EEPROM
 * bit-banging (these revisions' drivers read the MAC from IDR/ERI),
 * wake-on-LAN, MSI-X, DASH/OOB, ASPM, the PHY's and MAC's microcontrollers
 * (firmware patches are stored and ignored).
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

#define TYPE_RTL8168 "rtl8168"
OBJECT_DECLARE_SIMPLE_TYPE(RTL8168State, RTL8168)

#define RTL8168_REGS_SIZE   0x100
#define RTL8168_MMIO_SIZE   0x1000
#define RTL8168_IO_SIZE     0x100

#define RTL8168_PCI_DEVICE_ID   0x8168

/*
 * Chip revisions (the "hwrev" property): TxConfig bits 30..20, Linux's XID.
 * Bits 25..24 of TxConfig are the driver's inter-frame gap, not revision.
 */
#define RTL8168_HWREV_8168F     0x480
#define RTL8168_HWREV_8168G     0x4c0
#define RTL8168_HWREV_8168H     0x541
#define RTL8168_HWREV_MASK      0xfcf00000u

/* Register offsets. */
enum {
    R_IDR0      = 0x00,
    R_MAR0      = 0x08,
    R_DTCCR     = 0x10,     /* 64-bit: tally counter dump address/command */
    R_LEDSEL    = 0x18,
    R_TNPDS     = 0x20,     /* 64-bit: normal priority TX ring */
    R_THPDS     = 0x28,     /* 64-bit: high priority TX ring */
    R_CMD       = 0x37,
    R_TPPOLL    = 0x38,
    R_IMR       = 0x3c,
    R_ISR       = 0x3e,
    R_TCR       = 0x40,
    R_RCR       = 0x44,
    R_TCTR      = 0x48,
    R_MPC       = 0x4c,
    R_9346CR    = 0x50,
    R_CONFIG0   = 0x51,
    R_CONFIG1   = 0x52,
    R_CONFIG2   = 0x53,
    R_CONFIG3   = 0x54,
    R_CONFIG4   = 0x55,
    R_CONFIG5   = 0x56,
    R_TIMERINT  = 0x58,
    R_PHYAR     = 0x60,
    R_CSIDR     = 0x64,
    R_CSIAR     = 0x68,
    R_PHYSTATUS = 0x6c,
    R_PMCH      = 0x6f,
    R_ERIDR     = 0x70,
    R_ERIAR     = 0x74,
    R_EPHYAR    = 0x80,
    R_MACOCP    = 0xb0,     /* 8168G and later: MAC OCP window */
    R_PHYOCP    = 0xb8,     /* 8168G and later: PHY OCP window */
    R_MCU       = 0xd3,
    R_RMS       = 0xda,
    R_EFUSEAR   = 0xdc,
    R_CPCR      = 0xe0,
    R_INTRMIT   = 0xe2,
    R_RDSAR     = 0xe4,     /* 64-bit: RX ring */
    R_MTPS      = 0xec,
    R_MISC      = 0xf0,
};

/* ChipCmd */
#define CMD_RXBUF_EMPTY 0x01
#define CMD_TE          0x04
#define CMD_RE          0x08
#define CMD_RST         0x10
#define CMD_STOPREQ     0x80

/* TxPoll */
#define TPPOLL_HPQ      0x80
#define TPPOLL_NPQ      0x40
#define TPPOLL_FSWINT   0x01

/* IMR/ISR */
#define ISR_ROK         0x0001
#define ISR_RER         0x0002
#define ISR_TOK         0x0004
#define ISR_TER         0x0008
#define ISR_RDU         0x0010
#define ISR_LINKCHG     0x0020
#define ISR_FOVW        0x0040
#define ISR_TDU         0x0080
#define ISR_SWINT       0x0100
#define ISR_TIMEOUT     0x4000
#define ISR_SERR        0x8000

/* TxConfig */
#define TCR_QUEUE_EMPTY 0x00000800u

/* RxConfig */
#define RCR_AAP         0x01    /* all physical (promiscuous) */
#define RCR_APM         0x02    /* physical match */
#define RCR_AM          0x04    /* multicast (hash) */
#define RCR_AB          0x08    /* broadcast */

/* C+ command */
#define CPCR_RXCSUM     0x0020
#define CPCR_RXVLAN     0x0040

/* PHYstatus (0x6c) */
#define PHYS_FDX        0x01
#define PHYS_LINK       0x02
#define PHYS_10M        0x04
#define PHYS_100M       0x08
#define PHYS_1000M      0x10
#define PHYS_RXFLOW     0x20
#define PHYS_TXFLOW     0x40

/* MCU (0xd3): FIFOs always empty, link list always ready. */
#define MCU_IDLE_BITS   0x32

/* MISC (0xf0) byte 2, bit 19 of the register: RXDV gate (8168G and later) */
#define MISC2_RXDV_GATE 0x08

/* Indirect access registers: bit 31 is the command/completion flag. */
#define IAR_FLAG        0x80000000u

/* Descriptor opts1 (both directions) */
#define DESC_OWN        (1u << 31)
#define DESC_EOR        (1u << 30)
#define DESC_FS         (1u << 29)
#define DESC_LS         (1u << 28)

/* TX opts1, descriptor format v2 (8168C and later) */
#define TXD1_GTSENV4    (1u << 26)
#define TXD1_GTSENV6    (1u << 25)
#define TXD1_GTTCPHO_SHIFT 18   /* large send: L4 header offset, 7 bits */
#define TXD1_GTTCPHO_MASK 0x7f
#define TXD_LGSEND      (1u << 27)
#define TXD_LEN_MASK    0xffff

/* TX opts2 */
#define TXD2_VLAN       (1u << 17)
#define TXD2_TCPHO_SHIFT 18
#define TXD2_TCPHO_MASK 0x3ff
#define TXD2_MSS_SHIFT  18      /* large send: MSS, 11 bits */
#define TXD2_MSS_MASK   0x7ff
#define TXD2_IPV6CS     (1u << 28)
#define TXD2_IPV4CS     (1u << 29)
#define TXD2_TCPCS      (1u << 30)
#define TXD2_UDPCS      (1u << 31)

/* RX opts1 status */
#define RXD1_MAR        (1u << 27)
#define RXD1_PAM        (1u << 26)
#define RXD1_BAR        (1u << 25)
#define RXD1_UDP        (1u << 18)
#define RXD1_TCP        (1u << 17)
#define RXD1_IPF        (1u << 16)
#define RXD1_UDPF       (1u << 15)
#define RXD1_TCPF       (1u << 14)
#define RXD_LEN_MASK    0x3fff

/* RX opts2 */
#define RXD2_IPV6       (1u << 31)
#define RXD2_IPV4       (1u << 30)
#define RXD2_VLAN       (1u << 16)

#define RTL8168_MAX_DESC        1024
#define RTL8168_MAX_RX_FRAGS    64
#define RTL8168_TXBUF_SIZE      (64 * KiB)
#define RTL8168_RXBUF_SIZE      (64 * KiB + 64)
#define RTL8168_MIN_FRAME       60

/* TCTR counts at the PCIe core clock, 125 MHz. */
#define RTL8168_TCTR_NS         8

/* Time the PHY takes to auto-negotiate after a reset or restart. */
#define RTL8168_AN_DELAY_NS     (500 * SCALE_MS)

/*
 * Internal PHY.  Its registers live in a 16-bit OCP address space: the
 * standard register N at 0xa400 + 2N, and "page P register R" (R >= 16)
 * at P * 16 + (R - 16) * 2; page 0 means the standard block.  The 8168F's
 * PHYAR reaches page 0 only (other pages read 0, as in the RTL8111 model);
 * the 8168G/H reach all of it, through PHY OCP or through PHYAR.
 */
#define PHY_PAGE_SEL    0x1f
#define PHY_STD_BASE    0xa400
#define PHY_OCP_WORDS   0x8000
#define PHY_STD(n)      ((PHY_STD_BASE >> 1) + (n))
#define PHY_OCP_STATE   0xa420  /* page 0xa42 reg 0x10: bits 2..0 PHY state */
#define PHY_OCP_MMDDATA 0xa41c  /* reg 14, MMD data over clause 22 */
#define PHY_OCP_PARAM_ADDR 0xa436 /* page 0xa43 reg 0x13 */
#define PHY_OCP_PARAM_DATA 0xa438 /* page 0xa43 reg 0x14 */
#define PHY_OCP_EEE_ABLE 0xa5c4 /* MMD 3.20 */
#define PHY_OCP_EEE_ADV 0xa5d0  /* MMD 7.60 */
#define PHY_OCP_EEE_LPA 0xa5d2  /* MMD 7.61 */
#define PHY_OCP_MCU_STATUS 0xb800 /* page 0xb80 reg 0x10 */
#define PHY_OCP_MCU_CTRL 0xb820 /* page 0xb82 reg 0x10 */
#define PHY_EEE_100_1000 0x0006 /* 100BASE-TX and 1000BASE-T EEE */
#define PHY_ID1         0x001c  /* Realtek OUI 0x000732 */
#define PHY_ID2         0xc800  /* model 0, rev 0: "Generic FE-GE Realtek PHY" */
#define PHY_SR_8211     0x11    /* RTL8211B/C-style PHY specific status */
#define PHY_SR_GEN      0x1a    /* RTL8211F/generic PHY specific status */

#define BMCR_RESET      0x8000
#define BMCR_LOOP       0x4000
#define BMCR_SPEED100   0x2000
#define BMCR_ANENABLE   0x1000
#define BMCR_PDOWN      0x0800
#define BMCR_ISOLATE    0x0400
#define BMCR_ANRESTART  0x0200
#define BMCR_FULLDPLX   0x0100
#define BMCR_SPEED1000  0x0040

#define BMSR_CAPS       0x7949  /* 10/100 HD/FD, ext status, MF preamble, AN, ext caps */
#define BMSR_ANEGCOMPLETE 0x0020
#define BMSR_LSTATUS    0x0004

/* What our pretend link partner (a gigabit switch port) advertises. */
#define PHY_LPA_UP      0x45e1  /* ACK, pause, 100/10 FD/HD, 802.3 */
#define PHY_STAT1000_UP 0x7c00  /* master, local/remote RX OK, LP 1000 FD/HD */

enum {
    CNT_TX_OK, CNT_RX_OK, CNT_TX_ER, CNT_RX_ER, CNT_MISS, CNT_FAE,
    CNT_TX_1COL, CNT_TX_MCOL, CNT_RX_PHY, CNT_RX_BRD, CNT_RX_MUL,
    CNT_TX_ABT, CNT_TX_UNDRN, CNT_NUM
};

#define ERI_WORDS   (0x1000 / 4)
#define MAC_OCP_WORDS 0x8000
#define PHY_PARAM_WORDS 0x10000
#define RTL8168_TSO_SEG_MAX (256 + TXD2_MSS_MASK + 64)

struct RTL8168State {
    PCIDevice parent_obj;

    NICState *nic;
    NICConf conf;
    MemoryRegion mmio;
    MemoryRegion io;
    uint32_t hwrev;         /* TxConfig bits 30..20 */

    uint8_t regs[RTL8168_REGS_SIZE];
    uint16_t isr;
    bool irq_level;

    uint32_t tx_idx;
    uint32_t txhp_idx;
    uint32_t rx_idx;

    /* TX frame being gathered from descriptors */
    uint8_t *txbuf;
    uint32_t tx_len;
    uint32_t tx_opts1;
    uint32_t tx_opts2;
    bool tx_drop;

    uint8_t *rxbuf;
    uint8_t *tsobuf;

    /* Internal PHY: its OCP space (see PHY_STD), and the PHYAR page select */
    uint16_t phy[PHY_OCP_WORDS];
    uint16_t phy_page;
    uint16_t phy_param_addr;
    uint16_t phy_param[PHY_PARAM_WORDS];
    bool phy_an_done;
    bool link_reported;
    QEMUTimer *an_timer;

    uint32_t eri[ERI_WORDS];
    uint16_t ephy[32];
    uint16_t mac_ocp[MAC_OCP_WORDS];

    QEMUTimer *tctr_timer;
    int64_t tctr_base_ns;

    uint64_t cnt[CNT_NUM];
};

/* ------------------------------------------------------------------ */
/* Helpers */

static inline uint16_t rtl_r16(RTL8168State *s, int r)
{
    return lduw_le_p(&s->regs[r]);
}

static inline uint32_t rtl_r32(RTL8168State *s, int r)
{
    return ldl_le_p(&s->regs[r]);
}

static inline void rtl_w32(RTL8168State *s, int r, uint32_t v)
{
    stl_le_p(&s->regs[r], v);
}

static inline uint64_t rtl_r64(RTL8168State *s, int r)
{
    return ldq_le_p(&s->regs[r]);
}

/* The 8168G and later revisions: MAC OCP, PHY OCP, RXDV gate. */
static bool rtl8168_is_ocp(RTL8168State *s)
{
    return s->hwrev >= RTL8168_HWREV_8168G;
}

static bool rtl8168_bus_master(RTL8168State *s)
{
    return PCI_DEVICE(s)->config[PCI_COMMAND] & PCI_COMMAND_MASTER;
}

static void rtl8168_update_irq(RTL8168State *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint16_t imr = rtl_r16(s, R_IMR);
    bool level = (s->isr & imr) != 0;
    bool msi = msi_enabled(d);

    trace_rtl8168_irq(s->isr, imr, level, msi);

    if (msi) {
        /*
         * The chip sends one message when an unmasked cause appears.  Both
         * drivers clear IMR, ack ISR and rewrite IMR, so a cause that is
         * still pending when IMR is rewritten sends a new message.
         */
        if (level && !s->irq_level) {
            msi_notify(d, 0);
        }
        pci_set_irq(d, 0);
    } else {
        pci_set_irq(d, level);
    }
    s->irq_level = level;
}

static void rtl8168_raise(RTL8168State *s, uint16_t bits)
{
    s->isr |= bits;
    rtl8168_update_irq(s);
}

/* ------------------------------------------------------------------ */
/* PHY */

static int rtl8168_phy_speed(RTL8168State *s, bool *fd)
{
    uint16_t bmcr = s->phy[PHY_STD(MII_BMCR)];

    if (bmcr & BMCR_ANENABLE) {
        uint16_t gb = s->phy[PHY_STD(MII_CTRL1000)];
        uint16_t an = s->phy[PHY_STD(MII_ANAR)];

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

    *fd = bmcr & BMCR_FULLDPLX;
    if (bmcr & BMCR_SPEED1000) {
        return 1000;
    }
    return (bmcr & BMCR_SPEED100) ? 100 : 10;
}

static bool rtl8168_link_up(RTL8168State *s, int *speed, bool *fd)
{
    int sp;
    bool f;

    if (qemu_get_queue(s->nic)->link_down || !s->phy_an_done ||
        (s->phy[PHY_STD(MII_BMCR)] & (BMCR_PDOWN | BMCR_ISOLATE))) {
        return false;
    }
    sp = rtl8168_phy_speed(s, &f);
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

static bool rtl8168_pause(RTL8168State *s, bool fd)
{
    return fd && (s->phy[PHY_STD(MII_BMCR)] & BMCR_ANENABLE) &&
           (s->phy[PHY_STD(MII_ANAR)] & MII_ANAR_PAUSE);
}

static void rtl8168_update_link(RTL8168State *s)
{
    int speed = 0;
    bool fd = false;
    bool up = rtl8168_link_up(s, &speed, &fd);

    if (up != s->link_reported) {
        s->link_reported = up;
        trace_rtl8168_link(up, speed, fd);
        rtl8168_raise(s, ISR_LINKCHG);
    }
}

static void rtl8168_phy_restart_an(RTL8168State *s)
{
    s->phy_an_done = false;
    rtl8168_update_link(s);
    timer_mod(s->an_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + RTL8168_AN_DELAY_NS);
}

static void rtl8168_an_done(void *opaque)
{
    RTL8168State *s = opaque;

    s->phy_an_done = true;
    rtl8168_update_link(s);
}

static void rtl8168_phy_reset(RTL8168State *s)
{
    /*
     * A BMCR reset clears the standard registers.  On the 8168G/H the rest
     * of the PHY's OCP space (firmware patches, power-saving settings) is
     * kept; the 8168F model clears all of page 0 as it always has.
     */
    memset(&s->phy[PHY_STD(0)], 0,
           (rtl8168_is_ocp(s) ? 16 : 32) * sizeof(s->phy[0]));
    s->phy[PHY_STD(MII_BMCR)] = BMCR_ANENABLE | BMCR_FULLDPLX | BMCR_SPEED1000;
    s->phy[PHY_STD(MII_PHYID1)] = PHY_ID1;
    s->phy[PHY_STD(MII_PHYID2)] = PHY_ID2;
    s->phy[PHY_STD(MII_ANAR)] = MII_ANAR_TXFD | MII_ANAR_TX | MII_ANAR_10FD |
                       MII_ANAR_10 | MII_ANAR_CSMACD;
    s->phy[PHY_STD(MII_ANNP)] = 0x2001;
    s->phy[PHY_STD(MII_CTRL1000)] = MII_CTRL1000_FULL | MII_CTRL1000_HALF;
    s->phy[PHY_STD(MII_EXTSTAT)] = MII_EXTSTAT_1000T_FD | MII_EXTSTAT_1000T_HD;
    s->phy_page = 0;
    rtl8168_phy_restart_an(s);
}

/* Registers of the standard block (0xa400 + 2 * reg) that the PHY computes. */
static bool rtl8168_phy_std_read(RTL8168State *s, int reg, uint16_t *val)
{
    int speed = 0;
    bool fd = false;
    bool up = rtl8168_link_up(s, &speed, &fd);

    switch (reg) {
    case MII_BMSR:
        *val = BMSR_CAPS;
        if (s->phy_an_done && (s->phy[PHY_STD(MII_BMCR)] & BMCR_ANENABLE)) {
            *val |= BMSR_ANEGCOMPLETE;
        }
        if (up) {
            *val |= BMSR_LSTATUS;
        }
        return true;
    case MII_ANLPAR:
        *val = up ? PHY_LPA_UP : 0;
        return true;
    case MII_ANER:
        *val = up ? 0x0005 : 0x0004;
        return true;
    case MII_STAT1000:
        *val = up ? PHY_STAT1000_UP : 0;
        return true;
    case PHY_SR_8211:
        *val = 0;
        if (up) {
            *val = 0x0c00 | (fd ? 0x2000 : 0) |
                   (speed == 1000 ? 0x8000 : speed == 100 ? 0x4000 : 0);
        }
        return true;
    case PHY_SR_GEN:
        *val = 0;
        if (up) {
            *val = 0x0004 | (fd ? 0x0008 : 0) |
                   (speed == 1000 ? 0x0820 : speed == 100 ? 0x0010 : 0);
        }
        return true;
    default:
        return false;
    }
}

/* A write to the standard block; false when the register keeps the value. */
static bool rtl8168_phy_std_write(RTL8168State *s, int reg, uint16_t val)
{
    uint16_t old;

    switch (reg) {
    case MII_BMCR:
        if (val & BMCR_RESET) {
            rtl8168_phy_reset(s);
            return true;
        }
        old = s->phy[PHY_STD(MII_BMCR)];
        s->phy[PHY_STD(MII_BMCR)] = val & ~BMCR_ANRESTART;
        if (val & (BMCR_PDOWN | BMCR_ISOLATE)) {
            rtl8168_update_link(s);
        } else if ((val & BMCR_ANRESTART) ||
                   ((old ^ val) & (BMCR_PDOWN | BMCR_ISOLATE | BMCR_ANENABLE |
                                   BMCR_SPEED100 | BMCR_SPEED1000 |
                                   BMCR_FULLDPLX))) {
            rtl8168_phy_restart_an(s);
        }
        return true;
    case MII_BMSR:
    case MII_PHYID1:
    case MII_PHYID2:
    case MII_ANLPAR:
    case MII_ANER:
    case MII_STAT1000:
    case MII_EXTSTAT:
    case PHY_SR_8211:
    case PHY_SR_GEN:
        return true;
    default:
        return false;
    }
}

/* 8168G and later: a read of the PHY's OCP space (addr is even). */
static uint16_t rtl8168_phy_ocp_read(RTL8168State *s, uint16_t addr)
{
    uint16_t val;

    if (addr >= PHY_STD_BASE && addr < PHY_STD_BASE + 64 &&
        rtl8168_phy_std_read(s, (addr - PHY_STD_BASE) >> 1, &val)) {
        goto out;
    }
    switch (addr) {
    case PHY_OCP_STATE:
        /* 3 = LAN on, 5 = powered down; nothing ever waits in between */
        val = (s->phy[addr >> 1] & ~7) |
              ((s->phy[PHY_STD(MII_BMCR)] & BMCR_PDOWN) ? 5 : 3);
        break;
    case PHY_OCP_MMDDATA:
        val = 0;    /* MMD reads over clause 22 return 0 on the internal PHY */
        break;
    case PHY_OCP_PARAM_DATA:
        val = s->phy_param[s->phy_param_addr];
        break;
    case PHY_OCP_EEE_ABLE:
        val = PHY_EEE_100_1000;
        break;
    case PHY_OCP_EEE_LPA:
        /* The link partner offers EEE at 100 and 1000 Mbit/s. */
        val = s->link_reported ? PHY_EEE_100_1000 : 0;
        break;
    case PHY_OCP_MCU_STATUS:
        /* PHY patch handshake: "patch ready" (bit 6) follows the request. */
        val = (s->phy[addr >> 1] & ~0x0040) |
              ((s->phy[PHY_OCP_MCU_CTRL >> 1] & 0x0010) ? 0x0040 : 0);
        break;
    default:
        val = s->phy[addr >> 1];
        break;
    }
out:
    trace_rtl8168_phy_ocp_read(addr, val);
    return val;
}

static void rtl8168_phy_ocp_write(RTL8168State *s, uint16_t addr, uint16_t val)
{
    trace_rtl8168_phy_ocp_write(addr, val);

    if (addr >= PHY_STD_BASE && addr < PHY_STD_BASE + 64 &&
        rtl8168_phy_std_write(s, (addr - PHY_STD_BASE) >> 1, val)) {
        return;
    }
    switch (addr) {
    case PHY_OCP_PARAM_ADDR:
        s->phy_param_addr = val;
        break;
    case PHY_OCP_PARAM_DATA:
        s->phy_param[s->phy_param_addr++] = val;
        break;
    case PHY_OCP_EEE_ABLE:
    case PHY_OCP_EEE_LPA:
        break;
    default:
        s->phy[addr >> 1] = val;
        break;
    }
}

/*
 * PHYAR's view of the PHY: registers 0-15 are the standard block whatever
 * the page; 16-31 are in the page selected through register 0x1f, page 0
 * being the standard block (the same mapping r8169 does in software for
 * PHY OCP).  The 8168F reaches page 0 only.
 */
static int rtl8168_phyar_addr(RTL8168State *s, int reg)
{
    if (reg < 16 || s->phy_page == 0) {
        return PHY_STD_BASE + reg * 2;
    }
    return ((s->phy_page << 4) + (reg - 16) * 2) & 0xfffe;
}

static uint16_t rtl8168_phy_read(RTL8168State *s, int reg)
{
    uint16_t val;

    if (reg == PHY_PAGE_SEL) {
        val = s->phy_page;
    } else if (rtl8168_is_ocp(s)) {
        val = rtl8168_phy_ocp_read(s, rtl8168_phyar_addr(s, reg));
    } else if (s->phy_page != 0) {
        val = 0;
    } else if (!rtl8168_phy_std_read(s, reg, &val)) {
        val = s->phy[PHY_STD(reg)];
    }
    trace_rtl8168_phy_read(s->phy_page, reg, val);
    return val;
}

static void rtl8168_phy_write(RTL8168State *s, int reg, uint16_t val)
{
    trace_rtl8168_phy_write(s->phy_page, reg, val);

    if (reg == PHY_PAGE_SEL) {
        s->phy_page = val;
    } else if (rtl8168_is_ocp(s)) {
        rtl8168_phy_ocp_write(s, rtl8168_phyar_addr(s, reg), val);
    } else if (s->phy_page == 0 && !rtl8168_phy_std_write(s, reg, val)) {
        s->phy[PHY_STD(reg)] = val;
    }
}

static uint8_t rtl8168_phystatus(RTL8168State *s)
{
    int speed = 0;
    bool fd = false;
    uint8_t v;

    if (!rtl8168_link_up(s, &speed, &fd)) {
        return 0;
    }
    v = PHYS_LINK | (fd ? PHYS_FDX : 0);
    v |= speed == 1000 ? PHYS_1000M : speed == 100 ? PHYS_100M : PHYS_10M;
    if (rtl8168_pause(s, fd)) {
        v |= PHYS_RXFLOW | PHYS_TXFLOW;
    }
    return v;
}

/* ------------------------------------------------------------------ */
/* Indirect registers */

static void rtl8168_phyar(RTL8168State *s)
{
    uint32_t v = rtl_r32(s, R_PHYAR);
    int reg = (v >> 16) & 0x1f;

    if (v & IAR_FLAG) {
        rtl8168_phy_write(s, reg, v & 0xffff);
        v &= ~IAR_FLAG;
    } else {
        v = IAR_FLAG | (reg << 16) | rtl8168_phy_read(s, reg);
    }
    rtl_w32(s, R_PHYAR, v);
}

static void rtl8168_eriar(RTL8168State *s)
{
    uint32_t ar = rtl_r32(s, R_ERIAR);
    uint32_t idx = (ar & 0xffc) >> 2;
    uint32_t type = (ar >> 16) & 3;
    uint32_t mask = (ar >> 12) & 0xf;
    int i;

    if (ar & IAR_FLAG) {
        if (type == 0) {
            uint32_t data = rtl_r32(s, R_ERIDR);
            uint32_t v = s->eri[idx];

            for (i = 0; i < 4; i++) {
                if (mask & (1 << i)) {
                    v = (v & ~(0xffu << (8 * i))) | (data & (0xffu << (8 * i)));
                }
            }
            s->eri[idx] = v;
        }
        ar &= ~IAR_FLAG;
    } else {
        /* MSI-X and OOB/ASF spaces are not modelled: they read as zero. */
        rtl_w32(s, R_ERIDR, type == 0 ? s->eri[idx] : 0);
        ar |= IAR_FLAG;
    }
    rtl_w32(s, R_ERIAR, ar);
}

static void rtl8168_ephyar(RTL8168State *s)
{
    uint32_t ar = rtl_r32(s, R_EPHYAR);
    int reg = (ar >> 16) & 0x1f;

    if (ar & IAR_FLAG) {
        s->ephy[reg] = ar & 0xffff;
        ar &= ~IAR_FLAG;
    } else {
        ar = IAR_FLAG | (reg << 16) | s->ephy[reg];
    }
    rtl_w32(s, R_EPHYAR, ar);
}

/* CSI: the driver's back door into this function's own config space. */
static void rtl8168_csiar(RTL8168State *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint32_t ar = rtl_r32(s, R_CSIAR);
    uint32_t addr = ar & 0xfff;
    uint32_t be = (ar >> 12) & 0xf;
    uint32_t size = pci_config_size(d);
    int i;

    if (ar & IAR_FLAG) {
        uint32_t data = rtl_r32(s, R_CSIDR);

        for (i = 0; i < 4; i++) {
            if ((be & (1 << i)) && addr + i < size) {
                pci_default_write_config(d, addr + i, (data >> (8 * i)) & 0xff,
                                         1);
            }
        }
        ar &= ~IAR_FLAG;
    } else {
        uint32_t data = 0;

        for (i = 0; i < 4; i++) {
            if (addr + i < size) {
                data |= pci_default_read_config(d, addr + i, 1) << (8 * i);
            }
        }
        rtl_w32(s, R_CSIDR, data);
        ar |= IAR_FLAG;
    }
    rtl_w32(s, R_CSIAR, ar);
}

/* eFuse: blank (all ones); the 8168F's drivers do not read it. */
static void rtl8168_efusear(RTL8168State *s)
{
    uint32_t ar = rtl_r32(s, R_EFUSEAR);

    if (ar & IAR_FLAG) {
        ar &= ~IAR_FLAG;
    } else {
        ar = (ar & ~0xffu) | 0xff | IAR_FLAG;
    }
    rtl_w32(s, R_EFUSEAR, ar);
}

/*
 * 8168G and later: the MAC OCP window.  Bit 31 set = write, else a read
 * whose data is in bits 15..0 at once (r8169 reads straight back, with no
 * flag to poll); register = bits 30..16 << 1.
 */
static void rtl8168_macocp(RTL8168State *s)
{
    uint32_t v = rtl_r32(s, R_MACOCP);
    uint16_t addr = (v >> 15) & 0xfffe;

    if (v & IAR_FLAG) {
        trace_rtl8168_mac_ocp_write(addr, v & 0xffff);
        s->mac_ocp[addr >> 1] = v;
        v &= ~IAR_FLAG;
    } else {
        v = (v & 0x7fff0000) | s->mac_ocp[addr >> 1];
        trace_rtl8168_mac_ocp_read(addr, v & 0xffff);
    }
    rtl_w32(s, R_MACOCP, v);
}

/* 8168G and later: the PHY OCP window, with the bit 31 flag of PHYAR. */
static void rtl8168_phyocp(RTL8168State *s)
{
    uint32_t v = rtl_r32(s, R_PHYOCP);
    uint16_t addr = (v >> 15) & 0xfffe;

    if (v & IAR_FLAG) {
        rtl8168_phy_ocp_write(s, addr, v & 0xffff);
        v &= ~IAR_FLAG;
    } else {
        v = IAR_FLAG | (v & 0x7fff0000) | rtl8168_phy_ocp_read(s, addr);
    }
    rtl_w32(s, R_PHYOCP, v);
}

/* ------------------------------------------------------------------ */
/* Tally counters */

static void rtl8168_dtccr(RTL8168State *s)
{
    uint32_t lo = rtl_r32(s, R_DTCCR);
    uint32_t hi = rtl_r32(s, R_DTCCR + 4);

    if (lo & 0x8) {
        uint64_t addr = ((uint64_t)hi << 32) | (lo & ~0x3fu);
        uint8_t buf[64];

        stq_le_p(buf + 0, s->cnt[CNT_TX_OK]);
        stq_le_p(buf + 8, s->cnt[CNT_RX_OK]);
        stq_le_p(buf + 16, s->cnt[CNT_TX_ER]);
        stl_le_p(buf + 24, s->cnt[CNT_RX_ER]);
        stw_le_p(buf + 28, s->cnt[CNT_MISS]);
        stw_le_p(buf + 30, s->cnt[CNT_FAE]);
        stl_le_p(buf + 32, s->cnt[CNT_TX_1COL]);
        stl_le_p(buf + 36, s->cnt[CNT_TX_MCOL]);
        stq_le_p(buf + 40, s->cnt[CNT_RX_PHY]);
        stq_le_p(buf + 48, s->cnt[CNT_RX_BRD]);
        stl_le_p(buf + 56, s->cnt[CNT_RX_MUL]);
        stw_le_p(buf + 60, s->cnt[CNT_TX_ABT]);
        stw_le_p(buf + 62, s->cnt[CNT_TX_UNDRN]);

        trace_rtl8168_dtccr(addr, lo & 0x3f);
        if (rtl8168_bus_master(s)) {
            pci_dma_write(PCI_DEVICE(s), addr, buf, sizeof(buf));
        }
        lo &= ~0x8u;
    }
    if (lo & 0x1) {
        memset(s->cnt, 0, sizeof(s->cnt));
        lo &= ~0x1u;
    }
    rtl_w32(s, R_DTCCR, lo);
}

/* ------------------------------------------------------------------ */
/* Timer interrupt (TCTR/TimerInt) */

static uint32_t rtl8168_tctr(RTL8168State *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    return (uint32_t)((now - s->tctr_base_ns) / RTL8168_TCTR_NS);
}

static void rtl8168_tctr_arm(RTL8168State *s)
{
    uint32_t target = rtl_r32(s, R_TIMERINT);

    /*
     * The interrupt fires once when TCTR reaches TimerInt; it would match
     * again only after TCTR wraps (34 s), which no driver waits for.
     */
    if (target && target > rtl8168_tctr(s)) {
        timer_mod(s->tctr_timer,
                  s->tctr_base_ns + (int64_t)target * RTL8168_TCTR_NS);
    } else {
        timer_del(s->tctr_timer);
    }
}

static void rtl8168_tctr_fire(void *opaque)
{
    RTL8168State *s = opaque;

    rtl8168_raise(s, ISR_TIMEOUT);
}

/* ------------------------------------------------------------------ */
/* Checksums */

static uint32_t rtl8168_l4_sum(uint8_t *p, int l3, bool v6, int proto,
                               uint32_t l4len)
{
    uint32_t sum;

    if (v6) {
        sum = net_checksum_add(32, p + l3 + 8);
    } else {
        sum = net_checksum_add(8, p + l3 + 12);
    }
    sum += proto + (l4len >> 16) + (l4len & 0xffff);
    return sum;
}

/*
 * Find the L3 header.  Returns the ethertype (IPv4/IPv6) or 0, and the
 * offset of the IP header in *l3.
 */
static uint16_t rtl8168_l3(uint8_t *p, size_t len, int *l3)
{
    uint16_t type;

    if (len < ETH_HLEN) {
        return 0;
    }
    type = lduw_be_p(p + 12);
    *l3 = ETH_HLEN;
    if (type == ETH_P_VLAN) {
        if (len < ETH_HLEN + 4) {
            return 0;
        }
        type = lduw_be_p(p + 16);
        *l3 = ETH_HLEN + 4;
    }
    if (type == ETH_P_IP && len >= *l3 + 20) {
        return type;
    }
    if (type == ETH_P_IPV6 && len >= *l3 + 40) {
        return type;
    }
    return 0;
}

static void rtl8168_tx_csum(uint8_t *p, size_t len, uint32_t opts2)
{
    int l3, l4, proto, off;
    uint16_t type = rtl8168_l3(p, len, &l3);
    uint32_t tcpho = (opts2 >> TXD2_TCPHO_SHIFT) & TXD2_TCPHO_MASK;
    uint32_t l4len, end;
    bool v6;
    uint16_t csum;

    if (!type) {
        return;
    }
    v6 = type == ETH_P_IPV6;

    if (!v6) {
        int ihl = (p[l3] & 0xf) * 4;

        if (ihl < 20 || l3 + ihl > len) {
            return;
        }
        if (opts2 & TXD2_IPV4CS) {
            stw_be_p(p + l3 + 10, 0);
            stw_be_p(p + l3 + 10, net_raw_checksum(p + l3, ihl));
        }
        end = l3 + lduw_be_p(p + l3 + 2);
        l4 = tcpho ? tcpho : l3 + ihl;
    } else {
        end = l3 + 40 + lduw_be_p(p + l3 + 4);
        l4 = tcpho ? tcpho : l3 + 40;
    }

    if (!(opts2 & (TXD2_TCPCS | TXD2_UDPCS))) {
        return;
    }
    if (end > len) {
        end = len;
    }
    if (opts2 & TXD2_TCPCS) {
        proto = IP_PROTO_TCP;
        off = 16;
    } else {
        proto = IP_PROTO_UDP;
        off = 6;
    }
    if (l4 + off + 2 > end) {
        return;
    }
    l4len = end - l4;
    stw_be_p(p + l4 + off, 0);
    csum = net_checksum_finish(rtl8168_l4_sum(p, l3, v6, proto, l4len) +
                               net_checksum_add(l4len, p + l4));
    if (proto == IP_PROTO_UDP && csum == 0) {
        csum = 0xffff;
    }
    stw_be_p(p + l4 + off, csum);
}

static void rtl8168_rx_csum(uint8_t *p, size_t len, uint32_t *opts1,
                            uint32_t *opts2)
{
    int l3, l4, proto;
    uint16_t type = rtl8168_l3(p, len, &l3);
    uint32_t end, l4len, sum;
    bool v6;

    if (!type) {
        return;
    }
    v6 = type == ETH_P_IPV6;

    if (!v6) {
        int ihl = (p[l3] & 0xf) * 4;
        uint16_t frag;

        *opts2 |= RXD2_IPV4;
        if (ihl < 20 || l3 + ihl > len) {
            *opts1 |= RXD1_IPF;
            return;
        }
        if (net_raw_checksum(p + l3, ihl) != 0) {
            *opts1 |= RXD1_IPF;
        }
        frag = lduw_be_p(p + l3 + 6);
        if (frag & 0x3fff) {
            return;     /* fragments are not checked */
        }
        proto = p[l3 + 9];
        end = l3 + lduw_be_p(p + l3 + 2);
        l4 = l3 + ihl;
    } else {
        *opts2 |= RXD2_IPV6;
        proto = p[l3 + 6];
        end = l3 + 40 + lduw_be_p(p + l3 + 4);
        l4 = l3 + 40;
    }

    if (proto != IP_PROTO_TCP && proto != IP_PROTO_UDP) {
        return;
    }
    if (end > len || end < l4) {
        *opts1 |= proto == IP_PROTO_TCP ? RXD1_TCP | RXD1_TCPF :
                                          RXD1_UDP | RXD1_UDPF;
        return;
    }
    l4len = end - l4;

    if (proto == IP_PROTO_TCP) {
        *opts1 |= RXD1_TCP;
        if (l4len < 20) {
            *opts1 |= RXD1_TCPF;
            return;
        }
    } else {
        *opts1 |= RXD1_UDP;
        if (l4len < 8) {
            *opts1 |= RXD1_UDPF;
            return;
        }
        if (!v6 && lduw_be_p(p + l4 + 6) == 0) {
            return;     /* no UDP checksum */
        }
    }
    sum = rtl8168_l4_sum(p, l3, v6, proto, l4len) +
          net_checksum_add(l4len, p + l4);
    if (net_checksum_finish(sum) != 0) {
        *opts1 |= proto == IP_PROTO_TCP ? RXD1_TCPF : RXD1_UDPF;
    }
}

/* ------------------------------------------------------------------ */
/* Transmit */

/* VLAN insertion, padding and the send, for one frame on the wire. */
static void rtl8168_tx_send(RTL8168State *s, uint8_t *p, size_t len,
                            uint32_t o1, uint32_t o2)
{
    /* The tag is held byte-swapped in the descriptor. */
    if (o2 & TXD2_VLAN) {
        memmove(p + 16, p + 12, len - 12);
        stw_be_p(p + 12, ETH_P_VLAN);
        stw_be_p(p + 14, bswap16(o2 & 0xffff));
        len += 4;
    }

    if (len < RTL8168_MIN_FRAME) {
        memset(p + len, 0, RTL8168_MIN_FRAME - len);
        len = RTL8168_MIN_FRAME;
    }

    trace_rtl8168_tx_frame(len, o1, o2);
    qemu_send_packet(qemu_get_queue(s->nic), p, len);
    s->cnt[CNT_TX_OK]++;
}

#define TCP_FLAG_FIN    0x01
#define TCP_FLAG_PSH    0x08
#define TCP_FLAG_CWR    0x80

/*
 * Large send, descriptor format v2 (GTSENV4/GTSENV6): cut the TCP payload
 * into MSS-sized segments, each with the headers copied and fixed up (IP
 * length, IPv4 ID and header checksum, TCP sequence number, flags and
 * checksum), as the chip does.
 */
static void rtl8168_tx_tso(RTL8168State *s, uint8_t *p, size_t len,
                           uint32_t o1, uint32_t o2)
{
    bool v6 = o1 & TXD1_GTSENV6;
    uint32_t l4 = (o1 >> TXD1_GTTCPHO_SHIFT) & TXD1_GTTCPHO_MASK;
    uint32_t mss = (o2 >> TXD2_MSS_SHIFT) & TXD2_MSS_MASK;
    uint32_t ihl = 0, thl, hdr, off, seq, nseg = 0;
    uint16_t type, id = 0;
    uint8_t flags;
    int l3;

    type = rtl8168_l3(p, len, &l3);
    if (!type || (type == ETH_P_IPV6) != v6 || !mss) {
        goto bad;
    }
    if (!v6) {
        ihl = (p[l3] & 0xf) * 4;
        if (ihl < 20 || p[l3 + 9] != IP_PROTO_TCP) {
            goto bad;
        }
        id = lduw_be_p(p + l3 + 4);
    }
    if (!l4) {
        l4 = l3 + (v6 ? 40 : ihl);
    }
    if (l4 < l3 + (v6 ? 40 : ihl) || l4 + 20 > len) {
        goto bad;
    }
    thl = (p[l4 + 12] >> 4) * 4;
    hdr = l4 + thl;
    if (thl < 20 || hdr > len || hdr + mss + 8 > RTL8168_TSO_SEG_MAX) {
        goto bad;
    }
    seq = ldl_be_p(p + l4 + 4);
    flags = p[l4 + 13];

    off = hdr;
    do {
        uint32_t chunk = MIN(mss, len - off);
        uint32_t seglen = hdr + chunk;
        bool first = off == hdr, last = off + chunk >= len;
        uint8_t *q = s->tsobuf;
        uint8_t f = flags;
        uint16_t csum;

        memcpy(q, p, hdr);
        memcpy(q + hdr, p + off, chunk);
        if (!v6) {
            stw_be_p(q + l3 + 2, seglen - l3);
            stw_be_p(q + l3 + 4, id + nseg);
            stw_be_p(q + l3 + 10, 0);
            stw_be_p(q + l3 + 10, net_raw_checksum(q + l3, ihl));
        } else {
            stw_be_p(q + l3 + 4, seglen - l3 - 40);
        }
        stl_be_p(q + l4 + 4, seq + (off - hdr));
        if (!last) {
            f &= ~(TCP_FLAG_FIN | TCP_FLAG_PSH);
        }
        if (!first) {
            f &= ~TCP_FLAG_CWR;
        }
        q[l4 + 13] = f;
        stw_be_p(q + l4 + 16, 0);
        csum = net_checksum_finish(
            rtl8168_l4_sum(q, l3, v6, IP_PROTO_TCP, seglen - l4) +
            net_checksum_add(seglen - l4, q + l4));
        stw_be_p(q + l4 + 16, csum);

        rtl8168_tx_send(s, q, seglen, o1, o2);
        nseg++;
        off += chunk;
    } while (off < len);

    trace_rtl8168_tx_tso(len, mss, nseg);
    return;

bad:
    qemu_log_mask(LOG_GUEST_ERROR, "rtl8168: large send frame of %zu bytes "
                  "(opts1 0x%08x opts2 0x%08x) is not TCP with a usable MSS, "
                  "dropped\n", len, o1, o2);
    s->cnt[CNT_TX_ER]++;
}

static void rtl8168_tx_frame(RTL8168State *s)
{
    uint8_t *p = s->txbuf;
    size_t len = s->tx_len;
    uint32_t o1 = s->tx_opts1, o2 = s->tx_opts2;

    if (o1 & TXD_LGSEND) {
        qemu_log_mask(LOG_UNIMP, "rtl8168: the old large send format is not "
                      "modelled, frame of %zu bytes dropped\n", len);
        s->cnt[CNT_TX_ER]++;
        return;
    }
    if (len < ETH_HLEN) {
        s->cnt[CNT_TX_ER]++;
        return;
    }
    if (o1 & (TXD1_GTSENV4 | TXD1_GTSENV6)) {
        rtl8168_tx_tso(s, p, len, o1, o2);
        return;
    }

    if (o2 & (TXD2_IPV4CS | TXD2_TCPCS | TXD2_UDPCS)) {
        rtl8168_tx_csum(p, len, o2);
    }
    rtl8168_tx_send(s, p, len, o1, o2);
}

static bool rtl8168_tx_ring(RTL8168State *s, int base_reg, uint32_t *idx)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint64_t base = rtl_r64(s, base_reg) & ~0xffULL;
    bool sent = false;
    int n;

    for (n = 0; n < RTL8168_MAX_DESC; n++) {
        dma_addr_t da = base + (dma_addr_t)*idx * 16;
        uint32_t o1, o2, len;
        uint64_t buf;

        if (ldl_le_pci_dma(d, da, &o1, MEMTXATTRS_UNSPECIFIED) != MEMTX_OK ||
            !(o1 & DESC_OWN)) {
            break;
        }
        ldl_le_pci_dma(d, da + 4, &o2, MEMTXATTRS_UNSPECIFIED);
        ldq_le_pci_dma(d, da + 8, &buf, MEMTXATTRS_UNSPECIFIED);
        len = o1 & TXD_LEN_MASK;

        trace_rtl8168_tx_desc(*idx, o1, o2, buf);

        if (o1 & DESC_FS) {
            s->tx_len = 0;
            s->tx_opts1 = o1;
            s->tx_opts2 = o2;
            s->tx_drop = false;
        }
        /* Keep room for a VLAN tag and padding. */
        if (s->tx_len + len > RTL8168_TXBUF_SIZE - 64) {
            s->tx_drop = true;
        } else if (!s->tx_drop) {
            pci_dma_read(d, buf, s->txbuf + s->tx_len, len);
            s->tx_len += len;
        }

        if (o1 & DESC_LS) {
            if (s->tx_drop) {
                s->cnt[CNT_TX_ER]++;
            } else {
                rtl8168_tx_frame(s);
            }
            s->tx_len = 0;
            sent = true;
        }

        stl_le_pci_dma(d, da, o1 & ~DESC_OWN, MEMTXATTRS_UNSPECIFIED);

        if ((o1 & DESC_EOR) || *idx + 1 >= RTL8168_MAX_DESC) {
            *idx = 0;
        } else {
            (*idx)++;
        }
    }
    return sent;
}

static void rtl8168_tx_poll(RTL8168State *s, uint8_t poll)
{
    bool sent = false;

    if (poll & TPPOLL_FSWINT) {
        s->isr |= ISR_SWINT;
    }
    if ((s->regs[R_CMD] & CMD_TE) && rtl8168_bus_master(s)) {
        if (poll & TPPOLL_HPQ) {
            sent |= rtl8168_tx_ring(s, R_THPDS, &s->txhp_idx);
        }
        if (poll & TPPOLL_NPQ) {
            sent |= rtl8168_tx_ring(s, R_TNPDS, &s->tx_idx);
        }
        s->isr |= sent ? ISR_TOK : ISR_TDU;
    }
    rtl8168_update_irq(s);
}

/* ------------------------------------------------------------------ */
/* Receive */

static bool rtl8168_rx_enabled(RTL8168State *s)
{
    return (s->regs[R_CMD] & CMD_RE) && rtl8168_bus_master(s);
}

/*
 * 8168G and later: with the RXDV gate closed (MISC bit 19) nothing reaches
 * the receive FIFO; frames from the wire are lost, as on the chip.  Both
 * drivers open it when they bring the interface up.
 */
static bool rtl8168_rx_gated(RTL8168State *s)
{
    return rtl8168_is_ocp(s) && (s->regs[R_MISC + 2] & MISC2_RXDV_GATE);
}

static bool rtl8168_rx_desc_owned(RTL8168State *s, uint32_t idx,
                                  uint32_t *o1)
{
    uint64_t base = rtl_r64(s, R_RDSAR) & ~0xffULL;
    dma_addr_t da = base + (dma_addr_t)idx * 16;

    if (ldl_le_pci_dma(PCI_DEVICE(s), da, o1, MEMTXATTRS_UNSPECIFIED) !=
        MEMTX_OK) {
        return false;
    }
    return *o1 & DESC_OWN;
}

static bool rtl8168_can_receive(NetClientState *nc)
{
    RTL8168State *s = qemu_get_nic_opaque(nc);
    uint32_t o1;

    if (!rtl8168_rx_enabled(s)) {
        return true;    /* frames are dropped */
    }
    if (rtl8168_rx_desc_owned(s, s->rx_idx, &o1)) {
        return true;
    }
    trace_rtl8168_rx_no_desc(s->rx_idx);
    rtl8168_raise(s, ISR_RDU);
    return false;
}

/* Returns the RXD1_{BAR,MAR,PAM} bit for an accepted frame, 0 to drop. */
static uint32_t rtl8168_rx_filter(RTL8168State *s, const uint8_t *buf)
{
    uint32_t rcr = rtl_r32(s, R_RCR);

    if (is_broadcast_ether_addr(buf)) {
        return (rcr & RCR_AB) ? RXD1_BAR : 0;
    }
    if (is_multicast_ether_addr(buf)) {
        int h = net_crc32(buf, ETH_ALEN) >> 26;

        if (!(rcr & RCR_AM)) {
            return 0;
        }
        /* PCIe parts hold the 64-bit hash byte-reversed in MAR0-7. */
        if (!(rcr & RCR_AAP) &&
            !(s->regs[R_MAR0 + 7 - (h >> 3)] & (1 << (h & 7)))) {
            return 0;
        }
        return RXD1_MAR;
    }
    if (!memcmp(buf, &s->regs[R_IDR0], ETH_ALEN)) {
        return (rcr & (RCR_APM | RCR_AAP)) ? RXD1_PAM : 0;
    }
    return (rcr & RCR_AAP) ? RXD1_PAM : 0;
}

static ssize_t rtl8168_receive(NetClientState *nc, const uint8_t *buf,
                               size_t size)
{
    RTL8168State *s = qemu_get_nic_opaque(nc);
    PCIDevice *d = PCI_DEVICE(s);
    uint64_t base = rtl_r64(s, R_RDSAR) & ~0xffULL;
    uint8_t *f = s->rxbuf;
    uint32_t cast, o1st = 0, o2 = 0, len, off, idx, need, n;
    uint32_t sizes[RTL8168_MAX_RX_FRAGS], o1s[RTL8168_MAX_RX_FRAGS];
    uint16_t cpcr = rtl_r16(s, R_CPCR);

    if (!rtl8168_rx_enabled(s) || size < ETH_HLEN) {
        return size;
    }
    if (rtl8168_rx_gated(s)) {
        trace_rtl8168_rx_gated(size);
        return size;
    }
    if (size > RTL8168_RXBUF_SIZE - 8) {
        s->cnt[CNT_RX_ER]++;
        return size;
    }
    cast = rtl8168_rx_filter(s, buf);
    if (!cast) {
        return size;
    }

    memcpy(f, buf, size);
    len = size;

    if ((cpcr & CPCR_RXVLAN) && len >= ETH_HLEN + 4 &&
        lduw_be_p(f + 12) == ETH_P_VLAN) {
        o2 |= RXD2_VLAN | bswap16(lduw_be_p(f + 14));
        memmove(f + 12, f + 16, len - 16);
        len -= 4;
    }
    if (len < RTL8168_MIN_FRAME) {
        memset(f + len, 0, RTL8168_MIN_FRAME - len);
        len = RTL8168_MIN_FRAME;
    }
    if (cpcr & CPCR_RXCSUM) {
        rtl8168_rx_csum(f, len, &o1st, &o2);
    }
    /* The chip stores the FCS after the frame and counts it in the length. */
    stl_le_p(f + len, crc32(0, f, len));
    len += 4;

    /* Make sure the whole frame fits in descriptors the driver gave us. */
    idx = s->rx_idx;
    need = 0;
    for (n = 0, off = 0; off < len; n++) {
        uint32_t o1;

        if (n >= RTL8168_MAX_RX_FRAGS) {
            s->cnt[CNT_MISS]++;
            rtl_w32(s, R_MPC, rtl_r32(s, R_MPC) + 1);
            return size;
        }
        if (!rtl8168_rx_desc_owned(s, idx, &o1)) {
            trace_rtl8168_rx_no_desc(idx);
            rtl8168_raise(s, ISR_RDU);
            return 0;   /* queued until the driver returns descriptors */
        }
        o1s[n] = o1;
        sizes[n] = o1 & RXD_LEN_MASK;
        if (!sizes[n]) {
            s->cnt[CNT_RX_ER]++;
            return size;
        }
        off += sizes[n];
        idx = (o1 & DESC_EOR) || idx + 1 >= RTL8168_MAX_DESC ? 0 : idx + 1;
    }
    need = n;

    idx = s->rx_idx;
    for (n = 0, off = 0; n < need; n++) {
        dma_addr_t da = base + (dma_addr_t)idx * 16;
        uint32_t chunk = MIN(sizes[n], len - off);
        bool first = n == 0, last = n == need - 1;
        uint64_t bufaddr;
        uint32_t o1;

        ldq_le_pci_dma(d, da + 8, &bufaddr, MEMTXATTRS_UNSPECIFIED);
        pci_dma_write(d, bufaddr, f + off, chunk);
        off += chunk;

        o1 = o1s[n] & DESC_EOR;
        if (first) {
            o1 |= DESC_FS;
        }
        if (last) {
            o1 |= DESC_LS | cast | o1st | len;
        } else {
            o1 |= chunk;
        }
        stl_le_pci_dma(d, da + 4, last ? o2 : 0, MEMTXATTRS_UNSPECIFIED);
        stl_le_pci_dma(d, da, o1, MEMTXATTRS_UNSPECIFIED);
        trace_rtl8168_rx_desc(idx, o1, last ? o2 : 0, bufaddr);

        idx = (o1s[n] & DESC_EOR) || idx + 1 >= RTL8168_MAX_DESC ? 0 : idx + 1;
    }
    s->rx_idx = idx;

    s->cnt[CNT_RX_OK]++;
    if (cast == RXD1_BAR) {
        s->cnt[CNT_RX_BRD]++;
    } else if (cast == RXD1_MAR) {
        s->cnt[CNT_RX_MUL]++;
    } else {
        s->cnt[CNT_RX_PHY]++;
    }

    rtl8168_raise(s, ISR_ROK);
    return size;
}

static void rtl8168_flush_rx(RTL8168State *s)
{
    if (rtl8168_rx_enabled(s)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void rtl8168_set_link_status(NetClientState *nc)
{
    RTL8168State *s = qemu_get_nic_opaque(nc);

    rtl8168_update_link(s);
}

/* ------------------------------------------------------------------ */
/* Register file */

static void rtl8168_soft_reset(RTL8168State *s)
{
    trace_rtl8168_soft_reset();

    s->regs[R_CMD] = 0;
    s->regs[R_TPPOLL] = 0;
    stw_le_p(&s->regs[R_IMR], 0);
    s->isr = 0;
    s->tx_idx = 0;
    s->txhp_idx = 0;
    s->rx_idx = 0;
    s->tx_len = 0;
    s->tx_drop = false;
    rtl8168_update_irq(s);
}

static void rtl8168_cmd(RTL8168State *s)
{
    uint8_t cmd = s->regs[R_CMD];

    trace_rtl8168_cmd(cmd);

    if (cmd & CMD_RST) {
        rtl8168_soft_reset(s);
        return;
    }
    /* StopReq completes at once: nothing is ever in flight. */
    s->regs[R_CMD] = cmd & (CMD_TE | CMD_RE);
    if (cmd & CMD_RE) {
        rtl8168_flush_rx(s);
    }
}

static uint8_t rtl8168_read_byte(RTL8168State *s, hwaddr a)
{
    switch (a) {
    case R_ISR:
        return s->isr & 0xff;
    case R_ISR + 1:
        return s->isr >> 8;
    case R_CMD:
        return s->regs[R_CMD] & (CMD_TE | CMD_RE);
    case R_TPPOLL:
        return 0;
    case R_TCR ... R_TCR + 3: {
        uint32_t v = (rtl_r32(s, R_TCR) & ~RTL8168_HWREV_MASK) |
                     (s->hwrev << 20) | TCR_QUEUE_EMPTY;
        return v >> (8 * (a - R_TCR));
    }
    case R_TCTR ... R_TCTR + 3:
        return rtl8168_tctr(s) >> (8 * (a - R_TCTR));
    case R_PHYSTATUS:
        return rtl8168_phystatus(s);
    case R_MCU:
        return s->regs[R_MCU] | MCU_IDLE_BITS;
    default:
        return s->regs[a];
    }
}

static uint64_t rtl8168_read(void *opaque, hwaddr addr, unsigned size)
{
    RTL8168State *s = opaque;
    uint64_t val = 0;
    unsigned i;

    for (i = 0; i < size; i++) {
        if (addr + i < RTL8168_REGS_SIZE) {
            val |= (uint64_t)rtl8168_read_byte(s, addr + i) << (8 * i);
        }
    }
    trace_rtl8168_read(addr, size, val);
    return val;
}

static void rtl8168_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    RTL8168State *s = opaque;
    hwaddr end;
    unsigned i;

    trace_rtl8168_write(addr, size, val);

    if (addr >= RTL8168_REGS_SIZE) {
        return;
    }
    if (addr + size > RTL8168_REGS_SIZE) {
        size = RTL8168_REGS_SIZE - addr;
    }
    end = addr + size;

    for (i = 0; i < size; i++) {
        hwaddr a = addr + i;
        uint8_t b = val >> (8 * i);

        switch (a) {
        case R_ISR:
            s->isr &= ~b;
            break;
        case R_ISR + 1:
            s->isr &= ~(b << 8);
            break;
        case R_PHYSTATUS:
            break;
        default:
            s->regs[a] = b;
            break;
        }
    }

#define TOUCHES(r, n) (addr < (hwaddr)(r) + (n) && end > (hwaddr)(r))

    if (TOUCHES(R_TNPDS, 8)) {
        s->tx_idx = 0;
    }
    if (TOUCHES(R_THPDS, 8)) {
        s->txhp_idx = 0;
    }
    if (TOUCHES(R_RDSAR, 8)) {
        s->rx_idx = 0;
    }
    if (TOUCHES(R_DTCCR, 4)) {
        rtl8168_dtccr(s);
    }
    if (TOUCHES(R_TCTR, 4)) {
        s->tctr_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        memset(&s->regs[R_TCTR], 0, 4);
        rtl8168_tctr_arm(s);
    }
    if (TOUCHES(R_TIMERINT, 4)) {
        rtl8168_tctr_arm(s);
    }
    if (TOUCHES(R_MPC, 4)) {
        memset(&s->regs[R_MPC], 0, 4);
    }
    if (TOUCHES(R_PHYAR + 3, 1)) {
        rtl8168_phyar(s);
    }
    if (TOUCHES(R_CSIAR + 3, 1)) {
        rtl8168_csiar(s);
    }
    if (TOUCHES(R_ERIAR + 3, 1)) {
        rtl8168_eriar(s);
    }
    if (TOUCHES(R_EPHYAR + 3, 1)) {
        rtl8168_ephyar(s);
    }
    if (TOUCHES(R_EFUSEAR + 3, 1)) {
        rtl8168_efusear(s);
    }
    if (rtl8168_is_ocp(s) && TOUCHES(R_MACOCP + 3, 1)) {
        rtl8168_macocp(s);
    }
    if (rtl8168_is_ocp(s) && TOUCHES(R_PHYOCP + 3, 1)) {
        rtl8168_phyocp(s);
    }
    if (TOUCHES(R_CMD, 1)) {
        rtl8168_cmd(s);
    }
    if (TOUCHES(R_TPPOLL, 1)) {
        uint8_t poll = s->regs[R_TPPOLL];

        s->regs[R_TPPOLL] = 0;
        rtl8168_tx_poll(s, poll);
    }
    if (TOUCHES(R_IMR, 4)) {
        rtl8168_update_irq(s);
        rtl8168_flush_rx(s);
    }
    if (TOUCHES(R_RCR, 4) || TOUCHES(R_RDSAR, 8) ||
        (TOUCHES(R_MISC + 2, 1) && !rtl8168_rx_gated(s))) {
        rtl8168_flush_rx(s);
    }
#undef TOUCHES
}

static const MemoryRegionOps rtl8168_ops = {
    .read = rtl8168_read,
    .write = rtl8168_write,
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

static void rtl8168_reset_hold(Object *obj, ResetType type)
{
    RTL8168State *s = RTL8168(obj);
    const uint8_t *mac = s->conf.macaddr.a;

    trace_rtl8168_reset();

    memset(s->regs, 0, sizeof(s->regs));
    memcpy(&s->regs[R_IDR0], mac, ETH_ALEN);
    s->regs[R_CONFIG1] = 0x0d;      /* PM enable, I/O and memory mapped */
    s->regs[R_CONFIG2] = 0x10;      /* auxiliary power present */
    s->regs[R_PMCH] = 0xc0;
    if (rtl8168_is_ocp(s)) {
        /* The RXDV gate comes up closed; the driver opens it. */
        s->regs[R_MISC + 2] = MISC2_RXDV_GATE;
    }

    s->isr = 0;
    s->irq_level = false;
    s->tx_idx = 0;
    s->txhp_idx = 0;
    s->rx_idx = 0;
    s->tx_len = 0;
    s->tx_drop = false;

    /*
     * The eFuse-loaded copy of the MAC address in the ERI, where r8169 looks
     * for it on the 8168F before falling back to IDR0-5.
     */
    memset(s->eri, 0, sizeof(s->eri));
    s->eri[0xe0 / 4] = ldl_le_p(mac);
    s->eri[0xe4 / 4] = lduw_le_p(mac + 4);
    s->eri[0xf0 / 4] = (uint32_t)lduw_le_p(mac) << 16;
    s->eri[0xf4 / 4] = ldl_le_p(mac + 2);
    memset(s->ephy, 0, sizeof(s->ephy));
    memset(s->mac_ocp, 0, sizeof(s->mac_ocp));

    memset(s->cnt, 0, sizeof(s->cnt));

    timer_del(s->tctr_timer);
    s->tctr_base_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    s->link_reported = false;
    memset(s->phy, 0, sizeof(s->phy));
    memset(s->phy_param, 0, sizeof(s->phy_param));
    s->phy_param_addr = 0;
    rtl8168_phy_reset(s);
    pci_set_irq(PCI_DEVICE(s), 0);
}

static void rtl8168_write_config(PCIDevice *d, uint32_t addr, uint32_t val,
                                 int len)
{
    RTL8168State *s = RTL8168(d);

    pci_default_write_config(d, addr, val, len);

    if (range_covers_byte(addr, len, PCI_COMMAND) &&
        (d->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        rtl8168_flush_rx(s);
    }
}

static NetClientInfo net_rtl8168_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = rtl8168_can_receive,
    .receive = rtl8168_receive,
    .link_status_changed = rtl8168_set_link_status,
};

static void rtl8168_realize(PCIDevice *d, Error **errp)
{
    RTL8168State *s = RTL8168(d);
    DeviceState *dev = DEVICE(d);
    uint8_t *mac;

    switch (s->hwrev) {
    case RTL8168_HWREV_8168F:
        pci_config_set_revision(d->config, 0x07);
        break;
    case RTL8168_HWREV_8168G:
        pci_config_set_revision(d->config, 0x0c);
        break;
    case RTL8168_HWREV_8168H:
        pci_config_set_revision(d->config, 0x15);
        break;
    default:
        error_setg(errp, "rtl8168: hwrev 0x%x is not modelled (0x%x 8168F, "
                   "0x%x 8168G, 0x%x 8168H)", s->hwrev, RTL8168_HWREV_8168F,
                   RTL8168_HWREV_8168G, RTL8168_HWREV_8168H);
        return;
    }

    d->config_write = rtl8168_write_config;
    d->config[PCI_INTERRUPT_PIN] = 1;
    d->config[PCI_CACHE_LINE_SIZE] = 0x10;

    memory_region_init_io(&s->io, OBJECT(s), &rtl8168_ops, s,
                          "rtl8168-io", RTL8168_IO_SIZE);
    memory_region_init_io(&s->mmio, OBJECT(s), &rtl8168_ops, s,
                          "rtl8168-mmio", RTL8168_MMIO_SIZE);
    /* The real chip's layout: I/O at BAR0, 64-bit memory at BAR2. */
    pci_register_bar(d, 0, PCI_BASE_ADDRESS_SPACE_IO, &s->io);
    pci_register_bar(d, 2, PCI_BASE_ADDRESS_SPACE_MEMORY |
                     PCI_BASE_ADDRESS_MEM_TYPE_64, &s->mmio);

    if (pci_pm_init(d, 0x40, errp) < 0) {
        return;
    }
    if (msi_init(d, 0x50, 1, true, false, errp) < 0) {
        return;
    }
    if (pci_is_express(d) && pcie_endpoint_cap_init(d, 0x70) < 0) {
        error_setg(errp, "rtl8168: cannot add the PCIe capability");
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

    s->txbuf = g_malloc(RTL8168_TXBUF_SIZE);
    s->rxbuf = g_malloc(RTL8168_RXBUF_SIZE);
    s->tsobuf = g_malloc(RTL8168_TSO_SEG_MAX);

    s->an_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rtl8168_an_done, s);
    s->tctr_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rtl8168_tctr_fire, s);

    s->nic = qemu_new_nic(&net_rtl8168_info, &s->conf,
                          object_get_typename(OBJECT(d)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), mac);
}

static void rtl8168_exit(PCIDevice *d)
{
    RTL8168State *s = RTL8168(d);

    timer_free(s->an_timer);
    timer_free(s->tctr_timer);
    g_free(s->txbuf);
    g_free(s->rxbuf);
    g_free(s->tsobuf);
    qemu_del_nic(s->nic);
    msi_uninit(d);
    if (pci_is_express(d)) {
        pcie_cap_exit(d);
    }
}

static void rtl8168_instance_init(Object *obj)
{
    RTL8168State *s = RTL8168(obj);

    device_add_bootindex_property(obj, &s->conf.bootindex,
                                  "bootindex", "/ethernet-phy@0",
                                  DEVICE(obj));
}

static const VMStateDescription vmstate_rtl8168 = {
    .name = "rtl8168",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, RTL8168State),
        VMSTATE_UINT8_ARRAY(regs, RTL8168State, RTL8168_REGS_SIZE),
        VMSTATE_UINT16(isr, RTL8168State),
        VMSTATE_BOOL(irq_level, RTL8168State),
        VMSTATE_UINT32(tx_idx, RTL8168State),
        VMSTATE_UINT32(txhp_idx, RTL8168State),
        VMSTATE_UINT32(rx_idx, RTL8168State),
        VMSTATE_UINT16_ARRAY(phy, RTL8168State, PHY_OCP_WORDS),
        VMSTATE_UINT16(phy_page, RTL8168State),
        VMSTATE_UINT16(phy_param_addr, RTL8168State),
        VMSTATE_UINT16_ARRAY(phy_param, RTL8168State, PHY_PARAM_WORDS),
        VMSTATE_BOOL(phy_an_done, RTL8168State),
        VMSTATE_BOOL(link_reported, RTL8168State),
        VMSTATE_TIMER_PTR(an_timer, RTL8168State),
        VMSTATE_UINT32_ARRAY(eri, RTL8168State, ERI_WORDS),
        VMSTATE_UINT16_ARRAY(ephy, RTL8168State, 32),
        VMSTATE_UINT16_ARRAY(mac_ocp, RTL8168State, MAC_OCP_WORDS),
        VMSTATE_TIMER_PTR(tctr_timer, RTL8168State),
        VMSTATE_INT64(tctr_base_ns, RTL8168State),
        VMSTATE_UINT64_ARRAY(cnt, RTL8168State, CNT_NUM),
        VMSTATE_END_OF_LIST()
    }
};

static const Property rtl8168_properties[] = {
    DEFINE_NIC_PROPERTIES(RTL8168State, conf),
    DEFINE_PROP_UINT32("hwrev", RTL8168State, hwrev, RTL8168_HWREV_8168F),
};

static void rtl8168_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = rtl8168_realize;
    k->exit = rtl8168_exit;
    k->vendor_id = PCI_VENDOR_ID_REALTEK;
    k->device_id = RTL8168_PCI_DEVICE_ID;
    k->revision = 0x07;     /* the 8168F's; realize sets the G's and H's */
    k->subsystem_vendor_id = PCI_VENDOR_ID_REALTEK;
    k->subsystem_id = 0x0123;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    rc->phases.hold = rtl8168_reset_hold;
    dc->desc = "Realtek RTL8168F/G/H (8111F/G/H) PCIe Gigabit Ethernet "
               "(hwrev=0x480 F, 0x4c0 G, 0x541 H)";
    dc->vmsd = &vmstate_rtl8168;
    device_class_set_props(dc, rtl8168_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo rtl8168_info = {
    .name          = TYPE_RTL8168,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(RTL8168State),
    .class_init    = rtl8168_class_init,
    .instance_init = rtl8168_instance_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { },
    },
};

static void rtl8168_register_types(void)
{
    type_register_static(&rtl8168_info);
}

type_init(rtl8168_register_types)
