/*
 * Realtek RTL8125B 2.5 gigabit Ethernet controller (10ec:8125, revision 5), modelled at the level its drivers
 * use it.
 *
 * QEMU had no model of this chip family. What the hardware does was taken from what the two open drivers ask
 * of it: Linux's r8169 (drivers/net/ethernet/realtek, RTL_GIGA_MAC_VER_63) and its Realtek PHY driver, and
 * OpenBSD's rge(4) (sys/dev/pci/if_rge.c 1.52, MAC_R25B). No code was copied from either.
 *
 * What is modelled:
 *  - the register file in BAR2 (64-bit MMIO, 256 KiB: Apple's driver uses offsets up to 0x30e88 on the 8125CP), the
 *    first 256 bytes again in BAR0 (I/O), MSI-X (32 vectors) in BAR4, PM, MSI, PCIe, AER and DSN capabilities;
 *  - MAC address registers (MAC0 and the backup copy at 0x19e0 both hold the permanent address after reset);
 *  - chip reset (ChipCmd bit 4), StopReq and the FIFO-empty / link-list-ready bits drivers wait for;
 *  - the MAC OCP window (0xb0) as a 64 KiB space of 16-bit registers, the PHY OCP window (0xb8) with an
 *    internal 2.5G PHY (ID 0x001cc800) that auto-negotiates with a 2.5GBASE-T partner, the PHY's indirect
 *    parameter windows (0xa436/0xa438, 0xb87c/0xb87e), the PHY MCU patch handshake (0xb820/0xb800), EPHY
 *    (0x80), CSI (0x64/0x68, PCI configuration space), ERI (0x70/0x74) and eFuse (0xdc) windows;
 *  - interrupts: 32-bit IMR 0x38 / ISR 0x3c on INTx, MSI or MSI-X vector 0; the multi-vector mode (INT_CFG0 bit 0,
 *    per-vector ISR 0xd04 and IMR set/clear 0xd0c/0xd00) with each revision's bit layout; link change; the
 *    0x48/0x58 timer interrupt OpenBSD uses for moderation;
 *  - one TX queue (doorbell 0x90 bit 0, processed in a bottom half) and one RX queue, in the 16-byte descriptor
 *    format Linux uses and in the 32-byte format OpenBSD and Apple select (RxConfig bit 24 for RX, MAC OCP 0xeb58
 *    bit 0 for TX), or with 0xd8 bit 1 in the 16-byte RX layout OpenBSD uses on the 8125BP, 8125D and 8126, on every
 *    revision but the 8125A/B; the ring wraps on EOR or at the length given in MAC OCP 0xeb8e/0xeb90 (see rtl8125_next);
 *  - TX checksum offload (IPv4 header, TCP/UDP over IPv4 and IPv6), TSO (GTSENV4/6), VLAN insertion;
 *  - RX filtering (unicast, broadcast, multicast hash, promiscuous), checksum verification, VLAN strip, FCS drop
 *    (0xd8 bit 0);
 *  - the tally counters, dumped by DMA (the extended 8125 layout when MAC OCP 0xea84 asks for it).
 * Revisions (property hwrev, TxConfig bits 30..20): 0x641 RTL8125B (default), 0x609 RTL8125A, 0x688/0x689
 * RTL8125D, 0x681 RTL8125BP, 0x708 RTL8125CP.
 *
 * One file for the RTL8125A/B/D/BP/CP and, as "rtl8126", the RTL8126A: rtl8125_chips[] lists the differences.
 * strict=on (default) refuses what the hardware would not take and logs it as "driver error".
 *
 * Not modelled: RSS and the extra RX/TX queues, the interrupt moderation registers at 0xa00, EEE, wake-up, link power
 * states (aspm-wedge-ms only imitates their worst outcome), DASH, PTP, what the MAC/PHY microcode does, TX "no close"
 * mode. Exact latencies and the PCI revision ids of the 8125D/BP/CP and 8126 0x64a are guesses.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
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
#include "qom/object.h"
#include "trace.h"
#include "qemu/error-report.h"
#include <zlib.h>

#define TYPE_RTL8125 "rtl8125"
#define TYPE_RTL8126 "rtl8126"        /* the same model with the 5 GbE chip's identity */
OBJECT_DECLARE_SIMPLE_TYPE(RTL8125State, RTL8125)

/*
 * 256 KiB: Apple's AppleEthernetRL writes at BAR offset 0x30000 during start on the RTL8125CP (seen in a kernel
 * panic: the fault address was the BAR mapping + 0x30000 when the BAR was 64 KiB).
 */
#define RTL8125_MMIO_SIZE   (256 * KiB)
#define RTL8125_IO_SIZE     256
#define RTL8125_MSIX_SIZE   (16 * KiB)
#define RTL8125_MSIX_VECS   32
#define RTL8125_MSIX_PBA    0x800
#define RTL8125_MAX_FRAGS   64
#define RTL8125_TX_BUF      (256 * KiB)     /* the most one packet with segmentation can be, and room to spare */
#define RTL8125_MAX_FRAME   (16 * KiB)

/* MAC registers (offsets in BAR2) */
#define R_MAC0          0x00
#define R_MAR0          0x08
#define R_CNTR_LO       0x10
#define R_CNTR_HI       0x14
#define R_TXDESC_LO     0x20
#define R_TXDESC_HI     0x24
#define R_INT_CFG0      0x34
#define R_CMD           0x37
#define R_IMR           0x38
#define R_ISR           0x3c
#define R_TXCFG         0x40
#define R_RXCFG         0x44
#define R_TCTR          0x48
#define R_CFG9346       0x50
#define R_TIMERINT0     0x58
#define R_TIMERINT1     0x5c
#define R_PHYAR         0x60
#define R_CSIDR         0x64
#define R_CSIAR         0x68
#define R_PHYSTAT       0x6c
#define R_ERIDR         0x70
#define R_ERIAR         0x74
#define R_EPHYAR        0x80
#define R_TIMERINT2     0x8c
#define R_TXPOLL        0x90
#define R_MACOCP        0xb0
#define R_PHYOCP        0xb8
#define R_MCU           0xd3
#define R_EFUSEAR       0xdc
#define R_CPCMD         0xe0
#define R_INTRMIT       0xe2
#define R_RXDESC_LO     0xe4
#define R_RXDESC_HI     0xe8
#define R_MISC          0xf0    /* byte 0xf2 bit 3 is the RXDV gate */
#define R_TIMERINT3     0xf4
#define R_MAC_BKP       0x19e0
#define R_IMR_CLR_V2    0x0d00      /* multi-vector mode (INT_CFG0 bit 0): one ISR bit per MSI-X vector */
#define R_ISR_V2        0x0d04
#define R_IMR_V2        0x0d08
#define R_IMR_SET_V2    0x0d0c
#define R_RXDESC_CTRL   0x00d8      /* bit 0: strip the FCS from received frames */

#define CMD_STOPREQ     0x80
#define CMD_RESET       0x10
#define CMD_RXENB       0x08
#define CMD_TXENB       0x04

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

#define TXCFG_HWREV_MASK 0x7cf00000u

#define RXCFG_AAP       0x01
#define RXCFG_APM       0x02
#define RXCFG_AM        0x04
#define RXCFG_AB        0x08
#define RXCFG_VLAN_8125 0x00c00000u
#define RXCFG_DESC_V3   0x01000000u     /* 32-byte RX descriptors */

#define CPCMD_RXVLAN    0x0040
#define CPCMD_RXCSUM    0x0020

#define MCU_NOW_IS_OOB  0x80
#define MCU_TX_EMPTY    0x20
#define MCU_RX_EMPTY    0x10
#define MCU_LL_READY    0x02

#define PHYSTAT_FDX     0x0001
#define PHYSTAT_LINK    0x0002
#define PHYSTAT_10      0x0004
#define PHYSTAT_100     0x0008
#define PHYSTAT_1000    0x0010
#define PHYSTAT_RXFLOW  0x0020
#define PHYSTAT_TXFLOW  0x0040
#define PHYSTAT_2500    0x0400

#define PHYSTAT_5000    0x1000
#define CFG9346_UNLOCK  0xc0
#define R_CONFIG0       0x51
#define R_CONFIG2       0x53
#define R_CONFIG5       0x56
#define CONFIG2_CLKREQ  0x80
#define CONFIG5_ASPM    0x01
#define INTCFG0_CLKREQ8126 0x08
#define MISC_RXDV_GATE  0x08            /* in byte 0xf2 */

/* RTL8126 16-byte "v2" RX descriptor: buffer at +0, extsts at +8, cmdsts at +12; 0xd8 bit 1 with RxConfig bit 24 clear */
#define RXDESC_CTRL_V2  0x02
#define RXD4_SOF        0x20000000u
#define RXD4_EOF        0x10000000u
#define RXD4_UDP        0x00080000u
#define RXD4_TCP        0x00040000u
#define RXD4_IPF        0x00020000u
#define RXD4_UDPF       0x00010000u
#define RXD4_TCPF       0x00008000u
#define RXD4X_V6        0x80000000u
#define RXD4X_V4        0x40000000u
#define RXD4X_VTAG      0x00010000u

#define FLAG_BIT        0x80000000u

/* Descriptor bits common to every format */
#define DESC_OWN        0x80000000u
#define DESC_EOR        0x40000000u
#define TXD_FS          0x20000000u
#define TXD_LS          0x10000000u
#define TXD_GTSENV4     0x04000000u
#define TXD_GTSENV6     0x02000000u
#define TXD2_UDPCS      0x80000000u
#define TXD2_TCPCS      0x40000000u
#define TXD2_IPCS       0x20000000u
#define TXD2_VTAG       0x00020000u
#define TXD2_MSS_SHIFT  18
#define TXD2_MSS_MASK   0x7ffu

/* 16-byte RX descriptor */
#define RXD_FS          0x20000000u
#define RXD_LS          0x10000000u
#define RXD_RES         0x00200000u
#define RXD_PID1        0x00040000u
#define RXD_PID0        0x00020000u
#define RXD_IPF         0x00010000u
#define RXD_UDPF        0x00008000u
#define RXD_TCPF        0x00004000u
#define RXD2_V6         0x80000000u
#define RXD2_V4         0x40000000u
#define RXD2_VTAG       0x00010000u

/* 32-byte RX descriptor (cmdsts at +28, extsts at +24, buffer at +16) */
#define RXD3_SOF        0x02000000u
#define RXD3_EOF        0x01000000u
#define RXD3_ERRSUM     0x00100000u
#define RXD3X_V6        0x80000000u
#define RXD3X_V4        0x40000000u
#define RXD3X_UDP       0x20000000u
#define RXD3X_TCP       0x10000000u
#define RXD3X_IPF       0x04000000u
#define RXD3X_UDPF      0x02000000u
#define RXD3X_TCPF      0x01000000u
#define RXD3X_VTAG      0x00010000u

#define RXD_LEN_MASK    0x3fffu

/* PHY (16-bit OCP addresses) */
#define PHY_BMCR        0xa400
#define PHY_BMSR        0xa402
#define PHY_ID1         0xa404
#define PHY_ID2         0xa406
#define PHY_ANAR        0xa408
#define PHY_ANLPAR      0xa40a
#define PHY_ANER        0xa40c
#define PHY_GTCR        0xa412
#define PHY_GTSR        0xa414
#define PHY_MMDCTRL     0xa41a
#define PHY_MMDDATA     0xa41c
#define PHY_EXTSR       0xa41e
#define PHY_STATE       0xa420
#define PHY_PHYSR       0xa434
#define PHY_PARAM_ADDR  0xa436
#define PHY_PARAM_DATA  0xa438
#define PHY_10GBT_CTRL  0xa5d4
#define PHY_10GBT_STAT  0xa5d6
#define PHY_PMA_SPEED   0xa616
#define PHY_MCU_STATUS  0xb800
#define PHY_MCU_CTRL    0xb820
#define PHY_PARAM2_ADDR 0xb87c
#define PHY_PARAM2_DATA 0xb87e

#define BMCR_RESET      0x8000
#define BMCR_LOOP       0x4000
#define BMCR_SPD0       0x2000
#define BMCR_ANEN       0x1000
#define BMCR_PDOWN      0x0800
#define BMCR_ANRESTART  0x0200
#define BMCR_FDX        0x0100
#define BMCR_SPD1       0x0040

#define TALLY_LEGACY_LEN    64
#define TALLY_8125_LEN      0xc0

typedef struct RTL8125Tally {
    uint64_t tx_ok, rx_ok, tx_err;
    uint32_t rx_err;
    uint16_t rx_missed;
    uint64_t rx_unicast, rx_broadcast;
    uint32_t rx_multicast;
    uint64_t tx_octets, rx_octets;
    uint64_t tx_unicast, tx_broadcast, tx_multicast;
    uint32_t tdu, rdu;
} RTL8125Tally;

/* What differs between the chips. pci_rev is the config space revision id. */
/*
 * The DMA audit: every write the model makes into guest memory goes through rtl8125_dma_out(), which checks it against
 * what the driver gave the chip. It reads the descriptor and the registers again for that, rather than trusting the
 * code that does the write.
 */
typedef enum { DMA_RX_DATA, DMA_RX_STATUS, DMA_TX_STATUS, DMA_COUNTERS, DMA_MESSAGE } RTL8125DmaKind;
static const char *const rtl8125_dma_kinds[] = { "rx-data", "rx-status", "tx-status", "counters", "interrupt" };

enum {
    AUD_LONG = 1 << 0, AUD_NOTOWNED = 1 << 1, AUD_OUTSIDE = 1 << 2, AUD_OFF = 1 << 3, AUD_STALE = 1 << 4,
    AUD_MOVED = 1 << 5, AUD_BADADDR = 1 << 6, AUD_RINGHIT = 1 << 7, AUD_TWICE = 1 << 8,
};
static const char *const rtl8125_aud_names[] = {
    "LONG", "NOTOWNED", "OUTSIDE", "OFF", "STALE", "MOVED", "BADADDR", "RINGHIT", "TWICE",
};
#define AUD_MAX_RING    4096    /* a ring without an end mark within this many descriptors has none */
#define AUD_MAX_LOG     200     /* lines per device; the counter goes on */

typedef struct RTL8125AudRing {
    uint64_t base;              /* the address when the engine was turned on */
    uint32_t len;               /* descriptors up to the end mark; 0: no end mark */
    uint32_t len_key;           /* the layout len was counted with */
    bool len_ok;
    uint8_t halves;             /* address halves written since the last reset or stop: bit 0 low, bit 1 high */
} RTL8125AudRing;

typedef struct RTL8125Chip {
    uint32_t hwrev;
    const char *name;
    uint8_t pci_rev;
    uint8_t tx_vec, link_vec;   /* multi-vector interrupt layout */
    uint16_t maxspeed;
    bool is8126;
    bool no_stop_idle;          /* 8125A: 0xe2 does not report the DMA engines idle */
    bool udp_bug;               /* 8125A/B: a short UDP frame to a PTP port stops the transmitter */
    bool rx_v2;                 /* 0xd8 bit 1 selects the newer 16-byte RX layout: all but the 8125A/B */
} RTL8125Chip;

static const RTL8125Chip rtl8125_chips[] = {
    { 0x609, "RTL8125A",  0x04, 16, 21, 2500, false, true,  true,  false },
    { 0x641, "RTL8125B",  0x05, 16, 21, 2500, false, false, true,  false },
    { 0x688, "RTL8125D",  0x0c, 16, 18, 2500, false, false, false, true },
    { 0x689, "RTL8125D",  0x0c, 16, 18, 2500, false, false, false, true },
    { 0x681, "RTL8125BP", 0x05,  0, 29, 2500, false, false, false, true },
    { 0x708, "RTL8125CP", 0x05, 27, 29, 2500, false, false, false, true },
    { 0x649, "RTL8126A",  0x01, 16, 21, 5000, true,  false, false, true },
    { 0x64a, "RTL8126A",  0x02, 16, 21, 5000, true,  false, false, true },
};

/* Driver mistakes the model reports; each kind is logged at most 5 times. */
enum { BAD_LOCKED, BAD_WINDOW, BAD_RESET, BAD_OOB, BAD_ALIGN, BAD_NORING, BAD_BUSMASTER, BAD_POLL, BAD_EPHY, BAD_MCU,
       BAD_UDP, BAD_FORCE, BAD_DESC, BAD_QUIESCE, BAD_RXCFG, BAD_PATCH, BAD__N };

struct RTL8125State {
    PCIDevice parent_obj;

    NICState *nic;
    NICConf conf;
    MemoryRegion mmio;
    MemoryRegion io;
    MemoryRegion msix;

    uint8_t regs[RTL8125_MMIO_SIZE];
    uint16_t mac_ocp[0x8000];
    uint16_t ephy[128];
    uint8_t eri[0x1000];

    uint16_t phy[0x8000];
    uint16_t phy_param[0x10000];
    uint16_t phy_param2[0x10000];
    uint16_t phy_param_addr;
    uint16_t phy_param2_addr;

    uint32_t tx_idx;
    uint32_t rx_idx;
    bool rx_blocked;

    bool link_up;
    bool an_done;
    bool bmsr_link_latch;   /* BMSR link status is latched low until read */
    uint32_t speed;         /* 10, 100, 1000, 2500 */
    bool fdx;

    bool irq_level;
    uint32_t imr2;          /* multi-vector mask, set through 0xd0c, cleared through 0xd00 */
    uint32_t irq2_level;    /* vectors already signalled */
    int64_t tctr_base;      /* virtual ns when TCTR was zeroed */

    QEMUTimer *an_timer;
    QEMUTimer *intr_timer;
    QEMUTimer *rx_poll_timer;
    QEMUBH *tx_bh;

    struct NetTxPkt *tx_pkt;
    RTL8125Tally tally;

    /* properties */
    uint32_t hwrev;         /* TxConfig bits 30..20 */
    uint32_t an_delay_ms;
    bool x_tcam_done;
    const RTL8125Chip *chip;
    bool strict;
    uint32_t partner;       /* fastest speed the link partner offers */
    uint32_t reset_us, window_us, mcu_us, idle_us, phy_up_ms;
    char *boot_state;       /* clean, firmware, windows, ups */
    char *mac_fault;        /* none, live-zero, live-other, all-zero */
    char *mcu_fault;        /* none, phy, mac, both */
    uint32_t lost_irq, flap_ms, flap_count, aspm_wedge_ms;

    int64_t reset_until, window_until, idle_at, mcu_at, phy_up_at, wedge_at;
    uint32_t window_reg;    /* the window still busy until window_until */
    bool stopreq, tx_hung, wedged, rx_ring_set, tx_ring_set;
    uint32_t msi_count, flaps_left;
    uint32_t bad_count[BAD__N], bad_total;
    QEMUTimer *flap_timer;

    RTL8125AudRing aud_rx, aud_tx;
    bool aud_cntr_hi;           /* counter address high half written since the last reset */
    bool audit_scan, audit_block;
    char *x_break;              /* test only: leave out one of the model's own checks, to prove the audit sees it */
    uint64_t dma_writes, dma_suspicious;
    uint8_t *tx_buf;
    QLIST_ENTRY(RTL8125State) next;
};

static QLIST_HEAD(, RTL8125State) rtl8125_devices = QLIST_HEAD_INITIALIZER(rtl8125_devices);

static inline int64_t now_ns(void) { return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL); }

static void G_GNUC_PRINTF(3, 4) rtl8125_bad(RTL8125State *s, int kind, const char *fmt, ...)
{
    g_autofree char *msg = NULL;
    va_list ap;

    s->bad_total++;
    if (s->bad_count[kind]++ >= 5) {
        return;
    }
    va_start(ap, fmt);
    msg = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    warn_report("%s: driver error: %s", s->chip->name, msg);
}

/* ---- register file helpers ---- */

static inline uint8_t r8(RTL8125State *s, uint32_t a) { return s->regs[a]; }
static inline uint16_t r16(RTL8125State *s, uint32_t a) { return lduw_le_p(&s->regs[a]); }
static inline uint32_t r32(RTL8125State *s, uint32_t a) { return ldl_le_p(&s->regs[a]); }
static inline void w8(RTL8125State *s, uint32_t a, uint8_t v) { s->regs[a] = v; }
static inline void w16(RTL8125State *s, uint32_t a, uint16_t v) { stw_le_p(&s->regs[a], v); }
static inline void w32(RTL8125State *s, uint32_t a, uint32_t v) { stl_le_p(&s->regs[a], v); }

static inline bool touches(hwaddr addr, unsigned size, uint32_t reg, unsigned rsize)
{
    return addr < reg + rsize && reg < addr + size;
}

/* ---- DMA audit ---- */

/* Where a descriptor's fields are. One place for the engines, the ready poll and the audit. */
typedef struct RTL8125Layout {
    unsigned stride, cmd, addr;
    const char *name;
} RTL8125Layout;

static bool rtl8125_rx_v2(RTL8125State *s);

static RTL8125Layout rtl8125_rx_layout(RTL8125State *s)
{
    if (r32(s, R_RXCFG) & RXCFG_DESC_V3) {
        return (RTL8125Layout) { 32, 28, 16, "rx32" };
    }
    if (rtl8125_rx_v2(s)) {
        return (RTL8125Layout) { 16, 12, 0, "rx16-new" };
    }
    return (RTL8125Layout) { 16, 0, 8, "rx16-old" };
}

static RTL8125Layout rtl8125_tx_layout(RTL8125State *s)
{
    unsigned stride = (s->mac_ocp[0xeb58 >> 1] & 1) ? 32 : 16;

    return (RTL8125Layout) { stride, 0, 8, stride == 32 ? "tx32" : "tx16" };
}

static uint64_t rtl8125_ring_base(RTL8125State *s, bool rx)
{
    return rx ? ((uint64_t)r32(s, R_RXDESC_HI) << 32) | r32(s, R_RXDESC_LO)
              : ((uint64_t)r32(s, R_TXDESC_HI) << 32) | r32(s, R_TXDESC_LO);
}

static bool rtl8125_breaks(RTL8125State *s, const char *what)
{
    return s->x_break && !strcmp(s->x_break, what);
}

/* How long the driver made its ring: counted once per start and layout, before the first write into it. */
static uint32_t rtl8125_aud_len(RTL8125State *s, bool rx)
{
    RTL8125AudRing *a = rx ? &s->aud_rx : &s->aud_tx;
    RTL8125Layout l = rx ? rtl8125_rx_layout(s) : rtl8125_tx_layout(s);
    uint32_t given = (s->mac_ocp[0xeb8c >> 1] & 1) ? s->mac_ocp[(rx ? 0xeb8e : 0xeb90) >> 1] * 4 : 0;
    uint32_t key = given << 8 | l.stride | l.cmd;

    if (!a->len_ok || a->len_key != key) {
        uint64_t base = rtl8125_ring_base(s, rx);
        uint8_t chunk[64 * 32];

        a->len = given;
        /*
         * Not looked for in a send ring: it may get its end mark only when the driver fills the last descriptor, and
         * then a stray bit in the memory behind it would be taken for one. rtl8125_audit() sees it go by.
         */
        for (uint32_t i = 0; rx && i < (given ? MIN(given, AUD_MAX_RING) : AUD_MAX_RING); i++) {
            if (i % 64 == 0 && pci_dma_read(PCI_DEVICE(s), base + (uint64_t)i * l.stride, chunk, 64 * l.stride)) {
                break;
            }
            if (ldl_le_p(chunk + (i % 64) * l.stride + l.cmd) & DESC_EOR) {
                a->len = i + 1;
                break;
            }
        }
        a->len_key = key;
        a->len_ok = true;
    }
    return a->len;
}

static bool rtl8125_aud_overlap(uint64_t a, uint64_t alen, uint64_t b, uint64_t blen)
{
    return a < b + blen && b < a + alen;
}

/* Does [addr, addr + len) touch the descriptor ring of any of these cards? */
static bool rtl8125_aud_hits_ring(uint64_t addr, uint64_t len)
{
    RTL8125State *o;

    QLIST_FOREACH(o, &rtl8125_devices, next) {
        uint8_t cmd = r8(o, R_CMD);

        if ((cmd & CMD_RXENB) && o->aud_rx.len_ok &&
            rtl8125_aud_overlap(addr, len, rtl8125_ring_base(o, true),
                                (uint64_t)o->aud_rx.len * rtl8125_rx_layout(o).stride)) {
            return true;
        }
        if ((cmd & CMD_TXENB) && o->aud_tx.len_ok &&
            rtl8125_aud_overlap(addr, len, rtl8125_ring_base(o, false),
                                (uint64_t)o->aud_tx.len * rtl8125_tx_layout(o).stride)) {
            return true;
        }
    }
    return false;
}

/* audit-scan=on: is this memory posted for receiving a second time, on any of these cards? */
static bool rtl8125_aud_twice(RTL8125State *s, uint32_t idx, uint64_t addr, uint64_t len)
{
    static uint8_t ring[AUD_MAX_RING * 32];
    RTL8125State *o;

    QLIST_FOREACH(o, &rtl8125_devices, next) {
        RTL8125Layout l = rtl8125_rx_layout(o);

        if (!(r8(o, R_CMD) & CMD_RXENB) || !o->aud_rx.len_ok || !o->aud_rx.len || o->aud_rx.len > AUD_MAX_RING ||
            pci_dma_read(PCI_DEVICE(o), rtl8125_ring_base(o, true), ring, o->aud_rx.len * l.stride)) {
            continue;
        }
        for (uint32_t i = 0; i < o->aud_rx.len; i++) {
            const uint8_t *p = ring + i * l.stride;
            uint32_t cmd = ldl_le_p(p + l.cmd);

            if ((o != s || i != idx) && (cmd & DESC_OWN) &&
                rtl8125_aud_overlap(addr, len, ldq_le_p(p + l.addr), cmd & RXD_LEN_MASK)) {
                return true;
            }
        }
    }
    return false;
}

static unsigned rtl8125_audit(RTL8125State *s, RTL8125DmaKind kind, uint64_t addr, uint64_t len, uint32_t idx)
{
    bool rx = kind == DMA_RX_DATA || kind == DMA_RX_STATUS;
    RTL8125AudRing *a = rx ? &s->aud_rx : &s->aud_tx;
    RTL8125Layout l = rx ? rtl8125_rx_layout(s) : rtl8125_tx_layout(s);
    uint64_t base = rtl8125_ring_base(s, rx), da = base + (uint64_t)idx * l.stride;
    unsigned flags = 0;
    uint8_t desc[32] = { 0 };
    uint32_t cmd;

    if (addr < 4 * KiB || !address_space_access_valid(pci_get_address_space(PCI_DEVICE(s)), addr, len, true,
                                                      MEMTXATTRS_UNSPECIFIED)) {
        flags |= AUD_BADADDR;
    }
    if (kind == DMA_MESSAGE) {
        /* on a PC a message that doesn't go to the interrupt controllers' window is a write into memory */
        return (addr >> 20) == 0xfee ? 0 : AUD_BADADDR;
    }
    if (kind == DMA_COUNTERS) {
        return flags | (s->aud_cntr_hi ? 0 : AUD_STALE) | (rtl8125_aud_hits_ring(addr, len) ? AUD_RINGHIT : 0);
    }
    if (!(r8(s, R_CMD) & (rx ? CMD_RXENB : CMD_TXENB)) || (rx && (r8(s, R_MISC + 2) & MISC_RXDV_GATE))) {
        flags |= AUD_OFF;
    }
    if (a->halves != 3 || s->stopreq) {
        flags |= AUD_STALE;
    }
    if (a->base != base) {
        flags |= AUD_MOVED;
    }
    /* a send ring's end is not known before its end mark has gone by */
    if (idx >= (rtl8125_aud_len(s, rx) || rx ? a->len : AUD_MAX_RING)) {
        flags |= AUD_OUTSIDE;
    }
    pci_dma_read(PCI_DEVICE(s), da, desc, l.stride);
    cmd = ldl_le_p(desc + l.cmd);
    if (!(cmd & DESC_OWN)) {
        flags |= AUD_NOTOWNED;
    }
    if (!rx && !a->len && (cmd & DESC_EOR)) {
        a->len = idx + 1;
    }
    if (kind == DMA_RX_DATA) {
        if (ldq_le_p(desc + l.addr) != addr) {
            flags |= AUD_NOTOWNED;
        }
        if (len > (cmd & RXD_LEN_MASK)) {
            flags |= AUD_LONG;
        }
        if (rtl8125_aud_hits_ring(addr, len)) {
            flags |= AUD_RINGHIT;
        }
        if (s->audit_scan && rtl8125_aud_twice(s, idx, addr, len)) {
            flags |= AUD_TWICE;
        }
    } else if (addr < da || addr + len > da + l.stride) {
        flags |= AUD_OUTSIDE;
    }
    return flags;
}

/* Checks and records one write. False: audit-block=on and the write is suspicious, don't do it. */
static bool rtl8125_dma_check(RTL8125State *s, RTL8125DmaKind kind, uint64_t addr, uint64_t len, uint32_t idx,
                              const uint8_t *raw)
{
    PCIDevice *d = PCI_DEVICE(s);
    unsigned flags = rtl8125_audit(s, kind, addr, len, idx);
    bool rx = kind == DMA_RX_DATA || kind == DMA_RX_STATUS;
    g_autoptr(GString) m = NULL;

    trace_rtl8125_dma_write(addr, len);
    s->dma_writes++;
    if (flags) {
        s->dma_suspicious++;
    }
    if (!trace_event_get_state_backends(TRACE_RTL8125_DMA) && (!flags || s->dma_suspicious > AUD_MAX_LOG)) {
        return !flags || !s->audit_block;
    }
    m = g_string_new(NULL);
    g_string_printf(m, "%s %02x:%02x.%x %s t=%.6f #%" PRIu64 " %s 0x%" PRIx64 "+%" PRIu64, s->chip->name,
                    pci_dev_bus_num(d), PCI_SLOT(d->devfn), PCI_FUNC(d->devfn), DEVICE(d)->id ? DEVICE(d)->id : "-",
                    now_ns() / 1e9, s->dma_writes, rtl8125_dma_kinds[kind], addr, len);
    if (kind <= DMA_TX_STATUS) {
        RTL8125Layout l = rx ? rtl8125_rx_layout(s) : rtl8125_tx_layout(s);

        g_string_append_printf(m, " ring 0x%" PRIx64 "/%u index %u %s desc", rtl8125_ring_base(s, rx),
                               rtl8125_aud_len(s, rx), idx, l.name);
        for (unsigned i = 0; i < l.stride; i += 4) {
            g_string_append_printf(m, " %08x", ldl_le_p(raw + i));
        }
    }
    g_string_append_printf(m, " rx=%s tx=%s flags", !(r8(s, R_CMD) & CMD_RXENB) ? "off" :
                           (r8(s, R_MISC + 2) & MISC_RXDV_GATE) ? "gated" : s->stopreq ? "stopping" : "on",
                           !(r8(s, R_CMD) & CMD_TXENB) ? "off" : s->stopreq ? "stopping" : "on");
    for (unsigned i = 0; i < ARRAY_SIZE(rtl8125_aud_names); i++) {
        if (flags & (1u << i)) {
            g_string_append_printf(m, " %s", rtl8125_aud_names[i]);
        }
    }
    trace_rtl8125_dma(m->str, flags ? "" : " none");
    if (flags && s->dma_suspicious <= AUD_MAX_LOG) {
        warn_report("suspicious DMA write%s: %s", s->audit_block ? " (blocked)" : "", m->str);
    }
    return !flags || !s->audit_block;
}

static void rtl8125_dma_out(RTL8125State *s, RTL8125DmaKind kind, uint64_t addr, const void *buf, uint64_t len,
                            uint32_t idx, const uint8_t *raw)
{
    if (rtl8125_dma_check(s, kind, addr, len, idx, raw)) {
        pci_dma_write(PCI_DEVICE(s), addr, buf, len);
    }
}

/* Interrupt messages are memory writes of the device too. */
static void rtl8125_message(RTL8125State *s, unsigned vector)
{
    PCIDevice *d = PCI_DEVICE(s);
    bool x = msix_enabled(d);

    if (x ? !msix_is_masked(d, vector) : !msi_is_masked(d, vector)) {
        MSIMessage msg = x ? msix_get_message(d, vector) : msi_get_message(d, vector);

        if (!rtl8125_dma_check(s, DMA_MESSAGE, msg.address, 4, vector, NULL)) {
            return;
        }
    }
    if (x) {
        msix_notify(d, vector);
    } else {
        msi_notify(d, vector);
    }
}

/* the one TX fragment is s->tx_buf, which stays */
static void rtl8125_keep_buf(void *opaque, void *base, size_t len)
{
}

static bool rtl8125_multivec(RTL8125State *s)
{
    return (r8(s, R_INT_CFG0) & 0x01) && msix_enabled(PCI_DEVICE(s));
}

/*
 * Multi-vector mode: one ISR/IMR bit per MSI-X vector, vector N = bit N. Which bit means what depends on the
 * revision's interrupt layout (Realtek's r8125 9.018.00 vendor driver, "HwCurrIsrVer"): RX queue n is bit n
 * everywhere; TX queue 0 and link change are 16/21 on the 8125A/B (V2), 16/18 on the 8125D (V5), shared with RX
 * and 29 on the 8125BP (V4), 27/29 on the 8125CP (V7). AppleEthernetRL on the 8125CP masks bits 0 and 27
 * together and enables 29 for the link, which matches V7.
 */
#define VEC_RX0     0
static unsigned rtl8125_tx_vector(RTL8125State *s) { return s->chip->tx_vec; }
static unsigned rtl8125_link_vector(RTL8125State *s) { return s->chip->link_vec; }

/* fault lost-irq=N: every Nth message never reaches the CPU, as after a lost posted write */
static bool rtl8125_msi_lost(RTL8125State *s)
{
    if (s->lost_irq && ++s->msi_count % s->lost_irq == 0) {
        info_report("%s: fault: interrupt message %u lost (status 0x%08x)", s->chip->name, s->msi_count, r32(s, R_ISR));
        return true;
    }
    return false;
}

static void rtl8125_update_irq2(RTL8125State *s)
{
    uint32_t pending = r32(s, R_ISR_V2) & s->imr2;
    uint32_t rise = pending & ~s->irq2_level;

    trace_rtl8125_irq2(r32(s, R_ISR_V2), s->imr2);
    for (unsigned v = 0; v < RTL8125_MSIX_VECS; v++) {
        if ((rise & (1u << v)) && !rtl8125_msi_lost(s)) {
            rtl8125_message(s, v);
        }
    }
    s->irq2_level = pending;
}

static void rtl8125_update_irq(RTL8125State *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint32_t isr = r32(s, R_ISR), imr = r32(s, R_IMR);
    bool level = (isr & imr) != 0;

    trace_rtl8125_irq(isr, imr, level);
    if (rtl8125_multivec(s)) {
        rtl8125_update_irq2(s);
    } else if (msix_enabled(d)) {
        if (level && !s->irq_level && !rtl8125_msi_lost(s)) {
            rtl8125_message(s, 0);
        }
    } else if (msi_enabled(d)) {
        if (level && !s->irq_level && !rtl8125_msi_lost(s)) {
            rtl8125_message(s, 0);
        }
    } else {
        pci_set_irq(d, level);
    }
    s->irq_level = level;
}

static void rtl8125_set_isr(RTL8125State *s, uint32_t bits)
{
    uint32_t v2 = 0;

    if (bits & (ISR_ROK | ISR_RER | ISR_RDU | ISR_FOVW)) {
        v2 |= 1u << VEC_RX0;
    }
    if (bits & (ISR_TOK | ISR_TER | ISR_TDU)) {
        v2 |= 1u << rtl8125_tx_vector(s);
    }
    if (bits & ISR_LINKCHG) {
        v2 |= 1u << rtl8125_link_vector(s);
    }
    w32(s, R_ISR, r32(s, R_ISR) | bits);
    w32(s, R_ISR_V2, r32(s, R_ISR_V2) | v2);
    rtl8125_update_irq(s);
}

/* ---- PHY ---- */

static void rtl8125_phy_defaults(RTL8125State *s)
{
    s->phy[PHY_BMCR >> 1] = BMCR_ANEN | BMCR_SPD1;
    s->phy[PHY_ANAR >> 1] = 0x0de1;     /* 10/100 HD/FD, pause, asym pause, 802.3 */
    s->phy[PHY_GTCR >> 1] = 0x0200;     /* 1000BASE-T FD */
    s->phy[PHY_10GBT_CTRL >> 1] = s->chip->is8126 ? 0x0180 : 0x0080;
    s->phy[0xa5b4 >> 1] = s->chip->no_stop_idle ? 0 : 0x8000;   /* set: forced speeds do not link */
}

static void rtl8125_set_link(RTL8125State *s, bool up)
{
    if (s->link_up == up) {
        return;
    }
    s->link_up = up;
    if (!up) {
        s->an_done = false;
        s->bmsr_link_latch = true;
    }
    trace_rtl8125_link(up, s->speed, s->fdx);
    rtl8125_set_isr(s, ISR_LINKCHG);
    if (up) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static bool rtl8125_phy_can_link(RTL8125State *s)
{
    return !qemu_get_queue(s->nic)->link_down && !(s->phy[PHY_BMCR >> 1] & BMCR_PDOWN) &&
           !(s->mac_ocp[0xd42c >> 1] & 0x0100);
}

static void rtl8125_phy_restart(RTL8125State *s)
{
    timer_del(s->an_timer);
    rtl8125_set_link(s, false);
    s->an_done = false;
    if (rtl8125_phy_can_link(s)) {
        timer_mod(s->an_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->an_delay_ms);
    }
}

/* The partner offers every full duplex mode up to partner=; the best common mode wins. */
static void rtl8125_an_timer(void *opaque)
{
    RTL8125State *s = opaque;
    uint16_t bmcr = s->phy[PHY_BMCR >> 1];

    if (!rtl8125_phy_can_link(s)) {
        return;
    }
    if (bmcr & BMCR_ANEN) {
        uint16_t anar = s->phy[PHY_ANAR >> 1];
        uint16_t gtcr = s->phy[PHY_GTCR >> 1];
        uint16_t ctl10g = s->phy[PHY_10GBT_CTRL >> 1];

        if ((ctl10g & 0x0100) && s->chip->maxspeed >= 5000 && s->partner >= 5000) {
            s->speed = 5000, s->fdx = true;
        } else if ((ctl10g & 0x0080) && s->partner >= 2500) {
            s->speed = 2500, s->fdx = true;
        } else if ((gtcr & 0x0300) && s->partner >= 1000) {
            s->speed = 1000, s->fdx = !!(gtcr & 0x0200);
        } else if ((anar & 0x0180) && s->partner >= 100) {
            s->speed = 100, s->fdx = !!(anar & 0x0100);
        } else if (anar & 0x0060) {
            s->speed = 10, s->fdx = !!(anar & 0x0040);
        } else {
            return;     /* nothing in common: no link */
        }
        s->an_done = true;
    } else {
        if (s->strict && (s->phy[0xa5b4 >> 1] & 0x8000)) {
            rtl8125_bad(s, BAD_FORCE, "forced speed (BMCR 0x%04x) with PHY 0xa5b4 bit 15 set: no link", bmcr);
            return;
        }
        s->speed = (bmcr & BMCR_SPD1) ? 1000 : (bmcr & BMCR_SPD0) ? 100 : 10;
        s->fdx = !!(bmcr & BMCR_FDX);
        s->an_done = false;
    }
    rtl8125_set_link(s, true);
}

static uint16_t rtl8125_physr(RTL8125State *s)
{
    uint16_t v = 0;

    if (!s->link_up) {
        return 0;
    }
    switch (s->speed) {
    case 5000: v = 0x0220; break;
    case 2500: v = 0x0210; break;
    case 1000: v = 0x0020; break;
    case 100:  v = 0x0010; break;
    default:   v = 0x0000; break;
    }
    v |= 0x0004;                        /* link */
    if (s->fdx) {
        v |= 0x0008;
    }
    if (s->speed >= 1000) {
        v |= 0x0800;                    /* master */
    }
    return v;
}

static bool rtl8125_mcu_refuses(RTL8125State *s, const char *which)
{
    return s->mcu_fault && (!strcmp(s->mcu_fault, which) || !strcmp(s->mcu_fault, "both"));
}

/* The PHY's controller stops for a patch only some time after it is asked to. */
static bool rtl8125_phy_patch_ready(RTL8125State *s)
{
    return (s->phy[PHY_MCU_CTRL >> 1] & 0x0010) && now_ns() >= s->mcu_at && !rtl8125_mcu_refuses(s, "phy");
}

static uint16_t rtl8125_phy_read(RTL8125State *s, uint16_t addr)
{
    uint16_t v;

    addr &= 0xfffe;
    switch (addr) {
    case PHY_BMSR:
        v = 0x7949;                     /* 10/100 caps, extended status, preamble suppression, AN able */
        if (s->link_up && !s->bmsr_link_latch) {
            v |= 0x0004;
        }
        s->bmsr_link_latch = false;
        if (s->an_done) {
            v |= 0x0020;
        }
        break;
    case PHY_ID1:
        v = 0x001c;
        break;
    case PHY_ID2:
        v = 0xc800;
        break;
    case PHY_ANLPAR:
        v = !s->an_done ? 0 : s->partner >= 100 ? 0x45e1 : 0x4461;  /* ack, pause, 10/100 HD/FD */
        break;
    case PHY_ANER:
        v = s->an_done ? 0x0001 : 0;
        break;
    case PHY_GTSR:
        v = !s->an_done ? 0 : s->partner >= 1000 ? 0x7c00 : 0x4000;    /* master, local/remote OK, partner 1000 FD/HD */
        break;
    case PHY_MMDDATA:
        v = 0;                          /* MMD over clause 22 reads 0 on the internal PHY */
        break;
    case PHY_EXTSR:
        v = 0x3000;
        break;
    case PHY_STATE:
        /* 5 powered down, 2 resumed from power saving, 3 running; 1 while it is still starting */
        v = (s->phy[addr >> 1] & ~7) | ((s->phy[PHY_BMCR >> 1] & BMCR_PDOWN) ? 5 : now_ns() < s->phy_up_at ? 1 :
                                        (s->mac_ocp[0xd42c >> 1] & 0x0100) ? 2 : 3);
        break;
    case PHY_PHYSR:
        v = rtl8125_physr(s);
        break;
    case PHY_PARAM_DATA:
        v = s->phy_param[s->phy_param_addr];
        break;
    case PHY_10GBT_STAT:
        v = !s->an_done || s->partner < 2500 ? 0 : 0x3020 | (s->partner >= 5000 ? 0x40 : 0);
        break;
    case PHY_PMA_SPEED:
        v = s->chip->is8126 ? 0x6070 : 0x2070;  /* (5G,) 2.5G, 1G, 100M, 10M capable */
        break;
    case PHY_MCU_STATUS:
        v = (s->phy[addr >> 1] & ~0x0040) | (rtl8125_phy_patch_ready(s) ? 0x0040 : 0);
        break;
    case PHY_PARAM2_DATA:
        v = s->phy_param2[s->phy_param2_addr];
        break;
    default:
        v = s->phy[addr >> 1];
        break;
    }
    trace_rtl8125_phy_read(addr, v);
    return v;
}

static void rtl8125_phy_write(RTL8125State *s, uint16_t addr, uint16_t val)
{
    addr &= 0xfffe;
    trace_rtl8125_phy_write(addr, val);
    switch (addr) {
    case PHY_BMCR: {
        uint16_t old = s->phy[addr >> 1];

        s->phy[addr >> 1] = val & ~(BMCR_RESET | BMCR_ANRESTART);
        if ((val & BMCR_RESET) || ((old & BMCR_PDOWN) && !(val & BMCR_PDOWN))) {
            s->phy_up_at = now_ns() + (int64_t)s->phy_up_ms * SCALE_MS;
        }
        if ((val & (BMCR_RESET | BMCR_ANRESTART)) ||
            ((old & BMCR_PDOWN) && !(val & BMCR_PDOWN)) ||
            ((old ^ val) & (BMCR_ANEN | BMCR_SPD0 | BMCR_SPD1 | BMCR_FDX))) {
            rtl8125_phy_restart(s);
        } else if (!(old & BMCR_PDOWN) && (val & BMCR_PDOWN)) {
            timer_del(s->an_timer);
            rtl8125_set_link(s, false);
        }
        break;
    }
    case PHY_BMSR: case PHY_ID1: case PHY_ID2: case PHY_ANLPAR: case PHY_ANER:
    case PHY_GTSR: case PHY_EXTSR: case PHY_PHYSR: case PHY_10GBT_STAT: case PHY_PMA_SPEED:
        break;
    case PHY_MCU_CTRL:
        if ((val & 0x0010) && !(s->phy[addr >> 1] & 0x0010)) {
            s->mcu_at = now_ns() + (int64_t)s->mcu_us * SCALE_US;
        }
        s->phy[addr >> 1] = val;
        break;
    case PHY_PARAM_ADDR:
        s->phy_param_addr = val;
        break;
    case PHY_PARAM_DATA:
        s->phy_param[s->phy_param_addr++] = val;
        break;
    case PHY_PARAM2_ADDR:
        s->phy_param2_addr = val;
        break;
    case PHY_PARAM2_DATA:
        s->phy_param2[s->phy_param2_addr++] = val;
        break;
    default:
        s->phy[addr >> 1] = val;
        break;
    }
}

/* ---- MAC OCP ---- */

static uint16_t rtl8125_mac_ocp_read(RTL8125State *s, uint16_t addr)
{
    uint16_t v;

    addr &= 0xfffe;
    switch (addr) {
    case 0xe00e:
        v = s->mac_ocp[addr >> 1] & ~0x2000;    /* drivers wait for bit 13 to drop */
        break;
    case 0xc33e:
        /*
         * AppleEthernetRL loads entries through 0xc33e..0xc34c (index, data, command), sets bit 6 of 0xc33e
         * and polls until it drops: the access is done at once here.
         */
        if (s->x_tcam_done) {
            s->mac_ocp[addr >> 1] &= ~0x0040;
        }
        v = s->mac_ocp[addr >> 1];
        break;
    default:
        v = s->mac_ocp[addr >> 1];
        break;
    }
    trace_rtl8125_mac_ocp_read(addr, v);
    return v;
}

static void rtl8125_mac_ocp_write(RTL8125State *s, uint16_t addr, uint16_t val)
{
    addr &= 0xfffe;
    trace_rtl8125_mac_ocp_write(addr, val);
    /* 0xf9f8..0xf9fe hold the version of the patch, which rge(4) writes last, with the breakpoints on */
    if (addr >= 0xf800 && addr < 0xfc00 && (addr & 0xfff8) != 0xf9f8 && s->strict) {
        if (s->mac_ocp[0xfc26 >> 1] & 0x8000) {
            rtl8125_bad(s, BAD_MCU, "MAC microcode 0x%04x written while its breakpoints are on (0xfc26): ignored", addr);
            return;
        }
    }
    if (addr >= 0xf800 && addr < 0xfc48 && rtl8125_mcu_refuses(s, "mac")) {
        return;
    }
    if (addr == 0xe8de && (s->mac_ocp[addr >> 1] ^ val) & 0x4000) {
        s->idle_at = now_ns() + (int64_t)s->idle_us * SCALE_US;
    }
    if (addr == 0xd42c && (s->mac_ocp[addr >> 1] & ~val & 0x0100)) {
        s->mac_ocp[addr >> 1] = val;
        rtl8125_phy_restart(s);
    }
    s->mac_ocp[addr >> 1] = val;
}

/* ---- tally counters ---- */

static void rtl8125_tally_cmd(RTL8125State *s, uint32_t lo)
{
    uint64_t addr = ((uint64_t)r32(s, R_CNTR_HI) << 32) | (lo & ~0x3fu);
    RTL8125Tally *t = &s->tally;

    if (lo & 0x1) {                     /* reset */
        memset(t, 0, sizeof(*t));
    }
    if (lo & 0x8) {                     /* dump */
        uint8_t b[TALLY_8125_LEN] = { 0 };
        size_t len = (s->mac_ocp[0xea84 >> 1] & 0x3) ? TALLY_8125_LEN : TALLY_LEGACY_LEN;

        stq_le_p(b + 0x00, t->tx_ok);
        stq_le_p(b + 0x08, t->rx_ok);
        stq_le_p(b + 0x10, t->tx_err);
        stl_le_p(b + 0x18, t->rx_err);
        stw_le_p(b + 0x1c, t->rx_missed);
        stq_le_p(b + 0x24, 0);
        stq_le_p(b + 0x28, t->rx_unicast);
        stq_le_p(b + 0x30, t->rx_broadcast);
        stl_le_p(b + 0x38, t->rx_multicast);
        stq_le_p(b + 0x40, t->tx_octets);
        stq_le_p(b + 0x48, t->rx_octets);
        stq_le_p(b + 0x50, t->rx_multicast);
        stq_le_p(b + 0x58, t->tx_unicast);
        stq_le_p(b + 0x60, t->tx_broadcast);
        stq_le_p(b + 0x68, t->tx_multicast);
        stl_le_p(b + 0xb8, t->tdu);
        stl_le_p(b + 0xbc, t->rdu);
        rtl8125_dma_out(s, DMA_COUNTERS, addr, b, len, 0, NULL);
    }
    w32(s, R_CNTR_LO, lo & ~0x9u);
}

/* ---- interrupt timer (TCTR 0x48 / TimerInt0 0x58), 125 MHz ---- */

static void rtl8125_intr_timer_arm(RTL8125State *s)
{
    uint32_t ticks = r32(s, R_TIMERINT0);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t due = s->tctr_base + (int64_t)ticks * 8;

    if (!ticks) {
        timer_del(s->intr_timer);
        return;
    }
    timer_mod(s->intr_timer, MAX(due, now));
}

static void rtl8125_intr_timer(void *opaque)
{
    RTL8125State *s = opaque;

    rtl8125_set_isr(s, ISR_TIMEOUT);
}

/* ---- reset ---- */

static void rtl8125_soft_reset(RTL8125State *s)
{
    w32(s, R_ISR, 0);
    w32(s, R_IMR, 0);
    w32(s, R_ISR_V2, 0);
    s->imr2 = 0;
    s->irq2_level = 0;
    w8(s, R_CMD, 0);
    s->stopreq = false;
    s->tx_hung = false;
    w16(s, R_TXPOLL, 0);
    s->tx_idx = 0;
    s->rx_idx = 0;
    s->rx_blocked = false;
    timer_del(s->rx_poll_timer);
    net_tx_pkt_reset(s->tx_pkt, rtl8125_keep_buf, NULL);
    s->aud_rx.halves = s->aud_tx.halves = 0;
    s->aud_cntr_hi = false;
    rtl8125_update_irq(s);
}

/*
 * What the driver finds at power-on. Firmware always leaves the chip to its management controller (out-of-band mode)
 * with its PCIe power saving on. boot-state adds what a PC's firmware or Windows' fast startup leaves behind.
 */
static void rtl8125_boot_state(RTL8125State *s)
{
    const char *b = s->boot_state ? s->boot_state : "clean";

    w8(s, R_MCU, MCU_NOW_IS_OOB);
    w8(s, R_CONFIG5, CONFIG5_ASPM);
    if (s->chip->is8126) {
        w8(s, R_INT_CFG0, INTCFG0_CLKREQ8126);
    } else {
        w8(s, R_CONFIG2, CONFIG2_CLKREQ);
    }
    s->mac_ocp[0xe8de >> 1] = 0x4000;
    if (!strcmp(b, "clean")) {
        return;
    }
    /* firmware network boot: receiver and interrupts were used, the engines still on, rings in memory it gave back */
    w8(s, R_CMD, CMD_TXENB | CMD_RXENB);
    w32(s, R_IMR, 0x0000803f);
    w32(s, R_ISR, ISR_LINKCHG | ISR_RDU | ISR_TDU);
    w32(s, R_RXCFG, 0x0000070f);
    if (!strcmp(b, "firmware")) {
        return;
    }
    /* Windows: vendor driver's own descriptor and interrupt modes, wake-up armed, a 10 Mbit link kept for it */
    w8(s, R_INT_CFG0, r8(s, R_INT_CFG0) | 0x01);
    s->imr2 = 0x00210001;
    w32(s, R_ISR_V2, 0x00200001);
    w32(s, R_RXCFG, 0x0100070f);
    /*
     * Not bit 0 (FCS strip): neither Linux nor rge(4) clears it, and with it left on neither can receive, which is not
     * what happens on PCs that were last used by Windows.
     */
    w8(s, R_RXDESC_CTRL, s->chip->is8126 ? RXDESC_CTRL_V2 : 0);
    s->mac_ocp[0xeb58 >> 1] = 0x0001;
    s->mac_ocp[0xfc26 >> 1] = 0x8000;           /* its MAC microcode still active */
    w32(s, R_TIMERINT0, 0x2600);
    for (int k = 0xa00; k < 0xb00; k += 4) {
        w32(s, k, 0x00180018);
    }
    w8(s, 0x52, 0x01);                          /* wake-up enabled */
    w8(s, 0x54, 0x20);
    s->phy[PHY_ANAR >> 1] = 0x0c61;
    s->phy[PHY_GTCR >> 1] = 0;
    s->phy[PHY_10GBT_CTRL >> 1] = 0;
    if (!strcmp(b, "ups")) {
        /* the PHY sleeps in its deepest power saving mode: no link until the resume is acknowledged */
        s->mac_ocp[0xd42c >> 1] = 0x0100;
        s->phy[0xa466 >> 1] = 0x0001;
        s->phy[0xa468 >> 1] = 0x000a;
        s->phy_up_at = now_ns() + 300 * SCALE_MS;
    }
}

/* flap-ms: the cable goes for a second, again and again (flap-count times; 0: for ever) */
static void rtl8125_flap_timer(void *opaque)
{
    RTL8125State *s = opaque;
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);

    if (s->flap_count) {
        if (!s->flaps_left) {
            return;
        }
        s->flaps_left--;
    }
    info_report("%s: fault: link flap", s->chip->name);
    rtl8125_phy_restart(s);
    if (timer_pending(s->an_timer)) {
        timer_mod(s->an_timer, now + 1000 + s->an_delay_ms);
    }
    timer_mod(s->flap_timer, now + 1000 + s->an_delay_ms + s->flap_ms);
}

static void rtl8125_reset(RTL8125State *s)
{
    const uint8_t *mac = s->conf.macaddr.a;

    timer_del(s->an_timer);
    timer_del(s->intr_timer);
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->mac_ocp, 0, sizeof(s->mac_ocp));
    memset(s->ephy, 0, sizeof(s->ephy));
    memset(s->eri, 0, sizeof(s->eri));
    memset(s->phy, 0, sizeof(s->phy));
    memset(s->phy_param, 0, sizeof(s->phy_param));
    memset(s->phy_param2, 0, sizeof(s->phy_param2));
    memset(&s->tally, 0, sizeof(s->tally));
    s->phy_param_addr = s->phy_param2_addr = 0;

    if (!s->mac_fault || !strcmp(s->mac_fault, "none")) {
        memcpy(&s->regs[R_MAC0], mac, 6);
        memcpy(&s->regs[R_MAC_BKP], mac, 6);
    } else if (!strcmp(s->mac_fault, "live-zero")) {
        memcpy(&s->regs[R_MAC_BKP], mac, 6);
    } else if (!strcmp(s->mac_fault, "live-other")) {
        for (int k = 0; k < 6; k++) {
            s->regs[R_MAC0 + k] = mac[5 - k];   /* byte-reversed */
        }
        memcpy(&s->regs[R_MAC_BKP], mac, 6);
    }
    w32(s, R_TXCFG, 0x00000700);
    w32(s, R_RXCFG, 0x00000700);
    w8(s, 0x6f, 0xc0);                  /* PMCH: PHY powered */
    w16(s, 0xda, RTL8125_MAX_FRAME);    /* RxMaxSize */
    s->tctr_base = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    s->link_up = false;
    s->an_done = false;
    s->bmsr_link_latch = false;
    s->speed = s->chip->maxspeed;
    s->fdx = true;
    rtl8125_phy_defaults(s);
    rtl8125_soft_reset(s);
    s->irq_level = false;
    s->reset_until = s->window_until = s->idle_at = s->mcu_at = s->phy_up_at = s->wedge_at = 0;
    s->rx_ring_set = s->tx_ring_set = s->wedged = false;
    s->flaps_left = s->flap_count;
    timer_del(s->flap_timer);
    if (s->flap_ms) {
        timer_mod(s->flap_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->flap_ms);
    }
    rtl8125_boot_state(s);
    /* the PHY negotiates on its own after power-up, before any driver */
    if (rtl8125_phy_can_link(s)) {
        timer_mod(s->an_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->an_delay_ms);
    }
}

/* ---- descriptor rings ---- */

/*
 * The next descriptor: after one with EOR, or after the last of a ring whose length the driver gave in MAC OCP
 * 0xeb8e (RX) / 0xeb90 (TX), in units of 4 descriptors, enabled by 0xeb8c bit 0. AppleEthernetRL on the
 * RTL8125CP writes 0xeb8c=1, 0xeb8e=0x20, 0xeb90=0x40 and never sets EOR on its 128-entry RX ring (its 256-entry
 * TX ring has EOR on the last entry): a model that only honours EOR runs off the end of the RX ring.
 */
static uint32_t rtl8125_next(RTL8125State *s, uint32_t idx, uint32_t cmd, bool rx)
{
    uint32_t n = 0;

    if (cmd & DESC_EOR) {
        return 0;
    }
    if (s->mac_ocp[0xeb8c >> 1] & 1) {
        n = (uint32_t)s->mac_ocp[(rx ? 0xeb8e : 0xeb90) >> 1] * 4;
    }
    return (n && idx + 1 >= n) ? 0 : idx + 1;
}

/* ---- TX ---- */

static void rtl8125_tx_send_cb(void *opaque, const struct iovec *iov, int iovcnt,
                               const struct iovec *virt_iov, int virt_iovcnt)
{
    RTL8125State *s = opaque;

    qemu_sendv_packet(qemu_get_queue(s->nic), iov, iovcnt);
}

static void rtl8125_tx_count(RTL8125State *s)
{
    size_t len = net_tx_pkt_get_total_len(s->tx_pkt);

    s->tally.tx_ok++;
    s->tally.tx_octets += len;
    switch (net_tx_pkt_get_packet_type(s->tx_pkt)) {
    case ETH_PKT_BCAST: s->tally.tx_broadcast++; break;
    case ETH_PKT_MCAST: s->tally.tx_multicast++; break;
    default:            s->tally.tx_unicast++; break;
    }
}

static bool rtl8125_tx_one(RTL8125State *s, uint32_t opts1, uint32_t opts2)
{
    struct NetTxPkt *pkt = s->tx_pkt;

    if (!net_tx_pkt_parse(pkt)) {
        return false;
    }
    if (opts2 & TXD2_VTAG) {
        net_tx_pkt_setup_vlan_header(pkt, bswap16(opts2 & 0xffff));
    }
    if (opts1 & (TXD_GTSENV4 | TXD_GTSENV6)) {
        uint32_t mss = (opts2 >> TXD2_MSS_SHIFT) & TXD2_MSS_MASK;

        if (!net_tx_pkt_build_vheader(pkt, true, true, mss)) {
            return false;
        }
        net_tx_pkt_update_ip_checksums(pkt);
    } else {
        if ((opts2 & (TXD2_TCPCS | TXD2_UDPCS)) &&
            !net_tx_pkt_build_vheader(pkt, false, true, 0)) {
            return false;
        }
        if (opts2 & TXD2_IPCS) {
            net_tx_pkt_update_ip_hdr_checksum(pkt);
        }
    }
    trace_rtl8125_tx(net_tx_pkt_get_total_len(pkt), opts1, opts2);
    if (!net_tx_pkt_send_custom(pkt, false, rtl8125_tx_send_cb, s)) {
        return false;
    }
    rtl8125_tx_count(s);
    return true;
}

/*
 * RTL8125A/B: a UDP frame to port 319 or 320 with fewer than 47 bytes from the UDP header on stops the transmitter;
 * drivers pad it.
 */
static bool rtl8125_tx_udp_hang(RTL8125State *s)
{
    size_t len = net_tx_pkt_get_total_len(s->tx_pkt), l4;
    uint8_t h[128] = { 0 };
    unsigned port;

    if (len >= 128 + 47) {
        return false;
    }
    memcpy(h, s->tx_buf, MIN(len, sizeof(h)));
    if (lduw_be_p(h + 12) == ETH_P_IP && h[23] == IP_PROTO_UDP) {
        l4 = 14 + (h[14] & 0xf) * 4;
    } else if (lduw_be_p(h + 12) == ETH_P_IPV6 && h[20] == IP_PROTO_UDP) {
        l4 = 54;
    } else {
        return false;
    }
    port = lduw_be_p(h + l4 + 2);
    if ((port != 319 && port != 320) || len >= l4 + 47) {
        return false;
    }
    rtl8125_bad(s, BAD_UDP, "unpadded %zu-byte UDP frame to port %u: the transmitter stops until a reset", len, port);
    return true;
}

static void rtl8125_do_tx(RTL8125State *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint64_t base = ((uint64_t)r32(s, R_TXDESC_HI) << 32) | r32(s, R_TXDESC_LO);
    unsigned stride = (s->mac_ocp[0xeb58 >> 1] & 1) ? 32 : 16;
    bool sent = false, err = false;
    int budget = 8192;

    if (!(r8(s, R_CMD) & CMD_TXENB) || s->stopreq || s->tx_hung || s->wedged) {
        return;
    }
    if (s->strict && !s->tx_ring_set) {
        return;                         /* a ring from before this driver: nothing is fetched */
    }
    while (budget > 0) {
        uint32_t idx = s->tx_idx, first = idx, n = 0;
        uint32_t opts1, opts2, first1 = 0, first2 = 0;
        uint8_t desc[16];
        bool complete = false;
        size_t total = 0;

        /* only whole packets: find the descriptor with LS among descriptors we own */
        for (;;) {
            if (pci_dma_read(d, base + (uint64_t)idx * stride, desc, 16) != MEMTX_OK) {
                rtl8125_bad(s, BAD_BUSMASTER, "TX descriptor read failed at 0x%" PRIx64 " (bus master %s)",
                            base + (uint64_t)idx * stride,
                            d->config[PCI_COMMAND] & PCI_COMMAND_MASTER ? "on" : "off");
                return;
            }
            opts1 = ldl_le_p(desc);
            if (!(opts1 & DESC_OWN) || n >= RTL8125_MAX_FRAGS) {
                break;
            }
            n++;
            if (opts1 & TXD_LS) {
                complete = true;
                break;
            }
            idx = rtl8125_next(s, idx, opts1, false);
        }
        if (!complete) {
            if (n == 0) {
                rtl8125_set_isr(s, ISR_TDU);
                s->tally.tdu++;
            }
            break;
        }

        idx = first;
        for (uint32_t i = 0; i < n; i++) {
            uint64_t da = base + (uint64_t)idx * stride;
            uint64_t buf;

            pci_dma_read(d, da, desc, 16);
            opts1 = ldl_le_p(desc);
            opts2 = ldl_le_p(desc + 4);
            buf = ldq_le_p(desc + 8);
            trace_rtl8125_tx_desc(idx, opts1, opts2, buf);
            if (i == 0) {
                first1 = opts1;
                first2 = opts2;
            }
            if (!(opts1 & 0xffff)) {
                rtl8125_bad(s, BAD_DESC, "TX descriptor %u has length 0", idx);
            }
            if ((i == 0) != !!(opts1 & TXD_FS)) {
                rtl8125_bad(s, BAD_DESC, "TX descriptor %u: first-segment bit %s", idx, i ? "inside a packet" : "missing");
            }
            /*
             * Copied, not mapped: net_tx_pkt fills in checksums in place, and the chip never writes into a buffer it was
             * given to send.
             */
            if (total + (opts1 & 0xffff) <= RTL8125_TX_BUF) {
                pci_dma_read(d, buf, s->tx_buf + total, opts1 & 0xffff);
                total += opts1 & 0xffff;
            } else {
                rtl8125_bad(s, BAD_DESC, "TX packet longer than %u bytes: cut", (unsigned)RTL8125_TX_BUF);
            }
            idx = rtl8125_next(s, idx, opts1, false);
        }
        net_tx_pkt_add_raw_fragment(s->tx_pkt, s->tx_buf, total);
        if (s->strict && s->chip->udp_bug && rtl8125_tx_udp_hang(s)) {
            net_tx_pkt_reset(s->tx_pkt, rtl8125_keep_buf, NULL);
            s->tx_hung = true;
            break;
        }
        if (rtl8125_tx_one(s, first1, first2)) {
            sent = true;
        } else {
            s->tally.tx_err++;
            err = true;
        }
        net_tx_pkt_reset(s->tx_pkt, rtl8125_keep_buf, NULL);

        /* hand the descriptors back: OWN cleared, the rest as the driver wrote it */
        idx = first;
        for (uint32_t i = 0; i < n; i++) {
            uint64_t da = base + (uint64_t)idx * stride;
            uint8_t raw[32], out[4];

            pci_dma_read(d, da, raw, stride);
            opts1 = ldl_le_p(raw) & ~DESC_OWN;
            stl_le_p(out, opts1);
            rtl8125_dma_out(s, DMA_TX_STATUS, da, out, 4, idx, raw);
            idx = rtl8125_next(s, idx, opts1, false);
        }
        s->tx_idx = idx;
        budget -= n;
    }
    if (sent || err) {
        rtl8125_set_isr(s, (sent ? ISR_TOK : 0) | (err ? ISR_TER : 0));
    }
}

static void rtl8125_tx_bh(void *opaque)
{
    rtl8125_do_tx(opaque);
}

/* ---- RX ---- */

static bool rtl8125_rx_filter(RTL8125State *s, const uint8_t *buf, size_t size)
{
    uint32_t rxcfg = r32(s, R_RXCFG);

    if (size < 14) {
        return false;
    }
    if (rxcfg & RXCFG_AAP) {
        return true;
    }
    if (is_broadcast_ether_addr(buf)) {
        return rxcfg & RXCFG_AB;
    }
    if (is_multicast_ether_addr(buf)) {
        unsigned h = net_crc32(buf, ETH_ALEN) >> 26;

        return (rxcfg & RXCFG_AM) && (s->regs[R_MAR0 + 7 - (h >> 3)] & (1 << (h & 7)));
    }
    return (rxcfg & RXCFG_APM) && !memcmp(buf, &s->regs[R_MAC0], ETH_ALEN);
}

/* What the checksum engine reports: protocol seen and which checksums failed. */
typedef struct RxCsum {
    bool v4, v6, tcp, udp, ipf, l4f;
} RxCsum;

static void rtl8125_rx_csum(const uint8_t *buf, size_t size, RxCsum *c)
{
    size_t off = 12;
    uint16_t type;
    const uint8_t *l4;
    size_t l4len;
    uint8_t proto;
    uint32_t sum;

    memset(c, 0, sizeof(*c));
    type = lduw_be_p(buf + off);
    while ((type == ETH_P_VLAN || type == ETH_P_DVLAN) && off + 6 <= size) {
        off += 4;
        type = lduw_be_p(buf + off);
    }
    off += 2;
    if (type == ETH_P_IP && off + 20 <= size) {
        const uint8_t *ip = buf + off;
        unsigned ihl = (ip[0] & 0xf) * 4;
        unsigned tot = lduw_be_p(ip + 2);

        if ((ip[0] >> 4) != 4 || ihl < 20 || off + ihl > size || tot < ihl || off + tot > size) {
            return;
        }
        c->v4 = true;
        c->ipf = net_checksum_finish(net_checksum_add(ihl, (uint8_t *)ip)) != 0;
        if (lduw_be_p(ip + 6) & 0x3fff) {
            return;                     /* fragment: no L4 check */
        }
        proto = ip[9];
        l4 = ip + ihl;
        l4len = tot - ihl;
        sum = net_checksum_add(8, (uint8_t *)ip + 12);
    } else if (type == ETH_P_IPV6 && off + 40 <= size) {
        const uint8_t *ip = buf + off;
        unsigned plen = lduw_be_p(ip + 4);

        if ((ip[0] >> 4) != 6 || off + 40 + plen > size) {
            return;
        }
        c->v6 = true;
        proto = ip[6];
        l4 = ip + 40;
        l4len = plen;
        sum = net_checksum_add(32, (uint8_t *)ip + 8);
    } else {
        return;
    }
    if (proto == IP_PROTO_TCP && l4len >= 20) {
        c->tcp = true;
    } else if (proto == IP_PROTO_UDP && l4len >= 8) {
        c->udp = true;
        if (lduw_be_p(l4 + 6) == 0 && c->v4) {
            return;                     /* no UDP checksum */
        }
    } else {
        return;
    }
    sum += l4len + proto;
    sum += net_checksum_add(l4len, (uint8_t *)l4);
    c->l4f = net_checksum_finish(sum) != 0;
}

static bool rtl8125_rx_v2(RTL8125State *s)
{
    return s->chip->rx_v2 && !(r32(s, R_RXCFG) & RXCFG_DESC_V3) && (r8(s, R_RXDESC_CTRL) & RXDESC_CTRL_V2);
}

static void rtl8125_rx_poll(void *opaque)
{
    RTL8125State *s = opaque;
    RTL8125Layout l = rtl8125_rx_layout(s);
    uint32_t cmdsts = 0;

    if (!s->rx_blocked) {
        return;
    }
    pci_dma_read(PCI_DEVICE(s), rtl8125_ring_base(s, true) + (uint64_t)s->rx_idx * l.stride + l.cmd, &cmdsts, 4);
    if (le32_to_cpu(cmdsts) & DESC_OWN) {
        s->rx_blocked = false;
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    } else {
        timer_mod(s->rx_poll_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 500 * SCALE_US);
    }
}

static void rtl8125_rx_kick(RTL8125State *s)
{
    if (s->rx_blocked) {
        rtl8125_rx_poll(s);
    }
}

static bool rtl8125_rx_enabled(RTL8125State *s)
{
    if (rtl8125_breaks(s, "off")) {
        return s->link_up;
    }
    return (r8(s, R_CMD) & CMD_RXENB) && !s->stopreq && !(r8(s, R_MISC + 2) & MISC_RXDV_GATE) && s->link_up;
}

static bool rtl8125_can_receive(NetClientState *nc)
{
    RTL8125State *s = qemu_get_nic_opaque(nc);

    return !s->rx_blocked || !rtl8125_rx_enabled(s);
}

static ssize_t rtl8125_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    RTL8125State *s = qemu_get_nic_opaque(nc);
    PCIDevice *d = PCI_DEVICE(s);
    bool v3 = r32(s, R_RXCFG) & RXCFG_DESC_V3;
    bool v2 = rtl8125_rx_v2(s);
    unsigned stride = v3 ? 32 : 16, coff = v3 ? 28 : v2 ? 12 : 0;
    uint64_t base = ((uint64_t)r32(s, R_RXDESC_HI) << 32) | r32(s, R_RXDESC_LO);
    bool strip = (r32(s, R_RXCFG) & RXCFG_VLAN_8125) || (r16(s, R_CPCMD) & CPCMD_RXVLAN);
    bool csum = r16(s, R_CPCMD) & CPCMD_RXCSUM;
    uint8_t frame[RTL8125_MAX_FRAME + 4];
    size_t len, done = 0;
    uint32_t vtag = 0, idx;
    RxCsum c;

    if (!rtl8125_rx_enabled(s) || s->wedged) {
        return size;
    }
    if (s->strict && !s->rx_ring_set) {
        return size;                    /* a ring from before this driver */
    }
    if (s->strict && (r8(s, R_MCU) & MCU_NOW_IS_OOB)) {
        rtl8125_bad(s, BAD_OOB, "receiver on in out-of-band mode (0xd3 bit 7): frames go to the management controller");
        return size;
    }
    if (!rtl8125_rx_filter(s, buf, size)) {
        return size;
    }
    if ((r8(s, R_RXDESC_CTRL) & RXDESC_CTRL_V2) && (v3 || !s->chip->rx_v2)) {
        rtl8125_bad(s, BAD_RXCFG, "0xd8 bit 1 (newer 16-byte RX descriptors) %s: ignored",
                    v3 ? "together with RxConfig bit 24 (32-byte ones)" : "on a chip that isn't known to have them");
    }
    if (size > RTL8125_MAX_FRAME) {
        s->tally.rx_err++;
        return size;
    }

    rtl8125_rx_csum(buf, size, &c);
    if (strip && size >= 18 && lduw_be_p(buf + 12) == ETH_P_VLAN) {
        vtag = (v3 ? RXD3X_VTAG : v2 ? RXD4X_VTAG : RXD2_VTAG) | bswap16(lduw_be_p(buf + 14));
        memcpy(frame, buf, 12);
        memcpy(frame + 12, buf + 16, size - 16);
        len = size - 4;
    } else {
        memcpy(frame, buf, size);
        len = size;
    }
    if (len < 60) {
        memset(frame + len, 0, 60 - len);
        len = 60;
    }
    if (!(r8(s, R_RXDESC_CTRL) & 0x01)) {
        stl_le_p(frame + len, crc32(0, frame, len));
        len += 4;
    }

    /* every descriptor the frame needs must be ours before any is used */
    idx = s->rx_idx;
    for (size_t left = len; left > 0;) {
        uint32_t cmd;
        uint64_t da = base + (uint64_t)idx * stride + coff;

        pci_dma_read(d, da, &cmd, 4);
        cmd = le32_to_cpu(cmd);
        if ((!(cmd & DESC_OWN) && !rtl8125_breaks(s, "own")) || !(cmd & RXD_LEN_MASK)) {
            s->rx_blocked = true;
            s->tally.rdu++;
            rtl8125_set_isr(s, ISR_RDU);
            timer_mod(s->rx_poll_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 500 * SCALE_US);
            trace_rtl8125_rx_blocked(s->rx_idx);
            return 0;
        }
        left -= rtl8125_breaks(s, "long") ? left : MIN(left, cmd & RXD_LEN_MASK);
        idx = rtl8125_next(s, idx, cmd, true);
    }

    idx = s->rx_idx;
    while (done < len) {
        uint8_t desc[32], raw[32];
        uint64_t da = base + (uint64_t)idx * stride;
        uint64_t sa = da + (rtl8125_breaks(s, "status") ? 64 * KiB : 0);
        uint32_t cmd, ext = 0, chunk;
        uint64_t buf_addr;
        bool first = done == 0, last;

        pci_dma_read(d, da, desc, stride);
        memcpy(raw, desc, stride);
        trace_rtl8125_rx_desc(idx, ldl_le_p(desc), ldl_le_p(desc + 4), ldl_le_p(desc + 8), ldl_le_p(desc + 12),
                              v3 ? ldl_le_p(desc + 16) : 0, v3 ? ldl_le_p(desc + 20) : 0,
                              v3 ? ldl_le_p(desc + 24) : 0, v3 ? ldl_le_p(desc + 28) : 0);
        cmd = ldl_le_p(desc + coff);
        buf_addr = ldq_le_p(desc + (v3 ? 16 : v2 ? 0 : 8));
        chunk = rtl8125_breaks(s, "long") ? len - done : MIN(len - done, cmd & RXD_LEN_MASK);
        last = done + chunk == len;
        rtl8125_dma_out(s, DMA_RX_DATA, buf_addr, frame + done, chunk, idx, raw);
        done += chunk;

        cmd = (cmd & DESC_EOR) | chunk;
        if (v3) {
            cmd |= (first ? RXD3_SOF : 0) | (last ? RXD3_EOF : 0);
            if (last) {
                ext = vtag;
                if (csum) {
                    ext |= (c.v4 ? RXD3X_V4 : 0) | (c.v6 ? RXD3X_V6 : 0) |
                           (c.tcp ? RXD3X_TCP : 0) | (c.udp ? RXD3X_UDP : 0) |
                           (c.ipf ? RXD3X_IPF : 0) |
                           ((c.l4f && c.tcp) ? RXD3X_TCPF : 0) | ((c.l4f && c.udp) ? RXD3X_UDPF : 0);
                }
            }
            stl_le_p(desc + 24, ext);
            stl_le_p(desc + 28, cmd);
            rtl8125_dma_out(s, DMA_RX_STATUS, sa + 24, desc + 24, 8, idx, raw);
        } else if (v2) {
            cmd |= (first ? RXD4_SOF : 0) | (last ? RXD4_EOF : 0);
            if (last) {
                ext = vtag;
                if (csum) {
                    ext |= (c.v4 ? RXD4X_V4 : 0) | (c.v6 ? RXD4X_V6 : 0);
                    cmd |= (c.tcp ? RXD4_TCP : 0) | (c.udp ? RXD4_UDP : 0) | (c.ipf ? RXD4_IPF : 0) |
                           ((c.l4f && c.tcp) ? RXD4_TCPF : 0) | ((c.l4f && c.udp) ? RXD4_UDPF : 0);
                }
            }
            stl_le_p(desc + 8, ext);
            stl_le_p(desc + 12, cmd);
            rtl8125_dma_out(s, DMA_RX_STATUS, sa + 8, desc + 8, 8, idx, raw);
        } else {
            cmd |= (first ? RXD_FS : 0) | (last ? RXD_LS : 0);
            if (last) {
                ext = vtag;
                if (csum) {
                    if (c.tcp) {
                        cmd |= RXD_PID0;
                    } else if (c.udp) {
                        cmd |= RXD_PID1;
                    } else if (c.v4) {
                        cmd |= RXD_PID0 | RXD_PID1;
                    }
                    cmd |= (c.ipf ? RXD_IPF : 0) |
                           ((c.l4f && c.tcp) ? RXD_TCPF : 0) | ((c.l4f && c.udp) ? RXD_UDPF : 0);
                    ext |= (c.v4 ? RXD2_V4 : 0) | (c.v6 ? RXD2_V6 : 0);
                }
            }
            stl_le_p(desc + 4, ext);
            rtl8125_dma_out(s, DMA_RX_STATUS, sa + 4, desc + 4, 4, idx, raw);
            stl_le_p(desc, cmd);
            rtl8125_dma_out(s, DMA_RX_STATUS, sa, desc, 4, idx, raw);
        }
        idx = rtl8125_next(s, idx, cmd, true);
    }
    s->rx_idx = idx;

    s->tally.rx_ok++;
    s->tally.rx_octets += len;
    if (is_broadcast_ether_addr(buf)) {
        s->tally.rx_broadcast++;
    } else if (is_multicast_ether_addr(buf)) {
        s->tally.rx_multicast++;
    } else {
        s->tally.rx_unicast++;
    }
    trace_rtl8125_rx(len, s->rx_idx);
    rtl8125_set_isr(s, ISR_ROK);
    return size;
}

static void rtl8125_set_link_status(NetClientState *nc)
{
    RTL8125State *s = qemu_get_nic_opaque(nc);

    if (nc->link_down) {
        timer_del(s->an_timer);
        rtl8125_set_link(s, false);
    } else {
        rtl8125_phy_restart(s);
    }
}

/* ---- register access ---- */

static void rtl8125_refresh(RTL8125State *s, hwaddr addr, unsigned size)
{
    if (touches(addr, size, R_TXCFG, 4)) {
        w32(s, R_TXCFG, (r32(s, R_TXCFG) & ~TXCFG_HWREV_MASK) | (s->hwrev << 20));
    }
    if (touches(addr, size, R_PHYSTAT, 2)) {
        uint16_t st = 0;

        if (s->link_up) {
            st = PHYSTAT_LINK | (s->fdx ? PHYSTAT_FDX : 0);
            switch (s->speed) {
            case 5000: st |= PHYSTAT_5000; break;
            case 2500: st |= PHYSTAT_2500; break;
            case 1000: st |= PHYSTAT_1000; break;
            case 100:  st |= PHYSTAT_100; break;
            default:   st |= PHYSTAT_10; break;
            }
            if (s->fdx && (s->phy[PHY_ANAR >> 1] & 0x0400)) {
                st |= PHYSTAT_TXFLOW | PHYSTAT_RXFLOW;
            }
        }
        w16(s, R_PHYSTAT, st);
    }
    if (touches(addr, size, R_MCU, 1)) {
        uint8_t v = r8(s, R_MCU) & ~(MCU_TX_EMPTY | MCU_RX_EMPTY | MCU_LL_READY);
        bool quiet = (r8(s, R_MISC + 2) & MISC_RXDV_GATE) || !(r8(s, R_CMD) & (CMD_TXENB | CMD_RXENB));

        if (!s->strict || (quiet && now_ns() >= s->idle_at)) {
            v |= MCU_TX_EMPTY | MCU_RX_EMPTY;
        }
        if (!s->strict || (!(v & MCU_NOW_IS_OOB) && !(s->mac_ocp[0xe8de >> 1] & 0x4000) && now_ns() >= s->idle_at)) {
            v |= MCU_LL_READY;
        }
        w8(s, R_MCU, v);
    }
    if (touches(addr, size, R_INTRMIT, 2)) {
        bool idle = !s->strict || (s->stopreq && !s->chip->no_stop_idle && now_ns() >= s->idle_at);

        w16(s, R_INTRMIT, (r16(s, R_INTRMIT) & ~0x0103) | (idle ? 0x0103 : 0));
    }
    if (touches(addr, size, R_CMD, 1)) {
        w8(s, R_CMD, (r8(s, R_CMD) & ~CMD_RESET) | (now_ns() < s->reset_until ? CMD_RESET : 0));
    }
    if (touches(addr, size, R_IMR_V2, 4)) {
        w32(s, R_IMR_V2, s->imr2);
    }
    if (touches(addr, size, R_TCTR, 4)) {
        int64_t ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->tctr_base;

        w32(s, R_TCTR, (uint32_t)(ns / 8));
    }
}

static bool rtl8125_aspm_on(RTL8125State *s)
{
    return (r8(s, R_CONFIG5) & CONFIG5_ASPM) &&
           (s->chip->is8126 ? r8(s, R_INT_CFG0) & INTCFG0_CLKREQ8126 : r8(s, R_CONFIG2) & CONFIG2_CLKREQ);
}

/* aspm-wedge-ms: with the engines on and the chip's PCIe power saving left on, the link dies: all reads give ones */
static void rtl8125_check_wedge(RTL8125State *s)
{
    if (!s->aspm_wedge_ms || !rtl8125_aspm_on(s) || !(r8(s, R_CMD) & CMD_RXENB) || !s->rx_ring_set) {
        s->wedge_at = 0;
    } else if (!s->wedge_at) {
        s->wedge_at = now_ns() + (int64_t)s->aspm_wedge_ms * SCALE_MS;
    } else if (now_ns() >= s->wedge_at) {
        s->wedged = true;
        warn_report("%s: fault: PCIe link lost in power saving (Config5 bit 0 and clock request left on): "
                    "all reads give ones until a system reset", s->chip->name);
    }
}

static uint64_t rtl8125_read(void *opaque, hwaddr addr, unsigned size)
{
    RTL8125State *s = opaque;
    uint64_t v;

    if (addr + size > RTL8125_MMIO_SIZE) {
        return 0;
    }
    rtl8125_check_wedge(s);
    if (s->wedged) {
        return MAKE_64BIT_MASK(0, size * 8);
    }
    rtl8125_refresh(s, addr, size);
    v = ldn_le_p(&s->regs[addr], size);
    /* a window whose access is still running shows its flag in the busy state */
    if (s->window_reg && touches(addr, size, s->window_reg, 4)) {
        if (now_ns() < s->window_until) {
            if (addr + size == s->window_reg + 4) {
                v ^= 1ull << (size * 8 - 1);
            }
        } else {
            s->window_reg = 0;
        }
    }
    trace_rtl8125_mmio_read(addr, size, v);
    return v;
}

/* Writes real hardware would not take. False: the write is lost. */
static bool rtl8125_write_ok(RTL8125State *s, hwaddr addr, uint64_t val, unsigned size)
{
    static const uint16_t windows[] = { R_PHYAR, R_CSIAR, R_ERIAR, R_EPHYAR, R_PHYOCP, R_EFUSEAR };
    int64_t now = now_ns();

    rtl8125_check_wedge(s);
    if (!s->strict) {
        return true;
    }
    if (now < s->reset_until) {
        rtl8125_bad(s, BAD_RESET, "write of 0x%" PRIx64 " to 0x%x during a reset (0x37 bit 4 still set): lost",
                    val, (unsigned)addr);
        return false;
    }
    if ((r8(s, R_CFG9346) & CFG9346_UNLOCK) != CFG9346_UNLOCK &&
        (touches(addr, size, R_CONFIG0, 6) || touches(addr, size, R_MAC0, 6)) && !touches(addr, size, R_CFG9346, 1)) {
        rtl8125_bad(s, BAD_LOCKED, "write of 0x%" PRIx64 " to 0x%x with the config registers locked (0x50 bits 7:6): lost",
                    val, (unsigned)addr);
        return false;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(windows); i++) {
        uint32_t w = windows[i];

        if (addr + size != w + 4 || !touches(addr, size, w, 4)) {
            continue;
        }
        if (s->window_reg == w && now < s->window_until) {
            rtl8125_bad(s, BAD_WINDOW, "access through window 0x%x before the last one finished: lost", w);
            return false;
        }
        if (w == R_EPHYAR && rtl8125_aspm_on(s)) {
            rtl8125_bad(s, BAD_EPHY, "PCIe PHY access with the chip's PCIe power saving on: lost");
            return false;
        }
        s->window_reg = w;
        s->window_until = now + (int64_t)s->window_us * SCALE_US;
    }
    if (touches(addr, size, R_TXPOLL, 1) && size == 1) {
        rtl8125_bad(s, BAD_POLL, "8-bit doorbell write 0x%" PRIx64 " to 0x90: it is a 16-bit register, ignored", val);
        return false;
    }
    if (touches(addr, size, R_MISC + 2, 1) || touches(addr, size, R_CMD, 1)) {
        s->idle_at = now + (int64_t)s->idle_us * SCALE_US;
    }
    return true;
}

static void rtl8125_enable_checks(RTL8125State *s, uint8_t on)
{
    PCIDevice *d = PCI_DEVICE(s);

    if (!s->strict) {
        return;
    }
    if (!(d->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        rtl8125_bad(s, BAD_BUSMASTER, "TX/RX turned on with PCI bus mastering off");
    }
    if (((on & CMD_RXENB) && !s->rx_ring_set) || ((on & CMD_TXENB) && !s->tx_ring_set)) {
        rtl8125_bad(s, BAD_NORING, "TX/RX turned on (0x%02x) before the ring address is written: engine stays idle", on);
    }
}

static void rtl8125_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RTL8125State *s = opaque;
    uint8_t old_cmd = r8(s, R_CMD);
    uint8_t old_gate = r8(s, R_MISC + 2) & 0x08;
    uint8_t old[4];

    if (addr + size > RTL8125_MMIO_SIZE) {
        return;
    }
    trace_rtl8125_mmio_write(addr, size, val);
    if (s->wedged || !rtl8125_write_ok(s, addr, val, size)) {
        return;
    }

    /* ISR bytes are write-1-to-clear; keep them out of the plain store */
    memcpy(old, &s->regs[R_ISR], 4);
    if (touches(addr, size, R_ISR_V2, 4)) {
        uint32_t o2 = r32(s, R_ISR_V2);

        stn_le_p(&s->regs[addr], size, val);
        w32(s, R_ISR_V2, o2 & ~r32(s, R_ISR_V2));
        if (rtl8125_multivec(s)) {
            /* what is still pending after the ack is signalled again */
            s->irq2_level &= ~(r32(s, R_ISR_V2) & s->imr2);
            rtl8125_update_irq2(s);
        }
        rtl8125_rx_kick(s);
        return;
    }
    stn_le_p(&s->regs[addr], size, val);
    if (touches(addr, size, R_IMR_SET_V2, 4) || touches(addr, size, R_IMR_CLR_V2, 4)) {
        if (touches(addr, size, R_IMR_SET_V2, 4)) {
            s->imr2 |= r32(s, R_IMR_SET_V2);
        } else {
            s->imr2 &= ~r32(s, R_IMR_CLR_V2);
        }
        s->irq2_level &= s->imr2;
        rtl8125_update_irq(s);
        rtl8125_rx_kick(s);
    }
    if (touches(addr, size, R_ISR, 4)) {
        for (unsigned i = 0; i < 4; i++) {
            if (touches(addr, size, R_ISR + i, 1)) {
                s->regs[R_ISR + i] = old[i] & ~s->regs[R_ISR + i];
            } else {
                s->regs[R_ISR + i] = old[i];
            }
        }
        rtl8125_update_irq(s);
        if (s->irq_level && (msix_enabled(PCI_DEVICE(s)) || msi_enabled(PCI_DEVICE(s)))) {
            /* something is still pending after the ack: signal it again */
            s->irq_level = false;
            rtl8125_update_irq(s);
        }
        rtl8125_rx_kick(s);
    }

    if (touches(addr, size, R_CMD, 1)) {
        uint8_t cmd = r8(s, R_CMD);

        if (cmd & CMD_STOPREQ) {
            s->stopreq = true;          /* nothing is received or sent until a reset */
        }
        if (cmd & CMD_RESET) {
            if (s->strict && (old_cmd & CMD_RXENB) && s->rx_ring_set && !(r8(s, R_MISC + 2) & MISC_RXDV_GATE)) {
                rtl8125_bad(s, BAD_QUIESCE, "reset with the receiver running and the receive gate (0xf2 bit 3) open");
            }
            rtl8125_soft_reset(s);
            s->rx_ring_set = s->tx_ring_set = false;
            s->reset_until = now_ns() + (int64_t)s->reset_us * SCALE_US;
        } else {
            if (cmd & ~old_cmd & (CMD_TXENB | CMD_RXENB)) {
                rtl8125_enable_checks(s, cmd);
            }
            if ((old_cmd & ~cmd) & CMD_TXENB) {
                s->aud_tx.halves = 0;
            }
            if ((old_cmd & ~cmd) & CMD_RXENB) {
                s->aud_rx.halves = 0;
            }
            if (!(old_cmd & CMD_TXENB) && (cmd & CMD_TXENB)) {
                s->tx_idx = 0;
                s->aud_tx.base = rtl8125_ring_base(s, false);
                s->aud_tx.len_ok = false;
            }
            if (!(old_cmd & CMD_RXENB) && (cmd & CMD_RXENB)) {
                s->aud_rx.base = rtl8125_ring_base(s, true);
                s->aud_rx.len_ok = false;
                qemu_flush_queued_packets(qemu_get_queue(s->nic));
            }
            w8(s, R_CMD, cmd & ~CMD_STOPREQ);
        }
    }
    if (touches(addr, size, R_IMR, 4)) {
        rtl8125_update_irq(s);
        rtl8125_rx_kick(s);
    }
    if (touches(addr, size, R_TXDESC_LO, 8)) {
        s->tx_idx = 0;
        s->aud_tx.halves |= touches(addr, size, R_TXDESC_LO, 4) ? 1 : 2;
        s->tx_ring_set = s->tx_ring_set || s->aud_tx.halves == 3;
        if (s->strict && (r32(s, R_TXDESC_LO) & 0xff)) {
            rtl8125_bad(s, BAD_ALIGN, "TX ring at 0x%08x is not 256-byte aligned: low bits dropped", r32(s, R_TXDESC_LO));
            w32(s, R_TXDESC_LO, r32(s, R_TXDESC_LO) & ~0xffu);
        }
    }
    if (touches(addr, size, R_RXDESC_LO, 8)) {
        s->rx_idx = 0;
        s->aud_rx.halves |= touches(addr, size, R_RXDESC_LO, 4) ? 1 : 2;
        s->rx_ring_set = s->rx_ring_set || s->aud_rx.halves == 3;
        if (s->strict && (r32(s, R_RXDESC_LO) & 0xff)) {
            rtl8125_bad(s, BAD_ALIGN, "RX ring at 0x%08x is not 256-byte aligned: low bits dropped", r32(s, R_RXDESC_LO));
            w32(s, R_RXDESC_LO, r32(s, R_RXDESC_LO) & ~0xffu);
        }
    }
    if (touches(addr, size, R_TXPOLL, 2)) {
        uint16_t poll = r16(s, R_TXPOLL);

        w16(s, R_TXPOLL, 0);
        if (poll & 0x0001) {
            /* the DMA engine runs on its own, after the doorbell write has completed */
            qemu_bh_schedule(s->tx_bh);
        }
        if (poll & ~0x0001) {
            qemu_log_mask(LOG_UNIMP, "rtl8125: TX poll 0x%04x: only queue 0 is modelled\n", poll);
        }
    }
    if (touches(addr, size, R_RXCFG, 4)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
    if (touches(addr, size, R_MISC + 2, 1) && old_gate && !(r8(s, R_MISC + 2) & 0x08)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
    if (touches(addr, size, R_CNTR_HI, 4)) {
        s->aud_cntr_hi = true;
    }
    if (touches(addr, size, R_CNTR_LO, 4) && (r32(s, R_CNTR_LO) & 0x9)) {
        rtl8125_tally_cmd(s, r32(s, R_CNTR_LO));
    }
    if (touches(addr, size, R_TCTR, 4)) {
        s->tctr_base = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        rtl8125_intr_timer_arm(s);
    }
    if (touches(addr, size, R_TIMERINT0, 4)) {
        rtl8125_intr_timer_arm(s);
    }
    if (touches(addr, size, R_INT_CFG0, 1)) {
        s->irq2_level = 0;
        rtl8125_update_irq(s);
    }

    /* indirect windows: bit 31 set = write (cleared when done), clear = read (set when data is there) */
    if (touches(addr, size, R_MACOCP, 4) && addr + size == R_MACOCP + 4) {
        uint32_t v = r32(s, R_MACOCP);
        uint16_t reg = (v >> 15) & 0xfffe;

        if (v & FLAG_BIT) {
            rtl8125_mac_ocp_write(s, reg, v & 0xffff);
            w32(s, R_MACOCP, v & 0x7fff0000);
        } else {
            w32(s, R_MACOCP, (v & 0x7fff0000) | rtl8125_mac_ocp_read(s, reg));
        }
    }
    if (touches(addr, size, R_PHYOCP, 4) && addr + size == R_PHYOCP + 4) {
        uint32_t v = r32(s, R_PHYOCP);
        uint16_t reg = (v >> 15) & 0xfffe;

        if (v & FLAG_BIT) {
            rtl8125_phy_write(s, reg, v & 0xffff);
            w32(s, R_PHYOCP, v & 0x7fff0000);
        } else {
            w32(s, R_PHYOCP, FLAG_BIT | (v & 0x7fff0000) | rtl8125_phy_read(s, reg));
        }
    }
    if (touches(addr, size, R_PHYAR, 4) && addr + size == R_PHYAR + 4) {
        /* the 8168-style MDIO window, onto the standard registers */
        uint32_t v = r32(s, R_PHYAR);
        uint16_t reg = 0xa400 + ((v >> 16) & 0x1f) * 2;

        if (v & FLAG_BIT) {
            rtl8125_phy_write(s, reg, v & 0xffff);
            w32(s, R_PHYAR, v & 0x7fff0000);
        } else {
            w32(s, R_PHYAR, FLAG_BIT | (v & 0x7fff0000) | rtl8125_phy_read(s, reg));
        }
    }
    if (touches(addr, size, R_EPHYAR, 4) && addr + size == R_EPHYAR + 4) {
        uint32_t v = r32(s, R_EPHYAR);
        unsigned reg = (v >> 16) & 0x7f;

        if (v & FLAG_BIT) {
            s->ephy[reg] = v & 0xffff;
            w32(s, R_EPHYAR, v & 0x7fff0000);
        } else {
            w32(s, R_EPHYAR, FLAG_BIT | (v & 0x7fff0000) | s->ephy[reg]);
        }
    }
    if (touches(addr, size, R_CSIAR, 4) && addr + size == R_CSIAR + 4) {
        uint32_t v = r32(s, R_CSIAR);
        uint32_t reg = v & 0xffc;
        PCIDevice *d = PCI_DEVICE(s);

        if (v & FLAG_BIT) {
            /* only the extended space: never let a driver rewrite BARs or command through here */
            if (reg >= PCI_CONFIG_SPACE_SIZE) {
                pci_default_write_config(d, reg, r32(s, R_CSIDR), 4);
            }
            w32(s, R_CSIAR, v & ~FLAG_BIT);
        } else {
            w32(s, R_CSIDR, pci_default_read_config(d, reg, 4));
            w32(s, R_CSIAR, v | FLAG_BIT);
        }
    }
    if (touches(addr, size, R_ERIAR, 4) && addr + size == R_ERIAR + 4) {
        uint32_t v = r32(s, R_ERIAR);
        uint32_t reg = v & 0xffc;
        unsigned mask = (v >> 12) & 0xf;

        if (v & FLAG_BIT) {
            uint32_t data = r32(s, R_ERIDR);

            for (unsigned i = 0; i < 4; i++) {
                if (mask & (1 << i)) {
                    s->eri[reg + i] = data >> (8 * i);
                }
            }
            w32(s, R_ERIAR, v & ~FLAG_BIT);
        } else {
            w32(s, R_ERIDR, ldl_le_p(&s->eri[reg]));
            w32(s, R_ERIAR, v | FLAG_BIT);
        }
    }
    if (touches(addr, size, R_EFUSEAR, 4) && addr + size == R_EFUSEAR + 4) {
        uint32_t v = r32(s, R_EFUSEAR);

        if (v & FLAG_BIT) {
            w32(s, R_EFUSEAR, v & ~FLAG_BIT);
        } else {
            w32(s, R_EFUSEAR, (v & ~0xffu) | FLAG_BIT | 0xff);
        }
    }
}

static const MemoryRegionOps rtl8125_mmio_ops = {
    .read = rtl8125_read,
    .write = rtl8125_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ---- device ---- */

static NetClientInfo rtl8125_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = rtl8125_can_receive,
    .receive = rtl8125_receive,
    .link_status_changed = rtl8125_set_link_status,
};

static void rtl8125_realize(PCIDevice *pdev, Error **errp)
{
    RTL8125State *s = RTL8125(pdev);
    DeviceState *dev = DEVICE(pdev);

    for (unsigned i = 0; i < ARRAY_SIZE(rtl8125_chips); i++) {
        if (rtl8125_chips[i].hwrev == s->hwrev && rtl8125_chips[i].is8126 == (pdev->config[PCI_DEVICE_ID] == 0x26)) {
            s->chip = &rtl8125_chips[i];
        }
    }
    if (!s->chip) {
        error_setg(errp, "no chip with hwrev 0x%x: rtl8125 has 0x609 (8125A), 0x641 (B), 0x688 and 0x689 (D), "
                   "0x681 (BP), 0x708 (CP); rtl8126 has 0x649 and 0x64a", s->hwrev);
        return;
    }
    if (s->boot_state && strcmp(s->boot_state, "clean") && strcmp(s->boot_state, "firmware") &&
        strcmp(s->boot_state, "windows") && strcmp(s->boot_state, "ups")) {
        error_setg(errp, "boot-state is clean, firmware, windows or ups");
        return;
    }
    if (s->mac_fault && strcmp(s->mac_fault, "none") && strcmp(s->mac_fault, "live-zero") &&
        strcmp(s->mac_fault, "live-other") && strcmp(s->mac_fault, "all-zero")) {
        error_setg(errp, "mac-fault is none, live-zero, live-other or all-zero");
        return;
    }
    if (s->mcu_fault && strcmp(s->mcu_fault, "none") && strcmp(s->mcu_fault, "phy") &&
        strcmp(s->mcu_fault, "mac") && strcmp(s->mcu_fault, "both")) {
        error_setg(errp, "mcu-fault is none, phy, mac or both");
        return;
    }
    if (s->x_break && strcmp(s->x_break, "none") && strcmp(s->x_break, "own") && strcmp(s->x_break, "long") &&
        strcmp(s->x_break, "off") && strcmp(s->x_break, "status")) {
        error_setg(errp, "x-break is none, own, long, off or status");
        return;
    }
    pdev->config[PCI_REVISION_ID] = s->chip->pci_rev;
    pdev->config[PCI_CACHE_LINE_SIZE] = 0x10;
    pdev->config[PCI_INTERRUPT_PIN] = 1;

    memory_region_init_io(&s->io, OBJECT(s), &rtl8125_mmio_ops, s, "rtl8125-io", RTL8125_IO_SIZE);
    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_IO, &s->io);
    memory_region_init_io(&s->mmio, OBJECT(s), &rtl8125_mmio_ops, s, "rtl8125-mmio", RTL8125_MMIO_SIZE);
    pci_register_bar(pdev, 2, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64, &s->mmio);
    memory_region_init(&s->msix, OBJECT(s), "rtl8125-msix", RTL8125_MSIX_SIZE);
    pci_register_bar(pdev, 4, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64, &s->msix);

    if (pci_pm_init(pdev, 0x40, errp) < 0) {
        return;
    }
    if (msi_init(pdev, 0x50, 1, true, true, errp) < 0) {
        return;
    }
    if (pcie_endpoint_cap_init(pdev, 0x70) < 0) {
        error_setg(errp, "rtl8125: PCIe capability");
        return;
    }
    if (msix_init(pdev, RTL8125_MSIX_VECS, &s->msix, 4, 0, &s->msix, 4, RTL8125_MSIX_PBA, 0xb0, errp) < 0) {
        return;
    }
    for (int i = 0; i < RTL8125_MSIX_VECS; i++) {
        msix_vector_use(pdev, i);
    }
    if (pcie_aer_init(pdev, PCI_ERR_VER, 0x100, PCI_ERR_SIZEOF, errp) < 0) {
        return;
    }
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    {
        const uint8_t *m = s->conf.macaddr.a;

        /* a serial number made from the MAC, as Realtek's cards do (EUI-64 with ff:fe in the middle) */
        pcie_dev_ser_num_init(pdev, 0x148, ((uint64_t)m[0] << 56) | ((uint64_t)m[1] << 48) |
                              ((uint64_t)m[2] << 40) | (0xfffeull << 24) | ((uint64_t)m[3] << 16) |
                              ((uint64_t)m[4] << 8) | m[5]);
    }
    s->nic = qemu_new_nic(&rtl8125_net_info, &s->conf, object_get_typename(OBJECT(s)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);

    s->an_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, rtl8125_an_timer, s);
    s->flap_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, rtl8125_flap_timer, s);
    s->intr_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rtl8125_intr_timer, s);
    s->rx_poll_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rtl8125_rx_poll, s);
    s->tx_bh = qemu_bh_new_guarded(rtl8125_tx_bh, s, &dev->mem_reentrancy_guard);
    net_tx_pkt_init(&s->tx_pkt, RTL8125_MAX_FRAGS);
    s->tx_buf = g_malloc(RTL8125_TX_BUF);
    QLIST_INSERT_HEAD(&rtl8125_devices, s, next);
}

static void rtl8125_exit(PCIDevice *pdev)
{
    RTL8125State *s = RTL8125(pdev);

    timer_free(s->an_timer);
    timer_free(s->intr_timer);
    timer_free(s->flap_timer);
    timer_free(s->rx_poll_timer);
    qemu_bh_delete(s->tx_bh);
    net_tx_pkt_reset(s->tx_pkt, rtl8125_keep_buf, NULL);
    QLIST_REMOVE(s, next);
    g_free(s->tx_buf);
    net_tx_pkt_uninit(s->tx_pkt);
    qemu_del_nic(s->nic);
    msix_unuse_all_vectors(pdev);
    msix_uninit(pdev, &s->msix, &s->msix);
    msi_uninit(pdev);
    pcie_aer_exit(pdev);
    pcie_cap_exit(pdev);
}

static void rtl8125_reset_hold(Object *obj, ResetType type)
{
    rtl8125_reset(RTL8125(obj));
}

static void rtl8125_write_config(PCIDevice *pdev, uint32_t addr, uint32_t val, int len)
{
    RTL8125State *s = RTL8125(pdev);

    pci_default_write_config(pdev, addr, val, len);
    if (range_covers_byte(addr, len, PCI_COMMAND) && (pdev->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static const VMStateDescription vmstate_rtl8125 = {
    .name = "rtl8125",
    .unmigratable = 1,      /* deadlines and faults in flight are not saved */
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, RTL8125State),
        VMSTATE_MSIX(parent_obj, RTL8125State),
        VMSTATE_UINT8_ARRAY(regs, RTL8125State, RTL8125_MMIO_SIZE),
        VMSTATE_UINT16_ARRAY(mac_ocp, RTL8125State, 0x8000),
        VMSTATE_UINT16_ARRAY(ephy, RTL8125State, 128),
        VMSTATE_UINT8_ARRAY(eri, RTL8125State, 0x1000),
        VMSTATE_UINT16_ARRAY(phy, RTL8125State, 0x8000),
        VMSTATE_UINT16_ARRAY(phy_param, RTL8125State, 0x10000),
        VMSTATE_UINT16_ARRAY(phy_param2, RTL8125State, 0x10000),
        VMSTATE_UINT16(phy_param_addr, RTL8125State),
        VMSTATE_UINT16(phy_param2_addr, RTL8125State),
        VMSTATE_UINT32(tx_idx, RTL8125State),
        VMSTATE_UINT32(rx_idx, RTL8125State),
        VMSTATE_BOOL(rx_blocked, RTL8125State),
        VMSTATE_BOOL(link_up, RTL8125State),
        VMSTATE_BOOL(an_done, RTL8125State),
        VMSTATE_BOOL(bmsr_link_latch, RTL8125State),
        VMSTATE_UINT32(speed, RTL8125State),
        VMSTATE_BOOL(fdx, RTL8125State),
        VMSTATE_BOOL(irq_level, RTL8125State),
        VMSTATE_UINT32(imr2, RTL8125State),
        VMSTATE_UINT32(irq2_level, RTL8125State),
        VMSTATE_INT64(tctr_base, RTL8125State),
        VMSTATE_TIMER_PTR(an_timer, RTL8125State),
        VMSTATE_TIMER_PTR(intr_timer, RTL8125State),
        VMSTATE_TIMER_PTR(rx_poll_timer, RTL8125State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property rtl8125_properties[] = {
    DEFINE_NIC_PROPERTIES(RTL8125State, conf),
    DEFINE_PROP_UINT32("an-delay-ms", RTL8125State, an_delay_ms, 2500),
    DEFINE_PROP_BOOL("strict", RTL8125State, strict, true),
    DEFINE_PROP_UINT32("partner", RTL8125State, partner, 10000),
    DEFINE_PROP_UINT32("reset-us", RTL8125State, reset_us, 100),
    DEFINE_PROP_UINT32("window-us", RTL8125State, window_us, 5),
    DEFINE_PROP_UINT32("mcu-us", RTL8125State, mcu_us, 500),
    DEFINE_PROP_UINT32("idle-us", RTL8125State, idle_us, 100),
    DEFINE_PROP_UINT32("phy-up-ms", RTL8125State, phy_up_ms, 20),
    DEFINE_PROP_STRING("boot-state", RTL8125State, boot_state),
    DEFINE_PROP_STRING("mac-fault", RTL8125State, mac_fault),
    DEFINE_PROP_STRING("mcu-fault", RTL8125State, mcu_fault),
    DEFINE_PROP_UINT32("lost-irq", RTL8125State, lost_irq, 0),
    DEFINE_PROP_UINT32("flap-ms", RTL8125State, flap_ms, 0),
    DEFINE_PROP_UINT32("flap-count", RTL8125State, flap_count, 0),
    DEFINE_PROP_UINT32("aspm-wedge-ms", RTL8125State, aspm_wedge_ms, 0),
    DEFINE_PROP_BOOL("audit-scan", RTL8125State, audit_scan, false),
    DEFINE_PROP_BOOL("audit-block", RTL8125State, audit_block, false),
    DEFINE_PROP_STRING("x-break", RTL8125State, x_break),
    DEFINE_PROP_BOOL("x-tcam-done", RTL8125State, x_tcam_done, true),
};

static void rtl8125_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->realize = rtl8125_realize;
    k->exit = rtl8125_exit;
    k->config_write = rtl8125_write_config;
    k->vendor_id = PCI_VENDOR_ID_REALTEK;
    k->device_id = 0x8125;
    k->revision = 0x05;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    k->subsystem_vendor_id = PCI_VENDOR_ID_REALTEK;
    k->subsystem_id = 0x0123;
    rc->phases.hold = rtl8125_reset_hold;
    dc->desc = "Realtek RTL8125B 2.5GbE";
    dc->vmsd = &vmstate_rtl8125;
    device_class_set_props(dc, rtl8125_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static void rtl8125_instance_init(Object *obj)
{
    RTL8125State *s = RTL8125(obj);

    s->hwrev = object_dynamic_cast(obj, TYPE_RTL8126) ? 0x649 : 0x641;
    object_property_add_uint32_ptr(obj, "hwrev", &s->hwrev, OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "driver-errors", &s->bad_total, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "dma-writes", &s->dma_writes, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(obj, "dma-suspicious", &s->dma_suspicious, OBJ_PROP_FLAG_READ);
    device_add_bootindex_property(obj, &s->conf.bootindex, "bootindex", "/ethernet-phy@0", DEVICE(obj));
}

static const TypeInfo rtl8125_info = {
    .name = TYPE_RTL8125,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(RTL8125State),
    .class_init = rtl8125_class_init,
    .instance_init = rtl8125_instance_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { }
    },
};

static void rtl8126_class_init(ObjectClass *klass, const void *data)
{
    PCI_DEVICE_CLASS(klass)->device_id = 0x8126;
    PCI_DEVICE_CLASS(klass)->revision = 0x01;
    DEVICE_CLASS(klass)->desc = "Realtek RTL8126A 5GbE";
}

static const TypeInfo rtl8126_info = {
    .name = TYPE_RTL8126,
    .parent = TYPE_RTL8125,
    .class_init = rtl8126_class_init,
};

static void rtl8125_register_types(void)
{
    type_register_static(&rtl8126_info);
    type_register_static(&rtl8125_info);
}

type_init(rtl8125_register_types)
