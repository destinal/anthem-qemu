/*
 * QEMU Marvell Yukon-2 PCI Express gigabit Ethernet controller
 * (88E8057 Yukon Ultra 2 by default; 88E8040 Yukon FE+ and 88E8056 Yukon
 * EC Ultra through the device-id property)
 *
 * Copyright (c) 2026 The Anthem authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Written from what the Linux sky2 and OpenBSD msk(4) drivers do with the
 * chip and from their register headers; QEMU has no Yukon model to start
 * from.  See MODEL-yukon.md for the long version.
 *
 * What is modelled:
 *  - one port: the block-0 interrupt registers (ISRC, IMSK, the "special"
 *    ISRC2/ISRC3/EISR/LISR/ICR set that masks the interrupt while the driver
 *    is in its handler), the B2 identification registers (MAC addresses
 *    loaded "from the EEPROM", chip id, revision, PMD type, RAM size), the
 *    PCI configuration space mirror at 0x1c00, the GMAC (0x2800) with its
 *    SMI port to an 88E1149-style gigabit PHY (88E3016-style 10/100 PHY on
 *    the FE+) and its MIB counters;
 *  - list-element (LE) rings: the RX queue and the async TX queue through
 *    their prefetch units (ADDR64, PACKET, BUFFER, TCPSTART/TCPLISW checksum,
 *    VLAN, LRGLEN/MSS/LARGESEND TSO opcodes), and the status list the chip
 *    writes RX status, RX checksum and TX index LEs to, with the status unit
 *    timers used for interrupt moderation;
 *  - MSI (one vector) or INTx.
 * Not modelled: the second port, RAM buffers (registers are plain storage),
 * ASF, wake-on-LAN, VPD, TWSI, RSS hashing, jumbo frames beyond 9 KiB.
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
#include "hw/pci/pcie_aer.h"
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

#define TYPE_YUKON "yukon"
OBJECT_DECLARE_SIMPLE_TYPE(YukonState, YUKON)

#define YK_MMIO_SIZE        0x4000
#define YK_IO_SIZE          0x100

/* Block 0 */
#define B0_CTST             0x0004
#define B0_ISRC             0x0008
#define B0_IMSK             0x000c
#define B0_HWE_ISRC         0x0010
#define B0_HWE_IMSK         0x0014
#define B0_SP_ISRC          0x0018
#define B0_Y2_SP_ISRC2      0x001c
#define B0_Y2_SP_ISRC3      0x0020
#define B0_Y2_SP_EISR       0x0024
#define B0_Y2_SP_LISR       0x0028
#define B0_Y2_SP_ICR        0x002c

#define CS_ST_SW_IRQ        (1 << 7)
#define CS_CL_SW_IRQ        (1 << 6)
#define CS_MRST_CLR         (1 << 3)
#define CS_MRST_SET         (1 << 2)
#define CS_RST_CLR          (1 << 1)
#define CS_RST_SET          (1 << 0)
/* read-only status in B0_CTST */
#define Y2_VMAIN_AVAIL      (1 << 17)
#define Y2_VAUX_AVAIL       (1 << 16)
#define CS_BUS_CLOCK        (1 << 9)

#define Y2_IS_HW_ERR        (1u << 31)
#define Y2_IS_STAT_BMU      (1u << 30)
#define Y2_IS_IRQ_SW        (1u << 25)
#define Y2_IS_TIMINT        (1u << 24)
#define Y2_IS_IRQ_PHY1      (1u << 4)
#define Y2_IS_IRQ_MAC1      (1u << 3)

/* Block 2 */
#define B2_MAC_1            0x0100
#define B2_MAC_2            0x0108
#define B2_MAC_3            0x0110
#define B2_CONN_TYP         0x0118
#define B2_PMD_TYP          0x0119
#define B2_MAC_CFG          0x011a
#define B2_CHIP_ID          0x011b
#define B2_E_0              0x011c
#define B2_Y2_CLK_GATE      0x011d
#define B2_Y2_HW_RES        0x011e
#define B2_E_3              0x011f
#define B2_TI_INI           0x0130
#define B2_TI_VAL           0x0134
#define B2_TI_CTRL          0x0138
#define B2_TST_CTRL1        0x0158
#define B2_GP_IO            0x015c

/* RX queue 1 and async TX queue 1 */
#define Q_R1                0x0400
#define Q_XA1               0x0680
#define Q_CSR               0x34
#define PREF_R1             0x0450
#define PREF_XA1            0x06d0
#define PREF_CTRL           0x00
#define PREF_LAST_IDX       0x04
#define PREF_ADDR_LO        0x08
#define PREF_ADDR_HI        0x0c
#define PREF_GET_IDX        0x10
#define PREF_PUT_IDX        0x14

#define PREF_OP_ON          (1 << 3)
#define PREF_OP_OFF         (1 << 2)
#define PREF_RST_CLR        (1 << 1)
#define PREF_RST_SET        (1 << 0)

#define BMU_IDLE            (1u << 31)
#define BMU_ENA_RX_CHKSUM   (1 << 13)
#define BMU_DIS_RX_CHKSUM   (1 << 12)
#define BMU_STOP            (1 << 9)
#define BMU_START           (1 << 8)
#define BMU_OP_ON           (1 << 3)
#define BMU_OP_OFF          (1 << 2)
#define BMU_RST_CLR         (1 << 1)
#define BMU_RST_SET         (1 << 0)

/* GMAC FIFOs */
#define RX_GMF_CTRL_T       0x0c48
#define TX_GMF_CTRL_T       0x0d48
#define RX_VLAN_STRIP_ON    (1 << 25)
#define RX_VLAN_STRIP_OFF   (1 << 24)
#define GMF_RST_CLR         (1 << 1)
#define GMF_RST_SET         (1 << 0)

/* Status unit */
#define STAT_CTRL           0x0e80
#define STAT_LAST_IDX       0x0e84
#define STAT_LIST_ADDR_LO   0x0e88
#define STAT_LIST_ADDR_HI   0x0e8c
#define STAT_TXA1_RIDX      0x0e90
#define STAT_TX_IDX_TH      0x0e98
#define STAT_PUT_IDX        0x0e9c
#define STAT_LEV_TIMER_INI  0x0eb0
#define STAT_LEV_TIMER_CNT  0x0eb4
#define STAT_LEV_TIMER_CTRL 0x0eb8
#define STAT_TX_TIMER_INI   0x0ec0
#define STAT_TX_TIMER_CNT   0x0ec4
#define STAT_TX_TIMER_CTRL  0x0ec8
#define STAT_ISR_TIMER_INI  0x0ed0
#define STAT_ISR_TIMER_CNT  0x0ed4
#define STAT_ISR_TIMER_CTRL 0x0ed8

#define SC_STAT_CLR_IRQ     (1 << 4)
#define SC_STAT_OP_ON       (1 << 3)
#define SC_STAT_OP_OFF      (1 << 2)
#define SC_STAT_RST_CLR     (1 << 1)
#define SC_STAT_RST_SET     (1 << 0)

#define TIM_START           (1 << 2)
#define TIM_STOP            (1 << 1)
#define TIM_CLR_IRQ         (1 << 0)

/* Per-port MAC control */
#define GMAC_CTRL           0x0f00
#define GPHY_CTRL           0x0f04
#define GMAC_IRQ_SRC        0x0f08
#define GMAC_IRQ_MSK        0x0f0c
#define GMAC_LINK_CTRL      0x0f10
#define GMC_RST_CLR         (1 << 1)
#define GMC_RST_SET         (1 << 0)
#define GPC_RST_CLR         (1 << 1)
#define GPC_RST_SET         (1 << 0)

#define Y2_CFG_SPC          0x1c00
#define Y2_CFG_SPC_END      0x2000

/* GMAC (port A) */
#define BASE_GMAC_1         0x2800
#define GM_GP_STAT          0x0000
#define GM_GP_CTRL          0x0004
#define GM_TX_CTRL          0x0008
#define GM_RX_CTRL          0x000c
#define GM_SERIAL_MODE      0x0018
#define GM_SRC_ADDR_1L      0x001c
#define GM_SRC_ADDR_2L      0x0028
#define GM_MC_ADDR_H1       0x0034
#define GM_SMI_CTRL         0x0080
#define GM_SMI_DATA         0x0084
#define GM_PHY_ADDR         0x0088
#define GM_MIB_CNT_BASE     0x0100
#define GM_MIB_CNT_END      0x0260

#define GM_GPSR_SPEED       (1 << 15)
#define GM_GPSR_DUPLEX      (1 << 14)
#define GM_GPSR_LINK_UP     (1 << 12)
#define GM_GPSR_GIG_SPEED   (1 << 4)
#define GM_GPCR_TX_ENA      (1 << 12)
#define GM_GPCR_RX_ENA      (1 << 11)
#define GM_RXCR_UCF_ENA     (1 << 15)
#define GM_RXCR_MCF_ENA     (1 << 14)
#define GM_RXCR_CRC_DIS     (1 << 13)
#define GM_SMI_CT_OP_RD     (1 << 5)
#define GM_SMI_CT_RD_VAL    (1 << 4)
#define GM_SMI_CT_BUSY      (1 << 3)
#define GM_PAR_MIB_CLR      (1 << 5)

/* MIB counter slots: (offset - GM_MIB_CNT_BASE) / 8 */
enum {
    MIB_RXF_UC_OK = 0, MIB_RXF_BC_OK = 1, MIB_RXF_MPAUSE = 2, MIB_RXF_MC_OK = 3,
    MIB_RXF_FCS_ERR = 4, MIB_RXO_OK_LO = 6, MIB_RXO_OK_HI = 7,
    MIB_RXF_64B = 12, MIB_RXF_127B, MIB_RXF_255B, MIB_RXF_511B, MIB_RXF_1023B,
    MIB_RXF_1518B, MIB_RXF_MAX_SZ,
    MIB_TXF_UC_OK = 24, MIB_TXF_BC_OK = 25, MIB_TXF_MPAUSE = 26,
    MIB_TXF_MC_OK = 27, MIB_TXO_OK_LO = 28, MIB_TXO_OK_HI = 29,
    MIB_TXF_64B = 30, MIB_TXF_127B, MIB_TXF_255B, MIB_TXF_511B, MIB_TXF_1023B,
    MIB_TXF_1518B, MIB_TXF_MAX_SZ,
    MIB_SLOTS = (GM_MIB_CNT_END - GM_MIB_CNT_BASE) / 8 + 1,
};

/* List elements */
#define LE_HW_OWNER         0x80
#define OP_TCPWRITE         0x11
#define OP_TCPSTART         0x12
#define OP_TCPINIT          0x14
#define OP_TCPLCK           0x18
#define OP_ADDR64           0x21
#define OP_VLAN             0x22
#define OP_LRGLEN           0x24
#define OP_MSS              0x28
#define OP_BUFFER           0x40
#define OP_PACKET           0x41
#define OP_LARGESEND        0x43
#define OP_LSOV2            0x45
#define OP_RXSTAT           0x60
#define OP_RXVLAN           0x62
#define OP_RXCHKS           0x64
#define OP_TXINDEXLE        0x68

#define LE_UDPTCP           (1 << 0)
#define LE_CALSUM           (1 << 1)
#define LE_WR_SUM           (1 << 2)
#define LE_INIT_SUM         (1 << 3)
#define LE_LOCK_SUM         (1 << 4)
#define LE_INS_VLAN         (1 << 5)
#define LE_EOP              (1 << 7)

/* GMAC receive status (the status word of an RXSTAT LE) */
#define GMR_FS_RX_OK        (1 << 8)
#define GMR_FS_BC           (1 << 9)
#define GMR_FS_MC           (1 << 10)
#define GMR_FS_VLAN         (1 << 13)
#define GMR_FS_LEN_SHIFT    16

/* Marvell PHY registers beyond the IEEE ones */
#define PHY_MARV_PHY_CTRL   0x10
#define PHY_MARV_PHY_STAT   0x11
#define PHY_MARV_INT_MASK   0x12
#define PHY_MARV_INT_STAT   0x13
#define PHY_MARV_EXT_CTRL   0x14
#define PHY_MARV_EXT_ADR    0x16

#define PHY_M_PS_SPEED_1000 (1 << 15)
#define PHY_M_PS_SPEED_100  (1 << 14)
#define PHY_M_PS_FULL_DUP   (1 << 13)
#define PHY_M_PS_SPDUP_RES  (1 << 11)
#define PHY_M_PS_LINK_UP    (1 << 10)
#define PHY_M_PS_MDI_X_STAT (1 << 6)

#define PHY_M_IS_AN_COMPL   (1 << 11)
#define PHY_M_IS_LSP_CHANGE (1 << 14)
#define PHY_M_IS_DUP_CHANGE (1 << 13)
#define PHY_M_IS_LST_CHANGE (1 << 10)

#define PHY_ADDR_MARV       0
#define PHY_PAGES           8

#define YK_AN_DELAY_NS      (20 * SCALE_MS)
#define YK_MAX_FRAME        (9 * KiB + 128)
#define YK_TXBUF_SIZE       (64 * KiB + 128)

typedef struct YukonChip {
    uint16_t device_id;
    uint8_t chip_id;
    uint8_t chip_rev;
    uint8_t ram_kb4;        /* B2_E_0: RAM buffer size in 4 KiB units */
    bool fast_ethernet;
    bool new_le;            /* FE+ list-element format (css checksum bits) */
    uint16_t phy_id2;
    uint32_t clk_mhz;       /* status unit timer clock */
    const char *name;
} YukonChip;

static const YukonChip yukon_chips[] = {
    /* 88E8057: Yukon Ultra 2, no RAM buffer, 88E1149-class PHY */
    { 0x4380, 0xba, 0x0, 0, false, false, 0x0cb1, 125, "88E8057 Yukon Ultra 2" },
    /* 88E8040: Yukon FE+, 10/100 PHY */
    { 0x4354, 0xb8, 0x0, 0, true, true, 0x0e61, 50, "88E8040 Yukon FE+" },
    /* 88E8056: Yukon EC Ultra rev B0 */
    { 0x4364, 0xb4, 0x3, 0, false, false, 0x0cb1, 125, "88E8056 Yukon EC Ultra" },
};

struct YukonState {
    PCIDevice parent_obj;

    NICState *nic;
    NICConf conf;
    MemoryRegion mmio;
    MemoryRegion io;

    uint16_t device_id;
    const YukonChip *chip;

    uint8_t regs[YK_MMIO_SIZE];

    uint32_t isr;           /* B0_ISRC sources that are latched */
    bool irq_masked;        /* ISRC2/EISR read until ICR/LISR */
    bool irq_level;

    /* status unit */
    bool st_on;
    uint16_t st_put;
    uint32_t st_posted;     /* LEs written since the driver last looked */
    bool st_irq_pending;    /* waiting for the ISR moderation timer */
    QEMUTimer *st_timer;

    /* prefetch units */
    uint16_t rx_get;
    uint32_t rx_hiaddr;
    bool rx_csum;
    uint16_t rx_csum_start;
    uint16_t tx_get;
    uint32_t tx_hiaddr;
    uint16_t tx_report;     /* last TX index posted to the status list */

    /* TX frame being gathered */
    uint8_t *txbuf;
    uint32_t tx_len;
    bool tx_drop;
    uint16_t tx_csum_start;
    uint16_t tx_csum_write;
    uint16_t tx_vlan;
    uint32_t tx_mss;
    bool tx_lrglen;
    bool rx_vlan_strip;
    uint8_t *rxbuf;

    /* PHY */
    uint16_t phy[PHY_PAGES][32];
    uint16_t phy_page;
    bool phy_an_done;
    bool phy_reset_held;
    QEMUTimer *an_timer;

    uint32_t mib[MIB_SLOTS];
};

static inline uint32_t yk_r32(YukonState *s, hwaddr a)
{
    return ldl_le_p(s->regs + a);
}

static inline uint16_t yk_r16(YukonState *s, hwaddr a)
{
    return lduw_le_p(s->regs + a);
}

static inline void yk_w32(YukonState *s, hwaddr a, uint32_t v)
{
    stl_le_p(s->regs + a, v);
}

static inline void yk_w16(YukonState *s, hwaddr a, uint16_t v)
{
    stw_le_p(s->regs + a, v);
}

static inline uint16_t gm_r(YukonState *s, int r)
{
    return yk_r16(s, BASE_GMAC_1 + r);
}

static inline void gm_w(YukonState *s, int r, uint16_t v)
{
    yk_w16(s, BASE_GMAC_1 + r, v);
}

static bool yk_bus_master(YukonState *s)
{
    return PCI_DEVICE(s)->config[PCI_COMMAND] & PCI_COMMAND_MASTER;
}

/* ---------------------------------------------------------------------- */
/* Interrupts */

static uint32_t yk_isr(YukonState *s)
{
    uint32_t isr = s->isr;
    uint16_t pm = s->phy[0][PHY_MARV_INT_MASK];

    if (s->phy[0][PHY_MARV_INT_STAT] & pm) {
        isr |= Y2_IS_IRQ_PHY1;
    }
    if (s->regs[GMAC_IRQ_SRC] & s->regs[GMAC_IRQ_MSK]) {
        isr |= Y2_IS_IRQ_MAC1;
    }
    return isr;
}

static void yk_update_irq(YukonState *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint32_t pending = yk_isr(s) & yk_r32(s, B0_IMSK);
    bool level = pending && !s->irq_masked;

    trace_yukon_irq(yk_isr(s), yk_r32(s, B0_IMSK), s->irq_masked, level);
    if (msi_enabled(d)) {
        if (level && !s->irq_level) {
            msi_notify(d, 0);
        }
    } else {
        pci_set_irq(d, level);
    }
    s->irq_level = level;
}

/* ---------------------------------------------------------------------- */
/* MIB counters */

static void yk_mib_add(YukonState *s, int slot, uint32_t n)
{
    s->mib[slot] += n;
}

static void yk_mib_add64(YukonState *s, int lo, uint64_t n)
{
    uint64_t v = ((uint64_t)s->mib[lo + 1] << 32 | s->mib[lo]) + n;

    s->mib[lo] = v;
    s->mib[lo + 1] = v >> 32;
}

static int yk_size_bucket(size_t len)
{
    len += 4; /* the counters count the FCS */
    if (len <= 64) {
        return 0;
    } else if (len <= 127) {
        return 1;
    } else if (len <= 255) {
        return 2;
    } else if (len <= 511) {
        return 3;
    } else if (len <= 1023) {
        return 4;
    } else if (len <= 1518) {
        return 5;
    }
    return 6;
}

static void yk_count_frame(YukonState *s, const uint8_t *buf, size_t len,
                           bool rx)
{
    int uc = rx ? MIB_RXF_UC_OK : MIB_TXF_UC_OK;

    if (is_broadcast_ether_addr(buf)) {
        yk_mib_add(s, uc + 1, 1);
    } else if (is_multicast_ether_addr(buf)) {
        yk_mib_add(s, uc + 3, 1);
    } else {
        yk_mib_add(s, uc, 1);
    }
    yk_mib_add64(s, rx ? MIB_RXO_OK_LO : MIB_TXO_OK_LO, len + 4);
    yk_mib_add(s, (rx ? MIB_RXF_64B : MIB_TXF_64B) + yk_size_bucket(len), 1);
}

/* ---------------------------------------------------------------------- */
/* PHY */

static bool yk_phy_powered(YukonState *s)
{
    return !s->phy_reset_held && !(s->phy[0][MII_BMCR] & MII_BMCR_PDOWN);
}

static bool yk_link_up(YukonState *s)
{
    return s->phy_an_done && yk_phy_powered(s) &&
           !qemu_get_queue(s->nic)->link_down;
}

static bool yk_gig(YukonState *s)
{
    return !s->chip->fast_ethernet &&
           (s->phy[0][MII_CTRL1000] & (MII_CTRL1000_FULL | MII_CTRL1000_HALF));
}

/* The link partner advertises everything; resolve against our ANAR. */
static void yk_phy_set_link(YukonState *s, bool up)
{
    uint16_t *p = s->phy[0];
    uint16_t old = p[PHY_MARV_PHY_STAT];
    uint16_t ss = old & ~(PHY_M_PS_SPEED_1000 | PHY_M_PS_SPEED_100 |
                          PHY_M_PS_FULL_DUP | PHY_M_PS_SPDUP_RES |
                          PHY_M_PS_LINK_UP);
    uint16_t gpsr = gm_r(s, GM_GP_STAT) & ~(GM_GPSR_SPEED | GM_GPSR_DUPLEX |
                                           GM_GPSR_LINK_UP | GM_GPSR_GIG_SPEED);
    uint16_t ev = 0;

    if (up) {
        bool fd;

        p[MII_BMSR] |= MII_BMSR_LINK_ST | MII_BMSR_AN_COMP;
        p[MII_ANLPAR] = MII_ANLPAR_ACK | MII_ANLPAR_PAUSE | MII_ANLPAR_TXFD |
                        MII_ANLPAR_TX | MII_ANLPAR_10FD | MII_ANLPAR_10 |
                        MII_ANLPAR_CSMACD;
        p[MII_ANER] |= MII_ANER_NWAY;
        if (yk_gig(s)) {
            p[MII_STAT1000] = MII_STAT1000_FULL | MII_STAT1000_HALF |
                              MII_STAT1000_LOK | MII_STAT1000_ROK;
            fd = p[MII_CTRL1000] & MII_CTRL1000_FULL;
            ss |= PHY_M_PS_SPEED_1000;
            gpsr |= GM_GPSR_GIG_SPEED;
        } else {
            uint16_t an = p[MII_ANAR];
            p[MII_STAT1000] = 0;
            if (an & (MII_ANAR_TXFD | MII_ANAR_TX)) {
                ss |= PHY_M_PS_SPEED_100;
                gpsr |= GM_GPSR_SPEED;
                fd = an & MII_ANAR_TXFD;
            } else {
                fd = an & MII_ANAR_10FD;
            }
        }
        if (fd) {
            ss |= PHY_M_PS_FULL_DUP;
            gpsr |= GM_GPSR_DUPLEX;
        }
        ss |= PHY_M_PS_SPDUP_RES | PHY_M_PS_LINK_UP;
        gpsr |= GM_GPSR_LINK_UP;
        ev = PHY_M_IS_AN_COMPL | PHY_M_IS_LSP_CHANGE | PHY_M_IS_DUP_CHANGE;
    } else {
        p[MII_BMSR] &= ~(MII_BMSR_LINK_ST | MII_BMSR_AN_COMP);
        p[MII_ANLPAR] = 0;
        p[MII_STAT1000] = 0;
    }
    if ((old ^ ss) & PHY_M_PS_LINK_UP) {
        ev |= PHY_M_IS_LST_CHANGE;
    }
    p[PHY_MARV_PHY_STAT] = ss;
    gm_w(s, GM_GP_STAT, gpsr);
    if ((old ^ ss) & PHY_M_PS_LINK_UP) {
        p[PHY_MARV_INT_STAT] |= ev;
        trace_yukon_link(up, (ss & PHY_M_PS_SPEED_1000) ? 1000 :
                         (ss & PHY_M_PS_SPEED_100) ? 100 : 10,
                         !!(ss & PHY_M_PS_FULL_DUP));
    }
    yk_update_irq(s);
}

static void yk_update_link(YukonState *s)
{
    yk_phy_set_link(s, yk_link_up(s));
    if (yk_link_up(s)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void yk_phy_restart_an(YukonState *s)
{
    s->phy_an_done = false;
    yk_update_link(s);
    if (yk_phy_powered(s)) {
        timer_mod(s->an_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + YK_AN_DELAY_NS);
    }
}

static void yk_an_done(void *opaque)
{
    YukonState *s = opaque;

    s->phy_an_done = true;
    yk_update_link(s);
}

static void yk_phy_reset(YukonState *s)
{
    uint16_t *p = s->phy[0];

    memset(s->phy, 0, sizeof(s->phy));
    s->phy_page = 0;
    p[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_FD |
                  (s->chip->fast_ethernet ? MII_BMCR_SPEED100 : MII_BMCR_SPEED1000);
    p[MII_BMSR] = MII_BMSR_100TX_FD | MII_BMSR_100TX_HD | MII_BMSR_10T_FD |
                  MII_BMSR_10T_HD | MII_BMSR_MFPS | MII_BMSR_AUTONEG;
    if (!s->chip->fast_ethernet) {
        p[MII_BMSR] |= MII_BMSR_EXTSTAT;
        p[MII_CTRL1000] = MII_CTRL1000_FULL | MII_CTRL1000_HALF;
        p[MII_EXTSTAT] = MII_EXTSTAT_1000T_FD | MII_EXTSTAT_1000T_HD;
    }
    p[MII_PHYID1] = 0x0141;
    p[MII_PHYID2] = s->chip->phy_id2;
    p[MII_ANAR] = MII_ANAR_TXFD | MII_ANAR_TX | MII_ANAR_10FD | MII_ANAR_10 |
                  MII_ANAR_CSMACD;
    p[MII_ANER] = 0;
    p[PHY_MARV_PHY_CTRL] = 0x0068;
    p[PHY_MARV_EXT_CTRL] = 0x0c60;
    s->phy_an_done = false;
    timer_del(s->an_timer);
}

static uint16_t yk_phy_read(YukonState *s, int reg)
{
    uint16_t val;
    int page = (reg == PHY_MARV_EXT_ADR || reg < 16 ||
                s->chip->fast_ethernet) ? 0 : s->phy_page;

    if (s->phy_reset_held) {
        return 0xffff;
    }
    val = s->phy[page][reg];
    if (page == 0 && reg == PHY_MARV_INT_STAT) {
        s->phy[0][reg] = 0;
        yk_update_irq(s);
    }
    trace_yukon_phy_read(page, reg, val);
    return val;
}

static void yk_phy_write(YukonState *s, int reg, uint16_t val)
{
    uint16_t *p = s->phy[0];

    if (s->phy_reset_held) {
        return;
    }
    trace_yukon_phy_write(s->phy_page, reg, val);
    if (reg == PHY_MARV_EXT_ADR && !s->chip->fast_ethernet) {
        /* page select on the gigabit PHYs; LED control on the 10/100 ones */
        s->phy_page = val % PHY_PAGES;
        p[reg] = val;
        return;
    }
    if (reg >= 16 && s->phy_page != 0 && !s->chip->fast_ethernet) {
        s->phy[s->phy_page][reg] = val;
        return;
    }
    switch (reg) {
    case MII_BMCR: {
        uint16_t old = p[MII_BMCR];

        p[MII_BMCR] = val & ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
        if ((val & MII_BMCR_RESET) || (val & MII_BMCR_ANRESTART) ||
            ((old ^ val) & (MII_BMCR_PDOWN | MII_BMCR_AUTOEN))) {
            yk_phy_restart_an(s);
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
    case PHY_MARV_PHY_STAT:
    case PHY_MARV_INT_STAT:
        break;
    case PHY_MARV_INT_MASK:
        p[reg] = val;
        yk_update_irq(s);
        break;
    default:
        p[reg] = val;
        break;
    }
}

static void yk_smi(YukonState *s, uint16_t ctrl)
{
    int phy = (ctrl >> 11) & 0x1f;
    int reg = (ctrl >> 6) & 0x1f;

    ctrl &= ~(GM_SMI_CT_RD_VAL | GM_SMI_CT_BUSY);
    if (ctrl & GM_SMI_CT_OP_RD) {
        uint16_t v = phy == PHY_ADDR_MARV ? yk_phy_read(s, reg) : 0xffff;
        gm_w(s, GM_SMI_DATA, v);
        ctrl |= GM_SMI_CT_RD_VAL;
    } else if (phy == PHY_ADDR_MARV) {
        yk_phy_write(s, reg, gm_r(s, GM_SMI_DATA));
    }
    gm_w(s, GM_SMI_CTRL, ctrl);
}

/* ---------------------------------------------------------------------- */
/* Status list */

static uint32_t yk_st_entries(YukonState *s)
{
    return (yk_r16(s, STAT_LAST_IDX) & 0xfff) + 1;
}

static void yk_st_fire(YukonState *s)
{
    s->st_irq_pending = false;
    s->isr |= Y2_IS_STAT_BMU;
    yk_update_irq(s);
}

static void yk_st_timer(void *opaque)
{
    yk_st_fire(opaque);
}

/* Interrupt moderation: the ISR timer delays the status interrupt. */
static void yk_st_kick(YukonState *s)
{
    uint32_t ini = yk_r32(s, STAT_ISR_TIMER_INI);

    if (s->st_irq_pending) {
        return;
    }
    if ((s->regs[STAT_ISR_TIMER_CTRL] & TIM_START) && ini) {
        int64_t ns = muldiv64(ini, 1000, s->chip->clk_mhz);
        s->st_irq_pending = true;
        timer_mod(s->st_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
    } else {
        yk_st_fire(s);
    }
}

static void yk_st_post(YukonState *s, uint32_t status, uint16_t len,
                       uint8_t css, uint8_t opcode)
{
    uint8_t le[8];
    dma_addr_t base = (uint64_t)yk_r32(s, STAT_LIST_ADDR_HI) << 32 |
                      yk_r32(s, STAT_LIST_ADDR_LO);

    if (!s->st_on || !yk_bus_master(s)) {
        return;
    }
    stl_le_p(le, status);
    stw_le_p(le + 4, len);
    le[6] = css;
    le[7] = opcode | LE_HW_OWNER;
    pci_dma_write(PCI_DEVICE(s), base + (dma_addr_t)s->st_put * 8, le, 8);
    trace_yukon_status(s->st_put, opcode, status, len);
    s->st_put = (s->st_put + 1) % yk_st_entries(s);
    yk_w16(s, STAT_PUT_IDX, s->st_put);
    s->st_posted++;
    yk_st_kick(s);
}

static void yk_stat_ctrl(YukonState *s, uint32_t v)
{
    if (v & SC_STAT_RST_SET) {
        s->st_on = false;
        s->st_put = 0;
        s->st_posted = 0;
        s->st_irq_pending = false;
        timer_del(s->st_timer);
        yk_w16(s, STAT_PUT_IDX, 0);
        yk_w16(s, STAT_TXA1_RIDX, 0);
        s->isr &= ~Y2_IS_STAT_BMU;
    }
    if (v & SC_STAT_OP_OFF) {
        s->st_on = false;
    }
    if (v & SC_STAT_OP_ON) {
        s->st_on = true;
    }
    if (v & SC_STAT_CLR_IRQ) {
        /*
         * A status LE written after the driver last looked (STAT_PUT_IDX
         * for sky2, ISRC2 for msk, which scans by the OWN bit) may not have
         * been seen by its ring scan; keep the interrupt for it (the real
         * chip's level timer does the same job).
         */
        if (!s->st_posted) {
            s->isr &= ~Y2_IS_STAT_BMU;
        }
    }
    yk_update_irq(s);
}

/* ---------------------------------------------------------------------- */
/* Checksums and segmentation */

static uint16_t yk_fold(uint32_t sum)
{
    while (sum >> 16) {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    return sum;
}

/*
 * The RX checksum counters: the 16-bit ones'-complement sum of the frame
 * from the start offset, uncomplemented, as a sum of little-endian words
 * (what sky2 hands to the stack as CHECKSUM_COMPLETE).
 */
static uint16_t yk_sum16(uint8_t *p, size_t len)
{
    return bswap16(yk_fold(net_checksum_add(len, p)));
}

static void yk_tx_csum(YukonState *s, uint8_t *p, size_t len, uint8_t ctrl,
                       uint32_t start, uint32_t wr)
{
    uint32_t sum;
    uint16_t csum;

    if (start >= len || wr + 2 > len) {
        return;
    }
    /* the driver leaves the pseudo-header sum in the checksum field */
    sum = net_checksum_add(len - start, p + start);
    csum = net_checksum_finish_nozero(sum);
    if ((ctrl & LE_UDPTCP) && csum == 0) {
        csum = 0xffff;
    }
    stw_be_p(p + wr, csum);
}

static int yk_l3(uint8_t *p, size_t len, int *l3, bool *v6)
{
    uint16_t et;

    if (len < ETH_HLEN) {
        return -1;
    }
    et = lduw_be_p(p + 12);
    *l3 = ETH_HLEN;
    if (et == ETH_P_VLAN && len >= ETH_HLEN + 4) {
        et = lduw_be_p(p + 16);
        *l3 += 4;
    }
    *v6 = et == ETH_P_IPV6;
    return (et == ETH_P_IP || et == ETH_P_IPV6) ? 0 : -1;
}

/*
 * Parse IPv4/IPv6 + TCP/UDP. Returns the L4 protocol (0 if none) and the
 * L3/L4 offsets; *frag is set for IPv4 fragments.
 */
static int yk_l4(uint8_t *p, size_t len, int *l3, int *l4, bool *v6,
                 bool *frag)
{
    int proto;

    *frag = false;
    if (yk_l3(p, len, l3, v6) < 0) {
        return 0;
    }
    if (*v6) {
        if (*l3 + 40 > len) {
            return 0;
        }
        proto = p[*l3 + 6];
        *l4 = *l3 + 40;
    } else {
        if (*l3 + 20 > len || (p[*l3] >> 4) != 4) {
            return 0;
        }
        proto = p[*l3 + 9];
        *l4 = *l3 + (p[*l3] & 0xf) * 4;
        *frag = lduw_be_p(p + *l3 + 6) & 0x3fff;
    }
    if (proto != IP_PROTO_TCP && proto != IP_PROTO_UDP) {
        return 0;
    }
    if (*l4 + (proto == IP_PROTO_TCP ? 20 : 8) > len) {
        return 0;
    }
    return proto;
}

static uint32_t yk_pseudo(uint8_t *p, int l3, bool v6, int proto, int l4len)
{
    uint32_t sum = v6 ? net_checksum_add(32, p + l3 + 8)
                      : net_checksum_add(8, p + l3 + 12);
    return sum + proto + l4len;
}

/* Yukon FE+ (AUTO_TX_SUM): CALSUM alone, the chip finds the headers. */
static void yk_tx_auto_csum(YukonState *s, uint8_t *p, size_t len)
{
    int l3, l4, proto;
    bool v6, frag;

    proto = yk_l4(p, len, &l3, &l4, &v6, &frag);
    if (!proto || frag) {
        return;
    }
    yk_tx_csum(s, p, len, proto == IP_PROTO_UDP ? LE_UDPTCP : 0, l4,
               l4 + (proto == IP_PROTO_TCP ? 16 : 6));
}

/* Yukon FE+ (new LE format): checksum results in the RXSTAT css byte. */
#define CSS_TCPUDPCSOK      (1 << 7)
#define CSS_ISUDP           (1 << 6)
#define CSS_ISTCP           (1 << 5)
#define CSS_ISIPFRAG        (1 << 4)
#define CSS_ISIPV6          (1 << 3)
#define CSS_IPV4CSUMOK      (1 << 2)
#define CSS_ISIPV4          (1 << 1)

static uint8_t yk_rx_css(uint8_t *p, size_t len)
{
    int l3, l4, proto;
    bool v6, frag;
    uint8_t css = 0;
    size_t end;

    proto = yk_l4(p, len, &l3, &l4, &v6, &frag);
    if (yk_l3(p, len, &l3, &v6) < 0) {
        return 0;
    }
    if (v6) {
        css |= CSS_ISIPV6;
        end = MIN(len, l3 + 40 + (size_t)lduw_be_p(p + l3 + 4));
    } else {
        if (l3 + 20 > len) {
            return 0;
        }
        css |= CSS_ISIPV4;
        if (yk_fold(net_checksum_add((p[l3] & 0xf) * 4, p + l3)) == 0xffff) {
            css |= CSS_IPV4CSUMOK;
        }
        end = MIN(len, l3 + (size_t)lduw_be_p(p + l3 + 2));
    }
    if (frag) {
        return css | CSS_ISIPFRAG;
    }
    if (proto && end > l4) {
        uint32_t sum = yk_pseudo(p, l3, v6, proto, end - l4) +
                       net_checksum_add(end - l4, p + l4);
        css |= proto == IP_PROTO_TCP ? CSS_ISTCP : CSS_ISUDP;
        if (yk_fold(sum) == 0xffff ||
            (proto == IP_PROTO_UDP && !v6 && !lduw_be_p(p + l4 + 6))) {
            css |= CSS_TCPUDPCSOK;
        }
    }
    return css;
}

static void yk_send(YukonState *s, uint8_t *p, size_t len)
{
    size_t send = len;
    uint8_t pad[ETH_ZLEN];

    if (len < ETH_ZLEN) {
        memcpy(pad, p, len);
        memset(pad + len, 0, ETH_ZLEN - len);
        p = pad;
        send = ETH_ZLEN;
    }
    yk_count_frame(s, p, send, false);
    if (gm_r(s, GM_GP_CTRL) & GM_GPCR_TX_ENA && yk_link_up(s)) {
        qemu_send_packet(qemu_get_queue(s->nic), p, send);
    }
}

/* TCP segmentation (LRGLEN/MSS + LARGESEND): IPv4 and IPv6, no options walk */
static void yk_tso(YukonState *s, uint8_t *p, size_t len, uint32_t mss,
                   bool lrglen)
{
    int l3, l4, hlen;
    bool v6;
    uint8_t *seg;
    uint32_t seq, off;
    uint16_t ipid = 0;

    if (yk_l3(p, len, &l3, &v6) < 0 || !mss) {
        goto plain;
    }
    if (v6) {
        if (p[l3 + 6] != IP_PROTO_TCP) {
            goto plain;
        }
        l4 = l3 + 40;
    } else {
        if (p[l3 + 9] != IP_PROTO_TCP) {
            goto plain;
        }
        l4 = l3 + (p[l3] & 0xf) * 4;
        ipid = lduw_be_p(p + l3 + 4);
    }
    if (l4 + 20 > len) {
        goto plain;
    }
    hlen = l4 + (p[l4 + 12] >> 4) * 4;
    if (hlen >= len) {
        goto plain;
    }
    if (lrglen) {
        /* old-LE chips: LRGLEN = MSS + all headers (from the TCP header on) */
        mss = mss > (uint32_t)(hlen - ETH_HLEN) ? mss - (hlen - ETH_HLEN) : 0;
        if (!mss) {
            goto plain;
        }
    }
    seq = ldl_be_p(p + l4 + 4);
    seg = g_malloc(hlen + mss);
    for (off = hlen; off < len; off += mss) {
        uint32_t n = MIN(mss, len - off);
        bool last = off + n >= len;
        uint32_t sum;
        uint16_t tcplen = hlen - l4 + n;

        memcpy(seg, p, hlen);
        memcpy(seg + hlen, p + off, n);
        stl_be_p(seg + l4 + 4, seq + (off - hlen));
        if (!last) {
            seg[l4 + 13] &= ~(TH_FIN | TH_PUSH);
        }
        if (v6) {
            stw_be_p(seg + l3 + 4, tcplen);
        } else {
            stw_be_p(seg + l3 + 2, l4 - l3 + tcplen);
            stw_be_p(seg + l3 + 4, ipid++);
            stw_be_p(seg + l3 + 10, 0);
            stw_be_p(seg + l3 + 10,
                     net_checksum_finish(net_checksum_add(l4 - l3, seg + l3)));
        }
        /* full TCP checksum including the pseudo header */
        stw_be_p(seg + l4 + 16, 0);
        if (v6) {
            sum = net_checksum_add(32, seg + l3 + 8);
        } else {
            sum = net_checksum_add(8, seg + l3 + 12);
        }
        sum += IP_PROTO_TCP + tcplen;
        sum += net_checksum_add(tcplen, seg + l4);
        stw_be_p(seg + l4 + 16, net_checksum_finish_nozero(sum));
        yk_send(s, seg, hlen + n);
    }
    g_free(seg);
    return;
plain:
    yk_send(s, p, len);
}

/* ---------------------------------------------------------------------- */
/* Transmit */

static bool yk_tx_ready(YukonState *s)
{
    return (yk_r32(s, PREF_XA1 + PREF_CTRL) & PREF_OP_ON) && yk_bus_master(s);
}

static void yk_tx_process(YukonState *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    dma_addr_t base = (uint64_t)yk_r32(s, PREF_XA1 + PREF_ADDR_HI) << 32 |
                      yk_r32(s, PREF_XA1 + PREF_ADDR_LO);
    uint32_t n = (yk_r16(s, PREF_XA1 + PREF_LAST_IDX) & 0xfff) + 1;
    uint16_t put = yk_r16(s, PREF_XA1 + PREF_PUT_IDX) & 0xfff;
    bool did = false;
    int budget = 4096;

    if (!yk_tx_ready(s)) {
        return;
    }
    while (s->tx_get != put && budget-- > 0) {
        uint8_t le[8];
        uint32_t addr;
        uint16_t len;
        uint8_t ctrl, op;

        pci_dma_read(d, base + (dma_addr_t)s->tx_get * 8, le, 8);
        addr = ldl_le_p(le);
        len = lduw_le_p(le + 4);
        ctrl = le[6];
        op = le[7] & ~LE_HW_OWNER;
        trace_yukon_tx_le(s->tx_get, op, ctrl, addr, len);
        s->tx_get = (s->tx_get + 1) % n;
        did = true;

        if ((op & 0xe0) == 0x20) {
            /* 0x2x: ADDR64 (0x01), VLAN (0x02), LRGLEN (0x04), MSS (0x08) */
            if (op & 0x01) {
                s->tx_hiaddr = addr;
            }
            if (op & 0x02) {
                s->tx_vlan = bswap16(len);   /* TCI in network byte order */
            }
            if (op & 0x0c) {
                s->tx_mss = addr;
                s->tx_lrglen = op & 0x04;
            }
            continue;
        }
        if ((op & 0xf0) == 0x10) {
            /* OP_TCPxxx: sum start in the high half, write offset low */
            s->tx_csum_start = addr >> 16;
            s->tx_csum_write = addr & 0xffff;
            continue;
        }
        if (op == OP_PACKET || op == OP_LARGESEND || op == OP_LSOV2 ||
            op == OP_BUFFER) {
            dma_addr_t a = (uint64_t)s->tx_hiaddr << 32 | addr;

            if (op != OP_BUFFER) {
                s->tx_len = 0;
                s->tx_drop = false;
            }
            if (s->tx_len + len > YK_TXBUF_SIZE) {
                s->tx_drop = true;
            } else {
                pci_dma_read(d, a, s->txbuf + s->tx_len, len);
                s->tx_len += len;
            }
            if (op != OP_BUFFER) {
                /* checksum and VLAN controls ride on the first buffer */
                s->txbuf[YK_TXBUF_SIZE - 1] = ctrl;
                s->txbuf[YK_TXBUF_SIZE - 2] = op;
            }
            if (ctrl & LE_EOP) {
                uint8_t c0 = s->txbuf[YK_TXBUF_SIZE - 1];
                uint8_t op0 = s->txbuf[YK_TXBUF_SIZE - 2];

                if (!s->tx_drop) {
                    uint8_t *p = s->txbuf;
                    size_t l = s->tx_len;

                    if ((c0 | ctrl) & LE_INS_VLAN && l >= 12) {
                        memmove(p + 16, p + 12, l - 12);
                        stw_be_p(p + 12, ETH_P_VLAN);
                        stw_be_p(p + 14, s->tx_vlan);
                        l += 4;
                    }
                    if (op0 == OP_LARGESEND || op0 == OP_LSOV2) {
                        yk_tso(s, p, l, s->tx_mss, s->tx_lrglen);
                    } else {
                        if ((c0 & LE_CALSUM) && s->chip->new_le) {
                            yk_tx_auto_csum(s, p, l);
                        } else if (c0 & LE_CALSUM) {
                            yk_tx_csum(s, p, l, c0, s->tx_csum_start,
                                       s->tx_csum_write);
                        }
                        yk_send(s, p, l);
                    }
                }
                s->tx_len = 0;
                s->tx_drop = false;
            }
            continue;
        }
        qemu_log_mask(LOG_GUEST_ERROR, "yukon: TX LE opcode 0x%02x ignored\n",
                      op);
    }
    yk_w16(s, PREF_XA1 + PREF_GET_IDX, s->tx_get);
    if (did && s->tx_report != s->tx_get) {
        s->tx_report = s->tx_get;
        yk_w16(s, STAT_TXA1_RIDX, s->tx_get);
        yk_st_post(s, s->tx_get & 0xfff, 0, 0, OP_TXINDEXLE);
    }
}

/* ---------------------------------------------------------------------- */
/* Receive */

static bool yk_rx_enabled(YukonState *s)
{
    return (gm_r(s, GM_GP_CTRL) & GM_GPCR_RX_ENA) &&
           (yk_r32(s, PREF_R1 + PREF_CTRL) & PREF_OP_ON) &&
           !(yk_r32(s, GMAC_CTRL) & GMC_RST_SET) &&
           s->st_on && yk_bus_master(s) && yk_link_up(s);
}

/*
 * Walk the RX LEs from the get index without consuming them; return the
 * room in PACKET+BUFFER LEs for one frame, 0 if no complete set is posted.
 */
static size_t yk_rx_room(YukonState *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    dma_addr_t base = (uint64_t)yk_r32(s, PREF_R1 + PREF_ADDR_HI) << 32 |
                      yk_r32(s, PREF_R1 + PREF_ADDR_LO);
    uint32_t n = (yk_r16(s, PREF_R1 + PREF_LAST_IDX) & 0xfff) + 1;
    uint16_t put = yk_r16(s, PREF_R1 + PREF_PUT_IDX) & 0xfff;
    uint16_t i = s->rx_get;
    size_t room = 0;
    bool started = false;

    while (i != put) {
        uint8_t le[8];
        uint8_t op;

        pci_dma_read(d, base + (dma_addr_t)i * 8, le, 8);
        op = le[7] & ~LE_HW_OWNER;
        if (op == OP_PACKET) {
            if (started) {
                return room;
            }
            started = true;
            room = lduw_le_p(le + 4);
        } else if (op == OP_BUFFER && started) {
            room += lduw_le_p(le + 4);
        }
        i = (i + 1) % n;
    }
    /* a frame may continue into BUFFER LEs not yet posted: still usable */
    return started ? room : 0;
}

static bool yk_can_receive(NetClientState *nc)
{
    YukonState *s = qemu_get_nic_opaque(nc);

    return yk_rx_enabled(s) && yk_rx_room(s) > 0;
}

static bool yk_rx_filter(YukonState *s, const uint8_t *buf)
{
    uint16_t rcr = gm_r(s, GM_RX_CTRL);
    int i;

    if (!(rcr & GM_RXCR_UCF_ENA) && !(rcr & GM_RXCR_MCF_ENA)) {
        return true; /* promiscuous */
    }
    if (is_broadcast_ether_addr(buf)) {
        return true;
    }
    if (is_multicast_ether_addr(buf)) {
        unsigned h;
        if (!(rcr & GM_RXCR_MCF_ENA)) {
            return true;
        }
        h = net_crc32(buf, ETH_ALEN) & 0x3f;
        return gm_r(s, GM_MC_ADDR_H1 + (h / 16) * 4) & (1 << (h % 16));
    }
    if (!(rcr & GM_RXCR_UCF_ENA)) {
        return true;
    }
    for (i = 0; i < 2; i++) {
        int b = i ? GM_SRC_ADDR_2L : GM_SRC_ADDR_1L;
        uint8_t a[6];

        stw_le_p(a, gm_r(s, b));
        stw_le_p(a + 2, gm_r(s, b + 4));
        stw_le_p(a + 4, gm_r(s, b + 8));
        if (!memcmp(a, buf, ETH_ALEN)) {
            return true;
        }
    }
    return false;
}

static ssize_t yk_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    YukonState *s = qemu_get_nic_opaque(nc);
    PCIDevice *d = PCI_DEVICE(s);
    dma_addr_t base = (uint64_t)yk_r32(s, PREF_R1 + PREF_ADDR_HI) << 32 |
                      yk_r32(s, PREF_R1 + PREF_ADDR_LO);
    uint32_t n = (yk_r16(s, PREF_R1 + PREF_LAST_IDX) & 0xfff) + 1;
    uint16_t put = yk_r16(s, PREF_R1 + PREF_PUT_IDX) & 0xfff;
    size_t len = size, done = 0, room;
    uint32_t status;
    uint8_t *p = s->rxbuf;
    bool started = false, stripped = false;
    uint16_t vlan_tci = 0;
    uint8_t css = 0;

    if (!yk_rx_enabled(s)) {
        return -1;
    }
    if (size > YK_MAX_FRAME - 4) {
        return size;
    }
    if (!yk_rx_filter(s, buf)) {
        return size;
    }
    room = yk_rx_room(s);
    if (!room) {
        return 0;
    }
    memcpy(p, buf, size);
    if (s->rx_vlan_strip && len >= ETH_HLEN + 4 &&
        lduw_be_p(p + 12) == ETH_P_VLAN) {
        vlan_tci = lduw_be_p(p + 14);
        memmove(p + 12, p + 16, len - 16);
        len -= 4;
        stripped = true;
    }
    if (len < ETH_ZLEN) {
        memset(p + len, 0, ETH_ZLEN - len);
        len = ETH_ZLEN;
    }
    if (!(gm_r(s, GM_RX_CTRL) & GM_RXCR_CRC_DIS)) {
        stl_le_p(p + len, crc32(0, p, len));
        len += 4;
    }

    while (s->rx_get != put) {
        uint8_t le[8];
        uint32_t addr;
        uint16_t blen;
        uint8_t op;

        pci_dma_read(d, base + (dma_addr_t)s->rx_get * 8, le, 8);
        addr = ldl_le_p(le);
        blen = lduw_le_p(le + 4);
        op = le[7] & ~LE_HW_OWNER;
        if (op == OP_PACKET && started) {
            break; /* next frame's buffer: this frame is truncated */
        }
        trace_yukon_rx_le(s->rx_get, op, addr, blen);
        s->rx_get = (s->rx_get + 1) % n;
        if (op == OP_ADDR64) {
            s->rx_hiaddr = addr;
        } else if (op == OP_TCPSTART) {
            s->rx_csum_start = addr & 0xffff;
        } else if (op == OP_PACKET || (op == OP_BUFFER && started)) {
            size_t c = MIN(blen, len - done);
            started = true;
            pci_dma_write(d, (uint64_t)s->rx_hiaddr << 32 | addr, p + done, c);
            done += c;
            if (done == len) {
                break;
            }
        }
    }
    yk_w16(s, PREF_R1 + PREF_GET_IDX, s->rx_get);

    yk_count_frame(s, p, size < ETH_ZLEN ? ETH_ZLEN : size, true);
    if (s->chip->new_le) {
        css = yk_rx_css(p, len);
    }
    if (stripped) {
        uint8_t tci[2];
        stw_be_p(tci, vlan_tci);
        yk_st_post(s, 0, lduw_le_p(tci), 0, OP_RXVLAN);
    }
    status = (uint32_t)len << GMR_FS_LEN_SHIFT;
    if (done == len) {
        status |= GMR_FS_RX_OK;
    }
    if (is_broadcast_ether_addr(p)) {
        status |= GMR_FS_BC;
    } else if (is_multicast_ether_addr(p)) {
        status |= GMR_FS_MC;
    }
    if (lduw_be_p(p + 12) == ETH_P_VLAN) {
        status |= GMR_FS_VLAN;
    }
    if (s->rx_csum && !s->chip->new_le) {
        uint16_t st = s->rx_csum_start ? s->rx_csum_start : ETH_HLEN;
        size_t frame = len - ((gm_r(s, GM_RX_CTRL) & GM_RXCR_CRC_DIS) ? 0 : 4);
        uint16_t c = st < frame ? yk_sum16(p + st, frame - st) : 0;
        yk_st_post(s, (uint32_t)c << 16 | c, 0, 0, OP_RXCHKS);
    }
    yk_st_post(s, status, done, css, OP_RXSTAT);
    return size;
}

static void yk_flush_rx(YukonState *s)
{
    if (yk_can_receive(qemu_get_queue(s->nic))) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void yk_set_link_status(NetClientState *nc)
{
    YukonState *s = qemu_get_nic_opaque(nc);

    if (nc->link_down) {
        yk_update_link(s);
    } else {
        yk_phy_restart_an(s);
    }
}

/* ---------------------------------------------------------------------- */
/* Registers */

static void yk_pref_ctrl(YukonState *s, hwaddr pref, uint32_t v)
{
    bool rx = pref == PREF_R1;
    uint32_t keep = yk_r32(s, pref + PREF_CTRL) & PREF_OP_ON;

    if (v & PREF_RST_SET) {
        keep = 0;
        if (rx) {
            s->rx_get = 0;
            s->rx_hiaddr = 0;
        } else {
            s->tx_get = 0;
            s->tx_hiaddr = 0;
            s->tx_report = 0;
            s->tx_len = 0;
        }
        yk_w16(s, pref + PREF_GET_IDX, 0);
        yk_w16(s, pref + PREF_PUT_IDX, 0);
    }
    if (v & PREF_OP_OFF) {
        keep = 0;
    }
    if (v & PREF_OP_ON) {
        keep = PREF_OP_ON;
    }
    yk_w32(s, pref + PREF_CTRL, keep);
}

static void yk_chip_reset(YukonState *s);

static void yk_reg_write(YukonState *s, hwaddr a, uint32_t val, uint32_t mask)
{
    uint32_t old = yk_r32(s, a);
    uint32_t v = (old & ~mask) | (val & mask);

    if (a >= Y2_CFG_SPC && a < Y2_CFG_SPC_END) {
        PCIDevice *d = PCI_DEVICE(s);
        int i;
        for (i = 0; i < 4; i++) {
            if (mask & (0xffu << (i * 8))) {
                uint32_t off = a - Y2_CFG_SPC + i;
                if (off < PCI_CONFIG_SPACE_SIZE || pci_is_express(d)) {
                    pci_default_write_config(d, off, (val >> (i * 8)) & 0xff, 1);
                }
            }
        }
        return;
    }

    if (a >= BASE_GMAC_1 && a < BASE_GMAC_1 + 0x400) {
        int r = a - BASE_GMAC_1;
        if (r >= GM_MIB_CNT_BASE && r <= GM_MIB_CNT_END) {
            return;
        }
        switch (r) {
        case GM_GP_STAT:
            return;
        case GM_SMI_CTRL:
            if (mask & 0xffff) {
                yk_smi(s, v);
            }
            return;
        case GM_RX_CTRL:
        case GM_GP_CTRL:
            yk_w32(s, a, v);
            yk_flush_rx(s);
            return;
        default:
            yk_w32(s, a, v);
            return;
        }
    }

    switch (a) {
    case B0_CTST & ~3: {
        uint32_t c = val & mask;
        if (c & CS_RST_SET) {
            yk_chip_reset(s);
        }
        if (c & CS_CL_SW_IRQ) {
            s->isr &= ~Y2_IS_IRQ_SW;
        }
        if (c & CS_ST_SW_IRQ) {
            s->isr |= Y2_IS_IRQ_SW;
        }
        /* byte 3 is B0_POWER_CTRL: plain storage */
        s->regs[0x07] = (mask & 0xff000000) ? val >> 24 : s->regs[0x07];
        yk_update_irq(s);
        return;
    }
    case B0_ISRC:
    case B0_HWE_ISRC:
    case B0_SP_ISRC:
    case B0_Y2_SP_ISRC2:
    case B0_Y2_SP_ISRC3:
    case B0_Y2_SP_EISR:
    case B0_Y2_SP_LISR:
        return;
    case B0_IMSK:
        yk_w32(s, a, v);
        yk_update_irq(s);
        return;
    case B0_Y2_SP_ICR:
        if (val & mask & 2) {
            s->irq_masked = false;
            yk_update_irq(s);
        }
        return;
    case B2_MAC_CFG & ~3: /* PMD type, MAC config, chip id: read-only */
        s->regs[B2_CONN_TYP] = (mask & 0xff) ? val : s->regs[B2_CONN_TYP];
        return;
    case B2_E_0:
        /* only the clock gate byte is writable */
        if (mask & 0xff00) {
            s->regs[B2_Y2_CLK_GATE] = val >> 8;
        }
        return;
    case STAT_CTRL:
        yk_stat_ctrl(s, val & mask);
        return;
    case STAT_PUT_IDX:
    case STAT_TXA1_RIDX:
        return;
    case STAT_ISR_TIMER_CTRL:
    case STAT_TX_TIMER_CTRL:
    case STAT_LEV_TIMER_CTRL: {
        uint8_t c = val & mask & 0xff;
        uint8_t st = s->regs[a] & TIM_START;
        if (c & TIM_STOP) {
            st = 0;
        }
        if (c & TIM_START) {
            st = TIM_START;
        }
        s->regs[a] = st;
        if (a == STAT_ISR_TIMER_CTRL && !st && s->st_irq_pending) {
            timer_del(s->st_timer);
            yk_st_fire(s);
        }
        return;
    }
    case PREF_R1 + PREF_CTRL:
    case PREF_XA1 + PREF_CTRL:
        yk_pref_ctrl(s, a, val & mask);
        if (a == PREF_R1) {
            yk_flush_rx(s);
        } else {
            yk_tx_process(s);
        }
        return;
    case PREF_R1 + PREF_GET_IDX:
    case PREF_XA1 + PREF_GET_IDX:
        return;
    case PREF_R1 + PREF_PUT_IDX:
        yk_w32(s, a, v & 0xffff);
        yk_flush_rx(s);
        return;
    case PREF_XA1 + PREF_PUT_IDX:
        yk_w32(s, a, v & 0xffff);
        yk_tx_process(s);
        return;
    case Q_R1 + Q_CSR:
    case Q_XA1 + Q_CSR: {
        uint32_t c = val & mask;
        uint32_t st = old & (BMU_ENA_RX_CHKSUM | BMU_OP_ON);
        if (c & BMU_RST_SET) {
            st = 0;
        }
        if (c & BMU_OP_OFF) {
            st &= ~BMU_OP_ON;
        }
        if (c & BMU_OP_ON) {
            st |= BMU_OP_ON;
        }
        if (a == Q_R1 + Q_CSR) {
            if (c & BMU_ENA_RX_CHKSUM) {
                st |= BMU_ENA_RX_CHKSUM;
            }
            if (c & BMU_DIS_RX_CHKSUM) {
                st &= ~BMU_ENA_RX_CHKSUM;
            }
            s->rx_csum = st & BMU_ENA_RX_CHKSUM;
        }
        yk_w32(s, a, st);
        return;
    }
    case GMAC_CTRL: {
        uint32_t c = val & mask;
        uint32_t st = v & ~(GMC_RST_SET | GMC_RST_CLR);
        if (c & GMC_RST_SET) {
            st |= GMC_RST_SET;
        } else if (!(c & GMC_RST_CLR)) {
            st |= old & GMC_RST_SET;
        }
        yk_w32(s, a, st);
        yk_flush_rx(s);
        return;
    }
    case GPHY_CTRL: {
        uint32_t c = val & mask;
        uint32_t st = v & ~(GPC_RST_SET | GPC_RST_CLR);
        if (c & GPC_RST_SET) {
            st |= GPC_RST_SET;
            s->phy_reset_held = true;
            yk_phy_reset(s);
            yk_update_link(s);
        } else if (c & GPC_RST_CLR) {
            if (s->phy_reset_held) {
                s->phy_reset_held = false;
                yk_phy_restart_an(s);
            }
        } else {
            st |= old & GPC_RST_SET;
        }
        yk_w32(s, a, st);
        return;
    }
    case RX_GMF_CTRL_T:
        if ((val & mask) & RX_VLAN_STRIP_ON) {
            s->rx_vlan_strip = true;
        }
        if ((val & mask) & RX_VLAN_STRIP_OFF) {
            s->rx_vlan_strip = false;
        }
        yk_w32(s, a, v);
        return;
    case GMAC_IRQ_SRC:
        return;
    case GMAC_IRQ_MSK:
        yk_w32(s, a, v);
        yk_update_irq(s);
        return;
    default:
        yk_w32(s, a, v);
        return;
    }
}

static uint32_t yk_reg_read(YukonState *s, hwaddr a, uint32_t mask)
{
    if (a >= Y2_CFG_SPC && a < Y2_CFG_SPC_END) {
        PCIDevice *d = PCI_DEVICE(s);
        uint32_t off = a - Y2_CFG_SPC;
        if (off + 4 <= pci_config_size(d)) {
            return pci_default_read_config(d, off, 4);
        }
        return 0;
    }
    if (a >= BASE_GMAC_1 + GM_MIB_CNT_BASE &&
        a <= BASE_GMAC_1 + GM_MIB_CNT_END + 4) {
        int r = a - BASE_GMAC_1 - GM_MIB_CNT_BASE;
        int slot = r / 8;
        uint32_t v = (r & 4) ? s->mib[slot] >> 16 : s->mib[slot] & 0xffff;
        if (gm_r(s, GM_PHY_ADDR) & GM_PAR_MIB_CLR) {
            s->mib[slot] = 0;
        }
        return v;
    }
    switch (a) {
    case B0_ISRC:
        return yk_isr(s);
    case B0_SP_ISRC:
    case B0_Y2_SP_ISRC3:
        return yk_isr(s) & yk_r32(s, B0_IMSK);
    case B0_Y2_SP_ISRC2:
    case B0_Y2_SP_EISR: {
        uint32_t v = yk_isr(s) & yk_r32(s, B0_IMSK);
        s->irq_masked = true;
        s->st_posted = 0;
        yk_update_irq(s);
        return v;
    }
    case B0_Y2_SP_LISR: {
        uint32_t v = yk_isr(s) & yk_r32(s, B0_IMSK);
        s->irq_masked = false;
        yk_update_irq(s);
        return v;
    }
    case B0_HWE_ISRC:
        return 0;
    case GMAC_IRQ_SRC: {
        uint32_t v = yk_r32(s, a);
        if (mask & 0xff) {
            s->regs[GMAC_IRQ_SRC] = 0;
            yk_update_irq(s);
        }
        return v;
    }
    case Q_R1 + Q_CSR:
    case Q_XA1 + Q_CSR:
        return yk_r32(s, a) | BMU_IDLE;
    case STAT_PUT_IDX:
        s->st_posted = 0;
        return yk_r32(s, a);
    default:
        return yk_r32(s, a);
    }
}

static uint64_t yk_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    YukonState *s = opaque;
    hwaddr a = addr & ~3;
    int shift = (addr & 3) * 8;
    uint32_t mask = (size == 4 ? 0xffffffffu : ((1u << (size * 8)) - 1)) << shift;
    uint64_t val;

    if (addr + size > YK_MMIO_SIZE || shift + size * 8 > 32) {
        return 0;
    }
    val = (yk_reg_read(s, a, mask) & mask) >> shift;
    trace_yukon_read(addr, size, val);
    return val;
}

static void yk_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    YukonState *s = opaque;
    hwaddr a = addr & ~3;
    int shift = (addr & 3) * 8;
    uint32_t mask = (size == 4 ? 0xffffffffu : ((1u << (size * 8)) - 1)) << shift;

    trace_yukon_write(addr, size, val);
    if (addr + size > YK_MMIO_SIZE || shift + size * 8 > 32) {
        return;
    }
    yk_reg_write(s, a, (uint32_t)val << shift, mask);
}

static const MemoryRegionOps yk_mmio_ops = {
    .read = yk_mmio_read,
    .write = yk_mmio_write,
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

/* The chip's register state after a software reset (EEPROM reloaded). */
static void yk_chip_reset(YukonState *s)
{
    const uint8_t *mac = s->conf.macaddr.a;

    memset(s->regs, 0, sizeof(s->regs));
    memcpy(s->regs + B2_MAC_1, mac, ETH_ALEN);
    memcpy(s->regs + B2_MAC_2, mac, ETH_ALEN);
    memcpy(s->regs + B2_MAC_3, mac, ETH_ALEN);
    s->regs[B2_MAC_3 + 5] ^= 0x01;
    s->regs[B2_CONN_TYP] = 0;
    s->regs[B2_PMD_TYP] = 'T';
    /* revision in bits 7:4, bit 0 = single MAC */
    s->regs[B2_MAC_CFG] = (s->chip->chip_rev << 4) | 0x01;
    s->regs[B2_CHIP_ID] = s->chip->chip_id;
    s->regs[B2_E_0] = s->chip->ram_kb4;
    s->regs[B2_Y2_HW_RES] = 0x01;   /* one link */
    yk_w32(s, B0_CTST & ~3, (Y2_VMAIN_AVAIL | CS_BUS_CLOCK) |
           ((uint32_t)CS_RST_CLR | CS_MRST_CLR));
    yk_w32(s, GMAC_CTRL, GMC_RST_SET);
    yk_w32(s, GPHY_CTRL, 0);

    s->isr = 0;
    s->irq_masked = false;
    s->st_on = false;
    s->st_put = 0;
    s->st_posted = 0;
    s->st_irq_pending = false;
    timer_del(s->st_timer);
    s->rx_get = s->tx_get = s->tx_report = 0;
    s->rx_hiaddr = s->tx_hiaddr = 0;
    s->rx_csum = false;
    s->rx_csum_start = 0;
    s->tx_len = 0;
    s->tx_drop = false;
    s->tx_csum_start = s->tx_csum_write = 0;
    s->tx_vlan = 0;
    s->tx_mss = 0;
    s->tx_lrglen = false;
    s->rx_vlan_strip = false;
    memset(s->mib, 0, sizeof(s->mib));
    yk_update_irq(s);
}

static void yk_reset_hold(Object *obj, ResetType type)
{
    YukonState *s = YUKON(obj);

    yk_chip_reset(s);
    s->phy_reset_held = false;
    yk_phy_reset(s);
    yk_phy_restart_an(s);
    s->irq_level = false;
    pci_set_irq(PCI_DEVICE(s), 0);
}

static void yk_write_config(PCIDevice *d, uint32_t addr, uint32_t val, int len)
{
    YukonState *s = YUKON(d);

    pci_default_write_config(d, addr, val, len);
    if (range_covers_byte(addr, len, PCI_COMMAND) &&
        (d->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        yk_flush_rx(s);
    }
}

static NetClientInfo net_yukon_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = yk_can_receive,
    .receive = yk_receive,
    .link_status_changed = yk_set_link_status,
};

static void yk_realize(PCIDevice *d, Error **errp)
{
    YukonState *s = YUKON(d);
    DeviceState *dev = DEVICE(d);
    PCIDeviceClass *k = PCI_DEVICE_GET_CLASS(d);
    int i;

    s->chip = NULL;
    for (i = 0; i < ARRAY_SIZE(yukon_chips); i++) {
        if (yukon_chips[i].device_id == s->device_id) {
            s->chip = &yukon_chips[i];
        }
    }
    if (!s->chip) {
        error_setg(errp, "yukon: unsupported device-id 0x%04x "
                   "(0x4380 88E8057, 0x4354 88E8040, 0x4364 88E8056)",
                   s->device_id);
        return;
    }
    (void)k;
    pci_set_word(d->config + PCI_DEVICE_ID, s->device_id);

    d->config_write = yk_write_config;
    d->config[PCI_INTERRUPT_PIN] = 1;
    d->config[PCI_CACHE_LINE_SIZE] = 0x10;

    /*
     * Chip registers in config space (PCI_DEV_REG1/2 at 0x40, REG3-5 and
     * CFG_REG_0/1 at 0x80-0x97, PSM at 0x98): plain writable storage, so
     * the capabilities sit around them as on the real chip.
     */
    memset(d->wmask + 0x40, 0xff, 8);
    memset(d->wmask + 0x80, 0xff, 0x20);

    memory_region_init_io(&s->mmio, OBJECT(s), &yk_mmio_ops, s,
                          "yukon-mmio", YK_MMIO_SIZE);
    memory_region_init_io(&s->io, OBJECT(s), &yk_mmio_ops, s,
                          "yukon-io", YK_IO_SIZE);
    pci_register_bar(d, 0, PCI_BASE_ADDRESS_SPACE_MEMORY |
                     PCI_BASE_ADDRESS_MEM_TYPE_64, &s->mmio);
    pci_register_bar(d, 2, PCI_BASE_ADDRESS_SPACE_IO, &s->io);

    if (pci_pm_init(d, 0x48, errp) < 0) {
        return;
    }
    if (msi_init(d, 0x5c, 1, true, false, errp) < 0) {
        return;
    }
    if (pci_is_express(d)) {
        if (pcie_endpoint_cap_v1_init(d, 0xe0) < 0) {
            error_setg(errp, "yukon: cannot add the PCIe capability");
            return;
        }
        if (pcie_aer_init(d, PCI_ERR_VER, 0x100, PCI_ERR_SIZEOF, errp) < 0) {
            return;
        }
    }

    qemu_macaddr_default_if_unset(&s->conf.macaddr);

    s->txbuf = g_malloc(YK_TXBUF_SIZE);
    s->rxbuf = g_malloc(YK_MAX_FRAME + 8);
    s->an_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, yk_an_done, s);
    s->st_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, yk_st_timer, s);

    s->nic = qemu_new_nic(&net_yukon_info, &s->conf,
                          object_get_typename(OBJECT(d)), dev->id,
                          &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static void yk_exit(PCIDevice *d)
{
    YukonState *s = YUKON(d);

    timer_free(s->an_timer);
    timer_free(s->st_timer);
    g_free(s->txbuf);
    g_free(s->rxbuf);
    qemu_del_nic(s->nic);
    msi_uninit(d);
    if (pci_is_express(d)) {
        pcie_aer_exit(d);
        pcie_cap_exit(d);
    }
}

static void yk_instance_init(Object *obj)
{
    YukonState *s = YUKON(obj);

    device_add_bootindex_property(obj, &s->conf.bootindex,
                                  "bootindex", "/ethernet-phy@0",
                                  DEVICE(obj));
}

static const VMStateDescription vmstate_yukon = {
    .name = "yukon",
    .unmigratable = 1,
};

static const Property yk_properties[] = {
    DEFINE_NIC_PROPERTIES(YukonState, conf),
    DEFINE_PROP_UINT16("device-id", YukonState, device_id, 0x4380),
};

static void yk_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = yk_realize;
    k->exit = yk_exit;
    k->vendor_id = PCI_VENDOR_ID_MARVELL;
    k->device_id = 0x4380;
    k->revision = 0x10;
    k->subsystem_vendor_id = PCI_VENDOR_ID_MARVELL;
    k->subsystem_id = 0x4380;
    k->class_id = PCI_CLASS_NETWORK_ETHERNET;
    rc->phases.hold = yk_reset_hold;
    dc->desc = "Marvell Yukon-2 88E8057/88E8040/88E8056 PCIe Gigabit Ethernet";
    dc->vmsd = &vmstate_yukon;
    device_class_set_props(dc, yk_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo yukon_info = {
    .name          = TYPE_YUKON,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(YukonState),
    .class_init    = yk_class_init,
    .instance_init = yk_instance_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { },
    },
};

static void yukon_register_types(void)
{
    type_register_static(&yukon_info);
}

type_init(yukon_register_types)
