/*
 * QEMU Intel X550 / X540 / 82599 10 Gigabit Ethernet controller (ixgbe family)
 *
 * Models the X550-T (8086:1563, internal 10GBASE-T PHY) by default; the
 * "device-id" property selects another member of the family: the X540-T2
 * (8086:1528), or the 82599 of the X520 cards: 8086:10fb (SFP+, X520-DA/SR),
 * 1557 and 154d (other SFP+ parts), 151c (10GBASE-T through an external
 * TN1010 PHY) and 10fc (XAUI to an external copper PHY).  The "x520" type is
 * this device with device-id 0x10fb.  Written from Intel's public
 * 82599/X540/X550 datasheets, SFF-8472, and from what Linux ixgbe and OpenBSD
 * ix(4) do with the hardware.  The advanced descriptor handling follows QEMU's
 * igb model (hw/net/igb_core.c: Copyright (c) 2020-2023 Red Hat, Inc.,
 * Copyright (c) 2015 Ravello Systems LTD, developed by Daynix Computing LTD),
 * which the 82599 family shares with the 82576; the register map, interrupt
 * block, NVM, firmware host interface, PHYs and SFP+ cage are this file's own.
 *
 * Modelled: BAR0 registers, MSI-X (64 vectors, BAR4), MSI, INTx; reset;
 * the SWSM/SW_FW_SYNC semaphores; the NVM shadow RAM read through the
 * firmware host interface (X550) or EERD (X540, 82599) with a valid checksum;
 * a clause-45 MDIO PHY that autonegotiates 10G/5G/2.5G/1G/100M; on the 82599
 * SFP+ parts, a module cage (an SFF-8472 EEPROM on the bit-banged I2C bus of
 * I2CCTL, presence on SDP2, TX_DISABLE on SDP3) whose link follows AUTOC; up
 * to 64 RX and TX queues with advanced (and legacy) descriptors; RSS; unicast,
 * multicast and VLAN filters; VLAN strip/insert; RX checksum status; TX
 * checksum offload and TSO (in software through net_tx_pkt); per-vector
 * interrupt moderation (EITR); the statistics registers the drivers read.
 *
 * Not modelled: SR-IOV/VMDq pools, DCB, flow director, RSC (packets are
 * never coalesced), header split, IPsec, FCoE, PTP, flow control frames,
 * backplane (KX/KX4/KR) links, SFP+ hot plug, NVM writes, Wake-on-LAN.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/iov.h"
#include "qemu/module.h"
#include "qemu/range.h"
#include "net/net.h"
#include "net/eth.h"
#include "hw/pci/pci.h"
#include "hw/pci/pcie.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/bitbang_i2c.h"
#include "hw/i2c/smbus_eeprom.h"
#include "hw/core/qdev-properties.h"
#include "system/system.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qom/object.h"

#include "net_tx_pkt.h"
#include "net_rx_pkt.h"
#include "trace.h"

#define TYPE_X550 "x550"
#define TYPE_X520 "x520"
OBJECT_DECLARE_SIMPLE_TYPE(X550State, X550)

#define X550_DEV_ID_X550T      0x1563
#define X550_DEV_ID_X540T      0x1528
#define X550_DEV_ID_X540T1     0x1560
#define X550_DEV_ID_X550T1     0x15d1
#define X550_DEV_ID_82599_SFP  0x10fb   /* X520-DA2, X520-SR2 */
#define X550_DEV_ID_82599EN_SFP 0x1557  /* X520-DA1, single port */
#define X550_DEV_ID_82599_SF2  0x154d
#define X550_DEV_ID_82599_T3   0x151c   /* X520-T2: TN1010 PHY */
#define X550_DEV_ID_82599_XAUI 0x10fc

#define X550_MMIO_SIZE         (128 * KiB)
#define X550_MSIX_SIZE         (16 * KiB)
#define X550_MMIO_IDX          0
#define X550_MSIX_IDX          4
#define X550_MSIX_VECTORS      64
#define X550_NUM_QUEUES        64
#define X550_NVM_WORDS         0x800
#define X550_MAX_TX_FRAGS      64
#define X550_MAX_RX_FRAME      16384

/* Registers (byte offsets), as named in the datasheets */
#define CTRL        0x00000
#define STATUS      0x00008
#define CTRL_EXT    0x00018
#define ESDP        0x00020
#define I2CCTL      0x00028     /* 82599: bit-banged I2C to the SFP+ cage */
#define LEDCTL      0x00200
#define EICR        0x00800
#define EICS        0x00808
#define EIAC        0x00810
#define EITR_LO     0x00820     /* EITR(0..23) */
#define EIMS        0x00880
#define EIMC        0x00888
#define EIAM        0x00890
#define GPIE        0x00898
#define IVAR0       0x00900     /* IVAR(0..63) */
#define IVAR_MISC   0x00A00
#define EICS_EX0    0x00A90
#define EIMS_EX0    0x00AA0
#define EIMC_EX0    0x00AB0
#define EIAM_EX0    0x00AD0
#define RXQ_BASE    0x01000     /* RDBAL(n) = 0x1000 + 0x40 n, n < 64 */
#define SRRCTL_ALT  0x02100     /* SRRCTL(0..15) alias */
#define RDRXCTL     0x02F00
#define RXCTRL      0x03000
#define RXPBSIZE0   0x03C00
#define HLREG0      0x04240
#define MSCA        0x0425C
#define MSRWD       0x04260
#define MAXFRS      0x04268
#define AUTOC       0x042A0     /* 82599 */
#define LINKS       0x042A4
#define AUTOC2      0x042A8     /* 82599 */
#define ANLP1       0x042B0     /* 82599 */
#define DMATXCTL    0x04A80
#define RXCSUM      0x05000
#define FCTRL       0x05080
#define VLNCTRL     0x05088
#define MCSTCTRL    0x05090
#define MTA0        0x05200     /* MTA(0..127) */
#define TXQ_BASE    0x06000     /* TDBAL(n) = 0x6000 + 0x40 n, n < 128 */
#define QPTC0       0x08680
#define QBTC_L0     0x08700
#define SECTXSTAT   0x08804
#define SECRXSTAT   0x08D04
#define VFTA0       0x0A000
#define RAL0        0x0A200     /* RAL(n) = 0xA200 + 8 n, RAH = RAL + 4 */
#define RAL_ALT     0x05400     /* RAL/RAH(0..15) alias */
#define RETA0       0x0EB00     /* RETA(0..31) */
#define RSSRK0      0x0EB80     /* RSSRK(0..9) */
#define MRQC        0x0EC80
#define ERETA0      0x0EE80     /* ERETA(0..95), X550 */
#define EEC         0x10010
#define EERD        0x10014
#define SWSM        0x10140
#define FWSM        0x10148
#define SWFW_SYNC   0x10160
#define EITR_HI     0x12300     /* EITR(24..127) */
#define CORECTL     0x14F00     /* 82599: analog core, from the NVM SFP lists */
#define FLEX_MNG    0x15800
#define FLEX_MNG_END 0x15EFC
#define HICR        0x15F00

/* Statistics */
#define MPC0        0x03FA0
#define RNBC0       0x03FC0
#define PRC64       0x0405C
#define GPRC        0x04074
#define BPRC        0x04078
#define MPRC        0x0407C
#define GPTC        0x04080
#define GORCL       0x04088
#define GOTCL       0x04090
#define RUC         0x040A4
#define ROC         0x040AC
#define TORL        0x040C0
#define TPR         0x040D0
#define TPT         0x040D4
#define PTC64       0x040D8
#define MPTC        0x040F0
#define BPTC        0x040F4

/* Per-queue register offsets inside the 0x40-byte block */
#define Q_BAL       0x00
#define Q_BAH       0x04
#define Q_LEN       0x08
#define Q_H         0x10
#define Q_SRRCTL    0x14
#define Q_T         0x18
#define Q_DCTL      0x28
#define Q_WBAL      0x38
#define Q_WBAH      0x3C

#define CTRL_GIO_DIS        BIT(2)
#define CTRL_LNK_RST        BIT(3)
#define CTRL_RST            BIT(26)
#define STATUS_GIO          BIT(19)

#define EICR_RTX_QUEUE      0x0000FFFFu
#define EICR_LSC            BIT(20)

#define GPIE_MSIX_MODE      BIT(4)
#define GPIE_EIAME          BIT(30)

#define IVAR_ALLOC_VAL      0x80

#define RXCTRL_RXEN         BIT(0)
#define DMATXCTL_TE         BIT(0)
#define XDCTL_ENABLE        BIT(25)
#define RXDCTL_VME          BIT(30)
#define RDRXCTL_DMAIDONE    BIT(3)

#define HLREG0_RXCRCSTRP    BIT(1)
#define HLREG0_LPBK         BIT(15)

#define FCTRL_MPE           BIT(8)
#define FCTRL_UPE           BIT(9)
#define FCTRL_BAM           BIT(10)
#define VLNCTRL_VFE         BIT(30)
#define MCSTCTRL_MFE        BIT(2)
#define RAH_AV              BIT(31)

#define SRRCTL_BSIZEPKT_MASK 0x1f
#define SRRCTL_DESCTYPE(x)  (((x) >> 25) & 7)
#define SRRCTL_DESCTYPE_LEGACY 0

#define EEC_SK              BIT(0)
#define EEC_CS              BIT(1)      /* high: SPI EEPROM deselected */
#define EEC_DI              BIT(2)
#define EEC_DO              BIT(3)
#define EEC_REQ             BIT(6)
#define EEC_GNT             BIT(7)
#define EEC_PRES            BIT(8)
#define EEC_ARD             BIT(9)
#define EEC_ADDR_SIZE       BIT(10)     /* 16-bit SPI addresses */
#define EEC_SIZE_SHIFT      11
#define EEC_RO              (EEC_PRES | EEC_ARD | EEC_ADDR_SIZE | (0xf << EEC_SIZE_SHIFT))

#define SPI_READ            0x03
#define SPI_RDSR            0x05
#define EERD_START          BIT(0)
#define EERD_DONE           BIT(1)
#define SWSM_SMBI           BIT(0)
#define HICR_EN             BIT(0)
#define HICR_C              BIT(1)
#define HICR_SV             BIT(2)

#define MSCA_ADDR_MASK      0xffff
#define MSCA_DEV(x)         (((x) >> 16) & 0x1f)
#define MSCA_PHYADDR(x)     (((x) >> 21) & 0x1f)
#define MSCA_OP(x)          (((x) >> 26) & 3)
#define MSCA_MDI_CMD        BIT(30)

#define ESDP_SDP1           BIT(1)
#define ESDP_SDP2           BIT(2)      /* 82599 SFP+: module present */
#define ESDP_SDP3           BIT(3)      /* 82599 SFP+: TX_DISABLE (laser off) */
#define ESDP_SDP3_DIR       BIT(11)
#define ESDP_DIR_SHIFT      8

#define I2C_CLK_IN          BIT(0)
#define I2C_CLK_OUT         BIT(1)
#define I2C_DATA_IN         BIT(2)
#define I2C_DATA_OUT        BIT(3)

#define AUTOC_AN_RESTART    BIT(12)
#define AUTOC_LMS(x)        (((x) >> 13) & 7)
#define AUTOC_LMS_1G_NO_AN  0
#define AUTOC_LMS_10G_NO_AN 1
#define AUTOC_LMS_1G_AN     2
#define AUTOC_LMS_10G_SERIAL 3
#define AUTOC_PAUSE         (3u << 28)
#define AUTOC2_10G_SFI      (2u << 16)
#define ANLP1_AN_STATE      (1u << 16)  /* AN arbitration left state 0 */

#define LINKS_UP            BIT(30)
#define LINKS_SPEED_10G     0x30000000u
#define LINKS_SPEED_1G      0x20000000u
#define LINKS_SPEED_100     0x10000000u
#define LINKS_SPEED_NON_STD BIT(27)

/* MRQC */
#define MRQC_MRQE_MASK      0xf
#define MRQC_RSS_IPV4_TCP   BIT(16)
#define MRQC_RSS_IPV4       BIT(17)
#define MRQC_RSS_IPV6_EX_TCP BIT(18)
#define MRQC_RSS_IPV6_EX    BIT(19)
#define MRQC_RSS_IPV6       BIT(20)
#define MRQC_RSS_IPV6_TCP   BIT(21)
#define MRQC_RSS_IPV4_UDP   BIT(22)
#define MRQC_RSS_IPV6_UDP   BIT(23)

/* Advanced TX descriptor */
#define TXD_CMD_EOP         BIT(24)
#define TXD_CMD_RS          BIT(27)
#define TXD_CMD_DEXT        BIT(29)
#define TXD_CMD_VLE         BIT(30)
#define TXD_CMD_TSE         BIT(31)
#define TXD_DTYP_MASK       0x00F00000u
#define TXD_DTYP_CTXT       0x00200000u
#define TXD_DTYP_DATA       0x00300000u
#define TXD_POPTS_IXSM      BIT(8)
#define TXD_POPTS_TXSM      BIT(9)
#define TXD_STAT_DD         BIT(0)
#define TXCTX_L4T_SCTP      (2u << 11)

/* Advanced RX descriptor write-back */
#define RXD_STAT_DD         BIT(0)
#define RXD_STAT_EOP        BIT(1)
#define RXD_STAT_VP         BIT(3)
#define RXD_STAT_UDPCS      BIT(4)
#define RXD_STAT_L4CS       BIT(5)
#define RXD_STAT_IPCS       BIT(6)
#define RXD_STAT_PIF        BIT(7)
#define RXD_ERR_TCPE        BIT(30)
#define RXD_ERR_IPE         BIT(31)
#define RXD_PKT_IPV4        0x10
#define RXD_PKT_IPV6        0x40
#define RXD_PKT_TCP         0x100
#define RXD_PKT_UDP         0x200
#define RXD_PKT_SCTP        0x400

/* NVM words */
#define NVM_CHECKSUM_WORD   0x3f
#define NVM_SUM             0xBABA

/* Firmware host interface commands */
#define FW_READ_SHADOW_RAM_CMD  0x31
#define FW_DISABLE_RXEN_CMD     0xDE
#define FW_RESP_SUCCESS         0x01
#define FW_NVM_DATA_OFFSET      12  /* bytes */

/* PHY (clause 45) */
#define PHY_ADDR            0
#define MDIO_DEV_PMA        1
#define MDIO_DEV_PCS        3
#define MDIO_DEV_PHYXS      4
#define MDIO_DEV_AN         7
#define MDIO_DEV_VS1        0x1e
#define AN_CTRL_RESTART     BIT(9)
#define AN_CTRL_ENABLE      BIT(12)
#define AN_ADV_100FD        BIT(8)
#define AN_ADV_100HD        BIT(7)
#define AN_10GCTL_10G       BIT(12)
#define AN_VP1_1G           BIT(15)
#define AN_VP1_5G           BIT(11)
#define AN_VP1_2_5G         BIT(10)
#define VS1_LOW_POWER       BIT(11)
#define AN_XNP_TX           0x17        /* TN1010: 1G advertisement */
#define AN_XNP_1G           BIT(14)
#define TN_VS1_LINK         BIT(3)
#define TN_VS1_1G           BIT(4)
#define PHYXS_RESET         BIT(15)

#define X550_AUTONEG_NS     (300 * SCALE_MS)
#define X550_SFI_LINK_NS    (30 * SCALE_MS)   /* SFI has no autonegotiation */
#define X550_PHY_REGS       32

/* NVM layout of the 82599 parts (word addresses) */
#define NVM_FW_PTR          0x0f
#define NVM_PHY_INIT_PTR    0x2b
#define NVM_82599_FW_BLOCK  0x200
#define NVM_82599_PTP_BLOCK 0x210
#define NVM_82599_SFP_LIST  0x220
#define NVM_82599_SFP_SEQ   0x240

/* ixgbe_sfp_type values the NVM SFP init list is keyed on */
#define SFP_ID_DA_CORE0     3
#define SFP_ID_DA_CORE1     4
#define SFP_ID_SRLR_CORE0   5
#define SFP_ID_SRLR_CORE1   6

#define SFF_SIZE            256

typedef enum X550Mac {
    X550_MAC_X550,
    X550_MAC_X540,
    X550_MAC_82599,
} X550Mac;

typedef enum X550PhyKind {
    X550_PHY_NONE,      /* 82599 SFP+: no MDIO PHY, the module is on I2C */
    X550_PHY_AQ,        /* X540/X550 internal 10GBASE-T PHY */
    X550_PHY_TN,        /* 82599 T3 LOM: external TN1010 */
    X550_PHY_EXT,       /* 82599 XAUI LOM: external PHY the drivers do not know */
} X550PhyKind;

typedef enum X550Sfp {
    X550_SFP_NONE,
    X550_SFP_SR,        /* dual-rate 10GBASE-SR / 1000BASE-SX optic */
    X550_SFP_DA,        /* passive direct-attach copper cable, 10G only */
} X550Sfp;

typedef enum X550SpiState {
    X550_SPI_OPCODE,
    X550_SPI_ADDR,
    X550_SPI_DATA,
    X550_SPI_STATUS,
    X550_SPI_IGNORE,
} X550SpiState;

typedef struct X550PhyReg {
    uint8_t dev;
    uint16_t reg;
    uint16_t val;
} X550PhyReg;

typedef struct X550TxCtx {
    uint32_t vlan_macip_lens;
    uint32_t seqnum_seed;
    uint32_t type_tucmd_mlhl;
    uint32_t mss_l4len_idx;
} X550TxCtx;

typedef struct X550Tx {
    struct NetTxPkt *pkt;
    X550TxCtx ctx[2];
    uint32_t first_cmd;
    uint32_t first_olinfo;
    bool first;
    bool skip;
} X550Tx;

typedef struct X550Vector {
    struct X550State *s;
    QEMUTimer *timer;
    int idx;
    bool armed;
    bool pending;
} X550Vector;

struct X550State {
    PCIDevice parent_obj;
    NICState *nic;
    NICConf conf;
    MemoryRegion mmio;
    MemoryRegion msix;

    uint32_t mac[X550_MMIO_SIZE / 4];
    uint16_t nvm[X550_NVM_WORDS];

    /* 82599: the NVM's SPI side, bit-banged through EEC */
    X550SpiState spi_state;
    uint32_t spi_shift;
    int spi_bits;
    uint32_t spi_addr;          /* byte address */
    bool spi_do;

    /* Interrupts: per-vector causes and masks, then the "other" causes */
    uint64_t vcause;
    uint64_t vmask;
    uint64_t viam;
    uint32_t ocause;
    uint32_t omask;
    uint32_t oiam;
    uint32_t osignalled;
    bool intx_level;
    X550Vector vec[X550_MSIX_VECTORS];

    /* PHY */
    uint32_t mdio_addr;
    uint8_t mdio_dev;
    X550PhyReg phy[X550_PHY_REGS];
    int nphy;
    QEMUTimer *autoneg_timer;
    bool link_up;
    uint32_t link_speed;        /* Mb/s */

    X550Tx tx[X550_NUM_QUEUES];
    struct NetRxPkt *rx_pkt;

    /* Chip variant, from device_id */
    X550Mac mac_type;
    X550PhyKind phy_kind;
    X550Sfp sfp;

    /* 82599 SFP+ cage: bit-banged I2C to the module's SFF-8472 EEPROMs */
    I2CBus *i2c;
    bitbang_i2c_interface bbi2c;
    bool i2c_sda;               /* SDA as the bus drives it */
    uint8_t sff_a0[SFF_SIZE];   /* serial ID, I2C 0xA0 */
    uint8_t sff_a2[SFF_SIZE];   /* diagnostics, I2C 0xA2 */

    /* properties */
    uint16_t device_id;
    uint8_t revision;
    uint32_t max_speed;
    char *sfp_str;
};

static bool x550_is_82599(X550State *s)
{
    return s->mac_type == X550_MAC_82599;
}

/* 82599 SFP+ parts: link through the module cage, not a PHY */
static bool x550_is_sfp(X550State *s)
{
    return x550_is_82599(s) && s->phy_kind == X550_PHY_NONE;
}

#define R(s, off) ((s)->mac[(off) >> 2])

static bool x550_msix_mode(X550State *s)
{
    return (R(s, GPIE) & GPIE_MSIX_MODE) && msix_enabled(PCI_DEVICE(s));
}

/* ---------------------------------------------------------------- IRQs */

static uint32_t x550_eitr_ns(X550State *s, int v)
{
    uint32_t reg = v < 24 ? R(s, EITR_LO + 4 * v) : R(s, EITR_HI + 4 * (v - 24));

    /* Interval in bits 11:3, in 2.048 us units: register value x 256 ns. */
    return (reg & 0xff8) * 256;
}

static void x550_arm_vector(X550State *s, int v)
{
    uint32_t ns = x550_eitr_ns(s, v);

    if (ns) {
        s->vec[v].armed = true;
        timer_mod(s->vec[v].timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
    }
}

static int x550_misc_vector(X550State *s)
{
    uint32_t ent = (R(s, IVAR_MISC) >> 8) & 0xff;

    return (ent & IVAR_ALLOC_VAL) ? (ent & 0x3f) : -1;
}

static void x550_msix_send(X550State *s, int v, bool other)
{
    PCIDevice *d = PCI_DEVICE(s);

    if (s->vec[v].armed) {
        s->vec[v].pending = true;
        return;
    }

    /*
     * Queue causes are cleared when their message goes out (OpenBSD ix(4)
     * never clears them otherwise); other causes only where EIAC says so.
     */
    s->vcause &= ~BIT_ULL(v);
    if (other) {
        s->ocause &= ~(R(s, EIAC) & 0xffff0000u);
        s->osignalled &= s->ocause;
    }
    if (R(s, GPIE) & GPIE_EIAME) {
        s->vmask &= ~(s->viam & BIT_ULL(v));
        if (other) {
            s->omask &= ~s->oiam;
        }
    }
    trace_x550_msix_notify(v);
    msix_notify(d, v);
    x550_arm_vector(s, v);
}

static uint32_t x550_eicr(X550State *s)
{
    return (uint32_t)(s->vcause & EICR_RTX_QUEUE) | s->ocause;
}

static uint32_t x550_eims(X550State *s)
{
    return (uint32_t)(s->vmask & EICR_RTX_QUEUE) | s->omask;
}

static void x550_update_irq(X550State *s)
{
    PCIDevice *d = PCI_DEVICE(s);

    if (x550_msix_mode(s)) {
        uint64_t pend = s->vcause & s->vmask;
        uint32_t opend = s->ocause & s->omask & 0xffff0000u;
        int v;

        while (pend) {
            v = ctz64(pend);
            pend &= ~BIT_ULL(v);
            x550_msix_send(s, v, false);
        }
        if (opend & ~s->osignalled) {
            v = x550_misc_vector(s);
            if (v >= 0) {
                s->osignalled |= opend;
                x550_msix_send(s, v, true);
            }
        }
        if (s->intx_level) {
            s->intx_level = false;
            pci_set_irq(d, 0);
        }
        return;
    }

    bool level = (x550_eicr(s) & x550_eims(s)) != 0;

    if (msi_enabled(d)) {
        if (level && !s->intx_level) {
            if (s->vec[0].armed) {
                s->vec[0].pending = true;
                return;
            }
            trace_x550_msi_notify();
            msi_notify(d, 0);
            x550_arm_vector(s, 0);
        }
        s->intx_level = level;
        return;
    }

    if (level != s->intx_level) {
        trace_x550_intx(level);
        s->intx_level = level;
        pci_set_irq(d, level);
    }
}

static void x550_vector_timer(void *opaque)
{
    X550Vector *vec = opaque;
    X550State *s = vec->s;

    vec->armed = false;
    if (!vec->pending) {
        return;
    }
    vec->pending = false;
    if (x550_msix_mode(s)) {
        /* A deferred misc message goes out if other causes are still set. */
        if (vec->idx == x550_misc_vector(s)) {
            s->osignalled = 0;
        }
    } else {
        /* MSI: re-send if causes are still pending and unmasked. */
        s->intx_level = false;
    }
    x550_update_irq(s);
}

static void x550_raise_vector(X550State *s, int ivar_ent)
{
    if (ivar_ent & IVAR_ALLOC_VAL) {
        /* In MSI-X mode the entry is a vector; otherwise an EICR bit (0-15). */
        int v = ivar_ent & 0x3f;

        if (!x550_msix_mode(s)) {
            v &= 0xf;
        }
        s->vcause |= BIT_ULL(v);
        x550_update_irq(s);
    }
}

static int x550_ivar(X550State *s, int q, bool tx)
{
    uint32_t reg = R(s, IVAR0 + 4 * (q >> 1));
    int shift = 16 * (q & 1) + (tx ? 8 : 0);

    return (reg >> shift) & 0xff;
}

static void x550_raise_other(X550State *s, uint32_t causes)
{
    s->ocause |= causes;
    x550_update_irq(s);
}

/* ---------------------------------------------------------------- NVM */

static void x550_nvm_init(X550State *s)
{
    uint16_t sum = 0;
    int i;

    for (i = 0; i < X550_NVM_WORDS; i++) {
        s->nvm[i] = 0xffff;
    }
    /*
     * Section pointers (words 0x02-0x0f) are 0xffff: no sections, so the
     * checksum covers words 0x00-0x41 only.  0x40-0x41 are 0 so the X540
     * checksum (0x00-0x3e) and the X550 one (0x00-0x41) agree.
     */
    s->nvm[0x00] = 0x0000;          /* control word 1 */
    s->nvm[0x15] = x550_is_82599(s) ? s->device_id : 0x1563;  /* legacy PBA, 0x15-0x16 */
    s->nvm[0x16] = 0x0100;
    s->nvm[0x2c] = 0x0000;          /* device capabilities */
    s->nvm[0x2d] = 0x8000;          /* eTrack ID */
    s->nvm[0x2e] = 0x0001;
    s->nvm[0x40] = 0x0000;
    s->nvm[0x41] = 0x0000;
    if (x550_is_82599(s)) {
        /*
         * Firmware module (outside the checksum): no LESM, and a pass-through
         * patch version above 5, which ixgbe_verify_fw_version_82599 wants
         * on SFP+ parts ("pre-production adapter" otherwise).
         */
        s->nvm[NVM_FW_PTR] = NVM_82599_FW_BLOCK;
        s->nvm[NVM_82599_FW_BLOCK] = 0x0010;
        s->nvm[NVM_82599_FW_BLOCK + 2] = 0xffff;                  /* LESM parameters */
        s->nvm[NVM_82599_FW_BLOCK + 4] = NVM_82599_PTP_BLOCK;
        s->nvm[NVM_82599_PTP_BLOCK + 7] = 0x0006;                 /* patch version */
        /*
         * SFP+ PHY init list (ixgbe_get_sfp_init_sequence_offsets): pairs of
         * module type and the offset of a CORECTL write sequence, ended by
         * 0xffff.  The model's analog core needs no tuning: empty sequences.
         */
        s->nvm[NVM_PHY_INIT_PTR] = NVM_82599_SFP_LIST;
        s->nvm[NVM_82599_SFP_LIST] = 0x0000;
        s->nvm[NVM_82599_SFP_LIST + 1] = SFP_ID_DA_CORE0;
        s->nvm[NVM_82599_SFP_LIST + 2] = NVM_82599_SFP_SEQ;
        s->nvm[NVM_82599_SFP_LIST + 3] = SFP_ID_DA_CORE1;
        s->nvm[NVM_82599_SFP_LIST + 4] = NVM_82599_SFP_SEQ;
        s->nvm[NVM_82599_SFP_LIST + 5] = SFP_ID_SRLR_CORE0;
        s->nvm[NVM_82599_SFP_LIST + 6] = NVM_82599_SFP_SEQ;
        s->nvm[NVM_82599_SFP_LIST + 7] = SFP_ID_SRLR_CORE1;
        s->nvm[NVM_82599_SFP_LIST + 8] = NVM_82599_SFP_SEQ;
        s->nvm[NVM_82599_SFP_LIST + 9] = 0xffff;
        s->nvm[NVM_82599_SFP_SEQ] = 0x0000;
        s->nvm[NVM_82599_SFP_SEQ + 1] = 0xffff;
    }
    for (i = 0; i <= 0x41; i++) {
        if (i != NVM_CHECKSUM_WORD) {
            sum += s->nvm[i];
        }
    }
    s->nvm[NVM_CHECKSUM_WORD] = NVM_SUM - sum;
}

static uint16_t x550_nvm_read(X550State *s, uint32_t word)
{
    return word < X550_NVM_WORDS ? s->nvm[word] : 0xffff;
}

/*
 * 82599: the NVM is also a SPI EEPROM that software can clock through EEC
 * (SK/CS/DI/DO) after EEC.REQ is granted.  OpenBSD's shared code reads word 0
 * that way before it has looked at EEC.PRES (its eeprom type is still
 * unknown), then uses EERD.  READ (0x03, 16-bit byte address, data streams
 * out) and RDSR (0x05, never busy) are answered; writes are ignored.
 */
static void x550_spi_clock(X550State *s, bool din)
{
    uint8_t byte;

    switch (s->spi_state) {
    case X550_SPI_OPCODE:
        s->spi_shift = (s->spi_shift << 1) | din;
        if (++s->spi_bits == 8) {
            s->spi_bits = 0;
            if ((s->spi_shift & 0xff) == SPI_READ) {
                s->spi_state = X550_SPI_ADDR;
            } else if ((s->spi_shift & 0xff) == SPI_RDSR) {
                s->spi_state = X550_SPI_STATUS;
            } else {
                s->spi_state = X550_SPI_IGNORE;
            }
            s->spi_shift = 0;
        }
        break;
    case X550_SPI_ADDR:
        s->spi_shift = (s->spi_shift << 1) | din;
        if (++s->spi_bits == 16) {
            s->spi_addr = s->spi_shift & 0xffff;
            s->spi_bits = 0;
            s->spi_state = X550_SPI_DATA;
        }
        break;
    case X550_SPI_DATA:
        /* bytes in address order, so word w is its low byte, then its high byte */
        byte = x550_nvm_read(s, s->spi_addr >> 1) >> ((s->spi_addr & 1) ? 8 : 0);
        s->spi_do = (byte >> (7 - s->spi_bits)) & 1;
        if (++s->spi_bits == 8) {
            s->spi_bits = 0;
            s->spi_addr++;
        }
        break;
    case X550_SPI_STATUS:
        s->spi_do = 0;          /* status register: ready, not write enabled */
        break;
    case X550_SPI_IGNORE:
        break;
    }
}

static void x550_eec_write(X550State *s, uint32_t val)
{
    uint32_t old = R(s, EEC);

    R(s, EEC) = (old & EEC_RO) | (val & ~(EEC_RO | EEC_GNT | EEC_DO));
    if (!x550_is_82599(s)) {
        return;
    }
    if (val & EEC_REQ) {
        R(s, EEC) |= EEC_GNT;   /* no firmware competes for the EEPROM */
    }
    if ((val & EEC_CS) || !(val & EEC_REQ)) {
        s->spi_state = X550_SPI_OPCODE;
        s->spi_bits = 0;
        s->spi_shift = 0;
        s->spi_do = 0;
        return;
    }
    if (!(old & EEC_SK) && (val & EEC_SK)) {
        x550_spi_clock(s, val & EEC_DI);
    }
}

static void x550_host_command(X550State *s)
{
    uint32_t *mng = &R(s, FLEX_MNG);
    uint32_t hdr = mng[0];
    uint8_t cmd = hdr & 0xff;

    trace_x550_host_command(cmd);

    if (cmd == FW_READ_SHADOW_RAM_CMD) {
        uint32_t addr = bswap32(mng[1]);              /* big endian, bytes */
        uint16_t len = bswap16(mng[2] & 0xffff);      /* big endian, bytes */
        uint32_t word = addr / 2;
        uint32_t i, n = MIN(len / 2, (FLEX_MNG_END + 4 - FLEX_MNG - FW_NVM_DATA_OFFSET) / 2);

        for (i = 0; i < n; i += 2) {
            uint32_t lo = x550_nvm_read(s, word + i);
            uint32_t hi = (i + 1 < n) ? x550_nvm_read(s, word + i + 1) : 0;

            mng[(FW_NVM_DATA_OFFSET >> 2) + i / 2] = lo | (hi << 16);
        }
    } else if (cmd == FW_DISABLE_RXEN_CMD) {
        R(s, RXCTRL) &= ~RXCTRL_RXEN;
    }
    /* Response header: same command, no data, status "success". */
    mng[0] = cmd | (FW_RESP_SUCCESS << 16) | (hdr & 0xff000000u);
    R(s, HICR) = (R(s, HICR) & ~HICR_C) | HICR_SV;
}

/* ---------------------------------------------------------------- PHY */

static uint16_t *x550_phy_slot(X550State *s, uint8_t dev, uint16_t reg, bool create)
{
    int i;

    for (i = 0; i < s->nphy; i++) {
        if (s->phy[i].dev == dev && s->phy[i].reg == reg) {
            return &s->phy[i].val;
        }
    }
    if (!create || s->nphy == X550_PHY_REGS) {
        return NULL;
    }
    s->phy[s->nphy].dev = dev;
    s->phy[s->nphy].reg = reg;
    s->phy[s->nphy].val = 0;
    return &s->phy[s->nphy++].val;
}

static uint16_t x550_phy_get(X550State *s, uint8_t dev, uint16_t reg)
{
    uint16_t *p = x550_phy_slot(s, dev, reg, false);

    return p ? *p : 0;
}

static void x550_phy_set(X550State *s, uint8_t dev, uint16_t reg, uint16_t val)
{
    uint16_t *p = x550_phy_slot(s, dev, reg, true);

    if (p) {
        *p = val;
    }
}

static uint32_t x550_negotiate(X550State *s)
{
    uint16_t g10 = x550_phy_get(s, MDIO_DEV_AN, 0x20);
    uint16_t vp1 = x550_phy_get(s, MDIO_DEV_AN, 0xc400);
    uint16_t adv = x550_phy_get(s, MDIO_DEV_AN, 0x10);
    uint32_t max = s->max_speed;

    if (max >= 10000 && (g10 & AN_10GCTL_10G)) {
        return 10000;
    }
    if (s->mac_type == X550_MAC_X550) {
        if (max >= 5000 && (vp1 & AN_VP1_5G)) {
            return 5000;
        }
        if (max >= 2500 && (vp1 & AN_VP1_2_5G)) {
            return 2500;
        }
    }
    if (s->phy_kind == X550_PHY_TN) {
        /* TN1010: 1000BASE-T in the extended next page register, no 100M */
        if (max >= 1000 && (x550_phy_get(s, MDIO_DEV_AN, AN_XNP_TX) & AN_XNP_1G)) {
            return 1000;
        }
        return 0;
    }
    if (max >= 1000 && (vp1 & AN_VP1_1G)) {
        return 1000;
    }
    if (max >= 100 && (adv & AN_ADV_100FD)) {
        return 100;
    }
    return 0;
}

static void x550_set_link(X550State *s, bool up, uint32_t speed)
{
    bool changed = up != s->link_up || (up && speed != s->link_speed);

    s->link_up = up;
    s->link_speed = up ? speed : 0;
    if (changed) {
        trace_x550_link(up, speed);
        x550_raise_other(s, EICR_LSC);
    }
}

/*
 * 82599 SFP+: the MAC runs SFI at the rate AUTOC.LMS selects; the link comes
 * up when the module can do that rate and the partner (the "speed" property)
 * too.  A dual-rate optic does 10G and 1G, a passive DA cable 10G only.  An
 * optic with TX_DISABLE (SDP3) asserted gives no link.
 */
static uint32_t x550_sfp_speed(X550State *s)
{
    NetClientState *nc = qemu_get_queue(s->nic);
    uint32_t esdp = R(s, ESDP);

    if (s->sfp == X550_SFP_NONE || nc->link_down) {
        return 0;
    }
    if (s->sfp == X550_SFP_SR && (esdp & ESDP_SDP3_DIR) && (esdp & ESDP_SDP3)) {
        return 0;
    }
    switch (AUTOC_LMS(R(s, AUTOC))) {
    case AUTOC_LMS_10G_SERIAL:
        return s->max_speed >= 10000 ? 10000 : 0;
    case AUTOC_LMS_1G_NO_AN:
    case AUTOC_LMS_1G_AN:
        return (s->sfp == X550_SFP_SR && s->max_speed >= 1000) ? 1000 : 0;
    default:
        return 0;       /* KX/KX4/KR, XAUI, SGMII: nothing on the other end */
    }
}

static void x550_autoneg_done(void *opaque)
{
    X550State *s = opaque;
    NetClientState *nc = qemu_get_queue(s->nic);
    uint32_t speed;

    if (x550_is_sfp(s)) {
        speed = x550_sfp_speed(s);
        x550_set_link(s, speed != 0, speed);
        trace_x550_sfp_link(R(s, AUTOC), R(s, ESDP), speed);
        return;
    }
    speed = x550_negotiate(s);
    if (nc->link_down || !speed ||
        (x550_phy_get(s, MDIO_DEV_VS1, 0) & VS1_LOW_POWER)) {
        x550_set_link(s, false, 0);
        return;
    }
    x550_set_link(s, true, speed);
}

/* Link retraining: PHY autonegotiation, or on SFP+ parts the SFI link. */
static void x550_restart_autoneg(X550State *s)
{
    x550_set_link(s, false, 0);
    timer_mod(s->autoneg_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              (x550_is_sfp(s) ? X550_SFI_LINK_NS : X550_AUTONEG_NS));
}

static void x550_phy_reset(X550State *s)
{
    s->nphy = 0;
    /* Advertise everything this PHY can do; the drivers trim it. */
    x550_phy_set(s, MDIO_DEV_AN, 0, AN_CTRL_ENABLE);
    x550_phy_set(s, MDIO_DEV_AN, 0x10, AN_ADV_100FD | 0x01);
    x550_phy_set(s, MDIO_DEV_AN, 0x20, AN_10GCTL_10G | 0x01);
    x550_phy_set(s, MDIO_DEV_AN, 0xc400,
                 AN_VP1_1G | (s->mac_type == X550_MAC_X550 ?
                              AN_VP1_5G | AN_VP1_2_5G : 0));
    if (s->phy_kind == X550_PHY_TN) {
        x550_phy_set(s, MDIO_DEV_AN, AN_XNP_TX, AN_XNP_1G);
    }
}

/* PHY identifier (MMD registers 2 and 3) and abilities per PHY kind */
static uint32_t x550_phy_id(X550State *s)
{
    switch (s->phy_kind) {
    case X550_PHY_TN:
        return 0x00a19410;      /* TN1010: both drivers' ixgbe_phy_tn */
    case X550_PHY_EXT:
        /* an Aquantia-OUI PHY neither driver lists: their "cu_unknown" */
        return 0x03a1b4a2;
    default:
        return 0x01540201;      /* X540-class internal PHY: both drivers' "aq" */
    }
}

static uint16_t x550_phy_read(X550State *s, uint8_t dev, uint16_t reg)
{
    switch (dev) {
    case MDIO_DEV_PMA:
    case MDIO_DEV_PCS:
    case MDIO_DEV_PHYXS:
    case MDIO_DEV_AN:
        if (reg == 2) {
            return x550_phy_id(s) >> 16;        /* OUI part of the ID */
        }
        if (reg == 3) {
            return x550_phy_id(s) & 0xffff;     /* model and revision */
        }
        if (reg == 5) {
            return 0x009a;                      /* devices in package: 1, 3, 4, 7 */
        }
        if (reg == 6) {
            return 0x4000;                      /* ... and vendor-specific 1 (30) */
        }
        if (reg == 8) {
            return 0x8000;                      /* STAT2: device present */
        }
        if (reg == 1) {
            uint16_t st = s->link_up ? BIT(2) : 0;

            if (dev == MDIO_DEV_AN) {
                st |= BIT(3) | (s->link_up ? BIT(5) : 0);   /* AN ability, complete */
            }
            return st;
        }
        break;
    }
    if (dev == MDIO_DEV_PMA && reg == 4) {
        /* 10G, 1G, 100M capable (the TN1010: 10G and 1G) */
        return s->phy_kind == X550_PHY_TN ? 0x0011 : 0x0031;
    }
    if (dev == MDIO_DEV_PMA && reg == 0xb) {
        /* 10GBASE-T, 1000BASE-T, 100BASE-TX */
        return s->phy_kind == X550_PHY_TN ? 0x0024 : 0x00a4;
    }
    if (dev == MDIO_DEV_AN && reg == 0x21) {    /* 10GBASE-T AN status */
        return s->link_speed == 10000 ? 0x0800 : 0;
    }
    if (dev == MDIO_DEV_AN && reg == 0xc800) {  /* vendor status: speed */
        switch (s->link_speed) {
        case 10000: return 0x0006 | (s->link_up ? 1 : 0);
        case 1000: return 0x0004 | (s->link_up ? 1 : 0);
        case 100: return 0x0002 | (s->link_up ? 1 : 0);
        default: return 0;
        }
    }
    if (dev == MDIO_DEV_VS1 && reg == 1 && s->phy_kind == X550_PHY_TN) {
        /* TN1010 vendor status: bit 3 link, bit 4 set at 1G (clear at 10G) */
        return s->link_up ? (TN_VS1_LINK | (s->link_speed == 1000 ? TN_VS1_1G : 0)) : 0;
    }
    if (dev == MDIO_DEV_VS1 && reg == 0xb && s->phy_kind == X550_PHY_TN) {
        return 0x0102;                          /* TN1010 firmware revision */
    }
    if (dev == MDIO_DEV_VS1 && reg == 8) {
        return 0x8000;
    }
    if (dev == MDIO_DEV_VS1 && reg == 0x20) {
        return 0x0300;                          /* PHY firmware revision */
    }
    return x550_phy_get(s, dev, reg);
}

static void x550_phy_write(X550State *s, uint8_t dev, uint16_t reg, uint16_t val)
{
    trace_x550_phy_write(dev, reg, val);
    if (dev == MDIO_DEV_PHYXS && reg == 0 && (val & PHYXS_RESET)) {
        x550_phy_reset(s);
        x550_restart_autoneg(s);
        return;
    }
    if (dev == MDIO_DEV_AN && reg == 0) {
        x550_phy_set(s, dev, reg, val & ~AN_CTRL_RESTART);
        if (val & AN_CTRL_RESTART) {
            x550_restart_autoneg(s);
        }
        return;
    }
    if (dev == MDIO_DEV_VS1 && reg == 0) {
        uint16_t old = x550_phy_get(s, dev, reg);

        x550_phy_set(s, dev, reg, val);
        if ((old ^ val) & VS1_LOW_POWER) {
            if (val & VS1_LOW_POWER) {
                timer_del(s->autoneg_timer);
                x550_set_link(s, false, 0);
            } else {
                x550_restart_autoneg(s);
            }
        }
        return;
    }
    x550_phy_set(s, dev, reg, val);
}

static void x550_set_msca(X550State *s, uint32_t val)
{
    if (!(val & MSCA_MDI_CMD)) {
        R(s, MSCA) = val;
        return;
    }
    if (MSCA_PHYADDR(val) != PHY_ADDR || s->phy_kind == X550_PHY_NONE) {
        /* Nothing answers: reads float high. */
        if (MSCA_OP(val) & 2) {
            R(s, MSRWD) = 0xffff0000u | (R(s, MSRWD) & 0xffff);
        }
        R(s, MSCA) = val & ~MSCA_MDI_CMD;
        return;
    }
    switch (MSCA_OP(val)) {
    case 0:     /* address cycle */
        s->mdio_dev = MSCA_DEV(val);
        s->mdio_addr = val & MSCA_ADDR_MASK;
        break;
    case 1:     /* write */
        x550_phy_write(s, MSCA_DEV(val), s->mdio_addr, R(s, MSRWD) & 0xffff);
        break;
    case 2:     /* read, post-increment */
    case 3:     /* read */
        R(s, MSRWD) = ((uint32_t)x550_phy_read(s, MSCA_DEV(val), s->mdio_addr) << 16) |
                      (R(s, MSRWD) & 0xffff);
        if (MSCA_OP(val) == 2) {
            s->mdio_addr++;
        }
        break;
    }
    R(s, MSCA) = val & ~MSCA_MDI_CMD;
}

static uint32_t x550_links(X550State *s)
{
    if (!s->link_up) {
        return 0;
    }
    switch (s->link_speed) {
    case 10000: return LINKS_UP | LINKS_SPEED_10G;
    case 5000: return LINKS_UP | LINKS_SPEED_100 | LINKS_SPEED_NON_STD;
    case 2500: return LINKS_UP | LINKS_SPEED_10G | LINKS_SPEED_NON_STD;
    case 1000: return LINKS_UP | LINKS_SPEED_1G;
    default: return LINKS_UP | LINKS_SPEED_100;
    }
}

/* -------------------------------------------------------------- Reset */

static void x550_load_mac(X550State *s)
{
    const uint8_t *m = s->conf.macaddr.a;

    R(s, RAL0) = m[0] | (m[1] << 8) | (m[2] << 16) | ((uint32_t)m[3] << 24);
    R(s, RAL0 + 4) = m[4] | (m[5] << 8) | RAH_AV;
}

static void x550_reset_regs(X550State *s)
{
    int i;

    memset(s->mac, 0, sizeof(s->mac));
    s->vcause = s->vmask = s->viam = 0;
    s->ocause = s->omask = s->oiam = s->osignalled = 0;
    for (i = 0; i < X550_MSIX_VECTORS; i++) {
        timer_del(s->vec[i].timer);
        s->vec[i].armed = s->vec[i].pending = false;
    }
    for (i = 0; i < X550_NUM_QUEUES; i++) {
        s->tx[i].first = true;
        s->tx[i].skip = false;
        net_tx_pkt_reset(s->tx[i].pkt, NULL, NULL);
    }

    R(s, STATUS) = STATUS_GIO;
    R(s, EEC) = EEC_PRES | EEC_ARD | (5 << EEC_SIZE_SHIFT);  /* 2048 words */
    if (x550_is_82599(s)) {
        R(s, EEC) |= EEC_ADDR_SIZE | EEC_CS;
    }
    s->spi_state = X550_SPI_OPCODE;
    s->spi_bits = 0;
    s->spi_do = 0;
    R(s, HICR) = HICR_EN;
    R(s, FWSM) = BIT(15);       /* FW_VAL: firmware present and happy */
    R(s, HLREG0) = 0x00002ff3 & ~HLREG0_LPBK;
    R(s, MAXFRS) = 1518 << 16;
    R(s, VLNCTRL) = ETH_P_VLAN;
    R(s, DMATXCTL) = (uint32_t)ETH_P_VLAN << 16;
    R(s, RDRXCTL) = 0;
    for (i = 0; i < X550_NUM_QUEUES; i++) {
        R(s, RXQ_BASE + 0x40 * i + Q_SRRCTL) = 0x402;  /* 2 KiB buffers */
    }
    R(s, RXPBSIZE0) = (x550_is_82599(s) ? 512 : 384) << 10;
    if (x550_is_82599(s)) {
        /*
         * Link setup as the NVM loads it: SFP+ parts run 10G SFI (serial
         * PMA = SFI, 1G PMA = SFI), and TX_DISABLE (SDP3) is an output,
         * laser on; the copper parts run XAUI to their PHY.
         */
        if (x550_is_sfp(s)) {
            R(s, AUTOC) = AUTOC_PAUSE | (AUTOC_LMS_10G_SERIAL << 13);
            R(s, AUTOC2) = AUTOC2_10G_SFI;
            R(s, ESDP) = ESDP_SDP3_DIR;
        } else {
            R(s, AUTOC) = AUTOC_PAUSE | (AUTOC_LMS_10G_NO_AN << 13);
        }
        R(s, I2CCTL) = I2C_CLK_OUT | I2C_DATA_OUT;
    }
    x550_load_mac(s);
    if (s->intx_level) {
        s->intx_level = false;
        pci_set_irq(PCI_DEVICE(s), 0);
    }
}

static void x550_reset(X550State *s)
{
    x550_reset_regs(s);
    x550_phy_reset(s);
    x550_restart_autoneg(s);
}

/* ----------------------------------------------------------------- TX */

static uint32_t x550_txq_reg(int q, int off)
{
    return TXQ_BASE + 0x40 * q + off;
}

static uint32_t x550_rxq_reg(int q, int off)
{
    return RXQ_BASE + 0x40 * q + off;
}

static void x550_receive_internal(X550State *s, const struct iovec *iov, int iovcnt);

static void x550_tx_loopback(void *opaque, const struct iovec *iov, int iovcnt,
                             const struct iovec *virt_iov, int virt_iovcnt)
{
    x550_receive_internal(opaque, virt_iov, virt_iovcnt);
}

static bool x550_tx_offloads(X550State *s, X550Tx *tx)
{
    uint32_t idx = (tx->first_olinfo >> 4) & 1;

    if (tx->first_cmd & TXD_CMD_TSE) {
        uint32_t mss = tx->ctx[idx].mss_l4len_idx >> 16;

        if (!net_tx_pkt_build_vheader(tx->pkt, true, true, mss)) {
            return false;
        }
        net_tx_pkt_update_ip_checksums(tx->pkt);
        return true;
    }
    if (tx->first_olinfo & TXD_POPTS_TXSM) {
        bool ok = (tx->ctx[idx].type_tucmd_mlhl & TXCTX_L4T_SCTP) ?
                  net_tx_pkt_update_sctp_checksum(tx->pkt) :
                  net_tx_pkt_build_vheader(tx->pkt, false, true, 0);
        if (!ok) {
            return false;
        }
    }
    if (tx->first_olinfo & TXD_POPTS_IXSM) {
        net_tx_pkt_update_ip_hdr_checksum(tx->pkt);
    }
    return true;
}

static void x550_tx_stats(X550State *s, struct NetTxPkt *pkt, int q)
{
    static const uint32_t ptc[6] = { 64, 127, 255, 511, 1023, 1522 };
    size_t len = net_tx_pkt_get_total_len(pkt) + 4;
    uint64_t v;
    int i;

    for (i = 0; i < 5 && len > ptc[i]; i++) {
    }
    R(s, PTC64 + 4 * i)++;
    R(s, TPT)++;
    R(s, GPTC)++;
    v = R(s, GOTCL) | ((uint64_t)R(s, GOTCL + 4) << 32);
    v += len;
    R(s, GOTCL) = v;
    R(s, GOTCL + 4) = v >> 32;
    switch (net_tx_pkt_get_packet_type(pkt)) {
    case ETH_PKT_BCAST:
        R(s, BPTC)++;
        break;
    case ETH_PKT_MCAST:
        R(s, MPTC)++;
        break;
    default:
        break;
    }
    if (q < 16) {
        R(s, QPTC0 + 4 * q)++;
        v = R(s, QBTC_L0 + 8 * q) | ((uint64_t)R(s, QBTC_L0 + 8 * q + 4) << 32);
        v += len - 4;
        R(s, QBTC_L0 + 8 * q) = v;
        R(s, QBTC_L0 + 8 * q + 4) = v >> 32;
    }
}

static void x550_tx_send(X550State *s, X550Tx *tx, int q)
{
    uint32_t idx = (tx->first_olinfo >> 4) & 1;

    if (tx->first_cmd & TXD_CMD_VLE) {
        net_tx_pkt_setup_vlan_header_ex(tx->pkt,
                                        tx->ctx[idx].vlan_macip_lens >> 16,
                                        R(s, DMATXCTL) >> 16);
    }
    if (!x550_tx_offloads(s, tx)) {
        return;
    }
    if (R(s, HLREG0) & HLREG0_LPBK) {
        net_tx_pkt_send_custom(tx->pkt, false, x550_tx_loopback, s);
    } else if (!s->link_up) {
        return;
    } else if (!net_tx_pkt_send(tx->pkt, qemu_get_queue(s->nic))) {
        return;
    }
    x550_tx_stats(s, tx->pkt, q);
}

static void x550_process_tx_desc(X550State *s, X550Tx *tx, uint8_t *desc, int q)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint64_t addr = ldq_le_p(desc);
    uint32_t cmd = ldl_le_p(desc + 8);
    uint32_t len;

    if (cmd & TXD_CMD_DEXT) {
        if ((cmd & TXD_DTYP_MASK) == TXD_DTYP_CTXT) {
            uint32_t mss_l4len_idx = ldl_le_p(desc + 12);
            X550TxCtx *ctx = &tx->ctx[(mss_l4len_idx >> 4) & 1];

            ctx->vlan_macip_lens = ldl_le_p(desc);
            ctx->seqnum_seed = ldl_le_p(desc + 4);
            ctx->type_tucmd_mlhl = cmd;
            ctx->mss_l4len_idx = mss_l4len_idx;
            return;
        }
        if ((cmd & TXD_DTYP_MASK) != TXD_DTYP_DATA) {
            return;
        }
        if (tx->first) {
            tx->first_cmd = cmd;
            tx->first_olinfo = ldl_le_p(desc + 12);
            tx->first = false;
        }
        len = cmd & 0xffff;
    } else {
        /* Legacy descriptor: length 15:0, CMD 31:24, no offloads modelled. */
        if (tx->first) {
            tx->first_cmd = cmd & (TXD_CMD_EOP | TXD_CMD_RS | TXD_CMD_VLE);
            tx->first_olinfo = 0;
            tx->first = false;
        }
        len = cmd & 0xffff;
    }

    if (!tx->skip && len &&
        !net_tx_pkt_add_raw_fragment_pci(tx->pkt, d, addr, len)) {
        tx->skip = true;
    }

    if (cmd & TXD_CMD_EOP) {
        if (!tx->skip && net_tx_pkt_parse(tx->pkt)) {
            x550_tx_send(s, tx, q);
        }
        tx->first = true;
        tx->skip = false;
        net_tx_pkt_reset(tx->pkt, net_tx_pkt_unmap_frag_pci, d);
    }
}

static void x550_start_xmit(X550State *s, int q)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint32_t len = R(s, x550_txq_reg(q, Q_LEN)) & 0xfff80;
    uint32_t n = len / 16;
    uint64_t base = R(s, x550_txq_reg(q, Q_BAL)) |
                    ((uint64_t)R(s, x550_txq_reg(q, Q_BAH)) << 32);
    uint64_t wba = R(s, x550_txq_reg(q, Q_WBAL)) |
                   ((uint64_t)R(s, x550_txq_reg(q, Q_WBAH)) << 32);
    X550Tx *tx = &s->tx[q];
    bool irq = false;
    uint8_t desc[16];

    if (!(R(s, DMATXCTL) & DMATXCTL_TE) ||
        !(R(s, x550_txq_reg(q, Q_DCTL)) & XDCTL_ENABLE) || n == 0) {
        return;
    }

    while (R(s, x550_txq_reg(q, Q_H)) != R(s, x550_txq_reg(q, Q_T))) {
        uint32_t h = R(s, x550_txq_reg(q, Q_H));
        uint64_t da = base + 16 * (uint64_t)h;
        uint32_t cmd;

        if (h >= n) {
            qemu_log_mask(LOG_GUEST_ERROR, "x550: TDH %u beyond ring %u\n", h, n);
            break;
        }
        pci_dma_read(d, da, desc, sizeof(desc));
        cmd = ldl_le_p(desc + 8);
        x550_process_tx_desc(s, tx, desc, q);
        R(s, x550_txq_reg(q, Q_H)) = (h + 1) % n;

        if (cmd & TXD_CMD_RS) {
            if (wba & 1) {
                uint32_t head = cpu_to_le32(R(s, x550_txq_reg(q, Q_H)));

                pci_dma_write(d, wba & ~3ULL, &head, 4);
            } else {
                uint32_t sta = cpu_to_le32(ldl_le_p(desc + 12) | TXD_STAT_DD);

                pci_dma_write(d, da + 12, &sta, 4);
            }
            irq = true;
        }
    }
    if (irq) {
        x550_raise_vector(s, x550_ivar(s, q, true));
    }
}

/* ----------------------------------------------------------------- RX */

static bool x550_rx_enabled(X550State *s)
{
    return (R(s, RXCTRL) & RXCTRL_RXEN) && s->link_up;
}

static uint32_t x550_rx_bufsize(X550State *s, int q)
{
    uint32_t srr = R(s, x550_rxq_reg(q, Q_SRRCTL));
    uint32_t sz = (srr & SRRCTL_BSIZEPKT_MASK) * 1024;

    return sz ? sz : 2048;
}

static uint32_t x550_rx_free(X550State *s, int q)
{
    uint32_t n = (R(s, x550_rxq_reg(q, Q_LEN)) & 0xfff80) / 16;
    uint32_t h = R(s, x550_rxq_reg(q, Q_H));
    uint32_t t = R(s, x550_rxq_reg(q, Q_T));

    if (!n || h >= n || t >= n) {
        return 0;
    }
    return (t + n - h) % n;
}

static bool x550_rxq_ready(X550State *s, int q)
{
    return (R(s, x550_rxq_reg(q, Q_DCTL)) & XDCTL_ENABLE) && x550_rx_free(s, q) > 0;
}

static bool x550_mta_match(X550State *s, const uint8_t *a)
{
    static const int shift[4] = { 4, 3, 2, 0 };
    uint32_t mo = R(s, MCSTCTRL) & 3;
    uint32_t vec = ((a[4] >> shift[mo]) | ((uint32_t)a[5] << (8 - shift[mo]))) & 0xfff;

    return R(s, MTA0 + 4 * (vec >> 5)) & BIT(vec & 31);
}

static bool x550_rx_filter(X550State *s, const struct eth_header *eh, size_t size)
{
    const uint8_t *da = eh->h_dest;
    uint32_t fctrl = R(s, FCTRL);
    int i;

    if (be16_to_cpu(eh->h_proto) == (R(s, VLNCTRL) & 0xffff) &&
        (R(s, VLNCTRL) & VLNCTRL_VFE) && size >= 18) {
        const struct vlan_header *vh = (const void *)(eh + 1);
        uint16_t vid = be16_to_cpu(vh->h_tci) & 0xfff;

        if (!(R(s, VFTA0 + 4 * (vid >> 5)) & BIT(vid & 31))) {
            return false;
        }
    }
    if (is_broadcast_ether_addr(da)) {
        return fctrl & FCTRL_BAM;
    }
    if (is_multicast_ether_addr(da)) {
        return (fctrl & FCTRL_MPE) ||
               ((R(s, MCSTCTRL) & MCSTCTRL_MFE) && x550_mta_match(s, da));
    }
    if (fctrl & FCTRL_UPE) {
        return true;
    }
    for (i = 0; i < 128; i++) {
        uint32_t ral = R(s, RAL0 + 8 * i), rah = R(s, RAL0 + 8 * i + 4);

        if ((rah & RAH_AV) &&
            ral == ldl_le_p(da) && (rah & 0xffff) == lduw_le_p(da + 4)) {
            return true;
        }
    }
    return false;
}

static uint8_t x550_reta(X550State *s, uint32_t hash)
{
    uint32_t i, ent;

    /* 128 entries of 4 bits on the X540 and 82599, 512 of 6 bits on the X550 */
    if (s->mac_type != X550_MAC_X550) {
        i = hash & 0x7f;
    } else {
        i = hash & 0x1ff;
    }
    if (i < 128) {
        ent = R(s, RETA0 + 4 * (i >> 2));
    } else {
        ent = R(s, ERETA0 + 4 * ((i - 128) >> 2));
    }
    ent = (ent >> (8 * (i & 3))) & 0xff;
    return s->mac_type != X550_MAC_X550 ? (ent & 0xf) : (ent & 0x3f);
}

static int x550_rss(X550State *s, struct NetRxPkt *pkt, uint32_t *hash, uint32_t *type)
{
    uint32_t mrqc = R(s, MRQC);
    bool ip4, ip6;
    EthL4HdrProto l4;
    NetRxPktRssType t;
    uint8_t key[40];
    int i;

    *hash = 0;
    *type = 0;
    if ((mrqc & MRQC_MRQE_MASK) == 0 || (mrqc & MRQC_MRQE_MASK) > 5) {
        return 0;
    }
    net_rx_pkt_get_protocols(pkt, &ip4, &ip6, &l4);
    if (ip4 && l4 == ETH_L4_HDR_PROTO_TCP && (mrqc & MRQC_RSS_IPV4_TCP)) {
        t = NetPktRssIpV4Tcp; *type = 1;
    } else if (ip4 && l4 == ETH_L4_HDR_PROTO_UDP && (mrqc & MRQC_RSS_IPV4_UDP)) {
        t = NetPktRssIpV4Udp; *type = 7;
    } else if (ip4 && (mrqc & MRQC_RSS_IPV4)) {
        t = NetPktRssIpV4; *type = 2;
    } else if (ip6 && l4 == ETH_L4_HDR_PROTO_TCP && (mrqc & MRQC_RSS_IPV6_TCP)) {
        t = NetPktRssIpV6Tcp; *type = 3;
    } else if (ip6 && l4 == ETH_L4_HDR_PROTO_UDP && (mrqc & MRQC_RSS_IPV6_UDP)) {
        t = NetPktRssIpV6Udp; *type = 8;
    } else if (ip6 && (mrqc & MRQC_RSS_IPV6)) {
        t = NetPktRssIpV6; *type = 5;
    } else {
        return 0;
    }
    for (i = 0; i < 10; i++) {
        stl_le_p(key + 4 * i, R(s, RSSRK0 + 4 * i));
    }
    *hash = net_rx_pkt_calc_rss_hash(pkt, t, key);
    return x550_reta(s, *hash);
}

static void x550_rx_stats(X550State *s, size_t len, eth_pkt_types_e type, int q)
{
    static const uint32_t prc[6] = { 64, 127, 255, 511, 1023, 1522 };
    uint64_t v;
    int i;

    for (i = 0; i < 5 && len > prc[i]; i++) {
    }
    R(s, PRC64 + 4 * i)++;
    R(s, TPR)++;
    R(s, GPRC)++;
    v = R(s, GORCL) | ((uint64_t)R(s, GORCL + 4) << 32);
    v += len;
    R(s, GORCL) = v;
    R(s, GORCL + 4) = v >> 32;
    v = R(s, TORL) | ((uint64_t)R(s, TORL + 4) << 32);
    v += len;
    R(s, TORL) = v;
    R(s, TORL + 4) = v >> 32;
    if (type == ETH_PKT_BCAST) {
        R(s, BPRC)++;
    } else if (type == ETH_PKT_MCAST) {
        R(s, MPRC)++;
    }
    if (q < 16) {
        R(s, x550_rxq_reg(q, 0x30))++;                          /* QPRC */
        v = R(s, x550_rxq_reg(q, 0x34)) | ((uint64_t)R(s, x550_rxq_reg(q, 0x38)) << 32);
        v += len - 4;
        R(s, x550_rxq_reg(q, 0x34)) = v;
        R(s, x550_rxq_reg(q, 0x38)) = v >> 32;
    }
}

static uint32_t x550_rx_csum(X550State *s, struct NetRxPkt *pkt, uint32_t *pkt_info)
{
    bool ip4, ip6, valid;
    EthL4HdrProto l4;
    uint32_t st = 0;

    net_rx_pkt_get_protocols(pkt, &ip4, &ip6, &l4);
    if (ip4) {
        *pkt_info |= RXD_PKT_IPV4;
        if (net_rx_pkt_validate_l3_csum(pkt, &valid)) {
            st |= RXD_STAT_IPCS | (valid ? 0 : RXD_ERR_IPE);
        }
    } else if (ip6) {
        *pkt_info |= RXD_PKT_IPV6;
    }
    if (!ip4 && !ip6) {
        return st;
    }
    switch (l4) {
    case ETH_L4_HDR_PROTO_TCP:
        *pkt_info |= RXD_PKT_TCP;
        break;
    case ETH_L4_HDR_PROTO_UDP:
        *pkt_info |= RXD_PKT_UDP;
        break;
    case ETH_L4_HDR_PROTO_SCTP:
        *pkt_info |= RXD_PKT_SCTP;
        break;
    default:
        return st;
    }
    if (net_rx_pkt_validate_l4_csum(pkt, &valid)) {
        st |= RXD_STAT_L4CS | (valid ? 0 : RXD_ERR_TCPE);
        if (l4 == ETH_L4_HDR_PROTO_UDP) {
            st |= RXD_STAT_UDPCS;
        }
    }
    return st;
}

static void x550_write_packet(X550State *s, int q, struct NetRxPkt *pkt,
                              size_t total, uint32_t rss, uint32_t rss_type)
{
    PCIDevice *d = PCI_DEVICE(s);
    uint32_t n = (R(s, x550_rxq_reg(q, Q_LEN)) & 0xfff80) / 16;
    uint64_t base = R(s, x550_rxq_reg(q, Q_BAL)) |
                    ((uint64_t)R(s, x550_rxq_reg(q, Q_BAH)) << 32);
    bool legacy = SRRCTL_DESCTYPE(R(s, x550_rxq_reg(q, Q_SRRCTL))) == SRRCTL_DESCTYPE_LEGACY;
    uint32_t bufsz = x550_rx_bufsize(s, q);
    struct iovec *iov = net_rx_pkt_get_iovec(pkt);
    size_t data_len = net_rx_pkt_get_total_len(pkt);
    size_t done = 0, iov_ofs = 0;
    int iov_idx = 0;
    uint32_t pkt_info = rss_type, status;
    bool vlan = net_rx_pkt_is_vlan_stripped(pkt);
    uint16_t vtag = net_rx_pkt_get_vlan_tag(pkt);
    static const uint8_t fcs[4];

    status = x550_rx_csum(s, pkt, &pkt_info);
    if (vlan) {
        status |= RXD_STAT_VP;
    }

    while (done < total) {
        uint32_t h = R(s, x550_rxq_reg(q, Q_H));
        uint64_t da = base + 16 * (uint64_t)h;
        uint8_t desc[16];
        uint64_t buf;
        size_t chunk = MIN(bufsz, total - done), copied = 0;
        bool eop;

        pci_dma_read(d, da, desc, sizeof(desc));
        buf = ldq_le_p(desc);

        while (copied < chunk) {
            size_t want = chunk - copied;

            if (done + copied >= data_len) {
                /* FCS bytes when the driver did not ask us to strip them */
                size_t f = MIN(want, total - (done + copied));

                pci_dma_write(d, buf + copied, fcs, f);
                copied += f;
                continue;
            }
            want = MIN(want, iov[iov_idx].iov_len - iov_ofs);
            pci_dma_write(d, buf + copied, (uint8_t *)iov[iov_idx].iov_base + iov_ofs, want);
            copied += want;
            iov_ofs += want;
            if (iov_ofs == iov[iov_idx].iov_len) {
                iov_idx++;
                iov_ofs = 0;
            }
        }
        done += chunk;
        eop = done >= total;

        memset(desc, 0, sizeof(desc));
        if (legacy) {
            stq_le_p(desc, buf);
            stw_le_p(desc + 8, chunk);
            desc[12] = RXD_STAT_DD | (eop ? RXD_STAT_EOP : 0) |
                       (eop ? (status & 0xff) : 0);
            desc[13] = eop ? ((status & RXD_ERR_IPE) ? 0x40 : 0) |
                             ((status & RXD_ERR_TCPE) ? 0x20 : 0) : 0;
            stw_le_p(desc + 14, eop && vlan ? vtag : 0);
        } else {
            stl_le_p(desc, pkt_info);
            stl_le_p(desc + 4, rss);
            stl_le_p(desc + 8, RXD_STAT_DD | (eop ? RXD_STAT_EOP | status : 0));
            stw_le_p(desc + 12, chunk);
            stw_le_p(desc + 14, vlan ? vtag : 0);
        }
        pci_dma_write(d, da, desc, sizeof(desc));
        R(s, x550_rxq_reg(q, Q_H)) = (h + 1) % n;
    }
}

static ssize_t x550_receive_queue(X550State *s, const struct iovec *iov, int iovcnt,
                                  bool can_wait)
{
    union {
        struct eth_header eh;
        uint8_t b[ETH_ZLEN + 4];
    } hdr;
    struct iovec min_iov;
    size_t size = iov_size(iov, iovcnt), orig = size;
    uint32_t hash, rss_type;
    size_t total, need;
    int q;
    bool strip;
    eth_pkt_types_e type;

    if (!x550_rx_enabled(s)) {
        return orig;
    }
    if (size < ETH_ZLEN) {
        iov_to_buf(iov, iovcnt, 0, hdr.b, size);
        memset(hdr.b + size, 0, ETH_ZLEN - size);
        min_iov.iov_base = hdr.b;
        min_iov.iov_len = size = ETH_ZLEN;
        iov = &min_iov;
        iovcnt = 1;
    } else {
        iov_to_buf(iov, iovcnt, 0, hdr.b, sizeof(hdr.b));
    }
    if (size > X550_MAX_RX_FRAME) {
        R(s, ROC)++;
        return orig;
    }
    if (!x550_rx_filter(s, &hdr.eh, size)) {
        return orig;
    }

    type = get_eth_packet_type(&hdr.eh);
    net_rx_pkt_set_packet_type(s->rx_pkt, type);
    net_rx_pkt_set_protocols(s->rx_pkt, iov, iovcnt, 0);
    q = x550_rss(s, s->rx_pkt, &hash, &rss_type);

    if (!(R(s, x550_rxq_reg(q, Q_DCTL)) & XDCTL_ENABLE)) {
        if (q != 0 && (R(s, x550_rxq_reg(0, Q_DCTL)) & XDCTL_ENABLE)) {
            q = 0;
        } else {
            R(s, MPC0)++;
            return orig;
        }
    }

    strip = R(s, x550_rxq_reg(q, Q_DCTL)) & RXDCTL_VME;
    net_rx_pkt_attach_iovec_ex(s->rx_pkt, iov, iovcnt, 0, strip ? 0 : -1,
                               R(s, VLNCTRL) & 0xffff, 0);
    total = net_rx_pkt_get_total_len(s->rx_pkt) +
            ((R(s, HLREG0) & HLREG0_RXCRCSTRP) ? 0 : 4);
    need = DIV_ROUND_UP(total, x550_rx_bufsize(s, q));
    if (x550_rx_free(s, q) < need) {
        if (can_wait) {
            return 0;       /* queued by the net layer; flushed on RDT write */
        }
        R(s, RNBC0)++;
        R(s, MPC0)++;
        return orig;
    }

    x550_write_packet(s, q, s->rx_pkt, total, hash, rss_type);
    x550_rx_stats(s, net_rx_pkt_get_total_len(s->rx_pkt) + 4, type, q);
    x550_raise_vector(s, x550_ivar(s, q, false));
    return orig;
}

static void x550_receive_internal(X550State *s, const struct iovec *iov, int iovcnt)
{
    x550_receive_queue(s, iov, iovcnt, false);
}

static bool x550_nc_can_receive(NetClientState *nc)
{
    X550State *s = qemu_get_nic_opaque(nc);
    int q;

    if (!x550_rx_enabled(s) ||
        !(PCI_DEVICE(s)->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        return false;
    }
    for (q = 0; q < X550_NUM_QUEUES; q++) {
        if (x550_rxq_ready(s, q)) {
            return true;
        }
    }
    return false;
}

static ssize_t x550_nc_receive_iov(NetClientState *nc, const struct iovec *iov, int iovcnt)
{
    X550State *s = qemu_get_nic_opaque(nc);

    return x550_receive_queue(s, iov, iovcnt, true);
}

static ssize_t x550_nc_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    const struct iovec iov = { .iov_base = (uint8_t *)buf, .iov_len = size };

    return x550_nc_receive_iov(nc, &iov, 1);
}

static void x550_nc_link_status_changed(NetClientState *nc)
{
    X550State *s = qemu_get_nic_opaque(nc);

    if (nc->link_down) {
        timer_del(s->autoneg_timer);
        x550_set_link(s, false, 0);
    } else {
        x550_restart_autoneg(s);
    }
}

static void x550_start_recv(X550State *s)
{
    if (x550_nc_can_receive(qemu_get_queue(s->nic))) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

/* ---------------------------------------------------------- Registers */

static bool x550_is_stat(hwaddr a)
{
    if (a >= 0x3F00 && a < 0x4200) {
        return true;
    }
    if (a >= RXQ_BASE && a < RXQ_BASE + 16 * 0x40 && (a & 0x3f) >= 0x30 && (a & 0x3f) <= 0x38) {
        return true;
    }
    if (a >= QPTC0 && a < QPTC0 + 0x40) {
        return true;
    }
    if (a >= QBTC_L0 && a < QBTC_L0 + 0x80) {
        return true;
    }
    return (a >= 0x2F50 && a <= 0x2F58) || (a >= 0x87A0 && a <= 0x87A8);
}

/* Low halves of 64-bit counters: reading them does not clear. */
static bool x550_is_stat_lo(hwaddr a)
{
    switch (a) {
    case GORCL: case GOTCL: case TORL: case 0x41B4: case 0x2F54: case 0x87A4:
        return true;
    }
    if (a >= RXQ_BASE && a < RXQ_BASE + 16 * 0x40 && (a & 0x3f) == 0x34) {
        return true;
    }
    return a >= QBTC_L0 && a < QBTC_L0 + 0x80 && (a & 7) == 0;
}

static bool x550_is_stat_hi(hwaddr a)
{
    switch (a) {
    case GORCL + 4: case GOTCL + 4: case TORL + 4: case 0x41B8: case 0x2F58: case 0x87A8:
        return true;
    }
    if (a >= RXQ_BASE && a < RXQ_BASE + 16 * 0x40 && (a & 0x3f) == 0x38) {
        return true;
    }
    return a >= QBTC_L0 && a < QBTC_L0 + 0x80 && (a & 7) == 4;
}

/* ------------------------------------------------------ 82599 SFP+ */

/*
 * SDP pins configured as inputs (ESDP.SDPn_DIR clear) read the board: SDP2 is
 * the cage's module-present line (both drivers' crosstalk check reads it
 * before trusting LINKS), SDP1 the module's receive signal.
 */
static uint32_t x550_esdp_read(X550State *s)
{
    uint32_t esdp = R(s, ESDP);
    uint32_t inputs, pins = 0;

    if (!x550_is_sfp(s)) {
        return esdp;
    }
    if (s->sfp != X550_SFP_NONE) {
        pins |= ESDP_SDP2;
        if (!qemu_get_queue(s->nic)->link_down) {
            pins |= ESDP_SDP1;
        }
    }
    inputs = ~(esdp >> ESDP_DIR_SHIFT) & 0xff;
    return (esdp & ~inputs) | (pins & inputs);
}

static void x550_esdp_write(X550State *s, uint32_t val)
{
    uint32_t old = R(s, ESDP);
    bool was_off = (old & ESDP_SDP3_DIR) && (old & ESDP_SDP3);
    bool off = (val & ESDP_SDP3_DIR) && (val & ESDP_SDP3);

    R(s, ESDP) = val;
    if (!x550_is_sfp(s) || s->sfp != X550_SFP_SR || off == was_off) {
        return;
    }
    if (off) {
        timer_del(s->autoneg_timer);
        x550_set_link(s, false, 0);
    } else {
        x550_restart_autoneg(s);
    }
}

/*
 * I2CCTL drives SCL and SDA by hand (ixgbe_phy.c's bit-banging); QEMU's
 * bitbang_i2c turns the edges into transfers on the cage's I2C bus.  When
 * both lines change in one write, SDA moves while SCL is low, so no START or
 * STOP appears that the driver did not mean.
 */
static void x550_i2cctl_write(X550State *s, uint32_t val)
{
    uint32_t old = R(s, I2CCTL);
    int scl = !!(val & I2C_CLK_OUT), sda = !!(val & I2C_DATA_OUT);
    bool scl_changed = !!(old & I2C_CLK_OUT) != scl;
    bool sda_changed = !!(old & I2C_DATA_OUT) != sda;

    R(s, I2CCTL) = val & (I2C_CLK_OUT | I2C_DATA_OUT);
    if (!s->i2c) {
        s->i2c_sda = sda;
        return;
    }
    if (scl_changed && !scl) {
        s->i2c_sda = bitbang_i2c_set(&s->bbi2c, BITBANG_I2C_SCL, scl);
        scl_changed = false;
    }
    if (sda_changed) {
        s->i2c_sda = bitbang_i2c_set(&s->bbi2c, BITBANG_I2C_SDA, sda);
    }
    if (scl_changed) {
        s->i2c_sda = bitbang_i2c_set(&s->bbi2c, BITBANG_I2C_SCL, scl);
    }
}

static void x550_autoc_write(X550State *s, uint32_t val)
{
    uint32_t old = R(s, AUTOC);

    R(s, AUTOC) = val & ~AUTOC_AN_RESTART;
    if (x550_is_sfp(s) &&
        ((val & AUTOC_AN_RESTART) || AUTOC_LMS(old) != AUTOC_LMS(val))) {
        x550_restart_autoneg(s);
    }
}

static uint64_t x550_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    X550State *s = opaque;
    uint32_t val;

    addr &= ~3ULL;
    switch (addr) {
    case CTRL:
        val = R(s, CTRL) & ~(CTRL_RST | CTRL_LNK_RST);
        break;
    case STATUS:
        val = (R(s, STATUS) & ~STATUS_GIO) |
              ((R(s, CTRL) & CTRL_GIO_DIS) ? 0 : STATUS_GIO);
        break;
    case EICR:
        val = x550_eicr(s);
        /* Clear on read (legacy/MSI: the ISR reads it; MSI-X drivers read EICS). */
        s->vcause &= ~(uint64_t)EICR_RTX_QUEUE;
        s->ocause = 0;
        s->osignalled = 0;
        x550_update_irq(s);
        break;
    case EICS:
        val = x550_eicr(s);
        break;
    case EIMS:
    case EIMC:
        val = x550_eims(s);
        break;
    case EIAM:
        val = (uint32_t)(s->viam & EICR_RTX_QUEUE) | s->oiam;
        break;
    case EICS_EX0:
    case EICS_EX0 + 4:
        val = s->vcause >> (addr == EICS_EX0 ? 0 : 32);
        break;
    case EIMS_EX0:
    case EIMS_EX0 + 4:
    case EIMC_EX0:
    case EIMC_EX0 + 4:
        val = s->vmask >> ((addr & 4) ? 32 : 0);
        break;
    case EIAM_EX0:
    case EIAM_EX0 + 4:
        val = s->viam >> ((addr & 4) ? 32 : 0);
        break;
    case LINKS:
        val = x550_links(s);
        break;
    case ESDP:
        val = x550_esdp_read(s);
        break;
    case I2CCTL:
        val = R(s, I2CCTL);
        if (x550_is_82599(s)) {
            /* no clock stretching: SCL reads back as driven */
            val |= ((val & I2C_CLK_OUT) ? I2C_CLK_IN : 0) |
                   (s->i2c_sda ? I2C_DATA_IN : 0);
        }
        break;
    case ANLP1:
        val = R(s, ANLP1) | (x550_is_82599(s) ? ANLP1_AN_STATE : 0);
        break;
    case EEC:
        val = R(s, EEC) | (s->spi_do ? EEC_DO : 0);
        break;
    case RDRXCTL:
        val = R(s, RDRXCTL) | RDRXCTL_DMAIDONE;
        break;
    case SECTXSTAT:
    case SECRXSTAT:
        val = R(s, addr) | 1;   /* security block idle and ready */
        break;
    case SWSM:
        /* SMBI reads as the old value and is then set: the driver semaphore. */
        val = R(s, SWSM);
        R(s, SWSM) |= SWSM_SMBI;
        break;
    case HICR:
        val = R(s, HICR) | HICR_EN;
        break;
    default:
        val = R(s, addr);
        if (x550_is_stat(addr)) {
            if (x550_is_stat_hi(addr)) {
                R(s, addr) = 0;
                R(s, addr - 4) = 0;
            } else if (!x550_is_stat_lo(addr)) {
                R(s, addr) = 0;
            }
        }
        break;
    }
    trace_x550_mmio_read(addr, val);
    return val;
}

static int x550_txq_of(hwaddr addr, int off)
{
    if (addr >= TXQ_BASE && addr < TXQ_BASE + X550_NUM_QUEUES * 0x40 &&
        (addr & 0x3f) == off) {
        return (addr - TXQ_BASE) >> 6;
    }
    return -1;
}

static int x550_rxq_of(hwaddr addr, int off)
{
    if (addr >= RXQ_BASE && addr < RXQ_BASE + X550_NUM_QUEUES * 0x40 &&
        (addr & 0x3f) == off) {
        return (addr - RXQ_BASE) >> 6;
    }
    return -1;
}

static void x550_mmio_write(void *opaque, hwaddr addr, uint64_t val64, unsigned size)
{
    X550State *s = opaque;
    uint32_t val = val64;
    int q;

    addr &= ~3ULL;
    trace_x550_mmio_write(addr, val);
    if (addr >= RAL_ALT && addr < RAL_ALT + 16 * 8) {
        addr = RAL0 + (addr - RAL_ALT);
    }

    switch (addr) {
    case CTRL:
        if (val & CTRL_RST) {
            trace_x550_reset();
            x550_reset(s);
            R(s, CTRL) = val & ~(CTRL_RST | CTRL_LNK_RST);
            return;
        }
        if (val & CTRL_LNK_RST) {
            x550_restart_autoneg(s);
        }
        R(s, CTRL) = val & ~CTRL_LNK_RST;
        return;
    case STATUS:
    case LINKS:
        return;
    case ESDP:
        x550_esdp_write(s, val);
        return;
    case I2CCTL:
        if (x550_is_82599(s)) {
            x550_i2cctl_write(s, val);
            return;
        }
        break;
    case AUTOC:
        if (x550_is_82599(s)) {
            x550_autoc_write(s, val);
            return;
        }
        break;
    case EICR:
        s->vcause &= ~(uint64_t)(val & EICR_RTX_QUEUE);
        s->ocause &= ~(val & 0xffff0000u);
        s->osignalled &= s->ocause;
        x550_update_irq(s);
        return;
    case EICS:
        s->vcause |= val & EICR_RTX_QUEUE;
        s->ocause |= val & 0xffff0000u;
        x550_update_irq(s);
        return;
    case EIMS:
        s->vmask |= val & EICR_RTX_QUEUE;
        s->omask |= val & 0xffff0000u;
        if (val & 0xffff0000u) {
            s->osignalled &= ~(val & 0xffff0000u);
        }
        x550_update_irq(s);
        return;
    case EIMC:
        s->vmask &= ~(uint64_t)(val & EICR_RTX_QUEUE);
        s->omask &= ~(val & 0xffff0000u);
        x550_update_irq(s);
        return;
    case EIAM:
        s->viam = (s->viam & ~(uint64_t)EICR_RTX_QUEUE) | (val & EICR_RTX_QUEUE);
        s->oiam = val & 0xffff0000u;
        return;
    case EICS_EX0:
    case EICS_EX0 + 4:
        s->vcause |= (uint64_t)val << ((addr & 4) ? 32 : 0);
        x550_update_irq(s);
        return;
    case EIMS_EX0:
    case EIMS_EX0 + 4:
        s->vmask |= (uint64_t)val << ((addr & 4) ? 32 : 0);
        x550_update_irq(s);
        return;
    case EIMC_EX0:
    case EIMC_EX0 + 4:
        s->vmask &= ~((uint64_t)val << ((addr & 4) ? 32 : 0));
        x550_update_irq(s);
        return;
    case EIAM_EX0:
        s->viam = (s->viam & ~0xffffffffULL) | val;
        return;
    case EIAM_EX0 + 4:
        s->viam = (s->viam & 0xffffffffULL) | ((uint64_t)val << 32);
        return;
    case GPIE:
        R(s, GPIE) = val;
        x550_update_irq(s);
        return;
    case MSCA:
        x550_set_msca(s, val);
        return;
    case EERD:
        if (val & EERD_START) {
            uint32_t w = (val >> 2) & 0x3fff;

            R(s, EERD) = ((uint32_t)x550_nvm_read(s, w) << 16) | (w << 2) | EERD_DONE;
        } else {
            R(s, EERD) = val;
        }
        return;
    case EEC:
        x550_eec_write(s, val);
        return;
    case HICR:
        R(s, HICR) = (val & ~HICR_SV) | HICR_EN;
        if (val & HICR_C) {
            x550_host_command(s);
        }
        return;
    case RXCTRL:
        R(s, RXCTRL) = val;
        x550_start_recv(s);
        return;
    case DMATXCTL:
        R(s, DMATXCTL) = val;
        if (val & DMATXCTL_TE) {
            for (q = 0; q < X550_NUM_QUEUES; q++) {
                x550_start_xmit(s, q);
            }
        }
        return;
    }

    if (addr >= SRRCTL_ALT && addr < SRRCTL_ALT + 16 * 4) {
        R(s, x550_rxq_reg((addr - SRRCTL_ALT) >> 2, Q_SRRCTL)) = val;
        return;
    }
    if ((q = x550_txq_of(addr, Q_T)) >= 0) {
        R(s, addr) = val & 0xffff;
        x550_start_xmit(s, q);
        return;
    }
    if ((q = x550_txq_of(addr, Q_DCTL)) >= 0) {
        R(s, addr) = val;
        if (val & XDCTL_ENABLE) {
            x550_start_xmit(s, q);
        } else {
            s->tx[q].first = true;
            s->tx[q].skip = false;
        }
        return;
    }
    if ((q = x550_rxq_of(addr, Q_T)) >= 0) {
        R(s, addr) = val & 0xffff;
        x550_start_recv(s);
        return;
    }
    if ((q = x550_rxq_of(addr, Q_DCTL)) >= 0) {
        R(s, addr) = val;
        x550_start_recv(s);
        return;
    }
    if (x550_is_stat(addr)) {
        return;         /* read-only counters */
    }
    if (addr == SWFW_SYNC || addr == SWSM || addr == FWSM ||
        (addr >= FLEX_MNG && addr <= FLEX_MNG_END)) {
        R(s, addr) = val;
        return;
    }
    R(s, addr) = val;
}

static uint32_t x550_srrctl_read_alias(X550State *s, hwaddr addr)
{
    return R(s, x550_rxq_reg((addr - SRRCTL_ALT) >> 2, Q_SRRCTL));
}

static uint64_t x550_mmio_read_top(void *opaque, hwaddr addr, unsigned size)
{
    X550State *s = opaque;

    addr &= ~3ULL;
    if (addr >= SRRCTL_ALT && addr < SRRCTL_ALT + 16 * 4) {
        return x550_srrctl_read_alias(s, addr);
    }
    if (addr >= RAL_ALT && addr < RAL_ALT + 16 * 8) {
        addr = RAL0 + (addr - RAL_ALT);
    }
    return x550_mmio_read(opaque, addr, size);
}

static const MemoryRegionOps x550_mmio_ops = {
    .read = x550_mmio_read_top,
    .write = x550_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/* ------------------------------------------------------- Variants */

static bool x550_set_variant(X550State *s, Error **errp)
{
    switch (s->device_id) {
    case X550_DEV_ID_X550T:
    case X550_DEV_ID_X550T1:
        s->mac_type = X550_MAC_X550;
        s->phy_kind = X550_PHY_AQ;
        break;
    case X550_DEV_ID_X540T:
    case X550_DEV_ID_X540T1:
        s->mac_type = X550_MAC_X540;
        s->phy_kind = X550_PHY_AQ;
        break;
    case X550_DEV_ID_82599_SFP:
    case X550_DEV_ID_82599EN_SFP:
    case X550_DEV_ID_82599_SF2:
        s->mac_type = X550_MAC_82599;
        s->phy_kind = X550_PHY_NONE;
        break;
    case X550_DEV_ID_82599_T3:
        s->mac_type = X550_MAC_82599;
        s->phy_kind = X550_PHY_TN;
        break;
    case X550_DEV_ID_82599_XAUI:
        s->mac_type = X550_MAC_82599;
        s->phy_kind = X550_PHY_EXT;
        break;
    default:
        error_setg(errp, "x550: device-id 0x%04x is not modelled (0x1563 0x15d1 "
                   "0x1528 0x1560 0x10fb 0x1557 0x154d 0x151c 0x10fc)",
                   s->device_id);
        return false;
    }
    s->sfp = X550_SFP_NONE;
    if (x550_is_sfp(s)) {
        if (!s->sfp_str || !strcmp(s->sfp_str, "sr")) {
            s->sfp = X550_SFP_SR;
        } else if (!strcmp(s->sfp_str, "da")) {
            s->sfp = X550_SFP_DA;
        } else if (strcmp(s->sfp_str, "none")) {
            error_setg(errp, "x550: sfp must be sr, da or none");
            return false;
        }
    }
    return true;
}

static void x550_sff_string(uint8_t *dst, const char *str, size_t len)
{
    size_t n = MIN(strlen(str), len);

    memset(dst, ' ', len);
    memcpy(dst, str, n);
}

/*
 * The module's SFF-8472 serial ID (0xA0) and diagnostics (0xA2).  The optic
 * reports Intel's OUI as Intel-branded dual-rate SR optics do: Linux ixgbe
 * refuses other optics on the 82599 unless the NVM allows any module (OpenBSD
 * accepts any).  Any DA cable is accepted, so the cable is QEMU's own.
 */
static void x550_sfp_build(X550State *s)
{
    uint8_t *a0 = s->sff_a0, *a2 = s->sff_a2;
    char serial[17];
    uint8_t sum;
    int i;

    memset(a0, 0, SFF_SIZE);
    memset(a2, 0, SFF_SIZE);
    snprintf(serial, sizeof(serial), "QEMU%02X%02X%02X", s->conf.macaddr.a[3],
             s->conf.macaddr.a[4], s->conf.macaddr.a[5]);
    a0[0] = 0x03;                       /* identifier: SFP/SFP+ */
    a0[1] = 0x04;                       /* serial ID over two-wire */
    a0[11] = 0x06;                      /* encoding: 64B/66B */
    a0[12] = 0x67;                      /* nominal rate 10.3 GBd, in 100 MBd */
    x550_sff_string(a0 + 68, serial, 16);
    x550_sff_string(a0 + 84, "261214", 8);  /* date code YYMMDD */
    if (s->sfp == X550_SFP_SR) {
        a0[2] = 0x07;                   /* connector: LC */
        a0[3] = 0x10;                   /* 10GBASE-SR */
        a0[6] = 0x01;                   /* 1000BASE-SX */
        a0[16] = 8;                     /* OM2: 80 m, in 10 m */
        a0[17] = 3;                     /* OM1: 30 m */
        a0[19] = 30;                    /* OM3: 300 m */
        x550_sff_string(a0 + 20, "Intel Corp", 16);
        a0[37] = 0x00;                  /* vendor OUI */
        a0[38] = 0x1b;
        a0[39] = 0x21;
        x550_sff_string(a0 + 40, "FTLX8571D3BCV-IT", 16);
        x550_sff_string(a0 + 56, "A", 4);
        a0[60] = 850 >> 8;              /* wavelength, nm */
        a0[61] = 850 & 0xff;
        a0[65] = 0x1a;                  /* TX_DISABLE, TX_FAULT, RX_LOS */
        a0[92] = 0x68;                  /* DDM, internally calibrated */
        a0[93] = 0xf0;                  /* alarms, soft TX_DISABLE etc. */
        a0[94] = 0x03;                  /* SFF-8472 rev 10.2 */
        /* Diagnostics: 35 C, 3.30 V, 6 mA bias, -3 dBm out, -4 dBm in */
        a2[96] = 35;
        a2[98] = 33000 >> 8;
        a2[99] = 33000 & 0xff;
        a2[100] = 3000 >> 8;
        a2[101] = 3000 & 0xff;
        a2[102] = 5012 >> 8;
        a2[103] = 5012 & 0xff;
        a2[104] = 3981 >> 8;
        a2[105] = 3981 & 0xff;
    } else {
        a0[2] = 0x21;                   /* connector: copper pigtail */
        a0[8] = 0x04;                   /* SFP+ passive cable */
        a0[18] = 3;                     /* copper length, m */
        x550_sff_string(a0 + 20, "QEMU", 16);
        a0[37] = 0x52;                  /* vendor OUI: QEMU's */
        a0[38] = 0x54;
        a0[39] = 0x00;
        x550_sff_string(a0 + 40, "QEMU-DAC-3M", 16);
        x550_sff_string(a0 + 56, "1", 4);
        a0[60] = 0x01;                  /* SFF-8431 appendix E passive */
    }
    for (sum = 0, i = 0; i < 63; i++) {
        sum += a0[i];
    }
    a0[63] = sum;                       /* CC_BASE */
    for (sum = 0, i = 64; i < 95; i++) {
        sum += a0[i];
    }
    a0[95] = sum;                       /* CC_EXT */
}

static void x550_sfp_realize(X550State *s)
{
    if (!x550_is_sfp(s)) {
        return;
    }
    s->i2c = i2c_init_bus(DEVICE(s), "sfp-i2c");
    bitbang_i2c_init(&s->bbi2c, s->i2c);
    s->i2c_sda = true;
    if (s->sfp == X550_SFP_NONE) {
        return;                         /* empty cage: nothing answers */
    }
    x550_sfp_build(s);
    smbus_eeprom_init_one(s->i2c, 0x50, s->sff_a0);
    smbus_eeprom_init_one(s->i2c, 0x51, s->sff_a2);
}

/* ---------------------------------------------------------------- PCI */

static void x550_write_config(PCIDevice *dev, uint32_t addr, uint32_t val, int len)
{
    X550State *s = X550(dev);

    pci_default_write_config(dev, addr, val, len);
    pcie_cap_flr_write_config(dev, addr, val, len);
    if (range_covers_byte(addr, len, PCI_COMMAND) &&
        (dev->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        x550_start_recv(s);
    }
}

static NetClientInfo x550_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = x550_nc_can_receive,
    .receive = x550_nc_receive,
    .receive_iov = x550_nc_receive_iov,
    .link_status_changed = x550_nc_link_status_changed,
};

static void x550_pci_realize(PCIDevice *pd, Error **errp)
{
    X550State *s = X550(pd);
    DeviceState *dev = DEVICE(pd);
    const uint8_t *m;
    uint64_t dsn;
    int i, ret;

    if (!x550_set_variant(s, errp)) {
        return;
    }
    pd->config_write = x550_write_config;
    pci_config_set_device_id(pd->config, s->device_id);
    pci_config_set_revision(pd->config, s->revision);
    pci_set_word(pd->config + PCI_SUBSYSTEM_VENDOR_ID, PCI_VENDOR_ID_INTEL);
    pci_set_word(pd->config + PCI_SUBSYSTEM_ID, 0x0001);
    pd->config[PCI_CACHE_LINE_SIZE] = 0x10;
    pd->config[PCI_INTERRUPT_PIN] = 1;

    memory_region_init_io(&s->mmio, OBJECT(s), &x550_mmio_ops, s,
                          "x550-mmio", X550_MMIO_SIZE);
    pci_register_bar(pd, X550_MMIO_IDX,
                     PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64,
                     &s->mmio);
    memory_region_init(&s->msix, OBJECT(s), "x550-msix", X550_MSIX_SIZE);
    pci_register_bar(pd, X550_MSIX_IDX,
                     PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64,
                     &s->msix);

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    m = s->conf.macaddr.a;

    /*
     * Capabilities where the 82599 family has them: the drivers read the
     * MSI-X table size at 0x72 and PCIe registers at 0xa0 + n directly.
     */
    if (pcie_endpoint_cap_init(pd, 0xa0) < 0) {
        error_setg(errp, "x550: PCIe capability failed");
        return;
    }
    ret = msix_init(pd, X550_MSIX_VECTORS, &s->msix, X550_MSIX_IDX, 0,
                    &s->msix, X550_MSIX_IDX, 0x2000, 0x70, errp);
    if (ret < 0) {
        return;
    }
    for (i = 0; i < X550_MSIX_VECTORS; i++) {
        msix_vector_use(pd, i);
    }
    ret = msi_init(pd, 0x50, 1, true, true, NULL);
    if (ret) {
        qemu_log_mask(LOG_UNIMP, "x550: no MSI (%d)\n", ret);
    }
    if (pci_pm_init(pd, 0x40, errp) < 0) {
        return;
    }
    pci_set_word(pd->config + 0x40 + PCI_PM_PMC, PCI_PM_CAP_VER_1_1 | PCI_PM_CAP_DSI);
    pcie_cap_flr_init(pd);
    if (pcie_aer_init(pd, 1, 0x100, 0x40, errp) < 0) {
        return;
    }
    dsn = ((uint64_t)m[0] << 56) | ((uint64_t)m[1] << 48) |
          ((uint64_t)m[2] << 40) | (0xfffeULL << 24) |
          ((uint64_t)m[3] << 16) | ((uint64_t)m[4] << 8) | m[5];
    pcie_dev_ser_num_init(pd, 0x140, dsn);

    s->nic = qemu_new_nic(&x550_net_info, &s->conf, object_get_typename(OBJECT(s)),
                          dev->id, &dev->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);

    for (i = 0; i < X550_MSIX_VECTORS; i++) {
        s->vec[i].s = s;
        s->vec[i].idx = i;
        s->vec[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, x550_vector_timer, &s->vec[i]);
    }
    s->autoneg_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, x550_autoneg_done, s);
    for (i = 0; i < X550_NUM_QUEUES; i++) {
        net_tx_pkt_init(&s->tx[i].pkt, X550_MAX_TX_FRAGS);
    }
    net_rx_pkt_init(&s->rx_pkt);
    x550_sfp_realize(s);
    x550_nvm_init(s);
    x550_reset(s);
}

static void x550_pci_uninit(PCIDevice *pd)
{
    X550State *s = X550(pd);
    int i;

    for (i = 0; i < X550_MSIX_VECTORS; i++) {
        timer_free(s->vec[i].timer);
    }
    timer_free(s->autoneg_timer);
    for (i = 0; i < X550_NUM_QUEUES; i++) {
        net_tx_pkt_uninit(s->tx[i].pkt);
    }
    net_rx_pkt_uninit(s->rx_pkt);
    pcie_aer_exit(pd);
    pcie_cap_exit(pd);
    qemu_del_nic(s->nic);
    msix_unuse_all_vectors(pd);
    msix_uninit(pd, &s->msix, &s->msix);
    msi_uninit(pd);
}

static void x550_reset_hold(Object *obj, ResetType type)
{
    X550State *s = X550(obj);

    if (s->i2c) {
        /* a bus reset ends any transfer the guest left half done */
        if (s->bbi2c.current_addr >= 0) {
            i2c_end_transfer(s->i2c);
        }
        bitbang_i2c_init(&s->bbi2c, s->i2c);
        s->i2c_sda = true;
    }
    x550_reset(s);
}

static const VMStateDescription x550_vmstate = {
    .name = "x550",
    .unmigratable = 1,
};

static const Property x550_properties[] = {
    DEFINE_NIC_PROPERTIES(X550State, conf),
    DEFINE_PROP_UINT16("device-id", X550State, device_id, X550_DEV_ID_X550T),
    DEFINE_PROP_UINT8("revision", X550State, revision, 1),
    DEFINE_PROP_UINT32("speed", X550State, max_speed, 10000),
    DEFINE_PROP_STRING("sfp", X550State, sfp_str),
};

static void x550_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    PCIDeviceClass *c = PCI_DEVICE_CLASS(klass);

    c->realize = x550_pci_realize;
    c->exit = x550_pci_uninit;
    c->vendor_id = PCI_VENDOR_ID_INTEL;
    c->device_id = X550_DEV_ID_X550T;
    c->revision = 1;
    c->romfile = NULL;
    c->class_id = PCI_CLASS_NETWORK_ETHERNET;

    rc->phases.hold = x550_reset_hold;
    dc->desc = "Intel X550/X540/82599 10GbE Ethernet controller";
    dc->vmsd = &x550_vmstate;
    device_class_set_props(dc, x550_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static void x550_instance_init(Object *obj)
{
    X550State *s = X550(obj);

    device_add_bootindex_property(obj, &s->conf.bootindex, "bootindex",
                                  "/ethernet-phy@0", DEVICE(obj));
}

static const TypeInfo x550_info = {
    .name = TYPE_X550,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(X550State),
    .class_init = x550_class_init,
    .instance_init = x550_instance_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { }
    },
};

/* "x520": the 82599 SFP+ card (X520-DA2/SR2): x550 with device-id 0x10fb */
static void x520_instance_init(Object *obj)
{
    X550(obj)->device_id = X550_DEV_ID_82599_SFP;
}

static void x520_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *c = PCI_DEVICE_CLASS(klass);

    c->device_id = X550_DEV_ID_82599_SFP;
    dc->desc = "Intel 82599 (X520) 10GbE SFP+ Ethernet controller";
}

static const TypeInfo x520_info = {
    .name = TYPE_X520,
    .parent = TYPE_X550,
    .instance_init = x520_instance_init,
    .class_init = x520_class_init,
};

static void x550_register_types(void)
{
    type_register_static(&x550_info);
    type_register_static(&x520_info);
}

type_init(x550_register_types)
