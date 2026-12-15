/*
 * QEMU Intel I219-LM (PCH-integrated LAN) emulation
 *
 * The I217/I218/I219 are the MAC half of the LAN on Intel's desktop and
 * mobile chipsets ("PCH LAN"), paired with an external "HV"-family PHY
 * reached over a Kumeran/SMBus interconnect. The MAC's descriptor and DMA
 * design is the 82574's, so the data path, interrupt moderation and
 * statistics are e1000e_core's. This file adds what the 82574 does not
 * have:
 *
 *  - the software/firmware semaphores (EXTCNF_CTRL.SWFLAG, FWSM, H2ME) and a
 *    small management engine that answers the ULP handshake;
 *  - the PCH PHY: two MDIO addresses, paged registers (page select in
 *    register 31 as page << 5), the port-control pages 768-799, the
 *    wake-up page 800 behind its address/data opcodes, the EMI space behind
 *    page 0 registers 16/17, K1 and ULP state, and the rule that the PHY
 *    only answers MDIO when the MAC and PHY agree on PCIe or SMBus mode;
 *  - LANPHYPC power cycling (CTRL.LANPHYPC_OVERRIDE/VALUE, CTRL_EXT.LPCD);
 *  - the MAC/PHY interconnect switch (CTRL_EXT.FORCE_SMBUS, CV_SMB_CTRL);
 *  - the FEXTNVM* and other PCH-only MAC registers, the Kumeran registers;
 *  - the NVM: the MAC address and settings live in the GbE region of the
 *    platform SPI flash, reached through the flash registers (BAR1 on Lynx
 *    Point, BAR0 + 0xE000 from Sunrise Point on), not an EEPROM.
 *
 * At reset the device is left as platform firmware leaves it: PHY powered,
 * configured and out of ULP, the interconnect in PCIe mode, link up.
 *
 * The device-id also selects the two generations before Lynx Point, which
 * have the same MAC and flash interface (BAR1) but their own PHYs and no ULP:
 * the 82579LM/V (PCH2, Cougar/Panther Point, 0x1502/0x1503, "Lewisville"
 * PHY) and the 82577LM/LC and 82578DM/DC (PCH, Ibex Peak, 0x10ea/0x10eb and
 * 0x10ef/0x10f0). The 82577 and 82579 PHYs are register compatible with the
 * I217's for what drivers use (EMI port, status 2 in register 26); the 82578
 * is a Marvell-style PHY with its copper status in register 17. Without ULP,
 * the only state in which their PHY ignores MDIO is the interconnect left in
 * SMBus mode after Sx (`smbus=on`), which only a LANPHYPC power cycle clears.
 *
 * The device-id also selects the I219 generations after Cannon/Comet Point,
 * which keep Sunrise Point's MAC, PHY and flash but need workaround bits
 * that their drivers set (Linux e1000e's ich8lan.c, OpenBSD em(4)'s
 * if_em_hw.c): Tiger Point (TGP) and later must not gate the DMA clock
 * (FFLT_DBG bit 12, a packet-loss erratum); Meteor Point (MTP) and later move
 * the Kumeran K1 power-down state to P1 (FEXTNVM12) and lengthen the PHY's K1
 * exit timeout (PHY page 770 register 21); Panther Point (PTP) and later come
 * out of reset with dynamic power gating on (CTRL_EXT.DPG_EN), which drivers
 * turn off. The model does nothing with these bits, so it checks them
 * instead: when a driver enables receive with a generation's bit not set, it
 * says so as a guest error, once per MAC reset.
 *
 * Copyright (c) 2026 The Anathema authors
 *
 * Based on e1000e.c, which is
 * Copyright (c) 2015 Ravello Systems LTD (http://ravellosystems.com)
 * Developed by Daynix Computing LTD (http://www.daynix.com)
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, see <http://www.gnu.org/licenses/>.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "net/eth.h"
#include "net/net.h"
#include "qemu/module.h"
#include "qemu/range.h"
#include "system/system.h"
#include "hw/core/hw-error.h"
#include "hw/net/mii.h"
#include "hw/pci/msi.h"
#include "hw/pci/pci_device.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#include "e1000_common.h"
#include "e1000x_common.h"
#include "e1000e_core.h"

#include "trace.h"
#include "qapi/error.h"
#include "qom/object.h"

#define TYPE_I219 "i219"
OBJECT_DECLARE_SIMPLE_TYPE(I219State, I219)

/* ---- PCH-only MAC registers (byte offsets in BAR0) */
#define I219_FEXTNVM6       0x00010     /* EECD on the 82574 */
#define I219_FEXTNVM5       0x00014     /* EERD on the 82574 */
#define I219_STRAP          0x0000C
#define I219_FEXTNVM4       0x00024
#define I219_FEXTNVM        0x00028     /* FCAL on the 82574 */
#define I219_KMRNCTRLSTA    0x00034
#define I219_FEXTNVM3       0x0003C
#define I219_FEXTNVM7       0x000E4
#define I219_LTRV           0x000F8
#define I219_PHY_CTRL       0x00F10     /* POEMB on the 82574 */
#define I219_IOSFPC         0x00F28
#define I219_PBECCSTS       0x0100C
#define I219_KABGTXD        0x03004
#define I219_H2ME           0x05B50     /* SWSM on the 82574 */
#define I219_FWSM           0x05B54
#define I219_EXFWSM         0x05B58
#define I219_FEXTNVM8       0x05BB0
#define I219_FEXTNVM9       0x05BB4
#define I219_FEXTNVM11      0x05BBC
#define I219_FEXTNVM12      0x05BC0
#define I219_FFLT_DBG       0x05F04
#define FFLT_DBG_DONT_GATE_WAKE_DMA_CLK  0x1000      /* TGP+ */
#define FEXTNVM12_PHYPD_CTRL_MASK        0x00C00000  /* MTP+: K1 power-down state */
#define FEXTNVM12_PHYPD_CTRL_P1          0x00800000
#define PHY_TIMEOUTS_PAGE   770         /* MTP+: register 21, K1 exit timeout in bits 11:6 */
#define PHY_TIMEOUTS_REG    21
#define PHY_TIMEOUTS_K1_EXIT_MASK        0x0FC0
#define PHY_TIMEOUTS_K1_EXIT_WANT        0x0F00
#define I219_FCRTV_PCH      0x05F40
#define I219_PCH_RAICC0     0x05F50
#define I219_FLASH_BASE     0x0E000     /* SPT+: GbE flash registers in BAR0 */
#define I219_FLASH_REGS     0x100

/* MTA: the PCH has 32 entries hashed on 10 bits, the 82574 core 128 on 12 */
#define I219_MTA_REGS       32

#define CTRL_LANPHYPC_OVERRIDE  0x00010000
#define CTRL_LANPHYPC_VALUE     0x00020000
#define CTRL_EXT_LPCD           0x00000004
#define CTRL_EXT_DPG_EN         0x00000008  /* PTP+: dynamic power gating, 1 at reset */
#define CTRL_EXT_FORCE_SMBUS    0x00000800

#define FWSM_RSPCIPHY       0x00000040
#define FWSM_ULP_CFG_DONE   0x00000400
#define FWSM_FW_VALID       0x00008000
#define H2ME_ULP            0x00000800
#define H2ME_ENFORCE        0x00001000

#define KMRN_OFFSET_MASK    0x001F0000
#define KMRN_OFFSET_SHIFT   16
#define KMRN_REN            0x00200000
#define KMRN_K1_CONFIG      0x7
#define KMRN_K1_ENABLE      0x0002

/* ---- GbE flash registers (offsets from the flash register base) */
#define FL_GFPREG           0x00
#define FL_HSFSTS           0x04        /* 16 bits; HSFCTL is the upper half */
#define FL_HSFCTL           0x06
#define FL_FADDR            0x08
#define FL_FDATA0           0x10
#define FL_PR0              0x74

#define HSFSTS_FDONE        0x0001
#define HSFSTS_FCERR        0x0002
#define HSFSTS_DAEL         0x0004
#define HSFSTS_BERASE_4K    (1 << 3)
#define HSFSTS_SCIP         0x0020
#define HSFSTS_FDV          0x4000
#define HSFCTL_FGO          0x0001
#define HSFCTL_CYCLE(c)     (((c) >> 1) & 3)
#define HSFCTL_FDBC(c)      (((c) >> 8) & 3)
#define FL_CYCLE_READ       0
#define FL_CYCLE_WRITE      2
#define FL_CYCLE_ERASE      3

/* GbE region: two banks of 4 KiB (2048 words each, the shadow RAM size) */
#define I219_NVM_BANK_BYTES 4096
#define I219_NVM_BYTES      (2 * I219_NVM_BANK_BYTES)
#define I219_NVM_SIG_WORD   0x13
#define I219_NVM_CSUM_WORD  0x3F
#define I219_NVM_SUM        0xBABA

/* ---- PHY */
#define PHY_PAGE_SELECT     31
#define PHY_PAGE_SHIFT      5
#define PHY_ADDR_HI         1           /* port control pages 768 and up */
#define PHY_ADDR_COPPER     2
#define HV_PAGE_FIRST       768
#define HV_PAGES            32          /* 768..799 */
#define WUC_PAGE            800
#define WUC_ADDRESS_OPCODE  0x11
#define WUC_DATA_OPCODE     0x12
#define WUC_REGS            512
#define EMI_ADDR_REG        16
#define EMI_DATA_REG        17
#define PHY_STATUS_2        26          /* I82577_PHY_STATUS_2 / HV_M_STATUS */
#define PHY_DIAG_STATUS     31
#define I82577_PHY_CTRL_2_REG 18
#define EMI_SLOTS           32

#define HV_OEM_BITS_REG     25          /* page 768 */
#define HV_OEM_RESTART_AN   0x0400
#define CV_SMB_CTRL_PAGE    769
#define CV_SMB_CTRL_REG     23
#define CV_SMB_FORCE_SMBUS  0x0001
#define HV_PM_CTRL_PAGE     770
#define HV_PM_CTRL_REG      17
#define HV_PM_CTRL_K1       0x4000
#define ULP_CONFIG1_PAGE    779
#define ULP_CONFIG1_REG     16
#define ULP_START           0x0001
#define ULP_STICKY          0x0010
#define ULP_INBAND_EXIT     0x0020
#define ULP_RESET_TO_SMBUS  0x0100

#define I219_PHY_ID1        0x0154      /* the I217/I218/I219 PHY family */
#define I219_PHY_ID2        0x00A0

/* in order: code compares generations */
/* in order: comparisons like gen >= I219_SPT mean "Sunrise Point or later" */
enum I219Gen { I219_PCH, I219_PCH2, I219_LPT, I219_SPT, I219_TGP, I219_ADP, I219_MTP, I219_PTP };
enum I219PhyType { I219_PHY_I217, I219_PHY_82577, I219_PHY_82578, I219_PHY_82579 };

/* PHY identifiers (register 2, register 3 with the revision in bits 3:0) */
#define I82577_PHY_ID1      0x0154
#define I82577_PHY_ID2      0x0052      /* revision 2 */
#define I82578_PHY_ID1      0x004D
#define I82578_PHY_ID2      0xD041      /* revision 1 */
#define I82579_PHY_ID1      0x0154
#define I82579_PHY_ID2      0x0090

/* 82578 (Marvell-style) copper registers at MDIO address 2 */
#define I82578_PSSR         17          /* PHY specific status, BM_CS_STATUS */
#define I82578_PSSR_FDX     0x2000
#define I82578_PSSR_LINK    0x0400
#define I82578_PSSR_RESOLVED 0x0800
#define I82578_PSSR_1000    0x8000

/* NVM word 0x19 bit 6: checksum valid (before Lynx Point; word 3 bit 0 after) */
#define I219_NVM_INIT1_WORD 0x19
#define I219_NVM_INIT1_VALID_CSUM 0x0040

typedef struct I219Phy {
    uint16_t page;
    uint16_t copper[32];                /* MDIO address 2, registers 16-31 */
    uint16_t hv[HV_PAGES][32];          /* MDIO address 1, pages 768-799 */
    uint16_t wuc_addr;
    uint16_t wuc[WUC_REGS];             /* page 800 */
    uint16_t emi_addr;
    uint16_t emi_key[EMI_SLOTS];
    uint16_t emi_val[EMI_SLOTS];
    uint8_t emi_used;
    bool powered;                       /* LANPHYPC */
    bool ulp;
    bool smbus;                         /* before LPT: interconnect left in SMBus mode */
} I219Phy;

struct I219State {
    PCIDevice parent_obj;
    NICState *nic;
    NICConf conf;

    MemoryRegion mmio;
    MemoryRegion flash_bar;
    MemoryRegion io;

    uint32_t ioaddr;

    uint16_t device_id;
    uint8_t revision;
    uint16_t subsys_ven;
    uint16_t subsys;
    bool me;
    bool boot_ulp;
    bool flush_required;    /* test aid: report the SPT descriptor-ring hang */
    bool boot_smbus;
    enum I219Gen gen;
    enum I219PhyType phy_type;

    E1000ECore core;
    uint16_t phy0_defaults[E1000E_PHY_PAGE_SIZE];

    /* PCH MAC state that a MAC reset (CTRL.RST) does not touch */
    uint32_t fextnvm[13];
    uint32_t phy_ctrl, iosfpc, ltrv, pbeccsts, kabgtxd, exfwsm;
    uint32_t fflt_dbg, fcrtv_pch, raicc;
    bool gen_checked;                   /* the TGP+ workaround bits were looked at since the last MAC reset */
    uint32_t strap;
    uint32_t fwsm, h2me;
    uint32_t kmrn_latch;
    uint16_t kmrn[32];
    uint32_t mta[I219_MTA_REGS];
    bool lan_init_done;
    bool lpcd;
    bool hang_reported, hang_flushed;

    I219Phy phy;

    /* GbE flash region and its register interface */
    uint8_t nvm[I219_NVM_BYTES];
    uint16_t hsfsts, hsfctl;
    uint32_t faddr, fdata0, gfpreg, pr0;
};

#define I219_MMIO_SIZE      (128 * KiB)
#define I219_FLASH_SIZE     (4 * KiB)
#define I219_IO_SIZE        32

/* ---- helpers on the core */

static NetClientState *i219_nc(I219State *s)
{
    return qemu_get_queue(s->nic);
}

static void i219_raise(I219State *s, uint32_t cause)
{
    e1000e_core_write(&s->core, E1000_ICS, cause, 4);
}

static bool i219_phy_can_link(I219State *s)
{
    return s->phy.powered && !s->phy.ulp && !s->phy.smbus &&
           !(s->core.phy[0][MII_BMCR] & MII_BMCR_PDOWN);
}

static void i219_link_down(I219State *s)
{
    uint32_t old = s->core.mac[STATUS];

    timer_del(s->core.autoneg_timer);
    e1000x_update_regs_on_link_down(s->core.mac, s->core.phy[0]);
    s->core.phy[0][MII_BMSR] &= ~MII_BMSR_AN_COMP;
    if (s->core.mac[STATUS] != old) {
        i219_raise(s, E1000_ICR_LSC);
    }
}

/* the PHY renegotiates; e1000e_core's autoneg timer brings the link up */
static void i219_restart_an(I219State *s)
{
    if (!i219_phy_can_link(s)) {
        i219_link_down(s);
        return;
    }
    if (s->core.phy[0][MII_BMCR] & MII_BMCR_AUTOEN) {
        uint32_t old = s->core.mac[STATUS];
        s->core.phy[0][MII_BMSR] &= ~MII_BMSR_AN_COMP;
        e1000x_restart_autoneg(s->core.mac, s->core.phy[0],
                               s->core.autoneg_timer);
        if (s->core.mac[STATUS] != old) {
            i219_raise(s, E1000_ICR_LSC);
        }
    } else if (!i219_nc(s)->link_down) {
        e1000x_update_regs_on_link_up(s->core.mac, s->core.phy[0]);
        i219_raise(s, E1000_ICR_LSC);
    }
}

/* ---- PHY */

static uint16_t *i219_hv(I219State *s, int page, int reg)
{
    return &s->phy.hv[page - HV_PAGE_FIRST][reg];
}

static uint16_t *i219_emi(I219State *s, uint16_t addr, bool create)
{
    int i;

    for (i = 0; i < s->phy.emi_used; i++) {
        if (s->phy.emi_key[i] == addr) {
            return &s->phy.emi_val[i];
        }
    }
    if (!create || s->phy.emi_used == EMI_SLOTS) {
        return NULL;
    }
    s->phy.emi_key[s->phy.emi_used] = addr;
    s->phy.emi_val[s->phy.emi_used] = 0;
    return &s->phy.emi_val[s->phy.emi_used++];
}

/* the PHY's own registers after power-on or a hardware reset */
static void i219_phy_defaults(I219State *s)
{
    I219Phy *p = &s->phy;

    memcpy(s->core.phy[0], s->phy0_defaults, sizeof(s->phy0_defaults));
    p->page = 0;
    memset(p->copper, 0, sizeof(p->copper));
    memset(p->hv, 0, sizeof(p->hv));
    memset(p->wuc, 0, sizeof(p->wuc));
    p->wuc_addr = 0;
    p->emi_addr = 0;
    p->emi_used = 0;

    p->copper[I82577_PHY_CTRL_2_REG] = 0x0600;      /* auto MDI/MDIX */
    *i219_hv(s, HV_PM_CTRL_PAGE, HV_PM_CTRL_REG) = HV_PM_CTRL_K1;
    *i219_hv(s, HV_PAGE_FIRST, 30) = 0x0b04;        /* HV_LED_CONFIG */
    p->ulp = false;
    p->smbus = false;
}

static void i219_phy_hw_reset(I219State *s)
{
    trace_i219_phy_reset();
    i219_phy_defaults(s);
    s->lan_init_done = true;
    i219_restart_an(s);
}

static bool i219_phy_in_smbus(I219State *s)
{
    return s->phy.ulp ||
           (*i219_hv(s, CV_SMB_CTRL_PAGE, CV_SMB_CTRL_REG) & CV_SMB_FORCE_SMBUS);
}

/*
 * MDIO only works when the MAC and PHY agree on the interconnect mode. Before
 * Lynx Point the MAC cannot switch to SMBus (no CTRL_EXT.FORCE_SMBUS, no
 * CV_SMB_CTRL in the PHY): a PHY left in SMBus mode is unreachable until
 * LANPHYPC power cycles it.
 */
static bool i219_phy_reachable(I219State *s)
{
    bool mac_smbus = s->core.mac[CTRL_EXT] & CTRL_EXT_FORCE_SMBUS;

    if (s->gen < I219_LPT) {
        return s->phy.powered && !s->phy.smbus;
    }
    return s->phy.powered && mac_smbus == i219_phy_in_smbus(s);
}

static void i219_enter_ulp(I219State *s)
{
    if (!s->phy.ulp) {
        trace_i219_ulp(true);
        s->phy.ulp = true;
        *i219_hv(s, HV_PM_CTRL_PAGE, HV_PM_CTRL_REG) &= ~HV_PM_CTRL_K1;
        i219_link_down(s);
    }
}

static void i219_exit_ulp(I219State *s)
{
    if (s->phy.ulp) {
        trace_i219_ulp(false);
        s->phy.ulp = false;
        *i219_hv(s, CV_SMB_CTRL_PAGE, CV_SMB_CTRL_REG) &= ~CV_SMB_FORCE_SMBUS;
        i219_restart_an(s);
    }
}

static uint16_t i219_phy_status2(I219State *s)
{
    uint16_t bmsr = s->core.phy[0][MII_BMSR];
    uint16_t v = 0x0200;                            /* 1000 Mb/s */

    if (bmsr & MII_BMSR_LINK_ST) {
        v |= 0x0040;
    }
    if (bmsr & MII_BMSR_AN_COMP) {
        v |= 0x1000;
    }
    return v;
}

/* the 82578's PHY specific status: link, speed and duplex resolved */
static uint16_t i219_82578_pssr(I219State *s)
{
    if (!(s->core.phy[0][MII_BMSR] & MII_BMSR_LINK_ST)) {
        return 0;
    }
    return I82578_PSSR_LINK | I82578_PSSR_RESOLVED | I82578_PSSR_1000 |
           I82578_PSSR_FDX;
}

static uint16_t i219_phy_id(I219State *s, int reg)
{
    bool hi = reg == MII_PHYID1;

    switch (s->phy_type) {
    case I219_PHY_82577:
        return hi ? I82577_PHY_ID1 : I82577_PHY_ID2;
    case I219_PHY_82578:
        return hi ? I82578_PHY_ID1 : I82578_PHY_ID2;
    case I219_PHY_82579:
        return hi ? I82579_PHY_ID1 : I82579_PHY_ID2;
    default:
        return hi ? I219_PHY_ID1 : I219_PHY_ID2;
    }
}

static uint16_t i219_phy_read(I219State *s, int addr, int reg)
{
    I219Phy *p = &s->phy;
    int page = p->page;
    uint16_t *r;

    if (reg < 16) {
        switch (reg) {
        case MII_PHYID1:
        case MII_PHYID2:
            return i219_phy_id(s, reg);
        default:
            return s->core.phy[0][reg];
        }
    }

    if (addr == PHY_ADDR_COPPER && s->phy_type == I219_PHY_82578) {
        /* Marvell-style: 16 PSCR, 17 PSSR, 20 extended control, 29/30 debug port */
        return reg == I82578_PSSR ? i219_82578_pssr(s) : p->copper[reg];
    }
    if (addr == PHY_ADDR_COPPER) {
        switch (reg) {
        case EMI_DATA_REG:
            r = i219_emi(s, p->emi_addr, false);
            return r ? *r : 0;
        case PHY_STATUS_2:
            return i219_phy_status2(s);
        case PHY_DIAG_STATUS:
            return 0;
        default:
            return p->copper[reg];
        }
    }

    if (reg == PHY_PAGE_SELECT) {
        return p->page << PHY_PAGE_SHIFT;
    }
    if (page == 0) {
        page = HV_PAGE_FIRST;
    }
    if (page == WUC_PAGE) {
        if (reg == WUC_ADDRESS_OPCODE) {
            return p->wuc_addr;
        }
        if (reg == WUC_DATA_OPCODE) {
            return p->wuc_addr < WUC_REGS ? p->wuc[p->wuc_addr] : 0;
        }
        return 0;
    }
    if (page >= HV_PAGE_FIRST && page < HV_PAGE_FIRST + HV_PAGES) {
        return *i219_hv(s, page, reg);
    }
    qemu_log_mask(LOG_GUEST_ERROR, "i219: PHY read of unmapped page %d reg %d\n",
                  page, reg);
    return 0;
}

static void i219_phy_write_bmcr(I219State *s, uint16_t val)
{
    uint16_t old = s->core.phy[0][MII_BMCR];

    s->core.phy[0][MII_BMCR] = val & ~(0x3f | MII_BMCR_RESET |
                                       MII_BMCR_ANRESTART);

    if ((val & MII_BMCR_PDOWN) && !(old & MII_BMCR_PDOWN)) {
        i219_link_down(s);
        return;
    }
    if ((!(val & MII_BMCR_PDOWN) && (old & MII_BMCR_PDOWN)) ||
        (val & (MII_BMCR_RESET | MII_BMCR_ANRESTART))) {
        i219_restart_an(s);
    }
}

static void i219_phy_write(I219State *s, int addr, int reg, uint16_t val)
{
    I219Phy *p = &s->phy;
    int page = p->page;
    uint16_t *r;

    if (reg == PHY_PAGE_SELECT) {
        p->page = val >> PHY_PAGE_SHIFT;
        return;
    }

    if (reg < 16) {
        switch (reg) {
        case MII_BMCR:
            i219_phy_write_bmcr(s, val);
            break;
        case MII_BMSR:
        case MII_PHYID1:
        case MII_PHYID2:
        case MII_ANLPAR:
        case MII_ANER:
        case MII_STAT1000:
        case MII_EXTSTAT:
            break;
        default:
            s->core.phy[0][reg] = val;
            break;
        }
        return;
    }

    if (addr == PHY_ADDR_COPPER && s->phy_type == I219_PHY_82578) {
        if (reg != I82578_PSSR) {
            p->copper[reg] = val;
        }
        return;
    }
    if (addr == PHY_ADDR_COPPER) {
        switch (reg) {
        case EMI_ADDR_REG:
            p->emi_addr = val;
            break;
        case EMI_DATA_REG:
            r = i219_emi(s, p->emi_addr, true);
            if (r) {
                *r = val;
            }
            break;
        case PHY_STATUS_2:
            break;
        default:
            p->copper[reg] = val;
            break;
        }
        return;
    }

    if (page == 0) {
        page = HV_PAGE_FIRST;
    }
    if (page == WUC_PAGE) {
        if (reg == WUC_ADDRESS_OPCODE) {
            p->wuc_addr = val;
        } else if (reg == WUC_DATA_OPCODE && p->wuc_addr < WUC_REGS) {
            p->wuc[p->wuc_addr] = val;
        }
        return;
    }
    if (page < HV_PAGE_FIRST || page >= HV_PAGE_FIRST + HV_PAGES) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "i219: PHY write of unmapped page %d reg %d\n", page, reg);
        return;
    }

    r = i219_hv(s, page, reg);
    if (page == HV_PAGE_FIRST && reg == HV_OEM_BITS_REG) {
        *r = val & ~HV_OEM_RESTART_AN;
        if (val & HV_OEM_RESTART_AN) {
            i219_restart_an(s);
        }
    } else if (page == ULP_CONFIG1_PAGE && reg == ULP_CONFIG1_REG &&
               s->gen >= I219_LPT) {
        *r = val & ~ULP_START;
        if (val & ULP_START) {
            if (val & (ULP_STICKY | ULP_RESET_TO_SMBUS | ULP_INBAND_EXIT)) {
                i219_enter_ulp(s);
            } else {
                i219_exit_ulp(s);
            }
        }
    } else {
        *r = val;
    }
}

static void i219_set_mdic(I219State *s, uint32_t val)
{
    int addr = (val & E1000_MDIC_PHY_MASK) >> E1000_MDIC_PHY_SHIFT;
    int reg = (val & E1000_MDIC_REG_MASK) >> E1000_MDIC_REG_SHIFT;
    uint16_t data = val & E1000_MDIC_DATA_MASK;
    bool ok = (addr == PHY_ADDR_HI || addr == PHY_ADDR_COPPER) &&
              i219_phy_reachable(s);

    if (!ok) {
        trace_i219_mdic_error(addr, reg, s->phy.powered,
                              s->phy.ulp || s->phy.smbus,
                              !!(s->core.mac[CTRL_EXT] & CTRL_EXT_FORCE_SMBUS));
        val = (val & ~E1000_MDIC_DATA_MASK) | 0xffff | E1000_MDIC_ERROR;
    } else if (val & E1000_MDIC_OP_READ) {
        data = i219_phy_read(s, addr, reg);
        trace_i219_phy_read(addr, s->phy.page, reg, data);
        val = (val & ~E1000_MDIC_DATA_MASK) | data;
    } else if (val & E1000_MDIC_OP_WRITE) {
        trace_i219_phy_write(addr, s->phy.page, reg, data);
        i219_phy_write(s, addr, reg, data);
    }
    s->core.mac[MDIC] = val | E1000_MDIC_READY;
    if (val & E1000_MDIC_INT_EN) {
        i219_raise(s, E1000_ICR_MDAC);
    }
}

/* ---- the management engine's half of the ULP handshake */

static void i219_set_h2me(I219State *s, uint32_t val)
{
    uint32_t old = s->h2me;

    s->h2me = val;
    if (!s->me || s->gen < I219_LPT) {
        return;
    }
    if ((val & H2ME_ULP) && !(old & H2ME_ULP)) {
        i219_enter_ulp(s);
        s->fwsm |= FWSM_ULP_CFG_DONE;
    } else if (!(val & H2ME_ULP) &&
               ((old & H2ME_ULP) || (s->fwsm & FWSM_ULP_CFG_DONE))) {
        /* "un-configure ULP mode in the PHY", as the host asked */
        *i219_hv(s, ULP_CONFIG1_PAGE, ULP_CONFIG1_REG) &=
            ~(ULP_STICKY | ULP_RESET_TO_SMBUS | ULP_INBAND_EXIT);
        i219_exit_ulp(s);
        s->fwsm &= ~FWSM_ULP_CFG_DONE;
    }
}

/* ---- Kumeran (MAC <-> PHY in-band link) registers */

static void i219_set_kmrn(I219State *s, uint32_t val)
{
    int off = (val & KMRN_OFFSET_MASK) >> KMRN_OFFSET_SHIFT;

    if (val & KMRN_REN) {
        s->kmrn_latch = (val & KMRN_OFFSET_MASK) | s->kmrn[off];
    } else {
        s->kmrn[off] = val & 0xffff;
        s->kmrn_latch = val & ~KMRN_REN;
    }
}

/* ---- GbE flash */

static uint32_t i219_flash_region_base(I219State *s)
{
    return s->gen < I219_SPT ? (s->gfpreg & 0x1fff) << 12 : 0;
}

static void i219_flash_cycle(I219State *s)
{
    int cycle = HSFCTL_CYCLE(s->hsfctl);
    int count = HSFCTL_FDBC(s->hsfctl) + 1;
    uint32_t base = i219_flash_region_base(s);
    uint32_t lin = s->faddr & 0xffffff;
    uint32_t off = lin - base;
    int i;

    s->hsfctl &= ~HSFCTL_FGO;
    s->hsfsts &= ~HSFSTS_SCIP;

    if (lin < base || off + count > I219_NVM_BYTES) {
        trace_i219_flash_cycle(cycle, lin, count, 0, false);
        s->hsfsts |= HSFSTS_FCERR | HSFSTS_FDONE;
        return;
    }

    switch (cycle) {
    case FL_CYCLE_READ:
        s->fdata0 = 0;
        for (i = 0; i < count; i++) {
            s->fdata0 |= (uint32_t)s->nvm[off + i] << (8 * i);
        }
        break;
    case FL_CYCLE_WRITE:
        for (i = 0; i < count; i++) {
            s->nvm[off + i] = s->fdata0 >> (8 * i);
        }
        break;
    case FL_CYCLE_ERASE:
        off &= ~(I219_NVM_BANK_BYTES - 1);
        memset(s->nvm + off, 0xff, I219_NVM_BANK_BYTES);
        break;
    default:
        s->hsfsts |= HSFSTS_FCERR | HSFSTS_FDONE;
        return;
    }
    trace_i219_flash_cycle(cycle, lin, count, s->fdata0, true);
    s->hsfsts |= HSFSTS_FDONE;
}

static uint32_t i219_flash_reg32(I219State *s, hwaddr off)
{
    switch (off) {
    case FL_GFPREG:
        return s->gen < I219_SPT ? s->gfpreg : 0;
    case FL_HSFSTS:
        return s->hsfsts | ((uint32_t)s->hsfctl << 16);
    case FL_FADDR:
        return s->faddr;
    case FL_FDATA0:
        return s->fdata0;
    case FL_PR0:
        return s->pr0;
    default:
        return 0;
    }
}

static uint64_t i219_flash_read(I219State *s, hwaddr off, unsigned size)
{
    uint32_t v = i219_flash_reg32(s, off & ~3);

    v >>= (off & 3) * 8;
    return size == 4 ? v : v & ((1u << (size * 8)) - 1);
}

static void i219_flash_write(I219State *s, hwaddr off, uint64_t val,
                             unsigned size)
{
    hwaddr reg = off & ~3;
    int shift = (off & 3) * 8;
    uint32_t mask = (size == 4 ? 0xffffffffu : ((1u << (size * 8)) - 1)) << shift;
    uint32_t v = (uint32_t)val << shift;

    switch (reg) {
    case FL_HSFSTS:
        if (mask & 0x0000ffff) {
            /* FDONE, FCERR and DAEL are write-one-to-clear */
            s->hsfsts &= ~(v & (HSFSTS_FDONE | HSFSTS_FCERR | HSFSTS_DAEL));
        }
        if (mask & 0xffff0000) {
            uint16_t m = mask >> 16;
            s->hsfctl = (s->hsfctl & ~m) | ((v >> 16) & m);
            if (s->hsfctl & HSFCTL_FGO) {
                i219_flash_cycle(s);
            }
        }
        break;
    case FL_FADDR:
        s->faddr = ((s->faddr & ~mask) | (v & mask)) & 0xffffff;
        break;
    case FL_FDATA0:
        s->fdata0 = (s->fdata0 & ~mask) | (v & mask);
        break;
    case FL_PR0:
        s->pr0 = (s->pr0 & ~mask) | (v & mask);
        break;
    case FL_GFPREG:
    default:
        break;
    }
}

static void i219_build_nvm(I219State *s, const uint8_t *macaddr)
{
    uint16_t w[64] = { 0 };
    uint16_t sum = 0;
    int i;

    for (i = 0; i < 3; i++) {
        w[i] = macaddr[2 * i] | (macaddr[2 * i + 1] << 8);
    }
    w[0x03] = 0x0801;           /* compatibility: bit 0 = checksum valid */
    w[0x04] = 0xffff;           /* LED configuration: use the default */
    w[0x08] = 0x1234;           /* PBA number */
    w[0x09] = 0x5678;
    w[0x0a] = 0x10c0;           /* init control 1 */
    w[0x0b] = s->subsys;
    w[0x0c] = s->subsys_ven;
    w[0x0d] = s->device_id;
    w[I219_NVM_SIG_WORD] = 0x8000 | 0x0045;     /* bank valid: bits 15:14 = 10b */
    w[0x1b] = 0x0001;           /* K1 enabled */
    if (s->gen < I219_LPT) {
        w[I219_NVM_INIT1_WORD] = I219_NVM_INIT1_VALID_CSUM;
    }
    for (i = 0; i < I219_NVM_CSUM_WORD; i++) {
        sum += w[i];
    }
    w[I219_NVM_CSUM_WORD] = I219_NVM_SUM - sum;

    memset(s->nvm, 0xff, sizeof(s->nvm));
    for (i = 0; i < 64; i++) {
        s->nvm[2 * i] = w[i];
        s->nvm[2 * i + 1] = w[i] >> 8;
    }
}

/* ---- the PCH register file around e1000e_core */

static uint32_t *i219_plain_reg(I219State *s, hwaddr off)
{
    switch (off) {
    case I219_FEXTNVM:      return &s->fextnvm[1];
    case I219_FEXTNVM3:     return &s->fextnvm[3];
    case I219_FEXTNVM4:     return &s->fextnvm[4];
    case I219_FEXTNVM5:     return &s->fextnvm[5];
    case I219_FEXTNVM6:     return &s->fextnvm[6];
    case I219_FEXTNVM7:     return &s->fextnvm[7];
    case I219_FEXTNVM8:     return &s->fextnvm[8];
    case I219_FEXTNVM9:     return &s->fextnvm[9];
    case I219_FEXTNVM11:    return &s->fextnvm[11];
    case I219_FEXTNVM12:    return &s->fextnvm[12];
    case I219_PHY_CTRL:     return &s->phy_ctrl;
    case I219_IOSFPC:       return &s->iosfpc;
    case I219_LTRV:         return &s->ltrv;
    case I219_PBECCSTS:     return &s->pbeccsts;
    case I219_KABGTXD:      return &s->kabgtxd;
    case I219_EXFWSM:       return &s->exfwsm;
    case I219_FFLT_DBG:     return &s->fflt_dbg;
    case I219_FCRTV_PCH:    return &s->fcrtv_pch;
    case I219_PCH_RAICC0:   return &s->raicc;
    default:                return NULL;
    }
}

/* expand the PCH's 10-bit hash table into the core's 12-bit one (h10 = h12 >> 2) */
static void i219_sync_mta(I219State *s, int idx)
{
    int j, b;

    for (j = 4 * idx; j < 4 * idx + 4; j++) {
        uint32_t v = 0;
        for (b = 0; b < 32; b++) {
            int h10 = (j * 32 + b) >> 2;
            if (s->mta[h10 >> 5] & (1u << (h10 & 31))) {
                v |= 1u << b;
            }
        }
        s->core.mac[MTA + j] = v;
    }
}

static uint32_t i219_reg_read(I219State *s, hwaddr off)
{
    uint32_t *p;

    if (s->gen >= I219_SPT && off >= I219_FLASH_BASE &&
        off < I219_FLASH_BASE + I219_FLASH_REGS) {
        return i219_flash_reg32(s, off - I219_FLASH_BASE);
    }
    if (off >= E1000_MTA && off < E1000_MTA + 128 * 4) {
        int i = (off - E1000_MTA) >> 2;
        return i < I219_MTA_REGS ? s->mta[i] : 0;
    }
    p = i219_plain_reg(s, off);
    if (p) {
        return *p;
    }

    switch (off) {
    case E1000_STATUS:
        return e1000e_core_read(&s->core, off, 4) |
               (s->lan_init_done ? E1000_STATUS_LAN_INIT_DONE : 0);
    case E1000_CTRL_EXT:
        return (e1000e_core_read(&s->core, off, 4) & ~CTRL_EXT_LPCD) |
               (s->lpcd ? CTRL_EXT_LPCD : 0);
    case I219_STRAP:
        return s->strap;
    case I219_KMRNCTRLSTA:
        return s->kmrn_latch;
    case I219_H2ME:
        return s->h2me;
    case I219_FWSM:
        return s->fwsm;
    default:
        return e1000e_core_read(&s->core, off, 4);
    }
}

/*
 * The MAC's own reset value of CTRL_EXT, on top of the 82574's: Panther Point
 * and later come out of reset with dynamic power gating on.
 */
static void i219_ctrl_ext_reset(I219State *s)
{
    if (s->gen >= I219_PTP) {
        s->core.mac[CTRL_EXT] |= CTRL_EXT_DPG_EN;
    }
    s->gen_checked = false;
}

/*
 * A driver enables receive: by then it should have set the workaround bits its
 * generation needs (see the top of this file). Said once per MAC reset.
 */
static void i219_check_gen_bits(I219State *s)
{
    uint16_t timeouts;

    if (s->gen_checked || s->gen < I219_TGP) {
        return;
    }
    s->gen_checked = true;
    if (!(s->fflt_dbg & FFLT_DBG_DONT_GATE_WAKE_DMA_CLK)) {
        qemu_log_mask(LOG_GUEST_ERROR, "i219: receive enabled with FFLT_DBG "
                      "bit 12 clear: Tiger Point and later lose packets "
                      "when the DMA clock is gated\n");
    }
    if (s->gen >= I219_MTP) {
        if ((s->fextnvm[12] & FEXTNVM12_PHYPD_CTRL_MASK) !=
            FEXTNVM12_PHYPD_CTRL_P1) {
            qemu_log_mask(LOG_GUEST_ERROR, "i219: receive enabled with "
                          "FEXTNVM12 K1 power-down state 0x%x, not P1\n",
                          (s->fextnvm[12] & FEXTNVM12_PHYPD_CTRL_MASK) >> 22);
        }
        timeouts = s->phy.hv[PHY_TIMEOUTS_PAGE - HV_PAGE_FIRST][PHY_TIMEOUTS_REG];
        if ((timeouts & PHY_TIMEOUTS_K1_EXIT_MASK) != PHY_TIMEOUTS_K1_EXIT_WANT) {
            qemu_log_mask(LOG_GUEST_ERROR, "i219: receive enabled with the "
                          "PHY's K1 exit timeout (770_21) 0x%x, not 0x%x\n",
                          timeouts & PHY_TIMEOUTS_K1_EXIT_MASK,
                          PHY_TIMEOUTS_K1_EXIT_WANT);
        }
    }
    if (s->gen >= I219_PTP && (s->core.mac[CTRL_EXT] & CTRL_EXT_DPG_EN)) {
        qemu_log_mask(LOG_GUEST_ERROR, "i219: receive enabled with "
                      "CTRL_EXT.DPG_EN still set (dynamic power gating)\n");
    }
}

static void i219_set_ctrl(I219State *s, uint32_t val)
{
    uint32_t old = s->core.mac[CTRL];
    bool pin_low = (val & CTRL_LANPHYPC_OVERRIDE) && !(val & CTRL_LANPHYPC_VALUE);
    uint16_t phy0[E1000E_PHY_PAGE_SIZE];

    if (pin_low && s->phy.powered) {
        trace_i219_lanphypc(false);
        s->phy.powered = false;
        s->lpcd = false;
        i219_link_down(s);
    }

    if (val & E1000_CTRL_RST) {
        /* a MAC reset leaves the PHY alone; e1000e_core resets both */
        memcpy(phy0, s->core.phy[0], sizeof(phy0));
        e1000e_core_write(&s->core, E1000_CTRL, val, 4);
        memcpy(s->core.phy[0], phy0, sizeof(phy0));
        memset(s->mta, 0, sizeof(s->mta));
        i219_ctrl_ext_reset(s);
        s->lan_init_done = true;
        s->hang_reported = s->hang_flushed = false;
        old = 0;
        pin_low = false;    /* the reset clears LANPHYPC_OVERRIDE */
        if (val & E1000_CTRL_PHY_RST) {
            s->core.mac[STATUS] |= E1000_STATUS_PHYRA;
        }
    } else {
        e1000e_core_write(&s->core, E1000_CTRL, val, 4);
    }

    if (!pin_low && !s->phy.powered) {
        /* LANPHYPC went high again: the PHY powers up from scratch */
        trace_i219_lanphypc(true);
        s->phy.powered = true;
        i219_phy_defaults(s);
        s->lpcd = s->gen >= I219_LPT;   /* drivers wait 50 ms on older parts */
        i219_restart_an(s);
    } else if ((val & E1000_CTRL_PHY_RST) && !(old & E1000_CTRL_PHY_RST)) {
        i219_phy_hw_reset(s);
    } else if (val & E1000_CTRL_RST) {
        /* the core reset forced the link up; put back what the PHY says */
        if (i219_phy_can_link(s) && !i219_nc(s)->link_down &&
            (s->core.phy[0][MII_BMSR] & MII_BMSR_LINK_ST)) {
            e1000x_update_regs_on_link_up(s->core.mac, s->core.phy[0]);
        } else {
            i219_restart_an(s);
        }
    }
}

/*
 * The PCH reports receive sequence errors (ICR bit 3), which the 82574 core
 * will not unmask. Linux's MSI self-test fires exactly that cause.
 */
static void i219_set_ims(I219State *s, uint32_t val)
{
    E1000ECore *core = &s->core;

    e1000e_core_write(core, E1000_IMS, val, 4);
    if ((val & E1000_IMS_RXSEQ) && !(core->mac[IMS] & E1000_IMS_RXSEQ)) {
        bool pending = core->mac[ICR] & E1000_ICR_RXSEQ;

        core->mac[ICR] &= ~E1000_ICR_RXSEQ;
        core->mac[IMS] |= E1000_IMS_RXSEQ;
        if (pending) {
            i219_raise(s, E1000_ICR_RXSEQ);
        }
    }
}

static void i219_reg_write(I219State *s, hwaddr off, uint32_t val)
{
    uint32_t *p;

    if (s->gen >= I219_SPT && off >= I219_FLASH_BASE &&
        off < I219_FLASH_BASE + I219_FLASH_REGS) {
        i219_flash_write(s, off - I219_FLASH_BASE, val, 4);
        return;
    }
    if (off >= E1000_MTA && off < E1000_MTA + 128 * 4) {
        int i = (off - E1000_MTA) >> 2;
        if (i < I219_MTA_REGS) {
            s->mta[i] = val;
            i219_sync_mta(s, i);
        }
        return;
    }
    p = i219_plain_reg(s, off);
    if (p) {
        *p = val;
        return;
    }

    switch (off) {
    case E1000_CTRL:
        i219_set_ctrl(s, val);
        break;
    case E1000_CTRL_EXT:
        e1000e_core_write(&s->core, off, val & ~CTRL_EXT_LPCD, 4);
        break;
    case E1000_STATUS:
        if (!(val & E1000_STATUS_LAN_INIT_DONE)) {
            s->lan_init_done = false;
        }
        e1000e_core_write(&s->core, off, val, 4);
        break;
    case E1000_MDIC:
        i219_set_mdic(s, val);
        break;
    case E1000_IMS:
        i219_set_ims(s, val);
        break;
    case E1000_RCTL:
        if (val & E1000_RCTL_EN) {
            i219_check_gen_bits(s);
        }
        e1000e_core_write(&s->core, off, val, 4);
        break;
    case E1000_TDT:
        if (s->hang_reported) {
            s->hang_flushed = true;     /* the driver's flush descriptor */
        }
        e1000e_core_write(&s->core, off, val, 4);
        break;
    case I219_KMRNCTRLSTA:
        i219_set_kmrn(s, val);
        break;
    case I219_H2ME:
        i219_set_h2me(s, val);
        break;
    case I219_STRAP:
    case I219_FWSM:
        break;
    default:
        e1000e_core_write(&s->core, off, val, 4);
        break;
    }
}

static uint64_t i219_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    I219State *s = opaque;
    uint32_t v;

    if (s->gen >= I219_SPT && addr >= I219_FLASH_BASE &&
        addr < I219_FLASH_BASE + I219_FLASH_REGS) {
        return i219_flash_read(s, addr - I219_FLASH_BASE, size);
    }
    v = i219_reg_read(s, addr & ~3);
    v >>= (addr & 3) * 8;
    return size == 4 ? v : v & ((1u << (size * 8)) - 1);
}

static void i219_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    I219State *s = opaque;
    hwaddr reg = addr & ~3;
    int shift = (addr & 3) * 8;
    uint32_t mask;
    uint32_t *p;

    if (s->gen >= I219_SPT && addr >= I219_FLASH_BASE &&
        addr < I219_FLASH_BASE + I219_FLASH_REGS) {
        i219_flash_write(s, addr - I219_FLASH_BASE, val, size);
        return;
    }
    if (size == 4 && !shift) {
        i219_reg_write(s, reg, val);
        return;
    }

    /* narrow writes: merge into our own registers, pass the rest through */
    mask = ((1u << (size * 8)) - 1) << shift;
    p = i219_plain_reg(s, reg);
    if (p) {
        *p = (*p & ~mask) | (((uint32_t)val << shift) & mask);
    } else {
        i219_reg_write(s, reg, (uint32_t)val << shift);
    }
}

static const MemoryRegionOps i219_mmio_ops = {
    .read = i219_mmio_read,
    .write = i219_mmio_write,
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

/* Lynx Point: the GbE flash registers have a BAR of their own */
static uint64_t i219_flash_bar_read(void *opaque, hwaddr addr, unsigned size)
{
    return i219_flash_read(opaque, addr, size);
}

static void i219_flash_bar_write(void *opaque, hwaddr addr, uint64_t val,
                                 unsigned size)
{
    i219_flash_write(opaque, addr, val, size);
}

static const MemoryRegionOps i219_flash_ops = {
    .read = i219_flash_bar_read,
    .write = i219_flash_bar_write,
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

static uint64_t i219_io_read(void *opaque, hwaddr addr, unsigned size)
{
    I219State *s = opaque;

    switch (addr) {
    case E1000_IOADDR:
        return s->ioaddr;
    case E1000_IODATA:
        return s->ioaddr < I219_MMIO_SIZE ? i219_reg_read(s, s->ioaddr & ~3) : 0;
    default:
        return 0;
    }
}

static void i219_io_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    I219State *s = opaque;

    switch (addr) {
    case E1000_IOADDR:
        s->ioaddr = val;
        break;
    case E1000_IODATA:
        if (s->ioaddr < I219_MMIO_SIZE) {
            i219_reg_write(s, s->ioaddr & ~3, val);
        }
        break;
    }
}

static const MemoryRegionOps i219_io_ops = {
    .read = i219_io_read,
    .write = i219_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

/* ---- network backend */

static bool i219_nc_can_receive(NetClientState *nc)
{
    I219State *s = qemu_get_nic_opaque(nc);
    return e1000e_can_receive(&s->core);
}

static ssize_t i219_nc_receive_iov(NetClientState *nc,
                                   const struct iovec *iov, int iovcnt)
{
    I219State *s = qemu_get_nic_opaque(nc);
    return e1000e_receive_iov(&s->core, iov, iovcnt);
}

static ssize_t i219_nc_receive(NetClientState *nc, const uint8_t *buf,
                               size_t size)
{
    I219State *s = qemu_get_nic_opaque(nc);
    return e1000e_receive(&s->core, buf, size);
}

static void i219_set_link_status(NetClientState *nc)
{
    I219State *s = qemu_get_nic_opaque(nc);

    if (!nc->link_down && !i219_phy_can_link(s)) {
        return;     /* cable in, but the PHY is off: still no link */
    }
    e1000e_core_set_link_status(&s->core);
}

static NetClientInfo net_i219_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = i219_nc_can_receive,
    .receive = i219_nc_receive,
    .receive_iov = i219_nc_receive_iov,
    .link_status_changed = i219_set_link_status,
};

/* ---- PCI */

/*
 * PCICFG_DESC_RING_STATUS (0xE4) bit 8, FLUSH_DESC_REQUIRED: from Sunrise Point on, drivers empty the descriptor
 * rings before a MAC reset when it is set. The model never hangs, so it reports 0 unless the x-flush-required test
 * aid is on: then the bit is set while a transmit ring is programmed, until the driver queues one more descriptor
 * after having seen it, and again after the next MAC reset.
 */
#define I219_DESC_RING_STATUS   0xE4
#define I219_FLUSH_DESC_REQUIRED 0x100

static uint32_t i219_read_config(PCIDevice *pci_dev, uint32_t address, int len)
{
    I219State *s = I219(pci_dev);
    uint32_t val = pci_default_read_config(pci_dev, address, len);

    if (s->flush_required && s->gen >= I219_SPT &&
        ranges_overlap(address, len, I219_DESC_RING_STATUS + 1, 1) &&
        s->core.mac[TDLEN] && !s->hang_flushed) {
        s->hang_reported = true;
        val |= (I219_FLUSH_DESC_REQUIRED >> 8) << ((I219_DESC_RING_STATUS + 1 - address) * 8);
    }
    return val;
}

static void i219_write_config(PCIDevice *pci_dev, uint32_t address,
                              uint32_t val, int len)
{
    I219State *s = I219(pci_dev);

    pci_default_write_config(pci_dev, address, val, len);

    if (range_covers_byte(address, len, PCI_COMMAND) &&
        (pci_dev->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        e1000e_start_recv(&s->core);
    }
}

static void i219_identify(I219State *s)
{
    switch (s->device_id) {
    case 0x10ea: case 0x10eb:                       /* 82577LM/LC */
        s->gen = I219_PCH;
        s->phy_type = I219_PHY_82577;
        break;
    case 0x10ef: case 0x10f0:                       /* 82578DM/DC */
        s->gen = I219_PCH;
        s->phy_type = I219_PHY_82578;
        break;
    case 0x1502: case 0x1503:                       /* 82579LM/V */
        s->gen = I219_PCH2;
        s->phy_type = I219_PHY_82579;
        break;
    case 0x153a: case 0x153b:                       /* I217-LM/V */
    case 0x155a: case 0x1559:                       /* I218-LM/V */
    case 0x15a0: case 0x15a1: case 0x15a2: case 0x15a3:
        s->gen = I219_LPT;
        s->phy_type = I219_PHY_I217;
        break;
    case 0x15fb: case 0x15fc: case 0x15f9: case 0x15fa:  /* I219 (Tiger Point) */
    case 0x15f4: case 0x15f5:
        s->gen = I219_TGP;
        s->phy_type = I219_PHY_I217;
        break;
    case 0x1a1e: case 0x1a1f: case 0x1a1c: case 0x1a1d:  /* I219 (Alder Point) */
    case 0x0dc7: case 0x0dc8: case 0x0dc5: case 0x0dc6:  /* (Raptor Point) */
    case 0x550c: case 0x550d:   /* Linux: Alder Point; OpenBSD em(4) counts them as Meteor Point */
        s->gen = I219_ADP;
        s->phy_type = I219_PHY_I217;
        break;
    case 0x550a: case 0x550b:                       /* I219 (Meteor Point) */
    case 0x550e: case 0x550f: case 0x5510: case 0x5511:  /* (Lunar Lake) */
    case 0x57a0: case 0x57a1:                       /* (Arrow Lake) */
        s->gen = I219_MTP;
        s->phy_type = I219_PHY_I217;
        break;
    case 0x57b3: case 0x57b4: case 0x57b7: case 0x57b8:  /* I219 (Panther Lake, Wildcat Lake) */
    case 0x57b9: case 0x57ba:                       /* (Nova Lake) */
        s->gen = I219_PTP;
        s->phy_type = I219_PHY_I217;
        break;
    default:                    /* Sunrise Point, Cannon Point, Comet Point */
        s->gen = I219_SPT;
        s->phy_type = I219_PHY_I217;
        break;
    }
}


static void i219_pch_reset(I219State *s)
{
    memset(s->fextnvm, 0, sizeof(s->fextnvm));
    s->phy_ctrl = 0;
    s->iosfpc = s->ltrv = s->pbeccsts = s->kabgtxd = s->exfwsm = 0;
    s->fflt_dbg = s->fcrtv_pch = s->raicc = 0;
    memset(s->kmrn, 0, sizeof(s->kmrn));
    s->kmrn[KMRN_K1_CONFIG] = KMRN_K1_ENABLE;
    s->kmrn_latch = 0;
    memset(s->mta, 0, sizeof(s->mta));
    s->lan_init_done = true;
    s->lpcd = false;
    s->hang_reported = s->hang_flushed = false;

    /* NVM size field (bits 5:1) = 1: an 8 KiB GbE region; SMBus address 0x64 */
    s->strap = (1 << 1) | (0x64 << 17);
    s->fwsm = FWSM_RSPCIPHY | (s->me ? FWSM_FW_VALID : 0);
    s->h2me = 0;

    s->hsfsts = HSFSTS_FDV | HSFSTS_BERASE_4K;
    s->hsfctl = 0;
    s->faddr = s->fdata0 = s->pr0 = 0;
    s->gfpreg = (1 << 16) | 0;   /* LPT: GbE region in flash sectors 0-1 */

    s->phy.powered = true;
    i219_phy_defaults(s);
    if (s->boot_ulp) {
        /* as after S5 with ULP armed: PHY in SMBus mode, ME (if any) knows */
        s->phy.ulp = true;
        *i219_hv(s, HV_PM_CTRL_PAGE, HV_PM_CTRL_REG) &= ~HV_PM_CTRL_K1;
        *i219_hv(s, CV_SMB_CTRL_PAGE, CV_SMB_CTRL_REG) |= CV_SMB_FORCE_SMBUS;
        *i219_hv(s, ULP_CONFIG1_PAGE, ULP_CONFIG1_REG) =
            ULP_STICKY | ULP_RESET_TO_SMBUS;
        if (s->me) {
            s->fwsm |= FWSM_ULP_CFG_DONE;
            s->h2me |= H2ME_ULP;
        }
        e1000x_update_regs_on_link_down(s->core.mac, s->core.phy[0]);
        s->core.phy[0][MII_BMSR] &= ~MII_BMSR_AN_COMP;
    }
    if (s->boot_smbus) {
        /* as after Sx on a part without ULP: the interconnect stayed in SMBus */
        s->phy.smbus = true;
        e1000x_update_regs_on_link_down(s->core.mac, s->core.phy[0]);
        s->core.phy[0][MII_BMSR] &= ~MII_BMSR_AN_COMP;
    }
}

static void i219_pci_realize(PCIDevice *pci_dev, Error **errp)
{
    static const uint16_t pm_offset = 0xC8;
    static const uint16_t msi_offset = 0xD0;
    I219State *s = I219(pci_dev);
    uint16_t eeprom[E1000E_EEPROM_SIZE];
    uint8_t *macaddr;
    int ret, i;

    i219_identify(s);
    if (s->boot_ulp && s->gen < I219_LPT) {
        error_setg(errp, "i219: ulp=on needs a Lynx Point or newer device-id; "
                   "the 82577/82578/82579 have no ULP (see smbus=on)");
        return;
    }
    if (s->boot_smbus && (s->gen >= I219_LPT || s->me)) {
        error_setg(errp, "i219: smbus=on is for the 82577/82578/82579 with "
                   "me=off (with an ME, firmware restores PCIe mode itself)");
        return;
    }

    pci_dev->config_write = i219_write_config;
    pci_dev->config_read = i219_read_config;
    pci_set_word(pci_dev->config + PCI_DEVICE_ID, s->device_id);
    pci_dev->config[PCI_REVISION_ID] = s->revision;
    pci_dev->config[PCI_CACHE_LINE_SIZE] = 0x10;
    pci_dev->config[PCI_INTERRUPT_PIN] = 1;
    pci_set_word(pci_dev->config + PCI_SUBSYSTEM_VENDOR_ID, s->subsys_ven);
    pci_set_word(pci_dev->config + PCI_SUBSYSTEM_ID, s->subsys);

    memory_region_init_io(&s->mmio, OBJECT(s), &i219_mmio_ops, s,
                          "i219-mmio", I219_MMIO_SIZE);
    pci_register_bar(pci_dev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio);

    if (s->gen < I219_SPT) {
        memory_region_init_io(&s->flash_bar, OBJECT(s), &i219_flash_ops, s,
                              "i219-flash", I219_FLASH_SIZE);
        pci_register_bar(pci_dev, 1, PCI_BASE_ADDRESS_SPACE_MEMORY,
                         &s->flash_bar);
        memory_region_init_io(&s->io, OBJECT(s), &i219_io_ops, s,
                              "i219-io", I219_IO_SIZE);
        pci_register_bar(pci_dev, 2, PCI_BASE_ADDRESS_SPACE_IO, &s->io);
    }

    ret = pci_pm_init(pci_dev, pm_offset, errp);
    if (ret < 0) {
        return;
    }
    pci_set_word(pci_dev->config + pm_offset + PCI_PM_PMC,
                 PCI_PM_CAP_VER_1_2 | PCI_PM_CAP_PME_D0 | PCI_PM_CAP_PME_D3hot |
                 PCI_PM_CAP_PME_D3cold);
    pci_set_word(pci_dev->wmask + pm_offset + PCI_PM_CTRL,
                 PCI_PM_CTRL_STATE_MASK | PCI_PM_CTRL_PME_ENABLE |
                 PCI_PM_CTRL_DATA_SEL_MASK);
    pci_set_word(pci_dev->w1cmask + pm_offset + PCI_PM_CTRL,
                 PCI_PM_CTRL_PME_STATUS);

    /* one vector, 64-bit, no per-vector masking, as the real part */
    ret = msi_init(pci_dev, msi_offset, 1, true, false, errp);
    if (ret) {
        return;
    }

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    macaddr = s->conf.macaddr.a;

    s->nic = qemu_new_nic(&net_i219_info, &s->conf,
                          object_get_typename(OBJECT(s)),
                          DEVICE(pci_dev)->id,
                          &DEVICE(pci_dev)->mem_reentrancy_guard, s);
    s->core.max_queue_num = 0;
    s->core.has_vnet = false;
    memcpy(s->core.permanent_mac, macaddr, sizeof(s->core.permanent_mac));
    qemu_format_nic_info_str(qemu_get_queue(s->nic), macaddr);

    s->core.owner = pci_dev;
    s->core.owner_nic = s->nic;

    i219_build_nvm(s, macaddr);
    /* the core wants an EEPROM image; the PCH has none, give it the NVM's */
    for (i = 0; i < E1000E_EEPROM_SIZE; i++) {
        eeprom[i] = s->nvm[2 * i] | (s->nvm[2 * i + 1] << 8);
    }
    e1000e_core_pci_realize(&s->core, eeprom, sizeof(eeprom), macaddr);
}

static void i219_pci_uninit(PCIDevice *pci_dev)
{
    I219State *s = I219(pci_dev);

    e1000e_core_pci_uninit(&s->core);
    qemu_del_nic(s->nic);
    msi_uninit(pci_dev);
}

static void i219_qdev_reset_hold(Object *obj, ResetType type)
{
    I219State *s = I219(obj);

    e1000e_core_reset(&s->core);
    s->core.mac[VET] = ETH_P_VLAN;
    memcpy(s->phy0_defaults, s->core.phy[0], sizeof(s->phy0_defaults));
    i219_pch_reset(s);
    i219_ctrl_ext_reset(s);
}

static int i219_pre_save(void *opaque)
{
    I219State *s = opaque;

    e1000e_core_pre_save(&s->core);
    return 0;
}

static int i219_post_load(void *opaque, int version_id)
{
    I219State *s = opaque;

    return e1000e_core_post_load(&s->core);
}

static const VMStateDescription i219_vmstate_tx = {
    .name = "i219-tx",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8(sum_needed, struct e1000e_tx),
        VMSTATE_UINT8(props.ipcss, struct e1000e_tx),
        VMSTATE_UINT8(props.ipcso, struct e1000e_tx),
        VMSTATE_UINT16(props.ipcse, struct e1000e_tx),
        VMSTATE_UINT8(props.tucss, struct e1000e_tx),
        VMSTATE_UINT8(props.tucso, struct e1000e_tx),
        VMSTATE_UINT16(props.tucse, struct e1000e_tx),
        VMSTATE_UINT8(props.hdr_len, struct e1000e_tx),
        VMSTATE_UINT16(props.mss, struct e1000e_tx),
        VMSTATE_UINT32(props.paylen, struct e1000e_tx),
        VMSTATE_INT8(props.ip, struct e1000e_tx),
        VMSTATE_INT8(props.tcp, struct e1000e_tx),
        VMSTATE_BOOL(props.tse, struct e1000e_tx),
        VMSTATE_BOOL(cptse, struct e1000e_tx),
        VMSTATE_BOOL(skip_cp, struct e1000e_tx),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription i219_vmstate_intr_timer = {
    .name = "i219-intr-timer",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, E1000IntrDelayTimer),
        VMSTATE_BOOL(running, E1000IntrDelayTimer),
        VMSTATE_END_OF_LIST()
    }
};

#define VMSTATE_I219_TIMER(_f, _s) \
    VMSTATE_STRUCT(_f, _s, 0, i219_vmstate_intr_timer, E1000IntrDelayTimer)

static const VMStateDescription i219_vmstate_phy = {
    .name = "i219-phy",
    .version_id = 2,
    .minimum_version_id = 2,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(page, I219Phy),
        VMSTATE_UINT16_ARRAY(copper, I219Phy, 32),
        VMSTATE_UINT16_2DARRAY(hv, I219Phy, HV_PAGES, 32),
        VMSTATE_UINT16(wuc_addr, I219Phy),
        VMSTATE_UINT16_ARRAY(wuc, I219Phy, WUC_REGS),
        VMSTATE_UINT16(emi_addr, I219Phy),
        VMSTATE_UINT16_ARRAY(emi_key, I219Phy, EMI_SLOTS),
        VMSTATE_UINT16_ARRAY(emi_val, I219Phy, EMI_SLOTS),
        VMSTATE_UINT8(emi_used, I219Phy),
        VMSTATE_BOOL(powered, I219Phy),
        VMSTATE_BOOL(ulp, I219Phy),
        VMSTATE_BOOL(smbus, I219Phy),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription i219_vmstate = {
    .name = "i219",
    .version_id = 2,
    .minimum_version_id = 2,
    .pre_save = i219_pre_save,
    .post_load = i219_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, I219State),

        VMSTATE_UINT32(ioaddr, I219State),
        VMSTATE_UINT32(core.rxbuf_min_shift, I219State),
        VMSTATE_UINT8(core.rx_desc_len, I219State),
        VMSTATE_UINT32_ARRAY(core.rxbuf_sizes, I219State,
                             E1000_PSRCTL_BUFFS_PER_DESC),
        VMSTATE_UINT32(core.rx_desc_buf_size, I219State),
        VMSTATE_UINT16_ARRAY(core.eeprom, I219State, E1000E_EEPROM_SIZE),
        VMSTATE_UINT16_2DARRAY(core.phy, I219State,
                               E1000E_PHY_PAGES, E1000E_PHY_PAGE_SIZE),
        VMSTATE_UINT32_ARRAY(core.mac, I219State, E1000E_MAC_SIZE),
        VMSTATE_UINT8_ARRAY(core.permanent_mac, I219State, ETH_ALEN),
        VMSTATE_UINT32(core.delayed_causes, I219State),
        VMSTATE_I219_TIMER(core.rdtr, I219State),
        VMSTATE_I219_TIMER(core.radv, I219State),
        VMSTATE_I219_TIMER(core.raid, I219State),
        VMSTATE_I219_TIMER(core.tadv, I219State),
        VMSTATE_I219_TIMER(core.tidv, I219State),
        VMSTATE_I219_TIMER(core.itr, I219State),
        VMSTATE_UINT32(core.itr_guest_value, I219State),
        VMSTATE_UINT16(core.vet, I219State),
        VMSTATE_STRUCT_ARRAY(core.tx, I219State, E1000E_NUM_QUEUES, 0,
                             i219_vmstate_tx, struct e1000e_tx),
        VMSTATE_INT64(core.timadj, I219State),

        VMSTATE_UINT16_ARRAY(phy0_defaults, I219State, E1000E_PHY_PAGE_SIZE),
        VMSTATE_UINT32_ARRAY(fextnvm, I219State, 13),
        VMSTATE_UINT32(phy_ctrl, I219State),
        VMSTATE_UINT32(iosfpc, I219State),
        VMSTATE_UINT32(ltrv, I219State),
        VMSTATE_UINT32(pbeccsts, I219State),
        VMSTATE_UINT32(kabgtxd, I219State),
        VMSTATE_UINT32(exfwsm, I219State),
        VMSTATE_UINT32(fflt_dbg, I219State),
        VMSTATE_UINT32(fcrtv_pch, I219State),
        VMSTATE_UINT32(raicc, I219State),
        VMSTATE_UINT32(strap, I219State),
        VMSTATE_UINT32(fwsm, I219State),
        VMSTATE_UINT32(h2me, I219State),
        VMSTATE_UINT32(kmrn_latch, I219State),
        VMSTATE_UINT16_ARRAY(kmrn, I219State, 32),
        VMSTATE_UINT32_ARRAY(mta, I219State, I219_MTA_REGS),
        VMSTATE_BOOL(lan_init_done, I219State),
        VMSTATE_BOOL(lpcd, I219State),
        VMSTATE_BOOL(hang_reported, I219State),
        VMSTATE_BOOL(hang_flushed, I219State),
        VMSTATE_STRUCT(phy, I219State, 0, i219_vmstate_phy, I219Phy),
        VMSTATE_UINT8_ARRAY(nvm, I219State, I219_NVM_BYTES),
        VMSTATE_UINT16(hsfsts, I219State),
        VMSTATE_UINT16(hsfctl, I219State),
        VMSTATE_UINT32(faddr, I219State),
        VMSTATE_UINT32(fdata0, I219State),
        VMSTATE_UINT32(gfpreg, I219State),
        VMSTATE_UINT32(pr0, I219State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property i219_properties[] = {
    DEFINE_NIC_PROPERTIES(I219State, conf),
    /*
     * Cannon Point I219-LM; 0x156f (Sunrise Point), 0x153a (Lynx Point
     * I217-LM), 0x1502/0x1503 (82579LM/V), 0x10ea/0x10eb (82577LM/LC),
     * 0x10ef/0x10f0 (82578DM/DC); 0x15fb (Tiger Point), 0x1a1e (Alder
     * Point), 0x550a (Meteor Point), 0x57b3 (Panther Point) and the rest of
     * their IDs (i219_identify)
     */
    DEFINE_PROP_UINT16("device-id", I219State, device_id, 0x15bb),
    DEFINE_PROP_UINT8("revision", I219State, revision, 0x10),
    DEFINE_PROP_UINT16("subsys_ven", I219State, subsys_ven, PCI_VENDOR_ID_INTEL),
    DEFINE_PROP_UINT16("subsys", I219State, subsys, 0x0000),
    /* a management engine with valid firmware owns the ULP handshake */
    DEFINE_PROP_BOOL("me", I219State, me, true),
    /* start with the PHY in ULP, as after S5 with ULP armed */
    DEFINE_PROP_BOOL("ulp", I219State, boot_ulp, false),
    DEFINE_PROP_BOOL("x-flush-required", I219State, flush_required, false),
    /* 82577/82578/82579, me=off: start with the interconnect in SMBus mode */
    DEFINE_PROP_BOOL("smbus", I219State, boot_smbus, false),
};

static void i219_class_init(ObjectClass *class, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(class);
    ResettableClass *rc = RESETTABLE_CLASS(class);
    PCIDeviceClass *c = PCI_DEVICE_CLASS(class);

    c->realize = i219_pci_realize;
    c->exit = i219_pci_uninit;
    c->vendor_id = PCI_VENDOR_ID_INTEL;
    c->device_id = 0x15bb;
    c->revision = 0x10;
    c->class_id = PCI_CLASS_NETWORK_ETHERNET;

    rc->phases.hold = i219_qdev_reset_hold;

    dc->desc = "Intel I219-LM (PCH LAN; I217/I218, 82579, 82577/82578, I219 up to Panther Point by device-id)";
    dc->vmsd = &i219_vmstate;
    device_class_set_props(dc, i219_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static void i219_instance_init(Object *obj)
{
    I219State *s = I219(obj);
    device_add_bootindex_property(obj, &s->conf.bootindex,
                                  "bootindex", "/ethernet-phy@0",
                                  DEVICE(obj));
}

static const TypeInfo i219_info = {
    .name = TYPE_I219,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(I219State),
    .class_init = i219_class_init,
    .instance_init = i219_instance_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { }
    },
};

static void i219_register_types(void)
{
    type_register_static(&i219_info);
}

type_init(i219_register_types)
