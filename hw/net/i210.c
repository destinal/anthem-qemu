/*
 * QEMU Intel I210 / I211 / I350 Gigabit Ethernet Controller Emulation
 *
 * Models the I210 (8086:1533, with an SPI flash) by default; the
 * "device-id" property selects another member of the family:
 *   0x1539  I211 (no flash: MAC address and settings in the iNVM OTP)
 *   0x157b  I210 flashless (iNVM, like the I211)
 *   0x1521  I350 copper, LAN function 0 of the (up to) four-port part:
 *           82580-style internal PHY (ID 0x015403B0, status in register
 *           26, no page select), an EEPROM with one checksummed section
 *           per LAN function, EEMNGCTL at 0x1010, 10 MSI-X vectors
 *
 * The I210/I211 descend from the 82576: the same advanced descriptors,
 * per-queue register blocks, interrupt scheme (EICR/EIMS/IVAR/EITR),
 * filters, offloads and statistics. So this file is a PCI device around
 * QEMU's own igb (82576) core, igb_core.c, unchanged; it intercepts the
 * registers where the I210 differs before the core sees them:
 *
 *  - the internal PHY (ID 0x01410C00, Marvell-style register map: page
 *    select in register 22, copper status in register 17, cable
 *    diagnostics on page 7); clause-22 registers 0..15 of page 0 stay
 *    the core's, so its autonegotiation and link handling still apply;
 *  - the NVM: EECD reports FLASH_DETECTED (bit 19) on the flash part and
 *    AUTO_RD always; EERD (0x14) reads the shadow RAM through the core;
 *    the flashless parts have the iNVM at 0x12120 (64 OTP dwords with
 *    word-autoload records for the MAC address);
 *  - EEMNGCTL at 0x12030 (CFG_DONE for port 0), MDICNFG, PHPM and the EEE
 *    and other I210 registers drivers touch, kept as storage;
 *  - IVAR: the 82580/I210 layout (row-major: IVAR0 + (q >> 1), Rx(2n),
 *    Tx(2n), Rx(2n+1), Tx(2n+1)) translated to and from the 82576
 *    layout the core uses;
 *  - EITR: the interval is bits 14:2 in 1.024 us steps, i.e. 256 ns per
 *    unit of the raw register value; the core counts 1024 ns.
 *
 * No SR-IOV (the I210 has none; the I350's is not modelled), 5 MSI-X
 * vectors (10 on the I350), BAR 0 128 KiB memory, BAR 2 32-byte I/O
 * window, BAR 3 16 KiB MSI-X.
 *
 * Based on QEMU's igb.c:
 * Copyright (c) 2020-2023 Red Hat, Inc.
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
#include "net/eth.h"
#include "net/net.h"
#include "net/tap.h"
#include "qemu/module.h"
#include "qemu/range.h"
#include "system/system.h"
#include "hw/core/hw-error.h"
#include "hw/net/mii.h"
#include "hw/pci/pci.h"
#include "hw/pci/pcie.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#include "igb_common.h"
#include "igb_core.h"

#include "trace.h"
#include "qapi/error.h"
#include "qom/object.h"

#define TYPE_I210 "i210"
OBJECT_DECLARE_SIMPLE_TYPE(I210State, I210)

#define I210_DEV_ID_COPPER          0x1533
#define I210_DEV_ID_I211_COPPER     0x1539
#define I210_DEV_ID_COPPER_FLASHLESS 0x157b
#define I350_DEV_ID_COPPER          0x1521

#define I210_MSIX_VEC_NUM           5
#define I350_MSIX_VEC_NUM           10
#define I210_REVISION_DEFAULT       0xff    /* per part: I210/I211 3, I350 1 */

#define I210_MMIO_IDX               0
#define I210_IO_IDX                 2
#define I210_MSIX_IDX               3
#define I210_MMIO_SIZE              (128 * KiB)
#define I210_IO_SIZE                32
#define I210_MSIX_SIZE              (16 * KiB)

/* Registers the I210 has and the 82576 core does not know (byte offsets) */
#define I210_REG_TSSDP              0x0003c
#define I210_REG_ITR                0x000c4
#define I210_REG_MDICNFG            0x00e04
#define I210_REG_PHPM               0x00e14
#define I210_REG_EEER               0x00e30
#define I210_REG_EEE_SU             0x00e34
#define I210_REG_IPCNFG             0x00e38
#define I210_REG_LTRC               0x001a0
#define I210_REG_DMACR              0x02508
#define I210_REG_DMCTXTH            0x03550
#define I210_REG_DTXMXPKTSZ         0x0355c
#define I210_REG_TQAVCTRL           0x03570
#define I210_REG_EEMNGCTL           0x12030
#define I210_REG_EEARBC             0x12024
#define I210_REG_FLA                0x1201c
#define I210_REG_FLSWCTL            0x12048
#define I210_REG_INVM_DATA          0x12120
#define I210_REG_PCIEMISC           0x05bb8
#define I210_REG_SAQF0              0x05980 /* SAQF, DAQF, SPQF, FTQF x 8 */
#define I210_REG_FTQF7              0x059fc
#define I210_REG_TSAUXC             0x0b640
#define I210_REG_TSICR              0x0b66c
#define I210_REG_TSIM               0x0b674
#define I210_REG_RQDPC0             0x0c030
/* I350 registers (Linux igb touches them on an I350) */
#define I350_REG_LVMMC              0x03548 /* last VM misbehaviour cause */
#define I350_REG_TXSWC              0x05acc
#define I350_REG_THMJT              0x08100 /* thermal: THMJT, THLOWTC, */
#define I350_REG_THHIGHTC           0x0810c /* THMIDTC, THHIGHTC */
#define I350_REG_THSTAT             0x08110
#define I350_REG_SYSTIMR            0x0b6f8
#define I350_REG_DVMOLR0            0x0c038 /* + 0x40 per queue, 8 queues */
#define I210_INVM_SIZE              64

/*
 * EECD.SIZE_EX on the I350: the four LAN function sections reach word
 * 0x13f, and both drivers bound EERD reads by this size (3: 512 words).
 */
#define I350_EECD_SIZE_EX           (3 << E1000_EECD_SIZE_EX_SHIFT)
#define I350_NVM_SECTIONS           4

#define I210_EECD_FLASH_DETECTED    BIT(19)
#define I210_EEMNGCTL_CFG_DONE0     BIT(18)

#define I210_EITR_NS_RES            256

/* Internal PHY */
#define I210_PHY_ADDR               1
#define I210_PHY_ID                 0x01410c00
#define I210_PHY_PAGES              256
#define I210_PHY_PAGE_SELECT        22
#define I210_PHY_PSCR               16      /* copper specific control 1 */
#define I210_PHY_PSSR               17      /* copper specific status 1 */
#define I210_PSSR_SPEED_1000        (2 << 14)
#define I210_PSSR_SPEED_100         (1 << 14)
#define I210_PSSR_DPLX              BIT(13)
#define I210_PSSR_SPD_DPLX_RESOLVED BIT(11)
#define I210_PSSR_LINK              BIT(10)

/*
 * I350 internal PHY (82580 family): no page select; register 22 is a
 * configuration register, 26 "PHY status 2" (speed in bits 9:8, the only
 * field the drivers act on), 18 control 2, 31 diagnostics (cable length
 * in bits 9:2; 0 reads as a valid "short cable").
 */
#define I350_PHY_ID                 0x015403b0
#define I350_PHY_STATUS2            26
#define I350_PHY_STATUS2_1000       0x0200
#define I350_PHY_STATUS2_100        0x0100

/* iNVM record layout */
#define I210_INVM_WORD_AUTOLOAD     0x1

struct I210State {
    PCIDevice parent_obj;
    NICState *nic;
    NICConf conf;

    MemoryRegion mmio;
    MemoryRegion io;
    MemoryRegion msix;

    uint32_t ioaddr;

    IGBCore core;
    bool has_flr;

    uint16_t device_id;
    uint8_t revision;

    /*
     * PHY registers that are not the core's: every register of pages
     * other than 0, and registers 11..31 of page 0.
     */
    uint16_t phy_page;
    uint16_t phy_regs[I210_PHY_PAGES][32];

    uint32_t invm[I210_INVM_SIZE];
};

static bool i210_is_i350(I210State *s)
{
    return s->device_id == I350_DEV_ID_COPPER;
}

/* the I210's flash (EECD bit 19); the I350's EEPROM is not that */
static bool i210_has_flash(I210State *s)
{
    return s->device_id != I210_DEV_ID_I211_COPPER &&
           s->device_id != I210_DEV_ID_COPPER_FLASHLESS &&
           !i210_is_i350(s);
}

static uint32_t i210_phy_id(I210State *s)
{
    return i210_is_i350(s) ? I350_PHY_ID : I210_PHY_ID;
}

/*
 * Statistics the I210 has beyond the 82576 (CBTMPC, SEC, HTDPMC, CBRMPC,
 * RPTHC and the ICRX and ICTX block, HGPTC, RXDMTC, HGORC/HGOTC, LENERRS):
 * they read as zero, nothing in the model counts them.
 */
static bool i210_is_zero_stat(hwaddr addr)
{
    return addr == 0x402c || addr == 0x4038 || addr == 0x403c ||
           addr == 0x40fc || (addr >= 0x4104 && addr <= 0x4124) ||
           (addr >= 0x4128 && addr <= 0x4138);
}

static bool i210_is_storage_reg(hwaddr addr)
{
    if (addr >= I210_REG_SAQF0 && addr <= I210_REG_FTQF7) {
        return true;
    }
    if (addr >= I350_REG_THMJT && addr <= I350_REG_THHIGHTC) {
        return true;
    }
    if (addr >= I350_REG_DVMOLR0 && addr < I350_REG_DVMOLR0 + 8 * 0x40 &&
        (addr & 0x3f) == (I350_REG_DVMOLR0 & 0x3f)) {
        return true;
    }
    switch (addr) {
    case I210_REG_TSSDP:
    case I210_REG_PCIEMISC:
    case I210_REG_TSAUXC:
    case I210_REG_TSIM:
    case I210_REG_ITR:
    case I210_REG_MDICNFG:
    case I210_REG_PHPM:
    case I210_REG_EEER:
    case I210_REG_EEE_SU:
    case I210_REG_IPCNFG:
    case I210_REG_LTRC:
    case I210_REG_DMACR:
    case I210_REG_DMCTXTH:
    case I210_REG_DTXMXPKTSZ:
    case I210_REG_TQAVCTRL:
    case I210_REG_EEARBC:
    case I210_REG_FLA:
    case I210_REG_FLSWCTL:
    case I350_REG_TXSWC:
        return true;
    }
    return false;
}

/*
 * Status the model never sets: no VM misbehaviour (LVMMC), no thermal
 * event (THSTAT), no SYSTIM residue (SYSTIMR, read by Linux before
 * SYSTIML on the I350).
 */
static bool i350_is_zero_status(hwaddr addr)
{
    return addr == I350_REG_LVMMC || addr == I350_REG_THSTAT ||
           addr == I350_REG_SYSTIMR;
}

/* PHY */

static void i210_phy_reset(I210State *s)
{
    memset(s->phy_regs, 0, sizeof(s->phy_regs));
    s->phy_page = 0;
    /* auto MDI/MDI-X, as after a hardware reset (I210 register map) */
    if (!i210_is_i350(s)) {
        s->phy_regs[0][I210_PHY_PSCR] = 0x0060;
    }
}

static uint16_t i210_phy_pssr(I210State *s)
{
    uint32_t status = s->core.mac[STATUS];
    uint16_t v = 0;

    if (!(status & E1000_STATUS_LU)) {
        return 0;
    }
    if (status & E1000_STATUS_SPEED_1000) {
        v |= I210_PSSR_SPEED_1000;
    } else if (status & E1000_STATUS_SPEED_100) {
        v |= I210_PSSR_SPEED_100;
    }
    if (status & E1000_STATUS_FD) {
        v |= I210_PSSR_DPLX;
    }
    return v | I210_PSSR_SPD_DPLX_RESOLVED | I210_PSSR_LINK;
}

static uint16_t i350_phy_status2(I210State *s)
{
    uint32_t status = s->core.mac[STATUS];

    if (!(status & E1000_STATUS_LU)) {
        return 0;
    }
    if (status & E1000_STATUS_SPEED_1000) {
        return I350_PHY_STATUS2_1000;
    }
    return status & E1000_STATUS_SPEED_100 ? I350_PHY_STATUS2_100 : 0;
}

/* Registers computed from the link rather than stored */
static bool i210_phy_is_computed(I210State *s, unsigned reg)
{
    if (reg == MII_PHYID1 || reg == MII_PHYID2) {
        return true;
    }
    return i210_is_i350(s) ? reg == I350_PHY_STATUS2 : reg == I210_PHY_PSSR;
}

static uint16_t i210_phy_computed(I210State *s, unsigned reg)
{
    switch (reg) {
    case MII_PHYID1:
        return i210_phy_id(s) >> 16;
    case MII_PHYID2:
        return i210_phy_id(s) & 0xffff;
    case I210_PHY_PSSR:
        return i210_phy_pssr(s);
    default:
        return i350_phy_status2(s);
    }
}

/* Page 0 registers 0..15 the 82576 core models (its igb_phy_regcap) */
static bool i210_phy_is_core_reg(unsigned reg)
{
    switch (reg) {
    case MII_BMCR:
    case MII_BMSR:
    case MII_ANAR:
    case MII_ANLPAR:
    case MII_ANER:
    case MII_ANNP:
    case MII_ANLPRNP:
    case MII_CTRL1000:
    case MII_STAT1000:
    case MII_EXTSTAT:
        return true;
    }
    return false;
}

static void i210_set_mdic(I210State *s, uint64_t val)
{
    IGBCore *core = &s->core;
    uint32_t data = val & E1000_MDIC_DATA_MASK;
    uint32_t reg = (val & E1000_MDIC_REG_MASK) >> E1000_MDIC_REG_SHIFT;
    uint32_t phy = (val & E1000_MDIC_PHY_MASK) >> E1000_MDIC_PHY_SHIFT;
    bool rd = val & E1000_MDIC_OP_READ;
    bool wr = val & E1000_MDIC_OP_WRITE;
    /* the I350's PHY has no pages: its register 22 is plain storage */
    bool paged = !i210_is_i350(s);
    uint16_t page = paged ? s->phy_page : 0;
    uint32_t out = val;

    if (phy != I210_PHY_ADDR || rd == wr) {
        /* no PHY there (the core answers with MDIC.ERROR) */
        igb_core_write(core, E1000_MDIC, val | E1000_MDIC_PHY_MASK, 4);
        return;
    }

    if ((!paged || reg != I210_PHY_PAGE_SELECT) && page == 0 &&
        i210_phy_is_core_reg(reg)) {
        igb_core_write(core, E1000_MDIC, val, 4);
        trace_i210_phy(rd ? "read" : "write", page, reg,
                       rd ? core->mac[MDIC] & E1000_MDIC_DATA_MASK : data);
        return;
    }

    if (rd) {
        uint16_t v;

        if (paged && reg == I210_PHY_PAGE_SELECT) {
            v = s->phy_page;
        } else if (page == 0 && i210_phy_is_computed(s, reg)) {
            v = i210_phy_computed(s, reg);
        } else {
            v = s->phy_regs[page][reg];
        }
        out = (val & ~E1000_MDIC_DATA_MASK) | v;
        trace_i210_phy("read", page, reg, v);
    } else {
        if (paged && reg == I210_PHY_PAGE_SELECT) {
            s->phy_page = data & (I210_PHY_PAGES - 1);
        } else if (!(page == 0 && i210_phy_is_computed(s, reg))) {
            s->phy_regs[page][reg] = data;
        }
        trace_i210_phy("write", page, reg, data);
    }

    core->mac[MDIC] = out | E1000_MDIC_READY;
    if (val & E1000_MDIC_INT_EN) {
        igb_core_write(core, E1000_ICS, E1000_ICR_MDAC, 4);
    }
}

/* IVAR: 82580/I210 layout <-> 82576 layout of the core */

static uint8_t i210_ivar_get82576(IGBCore *core, unsigned q, bool tx)
{
    uint32_t r = core->mac[IVAR0 + (q & 7)];
    unsigned shift = ((q & 8) << 1) + (tx ? 8 : 0);

    return (r >> shift) & 0xff;
}

static void i210_ivar_set82576(IGBCore *core, unsigned q, bool tx, uint8_t v)
{
    uint32_t *r = &core->mac[IVAR0 + (q & 7)];
    unsigned shift = ((q & 8) << 1) + (tx ? 8 : 0);

    *r = (*r & ~(0xffu << shift)) | ((uint32_t)v << shift);
}

static uint32_t i210_ivar_read(I210State *s, unsigned n)
{
    uint32_t v = 0;
    unsigned k;

    for (k = 0; k < 2; k++) {
        unsigned q = 2 * n + k;
        v |= (uint32_t)i210_ivar_get82576(&s->core, q, false) << (16 * k);
        v |= (uint32_t)i210_ivar_get82576(&s->core, q, true) << (16 * k + 8);
    }
    return v;
}

static void i210_ivar_write(I210State *s, unsigned n, uint32_t val)
{
    unsigned k;

    for (k = 0; k < 2; k++) {
        unsigned q = 2 * n + k;
        i210_ivar_set82576(&s->core, q, false, val >> (16 * k));
        i210_ivar_set82576(&s->core, q, true, val >> (16 * k + 8));
    }
}

/* Register access */

static uint64_t i210_reg_read(I210State *s, hwaddr addr)
{
    IGBCore *core = &s->core;

    if (addr == E1000_EECD) {
        uint32_t v = igb_core_read(core, addr, 4) | E1000_EECD_AUTO_RD;
        if (i210_is_i350(s)) {
            v = (v & ~E1000_EECD_SIZE_EX_MASK) | I350_EECD_SIZE_EX;
        }
        return i210_has_flash(s) ? v | I210_EECD_FLASH_DETECTED
                                 : v & ~I210_EECD_FLASH_DETECTED;
    }
    if (addr == E1000_EEMNGCTL && i210_is_i350(s)) {
        /* the I350 keeps EEMNGCTL where the 82576 has it (I210: 0x12030) */
        return igb_core_read(core, addr, 4) | I210_EEMNGCTL_CFG_DONE0;
    }
    if (addr >= E1000_IVAR0 && addr < E1000_IVAR0 + 8 * 4) {
        return i210_ivar_read(s, (addr - E1000_IVAR0) >> 2);
    }
    if (addr == I210_REG_EEMNGCTL) {
        return I210_EEMNGCTL_CFG_DONE0;
    }
    if (addr >= I210_REG_INVM_DATA &&
        addr < I210_REG_INVM_DATA + I210_INVM_SIZE * 4) {
        /* the flash part has no OTP records the drivers use */
        return i210_has_flash(s) ? 0 : s->invm[(addr - I210_REG_INVM_DATA) >> 2];
    }
    if (i210_is_storage_reg(addr)) {
        return core->mac[addr >> 2];
    }
    if (i210_is_zero_stat(addr) || addr == I210_REG_TSICR ||
        i350_is_zero_status(addr)) {
        return 0;
    }
    return igb_core_read(core, addr, 4);
}

static void i210_reg_write(I210State *s, hwaddr addr, uint64_t val)
{
    IGBCore *core = &s->core;

    if (addr == E1000_MDIC) {
        i210_set_mdic(s, val);
        return;
    }
    if (addr >= E1000_IVAR0 && addr < E1000_IVAR0 + 8 * 4) {
        i210_ivar_write(s, (addr - E1000_IVAR0) >> 2, val);
        return;
    }
    if (addr == I210_REG_EEMNGCTL ||
        (addr >= I210_REG_INVM_DATA &&
         addr < I210_REG_INVM_DATA + I210_INVM_SIZE * 4)) {
        return;
    }
    if (i210_is_storage_reg(addr)) {
        core->mac[addr >> 2] = val;
        return;
    }
    if (i210_is_zero_stat(addr) || addr == I210_REG_TSICR ||
        i350_is_zero_status(addr) ||
        (addr >= I210_REG_RQDPC0 && addr < I210_REG_RQDPC0 + 16 * 0x40 &&
         (addr & 0x3f) == (I210_REG_RQDPC0 & 0x3f))) {
        /* write-to-clear statistics and causes: nothing to clear */
        return;
    }
    if (addr == E1000_CTRL && (val & E1000_CTRL_PHY_RST)) {
        i210_phy_reset(s);
    }
    igb_core_write(core, addr, val, 4);
}

static uint64_t i210_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    return i210_reg_read(opaque, addr);
}

static void i210_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned size)
{
    i210_reg_write(opaque, addr, val);
}

static uint64_t i210_io_read(void *opaque, hwaddr addr, unsigned size)
{
    I210State *s = opaque;

    switch (addr) {
    case E1000_IOADDR:
        return s->ioaddr;
    case E1000_IODATA:
        if (s->ioaddr < I210_MMIO_SIZE) {
            return i210_reg_read(s, s->ioaddr & ~3);
        }
        return 0;
    default:
        trace_e1000e_wrn_io_read_unknown(addr);
        return 0;
    }
}

static void i210_io_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    I210State *s = opaque;

    switch (addr) {
    case E1000_IOADDR:
        s->ioaddr = (uint32_t)val;
        return;
    case E1000_IODATA:
        if (s->ioaddr < I210_MMIO_SIZE) {
            i210_reg_write(s, s->ioaddr & ~3, val);
        }
        return;
    default:
        trace_e1000e_wrn_io_write_unknown(addr);
        return;
    }
}

static const MemoryRegionOps mmio_ops = {
    .read = i210_mmio_read,
    .write = i210_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static const MemoryRegionOps io_ops = {
    .read = i210_io_read,
    .write = i210_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void i210_write_config(PCIDevice *dev, uint32_t addr,
                              uint32_t val, int len)
{
    I210State *s = I210(dev);

    pci_default_write_config(dev, addr, val, len);
    if (s->has_flr) {
        pcie_cap_flr_write_config(dev, addr, val, len);
    }

    if (range_covers_byte(addr, len, PCI_COMMAND) &&
        (dev->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        igb_start_recv(&s->core);
    }
}

static bool i210_nc_can_receive(NetClientState *nc)
{
    I210State *s = qemu_get_nic_opaque(nc);
    return igb_can_receive(&s->core);
}

static ssize_t i210_nc_receive_iov(NetClientState *nc,
                                   const struct iovec *iov, int iovcnt)
{
    I210State *s = qemu_get_nic_opaque(nc);
    return igb_receive_iov(&s->core, iov, iovcnt);
}

static ssize_t i210_nc_receive(NetClientState *nc, const uint8_t *buf,
                               size_t size)
{
    I210State *s = qemu_get_nic_opaque(nc);
    return igb_receive(&s->core, buf, size);
}

static void i210_set_link_status(NetClientState *nc)
{
    I210State *s = qemu_get_nic_opaque(nc);
    igb_core_set_link_status(&s->core);
}

static NetClientInfo net_i210_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = i210_nc_can_receive,
    .receive = i210_nc_receive,
    .receive_iov = i210_nc_receive_iov,
    .link_status_changed = i210_set_link_status,
};

/*
 * Shadow RAM image (I210 datasheet, NVM map): words 0-2 MAC address
 * (filled in), 0x0A init control 1, 0x0B subsystem ID, 0x0C subsystem
 * vendor, 0x0D device ID (filled in), 0x0F init control 2, 0x24 init
 * control 3 (internal MDIO, copper), 0x37 alternate MAC pointer
 * (0xFFFF: none), 0x3F checksum (words 0..0x3F sum to 0xBABA).
 */
static const uint16_t i210_eeprom_template[] = {
  /*        Address        |Compat.|ID LED | NVMver|    OEM sp.    */
    0x0000, 0x0000, 0x0000, 0x0000, 0xffff, 0x0d01, 0xffff, 0xffff,
  /*      PBA      |ICtrl1 | SSID  | SVID  | DevID |-------|ICtrl2 */
    0x1040, 0xffff, 0x002b, 0x0000, 0x8086, 0x1533, 0x0000, 0x70c3,
  /* SwPin0|-------| EESZ  |-------|ICtrl3 |PCI-tc | MSIX  | APtr  */
    0x0004, 0x0000, 0x5c00, 0x0000, 0x2880, 0x0014, 0x4a40, 0xffff,
  /* PCIe Init. Conf 1,2,3 |PCICtrl| LD1   |-------|-------| LD0,2 */
    0x0000, 0x0000, 0x0000, 0x0403, 0x0784, 0x0000, 0x0000, 0x0602,
  /* SwPin1| FunC  |LAN-PWR|ManHwC |ICtrl3 | IOVct |VDevID |-------*/
    0x0004, 0x0020, 0x0000, 0x004a, 0x2080, 0x0000, 0x0000, 0x0000,
  /*---------------| LD1,3 | LD0,2 | ROEnd | ROSta | Wdog  |AltMAC */
    0x0000, 0x0000, 0x4784, 0x4602, 0x0000, 0x0000, 0x1000, 0xffff,
  /*-------------------------------------------------------------- */
    0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
  /*----------------------------------------------| ??    |CHKSUM */
    0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0x0000,
};

static void i210_nvm_checksum(uint16_t *section)
{
    uint16_t sum = 0;
    int i;

    for (i = 0; i < 0x3f; i++) {
        sum += section[i];
    }
    section[0x3f] = 0xbaba - sum;
}

/*
 * The I350's EEPROM has a 64-word section per LAN function, at 0x00,
 * 0x80, 0xC0 and 0x100 (Linux NVM_82580_LAN_FUNC_OFFSET, the same in
 * OpenBSD), each with its own MAC address and checksum; Linux checks all
 * four. The model is function 0; the others get copies of its section
 * with the next MAC addresses, as on a four-port card.
 */
static void i350_prepare_nvm_sections(I210State *s)
{
    uint16_t *ee = s->core.eeprom;
    int f;

    for (f = 1; f < I350_NVM_SECTIONS; f++) {
        uint16_t *sec = ee + 0x40 + 0x40 * f;

        memcpy(sec, ee, 0x40 * sizeof(*ee));
        sec[2] = (sec[2] & 0x00ff) | (((sec[2] >> 8) + f) & 0xff) << 8;
        i210_nvm_checksum(sec);
    }
}

static void i210_prepare_nvm(I210State *s, const uint8_t *macaddr)
{
    uint16_t *ee = s->core.eeprom;
    int i;

    /* the core put the class's device ID in words 0x0B and 0x0D */
    ee[0x0b] = 0x0000;
    ee[0x0d] = s->device_id;
    i210_nvm_checksum(ee);
    if (i210_is_i350(s)) {
        i350_prepare_nvm_sections(s);
    }

    /* iNVM: one word-autoload record per MAC address word, then empty */
    memset(s->invm, 0, sizeof(s->invm));
    for (i = 0; i < 3; i++) {
        uint16_t w = macaddr[2 * i] | (macaddr[2 * i + 1] << 8);
        s->invm[i] = ((uint32_t)w << 16) | (i << 9) | I210_INVM_WORD_AUTOLOAD;
    }
}

static unsigned i210_msix_vectors(I210State *s)
{
    return i210_is_i350(s) ? I350_MSIX_VEC_NUM : I210_MSIX_VEC_NUM;
}

static void i210_init_msix(I210State *s)
{
    int i, res;

    res = msix_init(PCI_DEVICE(s), i210_msix_vectors(s),
                    &s->msix, I210_MSIX_IDX, 0,
                    &s->msix, I210_MSIX_IDX, 0x2000,
                    0x70, NULL);
    if (res < 0) {
        trace_e1000e_msix_init_fail(res);
    } else {
        for (i = 0; i < i210_msix_vectors(s); i++) {
            msix_vector_use(PCI_DEVICE(s), i);
        }
    }
}

static void i210_cleanup_msix(I210State *s)
{
    msix_unuse_all_vectors(PCI_DEVICE(s));
    msix_uninit(PCI_DEVICE(s), &s->msix, &s->msix);
}

static void i210_init_net_peer(I210State *s, PCIDevice *pci_dev,
                               uint8_t *macaddr)
{
    DeviceState *dev = DEVICE(pci_dev);
    NetClientState *nc;
    int i;

    s->nic = qemu_new_nic(&net_i210_info, &s->conf,
        object_get_typename(OBJECT(s)), dev->id, &dev->mem_reentrancy_guard, s);

    s->core.max_queue_num = s->conf.peers.queues ? s->conf.peers.queues - 1 : 0;

    trace_e1000e_mac_set_permanent(MAC_ARG(macaddr));
    memcpy(s->core.permanent_mac, macaddr, sizeof(s->core.permanent_mac));

    qemu_format_nic_info_str(qemu_get_queue(s->nic), macaddr);

    for (i = 0; i < s->conf.peers.queues; i++) {
        nc = qemu_get_subqueue(s->nic, i);
        if (!nc->peer || !qemu_has_vnet_hdr(nc->peer)) {
            return;
        }
    }

    s->core.has_vnet = true;
    for (i = 0; i < s->conf.peers.queues; i++) {
        nc = qemu_get_subqueue(s->nic, i);
        qemu_set_vnet_hdr_len(nc->peer, sizeof(struct virtio_net_hdr));
    }
}

static int i210_add_pm_capability(PCIDevice *pdev, uint8_t offset,
                                  uint16_t pmc)
{
    Error *local_err = NULL;
    int ret = pci_pm_init(pdev, offset, &local_err);

    if (local_err) {
        error_report_err(local_err);
        return ret;
    }

    pci_set_word(pdev->config + offset + PCI_PM_PMC,
                 PCI_PM_CAP_VER_1_1 | pmc);
    pci_set_word(pdev->wmask + offset + PCI_PM_CTRL,
                 PCI_PM_CTRL_STATE_MASK |
                 PCI_PM_CTRL_PME_ENABLE |
                 PCI_PM_CTRL_DATA_SEL_MASK);
    pci_set_word(pdev->w1cmask + offset + PCI_PM_CTRL,
                 PCI_PM_CTRL_PME_STATUS);
    return ret;
}

static void i210_pci_realize(PCIDevice *pci_dev, Error **errp)
{
    I210State *s = I210(pci_dev);
    uint8_t *macaddr;
    uint64_t dsn;
    int ret, i;

    switch (s->device_id) {
    case I210_DEV_ID_COPPER:
    case I210_DEV_ID_I211_COPPER:
    case I210_DEV_ID_COPPER_FLASHLESS:
    case I350_DEV_ID_COPPER:
        break;
    default:
        error_setg(errp, "i210: device-id 0x%04x is not an I210/I211/I350 "
                   "copper part (0x1533, 0x1539, 0x157b, 0x1521)",
                   s->device_id);
        return;
    }
    if (s->revision == I210_REVISION_DEFAULT) {
        s->revision = i210_is_i350(s) ? 1 : 3;
    }

    pci_dev->config_write = i210_write_config;

    pci_config_set_device_id(pci_dev->config, s->device_id);
    pci_config_set_revision(pci_dev->config, s->revision);
    pci_set_word(pci_dev->config + PCI_SUBSYSTEM_VENDOR_ID,
                 PCI_VENDOR_ID_INTEL);
    pci_set_word(pci_dev->config + PCI_SUBSYSTEM_ID, 0x0000);

    pci_dev->config[PCI_CACHE_LINE_SIZE] = 0x10;
    pci_dev->config[PCI_INTERRUPT_PIN] = 1;

    memory_region_init_io(&s->mmio, OBJECT(s), &mmio_ops, s,
                          "i210-mmio", I210_MMIO_SIZE);
    pci_register_bar(pci_dev, I210_MMIO_IDX,
                     PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio);

    memory_region_init_io(&s->io, OBJECT(s), &io_ops, s,
                          "i210-io", I210_IO_SIZE);
    pci_register_bar(pci_dev, I210_IO_IDX,
                     PCI_BASE_ADDRESS_SPACE_IO, &s->io);

    memory_region_init(&s->msix, OBJECT(s), "i210-msix", I210_MSIX_SIZE);
    pci_register_bar(pci_dev, I210_MSIX_IDX,
                     PCI_BASE_ADDRESS_SPACE_MEMORY, &s->msix);

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    macaddr = s->conf.macaddr.a;

    /* Add PCI capabilities in reverse order */
    assert(pcie_endpoint_cap_init(pci_dev, 0xa0) > 0);

    i210_init_msix(s);

    ret = msi_init(pci_dev, 0x50, 1, true, true, NULL);
    if (ret) {
        trace_e1000e_msi_init_fail(ret);
    }

    if (i210_add_pm_capability(pci_dev, 0x40, PCI_PM_CAP_DSI) < 0) {
        hw_error("Failed to initialize PM capability");
    }

    /* PCIe extended capabilities (in order) */
    if (s->has_flr) {
        pcie_cap_flr_init(pci_dev);
    }

    if (pcie_aer_init(pci_dev, 1, 0x100, 0x40, errp) < 0) {
        hw_error("Failed to initialize AER capability");
    }

    /* The serial number capability carries the MAC as an EUI-64. */
    dsn = ((uint64_t)macaddr[0] << 56) | ((uint64_t)macaddr[1] << 48) |
          ((uint64_t)macaddr[2] << 40) | (0xfffeULL << 24) |
          ((uint64_t)macaddr[3] << 16) | ((uint64_t)macaddr[4] << 8) |
          macaddr[5];
    pcie_dev_ser_num_init(pci_dev, 0x140, dsn);

    i210_init_net_peer(s, pci_dev, macaddr);

    s->core.owner = &s->parent_obj;
    s->core.owner_nic = s->nic;

    igb_core_pci_realize(&s->core, i210_eeprom_template,
                         sizeof(i210_eeprom_template), macaddr);
    i210_prepare_nvm(s, macaddr);

    /*
     * EITR's interval field is bits 14:2 in 1.024 us steps, so the raw
     * register value counts 256 ns (Linux igb: 648 = ~6000 ints/s). The
     * core arms its timers at 1024 ns per unit, 4x too slow.
     */
    for (i = 0; i < IGB_INTR_NUM; i++) {
        s->core.eitr[i].delay_resolution_ns = I210_EITR_NS_RES;
    }

    i210_phy_reset(s);
}

static void i210_pci_uninit(PCIDevice *pci_dev)
{
    I210State *s = I210(pci_dev);

    igb_core_pci_uninit(&s->core);
    pcie_cap_exit(pci_dev);
    qemu_del_nic(s->nic);
    i210_cleanup_msix(s);
    msi_uninit(pci_dev);
}

static void i210_qdev_reset_hold(Object *obj, ResetType type)
{
    I210State *s = I210(obj);

    igb_core_reset(&s->core);
    i210_phy_reset(s);
}

static int i210_pre_save(void *opaque)
{
    I210State *s = opaque;

    igb_core_pre_save(&s->core);
    return 0;
}

static int i210_post_load(void *opaque, int version_id)
{
    I210State *s = opaque;

    return igb_core_post_load(&s->core);
}

static const VMStateDescription i210_vmstate_tx_ctx = {
    .name = "i210-tx-ctx",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(vlan_macip_lens, struct e1000_adv_tx_context_desc),
        VMSTATE_UINT32(seqnum_seed, struct e1000_adv_tx_context_desc),
        VMSTATE_UINT32(type_tucmd_mlhl, struct e1000_adv_tx_context_desc),
        VMSTATE_UINT32(mss_l4len_idx, struct e1000_adv_tx_context_desc),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription i210_vmstate_tx = {
    .name = "i210-tx",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(ctx, struct igb_tx, 2, 0, i210_vmstate_tx_ctx,
                             struct e1000_adv_tx_context_desc),
        VMSTATE_UINT32(first_cmd_type_len, struct igb_tx),
        VMSTATE_UINT32(first_olinfo_status, struct igb_tx),
        VMSTATE_BOOL(first, struct igb_tx),
        VMSTATE_BOOL(skip_cp, struct igb_tx),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription i210_vmstate_intr_timer = {
    .name = "i210-intr-timer",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, IGBIntrDelayTimer),
        VMSTATE_BOOL(running, IGBIntrDelayTimer),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription i210_vmstate = {
    .name = "i210",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = i210_pre_save,
    .post_load = i210_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, I210State),
        VMSTATE_MSIX(parent_obj, I210State),

        VMSTATE_UINT32(ioaddr, I210State),
        VMSTATE_UINT8(core.rx_desc_len, I210State),
        VMSTATE_UINT16_ARRAY(core.eeprom, I210State, IGB_EEPROM_SIZE),
        VMSTATE_UINT16_ARRAY(core.phy, I210State, MAX_PHY_REG_ADDRESS + 1),
        VMSTATE_UINT32_ARRAY(core.mac, I210State, E1000E_MAC_SIZE),
        VMSTATE_UINT8_ARRAY(core.permanent_mac, I210State, ETH_ALEN),
        VMSTATE_STRUCT_ARRAY(core.eitr, I210State, IGB_INTR_NUM, 0,
                             i210_vmstate_intr_timer, IGBIntrDelayTimer),
        VMSTATE_UINT32_ARRAY(core.eitr_guest_value, I210State, IGB_INTR_NUM),
        VMSTATE_STRUCT_ARRAY(core.tx, I210State, IGB_NUM_QUEUES, 0,
                             i210_vmstate_tx, struct igb_tx),
        VMSTATE_INT64(core.timadj, I210State),

        VMSTATE_UINT16(phy_page, I210State),
        VMSTATE_UINT16_2DARRAY(phy_regs, I210State, I210_PHY_PAGES, 32),
        VMSTATE_UINT32_ARRAY(invm, I210State, I210_INVM_SIZE),
        VMSTATE_END_OF_LIST()
    }
};

static const Property i210_properties[] = {
    DEFINE_NIC_PROPERTIES(I210State, conf),
    DEFINE_PROP_BOOL("x-pcie-flr-init", I210State, has_flr, true),
    DEFINE_PROP_UINT16("device-id", I210State, device_id, I210_DEV_ID_COPPER),
    DEFINE_PROP_UINT8("revision", I210State, revision, I210_REVISION_DEFAULT),
};

static void i210_class_init(ObjectClass *class, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(class);
    ResettableClass *rc = RESETTABLE_CLASS(class);
    PCIDeviceClass *c = PCI_DEVICE_CLASS(class);

    c->realize = i210_pci_realize;
    c->exit = i210_pci_uninit;
    c->vendor_id = PCI_VENDOR_ID_INTEL;
    c->device_id = I210_DEV_ID_COPPER;
    c->revision = 3;
    c->class_id = PCI_CLASS_NETWORK_ETHERNET;

    rc->phases.hold = i210_qdev_reset_hold;

    dc->desc = "Intel I210/I211/I350 Gigabit Ethernet Controller";
    dc->vmsd = &i210_vmstate;

    device_class_set_props(dc, i210_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static void i210_instance_init(Object *obj)
{
    I210State *s = I210(obj);
    device_add_bootindex_property(obj, &s->conf.bootindex,
                                  "bootindex", "/ethernet-phy@0",
                                  DEVICE(obj));
}

static const TypeInfo i210_info = {
    .name = TYPE_I210,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(I210State),
    .class_init = i210_class_init,
    .instance_init = i210_instance_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { }
    },
};

static void i210_register_types(void)
{
    type_register_static(&i210_info);
}

type_init(i210_register_types)
