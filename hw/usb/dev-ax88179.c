/*
 * ASIX AX88179 USB 3.0 to Gigabit Ethernet controller (0b95:1790), and with
 * product-id=0x178a the AX88178A (the same MAC behind USB 2.0)
 *
 * Copyright (c) 2026 the Anthem authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Modelled at the level the drivers use it (Linux ax88179_178a, OpenBSD axen):
 *
 *  - Vendor control requests: bRequest 1 reads/writes the MAC register file
 *    (wValue = first register, wLength = bytes), 2 the PHY (wValue = PHY
 *    address, wIndex = register), 4 one EEPROM word (wValue = word), 5 the
 *    eFuse (64 bytes). bRequest 0x81 (Linux polls it for the TX FIFO state)
 *    reads as zero.
 *  - An RTL8211-style GMII PHY at address 3 that links at 1000/full after a
 *    short autonegotiation.
 *  - Bulk IN (EP 2): frames aggregated into one transfer the way the chip does
 *    it: each frame is a 2-byte 0xeeee pseudo header, the frame and its 4-byte
 *    FCS, padded to 8 bytes; then one 32-bit header per frame
 *    (length << 16 | flags); then a 32-bit trailer (header offset << 16 |
 *    count).
 *  - Bulk OUT (EP 3): frames each behind an 8-byte header (length, then
 *    MSS | padding flags 0x80008000). The MSS enables TCP segmentation; TX
 *    checksum insertion follows the TX_COE register.
 *  - Interrupt IN (EP 1): 8 bytes, bit 16 of the first word is the link, sent
 *    on every change and at the endpoint's 128 ms interval.
 *  - Full, high and SuperSpeed descriptors; the "USB uplink" register reports
 *    the speed the device is attached at.
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/log.h"
#include "qemu/queue.h"
#include "hw/usb/usb.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "net/net.h"
#include "net/eth.h"
#include "net/checksum.h"
#include "hw/net/mii.h"
#include "system/system.h"
#include "qapi/error.h"
#include "desc.h"
#include "trace.h"
#include <zlib.h>

#define TYPE_USB_AX88179 "usb-ax88179"
OBJECT_DECLARE_SIMPLE_TYPE(AX88179State, USB_AX88179)

/* vendor requests */
#define AX_ACCESS_MAC           0x01
#define AX_ACCESS_PHY           0x02
#define AX_ACCESS_EEPROM        0x04
#define AX_ACCESS_EFUSE         0x05
#define AX_RELOAD_EEPROM_EFUSE  0x06
#define AX_FIFO_STATUS          0x81

/* MAC registers */
#define AX_USB_UPLINK           0x02
#define   AX_UPLINK_FS          0x01
#define   AX_UPLINK_HS          0x02
#define   AX_UPLINK_SS          0x04
#define AX_GENERAL_STATUS       0x03
#define   AX_GS_SECLD           0x04    /* UA2 silicon */
#define AX_SROM_ADDR            0x07
#define AX_SROM_DATA_LO         0x08
#define AX_SROM_DATA_HI         0x09
#define AX_SROM_CMD             0x0a
#define   AX_SROM_RD            0x04
#define   AX_SROM_WR            0x08
#define   AX_SROM_BUSY          0x10
#define AX_RX_CTL               0x0b    /* 16 bit */
#define   AX_RXCTL_PRO          0x0001
#define   AX_RXCTL_AMALL        0x0002
#define   AX_RXCTL_AB           0x0008
#define   AX_RXCTL_AM           0x0010
#define   AX_RXCTL_START        0x0080
#define AX_NODE_ID              0x10    /* 6 bytes */
#define AX_MULTI_FILTER         0x16    /* 8 bytes */
#define AX_MEDIUM_STATUS        0x22    /* 16 bit */
#define   AX_MEDIUM_RECV_EN     0x0100
#define AX_MONITOR_MODE         0x24
#define AX_PHYPWR_RSTCTL        0x26    /* 16 bit */
#define   AX_PHYPWR_IPRL        0x0020
#define AX_RX_BULKIN_QCTRL      0x2e    /* 5 bytes: ctrl, timer lo/hi, size, ifg */
#define AX_CLK_SELECT           0x33
#define AX_RX_COE               0x34
#define   AX_RXCOE_IP           0x01
#define   AX_RXCOE_TCP          0x02
#define   AX_RXCOE_UDP          0x04
#define   AX_RXCOE_TCPV6        0x20
#define   AX_RXCOE_UDPV6        0x40
#define AX_TX_COE               0x35
#define   AX_TXCOE_IP           0x01
#define   AX_TXCOE_TCP          0x02
#define   AX_TXCOE_UDP          0x04
#define   AX_TXCOE_TCPV6        0x20
#define   AX_TXCOE_UDPV6        0x40

/* RX per-frame header */
#define AX_RXHDR_DROP_ERR       (1u << 31)
#define AX_RXHDR_CRC_ERR        (1u << 29)
#define AX_RXHDR_MCAST          (1u << 15)
#define AX_RXHDR_RX_OK          (1u << 11)
#define AX_RXHDR_L3_IPV4        (1u << 5)
#define AX_RXHDR_L3_IPV6        (2u << 5)
#define AX_RXHDR_L4_UDP         (1u << 2)
#define AX_RXHDR_L4_TCP         (4u << 2)
#define AX_RXHDR_L3CSUM_ERR     (1u << 1)
#define AX_RXHDR_L4CSUM_ERR     (1u << 0)

/* TX header word 2 */
#define AX_TXHDR_PAD            0x80008000u
#define AX_TXHDR_MSS_MASK       0x3fffu

/* PHY */
#define AX_PHY_ADDR             3
#define PHY_PAGE_SEL            0x1f
#define PHY_SR                  0x11    /* RTL8211 PHY specific status */
#define   PHY_SR_1000           0x8000
#define   PHY_SR_FDX            0x2000
#define   PHY_SR_PAGE_RX        0x1000
#define   PHY_SR_RESOLVED       0x0800
#define   PHY_SR_LINK           0x0400

#define AX_EP_INTR              1
#define AX_EP_BULK_IN           2
#define AX_EP_BULK_OUT          3

#define AX_RXQ_MAX_FRAMES       128
#define AX_RXQ_MAX_BYTES        (96 * 1024)
#define AX_MAX_FRAME            9216
#define AX_TXBUF_SIZE           (64 * 1024)
#define AX_AUTONEG_NS           (300 * SCALE_MS)
#define AX_INTR_PERIOD_NS       (128 * SCALE_MS)

typedef struct AXRxFrame {
    QSIMPLEQ_ENTRY(AXRxFrame) next;
    uint32_t hdr;
    uint32_t len;       /* 2 + frame + 4 */
    uint8_t data[];
} AXRxFrame;

struct AX88179State {
    USBDevice dev;

    NICState *nic;
    NICConf conf;
    uint16_t product_id;

    uint8_t mac[256];
    uint16_t eeprom[256];
    uint8_t efuse[64];

    uint16_t phy[32];
    uint16_t phy_page_regs[8][32];
    uint16_t mmd_addr[32];
    uint16_t mmd_data[32][64];
    bool phy_link;              /* autonegotiation finished with a partner */
    QEMUTimer *autoneg_timer;

    QEMUTimer *intr_timer;
    QEMUBH *rx_bh;
    bool intr_pending;
    USBEndpoint *ep_intr;
    USBEndpoint *ep_bulk_in;

    QSIMPLEQ_HEAD(, AXRxFrame) rxq;
    uint32_t rxq_frames;
    uint32_t rxq_bytes;

    uint8_t *txbuf;
    uint32_t txlen;
    uint8_t txseg[AX_MAX_FRAME + 64];
};

enum {
    STR_MANUFACTURER = 1,
    STR_PRODUCT,
    STR_SERIALNUMBER,
};

static const USBDescStrings ax_strings = {
    [STR_MANUFACTURER] = "ASIX Elec. Corp.",
    [STR_PRODUCT]      = "AX88179",
    [STR_SERIALNUMBER] = "000000000000",
};

#define AX_IFACE(mps_bulk, burst, intr_ival)                                \
    {                                                                       \
        .bInterfaceNumber   = 0,                                            \
        .bNumEndpoints      = 3,                                            \
        .bInterfaceClass    = USB_CLASS_VENDOR_SPEC,                        \
        .bInterfaceSubClass = 0xff,                                         \
        .bInterfaceProtocol = 0x00,                                         \
        .eps = (USBDescEndpoint[]) {                                        \
            {                                                               \
                .bEndpointAddress  = USB_DIR_IN | AX_EP_INTR,               \
                .bmAttributes      = USB_ENDPOINT_XFER_INT,                 \
                .wMaxPacketSize    = 16,                                    \
                .bInterval         = intr_ival,                             \
                .wBytesPerInterval = 16,                                    \
            }, {                                                            \
                .bEndpointAddress  = USB_DIR_IN | AX_EP_BULK_IN,            \
                .bmAttributes      = USB_ENDPOINT_XFER_BULK,                \
                .wMaxPacketSize    = mps_bulk,                              \
                .bMaxBurst         = burst,                                 \
            }, {                                                            \
                .bEndpointAddress  = USB_DIR_OUT | AX_EP_BULK_OUT,          \
                .bmAttributes      = USB_ENDPOINT_XFER_BULK,                \
                .wMaxPacketSize    = mps_bulk,                              \
                .bMaxBurst         = burst,                                 \
            },                                                              \
        },                                                                  \
    }

static const USBDescIface ax_iface_full = AX_IFACE(64, 0, 128);
static const USBDescIface ax_iface_high = AX_IFACE(512, 0, 11);
static const USBDescIface ax_iface_super = AX_IFACE(1024, 3, 11);

#define AX_DEVICE(bcd, mps0, power, iface)                                       \
    {                                                                       \
        .bcdUSB             = bcd,                                          \
        .bMaxPacketSize0    = mps0,                                         \
        .bNumConfigurations = 1,                                            \
        .confs = (USBDescConfig[]) {                                        \
            {                                                               \
                .bNumInterfaces      = 1,                                   \
                .bConfigurationValue = 1,                                   \
                .bmAttributes        = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,\
                .bMaxPower           = power,                               \
                .nif = 1,                                                   \
                .ifs = &iface,                                              \
            },                                                              \
        },                                                                  \
    }

static const USBDescDevice ax_device_full = AX_DEVICE(0x0200, 64, 124, ax_iface_full);
static const USBDescDevice ax_device_high = AX_DEVICE(0x0210, 64, 124, ax_iface_high);
/* SuperSpeed counts bMaxPower in 8 mA units, the others in 2 mA */
static const USBDescDevice ax_device_super = AX_DEVICE(0x0300, 9, 62, ax_iface_super);

static const USBDesc ax_desc = {
    .id = {
        .idVendor       = 0x0b95,
        .idProduct      = 0x1790,
        .bcdDevice      = 0x0100,   /* 0x0200 would be the AX88179A */
        .iManufacturer  = STR_MANUFACTURER,
        .iProduct       = STR_PRODUCT,
        .iSerialNumber  = STR_SERIALNUMBER,
    },
    .full  = &ax_device_full,
    .high  = &ax_device_high,
    .super = &ax_device_super,
    .str   = ax_strings,
};

/* the AX88178A: the same MAC and framing behind a USB 2.0 PHY (product-id=0x178a) */
static const USBDescStrings ax_strings_178a = {
    [STR_MANUFACTURER] = "ASIX Elec. Corp.",
    [STR_PRODUCT]      = "AX88178A",
    [STR_SERIALNUMBER] = "000000000000",
};

static const USBDesc ax_desc_178a = {
    .id = {
        .idVendor       = 0x0b95,
        .idProduct      = 0x178a,
        .bcdDevice      = 0x0100,
        .iManufacturer  = STR_MANUFACTURER,
        .iProduct       = STR_PRODUCT,
        .iSerialNumber  = STR_SERIALNUMBER,
    },
    .full  = &ax_device_full,
    .high  = &ax_device_high,
    .str   = ax_strings_178a,
};

/* ---- link, PHY ---------------------------------------------------------- */

static bool ax_phy_powered(AX88179State *s)
{
    return (lduw_le_p(&s->mac[AX_PHYPWR_RSTCTL]) & AX_PHYPWR_IPRL) &&
           !(s->phy[MII_BMCR] & MII_BMCR_PDOWN);
}

static bool ax_link_up(AX88179State *s)
{
    return s->phy_link && ax_phy_powered(s) &&
           !qemu_get_queue(s->nic)->link_down;
}

static void ax_intr_kick(AX88179State *s)
{
    s->intr_pending = true;
    usb_wakeup(s->ep_intr, 0);
}

static void ax_link_changed(AX88179State *s, bool was_up)
{
    bool up = ax_link_up(s);

    if (up != was_up) {
        trace_usb_ax88179_link(up);
        ax_intr_kick(s);
    }
}

static void ax_phy_restart_an(AX88179State *s)
{
    bool was = ax_link_up(s);

    s->phy_link = false;
    ax_link_changed(s, was);
    if (ax_phy_powered(s) && !qemu_get_queue(s->nic)->link_down) {
        timer_mod(s->autoneg_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + AX_AUTONEG_NS);
    } else {
        timer_del(s->autoneg_timer);
    }
}

static void ax_autoneg_done(void *opaque)
{
    AX88179State *s = opaque;
    bool was = ax_link_up(s);

    s->phy_link = true;
    ax_link_changed(s, was);
    if (ax_link_up(s)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void ax_phy_reset(AX88179State *s)
{
    memset(s->phy, 0, sizeof(s->phy));
    memset(s->phy_page_regs, 0, sizeof(s->phy_page_regs));
    memset(s->mmd_addr, 0, sizeof(s->mmd_addr));
    memset(s->mmd_data, 0, sizeof(s->mmd_data));
    s->phy[MII_BMCR] = MII_BMCR_AUTOEN | MII_BMCR_FD | MII_BMCR_SPEED1000;
    s->phy[MII_PHYID1] = 0x001c;            /* Realtek OUI, RTL8211 rev 5 */
    s->phy[MII_PHYID2] = 0xc915;
    s->phy[MII_ANAR] = 0x0de1;
    s->phy[MII_CTRL1000] = 0x0300;
}

static uint16_t ax_phy_read(AX88179State *s, int addr, int reg)
{
    uint16_t page = s->phy[PHY_PAGE_SEL] & 7;
    bool up = ax_link_up(s);
    uint16_t val;

    if (addr != AX_PHY_ADDR) {
        return 0xffff;
    }
    reg &= 0x1f;
    if (reg == PHY_PAGE_SEL) {
        return s->phy[PHY_PAGE_SEL];
    }
    if (page) {
        /* LED, EEE and vendor pages: plain storage */
        return s->phy_page_regs[page][reg];
    }
    switch (reg) {
    case MII_BMSR:
        val = MII_BMSR_100TX_FD | MII_BMSR_100TX_HD | MII_BMSR_10T_FD |
              MII_BMSR_10T_HD | MII_BMSR_EXTSTAT | MII_BMSR_MFPS |
              MII_BMSR_AUTONEG | MII_BMSR_EXTCAP;
        if (up) {
            val |= MII_BMSR_LINK_ST | MII_BMSR_AN_COMP;
        }
        return val;
    case MII_ANLPAR:
        return up ? 0x45e1 : 0;     /* ACK, pause, 10/100 half/full */
    case MII_ANER:
        return up ? 0x0001 : 0;
    case MII_STAT1000:
        return up ? 0x3c00 : 0;     /* local/remote RX ok, partner 1000 FD/HD */
    case MII_EXTSTAT:
        return 0x3000;
    case MII_MDDAADR: {
        int dev = s->phy[MII_MDDACR] & 0x1f;
        return s->mmd_data[dev][s->mmd_addr[dev] & 63];
    }
    case PHY_SR:
        return up ? (PHY_SR_1000 | PHY_SR_FDX | PHY_SR_PAGE_RX |
                     PHY_SR_RESOLVED | PHY_SR_LINK) : 0;
    default:
        return s->phy[reg];
    }
}

static void ax_phy_write(AX88179State *s, int addr, int reg, uint16_t val)
{
    uint16_t page = s->phy[PHY_PAGE_SEL] & 7;

    if (addr != AX_PHY_ADDR) {
        return;
    }
    reg &= 0x1f;
    if (reg == PHY_PAGE_SEL) {
        s->phy[PHY_PAGE_SEL] = val;
        return;
    }
    if (page) {
        s->phy_page_regs[page][reg] = val;
        return;
    }
    switch (reg) {
    case MII_BMCR: {
        bool was = ax_link_up(s);
        if (val & MII_BMCR_RESET) {
            ax_phy_reset(s);
            ax_phy_restart_an(s);
            return;
        }
        s->phy[MII_BMCR] = val & ~MII_BMCR_ANRESTART;
        if ((val & MII_BMCR_ANRESTART) || (was && !ax_phy_powered(s)) ||
            (!was && ax_phy_powered(s) && !s->phy_link)) {
            ax_phy_restart_an(s);
        }
        return;
    }
    case MII_MDDACR:
        s->phy[MII_MDDACR] = val;
        return;
    case MII_MDDAADR: {
        int dev = s->phy[MII_MDDACR] & 0x1f;
        if (s->phy[MII_MDDACR] & 0xc000) {
            s->mmd_data[dev][s->mmd_addr[dev] & 63] = val;
        } else {
            s->mmd_addr[dev] = val;
        }
        return;
    }
    case MII_BMSR:
    case MII_PHYID1:
    case MII_PHYID2:
    case MII_ANLPAR:
    case MII_ANER:
    case MII_STAT1000:
    case MII_EXTSTAT:
    case PHY_SR:
        return;
    default:
        s->phy[reg] = val;
    }
}

/* ---- EEPROM / eFuse ----------------------------------------------------- */

static void ax_rom_init(AX88179State *s)
{
    const uint8_t *m = s->conf.macaddr.a;
    uint16_t csum;
    int i;

    /*
     * Linux validates bytes 6..10: (sum of 6..9, folded) + byte 10 == 0xff.
     * Words 0..2 hold the node ID the chip loads into NODE_ID at power-up.
     * 0x42 is the LED mode (bit 15 valid), 0x43 the auto-detach flags (bit 8
     * clear: no auto-detach, which a VM cannot honour anyway).
     */
    memset(s->eeprom, 0xff, sizeof(s->eeprom));
    s->eeprom[0] = m[0] | m[1] << 8;
    s->eeprom[1] = m[2] | m[3] << 8;
    s->eeprom[2] = m[4] | m[5] << 8;
    s->eeprom[3] = s->product_id;
    s->eeprom[4] = 0x0b95;
    csum = (s->product_id & 0xff) + (s->product_id >> 8) + 0x95 + 0x0b;
    csum = (csum >> 8) + (csum & 0xff);
    s->eeprom[5] = 0xff00 | (uint8_t)(0xff - csum);
    s->eeprom[0x3c] = 0xffff;
    s->eeprom[0x42] = 0x8000 | 0x0001;
    s->eeprom[0x43] = 0x0000;

    /* eFuse: same node ID, all 64 bytes sum (folded) to 0xff */
    memset(s->efuse, 0, sizeof(s->efuse));
    s->efuse[0] = 0x00;
    memcpy(&s->efuse[1], m, 6);
    s->efuse[51] = 0x80;
    s->efuse[52] = 0x01;
    csum = 0;
    for (i = 0; i < 63; i++) {
        csum += s->efuse[i];
    }
    while (csum > 0xff) {
        csum = (csum & 0xff) + (csum >> 8);
    }
    s->efuse[63] = 0xff - csum;
}

/* ---- MAC register file -------------------------------------------------- */

static void ax_mac_reset(AX88179State *s)
{
    memset(s->mac, 0, sizeof(s->mac));
    s->mac[AX_GENERAL_STATUS] = AX_GS_SECLD;
    memcpy(&s->mac[AX_NODE_ID], s->conf.macaddr.a, 6);
    /* bulk-in queue: 24 KiB, as after power-up on SuperSpeed */
    s->mac[AX_RX_BULKIN_QCTRL + 0] = 0x07;
    s->mac[AX_RX_BULKIN_QCTRL + 1] = 0x4f;
    s->mac[AX_RX_BULKIN_QCTRL + 3] = 0x17;
    s->mac[AX_RX_BULKIN_QCTRL + 4] = 0xff;
}

static uint8_t ax_uplink(AX88179State *s)
{
    switch (s->dev.speed) {
    case USB_SPEED_SUPER:
        return AX_UPLINK_SS;
    case USB_SPEED_HIGH:
        return AX_UPLINK_HS;
    default:
        return AX_UPLINK_FS;
    }
}

static bool ax_rx_running(AX88179State *s)
{
    return s->dev.config &&
           (lduw_le_p(&s->mac[AX_RX_CTL]) & AX_RXCTL_START) &&
           (lduw_le_p(&s->mac[AX_MEDIUM_STATUS]) & AX_MEDIUM_RECV_EN) &&
           ax_link_up(s);
}

static void ax_rxq_clear(AX88179State *s)
{
    AXRxFrame *f;

    while ((f = QSIMPLEQ_FIRST(&s->rxq))) {
        QSIMPLEQ_REMOVE_HEAD(&s->rxq, next);
        g_free(f);
    }
    s->rxq_frames = 0;
    s->rxq_bytes = 0;
}

static void ax_mac_read(AX88179State *s, int reg, int len, uint8_t *out)
{
    int i;

    for (i = 0; i < len; i++) {
        int r = (reg + i) & 0xff;
        switch (r) {
        case AX_USB_UPLINK:
            out[i] = ax_uplink(s);
            break;
        default:
            out[i] = s->mac[r];
        }
    }
}

static void ax_mac_write(AX88179State *s, int reg, int len, const uint8_t *in)
{
    uint16_t old_pwr = lduw_le_p(&s->mac[AX_PHYPWR_RSTCTL]);
    bool was_running = ax_rx_running(s);
    bool was_up = ax_link_up(s);
    bool srom = false;
    int i;

    for (i = 0; i < len; i++) {
        int r = (reg + i) & 0xff;
        switch (r) {
        case AX_USB_UPLINK:
        case AX_GENERAL_STATUS:
            break;
        case AX_SROM_CMD:
            s->mac[r] = in[i];
            srom = true;
            break;
        default:
            s->mac[r] = in[i];
        }
    }

    if (srom) {
        uint8_t cmd = s->mac[AX_SROM_CMD];
        uint8_t a = s->mac[AX_SROM_ADDR];
        if (cmd & AX_SROM_RD) {
            stw_le_p(&s->mac[AX_SROM_DATA_LO], s->eeprom[a]);
        } else if (cmd & AX_SROM_WR) {
            s->eeprom[a] = lduw_le_p(&s->mac[AX_SROM_DATA_LO]);
        }
        s->mac[AX_SROM_CMD] = cmd & ~AX_SROM_BUSY & ~(AX_SROM_RD | AX_SROM_WR);
    }

    /* IPRL low holds the PHY in reset; its rising edge restarts it. */
    if ((old_pwr ^ lduw_le_p(&s->mac[AX_PHYPWR_RSTCTL])) & AX_PHYPWR_IPRL) {
        if (old_pwr & AX_PHYPWR_IPRL) {
            timer_del(s->autoneg_timer);
            s->phy_link = false;
            ax_link_changed(s, was_up);
        } else {
            ax_phy_reset(s);
            ax_phy_restart_an(s);
        }
    }

    if (was_running && !ax_rx_running(s)) {
        ax_rxq_clear(s);
    } else if (!was_running && ax_rx_running(s)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

/* ---- control ------------------------------------------------------------ */

static void ax_handle_reset(USBDevice *dev)
{
    AX88179State *s = USB_AX88179(dev);

    trace_usb_ax88179_reset();
    ax_rxq_clear(s);
    s->txlen = 0;
    ax_mac_reset(s);
    ax_phy_reset(s);
    timer_del(s->autoneg_timer);
    s->phy_link = false;
    s->intr_pending = false;
}

static void ax_handle_control(USBDevice *dev, USBPacket *p, int request,
                              int value, int index, int length, uint8_t *data)
{
    AX88179State *s = USB_AX88179(dev);
    int ret;

    ret = usb_desc_handle_control(dev, p, request, value, index, length, data);
    if (ret >= 0) {
        return;
    }

    switch (request) {
    case VendorDeviceRequest | AX_ACCESS_MAC:
        ax_mac_read(s, value, length, data);
        p->actual_length = length;
        break;
    case VendorDeviceOutRequest | AX_ACCESS_MAC:
        ax_mac_write(s, value, length, data);
        break;
    case VendorDeviceRequest | AX_ACCESS_PHY:
        if (length < 2) {
            goto stall;
        }
        stw_le_p(data, ax_phy_read(s, value, index));
        p->actual_length = 2;
        break;
    case VendorDeviceOutRequest | AX_ACCESS_PHY:
        if (length < 2) {
            goto stall;
        }
        ax_phy_write(s, value, index, lduw_le_p(data));
        break;
    case VendorDeviceRequest | AX_ACCESS_EEPROM: {
        int i;
        for (i = 0; i + 1 < length; i += 2) {
            stw_le_p(data + i, s->eeprom[(value + i / 2) & 0xff]);
        }
        p->actual_length = length & ~1;
        break;
    }
    case VendorDeviceOutRequest | AX_ACCESS_EEPROM:
        if (length >= 2) {
            s->eeprom[value & 0xff] = lduw_le_p(data);
        }
        break;
    case VendorDeviceRequest | AX_ACCESS_EFUSE:
        length = MIN(length, (int)sizeof(s->efuse) - (value & 63));
        memcpy(data, &s->efuse[value & 63], length);
        p->actual_length = length;
        break;
    case VendorDeviceOutRequest | AX_RELOAD_EEPROM_EFUSE:
        memcpy(&s->mac[AX_NODE_ID], s->conf.macaddr.a, 6);
        break;
    case VendorDeviceRequest | AX_FIFO_STATUS:
        memset(data, 0, length);
        p->actual_length = length;
        break;
    default:
        if ((request >> 8) == (USB_DIR_IN | USB_TYPE_VENDOR | USB_RECIP_DEVICE)) {
            /* unknown vendor read: the chip answers, so do we */
            trace_usb_ax88179_unknown_req(request, value, index, length);
            memset(data, 0, length);
            p->actual_length = length;
            break;
        }
        if ((request >> 8) == (USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE)) {
            trace_usb_ax88179_unknown_req(request, value, index, length);
            break;
        }
    stall:
        trace_usb_ax88179_unknown_req(request, value, index, length);
        p->status = USB_RET_STALL;
        return;
    }
    trace_usb_ax88179_ctrl(request, value, index, length,
                           length >= 2 ? lduw_le_p(data) : (length ? data[0] : 0));
}

/* ---- checksums ---------------------------------------------------------- */

/*
 * Returns the L3/L4 header bits for a received frame and checks or computes
 * checksums. With fix set, writes correct IPv4 header and TCP/UDP checksums
 * per the TX_COE mask (the chip ignores whatever the driver put there).
 */
static uint32_t ax_csum(uint8_t *f, size_t len, uint8_t coe, bool fix)
{
    uint32_t bits = 0;
    size_t l3 = ETH_HLEN, l4, l4len;
    uint16_t proto = lduw_be_p(f + 12);
    uint8_t l4proto;
    uint32_t sum;
    bool v6;

    if (len < ETH_HLEN + 20) {
        return 0;
    }
    if (proto == ETH_P_VLAN) {
        l3 += 4;
        proto = lduw_be_p(f + 16);
    }
    if (proto == ETH_P_IP && len >= l3 + 20 && (f[l3] >> 4) == 4) {
        size_t ihl = (f[l3] & 15) * 4;
        size_t tot = lduw_be_p(f + l3 + 2);
        v6 = false;
        bits |= AX_RXHDR_L3_IPV4;
        if (ihl < 20 || l3 + ihl > len || tot < ihl || l3 + tot > len) {
            return bits;
        }
        if (coe & AX_RXCOE_IP) {
            if (fix) {
                stw_be_p(f + l3 + 10, 0);
                stw_be_p(f + l3 + 10, net_raw_checksum(f + l3, ihl));
            } else if (net_raw_checksum(f + l3, ihl) != 0) {
                bits |= AX_RXHDR_L3CSUM_ERR;
            }
        }
        if (lduw_be_p(f + l3 + 6) & 0x3fff) {
            return bits;    /* fragment: no L4 */
        }
        l4proto = f[l3 + 9];
        l4 = l3 + ihl;
        l4len = tot - ihl;
        sum = net_checksum_add(8, f + l3 + 12);
    } else if (proto == ETH_P_IPV6 && len >= l3 + 40 && (f[l3] >> 4) == 6) {
        size_t plen = lduw_be_p(f + l3 + 4);
        v6 = true;
        bits |= AX_RXHDR_L3_IPV6;
        l4proto = f[l3 + 6];   /* no extension headers */
        l4 = l3 + 40;
        l4len = plen;
        if (l4 + l4len > len) {
            return bits;
        }
        sum = net_checksum_add(32, f + l3 + 8);
    } else {
        return 0;
    }

    if (l4proto == IP_PROTO_TCP && l4len >= 20) {
        bits |= AX_RXHDR_L4_TCP;
        if (!(coe & (v6 ? AX_RXCOE_TCPV6 : AX_RXCOE_TCP))) {
            return bits;
        }
        sum += IP_PROTO_TCP + l4len;
        if (fix) {
            stw_be_p(f + l4 + 16, 0);
            sum += net_checksum_add(l4len, f + l4);
            stw_be_p(f + l4 + 16, net_checksum_finish(sum));
        } else if (net_checksum_finish(sum + net_checksum_add(l4len, f + l4))) {
            bits |= AX_RXHDR_L4CSUM_ERR;
        }
    } else if (l4proto == IP_PROTO_UDP && l4len >= 8) {
        bits |= AX_RXHDR_L4_UDP;
        if (!(coe & (v6 ? AX_RXCOE_UDPV6 : AX_RXCOE_UDP))) {
            return bits;
        }
        sum += IP_PROTO_UDP + l4len;
        if (fix) {
            uint16_t c;
            stw_be_p(f + l4 + 6, 0);
            sum += net_checksum_add(l4len, f + l4);
            c = net_checksum_finish(sum);
            stw_be_p(f + l4 + 6, c ? c : 0xffff);
        } else if (lduw_be_p(f + l4 + 6) != 0 || v6) {
            if (net_checksum_finish(sum + net_checksum_add(l4len, f + l4))) {
                bits |= AX_RXHDR_L4CSUM_ERR;
            }
        }
    }
    return bits;
}

/* ---- receive ------------------------------------------------------------ */

static bool ax_rx_filter(AX88179State *s, const uint8_t *buf)
{
    uint16_t ctl = lduw_le_p(&s->mac[AX_RX_CTL]);
    unsigned h;

    if (ctl & AX_RXCTL_PRO) {
        return true;
    }
    if (is_broadcast_ether_addr(buf)) {
        return ctl & AX_RXCTL_AB;
    }
    if (is_multicast_ether_addr(buf)) {
        if (ctl & AX_RXCTL_AMALL) {
            return true;
        }
        if (!(ctl & AX_RXCTL_AM)) {
            return false;
        }
        h = net_crc32(buf, ETH_ALEN) >> 26;
        return s->mac[AX_MULTI_FILTER + h / 8] & (1 << (h % 8));
    }
    return !memcmp(buf, &s->mac[AX_NODE_ID], ETH_ALEN);
}

static bool ax_can_receive(NetClientState *nc)
{
    AX88179State *s = qemu_get_nic_opaque(nc);

    if (!ax_rx_running(s)) {
        return true;    /* dropped in receive, like a stopped MAC */
    }
    return s->rxq_frames < AX_RXQ_MAX_FRAMES &&
           s->rxq_bytes + AX_MAX_FRAME < AX_RXQ_MAX_BYTES;
}

static ssize_t ax_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    AX88179State *s = qemu_get_nic_opaque(nc);
    size_t flen = MAX(size, ETH_ZLEN);
    AXRxFrame *f;
    uint32_t fcs;

    if (!ax_rx_running(s) || size < ETH_HLEN || size > AX_MAX_FRAME) {
        return size;
    }
    if (!ax_rx_filter(s, buf)) {
        trace_usb_ax88179_rx_filtered(size);
        return size;
    }
    if (s->rxq_frames >= AX_RXQ_MAX_FRAMES ||
        s->rxq_bytes + AX_MAX_FRAME >= AX_RXQ_MAX_BYTES) {
        return 0;
    }

    f = g_malloc(sizeof(*f) + 2 + flen + 4);
    f->data[0] = 0xee;
    f->data[1] = 0xee;
    memcpy(f->data + 2, buf, size);
    memset(f->data + 2 + size, 0, flen - size);
    fcs = crc32(0, f->data + 2, flen);
    stl_le_p(f->data + 2 + flen, fcs);
    f->len = 2 + flen + 4;
    f->hdr = (f->len << 16) | AX_RXHDR_RX_OK |
             ax_csum(f->data + 2, flen, s->mac[AX_RX_COE], false);
    if (is_multicast_ether_addr(buf)) {
        f->hdr |= AX_RXHDR_MCAST;
    }

    QSIMPLEQ_INSERT_TAIL(&s->rxq, f, next);
    s->rxq_frames++;
    s->rxq_bytes += f->len;
    trace_usb_ax88179_rx(size, f->hdr, s->rxq_frames);
    /*
     * Complete the bulk-in transfer from a bottom half, not here: the netdev
     * usually hands over a burst in one go, and the chip would aggregate it.
     */
    qemu_bh_schedule(s->rx_bh);
    return size;
}

static void ax_bulk_in(AX88179State *s, USBPacket *p)
{
    uint32_t limit = MIN(p->iov.size, (s->mac[AX_RX_BULKIN_QCTRL + 3] + 1u) * 1024);
    uint32_t off = 0, n = 0, hdrs[AX_RXQ_MAX_FRAMES];
    bool was_full = !ax_can_receive(qemu_get_queue(s->nic));
    uint8_t pad[8] = { 0 };
    AXRxFrame *f;

    while ((f = QSIMPLEQ_FIRST(&s->rxq))) {
        uint32_t padded = ROUND_UP(f->len, 8);
        /* this frame, the headers so far plus its own, and the trailer */
        if (off + padded + 4 * (n + 1) + 4 > limit) {
            if (n == 0 && limit < p->iov.size && padded + 8 <= p->iov.size) {
                limit = p->iov.size;    /* a jumbo frame always goes alone */
                continue;
            }
            break;
        }
        usb_packet_copy(p, f->data, f->len);
        usb_packet_copy(p, pad, padded - f->len);
        hdrs[n++] = cpu_to_le32(f->hdr);
        off += padded;
        QSIMPLEQ_REMOVE_HEAD(&s->rxq, next);
        s->rxq_frames--;
        s->rxq_bytes -= f->len;
        g_free(f);
    }
    if (n == 0) {
        p->status = USB_RET_NAK;
        return;
    }
    usb_packet_copy(p, hdrs, 4 * n);
    stl_le_p(pad, (off << 16) | n);
    usb_packet_copy(p, pad, 4);
    trace_usb_ax88179_bulk_in(n, p->actual_length, p->iov.size);

    if (was_full) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void ax_rx_bh(void *opaque)
{
    AX88179State *s = opaque;

    usb_wakeup(s->ep_bulk_in, 0);
}

/* ---- transmit ----------------------------------------------------------- */

static void ax_send(AX88179State *s, uint8_t *f, size_t len)
{
    ax_csum(f, len, s->mac[AX_TX_COE], true);
    qemu_send_packet(qemu_get_queue(s->nic), f, len);
}

/* Cuts a TCP frame into MSS-sized segments, as the chip's large send does. */
static void ax_tso(AX88179State *s, uint8_t *f, size_t len, uint32_t mss)
{
    size_t l3 = ETH_HLEN, l4, hlen, payload, off;
    uint16_t proto = lduw_be_p(f + 12);
    uint32_t seq;
    uint16_t id = 0;
    uint8_t flags;
    bool v6;

    if (proto == ETH_P_VLAN) {
        l3 += 4;
        proto = lduw_be_p(f + 16);
    }
    if (proto == ETH_P_IP && len >= l3 + 20 && f[l3 + 9] == IP_PROTO_TCP) {
        v6 = false;
        l4 = l3 + (f[l3] & 15) * 4;
        id = lduw_be_p(f + l3 + 4);
    } else if (proto == ETH_P_IPV6 && len >= l3 + 40 && f[l3 + 6] == IP_PROTO_TCP) {
        v6 = true;
        l4 = l3 + 40;
    } else {
        ax_send(s, f, len);
        return;
    }
    if (len < l4 + 20) {
        ax_send(s, f, len);
        return;
    }
    hlen = l4 + (f[l4 + 12] >> 4) * 4;
    if (hlen > len || hlen > 256 || len - hlen <= mss) {
        ax_send(s, f, len);
        return;
    }
    payload = len - hlen;
    seq = ldl_be_p(f + l4 + 4);
    flags = f[l4 + 13];

    for (off = 0; off < payload; off += mss) {
        size_t seg = MIN(mss, payload - off);
        uint8_t *o = s->txseg;
        bool last = off + seg >= payload;

        memcpy(o, f, hlen);
        memcpy(o + hlen, f + hlen + off, seg);
        if (v6) {
            stw_be_p(o + l3 + 4, hlen - l4 + seg);
        } else {
            stw_be_p(o + l3 + 2, hlen - l3 + seg);
            stw_be_p(o + l3 + 4, id++);
        }
        stl_be_p(o + l4 + 4, seq + off);
        o[l4 + 13] = last ? flags : (flags & ~(TH_FIN | TH_PUSH));
        if (off) {
            o[l4 + 13] &= ~TH_CWR;
        }
        /* segments always get their checksums, whatever TX_COE says */
        ax_csum(o, hlen + seg, 0xff, true);
        qemu_send_packet(qemu_get_queue(s->nic), o, hlen + seg);
    }
}

static void ax_bulk_out(AX88179State *s, USBPacket *p)
{
    size_t n = p->iov.size, pos = 0;
    bool short_xfer = (n % p->ep->max_packet_size) != 0 || n == 0;

    if (s->txlen + n > AX_TXBUF_SIZE) {
        trace_usb_ax88179_tx_overflow(s->txlen, n);
        s->txlen = 0;
        n = MIN(n, AX_TXBUF_SIZE);
    }
    usb_packet_copy(p, s->txbuf + s->txlen, n);
    s->txlen += n;

    while (s->txlen - pos >= 8) {
        uint32_t len = ldl_le_p(s->txbuf + pos) & 0x1fffff;
        uint32_t w2 = ldl_le_p(s->txbuf + pos + 4);

        if (len == 0) {
            pos += 8;       /* padding header */
            if (w2 & AX_TXHDR_PAD) {
                pos = s->txlen;
            }
            continue;
        }
        if (len > s->txlen - pos - 8) {
            if (len > AX_TXBUF_SIZE - 8) {
                pos = s->txlen;     /* garbage, drop the transfer */
            }
            break;
        }
        trace_usb_ax88179_tx(len, w2);
        if (ax_link_up(s) && len >= ETH_HLEN && len <= AX_TXBUF_SIZE - 8) {
            uint32_t mss = w2 & AX_TXHDR_MSS_MASK;
            if (mss && len <= AX_MAX_FRAME + 16384) {
                ax_tso(s, s->txbuf + pos + 8, len, mss);
            } else if (len <= AX_MAX_FRAME) {
                ax_send(s, s->txbuf + pos + 8, len);
            }
        }
        pos += 8 + len;
        if (w2 & AX_TXHDR_PAD) {
            pos = s->txlen;     /* the rest of the transfer is padding */
        }
    }

    if (short_xfer) {
        /* end of transfer: anything left is padding (Linux adds one byte) */
        pos = s->txlen;
    }
    memmove(s->txbuf, s->txbuf + pos, s->txlen - pos);
    s->txlen -= pos;
}

/* ---- interrupt endpoint ------------------------------------------------- */

static void ax_intr_in(AX88179State *s, USBPacket *p)
{
    uint8_t buf[8] = { 0 };

    if (!s->intr_pending) {
        p->status = USB_RET_NAK;
        return;
    }
    s->intr_pending = false;
    stl_le_p(buf, ax_link_up(s) ? (1u << 16) : 0);
    usb_packet_copy(p, buf, MIN(sizeof(buf), p->iov.size));
}

static void ax_intr_tick(void *opaque)
{
    AX88179State *s = opaque;

    if (s->dev.config) {
        ax_intr_kick(s);
    }
    timer_mod(s->intr_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + AX_INTR_PERIOD_NS);
}

static void ax_handle_data(USBDevice *dev, USBPacket *p)
{
    AX88179State *s = USB_AX88179(dev);

    if (p->pid == USB_TOKEN_IN && p->ep->nr == AX_EP_INTR) {
        ax_intr_in(s, p);
    } else if (p->pid == USB_TOKEN_IN && p->ep->nr == AX_EP_BULK_IN) {
        ax_bulk_in(s, p);
    } else if (p->pid == USB_TOKEN_OUT && p->ep->nr == AX_EP_BULK_OUT) {
        ax_bulk_out(s, p);
    } else {
        p->status = USB_RET_STALL;
    }
    trace_usb_ax88179_data(p->pid, p->ep->nr, p->iov.size, p->status, p->actual_length);
}

/* ---- netdev, lifecycle -------------------------------------------------- */

static void ax_set_link_status(NetClientState *nc)
{
    AX88179State *s = qemu_get_nic_opaque(nc);

    if (nc->link_down) {
        bool was = s->phy_link && ax_phy_powered(s);
        timer_del(s->autoneg_timer);
        s->phy_link = false;
        ax_link_changed(s, was);
    } else if (!s->phy_link) {
        ax_phy_restart_an(s);
    }
}

static void ax_cleanup(NetClientState *nc)
{
    AX88179State *s = qemu_get_nic_opaque(nc);

    s->nic = NULL;
}

static NetClientInfo ax_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = ax_can_receive,
    .receive = ax_receive,
    .link_status_changed = ax_set_link_status,
    .cleanup = ax_cleanup,
};

static void ax_realize(USBDevice *dev, Error **errp)
{
    AX88179State *s = USB_AX88179(dev);
    char serial[13];

    switch (s->product_id) {
    case 0x1790:
        break;
    case 0x178a:
        dev->usb_desc = &ax_desc_178a;
        break;
    default:
        error_setg(errp, "usb-ax88179: product-id must be 0x1790 (AX88179) or 0x178a (AX88178A)");
        return;
    }
    usb_desc_init(dev);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    /* like the real part, the serial number string is the node ID */
    snprintf(serial, sizeof(serial), "%02X%02X%02X%02X%02X%02X",
             s->conf.macaddr.a[0], s->conf.macaddr.a[1], s->conf.macaddr.a[2],
             s->conf.macaddr.a[3], s->conf.macaddr.a[4], s->conf.macaddr.a[5]);
    usb_desc_set_string(dev, STR_SERIALNUMBER, serial);

    s->ep_intr = usb_ep_get(dev, USB_TOKEN_IN, AX_EP_INTR);
    s->ep_bulk_in = usb_ep_get(dev, USB_TOKEN_IN, AX_EP_BULK_IN);
    QSIMPLEQ_INIT(&s->rxq);
    s->txbuf = g_malloc(AX_TXBUF_SIZE);
    s->autoneg_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ax_autoneg_done, s);
    s->intr_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, ax_intr_tick, s);
    s->rx_bh = qemu_bh_new_guarded(ax_rx_bh, s, &dev->qdev.mem_reentrancy_guard);
    timer_mod(s->intr_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + AX_INTR_PERIOD_NS);

    ax_rom_init(s);
    ax_mac_reset(s);
    ax_phy_reset(s);

    s->nic = qemu_new_nic(&ax_net_info, &s->conf,
                          object_get_typename(OBJECT(s)), dev->qdev.id,
                          &dev->qdev.mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static void ax_unrealize(USBDevice *dev)
{
    AX88179State *s = USB_AX88179(dev);

    timer_free(s->autoneg_timer);
    timer_free(s->intr_timer);
    qemu_bh_delete(s->rx_bh);
    ax_rxq_clear(s);
    g_free(s->txbuf);
    qemu_del_nic(s->nic);
}

static void ax_instance_init(Object *obj)
{
    USBDevice *dev = USB_DEVICE(obj);
    AX88179State *s = USB_AX88179(dev);

    device_add_bootindex_property(obj, &s->conf.bootindex, "bootindex",
                                  "/ethernet-phy@0", &dev->qdev);
}

static const VMStateDescription vmstate_ax88179 = {
    .name = "usb-ax88179",
    .unmigratable = 1,
};

static const Property ax_properties[] = {
    DEFINE_NIC_PROPERTIES(AX88179State, conf),
    DEFINE_PROP_UINT16("product-id", AX88179State, product_id, 0x1790),
};

static void ax_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->realize        = ax_realize;
    uc->unrealize      = ax_unrealize;
    uc->product_desc   = "ASIX AX88179 USB 3.0 Gigabit Ethernet";
    uc->usb_desc       = &ax_desc;
    uc->handle_attach  = usb_desc_attach;
    uc->handle_reset   = ax_handle_reset;
    uc->handle_control = ax_handle_control;
    uc->handle_data    = ax_handle_data;
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    dc->desc = "ASIX AX88179 USB 3.0 Gigabit Ethernet";
    dc->fw_name = "network";
    dc->vmsd = &vmstate_ax88179;
    device_class_set_props(dc, ax_properties);
}

static const TypeInfo ax_info = {
    .name          = TYPE_USB_AX88179,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(AX88179State),
    .class_init    = ax_class_init,
    .instance_init = ax_instance_init,
};

static void ax_register_types(void)
{
    type_register_static(&ax_info);
}

type_init(ax_register_types)
