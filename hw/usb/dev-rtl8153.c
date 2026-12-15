/*
 * Realtek RTL8153 USB 3.0 gigabit Ethernet adapter
 *
 * Copyright (c) 2026 Anthem contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Two USB configurations, as on the real chip:
 *   1. vendor specific (class 0xff): Realtek's own protocol. Registers are read and written with vendor
 *      control transfers (request 5, wValue = OCP address, wIndex = 0x0100 for the PLA (MAC) space or 0 for the
 *      USB space, low byte = byte enables). Bulk IN carries aggregated frames each behind a 24-byte rx_desc,
 *      bulk OUT frames each behind an 8-byte tx_desc (with checksum and large-send offload), interrupt IN a
 *      16-bit status (bit 2 = link). This is what Linux r8152 and OpenBSD ure(4) use.
 *   2. CDC ECM (class 2/6 + CDC data): one frame per bulk transfer, NetworkConnection and ConnectionSpeedChange
 *      notifications on the interrupt endpoint. This is what drivers without a vendor driver use.
 * The register file is plain storage except for the bits drivers poll or that change the data path; the PHY is
 * reached through the PLA window 0xb000-0xbfff with PLA_OCP_GPHY_BASE as its upper nibble (standard MII
 * registers at 0xa400 + 2 * reg). Interrupt endpoints are paced by the host controller's bInterval handling.
 *
 * usb-rtl8156 (a child type) is the RTL8156/8156B 2.5 gigabit chip: the same vendor protocol and descriptors with
 * its own chip versions and a 2.5G PHY (PHYSTATUS bit 10, 2.5G advertisement and partner ability in PHY OCP
 * 0xa5d4/0xa5d6), and CDC NCM instead of ECM as configuration 2: NTB16 transfer blocks (NTH16 header, datagrams,
 * NDP16 table) on the bulk endpoints, NCM control requests on interface 0.
 *
 * Written from the behaviour of Linux's r8152 and cdc_ncm drivers and OpenBSD's ure(4) (register names follow
 * them) and the USB CDC ECM 1.2 and NCM 1.0 specifications; QEMU's dev-network.c is the template for the USB side.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/usb/usb.h"
#include "migration/vmstate.h"
#include "desc.h"
#include "net/net.h"
#include "net/eth.h"
#include "net/checksum.h"
#include "qemu/error-report.h"
#include "qemu/iov.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qom/object.h"
#include "system/dma.h"
#include "system/system.h"
#include "trace.h"
#include "../net/net_tx_pkt.h"

/* both chips are instances of one abstract type: one state, one set of functions, per-chip properties */
#define TYPE_USB_RTL815X "usb-rtl815x"
#define TYPE_USB_RTL8153 "usb-rtl8153"
#define TYPE_USB_RTL8156 "usb-rtl8156"
OBJECT_DECLARE_SIMPLE_TYPE(USBRTL8153State, USB_RTL815X)

/* control transfers of the vendor protocol */
#define RTL_REQ_REGS            0x05
#define MCU_TYPE_PLA            0x0100

/* PLA (MAC) registers */
#define PLA_IDR                 0xc000
#define PLA_RCR                 0xc010
#define PLA_RMS                 0xc016
#define PLA_MAR                 0xcd00
#define PLA_BACKUP              0xd000
#define PLA_EXTRA_STATUS        0xd398
#define PLA_PHY_WINDOW          0xb000  /* .. 0xbfff: PHY OCP, base from PLA_OCP_GPHY_BASE */
#define PLA_ALDPS_STS           0xe000  /* bit 8 polled after ALDPS is turned off */
#define PLA_BOOT_CTRL           0xe004
#define PLA_TCR0                0xe610
#define PLA_TCR1                0xe612
#define PLA_RSTTALLY            0xe800
#define PLA_CR                  0xe813
#define PLA_OOB_CTRL            0xe84f
#define PLA_CPCR                0xe854
#define PLA_MISC_1              0xe85a
#define PLA_OCP_GPHY_BASE       0xe86c
#define PLA_TALLYCNT            0xe890
#define PLA_SFF_STS_7           0xe8de
#define PLA_PHYSTATUS           0xe908

#define RCR_AAP                 0x01
#define RCR_APM                 0x02
#define RCR_AM                  0x04
#define RCR_AB                  0x08
#define AUTOLOAD_DONE           0x0002
#define TCR0_TX_EMPTY           0x0800
#define VERSION_MASK            0x7cf0
#define TALLY_RESET             0x0001
#define CR_RST                  0x10
#define CR_RE                   0x08
#define CR_TE                   0x04
#define NOW_IS_OOB              0x80
#define OOB_READY_BITS          0x32    /* TXFIFO_EMPTY | RXFIFO_EMPTY | LINK_LIST_READY */
#define CPCR_RX_VLAN            0x0040
#define RXDY_GATED_EN           0x0008
#define RE_INIT_LL              0x8000
#define CUR_LINK_OK             0x8000
#define PHYSTATUS_1000_FULL     0x0073  /* tx/rx flow, 1000, link, full duplex */
#define PHYSTATUS_2500_FULL     0x0463  /* tx/rx flow, 2500 (bit 10), link, full duplex */

/* USB space registers */
#define USB_DEV_STAT            0xb808
#define USB_USB_CTRL            0xd406
#define RX_AGG_DISABLE          0x0010

/* PHY OCP addresses */
#define OCP_BASE_MII            0xa400
#define OCP_PHY_STATUS          0xa420
#define OCP_SRAM_ADDR           0xa436
#define OCP_SRAM_DATA           0xa438
#define OCP_10GBT_CTRL          0xa5d4  /* RTL8156: bit 7 advertises 2.5GBASE-T */
#define OCP_10GBT_STAT          0xa5d6  /* RTL8156: bit 5 partner 2.5G, bits 13/12 local/remote OK */
#define OCP_PHY_PATCH_STAT      0xb800
#define OCP_PHY_PATCH_CMD       0xb820
#define OCP_SRAM2_ADDR          0xb87c
#define OCP_SRAM2_DATA          0xb87e
#define PHY_STAT_LAN_ON         3
#define PATCH_READY             0x0040
#define PATCH_REQUEST           0x0010

/* rx_desc (24 bytes) and tx_desc (8 bytes) */
#define RX_DESC_SIZE            24
#define RX_ALIGN                8
#define TX_DESC_SIZE            8
#define TX_ALIGN                4
#define RX_LEN_MASK             0x7fff
#define RD_UDP_CS               (1u << 23)
#define RD_TCP_CS               (1u << 22)
#define RD_IPV6_CS              (1u << 20)
#define RD_IPV4_CS              (1u << 19)
#define RX_VLAN_TAG             (1u << 16)
#define TX_FS                   (1u << 31)
#define TX_LS                   (1u << 30)
#define GTSENDV4                (1u << 28)
#define GTSENDV6                (1u << 27)
#define GTTCPHO_SHIFT           18
#define TX_LEN_MAX              0x3ffffu
#define UDP_CS                  (1u << 31)
#define TCP_CS                  (1u << 30)
#define IPV4_CS                 (1u << 29)
#define IPV6_CS                 (1u << 28)
#define MSS_SHIFT               17
#define MSS_MAX                 0x7ffu
#define TX_VLAN_TAG             (1u << 16)

#define INTR_LINK               0x0004

/* CDC */
#define USB_CDC_SUBCLASS_ETHERNET       0x06
#define USB_CDC_HEADER_TYPE             0x00
#define USB_CDC_UNION_TYPE              0x06
#define USB_CDC_ETHERNET_TYPE           0x0f
#define CDC_SET_ETHERNET_MULTICAST_FILTERS 0x40
#define CDC_SET_ETHERNET_PM_PATTERN_FILTER 0x41
#define CDC_GET_ETHERNET_PM_PATTERN_FILTER 0x42
#define CDC_SET_ETHERNET_PACKET_FILTER  0x43
#define CDC_GET_ETHERNET_STATISTIC      0x44
#define CDC_NOTIFY_NETWORK_CONNECTION   0x00
#define CDC_NOTIFY_SPEED_CHANGE         0x2a
#define CDC_FILTER_PROMISCUOUS          0x01
#define CDC_FILTER_ALL_MULTICAST        0x02
#define CDC_FILTER_DIRECTED             0x04
#define CDC_FILTER_BROADCAST            0x08
#define CDC_FILTER_MULTICAST            0x10

/* CDC NCM 1.0 */
#define USB_CDC_SUBCLASS_NCM            0x0d
#define USB_CDC_NCM_TYPE                0x1a
#define USB_CDC_PROTO_NTB               0x01
#define NCM_GET_NTB_PARAMETERS          0x80
#define NCM_GET_NET_ADDRESS             0x81
#define NCM_SET_NET_ADDRESS             0x82
#define NCM_GET_NTB_FORMAT              0x83
#define NCM_SET_NTB_FORMAT              0x84
#define NCM_GET_NTB_INPUT_SIZE          0x85
#define NCM_SET_NTB_INPUT_SIZE          0x86
#define NCM_GET_MAX_DATAGRAM_SIZE       0x87
#define NCM_SET_MAX_DATAGRAM_SIZE       0x88
#define NCM_GET_CRC_MODE                0x89
#define NCM_SET_CRC_MODE                0x8a
#define NCM_NCAP                        0x0b    /* packet filter, net address, max datagram size */
#define NTH16_SIGN                      0x484d434e  /* "NCMH" */
#define NDP16_NOCRC_SIGN                0x304d434e  /* "NCM0" */
#define NDP16_CRC_SIGN                  0x314d434e  /* "NCM1" */
#define NTH16_SIZE                      12
#define NDP16_HDR                       8
#define NCM_ALIGN                       4       /* wNdpIn/OutDivisor and wNdpIn/OutAlignment */
#define NCM_NTB_IN_MAX                  32768   /* dwNtbInMaxSize offered */
#define NCM_NTB_OUT_MAX                 32768   /* dwNtbOutMaxSize */
#define NCM_NTB_MIN                     2048    /* smallest dwNtbInMaxSize a host may ask for */
#define NCM_MAX_DGRAMS                  64      /* datagrams the model puts in one NTB */
#define NCM_MAX_SEGMENT                 1514

/* superspeed features a host may set on the device (USB 3.2 table 9-7) */
#define USB_DEVICE_U1_ENABLE    48
#define USB_DEVICE_U2_ENABLE    49
#define USB_DEVICE_LTM_ENABLE   50

#define CONFIG_VENDOR           1
#define CONFIG_ECM              2       /* RTL8153: CDC ECM */
#define CONFIG_NCM              2       /* RTL8156: CDC NCM, in the same place */

#define EP_BULK_IN              1
#define EP_BULK_OUT             2
#define EP_INTR                 3

#define MAX_FRAME               (9 * 1024 + 32)     /* the 8153 takes 9K jumbo frames */
#define RXQ_SLOTS               64
#define TXBUF_SIZE              (128 * 1024)

enum {
    STR_MANUFACTURER = 1,
    STR_PRODUCT,
    STR_MAC,
    STR_SERIAL,
};

static const USBDescStrings rtl8153_strings = {
    [STR_MANUFACTURER] = "Realtek",
    [STR_PRODUCT]      = "USB 10/100/1000 LAN",
    [STR_MAC]          = "000000000000",     /* replaced at realize */
    [STR_SERIAL]       = "000001000000",
};

typedef struct RxSlot {
    uint16_t len;
    uint8_t data[MAX_FRAME];
} RxSlot;

struct USBRTL8153State {
    USBDevice dev;

    NICState *nic;
    NICConf conf;

    /* properties */
    uint16_t vendor_id;
    uint16_t product_id;
    uint16_t bcd_device;
    uint16_t chipver;
    bool ecm;
    bool ncm;                   /* usb-rtl8156: offer configuration 2 (CDC NCM) */
    uint32_t max_speed;         /* Mb/s the partner offers: 1000 on the 8153, 2500 or 1000 on the 8156 */

    bool is_8156;

    USBDesc desc;
    USBDescDevice desc_full;
    USBDescDevice desc_high;
    USBDescDevice desc_super;
    char mac_str[13];

    /* register spaces */
    uint8_t pla[0x10000];
    uint8_t usbr[0x10000];
    uint16_t phy[0x8000];       /* PHY OCP space, by word */
    uint16_t sram[0x10000];
    uint16_t sram2[0x10000];

    bool link_up;
    uint16_t intr_last;

    /* CDC ECM and NCM */
    uint16_t ecm_filter;
    uint8_t cdc_mac[6];         /* directed frames match this (NCM SET_NET_ADDRESS can change it) */
    bool ecm_notify_speed;
    bool ecm_notify_conn;

    /* CDC NCM */
    uint32_t ncm_in_max;        /* dwNtbInMaxSize the host set */
    uint16_t ncm_in_max_dgrams; /* wNtbInMaxDatagrams the host set, 0 = no limit */
    uint16_t ncm_max_dgram;     /* wMaxDatagramSize */
    uint16_t ncm_seq_in;
    uint8_t *ntb;               /* bulk IN transfer block being built */

    /* receive: frames waiting for a bulk IN transfer */
    RxSlot *rxq;
    unsigned rxq_head;
    unsigned rxq_count;
    unsigned rx_off;            /* ECM: bytes of the head frame already sent */

    /* transmit */
    uint8_t *txbuf;             /* bulk OUT bytes not parsed yet */
    size_t txlen;
    uint8_t *txframe;           /* vendor: segments between FS and LS */
    size_t txframe_len;
    struct NetTxPkt *tx_pkt;

    /* statistics (tally counters) */
    uint64_t st_tx_ok, st_rx_ok, st_tx_err, st_rx_uc, st_rx_bc;
    uint32_t st_rx_err, st_rx_mc;
    uint16_t st_rx_missed;

    USBEndpoint *ep_bulk_in;
    QEMUBH *rx_bh;              /* wakes bulk IN once a burst of received frames is queued */
    USBEndpoint *ep_intr;
};

/* ---- descriptors */

static const USBDescIface desc_iface_vendor_super[] = {
    {
        .bInterfaceNumber   = 0,
        .bNumEndpoints      = 3,
        .bInterfaceClass    = USB_CLASS_VENDOR_SPEC,
        .bInterfaceSubClass = 0xff,
        .bInterfaceProtocol = 0x00,
        .eps = (USBDescEndpoint[]) {
            {
                .bEndpointAddress = USB_DIR_IN | EP_BULK_IN,
                .bmAttributes     = USB_ENDPOINT_XFER_BULK,
                .wMaxPacketSize   = 1024,
                .bMaxBurst        = 3,
            }, {
                .bEndpointAddress = USB_DIR_OUT | EP_BULK_OUT,
                .bmAttributes     = USB_ENDPOINT_XFER_BULK,
                .wMaxPacketSize   = 1024,
                .bMaxBurst        = 3,
            }, {
                .bEndpointAddress = USB_DIR_IN | EP_INTR,
                .bmAttributes     = USB_ENDPOINT_XFER_INT,
                .wMaxPacketSize   = 2,
                .bInterval        = 8,
                .wBytesPerInterval = 2,
            },
        },
    },
};

static const USBDescIface desc_iface_vendor_high[] = {
    {
        .bInterfaceNumber   = 0,
        .bNumEndpoints      = 3,
        .bInterfaceClass    = USB_CLASS_VENDOR_SPEC,
        .bInterfaceSubClass = 0xff,
        .bInterfaceProtocol = 0x00,
        .eps = (USBDescEndpoint[]) {
            {
                .bEndpointAddress = USB_DIR_IN | EP_BULK_IN,
                .bmAttributes     = USB_ENDPOINT_XFER_BULK,
                .wMaxPacketSize   = 512,
            }, {
                .bEndpointAddress = USB_DIR_OUT | EP_BULK_OUT,
                .bmAttributes     = USB_ENDPOINT_XFER_BULK,
                .wMaxPacketSize   = 512,
            }, {
                .bEndpointAddress = USB_DIR_IN | EP_INTR,
                .bmAttributes     = USB_ENDPOINT_XFER_INT,
                .wMaxPacketSize   = 2,
                .bInterval        = 8,
            },
        },
    },
};

static const USBDescIface desc_iface_vendor_full[] = {
    {
        .bInterfaceNumber   = 0,
        .bNumEndpoints      = 3,
        .bInterfaceClass    = USB_CLASS_VENDOR_SPEC,
        .bInterfaceSubClass = 0xff,
        .bInterfaceProtocol = 0x00,
        .eps = (USBDescEndpoint[]) {
            {
                .bEndpointAddress = USB_DIR_IN | EP_BULK_IN,
                .bmAttributes     = USB_ENDPOINT_XFER_BULK,
                .wMaxPacketSize   = 64,
            }, {
                .bEndpointAddress = USB_DIR_OUT | EP_BULK_OUT,
                .bmAttributes     = USB_ENDPOINT_XFER_BULK,
                .wMaxPacketSize   = 64,
            }, {
                .bEndpointAddress = USB_DIR_IN | EP_INTR,
                .bmAttributes     = USB_ENDPOINT_XFER_INT,
                .wMaxPacketSize   = 2,
                .bInterval        = 16,
            },
        },
    },
};

static USBDescOther desc_ecm_functional[] = {
    {
        .data = (uint8_t[]) {
            0x05, USB_DT_CS_INTERFACE, USB_CDC_HEADER_TYPE,
            0x10, 0x01,                 /* bcdCDC 1.10 */
        },
    }, {
        .data = (uint8_t[]) {
            0x05, USB_DT_CS_INTERFACE, USB_CDC_UNION_TYPE,
            0x00,                       /* bControlInterface */
            0x01,                       /* bSubordinateInterface0 */
        },
    }, {
        .data = (uint8_t[]) {
            0x0d, USB_DT_CS_INTERFACE, USB_CDC_ETHERNET_TYPE,
            STR_MAC,                    /* iMACAddress */
            0x00, 0x00, 0x00, 0x00,     /* bmEthernetStatistics */
            0xea, 0x05,                 /* wMaxSegmentSize 1514 */
            0x00, 0x00,                 /* wNumberMCFilters */
            0x00,                       /* bNumberPowerFilters */
        },
    },
};

#define ECM_IFACES(mps, burst, bytes_per_interval)                          \
    {                                                                       \
        .bInterfaceNumber   = 0,                                            \
        .bNumEndpoints      = 1,                                            \
        .bInterfaceClass    = USB_CLASS_COMM,                               \
        .bInterfaceSubClass = USB_CDC_SUBCLASS_ETHERNET,                    \
        .bInterfaceProtocol = 0,                                            \
        .ndesc              = ARRAY_SIZE(desc_ecm_functional),              \
        .descs              = desc_ecm_functional,                          \
        .eps = (USBDescEndpoint[]) {                                        \
            {                                                               \
                .bEndpointAddress = USB_DIR_IN | EP_INTR,                   \
                .bmAttributes     = USB_ENDPOINT_XFER_INT,                  \
                .wMaxPacketSize   = 16,                                     \
                .bInterval        = 8,                                      \
                .wBytesPerInterval = bytes_per_interval,                    \
            },                                                              \
        },                                                                  \
    }, {                                                                    \
        .bInterfaceNumber   = 1,                                            \
        .bAlternateSetting  = 0,                                            \
        .bNumEndpoints      = 0,                                            \
        .bInterfaceClass    = USB_CLASS_CDC_DATA,                           \
    }, {                                                                    \
        .bInterfaceNumber   = 1,                                            \
        .bAlternateSetting  = 1,                                            \
        .bNumEndpoints      = 2,                                            \
        .bInterfaceClass    = USB_CLASS_CDC_DATA,                           \
        .eps = (USBDescEndpoint[]) {                                        \
            {                                                               \
                .bEndpointAddress = USB_DIR_IN | EP_BULK_IN,                \
                .bmAttributes     = USB_ENDPOINT_XFER_BULK,                 \
                .wMaxPacketSize   = mps,                                    \
                .bMaxBurst        = burst,                                  \
            }, {                                                            \
                .bEndpointAddress = USB_DIR_OUT | EP_BULK_OUT,              \
                .bmAttributes     = USB_ENDPOINT_XFER_BULK,                 \
                .wMaxPacketSize   = mps,                                    \
                .bMaxBurst        = burst,                                  \
            },                                                              \
        },                                                                  \
    }

static const USBDescIface desc_iface_ecm_super[] = { ECM_IFACES(1024, 3, 16) };
static const USBDescIface desc_iface_ecm_high[] = { ECM_IFACES(512, 0, 0) };
static const USBDescIface desc_iface_ecm_full[] = { ECM_IFACES(64, 0, 0) };

static const USBDescConfig desc_conf_super[] = {
    {
        .bNumInterfaces      = 1,
        .bConfigurationValue = CONFIG_VENDOR,
        .bmAttributes        = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,
        .bMaxPower           = 36,      /* 288 mA in 8 mA units */
        .nif                 = ARRAY_SIZE(desc_iface_vendor_super),
        .ifs                 = desc_iface_vendor_super,
    }, {
        .bNumInterfaces      = 2,
        .bConfigurationValue = CONFIG_ECM,
        .bmAttributes        = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,
        .bMaxPower           = 36,
        .nif                 = ARRAY_SIZE(desc_iface_ecm_super),
        .ifs                 = desc_iface_ecm_super,
    },
};

static const USBDescConfig desc_conf_high[] = {
    {
        .bNumInterfaces      = 1,
        .bConfigurationValue = CONFIG_VENDOR,
        .bmAttributes        = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,
        .bMaxPower           = 0x64,    /* 200 mA */
        .nif                 = ARRAY_SIZE(desc_iface_vendor_high),
        .ifs                 = desc_iface_vendor_high,
    }, {
        .bNumInterfaces      = 2,
        .bConfigurationValue = CONFIG_ECM,
        .bmAttributes        = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,
        .bMaxPower           = 0x64,
        .nif                 = ARRAY_SIZE(desc_iface_ecm_high),
        .ifs                 = desc_iface_ecm_high,
    },
};

static const USBDescConfig desc_conf_full[] = {
    {
        .bNumInterfaces      = 1,
        .bConfigurationValue = CONFIG_VENDOR,
        .bmAttributes        = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,
        .bMaxPower           = 0x64,
        .nif                 = ARRAY_SIZE(desc_iface_vendor_full),
        .ifs                 = desc_iface_vendor_full,
    }, {
        .bNumInterfaces      = 2,
        .bConfigurationValue = CONFIG_ECM,
        .bmAttributes        = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,
        .bMaxPower           = 0x64,
        .nif                 = ARRAY_SIZE(desc_iface_ecm_full),
        .ifs                 = desc_iface_ecm_full,
    },
};

/* RTL8156: configuration 2 is CDC NCM (interface 0 control, interface 1 data with alt 1 = NTB) */
static USBDescOther desc_ncm_functional[] = {
    {
        .data = (uint8_t[]) {
            0x05, USB_DT_CS_INTERFACE, USB_CDC_HEADER_TYPE,
            0x10, 0x01,                 /* bcdCDC 1.10 */
        },
    }, {
        .data = (uint8_t[]) {
            0x05, USB_DT_CS_INTERFACE, USB_CDC_UNION_TYPE,
            0x00,                       /* bControlInterface */
            0x01,                       /* bSubordinateInterface0 */
        },
    }, {
        .data = (uint8_t[]) {
            0x0d, USB_DT_CS_INTERFACE, USB_CDC_ETHERNET_TYPE,
            STR_MAC,                    /* iMACAddress */
            0x00, 0x00, 0x00, 0x00,     /* bmEthernetStatistics */
            NCM_MAX_SEGMENT & 0xff, NCM_MAX_SEGMENT >> 8,   /* wMaxSegmentSize */
            0x00, 0x00,                 /* wNumberMCFilters */
            0x00,                       /* bNumberPowerFilters */
        },
    }, {
        .data = (uint8_t[]) {
            0x06, USB_DT_CS_INTERFACE, USB_CDC_NCM_TYPE,
            0x00, 0x01,                 /* bcdNcmVersion 1.00 */
            NCM_NCAP,                   /* bmNetworkCapabilities */
        },
    },
};

#define NCM_IFACES(mps, burst, bytes_per_interval)                          \
    {                                                                       \
        .bInterfaceNumber   = 0,                                            \
        .bNumEndpoints      = 1,                                            \
        .bInterfaceClass    = USB_CLASS_COMM,                               \
        .bInterfaceSubClass = USB_CDC_SUBCLASS_NCM,                         \
        .bInterfaceProtocol = 0,                                            \
        .ndesc              = ARRAY_SIZE(desc_ncm_functional),              \
        .descs              = desc_ncm_functional,                          \
        .eps = (USBDescEndpoint[]) {                                        \
            {                                                               \
                .bEndpointAddress = USB_DIR_IN | EP_INTR,                   \
                .bmAttributes     = USB_ENDPOINT_XFER_INT,                  \
                .wMaxPacketSize   = 16,                                     \
                .bInterval        = 8,                                      \
                .wBytesPerInterval = bytes_per_interval,                    \
            },                                                              \
        },                                                                  \
    }, {                                                                    \
        .bInterfaceNumber   = 1,                                            \
        .bAlternateSetting  = 0,                                            \
        .bNumEndpoints      = 0,                                            \
        .bInterfaceClass    = USB_CLASS_CDC_DATA,                           \
        .bInterfaceProtocol = USB_CDC_PROTO_NTB,                            \
    }, {                                                                    \
        .bInterfaceNumber   = 1,                                            \
        .bAlternateSetting  = 1,                                            \
        .bNumEndpoints      = 2,                                            \
        .bInterfaceClass    = USB_CLASS_CDC_DATA,                           \
        .bInterfaceProtocol = USB_CDC_PROTO_NTB,                            \
        .eps = (USBDescEndpoint[]) {                                        \
            {                                                               \
                .bEndpointAddress = USB_DIR_IN | EP_BULK_IN,                \
                .bmAttributes     = USB_ENDPOINT_XFER_BULK,                 \
                .wMaxPacketSize   = mps,                                    \
                .bMaxBurst        = burst,                                  \
            }, {                                                            \
                .bEndpointAddress = USB_DIR_OUT | EP_BULK_OUT,              \
                .bmAttributes     = USB_ENDPOINT_XFER_BULK,                 \
                .wMaxPacketSize   = mps,                                    \
                .bMaxBurst        = burst,                                  \
            },                                                              \
        },                                                                  \
    }

static const USBDescIface desc_iface_ncm_super[] = { NCM_IFACES(1024, 3, 16) };
static const USBDescIface desc_iface_ncm_high[] = { NCM_IFACES(512, 0, 0) };
static const USBDescIface desc_iface_ncm_full[] = { NCM_IFACES(64, 0, 0) };

#define CONF_8156(vendor_ifs, ncm_ifs, power)                               \
    {                                                                       \
        .bNumInterfaces      = 1,                                           \
        .bConfigurationValue = CONFIG_VENDOR,                               \
        .bmAttributes        = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,        \
        .bMaxPower           = power,                                       \
        .nif                 = ARRAY_SIZE(vendor_ifs),                      \
        .ifs                 = vendor_ifs,                                  \
    }, {                                                                    \
        .bNumInterfaces      = 2,                                           \
        .bConfigurationValue = CONFIG_NCM,                                  \
        .bmAttributes        = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP,        \
        .bMaxPower           = power,                                       \
        .nif                 = ARRAY_SIZE(ncm_ifs),                         \
        .ifs                 = ncm_ifs,                                     \
    }

static const USBDescConfig desc_conf_8156_super[] = {
    CONF_8156(desc_iface_vendor_super, desc_iface_ncm_super, 36),  /* 288 mA in 8 mA units */
};
static const USBDescConfig desc_conf_8156_high[] = {
    CONF_8156(desc_iface_vendor_high, desc_iface_ncm_high, 0x64),
};
static const USBDescConfig desc_conf_8156_full[] = {
    CONF_8156(desc_iface_vendor_full, desc_iface_ncm_full, 0x64),
};

/* ---- helpers */

static bool rtl8153_vendor_mode(USBRTL8153State *s)
{
    return s->dev.config && s->dev.config->bConfigurationValue == CONFIG_VENDOR;
}

static bool rtl8153_ecm_mode(USBRTL8153State *s)
{
    return !s->is_8156 && s->dev.config && s->dev.config->bConfigurationValue == CONFIG_ECM;
}

static bool rtl8153_ncm_mode(USBRTL8153State *s)
{
    return s->is_8156 && s->dev.config && s->dev.config->bConfigurationValue == CONFIG_NCM;
}

/* a CDC configuration (ECM or NCM): data interface 1, packet filter and notifications as in CDC */
static bool rtl8153_cdc_mode(USBRTL8153State *s)
{
    return rtl8153_ecm_mode(s) || rtl8153_ncm_mode(s);
}

static uint16_t rd16(const uint8_t *r, uint16_t a)
{
    return lduw_le_p(r + a);
}

static void wr16(uint8_t *r, uint16_t a, uint16_t v)
{
    stw_le_p(r + a, v);
}

static bool rtl8153_link(USBRTL8153State *s)
{
    /* BMCR power down takes the PHY off the wire */
    return s->link_up && !(s->phy[OCP_BASE_MII >> 1] & 0x0800);
}

/* the speed autonegotiation settles on, in Mb/s (0 = no link) */
static uint32_t rtl8153_link_speed(USBRTL8153State *s)
{
    if (!rtl8153_link(s)) {
        return 0;
    }
    if (s->is_8156 && s->max_speed >= 2500 && (s->phy[OCP_10GBT_CTRL >> 1] & 0x0080)) {
        return 2500;
    }
    return 1000;
}

static bool rtl8153_rx_enabled(USBRTL8153State *s)
{
    if (rtl8153_vendor_mode(s)) {
        return (s->pla[PLA_CR] & CR_RE) && !(rd16(s->pla, PLA_MISC_1) & RXDY_GATED_EN) &&
               rtl8153_link(s);
    }
    if (rtl8153_cdc_mode(s)) {
        return s->dev.altsetting[1] == 1 && rtl8153_link(s);
    }
    return false;
}

static void rtl8153_rxq_flush(USBRTL8153State *s)
{
    s->rxq_head = 0;
    s->rxq_count = 0;
    s->rx_off = 0;
}

static void rtl8153_kick_rx(USBRTL8153State *s)
{
    if (s->nic && s->rxq_count < RXQ_SLOTS && rtl8153_rx_enabled(s)) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

/* ---- PHY */

static void rtl8153_phy_reset(USBRTL8153State *s)
{
    uint16_t *m = &s->phy[OCP_BASE_MII >> 1];

    m[0] = 0x1140;              /* BMCR: autoneg, full duplex, 1000 */
    m[2] = 0x001c;              /* PHYSID1/2: Realtek */
    m[3] = 0xc800;
    m[4] = 0x0de1;              /* advertise 10/100 half/full, pause */
    m[9] = 0x0200;              /* advertise 1000 full */
    m[15] = 0x3000;             /* 1000BASE-T full/half capable */
}

static uint16_t rtl8153_phy_read(USBRTL8153State *s, uint16_t addr)
{
    bool up = rtl8153_link(s);

    switch (addr) {
    case OCP_BASE_MII + 2:      /* BMSR */
        return 0x7949 | (up ? 0x0024 : 0);
    case OCP_BASE_MII + 10:     /* ANLPAR */
        return up ? 0xcde1 : 0;
    case OCP_BASE_MII + 12:     /* ANER */
        return up ? 0x000f : 0x0004;
    case OCP_BASE_MII + 20:     /* 1000BASE-T status: local and remote OK, partner 1000 full */
        return up ? 0x3800 : 0;
    case OCP_10GBT_STAT:        /* RTL8156: local and remote OK, partner 2.5G capable */
        if (!s->is_8156) {
            break;
        }
        return up ? (0x3000 | (s->max_speed >= 2500 ? 0x0020 : 0)) : 0;
    case OCP_PHY_STATUS:
        return (s->phy[addr >> 1] & ~7) | PHY_STAT_LAN_ON;
    case OCP_SRAM_DATA:
        return s->sram[s->sram[0]];
    case OCP_SRAM2_DATA:
        return s->sram2[s->sram2[0]];
    case OCP_PHY_PATCH_STAT:
        return (s->phy[addr >> 1] & ~PATCH_READY) |
               ((s->phy[OCP_PHY_PATCH_CMD >> 1] & PATCH_REQUEST) ? PATCH_READY : 0);
    }
    return s->phy[addr >> 1];
}

static void rtl8153_phy_write(USBRTL8153State *s, uint16_t addr, uint16_t val)
{
    bool was_up = rtl8153_link(s);

    switch (addr) {
    case OCP_BASE_MII:          /* BMCR: reset and restart complete at once */
        if (val & 0x8000) {
            rtl8153_phy_reset(s);
            val = (val & ~0x8000) | 0x1000;
        }
        s->phy[addr >> 1] = val & ~0x0200;
        break;
    case OCP_BASE_MII + 2:
    case OCP_BASE_MII + 4:
    case OCP_BASE_MII + 6:
        break;                  /* read only */
    case OCP_SRAM_ADDR:
        s->sram[0] = val;       /* sram[0] doubles as the address latch: drivers never use SRAM word 0 */
        s->phy[addr >> 1] = val;
        break;
    case OCP_SRAM_DATA:
        s->sram[s->sram[0]] = val;
        break;
    case OCP_SRAM2_ADDR:
        s->sram2[0] = val;
        s->phy[addr >> 1] = val;
        break;
    case OCP_SRAM2_DATA:
        s->sram2[s->sram2[0]] = val;
        break;
    default:
        s->phy[addr >> 1] = val;
        break;
    }
    if (was_up != rtl8153_link(s)) {
        rtl8153_kick_rx(s);
    }
}

/* ---- registers */

static uint8_t *rtl8153_space(USBRTL8153State *s, bool pla)
{
    return pla ? s->pla : s->usbr;
}

static void rtl8153_tally_fill(USBRTL8153State *s)
{
    uint8_t *t = s->pla + PLA_TALLYCNT;

    stq_le_p(t + 0, s->st_tx_ok);
    stq_le_p(t + 8, s->st_rx_ok);
    stq_le_p(t + 16, s->st_tx_err);
    stl_le_p(t + 24, s->st_rx_err);
    stw_le_p(t + 28, s->st_rx_missed);
    stw_le_p(t + 30, 0);
    stl_le_p(t + 32, 0);
    stl_le_p(t + 36, 0);
    stq_le_p(t + 40, s->st_rx_uc);
    stq_le_p(t + 48, s->st_rx_bc);
    stl_le_p(t + 56, s->st_rx_mc);
    stl_le_p(t + 60, 0);
}

/* the value a read of the aligned dword at addr returns */
static uint32_t rtl8153_reg_read32(USBRTL8153State *s, bool pla, uint16_t addr)
{
    uint8_t *r = rtl8153_space(s, pla);
    uint32_t v;

    if (pla && addr >= PLA_PHY_WINDOW && addr < PLA_PHY_WINDOW + 0x1000) {
        uint16_t base = rd16(s->pla, PLA_OCP_GPHY_BASE) & 0xf000;
        uint16_t a = base | (addr & 0x0fff);
        return rtl8153_phy_read(s, a) | (uint32_t)rtl8153_phy_read(s, a + 2) << 16;
    }
    if (pla && addr >= PLA_TALLYCNT && addr < PLA_TALLYCNT + 64) {
        rtl8153_tally_fill(s);
    }
    v = ldl_le_p(r + addr);
    if (!pla) {
        return v;
    }
    switch (addr) {
    case PLA_ALDPS_STS:
        v |= 0x0100;
        break;
    case PLA_BOOT_CTRL:
        v |= AUTOLOAD_DONE;
        break;
    case PLA_TCR0:              /* TCR0 low word, TCR1 (version) high word */
        v |= TCR0_TX_EMPTY;
        v = (v & ~((uint32_t)VERSION_MASK << 16)) | (uint32_t)(s->chipver & VERSION_MASK) << 16;
        break;
    case PLA_OOB_CTRL & ~3:
        v |= (uint32_t)OOB_READY_BITS << 24;
        break;
    case PLA_EXTRA_STATUS:
        v = (v & ~CUR_LINK_OK) | (rtl8153_link(s) ? CUR_LINK_OK : 0);
        break;
    case PLA_PHYSTATUS:
        switch (rtl8153_link_speed(s)) {
        case 2500:
            v = (v & 0xffff0000) | PHYSTATUS_2500_FULL;
            break;
        case 1000:
            v = (v & 0xffff0000) | PHYSTATUS_1000_FULL;
            break;
        default:
            v &= 0xffff0000;
        }
        break;
    }
    return v;
}

static void rtl8153_mac_reset(USBRTL8153State *s)
{
    rtl8153_rxq_flush(s);
    s->txlen = 0;
    s->txframe_len = 0;
    s->pla[PLA_CR] &= ~(CR_RE | CR_TE | CR_RST);
}

static void rtl8153_reg_write32(USBRTL8153State *s, bool pla, uint16_t addr, uint32_t val, uint8_t mask)
{
    uint8_t *r = rtl8153_space(s, pla);
    bool rx_was = rtl8153_rx_enabled(s);
    int i;

    if (pla && addr >= PLA_PHY_WINDOW && addr < PLA_PHY_WINDOW + 0x1000) {
        uint16_t base = rd16(s->pla, PLA_OCP_GPHY_BASE) & 0xf000;
        uint16_t a = base | (addr & 0x0fff);
        for (i = 0; i < 2; i++) {
            uint8_t m = (mask >> (2 * i)) & 3;
            uint16_t w, nw;
            if (!m) {
                continue;
            }
            w = s->phy[(a + 2 * i) >> 1];
            nw = val >> (16 * i);
            if (m == 1) {
                nw = (w & 0xff00) | (nw & 0x00ff);
            } else if (m == 2) {
                nw = (w & 0x00ff) | (nw & 0xff00);
            }
            rtl8153_phy_write(s, a + 2 * i, nw);
        }
        return;
    }

    for (i = 0; i < 4; i++) {
        if (mask & (1 << i)) {
            r[addr + i] = val >> (8 * i);
        }
    }
    if (!pla) {
        if (rx_was != rtl8153_rx_enabled(s)) {
            rtl8153_kick_rx(s);
        }
        return;
    }

    switch (addr) {
    case PLA_RSTTALLY:
        if ((mask & 1) && (val & TALLY_RESET)) {
            s->st_tx_ok = s->st_rx_ok = s->st_tx_err = s->st_rx_uc = s->st_rx_bc = 0;
            s->st_rx_err = s->st_rx_mc = 0;
            s->st_rx_missed = 0;
            r[PLA_RSTTALLY] &= ~TALLY_RESET;
        }
        break;
    case PLA_CR & ~3:           /* PLA_CR is byte 3 of this dword; a reset completes at once */
        if ((mask & 8) && (r[PLA_CR] & CR_RST)) {
            rtl8153_mac_reset(s);
        }
        break;
    case PLA_SFF_STS_7 & ~3:
        wr16(r, PLA_SFF_STS_7, rd16(r, PLA_SFF_STS_7) & ~RE_INIT_LL);
        break;
    }

    if (rx_was != rtl8153_rx_enabled(s)) {
        if (!rtl8153_rx_enabled(s)) {
            rtl8153_rxq_flush(s);
        }
        rtl8153_kick_rx(s);
    }
}

static void rtl8153_regs_reset(USBRTL8153State *s)
{
    memset(s->pla, 0, sizeof(s->pla));
    memset(s->usbr, 0, sizeof(s->usbr));
    memset(s->phy, 0, sizeof(s->phy));
    memset(s->sram, 0, sizeof(s->sram));
    memset(s->sram2, 0, sizeof(s->sram2));

    memcpy(s->pla + PLA_IDR, s->conf.macaddr.a, 6);
    memcpy(s->pla + PLA_BACKUP, s->conf.macaddr.a, 6);
    wr16(s->pla, PLA_RMS, 1522);
    s->pla[PLA_OOB_CTRL] = NOW_IS_OOB;     /* firmware owns the MAC until the driver takes it */
    wr16(s->pla, PLA_OCP_GPHY_BASE, 0xa000);
    rtl8153_phy_reset(s);
    if (s->is_8156) {
        s->phy[OCP_10GBT_CTRL >> 1] = 0x0080;  /* advertise 2.5GBASE-T, as the PHY comes up */
    }
}

/* ---- receive */

static bool rtl8153_rx_filter(USBRTL8153State *s, const uint8_t *buf, size_t size)
{
    static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    const uint8_t *mac = s->pla + PLA_IDR;

    if (size < 14) {
        return false;
    }
    if (rtl8153_cdc_mode(s)) {
        uint16_t f = s->ecm_filter;
        if (f & CDC_FILTER_PROMISCUOUS) {
            return true;
        }
        if (!memcmp(buf, bcast, 6)) {
            return f & CDC_FILTER_BROADCAST;
        }
        if (buf[0] & 1) {
            return f & (CDC_FILTER_ALL_MULTICAST | CDC_FILTER_MULTICAST);
        }
        return (f & CDC_FILTER_DIRECTED) && !memcmp(buf, s->cdc_mac, 6);
    } else {
        uint32_t rcr = ldl_le_p(s->pla + PLA_RCR);
        if (rcr & RCR_AAP) {
            return true;
        }
        if (!memcmp(buf, bcast, 6)) {
            return rcr & RCR_AB;
        }
        if (buf[0] & 1) {
            /* hash bit h lives in MAR byte 7 - h / 8 (the drivers write the two words byte swapped) */
            unsigned h = net_crc32(buf, 6) >> 26;
            return (rcr & RCR_AM) && (s->pla[PLA_MAR + 7 - h / 8] & (1 << (h % 8)));
        }
        return (rcr & RCR_APM) && !memcmp(buf, mac, 6);
    }
}

static bool rtl8153_can_receive(NetClientState *nc)
{
    USBRTL8153State *s = qemu_get_nic_opaque(nc);

    /* while the receiver is off frames are dropped, not queued */
    return !rtl8153_rx_enabled(s) || s->rxq_count < RXQ_SLOTS;
}

static ssize_t rtl8153_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    USBRTL8153State *s = qemu_get_nic_opaque(nc);
    RxSlot *slot;
    size_t max;

    if (!rtl8153_rx_enabled(s)) {
        return size;
    }
    if (s->rxq_count >= RXQ_SLOTS) {
        return 0;
    }
    if (!rtl8153_rx_filter(s, buf, size)) {
        return size;
    }
    if (rtl8153_vendor_mode(s)) {
        max = rd16(s->pla, PLA_RMS);
    } else if (rtl8153_ncm_mode(s)) {
        max = s->ncm_max_dgram + 4;
    } else {
        max = 1518;
    }
    if (max < 64) {
        max = 1522;
    }
    if (size + 4 > max || size > MAX_FRAME) {
        trace_usb_rtl8153_rx_drop(size, max);
        s->st_rx_err++;
        return size;
    }
    slot = &s->rxq[(s->rxq_head + s->rxq_count) % RXQ_SLOTS];
    memcpy(slot->data, buf, size);
    slot->len = size;
    if (size < 60) {
        memset(slot->data + size, 0, 60 - size);    /* the MAC pads runts like real hardware */
        slot->len = 60;
    }
    s->rxq_count++;
    s->st_rx_ok++;
    if (!memcmp(buf, "\xff\xff\xff\xff\xff\xff", 6)) {
        s->st_rx_bc++;
    } else if (buf[0] & 1) {
        s->st_rx_mc++;
    } else {
        s->st_rx_uc++;
    }
    /*
     * Waking the endpoint here would complete each transfer with this one frame; from a bottom half the rest of
     * the backend's burst is queued first and goes into the same transfer (one NTB or one aggregate).
     */
    qemu_bh_schedule(s->rx_bh);
    return size;
}

static void rtl8153_rx_bh(void *opaque)
{
    USBRTL8153State *s = opaque;

    if (s->rxq_count) {
        usb_wakeup(s->ep_bulk_in, 0);
    }
}

/* the receive checksum bits a real chip sets for IPv4/IPv6 TCP and UDP frames whose checksums are good */
static void rtl8153_rx_csum(const uint8_t *f, size_t len, uint32_t *opts2, uint32_t *opts3)
{
    size_t l3 = 14;
    uint16_t proto;
    uint8_t l4proto;
    size_t l4, l4len;

    if (len < 14) {
        return;
    }
    proto = lduw_be_p(f + 12);
    if (proto == ETH_P_VLAN && len >= 18) {
        proto = lduw_be_p(f + 16);
        l3 = 18;
    }
    if (proto == ETH_P_IP) {
        unsigned ihl;
        uint16_t tot, frag;
        if (len < l3 + 20) {
            return;
        }
        ihl = (f[l3] & 0x0f) * 4;
        tot = lduw_be_p(f + l3 + 2);
        frag = lduw_be_p(f + l3 + 6);
        if (ihl < 20 || l3 + tot > len || tot < ihl) {
            return;
        }
        *opts2 |= RD_IPV4_CS;
        if (net_raw_checksum((uint8_t *)f + l3, ihl) != 0) {
            *opts3 |= 1u << 23;     /* IPF */
            return;
        }
        if (frag & 0x3fff) {
            return;                 /* fragments carry no L4 checksum the chip checks */
        }
        l4proto = f[l3 + 9];
        l4 = l3 + ihl;
        l4len = tot - ihl;
    } else if (proto == ETH_P_IPV6) {
        if (len < l3 + 40) {
            return;
        }
        l4proto = f[l3 + 6];
        l4 = l3 + 40;
        l4len = lduw_be_p(f + l3 + 4);
        if (l4 + l4len > len) {
            return;
        }
        *opts2 |= RD_IPV6_CS;
    } else {
        return;
    }
    if (l4proto != IP_PROTO_TCP && l4proto != IP_PROTO_UDP) {
        return;
    }
    {
        uint32_t sum = 0;
        uint16_t res;
        if (proto == ETH_P_IP) {
            sum = net_checksum_add(8, (uint8_t *)f + l3 + 12);
        } else {
            sum = net_checksum_add(32, (uint8_t *)f + l3 + 8);
        }
        sum += l4proto + l4len;
        sum += net_checksum_add(l4len, (uint8_t *)f + l4);
        res = net_checksum_finish(sum);
        if (l4proto == IP_PROTO_TCP) {
            *opts2 |= RD_TCP_CS;
            if (res != 0) {
                *opts3 |= 1u << 21;     /* TCPF */
            }
        } else {
            *opts2 |= RD_UDP_CS;
            if (res != 0 && lduw_be_p(f + l4 + 6) != 0) {
                *opts3 |= 1u << 22;     /* UDPF */
            }
        }
    }
}

static void rtl8153_rxq_pop(USBRTL8153State *s)
{
    s->rxq_head = (s->rxq_head + 1) % RXQ_SLOTS;
    s->rxq_count--;
    s->rx_off = 0;
}

static void rtl8153_bulk_in_vendor(USBRTL8153State *s, USBPacket *p)
{
    static const uint8_t zeros[RX_ALIGN + 4];
    size_t room = p->iov.size, off = 0;
    bool agg = !(rd16(s->usbr, USB_USB_CTRL) & RX_AGG_DISABLE);
    unsigned n = 0;

    while (s->rxq_count) {
        RxSlot *slot = &s->rxq[s->rxq_head];
        uint8_t desc[RX_DESC_SIZE] = { 0 };
        size_t start = ROUND_UP(off, RX_ALIGN);
        size_t need = RX_DESC_SIZE + slot->len + 4;
        const uint8_t *frame = slot->data;
        size_t flen = slot->len;
        uint32_t opts2 = 0, opts3 = 0;
        uint8_t stripped[MAX_FRAME];

        if (start + need > room) {
            if (n == 0) {
                /* the host buffer is smaller than one frame: a real chip would babble; drop it */
                trace_usb_rtl8153_rx_drop(slot->len, room);
                s->st_rx_missed++;
                rtl8153_rxq_pop(s);
                continue;
            }
            break;
        }
        if ((rd16(s->pla, PLA_CPCR) & CPCR_RX_VLAN) && flen >= 18 && lduw_be_p(frame + 12) == ETH_P_VLAN) {
            uint16_t tci = lduw_be_p(frame + 14);
            memcpy(stripped, frame, 12);
            memcpy(stripped + 12, frame + 16, flen - 16);
            frame = stripped;
            flen -= 4;
            need -= 4;
            opts2 |= RX_VLAN_TAG | bswap16(tci);
        }
        rtl8153_rx_csum(frame, flen, &opts2, &opts3);
        stl_le_p(desc, (flen + 4) & RX_LEN_MASK);
        stl_le_p(desc + 4, opts2);
        stl_le_p(desc + 8, opts3);
        if (start > off) {
            usb_packet_copy(p, (void *)zeros, start - off);
        }
        usb_packet_copy(p, desc, RX_DESC_SIZE);
        usb_packet_copy(p, (void *)frame, flen);
        usb_packet_copy(p, (void *)zeros, 4);         /* FCS: drivers strip it unchecked */
        off = start + RX_DESC_SIZE + flen + 4;
        n++;
        rtl8153_rxq_pop(s);
        if (!agg) {
            break;
        }
    }
    trace_usb_rtl8153_rx_xfer(n, off, room);
    if (n == 0) {
        p->status = USB_RET_NAK;
    }
}

static void rtl8153_bulk_in_ecm(USBRTL8153State *s, USBPacket *p)
{
    RxSlot *slot = &s->rxq[s->rxq_head];
    size_t left = slot->len - s->rx_off;
    size_t n = MIN(left, p->iov.size);

    usb_packet_copy(p, slot->data + s->rx_off, n);
    s->rx_off += n;
    trace_usb_rtl8153_rx_xfer(1, n, p->iov.size);
    /*
     * A frame ends with a short packet. One that fills the host buffer exactly and is a multiple of the max
     * packet size needs a zero-length packet after it, which the next IN transfer gets.
     */
    if (s->rx_off >= slot->len) {
        if (n == p->iov.size && n % p->ep->max_packet_size == 0 && n) {
            return;     /* rx_off == len: next call sends the ZLP */
        }
        rtl8153_rxq_pop(s);
    }
}

/* where a datagram goes so that its payload (after the 14-byte Ethernet header) is NCM_ALIGN aligned */
static size_t rtl8156_ncm_dgram_start(size_t off)
{
    return ROUND_UP(off + ETH_HLEN, NCM_ALIGN) - ETH_HLEN;
}

/*
 * NCM: one NTB16 per transfer, never larger than the host's buffer or the dwNtbInMaxSize it set, so the transfer
 * always ends short or exactly at the host's size and no zero-length packet is needed. Layout as hosts write their
 * own (Apple's AppleUSBNCM and Linux cdc_ncm): NTH16, the NDP16 right after it (one entry per datagram and the
 * null entry), then the datagrams, each placed so that its payload after the Ethernet header is aligned
 * (wNdpInPayloadRemainder 0 counts from there, as Linux reads the specification). AppleUSBNCM ignored the
 * datagrams of NTBs with the NDP at the end and the frames 4-byte aligned.
 */
static void rtl8156_bulk_in_ncm(USBRTL8153State *s, USBPacket *p)
{
    size_t max = MIN(p->iov.size, s->ncm_in_max);
    size_t rel = 0, ndp_len, base, total;
    size_t start[NCM_MAX_DGRAMS];
    unsigned n = 0, limit = NCM_MAX_DGRAMS, i;
    uint8_t *b = s->ntb;

    if (s->ncm_in_max_dgrams && s->ncm_in_max_dgrams < limit) {
        limit = s->ncm_in_max_dgrams;
    }
    /*
     * Pick the frames: the NDP grows by 4 bytes a datagram, which keeps the datagrams' alignment, so their
     * offsets are worked out relative to the end of the NDP.
     */
    while (n < limit && n < s->rxq_count) {
        RxSlot *slot = &s->rxq[(s->rxq_head + n) % RXQ_SLOTS];
        size_t at = rtl8156_ncm_dgram_start(rel);

        if (NTH16_SIZE + NDP16_HDR + 4 * (n + 2) + at + slot->len > max) {
            if (n == 0) {
                trace_usb_rtl8153_rx_drop(slot->len, max);
                s->st_rx_missed++;
                rtl8153_rxq_pop(s);
                continue;
            }
            break;
        }
        start[n++] = at;
        rel = at + slot->len;
    }
    if (n == 0) {
        trace_usb_rtl8153_rx_xfer(0, 0, max);
        p->status = USB_RET_NAK;
        return;
    }
    ndp_len = NDP16_HDR + 4 * (n + 1);
    base = NTH16_SIZE + ndp_len;
    total = base + rel;
    memset(b + base, 0, rel);
    for (i = 0; i < n; i++) {
        RxSlot *slot = &s->rxq[s->rxq_head];
        memcpy(b + base + start[i], slot->data, slot->len);
        stw_le_p(b + NTH16_SIZE + NDP16_HDR + 4 * i, base + start[i]);
        stw_le_p(b + NTH16_SIZE + NDP16_HDR + 4 * i + 2, slot->len);
        rtl8153_rxq_pop(s);
    }
    stl_le_p(b + NTH16_SIZE + NDP16_HDR + 4 * n, 0);   /* null entry ends the table */
    stl_le_p(b + NTH16_SIZE, NDP16_NOCRC_SIGN);
    stw_le_p(b + NTH16_SIZE + 4, ndp_len);              /* wLength */
    stw_le_p(b + NTH16_SIZE + 6, 0);                    /* wNextNdpIndex */
    stl_le_p(b, NTH16_SIGN);
    stw_le_p(b + 4, NTH16_SIZE);                        /* wHeaderLength */
    stw_le_p(b + 6, s->ncm_seq_in++);                   /* wSequence */
    stw_le_p(b + 8, total);                             /* wBlockLength */
    stw_le_p(b + 10, NTH16_SIZE);                       /* wNdpIndex */
    usb_packet_copy(p, b, total);
    trace_usb_rtl8153_rx_xfer(n, total, max);
    trace_usb_rtl8156_ntb(1, ldl_le_p(b), ldl_le_p(b + 4), ldl_le_p(b + 8), ldl_le_p(b + 12), ldl_le_p(b + 16),
                          ldl_le_p(b + 20), ldl_le_p(b + 24), ldl_le_p(b + 28));
}

static void rtl8153_handle_bulk_in(USBRTL8153State *s, USBPacket *p)
{
    /*
     * A TD without buffer (a cancelled URB the host driver turned into no-ops) completes at once: a NAK would
     * have the controller retry it for ever, with every later transfer queued behind it.
     */
    if (!p->iov.size) {
        return;
    }
    if (!s->rxq_count || !rtl8153_rx_enabled(s)) {
        p->status = USB_RET_NAK;
        return;
    }
    if (rtl8153_vendor_mode(s)) {
        rtl8153_bulk_in_vendor(s, p);
    } else if (rtl8153_ncm_mode(s)) {
        rtl8156_bulk_in_ncm(s, p);
    } else {
        RxSlot *slot = &s->rxq[s->rxq_head];
        if (s->rx_off >= slot->len) {   /* the zero-length packet owed after an exact fit */
            rtl8153_rxq_pop(s);
        } else {
            rtl8153_bulk_in_ecm(s, p);
        }
    }
    rtl8153_kick_rx(s);
}

/* ---- transmit */

static void rtl8153_tx_send_raw(USBRTL8153State *s, const uint8_t *buf, size_t len)
{
    if (len < 14) {
        s->st_tx_err++;
        return;
    }
    trace_usb_rtl8153_tx(len, 0, 0);
    qemu_send_packet(qemu_get_queue(s->nic), buf, len);
    s->st_tx_ok++;
}

/* fragments point into txbuf: nothing to free */
static void rtl8153_tx_frag_keep(void *context, void *base, size_t len)
{
}

static void rtl8153_tx_frame(USBRTL8153State *s, uint8_t *buf, size_t len, uint32_t opts1, uint32_t opts2)
{
    bool tso = opts1 & (GTSENDV4 | GTSENDV6);
    bool csum = opts2 & (TCP_CS | UDP_CS);

    trace_usb_rtl8153_tx(len, opts1, opts2);
    if (!(s->pla[PLA_CR] & CR_TE)) {
        s->st_tx_err++;
        return;
    }
    if (!tso && !csum && !(opts2 & (IPV4_CS | TX_VLAN_TAG))) {
        rtl8153_tx_send_raw(s, buf, len);
        return;
    }

    net_tx_pkt_reset(s->tx_pkt, rtl8153_tx_frag_keep, NULL);
    if (!net_tx_pkt_add_raw_fragment(s->tx_pkt, buf, len) || !net_tx_pkt_parse(s->tx_pkt)) {
        trace_usb_rtl8153_tx_bad(len, opts1, opts2);
        s->st_tx_err++;
        goto out;
    }
    if (opts2 & TX_VLAN_TAG) {
        net_tx_pkt_setup_vlan_header_ex(s->tx_pkt, bswap16(opts2 & 0xffff), ETH_P_VLAN);
    }
    if (tso) {
        uint32_t mss = (opts2 >> MSS_SHIFT) & MSS_MAX;
        if (!net_tx_pkt_build_vheader(s->tx_pkt, true, true, mss)) {
            trace_usb_rtl8153_tx_bad(len, opts1, opts2);
            s->st_tx_err++;
            goto out;
        }
        net_tx_pkt_update_ip_checksums(s->tx_pkt);
    } else {
        if (csum && !net_tx_pkt_build_vheader(s->tx_pkt, false, true, 0)) {
            trace_usb_rtl8153_tx_bad(len, opts1, opts2);
            s->st_tx_err++;
            goto out;
        }
        if (opts2 & IPV4_CS) {
            net_tx_pkt_update_ip_hdr_checksum(s->tx_pkt);
        }
    }
    if (net_tx_pkt_send(s->tx_pkt, qemu_get_queue(s->nic))) {
        s->st_tx_ok++;
    } else {
        s->st_tx_err++;
    }
out:
    net_tx_pkt_reset(s->tx_pkt, rtl8153_tx_frag_keep, NULL);
}

/* parse the tx_desc-framed packets of a bulk OUT stream; returns the bytes consumed */
static size_t rtl8153_tx_parse(USBRTL8153State *s)
{
    size_t pos = 0;

    while (pos + TX_DESC_SIZE <= s->txlen) {
        uint32_t opts1 = ldl_le_p(s->txbuf + pos);
        uint32_t opts2 = ldl_le_p(s->txbuf + pos + 4);
        size_t len = opts1 & TX_LEN_MAX;
        uint8_t *data = s->txbuf + pos + TX_DESC_SIZE;

        if (pos + TX_DESC_SIZE + len > s->txlen) {
            break;      /* the rest arrives in the next packet */
        }
        if (opts1 & TX_FS) {
            s->txframe_len = 0;
        }
        if (s->txframe_len + len > TXBUF_SIZE) {
            s->txframe_len = 0;
            s->st_tx_err++;
        } else if ((opts1 & (TX_FS | TX_LS)) == (TX_FS | TX_LS)) {
            rtl8153_tx_frame(s, data, len, opts1, opts2);
        } else {
            memcpy(s->txframe + s->txframe_len, data, len);
            s->txframe_len += len;
            if (opts1 & TX_LS) {
                rtl8153_tx_frame(s, s->txframe, s->txframe_len, opts1, opts2);
                s->txframe_len = 0;
            }
        }
        pos = ROUND_UP(pos + TX_DESC_SIZE + len, TX_ALIGN);
    }
    return MIN(pos, s->txlen);
}

/* send the datagrams of one NTB16 (blk bytes at b); a malformed block is dropped from the bad table on */
static void rtl8156_ncm_tx_ntb(USBRTL8153State *s, const uint8_t *b, size_t blk)
{
    size_t ndp = lduw_le_p(b + 10);
    unsigned tables = 0;

    while (ndp) {
        uint32_t sig;
        size_t nlen, e, crc;

        if (ndp < NTH16_SIZE || ndp % NCM_ALIGN || ndp + NDP16_HDR > blk || ++tables > 16) {
            goto bad;
        }
        sig = ldl_le_p(b + ndp);
        if (sig != NDP16_NOCRC_SIGN && sig != NDP16_CRC_SIGN) {
            goto bad;
        }
        crc = sig == NDP16_CRC_SIGN ? 4 : 0;
        nlen = lduw_le_p(b + ndp + 4);
        if (nlen < NDP16_HDR + 8 || ndp + nlen > blk) {
            goto bad;
        }
        for (e = ndp + NDP16_HDR; e + 4 <= ndp + nlen; e += 4) {
            size_t di = lduw_le_p(b + e), dl = lduw_le_p(b + e + 2);
            if (!di || !dl) {
                break;
            }
            if (di + dl > blk || dl < 14 + crc) {
                trace_usb_rtl8153_tx_bad(dl, di, 2);
                s->st_tx_err++;
                continue;
            }
            rtl8153_tx_send_raw(s, b + di, dl - crc);
        }
        ndp = lduw_le_p(b + ndp + 6);
    }
    return;
bad:
    trace_usb_rtl8153_tx_bad(blk, ndp, 3);
    s->st_tx_err++;
}

/*
 * NCM bulk OUT: an NTB is complete when wBlockLength bytes are in (so an NTB whose length is a multiple of the
 * packet size needs no zero-length packet) or when the transfer ends with a short packet.
 */
static void rtl8156_bulk_out_ncm(USBRTL8153State *s, bool end)
{
    while (s->txlen >= NTH16_SIZE) {
        size_t blk;

        if (ldl_le_p(s->txbuf) != NTH16_SIGN || lduw_le_p(s->txbuf + 4) != NTH16_SIZE) {
            /* not a transfer block: bytes after one (none from Linux or the spec) are dropped */
            trace_usb_rtl8153_tx_bad(s->txlen, ldl_le_p(s->txbuf), 4);
            s->txlen = 0;
            return;
        }
        blk = lduw_le_p(s->txbuf + 8);
        if (!blk) {
            blk = end ? s->txlen : 0;   /* no length given: the short packet ends it */
        }
        if (!blk || blk > s->txlen) {
            break;
        }
        if (blk >= NTH16_SIZE + NDP16_HDR) {
            const uint8_t *b = s->txbuf;
            trace_usb_rtl8156_ntb(0, ldl_le_p(b), ldl_le_p(b + 4), ldl_le_p(b + 8), ldl_le_p(b + 12),
                                  ldl_le_p(b + 16), ldl_le_p(b + 20), ldl_le_p(b + 24), ldl_le_p(b + 28));
            rtl8156_ncm_tx_ntb(s, s->txbuf, blk);
        }
        memmove(s->txbuf, s->txbuf + blk, s->txlen - blk);
        s->txlen -= blk;
    }
    if (end && s->txlen) {
        trace_usb_rtl8153_tx_bad(s->txlen, 0, 5);
        s->txlen = 0;
    }
}

static void rtl8153_handle_bulk_out(USBRTL8153State *s, USBPacket *p)
{
    size_t size = p->iov.size;
    bool end = size == 0 || size % p->ep->max_packet_size;
    size_t used;

    if (s->txlen + size > TXBUF_SIZE) {
        trace_usb_rtl8153_tx_bad(s->txlen + size, 0, 0);
        s->txlen = 0;
        s->st_tx_err++;
        usb_packet_skip(p, size);
        return;
    }
    usb_packet_copy(p, s->txbuf + s->txlen, size);
    s->txlen += size;

    if (rtl8153_ecm_mode(s)) {
        if (end) {
            rtl8153_tx_send_raw(s, s->txbuf, s->txlen);
            s->txlen = 0;
        }
        return;
    }
    if (rtl8153_ncm_mode(s)) {
        rtl8156_bulk_out_ncm(s, end);
        return;
    }

    used = rtl8153_tx_parse(s);
    memmove(s->txbuf, s->txbuf + used, s->txlen - used);
    s->txlen -= used;
    if (end && s->txlen) {
        /* a transfer ended inside a packet: the chip drops the partial packet */
        trace_usb_rtl8153_tx_bad(s->txlen, 0, 1);
        s->st_tx_err++;
        s->txlen = 0;
    }
}

/* ---- interrupt endpoint */

static void rtl8153_ecm_queue_notify(USBRTL8153State *s)
{
    s->ecm_notify_speed = true;
    s->ecm_notify_conn = true;
    usb_wakeup(s->ep_intr, 0);
}

static void rtl8153_handle_intr(USBRTL8153State *s, USBPacket *p)
{
    if (rtl8153_vendor_mode(s)) {
        /* the chip reports its status every interval; drivers act on changes */
        uint8_t st[2];
        uint16_t v = rtl8153_link(s) ? INTR_LINK : 0;
        stw_le_p(st, v);
        if (v != s->intr_last) {
            trace_usb_rtl8153_intr(v);
            s->intr_last = v;
        }
        usb_packet_copy(p, st, MIN(sizeof(st), p->iov.size));
        return;
    }
    if (rtl8153_cdc_mode(s)) {
        uint8_t n[16];
        bool up = rtl8153_link(s);
        if (s->ecm_notify_speed && p->iov.size >= 16) {
            uint32_t bps = rtl8153_link_speed(s) * 1000000u;
            n[0] = 0xa1;
            n[1] = CDC_NOTIFY_SPEED_CHANGE;
            stw_le_p(n + 2, 0);
            stw_le_p(n + 4, 0);     /* interface 0 */
            stw_le_p(n + 6, 8);
            stl_le_p(n + 8, bps);
            stl_le_p(n + 12, bps);
            s->ecm_notify_speed = false;
            trace_usb_rtl8153_ecm_notify(CDC_NOTIFY_SPEED_CHANGE, up);
            usb_packet_copy(p, n, 16);
            return;
        }
        if (s->ecm_notify_conn && p->iov.size >= 8) {
            n[0] = 0xa1;
            n[1] = CDC_NOTIFY_NETWORK_CONNECTION;
            stw_le_p(n + 2, up);
            stw_le_p(n + 4, 0);
            stw_le_p(n + 6, 0);
            s->ecm_notify_conn = false;
            s->ecm_notify_speed = false;
            trace_usb_rtl8153_ecm_notify(CDC_NOTIFY_NETWORK_CONNECTION, up);
            usb_packet_copy(p, n, 8);
            return;
        }
    }
    p->status = USB_RET_NAK;
}

static void rtl8153_handle_data(USBDevice *dev, USBPacket *p)
{
    USBRTL8153State *s = USB_RTL815X(dev);

    switch (p->pid) {
    case USB_TOKEN_IN:
        if (p->ep->nr == EP_BULK_IN) {
            rtl8153_handle_bulk_in(s, p);
            return;
        }
        if (p->ep->nr == EP_INTR) {
            rtl8153_handle_intr(s, p);
            return;
        }
        break;
    case USB_TOKEN_OUT:
        if (p->ep->nr == EP_BULK_OUT) {
            rtl8153_handle_bulk_out(s, p);
            return;
        }
        break;
    }
    trace_usb_rtl8153_bad_data(p->pid, p->ep->nr, p->iov.size);
    p->status = USB_RET_STALL;
}

/* ---- control */

/* NCM parameters as after a reset or SET_CONFIGURATION */
static void rtl8156_ncm_defaults(USBRTL8153State *s)
{
    memcpy(s->cdc_mac, s->conf.macaddr.a, 6);
    s->ncm_in_max = NCM_NTB_IN_MAX;
    s->ncm_in_max_dgrams = 0;
    s->ncm_max_dgram = NCM_MAX_SEGMENT;
    s->ncm_seq_in = 0;
}

static void rtl8153_config_changed(USBRTL8153State *s)
{
    rtl8153_rxq_flush(s);
    s->txlen = 0;
    s->txframe_len = 0;
    s->intr_last = 0xffff;
    rtl8156_ncm_defaults(s);
    if (rtl8153_cdc_mode(s)) {
        /* the firmware runs the MAC in ECM/NCM mode: receiver on, everything a host may filter on accepted */
        s->ecm_filter = CDC_FILTER_DIRECTED | CDC_FILTER_BROADCAST | CDC_FILTER_ALL_MULTICAST;
        rtl8153_ecm_queue_notify(s);
    }
}

static void rtl8153_set_interface(USBDevice *dev, int iface, int alt_old, int alt_new)
{
    USBRTL8153State *s = USB_RTL815X(dev);

    trace_usb_rtl8153_set_interface(iface, alt_old, alt_new);
    if (rtl8153_cdc_mode(s) && iface == 1) {
        rtl8153_rxq_flush(s);
        s->txlen = 0;
        s->ncm_seq_in = 0;
        if (alt_new == 1) {
            rtl8153_ecm_queue_notify(s);
            rtl8153_kick_rx(s);
        }
    }
}

/* the NCM class requests; false = stall */
static bool rtl8156_ncm_control(USBRTL8153State *s, USBPacket *p, int request, int value, int length,
                                uint8_t *data)
{
    uint8_t b[28];
    int n;

    trace_usb_rtl8156_ncm_control(request & 0xff, value, length,
                                  !(request & (USB_DIR_IN << 8)) && length >= 4 ? ldl_le_p(data) :
                                  !(request & (USB_DIR_IN << 8)) && length >= 2 ? lduw_le_p(data) : 0);
    switch (request & 0xff) {
    case NCM_GET_NTB_PARAMETERS:
        memset(b, 0, sizeof(b));
        stw_le_p(b + 0, sizeof(b));             /* wLength */
        stw_le_p(b + 2, 0x0001);                /* bmNtbFormatsSupported: NTB16 only */
        stl_le_p(b + 4, NCM_NTB_IN_MAX);        /* dwNtbInMaxSize */
        stw_le_p(b + 8, NCM_ALIGN);             /* wNdpInDivisor */
        stw_le_p(b + 10, 0);                    /* wNdpInPayloadRemainder */
        stw_le_p(b + 12, NCM_ALIGN);            /* wNdpInAlignment */
        stl_le_p(b + 16, NCM_NTB_OUT_MAX);      /* dwNtbOutMaxSize */
        stw_le_p(b + 20, NCM_ALIGN);            /* wNdpOutDivisor */
        stw_le_p(b + 22, 0);                    /* wNdpOutPayloadRemainder */
        stw_le_p(b + 24, NCM_ALIGN);            /* wNdpOutAlignment */
        stw_le_p(b + 26, 0);                    /* wNtbOutMaxDatagrams: no limit */
        n = MIN(length, (int)sizeof(b));
        memcpy(data, b, n);
        p->actual_length = n;
        return true;
    case NCM_GET_NET_ADDRESS:
        n = MIN(length, 6);
        memcpy(data, s->conf.macaddr.a, n);
        p->actual_length = n;
        return true;
    case NCM_SET_NET_ADDRESS:
        /* the receive filter follows the address the host gives the function */
        if (length < 6) {
            return false;
        }
        memcpy(s->cdc_mac, data, 6);
        return true;
    case NCM_GET_NTB_FORMAT:
        n = MIN(length, 2);
        memset(data, 0, n);                     /* NTB16 */
        p->actual_length = n;
        return true;
    case NCM_SET_NTB_FORMAT:
        return value == 0;                      /* NTB32 is not offered */
    case NCM_GET_NTB_INPUT_SIZE:
        stl_le_p(b, s->ncm_in_max);
        stw_le_p(b + 4, s->ncm_in_max_dgrams);
        stw_le_p(b + 6, 0);
        n = MIN(length, 8);
        memcpy(data, b, n);
        p->actual_length = n;
        return true;
    case NCM_SET_NTB_INPUT_SIZE:
        if (length < 4) {
            return false;
        }
        s->ncm_in_max = MAX(NCM_NTB_MIN, MIN(ldl_le_p(data), NCM_NTB_IN_MAX));
        s->ncm_in_max_dgrams = length >= 6 ? lduw_le_p(data + 4) : 0;
        return true;
    case NCM_GET_MAX_DATAGRAM_SIZE:
        n = MIN(length, 2);
        stw_le_p(b, s->ncm_max_dgram);
        memcpy(data, b, n);
        p->actual_length = n;
        return true;
    case NCM_SET_MAX_DATAGRAM_SIZE:
        if (length < 2) {
            return false;
        }
        s->ncm_max_dgram = MAX(64, MIN(lduw_le_p(data), MAX_FRAME - 4));
        return true;
    case NCM_GET_CRC_MODE:
        n = MIN(length, 2);
        memset(data, 0, n);
        p->actual_length = n;
        return true;
    case NCM_SET_CRC_MODE:
        return value == 0;                      /* CRC mode is not offered */
    }
    return false;
}

static void rtl8153_handle_control(USBDevice *dev, USBPacket *p, int request, int value, int index,
                                   int length, uint8_t *data)
{
    USBRTL8153State *s = USB_RTL815X(dev);
    const USBDescConfig *old = dev->config;
    int ret, i;

    ret = usb_desc_handle_control(dev, p, request, value, index, length, data);
    if (ret >= 0) {
        if (request == (DeviceOutRequest | USB_REQ_SET_CONFIGURATION)) {
            trace_usb_rtl8153_set_config(value, old ? old->bConfigurationValue : 0);
            rtl8153_config_changed(s);
        }
        return;
    }

    switch (request) {
    case VendorDeviceRequest | RTL_REQ_REGS: {
        bool pla = index & MCU_TYPE_PLA;
        for (i = 0; i < length; i += 4) {
            uint32_t v = rtl8153_reg_read32(s, pla, (value + i) & 0xfffc);
            uint8_t b[4];
            stl_le_p(b, v);
            memcpy(data + i, b, MIN(4, length - i));
        }
        trace_usb_rtl8153_reg_read(pla, value, length, length >= 4 ? ldl_le_p(data) : data[0]);
        p->actual_length = length;
        return;
    }
    case VendorDeviceOutRequest | RTL_REQ_REGS: {
        bool pla = index & MCU_TYPE_PLA;
        uint8_t byen = index & 0xff;
        trace_usb_rtl8153_reg_write(pla, value, byen, length, length >= 4 ? ldl_le_p(data) : 0);
        for (i = 0; i + 4 <= length; i += 4) {
            /* a lone dword carries its byte enables in both nibbles; longer writes are whole dwords */
            uint8_t mask = length == 4 ? ((byen & 0x0f) | (byen >> 4)) : 0x0f;
            rtl8153_reg_write32(s, pla, (value + i) & 0xfffc, ldl_le_p(data + i), mask);
        }
        return;
    }

    case ClassInterfaceOutRequest | CDC_SET_ETHERNET_PACKET_FILTER:
        if (!rtl8153_cdc_mode(s)) {
            break;
        }
        trace_usb_rtl8153_ecm_filter(value);
        s->ecm_filter = value;
        return;
    case ClassInterfaceOutRequest | CDC_SET_ETHERNET_MULTICAST_FILTERS:
    case ClassInterfaceOutRequest | CDC_SET_ETHERNET_PM_PATTERN_FILTER:
        if (!rtl8153_cdc_mode(s)) {
            break;
        }
        return;     /* the model passes all multicast when asked for any */

    case ClassInterfaceRequest | NCM_GET_NTB_PARAMETERS:
    case ClassInterfaceRequest | NCM_GET_NET_ADDRESS:
    case ClassInterfaceOutRequest | NCM_SET_NET_ADDRESS:
    case ClassInterfaceRequest | NCM_GET_NTB_FORMAT:
    case ClassInterfaceOutRequest | NCM_SET_NTB_FORMAT:
    case ClassInterfaceRequest | NCM_GET_NTB_INPUT_SIZE:
    case ClassInterfaceOutRequest | NCM_SET_NTB_INPUT_SIZE:
    case ClassInterfaceRequest | NCM_GET_MAX_DATAGRAM_SIZE:
    case ClassInterfaceOutRequest | NCM_SET_MAX_DATAGRAM_SIZE:
    case ClassInterfaceRequest | NCM_GET_CRC_MODE:
    case ClassInterfaceOutRequest | NCM_SET_CRC_MODE:
        if (rtl8153_ncm_mode(s) && rtl8156_ncm_control(s, p, request, value, length, data)) {
            return;
        }
        break;

    case DeviceOutRequest | USB_REQ_SET_FEATURE:
    case DeviceOutRequest | USB_REQ_CLEAR_FEATURE:
        if (value == USB_DEVICE_U1_ENABLE || value == USB_DEVICE_U2_ENABLE ||
            value == USB_DEVICE_LTM_ENABLE) {
            return;
        }
        break;
    case InterfaceOutRequest | USB_REQ_SET_FEATURE:
    case InterfaceOutRequest | USB_REQ_CLEAR_FEATURE:
        return;     /* function suspend (USB 3): nothing to do */
    case EndpointOutRequest | USB_REQ_CLEAR_FEATURE:
    case EndpointOutRequest | USB_REQ_SET_FEATURE:
        if ((index & 0x0f) == EP_BULK_OUT) {
            s->txlen = 0;
        }
        return;
    case InterfaceRequest | USB_REQ_GET_STATUS:
    case EndpointRequest | USB_REQ_GET_STATUS:
        data[0] = 0;
        data[1] = 0;
        p->actual_length = MIN(length, 2);
        return;
    }

    trace_usb_rtl8153_bad_control(request, value, index, length);
    p->status = USB_RET_STALL;
}

static void rtl8153_handle_reset(USBDevice *dev)
{
    USBRTL8153State *s = USB_RTL815X(dev);

    trace_usb_rtl8153_reset();
    rtl8153_regs_reset(s);
    rtl8153_mac_reset(s);
    s->intr_last = 0xffff;
}

/* ---- netdev */

static void rtl8153_link_status_changed(NetClientState *nc)
{
    USBRTL8153State *s = qemu_get_nic_opaque(nc);

    s->link_up = !nc->link_down;
    trace_usb_rtl8153_link(s->link_up);
    if (rtl8153_cdc_mode(s)) {
        rtl8153_ecm_queue_notify(s);
    }
    if (!rtl8153_rx_enabled(s)) {
        rtl8153_rxq_flush(s);
    }
    rtl8153_kick_rx(s);
}

static void rtl8153_cleanup(NetClientState *nc)
{
    USBRTL8153State *s = qemu_get_nic_opaque(nc);

    s->nic = NULL;
}

static NetClientInfo net_rtl8153_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = rtl8153_can_receive,
    .receive = rtl8153_receive,
    .link_status_changed = rtl8153_link_status_changed,
    .cleanup = rtl8153_cleanup,
};

static void rtl8153_realize(USBDevice *dev, Error **errp)
{
    USBRTL8153State *s = USB_RTL815X(dev);
    bool cdc;

    s->is_8156 = object_dynamic_cast(OBJECT(dev), TYPE_USB_RTL8156) != NULL;
    if (s->is_8156) {
        if (s->max_speed != 1000 && s->max_speed != 2500) {
            error_setg(errp, "usb-rtl8156: speed must be 1000 or 2500");
            return;
        }
        cdc = s->ncm;
    } else {
        s->max_speed = 1000;
        cdc = s->ecm;
    }

    /* a copy of the descriptors per device, so the IDs can be any brand's */
    s->desc_super = (USBDescDevice) {
        .bcdUSB             = 0x0300,
        .bMaxPacketSize0    = 9,
        .bNumConfigurations = cdc ? 2 : 1,
        .confs              = s->is_8156 ? desc_conf_8156_super : desc_conf_super,
    };
    s->desc_high = (USBDescDevice) {
        .bcdUSB             = 0x0210,
        .bMaxPacketSize0    = 64,
        .bNumConfigurations = cdc ? 2 : 1,
        .confs              = s->is_8156 ? desc_conf_8156_high : desc_conf_high,
    };
    s->desc_full = (USBDescDevice) {
        .bcdUSB             = 0x0200,
        .bMaxPacketSize0    = 64,
        .bNumConfigurations = cdc ? 2 : 1,
        .confs              = s->is_8156 ? desc_conf_8156_full : desc_conf_full,
    };
    s->desc = (USBDesc) {
        .id = {
            .idVendor       = s->vendor_id,
            .idProduct      = s->product_id,
            .bcdDevice      = s->bcd_device,
            .iManufacturer  = STR_MANUFACTURER,
            .iProduct       = STR_PRODUCT,
            .iSerialNumber  = STR_SERIAL,
        },
        .full  = &s->desc_full,
        .high  = &s->desc_high,
        .super = &s->desc_super,
        .str   = rtl8153_strings,
    };
    dev->usb_desc = &s->desc;
    usb_desc_init(dev);

    s->rxq = g_new0(RxSlot, RXQ_SLOTS);
    s->txbuf = g_malloc(TXBUF_SIZE);
    s->txframe = g_malloc(TXBUF_SIZE);
    s->ntb = g_malloc(NCM_NTB_IN_MAX);
    net_tx_pkt_init(&s->tx_pkt, 4);

    s->ep_bulk_in = usb_ep_get(dev, USB_TOKEN_IN, EP_BULK_IN);
    s->rx_bh = qemu_bh_new_guarded(rtl8153_rx_bh, s, &dev->qdev.mem_reentrancy_guard);
    s->ep_intr = usb_ep_get(dev, USB_TOKEN_IN, EP_INTR);

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&net_rtl8153_info, &s->conf, object_get_typename(OBJECT(s)),
                          dev->qdev.id, &dev->qdev.mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
    snprintf(s->mac_str, sizeof(s->mac_str), "%02X%02X%02X%02X%02X%02X",
             s->conf.macaddr.a[0], s->conf.macaddr.a[1], s->conf.macaddr.a[2],
             s->conf.macaddr.a[3], s->conf.macaddr.a[4], s->conf.macaddr.a[5]);
    usb_desc_set_string(dev, STR_MAC, s->mac_str);
    if (s->is_8156) {
        usb_desc_set_string(dev, STR_PRODUCT, "USB 10/100/1G/2.5G LAN");
    }

    s->link_up = !qemu_get_queue(s->nic)->link_down;
    rtl8153_regs_reset(s);
    rtl8156_ncm_defaults(s);
    s->intr_last = 0xffff;
}

static void rtl8153_unrealize(USBDevice *dev)
{
    USBRTL8153State *s = USB_RTL815X(dev);

    qemu_bh_delete(s->rx_bh);
    qemu_del_nic(s->nic);
    net_tx_pkt_uninit(s->tx_pkt);
    g_free(s->rxq);
    g_free(s->txbuf);
    g_free(s->txframe);
    g_free(s->ntb);
}

static void rtl815x_instance_init(Object *obj)
{
    USBDevice *dev = USB_DEVICE(obj);
    USBRTL8153State *s = USB_RTL815X(dev);

    device_add_bootindex_property(obj, &s->conf.bootindex, "bootindex", "/ethernet-phy@0", &dev->qdev);
}

static const VMStateDescription vmstate_usb_rtl8153 = {
    .name = TYPE_USB_RTL8153,
    .unmigratable = 1,
};

static const Property rtl815x_properties[] = {
    DEFINE_NIC_PROPERTIES(USBRTL8153State, conf),
    DEFINE_PROP_UINT16("vendorid", USBRTL8153State, vendor_id, 0x0bda),
};

static void rtl815x_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->realize        = rtl8153_realize;
    uc->unrealize      = rtl8153_unrealize;
    uc->handle_attach  = usb_desc_attach;
    uc->handle_reset   = rtl8153_handle_reset;
    uc->handle_control = rtl8153_handle_control;
    uc->handle_data    = rtl8153_handle_data;
    uc->set_interface  = rtl8153_set_interface;
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    dc->fw_name = "network";
    dc->vmsd = &vmstate_usb_rtl8153;
    device_class_set_props(dc, rtl815x_properties);
}

static const TypeInfo rtl815x_info = {
    .name          = TYPE_USB_RTL815X,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(USBRTL8153State),
    .abstract      = true,
    .class_init    = rtl815x_class_init,
    .instance_init = rtl815x_instance_init,
};

static const Property rtl8153_properties[] = {
    DEFINE_PROP_UINT16("productid", USBRTL8153State, product_id, 0x8153),
    DEFINE_PROP_UINT16("bcddevice", USBRTL8153State, bcd_device, 0x3000),
    /* PLA_TCR1 version: 0x5c00/0x5c10/0x5c20/0x5c30 RTL8153 (Linux VER_03..06), 0x6000/0x6010 RTL8153B */
    DEFINE_PROP_UINT16("chipver", USBRTL8153State, chipver, 0x5c20),
    DEFINE_PROP_BOOL("ecm", USBRTL8153State, ecm, true),
};

static void rtl8153_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->product_desc = "Realtek RTL8153 USB Ethernet";
    dc->desc = "Realtek RTL8153 USB 3.0 gigabit Ethernet";
    device_class_set_props(dc, rtl8153_properties);
}

static const TypeInfo rtl8153_info = {
    .name          = TYPE_USB_RTL8153,
    .parent        = TYPE_USB_RTL815X,
    .class_init    = rtl8153_class_init,
};

/*
 * The RTL8156 (2.5G) speaks the RTL8153's vendor protocol with its own chip version and PHY, and offers NCM
 * where the RTL8153 offers ECM.
 */
static const Property rtl8156_properties[] = {
    DEFINE_PROP_UINT16("productid", USBRTL8153State, product_id, 0x8156),
    DEFINE_PROP_UINT16("bcddevice", USBRTL8153State, bcd_device, 0x3100),
    /* 0x7020/0x7030 RTL8156 (Linux VER_10/11), 0x7400/0x7410 RTL8156B (VER_12/13), 0x7420 (VER_15, 1G only) */
    DEFINE_PROP_UINT16("chipver", USBRTL8153State, chipver, 0x7030),
    DEFINE_PROP_BOOL("ncm", USBRTL8153State, ncm, true),
    /* what the link partner offers: 2500, or 1000 for a gigabit switch */
    DEFINE_PROP_UINT32("speed", USBRTL8153State, max_speed, 2500),
};

static void rtl8156_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->product_desc = "Realtek RTL8156 USB Ethernet";
    dc->desc = "Realtek RTL8156/8156B USB 3.0 2.5 gigabit Ethernet";
    device_class_set_props(dc, rtl8156_properties);
}

static const TypeInfo rtl8156_info = {
    .name          = TYPE_USB_RTL8156,
    .parent        = TYPE_USB_RTL815X,
    .class_init    = rtl8156_class_init,
};

static void rtl8153_register_types(void)
{
    type_register_static(&rtl815x_info);
    type_register_static(&rtl8153_info);
    type_register_static(&rtl8156_info);
}

type_init(rtl8153_register_types)
