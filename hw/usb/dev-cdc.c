/*
 * Two simulated USB communication devices, for tests of a guest's drivers:
 *   -device usb-cdc-ncm,netdev=ID   a CDC NCM 1.0 network adapter (NTB-16)
 *   -device usb-cdc-acm             a CDC ACM serial adapter that echoes
 * Written from the public USB-IF documents "Class Definitions for
 * Communications Devices" 1.2, "PSTN Devices" 1.2 and "Network Control
 * Model Devices" 1.0. One datagram per block towards the host.
 *
 * SPDX-License-Identifier: MIT
 */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "net/net.h"
#include "hw/core/qdev-properties.h"
#include "hw/usb/usb.h"
#include "desc.h"

#define TYPE_USB_NCM "usb-cdc-ncm"
#define TYPE_USB_ACM "usb-cdc-acm"
OBJECT_DECLARE_SIMPLE_TYPE(NCMState, USB_NCM)
OBJECT_DECLARE_SIMPLE_TYPE(ACMState, USB_ACM)

#define NTB_MAX 16384
#define W16(v) (v) & 0xff, ((v) >> 8) & 0xff

struct NCMState {
    USBDevice dev;
    USBEndpoint *intr, *in;
    NICState *nic;
    NICConf conf;
    char mac[13];
    bool up;
    int notify;                       /* messages still to send */
    uint8_t rx[NTB_MAX], tx[NTB_MAX];
    uint32_t rx_len, rx_off, tx_len;
    uint32_t in_size;
    uint16_t seq;
};

struct ACMState {
    USBDevice dev;
    USBEndpoint *in, *out;
    bool full;
    uint8_t line[7];
    uint8_t buf[65536];
    uint32_t len;
};

enum { STR_MANUFACTURER = 1, STR_PRODUCT, STR_SERIAL, STR_MAC };

static const USBDescStrings ncm_strings = {
    [STR_MANUFACTURER] = "QEMU",
    [STR_PRODUCT]      = "QEMU USB NCM adapter",
    [STR_SERIAL]       = "1",
    [STR_MAC]          = "525400000000",
};
static const USBDescStrings acm_strings = {
    [STR_MANUFACTURER] = "QEMU",
    [STR_PRODUCT]      = "QEMU USB ACM adapter",
    [STR_SERIAL]       = "1",
};

#define EP_IN(n, type, size, ivl) \
    { .bEndpointAddress = USB_DIR_IN | (n), .bmAttributes = (type), \
      .wMaxPacketSize = (size), .bInterval = (ivl) }
#define EP_OUT(n) \
    { .bEndpointAddress = USB_DIR_OUT | (n), \
      .bmAttributes = USB_ENDPOINT_XFER_BULK, .wMaxPacketSize = 512 }

#define CDC_HEADER ((uint8_t[]) { 5, 0x24, 0x00, W16(0x0110) })
#define CDC_UNION  ((uint8_t[]) { 5, 0x24, 0x06, 0, 1 })

static const USBDescIface ncm_ifs[] = {
    {
        .bInterfaceNumber = 0, .bInterfaceClass = USB_CLASS_COMM,
        .bInterfaceSubClass = 0x0d, .bInterfaceProtocol = 0,
        .bNumEndpoints = 1, .ndesc = 4,
        .descs = (USBDescOther[]) {
            { .length = 5, .data = CDC_HEADER },
            { .length = 5, .data = CDC_UNION },
            { .length = 13, .data = (uint8_t[]) {
                13, 0x24, 0x0f, STR_MAC, 0, 0, 0, 0, W16(1514), W16(0), 0 } },
            { .length = 6, .data = (uint8_t[]) {
                6, 0x24, 0x1a, W16(0x0100), 0x01 } },
        },
        .eps = (USBDescEndpoint[]) {
            EP_IN(1, USB_ENDPOINT_XFER_INT, 16, 9) },
    }, {
        .bInterfaceNumber = 1, .bAlternateSetting = 0,
        .bInterfaceClass = USB_CLASS_CDC_DATA, .bInterfaceProtocol = 1,
    }, {
        .bInterfaceNumber = 1, .bAlternateSetting = 1,
        .bInterfaceClass = USB_CLASS_CDC_DATA, .bInterfaceProtocol = 1,
        .bNumEndpoints = 2,
        .eps = (USBDescEndpoint[]) {
            EP_IN(2, USB_ENDPOINT_XFER_BULK, 512, 0), EP_OUT(2) },
    },
};

static const USBDescIface acm_ifs[] = {
    {
        .bInterfaceNumber = 0, .bInterfaceClass = USB_CLASS_COMM,
        .bInterfaceSubClass = 0x02, .bInterfaceProtocol = 1,
        .bNumEndpoints = 1, .ndesc = 4,
        .descs = (USBDescOther[]) {
            { .length = 5, .data = CDC_HEADER },
            { .length = 5, .data = (uint8_t[]) { 5, 0x24, 0x01, 0, 1 } },
            { .length = 4, .data = (uint8_t[]) { 4, 0x24, 0x02, 2 } },
            { .length = 5, .data = CDC_UNION },
        },
        .eps = (USBDescEndpoint[]) {
            EP_IN(1, USB_ENDPOINT_XFER_INT, 16, 9) },
    }, {
        .bInterfaceNumber = 1, .bInterfaceClass = USB_CLASS_CDC_DATA,
        .bNumEndpoints = 2,
        .eps = (USBDescEndpoint[]) {
            EP_IN(2, USB_ENDPOINT_XFER_BULK, 512, 0), EP_OUT(2) },
    },
};

#define CDC_DEVICE(name, interfaces) \
static const USBDescDevice name = { \
    .bcdUSB = 0x0200, .bDeviceClass = USB_CLASS_COMM, .bMaxPacketSize0 = 64, \
    .bNumConfigurations = 1, \
    .confs = (USBDescConfig[]) { { \
        .bNumInterfaces = 2, .bConfigurationValue = 1, \
        .bmAttributes = USB_CFG_ATT_ONE, .bMaxPower = 50, \
        .nif = ARRAY_SIZE(interfaces), .ifs = interfaces } }, \
}
CDC_DEVICE(ncm_dev, ncm_ifs);
CDC_DEVICE(acm_dev, acm_ifs);

#define CDC_DESC(name, d, pid, strings) \
static const USBDesc name = { \
    .id = { .idVendor = 0x46f4, .idProduct = pid, .bcdDevice = 0x0100, \
            .iManufacturer = STR_MANUFACTURER, .iProduct = STR_PRODUCT, \
            .iSerialNumber = STR_SERIAL }, \
    .full = &d, .high = &d, .str = strings, \
}
CDC_DESC(ncm_desc, ncm_dev, 0x0e02, ncm_strings);
CDC_DESC(acm_desc, acm_dev, 0x0e03, acm_strings);

/* ---- NCM ---- */

static bool ncm_can_receive(NetClientState *nc)
{
    NCMState *s = qemu_get_nic_opaque(nc);

    return s->up && !s->rx_len;
}

static ssize_t ncm_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    NCMState *s = qemu_get_nic_opaque(nc);
    uint32_t len = 28 + size;

    if (!s->up) {
        return -1;
    }
    if (s->rx_len) {
        return 0;
    }
    if (len + 1 > MIN(s->in_size, NTB_MAX)) {
        return size;
    }
    /* never a multiple of the packet size: no zero length packet needed */
    len += len % 512 == 0;
    memset(s->rx, 0, 28);
    stl_le_p(s->rx, 0x484d434e);
    stw_le_p(s->rx + 4, 12);
    stw_le_p(s->rx + 6, s->seq++);
    stw_le_p(s->rx + 8, len);
    stw_le_p(s->rx + 10, 12);
    stl_le_p(s->rx + 12, 0x304d434e);
    stw_le_p(s->rx + 16, 16);
    stw_le_p(s->rx + 20, 28);
    stw_le_p(s->rx + 22, size);
    s->rx[len - 1] = 0;
    memcpy(s->rx + 28, buf, size);
    s->rx_len = len;
    s->rx_off = 0;
    usb_wakeup(s->in, 0);
    return size;
}

static void ncm_send_block(NCMState *s)
{
    uint32_t ndp = lduw_le_p(s->tx + 10), n = s->tx_len;

    if (n < 12 || ldl_le_p(s->tx) != 0x484d434e) {
        qemu_log("usb-cdc-ncm: a block without a header, %u bytes\n", n);
        return;
    }
    for (int guard = 0; ndp && guard < 32; guard++) {
        uint32_t end;

        if (ndp + 8 > n || (ldl_le_p(s->tx + ndp) & 0xffffff) != 0x4d434e) {
            qemu_log("usb-cdc-ncm: a bad datagram table at %u\n", ndp);
            return;
        }
        end = MIN(n, ndp + lduw_le_p(s->tx + ndp + 4));
        for (uint32_t e = ndp + 8; e + 4 <= end; e += 4) {
            uint32_t at = lduw_le_p(s->tx + e), len = lduw_le_p(s->tx + e + 2);

            if (!at || !len) {
                break;
            }
            if (at + len > n) {
                qemu_log("usb-cdc-ncm: a datagram past the block\n");
                return;
            }
            qemu_send_packet(qemu_get_queue(s->nic), s->tx + at, len);
        }
        ndp = lduw_le_p(s->tx + ndp + 6);
    }
}

static void ncm_data(USBDevice *dev, USBPacket *p)
{
    NCMState *s = USB_NCM(dev);

    if (p->pid == USB_TOKEN_IN && p->ep->nr == 1) {
        uint8_t m[16] = { 0xa1, 0x00, 1, 0, 0, 0, 0, 0 };

        if (!s->notify) {
            p->status = USB_RET_NAK;
            return;
        }
        if (s->notify-- == 2) {           /* the speed first, then "connected" */
            m[1] = 0x2a;
            m[2] = 0;
            m[6] = 8;
            stl_le_p(m + 8, 1000000000);
            stl_le_p(m + 12, 1000000000);
            usb_packet_copy(p, m, MIN(p->iov.size, 16));
        } else {
            usb_packet_copy(p, m, MIN(p->iov.size, 8));
        }
    } else if (p->pid == USB_TOKEN_IN && p->ep->nr == 2) {
        size_t n = MIN(p->iov.size, s->rx_len - s->rx_off);

        if (!s->rx_len) {
            p->status = USB_RET_NAK;
            return;
        }
        usb_packet_copy(p, s->rx + s->rx_off, n);
        s->rx_off += n;
        if (s->rx_off == s->rx_len) {
            s->rx_len = 0;
            qemu_flush_queued_packets(qemu_get_queue(s->nic));
        }
    } else if (p->pid == USB_TOKEN_OUT && p->ep->nr == 2) {
        size_t size = p->iov.size, n = MIN(size, NTB_MAX - s->tx_len);
        uint32_t want;

        usb_packet_copy(p, s->tx + s->tx_len, n);
        s->tx_len += n;
        want = s->tx_len >= 12 ? lduw_le_p(s->tx + 8) : 0;
        if (size % 512 || !size || (want && s->tx_len >= want) || n < size) {
            if (s->tx_len) {
                ncm_send_block(s);
            }
            s->tx_len = 0;
        }
    } else {
        p->status = USB_RET_STALL;
    }
}

static void ncm_control(USBDevice *dev, USBPacket *p, int request, int value,
                        int index, int length, uint8_t *data)
{
    NCMState *s = USB_NCM(dev);

    if (usb_desc_handle_control(dev, p, request, value, index, length,
                                data) >= 0) {
        return;
    }
    switch (request) {
    case ClassInterfaceRequest | 0x80:              /* GET_NTB_PARAMETERS */
        memset(data, 0, 28);
        stw_le_p(data, 28);
        stw_le_p(data + 2, 1);                      /* 16 bit blocks only */
        stl_le_p(data + 4, NTB_MAX);
        stw_le_p(data + 8, 4);
        stw_le_p(data + 12, 4);
        stl_le_p(data + 16, NTB_MAX);
        stw_le_p(data + 20, 4);
        stw_le_p(data + 24, 4);
        p->actual_length = MIN(length, 28);
        return;
    case ClassInterfaceRequest | 0x85:              /* GET_NTB_INPUT_SIZE */
        stl_le_p(data, s->in_size);
        p->actual_length = MIN(length, 4);
        return;
    case ClassInterfaceOutRequest | 0x86:           /* SET_NTB_INPUT_SIZE */
        if (length >= 4 && ldl_le_p(data) >= 2048) {
            s->in_size = MIN(ldl_le_p(data), NTB_MAX);
        }
        return;
    case ClassInterfaceOutRequest | 0x43:           /* packet filter */
        return;
    }
    qemu_log("usb-cdc-ncm: stall request %04x value %04x index %04x\n",
             request, value, index);
    p->status = USB_RET_STALL;
}

static void ncm_reset(USBDevice *dev)
{
    NCMState *s = USB_NCM(dev);

    s->up = false;
    s->notify = 0;
    s->rx_len = s->rx_off = s->tx_len = 0;
    s->in_size = NTB_MAX;
}

static void ncm_set_interface(USBDevice *dev, int iface, int old, int value)
{
    NCMState *s = USB_NCM(dev);

    if (iface == 1) {
        ncm_reset(dev);
        s->up = value == 1;
        if (s->up) {
            s->notify = 2;
            usb_wakeup(s->intr, 0);
            qemu_flush_queued_packets(qemu_get_queue(s->nic));
        }
    }
}

static NetClientInfo ncm_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = ncm_can_receive,
    .receive = ncm_receive,
};

static void ncm_realize(USBDevice *dev, Error **errp)
{
    NCMState *s = USB_NCM(dev);
    uint8_t *a;

    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    s->intr = usb_ep_get(dev, USB_TOKEN_IN, 1);
    s->in = usb_ep_get(dev, USB_TOKEN_IN, 2);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&ncm_net_info, &s->conf, TYPE_USB_NCM,
                          DEVICE(dev)->id,
                          &DEVICE(dev)->mem_reentrancy_guard, s);
    a = s->conf.macaddr.a;
    qemu_format_nic_info_str(qemu_get_queue(s->nic), a);
    snprintf(s->mac, sizeof(s->mac), "%02X%02X%02X%02X%02X%02X",
             a[0], a[1], a[2], a[3], a[4], a[5]);
    usb_desc_set_string(dev, STR_MAC, s->mac);
    ncm_reset(dev);
}

static void ncm_unrealize(USBDevice *dev)
{
    qemu_del_nic(USB_NCM(dev)->nic);
}

static const Property ncm_properties[] = {
    DEFINE_NIC_PROPERTIES(NCMState, conf),
};

static void ncm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->product_desc   = "QEMU USB NCM adapter";
    uc->usb_desc       = &ncm_desc;
    uc->realize        = ncm_realize;
    uc->unrealize      = ncm_unrealize;
    uc->handle_reset   = ncm_reset;
    uc->handle_control = ncm_control;
    uc->handle_data    = ncm_data;
    uc->set_interface  = ncm_set_interface;
    device_class_set_props(dc, ncm_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

/* ---- ACM ---- */

static void acm_data(USBDevice *dev, USBPacket *p)
{
    ACMState *s = USB_ACM(dev);

    if (p->pid == USB_TOKEN_IN && p->ep->nr == 2 && s->len) {
        size_t n = MIN(p->iov.size, s->len);

        /* one packet short of full, so that the host sees the end of it */
        n -= n == p->iov.size && n > 1;
        usb_packet_copy(p, s->buf, n);
        memmove(s->buf, s->buf + n, s->len - n);
        s->len -= n;
        if (s->full) {
            s->full = false;
            usb_wakeup(s->out, 0);
        }
    } else if (p->pid == USB_TOKEN_IN) {
        p->status = USB_RET_NAK;
    } else if (p->ep->nr == 2) {
        if (p->iov.size > sizeof(s->buf) - s->len) {
            s->full = true;
            p->status = USB_RET_NAK;
            return;
        }
        usb_packet_copy(p, s->buf + s->len, p->iov.size);
        s->len += p->actual_length;
        usb_wakeup(s->in, 0);
    } else {
        p->status = USB_RET_STALL;
    }
}

static void acm_control(USBDevice *dev, USBPacket *p, int request, int value,
                        int index, int length, uint8_t *data)
{
    ACMState *s = USB_ACM(dev);

    if (usb_desc_handle_control(dev, p, request, value, index, length,
                                data) >= 0) {
        return;
    }
    switch (request) {
    case ClassInterfaceRequest | 0x21:              /* GET_LINE_CODING */
        p->actual_length = MIN(length, sizeof(s->line));
        memcpy(data, s->line, p->actual_length);
        return;
    case ClassInterfaceOutRequest | 0x20:           /* SET_LINE_CODING */
        memcpy(s->line, data, MIN(length, sizeof(s->line)));
        qemu_log("usb-cdc-acm: line coding %u baud\n", ldl_le_p(s->line));
        return;
    case ClassInterfaceOutRequest | 0x22:           /* control line state */
    case ClassInterfaceOutRequest | 0x23:           /* break */
        return;
    }
    p->status = USB_RET_STALL;
}

static void acm_reset(USBDevice *dev)
{
    USB_ACM(dev)->len = 0;
}

static void acm_realize(USBDevice *dev, Error **errp)
{
    ACMState *s = USB_ACM(dev);

    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    s->in = usb_ep_get(dev, USB_TOKEN_IN, 2);
    s->out = usb_ep_get(dev, USB_TOKEN_OUT, 2);
    stl_le_p(s->line, 9600);
    s->line[6] = 8;
}

static void acm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->product_desc   = "QEMU USB ACM adapter";
    uc->usb_desc       = &acm_desc;
    uc->realize        = acm_realize;
    uc->handle_reset   = acm_reset;
    uc->handle_control = acm_control;
    uc->handle_data    = acm_data;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo cdc_types[] = {
    {
        .name          = TYPE_USB_NCM,
        .parent        = TYPE_USB_DEVICE,
        .instance_size = sizeof(NCMState),
        .class_init    = ncm_class_init,
    }, {
        .name          = TYPE_USB_ACM,
        .parent        = TYPE_USB_DEVICE,
        .instance_size = sizeof(ACMState),
        .class_init    = acm_class_init,
    },
};
DEFINE_TYPES(cdc_types)
