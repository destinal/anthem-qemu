/*
 * Simulated USB game controllers ("-device usb-gamepad,model=hid|ds4|xbox"), for tests.
 * hid: a plain HID game pad from the HID 1.11 specification and usage tables.
 * ds4: the report layout of a DualShock 4 (descriptor from FreeBSD, BSD-2).
 * xbox: only the USB identity of an Xbox One S pad (vendor class), no protocol.
 * The controls change by themselves every 0.5 s so that a guest program sees input.
 *
 * SPDX-License-Identifier: MIT
 */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "hw/usb/usb.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "desc.h"
#include "ds4_rdesc.h"

#define TYPE_USB_GAMEPAD "usb-gamepad"
OBJECT_DECLARE_SIMPLE_TYPE(PadState, USB_GAMEPAD)

struct PadState {
    USBDevice dev;
    char *model;
    int kind;            /* 0 hid, 1 ds4, 2 xbox */
    uint8_t count;
};

/* X Y Z Rz (bytes), hat + 4 pad bits, 12 buttons + 4 pad bits */
static const uint8_t hid_rdesc[] = {
    0x05, 0x01, 0x09, 0x05, 0xa1, 0x01,
    0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x35,
    0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x04, 0x81, 0x02,
    0x09, 0x39, 0x15, 0x00, 0x25, 0x07, 0x35, 0x00, 0x46, 0x3b, 0x01,
    0x65, 0x14, 0x75, 0x04, 0x95, 0x01, 0x81, 0x42,
    0x65, 0x00, 0x45, 0x00, 0x75, 0x04, 0x95, 0x01, 0x81, 0x03,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x0c, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x0c, 0x81, 0x02, 0x75, 0x04, 0x95, 0x01, 0x81, 0x03,
    0xc0,
};

enum { STR_MANUFACTURER = 1, STR_PRODUCT, STR_SERIAL };
static const USBDescStrings hid_strings = {
    [STR_MANUFACTURER] = "QEMU", [STR_PRODUCT] = "QEMU Gamepad",
    [STR_SERIAL] = "PAD0001",
};
static const USBDescStrings ds4_strings = {
    [STR_MANUFACTURER] = "Sony Interactive Entertainment",
    [STR_PRODUCT] = "Wireless Controller", [STR_SERIAL] = "PAD0002",
};
static const USBDescStrings xbox_strings = {
    [STR_MANUFACTURER] = "Microsoft", [STR_PRODUCT] = "Controller",
    [STR_SERIAL] = "PAD0003",
};

#define HIDDESC(len) { .data = (uint8_t[]) { \
    0x09, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, \
    (len) & 0xff, (len) >> 8 } }

static USBDescOther hid_hiddesc[] = { HIDDESC(sizeof(hid_rdesc)) };
static USBDescOther ds4_hiddesc[] = { HIDDESC(sizeof(ds4_rdesc)) };

#define EP(a) { .bEndpointAddress = (a), \
    .bmAttributes = USB_ENDPOINT_XFER_INT, .wMaxPacketSize = 64, .bInterval = 4 }

#define PAD_DESC(n, vid, pid, cls, sub, proto, nother, other) \
static const USBDescDevice n##_dev = { \
    .bcdUSB = 0x0200, .bMaxPacketSize0 = 64, .bNumConfigurations = 1, \
    .confs = (USBDescConfig[]) { { \
        .bNumInterfaces = 1, .bConfigurationValue = 1, \
        .bmAttributes = USB_CFG_ATT_ONE, .bMaxPower = 50, .nif = 1, \
        .ifs = (USBDescIface[]) { { \
            .bInterfaceClass = (cls), .bInterfaceSubClass = (sub), \
            .bInterfaceProtocol = (proto), .ndesc = (nother), .descs = (other), \
            .bNumEndpoints = 2, \
            .eps = (USBDescEndpoint[]) { EP(USB_DIR_IN | 1), EP(2) }, \
        } }, \
    } }, \
}; \
static const USBDesc n##_desc = { \
    .id = { .idVendor = (vid), .idProduct = (pid), .bcdDevice = 0x0100, \
            .iManufacturer = STR_MANUFACTURER, .iProduct = STR_PRODUCT, \
            .iSerialNumber = STR_SERIAL }, \
    .full = &n##_dev, .high = &n##_dev, .str = n##_strings, \
};

PAD_DESC(hid, 0x46f4, 0x0e02, 3, 0, 0, 1, hid_hiddesc)
PAD_DESC(ds4, 0x054c, 0x09cc, 3, 0, 0, 1, ds4_hiddesc)
PAD_DESC(xbox, 0x045e, 0x02ea, 0xff, 0x47, 0xd0, 0, NULL)

static int pad_report(PadState *s, uint8_t *b)
{
    int ph = (qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) / 500) % 4;
    uint8_t lx = ph == 1 ? 255 : 128, ly = ph == 2 ? 0 : 128;
    uint8_t hat = ph == 2 ? 2 : 8;

    if (s->kind == 0) {
        uint16_t btn = ph == 1 ? 2 : ph == 2 ? 1 : ph == 3 ? 0x80 : 0;
        b[0] = lx; b[1] = ly; b[2] = 128; b[3] = 128; b[4] = hat;
        stw_le_p(b + 5, btn);
        return 7;
    }
    memset(b, 0, 64);
    b[0] = 1; b[1] = lx; b[2] = ly; b[3] = 128; b[4] = 128;
    b[5] = hat | (ph == 1 ? 0x20 : ph == 2 ? 0x10 : 0);
    b[6] = ph == 3 ? 0x08 : 0;
    b[7] = (s->count++ << 2);
    b[9] = ph == 3 ? 255 : 0;
    b[12] = 8;                  /* battery */
    b[30] = 0x1b;               /* cable, full */
    b[35] = 0x80; b[39] = 0x80; /* no finger on the touch pad */
    return 64;
}

static int ds4_feature(uint8_t id, uint8_t *b)
{
    static const int16_t cal[17] = { 0, 0, 0, 8839, -8839, 8839, -8839,
        8839, -8839, 540, 540, 8192, -8192, 8192, -8192, 8192, -8192 };
    static const uint8_t mac[6] = { 1, 0, 0x5e, 0x14, 0x52, 0x02 };

    memset(b, 0, 64);
    b[0] = id;
    switch (id) {
    case 0x02:
        for (int i = 0; i < 17; i++) {
            stw_le_p(b + 1 + 2 * i, cal[i]);
        }
        return 37;
    case 0x12:
        memcpy(b + 1, mac, 6);
        return 16;
    case 0x81:
        memcpy(b + 1, mac, 6);
        return 7;
    case 0xa3:
        memcpy(b + 1, "Aug  3 2013", 11);
        memcpy(b + 17, "07:01:12", 8);
        stw_le_p(b + 35, 0x0100);
        stw_le_p(b + 41, 0xa00a);
        return 49;
    default:
        return 64;
    }
}

static void pad_control(USBDevice *dev, USBPacket *p, int request, int value,
                        int index, int length, uint8_t *data)
{
    PadState *s = USB_GAMEPAD(dev);
    const uint8_t *rd = s->kind ? ds4_rdesc : hid_rdesc;
    int rl = s->kind ? sizeof(ds4_rdesc) : sizeof(hid_rdesc);
    uint8_t b[64];
    int n;

    if (usb_desc_handle_control(dev, p, request, value, index, length,
                                data) >= 0) {
        return;
    }
    if (s->kind == 2) {
        p->status = USB_RET_STALL;
        return;
    }
    switch (request) {
    case InterfaceRequest | USB_REQ_GET_DESCRIPTOR:
        if ((value >> 8) == 0x22) {
            n = MIN(rl, length);
            memcpy(data, rd, n);
            p->actual_length = n;
            return;
        }
        break;
    case ClassInterfaceRequest | 0x01:       /* GET_REPORT */
        if ((value >> 8) == 1) {
            n = pad_report(s, b);
        } else if (s->kind == 1) {
            n = ds4_feature(value & 0xff, b);
        } else {
            break;
        }
        n = MIN(n, length);
        memcpy(data, b, n);
        p->actual_length = n;
        return;
    case ClassInterfaceOutRequest | 0x09:    /* SET_REPORT */
    case ClassInterfaceOutRequest | 0x0a:    /* SET_IDLE */
    case ClassInterfaceOutRequest | 0x0b:    /* SET_PROTOCOL */
        return;
    }
    p->status = USB_RET_STALL;
}

static void pad_data(USBDevice *dev, USBPacket *p)
{
    PadState *s = USB_GAMEPAD(dev);
    uint8_t b[64];
    int n;

    if (p->pid == USB_TOKEN_OUT && p->ep->nr == 2) {
        uint8_t o[64];
        n = MIN(p->iov.size, sizeof(o));
        usb_packet_copy(p, o, n);
        return;
    }
    if (p->pid != USB_TOKEN_IN || p->ep->nr != 1) {
        p->status = USB_RET_STALL;
        return;
    }
    if (s->kind == 2) {
        p->status = USB_RET_NAK;
        return;
    }
    n = pad_report(s, b);
    usb_packet_copy(p, b, MIN(n, p->iov.size));
}

static void pad_realize(USBDevice *dev, Error **errp)
{
    PadState *s = USB_GAMEPAD(dev);

    if (!s->model || !strcmp(s->model, "hid")) {
        s->kind = 0;
        dev->usb_desc = &hid_desc;
    } else if (!strcmp(s->model, "f310")) {
        /* the plain HID pad under the ids of a widely known pad, the Logitech F310 */
        static USBDesc f310;
        f310 = hid_desc;
        f310.id.idVendor = 0x046d;
        f310.id.idProduct = 0xc216;
        s->kind = 0;
        dev->usb_desc = &f310;
    } else if (!strcmp(s->model, "ds4")) {
        s->kind = 1;
        dev->usb_desc = &ds4_desc;
    } else {
        s->kind = 2;
        dev->usb_desc = &xbox_desc;
    }
    usb_desc_create_serial(dev);
    usb_desc_init(dev);
}

static void pad_reset(USBDevice *dev)
{
}

static const VMStateDescription vmstate_pad = {
    .name = "usb-gamepad",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_USB_DEVICE(dev, PadState),
        VMSTATE_UINT8(count, PadState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property pad_properties[] = {
    DEFINE_PROP_STRING("model", PadState, model),
};

static void pad_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->product_desc   = "QEMU USB Gamepad";
    uc->usb_desc       = &hid_desc;
    uc->realize        = pad_realize;
    uc->handle_reset   = pad_reset;
    uc->handle_control = pad_control;
    uc->handle_data    = pad_data;
    dc->vmsd           = &vmstate_pad;
    device_class_set_props(dc, pad_properties);
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
}

static const TypeInfo pad_info = {
    .name          = TYPE_USB_GAMEPAD,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(PadState),
    .class_init    = pad_class_init,
};

static void pad_register_types(void)
{
    type_register_static(&pad_info);
}

type_init(pad_register_types)
