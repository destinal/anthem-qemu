/*
 * A simulated USB Video Class 1.1 camera ("-device usb-uvc"), for tests.
 * Written from the public USB-IF "Device Class Definition for Video Devices"
 * and its uncompressed payload document. One format (YUY2), 640x480 and
 * 160x120 at 30 fps, over a BULK endpoint (real webcams mostly use
 * isochronous ones: this does not exercise that path). The picture is eight
 * colour bars with a white block that moves.
 *
 * SPDX-License-Identifier: MIT
 */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "hw/usb/usb.h"
#include "qemu/log.h"
#include "migration/vmstate.h"
#include "desc.h"

#define TYPE_USB_UVC "usb-uvc"
OBJECT_DECLARE_SIMPLE_TYPE(UVCState, USB_UVC)

#define PAYLOAD 16384
#define INTERVAL_100NS 333333

struct UVCState {
    USBDevice dev;
    USBEndpoint *ep;
    QEMUTimer *timer;
    uint8_t probe[34];
    uint8_t *frame;
    bool streaming;
    uint32_t frame_len, frame_off, payload_left, nframes;
    uint8_t header[2], header_left;
    int64_t next_ns;
};

enum { STR_MANUFACTURER = 1, STR_PRODUCT, STR_SERIAL };
static const USBDescStrings uvc_strings = {
    [STR_MANUFACTURER] = "QEMU",
    [STR_PRODUCT]      = "QEMU USB Camera",
    [STR_SERIAL]       = "1",
};

#define W16(v) (v) & 0xff, ((v) >> 8) & 0xff
#define W32(v) W16((v) & 0xffff), W16((uint32_t)(v) >> 16)
#define FRAME_DESC(i, w, h) \
    38, 0x24, 0x05, i, 0, W16(w), W16(h), W32((w) * (h) * 16 * 30), \
    W32((w) * (h) * 16 * 30), W32((w) * (h) * 2), W32(INTERVAL_100NS), \
    3, W32(INTERVAL_100NS), W32(INTERVAL_100NS), W32(INTERVAL_100NS)

/* the three interval words are min, max and step of a continuous range */
static const uint8_t vc_header[] = {
    13, 0x24, 0x01, W16(0x0110), W16(13 + 18 + 9), W32(48000000), 1, 1 };
static const uint8_t vc_camera[] = {
    18, 0x24, 0x02, 1, W16(0x0201), 0, 0, W16(0), W16(0), W16(0), 3, 0, 0, 0 };
static const uint8_t vc_output[] = {
    9, 0x24, 0x03, 2, W16(0x0101), 0, 1, 0 };
static const uint8_t vs_input[] = {
    14, 0x24, 0x01, 1, W16(14 + 27 + 38 + 38 + 6), 0x81, 0, 2, 0, 0, 0, 1, 0 };
static const uint8_t vs_format[] = {
    27, 0x24, 0x04, 1, 2,
    'Y', 'U', 'Y', '2', 0, 0, 0x10, 0, 0x80, 0, 0, 0xaa, 0, 0x38, 0x9b, 0x71,
    16, 1, 0, 0, 0, 0 };
static const uint8_t vs_frame1[] = { FRAME_DESC(1, 640, 480) };
static const uint8_t vs_frame2[] = { FRAME_DESC(2, 160, 120) };
static const uint8_t vs_color[] = { 6, 0x24, 0x0d, 1, 1, 4 };

static USBDescOther vc_descs[] = {
    { .data = vc_header }, { .data = vc_camera }, { .data = vc_output },
};
static USBDescOther vs_descs[] = {
    { .data = vs_input }, { .data = vs_format }, { .data = vs_frame1 },
    { .data = vs_frame2 }, { .data = vs_color },
};

static const USBDescIface uvc_ifs[] = {
    {
        .bInterfaceNumber = 0, .bInterfaceClass = 0x0e,
        .bInterfaceSubClass = 0x01, .iInterface = STR_PRODUCT,
        .ndesc = ARRAY_SIZE(vc_descs), .descs = vc_descs,
    }, {
        .bInterfaceNumber = 1, .bInterfaceClass = 0x0e,
        .bInterfaceSubClass = 0x02,
        .ndesc = ARRAY_SIZE(vs_descs), .descs = vs_descs,
        .bNumEndpoints = 1,
        .eps = (USBDescEndpoint[]) {
            { .bEndpointAddress = USB_DIR_IN | 1,
              .bmAttributes = USB_ENDPOINT_XFER_BULK,
              .wMaxPacketSize = 512 },
        },
    },
};

static const USBDescDevice uvc_dev = {
    .bcdUSB = 0x0200, .bDeviceClass = 0xef, .bDeviceSubClass = 2,
    .bDeviceProtocol = 1, .bMaxPacketSize0 = 64, .bNumConfigurations = 1,
    .confs = (USBDescConfig[]) {
        {
            .bNumInterfaces = 2, .bConfigurationValue = 1,
            .bmAttributes = USB_CFG_ATT_ONE, .bMaxPower = 50,
            .nif_groups = 1,
            .if_groups = (USBDescIfaceAssoc[]) {
                { .bFirstInterface = 0, .bInterfaceCount = 2,
                  .bFunctionClass = 0x0e, .bFunctionSubClass = 3,
                  .iFunction = STR_PRODUCT,
                  .nif = 2, .ifs = uvc_ifs },
            },
        },
    },
};

static const USBDesc uvc_desc = {
    .id = {
        .idVendor = 0x46f4, .idProduct = 0x0e01, .bcdDevice = 0x0100,
        .iManufacturer = STR_MANUFACTURER, .iProduct = STR_PRODUCT,
        .iSerialNumber = STR_SERIAL,
    },
    .full = &uvc_dev,
    .high = &uvc_dev,
    .str = uvc_strings,
};

static void uvc_probe_fix(UVCState *s)
{
    int idx = s->probe[3] == 2 ? 2 : 1;
    int w = idx == 2 ? 160 : 640, h = idx == 2 ? 120 : 480;

    s->probe[2] = 1;
    s->probe[3] = idx;
    stl_le_p(s->probe + 4, INTERVAL_100NS);
    stl_le_p(s->probe + 18, w * h * 2);
    stl_le_p(s->probe + 22, PAYLOAD);
    stl_le_p(s->probe + 26, 48000000);
    s->probe[30] = 3;
}

static void uvc_stop(UVCState *s)
{
    s->streaming = false;
    s->frame_off = s->frame_len = s->payload_left = s->header_left = 0;
    timer_del(s->timer);
}

static void uvc_draw(UVCState *s, int w, int h)
{
    static const uint8_t bar[8][3] = {
        { 235, 128, 128 }, { 210, 16, 146 }, { 170, 166, 16 }, { 145, 54, 34 },
        { 106, 202, 222 }, { 81, 90, 240 }, { 41, 240, 110 }, { 16, 128, 128 },
    };
    int box = w / 10, bx = (s->nframes * 4) % (w - box);

    for (int y = 0; y < h; y++) {
        uint8_t *p = s->frame + y * w * 2;
        for (int x = 0; x < w; x += 2, p += 4) {
            const uint8_t *c = bar[x * 8 / w];
            uint8_t luma = c[0], u = c[1], v = c[2];
            if (y >= h / 2 && y < h / 2 + box && x >= bx && x < bx + box) {
                luma = 235, u = v = 128;
            }
            p[0] = luma, p[1] = u, p[2] = luma, p[3] = v;
        }
    }
}

static void uvc_timer(void *opaque)
{
    UVCState *s = opaque;
    usb_wakeup(s->ep, 0);
}

static void uvc_data(USBDevice *dev, USBPacket *p)
{
    UVCState *s = USB_UVC(dev);
    size_t room = p->iov.size;

    if (p->pid != USB_TOKEN_IN || p->ep->nr != 1) {
        p->status = USB_RET_STALL;
        return;
    }
    if (!s->payload_left && !s->header_left) {
        if (s->frame_off == s->frame_len) {
            int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            if (s->streaming && now < s->next_ns) {
                timer_mod(s->timer, s->next_ns);
                p->status = USB_RET_NAK;
                return;
            }
            s->streaming = true;
            s->next_ns = MAX(s->next_ns + INTERVAL_100NS * 100ll, now);
            int w = s->probe[3] == 2 ? 160 : 640;
            int h = s->probe[3] == 2 ? 120 : 480;
            uvc_draw(s, w, h);
            s->frame_len = w * h * 2;
            s->frame_off = 0;
            s->nframes++;
        }
        s->payload_left = MIN(PAYLOAD - 2, s->frame_len - s->frame_off);
        s->header[0] = 2;
        /* EOH, frame id toggle, end of frame on the last payload */
        s->header[1] = 0x80 | (s->nframes & 1) |
                       (s->frame_off + s->payload_left == s->frame_len ? 2 : 0);
        s->header_left = 2;
    }
    if (s->header_left && room) {
        size_t n = MIN(room, s->header_left);
        usb_packet_copy(p, s->header + 2 - s->header_left, n);
        s->header_left -= n;
        room -= n;
    }
    if (room && s->payload_left) {
        size_t n = MIN(room, s->payload_left);
        usb_packet_copy(p, s->frame + s->frame_off, n);
        s->frame_off += n;
        s->payload_left -= n;
    }
}

static void uvc_control(USBDevice *dev, USBPacket *p, int request, int value,
                        int index, int length, uint8_t *data)
{
    UVCState *s = USB_UVC(dev);
    int sel = value >> 8, req = request & 0xff;

    if (request == EndpointOutRequest + USB_REQ_CLEAR_FEATURE) {
        uvc_stop(s); /* how a host ends a bulk stream */
    }
    if (usb_desc_handle_control(dev, p, request, value, index, length,
                                data) >= 0) {
        return;
    }
    if ((index & 0xff) == 1 && (sel == 1 || sel == 2)) {
        if (request == ClassInterfaceOutRequest + 1) { /* SET_CUR */
            memcpy(s->probe, data, MIN(length, sizeof(s->probe)));
            uvc_probe_fix(s);
            if (sel == 2) {
                uvc_stop(s);
            }
            return;
        }
        if ((request & 0xff00) == (ClassInterfaceRequest & 0xff00)) {
            if (req == 0x86) { /* GET_INFO */
                data[0] = 3;
                p->actual_length = 1;
            } else if (req == 0x85) { /* GET_LEN */
                stw_le_p(data, sizeof(s->probe));
                p->actual_length = 2;
            } else {
                p->actual_length = MIN(length, sizeof(s->probe));
                memcpy(data, s->probe, p->actual_length);
            }
            return;
        }
    }
    qemu_log_mask(LOG_UNIMP, "usb-uvc: stall request %04x value %04x index "
                  "%04x\n", request, value, index);
    p->status = USB_RET_STALL;
}

static void uvc_reset(USBDevice *dev)
{
    uvc_stop(USB_UVC(dev));
}

static void uvc_set_interface(USBDevice *dev, int iface, int old, int value)
{
    if (iface == 1) {
        uvc_stop(USB_UVC(dev));
    }
}

static void uvc_realize(USBDevice *dev, Error **errp)
{
    UVCState *s = USB_UVC(dev);

    for (int i = 0; i < ARRAY_SIZE(vc_descs); i++) {
        vc_descs[i].length = vc_descs[i].data[0];
    }
    for (int i = 0; i < ARRAY_SIZE(vs_descs); i++) {
        vs_descs[i].length = vs_descs[i].data[0];
    }
    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    s->ep = usb_ep_get(dev, USB_TOKEN_IN, 1);
    s->frame = g_malloc(640 * 480 * 2);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, uvc_timer, s);
    s->probe[3] = 1;
    uvc_probe_fix(s);
}

static void uvc_unrealize(USBDevice *dev)
{
    UVCState *s = USB_UVC(dev);

    timer_free(s->timer);
    g_free(s->frame);
}

static int uvc_post_load(void *opaque, int version_id)
{
    UVCState *s = opaque;

    /* the picture itself isn't sent: draw it again */
    if (s->frame_len > 640 * 480 * 2 || s->frame_off > s->frame_len ||
        s->payload_left > s->frame_len - s->frame_off || s->header_left > 2) {
        return -EINVAL;
    }
    if (s->frame_len) {
        uvc_draw(s, s->probe[3] == 2 ? 160 : 640, s->probe[3] == 2 ? 120 : 480);
    }
    return 0;
}

static const VMStateDescription vmstate_uvc = {
    .name = TYPE_USB_UVC,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = uvc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_USB_DEVICE(dev, UVCState),
        VMSTATE_TIMER_PTR(timer, UVCState),
        VMSTATE_UINT8_ARRAY(probe, UVCState, 34),
        VMSTATE_BOOL(streaming, UVCState),
        VMSTATE_UINT32(frame_len, UVCState),
        VMSTATE_UINT32(frame_off, UVCState),
        VMSTATE_UINT32(payload_left, UVCState),
        VMSTATE_UINT32(nframes, UVCState),
        VMSTATE_UINT8_ARRAY(header, UVCState, 2),
        VMSTATE_UINT8(header_left, UVCState),
        VMSTATE_INT64(next_ns, UVCState),
        VMSTATE_END_OF_LIST()
    }
};

static void uvc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->product_desc   = "QEMU USB Camera";
    uc->usb_desc       = &uvc_desc;
    uc->realize        = uvc_realize;
    uc->unrealize      = uvc_unrealize;
    uc->handle_reset   = uvc_reset;
    uc->handle_control = uvc_control;
    uc->handle_data    = uvc_data;
    uc->set_interface  = uvc_set_interface;
    dc->vmsd           = &vmstate_uvc;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo uvc_info = {
    .name          = TYPE_USB_UVC,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(UVCState),
    .class_init    = uvc_class_init,
};

static void uvc_register_types(void)
{
    type_register_static(&uvc_info);
}

type_init(uvc_register_types)
