/*
 * A phone that shares its connection over USB, for tests of a guest's drivers: -device usb-tether,mode=rndis|ncm
 * Written from [MS-RNDIS] and the USB CDC NCM 1.0 specification (behaviour only). It logs as a guest error
 * (-d guest_errors) what a real phone could not take.
 *
 * SPDX-License-Identifier: MIT
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/log.h"
#include "hw/usb/usb.h"
#include "desc.h"
#include "net/net.h"
#include "hw/core/qdev-properties.h"
#include "qom/object.h"

#define TYPE_USB_TETHER "usb-tether"
OBJECT_DECLARE_SIMPLE_TYPE(TetherState, USB_TETHER)

#define NTB_MAX 16384
#define OUT_MAX 32768
#define INQ 64
#define BAD(...) do { qemu_log_mask(LOG_GUEST_ERROR, "usb-tether: " __VA_ARGS__); \
                      qemu_log_mask(LOG_GUEST_ERROR, "\n"); } while (0)

struct TetherState {
    USBDevice dev;
    NICState *nic;
    NICConf conf;
    char *mode;
    bool ncm;
    char macstr[13];
    USBEndpoint *ep_int, *ep_in;
    /* rndis */
    uint8_t resp[8][128];
    int resp_len[8], resp_n;
    bool inited;
    uint32_t filter;
    /* ncm */
    int alt;
    uint32_t ntb_in_size;
    int notify;               /* bit 0: connection, bit 1: speed */
    uint16_t seq;
    /* frames to the host */
    uint8_t in[INQ][1600];
    int in_len[INQ], in_head, in_count;
    uint8_t ntb[NTB_MAX];
    int ntb_len, ntb_pos;
    /* what the host sends */
    uint8_t out[OUT_MAX];
    int out_len;
    uint64_t tx, rx;
};

enum { STR_MANUF = 1, STR_PRODUCT, STR_SERIAL, STR_MAC };
static const USBDescStrings tether_strings = {
    [STR_MANUF] = "QEMU", [STR_PRODUCT] = "Simulated phone", [STR_SERIAL] = "1", [STR_MAC] = "525400aabbcc",
};

static const uint8_t ncm_header[] = { 0x05, 0x24, 0x00, 0x10, 0x01 };
static const uint8_t ncm_union[] = { 0x05, 0x24, 0x06, 0x00, 0x01 };
static const uint8_t ncm_ether[] = { 0x0d, 0x24, 0x0f, STR_MAC, 0, 0, 0, 0, 0xea, 0x05, 0, 0, 0 };
static const uint8_t ncm_func[] = { 0x06, 0x24, 0x1a, 0x00, 0x01, 0x00 };

#define BULK_EPS \
    (USBDescEndpoint[]) { \
        { .bEndpointAddress = USB_DIR_IN | 0x02, .bmAttributes = USB_ENDPOINT_XFER_BULK, .wMaxPacketSize = 512 }, \
        { .bEndpointAddress = USB_DIR_OUT | 0x02, .bmAttributes = USB_ENDPOINT_XFER_BULK, .wMaxPacketSize = 512 }, \
    }
#define INT_EP \
    (USBDescEndpoint[]) { \
        { .bEndpointAddress = USB_DIR_IN | 0x01, .bmAttributes = USB_ENDPOINT_XFER_INT, .wMaxPacketSize = 16, \
          .bInterval = 8 }, \
    }

static const USBDescIface ifs_rndis[] = {
    { .bInterfaceNumber = 0, .bNumEndpoints = 1, .bInterfaceClass = 0xe0, .bInterfaceSubClass = 0x01,
      .bInterfaceProtocol = 0x03, .eps = INT_EP },
    { .bInterfaceNumber = 1, .bNumEndpoints = 2, .bInterfaceClass = 0x0a, .eps = BULK_EPS },
};
static const USBDescIface ifs_ncm[] = {
    { .bInterfaceNumber = 0, .bNumEndpoints = 1, .bInterfaceClass = 0x02, .bInterfaceSubClass = 0x0d,
      .ndesc = 4, .descs = (USBDescOther[]) {
          { .data = ncm_header }, { .data = ncm_union }, { .data = ncm_ether }, { .data = ncm_func } },
      .eps = INT_EP },
    { .bInterfaceNumber = 1, .bAlternateSetting = 0, .bNumEndpoints = 0, .bInterfaceClass = 0x0a,
      .bInterfaceProtocol = 0x01 },
    { .bInterfaceNumber = 1, .bAlternateSetting = 1, .bNumEndpoints = 2, .bInterfaceClass = 0x0a,
      .bInterfaceProtocol = 0x01, .eps = BULK_EPS },
};

#define DEVICE(cls, sub, proto, ifclass, ifsub, ifproto, IFS, NIFS) \
    (const USBDescDevice) { \
        .bcdUSB = 0x0200, .bMaxPacketSize0 = 64, .bNumConfigurations = 1, \
        .bDeviceClass = cls, .bDeviceSubClass = sub, .bDeviceProtocol = proto, \
        .confs = (USBDescConfig[]) {{ \
            .bNumInterfaces = 2, .bConfigurationValue = 1, .bmAttributes = USB_CFG_ATT_ONE, .bMaxPower = 250, \
            .nif_groups = 1, .if_groups = (USBDescIfaceAssoc[]) {{ \
                .bFirstInterface = 0, .bInterfaceCount = 2, .bFunctionClass = ifclass, \
                .bFunctionSubClass = ifsub, .bFunctionProtocol = ifproto, .nif = NIFS, .ifs = IFS }}, \
        }}, \
    }

static const USBDescDevice dev_rndis = DEVICE(0, 0, 0, 0xe0, 0x01, 0x03, ifs_rndis, 2);
static const USBDescDevice dev_ncm = DEVICE(0xef, 2, 1, 0x02, 0x0d, 0x00, ifs_ncm, 3);

static const USBDesc desc_rndis = {
    .id = { .idVendor = 0x18d1, .idProduct = 0x4ee3, .bcdDevice = 0x0440,
            .iManufacturer = STR_MANUF, .iProduct = STR_PRODUCT, .iSerialNumber = STR_SERIAL },
    .full = &dev_rndis, .high = &dev_rndis, .str = tether_strings,
};
static const USBDesc desc_ncm = {
    .id = { .idVendor = 0x18d1, .idProduct = 0x4eeb, .bcdDevice = 0x0440,
            .iManufacturer = STR_MANUF, .iProduct = STR_PRODUCT, .iSerialNumber = STR_SERIAL },
    .full = &dev_ncm, .high = &dev_ncm, .str = tether_strings,
};

static bool link_up(TetherState *s) { return !qemu_get_queue(s->nic)->link_down; }

static void respond(TetherState *s, const uint32_t *w, int words, const void *extra, int extra_len)
{
    uint8_t *r;
    int i;
    if (s->resp_n == 8) {
        BAD("responses are not collected");
        return;
    }
    r = s->resp[s->resp_n];
    for (i = 0; i < words; i++) {
        stl_le_p(r + 4 * i, w[i]);
    }
    if (extra_len) {
        memcpy(r + 4 * words, extra, extra_len);
    }
    stl_le_p(r + 4, 4 * words + extra_len);
    s->resp_len[s->resp_n++] = 4 * words + extra_len;
    usb_wakeup(s->ep_int, 0);
}

static void rndis_command(TetherState *s, const uint8_t *d, int len)
{
    uint32_t type, id, oid, v;
    uint8_t val[8];
    int n;

    if (len < 12 || ldl_le_p(d + 4) != len) {
        BAD("command of %d bytes", len);
        return;
    }
    type = ldl_le_p(d);
    id = ldl_le_p(d + 8);
    if (!s->inited && type != 2) {
        BAD("message %u before INITIALIZE", type);
    }
    switch (type) {
    case 2: {
        uint32_t w[13] = { 0x80000002, 0, id, 0, 1, 0, 1, 0, 1, 1580, 0, 0, 0 };
        if (len < 24 || ldl_le_p(d + 20) < 2048) {
            BAD("INITIALIZE");
        }
        s->inited = true;
        respond(s, w, 13, NULL, 0);
        break;
    }
    case 3:
        s->inited = false;
        break;
    case 4: {
        oid = ldl_le_p(d + 12);
        n = 4;
        switch (oid) {
        case 0x01010101:
        case 0x01010102:
            memcpy(val, s->conf.macaddr.a, 6);
            n = 6;
            break;
        case 0x00010114:
            stl_le_p(val, link_up(s) ? 0 : 1);
            break;
        case 0x00010106:
            stl_le_p(val, 1500);
            break;
        default:
            n = 0;
        }
        uint32_t w[6] = { 0x80000004, 0, id, n ? 0 : 0xc00000bb, n, n ? 16 : 0 };
        respond(s, w, 6, val, n);
        break;
    }
    case 5: {
        uint32_t w[4] = { 0x80000005, 0, id, 0 };
        uint32_t vlen = len >= 28 ? ldl_le_p(d + 16) : 0, off = len >= 28 ? ldl_le_p(d + 20) : 0;
        oid = ldl_le_p(d + 12);
        if (len < 28 || off > len - 8 || vlen > len - 8 - off) {
            BAD("SET outside its message");
            w[3] = 0xc0010015;
        } else if (oid == 0x0001010e && vlen == 4) {
            v = ldl_le_p(d + 8 + off);
            s->filter = v;
            qemu_flush_queued_packets(qemu_get_queue(s->nic));
        }
        respond(s, w, 4, NULL, 0);
        break;
    }
    case 8: {
        uint32_t w[4] = { 0x80000008, 0, id, 0 };
        respond(s, w, 4, NULL, 0);
        break;
    }
    case 0x80000008:
        break;
    default:
        BAD("unknown message 0x%x", type);
    }
}

static void tether_reset(USBDevice *dev)
{
    TetherState *s = USB_TETHER(dev);

    s->inited = false;
    s->filter = 0;
    s->resp_n = 0;
    s->alt = 0;
    s->ntb_in_size = NTB_MAX;
    s->notify = 0;
    s->in_head = s->in_count = s->ntb_len = s->ntb_pos = s->out_len = 0;
}

static void tether_set_interface(USBDevice *dev, int intf, int alt_old, int alt_new)
{
    TetherState *s = USB_TETHER(dev);

    if (intf != 1 || !s->ncm) {
        return;
    }
    s->alt = alt_new;
    s->in_head = s->in_count = s->ntb_len = s->ntb_pos = s->out_len = 0;
    if (alt_new == 1) {
        s->notify = 3;
        usb_wakeup(s->ep_int, 0);
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void tether_control(USBDevice *dev, USBPacket *p, int request, int value,
                           int index, int length, uint8_t *data)
{
    TetherState *s = USB_TETHER(dev);
    int ret = usb_desc_handle_control(dev, p, request, value, index, length, data);

    if (ret >= 0) {
        return;
    }
    if (request == (EndpointOutRequest | USB_REQ_CLEAR_FEATURE)) {
        return;
    }
    if (!s->ncm) {
        if (request == (ClassInterfaceOutRequest | 0x00) && index == 0) {
            rndis_command(s, data, length);
            return;
        }
        if (request == (ClassInterfaceRequest | 0x01) && index == 0) {
            if (!s->resp_n) {
                data[0] = 0;
                p->actual_length = 1;
                return;
            }
            p->actual_length = MIN(length, s->resp_len[0]);
            memcpy(data, s->resp[0], p->actual_length);
            s->resp_n--;
            memmove(s->resp[0], s->resp[1], sizeof(s->resp[0]) * s->resp_n);
            memmove(&s->resp_len[0], &s->resp_len[1], sizeof(int) * s->resp_n);
            return;
        }
    } else {
        switch (request) {
        case ClassInterfaceRequest | 0x80: {                /* GET_NTB_PARAMETERS */
            uint8_t b[28] = { 28, 0, 1, 0 };
            stl_le_p(b + 4, NTB_MAX);
            stw_le_p(b + 8, 4);
            stw_le_p(b + 12, 4);
            stl_le_p(b + 16, NTB_MAX);
            stw_le_p(b + 20, 4);
            stw_le_p(b + 24, 4);
            p->actual_length = MIN(length, 28);
            memcpy(data, b, p->actual_length);
            return;
        }
        case ClassInterfaceRequest | 0x85:                  /* GET_NTB_INPUT_SIZE */
            stl_le_p(data, s->ntb_in_size);
            p->actual_length = 4;
            return;
        case ClassInterfaceOutRequest | 0x86:               /* SET_NTB_INPUT_SIZE */
            if (length >= 4 && ldl_le_p(data) >= 2048 && ldl_le_p(data) <= NTB_MAX) {
                s->ntb_in_size = ldl_le_p(data);
                return;
            }
            BAD("SET_NTB_INPUT_SIZE");
            break;
        case ClassInterfaceOutRequest | 0x43:               /* SET_ETHERNET_PACKET_FILTER */
            return;
        case ClassInterfaceOutRequest | 0x40:
        case ClassInterfaceOutRequest | 0x84:
        case ClassInterfaceOutRequest | 0x88:
        case ClassInterfaceOutRequest | 0x8a:
            return;
        case ClassInterfaceRequest | 0x87:
            stw_le_p(data, 1514);
            p->actual_length = 2;
            return;
        }
    }
    p->status = USB_RET_STALL;
}

static void to_network(TetherState *s, const uint8_t *f, int len)
{
    if (len < 14 || len > 1514 + 4) {
        BAD("frame of %d bytes", len);
        return;
    }
    s->tx++;
    qemu_send_packet(qemu_get_queue(s->nic), f, len);
}

/* one transfer from the host is complete */
static void from_host(TetherState *s)
{
    const uint8_t *d = s->out;
    int len = s->out_len;

    if (!s->ncm) {
        if (!s->inited) {
            BAD("data before INITIALIZE");
        } else if (len < 44 || ldl_le_p(d) != 1 || ldl_le_p(d + 4) > len || ldl_le_p(d + 4) < 44) {
            BAD("packet message, %d bytes", len);
        } else {
            uint32_t mlen = ldl_le_p(d + 4), off = ldl_le_p(d + 8), dlen = ldl_le_p(d + 12);
            if (off > mlen - 8 || dlen > mlen - 8 - off) {
                BAD("data outside its message");
            } else {
                to_network(s, d + 8 + off, dlen);
            }
        }
        return;
    }
    if (len < 12 || memcmp(d, "NCMH", 4) || lduw_le_p(d + 4) != 12 || lduw_le_p(d + 8) > len) {
        BAD("NTB header, %d bytes", len);
        return;
    }
    int ndp = lduw_le_p(d + 10), seen = 0;
    while (ndp && seen++ < 8) {
        if (ndp < 12 || (ndp & 3) || ndp + 8 > len || (memcmp(d + ndp, "NCM0", 4) && memcmp(d + ndp, "NCM1", 4)) ||
            ndp + lduw_le_p(d + ndp + 4) > len) {
            BAD("NDP at %d of %d", ndp, len);
            return;
        }
        for (int e = ndp + 8; e + 4 <= ndp + lduw_le_p(d + ndp + 4); e += 4) {
            int idx = lduw_le_p(d + e), n = lduw_le_p(d + e + 2);
            if (!idx || !n) {
                break;
            }
            if (idx + n > len) {
                BAD("datagram outside the block");
                return;
            }
            to_network(s, d + idx, n - (d[ndp + 3] == '1' ? 4 : 0));
        }
        ndp = lduw_le_p(d + ndp + 6);
    }
}

/* the next transfer to the host, from the queued frames; false when there is nothing */
static bool fill_ntb(TetherState *s)
{
    if (!s->in_count) {
        return false;
    }
    if (!s->ncm) {
        int n = s->in_len[s->in_head];
        memset(s->ntb, 0, 44);
        stl_le_p(s->ntb, 1);
        stl_le_p(s->ntb + 4, 44 + n);
        stl_le_p(s->ntb + 8, 36);
        stl_le_p(s->ntb + 12, n);
        memcpy(s->ntb + 44, s->in[s->in_head], n);
        s->ntb_len = 44 + n;
        s->in_head = (s->in_head + 1) % INQ;
        s->in_count--;
    } else {
        int pos = 12 + 8 + 4 * 17, idx[16], len[16], k = 0;
        memset(s->ntb, 0, pos);
        while (s->in_count && k < 16) {
            int n = s->in_len[s->in_head];
            pos = QEMU_ALIGN_UP(pos, 4);
            if (pos + n > s->ntb_in_size) {
                break;
            }
            memcpy(s->ntb + pos, s->in[s->in_head], n);
            idx[k] = pos;
            len[k++] = n;
            pos += n;
            s->in_head = (s->in_head + 1) % INQ;
            s->in_count--;
        }
        memcpy(s->ntb, "NCMH", 4);
        stw_le_p(s->ntb + 4, 12);
        stw_le_p(s->ntb + 6, s->seq++);
        stw_le_p(s->ntb + 8, pos);
        stw_le_p(s->ntb + 10, 12);
        memcpy(s->ntb + 12, "NCM0", 4);
        stw_le_p(s->ntb + 16, 8 + 4 * (k + 1));
        for (int i = 0; i < k; i++) {
            stw_le_p(s->ntb + 20 + 4 * i, idx[i]);
            stw_le_p(s->ntb + 22 + 4 * i, len[i]);
        }
        s->ntb_len = pos;
    }
    if (s->ntb_len % 512 == 0) {
        s->ntb[s->ntb_len++] = 0;
    }
    s->ntb_pos = 0;
    qemu_flush_queued_packets(qemu_get_queue(s->nic));
    return true;
}

static void tether_data(USBDevice *dev, USBPacket *p)
{
    TetherState *s = USB_TETHER(dev);

    if (p->pid == USB_TOKEN_IN && p->ep->nr == 1) {
        uint8_t n[16] = { 0xa1 };
        int len = 8;
        if (!s->ncm) {
            if (!s->resp_n) {
                p->status = USB_RET_NAK;
                return;
            }
            memset(n, 0, 8);
            n[0] = 1;                                   /* RESPONSE_AVAILABLE */
        } else if (s->notify & 2) {
            s->notify &= ~2;
            n[1] = 0x2a;
            stw_le_p(n + 6, 8);
            stl_le_p(n + 8, 480000000);
            stl_le_p(n + 12, 480000000);
            len = 16;
        } else if (s->notify & 1) {
            s->notify &= ~1;
            stw_le_p(n + 2, link_up(s));
        } else {
            p->status = USB_RET_NAK;
            return;
        }
        usb_packet_copy(p, n, MIN(len, p->iov.size));
    } else if (p->pid == USB_TOKEN_IN && p->ep->nr == 2) {
        if (s->ncm && s->alt != 1) {
            p->status = USB_RET_STALL;
            return;
        }
        if (!s->ntb_len && !fill_ntb(s)) {
            p->status = USB_RET_NAK;
            return;
        }
        int n = MIN(s->ntb_len - s->ntb_pos, (int)p->iov.size);
        usb_packet_copy(p, s->ntb + s->ntb_pos, n);
        s->ntb_pos += n;
        if (s->ntb_pos == s->ntb_len) {
            s->ntb_len = s->ntb_pos = 0;
            s->rx++;
        }
    } else if (p->pid == USB_TOKEN_OUT && p->ep->nr == 2) {
        int n = p->iov.size;
        if (s->out_len + n > OUT_MAX) {
            BAD("transfer longer than %d", OUT_MAX);
            s->out_len = 0;
            p->status = USB_RET_STALL;
            return;
        }
        usb_packet_copy(p, s->out + s->out_len, n);
        s->out_len += n;
        /* a short packet ends a transfer; NCM may also end one at the block length it announced */
        bool done = n % 512 != 0 || n == 0;
        if (!done && s->ncm && s->out_len >= 12 && lduw_le_p(s->out + 8) == s->out_len && s->out_len == NTB_MAX) {
            done = true;
        }
        if (done) {
            if (s->out_len) {
                from_host(s);
            }
            s->out_len = 0;
        }
    } else {
        p->status = USB_RET_STALL;
    }
}

static bool tether_open_for_rx(TetherState *s)
{
    if (!s->dev.attached) {
        return false;
    }
    return s->ncm ? s->alt == 1 : (s->inited && s->filter);
}

static bool tether_can_receive(NetClientState *nc)
{
    TetherState *s = qemu_get_nic_opaque(nc);

    return !tether_open_for_rx(s) || s->in_count < INQ;
}

static ssize_t tether_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    TetherState *s = qemu_get_nic_opaque(nc);
    int i;

    if (!tether_open_for_rx(s) || size > 1518) {
        return size;
    }
    if (s->in_count == INQ) {
        return 0;
    }
    i = (s->in_head + s->in_count++) % INQ;
    memcpy(s->in[i], buf, size);
    s->in_len[i] = size;
    usb_wakeup(s->ep_in, 0);
    return size;
}

static void tether_link(NetClientState *nc)
{
    TetherState *s = qemu_get_nic_opaque(nc);

    if (s->ncm) {
        s->notify |= 1;
        usb_wakeup(s->ep_int, 0);
    }
}

static NetClientInfo net_tether_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = tether_can_receive,
    .receive = tether_receive,
    .link_status_changed = tether_link,
};

static void tether_realize(USBDevice *dev, Error **errp)
{
    TetherState *s = USB_TETHER(dev);

    s->ncm = s->mode && !strcmp(s->mode, "ncm");
    if (s->mode && !s->ncm && strcmp(s->mode, "rndis")) {
        error_setg(errp, "mode is rndis or ncm");
        return;
    }
    dev->usb_desc = s->ncm ? &desc_ncm : &desc_rndis;
    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    /* the host's end of the cable gets another address than the one the phone itself uses */
    snprintf(s->macstr, sizeof(s->macstr), "%02x%02x%02x%02x%02x%02x", s->conf.macaddr.a[0], s->conf.macaddr.a[1],
             s->conf.macaddr.a[2], s->conf.macaddr.a[3], s->conf.macaddr.a[4], s->conf.macaddr.a[5]);
    usb_desc_set_string(dev, STR_MAC, s->macstr);
    s->nic = qemu_new_nic(&net_tether_info, &s->conf, TYPE_USB_TETHER, dev->qdev.id, &dev->qdev.mem_reentrancy_guard, s);
    s->ep_int = usb_ep_get(dev, USB_TOKEN_IN, 1);
    s->ep_in = usb_ep_get(dev, USB_TOKEN_IN, 2);
    s->ntb_in_size = NTB_MAX;
}

static void tether_unrealize(USBDevice *dev)
{
    TetherState *s = USB_TETHER(dev);

    qemu_del_nic(s->nic);
}

static const Property tether_properties[] = {
    DEFINE_NIC_PROPERTIES(TetherState, conf),
    DEFINE_PROP_STRING("mode", TetherState, mode),
};

static void tether_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->realize = tether_realize;
    uc->product_desc = "Simulated phone (USB tethering)";
    uc->handle_reset = tether_reset;
    uc->handle_control = tether_control;
    uc->handle_data = tether_data;
    uc->set_interface = tether_set_interface;
    uc->unrealize = tether_unrealize;
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
    device_class_set_props(dc, tether_properties);
}

static const TypeInfo tether_info = {
    .name = TYPE_USB_TETHER,
    .parent = TYPE_USB_DEVICE,
    .instance_size = sizeof(TetherState),
    .class_init = tether_class_init,
};

static void tether_register_types(void)
{
    type_register_static(&tether_info);
}

type_init(tether_register_types)
