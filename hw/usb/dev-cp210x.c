/*
 * Silicon Labs CP210x USB to UART bridge emulation
 *
 * The CP2101/2/3/4 (10c4:ea60, one UART) and the CP2105 (10c4:ea70, two
 * UARTs), with the vendor requests of Silicon Labs' AN571 that host drivers
 * use. The structure follows the FTDI model in dev-serial.c.
 *
 * Copyright (c) 2026 Anthem contributors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/module.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/usb/usb.h"
#include "migration/vmstate.h"
#include "desc.h"
#include "chardev/char-serial.h"
#include "chardev/char-fe.h"
#include "qom/object.h"
#include "trace.h"

#define CP210X_MAX_PORTS        2
#define CP210X_PACKET_SIZE      64
/* The CP2102's receive buffer; it bounds what the guest can find queued. */
#define CP210X_RECV_BUF         576

/* Requests (bRequest); wIndex is the interface, that is the UART */
#define CP210X_IFC_ENABLE       0x00
#define CP210X_SET_BAUDDIV      0x01
#define CP210X_GET_BAUDDIV      0x02
#define CP210X_SET_LINE_CTL     0x03
#define CP210X_GET_LINE_CTL     0x04
#define CP210X_SET_BREAK        0x05
#define CP210X_IMM_CHAR         0x06
#define CP210X_SET_MHS          0x07
#define CP210X_GET_MDMSTS       0x08
#define CP210X_SET_XON          0x09
#define CP210X_SET_XOFF         0x0a
#define CP210X_SET_EVENTMASK    0x0b
#define CP210X_GET_EVENTMASK    0x0c
#define CP210X_SET_CHAR         0x0d
#define CP210X_GET_CHARS        0x0e
#define CP210X_GET_PROPS        0x0f
#define CP210X_GET_COMM_STATUS  0x10
#define CP210X_PURGE            0x12
#define CP210X_SET_FLOW         0x13
#define CP210X_GET_FLOW         0x14
#define CP210X_EMBED_EVENTS     0x15
#define CP210X_SET_CHARS        0x19
#define CP210X_GET_BAUDRATE     0x1d
#define CP210X_SET_BAUDRATE     0x1e
#define CP210X_VENDOR_SPECIFIC  0xff

/* VENDOR_SPECIFIC wValues */
#define CP210X_GET_FW_VER       0x000e
#define CP210X_GET_PARTNUM      0x370b
#define CP210X_GET_PORTCONFIG   0x370c
#define CP210X_GET_DEVICEMODE   0x3711

#define CP210X_PARTNUM_CP2101   0x01
#define CP210X_PARTNUM_CP2104   0x04
#define CP210X_PARTNUM_CP2105   0x05

/* SET_BAUDDIV: baud = BAUD_RATE_GEN_FREQ / divisor */
#define CP210X_BAUD_RATE_GEN_FREQ 3686400

/* SET_LINE_CTL */
#define CP210X_LINE_STOP(v)     ((v) & 0x000f)
#define CP210X_LINE_PARITY(v)   (((v) >> 4) & 0x000f)
#define CP210X_LINE_DATA(v)     (((v) >> 8) & 0x00ff)

/* SET_MHS and GET_MDMSTS */
#define CP210X_CONTROL_DTR      0x0001
#define CP210X_CONTROL_RTS      0x0002
#define CP210X_CONTROL_CTS      0x0010
#define CP210X_CONTROL_DSR      0x0020
#define CP210X_CONTROL_RING     0x0040
#define CP210X_CONTROL_DCD      0x0080
#define CP210X_CONTROL_WRITE_DTR 0x0100
#define CP210X_CONTROL_WRITE_RTS 0x0200

/* SET_FLOW: ulControlHandshake and ulFlowReplace */
#define CP210X_FLOW_DTR_MASK    0x00000003
#define CP210X_FLOW_DTR_ACTIVE  0x00000001
#define CP210X_FLOW_RTS_MASK    0x000000c0
#define CP210X_FLOW_RTS_ACTIVE  0x00000040
#define CP210X_FLOW_RTS_FLOW    0x00000080

/* PURGE: bits 0 and 2 clear the transmit queue, 1 and 3 the receive queue */
#define CP210X_PURGE_RX         0x000a

/* GET_COMM_STATUS ulErrors */
#define CP210X_ERROR_BREAK      0x00000001

/* EMBED_EVENTS: <esc> 0 is a data byte equal to <esc>, <esc> 1 lsr data */
#define CP210X_EVENT_ESCAPE     0x00
#define CP210X_EVENT_LSR_DATA   0x01
#define CP210X_LSR_BREAK        0x10

#define CP210X_COMM_STATUS_LEN  19
#define CP210X_PROPS_LEN        90
#define CP210X_FLOW_LEN         16
#define CP210X_CHARS_LEN        6

typedef struct USBCP210xState USBCP210xState;

typedef struct CP210xPort {
    USBCP210xState *s;
    unsigned int index;
    CharFrontend cs;
    USBEndpoint *bulk_in;

    uint8_t recv_buf[CP210X_RECV_BUF];
    uint32_t recv_ptr;
    uint32_t recv_used;

    bool enabled;
    uint32_t baud;
    uint16_t line_ctl;
    uint8_t mhs;            /* DTR and RTS as the guest last set them */
    uint16_t event_mask;
    uint8_t chars[CP210X_CHARS_LEN];
    uint8_t flow[CP210X_FLOW_LEN];
    uint8_t embed_esc;      /* 0: event insertion off */
    uint32_t errors;
    uint32_t pending_breaks;
    QEMUSerialSetParams params;
} CP210xPort;

struct USBCP210xState {
    USBDevice dev;
    unsigned int nports;
    uint8_t partnum;
    bool always_plugged;
    CP210xPort port[CP210X_MAX_PORTS];
};

typedef struct USBCP210xClass {
    USBDeviceClass parent_class;
    unsigned int nports;
} USBCP210xClass;

/* the abstract parent of usb-cp210x and usb-cp2105 */
#define TYPE_USB_CP210X "usb-cp210x-base"
OBJECT_DECLARE_TYPE(USBCP210xState, USBCP210xClass, USB_CP210X)

enum {
    STR_MANUFACTURER = 1,
    STR_PRODUCT,
    STR_PRODUCT_DUAL,
    STR_SERIALNUMBER,
    STR_IFACE_ENHANCED,
    STR_IFACE_STANDARD,
};

static const USBDescStrings desc_strings = {
    [STR_MANUFACTURER]   = "QEMU",
    [STR_PRODUCT]        = "QEMU CP210x USB to UART Bridge",
    [STR_PRODUCT_DUAL]   = "QEMU CP2105 Dual USB to UART Bridge",
    [STR_SERIALNUMBER]   = "1",
    [STR_IFACE_ENHANCED] = "Enhanced Com Port",
    [STR_IFACE_STANDARD] = "Standard Com Port",
};

#define CP210X_BULK_EPS(n) (USBDescEndpoint[]) {                        \
        {                                                               \
            .bEndpointAddress      = USB_DIR_IN | (n),                  \
            .bmAttributes          = USB_ENDPOINT_XFER_BULK,            \
            .wMaxPacketSize        = CP210X_PACKET_SIZE,                \
        }, {                                                            \
            .bEndpointAddress      = USB_DIR_OUT | (n),                 \
            .bmAttributes          = USB_ENDPOINT_XFER_BULK,            \
            .wMaxPacketSize        = CP210X_PACKET_SIZE,                \
        },                                                              \
    }

static const USBDescIface desc_iface_single = {
    .bInterfaceNumber              = 0,
    .bNumEndpoints                 = 2,
    .bInterfaceClass               = USB_CLASS_VENDOR_SPEC,
    .eps                           = CP210X_BULK_EPS(1),
};

static const USBDescIface desc_ifaces_dual[CP210X_MAX_PORTS] = {
    {
        .bInterfaceNumber          = 0,
        .bNumEndpoints             = 2,
        .bInterfaceClass           = USB_CLASS_VENDOR_SPEC,
        .iInterface                = STR_IFACE_ENHANCED,
        .eps                       = CP210X_BULK_EPS(1),
    }, {
        .bInterfaceNumber          = 1,
        .bNumEndpoints             = 2,
        .bInterfaceClass           = USB_CLASS_VENDOR_SPEC,
        .iInterface                = STR_IFACE_STANDARD,
        .eps                       = CP210X_BULK_EPS(2),
    },
};

static const USBDescDevice desc_device = {
    .bcdUSB                        = 0x0200,
    .bMaxPacketSize0               = 64,
    .bNumConfigurations            = 1,
    .confs = (USBDescConfig[]) {
        {
            .bNumInterfaces        = 1,
            .bConfigurationValue   = 1,
            .bmAttributes          = USB_CFG_ATT_ONE,
            .bMaxPower             = 50,
            .nif = 1,
            .ifs = &desc_iface_single,
        },
    },
};

static const USBDescDevice desc_device_dual = {
    .bcdUSB                        = 0x0200,
    .bMaxPacketSize0               = 64,
    .bNumConfigurations            = 1,
    .confs = (USBDescConfig[]) {
        {
            .bNumInterfaces        = 2,
            .bConfigurationValue   = 1,
            .bmAttributes          = USB_CFG_ATT_ONE,
            .bMaxPower             = 50,
            .nif = 2,
            .ifs = desc_ifaces_dual,
        },
    },
};

static const USBDesc desc_cp210x = {
    .id = {
        .idVendor          = 0x10c4,
        .idProduct         = 0xea60,
        .bcdDevice         = 0x0100,
        .iManufacturer     = STR_MANUFACTURER,
        .iProduct          = STR_PRODUCT,
        .iSerialNumber     = STR_SERIALNUMBER,
    },
    .full = &desc_device,
    .str  = desc_strings,
};

static const USBDesc desc_cp2105 = {
    .id = {
        .idVendor          = 0x10c4,
        .idProduct         = 0xea70,
        .bcdDevice         = 0x0100,
        .iManufacturer     = STR_MANUFACTURER,
        .iProduct          = STR_PRODUCT_DUAL,
        .iSerialNumber     = STR_SERIALNUMBER,
    },
    .full = &desc_device_dual,
    .str  = desc_strings,
};

static uint32_t cp210x_max_baud(CP210xPort *port)
{
    switch (port->s->partnum) {
    case CP210X_PARTNUM_CP2101:
        return 921600;
    case CP210X_PARTNUM_CP2104:
        return 2000000;
    case CP210X_PARTNUM_CP2105:
        /* the enhanced UART, then the standard one */
        return port->index == 0 ? 2000000 : 921600;
    default:
        return 1000000;
    }
}

static void cp210x_apply_params(CP210xPort *port)
{
    USBCP210xState *s = port->s;
    uint16_t v = port->line_ctl;
    static const char parity[] = { 'N', 'O', 'E', 'M', 'S' };

    port->params.speed = port->baud;
    port->params.data_bits = CP210X_LINE_DATA(v);
    /* A host UART has no mark or space parity: those go out as none. */
    port->params.parity = CP210X_LINE_PARITY(v) == 1 ? 'O' :
                          CP210X_LINE_PARITY(v) == 2 ? 'E' : 'N';
    /* 1.5 stop bits is what a UART sends for "2" with 5 data bits. */
    port->params.stop_bits = CP210X_LINE_STOP(v) ? 2 : 1;

    trace_usb_cp210x_line(s->dev.addr, port->index, port->baud,
                          CP210X_LINE_DATA(v), parity[CP210X_LINE_PARITY(v)],
                          CP210X_LINE_STOP(v) == 0 ? "1" :
                          CP210X_LINE_STOP(v) == 1 ? "1.5" : "2");
    if (qemu_chr_fe_backend_connected(&port->cs)) {
        qemu_chr_fe_ioctl(&port->cs, CHR_IOCTL_SERIAL_SET_PARAMS,
                          &port->params);
    }
}

static void cp210x_set_modem_lines(CP210xPort *port, uint8_t mhs)
{
    int flags = 0;

    port->mhs = mhs & (CP210X_CONTROL_DTR | CP210X_CONTROL_RTS);
    trace_usb_cp210x_modem_out(port->s->dev.addr, port->index,
                               !!(port->mhs & CP210X_CONTROL_DTR),
                               !!(port->mhs & CP210X_CONTROL_RTS));
    if (!qemu_chr_fe_backend_connected(&port->cs) ||
        qemu_chr_fe_ioctl(&port->cs, CHR_IOCTL_SERIAL_GET_TIOCM,
                          &flags) == -ENOTSUP) {
        return;
    }
    flags &= ~(CHR_TIOCM_DTR | CHR_TIOCM_RTS);
    if (port->mhs & CP210X_CONTROL_DTR) {
        flags |= CHR_TIOCM_DTR;
    }
    if (port->mhs & CP210X_CONTROL_RTS) {
        flags |= CHR_TIOCM_RTS;
    }
    qemu_chr_fe_ioctl(&port->cs, CHR_IOCTL_SERIAL_SET_TIOCM, &flags);
}

static uint8_t cp210x_modem_status(CP210xPort *port)
{
    uint8_t status = port->mhs;
    int flags;

    /* A backend without modem lines looks like a cable with them tied up. */
    if (!qemu_chr_fe_backend_connected(&port->cs) ||
        qemu_chr_fe_ioctl(&port->cs, CHR_IOCTL_SERIAL_GET_TIOCM,
                          &flags) == -ENOTSUP) {
        return status | CP210X_CONTROL_CTS | CP210X_CONTROL_DSR |
               CP210X_CONTROL_DCD;
    }
    if (flags & CHR_TIOCM_CTS) {
        status |= CP210X_CONTROL_CTS;
    }
    if (flags & CHR_TIOCM_DSR) {
        status |= CP210X_CONTROL_DSR;
    }
    if (flags & CHR_TIOCM_RI) {
        status |= CP210X_CONTROL_RING;
    }
    if (flags & CHR_TIOCM_CAR) {
        status |= CP210X_CONTROL_DCD;
    }
    return status;
}

static void cp210x_purge_rx(CP210xPort *port)
{
    port->recv_ptr = 0;
    port->recv_used = 0;
    if (qemu_chr_fe_backend_connected(&port->cs)) {
        qemu_chr_fe_accept_input(&port->cs);
    }
}

static void cp210x_port_reset(CP210xPort *port)
{
    port->enabled = false;
    port->baud = 9600;
    port->line_ctl = 0x0800;        /* 8N1 */
    port->mhs = 0;
    port->event_mask = 0;
    memset(port->chars, 0, sizeof(port->chars));
    port->chars[4] = 0x11;          /* XON */
    port->chars[5] = 0x13;          /* XOFF */
    memset(port->flow, 0, sizeof(port->flow));
    stl_le_p(port->flow, CP210X_FLOW_DTR_ACTIVE);
    stl_le_p(port->flow + 4, CP210X_FLOW_RTS_ACTIVE);
    port->embed_esc = 0;
    port->errors = 0;
    port->pending_breaks = 0;
    port->recv_ptr = 0;
    port->recv_used = 0;
}

static void usb_cp210x_handle_reset(USBDevice *dev)
{
    USBCP210xState *s = USB_CP210X(dev);
    unsigned int i;

    trace_usb_cp210x_reset(s->dev.addr);
    for (i = 0; i < s->nports; i++) {
        cp210x_port_reset(&s->port[i]);
    }
}

static uint32_t cp210x_recv_room(CP210xPort *port)
{
    return CP210X_RECV_BUF - port->recv_used;
}

static void cp210x_recv_put(CP210xPort *port, uint8_t byte)
{
    port->recv_buf[(port->recv_ptr + port->recv_used) % CP210X_RECV_BUF] =
        byte;
    port->recv_used++;
}

/* With event insertion on, a break is <esc> 1 <lsr> <data> in the stream. */
static void cp210x_flush_breaks(CP210xPort *port)
{
    while (port->pending_breaks && port->embed_esc &&
           cp210x_recv_room(port) >= 4) {
        cp210x_recv_put(port, port->embed_esc);
        cp210x_recv_put(port, CP210X_EVENT_LSR_DATA);
        cp210x_recv_put(port, CP210X_LSR_BREAK);
        cp210x_recv_put(port, 0);
        port->pending_breaks--;
    }
    if (!port->embed_esc) {
        port->pending_breaks = 0;
    }
}

static void cp210x_get_props(CP210xPort *port, uint8_t *buf)
{
    /* AN571's communication properties, laid out like Win32's COMMPROP */
    static const char name[] = "SILABS USB V1.0";
    unsigned int i;

    memset(buf, 0, CP210X_PROPS_LEN);
    stw_le_p(buf + 0, CP210X_PROPS_LEN);    /* wLength */
    stw_le_p(buf + 2, 0x0100);              /* bcdVersion */
    stl_le_p(buf + 4, 1);                   /* ulServiceMask */
    stl_le_p(buf + 12, 640);                /* ulMaxTxQueue */
    stl_le_p(buf + 16, CP210X_RECV_BUF);    /* ulMaxRxQueue */
    stl_le_p(buf + 20, cp210x_max_baud(port)); /* ulMaxBaud */
    stl_le_p(buf + 24, 1);                  /* ulProvSubType: RS-232 */
    stl_le_p(buf + 28, 0x13f);              /* ulProvCapabilities */
    stl_le_p(buf + 32, 0x7f);               /* ulSettableParams */
    stl_le_p(buf + 36, 0x1006ffff);         /* ulSettableBaud */
    stw_le_p(buf + 40, 0x000f);             /* wSettableData: 5 to 8 */
    stw_le_p(buf + 42, 0x1f07);             /* wSettableStopParity */
    stl_le_p(buf + 44, 640);                /* ulCurrentTxQueue */
    stl_le_p(buf + 48, CP210X_RECV_BUF);    /* ulCurrentRxQueue */
    for (i = 0; i < sizeof(name) - 1; i++) {
        stw_le_p(buf + 60 + 2 * i, name[i]); /* uniProvName */
    }
}

/*
 * Returns the reply length of a vendor IN request, or -1 to stall. The
 * chip answers only the requests a part of its kind has.
 */
static int cp210x_vendor_in(USBCP210xState *s, CP210xPort *port, int value,
                            uint8_t *buf)
{
    switch (value) {
    case CP210X_GET_PARTNUM:
        /*
         * Two bytes for a two-byte read: Linux takes a one-byte answer
         * for a clone without event insertion.
         */
        buf[0] = s->partnum;
        buf[1] = 0;
        return 2;
    case CP210X_GET_FW_VER:
        if (s->partnum != CP210X_PARTNUM_CP2105) {
            return -1;
        }
        buf[0] = 1;
        buf[1] = 0;
        buf[2] = 0;
        return 3;
    case CP210X_GET_DEVICEMODE:
        if (s->partnum != CP210X_PARTNUM_CP2105) {
            return -1;
        }
        /* both UARTs in modem mode: no GPIOs */
        buf[0] = 0;
        buf[1] = 0;
        return 2;
    case CP210X_GET_PORTCONFIG:
        if (s->partnum == CP210X_PARTNUM_CP2104) {
            memset(buf, 0, 13);
            return 13;
        }
        if (s->partnum == CP210X_PARTNUM_CP2105) {
            memset(buf, 0, 15);
            return 15;
        }
        return -1;
    default:
        return -1;
    }
}

static void usb_cp210x_handle_control(USBDevice *dev, USBPacket *p,
                                      int request, int value, int index,
                                      int length, uint8_t *data)
{
    USBCP210xState *s = USB_CP210X(dev);
    CP210xPort *port;
    int type = request >> 8;
    int ret;

    ret = usb_desc_handle_control(dev, p, request, value, index, length,
                                  data);
    if (ret >= 0) {
        return;
    }

    if (request == (EndpointOutRequest | USB_REQ_CLEAR_FEATURE)) {
        return;
    }

    /* Drivers address the UART as an interface, some as the device. */
    if ((type & USB_TYPE_MASK) != USB_TYPE_VENDOR ||
        ((type & USB_RECIP_MASK) != USB_RECIP_INTERFACE &&
         (type & USB_RECIP_MASK) != USB_RECIP_DEVICE) ||
        (index & 0xff) >= s->nports) {
        goto stall;
    }
    port = &s->port[index & 0xff];
    trace_usb_cp210x_control(s->dev.addr, port->index, request, value,
                             index, length);

    if (type & USB_DIR_IN) {
        uint8_t buf[CP210X_PROPS_LEN];
        int len;

        switch (request & 0xff) {
        case CP210X_GET_BAUDDIV:
            stw_le_p(buf, CP210X_BAUD_RATE_GEN_FREQ / MAX(port->baud, 1));
            len = 2;
            break;
        case CP210X_GET_LINE_CTL:
            stw_le_p(buf, port->line_ctl);
            len = 2;
            break;
        case CP210X_GET_MDMSTS:
            buf[0] = cp210x_modem_status(port);
            trace_usb_cp210x_modem_in(s->dev.addr, port->index, buf[0]);
            len = 1;
            break;
        case CP210X_GET_EVENTMASK:
            stw_le_p(buf, port->event_mask);
            len = 2;
            break;
        case CP210X_GET_CHARS:
            memcpy(buf, port->chars, CP210X_CHARS_LEN);
            len = CP210X_CHARS_LEN;
            break;
        case CP210X_GET_PROPS:
            cp210x_get_props(port, buf);
            len = CP210X_PROPS_LEN;
            break;
        case CP210X_GET_COMM_STATUS:
            memset(buf, 0, CP210X_COMM_STATUS_LEN);
            stl_le_p(buf + 0, port->errors);
            stl_le_p(buf + 8, port->recv_used);
            /* Writes go to the backend at once: the out queue is empty. */
            trace_usb_cp210x_comm_status(s->dev.addr, port->index,
                                         port->errors, port->recv_used, 0);
            port->errors = 0;
            len = CP210X_COMM_STATUS_LEN;
            break;
        case CP210X_GET_FLOW:
            memcpy(buf, port->flow, CP210X_FLOW_LEN);
            len = CP210X_FLOW_LEN;
            break;
        case CP210X_GET_BAUDRATE:
            stl_le_p(buf, port->baud);
            len = 4;
            break;
        case CP210X_VENDOR_SPECIFIC:
            len = cp210x_vendor_in(s, port, value, buf);
            trace_usb_cp210x_vendor(s->dev.addr, port->index, value, len);
            if (len < 0) {
                goto stall;
            }
            break;
        default:
            goto stall;
        }
        len = MIN(len, length);
        memcpy(data, buf, len);
        p->actual_length = len;
        return;
    }

    switch (request & 0xff) {
    case CP210X_IFC_ENABLE:
        port->enabled = value & 1;
        trace_usb_cp210x_ifc_enable(s->dev.addr, port->index, port->enabled);
        if (!port->enabled) {
            port->embed_esc = 0;
            port->pending_breaks = 0;
        } else if (qemu_chr_fe_backend_connected(&port->cs)) {
            qemu_chr_fe_accept_input(&port->cs);
        }
        break;
    case CP210X_SET_BAUDDIV:
        if (value == 0) {
            goto stall;
        }
        port->baud = CP210X_BAUD_RATE_GEN_FREQ / value;
        cp210x_apply_params(port);
        break;
    case CP210X_SET_BAUDRATE: {
        uint32_t baud;

        if (length < 4) {
            goto stall;
        }
        baud = ldl_le_p(data);
        if (baud == 0) {
            goto stall;
        }
        /* The chip takes it, but the rate it then runs at is undefined. */
        if (baud > cp210x_max_baud(port)) {
            trace_usb_cp210x_bad_value(s->dev.addr, port->index,
                                       "baud rate", baud);
        }
        port->baud = baud;
        cp210x_apply_params(port);
        break;
    }
    case CP210X_SET_LINE_CTL:
        if (CP210X_LINE_STOP(value) > 2 || CP210X_LINE_PARITY(value) > 4 ||
            CP210X_LINE_DATA(value) < 5 || CP210X_LINE_DATA(value) > 8) {
            trace_usb_cp210x_bad_value(s->dev.addr, port->index,
                                       "line control", value);
            goto stall;
        }
        port->line_ctl = value;
        cp210x_apply_params(port);
        break;
    case CP210X_SET_BREAK: {
        int on = value & 1;

        trace_usb_cp210x_set_break(s->dev.addr, port->index, on);
        if (qemu_chr_fe_backend_connected(&port->cs)) {
            qemu_chr_fe_ioctl(&port->cs, CHR_IOCTL_SERIAL_SET_BREAK, &on);
        }
        break;
    }
    case CP210X_IMM_CHAR: {
        uint8_t ch = value;

        trace_usb_cp210x_imm_char(s->dev.addr, port->index, ch);
        if (port->enabled && qemu_chr_fe_backend_connected(&port->cs)) {
            qemu_chr_fe_write_all(&port->cs, &ch, 1);
        }
        break;
    }
    case CP210X_SET_MHS: {
        uint8_t mhs = port->mhs;

        if (value & CP210X_CONTROL_WRITE_DTR) {
            mhs = (mhs & ~CP210X_CONTROL_DTR) | (value & CP210X_CONTROL_DTR);
        }
        if (value & CP210X_CONTROL_WRITE_RTS) {
            mhs = (mhs & ~CP210X_CONTROL_RTS) | (value & CP210X_CONTROL_RTS);
        }
        trace_usb_cp210x_set_mhs(s->dev.addr, port->index, value);
        cp210x_set_modem_lines(port, mhs);
        break;
    }
    case CP210X_SET_XON:
    case CP210X_SET_XOFF:
        /* XON/XOFF as if received: the model never holds its output. */
        break;
    case CP210X_SET_EVENTMASK:
        port->event_mask = value;
        break;
    case CP210X_SET_CHAR:
        if ((value >> 8) >= CP210X_CHARS_LEN) {
            goto stall;
        }
        port->chars[value >> 8] = value & 0xff;
        break;
    case CP210X_SET_CHARS:
        if (length < CP210X_CHARS_LEN) {
            goto stall;
        }
        memcpy(port->chars, data, CP210X_CHARS_LEN);
        trace_usb_cp210x_set_chars(s->dev.addr, port->index,
                                   port->chars[4], port->chars[5]);
        break;
    case CP210X_PURGE:
        trace_usb_cp210x_purge(s->dev.addr, port->index, value);
        if (value & CP210X_PURGE_RX) {
            cp210x_purge_rx(port);
        }
        break;
    case CP210X_SET_FLOW: {
        uint32_t hs, repl;
        uint8_t mhs = 0;

        if (length < CP210X_FLOW_LEN) {
            goto stall;
        }
        memcpy(port->flow, data, CP210X_FLOW_LEN);
        hs = ldl_le_p(port->flow);
        repl = ldl_le_p(port->flow + 4);
        trace_usb_cp210x_set_flow(s->dev.addr, port->index, hs, repl,
                                  ldl_le_p(port->flow + 8),
                                  ldl_le_p(port->flow + 12));
        /*
         * SET_FLOW also drives DTR and RTS. With RTS flow control RTS is
         * on whenever the chip has room, which in the model is always.
         */
        if ((hs & CP210X_FLOW_DTR_MASK) == CP210X_FLOW_DTR_ACTIVE) {
            mhs |= CP210X_CONTROL_DTR;
        }
        if ((repl & CP210X_FLOW_RTS_MASK) == CP210X_FLOW_RTS_ACTIVE ||
            (repl & CP210X_FLOW_RTS_MASK) == CP210X_FLOW_RTS_FLOW) {
            mhs |= CP210X_CONTROL_RTS;
        }
        cp210x_set_modem_lines(port, mhs);
        break;
    }
    case CP210X_EMBED_EVENTS:
        port->embed_esc = value & 0xff;
        trace_usb_cp210x_embed_events(s->dev.addr, port->index,
                                      port->embed_esc);
        cp210x_flush_breaks(port);
        break;
    default:
        goto stall;
    }
    return;

stall:
    trace_usb_cp210x_unsupported(s->dev.addr, request, value, index, length);
    p->status = USB_RET_STALL;
}

static void cp210x_token_in(CP210xPort *port, USBPacket *p)
{
    uint32_t len, first;

    cp210x_flush_breaks(port);
    len = MIN(port->recv_used, p->iov.size);
    if (!len) {
        trace_usb_cp210x_nak(port->s->dev.addr, port->index, port->recv_used,
                             p->iov.size);
        p->status = USB_RET_NAK;
        return;
    }
    first = MIN(len, CP210X_RECV_BUF - port->recv_ptr);
    usb_packet_copy(p, port->recv_buf + port->recv_ptr, first);
    if (len > first) {
        usb_packet_copy(p, port->recv_buf, len - first);
    }
    port->recv_ptr = (port->recv_ptr + len) % CP210X_RECV_BUF;
    port->recv_used -= len;
    trace_usb_cp210x_data_in(port->s->dev.addr, port->index, len);
    if (qemu_chr_fe_backend_connected(&port->cs)) {
        qemu_chr_fe_accept_input(&port->cs);
    }
}

static void usb_cp210x_handle_data(USBDevice *dev, USBPacket *p)
{
    USBCP210xState *s = USB_CP210X(dev);
    unsigned int nr = p->ep->nr;
    CP210xPort *port;
    struct iovec *iov;
    int i;

    if (nr < 1 || nr > s->nports) {
        goto fail;
    }
    port = &s->port[nr - 1];

    switch (p->pid) {
    case USB_TOKEN_OUT:
        trace_usb_cp210x_data_out(s->dev.addr, port->index, p->iov.size,
                                  port->enabled);
        /* A disabled UART does not transmit: the bytes are lost. */
        if (port->enabled && qemu_chr_fe_backend_connected(&port->cs)) {
            for (i = 0; i < p->iov.niov; i++) {
                iov = p->iov.iov + i;
                /* XXX like usb-serial, this blocks until the backend took it */
                qemu_chr_fe_write_all(&port->cs, iov->iov_base, iov->iov_len);
            }
        }
        p->actual_length = p->iov.size;
        return;
    case USB_TOKEN_IN:
        cp210x_token_in(port, p);
        return;
    }
fail:
    p->status = USB_RET_STALL;
}

static int cp210x_can_read(void *opaque)
{
    CP210xPort *port = opaque;

    /* Hold input in the backend until the driver enables the UART. */
    if (!port->s->dev.attached || !port->enabled) {
        return 0;
    }
    /* Event insertion can double every byte. */
    return port->embed_esc ? cp210x_recv_room(port) / 2 :
                             cp210x_recv_room(port);
}

static void cp210x_read(void *opaque, const uint8_t *buf, int size)
{
    CP210xPort *port = opaque;
    int i;

    for (i = 0; i < size && cp210x_recv_room(port); i++) {
        if (port->embed_esc && buf[i] == port->embed_esc) {
            if (cp210x_recv_room(port) < 2) {
                break;
            }
            cp210x_recv_put(port, buf[i]);
            cp210x_recv_put(port, CP210X_EVENT_ESCAPE);
        } else {
            cp210x_recv_put(port, buf[i]);
        }
    }
    trace_usb_cp210x_backend_read(port->s->dev.addr, port->index, i,
                                  port->recv_used);
    usb_wakeup(port->bulk_in, 0);
}

static void cp210x_event(void *opaque, QEMUChrEvent event)
{
    CP210xPort *port = opaque;
    USBCP210xState *s = port->s;

    switch (event) {
    case CHR_EVENT_BREAK:
        trace_usb_cp210x_backend_break(s->dev.addr, port->index);
        port->errors |= CP210X_ERROR_BREAK;
        if (port->embed_esc) {
            port->pending_breaks++;
            cp210x_flush_breaks(port);
            usb_wakeup(port->bulk_in, 0);
        }
        break;
    case CHR_EVENT_OPENED:
        /* The adapter comes and goes with the first port's backend. */
        if (port->index == 0 && !s->always_plugged && !s->dev.attached) {
            usb_device_attach(&s->dev, &error_abort);
        }
        break;
    case CHR_EVENT_CLOSED:
        if (port->index == 0 && !s->always_plugged && s->dev.attached) {
            usb_device_detach(&s->dev);
        }
        break;
    case CHR_EVENT_MUX_IN:
    case CHR_EVENT_MUX_OUT:
        break;
    }
}

static void usb_cp210x_realize(USBDevice *dev, Error **errp)
{
    USBCP210xState *s = USB_CP210X(dev);
    USBCP210xClass *k = USB_CP210X_GET_CLASS(dev);
    Error *local_err = NULL;
    unsigned int i;

    s->nports = k->nports;
    if (s->nports > 1) {
        s->partnum = CP210X_PARTNUM_CP2105;
    } else if (s->partnum < 1 || s->partnum > 4) {
        error_setg(errp, "partnum must be 1 to 4 (CP2101 to CP2104)");
        return;
    }

    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    dev->auto_attach = 0;

    if (!qemu_chr_fe_backend_connected(&s->port[0].cs)) {
        error_setg(errp, "Property chardev is required");
        return;
    }

    usb_check_attach(dev, &local_err);
    if (local_err) {
        error_propagate(errp, local_err);
        return;
    }

    for (i = 0; i < s->nports; i++) {
        CP210xPort *port = &s->port[i];

        port->s = s;
        port->index = i;
        port->bulk_in = usb_ep_get(dev, USB_TOKEN_IN, i + 1);
        if (qemu_chr_fe_backend_connected(&port->cs)) {
            qemu_chr_fe_set_handlers(&port->cs, cp210x_can_read, cp210x_read,
                                     cp210x_event, NULL, port, NULL, true);
        }
    }
    usb_cp210x_handle_reset(dev);

    if ((s->always_plugged || qemu_chr_fe_backend_open(&s->port[0].cs)) &&
        !dev->attached) {
        usb_device_attach(dev, &error_abort);
    }
}

static void usb_cp210x_unrealize(USBDevice *dev)
{
    USBCP210xState *s = USB_CP210X(dev);
    unsigned int i;

    for (i = 0; i < s->nports; i++) {
        qemu_chr_fe_deinit(&s->port[i].cs, false);
    }
}

static int cp210x_port_post_load(void *opaque, int version_id)
{
    CP210xPort *port = opaque;

    if (port->recv_ptr >= CP210X_RECV_BUF ||
        port->recv_used > CP210X_RECV_BUF ||
        CP210X_LINE_STOP(port->line_ctl) > 2 ||
        CP210X_LINE_PARITY(port->line_ctl) > 4) {
        return -EINVAL;
    }
    if (port->s && qemu_chr_fe_backend_connected(&port->cs)) {
        cp210x_apply_params(port);
        cp210x_set_modem_lines(port, port->mhs);
    }
    return 0;
}

static const VMStateDescription vmstate_cp210x_port = {
    .name = "usb-cp210x-port",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = cp210x_port_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(recv_buf, CP210xPort, CP210X_RECV_BUF),
        VMSTATE_UINT32(recv_ptr, CP210xPort),
        VMSTATE_UINT32(recv_used, CP210xPort),
        VMSTATE_BOOL(enabled, CP210xPort),
        VMSTATE_UINT32(baud, CP210xPort),
        VMSTATE_UINT16(line_ctl, CP210xPort),
        VMSTATE_UINT8(mhs, CP210xPort),
        VMSTATE_UINT16(event_mask, CP210xPort),
        VMSTATE_UINT8_ARRAY(chars, CP210xPort, CP210X_CHARS_LEN),
        VMSTATE_UINT8_ARRAY(flow, CP210xPort, CP210X_FLOW_LEN),
        VMSTATE_UINT8(embed_esc, CP210xPort),
        VMSTATE_UINT32(errors, CP210xPort),
        VMSTATE_UINT32(pending_breaks, CP210xPort),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_usb_cp210x = {
    .name = "usb-cp210x",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_USB_DEVICE(dev, USBCP210xState),
        VMSTATE_STRUCT_ARRAY(port, USBCP210xState, CP210X_MAX_PORTS, 1,
                             vmstate_cp210x_port, CP210xPort),
        VMSTATE_END_OF_LIST()
    },
};

static const Property cp210x_properties[] = {
    DEFINE_PROP_CHR("chardev", USBCP210xState, port[0].cs),
    DEFINE_PROP_UINT8("partnum", USBCP210xState, partnum, 2),
    DEFINE_PROP_BOOL("always-plugged", USBCP210xState, always_plugged, false),
};

static const Property cp2105_properties[] = {
    DEFINE_PROP_CHR("chardev", USBCP210xState, port[0].cs),
    DEFINE_PROP_CHR("chardev2", USBCP210xState, port[1].cs),
    DEFINE_PROP_BOOL("always-plugged", USBCP210xState, always_plugged, false),
};

static void usb_cp210x_base_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->realize        = usb_cp210x_realize;
    uc->unrealize      = usb_cp210x_unrealize;
    uc->handle_reset   = usb_cp210x_handle_reset;
    uc->handle_control = usb_cp210x_handle_control;
    uc->handle_data    = usb_cp210x_handle_data;
    dc->vmsd = &vmstate_usb_cp210x;
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
}

static void usb_cp210x_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);
    USBCP210xClass *k = USB_CP210X_CLASS(klass);

    k->nports = 1;
    uc->product_desc = "QEMU CP210x USB to UART Bridge";
    uc->usb_desc = &desc_cp210x;
    dc->desc = "Silicon Labs CP210x USB serial adapter";
    device_class_set_props(dc, cp210x_properties);
}

static void usb_cp2105_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);
    USBCP210xClass *k = USB_CP210X_CLASS(klass);

    k->nports = 2;
    uc->product_desc = "QEMU CP2105 Dual USB to UART Bridge";
    uc->usb_desc = &desc_cp2105;
    dc->desc = "Silicon Labs CP2105 dual USB serial adapter";
    device_class_set_props(dc, cp2105_properties);
}

static const TypeInfo usb_cp210x_types[] = {
    {
        .name          = TYPE_USB_CP210X,
        .parent        = TYPE_USB_DEVICE,
        .instance_size = sizeof(USBCP210xState),
        .class_size    = sizeof(USBCP210xClass),
        .abstract      = true,
        .class_init    = usb_cp210x_base_class_init,
    }, {
        .name          = "usb-cp210x",
        .parent        = TYPE_USB_CP210X,
        .class_init    = usb_cp210x_class_init,
    }, {
        .name          = "usb-cp2105",
        .parent        = TYPE_USB_CP210X,
        .class_init    = usb_cp2105_class_init,
    },
};

DEFINE_TYPES(usb_cp210x_types)
