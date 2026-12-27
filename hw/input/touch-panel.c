/*
 * A laptop's touch screen with a pen: "i2c-hid-panel" (HID over I2C, ACPI PNP0C50) and "usb-touch-panel" (USB HID).
 *
 * Written from the public texts alone: USB-IF "HID Usage Tables" (digitizers page) and "Device Class Definition for HID",
 * Microsoft's "HID over I2C Protocol Specification 1.0" and its page on the reports a touch screen has to send. No code
 * of a driver was read for it.
 *
 * The screen reports what a finger player says: qom-set raw HEX puts one input report (with its report id) into a queue of
 * 64. fingers=1..10, pen=, mouse= (a mouse collection beside them, as some panels have), confidence=, gsi= (an I/O APIC
 * line, level, active high; 0: the firmware names no interrupt). qom-get stats says what the driver did.
 *
 * Strict where a panel is: nothing is reported before SET_POWER on and RESET, nor asleep, and a read of a register that
 * isn't there gives ones.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/acpi/acpi_aml_interface.h"
#include "hw/core/boards.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/i2c.h"
#include "hw/i386/x86.h"
#include "hw/usb/usb.h"
#include "migration/vmstate.h"
#include "../usb/desc.h"

enum {
    RID_TOUCH = 1, RID_MOUSE = 2, RID_PEN = 7, RID_COUNT_MAX = 0x0a, RID_BLOB = 0x44,
    QUEUE = 64, MAX_REPORT = 80, MAX_DESC = 1200,
    PANEL_X = 13824, PANEL_Y = 8640,        /* counts */
    PANEL_X_MM = 344, PANEL_Y_MM = 215,     /* a 16 inch 16:10 panel */
    REG_HID = 1, REG_RDESC = 2, REG_INPUT = 3, REG_OUTPUT = 4, REG_COMMAND = 5, REG_DATA = 6,
};

typedef struct Panel {
    uint8_t fingers;
    bool pen, mouse, confidence;
    uint8_t rdesc[MAX_DESC];
    uint32_t rdesc_len, report_len;         /* the longest input report, id included */
    /* migrated */
    uint8_t queue[QUEUE * (MAX_REPORT + 1)];/* length, then the report */
    uint32_t head, count;
    uint32_t reads, sent, lost, resets, rdesc_reads, features;
    bool awake, ready;
} Panel;

#define VMSTATE_PANEL(S) \
        VMSTATE_UINT8_ARRAY(p.queue, S, QUEUE * (MAX_REPORT + 1)), \
        VMSTATE_UINT32(p.head, S), VMSTATE_UINT32(p.count, S), VMSTATE_UINT32(p.reads, S), \
        VMSTATE_UINT32(p.sent, S), VMSTATE_UINT32(p.lost, S), VMSTATE_UINT32(p.resets, S), \
        VMSTATE_UINT32(p.rdesc_reads, S), VMSTATE_UINT32(p.features, S), \
        VMSTATE_BOOL(p.awake, S), VMSTATE_BOOL(p.ready, S)

static void put(Panel *p, const uint8_t *b, size_t n)
{
    assert(p->rdesc_len + n <= MAX_DESC);
    memcpy(p->rdesc + p->rdesc_len, b, n);
    p->rdesc_len += n;
}
#define ITEMS(p, ...) put(p, (const uint8_t[]){ __VA_ARGS__ }, sizeof((const uint8_t[]){ __VA_ARGS__ }))
#define W(v) (v) & 0xff, (v) >> 8

static void put_position(Panel *p)
{
    /* physical size in millimetres: unit centimetre, exponent -1 */
    ITEMS(p, 0x05, 0x01, 0x65, 0x11, 0x55, 0x0f, 0x75, 0x10, 0x95, 0x01, 0x15, 0x00,
          0x26, W(PANEL_X), 0x35, 0x00, 0x46, W(PANEL_X_MM), 0x09, 0x30, 0x81, 0x02,
          0x26, W(PANEL_Y), 0x46, W(PANEL_Y_MM), 0x09, 0x31, 0x81, 0x02,
          0x45, 0x00, 0x65, 0x00, 0x55, 0x00, 0x05, 0x0d);
}

static void panel_describe(Panel *p)
{
    p->rdesc_len = 0;
    p->report_len = 1 + 7 * p->fingers + 3;
    if (p->mouse) {
        /* Mouse: id 2, 3 buttons, relative x and y */
        ITEMS(p, 0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, RID_MOUSE, 0x09, 0x01, 0xa1, 0x00,
              0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x03, 0x81, 0x02,
              0x75, 0x05, 0x95, 0x01, 0x81, 0x03,
              0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x02, 0x81, 0x06,
              0xc0, 0xc0);
    }
    /* Digitizers / Touch Screen, application */
    ITEMS(p, 0x05, 0x0d, 0x09, 0x04, 0xa1, 0x01, 0x85, RID_TOUCH);
    for (int i = 0; i < p->fingers; i++) {
        /* Finger, logical: tip switch, confidence or a constant, 2 bits unused, contact id (4 bits) */
        ITEMS(p, 0x05, 0x0d, 0x09, 0x22, 0xa1, 0x02, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01,
              0x09, 0x42, 0x81, 0x02);
        if (p->confidence) {
            ITEMS(p, 0x09, 0x47, 0x81, 0x02);
        } else {
            ITEMS(p, 0x81, 0x03);
        }
        ITEMS(p, 0x95, 0x02, 0x81, 0x03, 0x75, 0x04, 0x95, 0x01, 0x25, 0x0f, 0x09, 0x51, 0x81, 0x02);
        put_position(p);
        /* width and height of the contact */
        ITEMS(p, 0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95, 0x02, 0x09, 0x48, 0x09, 0x49, 0x81, 0x02, 0xc0);
    }
    /* scan time in 100 us, contact count; feature: contact count maximum */
    ITEMS(p, 0x05, 0x0d, 0x15, 0x00, 0x27, 0xff, 0xff, 0x00, 0x00, 0x66, 0x01, 0x10, 0x55, 0x0c, 0x75, 0x10,
          0x95, 0x01, 0x09, 0x56, 0x81, 0x02, 0x65, 0x00, 0x55, 0x00,
          0x25, 0x7f, 0x75, 0x08, 0x09, 0x54, 0x81, 0x02,
          0x85, RID_COUNT_MAX, 0x25, 0x0a, 0x09, 0x55, 0xb1, 0x02,
          /* the certification blob, 256 bytes on a vendor page */
          0x06, 0x00, 0xff, 0x85, RID_BLOB, 0x09, 0xc5, 0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08,
          0x96, 0x00, 0x01, 0xb1, 0x02, 0xc0);
    if (p->pen) {
        /* Digitizers / Pen, application; Stylus, physical: tip, barrel, invert, eraser, 1 unused, in range, 2 unused */
        ITEMS(p, 0x05, 0x0d, 0x09, 0x02, 0xa1, 0x01, 0x85, RID_PEN, 0x09, 0x20, 0xa1, 0x00,
              0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x04, 0x09, 0x42, 0x09, 0x44, 0x09, 0x3c, 0x09, 0x45,
              0x81, 0x02, 0x95, 0x01, 0x81, 0x03, 0x09, 0x32, 0x81, 0x02, 0x95, 0x02, 0x81, 0x03);
        put_position(p);
        /* pressure 0..4095, tilt -60..60 degrees */
        ITEMS(p, 0x26, 0xff, 0x0f, 0x75, 0x10, 0x95, 0x01, 0x09, 0x30, 0x81, 0x02,
              0x15, 0xc4, 0x25, 0x3c, 0x35, 0xc4, 0x45, 0x3c, 0x65, 0x14, 0x75, 0x08, 0x95, 0x02,
              0x09, 0x3d, 0x09, 0x3e, 0x81, 0x02, 0x35, 0x00, 0x45, 0x00, 0x65, 0x00, 0xc0, 0xc0);
    }
}

/* the size of the input report with this id, 0: none */
static int panel_size(Panel *p, uint8_t id)
{
    return id == RID_TOUCH ? 1 + 7 * p->fingers + 3 : id == RID_PEN && p->pen ? 1 + 9 :
           id == RID_MOUSE && p->mouse ? 1 + 3 : 0;
}

static int panel_feature(Panel *p, uint8_t id, uint8_t *b)
{
    p->features++;
    b[0] = id;
    if (id == RID_COUNT_MAX) {
        b[1] = p->fingers;
        return 2;
    }
    if (id == RID_BLOB) {
        memset(b + 1, 0, 256);
        return 257;
    }
    return 0;
}

static bool panel_push(Panel *p, const char *hex, Error **errp)
{
    uint8_t b[MAX_REPORT];
    size_t n = strlen(hex);

    if (n % 2 || n / 2 > MAX_REPORT || !n) {
        error_setg(errp, "raw: %zu digits", n);
        return false;
    }
    n /= 2;
    for (size_t i = 0; i < n; i++) {
        if (!g_ascii_isxdigit(hex[2 * i]) || !g_ascii_isxdigit(hex[2 * i + 1])) {
            error_setg(errp, "raw: not hexadecimal");
            return false;
        }
        b[i] = (g_ascii_xdigit_value(hex[2 * i]) << 4) | g_ascii_xdigit_value(hex[2 * i + 1]);
    }
    if (panel_size(p, b[0]) != n) {
        error_setg(errp, "raw: report %d has %d bytes, not %zu", b[0], panel_size(p, b[0]), n);
        return false;
    }
    if (!p->ready || !p->awake || p->count == QUEUE) {
        p->lost++;
        return true;
    }
    uint8_t *q = p->queue + (p->head + p->count) % QUEUE * (MAX_REPORT + 1);
    q[0] = n;
    memcpy(q + 1, b, n);
    p->count++;
    return true;
}

static int panel_pop(Panel *p, uint8_t *b)
{
    if (!p->count) {
        return 0;
    }
    uint8_t *q = p->queue + p->head * (MAX_REPORT + 1);
    int n = MIN(q[0], MAX_REPORT);
    memcpy(b, q + 1, n);
    p->head = (p->head + 1) % QUEUE;
    p->count--;
    p->sent++;
    return n;
}

static void panel_reset(Panel *p, bool awake)
{
    p->head = p->count = 0;
    p->awake = p->ready = awake;
}

static char *panel_stats(Panel *p)
{
    return g_strdup_printf("%s%s reads %u sent %u queued %u lost %u resets %u descriptor-reads %u features %u",
                           p->ready ? "ready" : "not-ready", p->awake ? "" : " asleep", p->reads, p->sent, p->count,
                           p->lost, p->resets, p->rdesc_reads, p->features);
}

static bool panel_check(Panel *p, Error **errp)
{
    if (p->fingers < 1 || p->fingers > 10) {
        error_setg(errp, "fingers: 1 to 10");
        return false;
    }
    panel_describe(p);
    return true;
}

#define PANEL_PROPERTIES(S) \
    DEFINE_PROP_UINT8("fingers", S, p.fingers, 10), DEFINE_PROP_BOOL("pen", S, p.pen, true), \
    DEFINE_PROP_BOOL("mouse", S, p.mouse, false), DEFINE_PROP_BOOL("confidence", S, p.confidence, true)

/* ---------------------------------------------------------------- HID over I2C */

#define TYPE_I2C_PANEL "i2c-hid-panel"
OBJECT_DECLARE_SIMPLE_TYPE(I2CPanel, I2C_PANEL)

struct I2CPanel {
    I2CSlave i2c;
    Panel p;
    uint32_t gsi, speed;
    qemu_irq irq;
    uint8_t in[16], out[MAX_DESC + 2];
    uint32_t in_len, out_len, out_at;
    bool ack;                               /* the reset is done and not yet acknowledged: two zero bytes */
    bool report_read;                       /* what is in `out` is an input report */
};

static void i2c_panel_line(I2CPanel *s)
{
    if (s->irq) {
        qemu_set_irq(s->irq, s->ack || s->p.count);
    }
}

static void i2c_panel_answer(I2CPanel *s, const uint8_t *b, int n, bool length)
{
    int at = length ? 2 : 0;
    if (length) {
        stw_le_p(s->out, n + 2);
    }
    memcpy(s->out + at, b, n);
    s->out_len = n + at;
}

static void i2c_panel_input(I2CPanel *s)
{
    uint8_t b[MAX_REPORT];
    int n = 0;

    s->p.reads++;
    if (s->ack) {
        s->ack = false;
    } else {
        n = panel_pop(&s->p, b);
    }
    stw_le_p(s->out, n ? n + 2 : 0);
    memcpy(s->out + 2, b, n);
    s->out_len = n + 2;
    s->report_read = true;
}

static void i2c_panel_command(I2CPanel *s)
{
    uint8_t arg = s->in[2], op = s->in[3] & 0x0f;

    switch (op) {
    case 1:                                 /* RESET */
        s->p.resets++;
        panel_reset(&s->p, true);
        s->ack = true;
        break;
    case 8:                                 /* SET_POWER */
        s->p.awake = !(arg & 3);
        if (!s->p.awake) {
            s->p.count = 0;
        }
        break;
    }
    i2c_panel_line(s);
}

static int i2c_panel_event(I2CSlave *i2c, enum i2c_event event)
{
    I2CPanel *s = I2C_PANEL(i2c);

    switch (event) {
    case I2C_START_SEND:
        s->in_len = 0;
        break;
    case I2C_START_RECV:
        s->out_at = s->out_len = 0;
        s->report_read = false;
        if (!s->in_len) {
            i2c_panel_input(s);
        } else if (s->in_len >= 2) {
            uint16_t reg = lduw_le_p(s->in);
            uint8_t b[260];
            if (reg == REG_HID) {
                uint8_t d[30] = { 0 };
                stw_le_p(d, 30);
                stw_le_p(d + 2, 0x0100);
                stw_le_p(d + 4, s->p.rdesc_len);
                stw_le_p(d + 6, REG_RDESC);
                stw_le_p(d + 8, REG_INPUT);
                stw_le_p(d + 10, s->p.report_len + 2);
                stw_le_p(d + 12, REG_OUTPUT);
                stw_le_p(d + 16, REG_COMMAND);
                stw_le_p(d + 18, REG_DATA);
                stw_le_p(d + 20, 0x46f4);
                stw_le_p(d + 22, 0x0e10);
                stw_le_p(d + 24, 0x0100);
                i2c_panel_answer(s, d, 30, false);
            } else if (reg == REG_RDESC) {
                s->p.rdesc_reads++;
                i2c_panel_answer(s, s->p.rdesc, s->p.rdesc_len, false);
            } else if (reg == REG_INPUT) {
                i2c_panel_input(s);
            } else if (reg == REG_COMMAND && s->in_len >= 4 && (s->in[3] & 0x0f) == 2) {
                /* GET_REPORT; an id of 15 and more stands in a byte of its own */
                uint8_t id = s->in[2] & 0x0f;
                if (id == 0x0f && s->in_len >= 5) {
                    id = s->in[4];
                }
                i2c_panel_answer(s, b, panel_feature(&s->p, id, b), true);
            }
        }
        s->in_len = 0;
        break;
    case I2C_FINISH:
        if (s->in_len >= 4 && lduw_le_p(s->in) == REG_COMMAND) {
            i2c_panel_command(s);
        }
        s->in_len = 0;
        i2c_panel_line(s);
        break;
    default:
        break;
    }
    return 0;
}

static int i2c_panel_send(I2CSlave *i2c, uint8_t data)
{
    I2CPanel *s = I2C_PANEL(i2c);
    if (s->in_len < sizeof(s->in)) {
        s->in[s->in_len++] = data;
    }
    return 0;
}

static uint8_t i2c_panel_recv(I2CSlave *i2c)
{
    I2CPanel *s = I2C_PANEL(i2c);
    return s->out_at < s->out_len ? s->out[s->out_at++] : s->report_read ? 0 : 0xff;
}

static void i2c_panel_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    I2CPanel *s = I2C_PANEL(adev);
    Aml *dev = aml_device("TPL0"), *crs = aml_resource_template(), *method, *ours, *fn;
    g_autofree char *path = g_strdup("^");

    aml_append(dev, aml_name_decl("_HID", aml_string("QEMU0E10")));
    aml_append(dev, aml_name_decl("_CID", aml_eisaid("PNP0C50")));
    aml_append(dev, aml_name_decl("_UID", aml_int(1)));
    aml_append(dev, aml_name_decl("_STA", aml_int(0x0f)));
    aml_append(crs, aml_i2c_serial_bus_device_speed(s->i2c.address, s->speed, path));
    if (s->gsi) {
        aml_append(crs, aml_interrupt(AML_CONSUMER, AML_LEVEL, AML_ACTIVE_HIGH, AML_EXCLUSIVE, &s->gsi, 1));
    }
    aml_append(dev, aml_name_decl("_CRS", crs));
    /* _DSM 3cdff6f7..., function 1: the register of the HID descriptor */
    method = aml_method("_DSM", 4, AML_NOTSERIALIZED);
    ours = aml_if(aml_equal(aml_arg(0), aml_touuid("3CDFF6F7-4267-4555-AD05-B30A3D8938DE")));
    fn = aml_if(aml_equal(aml_arg(2), aml_int(0)));
    aml_append(fn, aml_return(aml_buffer(1, (uint8_t[]){ 3 })));
    aml_append(ours, fn);
    fn = aml_if(aml_equal(aml_arg(2), aml_int(1)));
    aml_append(fn, aml_return(aml_int(REG_HID)));
    aml_append(ours, fn);
    aml_append(method, ours);
    aml_append(method, aml_return(aml_buffer(1, (uint8_t[]){ 0 })));
    aml_append(dev, method);
    aml_append(scope, dev);
}

static void i2c_panel_realize(DeviceState *dev, Error **errp)
{
    I2CPanel *s = I2C_PANEL(dev);

    if (!panel_check(&s->p, errp)) {
        return;
    }
    if (s->gsi) {
        Object *m = object_dynamic_cast(qdev_get_machine(), TYPE_X86_MACHINE);
        if (!m || s->gsi >= IOAPIC_NUM_PINS) {
            error_setg(errp, "gsi: a line of the first I/O APIC of a PC");
            return;
        }
        s->irq = X86_MACHINE(m)->gsi[s->gsi];
    }
}

static void i2c_panel_hw_reset(DeviceState *dev)
{
    I2CPanel *s = I2C_PANEL(dev);
    panel_reset(&s->p, false);
    s->ack = false;
    s->in_len = s->out_len = s->out_at = 0;
}

static char *i2c_panel_get_stats(Object *o, Error **errp)
{
    return panel_stats(&I2C_PANEL(o)->p);
}

static void i2c_panel_set_raw(Object *o, const char *v, Error **errp)
{
    I2CPanel *s = I2C_PANEL(o);
    if (panel_push(&s->p, v, errp)) {
        i2c_panel_line(s);
    }
}

static const VMStateDescription vmstate_i2c_panel = {
    .name = TYPE_I2C_PANEL,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(i2c, I2CPanel),
        VMSTATE_PANEL(I2CPanel),
        VMSTATE_UINT8_ARRAY(in, I2CPanel, 16),
        VMSTATE_UINT8_ARRAY(out, I2CPanel, MAX_DESC + 2),
        VMSTATE_UINT32(in_len, I2CPanel), VMSTATE_UINT32(out_len, I2CPanel), VMSTATE_UINT32(out_at, I2CPanel),
        VMSTATE_BOOL(ack, I2CPanel), VMSTATE_BOOL(report_read, I2CPanel),
        VMSTATE_END_OF_LIST()
    },
};

static const Property i2c_panel_properties[] = {
    PANEL_PROPERTIES(I2CPanel),
    DEFINE_PROP_UINT32("gsi", I2CPanel, gsi, 0),
    DEFINE_PROP_UINT32("speed", I2CPanel, speed, 400000),
};

static void i2c_panel_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = i2c_panel_event;
    k->send = i2c_panel_send;
    k->recv = i2c_panel_recv;
    dc->realize = i2c_panel_realize;
    dc->vmsd = &vmstate_i2c_panel;
    dc->desc = "touch screen with a pen (HID over I2C)";
    device_class_set_legacy_reset(dc, i2c_panel_hw_reset);
    device_class_set_props(dc, i2c_panel_properties);
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = i2c_panel_aml;
    object_class_property_add_str(klass, "stats", i2c_panel_get_stats, NULL);
    object_class_property_add_str(klass, "raw", NULL, i2c_panel_set_raw);
}

/* ---------------------------------------------------------------- USB */

#define TYPE_USB_PANEL "usb-touch-panel"
OBJECT_DECLARE_SIMPLE_TYPE(USBPanel, USB_PANEL)

struct USBPanel {
    USBDevice dev;
    Panel p;
    USBEndpoint *ep;
};

static const USBDescStrings usb_panel_strings = { [1] = "QEMU", [2] = "QEMU Touch Screen", [3] = "TOUCH0001" };
static uint8_t usb_panel_hid[] = { 0x09, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, 0, 0 };   /* the length: at realize */
static USBDescOther usb_panel_other[] = { { .data = usb_panel_hid } };

#define USB_PANEL_DEV(NAME, PACKET, INTERVAL) \
static const USBDescDevice NAME = { \
    .bcdUSB = 0x0200, .bMaxPacketSize0 = 64, .bNumConfigurations = 1, \
    .confs = (USBDescConfig[]) { { .bNumInterfaces = 1, .bConfigurationValue = 1, .bmAttributes = USB_CFG_ATT_ONE, \
        .bMaxPower = 50, .nif = 1, .ifs = (USBDescIface[]) { { \
            .bInterfaceClass = USB_CLASS_HID, .ndesc = 1, .descs = usb_panel_other, .bNumEndpoints = 1, \
            .eps = (USBDescEndpoint[]) { { .bEndpointAddress = USB_DIR_IN | 1, .bmAttributes = USB_ENDPOINT_XFER_INT, \
                .wMaxPacketSize = PACKET, .bInterval = INTERVAL } } } } } }, \
}
USB_PANEL_DEV(usb_panel_full, 64, 1);
USB_PANEL_DEV(usb_panel_high, 128, 4);

static const USBDesc usb_panel_desc = {
    .id = { .idVendor = 0x46f4, .idProduct = 0x0e11, .bcdDevice = 0x0100, .iManufacturer = 1, .iProduct = 2,
            .iSerialNumber = 3 },
    .full = &usb_panel_full, .high = &usb_panel_high, .str = usb_panel_strings,
};

static void usb_panel_control(USBDevice *dev, USBPacket *pk, int request, int value, int index, int length,
                              uint8_t *data)
{
    USBPanel *s = USB_PANEL(dev);
    uint8_t b[260];
    int n = 0;

    if (usb_desc_handle_control(dev, pk, request, value, index, length, data) >= 0) {
        return;
    }
    switch (request) {
    case InterfaceRequest | USB_REQ_GET_DESCRIPTOR:
        if ((value >> 8) == 0x22) {
            n = MIN(s->p.rdesc_len, length);
            memcpy(data, s->p.rdesc, n);
            s->p.rdesc_reads++;
        }
        break;
    case ClassInterfaceRequest | 0x01:      /* GET_REPORT */
        if ((value >> 8) == 3) {
            n = MIN(panel_feature(&s->p, value & 0xff, b), length);
            memcpy(data, b, n);
        }
        break;
    case ClassInterfaceOutRequest | 0x09: case ClassInterfaceOutRequest | 0x0a: case ClassInterfaceOutRequest | 0x0b:
        return;
    }
    if (n) {
        pk->actual_length = n;
    } else {
        pk->status = USB_RET_STALL;
    }
}

static void usb_panel_data(USBDevice *dev, USBPacket *pk)
{
    USBPanel *s = USB_PANEL(dev);
    uint8_t b[MAX_REPORT];

    if (pk->pid != USB_TOKEN_IN || pk->ep->nr != 1) {
        pk->status = USB_RET_STALL;
        return;
    }
    s->p.reads++;
    int n = panel_pop(&s->p, b);
    if (n) {
        usb_packet_copy(pk, b, MIN(n, pk->iov.size));
    } else {
        pk->status = USB_RET_NAK;
    }
}

static void usb_panel_reset(USBDevice *dev)
{
    USB_PANEL(dev)->p.resets++;
    panel_reset(&USB_PANEL(dev)->p, true);
}

static void usb_panel_realize(USBDevice *dev, Error **errp)
{
    USBPanel *s = USB_PANEL(dev);

    if (!panel_check(&s->p, errp)) {
        return;
    }
    stw_le_p(usb_panel_hid + 7, s->p.rdesc_len);
    usb_desc_init(dev);
    s->ep = usb_ep_get(dev, USB_TOKEN_IN, 1);
}

static char *usb_panel_get_stats(Object *o, Error **errp)
{
    return panel_stats(&USB_PANEL(o)->p);
}

static void usb_panel_set_raw(Object *o, const char *v, Error **errp)
{
    if (panel_push(&USB_PANEL(o)->p, v, errp)) {
        usb_wakeup(USB_PANEL(o)->ep, 0);
    }
}

static const VMStateDescription vmstate_usb_panel = {
    .name = TYPE_USB_PANEL,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_USB_DEVICE(dev, USBPanel),
        VMSTATE_PANEL(USBPanel),
        VMSTATE_END_OF_LIST()
    },
};

static const Property usb_panel_properties[] = {
    PANEL_PROPERTIES(USBPanel),
};

static void usb_panel_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->product_desc = "QEMU Touch Screen";
    uc->usb_desc = &usb_panel_desc;
    uc->realize = usb_panel_realize;
    uc->handle_reset = usb_panel_reset;
    uc->handle_control = usb_panel_control;
    uc->handle_data = usb_panel_data;
    uc->handle_attach = usb_desc_attach;
    dc->vmsd = &vmstate_usb_panel;
    dc->desc = "touch screen with a pen (USB HID)";
    device_class_set_props(dc, usb_panel_properties);
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
    object_class_property_add_str(klass, "stats", usb_panel_get_stats, NULL);
    object_class_property_add_str(klass, "raw", NULL, usb_panel_set_raw);
}

static const TypeInfo panel_types[] = {
    {
        .name = TYPE_I2C_PANEL,
        .parent = TYPE_I2C_SLAVE,
        .instance_size = sizeof(I2CPanel),
        .class_init = i2c_panel_class_init,
        .interfaces = (const InterfaceInfo[]) { { TYPE_ACPI_DEV_AML_IF }, { } },
    },
    {
        .name = TYPE_USB_PANEL,
        .parent = TYPE_USB_DEVICE,
        .instance_size = sizeof(USBPanel),
        .class_init = usb_panel_class_init,
    },
};
DEFINE_TYPES(panel_types)
