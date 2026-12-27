/*
 * HID-over-I2C precision touchpad (ACPI PNP0C50).
 *
 * The registers and commands are those of Microsoft's "HID over I2C Protocol
 * Specification" 1.0, the reports those of its "Windows Precision Touchpad"
 * guide: a mouse collection, used until the guest asks for the touchpad
 * collection through the Input Mode feature.
 *
 * Fingers come from QEMU's multitouch input events. With pointer=on, ordinary
 * mouse input moves the pointer too: as mouse reports in mouse mode, as
 * made-up fingers in precision mode.
 *
 * Its interrupt is an ISA line (irq), as on Intel laptops whose firmware
 * routes the pad's GPIO to the I/O APIC, or with gpio=N pin N of the
 * machine's amd-gpio controller, active low, as on AMD laptops.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/acpi/acpi_aml_interface.h"
#include "hw/acpi/laptop.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/gpio/amd_gpio.h"
#include "hw/i2c/i2c.h"
#include "hw/isa/isa.h"
#include "hw/pci/pci_device.h"
#include "migration/vmstate.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "ui/input.h"

#define TYPE_I2C_HID_TOUCHPAD "i2c-hid-touchpad"
OBJECT_DECLARE_SIMPLE_TYPE(TouchpadState, I2C_HID_TOUCHPAD)

enum {
    REG_HID_DESC = 0x20, REG_REPORT_DESC, REG_COMMAND, REG_DATA, REG_INPUT,
    REG_OUTPUT,
};
enum {
    CMD_RESET = 1, CMD_GET_REPORT, CMD_SET_REPORT, CMD_GET_IDLE, CMD_SET_IDLE,
    CMD_GET_PROTOCOL, CMD_SET_PROTOCOL, CMD_SET_POWER,
};
enum {
    REPORT_MOUSE = 1, REPORT_INPUT_MODE, REPORT_TOUCH, REPORT_CAPS,
    REPORT_SWITCH,
};
enum { MODE_MOUSE = 0, MODE_PRECISION = 3 };

#define FINGERS         5
#define MAX_X           2200            /* 110 mm, 20 units each */
#define MAX_Y           1400            /* 70 mm */
#define UNITS_PER_MM    20
#define SCROLL_UNITS    (3 * UNITS_PER_MM)  /* one wheel step */
#define TAP_MS          200
#define TAP_UNITS       (2 * UNITS_PER_MM)
#define FRAME_MS        10              /* frames while a finger is down */
#define LIFT_MS         300             /* made-up fingers; longer than a tap */

#define TOUCH_REPORT    (1 + FINGERS * 5 + 4)
#define MAX_REPORT      (2 + TOUCH_REPORT)
#define QUEUE           32

#define FINGER_COLLECTION                                                     \
    0x05, 0x0d, 0x09, 0x22, 0xa1, 0x02,      /* digitizers, finger */         \
    0x15, 0x00, 0x25, 0x01, 0x09, 0x47, 0x09, 0x42, /* confidence, tip */     \
    0x75, 0x01, 0x95, 0x02, 0x81, 0x02,                                       \
    0x25, 0x07, 0x09, 0x51, 0x75, 0x03, 0x95, 0x01, 0x81, 0x02, /* id */      \
    0x75, 0x03, 0x81, 0x03,                                                   \
    0x05, 0x01, 0x55, 0x0e, 0x65, 0x11,      /* 0.01 cm */                    \
    0x75, 0x10, 0x35, 0x00,                                                   \
    0x26, MAX_X & 0xff, MAX_X >> 8, 0x46, 0x4c, 0x04, 0x09, 0x30, 0x81, 0x02, \
    0x26, MAX_Y & 0xff, MAX_Y >> 8, 0x46, 0xbc, 0x02, 0x09, 0x31, 0x81, 0x02, \
    0x45, 0x00, 0x55, 0x00, 0x65, 0x00,                                       \
    0xc0

static const uint8_t report_desc[] = {
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, REPORT_MOUSE,
    0x09, 0x01, 0xa1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, /* buttons */
    0x75, 0x01, 0x95, 0x03, 0x81, 0x02, 0x75, 0x05, 0x95, 0x01, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38,     /* x, y, wheel */
    0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x03, 0x81, 0x06,
    0x05, 0x0c, 0x0a, 0x38, 0x02, 0x95, 0x01, 0x81, 0x06,       /* AC pan */
    0xc0, 0xc0,

    0x05, 0x0d, 0x09, 0x05, 0xa1, 0x01, 0x85, REPORT_TOUCH,     /* touchpad */
    FINGER_COLLECTION, FINGER_COLLECTION, FINGER_COLLECTION,
    FINGER_COLLECTION, FINGER_COLLECTION,
    0x05, 0x0d, 0x15, 0x00,
    0x27, 0xff, 0xff, 0x00, 0x00, 0x47, 0xff, 0xff, 0x00, 0x00, /* scan time */
    0x55, 0x0c, 0x66, 0x01, 0x10, 0x09, 0x56,
    0x75, 0x10, 0x95, 0x01, 0x81, 0x02,
    0x45, 0x00, 0x55, 0x00, 0x65, 0x00,
    0x25, 0x7f, 0x09, 0x54, 0x75, 0x08, 0x81, 0x02,     /* contact count */
    0x05, 0x09, 0x09, 0x01, 0x25, 0x01, 0x75, 0x01, 0x81, 0x02, /* button */
    0x75, 0x07, 0x81, 0x03,
    0x05, 0x0d, 0x85, REPORT_CAPS, 0x09, 0x55, 0x09, 0x59,      /* features: */
    0x25, 0x0f, 0x75, 0x04, 0x95, 0x02, 0xb1, 0x02, /* most contacts, type */
    0xc0,

    0x05, 0x0d, 0x09, 0x0e, 0xa1, 0x01,                 /* configuration */
    0x09, 0x22, 0xa1, 0x02, 0x85, REPORT_INPUT_MODE, 0x09, 0x52,
    0x15, 0x00, 0x25, 0x0a, 0x75, 0x08, 0x95, 0x01, 0xb1, 0x02, 0xc0,
    0x09, 0x22, 0xa1, 0x00, 0x85, REPORT_SWITCH, 0x09, 0x57, 0x09, 0x58,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x02, 0xb1, 0x02,     /* surface, button */
    0x75, 0x06, 0x95, 0x01, 0xb1, 0x03, 0xc0,
    0xc0,
};

typedef struct Finger {
    bool down, was_down;        /* now, and in the last report */
    bool cancelled;
    int x, y, last_x, last_y;
} Finger;

typedef struct Report {
    uint8_t length;             /* with the two length bytes; 0: reset */
    uint8_t data[MAX_REPORT];
} Report;

struct TouchpadState {
    I2CSlave parent_obj;

    QemuInputHandlerState *input;
    qemu_irq irq;
    uint8_t isa_irq;
    int32_t gpio;               /* pin of the amd-gpio controller; -1: none */
    bool asus;                  /* described as ASUS' laptops do */
    uint32_t speed;             /* Hz, for the _CRS */
    bool pointer;

    /* I2C */
    uint8_t in[64], in_length;
    uint8_t out[sizeof(report_desc)];
    uint32_t out_length, out_at;
    Report queue[QUEUE];
    uint32_t head, count;

    /* HID */
    uint8_t mode, switches;
    bool awake;

    /* what touches the pad */
    Finger fingers[FINGERS];
    bool button;                /* the property */
    bool click;                 /* the button as last reported */
    QEMUTimer *frame;

    /* mouse mode's gestures */
    uint8_t buttons_sent;
    int most;                   /* fingers since the first one came down */
    int moved, scroll_x, scroll_y;
    int64_t since;

    /* ordinary mouse input */
    uint8_t mouse_buttons;
    int rel_x, rel_y, wheel, pan;
    int made_up;                /* fingers down for it, precision mode */
    QEMUTimer *lift;
};

/* ---- reports to the guest ---- */

static void touchpad_update_irq(TouchpadState *s)
{
    bool asking = s->count > 0;

    /* a GPIO line is the electrical level: low while it asks */
    qemu_set_irq(s->irq, s->gpio >= 0 ? !asking : asking);
}

static void touchpad_clear(TouchpadState *s)
{
    s->head = s->count = 0;
}

static Report *touchpad_last(TouchpadState *s)
{
    return s->count ? &s->queue[(s->head + s->count - 1) % QUEUE] : NULL;
}

static void touchpad_queue(TouchpadState *s, const uint8_t *report, int length)
{
    Report *r;

    if (s->count == QUEUE) {
        return;                 /* the guest does not read */
    }
    r = &s->queue[(s->head + s->count++) % QUEUE];
    r->length = length ? length + 2 : 0;
    stw_le_p(r->data, r->length);
    memcpy(r->data + 2, report, length);
    touchpad_update_irq(s);
}

static int clamp8(int v)
{
    return MAX(-127, MIN(127, v));
}

static void touchpad_send_mouse(TouchpadState *s, uint8_t buttons, int x,
                                int y, int wheel, int pan)
{
    if (!s->awake) {
        return;
    }
    do {
        Report *last = touchpad_last(s);
        uint8_t r[6] = { REPORT_MOUSE, buttons, clamp8(x), clamp8(y),
                         clamp8(wheel), clamp8(pan) };

        x -= (int8_t)r[2];
        y -= (int8_t)r[3];
        wheel -= (int8_t)r[4];
        pan -= (int8_t)r[5];

        /* not read yet, and the same buttons: add to it */
        if (last && last->length == 2 + sizeof(r) &&
            last->data[2] == REPORT_MOUSE && last->data[3] == buttons) {
            bool fits = true;

            for (int i = 2; i < sizeof(r); i++) {
                int sum = (int8_t)r[i] + (int8_t)last->data[2 + i];
                fits &= sum == clamp8(sum);
            }
            if (fits) {
                for (int i = 2; i < sizeof(r); i++) {
                    last->data[2 + i] += r[i];
                }
                continue;
            }
        }
        touchpad_queue(s, r, sizeof(r));
    } while (x || y || wheel || pan);
    s->buttons_sent = buttons;
}

static bool touchpad_clicked(TouchpadState *s)
{
    return s->button || s->mouse_buttons;
}

/* all fingers, and those lifted since the last one */
static void touchpad_send_touch(TouchpadState *s)
{
    uint8_t r[TOUCH_REPORT] = { REPORT_TOUCH };
    Report *last = touchpad_last(s);
    bool changed = s->click != touchpad_clicked(s);
    int n = 0;

    for (int i = 0; i < FINGERS; i++) {
        Finger *f = &s->fingers[i];
        uint8_t *p = r + 1 + 5 * n;

        if (!f->down && !f->was_down) {
            continue;
        }
        changed |= f->down != f->was_down;
        p[0] = (f->cancelled ? 0 : 1) | f->down << 1 | i << 2;
        stw_le_p(p + 1, f->x);
        stw_le_p(p + 3, f->y);
        f->was_down = f->down;
        f->cancelled = false;
        n++;
    }
    s->click = touchpad_clicked(s);
    if (!s->awake || (!n && !changed)) {
        return;
    }
    /* 100 us units */
    stw_le_p(r + 1 + 5 * FINGERS,
             qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) / 100);
    r[3 + 5 * FINGERS] = n;
    r[4 + 5 * FINGERS] = s->click;
    if (!changed && last && last->data[2] == REPORT_TOUCH && s->count > 1) {
        /* only moved, and the guest is behind: replace what it has not read */
        memcpy(last->data + 2, r, sizeof(r));
        return;
    }
    touchpad_queue(s, r, sizeof(r));
}

/* ---- mouse mode: the pad's own gestures ---- */

static int touchpad_down(TouchpadState *s)
{
    int n = 0;

    for (int i = 0; i < FINGERS; i++) {
        n += s->fingers[i].down;
    }
    return n;
}

static void touchpad_gesture(TouchpadState *s)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    int down = touchpad_down(s), moving = 0, dx = 0, dy = 0;
    int wheel = 0, pan = 0;
    uint8_t buttons = s->mouse_buttons;

    for (int i = 0; i < FINGERS; i++) {
        Finger *f = &s->fingers[i];

        if (f->down && f->was_down) {
            dx += f->x - f->last_x;
            dy += f->y - f->last_y;
            moving++;
        }
        if (f->down) {
            f->last_x = f->x;
            f->last_y = f->y;
        }
        f->was_down = f->down;
    }
    if (down && !s->most) {
        s->since = now;
        s->moved = s->scroll_x = s->scroll_y = 0;
    }
    s->most = MAX(s->most, down);
    if (moving) {
        dx /= moving;
        dy /= moving;
        s->moved += abs(dx) + abs(dy);
    }
    if (s->button) {
        buttons |= down > 1 ? 2 : 1;
        s->moved = TAP_UNITS;           /* a click is no tap */
    }
    if (s->most > 1 && !s->button) {
        /* scrolling, also while the second finger is being lifted */
        s->scroll_x += down > 1 ? dx : 0;
        s->scroll_y += down > 1 ? dy : 0;
        pan = s->scroll_x / SCROLL_UNITS;
        wheel = -(s->scroll_y / SCROLL_UNITS);
        s->scroll_x %= SCROLL_UNITS;
        s->scroll_y %= SCROLL_UNITS;
        dx = dy = 0;
    }
    if (dx || dy || wheel || pan || buttons != s->buttons_sent) {
        touchpad_send_mouse(s, buttons, dx, dy, wheel, pan);
    }
    if (!down && s->most) {
        if (now - s->since <= TAP_MS && s->moved < TAP_UNITS && s->most < 3) {
            touchpad_send_mouse(s, buttons | s->most, 0, 0, 0, 0);
            touchpad_send_mouse(s, buttons, 0, 0, 0, 0);
        }
        s->most = 0;
    }
}

/* ---- ordinary mouse input in precision mode: made-up fingers ---- */

static void touchpad_make_fingers(TouchpadState *s, int n)
{
    for (int i = 0; i < FINGERS; i++) {
        s->fingers[i].down = i < n;
        if (i < n) {
            s->fingers[i].x = MAX_X / 2 + i * 20 * UNITS_PER_MM;
            s->fingers[i].y = MAX_Y / 2;
        }
    }
    s->made_up = n;
    touchpad_send_touch(s);
}

static void touchpad_mouse_moves_fingers(TouchpadState *s)
{
    int dx = s->rel_x, dy = s->rel_y, n = 1;

    if (s->wheel || s->pan || s->mouse_buttons & 2) {
        dx += s->pan * SCROLL_UNITS;
        dy -= s->wheel * SCROLL_UNITS;
        n = 2;
    }
    if (touchpad_down(s) > s->made_up) {
        return;                         /* real fingers are on the pad */
    }
    if (n != s->made_up) {
        if (s->made_up) {
            touchpad_make_fingers(s, 0);
        }
        touchpad_make_fingers(s, n);
    }
    for (int i = 0; i < n; i++) {
        Finger *f = &s->fingers[i];

        if (f->x + dx < 0 || f->x + dx > MAX_X ||
            f->y + dy < 0 || f->y + dy > MAX_Y) {
            /* lift them and go on from the middle */
            touchpad_make_fingers(s, 0);
            touchpad_make_fingers(s, n);
            break;
        }
    }
    for (int i = 0; i < n; i++) {
        s->fingers[i].x = MAX(0, MIN(MAX_X, s->fingers[i].x + dx));
        s->fingers[i].y = MAX(0, MIN(MAX_Y, s->fingers[i].y + dy));
    }
    timer_mod(s->lift, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + LIFT_MS);
}

static void touchpad_lift(void *opaque)
{
    TouchpadState *s = opaque;

    if (s->made_up && s->mouse_buttons) {
        timer_mod(s->lift, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + LIFT_MS);
    } else if (s->made_up) {
        touchpad_make_fingers(s, 0);
    }
}

/* ---- input ---- */

static void touchpad_update(TouchpadState *s)
{
    bool mouse = s->rel_x || s->rel_y || s->wheel || s->pan;

    if (s->mode == MODE_PRECISION) {
        if (mouse || (s->mouse_buttons && !touchpad_down(s))) {
            touchpad_mouse_moves_fingers(s);
        }
        touchpad_send_touch(s);
        if (touchpad_down(s)) {
            timer_mod(s->frame, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
                                FRAME_MS);
        }
    } else {
        touchpad_gesture(s);
        if (mouse) {
            touchpad_send_mouse(s, s->buttons_sent, s->rel_x, s->rel_y,
                                s->wheel, s->pan);
        }
    }
    s->rel_x = s->rel_y = s->wheel = s->pan = 0;
}

/* a pad reports for as long as it is touched, moving or not */
static void touchpad_frame(void *opaque)
{
    TouchpadState *s = opaque;

    if (s->mode == MODE_PRECISION && touchpad_down(s)) {
        touchpad_send_touch(s);
        timer_mod(s->frame, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + FRAME_MS);
    }
}

static void touchpad_mtt(TouchpadState *s, InputMultiTouchEvent *e)
{
    Finger *f;

    if (e->slot < 0 || e->slot >= FINGERS) {
        return;
    }
    if (s->made_up) {
        touchpad_make_fingers(s, 0);
    }
    f = &s->fingers[e->slot];
    switch (e->type) {
    case INPUT_MULTI_TOUCH_TYPE_BEGIN:
        f->down = true;
        break;
    case INPUT_MULTI_TOUCH_TYPE_CANCEL:
        f->cancelled = true;
        /* fall through */
    case INPUT_MULTI_TOUCH_TYPE_END:
        f->down = false;
        break;
    case INPUT_MULTI_TOUCH_TYPE_DATA:
        if (e->axis == INPUT_AXIS_X) {
            f->x = qemu_input_scale_axis(e->value, INPUT_EVENT_ABS_MIN,
                                         INPUT_EVENT_ABS_MAX, 0, MAX_X);
            f->x = MAX(0, MIN(MAX_X, f->x));
        } else {
            f->y = qemu_input_scale_axis(e->value, INPUT_EVENT_ABS_MIN,
                                         INPUT_EVENT_ABS_MAX, 0, MAX_Y);
            f->y = MAX(0, MIN(MAX_Y, f->y));
        }
        break;
    default:
        break;
    }
}

static void touchpad_input_event(DeviceState *dev, QemuConsole *src,
                                 QemuInputEvent *evt)
{
    TouchpadState *s = I2C_HID_TOUCHPAD(dev);
    uint8_t bit = 0;

    switch (evt->type) {
    case INPUT_EVENT_KIND_MTT:
        touchpad_mtt(s, &evt->mtt);
        break;
    case INPUT_EVENT_KIND_REL:
        *(evt->rel.axis == INPUT_AXIS_X ? &s->rel_x : &s->rel_y) +=
            evt->rel.value;
        break;
    case INPUT_EVENT_KIND_BTN:
        switch (evt->btn.button) {
        case INPUT_BUTTON_LEFT:
            bit = 1;
            break;
        case INPUT_BUTTON_RIGHT:
            bit = 2;
            break;
        case INPUT_BUTTON_MIDDLE:
            bit = 4;
            break;
        case INPUT_BUTTON_WHEEL_UP:
            s->wheel += evt->btn.down;
            break;
        case INPUT_BUTTON_WHEEL_DOWN:
            s->wheel -= evt->btn.down;
            break;
        case INPUT_BUTTON_WHEEL_RIGHT:
            s->pan += evt->btn.down;
            break;
        case INPUT_BUTTON_WHEEL_LEFT:
            s->pan -= evt->btn.down;
            break;
        default:
            break;
        }
        s->mouse_buttons = evt->btn.down ? s->mouse_buttons | bit :
                                           s->mouse_buttons & ~bit;
        break;
    default:
        break;
    }
}

static void touchpad_input_sync(DeviceState *dev)
{
    touchpad_update(I2C_HID_TOUCHPAD(dev));
}

static const QemuInputHandler touch_handler = {
    .name = "I2C HID touchpad (touches only)",
    .mask = INPUT_EVENT_MASK_MTT,
    .event = touchpad_input_event,
    .sync = touchpad_input_sync,
};

static const QemuInputHandler touch_and_mouse_handler = {
    .name = "I2C HID touchpad",
    .mask = INPUT_EVENT_MASK_MTT | INPUT_EVENT_MASK_REL | INPUT_EVENT_MASK_BTN,
    .event = touchpad_input_event,
    .sync = touchpad_input_sync,
};

/* ---- HID over I2C ---- */

static void touchpad_set_awake(TouchpadState *s, bool awake)
{
    if (awake == s->awake) {
        return;
    }
    s->awake = awake;
    if (!awake) {
        touchpad_clear(s);
        touchpad_update_irq(s);
    }
    if (s->pointer) {
        if (awake) {
            qemu_input_handler_activate(s->input);
        } else {
            qemu_input_handler_deactivate(s->input);
        }
    }
}

static void touchpad_hid_reset(TouchpadState *s)
{
    touchpad_clear(s);
    s->mode = MODE_MOUSE;
    s->switches = 3;
    s->buttons_sent = 0;
    s->click = false;
    s->most = 0;
    s->made_up = 0;
    memset(s->fingers, 0, sizeof(s->fingers));
}

static void touchpad_reply(TouchpadState *s, const void *data, int length)
{
    memcpy(s->out, data, length);
    s->out_length = length;
}

static void touchpad_get_report(TouchpadState *s, uint8_t id)
{
    uint8_t r[4] = { 4, 0, id };

    switch (id) {
    case REPORT_INPUT_MODE:
        r[3] = s->mode;
        break;
    case REPORT_CAPS:
        r[3] = FINGERS;         /* type 0: the whole pad is the button */
        break;
    case REPORT_SWITCH:
        r[3] = s->switches;
        break;
    default:
        r[0] = 0;
        break;
    }
    touchpad_reply(s, r, sizeof(r));
}

static void touchpad_set_report(TouchpadState *s, const uint8_t *r, int length)
{
    /* length, id, value */
    if (length < 4) {
        return;
    }
    switch (r[2]) {
    case REPORT_INPUT_MODE:
        s->mode = r[3] == MODE_PRECISION ? MODE_PRECISION : MODE_MOUSE;
        break;
    case REPORT_SWITCH:
        s->switches = r[3] & 3;
        break;
    default:
        break;
    }
}

/* what was written: a register to read from, or a command */
static void touchpad_command(TouchpadState *s)
{
    const uint8_t *p = s->in;
    int n = s->in_length, at = 4;
    uint8_t id;

    s->in_length = 0;
    switch (n < 2 ? -1 : lduw_le_p(p)) {
    case REG_HID_DESC: {
        uint16_t d[15] = {
            30, 0x0100, sizeof(report_desc), REG_REPORT_DESC, REG_INPUT,
            MAX_REPORT, REG_OUTPUT, 0, REG_COMMAND, REG_DATA,
            0x0627 /* vendor */, 0x0050 /* product */, 0x0100 /* version */,
        };
        for (int i = 0; i < ARRAY_SIZE(d); i++) {
            d[i] = cpu_to_le16(d[i]);
        }
        touchpad_reply(s, d, sizeof(d));
        break;
    }
    case REG_REPORT_DESC:
        touchpad_reply(s, report_desc, sizeof(report_desc));
        break;
    case REG_COMMAND:
        if (n < 4) {
            break;
        }
        id = p[2] & 0x0f;
        if (id == 0x0f && n > 4) {
            id = p[at++];
        }
        switch (p[3] & 0x0f) {
        case CMD_RESET:
            touchpad_hid_reset(s);
            touchpad_set_awake(s, true);
            touchpad_queue(s, NULL, 0);
            break;
        case CMD_GET_REPORT:
            touchpad_get_report(s, id);
            break;
        case CMD_SET_REPORT:
            at += 2;                    /* the data register */
            touchpad_set_report(s, p + at, n - at);
            break;
        case CMD_SET_POWER:
            touchpad_set_awake(s, !(p[2] & 3));
            break;
        default:
            qemu_log_mask(LOG_UNIMP, "i2c-hid-touchpad: command %u\n", p[3]);
            break;
        }
        break;
    default:
        break;
    }
}

static int touchpad_event(I2CSlave *i2c, enum i2c_event event)
{
    TouchpadState *s = I2C_HID_TOUCHPAD(i2c);

    switch (event) {
    case I2C_START_SEND:
        s->in_length = 0;
        break;
    case I2C_START_RECV:
        s->out_at = s->out_length = 0;
        if (s->in_length && lduw_le_p(s->in) != REG_INPUT) {
            touchpad_command(s);
        } else if (s->count) {
            Report *r = &s->queue[s->head];

            touchpad_reply(s, r->data, MAX(r->length, 2));
            s->head = (s->head + 1) % QUEUE;
            s->count--;
        }
        s->in_length = 0;
        break;
    case I2C_FINISH:
        if (s->in_length) {
            touchpad_command(s);
        }
        touchpad_update_irq(s);
        break;
    default:
        break;
    }
    return 0;
}

static int touchpad_send(I2CSlave *i2c, uint8_t data)
{
    TouchpadState *s = I2C_HID_TOUCHPAD(i2c);

    if (s->in_length == sizeof(s->in)) {
        return -1;
    }
    s->in[s->in_length++] = data;
    return 0;
}

static uint8_t touchpad_recv(I2CSlave *i2c)
{
    TouchpadState *s = I2C_HID_TOUCHPAD(i2c);

    return s->out_at < s->out_length ? s->out[s->out_at++] : 0;
}

/* ---- the device ---- */

static void touchpad_build_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    TouchpadState *s = I2C_HID_TOUCHPAD(adev);
    Object *o = OBJECT(qdev_get_parent_bus(DEVICE(s))->parent);
    g_autofree char *path = NULL;
    uint32_t irq = s->isa_irq;
    uint8_t functions = 3, none = 0;
    Aml *dev, *crs, *method, *hid, *fn;

    /* a PCI controller, or one ACPI describes itself (acpi-i2c) */
    while (o && !object_dynamic_cast(o, TYPE_PCI_DEVICE) &&
           !object_property_find(o, "acpi-path")) {
        o = o->parent;
    }
    if (!o) {
        return;                 /* not on a controller ACPI describes */
    }
    path = object_dynamic_cast(o, TYPE_PCI_DEVICE) ?
        acpi_laptop_pci_path(PCI_DEVICE(o)) :
        object_property_get_str(o, "acpi-path", &error_abort);

    dev = aml_device(s->asus ? "ETPD" : "TPD0");
    if (s->asus) {
        /* ids chosen at run time, and an _ADR beside them */
        Aml *ids = aml_package(2);

        aml_append(dev, aml_name_decl("_ADR", aml_int(1)));
        aml_append(dev, aml_name_decl("TPIF", aml_int(1)));
        aml_append(dev, aml_name_decl("TPHI", aml_int(1)));
        aml_append(ids, aml_string("ELAN1201"));
        aml_append(ids, aml_string("ELAN1200"));
        aml_append(dev, aml_name_decl("ETPH", ids));
        method = aml_method("_HID", 0, AML_NOTSERIALIZED);
        aml_append(method, aml_return(aml_derefof(aml_index(
            aml_name("ETPH"), aml_name("TPHI")))));
        aml_append(dev, method);
        method = aml_method("_STA", 0, AML_NOTSERIALIZED);
        fn = aml_if(aml_equal(aml_name("TPIF"), aml_int(1)));
        aml_append(fn, aml_return(aml_int(0x0f)));
        aml_append(method, fn);
        aml_append(method, aml_return(aml_int(0)));
        aml_append(dev, method);
    } else {
        aml_append(dev, aml_name_decl("_HID", aml_string("QEMU0050")));
        aml_append(dev, aml_name_decl("_STA", aml_int(0x0f)));
    }
    aml_append(dev, aml_name_decl("_CID", aml_string("PNP0C50")));
    aml_append(dev, aml_name_decl("_UID", aml_int(1)));
    crs = aml_resource_template();
    aml_append(crs, aml_i2c_serial_bus_device_speed(I2C_SLAVE(s)->address,
                                                    s->speed, path));
    if (s->gpio >= 0) {
        Object *gpio = object_resolve_path_type("", TYPE_AMD_GPIO, NULL);
        g_autofree char *gpio_path =
            object_property_get_str(gpio, "acpi-path", &error_abort);
        uint32_t pin = s->gpio;

        /* as an AMD laptop's touchpad has it */
        aml_append(crs, aml_gpio_int(AML_CONSUMER, AML_LEVEL, AML_ACTIVE_LOW,
                                     AML_EXCLUSIVE_AND_WAKE, AML_PULL_UP, 0,
                                     &pin, 1, gpio_path, NULL, 0));
    } else {
        aml_append(crs, aml_interrupt(AML_CONSUMER, AML_LEVEL,
                                      AML_ACTIVE_HIGH, AML_EXCLUSIVE, &irq, 1));
    }
    aml_append(dev, aml_name_decl("_CRS", crs));

    /* function 1: the address of the HID descriptor */
    method = aml_method("_DSM", 4, AML_SERIALIZED);
    hid = aml_if(aml_equal(aml_arg(0),
                 aml_touuid("3CDFF6F7-4267-4555-AD05-B30A3D8938DE")));
    fn = aml_if(aml_equal(aml_arg(2), aml_int(0)));
    aml_append(fn, aml_return(aml_buffer(1, &functions)));
    aml_append(hid, fn);
    fn = aml_if(aml_equal(aml_arg(2), aml_int(1)));
    aml_append(fn, aml_return(aml_int(REG_HID_DESC)));
    aml_append(hid, fn);
    aml_append(method, hid);
    aml_append(method, aml_return(aml_buffer(1, &none)));
    aml_append(dev, method);
    aml_append(scope, dev);
}

static void touchpad_realize(DeviceState *dev, Error **errp)
{
    TouchpadState *s = I2C_HID_TOUCHPAD(dev);
    Object *isa = object_resolve_path_type("", TYPE_ISA_BUS, NULL);

    if (!acpi_laptop_only_one(dev, errp)) {
        return;
    }
    if (s->gpio >= 0) {
        Object *gpio = object_resolve_path_type("", TYPE_AMD_GPIO, NULL);

        if (!gpio) {
            error_setg(errp, "gpio=%d needs an amd-gpio device, given "
                       "before this one", s->gpio);
            return;
        }
        if (s->gpio >= AMD_GPIO_PINS || s->gpio == 63) {
            error_setg(errp, "gpio must be a pin of amd-gpio: 0 to %d, "
                       "not 63", AMD_GPIO_PINS - 1);
            return;
        }
        s->irq = qdev_get_gpio_in(DEVICE(gpio), s->gpio);
    } else if (isa && s->isa_irq < ISA_NUM_IRQS) {
        s->irq = isa_bus_get_irq(ISA_BUS(isa), s->isa_irq);
    }
    s->frame = timer_new_ms(QEMU_CLOCK_VIRTUAL, touchpad_frame, s);
    s->lift = timer_new_ms(QEMU_CLOCK_VIRTUAL, touchpad_lift, s);
    s->input = qemu_input_handler_register(dev, s->pointer ?
                                           &touch_and_mouse_handler :
                                           &touch_handler);
}

static void touchpad_unrealize(DeviceState *dev)
{
    TouchpadState *s = I2C_HID_TOUCHPAD(dev);

    qemu_input_handler_unregister(s->input);
    timer_free(s->frame);
    timer_free(s->lift);
}

static void touchpad_reset(DeviceState *dev)
{
    TouchpadState *s = I2C_HID_TOUCHPAD(dev);

    touchpad_set_awake(s, false);
    touchpad_hid_reset(s);
    s->in_length = s->out_length = s->out_at = 0;
    s->mouse_buttons = 0;
    touchpad_update_irq(s);
}

static bool touchpad_get_button(Object *obj, Error **errp)
{
    return I2C_HID_TOUCHPAD(obj)->button;
}

static void touchpad_set_button(Object *obj, bool value, Error **errp)
{
    TouchpadState *s = I2C_HID_TOUCHPAD(obj);

    if (value != s->button) {
        s->button = value;
        if (DEVICE(s)->realized) {
            touchpad_update(s);
        }
    }
}

static char *touchpad_get_mode(Object *obj, Error **errp)
{
    return g_strdup(I2C_HID_TOUCHPAD(obj)->mode == MODE_PRECISION ?
                    "precision" : "mouse");
}

/* what is on the pad and what is not read yet is not kept */
static int touchpad_post_load(void *opaque, int version_id)
{
    TouchpadState *s = opaque;

    touchpad_clear(s);
    touchpad_update_irq(s);
    if (s->awake && s->pointer) {
        qemu_input_handler_activate(s->input);
    }
    return 0;
}

static const VMStateDescription vmstate_touchpad = {
    .name = TYPE_I2C_HID_TOUCHPAD,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = touchpad_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, TouchpadState),
        VMSTATE_UINT8(mode, TouchpadState),
        VMSTATE_UINT8(switches, TouchpadState),
        VMSTATE_BOOL(awake, TouchpadState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property touchpad_properties[] = {
    DEFINE_PROP_UINT8("irq", TouchpadState, isa_irq, 5),
    DEFINE_PROP_INT32("gpio", TouchpadState, gpio, -1),
    DEFINE_PROP_BOOL("asus", TouchpadState, asus, false),
    DEFINE_PROP_UINT32("speed", TouchpadState, speed, 100000),
    DEFINE_PROP_BOOL("pointer", TouchpadState, pointer, true),
};

static void touchpad_instance_init(Object *obj)
{
    object_property_set_uint(obj, "address", 0x2c, &error_abort);
}

static void touchpad_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *k = I2C_SLAVE_CLASS(klass);

    k->event = touchpad_event;
    k->send = touchpad_send;
    k->recv = touchpad_recv;
    dc->desc = "HID over I2C precision touchpad";
    dc->realize = touchpad_realize;
    dc->unrealize = touchpad_unrealize;
    dc->vmsd = &vmstate_touchpad;
    device_class_set_legacy_reset(dc, touchpad_reset);
    device_class_set_props(dc, touchpad_properties);
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = touchpad_build_aml;

    object_class_property_add_bool(klass, "button", touchpad_get_button,
                                   touchpad_set_button);
    object_class_property_set_description(klass, "button",
                                          "the pad is pressed down");
    object_class_property_add_str(klass, "mode", touchpad_get_mode, NULL);
    object_class_property_set_description(klass, "mode",
        "mouse or precision, as the guest chose");
}

static const TypeInfo touchpad_info = {
    .name = TYPE_I2C_HID_TOUCHPAD,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(TouchpadState),
    .instance_init = touchpad_instance_init,
    .class_init = touchpad_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_ACPI_DEV_AML_IF },
        { }
    },
};

static void touchpad_register_types(void)
{
    type_register_static(&touchpad_info);
}

type_init(touchpad_register_types)
