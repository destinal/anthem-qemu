/*
 * ACPI embedded controller (PNP0C09, ports 0x62/0x66) of a laptop, with a battery, an AC adapter and a lid whose methods
 * read its address space, as real firmware has them. Written from the ACPI specification 6.5, chapter 12. It is strict:
 * it counts what a real controller would lose.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/acpi/laptop.h"
#include "hw/core/qdev-properties.h"
#include "qemu/module.h"

#define TYPE_ACPI_EC "acpi-ec"
OBJECT_DECLARE_SIMPLE_TYPE(AcpiEcState, ACPI_EC)

enum { OBF = 1, IBF = 2, CMD = 8, BURST = 16, SCI_EVT = 32 };
enum { RD_EC = 0x80, WR_EC = 0x81, BE_EC = 0x82, BD_EC = 0x83, QR_EC = 0x84 };

/* the address space */
enum {
    A_FLAGS = 0x00,     /* bit 0 AC, bit 1 battery there, bit 2 lid open */
    A_STATE = 0x10, A_RATE = 0x12, A_REMAINING = 0x14, A_VOLTAGE = 0x16,
    A_DESIGN = 0x18, A_FULL = 0x1a, A_CYCLES = 0x1c,
    A_SCRATCH = 0x80,   /* AML's own: _Q methods count themselves here */
};
/* query numbers */
enum { Q_AC = 0x50, Q_BAT = 0x60, Q_BATINFO = 0x61, Q_LID = 0x2a, Q_COUNT = 0xa0, Q_SLOW = 0x7f };

struct AcpiEcState {
    ISADevice parent_obj;
    MemoryRegion io_data, io_cmd;
    QEMUTimer *timer;

    uint8_t status, in, out, last_cmd, addr;
    int step;                       /* data bytes of the running command taken */
    bool out_next;                  /* the timer's turn: hand out `out` */
    uint8_t ram[256], queue[16];
    int queued;

    bool ac, present, lid;
    uint32_t charge, full, design, voltage, rate, cycles;
    uint32_t answer_us;
    uint32_t reads, writes, queries, wrong, polls;
};

static uint32_t remaining(AcpiEcState *s) { return s->full * s->charge / 100; }

static void refresh(AcpiEcState *s)
{
    bool charging = s->ac && s->charge < 100;
    const struct { int at; uint32_t v; } w[] = {
        { A_STATE, !s->ac ? 1 | (s->charge <= 4 ? 4 : 0) : charging ? 2 : 0 },
        { A_RATE, s->ac && !charging ? 0 : s->rate }, { A_REMAINING, remaining(s) },
        { A_VOLTAGE, s->voltage }, { A_DESIGN, s->design }, { A_FULL, s->full },
        { A_CYCLES, s->cycles },
    };

    s->ram[A_FLAGS] = s->ac | s->present << 1 | s->lid << 2;
    for (int i = 0; i < ARRAY_SIZE(w); i++) {
        stw_le_p(s->ram + w[i].at, s->present ? w[i].v : 0);
    }
}

/* the controller's SCI: IBF went 0, OBF went 1 or an event came (12.6.2) */
static void sci(AcpiEcState *s)
{
    acpi_laptop_event(DEVICE(s), ACPI_EC_STATUS);
}

static void wrong(AcpiEcState *s, const char *what, uint8_t v)
{
    s->wrong++;
    qemu_log_mask(LOG_GUEST_ERROR, "acpi-ec: %s (0x%02x, last command 0x%02x, step %d)\n", what, v, s->last_cmd, s->step);
}

static void events(AcpiEcState *s)
{
    bool up = s->queued;
    bool was = s->status & SCI_EVT;

    s->status = up ? s->status | SCI_EVT : s->status & ~SCI_EVT;
    if (up && !was) {
        sci(s);
    }
}

static void add_event(AcpiEcState *s, uint8_t q)
{
    if (DEVICE(s)->realized && s->queued < ARRAY_SIZE(s->queue)) {
        s->queue[s->queued++] = q;
        events(s);
    }
}

static void later(AcpiEcState *s, uint32_t us)
{
    timer_mod(s->timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + us);
}

static void answer(AcpiEcState *s, uint8_t v)
{
    s->out = v;
    s->out_next = true;
    later(s, s->answer_us);
}

/* the controller's firmware: takes the byte out of the input buffer, or hands out an answer */
static void ec_tick(void *opaque)
{
    AcpiEcState *s = opaque;
    uint8_t v = s->in, q;

    if (s->out_next) {
        s->out_next = false;
        s->status |= OBF;
        sci(s);
        return;
    }
    if (!(s->status & IBF)) {
        return;
    }
    s->status &= ~IBF;
    if (s->status & CMD) {
        if (s->step) {
            wrong(s, "a command inside another", v);
        }
        s->last_cmd = v;
        s->step = 0;
        switch (v) {
        case RD_EC:
        case WR_EC:
            s->step = 1;
            break;
        case BE_EC:
            s->status |= BURST;
            answer(s, 0x90);
            break;
        case BD_EC:
            s->status &= ~BURST;
            break;
        case QR_EC:
            s->queries++;
            q = s->queued ? s->queue[0] : 0;
            if (s->queued) {
                memmove(s->queue, s->queue + 1, --s->queued);
            }
            events(s);
            answer(s, q);
            break;
        default:
            wrong(s, "no such command", v);
        }
    } else if (s->step == 1) {
        s->addr = v;
        if (s->last_cmd == RD_EC) {
            refresh(s);
            s->reads++;
            s->step = 0;
            answer(s, s->ram[v]);
        } else {
            s->step = 2;
        }
    } else if (s->step == 2) {
        s->writes++;
        s->ram[s->addr] = v;
        s->step = 0;
    } else {
        wrong(s, "data without a command", v);
    }
    sci(s);
}

static void ec_in(AcpiEcState *s, uint8_t v, bool command)
{
    if (s->status & IBF) {
        wrong(s, "written while the input buffer is full", v);
        return;
    }
    if (command && (s->status & OBF)) {
        wrong(s, "a command with an answer still waiting", v);
    }
    if (s->out_next) {
        wrong(s, "written before the answer was taken", v);
    }
    s->in = v;
    s->status = (s->status & ~CMD) | IBF | (command ? CMD : 0);
    if (!s->out_next) {
        later(s, s->answer_us);
    }
}

static uint64_t cmd_read(void *opaque, hwaddr a, unsigned size)
{
    AcpiEcState *s = opaque;

    s->polls++;
    return s->status;
}

static void cmd_write(void *opaque, hwaddr a, uint64_t v, unsigned size) { ec_in(opaque, v, true); }

static uint64_t data_read(void *opaque, hwaddr a, unsigned size)
{
    AcpiEcState *s = opaque;

    if (!(s->status & OBF)) {
        wrong(s, "read without an answer", s->out);
    }
    s->status &= ~OBF;
    if (s->status & IBF) {      /* a byte came in while the late answer was on its way */
        later(s, s->answer_us);
    }
    return s->out;
}

static void data_write(void *opaque, hwaddr a, uint64_t v, unsigned size) { ec_in(opaque, v, false); }

static const MemoryRegionOps data_ops = {
    .read = data_read, .write = data_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};
static const MemoryRegionOps cmd_ops = {
    .read = cmd_read, .write = cmd_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* ---- AML ---- */

/* To be appended to the device once its body is complete: aml_append() copies */
static Aml *query(int number)
{
    g_autofree char *name = g_strdup_printf("_Q%02X", number);

    /* the counter is read, changed and written: two at a time (Linux runs them so) would lose one */
    return aml_method(name, 0, number == Q_COUNT ? AML_SERIALIZED : AML_NOTSERIALIZED);
}

static void notify(Aml *m, const char *path, int code)
{
    aml_append(m, aml_notify(aml_name("%s", path), aml_int(code)));
}

/* Zero (or `without`) as long as nobody has told the firmware that the controller can be used */
static void guard(Aml *m, const char *ec, Aml *without)
{
    Aml *i = aml_if(aml_equal(aml_name("%s.ECOK", ec), aml_int(0)));

    aml_append(i, aml_return(without));
    aml_append(m, i);
}

static void ec_build_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    ISADevice *isa = ISA_DEVICE(adev);
    g_autofree char *ec = acpi_laptop_path(isa, "EC0"), *bat = acpi_laptop_path(isa, "BAT0");
    g_autofree char *adp = acpi_laptop_path(isa, "ADP1"), *lid = acpi_laptop_path(isa, "LID0");
    static const struct { const char *name; int at, bits; } fields[] = {
        { "ACON", 0, 1 }, { "BPRS", 1, 1 }, { "LIDO", 2, 1 }, { "BSTS", A_STATE * 8, 16 }, { "BRAT", A_RATE * 8, 16 },
        { "BRE0", A_REMAINING * 8, 8 }, { "BRE1", A_REMAINING * 8 + 8, 8 },     /* two bytes put together, as laptop firmware does */
        { "BVOL", A_VOLTAGE * 8, 16 }, { "BDSG", A_DESIGN * 8, 16 }, { "BFUL", A_FULL * 8, 16 }, { "BCYC", A_CYCLES * 8, 16 },
        { "SCNT", A_SCRATCH * 8, 8 }, { "SCSL", A_SCRATCH * 8 + 8, 8 },
    };
    static const struct { int index; const char *field; } info[] = {
        { 2, "BDSG" }, { 3, "BFUL" }, { 5, "BVOL" }, { 8, "BCYC" },
    };
    Aml *dev = aml_device("EC0"), *crs = aml_resource_template(), *field, *m, *i, *p;
    int at = 0;

    aml_append(dev, aml_name_decl("_HID", aml_eisaid("PNP0C09")));
    aml_append(dev, aml_name_decl("_UID", aml_int(0)));
    aml_append(dev, aml_name_decl("_GPE", aml_int(ctz32(ACPI_EC_STATUS))));
    aml_append(crs, aml_io(AML_DECODE16, 0x62, 0x62, 0, 1));
    aml_append(crs, aml_io(AML_DECODE16, 0x66, 0x66, 0, 1));
    aml_append(dev, aml_name_decl("_CRS", crs));
    aml_append(dev, aml_name_decl("ECOK", aml_int(0)));
    m = aml_method("_REG", 2, AML_NOTSERIALIZED);
    i = aml_if(aml_equal(aml_arg(0), aml_int(3)));
    aml_append(i, aml_store(aml_arg(1), aml_name("ECOK")));
    aml_append(m, i);
    aml_append(dev, m);
    aml_append(dev, aml_operation_region("ERAM", AML_AS_EMBEDDED_CTRL, aml_int(0), 0xff));
    field = aml_field("ERAM", AML_BYTE_ACC, AML_NOLOCK, AML_PRESERVE);
    for (int k = 0; k < ARRAY_SIZE(fields); k++) {
        if (fields[k].at > at) {
            aml_append(field, aml_reserved_field(fields[k].at - at));
        }
        aml_append(field, aml_named_field(fields[k].name, fields[k].bits));
        at = fields[k].at + fields[k].bits;
    }
    aml_append(dev, field);

    m = query(Q_AC);
    notify(m, adp, 0x80);
    notify(m, bat, 0x80);
    aml_append(dev, m);
    m = query(Q_BAT);
    notify(m, bat, 0x80);
    aml_append(dev, m);
    m = query(Q_BATINFO);
    notify(m, bat, 0x81);
    aml_append(dev, m);
    m = query(Q_LID);
    notify(m, lid, 0x80);
    aml_append(dev, m);
    m = query(Q_COUNT);
    aml_append(m, aml_store(aml_add(aml_name("SCNT"), aml_int(1), NULL), aml_name("SCNT")));
    aml_append(dev, m);
    m = query(Q_SLOW);
    aml_append(m, aml_sleep(3000));
    aml_append(m, aml_store(aml_add(aml_name("SCSL"), aml_int(1), NULL), aml_name("SCSL")));
    aml_append(dev, m);
    aml_append(scope, dev);

    dev = aml_device("BAT0");
    aml_append(dev, aml_name_decl("_HID", aml_eisaid("PNP0C0A")));
    aml_append(dev, aml_name_decl("_UID", aml_int(1)));
    m = aml_method("_STA", 0, AML_NOTSERIALIZED);
    guard(m, ec, aml_int(0x0f));
    i = aml_if(aml_name("%s.BPRS", ec));
    aml_append(i, aml_return(aml_int(0x1f)));
    aml_append(m, i);
    aml_append(m, aml_return(aml_int(0x0f)));
    aml_append(dev, m);
    p = aml_package(20);
    for (int k = 0; k < 16; k++) {
        aml_append(p, aml_int(k == 1 || k == 4 ? 1 : 0));      /* mAh and mA; rechargeable */
    }
    aml_append(p, aml_string("EC battery"));
    aml_append(p, aml_string("1"));
    aml_append(p, aml_string("LION"));
    aml_append(p, aml_string("TEST"));
    aml_append(dev, aml_name_decl("PBIX", p));
    m = aml_method("_BIX", 0, AML_SERIALIZED);
    for (int k = 0; k < ARRAY_SIZE(info); k++) {
        aml_append(m, aml_store(aml_name("%s.%s", ec, info[k].field), aml_index(aml_name("PBIX"), aml_int(info[k].index))));
    }
    aml_append(m, aml_return(aml_name("PBIX")));
    aml_append(dev, m);
    p = aml_package(4);
    for (int k = 0; k < 4; k++) {
        aml_append(p, aml_int(0));
    }
    aml_append(dev, aml_name_decl("PBST", p));
    m = aml_method("_BST", 0, AML_SERIALIZED);
    aml_append(m, aml_store(aml_name("%s.BSTS", ec), aml_index(aml_name("PBST"), aml_int(0))));
    aml_append(m, aml_store(aml_name("%s.BRAT", ec), aml_index(aml_name("PBST"), aml_int(1))));
    aml_append(m, aml_store(aml_or(aml_name("%s.BRE0", ec), aml_shiftleft(aml_name("%s.BRE1", ec), aml_int(8)), NULL),
                            aml_index(aml_name("PBST"), aml_int(2))));
    aml_append(m, aml_store(aml_name("%s.BVOL", ec), aml_index(aml_name("PBST"), aml_int(3))));
    aml_append(m, aml_return(aml_name("PBST")));
    aml_append(dev, m);
    aml_append(scope, dev);

    dev = aml_device("ADP1");
    aml_append(dev, aml_name_decl("_HID", aml_string("ACPI0003")));
    m = aml_method("_PSR", 0, AML_NOTSERIALIZED);
    guard(m, ec, aml_int(1));
    aml_append(m, aml_return(aml_name("%s.ACON", ec)));
    aml_append(dev, m);
    aml_append(scope, dev);

    dev = aml_device("LID0");
    aml_append(dev, aml_name_decl("_HID", aml_eisaid("PNP0C0D")));
    m = aml_method("_LID", 0, AML_NOTSERIALIZED);
    guard(m, ec, aml_int(1));
    aml_append(m, aml_return(aml_name("%s.LIDO", ec)));
    aml_append(dev, m);
    aml_append(scope, dev);
}

/* ---- properties ---- */

static void ec_event(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    uint32_t q;

    if (visit_type_uint32(v, name, &q, errp)) {
        if (q > 255) {
            error_setg(errp, "a query number has 8 bits");
        } else {
            add_event(ACPI_EC(obj), q);
        }
    }
}

static const struct EcNumber { const char *name; size_t offset; int event; } numbers[] = {
#define N(name, field, event) { name, offsetof(AcpiEcState, field), event }
    N("charge", charge, Q_BAT), N("rate", rate, Q_BAT), N("voltage", voltage, Q_BAT), N("full", full, Q_BATINFO),
    N("design", design, Q_BATINFO), N("cycles", cycles, Q_BATINFO), N("answer-us", answer_us, 0),
    N("reads", reads, -1), N("writes", writes, -1), N("queries", queries, -1), N("wrong", wrong, -1), N("polls", polls, -1),
#undef N
};

static void number_get(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    visit_type_uint32(v, name, (uint32_t *)((char *)ACPI_EC(obj) + ((const struct EcNumber *)opaque)->offset), errp);
}

static void number_set(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    const struct EcNumber *n = opaque;

    if (visit_type_uint32(v, name, (uint32_t *)((char *)ACPI_EC(obj) + n->offset), errp) && n->event) {
        add_event(ACPI_EC(obj), n->event);
    }
}

#define SWITCH(field, number)                                                  \
static bool field##_get(Object *obj, Error **errp) { return ACPI_EC(obj)->field; } \
static void field##_set(Object *obj, bool v, Error **errp)                     \
{                                                                              \
    if (v != ACPI_EC(obj)->field) {                                            \
        ACPI_EC(obj)->field = v;                                               \
        add_event(ACPI_EC(obj), number);                                       \
    }                                                                          \
}
SWITCH(ac, Q_AC)
SWITCH(present, Q_BATINFO)
SWITCH(lid, Q_LID)

static char *scratch_get(Object *obj, Error **errp)
{
    AcpiEcState *s = ACPI_EC(obj);

    return g_strdup_printf("count %u slow %u", s->ram[A_SCRATCH], s->ram[A_SCRATCH + 1]);
}

static void ec_initfn(Object *obj)
{
    AcpiEcState *s = ACPI_EC(obj);

    s->ac = s->present = s->lid = true;
    s->charge = 75;
    s->full = 4000;
    s->design = 5000;
    s->voltage = 11400;
    s->rate = 1500;
    s->cycles = 42;
    s->answer_us = 100;
}

static void ec_reset(DeviceState *dev)
{
    AcpiEcState *s = ACPI_EC(dev);

    s->status = 0;
    s->step = 0;
    s->out_next = false;
    timer_del(s->timer);
    events(s);
}

static void ec_realize(DeviceState *dev, Error **errp)
{
    AcpiEcState *s = ACPI_EC(dev);

    if (!acpi_laptop_only_one(dev, errp)) {
        return;
    }
    s->timer = timer_new_us(QEMU_CLOCK_VIRTUAL, ec_tick, s);
    memory_region_init_io(&s->io_data, OBJECT(s), &data_ops, s, "acpi-ec-data", 1);
    memory_region_init_io(&s->io_cmd, OBJECT(s), &cmd_ops, s, "acpi-ec-command", 1);
    isa_register_ioport(ISA_DEVICE(dev), &s->io_data, 0x62);
    isa_register_ioport(ISA_DEVICE(dev), &s->io_cmd, 0x66);
}

static void ec_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "ACPI embedded controller with battery, AC adapter and lid (for driver tests)";
    dc->realize = ec_realize;
    device_class_set_legacy_reset(dc, ec_reset);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = ec_build_aml;
    for (int i = 0; i < ARRAY_SIZE(numbers); i++) {
        object_class_property_add(klass, numbers[i].name, "uint32", number_get, numbers[i].event < 0 ? NULL : number_set,
                                  NULL, (void *)&numbers[i]);
    }
    object_class_property_add(klass, "event", "uint32", NULL, ec_event, NULL, NULL);
    object_class_property_add_bool(klass, "ac", ac_get, ac_set);
    object_class_property_add_bool(klass, "present", present_get, present_set);
    object_class_property_add_bool(klass, "lid", lid_get, lid_set);
    object_class_property_add_str(klass, "scratch", scratch_get, NULL);
}

static const TypeInfo ec_info = {
    .name = TYPE_ACPI_EC,
    .parent = TYPE_ISA_DEVICE,
    .instance_size = sizeof(AcpiEcState),
    .instance_init = ec_initfn,
    .class_init = ec_class_init,
    .interfaces = (const InterfaceInfo[]) { { TYPE_ACPI_DEV_AML_IF }, { } },
};

static void ec_register_types(void)
{
    type_register_static(&ec_info);
}

type_init(ec_register_types)
