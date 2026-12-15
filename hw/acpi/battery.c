/*
 * ACPI control method battery (PNP0C0A) whose charge and state the host sets.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/acpi/laptop.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/module.h"

OBJECT_DECLARE_SIMPLE_TYPE(AcpiBatteryState, ACPI_BATTERY)

typedef enum {
    STATE_AUTO, STATE_CHARGING, STATE_DISCHARGING, STATE_IDLE, STATE__MAX
} BatteryMode;

static const char *const mode_names[] = {
    "auto", "charging", "discharging", "idle",
};

/* the registers, 32 bits each, read only. Reading EVNT clears it */
enum {
    R_PRESENT, R_STATE, R_RATE, R_REMAINING, R_VOLTAGE, R_DESIGN, R_FULL,
    R_WARNING, R_LOW, R_CYCLES, R_EVENT, R__MAX
};

static const char *const reg_names[R__MAX] = {
    "PRES", "STAT", "RATE", "REMN", "VOLT", "DESN", "FULL", "WARN", "LOWC",
    "CYCL", "EVNT",
};

/* _BST's state bits */
enum { BST_DISCHARGING = 1, BST_CHARGING = 2, BST_CRITICAL = 4 };
/* bits of the event register, and what they notify */
enum { EVENT_STATUS = 1, EVENT_INFO = 2 };
static const uint8_t event_codes[] = { 0x80, 0x81 };

#define BATTERY_NAME "BAT0"

struct AcpiBatteryState {
    ISADevice parent_obj;

    MemoryRegion io;
    uint16_t iobase;

    bool present;
    uint32_t mode;
    uint32_t charge, design, full, discharge_rate, charge_rate, voltage;
    uint32_t low, critical, cycles;
    uint32_t pending;
};

static bool battery_discharging(AcpiBatteryState *s)
{
    return s->mode == STATE_DISCHARGING ||
           (s->mode == STATE_AUTO && !acpi_ac_adapter_online());
}

static bool battery_charging(AcpiBatteryState *s)
{
    return s->mode == STATE_CHARGING ||
           (s->mode == STATE_AUTO && acpi_ac_adapter_online() &&
            s->charge < 100);
}

static uint32_t battery_rate(AcpiBatteryState *s)
{
    return battery_discharging(s) ? s->discharge_rate :
           battery_charging(s) ? s->charge_rate : 0;
}

static uint32_t percent_of_full(AcpiBatteryState *s, uint32_t percent)
{
    return (uint64_t)s->full * percent / 100;
}

static uint64_t battery_read(void *opaque, hwaddr addr, unsigned size)
{
    AcpiBatteryState *s = opaque;
    uint32_t v;

    switch (addr / 4) {
    case R_PRESENT:
        return s->present;
    case R_STATE:
        if (battery_discharging(s)) {
            return BST_DISCHARGING |
                   (s->charge <= s->critical ? BST_CRITICAL : 0);
        }
        return battery_charging(s) ? BST_CHARGING : 0;
    case R_RATE:
        return battery_rate(s);
    case R_REMAINING:
        return percent_of_full(s, s->charge);
    case R_VOLTAGE:
        return s->voltage;
    case R_DESIGN:
        return s->design;
    case R_FULL:
        return s->full;
    case R_WARNING:
        return percent_of_full(s, s->low);
    case R_LOW:
        return percent_of_full(s, s->critical);
    case R_CYCLES:
        return s->cycles;
    case R_EVENT:
        v = s->pending;
        s->pending = 0;
        return v;
    default:
        return 0;
    }
}

static void battery_write(void *opaque, hwaddr addr, uint64_t v, unsigned size)
{
}

static const MemoryRegionOps battery_ops = {
    .read = battery_read,
    .write = battery_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void battery_event(AcpiBatteryState *s, uint32_t events)
{
    if (DEVICE(s)->realized) {
        s->pending |= events;
        acpi_laptop_event(DEVICE(s), ACPI_BATTERY_STATUS);
    }
}

void acpi_battery_ac_changed(void)
{
    Object *o = object_resolve_path_type("", TYPE_ACPI_BATTERY, NULL);

    if (o && ACPI_BATTERY(o)->mode == STATE_AUTO) {
        battery_event(ACPI_BATTERY(o), EVENT_STATUS);
    }
}

/* ---- AML ---- */

static void battery_build_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    AcpiBatteryState *s = ACPI_BATTERY(adev);
    g_autofree char *path = acpi_laptop_path(ISA_DEVICE(s), BATTERY_NAME);
    Aml *dev = aml_device(BATTERY_NAME);
    Aml *pkg, *method, *absent;
    /* the elements of _BIX that come from registers; _BIF has them one lower */
    static const struct { uint8_t index, reg; } info[] = {
        { 2, R_DESIGN }, { 3, R_FULL }, { 5, R_VOLTAGE }, { 6, R_WARNING },
        { 7, R_LOW }, { 8, R_CYCLES },
    };

    aml_append(dev, aml_name_decl("_HID", aml_eisaid("PNP0C0A")));
    aml_append(dev, aml_name_decl("_UID", aml_int(1)));
    pkg = aml_package(1);
    aml_append(pkg, aml_name("\\_SB"));
    aml_append(dev, aml_name_decl("_PCL", pkg));
    acpi_laptop_crs(dev, s->iobase, R__MAX);
    acpi_laptop_regs(dev, s->iobase, reg_names, R__MAX);

    method = aml_method("_STA", 0, AML_NOTSERIALIZED);
    absent = aml_if(aml_equal(aml_name("PRES"), aml_int(0)));
    aml_append(absent, aml_return(aml_int(0x0f)));
    aml_append(method, absent);
    aml_append(method, aml_return(aml_int(0x1f)));
    aml_append(dev, method);

    for (int extended = 1; extended >= 0; extended--) {
        const char *buffer = extended ? "PBIX" : "PBIF";
        int elements = extended ? 20 : 13;

        pkg = aml_package(elements);
        if (extended) {
            aml_append(pkg, aml_int(0));        /* revision */
        }
        aml_append(pkg, aml_int(0));            /* unit: mWh and mW */
        aml_append(pkg, aml_int(0));            /* design capacity */
        aml_append(pkg, aml_int(0));            /* last full charge */
        aml_append(pkg, aml_int(1));            /* rechargeable */
        aml_append(pkg, aml_int(0));            /* design voltage */
        aml_append(pkg, aml_int(0));            /* capacity of warning */
        aml_append(pkg, aml_int(0));            /* capacity of low */
        if (extended) {
            aml_append(pkg, aml_int(0));        /* cycles */
            aml_append(pkg, aml_int(95000));    /* accuracy: 95 % */
            aml_append(pkg, aml_int(0xffffffff)); /* max sampling time */
            aml_append(pkg, aml_int(0xffffffff)); /* min sampling time */
            aml_append(pkg, aml_int(0));        /* max averaging interval */
            aml_append(pkg, aml_int(0));        /* min averaging interval */
        }
        aml_append(pkg, aml_int(10));           /* granularity, low-warning */
        aml_append(pkg, aml_int(10));           /* granularity, warning-full */
        aml_append(pkg, aml_string("Emulated battery"));
        aml_append(pkg, aml_string("1"));       /* serial number */
        aml_append(pkg, aml_string("LION"));
        aml_append(pkg, aml_string("QEMU"));
        aml_append(dev, aml_name_decl(buffer, pkg));

        method = aml_method(extended ? "_BIX" : "_BIF", 0, AML_SERIALIZED);
        for (int i = 0; i < ARRAY_SIZE(info); i++) {
            if (!extended && info[i].reg == R_CYCLES) {
                continue;
            }
            aml_append(method,
                aml_store(aml_name("%s", reg_names[info[i].reg]),
                          aml_index(aml_name("%s", buffer),
                                    aml_int(info[i].index - !extended))));
        }
        aml_append(method, aml_return(aml_name("%s", buffer)));
        aml_append(dev, method);
    }

    pkg = aml_package(4);
    for (int i = 0; i < 4; i++) {
        aml_append(pkg, aml_int(0));
    }
    aml_append(dev, aml_name_decl("PBST", pkg));
    method = aml_method("_BST", 0, AML_SERIALIZED);
    for (int i = 0; i < 4; i++) {
        aml_append(method, aml_store(aml_name("%s", reg_names[R_STATE + i]),
                                     aml_index(aml_name("PBST"), aml_int(i))));
    }
    aml_append(method, aml_return(aml_name("PBST")));
    aml_append(dev, method);
    aml_append(scope, dev);

    acpi_laptop_gpe(scope, "_E08", path, reg_names[R_EVENT], event_codes,
                    ARRAY_SIZE(event_codes));
}

/* ---- properties ---- */

static const struct BatteryNumber {
    const char *name;
    size_t offset;
    uint32_t min, max, events;
    const char *description;
} numbers[] = {
#define NUMBER(name_, field, min_, max_, events_, description_)              \
    { name_, offsetof(AcpiBatteryState, field), min_, max_, events_, description_ }
    NUMBER("charge", charge, 0, 100, EVENT_STATUS,
           "percent of full-capacity"),
    NUMBER("design-capacity", design, 1000, 1000000, EVENT_STATUS | EVENT_INFO,
           "mWh"),
    NUMBER("full-capacity", full, 1000, 1000000, EVENT_STATUS | EVENT_INFO,
           "mWh, the last full charge"),
    NUMBER("discharge-rate", discharge_rate, 0, 1000000, EVENT_STATUS, "mW"),
    NUMBER("charge-rate", charge_rate, 0, 1000000, EVENT_STATUS, "mW"),
    NUMBER("voltage", voltage, 1000, 100000, EVENT_STATUS | EVENT_INFO, "mV"),
    NUMBER("low-level", low, 0, 100, EVENT_INFO, "percent"),
    NUMBER("critical-level", critical, 0, 100, EVENT_STATUS | EVENT_INFO,
           "percent"),
    NUMBER("cycles", cycles, 0, 100000, EVENT_INFO, "charge cycles"),
#undef NUMBER
};

static uint32_t *number_field(Object *obj, const struct BatteryNumber *n)
{
    return (uint32_t *)((char *)ACPI_BATTERY(obj) + n->offset);
}

static void battery_get_number(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    visit_type_uint32(v, name, number_field(obj, opaque), errp);
}

static void battery_set_number(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    const struct BatteryNumber *n = opaque;
    uint32_t value, *field = number_field(obj, n);

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    if (value < n->min || value > n->max) {
        error_setg(errp, "%s must be between %u and %u", name, n->min, n->max);
        return;
    }
    if (value != *field) {
        *field = value;
        battery_event(ACPI_BATTERY(obj), n->events);
    }
}

static bool battery_get_present(Object *obj, Error **errp)
{
    return ACPI_BATTERY(obj)->present;
}

static void battery_set_present(Object *obj, bool value, Error **errp)
{
    AcpiBatteryState *s = ACPI_BATTERY(obj);

    if (value != s->present) {
        s->present = value;
        battery_event(s, EVENT_STATUS | EVENT_INFO);
    }
}

static char *battery_get_state(Object *obj, Error **errp)
{
    return g_strdup(mode_names[ACPI_BATTERY(obj)->mode]);
}

static void battery_set_state(Object *obj, const char *value, Error **errp)
{
    AcpiBatteryState *s = ACPI_BATTERY(obj);

    for (int i = 0; i < STATE__MAX; i++) {
        if (!strcmp(value, mode_names[i])) {
            if (i != s->mode) {
                s->mode = i;
                battery_event(s, EVENT_STATUS);
            }
            return;
        }
    }
    error_setg(errp, "state must be auto, charging, discharging or idle");
}

static char *battery_get_status(Object *obj, Error **errp)
{
    AcpiBatteryState *s = ACPI_BATTERY(obj);

    return g_strdup(!s->present ? "absent" :
                    battery_discharging(s) ? "discharging" :
                    battery_charging(s) ? "charging" :
                    s->charge == 100 ? "full" : "idle");
}

static void battery_get_time(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    AcpiBatteryState *s = ACPI_BATTERY(obj);
    uint32_t rate = battery_rate(s), left = percent_of_full(s, s->charge);
    int64_t minutes = -1;

    if (s->present && rate) {
        minutes = (uint64_t)(battery_discharging(s) ? left : s->full - left) *
                  60 / rate;
    }
    visit_type_int64(v, name, &minutes, errp);
}

static void battery_initfn(Object *obj)
{
    AcpiBatteryState *s = ACPI_BATTERY(obj);

    s->present = true;
    s->charge = 80;
    s->design = 57000;
    s->full = 52000;
    s->discharge_rate = 9000;
    s->charge_rate = 30000;
    s->voltage = 11400;
    s->low = 10;
    s->critical = 4;
    s->cycles = 120;
}

static void battery_realize(DeviceState *dev, Error **errp)
{
    AcpiBatteryState *s = ACPI_BATTERY(dev);

    if (!acpi_laptop_only_one(dev, errp)) {
        return;
    }
    memory_region_init_io(&s->io, OBJECT(s), &battery_ops, s, TYPE_ACPI_BATTERY,
                          R__MAX * 4);
    isa_register_ioport(ISA_DEVICE(dev), &s->io, s->iobase);
}

static const VMStateDescription vmstate_battery = {
    .name = TYPE_ACPI_BATTERY,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(present, AcpiBatteryState),
        VMSTATE_UINT32(mode, AcpiBatteryState),
        VMSTATE_UINT32(charge, AcpiBatteryState),
        VMSTATE_UINT32(design, AcpiBatteryState),
        VMSTATE_UINT32(full, AcpiBatteryState),
        VMSTATE_UINT32(discharge_rate, AcpiBatteryState),
        VMSTATE_UINT32(charge_rate, AcpiBatteryState),
        VMSTATE_UINT32(voltage, AcpiBatteryState),
        VMSTATE_UINT32(low, AcpiBatteryState),
        VMSTATE_UINT32(critical, AcpiBatteryState),
        VMSTATE_UINT32(cycles, AcpiBatteryState),
        VMSTATE_UINT32(pending, AcpiBatteryState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property battery_properties[] = {
    DEFINE_PROP_UINT16("iobase", AcpiBatteryState, iobase, 0x580),
};

static void battery_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "ACPI battery";
    dc->realize = battery_realize;
    dc->vmsd = &vmstate_battery;
    device_class_set_props(dc, battery_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = battery_build_aml;

    for (int i = 0; i < ARRAY_SIZE(numbers); i++) {
        object_class_property_add(klass, numbers[i].name, "uint32",
                                  battery_get_number, battery_set_number,
                                  NULL, (void *)&numbers[i]);
        object_class_property_set_description(klass, numbers[i].name,
                                              numbers[i].description);
    }
    object_class_property_add_bool(klass, "present", battery_get_present,
                                   battery_set_present);
    object_class_property_add_str(klass, "state", battery_get_state,
                                  battery_set_state);
    object_class_property_set_description(klass, "state",
        "auto (follows the AC adapter), charging, discharging, idle");
    object_class_property_add_str(klass, "status", battery_get_status, NULL);
    object_class_property_set_description(klass, "status",
        "what the guest is told");
    object_class_property_add(klass, "time-remaining", "int64",
                              battery_get_time, NULL, NULL, NULL);
    object_class_property_set_description(klass, "time-remaining",
        "minutes to empty or to full, -1 if unknown");
}

static const TypeInfo battery_info = {
    .name = TYPE_ACPI_BATTERY,
    .parent = TYPE_ISA_DEVICE,
    .instance_size = sizeof(AcpiBatteryState),
    .instance_init = battery_initfn,
    .class_init = battery_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_ACPI_DEV_AML_IF },
        { }
    },
};

static void battery_register_types(void)
{
    type_register_static(&battery_info);
}

type_init(battery_register_types)
