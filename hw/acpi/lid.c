/*
 * ACPI lid switch (PNP0C0D) and sleep button (PNP0C0E).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/acpi/laptop.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "system/runstate.h"

#define TYPE_ACPI_LID "acpi-lid"
OBJECT_DECLARE_SIMPLE_TYPE(AcpiLidState, ACPI_LID)

#define TYPE_ACPI_SLEEP_BUTTON "acpi-sleep-button"
OBJECT_DECLARE_SIMPLE_TYPE(AcpiSleepButtonState, ACPI_SLEEP_BUTTON)

#define LID_NAME "LID0"
#define SLEEP_BUTTON_NAME "SLPB"

/* the GPE, and S3 as the deepest state it wakes the machine from */
static void can_wake(Aml *dev, int gpe)
{
    Aml *pkg = aml_package(2);

    aml_append(pkg, aml_int(gpe));
    aml_append(pkg, aml_int(3));
    aml_append(dev, aml_name_decl("_PRW", pkg));
}

static void notify_only(Aml *scope, const char *gpe, const char *path)
{
    Aml *gpe_scope = aml_scope("\\_GPE");
    Aml *method = aml_method(gpe, 0, AML_NOTSERIALIZED);

    aml_append(method, aml_notify(aml_name("%s", path), aml_int(0x80)));
    aml_append(gpe_scope, method);
    aml_append(scope, gpe_scope);
}

/* ---- lid ---- */

struct AcpiLidState {
    ISADevice parent_obj;

    MemoryRegion io;
    uint16_t iobase;
    bool open;
};

/* one register, read only: open or not */
static uint64_t lid_read(void *opaque, hwaddr addr, unsigned size)
{
    AcpiLidState *s = opaque;

    return s->open;
}

static void lid_write(void *opaque, hwaddr addr, uint64_t v, unsigned size)
{
}

static const MemoryRegionOps lid_ops = {
    .read = lid_read,
    .write = lid_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void lid_build_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    static const char *const regs[] = { "OPEN" };
    AcpiLidState *s = ACPI_LID(adev);
    g_autofree char *path = acpi_laptop_path(ISA_DEVICE(s), LID_NAME);
    Aml *dev = aml_device(LID_NAME);
    Aml *method;

    aml_append(dev, aml_name_decl("_HID", aml_eisaid("PNP0C0D")));
    aml_append(dev, aml_name_decl("_UID", aml_int(1)));
    aml_append(dev, aml_name_decl("_STA", aml_int(0x0f)));
    acpi_laptop_crs(dev, s->iobase, ARRAY_SIZE(regs));
    acpi_laptop_regs(dev, s->iobase, regs, ARRAY_SIZE(regs));
    method = aml_method("_LID", 0, AML_NOTSERIALIZED);
    aml_append(method, aml_return(aml_name("OPEN")));
    aml_append(dev, method);
    can_wake(dev, 0x0a);
    aml_append(scope, dev);
    notify_only(scope, "_E0A", path);
}

static bool lid_get_open(Object *obj, Error **errp)
{
    return ACPI_LID(obj)->open;
}

static void lid_set_open(Object *obj, bool value, Error **errp)
{
    AcpiLidState *s = ACPI_LID(obj);

    if (value != s->open) {
        s->open = value;
        /* closing the lid does not wake a machine that sleeps */
        if (value || !runstate_check(RUN_STATE_SUSPENDED)) {
            acpi_laptop_event(DEVICE(s), ACPI_LID_STATUS);
        }
    }
}

static void lid_initfn(Object *obj)
{
    ACPI_LID(obj)->open = true;
}

static void lid_realize(DeviceState *dev, Error **errp)
{
    AcpiLidState *s = ACPI_LID(dev);

    if (!acpi_laptop_only_one(dev, errp)) {
        return;
    }
    memory_region_init_io(&s->io, OBJECT(s), &lid_ops, s, TYPE_ACPI_LID, 4);
    isa_register_ioport(ISA_DEVICE(dev), &s->io, s->iobase);
}

static const VMStateDescription vmstate_lid = {
    .name = TYPE_ACPI_LID,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(open, AcpiLidState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property lid_properties[] = {
    DEFINE_PROP_UINT16("iobase", AcpiLidState, iobase, 0x5b4),
};

static void lid_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "ACPI lid switch";
    dc->realize = lid_realize;
    dc->vmsd = &vmstate_lid;
    device_class_set_props(dc, lid_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = lid_build_aml;
    object_class_property_add_bool(klass, "open", lid_get_open, lid_set_open);
    object_class_property_set_description(klass, "open", "off: closed");
}

/* ---- sleep button ---- */

struct AcpiSleepButtonState {
    ISADevice parent_obj;
};

static void sleep_button_build_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    g_autofree char *path = acpi_laptop_path(ISA_DEVICE(adev),
                                             SLEEP_BUTTON_NAME);
    Aml *dev = aml_device(SLEEP_BUTTON_NAME);

    aml_append(dev, aml_name_decl("_HID", aml_eisaid("PNP0C0E")));
    aml_append(dev, aml_name_decl("_UID", aml_int(1)));
    aml_append(dev, aml_name_decl("_STA", aml_int(0x0f)));
    can_wake(dev, 0x0b);
    aml_append(scope, dev);
    notify_only(scope, "_E0B", path);
}

static bool sleep_button_get_press(Object *obj, Error **errp)
{
    return false;
}

static void sleep_button_set_press(Object *obj, bool value, Error **errp)
{
    if (value) {
        acpi_laptop_event(DEVICE(obj), ACPI_SLEEP_BUTTON_STATUS);
    }
}

static void sleep_button_realize(DeviceState *dev, Error **errp)
{
    acpi_laptop_only_one(dev, errp);
}

static void sleep_button_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "ACPI sleep button";
    dc->realize = sleep_button_realize;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = sleep_button_build_aml;
    object_class_property_add_bool(klass, "press", sleep_button_get_press,
                                   sleep_button_set_press);
    object_class_property_set_description(klass, "press",
                                          "set to press it once");
}

static const TypeInfo lid_types[] = {
    {
        .name = TYPE_ACPI_LID,
        .parent = TYPE_ISA_DEVICE,
        .instance_size = sizeof(AcpiLidState),
        .instance_init = lid_initfn,
        .class_init = lid_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_ACPI_DEV_AML_IF },
            { }
        },
    }, {
        .name = TYPE_ACPI_SLEEP_BUTTON,
        .parent = TYPE_ISA_DEVICE,
        .instance_size = sizeof(AcpiSleepButtonState),
        .class_init = sleep_button_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_ACPI_DEV_AML_IF },
            { }
        },
    },
};

DEFINE_TYPES(lid_types)
