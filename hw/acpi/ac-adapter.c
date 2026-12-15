/*
 * ACPI AC adapter (ACPI0003) that the host plugs in and out.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/acpi/laptop.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "qemu/module.h"

OBJECT_DECLARE_SIMPLE_TYPE(AcpiAcAdapterState, ACPI_AC_ADAPTER)

#define AC_NAME "ADP0"

struct AcpiAcAdapterState {
    ISADevice parent_obj;

    MemoryRegion io;
    uint16_t iobase;
    bool online;
};

bool acpi_ac_adapter_online(void)
{
    Object *o = object_resolve_path_type("", TYPE_ACPI_AC_ADAPTER, NULL);

    return o && ACPI_AC_ADAPTER(o)->online;
}

/* one register, read only: plugged in or not */
static uint64_t ac_read(void *opaque, hwaddr addr, unsigned size)
{
    AcpiAcAdapterState *s = opaque;

    return s->online;
}

static void ac_write(void *opaque, hwaddr addr, uint64_t v, unsigned size)
{
}

static const MemoryRegionOps ac_ops = {
    .read = ac_read,
    .write = ac_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void ac_build_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    static const char *const regs[] = { "ONLN" };
    AcpiAcAdapterState *s = ACPI_AC_ADAPTER(adev);
    g_autofree char *path = acpi_laptop_path(ISA_DEVICE(s), AC_NAME);
    Aml *dev = aml_device(AC_NAME);
    Aml *pkg, *method, *gpe;

    aml_append(dev, aml_name_decl("_HID", aml_string("ACPI0003")));
    aml_append(dev, aml_name_decl("_UID", aml_int(1)));
    pkg = aml_package(1);
    aml_append(pkg, aml_name("\\_SB"));
    aml_append(dev, aml_name_decl("_PCL", pkg));
    aml_append(dev, aml_name_decl("_STA", aml_int(0x0f)));
    acpi_laptop_crs(dev, s->iobase, ARRAY_SIZE(regs));
    acpi_laptop_regs(dev, s->iobase, regs, ARRAY_SIZE(regs));
    method = aml_method("_PSR", 0, AML_NOTSERIALIZED);
    aml_append(method, aml_return(aml_name("ONLN")));
    aml_append(dev, method);
    aml_append(scope, dev);

    gpe = aml_scope("\\_GPE");
    method = aml_method("_E09", 0, AML_NOTSERIALIZED);
    aml_append(method, aml_notify(aml_name("%s", path), aml_int(0x80)));
    aml_append(gpe, method);
    aml_append(scope, gpe);
}

static bool ac_get_online(Object *obj, Error **errp)
{
    return ACPI_AC_ADAPTER(obj)->online;
}

static void ac_set_online(Object *obj, bool value, Error **errp)
{
    AcpiAcAdapterState *s = ACPI_AC_ADAPTER(obj);

    if (value != s->online) {
        s->online = value;
        acpi_laptop_event(DEVICE(s), ACPI_AC_ADAPTER_STATUS);
        acpi_battery_ac_changed();
    }
}

static void ac_initfn(Object *obj)
{
    ACPI_AC_ADAPTER(obj)->online = true;
}

static void ac_realize(DeviceState *dev, Error **errp)
{
    AcpiAcAdapterState *s = ACPI_AC_ADAPTER(dev);

    if (!acpi_laptop_only_one(dev, errp)) {
        return;
    }
    memory_region_init_io(&s->io, OBJECT(s), &ac_ops, s, TYPE_ACPI_AC_ADAPTER,
                          4);
    isa_register_ioport(ISA_DEVICE(dev), &s->io, s->iobase);
}

static const VMStateDescription vmstate_ac = {
    .name = TYPE_ACPI_AC_ADAPTER,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(online, AcpiAcAdapterState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property ac_properties[] = {
    DEFINE_PROP_UINT16("iobase", AcpiAcAdapterState, iobase, 0x5b0),
};

static void ac_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "ACPI AC adapter";
    dc->realize = ac_realize;
    dc->vmsd = &vmstate_ac;
    device_class_set_props(dc, ac_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = ac_build_aml;
    object_class_property_add_bool(klass, "online", ac_get_online,
                                   ac_set_online);
    object_class_property_set_description(klass, "online", "plugged in");
}

static const TypeInfo ac_info = {
    .name = TYPE_ACPI_AC_ADAPTER,
    .parent = TYPE_ISA_DEVICE,
    .instance_size = sizeof(AcpiAcAdapterState),
    .instance_init = ac_initfn,
    .class_init = ac_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_ACPI_DEV_AML_IF },
        { }
    },
};

static void ac_register_types(void)
{
    type_register_static(&ac_info);
}

type_init(ac_register_types)
