/*
 * DesignWare I2C controllers that ACPI describes instead of PCI:
 *   AMDI0010                  AMD FCH, every Ryzen laptop (four of them)
 *   INT33C2, INT33C3          Intel Lynx Point LPSS in ACPI mode (Haswell)
 *   INT3432, INT3433          Intel Wildcat Point LPSS in ACPI mode (Broadwell)
 * Each is a 4 KiB page at a fixed address with the core at its start and an
 * I/O APIC line, named in the controller's _CRS. The Intel ones have their
 * private registers at 0x800, and their core runs only while the clock gate,
 * bit 0 of 0x800, is open: firmware leaves it open on Haswell; on Broadwell
 * it can be shut after boot or S3, which is why OpenBSD and Linux open it.
 * Here it starts open for INT33C2/3 and shut for INT3432/3; the core reads
 * as zeros and ignores writes while it is shut. The Intel ones also carry the
 * firmware's bus timings, SSCN and FMCN, as Haswell laptops do.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/acpi/laptop.h"
#include "hw/acpi/aml-build.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/designware_i2c.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"

#define TYPE_ACPI_I2C "acpi-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(AcpiI2CState, ACPI_I2C)

#define CORE_SIZE       0x100
#define PRIV_BASE       0x800
#define PRIV_SIZE       0x100
#define PRIV_CLOCK      0x00
#define   CLOCK_ON      1

struct AcpiI2CState {
    ISADevice parent_obj;

    MemoryRegion page;
    MemoryRegion core;
    MemoryRegion priv_io;
    DesignWareI2CState dw;
    uint32_t priv[PRIV_SIZE / 4];

    char *hid;
    uint8_t uid;
    uint32_t base;
    uint8_t isa_irq;
    bool intel;
};

static bool acpi_i2c_clock_open_at_reset(AcpiI2CState *s)
{
    return !s->intel || !strncmp(s->hid, "INT33C", 6);
}

static void acpi_i2c_update_clock(AcpiI2CState *s)
{
    memory_region_set_enabled(&s->core,
                              !s->intel || (s->priv[0] & CLOCK_ON));
}

static uint64_t acpi_i2c_priv_read(void *opaque, hwaddr addr, unsigned size)
{
    return ACPI_I2C(opaque)->priv[addr / 4];
}

static void acpi_i2c_priv_write(void *opaque, hwaddr addr, uint64_t v,
                                unsigned size)
{
    AcpiI2CState *s = opaque;

    s->priv[addr / 4] = v;
    if (addr == PRIV_CLOCK) {
        acpi_i2c_update_clock(s);
    }
}

static const MemoryRegionOps acpi_i2c_priv_ops = {
    .read = acpi_i2c_priv_read,
    .write = acpi_i2c_priv_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t acpi_i2c_none_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void acpi_i2c_none_write(void *opaque, hwaddr addr, uint64_t v,
                                unsigned size)
{
}

/* the rest of the page, and the core while its clock is shut */
static const MemoryRegionOps acpi_i2c_none_ops = {
    .read = acpi_i2c_none_read,
    .write = acpi_i2c_none_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void acpi_i2c_reset(DeviceState *dev)
{
    AcpiI2CState *s = ACPI_I2C(dev);
    ResettableClass *rc = RESETTABLE_GET_CLASS(&s->dw);

    memset(s->priv, 0, sizeof(s->priv));
    s->priv[0] = acpi_i2c_clock_open_at_reset(s) ? CLOCK_ON : 0;
    rc->phases.enter(OBJECT(&s->dw), RESET_TYPE_COLD);
    rc->phases.hold(OBJECT(&s->dw), RESET_TYPE_COLD);
    acpi_i2c_update_clock(s);
}

static char *acpi_i2c_name(AcpiI2CState *s)
{
    /* as the firmware calls them: I2CA.. on AMD, I2C0.. on Intel */
    return g_strdup_printf("I2C%c", (s->intel ? '0' : 'A') + s->uid);
}

static char *acpi_i2c_get_path(Object *obj, Error **errp)
{
    g_autofree char *name = acpi_i2c_name(ACPI_I2C(obj));

    return acpi_laptop_path(ISA_DEVICE(obj), name);
}

/* Package () { high count, low count, SDA hold } */
static Aml *acpi_i2c_timing(const char *method, int high, int low, int hold)
{
    Aml *m = aml_method(method, 0, AML_NOTSERIALIZED);
    Aml *pkg = aml_package(3);

    aml_append(pkg, aml_int(high));
    aml_append(pkg, aml_int(low));
    aml_append(pkg, aml_int(hold));
    aml_append(m, aml_return(pkg));
    return m;
}

static void acpi_i2c_build_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    AcpiI2CState *s = ACPI_I2C(adev);
    g_autofree char *name = acpi_i2c_name(s);
    Aml *dev = aml_device("%s", name);
    Aml *crs = aml_resource_template();
    uint32_t irq = s->isa_irq;

    aml_append(dev, aml_name_decl("_HID", aml_string("%s", s->hid)));
    aml_append(dev, aml_name_decl("_UID", aml_int(s->uid)));
    aml_append(dev, aml_name_decl("_STA", aml_int(0x0f)));
    aml_append(crs, aml_memory32_fixed(s->base, 4 * KiB, AML_READ_WRITE));
    if (s->intel) {
        aml_append(crs, aml_interrupt(AML_CONSUMER, AML_LEVEL, AML_ACTIVE_LOW,
                                      AML_EXCLUSIVE, &irq, 1));
    } else {
        aml_append(crs, aml_interrupt(AML_CONSUMER, AML_EDGE, AML_ACTIVE_HIGH,
                                      AML_EXCLUSIVE, &irq, 1));
    }
    aml_append(dev, aml_name_decl("_CRS", crs));
    if (s->intel) {
        /* a Haswell laptop's values, for its 100 MHz clock */
        aml_append(dev, acpi_i2c_timing("SSCN", 0x1b0, 0x1fb, 0x09));
        aml_append(dev, acpi_i2c_timing("FMCN", 0x48, 0xa0, 0x09));
    }
    /* the devices on the bus are described below the controller */
    qbus_build_aml(BUS(s->dw.bus), dev);
    aml_append(scope, dev);
}

static void acpi_i2c_realize(DeviceState *dev, Error **errp)
{
    AcpiI2CState *s = ACPI_I2C(dev);
    BusState *bus;

    if (!strcmp(s->hid, "AMDI0010")) {
        s->intel = false;
    } else if (!strcmp(s->hid, "INT33C2") || !strcmp(s->hid, "INT33C3") ||
               !strcmp(s->hid, "INT3432") || !strcmp(s->hid, "INT3433")) {
        s->intel = true;
    } else {
        error_setg(errp, "hid must be AMDI0010, INT33C2, INT33C3, INT3432 "
                   "or INT3433");
        return;
    }
    if (s->uid > 3) {
        error_setg(errp, "uid must be 0 to 3");
        return;
    }
    if (s->isa_irq >= ISA_NUM_IRQS) {
        error_setg(errp, "irq must be below %d", ISA_NUM_IRQS);
        return;
    }
    if (!s->base) {
        s->base = 0xfedc2000 + s->uid * 0x1000;
    }
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->dw), errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->dw), 0,
                       isa_get_irq(ISA_DEVICE(dev), s->isa_irq));
    if (dev->id) {
        /* several controllers: the bus gets the usual name, "<id>.0" */
        bus = BUS(s->dw.bus);
        g_free(bus->name);
        bus->name = g_strdup_printf("%s.0", dev->id);
    }

    memory_region_init_io(&s->page, OBJECT(s), &acpi_i2c_none_ops, s,
                          TYPE_ACPI_I2C, 4 * KiB);
    memory_region_init_alias(&s->core, OBJECT(s), "acpi-i2c-core",
                             sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->dw), 0),
                             0, CORE_SIZE);
    memory_region_add_subregion(&s->page, 0, &s->core);
    if (s->intel) {
        memory_region_init_io(&s->priv_io, OBJECT(s), &acpi_i2c_priv_ops, s,
                              "acpi-i2c-private", PRIV_SIZE);
        memory_region_add_subregion(&s->page, PRIV_BASE, &s->priv_io);
    }
    memory_region_add_subregion(get_system_memory(), s->base, &s->page);
}

static void acpi_i2c_instance_init(Object *obj)
{
    AcpiI2CState *s = ACPI_I2C(obj);

    object_initialize_child(obj, "core", &s->dw, TYPE_DESIGNWARE_I2C);
    s->hid = g_strdup("AMDI0010");
}

static int acpi_i2c_post_load(void *opaque, int version_id)
{
    acpi_i2c_update_clock(opaque);
    return 0;
}

static const VMStateDescription vmstate_acpi_i2c = {
    .name = TYPE_ACPI_I2C,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = acpi_i2c_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(priv, AcpiI2CState, PRIV_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static const Property acpi_i2c_properties[] = {
    DEFINE_PROP_STRING("hid", AcpiI2CState, hid),
    DEFINE_PROP_UINT8("uid", AcpiI2CState, uid, 0),
    DEFINE_PROP_UINT32("base", AcpiI2CState, base, 0),
    DEFINE_PROP_UINT8("irq", AcpiI2CState, isa_irq, 6),
};

static void acpi_i2c_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "DesignWare I2C controller described by ACPI "
               "(AMDI0010, INT33C2/3, INT3432/3)";
    dc->realize = acpi_i2c_realize;
    dc->vmsd = &vmstate_acpi_i2c;
    dc->hotpluggable = false;
    device_class_set_legacy_reset(dc, acpi_i2c_reset);
    device_class_set_props(dc, acpi_i2c_properties);
    set_bit(DEVICE_CATEGORY_BRIDGE, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = acpi_i2c_build_aml;
    object_class_property_add_str(klass, "acpi-path", acpi_i2c_get_path,
                                  NULL);
    object_class_property_set_description(klass, "acpi-path",
        "where the controller is in the ACPI namespace");
}

static const TypeInfo acpi_i2c_types[] = {
    {
        .name = TYPE_ACPI_I2C,
        .parent = TYPE_ISA_DEVICE,
        .instance_size = sizeof(AcpiI2CState),
        .instance_init = acpi_i2c_instance_init,
        .class_init = acpi_i2c_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_ACPI_DEV_AML_IF },
            { }
        },
    },
};

DEFINE_TYPES(acpi_i2c_types)
