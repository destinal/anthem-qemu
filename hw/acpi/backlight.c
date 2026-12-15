/*
 * The built-in LCD of a laptop, below its display device in the ACPI
 * namespace, with a backlight the guest sets through _BCM.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/qapi-events-acpi.h"
#include "qapi/visitor.h"
#include "hw/acpi/laptop.h"
#include "hw/core/qdev-properties.h"
#include "hw/pci/pci_device.h"
#include "migration/vmstate.h"
#include "qemu/module.h"

#define TYPE_ACPI_BACKLIGHT "acpi-backlight"
OBJECT_DECLARE_SIMPLE_TYPE(AcpiBacklightState, ACPI_BACKLIGHT)

/* registers. BRIT: the level in percent. EVNT: reading it clears it */
enum { R_BRIGHTNESS, R_EVENT, R__MAX };
static const char *const reg_names[R__MAX] = { "BRIT", "EVNT" };

/*
 * The events and what they notify. The first is for a level the firmware set
 * by itself, for which ACPI has no code on an output device: 0x80 makes
 * systems that know it look at _BQC and the others ignore it.
 */
enum { EVENT_CHANGED = 1, EVENT_UP = 2, EVENT_DOWN = 4 };
static const uint8_t event_codes[] = { 0x80, 0x86, 0x87 };

#define PANEL_NAME "LCD0"
#define PANEL_ADR  0x0400       /* _DOD: built-in digital flat panel */

struct AcpiBacklightState {
    ISADevice parent_obj;

    MemoryRegion io;
    uint16_t iobase;
    uint8_t levels;
    char *display;
    uint32_t brightness, pending;
};

static uint32_t backlight_level(AcpiBacklightState *s, int i)
{
    int steps = s->levels - 1;

    return (i * 100 + steps / 2) / steps;
}

static uint32_t backlight_nearest(AcpiBacklightState *s, uint32_t percent)
{
    return backlight_level(s, (MIN(percent, 100) * (s->levels - 1) + 50) / 100);
}

static uint64_t backlight_read(void *opaque, hwaddr addr, unsigned size)
{
    AcpiBacklightState *s = opaque;
    uint32_t v = s->brightness;

    if (addr / 4 == R_EVENT) {
        v = s->pending;
        s->pending = 0;
    }
    return v;
}

static void backlight_write(void *opaque, hwaddr addr, uint64_t v,
                            unsigned size)
{
    AcpiBacklightState *s = opaque;
    g_autofree char *path = NULL;

    if (addr / 4 != R_BRIGHTNESS || backlight_nearest(s, v) == s->brightness) {
        return;
    }
    s->brightness = backlight_nearest(s, v);
    path = object_get_canonical_path(OBJECT(s));
    qapi_event_send_acpi_backlight_change(path, DEVICE(s)->id, s->brightness);
}

static const MemoryRegionOps backlight_ops = {
    .read = backlight_read,
    .write = backlight_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void backlight_event(AcpiBacklightState *s, uint32_t event)
{
    if (DEVICE(s)->realized) {
        s->pending |= event;
        acpi_laptop_event(DEVICE(s), ACPI_BACKLIGHT_STATUS);
    }
}

/* ---- AML ---- */

static int find_display(Object *o, void *opaque)
{
    PCIDevice **found = opaque;

    if (object_dynamic_cast(o, TYPE_PCI_DEVICE) && DEVICE(o)->realized &&
        pci_get_byte(PCI_DEVICE(o)->config + PCI_CLASS_DEVICE + 1) ==
        PCI_BASE_CLASS_DISPLAY) {
        *found = PCI_DEVICE(o);
        return 1;
    }
    return 0;
}

static PCIDevice *backlight_display(AcpiBacklightState *s)
{
    PCIDevice *display = NULL;

    if (s->display && s->display[0]) {
        DeviceState *dev = qdev_find_recursive(sysbus_get_default(),
                                               s->display);
        return (PCIDevice *)object_dynamic_cast(OBJECT(dev), TYPE_PCI_DEVICE);
    }
    object_child_foreach_recursive(object_get_root(), find_display, &display);
    return display;
}

static void backlight_build_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    AcpiBacklightState *s = ACPI_BACKLIGHT(adev);
    PCIDevice *display = backlight_display(s);
    g_autofree char *path = NULL, *panel = NULL;
    Aml *gpu, *dev, *method, *pkg;

    if (!display) {
        return;
    }
    path = acpi_laptop_pci_path(display);
    panel = g_strdup_printf("%s.%s", path, PANEL_NAME);

    gpu = aml_scope("%s", path);
    method = aml_method("_DOS", 1, AML_NOTSERIALIZED);
    aml_append(gpu, method);
    pkg = aml_package(1);
    /* bit 31: the device has an ACPI 3.0 identifier; bit 16: can do VGA */
    aml_append(pkg, aml_int(0x80000000 | PANEL_ADR));
    method = aml_method("_DOD", 0, AML_NOTSERIALIZED);
    aml_append(method, aml_return(pkg));
    aml_append(gpu, method);

    dev = aml_device(PANEL_NAME);
    aml_append(dev, aml_name_decl("_ADR", aml_int(PANEL_ADR)));
    acpi_laptop_regs(dev, s->iobase, reg_names, R__MAX);
    /* the levels on AC and on battery, then all of them */
    pkg = aml_package(s->levels + 2);
    aml_append(pkg, aml_int(100));
    aml_append(pkg, aml_int(backlight_nearest(s, 50)));
    for (int i = 0; i < s->levels; i++) {
        aml_append(pkg, aml_int(backlight_level(s, i)));
    }
    aml_append(dev, aml_name_decl("_BCL", pkg));
    method = aml_method("_BCM", 1, AML_NOTSERIALIZED);
    aml_append(method, aml_store(aml_arg(0), aml_name("BRIT")));
    aml_append(dev, method);
    method = aml_method("_BQC", 0, AML_NOTSERIALIZED);
    aml_append(method, aml_return(aml_name("BRIT")));
    aml_append(dev, method);
    /* the panel is lit */
    aml_append(dev, aml_name_decl("_DCS", aml_int(0x1f)));
    aml_append(gpu, dev);
    aml_append(scope, gpu);

    acpi_laptop_gpe(scope, "_E0C", panel, reg_names[R_EVENT], event_codes,
                    ARRAY_SIZE(event_codes));
}

/* ---- properties ---- */

static void backlight_get_brightness(Object *obj, Visitor *v, const char *name,
                                     void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &ACPI_BACKLIGHT(obj)->brightness, errp);
}

static void backlight_set_brightness(Object *obj, Visitor *v, const char *name,
                                     void *opaque, Error **errp)
{
    AcpiBacklightState *s = ACPI_BACKLIGHT(obj);
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    if (value > 100) {
        error_setg(errp, "brightness must be between 0 and 100");
        return;
    }
    if (DEVICE(s)->realized) {
        value = backlight_nearest(s, value);
    }
    if (value != s->brightness) {
        s->brightness = value;
        backlight_event(s, EVENT_CHANGED);
    }
}

static char *backlight_get_key(Object *obj, Error **errp)
{
    return g_strdup("");
}

static void backlight_set_key(Object *obj, const char *value, Error **errp)
{
    if (!strcmp(value, "up")) {
        backlight_event(ACPI_BACKLIGHT(obj), EVENT_UP);
    } else if (!strcmp(value, "down")) {
        backlight_event(ACPI_BACKLIGHT(obj), EVENT_DOWN);
    } else {
        error_setg(errp, "key must be up or down");
    }
}

static void backlight_initfn(Object *obj)
{
    ACPI_BACKLIGHT(obj)->brightness = 80;
}

static void backlight_realize(DeviceState *dev, Error **errp)
{
    AcpiBacklightState *s = ACPI_BACKLIGHT(dev);

    if (!acpi_laptop_only_one(dev, errp)) {
        return;
    }
    if (s->levels < 2 || s->levels > 101) {
        error_setg(errp, "levels must be between 2 and 101");
        return;
    }
    s->brightness = backlight_nearest(s, s->brightness);
    memory_region_init_io(&s->io, OBJECT(s), &backlight_ops, s,
                          TYPE_ACPI_BACKLIGHT, R__MAX * 4);
    isa_register_ioport(ISA_DEVICE(dev), &s->io, s->iobase);
}

static const VMStateDescription vmstate_backlight = {
    .name = TYPE_ACPI_BACKLIGHT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(brightness, AcpiBacklightState),
        VMSTATE_UINT32(pending, AcpiBacklightState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property backlight_properties[] = {
    DEFINE_PROP_UINT16("iobase", AcpiBacklightState, iobase, 0x5c0),
    DEFINE_PROP_UINT8("levels", AcpiBacklightState, levels, 101),
    DEFINE_PROP_STRING("display", AcpiBacklightState, display),
};

static void backlight_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "ACPI panel backlight";
    dc->realize = backlight_realize;
    dc->vmsd = &vmstate_backlight;
    device_class_set_props(dc, backlight_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = backlight_build_aml;

    object_class_property_add(klass, "brightness", "uint32",
                              backlight_get_brightness,
                              backlight_set_brightness, NULL, NULL);
    object_class_property_set_description(klass, "brightness", "percent");
    object_class_property_add_str(klass, "key", backlight_get_key,
                                  backlight_set_key);
    object_class_property_set_description(klass, "key",
        "up or down: press that brightness key");
}

static const TypeInfo backlight_info = {
    .name = TYPE_ACPI_BACKLIGHT,
    .parent = TYPE_ISA_DEVICE,
    .instance_size = sizeof(AcpiBacklightState),
    .instance_init = backlight_initfn,
    .class_init = backlight_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_ACPI_DEV_AML_IF },
        { }
    },
};

static void backlight_register_types(void)
{
    type_register_static(&backlight_info);
}

type_init(backlight_register_types)
