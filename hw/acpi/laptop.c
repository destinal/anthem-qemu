/*
 * ACPI devices of a laptop: the parts they share.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/acpi/laptop.h"
#include "hw/acpi/acpi.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/pci_bus.h"

char *acpi_laptop_pci_path(PCIDevice *pdev)
{
    PCIBus *bus = pci_get_bus(pdev);
    g_autofree char *parent = pci_bus_is_root(bus) ?
        g_strdup("\\_SB.PCI0") : acpi_laptop_pci_path(bus->parent_dev);

    /* the names build_append_pci_bus_devices() gives */
    return g_strdup_printf("%s.S%.02X", parent, pdev->devfn);
}

char *acpi_laptop_path(ISADevice *dev, const char *name)
{
    g_autofree char *path = NULL;

    if (!qdev_get_parent_bus(DEVICE(dev))) {
        return g_strdup("");                        /* only created so far: it is nowhere yet */
    }
    path = acpi_laptop_pci_path(PCI_DEVICE(isa_bus_from_device(dev)->parent_obj.parent));
    return g_strdup_printf("%s.%s", path, name);
}

void acpi_laptop_event(DeviceState *dev, AcpiEventStatusBits gpe)
{
    Object *obj = object_resolve_path_type("", TYPE_ACPI_DEVICE_IF, NULL);

    if (dev->realized && obj) {
        acpi_send_event(DEVICE(obj), gpe);
    }
}

bool acpi_laptop_only_one(DeviceState *dev, Error **errp)
{
    const char *type = object_get_typename(OBJECT(dev));
    bool ambiguous = false;

    object_resolve_path_type("", type, &ambiguous);
    if (ambiguous) {
        error_setg(errp, "at most one %s device is permitted", type);
        return false;
    }
    return true;
}

void acpi_laptop_crs(Aml *dev, uint16_t iobase, int count)
{
    Aml *crs = aml_resource_template();

    aml_append(crs, aml_io(AML_DECODE16, iobase, iobase, 1, count * 4));
    aml_append(dev, aml_name_decl("_CRS", crs));
}

void acpi_laptop_regs(Aml *dev, uint16_t iobase, const char *const *fields,
                      int count)
{
    Aml *field;

    aml_append(dev, aml_operation_region("REGS", AML_SYSTEM_IO,
                                         aml_int(iobase), count * 4));
    field = aml_field("REGS", AML_DWORD_ACC, AML_NOLOCK, AML_PRESERVE);
    for (int i = 0; i < count; i++) {
        aml_append(field, aml_named_field(fields[i], 32));
    }
    aml_append(dev, field);
}

void acpi_laptop_gpe(Aml *scope, const char *gpe, const char *path,
                     const char *event, const uint8_t *codes, int count)
{
    Aml *gpe_scope = aml_scope("\\_GPE");
    Aml *method = aml_method(gpe, 0, AML_NOTSERIALIZED);
    Aml *pending = aml_local(0);

    aml_append(method, aml_store(aml_name("%s.%s", path, event), pending));
    for (int i = 0; i < count; i++) {
        Aml *set = aml_if(aml_and(pending, aml_int(1u << i), NULL));

        aml_append(set, aml_notify(aml_name("%s", path), aml_int(codes[i])));
        aml_append(method, set);
    }
    aml_append(gpe_scope, method);
    aml_append(scope, gpe_scope);
}
