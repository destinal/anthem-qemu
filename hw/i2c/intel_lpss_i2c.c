/*
 * I2C controller of Intel's Low Power Subsystem ("Serial IO") as a PCI
 * function: a Synopsys DesignWare core and a page of private registers. In
 * every Intel chipset since Skylake (Sunrise Point), there with two to six of
 * them at 00:15.x and 00:19.x.
 *
 * The integrated DMA engine is not modelled, and the capability register says
 * so; drivers then use the FIFOs.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/acpi/acpi_aml_interface.h"
#include "hw/core/qdev-properties.h"
#include "hw/i2c/designware_i2c.h"
#include "hw/pci/pci_device.h"
#include "migration/vmstate.h"
#include "qemu/module.h"
#include "qemu/units.h"

#define TYPE_INTEL_LPSS_I2C "intel-lpss-i2c"
OBJECT_DECLARE_SIMPLE_TYPE(IntelLpssI2CState, INTEL_LPSS_I2C)

#define LPSS_CORE_SIZE  0x200
#define LPSS_PRIV_BASE  0x200
#define LPSS_PRIV_SIZE  0x100

/* the private registers, from 0x200 */
#define PRIV_RESETS     0x04
#define   RESETS_FUNC   0x3             /* both set: out of reset */
#define PRIV_CAPS       0xfc
#define   CAPS_NO_IDMA  (1 << 8)        /* bits 7:4 the type: 0 is I2C */

struct IntelLpssI2CState {
    PCIDevice parent_obj;

    MemoryRegion bar;
    MemoryRegion core;
    MemoryRegion priv_io;
    DesignWareI2CState dw;
    uint32_t priv[LPSS_PRIV_SIZE / 4];
    uint16_t device_id;
    uint16_t class_id;
    bool adr_method;
};

static void lpss_set_irq(void *opaque, int n, int level)
{
    pci_set_irq(PCI_DEVICE(opaque), level);
}

static uint64_t lpss_priv_read(void *opaque, hwaddr addr, unsigned size)
{
    IntelLpssI2CState *s = opaque;

    return addr == PRIV_CAPS ? CAPS_NO_IDMA : s->priv[addr / 4];
}

static void lpss_update_reset(IntelLpssI2CState *s)
{
    bool running = (s->priv[PRIV_RESETS / 4] & RESETS_FUNC) == RESETS_FUNC;

    /* the core's registers read as zeros while it is held in reset */
    memory_region_set_enabled(&s->core, running);
}

/* The core alone: what is on its bus has its own power and does not notice. */
static void lpss_reset_core(IntelLpssI2CState *s)
{
    ResettableClass *rc = RESETTABLE_GET_CLASS(&s->dw);

    rc->phases.enter(OBJECT(&s->dw), RESET_TYPE_COLD);
    rc->phases.hold(OBJECT(&s->dw), RESET_TYPE_COLD);
}

static void lpss_priv_write(void *opaque, hwaddr addr, uint64_t v,
                            unsigned size)
{
    IntelLpssI2CState *s = opaque;

    s->priv[addr / 4] = v;
    if (addr == PRIV_RESETS) {
        if ((v & RESETS_FUNC) != RESETS_FUNC) {
            lpss_reset_core(s);
        }
        lpss_update_reset(s);
    }
}

static const MemoryRegionOps lpss_priv_ops = {
    .read = lpss_priv_read,
    .write = lpss_priv_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t lpss_none_read(void *opaque, hwaddr addr, unsigned size)
{
    return 0;
}

static void lpss_none_write(void *opaque, hwaddr addr, uint64_t v,
                            unsigned size)
{
}

/* the rest of the page, and the core while it is in reset */
static const MemoryRegionOps lpss_none_ops = {
    .read = lpss_none_read,
    .write = lpss_none_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void lpss_reset(DeviceState *dev)
{
    IntelLpssI2CState *s = INTEL_LPSS_I2C(dev);

    memset(s->priv, 0, sizeof(s->priv));
    lpss_reset_core(s);
    lpss_update_reset(s);
}

/* Skylake's and Kaby Lake's are "signal processing", the later "serial bus" */
static uint16_t lpss_class(uint16_t id)
{
    switch (id & 0xfff0) {
    case 0x9d60: case 0xa160: case 0xa2e0:
        return PCI_CLASS_SP_OTHER;
    default:
        return PCI_CLASS_SERIAL_OTHER;
    }
}

static void lpss_realize(PCIDevice *pci, Error **errp)
{
    IntelLpssI2CState *s = INTEL_LPSS_I2C(pci);
    DeviceState *dev = DEVICE(pci);
    BusState *bus;

    pci_set_word(pci->config + PCI_DEVICE_ID, s->device_id);
    pci_set_word(pci->config + PCI_CLASS_DEVICE,
                 s->class_id ? s->class_id : lpss_class(s->device_id));
    pci_config_set_interrupt_pin(pci->config, 1);
    if (pci_pm_init(pci, 0x80, errp) < 0) {
        return;
    }
    pci_set_word(pci->wmask + pci->pm_cap + PCI_PM_CTRL,
                 PCI_PM_CTRL_STATE_MASK);

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->dw), errp)) {
        return;
    }
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->dw), 0,
                       qemu_allocate_irq(lpss_set_irq, s, 0));
    if (dev->id) {
        /* several controllers: the bus gets the usual name, "<id>.0" */
        bus = BUS(s->dw.bus);
        g_free(bus->name);
        bus->name = g_strdup_printf("%s.0", dev->id);
    }

    memory_region_init_io(&s->bar, OBJECT(s), &lpss_none_ops, s,
                          TYPE_INTEL_LPSS_I2C, 4 * KiB);
    memory_region_init_alias(&s->core, OBJECT(s), "intel-lpss-i2c-core",
                             sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->dw), 0),
                             0, LPSS_CORE_SIZE);
    memory_region_add_subregion(&s->bar, 0, &s->core);
    memory_region_init_io(&s->priv_io, OBJECT(s), &lpss_priv_ops, s,
                          "intel-lpss-i2c-private", LPSS_PRIV_SIZE);
    memory_region_add_subregion(&s->bar, LPSS_PRIV_BASE, &s->priv_io);
    pci_register_bar(pci, 0, PCI_BASE_ADDRESS_SPACE_MEMORY |
                             PCI_BASE_ADDRESS_MEM_TYPE_64, &s->bar);
}

/*
 * Whether the function is in D3hot. Set while the firmware's boot loader runs
 * it stands for firmware that hands the function over asleep: no firmware
 * here does, and OVMF writes D0 to every function it finds.
 */
static bool lpss_get_d3(Object *obj, Error **errp)
{
    PCIDevice *pci = PCI_DEVICE(obj);

    return pci->pm_cap && (pci_get_word(pci->config + pci->pm_cap +
                                        PCI_PM_CTRL) & PCI_PM_CTRL_STATE_MASK);
}

static void lpss_set_d3(Object *obj, bool on, Error **errp)
{
    PCIDevice *pci = PCI_DEVICE(obj);

    if (!pci->pm_cap) {
        error_setg(errp, "only on a running machine");
        return;
    }
    pci_default_write_config(pci, pci->pm_cap + PCI_PM_CTRL, on ? 3 : 0, 2);
}

static void lpss_instance_init(Object *obj)
{
    IntelLpssI2CState *s = INTEL_LPSS_I2C(obj);

    object_initialize_child(obj, "core", &s->dw, TYPE_DESIGNWARE_I2C);
}

static int lpss_post_load(void *opaque, int version_id)
{
    lpss_update_reset(opaque);
    return 0;
}

static const VMStateDescription vmstate_lpss = {
    .name = TYPE_INTEL_LPSS_I2C,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = lpss_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, IntelLpssI2CState),
        VMSTATE_UINT32_ARRAY(priv, IntelLpssI2CState, LPSS_PRIV_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

/* the devices on the bus are described below the controller */
static void lpss_build_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    qbus_build_aml(BUS(INTEL_LPSS_I2C(adev)->dw.bus), scope);
}

static const Property lpss_properties[] = {
    DEFINE_PROP_UINT16("device-id", IntelLpssI2CState, device_id, 0x9d60),
    DEFINE_PROP_UINT16("class-id", IntelLpssI2CState, class_id, 0),
    DEFINE_PROP_BOOL("adr-method", IntelLpssI2CState, adr_method, false),
};

static void lpss_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = lpss_realize;
    k->vendor_id = PCI_VENDOR_ID_INTEL;
    k->device_id = 0x9d60;
    k->revision = 0x21;
    k->class_id = PCI_CLASS_SP_OTHER;
    dc->desc = "Intel LPSS (Serial IO) I2C controller";
    dc->vmsd = &vmstate_lpss;
    dc->hotpluggable = false;
    device_class_set_legacy_reset(dc, lpss_reset);
    device_class_set_props(dc, lpss_properties);
    set_bit(DEVICE_CATEGORY_BRIDGE, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = lpss_build_aml;
    object_class_property_add_bool(klass, "d3", lpss_get_d3, lpss_set_d3);
}

static const TypeInfo lpss_info = {
    .name = TYPE_INTEL_LPSS_I2C,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(IntelLpssI2CState),
    .instance_init = lpss_instance_init,
    .class_init = lpss_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { TYPE_ACPI_DEV_AML_IF },
        { }
    },
};

static void lpss_register_types(void)
{
    type_register_static(&lpss_info);
}

type_init(lpss_register_types)
