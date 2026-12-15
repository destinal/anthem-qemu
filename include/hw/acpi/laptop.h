/*
 * What the ACPI devices of a laptop have in common: battery, AC adapter, lid,
 * sleep button and panel backlight.
 *
 * Each is an ISA device with a few 32 bit registers in I/O ports, which its
 * AML reads, and a GPE of its own whose handler sends the Notify()s.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ACPI_LAPTOP_H
#define HW_ACPI_LAPTOP_H

#include "hw/isa/isa.h"
#include "hw/acpi/acpi_aml_interface.h"
#include "hw/acpi/acpi_dev_interface.h"

#define TYPE_ACPI_BATTERY       "acpi-battery"
#define TYPE_ACPI_AC_ADAPTER    "acpi-ac-adapter"

/* the namespace path of @name under the ISA bridge @dev is on; free it */
char *acpi_laptop_path(ISADevice *dev, const char *name);

/* the namespace path of a PCI device on @pdev's place in the tree; free it */
char *acpi_laptop_pci_path(PCIDevice *pdev);

/* raise @gpe, unless @dev is still being set up */
void acpi_laptop_event(DeviceState *dev, AcpiEventStatusBits gpe);

/* only one device of @dev's type can exist: their names are fixed */
bool acpi_laptop_only_one(DeviceState *dev, Error **errp);

/* an operation region of @count dwords at @iobase, named @fields[i] each */
void acpi_laptop_regs(Aml *dev, uint16_t iobase, const char *const *fields,
                      int count);

/* the _CRS for those ports */
void acpi_laptop_crs(Aml *dev, uint16_t iobase, int count);

/*
 * A GPE handler: reads the pending register @event (which clears it) and for
 * each bit i set in it notifies @path with codes[i].
 */
void acpi_laptop_gpe(Aml *scope, const char *gpe, const char *path,
                     const char *event, const uint8_t *codes, int count);

/* whether there is an AC adapter, and it is plugged in */
bool acpi_ac_adapter_online(void);
/* the AC adapter changed: the battery may follow it */
void acpi_battery_ac_changed(void);

#endif
