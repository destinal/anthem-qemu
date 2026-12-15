/*
 * A PCI device that answers with another device's identity
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_PCI_IDENTITY_H
#define HW_PCI_IDENTITY_H

#include "hw/pci/pci_device.h"

/*
 * Takes vendor, device, revision, class, multifunction bit, interrupt pin and subsystem, and what the property
 * x-identity-copy names, from @file, a dump of a config space (sysfs "config").
 * Capabilities, BARs and registers stay the model's own. With @late, only once the firmware is about to start
 * the system: OVMF looks for QEMU's own IDs of the host bridge and the VGA device.
 */
bool pci_identity_apply(PCIDevice *d, const char *file, bool late, Error **errp);

/* @len bytes at @off of config space, read-only for the guest from then on; same meaning of @late */
void pci_identity_patch(PCIDevice *d, unsigned off, const uint8_t *data, unsigned len, bool late);

/* The firmware reads the ACPI tables: PCI enumeration is over, its drivers have still to look for their devices. */
void pci_identity_tables_read(void);

/* The firmware has started its devices: the late identities show. Ignored before pci_identity_tables_read(). */
void pci_identity_firmware_done(void);

#endif
