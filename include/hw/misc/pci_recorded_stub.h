/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef HW_MISC_PCI_RECORDED_STUB_H
#define HW_MISC_PCI_RECORDED_STUB_H

#include "hw/pci/pci_device.h"

/* told of every access to a stub's registers, if set */
extern void (*pci_recorded_stub_note)(PCIDevice *d, int bar, uint64_t addr, unsigned size, bool write, uint64_t val);

#endif
