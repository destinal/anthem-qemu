/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "qemu/osdep.h"
#include "hw/i386/pc-clone.h"

PCCloneState *pc_clone_find(void)
{
    return NULL;
}

bool pc_clone_build_acpi(PCCloneState *s, GArray *offsets, GArray *blob, BIOSLinker *linker)
{
    return false;
}
