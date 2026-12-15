/*
 * pc-clone: present the machine a hardware profile was recorded from
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_I386_PC_CLONE_H
#define HW_I386_PC_CLONE_H

#include "exec/hwaddr.h"
#include "hw/acpi/aml-build.h"
#include "hw/acpi/bios-linker-loader.h"
#include "qom/object.h"

#define TYPE_PC_CLONE "pc-clone"
OBJECT_DECLARE_SIMPLE_TYPE(PCCloneState, PC_CLONE)

/* The machine's clone device, or NULL: an ordinary machine. */
PCCloneState *pc_clone_find(void);

/*
 * Appends the profile's own tables to @blob in place of the generated ones, their offsets to @offsets (those the
 * RSDT names). Returns false when the bundle has none.
 */
bool pc_clone_build_acpi(PCCloneState *s, GArray *offsets, GArray *blob, BIOSLinker *linker);

#endif
