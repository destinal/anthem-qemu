# pc-clone: a virtual machine that looks like a given PC

A small tool records a real PC; QEMU then shows a guest that PC's own ACPI tables, PCI tree, processor and interrupt
routing. It is for "it does not boot on my computer": the guest system meets the same firmware code and the same
IDs, and QEMU writes down everything it asks for that nobody answers.

    sudo ./pc-probe PROFILE                  on the PC: records it (reads only; PROFILE-FORMAT.md)
    ./clone-prepare PROFILE BUNDLE           makes what QEMU needs from it
    ./clone-fit PROFILE BUNDLE               are the firmware's variables right? (below)
    PC_CLONE_BUNDLE=BUNDLE ./clone-qemu ...  QEMU with that machine in place of the one the arguments describe
    ./clone-accesses BUNDLE TRACE            the list of unanswered accesses, with names
    ./clone-compare PROFILE BUNDLE RECORD    what a Linux guest saw against the real machine

`clone-prepare` and `clone-fit` need ACPICA's `iasl` and `acpiexec` ($IASL, $ACPIEXEC). A profile and a bundle contain
the firmware makers' code: keep them private.

## With Anthem

    anthem create NAME disk=... stick=... disk_bus=nvme nic=i226 sound=off memory=3G cpus=2 qemu=/path/to/launcher

where the launcher is

    #!/bin/sh
    export PC_CLONE_BUNDLE=... QEMU=.../qemu-system-x86_64 PC_CLONE_TRACE=$PWD/clone-trace.txt
    exec .../contrib/pc-clone/clone-qemu "$@"

The disk becomes the PC's NVMe disk, the network card its card, and so on; `nic=i226` is there so that the stick gets
the driver. Anthem's adb console (virtio-serial) goes behind a root port that has nothing in it on the real machine:
the only thing that is not the PC's. Memory and processors come from the bundle (`clone-prepare --memory --cores
--threads`), not from the machine's settings.

## What is shown, and how

| | |
|---|---|
| DSDT, SSDTs | as recorded, byte for byte. One exception: a region that the firmware put inside what is the guest's RAM is moved, and its address in the table with it |
| tables loaded at run time | in firmware memory at their own addresses, where the AML looks for them |
| FADT | as recorded; the hardware follows it: PM registers at its base, its GPE block, its SMI commands for ACPI on and off. Only the pointers are the guest's |
| MADT | as recorded, with as many processors on as the guest has, and the guest's APIC IDs |
| MCFG, HPET | as recorded: QEMU's are at the same addresses |
| BGRT, FPDT | left out: they point into memory that is not recorded. TPM tables: no TPM is modelled |
| firmware memory (GNVS, ..) | RAM at the real addresses, reserved in the memory map. The low RAM ends where the PC's does, so the guest needs more than that (3 GB for a typical one) |
| _PRT | the virtual INTx lines are wired as the table says |
| SMI | the two ACPI commands work. Every other command is noted and does nothing: the SMI handler is not recorded |
| PCI functions | QEMU's closest model at the same address, with the recorded IDs, revision, class, subsystem. No model: `pci-recorded-stub`, the recorded config space and registers that only remember |
| host bridge, graphics | show their IDs only once the firmware has read the ACPI tables: OVMF looks for QEMU's |
| chipset registers (PCR, PWRM, MCHBAR, ..) | remember what is written, read zero or the few values that are known; every access is noted |
| embedded controller, Super I/O | small models: the EC's protocol over 256 zeros, the Super I/O's configuration ports |
| processor | the nearest QEMU model with the real family, model, stepping, name and CPUID clock leaves (0x15, 0x16) |

Not cloned: the graphics card (a plain framebuffer in its slot), the firmware itself (OVMF instead of the maker's
UEFI), System Management Mode, power states of the chipset, C-states deeper than C1 (`--c-states` keeps them in the
tables; a guest then never idles).

## The firmware's variables

The AML reads its settings from memory that the firmware reserved, and Linux lets nobody read that. `clone-prepare`
knows the usual ones; the rest is zero or comes from PROFILE/firmware-values.json. `clone-fit` runs the tables in
ACPICA's simulator and compares the result with what the real kernel found: devices present or not, their IDs, the
critical temperature (which is 0 degrees with an empty variable, and every system then switches itself off).

## The trace

`first MS SPACE read|write ADDRESS SIZE VALUE BLOCK` at the first access, `total COUNT ..` for each when QEMU ends.
BLOCK `nothing` is an address without a device (reads are all ones, as on a real bus); another name is a block that
remembers; `SMI` a command to the missing handler; `PCI-..` a function without a model.
