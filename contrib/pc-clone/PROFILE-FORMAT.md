# Hardware profile, format 1

A folder that describes one PC well enough to build a virtual machine that looks like it. `pc-probe` writes it on
Linux. Nothing in it depends on Linux except where a line says so: a probe for Windows or macOS writes the same files.
`clone-prepare` reads it.

**A profile contains the firmware makers' code** (the ACPI tables). Treat it like a BIOS image: no public repository,
no post. **It must not contain anything that identifies the one computer** (last section).

Text is UTF-8, one record a line, `\n`. Numbers are hexadecimal with `0x` where shown so, else decimal. A file that
could not be written is absent; needed: `profile.json`, `acpi/`, `pci/`, `e820.txt`, `cpuinfo.txt`.

| File | Contents | Where Linux has it | Windows | macOS |
|---|---|---|---|---|
| `profile.json` | `format` (1), `tool`, `os`, `board` {manufacturer, product}, `firmware` {vendor, version, date}, `left_out` (tables not taken), `boot_messages` | | | |
| `acpi/NAME.dat` | each ACPI table as the firmware gives it, header included. Several SSDTs: `SSDT1`, `SSDT2`, .. in the XSDT's order | `/sys/firmware/acpi/tables` | `EnumSystemFirmwareTables('ACPI')`, but that has only one SSDT: the registry `HARDWARE\ACPI` has all | `ioreg`, AppleACPIPlatformExpert |
| `acpi/dyn-NAME.dat` | tables the AML loaded while running | `.../tables/dynamic` | registry | absent |
| `acpi-devices.txt` | `PATH hid=HID adr=ADR node=NAME`: every device of the ACPI namespace; `node` is not empty when the system really uses it | `/sys/bus/acpi/devices` (not its `status` file: reading that runs `_STA`) | device tree | `ioreg -p IOACPIPlane` |
| `pci/0000-BB-DD.F.config` | config space, 256 or 4096 bytes. BB, DD hexadecimal. (Colons instead of the first two dashes are read too) | `/sys/bus/pci/devices/*/config` | bus driver interface | IOPCIFamily |
| `pci/0000-BB-DD.F.resource` | a line for each of BAR 0 to 5, then more: `start end flags`, 0 for none. Flags as in Linux: 0x100 I/O, 0x200 memory, 0x2000 prefetchable, 0x100000 64-bit. Only size and kind are used | `.../resource` | resource lists | `ioreg` |
| `smbios.bin` | the SMBIOS structures without the entry point, types 0-4, 7-9, 16, 17, 19, 20, 22, 26-29, 32, 41, 127; blanked as below | `/sys/firmware/dmi/tables/DMI` | `GetSystemFirmwareTable('RSMB')`, after its 8-byte header | `AppleSMBIOS` |
| `cpuid.txt` | `LEAF SUBLEAF: EAX EBX ECX EDX`, all hexadecimal, of one processor. Without leaf 3 | the CPUID instruction | the same | the same |
| `cpuinfo.txt` | `key : value` as in Linux's /proc/cpuinfo: `vendor_id`, `cpu family`, `model`, `model name`, `stepping`, `flags`, `address sizes` | `/proc/cpuinfo` | from CPUID | from CPUID |
| `e820.txt` | the firmware's memory map: `START END TYPE`, END inclusive. TYPE: `System RAM`, `Reserved`, `ACPI Tables`, `ACPI Non-volatile Storage`, .. | `/sys/firmware/memmap` | registry `RESOURCEMAP` | boot log |
| `iomem.txt`, `ioports.txt` | which driver or ACPI device has which addresses, as Linux prints it. Used to check a clone | `/proc` | resource view | absent |
| `interrupts.txt` | `NUMBER: CONTROLLER HWIRQ-TRIGGER  DRIVERS`, no counts | `/proc/interrupts` | | absent |
| `thermal.txt` | zone names; indented under each: `KIND MILLIDEGREES` trip points | `/sys/class/thermal` | WMI | absent |
| `cpuidle.txt` | `NAME latency=US DESCRIPTION` | cpuidle | absent | absent |
| `usb/tree.txt` | `PORTPATH VENDOR:PRODUCT speed=MBIT ports=N PRODUCT-NAME` | `/sys/bus/usb` | USB view | `ioreg -p IOUSB` |
| `usb/PORTPATH.descriptors` | device and configuration descriptors, binary. No strings | `.../descriptors` | hub driver requests | `ioreg` |
| `usb/ports.txt` | root hub ports: `NAME hotplug\|hardwired\|not used loc=LOCATION peer=NAME` (from `_UPC` and `_PLD`) | `usb*-port*` | absent | absent |
| `hda/hwCxDy.pins` | `vendor 0x.. subsystem 0x..`, `pins`, then `0xNID 0xCONFIG` as the firmware set them | `/sys/class/sound` | registry of the HD Audio bus | `ioreg` |
| `hda/cardN-codecM.txt` | full codec dump as Linux prints it | `/proc/asound` | absent | absent |
| `display/CONNECTOR.edid` | the first EDID block, 128 bytes, no extensions | `/sys/class/drm` | registry | `ioreg` |
| `dmesg.txt` | the kernel's lines about firmware and buses from the start, if it still had them | `dmesg` | | boot log |
| `firmware-variables.txt` | not from a probe: the firmware's variables as Anathema's loader saves them on the machine, see below | | | |
| `firmware-values.json` | not from a probe: the firmware's variables, see below | | | |

`clone-prepare` also reads `smbios.txt` (dmidecode's text) when there is no `smbios.bin`.

## Firmware variables

The AML keeps its settings in memory that the firmware reserved (Intel's code calls it GNVS, PNVA, SANV, ..). Linux
lets nobody read it. The tables can be run without the machine, though, and the machine's own files above say what the
results have to be. `firmware-values.json` is `{"NAME": number or "0x..", "_anything": "a comment"}`, with the names of
the fields in the AML. What is in neither this file nor `clone-prepare`'s own list is zero. `clone-fit` shows which
results still differ.

**The real ones:** Anathema's loader runs before any system and can read them. With a file `\anathema\xfwvars` on the
stick (its contents do not matter) it writes `\anathema\firmware-acpi\variables.txt`; copy that into the profile as
`firmware-variables.txt`, and it is used in place of `firmware-values.json`. Lines: `region NAME ADDRESS LENGTH`, then
`NAME BIT BITS VALUE` for its fields; `#` starts a comment. It lists numbers the tables name, never a copy of the
memory, and leaves out text, regions that have buffers, this PC's serial numbers, UUID and network addresses. Check it
on the same machine before it leaves it: `sudo ./pc-probe --check firmware-variables.txt`.

On Windows a probe with a driver can read that memory. It may then add `acpi-memory/ADDRESS.bin`
(ADDRESS: 8 hexadecimal digits), only for regions the AML names and the memory map calls reserved or NVS.
`clone-prepare` does not read those yet.

## What must not be in it

Left out: the tables MSDM (Windows product key), WPBT (a program of the maker's) and SLIC; SMBIOS types 11 to 15 and
all from 128 (free text); USB strings other than product names; anything from EFI variables.

Blanked, with the structure kept: SMBIOS serial numbers, asset tags and SKU strings (`REMOVED`) and the system UUID
(zeros); the PCI Express Device Serial Number capability (ID 3), which holds a network card's MAC address; the serial
in an EDID (bytes 12 to 15, and the descriptor of kind 0xFF), checksum corrected.

Then the probe collects this computer's identifiers (SMBIOS serials and tags, system UUID, MAC addresses, disk, USB,
monitor and battery serials, file system UUIDs, machine ID, host and user names, the Windows key) and searches every
file and file name for each: text in any case and as UTF-16; MAC addresses with every separator, as bytes in both
orders and as EUI-64; UUIDs in both byte orders. If anything is found the profile is deleted, and the message names
the file and the kind, never the value. Two traps:

- an empty or all-zero value (the address of a VPN interface) is found everywhere: values shorter than four
  characters and the makers' placeholders ("To Be Filled By O.E.M.") are not identifiers;
- a MAC address also hides in binary files, with FF FF or FF FE in its middle and backwards.
