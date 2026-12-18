#!/usr/bin/env python3
"""mkvbios.py OUT [--card gm204]: a SYNTHETIC VBIOS image for nv-mock (no NVIDIA code or data in it).

It is built only from documented table formats, and says so in its strings:
  - PCI expansion ROM header and PCIR (PCI Firmware Spec 3.0);
  - BIT header and tokens, BIT_BIOSDATA v2, BIT_FALCON_DATA v2 (open-gpu-doc BIOS-Information-Table; the falcon ucode
    table header/entry layout also in open-gpu-kernel-modules src/nvidia/src/kernel/gpu/vbios/kern_vbios.c);
  - DCB 4.1 header and device entries, CCB 4.1, GPIO 4.1, connector table 4.0 (open-gpu-doc DCB-4.x-Specification);
  - from envytools/nvbios (marked "envytools" below, a documented gap in NVIDIA's material): the DCB pointer at image
    offset 0x36, falcon application id DEVINIT 0x04 / target PMU 0x01 and the v1 falcon ucode descriptor layout.
There is no devinit script, no memory table and no ucode: a mock card is POSTed already (assumption).
Board: one DisplayPort connector (pad macro 0, AUX 0, DDC 0, hot-plug A) and one HDMI-A connector (pad macro 1,
DDC 1, hot-plug B), heads 0-3, DP up to 4 lanes at 5.4 Gbps.
SPDX-License-Identifier: MIT
"""
import struct, sys

SIZE = 0x10000
img = bytearray(SIZE)

def put(off, fmt, *v):
    struct.pack_into('<' + fmt, img, off, *v)

# ---- PCI expansion ROM header + PCIR (code type 0: the legacy image; an EFI image follows in the ROM, so not last)
put(0x00, 'BBB', 0x55, 0xAA, SIZE // 512)
put(0x18, 'H', 0x60)                              # PCIR offset
img[0x20:0x40] = b'NV-MOCK SYNTHETIC VBIOS\0\0\0\0\0\0\0\0\0'
put(0x60, '4sHHHHBBBBHHBBH', b'PCIR', 0x10de, int(sys.argv[3], 16) if len(sys.argv) > 3 else 0x13c2,
    0, 0x18, 0, 0x00, 0x00, 0x03, SIZE // 512, 0, 0, 0x00, 0)

# ---- BIT (open-gpu-doc: ID 0xB8FF, "BIT\0", BCD 0x0100, header 12, token 6, entries, checksum)
BIT = 0x100
tokens = []                                        # (id, version, size, ptr)
BIOSDATA, FALCON, UCODE_TAB, UCODE_DESC = 0x200, 0x240, 0x260, 0x800
DCB = 0x400
tokens.append((ord('B'), 1, 17, BIOSDATA))
tokens.append((ord('p'), 2, 4, FALCON))
put(BIT, 'H4sHBBBB', 0xB8FF, b'BIT\0', 0x0100, 12, 6, len(tokens), 0)
img[BIT + 11] = (-sum(img[BIT:BIT + 12])) & 0xff
for i, (tid, ver, size, ptr) in enumerate(tokens):
    put(BIT + 12 + 6 * i, 'BBHH', tid, ver, size, ptr)

# BIT_BIOSDATA v1 (17 bytes: version, OEM version, checksum, INT15 POST and SYSTEM callbacks, board id, frame count,
# BIOSMOD date): version 0x84040000 (84.04.00.00, a version no real board uses), OEM 0xFF = synthetic
put(BIOSDATA, 'IBBHHHH3s', 0x84040000, 0xFF, 0, 0, 0, 0, 0, b'\0\0\0')
# BIT_FALCON_DATA v2: pointer to the falcon ucode table
put(FALCON, 'I', UCODE_TAB)
# falcon ucode table v1 (kern_vbios.c FALCON_UCODE_TABLE_HDR_V1: version, header size, entry size, entry count,
# descriptor version, descriptor size) and one entry (application id, target id, descriptor pointer):
# DEVINIT (0x04) on the PMU (0x01) [envytools], with an empty v1 descriptor (0x30 bytes, no code) [envytools]
# A real image would carry the devinit ucode; ours carries 0x100 bytes of zeros as code and as data, so a reader sees
# a well-formed entry (the mock's PMU never runs it: the card is POSTed). Also a PRE_OS (0x01) entry, likewise empty.
put(UCODE_TAB, 'BBBBBB', 1, 6, 6, 2, 1, 0x30)
put(UCODE_TAB + 6, 'BBI', 0x04, 0x01, UCODE_DESC)
put(UCODE_TAB + 12, 'BBI', 0x01, 0x01, UCODE_DESC + 0x300)
for d in (UCODE_DESC, UCODE_DESC + 0x300):
    # stored size, uncompressed size, virtual entry, interface offset, IMEM phys base, IMEM load size, IMEM virt base,
    # IMEM secure base, IMEM secure size, DMEM offset, DMEM phys base, DMEM load size [envytools v1 descriptor]
    put(d, '12I', 0x200, 0x200, 0, 0, 0, 0x100, 0, 0x100, 0, 0x100, 0, 0x100)

# ---- DCB 4.1 (pointer at 0x36 [envytools])
put(0x36, 'H', DCB)
CCB, GPIO, CONN = 0x480, 0x4a0, 0x4c0
ENT = DCB + 27
put(DCB, 'BBBBHIHHHHHHBHH', 0x41, 27, 3, 8, CCB, 0x4EDCBDCB, GPIO, 0, 0, 0, 0, CONN, 0, 0, 0)

def path(typ, edid, heads, con, bus, res):
    return typ | edid << 4 | heads << 8 | con << 12 | bus << 16 | res << 24

def dfp(sl, hdmi=0, mxlr=0, mxlm=0):
    return sl << 4 | hdmi << 17 | mxlr << 21 | mxlm << 24

put(ENT + 0, 'II', path(6, 0, 0xf, 0, 0, 0x1), dfp(0x1, mxlr=2, mxlm=0x4))   # DP: CCB 0, connector 0, pad macro 0
put(ENT + 8, 'II', path(2, 1, 0xf, 1, 1, 0x2), dfp(0x1, hdmi=1))              # TMDS/HDMI: CCB 1, connector 1, pad macro 1
put(ENT + 16, 'II', 0xE, 0)                                                   # EOL

# CCB 4.1: version, header 6, count, entry 4, primary, secondary; entries: I2C port 4:0, DPAUX port 9:5
put(CCB, 'BBBBBB', 0x41, 6, 2, 4, 0, 1)
put(CCB + 6, 'I', 0 | 0 << 5)                      # pad 0: I2C 0 and DPAUX 0 (the DP connector)
put(CCB + 10, 'I', 1 | 0x1f << 5)                  # pad 1: I2C 1, no DPAUX (the HDMI connector)

# GPIO 4.1: version, header 6, count, entry 5, external table pointer 0; entries: pin 5:0, IO 6, init 7,
# function 15:8 (7 Hotplug A, 8 Hotplug B), output HW select 23:16, input HW select 28:24; byte 4 lock/off/on
put(GPIO, 'BBBBH', 0x41, 6, 2, 5, 0)
put(GPIO + 6, 'IB', 0x10 | 7 << 8, 0)
put(GPIO + 11, 'IB', 0x11 | 8 << 8, 0)

# connector table 4.0: version, header 5, count, entry 4, platform 0; entries: type 7:0, location 11:8,
# hot-plug A 12 / B 13, DPAux/I2C-A 20 / -B 21
put(CONN, 'BBBBB', 0x40, 5, 2, 4, 0)
put(CONN + 5, 'I', 0x46 | 0 << 8 | 1 << 12 | 1 << 20)      # DisplayPort external
put(CONN + 9, 'I', 0x61 | 1 << 8 | 1 << 13 | 1 << 21)      # HDMI-A

# legacy image checksum (sum of the image = 0)
img[SIZE - 1] = (-sum(img[:SIZE - 1])) & 0xff
open(sys.argv[1], 'wb').write(img)
print('wrote %s: %d bytes, SYNTHETIC (no NVIDIA data)' % (sys.argv[1], len(img)))
