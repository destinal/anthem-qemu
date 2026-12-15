"""python3 -m unittest test_pc_probe      (no root, no hardware: everything here is made up)

SPDX-License-Identifier: GPL-2.0-or-later
"""
import importlib.machinery
import importlib.util
import os
import struct
import tempfile
import unittest

HERE = os.path.dirname(os.path.realpath(__file__))
loader = importlib.machinery.SourceFileLoader("pc_probe", os.path.join(HERE, "pc-probe"))
spec = importlib.util.spec_from_loader("pc_probe", loader)
probe = importlib.util.module_from_spec(spec)
loader.exec_module(probe)

MAC = "02:1a:2b:3c:4d:5e"


def config(mac=None):
    c = bytearray(4096)
    struct.pack_into("<I", c, 0x100, 0x15010001)         # AER, next 0x150
    struct.pack_into("<I", c, 0x150, 0x00010003)         # serial number, last
    if mac:
        b = bytes.fromhex(mac.replace(":", ""))
        c[0x154:0x15C] = (b[:3] + b"\xff\xff" + b[3:])[::-1]
    return c


class Search(unittest.TestCase):
    def found(self, ids, data, name="f.bin"):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, name), "wb") as f:
                f.write(data)
            return [k for _, k in ids.search(d)]

    def test_an_empty_address_matches_nothing(self):
        ids = probe.Identifiers()
        for v in ("", "00:00:00:00:00:00", "ff:ff:ff:ff:ff:ff", None):
            ids.add_mac("MAC", v)
        for v in ("", " ", "Default string", "To Be Filled By O.E.M.", "0", "None", "0123456789"[:3]):
            ids.add("serial", v)
        self.assertEqual((ids.text, ids.raw), ({}, {}))
        self.assertEqual(self.found(ids, b"anything at all" * 10), [])

    def test_mac_in_every_form(self):
        ids = probe.Identifiers()
        ids.add_mac("MAC", MAC)
        b = bytes.fromhex(MAC.replace(":", ""))
        for form in (MAC.encode(), MAC.upper().encode(), MAC.replace(":", "-").encode(), MAC.replace(":", "").encode(),
                     MAC.encode("utf-16-le"), b, b[::-1], bytes(config(MAC))):
            self.assertEqual(self.found(ids, b"....." + form + b"....."), ["MAC"], form[:24])

    def test_serials_and_uuids(self):
        ids = probe.Identifiers()
        ids.add("disk", "S7XNS0W123456Z")
        ids.add_uuid("uuid", "12345678-9abc-def0-1234-56789abcdef0")
        ids.add("user", "anna")
        self.assertEqual(self.found(ids, b"xx s7xns0w123456z"), ["disk"])
        # as SMBIOS has it: the first three fields little-endian
        self.assertEqual(self.found(ids, bytes.fromhex("78563412bc9af0de123456789abcdef0")), ["uuid"])
        self.assertEqual(self.found(ids, b"/home/anna/x"), ["user"])
        self.assertEqual(self.found(ids, b"antenna annat"), [])

    def test_file_names_are_searched(self):
        ids = probe.Identifiers()
        ids.add("disk", "S7XNS0W123456Z")
        self.assertEqual(self.found(ids, b"nothing", "nvme-S7XNS0W123456Z.txt"), ["disk"])


class Variables(unittest.TestCase):
    def test_a_mac_spread_over_fields(self):
        ids = probe.Identifiers()
        ids.add_mac("MAC", MAC)
        b = bytes.fromhex(MAC.replace(":", ""))
        with tempfile.NamedTemporaryFile("w", suffix=".txt") as f:
            f.write("# x\nregion GNVS 0x8da8b000 0x100\nCRTT 0 8 0x77\n" +
                    "".join("M%03d %d 8 0x%x\n" % (i, 80 + 8 * i, v) for i, v in enumerate(b)))
            f.flush()
            self.assertEqual(ids.search_variables(f.name), ["MAC"])
        with tempfile.NamedTemporaryFile("w", suffix=".txt") as f:
            f.write("region GNVS 0x8da8b000 0x100\nCRTT 0 8 0x77\n")
            f.flush()
            self.assertEqual(ids.search_variables(f.name), [])


class Cleaning(unittest.TestCase):
    def test_serial_number_capability(self):
        self.assertEqual(probe.serial_capability(config(MAC)), 0x150)
        self.assertIsNone(probe.serial_capability(bytes(4096)))
        self.assertIsNone(probe.serial_capability(b"\xff" * 4096))
        self.assertIsNone(probe.serial_capability(bytes(256)))

    def test_smbios(self):
        def s(t, body, *strings):
            return bytes([t, 4 + len(body), t, 0]) + body + (b"\0".join(strings) + b"\0\0" if strings else b"\0\0")
        sys_ = s(1, bytes([1, 2, 3, 4]) + bytes(range(16)) + bytes([6, 5, 6]), b"Maker", b"Model", b"V1", b"SN-12345", b"SKU9", b"Fam")
        mem = s(17, bytes(0x13) + bytes([1, 2, 3, 4]), b"Corsair", b"SN-777", b"TAG-1", b"PART")
        oem = s(200, bytes(4), b"SECRET-TAG")
        end = s(127, b"")
        clean = probe.smbios_clean(probe.smbios_structures(sys_ + mem + oem + end))
        for gone in (b"SN-12345", b"SN-777", b"TAG-1", b"SKU9", b"SECRET-TAG", bytes(range(16))):
            self.assertNotIn(gone, clean)
        for kept in (b"Maker", b"Model", b"Corsair", b"PART", b"Fam"):
            self.assertIn(kept, clean)
        self.assertEqual([t for t, _, _ in probe.smbios_structures(clean)], [1, 17, 127])


if __name__ == "__main__":
    unittest.main()
