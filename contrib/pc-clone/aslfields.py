"""Operation regions and their fields, read from iasl's disassembly of a machine's ACPI tables.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import re

_NUM = {"Zero": 0, "One": 1, "Ones": 0xFFFFFFFF}
_REGION = re.compile(r"^\s*OperationRegion \(([^,]+), (\w+), (.+)\)\s*$")
_FIELD = re.compile(r"^\s*Field \(([^,]+), (\w+), \w+, \w+\)")
_NAME = re.compile(r"^\s*Name \(([\\^.\w]+), (0x[0-9A-F]+|Zero|One|Ones)\)")


def number(s):
    s = s.strip()
    if s in _NUM:
        return _NUM[s]
    return int(s, 0) if re.fullmatch(r"0x[0-9A-Fa-f]+|\d+", s) else None


def _last(n):
    return n.split(".")[-1].lstrip("\\^")


def split_args(s):
    out, depth, cur = [], 0, ""
    for c in s:
        if c == "," and not depth:
            out.append(cur.strip())
            cur = ""
            continue
        depth += (c in "([") - (c in ")]")
        cur += c
    return out + [cur.strip()]


class Asl:
    """names: integer constants (first definition of a name). regions: (name, space, base expression, length
    expression, table). fields: region name -> [(field, bit offset, bits, access, table)]."""

    def __init__(self):
        self.names, self.regions, self.fields = {}, [], {}

    def add(self, table, text):
        lines = text.split("\n")
        i = 0
        while i < len(lines):
            l = lines[i]
            m = _NAME.match(l)
            if m:
                self.names.setdefault(_last(m[1]), number(m[2]))
            m = _REGION.match(l)
            if m:
                a = split_args(m[3])
                self.regions.append((_last(m[1]), m[2], a[0], a[1] if len(a) > 1 else "0", table))
            m = _FIELD.match(l)
            if m:
                bit, i = 0, i + 2
                while i < len(lines) and lines[i].strip() != "}":
                    e = lines[i].strip()
                    o = re.match(r"Offset \((.+?)\)", e)
                    f = re.match(r"(\w*)\s*,\s*(\d+)", e)
                    if o:
                        bit = 8 * number(o[1])
                    elif f:
                        if f[1]:
                            self.fields.setdefault(_last(m[1]), []).append((f[1], bit, int(f[2]), m[2], table))
                        bit += int(f[2])
                    i += 1
            i += 1
        return self

    def value(self, expr):
        n = number(expr)
        return n if n is not None else self.names.get(_last(expr.strip()))

    def at(self, region):
        """address and length of a region whose base is a constant, or None"""
        for name, space, base, length, _ in self.regions:
            if name == region:
                b, n = self.value(base), self.value(length)
                return None if b is None or n is None else (space, b, n)
        return None
