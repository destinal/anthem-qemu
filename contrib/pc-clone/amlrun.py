"""Runs a machine's ACPI tables in ACPICA's simulator (acpiexec) and returns what methods evaluate to.

SPDX-License-Identifier: GPL-2.0-or-later
"""
import os
import re
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor


class AmlRun:
    """tables: the DSDT and the static SSDTs. values: field or name path -> integer, set before _INI runs."""

    def __init__(self, acpiexec, tables, values):
        self.acpiexec, self.tables, self.values = acpiexec, tables, values

    def run(self, commands, timeout=180):
        with tempfile.NamedTemporaryFile("w", suffix=".txt") as f:
            for k, v in self.values.items():
                f.write("\\%s 0x%X\n" % (k.lstrip("\\"), v))
            f.flush()
            # acpiexec takes 512 bytes of commands at a time
            out = []
            group, size = [], 0
            for c in list(commands) + [None]:
                if c is None or size + len(c) > 480:
                    if group:
                        r = subprocess.run([self.acpiexec, "-dt", "-fi", f.name, "-b", ";".join(group)] + self.tables,
                                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout,
                                           stdin=subprocess.DEVNULL)
                        out.append(r.stdout.decode("latin-1"))
                    group, size = [], 0
                if c is not None:
                    group.append(c)
                    size += len(c) + 1
            return "\n".join(out)

    def evaluate(self, paths, first=("execute \\_PIC 1",)):
        """path -> integer, list (package), bytes (buffer), str, or None"""
        res, groups = {}, []
        room = 480 - sum(len(c) + 1 for c in first)
        for p in paths:
            if not groups or sum(len(q) + 10 for q in groups[-1] + [p]) > room:
                groups.append([])
            groups[-1].append(p)

        def one(part):
            text = self.run(list(first) + ["evaluate " + p for p in part])
            # one block for each command, in their order; acpiexec spells the names its own way
            blocks = re.split(r"\n(?=Evaluating )", text)[1 + len(first):]
            if len(blocks) != len(part):
                raise RuntimeError("acpiexec ended early in %s: %s" % (part, text[-600:]))
            return zip(part, blocks)

        with ThreadPoolExecutor(6) as pool:
            for pairs in pool.map(one, groups):
                for path, block in pairs:
                    m = re.search(r"returned object .*?\n(.*)", block, re.S)
                    res[path] = _object(m[1].split("\n")) if m else None
        return res


def _object(lines):
    v, _ = _parse(lines, 0)
    return v


def _parse(lines, i):
    if i >= len(lines):
        return None, i
    l = lines[i]
    ind = len(l) - len(l.lstrip())
    m = re.match(r"\s*\[Integer\] = ([0-9A-F]+)", l)
    if m:
        return int(m[1], 16), i + 1
    m = re.match(r'\s*\[String\] Length \w+ = "(.*)"', l)
    if m:
        return m[1], i + 1
    m = re.match(r"\s*\[Buffer\] Length (\w+) =", l)
    if m:
        data, i = b"", i + 1
        m1 = re.match(r".*= +((?:[0-9A-F]{2} )+)", l)
        if m1:
            data = bytes.fromhex(m1[1])
        while i < len(lines):
            h = re.match(r"\s*[0-9A-F]{4}: ((?:[0-9A-F]{2} )+)", lines[i])
            if not h:
                break
            data += bytes.fromhex(h[1])
            i += 1
        return data[:int(m[1], 16)], i
    m = re.match(r"\s*\[Package\] Contains (\d+) Elements", l)
    if m:
        out, i = [], i + 1
        for _ in range(int(m[1])):
            v, i = _parse(lines, i)
            out.append(v)
        return out, i
    m = re.search(r"\[Object Reference\].*Name (\w+)", l)
    if m:
        return "&" + m[1], i + 1
    del ind
    return None, i + 1
