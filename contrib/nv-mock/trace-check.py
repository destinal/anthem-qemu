#!/usr/bin/env python3
"""trace-check.py: check nv-mock against register traces of a real card.

  trace-check.py regs   MMIOTRACE BAR0_PHYS            -> a regs= string: the first value the real card returned for
                                                           every BAR0 register its driver read (the state at power-on
                                                           as the driver found it), for -device nv-mock,regs=...
  trace-check.py compare MMIOTRACE BAR0_PHYS NVMOCK.TRACE -> for every register read in both runs of the same driver:
                                                           the first value on the card and on the mock; mismatches,
                                                           and registers the mock does not model
MMIOTRACE is Linux's mmiotrace text output (Documentation/trace/mmiotrace.rst: "R width time map phys value pc pid"),
e.g. NVIDIA's own driver loaded on the real card under the lab's netbooted Linux. NVMOCK.TRACE is QEMU's
-trace "nv_mock_*,file=..." output for the same driver against the mock. BAR0_PHYS is the card's BAR0 address in the
mmiotrace run (lspci), or "auto": the first NVIDIA function's in the trace's PCIDEV lines. Only BAR0 is compared: BAR1 and BAR3 contents depend on what the driver wrote before.
SPDX-License-Identifier: MIT
"""
import re, sys

def real_reads(path, bar0, size=64 << 20):
    first = {}
    for line in open(path, errors='replace'):
        f = line.split()
        if len(f) >= 6 and f[0] == 'R':
            phys, val = int(f[4], 16), int(f[5], 16)
            if bar0 <= phys < bar0 + size and int(f[1]) == 4:
                first.setdefault(phys - bar0, val)
    return first

def mock_reads(path):
    first, unmodelled = {}, set()
    rx = re.compile(r'nv_mock_bar0_(read|range_read|unmodelled_read) 0x([0-9a-f]+)/4 -> 0x([0-9a-f]+)')
    for line in open(path, errors='replace'):
        m = rx.search(line)
        if m:
            off = int(m.group(2), 16)
            first.setdefault(off, int(m.group(3), 16))
            if m.group(1) == 'unmodelled_read':
                unmodelled.add(off)
    return first, unmodelled

if len(sys.argv) < 4 or sys.argv[1] not in ('regs', 'compare'):
    sys.exit(__doc__)
def bar0_of(path):
    for line in open(path, errors='replace'):
        f = line.split()
        if len(f) > 4 and f[0] == 'PCIDEV' and f[2].lower().startswith('10de'):
            return int(f[4], 16) & ~0xf
    sys.exit('no NVIDIA function (PCIDEV 10de....) in ' + path)

bar0 = bar0_of(sys.argv[2]) if sys.argv[3] == 'auto' else int(sys.argv[3], 0)
real = real_reads(sys.argv[2], bar0)
if sys.argv[1] == 'regs':
    print(','.join('0x%x=0x%x' % (o, v) for o, v in sorted(real.items())))
    sys.exit(0)
mock, unmodelled = mock_reads(sys.argv[4])
bad = 0
for off in sorted(set(real) & set(mock)):
    r, m = real[off], mock[off]
    tag = 'UNMODELLED' if off in unmodelled else ('ok' if r == m else 'MISMATCH')
    bad += tag == 'MISMATCH'
    if tag != 'ok':
        print('0x%06x real 0x%08x mock 0x%08x %s' % (off, r, m, tag))
print('%d registers read in both, %d mismatches, %d unmodelled; %d read only on the card, %d only on the mock' %
      (len(set(real) & set(mock)), bad, len(set(real) & unmodelled), len(set(real) - set(mock)),
       len(set(mock) - set(real))))
