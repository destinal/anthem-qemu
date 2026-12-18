#!/usr/bin/env python3
# summarize.py RUN_DIR...: what NVClean decided (its kernel log lines) and what it did to the mock (trace counts).
# SPDX-License-Identifier: MIT
import collections, os, re, sys

KEY = re.compile(r'nvclean [0-9.]+: (10de:|BAR[013] |the boot screen|showing|not taking|not a Turing|built for|off \(|'
                 r'GPU (up|not started)|stage failed|BAR1 block|time limit|interrupts|RM does not|state file|'
                 r'.*FAILED|.*refused|.*panic|.*untested|.*no address|.*address 0|.*not in this card|.*does not answer|.*0xffffffff|.*not usable)', re.I)
record = '--record' in sys.argv
REC = re.compile(r'^(build|result|stage) |mock BAR1 test:|mock BAR1 \+0x[0-9a-f]+: FAILED|display: (mock surface|lit|not started|mock:|surface at|stopped|mode set failed|undoing)|'
                 r'nvc_mock_(fail|hang)|nvc_stop: stopping|time limit|came back after|display steps: \d+ taken|BAR1 block 0x.* was|PMC_BOOT_42.*(Turing|Blackwell)|firmware.*(not found|missing)')
for run in [a for a in sys.argv[1:] if a != '--record']:
    name = os.path.basename(run.rstrip('/'))
    log = open(os.path.join(run, 'serial.log'), 'rb').read().decode('utf-8', 'replace')
    print('=== %s' % name)
    try:
        print('boot line extra:', open(os.path.join(run, 'xargs.txt')).read().split('m27aot_crash_detail=1')[-1].strip() or '-')
    except OSError:
        pass
    seen = set()
    for line in log.splitlines():
        m = re.search(r'nvclean [0-9.]+: .*', line)
        if m and KEY.search(m.group(0)):
            t = re.sub(r'^nvclean [0-9.]+: ', '', m.group(0))
            if t not in seen:
                seen.add(t); print('  ', t[:150])
    if 'panic(' in log:
        i = log.index('panic('); print('   PANIC:', log[i:i + 200].splitlines()[0])
    st = os.path.join(run, 'nvclean.state')
    if record:
        if not os.path.exists(st):
            print('   (no record fetched)')
        else:
            seen2 = set()
            text = open(st, errors='replace').read()
            errs = text.split('\nerrors:', 1)[1].split('\ntrace:')[0].strip().splitlines()[:6] if '\nerrors:' in text else []
            for line in errs:
                print('   err:', re.sub(r'^\s*[0-9.]+ ', '', line).strip()[:170])
            for line in text.split('\ntrace:')[0].split('\nerrors:')[0].splitlines():
                l = re.sub(r'^\s*[0-9.]+ ', '', line).strip()
                if REC.search(l) and l not in seen2:
                    seen2.add(l); print('   rec:', l[:170])
        sc = os.path.join(run, 'scanout.txt')
        if os.path.exists(sc):
            print('   ' + open(sc).read().splitlines()[0] + ' (scanout pointed at the logged surface)')
    tr = os.path.join(run, 'nvmock.trace')
    if os.path.exists(tr):
        c = collections.Counter(); maps = []
        for line in open(tr, errors='replace'):
            m = re.search(r'(nv_mock_\w+) (.*)', line)
            if not m: continue
            ev, rest = m.groups()
            if ev in ('nv_mock_bar0_read', 'nv_mock_bar0_write'):
                c['%s %s' % (ev[8:], rest.split()[-1] if ev.endswith('read') else rest.split()[3])] += 1
            elif ev in ('nv_mock_bar0_range_read', 'nv_mock_bar0_range_write'):
                c['%s %s' % (ev[8:], rest.split()[-1])] += 1
            elif ev.startswith('nv_mock_bar0_unmodelled'):
                c['%s %s' % (ev[8:], rest.split()[0].split('/')[0])] += 1
            elif ev in ('nv_mock_bar1_write_dropped', 'nv_mock_bar_bind', 'nv_mock_rebar_resize', 'nv_mock_pramin_window'):
                c[ev[8:]] += 1
            elif ev == 'nv_mock_bar_map':
                maps.append(rest)
        print('   final BAR placement:', '; '.join(m for m in maps[-4:]))
        writes = [k for k in c if k.startswith('bar0_write') or k.startswith('bar0_range_write') or 'unmodelled_write' in k]
        print('   BAR0 writes:', ', '.join('%s x%d' % (k.split(' ', 1)[1], c[k]) for k in sorted(writes)) or 'none')
        for k in sorted(c):
            if not k.startswith('bar0_') or 'unmodelled' in k:
                print('   %s x%d' % (k, c[k]))
