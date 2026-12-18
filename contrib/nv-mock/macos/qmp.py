#!/usr/bin/env python3
# qmp.py SOCKET COMMAND...: screendump FILE.png | quit | qom-set PATH PROP VALUE | hmp 'command'
# A small QMP client for the nv-mock tests (screendumps come out as PNG).
# SPDX-License-Identifier: MIT
import json, os, socket, struct, sys, zlib

def connect(path):
    s = socket.socket(socket.AF_UNIX); s.settimeout(30); s.connect(path)
    f = s.makefile('rw'); f.readline()
    def cmd(c, **a):
        f.write(json.dumps({'execute': c, 'arguments': a}) + '\n'); f.flush()
        while True:
            r = json.loads(f.readline())
            if 'return' in r or 'error' in r:
                return r
    cmd('qmp_capabilities')
    return cmd

def ppm_to_png(ppm, png):
    d = open(ppm, 'rb').read()
    magic, dims, maxv, px = d.split(b'\n', 3)
    w, h = map(int, dims.split())
    raw = b''.join(b'\0' + px[y * w * 3:(y + 1) * w * 3] for y in range(h))
    ch = lambda t, b: struct.pack('>I', len(b)) + t + b + struct.pack('>I', zlib.crc32(t + b) & 0xffffffff)
    open(png, 'wb').write(b'\x89PNG\r\n\x1a\n' + ch(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0)) +
                          ch(b'IDAT', zlib.compress(raw)) + ch(b'IEND', b''))

cmd = connect(sys.argv[1]); op = sys.argv[2]
if op == 'screendump':
    out = os.path.abspath(sys.argv[3]); tmp = out + '.ppm'
    r = cmd('screendump', filename=tmp)
    if 'error' in r: sys.exit(str(r))
    ppm_to_png(tmp, out); os.remove(tmp)
elif op == 'quit':
    cmd('quit')
elif op == 'qom-set':
    print(cmd('qom-set', path=sys.argv[3], property=sys.argv[4], value=sys.argv[5]))
elif op == 'hmp':
    print(cmd('human-monitor-command', **{'command-line': sys.argv[3]}).get('return', ''))
