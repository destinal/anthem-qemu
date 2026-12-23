#!/usr/bin/env python3
"""dma-audit.py [QEMU] [-v] [-k WORD]: drives the rtl8125 model through qtest, without a guest, and checks its DMA audit.

Each case makes one deliberate mistake (as a driver, or with x-break= as the model) and names the flags the audit must
show for it. The clean cases must give none. Exit code 0: all as expected.
SPDX-License-Identifier: GPL-2.0-or-later
"""
import json, os, re, socket, struct, subprocess, sys, tempfile, time

args = [a for a in sys.argv[1:]]
VERBOSE = '-v' in args
ONLY = args[args.index('-k') + 1] if '-k' in args else ''
args = [a for i, a in enumerate(args) if a not in ('-v', '-k') and (i == 0 or args[i - 1] != '-k')]
QEMU = args[0] if args else os.environ.get('QEMU', 'qemu-system-x86_64')
PCBIOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../pc-bios')
BAR = 0xe0000000
MAC = bytes.fromhex('525400123456')
RXR, TXR, BUF, TXB, STATS = 0x100000, 0x120000, 0x200000, 0x400000, 0x500000
N = 16
OWN, EOR, FS, LS = 1 << 31, 1 << 30, 1 << 29, 1 << 28


class Card:
    def __init__(self, props='', dev='rtl8125', mem='512M'):
        self.dir = tempfile.TemporaryDirectory(prefix='rtl8125-')
        d = self.dir.name
        self.log = open(d + '/log', 'w+')
        srv = {}
        for n in ('qtest', 'qmp'):
            srv[n] = socket.socket(socket.AF_UNIX)
            srv[n].bind(f'{d}/{n}')
            srv[n].listen(1)
        self.net = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.net.bind(d + '/peer')
        self.net.settimeout(2)
        self.p = subprocess.Popen(
            [QEMU, '-L', PCBIOS, '-M', 'q35', '-accel', 'qtest', '-m', mem, '-nodefaults', '-display', 'none',
             '-qtest', f'unix:{d}/qtest', '-qmp', f'unix:{d}/qmp',
             '-netdev', f'dgram,id=n0,local.type=unix,local.path={d}/card,remote.type=unix,remote.path={d}/peer',
             '-device', f'{dev},netdev=n0,id=c0,addr=4,mac=52:54:00:12:34:56,an-delay-ms=1' + (',' + props if props else '')],
            stdout=self.log, stderr=subprocess.STDOUT)
        for n in srv:
            srv[n].settimeout(20)
        self.q = srv['qtest'].accept()[0].makefile('rw')
        self.m = srv['qmp'].accept()[0].makefile('rw')
        self.m.readline()
        self.qmp('qmp_capabilities')
        self.cfg(0x18, BAR)
        self.cfg(0x20, BAR + 0x100000)
        self.cfg(0x04, 6)
        self.cmd('clock_step 3000000000')

    def close(self):
        self.p.terminate()
        self.p.wait()
        self.log.seek(0)
        out = self.log.read()
        if VERBOSE:
            print(out)
        self.dir.cleanup()
        return out

    def qmp(self, c, **a):
        self.m.write(json.dumps({'execute': c, 'arguments': a}) + '\n')
        self.m.flush()
        while True:
            r = json.loads(self.m.readline())
            if 'return' in r:
                return r['return']
            assert 'error' not in r, r

    def cmd(self, s):
        self.q.write(s + '\n')
        self.q.flush()
        while True:
            r = self.q.readline()
            assert r, 'QEMU is gone: ' + open(self.dir.name + '/log').read()
            if r.startswith('OK'):
                return r.split()[1:]
            assert not r.startswith('ERR'), (s, r)

    def cfg(self, reg, v):
        self.cmd('outl 0xcf8 0x%x' % (0x80000000 | 4 << 11 | reg))
        self.cmd('outl 0xcfc 0x%x' % v)

    def rcfg(self, reg):
        self.cmd('outl 0xcf8 0x%x' % (0x80000000 | 4 << 11 | reg))
        return int(self.cmd('inl 0xcfc')[0], 16)

    def w(self, reg, v, size=4):
        self.cmd('write%s 0x%x 0x%x' % ({1: 'b', 2: 'w', 4: 'l'}[size], BAR + reg, v))

    def r(self, reg, size=4):
        return int(self.cmd('read%s 0x%x' % ({1: 'b', 2: 'w', 4: 'l'}[size], BAR + reg))[0], 16)

    def ocp(self, reg, v):
        self.w(0xb0, 0x80000000 | reg << 15 | v)

    def put(self, a, b):
        self.cmd('write 0x%x 0x%x 0x%s' % (a, len(b), b.hex()))

    def get(self, a, n):
        return bytes.fromhex(self.cmd('read 0x%x 0x%x' % (a, n))[0][2:])

    def suspicious(self):
        return self.qmp('qom-get', path='/machine/peripheral/c0', property='dma-suspicious')

    # ---- what a driver does ----
    def desc(self, i, buf, length, eor):
        c = OWN | (EOR if eor else 0) | length
        return {'new': struct.pack('<QII', buf, 0, c), 'old': struct.pack('<IIQ', c, 0, buf),
                '32': struct.pack('<QQQII', 0, 0, buf, 0, c)}[self.fmt]

    def status(self, i):
        size, off = {'new': (16, 12), 'old': (16, 0), '32': (32, 28)}[self.fmt]
        return struct.unpack('<I', self.get(self.rxr + i * size + off, 4))[0]

    def rings(self, buf=BUF, length=2048, eor=True, same=False):
        for i in range(N):
            d = self.desc(i, buf if same else buf + i * 2048, length, eor and i == N - 1)
            self.put(self.rxr + i * len(d), d)
        self.put(TXR, b'\0' * 32 * N)
        self.put(TXR + 32 * (N - 1), struct.pack('<I', EOR))

    def addresses(self, half=False):
        self.w(0xe4, self.rxr & 0xffffffff)
        if not half:
            self.w(0xe8, self.rxr >> 32)
        self.w(0x20, TXR)
        self.w(0x24, 0)

    def start(self, fmt='32', rxr=RXR, half=False, on=True, **k):
        self.fmt, self.rxr = fmt, rxr
        self.w(0x50, 0xc0, 1)
        self.w(0xd3, 0, 1)
        self.ocp(0xe8de, 0)
        self.rings(**k)
        self.addresses(half)
        self.w(0x44, 0x40000c00 | 0x0a | (1 << 24 if fmt == '32' else 0))
        self.w(0xd8, 2 if fmt == 'new' else 0, 1)
        self.ocp(0xeb58, 1)
        if on:
            self.w(0x37, 0x0c, 1)

    def reset(self):
        self.w(0x37, 0x10, 1)
        self.cmd('clock_step 1000000')

    def frame(self, n=590):
        return b'\xff' * 6 + MAC[::-1] + b'\x88\xb5' + bytes((k * 7) & 255 for k in range(n - 14))

    def send(self, n=590):
        f = self.frame(n)
        self.net.sendto(f, self.dir.name + '/card')
        time.sleep(.15)
        self.cmd('clock_step 2000000')
        return f

    def transmit(self, f, opts2=0):
        self.put(TXB, f)
        self.put(TXR, struct.pack('<IIQ', OWN | FS | LS | len(f), opts2, TXB))
        self.w(0x90, 1, 2)
        self.cmd('clock_step 1000')
        got = self.net.recv(65536)
        assert not struct.unpack('<I', self.get(TXR, 4))[0] & OWN, 'TX descriptor not handed back'
        return got


results = []


def case(name, want, fn, **k):
    if ONLY not in name:
        return
    c = Card(**k)
    err = ''
    try:
        fn(c)
        n = c.suspicious()
    except Exception as e:
        err, n = f'{type(e).__name__}: {e}'[:300], -1
    out = c.close()
    flags = set()
    for m in re.finditer(r'suspicious DMA write.* flags((?: [A-Z]+)+)', out):
        flags |= set(m[1].split())
    ok = not err and flags == set(want.split()) and (n > 0) == bool(want)
    results.append(ok)
    print('%-5s %-34s want [%s] got [%s] count %d %s' % ('ok' if ok else 'BAD', name, want, ' '.join(sorted(flags)), n, err))


def receives(fmt, **k):
    def f(c):
        c.start(fmt, **k)
        for i in range(N + 2):              # once round the ring
            sent = c.send(200 + i)
            j = i % N
            st = c.status(j)
            assert not st & OWN, f'descriptor {j} not used, status 0x{st:x}'
            assert st & 0x3fff == len(sent) + 4, f'length {st & 0x3fff}'
            a = k.get('buf', BUF) + j * 2048
            assert c.get(a, len(sent)) == sent, 'wrong data'
            d = c.desc(j, a, 2048, j == N - 1)
            c.put(c.rxr + j * len(d), d)
        assert c.transmit(c.frame(300)) == c.frame(300)
    return f


for dev, rev, fmt in (('rtl8125', 0x641, '32'), ('rtl8125', 0x609, '32'), ('rtl8125', 0x641, 'old'), ('rtl8125', 0x708, '32'),
                      ('rtl8125', 0x688, 'new'), ('rtl8125', 0x689, 'new'), ('rtl8125', 0x681, 'new'), ('rtl8125', 0x708, 'new'),
                      ('rtl8125', 0x688, 'old'), ('rtl8125', 0x681, '32'), ('rtl8126', 0x649, 'new'), ('rtl8126', 0x64a, 'new')):
    case(f'clean {rev:x} {fmt}', '', receives(fmt), dev=dev, props=f'hwrev={rev},audit-scan=on')


def past_end(c):
    # buffers whose address has bit 31 set, and page-table-like words behind the ring: read with the wrong layout, the
    # address is taken for the command word, the end mark isn't seen and a frame goes to where those words point
    c.start('new', buf=0x180000000)
    c.put(RXR + 16 * N, struct.pack('<QQ', 0x180000063, 0x600063) * 64)
    for i in range(N + 8):
        c.net.sendto(c.frame(80), c.dir.name + '/card')
    time.sleep(.3)
    assert c.get(0x600000, 4096) == b'\0' * 4096, 'a frame was written to memory never given to the card'
    assert not c.status(0) & OWN and not c.status(N - 1) & OWN, 'nothing received'


for rev in (0x688, 0x681):
    case(f'high buffers, {rev:x} new', '', past_end, mem='8G', props=f'hwrev={rev}')


def txsum(c):
    c.start()
    ip = bytearray(struct.pack('>BBHHHBBH4s4s', 0x45, 0, 20 + 8 + 100, 1, 0, 64, 17, 0, b'\x0a\0\x02\x0f', b'\x0a\0\x02\x02'))
    f = b'\xff' * 6 + MAC + b'\x08\0' + bytes(ip) + struct.pack('>HHHH', 1000, 2000, 108, 0) + bytes(range(100))
    out = c.transmit(f, 1 << 31 | 1 << 29)
    assert out[40:42] != b'\0\0' and out[24:26] != b'\0\0', 'no checksum filled in'
    assert c.get(TXB, len(f)) == f, 'the model wrote into the TX buffer'


case('tx checksum leaves the buffer', '', txsum)


def late_end(lose):
    # the send ring's end mark comes only with its last descriptor, as Linux does it
    def f(c):
        c.start()
        c.put(TXR, b'\0' * 32 * (N + 4))
        for i in range(3 * N + 2):
            j = N if lose and i == 2 * N else i % N
            c.put(TXB, c.frame(80))
            end = EOR if j == N - 1 and not (lose and i == 2 * N - 1) else 0
            c.put(TXR + j * 32, struct.pack('<IIQ', OWN | FS | LS | end | 80, 0, TXB))
            c.w(0x90, 1, 2)
            c.cmd('clock_step 1000')
            c.net.recv(65536)
            if j == N:
                break
    return f


case('send ring, end mark comes late', '', late_end(False))
case('send ring, end mark lost', 'OUTSIDE', late_end(True))


def stray_mark(c):
    c.start(buf=TXR + 0x1000)
    c.put(TXR, b'\0' * 32 * N)
    c.put(TXR + 0x8000, struct.pack('<I', EOR))
    c.transmit(c.frame(80))
    c.send()
    assert not c.status(0) & OWN


case('stray mark behind the send ring', '', stray_mark)


def nothing(prepare):
    def f(c):
        prepare(c)
        before = c.get(BUF, 4096)
        c.send()
        assert c.get(BUF, 4096) == before, 'received'
        assert c.status(0) & OWN, 'descriptor used'
    return f


def stopping(c):
    c.start()
    c.w(0x37, 0x8c, 1)


def off(c):
    c.start()
    c.w(0x37, 0, 1)


def after_reset(c):
    c.start()
    c.w(0xf2, 8, 1)
    c.reset()
    c.w(0xf2, 0, 1)
    c.w(0x37, 0x0c, 1)


def then_send(prepare, n=590):
    def f(c):
        prepare(c)
        c.send(n)
    return f


case('nothing after a stop request', '', nothing(stopping))
case('nothing with the receiver off', '', nothing(off))
case('nothing after reset, old ring', '', nothing(after_reset))
case('nothing with half a ring address', '', nothing(lambda c: c.start(half=True)))

case('receiver off', 'OFF STALE', then_send(off), props='x-break=off')
case('receive gate closed', 'OFF', then_send(lambda c: (c.start(), c.w(0xf2, 8, 1))), props='x-break=off')
case('stop requested', 'STALE', then_send(stopping), props='x-break=off')
case('reset, ring not written again', 'STALE', then_send(after_reset), props='strict=off')
case('longer than posted', 'LONG', then_send(lambda c: c.start(length=128)), props='x-break=long')


def not_owned(c):
    c.start()
    d = bytearray(c.desc(0, BUF, 2048, False))
    d[31] &= 0x7f
    c.put(RXR, bytes(d))
    c.send()


case('descriptor not ours', 'NOTOWNED', not_owned, props='x-break=own')
case('status outside the ring', 'OUTSIDE', then_send(lambda c: c.start()), props='x-break=status')
case('ring without an end', 'OUTSIDE', then_send(lambda c: c.start(eor=False)))


def lost_end(c):
    c.start()
    c.put(RXR + 32 * N, c.desc(0, BUF + 0x100000, 2048, False))
    c.send()
    c.put(RXR + 32 * (N - 1) + 28, struct.pack('<I', OWN | 2048))       # the refill forgot the end mark
    for i in range(N):
        c.send(100)
    assert c.get(BUF + 0x100000, 6) == b'\xff' * 6


case('end mark lost in a refill', 'OUTSIDE', lost_end)


def moved(c):
    c.start()
    for i in range(N):
        d = c.desc(i, BUF + 0x80000 + i * 2048, 2048, i == N - 1)
        c.put(RXR + 0x10000 + i * len(d), d)
    c.w(0xe4, RXR + 0x10000)
    c.w(0xe8, 0)
    c.send()


case('ring moved while running', 'MOVED', moved)
case('buffer is not memory', 'BADADDR', then_send(lambda c: c.start(buf=0x8000080000000000)))
case('buffer at address 0', 'BADADDR', then_send(lambda c: c.start(buf=0)))
case('buffer inside the ring', 'NOTOWNED RINGHIT', then_send(lambda c: c.start(buf=RXR), 64))
case('buffer posted twice', 'TWICE', then_send(lambda c: c.start(same=True)), props='audit-scan=on')


def counters(high):
    def f(c):
        c.start()
        if high:
            c.w(0x14, 0)
        c.w(0x10, STATS)
        c.w(0x10, STATS | 8)
        c.cmd('clock_step 1000')
        assert not c.r(0x10) & 8
    return f


case('counters', '', counters(True))
case('counters, high half not written', 'STALE', counters(False))


def message(addr):
    def f(c):
        c.cfg(0x54, addr)
        c.cfg(0x58, 0)
        c.cfg(0x5c, 0x41)
        c.cfg(0x50, c.rcfg(0x50) | 1 << 16)
        c.start()
        c.w(0x38, 1)
        c.send()
    return f


case('interrupt message', '', message(0xfee00000))
case('interrupt message into memory', 'BADADDR', message(0x600000))


def blocked(c):
    c.start(length=128)
    c.send()
    assert c.get(BUF, 2048) == b'\0' * 2048, 'written'


case('audit-block keeps memory', 'LONG', blocked, props='x-break=long,audit-block=on')
print(f'{sum(results)} of {len(results)} as expected')
sys.exit(sum(results) != len(results))
