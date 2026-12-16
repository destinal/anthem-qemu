#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Boot the cp210x test guest with usb-cp210x on a socket chardev and play
the host side.

    QEMU=/path/to/qemu-system-x86_64 run.py main|break [OUT]

main:  Linux's cp210x driver binds; data goes both ways at several rates (the
       host echoes everything back); line settings, flow control, event
       insertion, modem lines, break, hang-up; then device_del, device_add.
break: the chardev is a mux, and the host sends a break (C-a b) that the
       guest reads as \\377 \\0 \\0.
Writes OUT/MODE-console.log (the guest's serial console) and
OUT/MODE-trace.log (QEMU's usb_cp210x_* trace). The guest's VGA console shows
the same log in a window (DISPLAY_OPT=none for no window).
"""
import json
import os
import socket
import subprocess
import sys
import threading
import time

here = os.path.dirname(os.path.abspath(__file__))
mode = sys.argv[1]
out = os.path.abspath(sys.argv[2] if len(sys.argv) > 2
                      else os.path.join(here, 'out'))
os.makedirs(out, exist_ok=True)
qemu = os.environ['QEMU']
kernel = os.environ.get('KERNEL',
                        '/lib/modules/%s/vmlinuz' % os.uname().release)
cp_sock = os.path.join(out, mode + '-cp.sock')
qmp_sock = os.path.join(out, mode + '-qmp.sock')
for p in (cp_sock, qmp_sock):
    if os.path.exists(p):
        os.unlink(p)
mux = ',mux=on' if mode == 'break' else ''
# DEVICE=usb-cp2105 for the dual part (its first UART on the socket)
device = os.environ.get('DEVICE', 'usb-cp210x')
cmd = [qemu, '-name', 'cp210x-' + mode, '-nodefaults',
       '-machine', 'q35,accel=kvm', '-cpu', 'host', '-smp', '2', '-m', '2G',
       '-vga', 'std', '-display', os.environ.get('DISPLAY_OPT', 'gtk'),
       '-kernel', kernel, '-initrd', os.path.join(out, 'initramfs.cpio'),
       '-append', 'console=tty0 console=ttyS0 loglevel=4 test=' + mode,
       '-device', 'qemu-xhci,id=xhci',
       '-chardev', 'socket,id=cp,path=%s,server=on,wait=off%s' % (cp_sock, mux),
       '-device', device + ',id=cp210x,bus=xhci.0,chardev=cp',
       '-qmp', 'unix:%s,server=on,wait=off' % qmp_sock,
       '-trace', 'usb_cp210x_*', '-D', os.path.join(out, mode + '-trace.log'),
       '-serial', 'stdio', '-monitor', 'none']
cmd += os.environ.get('QEMU_EXTRA', '').split()
q = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                     stderr=subprocess.STDOUT)
print('qemu pid', q.pid, flush=True)


def connect(path):
    for _ in range(100):
        try:
            s = socket.socket(socket.AF_UNIX)
            s.connect(path)
            return s
        except OSError:
            time.sleep(0.1)
    raise SystemExit('cannot connect to ' + path)


cp = connect(cp_sock)
qmp = connect(qmp_sock)
qf = qmp.makefile('rw')
qf.readline()


def qmp_cmd(name, **args):
    qf.write(json.dumps({'execute': name, 'arguments': args}) + '\n')
    qf.flush()
    while True:
        r = json.loads(qf.readline())
        if 'event' in r:
            print('qmp event', r['event'], r.get('data'), flush=True)
            continue
        print('qmp', name, '->', r, flush=True)
        return r


qmp_cmd('qmp_capabilities')
echoed = [0]


def echo():
    # Everything the guest sends comes straight back. A mux takes C-a as its
    # escape, so double it.
    while True:
        try:
            d = cp.recv(65536)
        except OSError:
            return
        if not d:
            return
        echoed[0] += len(d)
        cp.sendall(d.replace(b'\x01', b'\x01\x01') if mux else d)


threading.Thread(target=echo, daemon=True).start()
log = open(os.path.join(out, mode + '-console.log'), 'w')
deadline = time.time() + 300
for raw in q.stdout:
    line = raw.decode(errors='replace').rstrip('\r\n')
    log.write(line + '\n')
    log.flush()
    print(line, flush=True)
    if line.startswith('@@ UNPLUG'):
        qmp_cmd('device_del', id='cp210x')
    elif line.startswith('@@ REPLUG'):
        qmp_cmd('device_add', driver=device, id='cp210x',
                bus='xhci.0', chardev='cp')
    elif line.startswith('BRKIN waiting'):
        time.sleep(0.5)
        cp.sendall(b'\x01b')
        print('host: sent C-a b (break)', flush=True)
    if time.time() > deadline:
        print('TIMEOUT', flush=True)
        q.kill()
        break
q.wait()
print('host: echoed %d bytes; qemu exit %d' % (echoed[0], q.returncode),
      flush=True)
for p in (cp_sock, qmp_sock):
    if os.path.exists(p):
        os.unlink(p)
