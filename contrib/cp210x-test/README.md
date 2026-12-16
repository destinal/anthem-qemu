# cp210x-test: usb-cp210x checked with Linux's cp210x driver

A small Linux guest that drives `usb-cp210x` (or `usb-cp2105`) on `qemu-xhci` with the host kernel's own `cp210x`
module, while `run.py` plays the far end of the serial line on the device's socket chardev: it echoes back
everything the guest sends, unplugs and replugs the adapter over QMP, and sends a break.

    BUSYBOX=/path/to/static/busybox OUT=out ./build.sh
    QEMU=/path/to/qemu-system-x86_64 ./run.py main out            # the whole check
    QEMU=... ./run.py break out                                   # a break from the host side
    DEVICE=usb-cp2105 QEMU=... ./run.py main out                  # the dual part, first UART

The guest runs the host's kernel (USB, xHCI and usbserial built in, `cp210x` as a module), so build and run it on
the same host. It needs 2 GiB. `DISPLAY_OPT=none` runs it without a window; `QEMU_EXTRA` adds QEMU arguments
(for example `-trace usb_xhci_*`).

`main` checks, each line starting with PASS or FAIL:

- the driver binds (`cp210x converter now attached to ttyUSB0`);
- 4 KiB both ways, raw 8N1, at 300, 9600, 57600, 115200, 230400, 460800, 921600 and 1000000 baud, and 256 KiB at
  115200 and 921600;
- line settings 7O2, 5N1, 6E1, 8M1, 8S1, 7E1, 8N2 and 8N1, RTS/CTS and XON/XOFF flow control, and with INPCK
  event insertion (bytes equal to the escape 0xec come through unchanged);
- DTR and RTS on and off (TIOCMBIS/TIOCMBIC/TIOCMGET), a break (tcsendbreak), a hang-up (B0);
- `device_del`: the tty goes away; `device_add`: it comes back and carries data.

`break` turns on event insertion (INPCK, PARMRK) and waits for the host's break, which reaches the guest as
`\377 \0 \0`. The chardev is a mux for this, whose C-a b sends the break.

Results: `OUT/MODE-run.log` (the guest's console with the host's notes), `OUT/MODE-console.log` and
`OUT/MODE-trace.log` (QEMU's `usb_cp210x_*` trace: every request the driver sent, with the line settings,
modem lines and flow control it asked for).
