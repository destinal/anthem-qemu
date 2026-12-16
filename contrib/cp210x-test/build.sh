#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Builds the cp210x test guest: initramfs.cpio with busybox, sertool
# (static) and the host kernel's cp210x module. The guest runs the host's
# own kernel (USB, xHCI and usbserial built in, cp210x as a module).
#   BUSYBOX   a static busybox (required)
#   OUT       output folder (default ./out)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-$here/out}; mkdir -p "$OUT"
: "${BUSYBOX:?a static busybox}"
R=$OUT/root; rm -rf "$R"; mkdir -p "$R"/{bin,lib/modules,proc,sys,dev,tmp}
cp "$BUSYBOX" "$R/bin/busybox"; cp "$here/init" "$R/init"; chmod +x "$R/init"
cc -static -O2 -Wall -o "$R/bin/sertool" "$here/sertool.c"
f=/lib/modules/$(uname -r)/kernel/drivers/usb/serial/cp210x.ko
m=$R/lib/modules/cp210x.ko
if [ -f "$f.zst" ]; then zstd -qdc "$f.zst" > "$m"
elif [ -f "$f.xz" ]; then xz -dc "$f.xz" > "$m"
elif [ -f "$f" ]; then cp "$f" "$m"
else echo "the host kernel has no cp210x module" >&2; exit 1
fi
(cd "$R" && find . | cpio -o -H newc --quiet) > "$OUT/initramfs.cpio"
rm -rf "$R"
echo "built $OUT/initramfs.cpio"
