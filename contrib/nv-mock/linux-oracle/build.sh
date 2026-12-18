#!/usr/bin/env bash
# Builds the Linux oracle guest: the host's own kernel and NVIDIA open kernel module (nvidia.ko) in an initramfs
# with busybox and the init below. NVIDIA's driver then probes the mock exactly as it probes a real card, and the
# point where it stops (and every register it touched, in QEMU's nv_mock_* trace) says what the model lacks.
# The module and its GSP firmware are the host's: build on the host that runs the guest. Nothing here is committed.
#   BUSYBOX   a static busybox (required)
#   NVIDIA_KO the module (default: the running kernel's, from modinfo)
#   FIRMWARE  folder with gsp_*.bin and ucodes_*.bin (default /lib/firmware/nvidia/<module version>); FIRMWARE=none leaves it out
#   OUT       output folder (default ./out)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-$here/out}; mkdir -p "$OUT"
: "${BUSYBOX:?a static busybox}"
ko=${NVIDIA_KO:-$(modinfo -n nvidia)}
ver=$(modinfo -F version "$ko")
fw=${FIRMWARE:-/lib/firmware/nvidia/$ver}
R=$OUT/root; rm -rf "$R"; mkdir -p "$R"/{bin,lib/modules,lib/firmware/nvidia,proc,sys,dev,tmp}
cp "$BUSYBOX" "$R/bin/busybox"; cp "$here/init" "$R/init"; chmod +x "$R/init"
case $ko in *.zst) zstd -qdc "$ko" ;; *.xz) xz -dc "$ko" ;; *) cat "$ko" ;; esac > "$R/lib/modules/nvidia.ko"
if [ "$fw" != none ]; then
	mkdir -p "$R/lib/firmware/nvidia/$ver"; cp "$fw"/*.bin "$R/lib/firmware/nvidia/$ver/"
fi
echo "$ver" > "$R/nvidia-version"
(cd "$R" && find . | cpio -o -H newc --quiet) > "$OUT/initramfs.cpio"
rm -rf "$R"
echo "built $OUT/initramfs.cpio (nvidia $ver, kernel $(uname -r))"
