#!/usr/bin/env bash
# run.sh NAME [nv-mock properties]: boots the oracle guest once with -device nv-mock,<properties> behind a PCIe root
# port, every nv_mock_* trace event on, then powers off. Headless, 2 GiB, KVM.
#   QEMU       qemu-system-x86_64 with nv-mock (required)
#   KERNEL     the guest kernel (default: the host's, /lib/modules/$(uname -r)/vmlinuz)
#   APPEND     more kernel arguments: open=0, nvreg=NVreg_X=Y (repeatable)
#   QEMU_EXTRA more QEMU arguments.  OUT: output folder (default ./out)
# Results: $OUT/NAME.log (serial console), $OUT/NAME.trace (nv_mock_* events)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-$here/out}; name=$1; shift
props=${1:-card=tu116}
: "${QEMU:?qemu-system-x86_64 with nv-mock}"
timeout 300 "$QEMU" -name "nv-oracle-$name" -nodefaults -machine q35,accel=kvm -cpu host -smp 2 -m 2G \
	-kernel "${KERNEL:-/lib/modules/$(uname -r)/vmlinuz}" -initrd "$OUT/initramfs.cpio" \
	-append "console=ttyS0 loglevel=7 ${APPEND:-}" \
	-device pcie-root-port,id=rp0,chassis=1,slot=0 -device "nv-mock,bus=rp0,$props" \
	-display none -vga none -trace "nv_mock_*,file=$OUT/$name.trace" ${QEMU_EXTRA:-} \
	-serial stdio -monitor none > "$OUT/$name.log" 2>&1 < /dev/null || echo "qemu exit $?"
grep -E "^=== |NVRM" "$OUT/$name.log" | head -80
