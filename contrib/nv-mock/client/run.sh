#!/usr/bin/env bash
# run.sh NAME "NV-MOCK PROPS" "CMDS" [INJECT_AFTER_S HMP]: boots the client guest (host kernel, busybox, nvmock-client)
# against the mock and runs CMDS (nvmock-client commands, ";"-separated, "~" for spaces). Optionally sends one HMP
# command (e.g. qom-set /machine/peripheral/gpu monitor none) INJECT_AFTER_S seconds in. Headless, 1 GiB.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
name=$1 props=$2 cmds=$3
: "${QEMU:?}" "${INITRD:?client initramfs}"
OUT=${OUT:-$here/out}; mkdir -p "$OUT"
"$QEMU" -name "nvmock-client-$name" -nodefaults -machine q35,accel=kvm -cpu host -smp 2 -m 1G \
	-kernel "${KERNEL:-/lib/modules/$(uname -r)/vmlinuz}" -initrd "$INITRD" -append "console=ttyS0 loglevel=3 nvc=$cmds" \
	-device pcie-root-port,id=rp0,chassis=1,slot=0 -device "nv-mock,id=gpu,bus=rp0,$props" \
	-display none -vga none -qmp "unix:$OUT/$name.qmp,server=on,wait=off" -trace "nv_mock_hpd,file=$OUT/$name.trace" \
	-serial stdio -monitor none > "$OUT/$name.log" 2>&1 < /dev/null &
pid=$!
if [ -n "${4:-}" ]; then sleep "$4"; python3 -I "$here/../macos/qmp.py" "$OUT/$name.qmp" hmp "$5" > /dev/null; fi
wait $pid || true
rm -f "$OUT/$name.qmp"
grep -E "^===|^BOOT|^GPIO|^EDID|^VBLANK" "$OUT/$name.log"
