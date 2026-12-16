#!/usr/bin/env bash
# run.sh NAME venus|lvp [VAR=value...]: boots the test guest once with virtio-gpu-gl (Venus, blob, hostmem) and
# egl-headless (no window), runs vulkaninfo and vktest on every Vulkan device it sees, then powers off.
# The VAR=value words go into QEMU's environment (and so the render server's), e.g. VK_DRIVER_FILES=... to choose
# the host GPU, VKR_PLAIN_SYNC_FENCES=1 with a virglrenderer that has that switch.
#   QEMU      qemu-system-x86_64 built with --enable-virglrenderer --enable-opengl (required)
#   KERNEL    the guest kernel (default: the host's, /lib/modules/$(uname -r)/vmlinuz)
#   RENDERNODE  the host render node for egl-headless (default /dev/dri/renderD128)
#   GPU       the -device (default virtio-gpu-gl-pci,venus=on,blob=on,hostmem=4G)
#   APPEND    more kernel arguments: tests=info,compute,render,xfer  VKTEST_TRIS=N  VN_PERF=...  hold=SECONDS
#   QEMU_EXTRA  more QEMU arguments.  OUT: output folder (default ./out)
# Results: $OUT/NAME.log (serial console and QEMU's stderr), $OUT/NAME.ppm (device 0's picture), $OUT/NAME-dev1.ppm,
# $OUT/NAME-vulkaninfo.txt.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-$here/out}; name=$1 vk=$2; shift 2
: "${QEMU:?qemu-system-x86_64 with virglrenderer}"
img=$OUT/results-$name.img; rm -f "$img"; truncate -s 16M "$img"
env "$@" timeout 600 "$QEMU" -name "venus-$name" -nodefaults -machine q35,accel=kvm,memory-backend=mem -cpu host -smp 4 -m 4G \
	-object memory-backend-memfd,id=mem,size=4G,share=on \
	-kernel "${KERNEL:-/lib/modules/$(uname -r)/vmlinuz}" -initrd "$OUT/initramfs.cpio" \
	-append "console=ttyS0 loglevel=4 vk=$vk ${APPEND:-}" \
	-device "${GPU:-virtio-gpu-gl-pci,venus=on,blob=on,hostmem=4G}" \
	-display "egl-headless,rendernode=${RENDERNODE:-/dev/dri/renderD128}" \
	-drive file="$img",format=raw,if=virtio ${QEMU_EXTRA:-} -serial stdio -monitor none > "$OUT/$name.log" 2>&1 < /dev/null
python3 -I - "$img" "$OUT/$name" <<'PY'
import sys
d = open(sys.argv[1], 'rb').read()
for off, suffix in ((0, '.ppm'), (8 << 20, '-dev1.ppm')):
    p = d[off:]
    if p.startswith(b'P6'):
        parts = p.split(b'\n', 3)
        w, h = map(int, parts[1].split()); n = len(b'\n'.join(parts[:3])) + 1 + w * h * 3
        open(sys.argv[2] + suffix, 'wb').write(p[:n])
vi = d[4 << 20:].split(b'\0', 1)[0]
if vi: open(sys.argv[2] + '-vulkaninfo.txt', 'wb').write(vi)
PY
rm -f "$img"
grep -E "deviceName  |PASS|FAIL|fps|GFLOPS|GB/s" "$OUT/$name.log" || true
