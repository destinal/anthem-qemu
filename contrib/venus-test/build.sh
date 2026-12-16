#!/usr/bin/env bash
# Builds the Venus test guest: vktest (needs glslc and the Vulkan headers) and initramfs.cpio with busybox, the host
# kernel's virtio-gpu modules, vulkaninfo, vktest, the Vulkan loader, Mesa's Venus ICD and lavapipe, and every
# library they load. The guest runs the host's own kernel and libraries, so build it on the host that runs it.
#   BUSYBOX       a static busybox (required)
#   VENUS_ICD     libvulkan_virtio.so (Mesa's Venus driver; e.g. from your distribution's vulkan-virtio package)
#   VENUS_JSON    its ICD manifest (virtio_icd.json)
#   VK_HEADERS    include dir with vulkan/vulkan.h, if not installed system-wide
#   OUT           output folder (default ./out)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-$here/out}; mkdir -p "$OUT"
: "${BUSYBOX:?a static busybox}" "${VENUS_ICD:?libvulkan_virtio.so}" "${VENUS_JSON:?virtio_icd.json}"
for s in saxpy.comp flops.comp tri.vert tri.frag; do
	glslc -O --target-env=vulkan1.1 -mfmt=num "$here/$s" -o "$OUT/$(echo "$s" | tr . _).inc"
done
cc -O2 -Wall -I"$OUT" ${VK_HEADERS:+-I"$VK_HEADERS"} -o "$OUT/vktest" "$here/vktest.c" -l:libvulkan.so.1 -lm
R=$OUT/root; rm -rf "$R"; mkdir -p "$R"/{bin,lib,lib64,usr/lib,usr/share/vulkan/icd.d,lib/modules,proc,sys,dev,tmp}
KV=$(uname -r)
cp "$BUSYBOX" "$R/bin/busybox"; cp "$here/init" "$R/init"; chmod +x "$R/init"
for m in drivers/virtio/virtio_dma_buf drivers/gpu/drm/virtio/virtio-gpu; do
	f=/lib/modules/$KV/kernel/$m.ko
	if [ -f "$f.zst" ]; then zstd -qdc "$f.zst"; elif [ -f "$f.xz" ]; then xz -dc "$f.xz"; elif [ -f "$f" ]; then cat "$f"; else
		echo "no $m module: the host kernel must have virtio-gpu as a module (or build it in and drop this)" >&2; exit 1; fi > "$R/lib/modules/$(basename "$m").ko"
done
cp "$OUT/vktest" /usr/bin/vulkaninfo "$R/bin/"
cp "$VENUS_ICD" "$R/usr/lib/"; cp "$VENUS_JSON" "$R/usr/share/vulkan/icd.d/virtio_icd.json"
if [ -f /usr/share/vulkan/icd.d/lvp_icd.json ]; then
	cp "$(sed -n 's/.*"library_path": *"\([^"]*\)".*/\1/p' /usr/share/vulkan/icd.d/lvp_icd.json | sed 's|^\([^/]\)|/usr/lib/\1|')" "$R/usr/lib/"
	cp /usr/share/vulkan/icd.d/lvp_icd.json "$R/usr/share/vulkan/icd.d/"
fi
for f in "$R"/bin/vktest "$R"/bin/vulkaninfo "$R"/usr/lib/libvulkan_*.so; do ldd "$f"; done |
	awk '/=> \//{print $3} /^\t\/lib/{print $1}' | sort -u | while read -r l; do cp -L "$l" "$R/usr/lib/"; done
cp -L /lib64/ld-linux-x86-64.so.2 "$R/lib64/"
(cd "$R" && find . | cpio -o -H newc --quiet) > "$OUT/initramfs.cpio"
rm -rf "$R"
echo "built $OUT/initramfs.cpio"
