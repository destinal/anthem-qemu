#!/usr/bin/env bash
# Builds nv-mock-gop.efi (the GOP driver for -device nv-mock,gop=FILE) with clang and lld-link; no EDK2 needed.
#   OUT  output folder (default ./out)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-$here/out}; mkdir -p "$OUT"
clang -target x86_64-unknown-windows -ffreestanding -fno-stack-protector -fshort-wchar -mno-red-zone -fno-builtin \
	-O2 -Wall -c "$here/gop.c" -o "$OUT/gop.obj"
lld-link -nologo -subsystem:efi_boot_service_driver -entry:efi_main -nodefaultlib -dynamicbase -fixed:no -out:"$OUT/nv-mock-gop.efi" \
	"$OUT/gop.obj"
rm -f "$OUT/gop.obj"
echo "built $OUT/nv-mock-gop.efi"
