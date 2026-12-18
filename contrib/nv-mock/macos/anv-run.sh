#!/usr/bin/env bash
# anv-run.sh NAME "NV-MOCK PROPS" ["BOOT ARGS"]: one boot of AnathemaNouveau (anv=1) on nv-mock, until its start ends.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
: "${KC:?}"
export UNTIL="${UNTIL:-anvnouveau.*(start over after|lit|failed; back|not taking|refus)}" AFTER=${AFTER:-5} WAIT=${WAIT:-150} SHOTS=${SHOTS:-60}
export QEMU_EXTRA="${QEMU_EXTRA--fw_cfg name=opt/ovmf/X-PciMmio64Mb,string=0}"
"$here/run.sh" "$1" "$KC" "$2" "anv=1 ${3:-}" > /dev/null 2>&1 || true
R=${OUT:-$here/out}/$1
grep -a "anvnouveau [0-9]" "$R/serial.log" | sed -E 's/^anvnouveau [0-9.]+: //' | grep -v "^anvnouveau:" | cut -c1-160
