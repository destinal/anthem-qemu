#!/usr/bin/env bash
# tests.sh [TEST...]: the NVClean test matrix on nv-mock (run.sh for each), then summarize.py over the results.
# Needs run.sh's variables and KC (a kernel collection with NVClean, mkkc.sh). Default: every test.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
: "${KC:?a kernel collection with NVClean}"
LO="-fw_cfg name=opt/ovmf/X-PciMmio64Mb,string=0"     # the firmware puts every BAR below 4 GiB
UNTIL_NVC='nvclean.*(GPU (up|not started)|not taking|is not a Turing|is not in this card|off \(boot-arg)'
declare -A P B Q E
# family checks
P[fam-tu116]=card=tu116;                     Q[fam-tu116]=$LO
P[fam-gb206]=card=gb206;                     Q[fam-gb206]=$LO
P[fam-gb203]=card=gb203;                     Q[fam-gb203]=$LO
P[fam-tu117-1f82]=card=tu116,device-id=0x1f82; Q[fam-tu117-1f82]=$LO
P[fam-ga102-2204]=card=tu116,device-id=0x2204; Q[fam-ga102-2204]=$LO
# BAR mapping
P[bar-hi]=card=tu116                                            # firmware above 4 GiB, macOS moves BAR1/BAR3
P[bar1-16g]=card=tu116,bar1-size=16G,vram-size=16G              # a 16 GiB BAR1 (Turing IDs, synthetic)
P[bar1-32g]=card=tu116,bar1-size=32G,vram-size=24G              # 24 GiB of video memory behind a 32 GiB BAR1
Q[bar1-32g]="-fw_cfg name=opt/ovmf/X-PciMmio64Mb,string=131072"  # (OVMF's default 64-bit window cannot hold it)
P[gb206-16g]=card=gb206,bar1-size=16G                           # the RTX 5060 Ti's largest resizable BAR1 size
# error paths
P[err-bar1-virtual]="card=tu116,regs=0xb80f40=0x80000000;0x1704=0x80000000"; Q[err-bar1-virtual]=$LO
P[err-timeout]=card=tu116,bar0-read-delay-us=10000; B[err-timeout]=nvc_timeout=10; Q[err-timeout]=$LO
P[err-nvc0]=card=tu116; B[err-nvc0]=nvc=0; Q[err-nvc0]=$LO
P[drop-4m]=card=tu116,bar1-drop-from=0x400000; Q[drop-4m]=$LO
# a panic (machine check) while the start runs: NVClean's panic handler draws the panic on the boot screen
P[err-panic]=card=tu116,bar0-read-delay-us=10000; Q[err-panic]=$LO
E[err-panic]="INJECT_AT=starting.the.NVIDIA.card INJECT_DELAY=4 INJECT_HMP=mce~0~9~0xb200000000000000~0x5~0x0~0x0 UNTIL=panic\\( AFTER=40 SHOTS=10"
order="fam-tu116 fam-gb206 fam-gb203 fam-tu117-1f82 fam-ga102-2204 bar-hi bar1-16g bar1-32g gb206-16g err-bar1-virtual err-timeout err-nvc0 drop-4m err-panic"
[ $# -gt 0 ] && order="$*"
for t in $order; do
	[ -n "${P[$t]:-}" ] || { echo "no test $t" >&2; exit 1; }
	echo "--- $t"
	env=(); for kv in ${E[$t]:-}; do env+=("${kv//\~/ }"); done     # E[]: VAR=value words, "~" for spaces
	( export QEMU_EXTRA="${Q[$t]:-}" WAIT=${WAIT:-150} SHOTS=${SHOTS:-60} UNTIL="${UNTIL:-$UNTIL_NVC}" AFTER=${AFTER:-25}
	  for kv in "${env[@]}"; do export "${kv%%=*}=${kv#*=}"; done
	  "$here/run.sh" "$t" "$KC" "${P[$t]}" "${B[$t]:-}" > /dev/null )
done
python3 -I "$here/summarize.py" $(for t in $order; do echo "${OUT:-$here/out}/$t"; done)
