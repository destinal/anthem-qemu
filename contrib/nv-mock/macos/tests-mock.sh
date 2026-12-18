#!/usr/bin/env bash
# tests-mock.sh [TEST...]: NVClean's nvc_mock=1 test hook on nv-mock (run.sh per test, record pulled with adb), then
# summarize.py --record over the results. Needs run.sh's variables, BRIDGE, and KC (a collection with an NVClean that
# has the hook).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
: "${KC:?}" "${BRIDGE:?adb-serial-bridge.py, to fetch the driver record}"
LO="-fw_cfg name=opt/ovmf/X-PciMmio64Mb,string=0"
END='nvclean.*(lit on the NVIDIA card|no display could be lit|did not start|not taking|no address assigned|GPU not started)'
declare -A P B Q E
for c in tu116 gb206 gb203; do
	P[m-$c]=card=$c;                                   B[m-$c]=nvc_mock=1
	P[m-$c-drop4m]=card=$c,bar1-drop-from=4M;          B[m-$c-drop4m]=nvc_mock=1
	# (every write past 4 MiB traps and is traced: the undo's screen clear takes about a minute)
	P[off-$c]=card=$c;                                 B[off-$c]=
done
P[m-gb206-1g]=card=gb206,bar1-size=1G;                 B[m-gb206-1g]=nvc_mock=1
P[m-gb206-1g-drop300m]=card=gb206,bar1-size=1G,bar1-drop-from=300M; B[m-gb206-1g-drop300m]="nvc_mock=1 nvc_mock_bar1_at=0x12c00000"
P[m-gb203-1g-drop300m]=card=gb203,bar1-size=1G,bar1-drop-from=300M; B[m-gb203-1g-drop300m]=nvc_mock=1
# 2 GiB and more cannot go below 4 GiB: these keep the firmware's default placement (HI)
P[m-gb206-2g]=card=gb206,bar1-size=2G;                 B[m-gb206-2g]=nvc_mock=1; Q[m-gb206-2g]=
P[m-tu116-2g]=card=tu116,bar1-size=2G;                 B[m-tu116-2g]=nvc_mock=1; Q[m-tu116-2g]=
for s in start bar1test surface pattern modeset; do
	P[fail-$s]=card=tu116; B[fail-$s]="nvc_mock=1 nvc_mock_fail=$s"
	P[hang-$s]=card=tu116; B[hang-$s]="nvc_mock=1 nvc_mock_hang=$s nvc_timeout=10"
done
for n in 1 5 11 13 15; do P[stop-$n]=card=tu116; B[stop-$n]="nvc_mock=1 nvc_stop=$n"; done
P[pause-300]=card=tu116; B[pause-300]="nvc_mock=1 nvc_pause=300"
# the same on GB206, and a 1 GiB BAR1 losing writes from 4 MiB (the test now goes past the first failure)
P[m-gb206-1g-drop4m]=card=gb206,bar1-size=1G,bar1-drop-from=4M; B[m-gb206-1g-drop4m]=nvc_mock=1
for s in start bar1test; do
	P[gfail-$s]=card=gb206; B[gfail-$s]="nvc_mock=1 nvc_mock_fail=$s"
	P[ghang-$s]=card=gb206; B[ghang-$s]="nvc_mock=1 nvc_mock_hang=$s nvc_timeout=10"
done
P[gstop-1]=card=gb206; B[gstop-1]="nvc_mock=1 nvc_stop=1"
# end to end with a loader that shrinks a large resizable BAR1 (XBOOT_REBAR): the firmware sizes BAR1 16 GiB; a
# reset after the display is lit must bring the 16 GiB back (the capability resets with the card) and the loader
# must shrink it again
P[rebar-gb206-16g]=card=gb206,bar1-size=16G; B[rebar-gb206-16g]=nvc_mock=1; Q[rebar-gb206-16g]=
E[rebar-gb206-16g]="XBOOT=${XBOOT_REBAR:-} INJECT_AT=lit.on.the.NVIDIA.card INJECT_DELAY=20 INJECT_HMP=system_reset UNTIL=NONE WAIT=200"
order="m-tu116 m-gb206 m-gb203 m-tu116-drop4m m-gb206-drop4m m-gb203-drop4m m-gb206-1g m-gb206-1g-drop300m m-gb203-1g-drop300m
 m-gb206-2g m-tu116-2g fail-start fail-bar1test fail-surface fail-pattern fail-modeset hang-start hang-bar1test hang-surface
 hang-pattern hang-modeset stop-1 stop-5 stop-11 stop-13 stop-15 pause-300 off-tu116 off-gb206 off-gb203"
[ $# -gt 0 ] && order="$*"
for t in $order; do
	[ -n "${P[$t]:-}" ] || { echo "no test $t" >&2; exit 1; }
	echo "--- $t"
	( export QEMU_EXTRA="${Q[$t]-$LO}" WAIT=${WAIT:-200} SHOTS=${SHOTS:-30} UNTIL="$END" AFTER=${AFTER:-15} SCANOUT_FROM_LOG=1
	  for kv in ${E[$t]:-}; do export "${kv%%=*}=${kv#*=}"; done
	  [ "${UNTIL:-}" = NONE ] && UNTIL=
	  "$here/run.sh" "$t" "$KC" "${P[$t]}" "${B[$t]}" > /dev/null ) || echo "run.sh failed for $t"
done
python3 -I "$here/summarize.py" --record $(for t in $order; do echo "${OUT:-$here/out}/$t"; done)
