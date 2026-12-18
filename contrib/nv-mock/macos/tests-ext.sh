#!/usr/bin/env bash
# tests-ext.sh [TEST...]: more NVClean scenarios on nv-mock: several GPUs and boot displays (mg-, bd-), faulty
# hardware (f-), Ampere and Ada cards (am-, ad-), displays (d-). Same variables as tests-mock.sh (KC, BRIDGE, run.sh's).
# NVClean is a black box here: only its kernel log and its record are read.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
: "${KC:?}" "${BRIDGE:?adb-serial-bridge.py, to fetch the driver record}" "${GOP:?nv-mock-gop.efi}"
LO="-fw_cfg name=opt/ovmf/X-PciMmio64Mb,string=0"
END='nvclean.*(lit on the NVIDIA card|no display could be lit|did not start|not taking|no address assigned|GPU not started|reads as address 0)'
RP1="-device pcie-root-port,id=rp1,chassis=2,slot=1"
QOM="qom-set~/machine/peripheral/gpu"
declare -A P B Q E
# ---- 1. several GPUs, boot displays
P[mg-two]=card=tu116;  B[mg-two]=nvc_mock=1;  Q[mg-two]="$LO $RP1 -device nv-mock,id=gpu2,bus=rp1,card=gb206,gop=$GOP"
P[mg-two-nogop2]=card=gb206; B[mg-two-nogop2]=nvc_mock=1; Q[mg-two-nogop2]="$LO $RP1 -device nv-mock,id=gpu2,bus=rp1,card=gb206"
P[bd-stdvga]=card=gb206; B[bd-stdvga]=nvc_mock=1; Q[bd-stdvga]="$LO -device VGA"; E[bd-stdvga]="GOP="
P[bd-virtio]=card=tu116; B[bd-virtio]=nvc_mock=1; Q[bd-virtio]="$LO -device virtio-gpu-pci"; E[bd-virtio]="GOP="
P[bd-optimus]=card=ad107,edid=off; B[bd-optimus]="nvc_mock=1 nvc_untested=1"; Q[bd-optimus]="$LO -device VGA"; E[bd-optimus]="GOP="
# ---- 2. faulty hardware
P[f-fall-probe]=card=tu116; B[f-fall-probe]=; Q[f-fall-probe]=$LO
E[f-fall-probe]="INJECT_AT=showing.the.boot.framebuffer INJECT_DELAY=0 INJECT_HMP=$QOM~fallen~true"
P[f-fall-rm]=card=tu116,bar0-read-delay-us=2000; B[f-fall-rm]=; Q[f-fall-rm]=$LO
E[f-fall-rm]="INJECT_AT=starting.the.NVIDIA.card INJECT_DELAY=1 INJECT_HMP=$QOM~fallen~true"
P[f-fall-mock]=card=gb206; B[f-fall-mock]="nvc_mock=1 nvc_pause=1000"; Q[f-fall-mock]=$LO
E[f-fall-mock]="INJECT_AT=nvc_mock=1:.test.hook INJECT_DELAY=4 INJECT_HMP=$QOM~fallen~true"
P[f-aer-nonfatal]=card=gb206; B[f-aer-nonfatal]="nvc_mock=1 nvc_pause=1000"; Q[f-aer-nonfatal]=$LO
E[f-aer-nonfatal]="INJECT_AT=nvc_mock=1:.test.hook INJECT_DELAY=4 INJECT_HMP=pcie_aer_inject_error~gpu~UNSUP"
P[f-aer-fatal]=card=gb206; B[f-aer-fatal]="nvc_mock=1 nvc_pause=1000"; Q[f-aer-fatal]=$LO
E[f-aer-fatal]="INJECT_AT=nvc_mock=1:.test.hook INJECT_DELAY=4 INJECT_HMP=pcie_aer_inject_error~gpu~MALF_TLP"
P[f-slow-mock]=card=gb206,bar0-read-delay-us=300000; B[f-slow-mock]="nvc_mock=1 nvc_timeout=10"; Q[f-slow-mock]=$LO
P[f-bar1-unassigned]=card=tu116,bar-stuck-zero=2; B[f-bar1-unassigned]=; Q[f-bar1-unassigned]="$LO -device VGA"; E[f-bar1-unassigned]="GOP="
P[f-bar0-unassigned]=card=tu116,bar-stuck-zero=1; B[f-bar0-unassigned]=; Q[f-bar0-unassigned]=$LO
P[f-bar0-8m]=card=tu116,bar0-size=8M; B[f-bar0-8m]=nvc_mock=1; Q[f-bar0-8m]=$LO
P[f-norom-nodisplay]=card=tu116; B[f-norom-nodisplay]=; Q[f-norom-nodisplay]=$LO; E[f-norom-nodisplay]="GOP="
# ---- 3. Ampere and Ada
for c in ga102 ga106 ad102 ad107; do
	P[am-$c]=card=$c;             B[am-$c]=;                              Q[am-$c]=$LO
	P[am-$c-mock]=card=$c;        B[am-$c-mock]="nvc_untested=1 nvc_mock=1"; Q[am-$c-mock]=$LO
done
for c in ga102 ad107; do P[am-$c-rm]=card=$c; B[am-$c-rm]=nvc_untested=1; Q[am-$c-rm]=$LO; done
# ---- 4. displays (the boot mode follows the EDID preset; hot-plug changes the EDID after the display is lit)
P[d-4k60-dp]=card=gb206,edid-preset=4k60,connector=dp;          B[d-4k60-dp]=nvc_mock=1;  Q[d-4k60-dp]=$LO
P[d-1440p144-hdmi]=card=gb206,edid-preset=1440p144,connector=hdmi; B[d-1440p144-hdmi]=nvc_mock=1; Q[d-1440p144-hdmi]=$LO
P[d-1080p60-dp]=card=tu116,edid-preset=1080p60,connector=dp;     B[d-1080p60-dp]=nvc_mock=1; Q[d-1080p60-dp]=$LO
P[d-nomonitor]=card=gb206,edid=off;                               B[d-nomonitor]=nvc_mock=1; Q[d-nomonitor]=$LO
P[d-hotplug-change]=card=gb206,edid-preset=1080p60;               B[d-hotplug-change]=nvc_mock=1; Q[d-hotplug-change]=$LO
E[d-hotplug-change]="INJECT_AT=lit.on.the.NVIDIA.card INJECT_DELAY=5 INJECT_HMP=$QOM~monitor~4k60 UNTIL=NONE WAIT=90"
P[d-hotplug-unplug]=card=gb206;                                    B[d-hotplug-unplug]=nvc_mock=1; Q[d-hotplug-unplug]=$LO
E[d-hotplug-unplug]="INJECT_AT=lit.on.the.NVIDIA.card INJECT_DELAY=5 INJECT_HMP=$QOM~monitor~none UNTIL=NONE WAIT=90"
order="mg-two mg-two-nogop2 bd-stdvga bd-virtio bd-optimus
 f-fall-probe f-fall-rm f-fall-mock f-aer-nonfatal f-aer-fatal f-slow-mock f-bar1-unassigned f-bar0-unassigned f-bar0-8m f-norom-nodisplay
 am-ga102 am-ga106 am-ad102 am-ad107 am-ga102-mock am-ga106-mock am-ad102-mock am-ad107-mock am-ga102-rm am-ad107-rm
 d-4k60-dp d-1440p144-hdmi d-1080p60-dp d-nomonitor d-hotplug-change d-hotplug-unplug"
[ $# -gt 0 ] && order="$*"
for t in $order; do
	[ -n "${P[$t]:-}" ] || { echo "no test $t" >&2; exit 1; }
	echo "--- $t"
	( export QEMU_EXTRA="${Q[$t]-$LO}" WAIT=${WAIT:-200} SHOTS=${SHOTS:-30} UNTIL="$END" AFTER=${AFTER:-15} SCANOUT_FROM_LOG=1
	  for kv in ${E[$t]:-}; do kv=${kv//\~/ }; export "${kv%%=*}=${kv#*=}"; done
	  [ "${UNTIL:-}" = NONE ] && UNTIL=
	  "$here/run.sh" "$t" "$KC" "${P[$t]}" "${B[$t]:-}" > /dev/null ) || echo "run.sh failed for $t"
done
python3 -I "$here/summarize.py" --record $(for t in $order; do echo "${OUT:-$here/out}/$t"; done)
