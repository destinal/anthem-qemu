#!/usr/bin/env bash
# run.sh NAME KC "NV-MOCK PROPERTIES" ["EXTRA BOOT ARGS"]: boots an Anathema 27.3 disk once with the given kernel
# collection and nv-mock as the only display (its GOP driver in the ROM), headless, and records what happened.
#   QEMU        qemu-system-x86_64 with nv-mock (required)
#   GOP         nv-mock-gop.efi (the card's boot screen in its BAR1, as a VBIOS GOP makes it); empty: no ROM
#   BASE_STICK  an Anathema stick image (its xargs.txt is the base of the boot line)                       (required)
#   BASE_TARGET the installed system disk (qcow2); the run writes to an overlay of it, deleted afterwards  (required)
#   OVMF_CODE, OVMF_VARS  (default /usr/share/edk2/x64/OVMF_{CODE,VARS}.4m.fd)
#   WAIT        seconds to run (default 240); UNTIL: stop early once the serial log matches this regex
#   SHOTS       seconds between screendumps (default 30)
#   INJECT_AT   regex: once the serial log matches it, wait INJECT_DELAY s (default 3) and send the HMP command
#               INJECT_HMP (e.g. a machine check, "mce 0 9 0xb200000000000000 0x5 0x0 0x0", to make the guest panic)
#   XBOOT       a loader to put on the stick as EFI/BOOT/BOOTX64.EFI (its boot.log is copied back)
#   BRIDGE      adb-serial-bridge.py (tools/m27/adbd in Anathema): with it, a VirtIO console for the image's
#               nocry-adbd, and at the end PULL (default /private/var/db/nvclean.state) is fetched with adb into the
#               run folder. ADB_PORT (default 6655): the bridge's port on 127.0.0.1
#   SCANOUT_FROM_LOG=1: when the driver logs "mock surface at BAR1 offset OFF, N bytes, pitch P, WxH" (NVClean's
#               nvc_mock=1), point the device's scanout there (qom-set), as a display engine would
#   MEM (3G), SMP (2), CPU (Haswell-noTSX,stepping=3), OUT (./out)
# Results in $OUT/NAME/: serial.log (kernel log: NVClean's lines start with "nvclean"), nvmock.trace (every nv_mock_*
# event), shot-*.png, qemu.err, xargs.txt.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
name=$1 kc=$2 props=$3 bootargs=${4:-}   # props "": no nv-mock (QEMU_EXTRA gives another display)
: "${QEMU:?}" "${BASE_STICK:?}" "${BASE_TARGET:?}"
OUT=${OUT:-$here/out}; R=$OUT/$name; rm -rf "$R"; mkdir -p "$R"
OVMF_CODE=${OVMF_CODE:-/usr/share/edk2/x64/OVMF_CODE.4m.fd}; OVMF_VARS=${OVMF_VARS:-/usr/share/edk2/x64/OVMF_VARS.4m.fd}
cp --reflink=auto "$BASE_STICK" "$R/stick.img"
mcopy -o -i "$R/stick.img" "$kc" ::/anathema/xkc.bin
# XBOOT: a loader under test, in place of the stick's BOOTX64.EFI
if [ -n "${XBOOT:-}" ]; then mcopy -o -i "$R/stick.img" "$XBOOT" ::/EFI/BOOT/BOOTX64.EFI; fi
printf '%s %s' "$(mtype -i "$BASE_STICK" ::/anathema/xargs.txt)" "$bootargs" > "$R/xargs.txt"
mcopy -o -i "$R/stick.img" "$R/xargs.txt" ::/anathema/xargs.txt
qemu-img create -q -f qcow2 -b "$(realpath "$BASE_TARGET")" -F qcow2 "$R/target.qcow2"
cp "$OVMF_VARS" "$R/vars.fd"
ADBARGS=()
if [ -n "${BRIDGE:-}" ]; then
	ADBARGS=(-device virtio-serial-pci,id=vser,disable-modern=on,disable-legacy=off,vectors=0
		-chardev "socket,id=adb,path=$R/adb.sock,server=on,wait=off" -device virtconsole,bus=vser.0,chardev=adb,name=adb)
fi
"$QEMU" -name "nvmock-$name" -nodefaults -machine q35,accel=kvm,sata=off -cpu "${CPU:-Haswell-noTSX,stepping=3}" \
	-m "${MEM:-3G}" -smp "${SMP:-2}" -vga none -display none -daemonize -pidfile "$R/qemu.pid" \
	-serial "file:$R/serial.log" -qmp "unix:$R/qmp.sock,server=on,wait=off" \
	-drive "if=pflash,format=raw,readonly=on,file=$OVMF_CODE" -drive "if=pflash,format=raw,file=$R/vars.fd" \
	-device pcie-root-port,id=rp0,chassis=1,slot=0 ${props:+-device "nv-mock,id=gpu,bus=rp0,${GOP:+gop=$GOP,}$props"} \
	-device qemu-xhci,id=xhci -drive "file=$R/stick.img,format=raw,if=none,id=stick" \
	-device usb-storage,bus=xhci.0,port=1,drive=stick,bootindex=0 \
	-drive "file=$R/target.qcow2,format=qcow2,if=none,id=target" -device nvme,serial=nvmock,drive=target \
	-nic none "${ADBARGS[@]}" -trace "nv_mock_*,file=$R/nvmock.trace" ${QEMU_EXTRA:-} 2> "$R/qemu.err"
pid=$(cat "$R/qemu.pid"); echo "QEMU pid $pid"
bpid=
if [ -n "${BRIDGE:-}" ]; then
	python3 -I "$BRIDGE" -p "${ADB_PORT:-6655}" "unix:$R/adb.sock" > "$R/bridge.log" 2>&1 < /dev/null &
	bpid=$!
fi
t0=$(date +%s); next=0; n=0
while kill -0 "$pid" 2>/dev/null; do
	t=$(( $(date +%s) - t0 ))
	if [ "$t" -ge "$next" ]; then
		python3 -I "$here/qmp.py" "$R/qmp.sock" screendump "$R/shot-$(printf %03d "$t").png" 2>/dev/null || true
		next=$(( t + ${SHOTS:-30} )); n=$((n + 1))
	fi
	if [ -n "${INJECT_AT:-}" ] && [ -z "${injected:-}" ] && grep -a -q -E "$INJECT_AT" "$R/serial.log" 2>/dev/null; then
		sleep "${INJECT_DELAY:-3}"; injected=1
		echo "inject at $(( $(date +%s) - t0 )) s: $INJECT_HMP" | tee "$R/inject.txt"
		python3 -I "$here/qmp.py" "$R/qmp.sock" hmp "$INJECT_HMP" >> "$R/inject.txt" 2>&1 || true
		next=$(( $(date +%s) - t0 + 4 ))
	fi
	if [ "${SCANOUT_FROM_LOG:-0}" = 1 ] && [ -z "${scanned:-}" ]; then
		sl=$(grep -a -o -E "mock surface at BAR1 offset 0x[0-9a-f]+, [0-9]+ bytes, pitch [0-9]+, [0-9]+x[0-9]+" "$R/serial.log" 2>/dev/null | head -1 || true)
		if [ -n "$sl" ]; then
			scanned=1
			so=$(echo "$sl" | sed -E 's/.*offset (0x[0-9a-f]+), [0-9]+ bytes, pitch ([0-9]+), ([0-9]+)x([0-9]+)/\1,\3,\4,\2/')
			echo "scanout $so" > "$R/scanout.txt"
			python3 -I "$here/qmp.py" "$R/qmp.sock" qom-set /machine/peripheral/gpu scanout "$so" >> "$R/scanout.txt" 2>&1 || true
			next=$(( $(date +%s) - t0 + 3 ))
		fi
	fi
	if [ -n "${UNTIL:-}" ] && grep -a -q -E "$UNTIL" "$R/serial.log" 2>/dev/null; then sleep "${AFTER:-20}"; break; fi
	[ "$t" -ge "${WAIT:-240}" ] && break
	sleep 2
done
python3 -I "$here/qmp.py" "$R/qmp.sock" screendump "$R/shot-end.png" 2>/dev/null || true
# (no record without a driver start that got as far as the Data volume: then no waiting for adb)
if [ -n "$bpid" ] && grep -a -q -E "${PULL_IF:-nvclean.*(state file|GPU|lit on|display|did not start)}" "$R/serial.log" 2>/dev/null; then
	a=127.0.0.1:${ADB_PORT:-6655}
	for _ in $(seq "${ADB_WAIT:-15}"); do
		adb connect "$a" >/dev/null 2>&1 || true
		timeout 20 adb -s "$a" pull "${PULL:-/private/var/db/nvclean.state}" "$R/" >/dev/null 2>&1 && break
		sleep 4
	done
	adb disconnect "$a" >/dev/null 2>&1 || true
fi
[ -n "$bpid" ] && kill "$bpid" 2>/dev/null || true
python3 -I "$here/qmp.py" "$R/qmp.sock" quit 2>/dev/null || true
for _ in $(seq 20); do kill -0 "$pid" 2>/dev/null || break; sleep 0.5; done
kill -0 "$pid" 2>/dev/null && kill "$pid"
mcopy -o -i "$R/stick.img" ::/anathema/boot.log "$R/boot.log" 2>/dev/null || true
rm -f "$R/stick.img" "$R/target.qcow2" "$R/vars.fd" "$R/qmp.sock" "$R/qemu.pid" "$R/adb.sock"
echo "ran $(( $(date +%s) - t0 )) s; results in $R"
grep -a -E "nvclean|panic\(" "$R/serial.log" | head -60 || true
