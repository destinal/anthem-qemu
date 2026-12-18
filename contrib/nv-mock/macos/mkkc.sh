#!/usr/bin/env bash
# mkkc.sh OUT.bin [KEXT...]: links a 27.3 kernel collection like an existing Anathema stick's, plus the given kexts as
# roots (e.g. NVClean.kext), with the same IONDRV timing patch the stick pipeline applies.
#   STICKDIR  the stick build folder with ext_ana/ and ext_ovr/ (70-stick-portable.sh's $S)   (required)
#   KDK273    the KDK's System/Library                                                          (required)
#   REPO      the Anathema checkout that built the stick (for tools/kcbuild.py, kc-roots.txt)    (required)
#   ROOTS     the stick's extra roots (default: those of an M27_NET=1 M27_HEADLESS=1 stick)
set -euo pipefail
out=$1; shift
: "${STICKDIR:?}" "${KDK273:?}" "${REPO:?}"
W=$(mktemp -d -p "$(dirname "$out")"); trap 'rm -rf "$W"' EXIT
cp -R "$STICKDIR/ext_ana" "$W/ext_ana"
extra=()
for k in "$@"; do
	cp -R "$k" "$W/ext_ana/"
	extra+=("$(python3 -I -c 'import plistlib,sys; print(plistlib.load(open(sys.argv[1],"rb"))["CFBundleIdentifier"])' "$k/Contents/Info.plist")")
done
O=$STICKDIR/ext_ovr
ROOTS=${ROOTS:-"net.summyt.anathema.usbmap net.summyt.anathema.amfi com.apple.iokit.IOACPIFamily net.summyt.anathema.acpi com.apple.iokit.IONetworkingFamily com.apple.driver.AppleEthernetRL com.apple.driver.usb.cdc.ecm com.apple.driver.usb.ethernet.asix com.apple.driver.AppleEthernetAquantiaAqtion com.apple.iokit.AppleBCM5701Ethernet com.apple.driver.AppleVirtIO net.summyt.anathema.gbe com.apple.iokit.IOSerialFamily"}
python3 "$REPO/tools/kcbuild.py" --kernel "$KDK273/Kernels/kernel" --ext "$W/ext_ana" --ext "$KDK273/Extensions" \
  --override com.apple.iokit.CoreAnalyticsFamily="$O/CoreAnalyticsFamily.kext" \
  --override com.apple.iokit.IOHIDFamily="$O/IOHIDFamily.kext" --override com.apple.iokit.IOGraphicsFamily="$O/IOGraphicsFamily.kext" \
  --override com.apple.iokit.IOAcceleratorFamily2="$O/IOAcceleratorFamily2.kext" --override com.apple.AppleGPUWrangler="$O/AppleGPUWrangler.kext" \
  --override com.apple.AppleGraphicsDeviceControl="$O/AppleGraphicsDeviceControl.kext" --override com.apple.driver.AppleAHCIPort="$O/AppleAHCIPort.kext" \
  --override com.apple.iokit.IONetworkingFamily="$O/IONetworkingFamily.kext" --undefer com.apple.driver.usb.cdc --undefer com.apple.driver.usb.cdc.ecm \
  --strip com.apple.security.AppleImage4:AppleSecurityExtension --strip com.apple.kext.CoreTrust:AppleSecurityExtension \
  --drop-personality com.apple.iokit.IOUSBHostFamily:AppleUSBHostResourcesTypeC --drop-personality com.apple.iokit.IOUSBHostFamily:AppleUSBHostResourcesTypeCBPC \
  --drop-personality com.apple.driver.AppleBusPowerController:AppleBusPowerController \
  --undefer com.apple.driver.usb.IOUSBHostHIDDevice --undefer com.apple.driver.usb.IOUSBHostHIDDeviceSafeBoot \
  --undefer com.apple.iokit.IOHIDEventDriver --undefer com.apple.iokit.IOHIDEventDriverSafeBoot \
  --drop-lib com.apple.driver.AppleEFINVRAM --drop-lib com.apple.driver.AppleBusPowerController \
  --codeless com.apple.driver.AppleMobileFileIntegrity --base 0xffffff8002000000 --out "$W/xkc_raw.bin" \
  $(cat "$REPO/tools/kc-roots.txt") com.apple.iokit.IOSurface com.apple.iokit.IOAcceleratorFamily2 com.apple.AppleGPUWrangler \
  com.apple.AppleGraphicsDeviceControl net.summyt.anathema.accel $ROOTS "${extra[@]}" > "$out.log" 2>&1 || { tail -20 "$out.log" >&2; exit 1; }
python3 -I - "$W/xkc_raw.bin" "$out" <<'PY'
import sys
d = bytearray(open(sys.argv[1], 'rb').read())
pat = bytes.fromhex('48b86c636564aaaaaaaa'); new = bytes.fromhex('48b86c63656400000000'); n = 0
i = d.find(pat)
while i >= 0:
    d[i:i+10] = new; n += 1; i = d.find(pat)
open(sys.argv[2], 'wb').write(d)
if n != 2: sys.exit('expected 2 IONDRV timing hits, got %d' % n)
PY
grep -E "kexts selected|UNRESOLVED" "$out.log"
echo "built $out (extra roots: ${extra[*]:-none})"
