#!/bin/bash
# quit-test.sh OUT ROUNDS QEMU...: does QEMU end cleanly when a display with GL is closed? No guest system, about 5 s a round.
# Each round starts QEMU, lets the firmware draw, sends QMP quit and reads the exit code. Every second round fills freed
# memory with a pattern (glibc's malloc.perturb), so that a use after free cannot pass by luck. Last line for each QEMU:
# PASS or FAIL; VOID if the display was not the one asked for. NODE= another render node, DISP=dbus,p2p=yes,gl=on another display.
set -u
DISP=${DISP:-egl-headless}      # or dbus,p2p=yes,gl=on
O=$1; N=$2; shift 2; mkdir -p "$O"; : > "$O/res.txt"
NODE=${NODE:-$(ls /dev/dri/renderD* 2>/dev/null | head -1)}
[ -n "$NODE" ] || { echo "VOID: no render node" | tee -a "$O/res.txt"; exit 4; }
k=0; r=0
for Q in "$@"; do
  k=$((k+1)); bad=0; good=0; void=0
  for i in $(seq 1 "$N"); do
    t=""; [ $((i % 2)) = 0 ] && t="glibc.malloc.perturb=90"
    rm -f "$O/q.sock"
    GLIBC_TUNABLES=$t timeout -s KILL 60 "$Q" -machine q35,memory-backend=mem -accel kvm -m 1024 -nodefaults -no-user-config \
      -object memory-backend-memfd,id=mem,size=1024M,share=on -display "$DISP,rendernode=$NODE" \
      -device virtio-vga-gl,id=vgpu,max_outputs=1,xres=1280,yres=800,blob=true,venus=on,hostmem=4G \
      -qmp "unix:$O/q.sock,server,nowait" > "$O/q$k-$i.log" 2>&1 &
    p=$!
    python3 -I - "$O/q.sock" <<'P' > "$O/q$k-$i.qmp" 2>&1
import json,socket,sys,time
for _ in range(100):
    try:
        s=socket.socket(socket.AF_UNIX); s.connect(sys.argv[1]); break
    except OSError: time.sleep(0.1)
f=s.makefile("rw")
def cmd(c,**a):
    f.write(json.dumps({"execute":c,"arguments":a})+"\n"); f.flush()
    while True:
        r=json.loads(f.readline())
        if "return" in r or "error" in r: return r
f.readline(); cmd("qmp_capabilities"); time.sleep(4)
print("status",cmd("query-status"))
print("gl",cmd("query-display-options"))
f.write('{"execute":"quit"}\n'); f.flush()
P
    wait "$p"; rc=$?
    if ! grep -q "'type': '${DISP%%,*}'" "$O/q$k-$i.qmp"; then void=$((void+1)); elif [ $rc = 0 ]; then good=$((good+1)); else bad=$((bad+1)); fi
    echo "qemu$k round $i perturb=${t:+yes} rc=$rc" >> "$O/res.txt"
  done
  v=PASS; [ $bad = 0 ] || { v=FAIL; r=1; }; [ $void = 0 ] || { v=VOID; r=4; }
  echo "$v ${DISP%%,*} qemu$k $Q: $good clean, $bad crashed, $void void" | tee -a "$O/res.txt"
done
exit $r
