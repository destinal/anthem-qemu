# SPDX-License-Identifier: GPL-2.0-or-later
"""run.py NAME [cam options]: unmodified Linux kernel on usb-webcam; pulls the camera out at UNPLUG, puts it back. Ends when QEMU does, at most 200 s.
GUEST names the folder with root/ (the initramfs tree); runs are written beside it."""
import json,os,socket,subprocess,sys,time
G=os.environ["GUEST"]; o=G+"/"+sys.argv[1]; opt=("," + sys.argv[2]) if len(sys.argv)>2 else ""; os.makedirs(o,exist_ok=True); secs=os.environ.get("SECS","10")
subprocess.check_call(f"cd {G}/root && find . | cpio -o -H newc --quiet > {o}/i.cpio",shell=True)
for f in ("serial","cam.log","q"):
    if os.path.exists(o+"/"+f): os.remove(o+"/"+f)
cam=f"usb-webcam,bus=x.0,log={o}/cam.log{opt}"
q=subprocess.Popen([os.environ.get("QEMU","qemu-system-x86_64"),*f"-nodefaults -display none -machine q35,accel=kvm -cpu host -m 1024 -smp 2 -L /usr/share/qemu -kernel /lib/modules/{os.uname().release}/vmlinuz -initrd {o}/i.cpio -device qemu-xhci,id=x -device {cam},id=cam -serial file:{o}/serial -no-reboot -qmp unix:{o}/q,server=on,wait=off".split(),"-append",f"console=ttyS0 loglevel=4 secs={secs}"])
t0=time.time(); done=0
try:
    while q.poll() is None and time.time()-t0<200:
        time.sleep(.5)
        if not done and os.path.exists(o+"/serial") and "UNPLUG" in open(o+"/serial",errors="replace").read():
            done=1; time.sleep(3); s=socket.socket(socket.AF_UNIX); s.settimeout(20); s.connect(o+"/q"); f=s.makefile("rw"); f.readline()
            def c(n,**a):
                f.write(json.dumps({"execute":n,"arguments":a})+"\n"); f.flush()
                while True:
                    r=json.loads(f.readline())
                    if "event" not in r: return r
            c("qmp_capabilities"); print("del",c("device_del",id="cam")); time.sleep(4); d,*r=cam.split(","); print("add",c("device_add",driver=d,id="cam2",**dict(x.split("=") for x in r)))
finally:
    if q.poll() is None: print("TIMEOUT"); q.kill()
    q.wait(); os.remove(o+"/i.cpio")
print("rc",q.returncode,"%.0f s"%(time.time()-t0)); print("".join(l for l in open(o+"/serial",errors="replace") if any(k in l for k in ("RESULT","first bad","stream ended","TOGETHER","ALLDONE","No codec","no picture"))))
