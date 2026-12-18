# nv-mock: a mock NVIDIA GPU for testing drivers' early paths

`-device nv-mock` (`hw/display/nv-mock.c`) is a PCI Express function that looks like an NVIDIA card to a driver's
probe, BAR mapping and chip checks, without a GPU behind it: no falcons, no GSP, no display engine. A driver that
tries to boot the GPU fails, by design, and every register the model lacks is answered and traced as such, so a test
shows what a driver expects that the model does not have.

It was made to test NVClean (Anathema's clean-room display driver for macOS 27.3) without a card. The model is built
from NVIDIA's own published material and real cards, never from the driver under test: see "Where the values come
from". NVIDIA's own Linux driver is the oracle (`linux-oracle/`): it probes the mock as it probes a real card.

    -device pcie-root-port,id=rp0,chassis=1,slot=0
    -device nv-mock,bus=rp0,card=tu116,gop=nv-mock-gop.efi        # and -vga none: the card is the boot display

## The device

**Cards** (`card=`): `tu116` (GeForce GTX 1650, 10de:2188), `ga102` (RTX 3090, 2204), `ga104` (RTX 3070, 2484),
`ga106` (RTX 3060, 2503), `ad102` (RTX 4090, 2684), `ad104` (RTX 4070 Ti, 2782), `ad106` (RTX 4060 Ti, 2803), `ad107`
(RTX 4060, 2882), `gb206` (GeForce RTX 5060 Ti, 10de:2d04, subsystem 196e:1441), `gb203` (RTX PRO 4000 Blackwell,
10de:2c34, subsystem 10de:2052). Each sets the IDs, class 030000,
revision a1, the chip ID registers, BAR sizes, video memory size, capabilities and the BAR0 register set of its family.
`device-id`, `subsystem-vendor-id`, `subsystem-id`, `revision`, `bar0-size`, `bar1-size`, `bar3-size`, `vram-size`
override them.

**BARs**, as the real cards: BAR0 registers (32-bit; 16 MiB Turing, 64 MiB Blackwell), BAR1 video memory window
(64-bit, prefetchable, 256 MiB by default, any power of two up to 64 GiB), BAR3 (64-bit, prefetchable, 32 MiB, plain
storage), an I/O BAR of 128 bytes (not modelled: reads 0), and a 128 KiB expansion ROM when `gop=` is given.

**Configuration space.** Blackwell cards: the RTX 5060 Ti's layout (PM 0x40, MSI 0x48 with 16 maskable 64-bit
vectors, PCIe 0x60 Legacy Endpoint with FLR, MSI-X 0xb0 with 9 vectors, table and PBA in BAR0 at 0xb90000/0xba0000;
extended: secondary PCIe 0x100, LTR 0x12c, resizable BAR 0x134, AER 0x1b8, serial number 0x2f4). The resizable BAR
capability offers BAR1 sizes 64 MiB to 16 GiB (GB206; GB203 to 32 GiB) and really resizes BAR1 when a driver writes
the control register. Turing: MSI 0x68, PCIe 0x78, MSI-X 0xc8 (6 vectors), VC 0x100, AER 0x420; no resizable BAR.
Not modelled: SR-IOV, ARI, VF resizable BAR, the vendor-specific capabilities, physical layer 16/32 GT/s, lane
margining, power budgeting. Link and device capability values are QEMU's.

**Video memory** is sparse RAM of `vram-size` (16 GiB GB206, 24 GiB GB203, 4 GiB TU116): only the pages written cost
host memory. **BAR1 is in physical mode** (BAR1 offset = video memory offset) whatever the BAR1 block register says:
page tables (virtual mode) are not modelled.

**BAR0 registers** (offsets, all 32-bit):

| Offset | Register | Model |
|---|---|---|
| 0x000000 | NV_PMC_BOOT_0 | architecture, implementation and revision of the card (TU116 0x168000a1, GB206 0x1b6000a1, GB203 0x1b3000a1) |
| 0x000004 | NV_PMC_BOOT_1 | 0 (a physical function, not virtual) |
| 0x000a00 | NV_PMC_BOOT_42 | chip ID and revision (TU116 0x168a1000, GB206 0x1b6a1000, GB203 0x1b3a1000) |
| 0x000100-0x000184 | NV_PMC_INTR(i), _EN(i), _EN_SET(i), _EN_CLEAR(i) (Turing) | nothing pending; set/clear change the enables |
| 0x001100 | NV_PBUS_INTR_0 (Turing) | 0 |
| 0x001700 | NV_PBUS_BAR0_WINDOW (Turing) | BASE 23:0, TARGET 25:24; reset 0 |
| 0x001704 | NV_PBUS_BAR1_BLOCK (Turing) | PTR 27:0, TARGET 29:28, MODE 31; reset 0 (physical, video memory) |
| 0x001714 | NV_PBUS_BAR2_BLOCK (Turing) | reset 0x40000000 |
| 0x021c04 | NV_FUSE_STATUS_OPT_DISPLAY (Turing) | 0: display enabled |
| 0x088000-0x088fff | NV_PCFG (Turing) | the configuration space itself |
| 0x092000-0x092fff | NV_EP_PCFGM (Blackwell) | the configuration space itself |
| 0x100c10 | NV_PFB_NISO_FLUSH_SYSMEM_ADDR (Turing) | read/write, reset 0 |
| 0x10f100 | NV_XAL_EP_ZB_INTR_0 (Blackwell) | 0 |
| 0x10fd40 | NV_XAL_EP_ZB_BAR0_WINDOW (Blackwell) | BASE 22:0 (always video memory); reset 0 |
| 0x300000-0x3fffff | NV_PROM_DATA (Turing) | the expansion ROM's bytes (0xff without `gop=`) |
| 0x700000-0x7fffff | NV_PRAMIN | video memory at the window's base (`BASE << 16`) + offset |
| 0x82074c | NV_FUSE_OPT_SECURE_GSP_DEBUG_DIS (Blackwell) | 1 (production part) |
| 0x820c04 | NV_FUSE_ZB_STATUS_OPT_DISPLAY (Blackwell) | 0: display enabled |
| 0xad00bc | NV_THERM_I2CS_SCRATCH (Blackwell) | 0xff: the card's FSP finished booting |
| 0xb80f40 / f48 / f50 | NV_VIRTUAL_FUNCTION_PRIV_BAR1_BLOCK / BAR2_BLOCK / BIND_STATUS (Turing) | as 0x1704/0x1714 (two separate registers); binds complete at once, BIND_STATUS reads 0 |
| 0xb80f60 / f64 / f70 / f74 | NV_VIRTUAL_FUNCTION_PRIV_FUNC_BAR1/BAR2_BLOCK_LOW/HIGH_ADDR (Blackwell) | LOW: MODE 9, TARGET 11:10, PTR 31:12, PENDING/OUTSTANDING 1:0 read 0 |
| 0xb81000-0xb8161f | NV_VIRTUAL_FUNCTION_PRIV_CPU_INTR_* | storage; nothing ever pends |
| 0xb83080-0xb83094 | NV_VIRTUAL_FUNCTION_PRIV_MMU_FAULT_ADDR_LO/HI, INST_LO/HI, INFO, STATUS | 0 (no fault is ever raised); STATUS bits 7:0 and 31 write-1-to-clear |
| 0xb90000 / 0xba0000 | MSI-X table / PBA | QEMU's MSI-X |
| anything else | | reads **0xbadf1100** (a PRI decode error, which NVIDIA's driver recognises), writes are dropped; both traced as UNMODELLED |

On Blackwell the Turing-only addresses (0x1700, 0x1704, 0x1714, 0xb80f40, 0xb80f48, 0xb80f50) are answered as
unmodelled: NVIDIA's GB20x code uses the Blackwell registers above instead. Whether real GB20x silicon returns a PRI
error there is an assumption until a register trace of a real card confirms it.

`regs="OFF=VAL[/WMASK][:NAME];..."` and `regs-file=FILE` (same syntax, one per line) add registers or change reset
values, e.g. from a real card's trace (`trace-check.py regs`). `unmodelled-value=` changes 0xbadf1100.

**The boot display.** With `gop=nv-mock-gop.efi` (`gop/`, built with clang and lld-link) the expansion ROM carries an
EFI graphics output driver, as a card's VBIOS does: the firmware's console and an OS loader's boot screen are in BAR1
at offset 0 (video memory 0), 32 bits per pixel, `xres` x `yres` (default 1920x1080). QEMU shows video memory from
offset 0 as the device's console. The ROM also carries an EDID (QEMU's generated EDID, monitor "NV-MOCK"), which the
GOP publishes as EFI EDID Discovered/Active. The mock has no display engine: nothing a driver writes to BAR0 changes
what is shown. `scanout=OFFSET,WIDTH,HEIGHT,PITCH` (also at run time with `qom-set`) shows another part of video
memory, for a test that knows where a driver put its surface.

**Fault injection.**
- `bar1-drop-from=OFFSET`: CPU writes to BAR1 at or beyond OFFSET never reach video memory (reads return what is
  there): the "lost writes far into a large BAR1" seen on one PC. Each dropped write is traced
  (`nv_mock_bar1_write_dropped`).
- `bar0-read-delay-us=N`: every BAR0 read takes N microseconds (a slow register bus), to make a driver's start long
  enough for its time limits to fire or for a panic to be injected during it.
- From the test side: a machine check (`mce` in QEMU's monitor) panics the guest at a chosen moment.

**Tracing.** `-trace "nv_mock_*,file=F"`: configuration reads and writes, BAR placement changes, every BAR0 access
with the register's name (or UNMODELLED), PRAMIN accesses with the video memory address, BAR1/BAR2 binds, ROM
creation, resizes, scanout changes. BAR1 accesses below `bar1-drop-from` go straight to RAM and are not traced;
`bar1-trace=on` traps and traces all of BAR1 (slow).

## Where the values come from

NVIDIA's open-gpu-kernel-modules (620.70.06 and 620.85.02, dual MIT/GPL-2.0, read under MIT): the README's device
table (IDs), `src/common/inc/swref/published` (register offsets, fields, reset values: nv_ref.h, tu102/gm107
dev_bus, dev_vm, dev_pmc, dev_fb, dev_fuse, dev_nv_xve, dev_ext_devices, dev_ram; gh100/gb100/gb202 dev_vm,
dev_nv_xal_ep_zb, dev_xtl_ep_pri, dev_fuse(_zb), dev_therm(_addendum), hwproject) and the generated HAL tables (which
functions GB20x uses). The RTX 5060 Ti's configuration space (`lspci -vvvxxxx`, read only) and `nvidia-smi` for its
memory size. Assumptions are marked: TU116 BAR sizes and PM/MSI details (no dump of a GTX 1650 yet), everything about
the GB203 beyond its IDs, the FSP-booted scratch value, the GSP debug fuse of a retail card. A register trace of
NVIDIA's driver on a real card (Linux mmiotrace) can be checked against the model with `trace-check.py compare`, and
its first values turned into `regs-file=` with `trace-check.py regs`.

## The oracle: NVIDIA's Linux driver against the mock

`linux-oracle/build.sh` packs the host's kernel and NVIDIA open module (and its GSP firmware) with busybox into an
initramfs; `run.sh NAME PROPERTIES` boots it against the mock and records the console and the trace.

## macOS harness

`macos/`: `mkkc.sh` links a kernel collection like an Anathema stick's plus extra kexts (NVClean), `run.sh` boots an
installed 27.3 disk once (copy-on-write) with nv-mock as the only display, records the kernel log, the trace and
screenshots, and can inject a machine check; `tests.sh` runs the NVClean matrix; `summarize.py` prints what the driver
decided and what it did to the device.

## Results (2026-12-18)

**NVIDIA's driver** (open module 620.85.02 on Linux 7.3.7) on the mock: it probes TU116 and GB206 as real cards
("GeForce GTX 1650" in /proc/driver/nvidia), accepts them as supported, asks for the right GSP firmware family
(tu10x / ga10x), and enters RmInitAdapter. Up to there it reads only modelled registers, except
NV_PBUS_SW_SCRATCH(30) (0x1478, written by a real card's VBIOS). It then stops where a mock must: TU116 at the VBIOS
(no FWSEC image in the ROM), GB206 at the FSP (no FSP answers), both "RmInitAdapter: Cannot initialize GSP firmware
RM". With `NVreg_EnableResizableBar=1` it resizes the GB206's BAR1 from 256 MiB to 16 GiB through the capability, and
Linux maps it at 0x400000000.

**NVClean** (build 8487728b4d03) in macOS 27.3 (26C62), with the mock as the only display:

| Test | Device | What NVClean did |
|---|---|---|
| family | tu116 (2188), 1f82 | takes the card; BARs checked against _CRS and MCFG; GPU start; RM fails (no VBIOS); failure path; boot screen kept |
| family | gb206 (2d04), gb203 (2c34), 2204 | "is not a Turing GPU: not taking it"; no BAR0 access at all |
| BAR placement | firmware above 4 GiB | macOS moves BAR1/BAR3 below 4 GiB and the console with them; NVClean reads the moved BARs from config space and IOKit alike and uses them |
| BAR1 2 GiB to 32 GiB | tu116, gb206 16 GiB | macOS's PCI configurator writes BAR1's upper half with values like 0xf2000000 (BAR1 at 0xf200000000000000, outside the CPU's address space); NVClean: "BAR1 has no address assigned: leaving the card to the firmware framebuffer" |
| BAR1 left virtual | regs: 0xb80f40, 0x1704 = 0x80000000 | after the failed start NVClean writes both back to 0 (physical, video memory) |
| time limit | bar0-read-delay-us=10000, nvc_timeout=10 | the limit fires at 10 s ("back to the boot screen"), RM comes back failed 22 s in, the late start undoes itself |
| panic during start | machine check | NVClean's panic screen on the boot screen: BAR1 mode registers, "boot screen write reaches its video memory: yes" (checked through PRAMIN), the panic log, restart held 60 s |
| nvc=0 | | driver off, BAR0 untouched |
| lost writes | bar1-drop-from=4 MiB | firmware, console and NVClean's screen clear lose 6.2 million writes beyond 4 MiB; nothing in the start notices (its BAR1 test needs RM) |

Not reachable on the mock without a test hook in NVClean: the BAR1 test after the GPU start (and so the large-BAR1
detection), `nvc_gsponly`, the display start, `nvc_stop`/`nvc_pause` and the hand-over.

### NVClean's nvc_mock=1 hook (build 4b118e45d56b, destinal/anathema agent/nvclean-blackwell 38dd5bd), 2026-12-18

`macos/tests-mock.sh`: 30 boots plus reruns; NVClean's record is fetched with adb (`BRIDGE=`), the device's scanout
follows the surface the driver logs (`SCANOUT_FROM_LOG=1`).

| Test | Result |
|---|---|
| tu116, gb206, gb203, BAR1 256 MiB | GB20x told by PMC_BOOT_42 (0x1b6a1000, 0x1b3a1000); BAR1 test 10 of 10 offsets PASSED, also through PRAMIN; surface at BAR1+0x7f0000 lit; with the scanout there the console's cursor shows on it; `result ok` |
| bar1-drop-from=4M, all three | 0x10000, 1M, 2M pass, 4M FAILED (PRAMIN shows the write never reached video memory): "did not reach video memory inside RM's window", display not started, undo, `result failed` |
| gb206 / gb203, BAR1 1 GiB, drop from 300 MiB | offsets 300M+ FAILED, outside RM's 256 MB window: recorded, display started, `result ok` |
| BAR1 2 GiB (tu116, gb206) | macOS gives BAR1 an unusable address (0x608000000000); "has no address assigned", card left alone |
| nvc_mock_fail = start, bar1test, surface, pattern, modeset | each fails at its stage and undoes, `result failed` |
| nvc_mock_hang = each stage, nvc_timeout=10 | time limit fires at 10 s, BAR1 left physical, drawing released, the late start undoes itself, `result failed` |
| nvc_stop = 1, 5, 11, 13, 15 | stops after that step (inside the BAR1 test or before surface / test writes / mode set), undo, `result failed` |
| nvc_pause=300 | 15 steps, 4.5 s of pauses, `result ok` |
| nvc_mock off | TU116 as before (RM fails at the VBIOS); GB206/GB203 now taken as Blackwell and stopped for the missing gsp_ga10x/ucodes_ga10x firmware files, boot screen kept |

### NVClean 533f7d2 (build a2fbf9208b9b): the record fixes, and a loader that shrinks BAR1, 2026-12-18

| Test | Result |
|---|---|
| gb206 and tu116, BAR1 256 MiB | 10 of 10 offsets "passed, up to 0xfff0000", surface lit, `result ok` |
| gb206, BAR1 1 GiB, writes dropped from 4 MiB | every offset now written: 4M..1G-64K all FAILED (PRAMIN: never reached video memory); summary "3 of 12 passed; all passed up to 0x200000, first failure at 0x400000, highest passing 0x200000"; display not started |
| gb206, BAR1 1 GiB, writes dropped from 300 MiB | "10 of 13 passed; all passed up to 0x10000000, first failure at 0x12c00000"; failures outside RM's 256 MB window, display lit |
| gb206 fail / hang at start and bar1test | labelled "injected failure/hang at stage X"; hangs end at the 10 s limit; `result failed` |
| gb206 nvc_stop=1 | stops after step 1; "at least 12408 bytes of stack never used" (was 0) |
| gb206, firmware BAR1 16 GiB, `XBOOT=` the resizable-BAR-shrinking loader | loader: "BAR1 16 GiB -> 256 MiB at 0x800000000"; macOS moves the 256 MiB BAR1 to 0x90000000; NVClean takes it, 10 of 10 offsets, lit. A reset after it (QEMU system_reset) brings BAR1 back to 16 GiB (the mock now resets its resizable BAR control with the function, as the card does), the loader shrinks it again, the second boot lights too |

## More scenarios (tests-ext.sh), NVClean 3c21c27 (build of PR #334), 2026-12-18

New device properties, and where their behaviour comes from:

- **Ampere and Ada cards** (`ga102 ga104 ga106 ad102 ad104 ad106 ad107`): IDs from ogkm's README table; BOOT_0/42 from
  ctrl2080mc.h (ARCHITECTURE_GA100 0x17, AD100 0x19; IMPLEMENTATION GA102 2, GA104 4, GA106 6, AD102 2, AD104 4, AD106
  6, AD107 7) with revision a1, e.g. GA102 0x172000a1 / 0x172a1000. They keep the Turing register set: the generated
  HAL tables give them the GM107 BAR0 window and the TU102 BAR1 bind; ga102/ad102 dev_nv_pcfg_xve_regmap.h put their
  configuration mirror at 0x88000. Their own: NV_FUSE_STATUS_OPT_DISPLAY at 0x820c04 (ga100 dev_fuse.h) and
  NV_PFB_NISO_FLUSH_SYSMEM_ADDR_HI 0x100c40 (ga100 dev_fb.h). Assumptions until real dumps: the configuration layout
  (Turing's offsets, consistent with the regmaps' valid-register maps), the extended capabilities (as the 5060 Ti),
  BAR sizes, video memory (public specifications) and resizable BAR sizes (up to the memory size).
  Also new for every Turing-register card: NV_PGC6_AON_SECURE_SCRATCH_GROUP_05_PRIV_LEVEL_MASK 0x118128 (readable) and
  GROUP_05(0) 0x118234 GFW_BOOT = 0xff COMPLETED (tu102/ga102 dev_gc6_island.h/_addendum.h): a powered-on card's VBIOS
  has finished; NVIDIA's driver waits on it. NVIDIA's driver on the GA102 and AD104 mocks: "GeForce RTX 4070 Ti",
  stops at the VBIOS (GSP), and before that reads nothing unmodelled but SW_SCRATCH 0x1478.
- **`fallen=on`** (also `qom-set` at run time): the card falls off the bus. Configuration reads return all-ones,
  BAR reads all-ones, writes are lost, MSI-X goes with it (what a surprise-removed PCIe function does).
- **AER**: QEMU's own `pcie_aer_inject_error ID ERROR` on the card's AER capability.
- **`bar-stuck-zero=MASK`**: the BARs in MASK (bit = BAR index) never take an address (sizing still works): what the
  firmware leaving a BAR unassigned looks like, and the OS cannot fix it either.
- **`bar0-size`** down to 1 MiB (no MSI-X capability when the table no longer fits).
- **No expansion ROM**: leave out `gop=`.
- **Displays**: `edid-preset=1080p60|1440p144|4k60` sets the EDID and the boot mode; `connector=dp|hdmi|dvi` sets the
  EDID's digital interface (byte 0x14, EDID 1.4); `edid=off` is no monitor; `monitor=none|PRESET` (`qom-set` at run
  time) unplugs, plugs or changes the monitor. Without a display engine only the EDID changes.

| Test | What NVClean did |
|---|---|
| two cards: TU116 (boot display) + GB206 with its own GOP | took the TU116 (lit, `result ok`), refused the GB206: "boot screen is not in this card's BAR1" |
| two cards: GB206 boot display + GB206 without ROM | took the first, refused the second |
| std VGA boot display + GB206; virtio-gpu boot display + TU116; std VGA + AD107 without ROM or EDID (laptop-like) | refused the NVIDIA card each time, boot display left alone. With virtio-gpu (a GOP without a linear framebuffer) the refusal prints garbage: "boot screen (0xffffffa034e78db0, 10426176 bpp)" |
| card falls off the bus after probe, before the GPU start | NVIDIA's own check: "has fallen off the bus and is not responding"; supported-device check fails; `result failed` |
| falls off during rm_init_adapter (slow registers) | RM fails; BAR1 restore sees 0xffffffff "the GPU does not answer; left alone"; the screen clear then writes 8.4 million bytes to the dead card |
| falls off during the nvc_mock BAR1 test | offsets from 4M read 0xffffffff (BAR1 and PRAMIN); display not started; the undo's screen clear runs past the 100 s time limit in the mock (every write to a dead card traps); no panic, `result failed` |
| AER non-fatal (UNSUP) and fatal (MALF_TLP) during the start | no effect anywhere: macOS logs nothing (its AER handling is off with this boot line), NVClean lights, `result ok` |
| BAR0 reads 300 ms each, nvc_timeout=10 | time limit at 10 s, late start not used, `result failed` |
| BAR1 stuck at 0 (std VGA boot display) | "BAR1 reads as address 0 … IOKit says 0x80000000": refused |
| BAR0 stuck at 0 | "BAR0 reads as address 0": refused |
| BAR0 only 8 MiB (no MSI-X), nvc_mock | everything NVClean's mock path touches is below 8 MiB: lit, MSI |
| no ROM and no other display | "boot screen (0xfffffff317b90db0, 10426176 bpp) is not in this card's BAR1": refused, garbage values again |
| GA102, GA106, AD102, AD107 by default | "is Ampere/Ada … boot with nvc_untested=1 to try it": refused |
| the same with nvc_untested=1 nvc_mock=1 | 10 of 10 offsets, lit, `result ok` (the record names no family for them) |
| GA102, AD107 with nvc_untested=1 (RM path) | stopped for the missing gsp_ga10x/ucodes_ga10x files, boot screen kept |
| EDID 4K60 DP, 1440p144 HDMI, 1080p60 DP | boot mode followed: surfaces 3840x2160 pitch 15360 at BAR1+0x1fb0000, 2560x1440 pitch 10240 at +0xe10000, 1920x1080; all lit |
| no monitor (no EDID) | lit 1920x1080 anyway: the mock path never reads an EDID |
| hot-plug after lit: monitor changed to 4K60, or unplugged | no reaction (nothing in NVClean watches for it; the mock has no display engine to raise one) |

## Maxwell GM204 (GTX 970), first stage, 2026-12-18

`card=gm204`, `vbios=FILE` (a legacy image put before the GOP image, or alone without `gop=`). For the nouveau-based
AnathemaNouveau kext (`anv=1`), tested as a black box: only its TESTPLAN.md and hub posts were read.

| What | Value | Source |
|---|---|---|
| PCI ID | 10de:13c2, class 030000, revision a1 | NVIDIA 580.196.11 `supportedchips.html` (13C2 "GeForce GTX 970"); revision assumed |
| BOOT_0 / BOOT_42 | 0x124000a1 / 0x124a1000 | nv_ref.h field layout, ARCHITECTURE_GM200 0x12; nv_arch.h GPU_IMPLEMENTATION_GM204 4 |
| Configuration space | PM 0x60, MSI 0x68 (1 vector), PCIe 0x78, VC 0x100, AER 0x420; no MSI-X, no FLR | gm107 dev_nv_xve.h (no MSI-X header, no FLR field there); PM offset and MSI count assumed |
| BARs | BAR0 16 MiB, BAR1 256 MiB, BAR3 32 MiB (64-bit pref), I/O 128, ROM 128 KiB; 4 GiB video memory | assumption (public specifications) until the real 970 is dumped |
| Registers | BOOT_0/1/42, PMC_ENABLE 0x200 (PDISP init enabled), PBUS_INTR_0, BAR0_WINDOW 0x1700, BAR1/BAR2_BLOCK 0x1704/0x1714, BIND_STATUS 0x1710, PTIMER CFG0/CFG1 (108 MHz reference init values), TIME_0/TIME_1 (the guest's nanoseconds), GR_TICK_FREQ, UFLUSH 0x70000-0x70010 (done at once), PFB MMU_INVALIDATE(_PDB) (trigger self-clears), NISO_FLUSH_SYSMEM_ADDR, FUSE_STATUS_OPT_DISPLAY 0x21c04, NV_PCFG mirror, PROM, PRAMIN | maxwell/gm107 dev_pmc, dev_bus, dev_timer, dev_flush, dev_fb, dev_fuse, dev_nv_xve, dev_ram (ogkm, MIT) |
| VBIOS | synthetic (contrib/nv-mock/vbios/mkvbios.py, strings say SYNTHETIC): PCIR; BIT 1.00 with 'B' (BIOSDATA, version 84.04.00.00, OEM 0xFF) and 'p' (falcon data v2 → falcon ucode table v1: DEVINIT and PRE_OS entries for the PMU with empty v1 descriptors); DCB 4.1 (DP on pad macro 0 / CCB 0 / connector 0, HDMI on pad macro 1 / CCB 1 / connector 1, heads 0-3, DP 4 lanes 5.4 Gbps); CCB 4.1; GPIO 4.1 (hot-plug A pin 16, hot-plug B pin 17); connector table 4.0 (0x46 DP, 0x61 HDMI-A) | open-gpu-doc BIOS-Information-Table and DCB-4.x-Specification; falcon table header/entry layout also in ogkm kern_vbios.c; **envytools nvbios** (not NVIDIA, outside rnndb, flagged): DCB pointer at 0x36, application ids DEVINIT 0x04 / PRE_OS 0x01, target PMU 0x01, v1 descriptor layout |
| Register names in traces | for addresses NVIDIA does not document | envytools rnndb (`lookup -a GM204`), names only |

envytools' own parser (`nvbios`) reads the synthetic image: BIT, 'p', the falcon table, DCB, GPIO and connector tables
as built. It disagrees with NVIDIA's DCB document on two points: it expects a 5-byte CCB 4.1 header (NVIDIA: 6) and
does not know BIT 'B' version 1/2 at these sizes.

Results so far:
- NVIDIA's 580.196.11 driver (proprietary, built for the host kernel, in the Linux oracle VM): binds the mock, then
  "RmInitAdapter failed! (0x22:0x40:897)" after BOOT_0/1/42, PBUS 0x1070, BOOT_2 0x8, PCLOCK 0x1373a0 and PDISPLAY
  0x610018 (rnndb names; all unmodelled, no NVIDIA documentation for them).
- AnathemaNouveau 981f9544f01c (`anv=1`), on the boot screen (GOP) and with std VGA as the boot display (no ROM GOP):
  identifies "NVIDIA GM204 (124000a1)", reads the whole ROM through PROM, finds the DCB, takes the no-boot-screen path
  with std VGA, then stops at "devinit: VBIOS PMU init data not found", preinit -22, and goes back cleanly. It prints
  "bios: version 00.00.00.00.00" for an image whose BIT_BIOSDATA says 84.04.00.00.FF.
  **Mock vs kext disagree** on the VBIOS: the kext does not find in the synthetic image the PMU init data it needs
  (nor, apparently, the BIOS version), although the image follows NVIDIA's BIT and falcon-table formats. NVIDIA's
  public material does not describe Maxwell's devinit PMU data, so the mock cannot be made to match without the real
  970's VBIOS (to be loaded locally with `vbios=`, never committed).
