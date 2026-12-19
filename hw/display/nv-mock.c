/*
 * nv-mock: a mock NVIDIA GPU for testing guest drivers' early paths (PCI probe, BAR mapping, chip ID checks,
 * failure paths) without a card.
 *
 * It is not a GPU. It models the PCI function as real cards present it (IDs, BARs, capabilities, resizable BAR1),
 * a small set of BAR0 registers whose layout and reset values come from NVIDIA's open-gpu-kernel-modules headers
 * (dual MIT/GPL-2.0, used under MIT), video memory seen through BAR1 (physical mode) and BAR0's PRAMIN window, a
 * console showing the boot framebuffer at video memory offset 0, and an optional UEFI GOP driver in the expansion ROM
 * (contrib/nv-mock/gop) as a card's VBIOS would carry. No falcon, no GSP, no display engine: a driver that tries to
 * boot the GPU fails, by design. Every register it does not model reads as a PRI decode error (0xbadf1100) and is
 * traced as unmodelled, so a test sees what a driver expects that the model lacks.
 *
 * Fault injection: bar1-drop-from=OFFSET drops CPU writes to BAR1 at or beyond OFFSET (they never reach video
 * memory; reads return what is there), the "lost writes far into a large BAR1" seen on one PC.
 *
 * Every guest access goes to trace events (nv_mock_*), BAR1 too when bar1-trace=on (slow: each access traps).
 * docs/nv-mock.md lists the model and where every value comes from.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qemu/cutils.h"
#include "qemu/timer.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/pcie.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "hw/pci/pcie_aer.h"
#include "hw/core/qdev-properties.h"
#include "hw/display/edid.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "ui/console.h"
#include "ui/qemu-pixman.h"
#include "qom/object.h"
#include "trace.h"

#define TYPE_NV_MOCK "nv-mock"
OBJECT_DECLARE_SIMPLE_TYPE(NvMockState, NV_MOCK)

#define NV_VENDOR_ID 0x10de

enum { FAM_MAXWELL, FAM_TURING, FAM_AMPERE, FAM_ADA, FAM_BLACKWELL };

/* What differs between the cards the mock can be. Sources: docs/nv-mock.md, "Sources of truth". */
typedef struct NvMockCard {
    const char *name;
    int family;
    uint16_t device_id, subsys_vendor, subsys_id;
    uint8_t revision;
    uint16_t chip_id;           /* NV_PMC_BOOT_42_CHIP_ID: architecture << 4 | implementation */
    uint64_t bar0_size, bar1_size, bar3_size, vram_size;
    uint32_t rebar_sizes;       /* PCI_REBAR_CAP for BAR1 (0: no resizable BAR capability) */
    /* capability offsets: power management, MSI, PCI Express, MSI-X */
    uint8_t pm_pos, msi_pos, pcie_pos, msix_pos;
    uint8_t msi_vectors;
    bool msi_maskable;
    unsigned msix_vectors;
    /* the PCI Express capability's device, device 2 and link capabilities as the real card has them (0: QEMU's) */
    uint32_t devcap, devcap2, lnkcap;
} NvMockCard;

static const NvMockCard nv_mock_cards[] = {
    /* GTX 1650 (TU116): 2188 from ogkm README; chip 0x168 = ARCHITECTURE_TU100 0x16, IMPLEMENTATION_TU116 8 */
    /* GTX 970 (GM204): 13C2 from NVIDIA's 580.196.11 supportedchips.html; chip 0x124 = nv_ref.h ARCHITECTURE_GM200
     * 0x12 and nv_arch.h GPU_IMPLEMENTATION_GM204 4. Configuration layout from gm107 dev_nv_xve.h (MSI 0x68, PCIe
     * 0x78, VC 0x100, AER 0x420; no MSI-X header, no FLR field). BAR sizes and 4 GiB of video memory: public
     * specifications (assumption until the real 970 is dumped) */
    { "gm204", FAM_MAXWELL, 0x13c2, 0x10de, 0x0000, 0xa1, 0x124,
      16 * MiB, 256 * MiB, 32 * MiB, 4 * GiB, 0, 0x60, 0x68, 0x78, 0, 1, false, 0 },
    { "tu116", FAM_TURING, 0x2188, 0x10de, 0x0000, 0xa1, 0x168,
      16 * MiB, 256 * MiB, 32 * MiB, 4 * GiB, 0,
      /* MSI 0x68 (NV_XVE_MSI_CTRL), PCIe 0x78 (DEVICE_CAPABILITY 0x7c, LINK_CAPABILITIES 0x84), MSI-X 0xc8
       * (NV_XVE_MSIX_CAP_HDR): gm107/tu102 dev_nv_xve.h; PM 0x60 and MSI's 1 vector unverified */
      0x60, 0x68, 0x78, 0xc8, 1, false, 6 },
    /* RTX 5060 Ti (GB206): IDs, BAR sizes, ReBAR sizes and MSI-X count from a real card's config space */
    { "gb206", FAM_BLACKWELL, 0x2d04, 0x196e, 0x1441, 0xa1, 0x1b6,
      64 * MiB, 256 * MiB, 32 * MiB, 16 * GiB, 0x0007fc00, 0x40, 0x48, 0x60, 0xb0, 16, true, 9,
      0x112c8e21, 0x00070993, 0x00457905 },
    /* Ampere and Ada: IDs from ogkm README, chip codes ctrl2080mc.h (ARCHITECTURE_GA100 0x17 / AD100 0x19,
     * IMPLEMENTATION_GA102 2, GA104 4, GA106 6, AD102 2, AD104 4, AD106 6, AD107 7). Configuration layout as Turing's
     * (consistent with the valid-register maps of ga102/ad102 dev_nv_pcfg_xve_regmap.h); BAR sizes, video memory
     * (public specifications), extended capabilities and resizable BAR sizes are assumptions until real dumps */
    { "ga102", FAM_AMPERE, 0x2204, 0x10de, 0x0000, 0xa1, 0x172,
      16 * MiB, 256 * MiB, 32 * MiB, 24 * GiB, 0x000ffc00, 0x60, 0x68, 0x78, 0xc8, 1, false, 6 },
    { "ga104", FAM_AMPERE, 0x2484, 0x10de, 0x0000, 0xa1, 0x174,
      16 * MiB, 256 * MiB, 32 * MiB, 8 * GiB, 0x0003fc00, 0x60, 0x68, 0x78, 0xc8, 1, false, 6 },
    { "ga106", FAM_AMPERE, 0x2503, 0x10de, 0x0000, 0xa1, 0x176,
      16 * MiB, 256 * MiB, 32 * MiB, 12 * GiB, 0x0007fc00, 0x60, 0x68, 0x78, 0xc8, 1, false, 6 },
    { "ad102", FAM_ADA, 0x2684, 0x10de, 0x0000, 0xa1, 0x192,
      16 * MiB, 256 * MiB, 32 * MiB, 24 * GiB, 0x000ffc00, 0x60, 0x68, 0x78, 0xc8, 1, false, 6 },
    { "ad104", FAM_ADA, 0x2782, 0x10de, 0x0000, 0xa1, 0x194,
      16 * MiB, 256 * MiB, 32 * MiB, 12 * GiB, 0x0007fc00, 0x60, 0x68, 0x78, 0xc8, 1, false, 6 },
    { "ad106", FAM_ADA, 0x2803, 0x10de, 0x0000, 0xa1, 0x196,
      16 * MiB, 256 * MiB, 32 * MiB, 8 * GiB, 0x0003fc00, 0x60, 0x68, 0x78, 0xc8, 1, false, 6 },
    { "ad107", FAM_ADA, 0x2882, 0x10de, 0x0000, 0xa1, 0x197,
      16 * MiB, 256 * MiB, 32 * MiB, 8 * GiB, 0x0003fc00, 0x60, 0x68, 0x78, 0xc8, 1, false, 6 },
    /* RTX PRO 4000 Blackwell (GB203): 2C34 10DE:2052 from ogkm README; the rest assumed as GB206 until dumped */
    { "gb203", FAM_BLACKWELL, 0x2c34, 0x10de, 0x2052, 0xa1, 0x1b3,
      64 * MiB, 256 * MiB, 32 * MiB, 24 * GiB, 0x000ffc00, 0x40, 0x48, 0x60, 0xb0, 16, true, 9,
      0x112c8e21, 0x00070993, 0x00457905 },
};

/* ---- BAR0 registers ----------------------------------------------------------------------------------------------
 * A register keeps a value: reads return it, writes change the bits in wmask and clear the bits in w1c that are
 * written as 1. kind gives the few with behaviour. */
enum {
    R_PLAIN,
    R_BOOT0,        /* NV_PMC_BOOT_0, from the chip ID and revision */
    R_BOOT42,       /* NV_PMC_BOOT_42 */
    R_WINDOW,       /* the PRAMIN window: video memory address >> 16 */
    R_BAR1_BLOCK,   /* binds BAR1 (mode, target, instance block); the bind completes at once */
    R_BAR2_BLOCK,
    R_EN_SET,       /* writes set bits in the register at offset 'reset' */
    R_TIME0,        /* PTIMER: the low and high halves of a nanosecond clock */
    R_PMC_INTR,     /* (Maxwell) the interrupt summary, computed */
    R_PMC_INTR_EN,
    R_POSTED,
    R_TIME1,
    R_EN_CLEAR,     /* writes clear them */
    R_ARRAY,        /* (ranges only) plain storage, reset 0 */
    R_PCFG,         /* (ranges only) the PCI configuration space, mirrored in BAR0 */
    R_PROM,         /* (ranges only) the expansion ROM's contents, byte-wide */
    R_PGPIO,        /* (ranges only, Maxwell) PGPIO: I2C bit-bang ports, GPIO pins, their interrupts */
    R_PDISP_INTR,   /* (ranges only, Maxwell) PDISP interrupt registers */
    R_FBPA,         /* (ranges only, Maxwell) per-partition status: MEM_AMOUNT at +0x20c */
    R_PDISP_OR,     /* (ranges only, Maxwell) output resources: DAC, SOR, PIOR */
};

/* Ranges of BAR0 with one behaviour. */
typedef struct NvMockRange {
    uint32_t start, end;        /* [start, end) */
    uint8_t kind;
    uint8_t fam_mask;
    const char *name;
} NvMockRange;

typedef struct NvMockReg {
    uint32_t off;
    uint32_t reset, wmask, w1c;
    uint8_t kind;
    uint8_t fam_mask;           /* 1 << FAM_*: the families that have it */
    const char *name;
} NvMockReg;

/* the Turing register set: Ampere and Ada keep it (GM107 BAR0 window, TU102 BAR1 bind HALs, NV_PCFG at 0x88000) */
#define TU (1 << FAM_TURING | 1 << FAM_AMPERE | 1 << FAM_ADA)
#define BW (1 << FAM_BLACKWELL)
#define TO (1 << FAM_TURING)                    /* Turing only */
#define MX (1 << FAM_MAXWELL)                   /* Maxwell (maxwell/gm107 headers) */
#define AA (1 << FAM_AMPERE | 1 << FAM_ADA)     /* Ampere and Ada only */

/* Sorted by offset. Field layouts and reset values: ogkm-620.70.06/620.85.02 src/common/inc/swref/published. */
static const NvMockReg nv_mock_regs[] = {
    { 0x000000, 0, 0, 0, R_BOOT0, MX | TU | BW, "NV_PMC_BOOT_0" },
    { 0x000004, 0, 0, 0, R_PLAIN, MX | TU | BW, "NV_PMC_BOOT_1" },             /* VGPU 17:16 = REAL (0) */
    /* tu102 dev_pmc.h: pending interrupts (none), enables (set/clear arrays below) */
    { 0x000100, 0, 0, 0, R_PLAIN, TU, "NV_PMC_INTR(0)" },
    { 0x000104, 0, 0, 0, R_PLAIN, TU, "NV_PMC_INTR(1)" },
    { 0x000140, 0, 0, 0, R_PLAIN, TU, "NV_PMC_INTR_EN(0)" },
    { 0x000144, 0, 0, 0, R_PLAIN, TU, "NV_PMC_INTR_EN(1)" },
    { 0x000160, 0x000140, 0, 0, R_EN_SET, TU, "NV_PMC_INTR_EN_SET(0)" },
    { 0x000164, 0x000144, 0, 0, R_EN_SET, TU, "NV_PMC_INTR_EN_SET(1)" },
    { 0x000180, 0x000140, 0, 0, R_EN_CLEAR, TU, "NV_PMC_INTR_EN_CLEAR(0)" },
    { 0x000184, 0x000144, 0, 0, R_EN_CLEAR, TU, "NV_PMC_INTR_EN_CLEAR(1)" },
    /* NVIDIA open-gpu-doc volta/gv100 pri_mmu_both.ref.txt: NV_PFB_PRI_MMU_CTRL 0x100c80, reset PRI_FIFO_EMPTY 15 =
     * TRUE and PRI_FIFO_SPACE 23:16 = 32 (the PRI FIFO is idle), writable 12:1, 26:24, 30:28. The same register and
     * layout on Maxwell is an ASSUMPTION (gm107's published dev_fb.h does not list it) */
    { 0x100c80, 0x00208000, 0x77001ffe, 0, R_PLAIN, MX, "NV_PFB_PRI_MMU_CTRL" },
    /* rnndb pmc.xml: INTR_HOST 0x100 (computed), INTR_EN_HOST 0x140 (HARDWARE 0) */
    { 0x000100, 0, 0, 0, R_PMC_INTR, MX, "NV_PMC_INTR_HOST" },
    { 0x000140, 0, 0x3, 0, R_PMC_INTR_EN, MX, "NV_PMC_INTR_EN_HOST" },
    /* gm107 dev_pmc.h: DEVICE(i) enables; PDISP 30 init ENABLED (the other bits: no init value given, 0 assumed) */
    { 0x000200, 0x40000000, 0xffffffff, 0, R_PLAIN, MX, "NV_PMC_ENABLE" },
    { 0x000a00, 0, 0, 0, R_BOOT42, MX | TU | BW, "NV_PMC_BOOT_42" },
    /* gm107 dev_flush.h: FB_FLUSH, L2_* (a write starts one, reads show it done: 0) */
    { 0x070000, 0, 0, 0, R_PLAIN, MX, "NV_UFLUSH_FB_FLUSH" },
    { 0x070004, 0, 0, 0, R_PLAIN, MX, "NV_UFLUSH_L2_SYSMEM_INVALIDATE" },
    { 0x070008, 0, 0, 0, R_PLAIN, MX, "NV_UFLUSH_L2_PEERMEM_INVALIDATE" },
    { 0x07000c, 0, 0, 0, R_PLAIN, MX, "NV_UFLUSH_L2_CLEAN_COMPTAGS" },
    { 0x070010, 0, 0, 0, R_PLAIN, MX, "NV_UFLUSH_L2_FLUSH_DIRTY" },
    /* gm107 dev_timer.h: TIME_0 NSEC 31:5, TIME_1 NSEC 28:0 (the guest's nanoseconds); CFG0/1 the 108 MHz reference
     * init values; GR_TICK_FREQ SELECT init 5 */
    { 0x009300, 0x0007001b, 0x0007001f, 0, R_PLAIN, MX, "NV_PTIMER_TIMER_CFG0" },
    { 0x009304, 0x00000009, 0x0000003f, 0, R_PLAIN, MX, "NV_PTIMER_TIMER_CFG1" },
    { 0x009400, 0, 0, 0, R_TIME0, MX, "NV_PTIMER_TIME_0" },
    { 0x009410, 0, 0, 0, R_TIME1, MX, "NV_PTIMER_TIME_1" },
    { 0x009480, 5, 7, 0, R_PLAIN, MX, "NV_PTIMER_GR_TICK_FREQ" },
    /* gm107 dev_bus.h: no PRI or bus errors pending */
    { 0x001100, 0, 0, 0xffffffff, R_PLAIN, MX | TU, "NV_PBUS_INTR_0" },
    /* maxwell/gm107/dev_bus.h (the TU1xx HAL uses it): BASE 23:0, TARGET 25:24, init 0 */
    { 0x001700, 0, 0x03ffffff, 0, R_WINDOW, MX | TU, "NV_PBUS_BAR0_WINDOW" },
    /* turing/tu102/dev_bus.h: PTR 27:0, TARGET 29:28, MODE 31, init 0 */
    { 0x001704, 0, 0xbfffffff, 0, R_PLAIN, MX | TU, "NV_PBUS_BAR1_BLOCK" },
    /* gm107 dev_bus.h: BAR1 PENDING 0, OUTSTANDING 1, BAR2 2/3; binds complete at once */
    { 0x001710, 0, 0, 0, R_PLAIN, MX, "NV_PBUS_BIND_STATUS" },
    /* turing/tu102/dev_bus.h: as BAR1, plus DEBUG_CYA 30 init 1 */
    { 0x001714, 0x40000000, 0xffffffff, 0, R_PLAIN, MX | TU, "NV_PBUS_BAR2_BLOCK" },
    /* hopper/gh100/hwproject.h NV_XAL_BASE_ADDRESS 0x10f000 (kbusConstructXalApertures_GH100, used for GB20x)
     * + blackwell/gb100/dev_nv_xal_ep_zb.h BAR0_WINDOW 0xd40: BASE 22:0, init 0, shift 16 */
    { 0x10fd40, 0, 0x007fffff, 0, R_WINDOW, BW, "NV_XAL_EP_ZB_BAR0_WINDOW" },
    /* gm107 dev_fb.h: ADR_39_08 31:0, init 0 */
    { 0x100c10, 0, 0xffffffff, 0, R_PLAIN, MX | TU, "NV_PFB_NISO_FLUSH_SYSMEM_ADDR" },
    /* gm107 dev_fb.h: INVALIDATE_PDB ADDR 31:4 APERTURE 1; INVALIDATE: ALL_VA 0, ALL_PDB 1, HUBTLB_ONLY 2, TRIGGER 31
     * (write-only, self-clearing: the invalidate completes at once) */
    { 0x100cb8, 0, 0xfffffff2, 0, R_PLAIN, MX, "NV_PFB_PRI_MMU_INVALIDATE_PDB" },
    { 0x100cbc, 0, 0x7fffffff, 0, R_PLAIN, MX, "NV_PFB_PRI_MMU_INVALIDATE" },
    /* ga100 dev_fb.h: ADR_63_40 23:0 */
    { 0x100c40, 0, 0x00ffffff, 0, R_PLAIN, AA, "NV_PFB_NISO_FLUSH_SYSMEM_ADDR_HI" },
    /* tu102/ga102 dev_gc6_island.h (+_addendum): the VBIOS's boot progress, readable at level 0 (READ_PROTECTION
     * 3:0, value assumed all levels), GFW_BOOT PROGRESS 7:0 = 0xff COMPLETED as a powered-on card's VBIOS leaves it */
    { 0x118128, 0xf, 0, 0, R_PLAIN, TU, "NV_PGC6_AON_SECURE_SCRATCH_GROUP_05_PRIV_LEVEL_MASK" },
    { 0x118234, 0xff, 0xffffffff, 0, R_PLAIN, TU, "NV_PGC6_AON_SECURE_SCRATCH_GROUP_05_0_GFW_BOOT" },
    /* gb100 dev_nv_xal_ep_zb.h (XAL base 0x10f000): no PRI errors pending */
    { 0x10f100, 0, 0, 0xffffffff, R_PLAIN, BW, "NV_XAL_EP_ZB_INTR_0" },
    /* gm107 dev_fuse.h: DATA 0 = display ENABLE (both cards have display outputs) */
    { 0x021c04, 0, 0, 0, R_PLAIN, MX | TO, "NV_FUSE_STATUS_OPT_DISPLAY" },
    /* Memory and GPC topology, the procedure in NVIDIA open-gpu-doc pascal/gp100-fbpa.txt ("Maxwell & later"), the
     * addresses and fields (VALUE 4:0) from open-gpu-doc turing/tu104 dev_top.ref.txt. GM204 values from NVIDIA's
     * GTX 980/970 material: 4 GPCs of 4 SMMs, a 256-bit bus = 4 x 64-bit partitions, one FBPA per FBP before
     * Pascal (gp100-fbpa.txt), 2 L2 slices (LTCs) per partition; the 970 has one of the 8 L2/ROP units disabled
     * (NVIDIA, January 2015: 56 ROPs, 1792 KB L2). SLICES_PER_LTC and which LTC is fused off are ASSUMPTIONS */
    { 0x022430, 4, 0, 0, R_PLAIN, MX, "NV_PTOP_SCAL_NUM_GPCS" },
    { 0x022434, 4, 0, 0, R_PLAIN, MX, "NV_PTOP_SCAL_NUM_TPC_PER_GPC" },
    { 0x022438, 4, 0, 0, R_PLAIN, MX, "NV_PTOP_SCAL_NUM_FBPS" },
    { 0x02243c, 4, 0, 0, R_PLAIN, MX, "NV_PTOP_SCAL_NUM_FBPAS" },
    { 0x022450, 2, 0, 0, R_PLAIN, MX, "NV_PTOP_SCAL_NUM_LTC_PER_FBP" },
    { 0x022454, 8, 0, 0, R_PLAIN, MX, "NV_PTOP_SCAL_NUM_LTCS" },
    { 0x022458, 1, 0, 0, R_PLAIN, MX, "NV_PTOP_SCAL_NUM_FBPA_PER_FBP" },
    { 0x02245c, 4, 0, 0, R_PLAIN, MX, "NV_PTOP_SCAL_NUM_SLICES_PER_LTC" },
    /* rnndb PUNITS.DESIGN_HEAD_COUNT [envytools rnndb, name only]; 4 from NVIDIA's GTX 970 spec (4 displays at once) */
    { 0x022448, 4, 0, 0, R_PLAIN, MX, "PUNITS_DESIGN_HEAD_COUNT" },
    { 0x021c14, 0, 0, 0, R_PLAIN, MX, "NV_FUSE_STATUS_OPT_FBIO" },
    { 0x021d70, 0, 0, 0, R_PLAIN, MX, "NV_FUSE_STATUS_OPT_ROP_L2_FBP(0)" },
    { 0x021d74, 0, 0, 0, R_PLAIN, MX, "NV_FUSE_STATUS_OPT_ROP_L2_FBP(1)" },
    { 0x021d78, 0, 0, 0, R_PLAIN, MX, "NV_FUSE_STATUS_OPT_ROP_L2_FBP(2)" },
    { 0x021d7c, 0x2, 0, 0, R_PLAIN, MX, "NV_FUSE_STATUS_OPT_ROP_L2_FBP(3)" },
    /* rnndb pstraps.xml g80_straps0 [envytools rnndb, layout]: BAR1_SIZE 15:14 = 256MB, DEVICE_ID_0_3 13:10 = 2
     * (0x13c2), ROM_TYPE 23:22 = SPI. RAMCFG 5:2 = 0 and the rest are ASSUMPTIONS (the board's straps are unknown) */
    { 0x101000, 0x00408800, 0, 0, R_PLAIN, MX, "NV_PSTRAPS_STRAPS0_PRIMARY" },
    /* interrupt enables a driver read-modify-writes: rnndb pmc.xml INTR_MASK_HOST/NRHOST, PBUS INTR_EN, PTIMER
     * INTR_EN, g80_pdisplay.xml INTR_HOST_2_EN [envytools rnndb, names only]; plain storage, no effect modelled */
    { 0x000640, 0, ~0u, 0, R_PLAIN, MX, "PMC_INTR_MASK_HOST" },
    { 0x000644, 0, ~0u, 0, R_PLAIN, MX, "PMC_INTR_MASK_NRHOST" },
    { 0x001140, 0, ~0u, 0, R_PLAIN, MX, "PBUS_INTR_EN" },
    { 0x009140, 0, ~0u, 0, R_PLAIN, MX, "PTIMER_INTR_EN" },
    { 0x6100b0, 0, ~0u, 0, R_PLAIN, MX, "PDISP_INTR_HOST_2_EN" },
    /* rnndb PUNITS+0xc ("UNK00C"): no documentation anywhere. Bit 1 set = "the board firmware POSTed the card": an
     * ASSUMPTION found by black-box runs of AnathemaNouveau (without it the driver runs the VBIOS devinit on the PMU,
     * which a mock cannot); posted=off clears it. To be checked against the real 970's trace */
    { 0x02240c, 0x2, 0, 0, R_POSTED, MX, "PUNITS_UNK00C" },
    /* ga100 dev_fuse.h: NV_FUSE_STATUS_OPT_DISPLAY moved to 0x820c04 from Ampere on (same register as GB's FUSE_ZB) */
    { 0x820c04, 0, 0, 0, R_PLAIN, AA, "NV_FUSE_STATUS_OPT_DISPLAY" },
    /* gh100 dev_fuse.h: DATA 1 = YES, debug disabled, as on production silicon (assumed: retail cards) */
    { 0x82074c, 1, 0, 0, R_PLAIN, BW, "NV_FUSE_OPT_SECURE_GSP_DEBUG_DIS" },
    /* gb100 dev_fuse_zb.h NV_FUSE_ZB_STATUS_OPT_DISPLAY 0xc04 in FUSE_ZB (0x820000): 0 = display enabled */
    { 0x820c04, 0, 0, 0, R_PLAIN, BW, "NV_FUSE_ZB_STATUS_OPT_DISPLAY" },
    /* gb202 dev_therm.h + dev_therm_addendum.h: FSP_BOOT_COMPLETE STATUS 0xff = SUCCESS. The hardware resets it
     * to 0 and the card's own FSP firmware sets it at power-on; the mock has no FSP and shows it as booted */
    { 0xad00bc, 0xff, 0xffffffff, 0, R_PLAIN, BW, "NV_THERM_I2CS_SCRATCH" },
    /* turing/tu102/dev_vm.h, NV_VIRTUAL_FUNCTION_FULL_PHYS_OFFSET 0xb80000 + 0xf40 */
    { 0xb80f40, 0, 0xbfffffff, 0, R_BAR1_BLOCK, TU, "NV_VIRTUAL_FUNCTION_PRIV_BAR1_BLOCK" },
    { 0xb80f48, 0x40000000, 0xffffffff, 0, R_BAR2_BLOCK, TU, "NV_VIRTUAL_FUNCTION_PRIV_BAR2_BLOCK" },
    { 0xb80f50, 0, 0, 0, R_PLAIN, TU, "NV_VIRTUAL_FUNCTION_PRIV_BIND_STATUS" },
    /* hopper/gh100/dev_vm.h (kbusBar1InstBlkBind_GH100, used for GB20x): PENDING 0, OUTSTANDING 1 (read-only),
     * MODE 9, TARGET 11:10, PTR 31:12; HIGH: PTR 31:0 */
    { 0xb80f60, 0, 0xfffffe00, 0, R_BAR1_BLOCK, BW, "NV_VIRTUAL_FUNCTION_PRIV_FUNC_BAR1_BLOCK_LOW_ADDR" },
    { 0xb80f64, 0, 0xffffffff, 0, R_PLAIN, BW, "NV_VIRTUAL_FUNCTION_PRIV_FUNC_BAR1_BLOCK_HIGH_ADDR" },
    { 0xb80f70, 0, 0xfffffe00, 0, R_BAR2_BLOCK, BW, "NV_VIRTUAL_FUNCTION_PRIV_FUNC_BAR2_BLOCK_LOW_ADDR" },
    { 0xb80f74, 0, 0x000fffff, 0, R_PLAIN, BW, "NV_VIRTUAL_FUNCTION_PRIV_FUNC_BAR2_BLOCK_HIGH_ADDR" },
    /* tu102 and gb100 dev_vm.h: the MMU's last fault outside a fault buffer (read-only, reset 0); STATUS: DROPPED_*
     * 7:0 and VALID 31 are write 1 to clear */
    { 0xb83080, 0, 0, 0, R_PLAIN, TU | BW, "NV_VIRTUAL_FUNCTION_PRIV_MMU_FAULT_ADDR_LO" },
    { 0xb83084, 0, 0, 0, R_PLAIN, TU | BW, "NV_VIRTUAL_FUNCTION_PRIV_MMU_FAULT_ADDR_HI" },
    { 0xb83088, 0, 0, 0, R_PLAIN, TU | BW, "NV_VIRTUAL_FUNCTION_PRIV_MMU_FAULT_INST_LO" },
    { 0xb8308c, 0, 0, 0, R_PLAIN, TU | BW, "NV_VIRTUAL_FUNCTION_PRIV_MMU_FAULT_INST_HI" },
    { 0xb83090, 0, 0, 0, R_PLAIN, TU | BW, "NV_VIRTUAL_FUNCTION_PRIV_MMU_FAULT_INFO" },
    { 0xb83094, 0, 0, 0x800000ff, R_PLAIN, TU | BW, "NV_VIRTUAL_FUNCTION_PRIV_MMU_FAULT_STATUS" },
};

static const NvMockRange nv_mock_ranges[] = {
    /* tu102 dev_nv_xve.h NV_PCFG 0x88fff:0x88000; gh100 dev_xtl_ep_pri.h NV_EP_PCFGM 0x92fff:0x92000 (GB20x reads its
     * PCIe capability and SR-IOV headers there): the configuration space, as seen from BAR0 */
    { 0x088000, 0x089000, R_PCFG, MX | TU, "NV_PCFG" },
    { 0x092000, 0x093000, R_PCFG, BW, "NV_EP_PCFGM" },
    /* tu102 dev_ext_devices.h NV_PROM_DATA(i) 0x300000+i: the ROM, byte-wide */
    { 0x300000, 0x400000, R_PROM, MX | TU, "NV_PROM_DATA" },
    /* rnndb io/pnvio.xml PGPIO (GF119-): I2C[i] 0xd000+i*0x20 (BITBANG +0x14: SCL_OUT 0, SDA_OUT 1, MODE 3:2, SCL_IN 4,
     * SDA_IN 5), GPIO[i] 0xd610+i*4 (OUT 12, OE 13, IN 14), GPIO_OUT_TRIGGER 0xd604, INTR_HOST GPIO_INTR_0/1 0xdc00/
     * 0xdc80 (rise 15:0, fall 31:16) and their _EN at +8 [envytools rnndb, names and layout only] */
    { 0x00d000, 0x00e000, R_PGPIO, MX, "PGPIO" },
    /* NVIDIA disp/v02_04 dev_disp.h: NV_PDISP_DSI_RM_INTR_DISPATCH 0x610088 (HEAD i pending), INTR_HEAD(i) 0x6100bc +
     * i*0x800 (VBLANK 0, write 1 to reset); rnndb g80_pdisplay.xml GF119-: INTR_HOST_HEAD_EN 0x6100c0 + i*0x800 */
    { 0x610000, 0x612000, R_PDISP_INTR, MX, "PDISP_INTR" },
    /* NVIDIA open-gpu-doc pascal/gp100-fbpa.txt: before Pascal NV_PFB_FBPA[i] is 0x110000 + i*0x1000 and
     * _CSTATUS_RAMAMOUNT is +0x20c (the partition's memory size); the unit, MiB, is rnndb gf100_pbfb.xml
     * MEM_AMOUNT shr=20 [envytools rnndb, field layout]. GM204 has 4 partitions (below) */
    { 0x110000, 0x114000, R_FBPA, MX, "NV_PFB_FBPA" },
    /* rnndb g80_pdisplay.xml GF119- [envytools rnndb, names and layout]: DAC[4] 0x61a000, SOR[4] 0x61c000, PIOR[4]
     * 0x61e000, stride 0x800. CAP +0 (DAC_CAP RGB 0; SOR_CAP SINGLE_TMDS_A 8, _B 9, DUAL_TMDS 11, DP_A 24, DP_B 25);
     * DAC DPMS_CTRL +4 and SOR PWR +4: bit 31 written 1 = "apply the new setting", reads 1 while pending; SOR BLANK
     * +0x30. Which resources the board has comes from the public VBIOS dump's DCB (DAC1; SOR0-2 TMDS, SOR1-2 DP);
     * the CAP bits per resource, the instant completion and PIOR +4/+0x30 reading idle are ASSUMPTIONS */
    { 0x61a000, 0x620000, R_PDISP_OR, MX, "PDISP_OR" },
    /* tu102 dev_vm.h (FULL_PHYS_OFFSET 0xb80000): CPU_INTR_LEAF(i) 0x1000, _EN_SET(i) 0x1200, _EN_CLEAR(i) 0x1400,
     * TOP(i) 0x1600, TOP_EN_SET/CLEAR 0x1608/0x1610: interrupt tree, storage only (nothing ever pends) */
    { 0xb81000, 0xb81620, R_ARRAY, TU | BW, "NV_VIRTUAL_FUNCTION_PRIV_CPU_INTR" },
};

#define NV_PRAMIN_BASE  0x700000    /* NV_PRAMIN 0x7fffff:0x700000 (tu102, gb202 dev_ram.h) */
#define NV_PRAMIN_SIZE  0x100000
#define NV_MSIX_TABLE   0xb90000    /* FULL_PHYS_OFFSET 0xb80000 + NV_VIRTUAL_FUNCTION_PRIV_MSIX_TABLE 0x10000 */
#define NV_MSIX_PBA     0xba0000    /* + NV_VIRTUAL_FUNCTION_PRIV_MSIX_PBA 0x20000 */
#define NV_PRI_DECODE   0xbadf1100u /* NV_PPRIV_SYS_PRI_ERROR_CODE_FECS_PRI_DECODE 0xBADF11 << 8 */

/* The expansion ROM's data block for the GOP driver (contrib/nv-mock/gop/gop.c reads it from its own ROM). */
#define GOP_MAGIC "NVMKGOP1"
typedef struct QEMU_PACKED NvMockGopInfo {
    char magic[8];
    uint32_t version, width, height, pitch, fb_bar, fb_offset, edid_len;
    uint8_t edid[256];
} NvMockGopInfo;

#define MAX_EXTRA_REGS 4096

struct NvMockState {
    PCIDevice parent_obj;

    /* configuration */
    char *card_name;
    uint32_t device_id, subsys_vendor, subsys_id, revision;
    uint64_t bar0_size, bar1_size, bar3_size, vram_size;
    uint64_t bar1_size_reset;   /* BAR1's size at power-on: a reset undoes a resize, as on the card */
    uint64_t bar1_drop_from;
    bool bar1_trace;
    uint32_t unimpl_value;
    uint32_t read_delay_us;
    bool fallen;                /* off the bus: config and BARs read all-ones, writes are lost */
    /* Maxwell board: GPIO inputs, the monitor's DDC port and hot-plug pin, the PGPIO and PDISP interrupt state */
    uint32_t gpio_in;           /* physical input level of GPIO pins 0-31 with no monitor change applied */
    int32_t hpd_pin, ddc_port;
    bool hpd_active_low, posted;
    uint32_t gpio_reg[32], gpio_intr[2], gpio_intr_en[2];
    struct NvMockI2c {
        uint32_t reg[8];
        bool scl, sda, slave_low;
        int state, bit;
        uint8_t byte, offset, segment;
        bool rw, addressed, edid_dev;
    } i2c[10];
    uint32_t head_intr[4], head_intr_en[4];
    QEMUTimer *vblank_timer;
    uint32_t pmc_intr_en, auxch_intr_en;
    uint32_t or_reg[12][2];     /* DAC/SOR/PIOR: +4 (power/DPMS), +0x30 (blank) */
    uint32_t bar_stuck_zero;    /* bit per BAR: its address register never takes an address (sizing still works) */
    char *edid_preset, *connector;
    char *gop_file;
    char *vbios_file;
    char *regs_spec;
    char *regs_file;
    qemu_edid_info edid_info;
    bool enable_edid;

    const NvMockCard *card;

    /* BARs and memory */
    MemoryRegion vram;          /* video memory (RAM, sparse) */
    MemoryRegion bar0, regs;
    MemoryRegion bar1, bar1_ram, bar1_io;
    MemoryRegion bar3;
    MemoryRegion bar5;
    MemoryRegion rom;
    uint8_t *vram_ptr;
    uint8_t *bar3_mem;
    uint64_t bar1_lim;          /* BAR1 offsets below this go straight to video memory */
    uint64_t bar1_io_at;        /* where the trapped part of BAR1 starts now (bar1_lim, or 0 while off the bus) */

    /* BAR0 register file: the table's registers for this family, then extra ones from regs= */
    unsigned nregs;
    NvMockReg reg[ARRAY_SIZE(nv_mock_regs) + MAX_EXTRA_REGS];
    uint32_t val[ARRAY_SIZE(nv_mock_regs) + MAX_EXTRA_REGS];
    int window_reg;             /* index of the PRAMIN window register, -1: none */
    GHashTable *array;          /* R_ARRAY storage: offset -> value */

    /* display */
    QemuConsole *con;
    uint64_t scan_off;
    uint32_t scan_w, scan_h, scan_pitch;
    bool scan_changed;
    uint8_t edid_blob[256];

    uint16_t rebar_pos;
};

/* ---- register file ---------------------------------------------------------------------------------------------- */
static int reg_index(NvMockState *s, uint32_t off)
{
    int lo = 0, hi = s->nregs - 1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (s->reg[mid].off == off) {
            return mid;
        }
        if (s->reg[mid].off < off) {
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    return -1;
}

static int reg_cmp(const void *a, const void *b)
{
    const NvMockReg *x = a, *y = b;
    return x->off < y->off ? -1 : x->off > y->off;
}

static uint32_t reg_reset_value(NvMockState *s, const NvMockReg *r)
{
    const NvMockCard *c = s->card;
    uint32_t arch = c->chip_id >> 4, impl = c->chip_id & 0xf;
    uint32_t major = s->revision >> 4, minor = s->revision & 0xf;
    switch (r->kind) {
    case R_BOOT0:
        /* nv_ref.h: ARCHITECTURE_1 8, ARCHITECTURE_0 28:24, IMPLEMENTATION 23:20, MAJOR 7:4, MINOR 3:0 */
        return ((arch >> 5) & 1) << 8 | (arch & 0x1f) << 24 | impl << 20 | major << 4 | minor;
    case R_BOOT42:
        /* nv_ref.h: CHIP_ID 29:20 (ARCHITECTURE 29:24, IMPLEMENTATION 23:20), MAJOR 19:16, MINOR 15:12 */
        return (uint32_t)c->chip_id << 20 | major << 16 | minor << 12;
    default:
        return r->reset;
    }
}

static void regs_reset(NvMockState *s)
{
    for (unsigned i = 0; i < s->nregs; i++) {
        bool en = s->reg[i].kind == R_EN_SET || s->reg[i].kind == R_EN_CLEAR;
        s->val[i] = en ? 0 : reg_reset_value(s, &s->reg[i]);
    }
    if (s->array) {
        g_hash_table_remove_all(s->array);
    }
}

/* ---- Maxwell board: interrupts, GPIO, I2C (DDC) ------------------------------------------------------------
 * PMC INTR_HOST 0x100 (rnndb pmc.xml: PDISPLAY 26, PNVIO 21), INTR_EN_HOST 0x140 (HARDWARE 0): the summary the CPU
 * sees, delivered as MSI (or INTx) while enabled and pending. */
static uint32_t pmc_intr(NvMockState *s)
{
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) {
        if (s->head_intr[i] & s->head_intr_en[i]) {
            v |= 1u << 26;
        }
    }
    if ((s->gpio_intr[0] & s->gpio_intr_en[0]) || (s->gpio_intr[1] & s->gpio_intr_en[1])) {
        v |= 1u << 21;
    }
    return v;
}

static void irq_update(NvMockState *s)
{
    PCIDevice *d = PCI_DEVICE(s);
    bool level = (s->pmc_intr_en & 1) && pmc_intr(s) && !s->fallen;
    if (msi_enabled(d)) {
        if (level) {
            msi_notify(d, 0);
        }
    } else {
        pci_set_irq(d, level);
    }
}

/* The physical level of GPIO pin i: the board's resting level, the monitor's hot-plug line on hpd_pin */
static bool gpio_level(NvMockState *s, int i)
{
    if (i == s->hpd_pin) {
        bool present = s->enable_edid;
        return s->hpd_active_low ? !present : present;
    }
    return (s->gpio_in >> i) & 1;
}

/* the monitor came or went: a rise or fall on its hot-plug pin */
static void hpd_changed(NvMockState *s, bool before)
{
    int i = s->hpd_pin;
    bool now;
    if (i < 0 || i >= 32) {
        return;
    }
    now = gpio_level(s, i);
    if (now != before) {
        s->gpio_intr[i / 16] |= 1u << ((i % 16) + (now ? 0 : 16));
        trace_nv_mock_hpd(i, now);
        irq_update(s);
    }
}

/* An I2C slave on one bit-banged port: the monitor's EDID EEPROM at 0x50 (VESA E-DDC, segment pointer 0x30). */
enum { I2C_IDLE, I2C_RECV, I2C_RECV_ACK, I2C_SEND, I2C_SEND_ACK };

static void i2c_load(NvMockState *s, struct NvMockI2c *p)
{
    unsigned a = p->segment * 256 + p->offset;
    p->byte = a < sizeof(s->edid_blob) ? s->edid_blob[a] : 0xff;
    p->offset++;
}

static void i2c_bitbang(NvMockState *s, int port, uint32_t v)
{
    struct NvMockI2c *p = &s->i2c[port];
    bool scl = v & 1, sda = (v >> 1) & 1;
    bool is_monitor = port == s->ddc_port && s->enable_edid && !s->fallen;
    bool line_before = p->sda && !p->slave_low;

    if (p->scl && scl) {
        bool line_now = sda && !p->slave_low;
        if (line_before && !line_now && !p->slave_low) {        /* START (or repeated START) */
            p->state = I2C_RECV; p->bit = 0; p->byte = 0; p->addressed = false;
        } else if (!line_before && line_now && !p->slave_low) { /* STOP */
            p->state = I2C_IDLE; p->slave_low = false;
        }
    } else if (!p->scl && scl) {                                 /* rising edge: data is sampled */
        bool line = sda && !p->slave_low;
        if (p->state == I2C_RECV) {
            p->byte = p->byte << 1 | line;
            p->bit++;
        } else if (p->state == I2C_SEND_ACK) {
            p->rw = !line;                                     /* master's ACK (low) asks for more */
        }
    } else if (p->scl && !scl) {                                 /* falling edge: the slave changes SDA */
        switch (p->state) {
        case I2C_RECV:
            if (p->bit == 8) {
                bool ack = false;
                if (!p->addressed) {
                    p->addressed = true;
                    p->edid_dev = (p->byte >> 1) == 0x50;
                    if (is_monitor && ((p->byte >> 1) == 0x50 || p->byte == 0x60)) {
                        ack = true;
                        p->rw = p->byte & 1;
                        p->bit = p->byte == 0x60 ? -1 : 0;     /* -1: the next byte is the segment */
                    }
                } else if (is_monitor) {
                    ack = true;
                    if (!p->edid_dev) {
                        p->segment = p->byte;
                    } else {
                        p->offset = p->byte;
                    }
                }
                p->slave_low = ack;
                p->state = ack ? I2C_RECV_ACK : I2C_IDLE;
            }
            break;
        case I2C_RECV_ACK:
            p->slave_low = false;
            if (p->rw && p->edid_dev) {
                p->state = I2C_SEND; p->bit = 0;
                i2c_load(s, p);
                p->slave_low = !(p->byte & 0x80);
            } else {
                p->state = I2C_RECV; p->bit = 0; p->byte = 0;
            }
            break;
        case I2C_SEND:
            p->bit++;
            if (p->bit == 8) {
                p->slave_low = false;
                p->state = I2C_SEND_ACK;
            } else {
                p->slave_low = !((p->byte << p->bit) & 0x80);
            }
            break;
        case I2C_SEND_ACK:
            if (p->rw) {
                p->state = I2C_SEND; p->bit = 0;
                i2c_load(s, p);
                p->slave_low = !(p->byte & 0x80);
            } else {
                p->state = I2C_IDLE;
            }
            break;
        }
    }
    p->scl = scl;
    p->sda = sda;
}

static uint64_t pgpio_read(NvMockState *s, uint32_t off)
{
    if (off < 0x140) {
        struct NvMockI2c *p = &s->i2c[off / 0x20];
        uint32_t r = (off % 0x20) / 4;
        if (r == 5) {       /* BITBANG: outputs as written, inputs the line levels */
            return (p->reg[5] & 0xf) | p->scl << 4 | (p->sda && !p->slave_low) << 5;
        }
        return p->reg[r];
    }
    if (off >= 0x610 && off < 0x690) {
        int i = (off - 0x610) / 4;
        return (s->gpio_reg[i] & ~(1u << 14)) | (uint32_t)gpio_level(s, i) << 14;
    }
    switch (off) {
    case 0xc00: return s->gpio_intr[0];
    case 0xc08: return s->gpio_intr_en[0];
    case 0xc80: return s->gpio_intr[1];
    case 0xc88: return s->gpio_intr_en[1];
    case 0xc60: return 0;                   /* AUXCH_INTR: no AUX channel is modelled, nothing pends */
    case 0xc68: return s->auxch_intr_en;
    case 0x600: case 0x604: case 0x608: return 0;
    }
    return s->unimpl_value;
}

static bool pgpio_write(NvMockState *s, uint32_t off, uint32_t v)
{
    if (off < 0x140) {
        struct NvMockI2c *p = &s->i2c[off / 0x20];
        uint32_t r = (off % 0x20) / 4;
        p->reg[r] = v;
        if (r == 5) {
            i2c_bitbang(s, off / 0x20, v);
        }
        return true;
    }
    if (off >= 0x610 && off < 0x690) {
        s->gpio_reg[(off - 0x610) / 4] = v;
        return true;
    }
    switch (off) {
    case 0xc00: s->gpio_intr[0] &= ~v; irq_update(s); return true;
    case 0xc08: s->gpio_intr_en[0] = v; irq_update(s); return true;
    case 0xc80: s->gpio_intr[1] &= ~v; irq_update(s); return true;
    case 0xc88: s->gpio_intr_en[1] = v; irq_update(s); return true;
    case 0xc60: return true;
    case 0xc68: s->auxch_intr_en = v; return true;
    case 0x600: case 0x604: case 0x608: return true;
    }
    return false;
}

static bool pdisp_intr_read(NvMockState *s, uint32_t off, uint64_t *v)
{
    uint32_t r = off & 0x7ff;
    int i = (off >> 11) & 3;
    if (off == 0x88) {      /* which heads have something pending */
        uint32_t m = 0;
        for (int h = 0; h < 4; h++) {
            if (s->head_intr[h]) {
                m |= 1u << (24 + h);
            }
        }
        *v = m;
        return true;
    }
    if (r == 0xbc) { *v = s->head_intr[i]; return true; }
    if (r == 0xc0) { *v = s->head_intr_en[i]; return true; }
    return false;
}

static bool pdisp_intr_write(NvMockState *s, uint32_t off, uint32_t v)
{
    uint32_t r = off & 0x7ff;
    int i = (off >> 11) & 3;
    if (r == 0xbc) { s->head_intr[i] &= ~v; irq_update(s); return true; }
    if (r == 0xc0) { s->head_intr_en[i] = v; irq_update(s); return true; }
    return false;
}

/* 60 Hz: head 0 scans out (the console the device shows), so its VBLANK comes */
static void vblank_tick(void *opaque)
{
    NvMockState *s = opaque;
    if (!s->fallen) {
        s->head_intr[0] |= 1;
        irq_update(s);
    }
    timer_mod(s->vblank_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + NANOSECONDS_PER_SECOND / 60);
}

static const NvMockRange *range_of(NvMockState *s, hwaddr addr)
{
    for (unsigned i = 0; i < ARRAY_SIZE(nv_mock_ranges); i++) {
        const NvMockRange *r = &nv_mock_ranges[i];
        if (addr >= r->start && addr < r->end && (r->fam_mask & (1 << s->card->family))) {
            return r;
        }
    }
    return NULL;
}

static uint32_t nv_mock_config_read(PCIDevice *d, uint32_t addr, int len);
static void nv_mock_config_write(PCIDevice *d, uint32_t addr, uint32_t val, int len);

/* the ranges' behaviour: true if addr is in one */
static bool range_read(NvMockState *s, hwaddr addr, unsigned size, uint64_t *v)
{
    const NvMockRange *r = range_of(s, addr);
    uint32_t off;
    if (!r) {
        return false;
    }
    off = addr - r->start;
    switch (r->kind) {
    case R_PCFG:
        *v = off + size <= PCIE_CONFIG_SPACE_SIZE ? nv_mock_config_read(PCI_DEVICE(s), off, size) : 0;
        break;
    case R_PGPIO:
        *v = pgpio_read(s, (addr - r->start) & ~3u);
        if (*v == s->unimpl_value) {
            return false;       /* an unknown PGPIO register: traced as unmodelled */
        }
        break;
    case R_PDISP_INTR:
        if (!pdisp_intr_read(s, addr - r->start, v)) {
            return false;
        }
        break;
    case R_PDISP_OR: {
        uint32_t off = addr - r->start, unit = off / 0x800, reg = off % 0x800;
        static const uint32_t cap[12] = {
            0, 0x1, 0, 0,                                       /* DAC0-3: DAC1 is the DVI-I's analog side */
            0x00000b00, 0x03000b00, 0x03000b00, 0,              /* SOR0 TMDS, SOR1-2 TMDS + DP, SOR3 none */
            0, 0, 0, 0,                                         /* PIORs: no external encoder on the board */
        };
        if (reg == 0) {
            *v = cap[unit];
        } else if (reg == 4 || reg == 0x30) {
            *v = s->or_reg[unit][reg == 4 ? 0 : 1] & ~(1u << 31);      /* a new setting applies at once */
        } else {
            return false;
        }
        break;
    }
    case R_FBPA:
        if ((addr & 0xffc) != 0x20c) {
            return false;
        }
        *v = (uint32_t)(memory_region_size(&s->vram) / 4 >> 20);
        break;
    case R_PROM:
        /* the ROM BAR's contents; none (no gop=): an erased part reads 0xff */
        *v = 0;
        for (unsigned i = 0; i < size; i++) {
            uint64_t a = off + i;
            uint8_t b = memory_region_is_ram(&s->rom) && a < memory_region_size(&s->rom) ?
                        ((uint8_t *)memory_region_get_ram_ptr(&s->rom))[a] : 0xff;
            *v |= (uint64_t)b << (8 * i);
        }
        break;
    default:
        *v = GPOINTER_TO_UINT(g_hash_table_lookup(s->array, GUINT_TO_POINTER(addr & ~3u))) >> ((addr & 3) * 8);
        if (size < 4) {
            *v &= (1u << (size * 8)) - 1;
        }
        break;
    }
    trace_nv_mock_bar0_range_read(addr, size, *v, r->name);
    return true;
}

static bool range_write(NvMockState *s, hwaddr addr, unsigned size, uint64_t v)
{
    const NvMockRange *r = range_of(s, addr);
    uint32_t off, old, mask;
    if (!r) {
        return false;
    }
    off = addr - r->start;
    if (r->kind == R_PGPIO && !pgpio_write(s, off & ~3u, v)) {
        return false;
    }
    if (r->kind == R_PDISP_INTR && !pdisp_intr_write(s, off, v)) {
        return false;
    }
    trace_nv_mock_bar0_range_write(addr, size, v, r->name);
    switch (r->kind) {
    case R_PGPIO:
    case R_PDISP_INTR:
        break;
    case R_FBPA:
        return false;
    case R_PDISP_OR: {
        uint32_t unit = off / 0x800, reg = off % 0x800;
        if (reg != 4 && reg != 0x30) {
            return false;
        }
        s->or_reg[unit][reg == 4 ? 0 : 1] = v;
        break;
    }
    case R_PCFG:
        if (off + size <= PCIE_CONFIG_SPACE_SIZE) {
            nv_mock_config_write(PCI_DEVICE(s), off, v, size);
        }
        break;
    case R_PROM:
        break;
    default:
        old = GPOINTER_TO_UINT(g_hash_table_lookup(s->array, GUINT_TO_POINTER(addr & ~3u)));
        mask = (size >= 4 ? 0xffffffffu : (1u << (size * 8)) - 1) << ((addr & 3) * 8);
        old = (old & ~mask) | (((uint32_t)v << ((addr & 3) * 8)) & mask);
        g_hash_table_insert(s->array, GUINT_TO_POINTER(addr & ~3u), GUINT_TO_POINTER(old));
        break;
    }
    return true;
}

/* regs="OFF=VAL[/WMASK][:NAME];...": registers the table lacks, or other reset values (e.g. from a real card's
 * trace). Without /WMASK a new register is read-only and a known one keeps its writable bits. */
static bool regs_parse(NvMockState *s, const char *spec, Error **errp)
{
    g_auto(GStrv) items = g_strsplit_set(spec, ",;", -1);     /* ";" on a -device line, where "," separates properties */
    for (char **it = items; *it; it++) {
        uint64_t off, val, wmask = UINT64_MAX;
        const char *p = *it, *end;
        const char *name = NULL;
        char *colon;
        if (!*p) {
            continue;
        }
        colon = strchr(*it, ':');
        if (colon) {
            *colon = 0;
            name = g_strdup(colon + 1);
        }
        if (qemu_strtou64(p, &end, 0, &off) || *end != '=' ||
            qemu_strtou64(end + 1, &end, 0, &val) ||
            (*end == '/' && qemu_strtou64(end + 1, &end, 0, &wmask)) || *end) {
            error_setg(errp, "nv-mock: regs: cannot parse '%s'", *it);
            return false;
        }
        if (off >= s->bar0_size || (off & 3)) {
            error_setg(errp, "nv-mock: regs: 0x%" PRIx64 " is not a 32-bit register in BAR0", off);
            return false;
        }
        int i = reg_index(s, off);
        if (i < 0) {
            /* insert in order: the file is searched by bisection */
            unsigned at = 0;
            if (s->nregs >= ARRAY_SIZE(s->reg)) {
                error_setg(errp, "nv-mock: regs: more than %d registers", MAX_EXTRA_REGS);
                return false;
            }
            while (at < s->nregs && s->reg[at].off < off) {
                at++;
            }
            memmove(&s->reg[at + 1], &s->reg[at], (s->nregs - at) * sizeof(s->reg[0]));
            s->nregs++;
            i = at;
            s->reg[i] = (NvMockReg){ (uint32_t)off, 0, 0, 0, R_PLAIN, 0, name ? name : "regs=" };
        }
        /* a given value replaces the computed one: R_BOOT* become plain registers */
        if (s->reg[i].kind == R_BOOT0 || s->reg[i].kind == R_BOOT42) {
            s->reg[i].kind = R_PLAIN;
        }
        s->reg[i].reset = (uint32_t)val;
        if (wmask != UINT64_MAX) {
            s->reg[i].wmask = (uint32_t)wmask;
        }
        if (name) {
            s->reg[i].name = name;
        }
    }
    return true;
}

/* ---- video memory --------------------------------------------------------------------------------------------- */
static uint64_t vram_read(NvMockState *s, uint64_t addr, unsigned size)
{
    if (addr + size > s->vram_size) {
        return 0;
    }
    return ldn_le_p(s->vram_ptr + addr, size);
}

static void vram_write(NvMockState *s, uint64_t addr, uint64_t val, unsigned size)
{
    if (addr + size > s->vram_size) {
        return;
    }
    stn_le_p(s->vram_ptr + addr, size, val);
    memory_region_set_dirty(&s->vram, addr, size);
}

static uint64_t window_base(NvMockState *s, unsigned *target)
{
    uint32_t v;
    *target = 0;
    if (s->window_reg < 0) {
        return 0;
    }
    v = s->val[s->window_reg];
    if (s->card->family != FAM_BLACKWELL) {
        *target = (v >> 24) & 3;                /* TARGET 25:24 */
        return (uint64_t)(v & 0xffffff) << 16;  /* BASE 23:0, shift 16 */
    }
    return (uint64_t)(v & 0x7fffff) << 16;      /* BASE 22:0 (always video memory) */
}

/* ---- BAR0 ------------------------------------------------------------------------------------------------------ */
static uint64_t nv_mock_bar0_read(void *opaque, hwaddr addr, unsigned size)
{
    NvMockState *s = opaque;
    uint64_t v;
    int i;

    if (s->fallen) {
        trace_nv_mock_fallen_access("bar0 read", addr);
        return ~0ULL;
    }
    if (s->read_delay_us) {
        /* fault injection: a slow register bus, so that a driver's start takes long (its time limits fire) */
        g_usleep(s->read_delay_us);
    }
    if (addr >= NV_PRAMIN_BASE && addr < NV_PRAMIN_BASE + NV_PRAMIN_SIZE) {
        unsigned target;
        uint64_t fb = window_base(s, &target) + (addr - NV_PRAMIN_BASE);
        v = target ? s->unimpl_value : vram_read(s, fb, size);
        trace_nv_mock_pramin_read(addr, fb, target, size, v);
        return v;
    }
    i = reg_index(s, addr & ~3ULL);
    if (i < 0) {
        if (range_read(s, addr, size, &v)) {
            return v;
        }
        trace_nv_mock_bar0_unmodelled_read(addr, size, s->unimpl_value);
        return s->unimpl_value;
    }
    if (s->reg[i].kind == R_PMC_INTR) {
        s->val[i] = pmc_intr(s);
    } else if (s->reg[i].kind == R_POSTED) {
        s->val[i] = s->posted ? s->reg[i].reset : 0;
    }
    if (s->reg[i].kind == R_TIME0 || s->reg[i].kind == R_TIME1) {
        uint64_t ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->val[i] = s->reg[i].kind == R_TIME0 ? (uint32_t)ns & ~0x1fu : (uint32_t)(ns >> 32) & 0x1fffffff;
    }
    v = s->val[i] >> ((addr & 3) * 8);
    if (size < 4) {
        v &= (1ULL << (size * 8)) - 1;
    }
    trace_nv_mock_bar0_read(addr, size, v, s->reg[i].name);
    return v;
}

static void nv_mock_bar0_write(void *opaque, hwaddr addr, uint64_t data, unsigned size)
{
    NvMockState *s = opaque;
    const NvMockReg *r;
    uint32_t old, val, shift, mask;
    int i;

    if (s->fallen) {
        trace_nv_mock_fallen_access("bar0 write", addr);
        return;
    }
    if (addr >= NV_PRAMIN_BASE && addr < NV_PRAMIN_BASE + NV_PRAMIN_SIZE) {
        unsigned target;
        uint64_t fb = window_base(s, &target) + (addr - NV_PRAMIN_BASE);
        trace_nv_mock_pramin_write(addr, fb, target, size, data);
        if (!target) {
            vram_write(s, fb, data, size);
        }
        return;
    }
    i = reg_index(s, addr & ~3ULL);
    if (i < 0) {
        if (!range_write(s, addr, size, data)) {
            trace_nv_mock_bar0_unmodelled_write(addr, size, data);
        }
        return;
    }
    r = &s->reg[i];
    shift = (addr & 3) * 8;
    mask = (size >= 4 ? 0xffffffffu : ((1u << (size * 8)) - 1)) << shift;
    old = s->val[i];
    val = (uint32_t)(data << shift);
    s->val[i] = (old & ~(r->wmask & mask)) | (val & r->wmask & mask);
    s->val[i] &= ~(val & r->w1c & mask);
    trace_nv_mock_bar0_write(addr, size, data, r->name, old, s->val[i]);

    switch (r->kind) {
    case R_PMC_INTR_EN:
        s->pmc_intr_en = s->val[i];
        irq_update(s);
        break;
    case R_EN_SET:
    case R_EN_CLEAR: {
        int t = reg_index(s, r->reset);
        if (t >= 0) {
            s->val[t] = r->kind == R_EN_SET ? s->val[t] | val : s->val[t] & ~val;
        }
        s->val[i] = 0;
        break;
    }
    case R_WINDOW: {
        unsigned target;
        uint64_t base = window_base(s, &target);
        trace_nv_mock_pramin_window(base, target);
        break;
    }
    case R_BAR1_BLOCK:
    case R_BAR2_BLOCK: {
        /* the bind completes at once: BIND_STATUS / PENDING / OUTSTANDING stay 0. Mode is bit 31 on Turing, 9 later */
        bool virt = s->card->family != FAM_BLACKWELL ? s->val[i] >> 31 : (s->val[i] >> 9) & 1;
        trace_nv_mock_bar_bind(r->kind == R_BAR1_BLOCK ? 1 : 2, s->val[i], virt ? "virtual" : "physical");
        break;
    }
    }
}

static const MemoryRegionOps nv_mock_bar0_ops = {
    .read = nv_mock_bar0_read,
    .write = nv_mock_bar0_write,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ---- BAR1: video memory in physical mode (BAR1 offset = video memory offset) -------------------------------------
 * Below bar1_lim BAR1 is the video memory's RAM (fast, not traced). From bar1_lim on every access comes here: traced,
 * and with bar1-drop-from writes from that offset on are dropped. Virtual mode (page tables) is not modelled: BAR1
 * keeps mapping video memory linearly whatever the BAR1 block register says. */
static uint64_t nv_mock_bar1_read(void *opaque, hwaddr addr, unsigned size)
{
    NvMockState *s = opaque;
    uint64_t off = s->bar1_io_at + addr;
    uint64_t v;
    if (s->fallen) {
        trace_nv_mock_fallen_access("bar1 read", off);
        return ~0ULL;
    }
    v = vram_read(s, off, size);
    trace_nv_mock_bar1_read(off, size, v);
    return v;
}

static void nv_mock_bar1_write(void *opaque, hwaddr addr, uint64_t data, unsigned size)
{
    NvMockState *s = opaque;
    uint64_t off = s->bar1_io_at + addr;
    if (s->fallen) {
        trace_nv_mock_fallen_access("bar1 write", off);
        return;
    }
    if (s->bar1_drop_from && off >= s->bar1_drop_from) {
        trace_nv_mock_bar1_write_dropped(off, size, data);
        return;
    }
    trace_nv_mock_bar1_write(off, size, data);
    vram_write(s, off, data, size);
}

static const MemoryRegionOps nv_mock_bar1_ops = {
    .read = nv_mock_bar1_read,
    .write = nv_mock_bar1_write,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ---- BAR3 (RM's BAR2 aperture, "instance memory"): plain storage, traced --------------------------------------- */
static uint64_t nv_mock_bar3_read(void *opaque, hwaddr addr, unsigned size)
{
    NvMockState *s = opaque;
    uint64_t v = s->fallen ? ~0ULL : ldn_le_p(s->bar3_mem + addr, size);
    trace_nv_mock_bar3_read(addr, size, v);
    return v;
}

static void nv_mock_bar3_write(void *opaque, hwaddr addr, uint64_t data, unsigned size)
{
    NvMockState *s = opaque;
    trace_nv_mock_bar3_write(addr, size, data);
    if (!s->fallen) {
        stn_le_p(s->bar3_mem + addr, size, data);
    }
}

static const MemoryRegionOps nv_mock_bar3_ops = {
    .read = nv_mock_bar3_read,
    .write = nv_mock_bar3_write,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 8,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ---- BAR5: the I/O BAR, not modelled ---------------------------------------------------------------------------- */
static uint64_t nv_mock_bar5_read(void *opaque, hwaddr addr, unsigned size)
{
    NvMockState *s = opaque;
    trace_nv_mock_io_read(addr, size);
    return s->fallen ? ~0ULL : 0;
}

static void nv_mock_bar5_write(void *opaque, hwaddr addr, uint64_t data, unsigned size)
{
    trace_nv_mock_io_write(addr, size, data);
}

static const MemoryRegionOps nv_mock_bar5_ops = {
    .read = nv_mock_bar5_read,
    .write = nv_mock_bar5_write,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ---- PCI configuration space ------------------------------------------------------------------------------------ */
static void bar1_set_size(NvMockState *s, uint64_t size)
{
    PCIDevice *d = PCI_DEVICE(s);
    PCIIORegion *r = &d->io_regions[1];
    uint64_t bar = pci_get_quad(d->config + PCI_BASE_ADDRESS_1);

    trace_nv_mock_rebar_resize(r->size, size);
    memory_region_transaction_begin();
    memory_region_set_size(&s->bar1, size);
    r->size = size;
    pci_set_quad(d->wmask + PCI_BASE_ADDRESS_1, ~(size - 1));
    pci_set_quad(d->config + PCI_BASE_ADDRESS_1, bar & (~(size - 1) | 0xf));
    memory_region_transaction_commit();
    s->bar1_size = size;
    /* the command register's write maps the BARs again (pci_update_mappings) */
    pci_default_write_config(d, PCI_COMMAND, pci_get_word(d->config + PCI_COMMAND), 2);
}

static uint32_t nv_mock_config_read(PCIDevice *d, uint32_t addr, int len)
{
    uint32_t v;
    if (NV_MOCK(d)->fallen) {
        /* a function that is gone: every configuration read completes with all-ones */
        v = len >= 4 ? 0xffffffffu : (1u << (len * 8)) - 1;
        trace_nv_mock_cfg_read(addr, len, v);
        return v;
    }
    v = pci_default_read_config(d, addr, len);
    trace_nv_mock_cfg_read(addr, len, v);
    return v;
}

static void nv_mock_config_write(PCIDevice *d, uint32_t addr, uint32_t val, int len)
{
    NvMockState *s = NV_MOCK(d);
    pcibus_t before[PCI_NUM_REGIONS];

    for (int i = 0; i < PCI_NUM_REGIONS; i++) {
        before[i] = d->io_regions[i].addr;
    }
    trace_nv_mock_cfg_write(addr, len, val);
    if (s->fallen) {
        return;
    }
    pci_default_write_config(d, addr, val, len);
    /* bar-stuck-zero: the address bits of the BAR (both halves of a 64-bit one) stay 0; all-ones for sizing passes */
    for (int b = 0; b < 6; b++) {
        uint32_t reg = PCI_BASE_ADDRESS_0 + b * 4;
        int owner = b;
        if (b > 0 && (s->bar_stuck_zero & (1u << (b - 1))) && d->io_regions[b - 1].size &&
            (d->io_regions[b - 1].type & PCI_BASE_ADDRESS_MEM_TYPE_64)) {
            owner = b - 1;      /* the upper half of a 64-bit BAR */
        }
        if (!(s->bar_stuck_zero & (1u << owner)) || !ranges_overlap(addr, len, reg, 4)) {
            continue;
        }
        if (val != 0xffffffffu && !(len < 4 && val == (1u << (len * 8)) - 1)) {
            uint32_t keep = owner == b ? pci_get_long(d->config + reg) & 0xf : 0;
            pci_set_long(d->config + reg, keep);
            trace_nv_mock_bar_stuck_zero(b);
            pci_default_write_config(d, PCI_COMMAND, pci_get_word(d->config + PCI_COMMAND), 2);
        }
    }

    /* resizable BAR1: a new size in the control register's size field */
    if (s->rebar_pos && ranges_overlap(addr, len, s->rebar_pos + PCI_REBAR_CTRL, 4)) {
        uint32_t ctrl = pci_get_long(d->config + s->rebar_pos + PCI_REBAR_CTRL);
        unsigned idx = (ctrl & PCI_REBAR_CTRL_BAR_SIZE) >> PCI_REBAR_CTRL_BAR_SHIFT;
        uint64_t size = (uint64_t)MiB << idx;
        if (!(s->card->rebar_sizes & (1u << (idx + 4)))) {
            trace_nv_mock_rebar_unsupported(idx);
        } else if (size != s->bar1_size) {
            bar1_set_size(s, size);
        }
    }
    for (int i = 0; i < PCI_NUM_REGIONS; i++) {
        if (d->io_regions[i].size && d->io_regions[i].addr != before[i]) {
            trace_nv_mock_bar_map(i, d->io_regions[i].addr, d->io_regions[i].size);
        }
    }
}

/* ---- display: the boot framebuffer at video memory offset 0 (BAR1 offset 0 in physical mode) ------------------ */
static bool nv_mock_gfx_update(void *opaque)
{
    NvMockState *s = opaque;
    DisplaySurface *ds;
    DirtyBitmapSnapshot *snap;
    uint64_t size = (uint64_t)s->scan_pitch * s->scan_h;
    int y, ys = -1;

    if (!s->scan_w || !s->scan_h || s->scan_off + size > s->vram_size) {
        return true;
    }
    if (s->scan_changed) {
        s->scan_changed = false;
        ds = qemu_create_displaysurface_from(s->scan_w, s->scan_h, PIXMAN_x8r8g8b8, s->scan_pitch,
                                             s->vram_ptr + s->scan_off);
        qemu_console_set_surface(s->con, ds);
        qemu_console_update_full(s->con);
        trace_nv_mock_scanout(s->scan_off, s->scan_w, s->scan_h, s->scan_pitch);
        return true;
    }
    snap = memory_region_snapshot_and_clear_dirty(&s->vram, s->scan_off, size, DIRTY_MEMORY_VGA);
    for (y = 0; y < s->scan_h; y++) {
        bool dirty = memory_region_snapshot_get_dirty(&s->vram, snap, s->scan_off + (uint64_t)s->scan_pitch * y,
                                                      s->scan_pitch);
        if (dirty && ys < 0) {
            ys = y;
        }
        if (!dirty && ys >= 0) {
            qemu_console_update(s->con, 0, ys, s->scan_w, y - ys);
            ys = -1;
        }
    }
    if (ys >= 0) {
        qemu_console_update(s->con, 0, ys, s->scan_w, y - ys);
    }
    g_free(snap);
    return true;
}

static const GraphicHwOps nv_mock_gfx_ops = {
    .gfx_update = nv_mock_gfx_update,
};

/* scanout="OFFSET,WIDTH,HEIGHT,PITCH" at run time (qom-set): what the monitor would show if a driver lit a mode.
 * The mock has no display engine, so a test sets it from outside. */
static void nv_mock_get_scanout(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    NvMockState *s = NV_MOCK(obj);
    g_autofree char *str = g_strdup_printf("0x%" PRIx64 ",%u,%u,%u", s->scan_off, s->scan_w, s->scan_h, s->scan_pitch);
    visit_type_str(v, name, &str, errp);
}

static void nv_mock_set_scanout(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    NvMockState *s = NV_MOCK(obj);
    g_autofree char *str = NULL;
    uint64_t off;
    unsigned w, h, p;
    if (!visit_type_str(v, name, &str, errp)) {
        return;
    }
    if (sscanf(str, "%" SCNi64 ",%u,%u,%u", &off, &w, &h, &p) != 4 || p < w * 4 || !w || !h) {
        error_setg(errp, "nv-mock: scanout is OFFSET,WIDTH,HEIGHT,PITCH");
        return;
    }
    s->scan_off = off; s->scan_w = w; s->scan_h = h; s->scan_pitch = p;
    s->scan_changed = true;
}

/* fallen (qom-set at run time, or at start): the card falls off the bus. BAR1's direct RAM mapping is switched off so
 * every access traps and reads all-ones, the MSI-X table and PBA go with the rest. */
static void nv_mock_set_fallen(Object *obj, bool value, Error **errp)
{
    NvMockState *s = NV_MOCK(obj);
    PCIDevice *d = PCI_DEVICE(obj);
    if (s->fallen == value) {
        return;
    }
    s->fallen = value;
    trace_nv_mock_fallen(value);
    if (!memory_region_size(&s->bar1)) {
        return;     /* not realized yet */
    }
    memory_region_transaction_begin();
    if (s->bar1_lim) {
        memory_region_set_enabled(&s->bar1_ram, !value);
        memory_region_set_address(&s->bar1_io, value ? 0 : s->bar1_lim);
        s->bar1_io_at = value ? 0 : s->bar1_lim;
    }
    if (d->msix_table) {
        memory_region_set_enabled(&d->msix_table_mmio, !value);
        memory_region_set_enabled(&d->msix_pba_mmio, !value);
    }
    memory_region_transaction_commit();
}

static bool nv_mock_get_fallen(Object *obj, Error **errp)
{
    return NV_MOCK(obj)->fallen;
}

/* EDID presets (VESA DMT / CTA-861 timings, as QEMU's generator makes them) and the connector type in the EDID's
 * video input byte (EDID 1.4, byte 0x14 bits 3:0: 1 DVI, 2 HDMI-a, 5 DisplayPort) */
static void edid_build(NvMockState *s)
{
    static const struct { const char *name; uint32_t w, h, hz; } presets[] = {
        { "1080p60", 1920, 1080, 60 }, { "1440p144", 2560, 1440, 144 }, { "4k60", 3840, 2160, 60 },
    };
    for (unsigned i = 0; s->edid_preset && i < ARRAY_SIZE(presets); i++) {
        if (!strcmp(s->edid_preset, presets[i].name)) {
            s->edid_info.prefx = s->edid_info.maxx = presets[i].w;
            s->edid_info.prefy = s->edid_info.maxy = presets[i].h;
            s->edid_info.refresh_rate = presets[i].hz * 1000;
        }
    }
    qemu_edid_generate(s->edid_blob, sizeof(s->edid_blob), &s->edid_info);
    if (s->connector) {
        uint8_t type = !strcmp(s->connector, "hdmi") ? 2 : !strcmp(s->connector, "dp") ? 5 :
                       !strcmp(s->connector, "dvi") ? 1 : 0;
        uint8_t sum = 0;
        s->edid_blob[0x14] = (s->edid_blob[0x14] & 0xf0) | type;
        for (int i = 0; i < 127; i++) {
            sum += s->edid_blob[i];
        }
        s->edid_blob[127] = (uint8_t)(0x100 - sum);
    }
}

/* monitor=none|1080p60|1440p144|4k60 at run time: a monitor unplugged, plugged or changed. Only the device's EDID
 * changes: the mock has no display engine, so nothing a driver reads in BAR0 says so (a real card would raise a
 * hot-plug interrupt through its display engine). */
static void nv_mock_set_monitor(Object *obj, const char *value, Error **errp)
{
    NvMockState *s = NV_MOCK(obj);
    bool before = s->hpd_pin >= 0 ? gpio_level(s, s->hpd_pin) : false;
    if (!strcmp(value, "none")) {
        s->enable_edid = false;
        memset(s->edid_blob, 0, sizeof(s->edid_blob));
    } else {
        g_free(s->edid_preset);
        s->edid_preset = g_strdup(value);
        s->enable_edid = true;
        edid_build(s);
    }
    trace_nv_mock_monitor(value);
    if (memory_region_size(&s->bar1)) {
        hpd_changed(s, before);
    }
}

static char *nv_mock_get_monitor(Object *obj, Error **errp)
{
    NvMockState *s = NV_MOCK(obj);
    return g_strdup(!s->enable_edid ? "none" : s->edid_preset ? s->edid_preset : "default");
}

/* ---- expansion ROM: an EFI GOP driver, as a card's VBIOS carries one --------------------------------------------- */
static void put16(uint8_t *p, uint16_t v) { stw_le_p(p, v); }

static bool rom_build(NvMockState *s, Error **errp)
{
    PCIDevice *d = PCI_DEVICE(s);
    g_autofree uint8_t *efi = NULL, *legacy = NULL;
    gsize efi_len, legacy_len = 0;
    uint64_t img_off = 0x200, info_off, total, rom_size, base = 0;
    uint8_t *rom;
    NvMockGopInfo info = { 0 };

    if (s->gop_file && (!g_file_get_contents(s->gop_file, (gchar **)&efi, &efi_len, NULL) || efi_len < 0x100 ||
        efi[0] != 'M' || efi[1] != 'Z')) {
        error_setg(errp, "nv-mock: gop=%s is not a readable EFI image", s->gop_file);
        return false;
    }
    /* vbios=: a legacy (code type 0) image first, as on a real card, ending in its own PCIR with "not last" */
    if (s->vbios_file) {
        if (!g_file_get_contents(s->vbios_file, (gchar **)&legacy, &legacy_len, NULL) || legacy_len < 512 ||
            legacy[0] != 0x55 || legacy[1] != 0xaa || legacy_len % 512) {
            error_setg(errp, "nv-mock: vbios=%s is not a ROM image (55 AA, a multiple of 512 bytes)", s->vbios_file);
            return false;
        }
        base = legacy_len;
    }
    if (!s->gop_file) {
        efi_len = 0;
    }
    info_off = QEMU_ALIGN_UP(img_off + efi_len, 16);
    total = s->gop_file ? QEMU_ALIGN_UP(info_off + sizeof(info), 512) : 0;
    rom_size = MAX(pow2ceil(base + total), 128 * KiB);     /* the real cards' expansion ROM is 128 KiB */

    if (!memory_region_init_rom(&s->rom, OBJECT(s), "nv-mock.rom", rom_size, errp)) {
        return false;
    }
    rom = memory_region_get_ram_ptr(&s->rom);
    memset(rom, 0xff, rom_size);
    if (legacy) {
        memcpy(rom, legacy, legacy_len);
        if (!s->gop_file && legacy_len == (uint64_t)lduw_le_p(legacy + lduw_le_p(legacy + 0x18) + 0x10) * 512) {
            /* a single image and nothing follows: it is the last one (PCIR indicator bit 7). A full card ROM
             * (several images and trailing data) is served exactly as it is */
            uint16_t pcir = lduw_le_p(rom + 0x18);
            if (pcir + 0x16 < legacy_len && !memcmp(rom + pcir, "PCIR", 4)) {
                rom[pcir + 0x15] |= 0x80;
            }
        }
    }
    if (!s->gop_file) {
        /* rombar=0: the ROM stays readable through BAR0's PROM window only (the firmware does not see it) */
        if (d->rom_bar) {
            pci_register_bar(d, PCI_ROM_SLOT, 0, &s->rom);
        }
        trace_nv_mock_rom(s->vbios_file, legacy_len, rom_size);
        return true;
    }
    rom += base;
    memset(rom, 0, total);
    /* EFI PCI expansion ROM header (UEFI spec 2.10, 14.4.2) */
    put16(rom + 0x00, 0xaa55);
    put16(rom + 0x02, total / 512);         /* InitializationSize */
    stl_le_p(rom + 0x04, 0x0ef1);           /* EfiSignature */
    put16(rom + 0x08, 11);                  /* EfiSubsystem: boot service driver */
    put16(rom + 0x0a, 0x8664);              /* EfiMachineType: x64 */
    put16(rom + 0x0c, 0);                   /* CompressionType: none */
    put16(rom + 0x16, img_off);             /* EfiImageHeaderOffset */
    put16(rom + 0x18, 0x1c);                /* PcirOffset */
    /* PCI data structure, revision 3 (PCI Firmware Spec 3.0) */
    memcpy(rom + 0x1c, "PCIR", 4);
    put16(rom + 0x20, NV_VENDOR_ID);
    put16(rom + 0x22, s->device_id);
    put16(rom + 0x26, 0x1c);                /* Length */
    rom[0x28] = 3;                          /* Revision */
    rom[0x29] = 0x00; rom[0x2a] = 0x00; rom[0x2b] = 0x03;  /* class 030000 */
    put16(rom + 0x2c, total / 512);         /* ImageLength */
    rom[0x30] = 3;                          /* CodeType: EFI */
    rom[0x31] = 0x80;                       /* Indicator: last image */
    memcpy(rom + img_off, efi, efi_len);

    memcpy(info.magic, GOP_MAGIC, 8);
    info.version = 1;
    info.width = s->scan_w;
    info.height = s->scan_h;
    info.pitch = s->scan_pitch;
    info.fb_bar = 1;
    info.fb_offset = 0;
    info.edid_len = s->enable_edid ? sizeof(s->edid_blob) : 0;
    memcpy(info.edid, s->edid_blob, sizeof(info.edid));
    memcpy(rom + info_off, &info, sizeof(info));

    pci_register_bar(d, PCI_ROM_SLOT, 0, &s->rom);
    trace_nv_mock_rom(s->gop_file, efi_len, rom_size);
    return true;
}

/* ---- realize ---------------------------------------------------------------------------------------------------- */
static const NvMockCard *card_by_name(const char *name)
{
    for (unsigned i = 0; i < ARRAY_SIZE(nv_mock_cards); i++) {
        if (!strcmp(nv_mock_cards[i].name, name)) {
            return &nv_mock_cards[i];
        }
    }
    return NULL;
}

static bool check_pow2(const char *what, uint64_t v, uint64_t min, Error **errp)
{
    if (!is_power_of_2(v) || v < min) {
        error_setg(errp, "nv-mock: %s must be a power of 2 of at least %" PRIu64 " bytes", what, min);
        return false;
    }
    return true;
}

static void nv_mock_realize(PCIDevice *d, Error **errp)
{
    NvMockState *s = NV_MOCK(d);
    Object *obj = OBJECT(d);
    const NvMockCard *c;
    uint8_t *cfg = d->config;
    uint16_t pos;

    c = s->card = card_by_name(s->card_name ? s->card_name : "tu116");
    if (!c) {
        error_setg(errp, "nv-mock: card=%s unknown (tu116, ga102, ga104, ga106, ad102, ad104, ad106, ad107, gb206, "
                   "gb203)", s->card_name);
        return;
    }
    /* a property left at 0 takes the card's value */
    s->device_id = s->device_id ? s->device_id : c->device_id;
    s->subsys_vendor = s->subsys_vendor ? s->subsys_vendor : c->subsys_vendor;
    s->subsys_id = s->subsys_id ? s->subsys_id : c->subsys_id;
    s->revision = s->revision ? s->revision : c->revision;
    s->bar0_size = s->bar0_size ? s->bar0_size : c->bar0_size;
    s->bar1_size = s->bar1_size ? s->bar1_size : c->bar1_size;
    s->bar3_size = s->bar3_size ? s->bar3_size : c->bar3_size;
    s->vram_size = s->vram_size ? s->vram_size : c->vram_size;
    s->bar1_size_reset = s->bar1_size;
    if (!check_pow2("bar0-size", s->bar0_size, 1 * MiB, errp) ||
        !check_pow2("bar1-size", s->bar1_size, 64 * MiB, errp) ||
        !check_pow2("bar3-size", s->bar3_size, 1 * MiB, errp)) {
        return;
    }
    if (s->vram_size < 64 * MiB || s->vram_size & (64 * KiB - 1)) {
        error_setg(errp, "nv-mock: vram-size must be at least 64 MiB, in 64 KiB units");
        return;
    }
    if (s->bar1_drop_from && s->bar1_drop_from >= s->bar1_size) {
        warn_report("nv-mock: bar1-drop-from 0x%" PRIx64 " is beyond BAR1 (0x%" PRIx64 ") at start",
                    s->bar1_drop_from, s->bar1_size);
    }

    /* the register file: this family's registers, then regs= */
    s->nregs = 0;
    s->window_reg = -1;
    for (unsigned i = 0; i < ARRAY_SIZE(nv_mock_regs); i++) {
        if (nv_mock_regs[i].fam_mask & (1 << c->family) && nv_mock_regs[i].off < s->bar0_size) {
            s->reg[s->nregs++] = nv_mock_regs[i];
        }
    }
    qsort(s->reg, s->nregs, sizeof(s->reg[0]), reg_cmp);
    if (s->regs_file) {
        g_autofree char *text = NULL;
        if (!g_file_get_contents(s->regs_file, &text, NULL, NULL)) {
            error_setg(errp, "nv-mock: regs-file=%s cannot be read", s->regs_file);
            return;
        }
        g_strdelimit(text, "\n\r\t ", ',');
        if (!regs_parse(s, text, errp)) {
            return;
        }
    }
    if (s->regs_spec && !regs_parse(s, s->regs_spec, errp)) {
        return;
    }
    s->array = g_hash_table_new(NULL, NULL);
    for (unsigned i = 0; i < s->nregs; i++) {
        if (s->reg[i].kind == R_WINDOW) {
            s->window_reg = i;
        }
    }
    regs_reset(s);

    /* config space: IDs and class as the real card's */
    pci_set_word(cfg + PCI_DEVICE_ID, s->device_id);
    pci_set_word(cfg + PCI_SUBSYSTEM_VENDOR_ID, s->subsys_vendor);
    pci_set_word(cfg + PCI_SUBSYSTEM_ID, s->subsys_id);
    pci_set_byte(cfg + PCI_REVISION_ID, s->revision);
    pci_set_byte(cfg + PCI_INTERRUPT_PIN, 1);

    /* video memory: sparse RAM, so a 24 GiB card costs only the pages touched */
    if (!memory_region_init_ram_flags_nomigrate(&s->vram, obj, "nv-mock.vram", s->vram_size, RAM_NORESERVE, errp)) {
        return;
    }
    s->vram_ptr = memory_region_get_ram_ptr(&s->vram);
    memory_region_set_log(&s->vram, true, DIRTY_MEMORY_VGA);

    /* BAR0: registers, PRAMIN, MSI-X table and PBA */
    memory_region_init(&s->bar0, obj, "nv-mock.bar0", s->bar0_size);
    memory_region_init_io(&s->regs, obj, &nv_mock_bar0_ops, s, "nv-mock.regs", s->bar0_size);
    memory_region_add_subregion_overlap(&s->bar0, 0, &s->regs, -1);
    pci_register_bar(d, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->bar0);

    /* BAR1: video memory (64-bit, prefetchable) */
    s->bar1_lim = s->bar1_trace ? 0 : MIN(s->vram_size, s->bar1_drop_from ? s->bar1_drop_from : UINT64_MAX);
    memory_region_init(&s->bar1, obj, "nv-mock.bar1", s->bar1_size);
    if (s->bar1_lim) {
        memory_region_init_alias(&s->bar1_ram, obj, "nv-mock.bar1-vram", &s->vram, 0, s->bar1_lim);
        memory_region_add_subregion(&s->bar1, 0, &s->bar1_ram);
    }
    /* the traced part: everything from bar1_lim up to the largest BAR1 the capability allows */
    memory_region_init_io(&s->bar1_io, obj, &nv_mock_bar1_ops, s, "nv-mock.bar1-io", 64 * GiB);
    memory_region_add_subregion_overlap(&s->bar1, s->bar1_lim, &s->bar1_io, 1);
    s->bar1_io_at = s->bar1_lim;
    pci_register_bar(d, 1, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64 |
                     PCI_BASE_ADDRESS_MEM_PREFETCH, &s->bar1);

    /* BAR3 (config 0x1c, 64-bit, prefetchable) */
    s->bar3_mem = g_malloc0(s->bar3_size);
    memory_region_init_io(&s->bar3, obj, &nv_mock_bar3_ops, s, "nv-mock.bar3", s->bar3_size);
    pci_register_bar(d, 3, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64 |
                     PCI_BASE_ADDRESS_MEM_PREFETCH, &s->bar3);

    /* BAR5: 128 bytes of I/O */
    memory_region_init_io(&s->bar5, obj, &nv_mock_bar5_ops, s, "nv-mock.io", 128);
    pci_register_bar(d, 5, PCI_BASE_ADDRESS_SPACE_IO, &s->bar5);

    /* capabilities at the real card's offsets */
    if (pci_pm_init(d, c->pm_pos, errp) < 0) {
        return;
    }
    if (msi_init(d, c->msi_pos, c->msi_vectors, true, c->msi_maskable, errp) < 0) {
        return;
    }
    if (pcie_cap_init(d, c->pcie_pos, PCI_EXP_TYPE_LEG_END, 0, errp) < 0) {
        return;
    }
    if (c->family != FAM_MAXWELL) {
        pcie_cap_flr_init(d);       /* (Maxwell: no Function Level Reset) */
    }
    if (c->devcap) {
        pci_set_long(cfg + c->pcie_pos + PCI_EXP_DEVCAP, c->devcap);
        pci_set_long(cfg + c->pcie_pos + PCI_EXP_DEVCAP2, c->devcap2);
        pci_set_long(cfg + c->pcie_pos + PCI_EXP_LNKCAP, c->lnkcap);
    }
    /* (a BAR0 too small to hold the table: no MSI-X capability) */
    if (c->msix_pos && NV_MSIX_PBA + 0x1000 <= s->bar0_size &&
        msix_init(d, c->msix_vectors, &s->bar0, 0, NV_MSIX_TABLE, &s->bar0, 0, NV_MSIX_PBA, c->msix_pos, errp) < 0) {
        return;
    }
    if (c->family == FAM_TURING || c->family == FAM_MAXWELL) {
        /* gm107 dev_nv_xve.h: VC 0x100 (NV_XVE_VCCAP_HDR), AER 0x420 (NV_XVE_AER_UNCORR_ERR 0x424) */
        pcie_add_capability(d, PCI_EXT_CAP_ID_VC, 1, 0x100, 0x20);
        if (pcie_aer_init(d, PCI_ERR_VER, 0x420, PCI_ERR_SIZEOF, errp) < 0) {
            return;
        }
        goto ext_done;
    }
    /* the RTX 5060 Ti's: secondary PCIe 0x100, LTR 0x12c, resizable BAR 0x134, AER 0x1b8, serial number 0x2f4 */
    pcie_add_capability(d, PCI_EXT_CAP_ID_SECPCI, 1, 0x100, 0x2c);
    pcie_add_capability(d, PCI_EXT_CAP_ID_LTR, 1, 0x12c, 8);
    pci_set_long(cfg + 0x12c + 4, 0x08460846);     /* max snoop / no-snoop latency 71680 ns, as the real card */
    if (c->rebar_sizes) {
        int idx = ctz64(s->bar1_size) - 20;
        if (!(c->rebar_sizes & (1u << (idx + 4)))) {
            error_setg(errp, "nv-mock: bar1-size 0x%" PRIx64 " is not a size this card's BAR1 can take",
                       s->bar1_size);
            return;
        }
        pos = s->rebar_pos = 0x134;
        pcie_add_capability(d, PCI_EXT_CAP_ID_REBAR, 1, pos, 0xc);
        pci_set_long(cfg + pos + PCI_REBAR_CAP, c->rebar_sizes);
        pci_set_long(cfg + pos + PCI_REBAR_CTRL, 1 | 1 << PCI_REBAR_CTRL_NBAR_SHIFT | idx << PCI_REBAR_CTRL_BAR_SHIFT);
        pci_set_long(d->wmask + pos + PCI_REBAR_CTRL, PCI_REBAR_CTRL_BAR_SIZE);
    }
    if (pcie_aer_init(d, PCI_ERR_VER, 0x1b8, PCI_ERR_SIZEOF, errp) < 0) {
        return;
    }
    pcie_dev_ser_num_init(d, 0x2f4, 0x4e564d4f434b0001ULL);    /* "NVMOCK" 1: not a real card's */
ext_done:

    /* display and EDID (a preset sets the boot mode too) */
    if (s->edid_preset) {
        edid_build(s);
    }
    s->scan_w = s->edid_info.prefx ? s->edid_info.prefx : 1920;
    s->scan_h = s->edid_info.prefy ? s->edid_info.prefy : 1080;
    s->scan_pitch = s->scan_w * 4;
    s->scan_off = 0;
    s->scan_changed = true;
    s->edid_info.prefx = s->scan_w;
    s->edid_info.prefy = s->scan_h;
    if (!s->edid_info.name) {
        s->edid_info.name = "NV-MOCK";
    }
    edid_build(s);
    if (!s->enable_edid) {
        memset(s->edid_blob, 0, sizeof(s->edid_blob));
    }
    s->con = qemu_graphic_console_create(DEVICE(d), 0, &nv_mock_gfx_ops, s);

    if ((s->gop_file || s->vbios_file) && !rom_build(s, errp)) {
        return;
    }
    if (s->fallen) {
        s->fallen = false;
        nv_mock_set_fallen(obj, true, NULL);
    }
    if (c->family == FAM_MAXWELL) {
        s->vblank_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vblank_tick, s);
        timer_mod(s->vblank_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + NANOSECONDS_PER_SECOND / 60);
    }
    trace_nv_mock_realize(c->name, s->device_id, s->bar0_size, s->bar1_size, s->bar3_size, s->vram_size,
                          s->bar1_drop_from, s->nregs);
}

static void nv_mock_exit(PCIDevice *d)
{
    NvMockState *s = NV_MOCK(d);
    qemu_graphic_console_close(s->con);
    if (d->msix_table) {
        msix_uninit(d, &s->bar0, &s->bar0);
    }
    msi_uninit(d);
    pcie_aer_exit(d);
    g_free(s->bar3_mem);
    if (s->array) {
        g_hash_table_destroy(s->array);
    }
    if (s->vblank_timer) {
        timer_free(s->vblank_timer);
    }
}

static void nv_mock_reset(DeviceState *dev)
{
    NvMockState *s = NV_MOCK(dev);
    PCIDevice *d = PCI_DEVICE(dev);
    if (s->rebar_pos && s->bar1_size != s->bar1_size_reset) {
        /* the resizable BAR control register is reset with the function (PCIe base spec, Resizable BAR) */
        uint32_t ctrl = pci_get_long(d->config + s->rebar_pos + PCI_REBAR_CTRL) & ~PCI_REBAR_CTRL_BAR_SIZE;
        pci_set_long(d->config + s->rebar_pos + PCI_REBAR_CTRL,
                     ctrl | (ctz64(s->bar1_size_reset) - 20) << PCI_REBAR_CTRL_BAR_SHIFT);
        bar1_set_size(s, s->bar1_size_reset);
    }
    regs_reset(s);
    if (d->msix_table) {
        msix_reset(d);
    }
    trace_nv_mock_reset();
}

/* video memory is a sparse RAM of up to tens of GiB: not migrated */
static const VMStateDescription vmstate_nv_mock = {
    .name = "nv-mock",
    .unmigratable = 1,
};

static void nv_mock_instance_init(Object *obj)
{
    PCI_DEVICE(obj)->cap_present |= QEMU_PCI_CAP_EXPRESS;
    object_property_add(obj, "scanout", "str", nv_mock_get_scanout, nv_mock_set_scanout, NULL, NULL);
    object_property_add_bool(obj, "fallen", nv_mock_get_fallen, nv_mock_set_fallen);
    object_property_add_str(obj, "monitor", nv_mock_get_monitor, nv_mock_set_monitor);
}

static const Property nv_mock_properties[] = {
    DEFINE_PROP_STRING("card", NvMockState, card_name),
    DEFINE_PROP_UINT32("device-id", NvMockState, device_id, 0),
    DEFINE_PROP_UINT32("subsystem-vendor-id", NvMockState, subsys_vendor, 0),
    DEFINE_PROP_UINT32("subsystem-id", NvMockState, subsys_id, 0),
    DEFINE_PROP_UINT32("revision", NvMockState, revision, 0),
    DEFINE_PROP_SIZE("bar0-size", NvMockState, bar0_size, 0),
    DEFINE_PROP_SIZE("bar1-size", NvMockState, bar1_size, 0),
    DEFINE_PROP_SIZE("bar3-size", NvMockState, bar3_size, 0),
    DEFINE_PROP_SIZE("vram-size", NvMockState, vram_size, 0),
    DEFINE_PROP_SIZE("bar1-drop-from", NvMockState, bar1_drop_from, 0),
    DEFINE_PROP_BOOL("bar1-trace", NvMockState, bar1_trace, false),
    DEFINE_PROP_UINT32("unmodelled-value", NvMockState, unimpl_value, NV_PRI_DECODE),
    DEFINE_PROP_UINT32("bar0-read-delay-us", NvMockState, read_delay_us, 0),
    DEFINE_PROP_UINT32("bar-stuck-zero", NvMockState, bar_stuck_zero, 0),
    DEFINE_PROP_UINT32("gpio-in", NvMockState, gpio_in, 0xffffffff),
    DEFINE_PROP_INT32("hpd-pin", NvMockState, hpd_pin, -1),
    DEFINE_PROP_BOOL("hpd-active-low", NvMockState, hpd_active_low, true),
    DEFINE_PROP_INT32("ddc-port", NvMockState, ddc_port, -1),
    DEFINE_PROP_BOOL("posted", NvMockState, posted, true),
    DEFINE_PROP_STRING("edid-preset", NvMockState, edid_preset),
    DEFINE_PROP_STRING("connector", NvMockState, connector),
    DEFINE_PROP_STRING("gop", NvMockState, gop_file),
    DEFINE_PROP_STRING("vbios", NvMockState, vbios_file),
    DEFINE_PROP_STRING("regs", NvMockState, regs_spec),
    DEFINE_PROP_STRING("regs-file", NvMockState, regs_file),
    DEFINE_PROP_BOOL("edid", NvMockState, enable_edid, true),
    DEFINE_EDID_PROPERTIES(NvMockState, edid_info),
};

static void nv_mock_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->vendor_id = NV_VENDOR_ID;
    k->device_id = 0x2188;
    k->class_id = PCI_CLASS_DISPLAY_VGA;
    k->realize = nv_mock_realize;
    k->exit = nv_mock_exit;
    k->config_read = nv_mock_config_read;
    k->config_write = nv_mock_config_write;
    device_class_set_legacy_reset(dc, nv_mock_reset);
    dc->desc = "mock NVIDIA GPU (PCI function, ID and BAR registers only; no GPU)";
    dc->hotpluggable = false;
    dc->vmsd = &vmstate_nv_mock;
    device_class_set_props(dc, nv_mock_properties);
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
}

static const TypeInfo nv_mock_info = {
    .name = TYPE_NV_MOCK,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(NvMockState),
    .instance_init = nv_mock_instance_init,
    .class_init = nv_mock_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { },
    },
};

static void nv_mock_register_types(void)
{
    type_register_static(&nv_mock_info);
}

type_init(nv_mock_register_types)
