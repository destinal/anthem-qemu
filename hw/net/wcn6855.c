/*
 * Qualcomm WCN6855 (17cb:1103, "QCNFA765") and QCA6390 (17cb:1101) Wi-Fi 6/6E, modelled at the level their drivers
 * talk to them.
 *
 * Not a radio and not Qualcomm's firmware: the firmware runs on the card's own Hexagon DSP and cannot run here, so
 * this device answers as the firmware does at the host interface: PCIe registers behind a window, MHI with the
 * BHI/BHIe firmware download, QRTR and QMI (the "wlfw" service) over MHI's IPCR channels, copy engines carrying HTC,
 * WMI and HTT, and the data path rings (TCL, WBM, REO, RXDMA refill). The firmware image is taken and checked, never
 * run. What the drivers expect was read from Linux's ath11k, mhi and qrtr, and OpenBSD's qwx(4); no code was taken
 * from them. The access points are the simulated ones the other Wi-Fi models use (anx_wifi_ap.c).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/bswap.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "hw/pci/pcie.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "net/net.h"
#include "qom/object.h"
#include "anx_wifi_ap.h"
#include "wcn6855.h"


/* ------------------------------------------------------------------ registers */

#define BAR0_SIZE               (2 * MiB)
#define WINDOW_MASK             0x7ffff
#define REG_WINDOW              0x310c
#define   WINDOW_ENABLE         0x40000000
#define REG_HW_VERSION          0x224
#define REG_SOC_GLOBAL_RESET    0x3008
#define SOC_HW_SUB_VER          0x1910010
#define SHADOW_BASE             0x8fc

/* MHI: control registers at the start of the BAR, the boot (BHI, BHIe) registers where BHIOFF and BHIEOFF say */
#define MHIREGLEN       0x00
#define MHIVER          0x08
#define MHICFG          0x10
#define CHDBOFF         0x18
#define ERDBOFF         0x20
#define BHIOFF          0x28
#define BHIEOFF         0x2c
#define MHICTRL         0x38
#define   MHICTRL_RESET 0x2
#define MHISTATUS       0x48
#define   MHISTATUS_READY 0x1
#define   MHISTATUS_SYSERR 0x4
#define CCABAP          0x58
#define ECABAP          0x60
#define CRCBAP          0x68
#define CRDB            0x70

#define BHI             0x200
#define BHI_IMGADDR     (BHI + 0x08)
#define BHI_IMGSIZE     (BHI + 0x10)
#define BHI_IMGTXDB     (BHI + 0x18)
#define BHI_INTVEC      (BHI + 0x20)
#define BHI_EXECENV     (BHI + 0x28)
#define BHI_STATUS      (BHI + 0x2c)
#define   BHI_STATUS_SUCCESS (2u << 30)
#define   BHI_STATUS_ERROR   (3u << 30)
#define BHI_ERRCODE     (BHI + 0x30)
#define BHI_SERIALNU    (BHI + 0x40)
#define BHIE            0x324
#define BHIE_TXVECADDR  (BHIE + 0x2c)
#define BHIE_TXVECSIZE  (BHIE + 0x34)
#define BHIE_TXVECDB    (BHIE + 0x3c)
#define BHIE_TXVECSTATUS (BHIE + 0x44)
#define BHIE_RXVECDB    (BHIE + 0x70)
#define BHIE_RXVECSTATUS (BHIE + 0x78)
#define   VEC_DONE      (2u << 30)
#define   VEC_ERROR     (3u << 30)
#define   VEC_SEQ       0x3fffffff
#define CHDB            0x1000          /* 8 bytes per channel */
#define ERDB            0x1400          /* 8 bytes per event ring */

enum { EE_PBL = 0, EE_SBL = 1, EE_AMSS = 2, EE_RDDM = 3 };
enum { MHI_RESET = 0, MHI_READY = 1, MHI_M0 = 2, MHI_M3 = 5, MHI_SYS_ERR = 0xff };

#define PKT_STATE_EVENT 0x20
#define PKT_CMD_DONE    0x21
#define PKT_TX_EVENT    0x22
#define PKT_EE_EVENT    0x40
#define CMD_RESET_CHAN  16
#define CMD_STOP_CHAN   17
#define CMD_START_CHAN  18
#define CC_SUCCESS      1
#define CC_EOT          2

#define CHAN_IPCR_UL    20
#define CHAN_IPCR_DL    21


typedef struct MhiEvent {
    uint32_t er;
    uint64_t ptr;
    uint32_t d0, d1;
} MhiEvent;

static uint64_t soc_key(uint32_t addr)
{
    return addr | 0x100000000ull;
}

uint32_t wcn_soc_get(WcnState *s, uint32_t addr)
{
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->soc, GSIZE_TO_POINTER(soc_key(addr))));
}

static void soc_set(WcnState *s, uint32_t addr, uint32_t val)
{
    g_hash_table_insert(s->soc, GSIZE_TO_POINTER(soc_key(addr)), GUINT_TO_POINTER(val));
}

static const char *const ring_names[] = {
    "REO2SW", "REO2TCL", "SW2REO", "REO_CMD", "REO_STATUS", "SW2TCL", "TCL_CMD", "TCL_STATUS",
    "CE_SRC", "CE_DST", "CE_STATUS", "WBM_IDLE", "SW2WBM", "WBM2SW",
};

const char *wcn_ring_name(RingType t)
{
    return ring_names[t];
}

#define LOW_REG (1ull << 32)            /* in a trace key: a register of the BAR itself, not on the chip behind the window */

/* what a register is called, for the trace: KEY as in wcn_tr_more() */
void wcn_reg_label(WcnState *s, uint64_t key, char *out, size_t n)
{
    static const struct {
        uint32_t a;
        const char *n;
    } low[] = {
        { MHIREGLEN, "MHIREGLEN" }, { MHIVER, "MHIVER" }, { MHICFG, "MHICFG" }, { CHDBOFF, "CHDBOFF" },
        { ERDBOFF, "ERDBOFF" }, { BHIOFF, "BHIOFF" }, { BHIEOFF, "BHIEOFF" }, { MHICTRL, "MHICTRL" },
        { MHISTATUS, "MHISTATUS" }, { CCABAP, "CCABAP" }, { ECABAP, "ECABAP" }, { CRCBAP, "CRCBAP" }, { CRDB, "CRDB" },
        { 0x80, "MHICTRLBASE" }, { 0x88, "MHICTRLLIMIT" }, { 0x98, "MHIDATABASE" }, { 0xa0, "MHIDATALIMIT" },
        { BHI_IMGADDR, "BHI_IMGADDR" }, { BHI_IMGSIZE, "BHI_IMGSIZE" }, { BHI_IMGTXDB, "BHI_IMGTXDB" },
        { BHI_INTVEC, "BHI_INTVEC" }, { BHI_EXECENV, "BHI_EXECENV" }, { BHI_STATUS, "BHI_STATUS" },
        { BHI_ERRCODE, "BHI_ERRCODE" }, { BHI_SERIALNU, "BHI_SERIALNU" }, { BHIE_TXVECADDR, "BHIE_TXVECADDR" },
        { BHIE_TXVECSIZE, "BHIE_TXVECSIZE" }, { BHIE_TXVECDB, "BHIE_TXVECDB" }, { BHIE_TXVECSTATUS, "BHIE_TXVECSTATUS" },
        { BHIE + 0x60, "BHIE_RXVECADDR" }, { BHIE + 0x68, "BHIE_RXVECSIZE" }, { BHIE_RXVECDB, "BHIE_RXVECDB" },
        { BHIE_RXVECSTATUS, "BHIE_RXVECSTATUS" }, { REG_HW_VERSION, "SOC_HW_VERSION" }, { REG_WINDOW, "WINDOW" },
        { REG_SOC_GLOBAL_RESET, "SOC_GLOBAL_RESET" }, { 0x3004, "SOC_WAKE" }, { 0x4040, "SCRATCH_0" },
    }, soc[] = {
        { SOC_HW_SUB_VER, "SOC_HW_SUB_VER" }, { 0x1f80504, "WLAON_WARM_SW_ENTRY" }, { 0x1f8060c, "WLAON_SOC_RESET_CAUSE" },
        { 0x1f80500, "Q6_COOKIE" }, { 0x1e081b0, "PARF_LTSSM" }, { 0x1e08228, "PCIE_INT_ALL_CLEAR" },
        { 0x1e0c0ac, "QSERDES_SYSCLK_EN_SEL" }, { 0x1e0c628, "PCS_OSC_DTCT_CONFIG1" }, { 0x1e0c62c, "PCS_OSC_DTCT_CONFIG2" },
        { 0x1e0c634, "PCS_OSC_DTCT_CONFIG4" }, { 0x1f8031c, "WLAON_QFPROM_PWR_CTRL" },
    };
    uint32_t a = key;

    *out = 0;
    if (key >> 60 == TR_IRQ >> 60 || key >> 60 == TR_REFILL >> 60) {
        return;
    }
    if (key & LOW_REG) {
        for (int i = 0; i < ARRAY_SIZE(low); i++) {
            if (a == low[i].a || (a == low[i].a + 4 && low[i].n[strlen(low[i].n) - 1] == 'P')) {
                snprintf(out, n, "%s%s", low[i].n, a == low[i].a ? "" : "+4");
                return;
            }
        }
        if (a >= CHDB && a < CHDB + NUM_CHANNELS * 8) {
            snprintf(out, n, "channel %u doorbell%s", (a - CHDB) / 8, a & 4 ? "+4" : "");
        } else if (a >= ERDB && a < ERDB + NUM_EVENT_RINGS * 8) {
            snprintf(out, n, "event ring %u doorbell%s", (a - ERDB) / 8, a & 4 ? "+4" : "");
        }
        return;
    }
    for (int i = 0; i < ARRAY_SIZE(soc); i++) {
        if (a == soc[i].a) {
            snprintf(out, n, "%s", soc[i].n);
            return;
        }
    }
    for (int i = 0; i < s->num_rings; i++) {
        Ring *r = &s->rings[i];

        if (a == r->r2 || a == r->r2 + 4) {
            snprintf(out, n, "%s%d.%s", ring_names[r->type], r->num, a == r->r2 ? "hp" : "tp");
            return;
        }
        if (a >= r->r0 && a < r->r0 + 0x58) {
            snprintf(out, n, "%s%d+0x%02x", ring_names[r->type], r->num, a - r->r0);
            return;
        }
    }
}

static void trace_reg(WcnState *s, bool write, bool low, uint32_t addr, uint32_t val, const char *how)
{
    uint64_t key = (write ? TR_REG_W : TR_REG_R) | (low ? LOW_REG : 0) | addr;
    char l[48];

    if (wcn_tr_more(s, key)) {
        wcn_reg_label(s, key, l, sizeof(l));
        wcn_tr_line(s, "reg %c %s 0x%08x = 0x%08x%s%s%s", write ? 'w' : 'r', low ? "bar" : "soc", addr, val, *l ? " " : "", l,
                    how);
    }
}

/* ------------------------------------------------------------------ interrupts */

static void msi_raise(WcnState *s, uint32_t vec)
{
    PCIDevice *d = PCI_DEVICE(s);

    if (!msi_enabled(d) || s->no_msi) {
        return;
    }
    vec &= msi_nr_vectors_allocated(d) - 1;
    if (wcn_tr_more(s, TR_IRQ | vec)) {
        wcn_tr_line(s, "irq < vector %u", vec);
    }
    msi_notify(d, vec);
}

void wcn_ring_irq(WcnState *s, bool msi, uint64_t addr, uint32_t data)
{
    PCIDevice *d = PCI_DEVICE(s);

    if (!msi || !msi_enabled(d) || s->no_msi) {
        return;
    }
    if (!s->said_msi && msi_nr_vectors_allocated(d) == 1) {
        MSIMessage m = msi_get_message(d, 0);

        if (m.address != addr || m.data != data) {
            s->said_msi = true;
            qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: a ring's interrupt goes to 0x%" PRIx64 " <- 0x%x, and the function's "
                          "message is 0x%" PRIx64 " <- 0x%x\n", addr, data, m.address, m.data);
        }
    }
    if (wcn_tr_more(s, TR_IRQ | 1ull << 32 | data)) {
        wcn_tr_line(s, "irq < ring message 0x%" PRIx64 " = 0x%x", addr, data);
    }
    msi_send_message(d, (MSIMessage) { .address = addr, .data = data });
}

/* ------------------------------------------------------------------ MHI */

static uint64_t low64(WcnState *s, uint32_t reg)
{
    return s->low[reg / 4] | (uint64_t)s->low[reg / 4 + 1] << 32;
}

uint32_t wcn_dma_le32(WcnState *s, uint64_t addr)
{
    uint32_t v = 0;

    pci_dma_read(PCI_DEVICE(s), addr, &v, 4);
    return le32_to_cpu(v);
}

uint64_t wcn_dma_le64(WcnState *s, uint64_t addr)
{
    uint64_t v = 0;

    pci_dma_read(PCI_DEVICE(s), addr, &v, 8);
    return le64_to_cpu(v);
}

void wcn_dma_set32(WcnState *s, uint64_t addr, uint32_t v)
{
    v = cpu_to_le32(v);
    pci_dma_write(PCI_DEVICE(s), addr, &v, 4);
}

/* host contexts (44 bytes each): three words, then ring base, length, read and write pointers (64 bits each) */
#define CTX_SIZE        44
#define CTX_MSIVEC      8               /* event rings; the event ring's number for channels */
#define CTX_BASE        12
#define CTX_LEN         20
#define CTX_RP          28

static const char *event_name(uint32_t type)
{
    return type == PKT_STATE_EVENT ? "state" : type == PKT_CMD_DONE ? "command done" : type == PKT_TX_EVENT ? "transfer" :
           type == PKT_EE_EVENT ? "execution environment" : "?";
}

static void mhi_flush_events(WcnState *s)
{
    uint32_t irqs = 0;
    MhiEvent *e;

    while ((e = g_queue_peek_head(&s->events))) {
        uint64_t ctx = low64(s, ECABAP) + e->er * CTX_SIZE;
        uint64_t base = wcn_dma_le64(s, ctx + CTX_BASE), len = wcn_dma_le64(s, ctx + CTX_LEN);
        uint8_t el[16];

        if (!low64(s, ECABAP) || !base || !len) {
            break;
        }
        if (!s->er_init[e->er]) {
            s->er_rp[e->er] = base;
            s->er_init[e->er] = true;
        }
        if (s->er_rp[e->er] == s->er_wp[e->er]) {
            break;                      /* full: the host rings the doorbell when it has read some */
        }
        stq_le_p(el, e->ptr);
        stl_le_p(el + 8, e->d0);
        stl_le_p(el + 12, e->d1);
        pci_dma_write(PCI_DEVICE(s), s->er_rp[e->er], el, 16);
        TR(s, "mhi < event ring %u at 0x%" PRIx64 ": %016" PRIx64 " %08x %08x %s", e->er, s->er_rp[e->er], e->ptr, e->d0, e->d1,
           event_name((e->d1 >> 16) & 0xff));
        s->er_rp[e->er] += 16;
        if (s->er_rp[e->er] >= base + len) {
            s->er_rp[e->er] = base;
        }
        stq_le_p(el, s->er_rp[e->er]);
        pci_dma_write(PCI_DEVICE(s), ctx + CTX_RP, el, 8);
        irqs |= 1u << (wcn_dma_le32(s, ctx + CTX_MSIVEC) & 31);
        g_free(g_queue_pop_head(&s->events));
    }
    for (int v = 0; v < 32; v++) {
        if (irqs & (1u << v)) {
            msi_raise(s, v);
        }
    }
}

static void mhi_event(WcnState *s, uint32_t er, uint64_t ptr, uint32_t d0, uint32_t type, uint32_t chid)
{
    MhiEvent *e = g_new0(MhiEvent, 1);

    e->er = MIN(er, NUM_EVENT_RINGS - 1);
    e->ptr = ptr;
    e->d0 = d0;
    e->d1 = chid << 24 | type << 16;
    g_queue_push_tail(&s->events, e);
    mhi_flush_events(s);
}

static void mhi_set_state(WcnState *s, uint32_t st)
{
    s->mhi_state = st;
    DBG(s, "MHI state %u, EE %u", st, s->ee);
    TR(s, "mhi < state %s, environment %s", st == MHI_RESET ? "RESET" : st == MHI_READY ? "READY" : st == MHI_M0 ? "M0" :
       st == MHI_M3 ? "M3" : st == MHI_SYS_ERR ? "SYS_ERR" : "?", s->ee == EE_PBL ? "PBL" : s->ee == EE_SBL ? "SBL" :
       s->ee == EE_AMSS ? "AMSS" : "RDDM");
}

static void wcn_fw_reset(WcnState *s);
static void qrtr_start(WcnState *s);
void wcn_kick(WcnState *s)
{
    qemu_bh_schedule(s->bh);
}

/* the first part of the image (the second boot loader) through BHI */
static void bhi_load(WcnState *s)
{
    uint64_t addr = low64(s, BHI_IMGADDR);
    uint32_t size = s->low[BHI_IMGSIZE / 4];
    g_autofree uint8_t *buf = NULL;
    uint8_t magic[4] = { 0 };

    if (!size || size > 16 * MiB) {
        s->low[BHI_STATUS / 4] = BHI_STATUS_ERROR;
        msi_raise(s, s->low[BHI_INTVEC / 4]);
        return;
    }
    buf = g_malloc(size);
    pci_dma_read(PCI_DEVICE(s), addr, buf, size);
    memcpy(magic, buf, 4);
    g_autofree char *sum = g_compute_checksum_for_data(G_CHECKSUM_SHA256, buf, size);
    qemu_log("wcn6855: BHI: %u bytes of boot loader, %s, sha256 %s\n", size,
             !memcmp(magic, "\177ELF", 4) ? "ELF" : "NOT AN ELF", sum);
    TR(s, "bhi > boot loader at 0x%" PRIx64 ", %u bytes, session 0x%x, sha256 %s", addr, size, s->low[BHI_IMGTXDB / 4], sum);
    s->low[BHI_STATUS / 4] = BHI_STATUS_SUCCESS;
    s->ee = EE_SBL;
    s->ready = true;
    mhi_set_state(s, MHI_READY);
    msi_raise(s, s->low[BHI_INTVEC / 4]);
}

/* the whole image through a table of {address, size} pieces */
static void bhie_load(WcnState *s, uint32_t seq)
{
    uint64_t vec = low64(s, BHIE_TXVECADDR);
    uint32_t n = s->low[BHIE_TXVECSIZE / 4] / 16;
    GChecksum *ck = g_checksum_new(G_CHECKSUM_SHA256);
    uint64_t total = 0;
    bool elf = false;

    for (uint32_t i = 0; i < n && i < 4096; i++) {
        uint64_t a = wcn_dma_le64(s, vec + i * 16), l = wcn_dma_le64(s, vec + i * 16 + 8);
        uint8_t buf[4096];

        TR(s, "bhie > piece %u at 0x%" PRIx64 ": 0x%" PRIx64 ", %" PRIu64 " bytes", i, vec + i * 16, a, l);
        while (l) {
            uint32_t m = MIN(l, sizeof(buf));
            pci_dma_read(PCI_DEVICE(s), a, buf, m);
            if (!total && m >= 4) {
                elf = !memcmp(buf, "\177ELF", 4);
            }
            g_checksum_update(ck, buf, m);
            a += m;
            l -= m;
            total += m;
        }
    }
    qemu_log("wcn6855: BHIe: %" PRIu64 " bytes of firmware in %u pieces, %s, sha256 %s\n", total, n,
             elf ? "ELF" : "NOT AN ELF", g_checksum_get_string(ck));
    TR(s, "bhie > firmware by the table at 0x%" PRIx64 " (%u bytes), number 0x%x: %u pieces, %" PRIu64 " bytes, sha256 %s", vec,
       s->low[BHIE_TXVECSIZE / 4], seq, n, total, g_checksum_get_string(ck));
    g_checksum_free(ck);
    s->low[BHIE_TXVECSTATUS / 4] = (total ? VEC_DONE : VEC_ERROR) | (seq & VEC_SEQ);
    if (total) {
        s->ee = EE_AMSS;
        mhi_event(s, 0, 0, EE_AMSS << 24, PKT_EE_EVENT, 0);
    }
    msi_raise(s, s->low[BHI_INTVEC / 4]);
}

/*
 * The reset is over.  A chip whose firmware runs says READY again by itself (Linux waits 20 s for it when it lets go of
 * the device); one that is still in its first boot loader stays in RESET.  The boot interrupt vector is forgotten.
 */
static void mhi_reset_done(void *opaque)
{
    WcnState *s = opaque;

    s->low[MHICTRL / 4] = 0;
    s->low[BHI_INTVEC / 4] = 0;
    if (s->ee == EE_SBL || s->ee == EE_AMSS) {
        s->ready = true;
        mhi_set_state(s, MHI_READY);
    }
}

/* everything the host has laid out, as the chip finds it when it is told to run */
static void trace_contexts(WcnState *s)
{
    uint32_t cfg = s->low[MHICFG / 4];

    TR(s, "mhi > configuration 0x%08x: %u channels (%u hardware), %u event rings (%u hardware)", cfg, cfg & 0xff,
       cfg >> 8 & 0xff, cfg >> 16 & 0xff, cfg >> 24);
    TR(s, "mhi > control memory 0x%" PRIx64 " to 0x%" PRIx64 ", data memory 0x%" PRIx64 " to 0x%" PRIx64, low64(s, 0x80),
       low64(s, 0x88), low64(s, 0x98), low64(s, 0xa0));
    for (uint32_t i = 0; low64(s, ECABAP) && i < (cfg >> 16 & 0xff) && i < 32; i++) {
        wcn_tr_ctx(s, "event ring", i, low64(s, ECABAP) + i * CTX_SIZE);
    }
    for (uint32_t i = 0; low64(s, CCABAP) && i < NUM_CHANNELS; i++) {
        if (wcn_dma_le64(s, low64(s, CCABAP) + i * CTX_SIZE + CTX_BASE)) {
            wcn_tr_ctx(s, "channel", i, low64(s, CCABAP) + i * CTX_SIZE);
        }
    }
    if (low64(s, CRCBAP)) {
        wcn_tr_ctx(s, "command ring", 0, low64(s, CRCBAP));
    }
}

static void mhi_set_ctrl(WcnState *s, uint32_t val)
{
    uint32_t want = (val >> 8) & 0xff;

    TR(s, "mhi > asks for %s", val & MHICTRL_RESET ? "RESET" : want == 0 ? "state 0 (RESET)" : want == MHI_M0 ? "M0" :
       want == 3 ? "M1" : want == 4 ? "M2" : want == MHI_M3 ? "M3" : "?");

    if (val & MHICTRL_RESET) {
        s->low[MHICTRL / 4] = MHICTRL_RESET;    /* until mhi_reset_done() */
        timer_mod(s->mhi_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 3);
        mhi_set_state(s, MHI_RESET);
        s->ready = false;
        wcn_fw_reset(s);
        memset(s->er_init, 0, sizeof(s->er_init));
        memset(s->chan, 0, sizeof(s->chan));
        g_queue_clear_full(&s->events, g_free);
        s->cmd_rp = 0;
        return;
    }
    s->low[MHICTRL / 4] = val;
    if (want == MHI_M0 && s->mhi_state != MHI_M0) {
        if (s->trace) {
            trace_contexts(s);
        }
        mhi_set_state(s, MHI_M0);
        mhi_event(s, 0, 0, MHI_M0 << 24, PKT_STATE_EVENT, 0);
        if (s->ee == EE_SBL) {
            mhi_event(s, 0, 0, EE_SBL << 24, PKT_EE_EVENT, 0);
        }
    } else if (want == MHI_M3 && s->mhi_state == MHI_M0) {
        mhi_set_state(s, MHI_M3);
        mhi_event(s, 0, 0, MHI_M3 << 24, PKT_STATE_EVENT, 0);
    }
}

static void mhi_commands(WcnState *s, uint64_t wp)
{
    uint64_t ctx = low64(s, CRCBAP), base, len;

    if (!ctx) {
        return;
    }
    base = wcn_dma_le64(s, ctx + CTX_BASE);
    len = wcn_dma_le64(s, ctx + CTX_LEN);
    if (!s->cmd_rp) {
        s->cmd_rp = wcn_dma_le64(s, ctx + CTX_RP);
    }
    while (s->cmd_rp != wp && s->cmd_rp >= base && s->cmd_rp < base + len) {
        uint32_t d1 = wcn_dma_le32(s, s->cmd_rp + 12);
        uint32_t chid = d1 >> 24, type = (d1 >> 16) & 0xff;
        uint64_t at = s->cmd_rp;

        TR(s, "mhi > command at 0x%" PRIx64 ": %016" PRIx64 " %08x %08x %s channel %u", at, wcn_dma_le64(s, at),
           wcn_dma_le32(s, at + 8), d1, type == CMD_START_CHAN ? "start" : type == CMD_RESET_CHAN ? "reset" :
           type == CMD_STOP_CHAN ? "stop" : "?", chid);
        if (s->trace && type == CMD_START_CHAN && chid < NUM_CHANNELS) {
            wcn_tr_ctx(s, "channel", chid, low64(s, CCABAP) + chid * CTX_SIZE);
        }
        if (type == CMD_START_CHAN && chid < NUM_CHANNELS) {
            uint64_t cc = low64(s, CCABAP) + chid * CTX_SIZE;
            Chan *c = &s->chan[chid];

            c->er = wcn_dma_le32(s, cc + CTX_MSIVEC);
            c->base = wcn_dma_le64(s, cc + CTX_BASE);
            c->len = wcn_dma_le64(s, cc + CTX_LEN);
            c->rp = c->wp = wcn_dma_le64(s, cc + CTX_RP);
            c->started = true;
        } else if (type == CMD_RESET_CHAN && chid < NUM_CHANNELS) {
            s->chan[chid].started = false;
        }
        DBG(s, "MHI command %u, channel %u", type, chid);
        s->cmd_rp += 16;
        if (s->cmd_rp >= base + len) {
            s->cmd_rp = base;
        }
        mhi_event(s, 0, at, CC_SUCCESS << 24, PKT_CMD_DONE, 0);
    }
}

static void qrtr_input(WcnState *s, const uint8_t *p, size_t len);

static uint64_t chan_next(Chan *c, uint64_t p)
{
    p += 16;
    return p >= c->base + c->len ? c->base : p;
}

static void trace_tre(WcnState *s, uint32_t chid, uint64_t at, const uint8_t *tre)
{
    TR(s, "mhi > transfer, channel %u at 0x%" PRIx64 ": %016" PRIx64 " %08x %08x", chid, at, ldq_le_p(tre), ldl_le_p(tre + 8),
       ldl_le_p(tre + 12));
}

static void mhi_ul(WcnState *s, Chan *c, uint32_t chid)
{
    g_autoptr(GByteArray) pkt = g_byte_array_new();

    while (c->started && c->rp != c->wp) {
        uint8_t tre[16];
        uint64_t at = c->rp;
        uint32_t len;

        pci_dma_read(PCI_DEVICE(s), at, tre, 16);
        trace_tre(s, chid, at, tre);
        len = ldl_le_p(tre + 8) & 0xffff;
        if (len) {
            size_t old = pkt->len;
            g_byte_array_set_size(pkt, old + len);
            pci_dma_read(PCI_DEVICE(s), ldq_le_p(tre), pkt->data + old, len);
        }
        c->rp = chan_next(c, c->rp);
        if (!(ldl_le_p(tre + 12) & 1)) {        /* the last of a chain */
            mhi_event(s, c->er, at, CC_EOT << 24 | len, PKT_TX_EVENT, chid);
            if (chid == CHAN_IPCR_UL) {
                qrtr_input(s, pkt->data, pkt->len);
            }
            g_byte_array_set_size(pkt, 0);
        }
    }
}

/* queue a QRTR packet for the host's IPCR channel */
static void mhi_dl_flush(WcnState *s)
{
    Chan *c = &s->chan[CHAN_IPCR_DL];
    GByteArray *p;

    while (c->started && c->rp != c->wp && (p = g_queue_peek_head(&s->dl))) {
        uint8_t tre[16];
        uint64_t at = c->rp;
        uint32_t len;

        pci_dma_read(PCI_DEVICE(s), at, tre, 16);
        trace_tre(s, CHAN_IPCR_DL, at, tre);
        len = MIN(ldl_le_p(tre + 8) & 0xffff, p->len);
        pci_dma_write(PCI_DEVICE(s), ldq_le_p(tre), p->data, len);
        c->rp = chan_next(c, c->rp);
        mhi_event(s, c->er, at, CC_EOT << 24 | len, PKT_TX_EVENT, CHAN_IPCR_DL);
        g_byte_array_unref(g_queue_pop_head(&s->dl));
    }
}

static void mhi_chan_db(WcnState *s, uint32_t chid, uint64_t wp)
{
    Chan *c = &s->chan[chid];

    if (chid >= NUM_CHANNELS - 1 || !c->started) {
        return;                         /* 127: "device wake", a vote we need not follow */
    }
    c->wp = wp;
    if (chid == CHAN_IPCR_UL) {
        mhi_ul(s, c, chid);
    } else if (chid == CHAN_IPCR_DL) {
        if (s->ee == EE_AMSS && !s->hello_sent) {
            qrtr_start(s);
        }
        mhi_dl_flush(s);
    }
}

/* ------------------------------------------------------------------ QRTR: routed messages between ports */

#define NODE_WLAN       7
#define PORT_WLFW       1
#define PORT_CTRL       0xfffffffeu
enum { QRTR_DATA = 1, QRTR_HELLO = 2, QRTR_NEW_SERVER = 4, QRTR_RESUME_TX = 7 };

static void qrtr_send(WcnState *s, uint32_t type, uint32_t src_port, uint32_t dst_port, const void *p, size_t len)
{
    GByteArray *b = g_byte_array_new();
    uint8_t h[32] = { 0 };
    static const uint8_t zero[4];

    stl_le_p(h, 1);                     /* version 1 */
    stl_le_p(h + 4, type);
    stl_le_p(h + 8, NODE_WLAN);
    stl_le_p(h + 12, src_port);
    stl_le_p(h + 20, len);
    stl_le_p(h + 24, s->host_node);
    stl_le_p(h + 28, dst_port);
    g_byte_array_append(b, h, sizeof(h));
    g_byte_array_append(b, p, len);
    if (len & 3) {
        g_byte_array_append(b, zero, 4 - (len & 3));
    }
    if (type != QRTR_DATA) {
        wcn_tr_words(s, "qrtr <", b->data, b->len);
    } else {
        wcn_tr_words(s, "qrtr < data, header", b->data, 32);
        wcn_tr_qmi(s, false, p, len);
    }
    g_queue_push_tail(&s->dl, b);
    mhi_dl_flush(s);
}

static void qrtr_start(WcnState *s)
{
    uint8_t p[20] = { 0 };

    s->hello_sent = true;
    stl_le_p(p, QRTR_HELLO);
    qrtr_send(s, QRTR_HELLO, PORT_CTRL, PORT_CTRL, p, sizeof(p));
}

static void qmi_input(WcnState *s, uint32_t port, const uint8_t *p, size_t len);

static void qrtr_input(WcnState *s, const uint8_t *p, size_t len)
{
    uint32_t type, src_node, src_port, dst_port, size;
    bool confirm;

    if (len < 32 || p[0] != 1) {
        qemu_log_mask(LOG_UNIMP, "wcn6855: QRTR packet of %zu bytes, version %u\n", len, len ? p[0] : 0);
        return;
    }
    type = ldl_le_p(p + 4);
    src_node = ldl_le_p(p + 8);
    src_port = ldl_le_p(p + 12);
    confirm = ldl_le_p(p + 16);
    size = ldl_le_p(p + 20);
    dst_port = ldl_le_p(p + 28);
    if (size > len - 32) {
        return;
    }
    if (type != QRTR_DATA) {
        wcn_tr_words(s, "qrtr >", p, len);
    } else {
        wcn_tr_words(s, "qrtr > data, header", p, 32);
        wcn_tr_qmi(s, true, p + 32, size);
    }
    DBG(s, "QRTR type %u from %u:%u to port %u, %u bytes%s", type, src_node, src_port, dst_port, size,
        confirm ? ", wants to hear it can go on" : "");
    switch (type) {
    case QRTR_HELLO:
        s->host_node = src_node;
        if (!s->server_sent) {
            uint8_t c[20] = { 0 };

            s->server_sent = true;
            stl_le_p(c, QRTR_NEW_SERVER);
            stl_le_p(c + 4, 0x45);      /* WLFW */
            stl_le_p(c + 8, 0x101);     /* version 1, instance 1 */
            stl_le_p(c + 12, NODE_WLAN);
            stl_le_p(c + 16, PORT_WLFW);
            qrtr_send(s, QRTR_NEW_SERVER, PORT_CTRL, PORT_CTRL, c, sizeof(c));
        }
        break;
    case QRTR_DATA:
        if (dst_port == PORT_WLFW) {
            s->host_node = src_node;
            qmi_input(s, src_port, p + 32, size);
        }
        break;
    default:
        break;
    }
    if (confirm) {
        uint8_t c[20] = { 0 };

        stl_le_p(c, QRTR_RESUME_TX);
        stl_le_p(c + 4, NODE_WLAN);
        stl_le_p(c + 8, PORT_WLFW);
        qrtr_send(s, QRTR_RESUME_TX, PORT_WLFW, src_port, c, sizeof(c));
    }
}

/* ------------------------------------------------------------------ QMI: the firmware's set-up service */

enum {
    WLFW_IND_REGISTER = 0x20, WLFW_MODE = 0x22, WLFW_CFG = 0x23, WLFW_CAP = 0x24,
    WLFW_BDF = 0x25, WLFW_INI = 0x2f, WLFW_HOST_CAP = 0x34, WLFW_REQ_MEM_IND = 0x35, WLFW_RESP_MEM = 0x36,
    WLFW_MEM_READY_IND = 0x37, WLFW_INIT_DONE_IND = 0x38, WLFW_M3 = 0x3c, WLFW_DEVICE_INFO = 0x4c,
};

static void tlv(GByteArray *b, uint8_t t, const void *p, uint16_t len)
{
    uint8_t h[3] = { t };

    stw_le_p(h + 1, len);
    g_byte_array_append(b, h, 3);
    g_byte_array_append(b, p, len);
}

static void qmi_send(WcnState *s, uint32_t port, uint8_t kind, uint16_t txn, uint16_t id, GByteArray *body)
{
    GByteArray *b = g_byte_array_new();
    uint8_t h[7] = { kind };

    stw_le_p(h + 1, txn);
    stw_le_p(h + 3, id);
    stw_le_p(h + 5, body ? body->len : 0);
    g_byte_array_append(b, h, 7);
    if (body) {
        g_byte_array_append(b, body->data, body->len);
        g_byte_array_unref(body);
    }
    qrtr_send(s, QRTR_DATA, PORT_WLFW, port, b->data, b->len);
    g_byte_array_unref(b);
}

static void qmi_answer(WcnState *s, uint32_t port, uint16_t txn, uint16_t id, GByteArray *extra)
{
    GByteArray *b = g_byte_array_new();
    static const uint8_t ok[4];         /* result 0, error 0 */

    tlv(b, 0x02, ok, 4);
    if (extra) {
        g_byte_array_append(b, extra->data, extra->len);
        g_byte_array_unref(extra);
    }
    qmi_send(s, port, 2, txn, id, b);
}

static const uint8_t *find_tlv(const uint8_t *p, size_t len, uint8_t type, uint16_t *tlen)
{
    size_t o = 0;

    while (o + 3 <= len) {
        uint16_t l = lduw_le_p(p + o + 1);

        if (o + 3 + l > len) {
            break;
        }
        if (p[o] == type) {
            *tlen = l;
            return p + o + 3;
        }
        o += 3 + l;
    }
    return NULL;
}

static void wcn_fw_start(WcnState *s);

static void qmi_input(WcnState *s, uint32_t port, const uint8_t *p, size_t len)
{
    uint16_t txn, id, l;
    const uint8_t *t;
    GByteArray *b;

    if (len < 7 || p[0] != 0) {
        return;
    }
    txn = lduw_le_p(p + 1);
    id = lduw_le_p(p + 3);
    p += 7;
    len -= 7;
    DBG(s, "QMI request 0x%x, %zu bytes", id, len);
    switch (id) {
    case WLFW_IND_REGISTER:
        qmi_answer(s, port, txn, id, NULL);
        break;
    case WLFW_HOST_CAP:
        qmi_answer(s, port, txn, id, NULL);
        /* memory the firmware wants from the host: one segment of plain memory */
        b = g_byte_array_new();
        {
            uint8_t seg[10] = { 1 };

            stl_le_p(seg + 1, 512 * KiB);
            stl_le_p(seg + 5, 1);       /* type: DDR */
            tlv(b, 0x01, seg, sizeof(seg));
        }
        qmi_send(s, port, 4, 0, WLFW_REQ_MEM_IND, b);
        break;
    case WLFW_RESP_MEM:
        t = find_tlv(p, len, 0x01, &l);
        if (t && l >= 1 + 17) {
            DBG(s, "firmware memory at 0x%" PRIx64 ", %u bytes", ldq_le_p(t + 1), ldl_le_p(t + 9));
        }
        qmi_answer(s, port, txn, id, NULL);
        qmi_send(s, port, 4, 0, WLFW_MEM_READY_IND, NULL);
        break;
    case WLFW_CAP:
        b = g_byte_array_new();
        {
            uint8_t v[8], ver[4 + 1 + 20];
            const char *build = is_6855(s) ? "WLAN.HSP.1.1-ANTHEM" : "WLAN.HST.1.0.1-ANTHEM";
            const char *stamp = "2026-12-14 00:00";

            stl_le_p(v, s->chip_id);
            stl_le_p(v + 4, s->chip_family);
            tlv(b, 0x10, v, 8);
            stl_le_p(v, s->board_id);
            tlv(b, 0x11, v, 4);
            stl_le_p(v, s->soc_id);
            tlv(b, 0x12, v, 4);
            stl_le_p(ver, s->fw_version);
            ver[4] = strlen(stamp);
            memcpy(ver + 5, stamp, strlen(stamp));
            tlv(b, 0x13, ver, 5 + strlen(stamp));
            tlv(b, 0x14, build, strlen(build));
        }
        qmi_answer(s, port, txn, id, b);
        break;
    case WLFW_BDF: {
        const uint8_t *d = find_tlv(p, len, 0x13, &l), *e;
        uint16_t n, el;

        n = d && l >= 2 ? lduw_le_p(d) : 0;
        s->bdf_bytes += n;
        if (d && n && 2 + n <= l) {
            s->bdf = s->bdf ?: g_checksum_new(G_CHECKSUM_SHA256);
            g_checksum_update(s->bdf, d + 2, n);
        }
        e = find_tlv(p, len, 0x14, &el);
        if (e && el == 1 && *e) {
            uint16_t yl = 0;
            const uint8_t *type = find_tlv(p, len, 0x15, &yl);

            const char *sum = s->bdf ? g_checksum_get_string(s->bdf) : "";
            int kind = type && yl ? *type : 0;

            /* (4 the regulatory database, else the calibration of one board) */
            qemu_log("wcn6855: board data: %u bytes, type %u, sha256 %.16s\n", s->bdf_bytes, kind, sum);
            if (kind != 4 && s->bdf_want && strncmp(sum, s->bdf_want, strlen(s->bdf_want))) {
                qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: board data: another board's (sha256 %.16s, not %s)\n", sum,
                              s->bdf_want);
            }
            s->bdf_bytes = 0;
            g_clear_pointer(&s->bdf, g_checksum_free);
        }
        qmi_answer(s, port, txn, id, NULL);
        break;
    }
    case WLFW_M3:
        t = find_tlv(p, len, 0x01, &l);
        DBG(s, "M3 image at 0x%" PRIx64, t && l == 8 ? ldq_le_p(t) : 0);
        qmi_answer(s, port, txn, id, NULL);
        /* everything is there: the firmware comes up. Linux takes either of two indications as the sign (and
         * this one again, later, as a restart); OpenBSD's qwx waits for this one */
        qmi_send(s, port, 4, 0, WLFW_INIT_DONE_IND, NULL);
        break;
    case WLFW_CFG:
        t = find_tlv(p, len, 0x14, &l);
        s->num_shadow = 0;
        if (t && l >= 1) {
            for (int i = 0; i < t[0] && i < SHADOW_NUM && 1 + (i + 1) * 4 <= l; i++) {
                s->shadow[i] = ldl_le_p(t + 1 + i * 4);
                s->num_shadow = i + 1;
            }
        }
        DBG(s, "configuration: %d shadow registers", s->num_shadow);
        qmi_answer(s, port, txn, id, NULL);
        break;
    case WLFW_MODE:
        t = find_tlv(p, len, 0x01, &l);
        l = t && l == 4 ? ldl_le_p(t) : 0;
        DBG(s, "mode %u", l);
        qmi_answer(s, port, txn, id, NULL);
        if (l == 0) {
            wcn_fw_start(s);
        } else {
            wcn_fw_reset(s);
        }
        break;
    case WLFW_INI:
        qmi_answer(s, port, txn, id, NULL);
        break;
    case WLFW_DEVICE_INFO:
        b = g_byte_array_new();
        {
            uint8_t v[8];

            stq_le_p(v, pci_get_bar_addr(PCI_DEVICE(s), 0));
            tlv(b, 0x10, v, 8);
            stl_le_p(v, BAR0_SIZE);
            tlv(b, 0x11, v, 4);
        }
        qmi_answer(s, port, txn, id, b);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "wcn6855: QMI request 0x%x, answered with success only\n", id);
        qmi_answer(s, port, txn, id, NULL);
        break;
    }
}

/* ------------------------------------------------------------------ rings */

#define R0_BASE_MSB     0x04
#define R0_ID           0x08
#define R0_MISC         0x10
#define   MISC_ENABLE   0x40
#define R0_SRC_TP_ADDR  0x1c
#define R0_DST_HP_ADDR  0x14
#define R0_MSI          0x48
#define   MSI_ENABLE    0x100

static void ring_enable(WcnState *s, Ring *r)
{
    uint32_t msb = wcn_soc_get(s, r->r0 + R0_BASE_MSB);
    uint32_t ptr = r->r0 + (r->dst ? R0_DST_HP_ADDR : R0_SRC_TP_ADDR);
    uint32_t msi = wcn_soc_get(s, r->r0 + R0_MSI + 4);

    r->base = wcn_soc_get(s, r->r0) | (uint64_t)(msb & 0xff) << 32;
    r->size = (msb >> 8) & 0xfffff;
    r->esize = wcn_soc_get(s, r->r0 + R0_ID) & 0xff;
    r->ptr_addr = wcn_soc_get(s, ptr) | (uint64_t)(wcn_soc_get(s, ptr + 4) & 0xff) << 32;
    r->msi = msi & MSI_ENABLE;
    r->msi_addr = wcn_soc_get(s, r->r0 + R0_MSI) | (uint64_t)(msi & 0xff) << 32;
    r->msi_data = wcn_soc_get(s, r->r0 + R0_MSI + 8);
    r->hp = r->tp = 0;
    r->loop = 1;
    r->enabled = r->base && r->size && r->esize;
    DBG(s, "ring %s%d at 0x%" PRIx64 ", %u entries of %u words, msi %d (0x%" PRIx64 " <- 0x%x)", ring_names[r->type],
        r->num, r->base, r->esize ? r->size / r->esize : 0, r->esize, r->msi, r->msi_addr, r->msi_data);
    if (s->trace) {
        g_autoptr(GString) o = g_string_new(NULL);

        for (int i = 0; i < 0x58; i += 4) {
            g_string_append_printf(o, " %08x", wcn_soc_get(s, r->r0 + i));
        }
        wcn_tr_line(s, "ring > %s%d on: base 0x%" PRIx64 ", %u words in entries of %u (%u entries), %s to 0x%" PRIx64
                    ", message %s 0x%" PRIx64 " = 0x%x; registers +0x00 to +0x54:%s", ring_names[r->type], r->num, r->base,
                    r->size, r->esize, r->esize ? r->size / r->esize : 0, r->dst ? "hp" : "tp", r->ptr_addr,
                    r->msi ? "on" : "off", r->msi_addr, r->msi_data, o->str);
    }
    if (r->msi) {
        MSIMessage m = msi_get_message(PCI_DEVICE(s), 0);

        DBG(s, "  (the function's own message: 0x%" PRIx64 " <- 0x%x)", m.address, m.data);
    }
}

/* registers of a ring: 0 the head pointer, 1 the tail pointer, 2 the "misc" register that enables it */
static void ring_reg_write(WcnState *s, Ring *r, int kind, uint32_t val)
{
    if (kind == 2) {
        if (val & MISC_ENABLE) {
            ring_enable(s, r);
        } else {
            if (r->enabled) {
                TR(s, "ring > %s%d off", ring_names[r->type], r->num);
            }
            r->enabled = false;
        }
        return;
    }
    if (kind == 0) {
        if (r->dst) {
            r->hp = val;                /* only when the host sets the ring up */
        } else {
            r->hp = val;
            wcn_kick(s);
        }
    } else {
        if (r->dst) {
            r->tp = val;
            wcn_kick(s);                /* room again */
        } else {
            r->tp = val;
        }
    }
}

static void ring_put_ptr(WcnState *s, Ring *r)
{
    if (r->ptr_addr) {
        wcn_dma_set32(s, r->ptr_addr, r->dst ? r->hp : r->tp);
    }
}

bool wcn_ring_pending(Ring *r)
{
    return r->enabled && r->hp != r->tp;
}

static void trace_entry(WcnState *s, Ring *r, char dir, uint32_t at, const void *entry)
{
    char what[48];

    if (wcn_tr_more(s, TR_RING | (r - s->rings))) {
        snprintf(what, sizeof(what), "entry %c %s%d[%u]", dir, ring_names[r->type], r->num, at / r->esize);
        wcn_tr_words(s, what, entry, r->esize * 4);
    }
}

/* the next entry the host has put in a source ring (at most esize words) */
bool wcn_ring_get(WcnState *s, Ring *r, void *entry)
{
    if (!wcn_ring_pending(r) || r->hp >= r->size) {
        return false;
    }
    pci_dma_read(PCI_DEVICE(s), r->base + r->tp * 4ull, entry, r->esize * 4);
    trace_entry(s, r, '>', r->tp, entry);
    r->tp += r->esize;
    if (r->tp >= r->size) {
        r->tp = 0;
    }
    r->irq = true;
    return true;
}

bool wcn_ring_room(Ring *r)
{
    uint32_t next = r->hp + r->esize >= r->size ? 0 : r->hp + r->esize;

    return r->enabled && next != r->tp;
}

/* add an entry to a destination ring; the last word's top four bits count the loops */
void wcn_ring_add(WcnState *s, Ring *r, uint8_t *entry)
{
    uint32_t last = ldl_le_p(entry + (r->esize - 1) * 4);

    stl_le_p(entry + (r->esize - 1) * 4, (last & 0x0fffffff) | (uint32_t)(r->loop & 0xf) << 28);
    pci_dma_write(PCI_DEVICE(s), r->base + r->hp * 4ull, entry, r->esize * 4);
    trace_entry(s, r, '<', r->hp, entry);
    r->hp += r->esize;
    if (r->hp >= r->size) {
        r->hp = 0;
        r->loop++;
    }
    r->irq = true;
}

Ring *wcn_ring_find(WcnState *s, RingType t, int num)
{
    for (int i = 0; i < s->num_rings; i++) {
        if (s->rings[i].type == t && s->rings[i].num == num) {
            return &s->rings[i];
        }
    }
    return NULL;
}

/* ------------------------------------------------------------------ copy engines and HTC */


static void ce_flush(WcnState *s)
{
    for (int ce = 0; ce < 12; ce++) {
        Ring *d = wcn_ring_find(s, RT_CE_DST, ce), *st = wcn_ring_find(s, RT_CE_STATUS, ce);
        GByteArray *m;

        if (!d || !st) {
            continue;
        }
        while ((m = g_queue_peek_head(&s->ce_tx[ce])) && wcn_ring_pending(d) && wcn_ring_room(st)) {
            uint8_t desc[8], e[16] = { 0 };
            uint64_t buf;

            wcn_ring_get(s, d, desc);
            buf = wcn_addr(desc, desc + 4, 0xff);
            pci_dma_write(PCI_DEVICE(s), buf, m->data, m->len);
            wcn_tr_htc(s, false, ce, m->data, m->len);
            stl_le_p(e, m->len << 16);
            wcn_ring_add(s, st, e);
            g_byte_array_unref(g_queue_pop_head(&s->ce_tx[ce]));
        }
    }
}

/* a message to the host: HTC header (endpoint, flags, length; the trailer's length), the body, the trailer */
void wcn_htc_send(WcnState *s, int ce, uint8_t ep, const void *body, size_t len, const void *trailer, size_t tlen)
{
    GByteArray *b = g_byte_array_new();
    uint8_t h[8];

    stl_le_p(h, ep | (tlen ? 0x02u << 8 : 0) | (uint32_t)(len + tlen) << 16);
    stl_le_p(h + 4, tlen);
    g_byte_array_append(b, h, 8);
    g_byte_array_append(b, body, len);
    if (tlen) {
        g_byte_array_append(b, trailer, tlen);
    }
    g_queue_push_tail(&s->ce_tx[ce], b);
    wcn_kick(s);
}

/* the endpoint's credits for N commands back */
static void htc_credits(WcnState *s, uint8_t ep, uint8_t n)
{
    uint8_t t[8] = { 1, 4, 0, 0, ep, n, 0, 0 };

    wcn_htc_send(s, CE_T2H_WMI, EP_CTRL, NULL, 0, t, sizeof(t));
}

void wcn_wmi_send(WcnState *s, uint32_t id, const void *tlvs, size_t len)
{
    g_autofree uint8_t *b = g_malloc(4 + len);

    stl_le_p(b, id & 0xffffff);
    memcpy(b + 4, tlvs, len);
    DBG(s, "WMI event 0x%x, %zu bytes", id, len);
    wcn_htc_send(s, CE_T2H_WMI, EP_WMI, b, 4 + len, NULL, 0);
}

static void htc_control(WcnState *s, const uint8_t *p, size_t len)
{
    uint32_t w0, w1;

    if (len < 8) {
        return;
    }
    w0 = ldl_le_p(p);
    w1 = ldl_le_p(p + 4);
    switch (w0 & 0xffff) {
    case 2: {                           /* connect service */
        uint32_t svc = w0 >> 16;
        uint8_t ep = svc == 0x100 ? EP_WMI : svc == 0x300 ? EP_HTT : svc == 0x105 ? 3 : 4;
        uint8_t r[12];

        DBG(s, "HTC service 0x%x: endpoint %u (flags 0x%x)", svc, ep, w1);
        stl_le_p(r, 3 | svc << 16);
        stl_le_p(r + 4, ep << 8 | 2048u << 16);
        stl_le_p(r + 8, 0);
        wcn_htc_send(s, CE_T2H_HTT, EP_CTRL, r, sizeof(r), NULL, 0);
        break;
    }
    case 4:
    case 5:                             /* set-up complete: the firmware introduces itself */
        DBG(s, "HTC set-up complete");
        wcn_wmi_hello(s);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "wcn6855: HTC control message %u\n", w0 & 0xffff);
        break;
    }
}

static void ce_input(WcnState *s, int ce, const uint8_t *p, size_t len)
{
    uint32_t h;
    uint8_t ep;

    if (len < 8) {
        return;
    }
    wcn_tr_htc(s, true, ce, p, len);
    h = ldl_le_p(p);
    ep = h & 0xff;
    len = MIN(len - 8, h >> 16);
    p += 8;
    if (ep == EP_CTRL) {
        htc_control(s, p, len);
    } else if (ep == EP_WMI) {
        htc_credits(s, EP_WMI, 1);
        wcn_wmi_command(s, p, len);
    } else if (ep == EP_HTT) {
        wcn_htt_message(s, p, len);
    } else {
        qemu_log_mask(LOG_UNIMP, "wcn6855: HTC endpoint %u\n", ep);
    }
}

static void ce_run(WcnState *s, Ring *r)
{
    uint8_t desc[16];
    g_autoptr(GByteArray) m = g_byte_array_new();

    while (wcn_ring_get(s, r, desc)) {
        uint32_t info = ldl_le_p(desc + 4);
        uint64_t a = wcn_addr(desc, desc + 4, 0xff);
        uint32_t n = info >> 16;
        size_t old = m->len;

        g_byte_array_set_size(m, old + n);
        pci_dma_read(PCI_DEVICE(s), a, m->data + old, n);
        if (!(info & 0x800)) {          /* not gathered with the next */
            ce_input(s, r->num, m->data, m->len);
            g_byte_array_set_size(m, 0);
        }
    }
}

/* ------------------------------------------------------------------ the main loop */

static void wcn_bh(void *opaque)
{
    WcnState *s = opaque;

    if (s->hung) {
        return;
    }
    for (int i = 0; i < s->num_rings; i++) {
        Ring *r = &s->rings[i];

        if (r->type == RT_CE_SRC && wcn_ring_pending(r)) {
            ce_run(s, r);
        }
    }
    wcn_data_run(s);
    ce_flush(s);
    for (int i = 0; i < s->num_rings; i++) {
        Ring *r = &s->rings[i];

        if (r->irq) {
            r->irq = false;
            ring_put_ptr(s, r);
            wcn_ring_irq(s, r->msi, r->msi_addr, r->msi_data);
        }
    }
}

static void wcn_fw_start(WcnState *s)
{
    uint8_t r[8];

    s->fw_running = true;
    wcn_fw_init(s);
    stl_le_p(r, 1 | 8u << 16);          /* HTC ready: message id, 8 credits, ... */
    stl_le_p(r + 4, 2048 | 8u << 16);   /* ... of 2048 bytes, up to 8 endpoints */
    wcn_htc_send(s, CE_T2H_HTT, EP_CTRL, r, sizeof(r), NULL, 0);
}

static void wcn_fw_reset(WcnState *s)
{
    s->fw_running = false;
    wcn_fw_stop(s);
    for (int i = 0; i < 12; i++) {
        g_queue_clear_full(&s->ce_tx[i], (GDestroyNotify)g_byte_array_unref);
    }
    memset(s->lmac, 0, sizeof(s->lmac));
}

static void wcn_device_reset(WcnState *s)
{
    wcn_fw_reset(s);
    s->ee = EE_PBL;
    s->mhi_state = MHI_RESET;
    s->ready = false;
    s->hello_sent = s->server_sent = false;
    s->host_node = 1;
    if (s->mhi_timer) {
        timer_del(s->mhi_timer);
    }
    s->num_shadow = 0;
    s->cmd_rp = 0;
    s->bdf_bytes = 0;
    g_clear_pointer(&s->bdf, g_checksum_free);
    s->hung = s->hung_from_start;
    s->said_msi = false;
    memset(s->low, 0, sizeof(s->low));
    memset(s->chan, 0, sizeof(s->chan));
    memset(s->er_init, 0, sizeof(s->er_init));
    memset(s->er_wp, 0, sizeof(s->er_wp));
    g_queue_clear_full(&s->events, g_free);
    g_queue_clear_full(&s->dl, (GDestroyNotify)g_byte_array_unref);
    for (int i = 0; i < s->num_rings; i++) {
        s->rings[i].enabled = s->rings[i].irq = false;
    }
    g_hash_table_remove_all(s->soc);
}

/* ------------------------------------------------------------------ MMIO */

static uint32_t soc_read(WcnState *s, uint32_t addr)
{
    uintptr_t v;

    if (addr == SOC_HW_SUB_VER) {
        return s->soc_sub;
    }
    v = (uintptr_t)g_hash_table_lookup(s->ring_regs, GSIZE_TO_POINTER(soc_key(addr)));
    if (v) {
        Ring *r = &s->rings[v >> 4];

        if ((v & 3) != 3) {
            return (v & 3) == 1 ? r->hp : r->tp;
        }
    }
    return wcn_soc_get(s, addr);
}

static void soc_write(WcnState *s, uint32_t addr, uint32_t val)
{
    uintptr_t v = (uintptr_t)g_hash_table_lookup(s->ring_regs, GSIZE_TO_POINTER(soc_key(addr)));

    soc_set(s, addr, val);
    if (v) {
        ring_reg_write(s, &s->rings[v >> 4], (v & 3) - 1, val);
    }
}

static uint32_t window_addr(WcnState *s, hwaddr off)
{
    uint32_t w = s->low[REG_WINDOW / 4];
    uint32_t win = off >= 3 * WINDOW_START ? (w >> 12) & 0x3f :
                   off >= 2 * WINDOW_START ? (w >> 6) & 0x3f : w & 0x3f;

    return (win << 19) | (off & WINDOW_MASK);
}

static uint32_t low_read(WcnState *s, hwaddr off)
{
    switch (off) {
    case REG_HW_VERSION:
        return (s->soc_major & 0xf) << 8 | (s->soc_minor & 0xff);
    case MHIREGLEN:
        return 0x200;
    case MHIVER:
        return 0x01000000;
    case CHDBOFF:
        return CHDB;
    case ERDBOFF:
        return ERDB;
    case BHIOFF:
        return BHI;
    case BHIEOFF:
        return BHIE;
    case MHISTATUS:
        return s->mhi_state << 8 | (s->ready ? MHISTATUS_READY : 0) |
               (s->mhi_state == MHI_SYS_ERR ? MHISTATUS_SYSERR : 0);
    case BHI_EXECENV:
        return s->ee;
    case BHI_SERIALNU:
        return 0x414e5448;
    default:
        return s->low[off / 4];
    }
}

static uint64_t wcn_read(void *opaque, hwaddr off, unsigned size)
{
    WcnState *s = opaque;
    bool low = off < WINDOW_START;
    uint32_t addr = low ? off : window_addr(s, off);
    uint32_t v = low ? low_read(s, off) : soc_read(s, addr);

    trace_reg(s, false, low, addr, v, "");
    return v;
}

static void wcn_write(void *opaque, hwaddr off, uint64_t val64, unsigned size)
{
    WcnState *s = opaque;
    uint32_t val = val64;

    if (off >= WINDOW_START) {
        uint32_t addr = window_addr(s, off);

        trace_reg(s, true, false, addr, val, "");
        soc_write(s, addr, val);
        return;
    }
    if (off >= SHADOW_BASE && off < SHADOW_BASE + s->num_shadow * 4) {
        trace_reg(s, true, false, s->shadow[(off - SHADOW_BASE) / 4], val, " (by its shadow register)");
    } else {
        trace_reg(s, true, true, off, val, "");
    }
    s->low[off / 4] = val;
    switch (off) {
    case MHICTRL:
        mhi_set_ctrl(s, val);
        break;
    case MHISTATUS:
        break;
    case CRDB:
        mhi_commands(s, val | (uint64_t)s->low[CRDB / 4 + 1] << 32);
        break;
    case BHI_IMGTXDB:
        if (val) {
            bhi_load(s);
        }
        break;
    case BHIE_TXVECDB:
        if (val & VEC_SEQ) {
            bhie_load(s, val);
        }
        break;
    case REG_SOC_GLOBAL_RESET:
        if (val & 1) {
            DBG(s, "SOC reset");
            wcn_device_reset(s);
            s->low[REG_SOC_GLOBAL_RESET / 4] = val;
        }
        break;
    default:
        if (off >= SHADOW_BASE && off < SHADOW_BASE + SHADOW_NUM * 4) {
            int i = (off - SHADOW_BASE) / 4;

            if (i < s->num_shadow) {
                soc_write(s, s->shadow[i], val);
            }
        } else if (off >= CHDB && off < CHDB + NUM_CHANNELS * 8) {
            if (!(off & 4)) {
                mhi_chan_db(s, (off - CHDB) / 8, val | (uint64_t)s->low[off / 4 + 1] << 32);
            }
        } else if (off >= ERDB && off < ERDB + NUM_EVENT_RINGS * 8) {
            if (!(off & 4)) {
                s->er_wp[(off - ERDB) / 8] = val | (uint64_t)s->low[off / 4 + 1] << 32;
                mhi_flush_events(s);
            }
        }
        break;
    }
}

static const MemoryRegionOps wcn_ops = {
    .read = wcn_read,
    .write = wcn_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ set-up */

static void add_ring(WcnState *s, RingType t, int num, bool dst, uint32_t r0, uint32_t r2)
{
    Ring *r = &s->rings[s->num_rings];
    uintptr_t i = s->num_rings++;

    assert(s->num_rings <= MAX_RINGS);
    r->type = t;
    r->num = num;
    r->dst = dst;
    r->r0 = r0;
    r->r2 = r2;
    g_hash_table_insert(s->ring_regs, GSIZE_TO_POINTER(soc_key(r2)), GSIZE_TO_POINTER(i << 4 | 1));
    g_hash_table_insert(s->ring_regs, GSIZE_TO_POINTER(soc_key(r2 + 4)), GSIZE_TO_POINTER(i << 4 | 2));
    g_hash_table_insert(s->ring_regs, GSIZE_TO_POINTER(soc_key(r0 + R0_MISC)), GSIZE_TO_POINTER(i << 4 | 3));
}

static void ring_layout(WcnState *s)
{
    bool n = is_6855(s);
    uint32_t reo = 0xa38000, tcl = 0xa44000, wbm = 0xa34000;
    uint32_t ce = n ? 0x1b80000 : 0xa00000;

    for (int i = 0; i < 4; i++) {
        add_ring(s, RT_REO2SW, i, true, reo + 0x244 + i * 0x58, reo + 0x3030 + i * 8);
    }
    add_ring(s, RT_REO2TCL, 0, true, reo + (n ? 0x454 : 0x3a4), reo + (n ? 0x3060 : 0x3050));
    add_ring(s, RT_SW2REO, 0, false, reo + 0x1ec, reo + 0x3028);
    add_ring(s, RT_REO_CMD, 0, false, reo + 0x194, reo + 0x3020);
    add_ring(s, RT_REO_STATUS, 0, true, reo + (n ? 0x55c : 0x4ac), reo + (n ? 0x3078 : 0x3068));
    for (int i = 0; i < 3; i++) {
        add_ring(s, RT_SW2TCL, i, false, tcl + (n ? 0x690 : 0x684) + i * 0x58, tcl + 0x2000 + i * 8);
    }
    add_ring(s, RT_TCL_CMD, 0, false, tcl + (n ? 0x798 : 0x78c), tcl + 0x2018);
    add_ring(s, RT_TCL_STATUS, 0, true, tcl + (n ? 0x8a0 : 0x894), tcl + 0x2030);
    add_ring(s, RT_WBM_IDLE, 0, false, wbm + (n ? 0x870 : 0x860), wbm + 0x30b0);
    add_ring(s, RT_SW2WBM, 0, false, wbm + (n ? 0x1e8 : 0x1d8), wbm + 0x3018);
    for (int i = 0; i < 5; i++) {
        add_ring(s, RT_WBM2SW, i, true, wbm + (n ? 0x920 : 0x910) + i * 0x58, wbm + 0x30c0 + i * 8);
    }
    for (int i = 0; i < 12; i++) {
        add_ring(s, RT_CE_SRC, i, false, ce + i * 0x2000, ce + i * 0x2000 + 0x400);
        add_ring(s, RT_CE_DST, i, false, ce + i * 0x2000 + 0x1000, ce + i * 0x2000 + 0x1400);
        add_ring(s, RT_CE_STATUS, i, true, ce + i * 0x2000 + 0x1058, ce + i * 0x2000 + 0x1408);
    }
}

static void wcn_reset(DeviceState *dev)
{
    TR(WCN6855(dev), "pci reset");
    wcn_device_reset(WCN6855(dev));
}

static NetClientInfo wcn_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = wcn_net_can_receive,
    .receive = wcn_net_receive,
};

static void wcn_config_write(PCIDevice *pci, uint32_t addr, uint32_t val, int len)
{
    wcn_tr_config(WCN6855(pci), addr, val, len);
    pci_default_write_config(pci, addr, val, len);
}

/* the capability itself does nothing: registers that keep what is written to MASK's bits */
static void ext_cap(PCIDevice *pci, uint16_t id, uint8_t ver, uint16_t at, uint16_t size)
{
    pcie_add_capability(pci, id, ver, at, size);
    memset(pci->wmask + at + 4, 0, size - 4);
}

/* the capabilities where a WCN6855's lspci shows them: PM 0x40, MSI 0x50 (32 vectors, masks, no 64-bit address), PCIe 0x70 */
static bool wcn_config_init(PCIDevice *pci, Error **errp)
{
    uint8_t *c = pci->config;

    if (pci_pm_init(pci, 0x40, errp) < 0) {
        return false;
    }
    pci_set_word(c + 0x40 + PCI_PM_PMC, 3);
    pci_set_word(c + 0x40 + PCI_PM_CTRL, PCI_PM_CTRL_NO_SOFT_RESET);
    pci_set_word(pci->wmask + 0x40 + PCI_PM_CTRL, PCI_PM_CTRL_STATE_MASK);
    if (msi_init(pci, 0x50, 32, false, true, errp) < 0) {
        return false;
    }
    if (pcie_endpoint_cap_init(pci, 0x70) < 0) {
        error_setg(errp, "wcn6855: no PCI Express capability");
        msi_uninit(pci);
        return false;
    }
    if (pci_get_long(c + 0x70 + PCI_EXP_LNKCAP)) {      /* (not when it sits on the root bus itself) */
        pci_long_test_and_set_mask(c + 0x70 + PCI_EXP_LNKCAP, PCI_EXP_LNKCAP_ASPMS | 6 << 15);
        pci_word_test_and_set_mask(pci->wmask + 0x70 + PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_ASPMC);
    }
    if (pci_is_express(pci) && pci_get_long(c + 0x70 + PCI_EXP_LNKCAP)) {
        if (pcie_aer_init(pci, 2, 0x100, 0x48, errp) < 0) {
            pcie_cap_exit(pci);
            msi_uninit(pci);
            return false;
        }
        ext_cap(pci, PCI_EXT_CAP_ID_SECPCI, 1, 0x148, 0x10);
        ext_cap(pci, 0x17, 1, 0x158, 0x0c);             /* TLP processing hints: nothing on offer */
        ext_cap(pci, PCI_EXT_CAP_ID_LTR, 1, 0x1e4, 8);
        pci_set_long(pci->wmask + 0x1e8, 0x1fff1fff);
        ext_cap(pci, PCI_EXT_CAP_ID_L1SS, 1, 0x1ec, 0x10);
        pci_set_long(c + 0x1f0, 0x0028ff1f);            /* all four substates, times as other cards have them */
        pci_set_long(pci->wmask + 0x1f4, 0xe3ffff0f);
        pci_set_long(pci->wmask + 0x1f8, 0xff);
    }
    return true;
}

static void card_default(uint32_t *v, uint32_t what)
{
    if (*v == CARD_DEFAULT) {
        *v = what;
    }
}

static void wcn_realize(PCIDevice *pci, Error **errp)
{
    WcnState *s = WCN6855(pci);
    bool n = is_6855(s);

    if (s->device_id != PCI_DEVICE_WCN6855 && s->device_id != PCI_DEVICE_QCA6390) {
        error_setg(errp, "wcn6855: device-id must be 0x1103 (WCN6855) or 0x1101 (QCA6390)");
        return;
    }
    s->dtim = s->dtim ?: 1;
    anx_ap_options(&s->ap_opts);
    pci_config_set_device_id(pci->config, s->device_id);
    /* an OEM part, so ath11k finds a real entry for it in board-2.bin (chip id 2, board id 255) */
    card_default(&s->sub_vendor, n ? 0x17aa : 0x17cb);
    card_default(&s->sub_device, n ? 0x9309 : 0x0108);
    card_default(&s->revision, 0x01);
    card_default(&s->soc_major, 2);
    card_default(&s->soc_minor, n ? 0x11 : 0x00);
    card_default(&s->soc_sub, 0);
    card_default(&s->chip_id, n ? 2 : 0);
    card_default(&s->chip_family, 0xb);
    card_default(&s->board_id, 0xff);                   /* the generic board */
    card_default(&s->soc_id, n ? 0x400c0210 : 0x40010200);
    card_default(&s->fw_version, n ? 0x1100a3e7 : 0x10121a8a);
    pci_set_word(pci->config + PCI_SUBSYSTEM_VENDOR_ID, s->sub_vendor);
    pci_set_word(pci->config + PCI_SUBSYSTEM_ID, s->sub_device);
    pci->config[PCI_REVISION_ID] = s->revision;
    pci->config[PCI_INTERRUPT_PIN] = 0;
    if (!wcn_config_init(pci, errp)) {
        return;
    }
    s->tr_count = g_hash_table_new(NULL, NULL);
    s->soc = g_hash_table_new(NULL, NULL);
    s->ring_regs = g_hash_table_new(NULL, NULL);
    ring_layout(s);
    g_queue_init(&s->events);
    g_queue_init(&s->dl);
    for (int i = 0; i < 12; i++) {
        g_queue_init(&s->ce_tx[i]);
    }
    s->bh = qemu_bh_new_guarded(wcn_bh, s, &DEVICE(s)->mem_reentrancy_guard);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->mhi_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, mhi_reset_done, s);
    wcn_fw_create(s);
    memory_region_init_io(&s->bar0, OBJECT(s), &wcn_ops, s, "wcn6855-bar0", BAR0_SIZE);
    pci_register_bar(pci, 0, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64, &s->bar0);
    s->nic = qemu_new_nic(&wcn_net_info, &s->conf, object_get_typename(OBJECT(s)), DEVICE(s)->id,
                          &DEVICE(s)->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
    wcn_device_reset(s);
}

static void wcn_exit(PCIDevice *pci)
{
    WcnState *s = WCN6855(pci);

    wcn_tr_counts(s);
    wcn_device_reset(s);
    wcn_fw_destroy(s);
    timer_free(s->mhi_timer);
    qemu_bh_delete(s->bh);
    qemu_del_nic(s->nic);
    g_hash_table_destroy(s->soc);
    g_hash_table_destroy(s->ring_regs);
    g_hash_table_destroy(s->tr_count);
    if (pci->exp.aer_cap) {
        pcie_aer_exit(pci);
    }
    msi_uninit(pci);
    pcie_cap_exit(pci);
}

static const Property wcn_properties[] = {
    DEFINE_NIC_PROPERTIES(WcnState, conf),
    DEFINE_PROP_UINT32("device-id", WcnState, device_id, PCI_DEVICE_WCN6855),
    DEFINE_PROP_BOOL("debug", WcnState, debug, false),
    /* another card with this chip: the subsystem, the chip's version registers, the QMI capability answer */
    DEFINE_PROP_UINT32("subsystem-vendor-id", WcnState, sub_vendor, CARD_DEFAULT),
    DEFINE_PROP_UINT32("subsystem-id", WcnState, sub_device, CARD_DEFAULT),
    DEFINE_PROP_UINT32("revision", WcnState, revision, CARD_DEFAULT),
    DEFINE_PROP_UINT32("soc-major", WcnState, soc_major, CARD_DEFAULT),
    DEFINE_PROP_UINT32("soc-minor", WcnState, soc_minor, CARD_DEFAULT),
    DEFINE_PROP_UINT32("soc-sub-version", WcnState, soc_sub, CARD_DEFAULT),
    DEFINE_PROP_UINT32("chip-id", WcnState, chip_id, CARD_DEFAULT),
    DEFINE_PROP_UINT32("chip-family", WcnState, chip_family, CARD_DEFAULT),
    DEFINE_PROP_UINT32("board-id", WcnState, board_id, CARD_DEFAULT),
    DEFINE_PROP_UINT32("soc-id", WcnState, soc_id, CARD_DEFAULT),
    DEFINE_PROP_UINT32("fw-version", WcnState, fw_version, CARD_DEFAULT),
    /* everything the driver and the chip tell each other, to the log; see wcn6855_trace.c */
    DEFINE_PROP_BOOL("trace", WcnState, trace, false),
    DEFINE_PROP_UINT32("trace-limit", WcnState, trace_limit, 200),
    /* more access points than the two everyone sees, as the AX200 model's */
    DEFINE_PROP_BOOL("ap5", WcnState, ap5, false),
    DEFINE_PROP_BOOL("ap5-wpa", WcnState, ap5_wpa, false),
    DEFINE_PROP_BOOL("roam-ap", WcnState, roam_ap, false),
    DEFINE_PROP_BOOL("hidden-ap", WcnState, hidden_ap, false),
    /* off: a firmware without any optional service, no second service-ready event, US rules from the start */
    DEFINE_PROP_BOOL("services", WcnState, services, true),
    DEFINE_PROP_STRING("country", WcnState, country),
    /* the board data this machine should be given: the start of its sha256 */
    DEFINE_PROP_STRING("bdf-sha256", WcnState, bdf_want),
    /* the access points: the 802.11b protection element (bit 0 such stations are here, 1 protect, 2 long preambles) and
     * the DTIM period; the rest (ap-...) are anx_wifi_ap.h's */
    DEFINE_PROP_UINT8("erp", WcnState, erp, 0),
    DEFINE_PROP_UINT8("dtim", WcnState, dtim, 2),
    /* every Nth data frame is never acknowledged; no interrupt arrives at all */
    DEFINE_PROP_UINT32("tx-fail", WcnState, tx_fail, 0),
    DEFINE_PROP_BOOL("no-msi", WcnState, no_msi, false),
    ANX_AP_PROPS(WcnState, ap_opts),
};

/* test aids, set at run time (qom-set DEV gtk-rekey|ptk-rekey|fw-crash on) */
static bool wcn_get_false(Object *obj, Error **errp)
{
    return false;
}

/* the access point starts a group key handshake */
static void wcn_set_gtk_rekey(Object *obj, bool value, Error **errp)
{
    WcnState *s = WCN6855(obj);

    if (value && s->fw.associated) {
        bool ok = anx_ap_group_rekey(&s->fw.link);

        DBG(s, "ap: group key handshake %s", ok ? "started" : "not possible now");
    }
}

/* the access point starts a new 4-way handshake on the open link */
static void wcn_set_ptk_rekey(Object *obj, bool value, Error **errp)
{
    WcnState *s = WCN6855(obj);

    if (value && s->fw.associated) {
        bool ok = anx_ap_pairwise_rekey(&s->fw.link);

        DBG(s, "ap: pairwise rekey %s", ok ? "started" : "not possible now");
    }
}

/* the firmware asserts: a system error, with the chip in its memory dump mode until the host resets it */
static void wcn_set_fw_crash(Object *obj, bool value, Error **errp)
{
    WcnState *s = WCN6855(obj);

    if (!value || s->ee != EE_AMSS) {
        return;
    }
    DBG(s, "firmware crash asked for");
    wcn_fw_reset(s);
    s->ee = EE_RDDM;
    mhi_set_state(s, MHI_SYS_ERR);
    if (s->low[BHIE_RXVECDB / 4]) {     /* "dumped" into the host's buffers, which are left as they are */
        s->low[BHIE_RXVECSTATUS / 4] = VEC_DONE | (s->low[BHIE_RXVECDB / 4] & VEC_SEQ);
    }
    msi_raise(s, s->low[BHI_INTVEC / 4]);
}

/* the firmware stops: no answer to anything, and no crash to see either */
static void wcn_set_fw_hang(Object *obj, bool value, Error **errp)
{
    WcnState *s = WCN6855(obj);

    DBG(s, "firmware hang asked for");
    s->hung = value;
    if (!DEVICE(s)->realized) {
        s->hung_from_start = value;     /* given with -device: nothing is set up yet, and a reset must not end it */
        return;
    }
    s->hung_from_start &= value;
    wcn_kick(s);
}

static void wcn_set_replay(Object *obj, bool value, Error **errp)
{
    if (value) {
        wcn_fw_replay(WCN6855(obj));
    }
}

static char *wcn_get_mark(Object *obj, Error **errp)
{
    return g_strdup("");
}

/* a new part of the trace begins */
static void wcn_set_mark(Object *obj, const char *value, Error **errp)
{
    WcnState *s = WCN6855(obj);

    wcn_tr_counts(s);
    TR(s, "=== %s", value);
}

static void wcn_get_csa(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    visit_type_uint32(v, name, &WCN6855(obj)->csa, errp);
}

static void wcn_set_csa(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    WcnState *s = WCN6855(obj);

    if (visit_type_uint32(v, name, &s->csa, errp)) {
        wcn_fw_csa(s);
    }
}

static void wcn_instance_init(Object *obj)
{
    WcnState *s = WCN6855(obj);

    /* bit n switches simulated access point n off, as if out of range */
    object_property_add_uint32_ptr(obj, "aps-off", &s->aps_off, OBJ_PROP_FLAG_READWRITE);
    object_property_add_bool(obj, "gtk-rekey", wcn_get_false, wcn_set_gtk_rekey);
    object_property_add_bool(obj, "ptk-rekey", wcn_get_false, wcn_set_ptk_rekey);
    object_property_add_bool(obj, "fw-crash", wcn_get_false, wcn_set_fw_crash);
    object_property_add_bool(obj, "fw-hang", wcn_get_false, wcn_set_fw_hang);
    object_property_add_bool(obj, "replay", wcn_get_false, wcn_set_replay);
    object_property_add_str(obj, "trace-mark", wcn_get_mark, wcn_set_mark);
    /* the access point we are with announces a move to this channel, and goes there */
    object_property_add(obj, "csa", "uint32", wcn_get_csa, wcn_set_csa, NULL, NULL);
}

static void wcn_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = wcn_realize;
    k->exit = wcn_exit;
    k->config_write = wcn_config_write;
    k->vendor_id = 0x17cb;
    k->device_id = PCI_DEVICE_WCN6855;
    k->revision = 0x01;
    k->class_id = PCI_CLASS_NETWORK_OTHER;
    dc->desc = "Qualcomm WCN6855 / QCA6390 Wi-Fi 6E (simulated access points)";
    device_class_set_legacy_reset(dc, wcn_reset);
    device_class_set_props(dc, wcn_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo wcn_info = {
    .name = TYPE_WCN6855,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(WcnState),
    .instance_init = wcn_instance_init,
    .class_init = wcn_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { },
    },
};

static void wcn_register(void)
{
    type_register_static(&wcn_info);
}
type_init(wcn_register)
