/*
 * Intel Wireless-AC 9260 (8086:2526, M.2 card) and 9560/9462/9461 (CNVi, 8086:9df0 and others), modelled at the
 * level their driver talks to them.
 *
 * As in iwl-ax200.c, this is neither a radio nor Intel's firmware: the device answers the way the firmware
 * (iwlwifi-9260-th-b0-jf-b0-46 / iwlwifi-9000-pu-b0-jf-b0-46) does at the host interface the driver sees. The
 * 9000 family is the older generation: the driver loads the firmware itself through the FH service channel,
 * first an INIT image (NVM, calibration) and then the runtime image, it programs the RX queues (RFH) and the TX
 * rings (FH, scheduler) itself, and the TX commands, keys, stations, scans and "time events" are the older
 * versions. What the driver expects was read from the Linux driver (drivers/net/wireless/intel/iwlwifi); no code
 * was taken from it.
 *
 * Shared with the AX200 model: the access points (anx_wifi_ap.c) and the structures of iwl-ax200.h.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/cutils.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "hw/pci/pcie.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "net/net.h"
#include "net/checksum.h"
#include "qom/object.h"
#include "iwl-9000.h"
#include "anx_wifi_ap.h"

#define TYPE_IWL_9000_BASE "iwl-9000-base"
#define TYPE_IWL_9260 "iwl-9260"
#define TYPE_IWL_9560 "iwl-9560"
OBJECT_DECLARE_TYPE(Iwl9State, Iwl9Class, IWL_9000_BASE)

#define BAR0_SIZE           (16 * KiB)
#define MSIX_VECTORS        16
#define MSIX_TABLE_OFF      0x2000
#define MSIX_PBA_OFF        0x3000
#define NUM_RXQ             16
#define NUM_KEY_SLOTS       64
#define CMD_QUEUE           0           /* iwlmvm's DQA command queue */

typedef struct RxQ {
    bool valid;
    uint64_t free_ba;       /* free RBDs: le64 (buffer address | 12-bit vid) */
    uint64_t used_ba;       /* used RBDs: le32 vid */
    uint64_t stts_ba;       /* struct rb_status, closed_rb_num first */
    uint32_t size;          /* entries, power of two */
    uint32_t idx;           /* where the next RB goes back, inside the ring */
    uint32_t widx;          /* driver's write index: free RBDs up to here */
    GQueue pending;         /* GByteArray packets waiting for a free RB */
} RxQ;

typedef struct TxQ {
    bool valid;
    uint32_t rd;            /* 0..255 */
    uint32_t wr;
    uint16_t ssn;           /* the sequence number the scheduler has got to (12 bits) */
    uint8_t sta_id;
    uint8_t tid;
    bool primed;            /* not enabled yet, but its first index was written (what a driver does just before) */
} TxQ;

#define NUM_STATIONS        16
#define NUM_CTX             8

/* what the context commands told the firmware; a frame goes out only when all of it fits together */
typedef struct Station {
    bool valid;
    bool draining;
    uint8_t addr[6];
    uint8_t mac_id;
    uint32_t queues;
    bool lq_set;
    IwlLqCmd lq;
} Station;

typedef struct MacCtx {
    bool valid;
    IwlMacCtxCmd c;
} MacCtx;

typedef struct PhyCtx {
    bool valid;
    uint8_t channel;
    uint8_t band;
    uint32_t rxchain;
} PhyCtx;

typedef struct Binding {
    bool valid;
    uint32_t macs[3];
    uint32_t phy;
} Binding;

/* a key the driver gave the firmware (ADD_STA_KEY), in the slot the driver chose, or one inside a TX command */
typedef struct IwlKey9 {
    bool valid;
    uint8_t sta_id;
    uint8_t id;
    bool group;
    uint8_t key[32];
    uint64_t rx_pn;         /* group keys: the packet number the driver says was the last */
} IwlKey9;

struct Iwl9Class {
    PCIDeviceClass parent_class;
    uint32_t hw_rev;
    uint32_t rf_id;
    uint32_t lmac_err_table;
    uint32_t umac_err_table;
};

struct Iwl9State {
    PCIDevice parent_obj;
    MemoryRegion bar0;
    uint8_t regs[BAR0_SIZE];
    GHashTable *prph;
    GHashTable *sram;
    uint32_t prph_raddr, prph_waddr, mem_raddr, mem_waddr;

    /* interrupts without MSI-X: the cause table, its next entry, and causes that came while masked */
    bool ict_on;
    uint64_t ict_ba;
    uint32_t ict_idx;
    uint32_t int_masked;
    uint32_t msix_automask;             /* vectors that fired and were not armed again */
    bool chick_told;
    int64_t reset_at;                   /* ns; 0 once the device has come out of its reset */

    enum { FW_OFF, FW_LOADING, FW_BOOTING, FW_ALIVE } fw;
    uint32_t fw_chunks, fw_bytes;       /* downloaded through the service channel since the last reset */
    uint32_t boots;
    uint32_t rb_bytes;
    RxQ rxq[NUM_RXQ];
    TxQ txq[IWL_GEN1_TXQS];
    QEMUTimer *boot_timer;
    QEMUBH *bh;

    /* the firmware's tables since it booted, and what it was told on the way */
    Station sta[NUM_STATIONS];
    MacCtx mac[NUM_CTX];
    PhyCtx phy[NUM_CTX];
    Binding binding[NUM_CTX];
    bool te_active, te_tell_end;
    unsigned stale_beacons;             /* sent since the MAC context stopped matching them */
    bool paging_set, dqa_set;
    uint32_t phy_db_seen;               /* bit per section type */
    uint32_t attempt;                   /* counts transmissions, for loss= */

    /* what NVM_ACCESS_CMD reads, by section */
    uint8_t nvm_hw[64], nvm_sw[64], nvm_reg[2 * 0x520], nvm_calib[64], nvm_mac[16], nvm_phy_sku[16];

    /* scan in progress: the channels asked for, answered when scan_timer fires */
    QEMUTimer *scan_timer;
    bool scanning;
    uint32_t scan_uid;
    uint8_t scan_channels[SCAN_MAX_CHANNELS];
    bool scan_chan_probe[SCAN_MAX_CHANNELS];
    int scan_n;
    uint8_t scan_ssid[32];              /* direct_scan[0], for the hidden access point */
    uint8_t scan_ssid_len;

    /* the time event in progress: the firmware stays on the channel for an association */
    QEMUTimer *te_timer;
    IwlTimeEventNotif te;
    uint32_t te_uid;

    /* the access point the client authenticated with, and how far it got */
    const AnxAP *bss;
    bool associated;
    AnxAPLink link;
    AnxAPOptions ap_opts;
    QEMUTimer *beacon_timer;
    QEMUTimer *link_timer;
    IwlKey9 keys[NUM_KEY_SLOTS];

    /* the network behind the access points */
    NICState *nic;
    NICConf conf;

    /* properties */
    uint32_t device_id;
    uint32_t subsystem_id;
    uint32_t rf_id;
    uint32_t lmac_err_table;
    uint32_t umac_err_table;
    bool debug;
    uint32_t aps_off;                   /* test aids, as in the AX200 model */
    uint32_t max_rate;                  /* in 100 kbit/s: attempts above it are never acknowledged; 0: no limit */
    uint32_t loss;                      /* percent of the attempts at any rate that are lost */
    uint32_t eapol_delay;
    bool roam_ap;
    bool lar;
    bool ap5;
    bool hidden_ap;
    bool ap_qos_always;                 /* QoS data to a client that did not ask for it: for its padding */
    bool tx_hold;
    bool rfkill;                        /* the radio switch is off */
    bool hung;                          /* fw-hang: the firmware has stopped without a word, until a reset */
};

#define DBG(s, fmt, ...) do { \
    if ((s)->debug) { \
        qemu_log("iwl-9000: [%.3f] " fmt "\n", qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, ## __VA_ARGS__); \
    } \
} while (0)

/* what a real card or its firmware would not accept; the test scripts look for "BAD" */
#define BAD(fmt, ...) qemu_log_mask(LOG_GUEST_ERROR, "iwl-9000: BAD: " fmt, ## __VA_ARGS__)

/* ---- register file --------------------------------------------------------------------------------------- */

static uint32_t reg32(Iwl9State *s, hwaddr a)
{
    return ldl_le_p(&s->regs[a]);
}

static void set_reg32(Iwl9State *s, hwaddr a, uint32_t v)
{
    stl_le_p(&s->regs[a], v);
}

/* where the driver put the TFD ring of a queue (FH_MEM_CBBC_QUEUE) */
static uint64_t txq_base(Iwl9State *s, int q)
{
    hwaddr a = q < 16 ? FH_MEM_CBBC_0_15 + 4 * q :
               q < 20 ? FH_MEM_CBBC_16_19 + 4 * (q - 16) : FH_MEM_CBBC_20_31 + 4 * (q - 20);

    return (uint64_t)reg32(s, a) << 8;
}

/* ---- interrupts (MSI-X) ---------------------------------------------------------------------------------- */

static int cause_vector(Iwl9State *s, bool hw, int bit)
{
    uint8_t v;

    if (!hw && bit < 16) {
        v = s->regs[CSR_MSIX_RX_IVAR(bit)];
    } else {
        v = s->regs[CSR_MSIX_IVAR(hw ? bit + 16 : bit - 16)];
    }
    return v & 0x0f;
}

static uint32_t prph_read(Iwl9State *s, uint32_t addr);

/* UREG_CHICK says which kind of message the device sends; with the other kind enabled in PCI, none arrives */
static bool mode_enabled(Iwl9State *s, uint32_t mode)
{
    if (prph_read(s, UREG_CHICK) & mode) {
        return true;
    }
    if (!s->chick_told) {
        s->chick_told = true;
        BAD("%s is enabled, but UREG_CHICK is 0x%08x: no interrupts\n",
            mode == UREG_CHICK_MSIX_ENABLE ? "MSI-X" : "MSI", prph_read(s, UREG_CHICK));
    }
    return false;
}

/* MSI (or INTx) fires while an unmasked cause is pending */
static void irq_update(Iwl9State *s)
{
    PCIDevice *pd = PCI_DEVICE(s);
    bool pending = reg32(s, CSR_INT) & reg32(s, CSR_INT_MASK);

    if (msi_enabled(pd)) {
        if (pending && mode_enabled(s, UREG_CHICK_MSI_ENABLE)) {
            msi_notify(pd, 0);
        }
    } else {
        pci_set_irq(pd, pending);
    }
}

/* the device puts the cause into the ICT's next entry and interrupts */
static void ict_fire(Iwl9State *s, uint32_t bits)
{
    uint32_t le = cpu_to_le32((bits & 0xff) | ((bits >> 16) & 0xff00));

    pci_dma_write(PCI_DEVICE(s), s->ict_ba + 4 * s->ict_idx, &le, 4);
    s->ict_idx = (s->ict_idx + 1) % ICT_COUNT;
    irq_update(s);
}

/* a cause in the older scheme: the bit in CSR_INT and, when the driver turned it on, an entry in the ICT. Causes
 * that come while the driver has the interrupts masked wait, and go into one entry when it opens the mask: one
 * entry per interrupt, so the table cannot run around faster than the driver reads it */
static void raise_int(Iwl9State *s, uint32_t bits)
{
    set_reg32(s, CSR_INT, reg32(s, CSR_INT) | bits);
    DBG(s, "int 0x%08x%s%s", bits, s->ict_on ? " (ICT)" : "",
        (reg32(s, CSR_INT_MASK) & bits) ? "" : " masked");
    if (!(reg32(s, CSR_INT_MASK) & bits)) {
        s->int_masked |= bits;
    } else if (s->ict_on) {
        ict_fire(s, bits);
    } else {
        irq_update(s);
    }
}

static void int_mask_written(Iwl9State *s)
{
    uint32_t late = s->int_masked & reg32(s, CSR_INT_MASK);

    if (!s->ict_on) {
        s->int_masked = 0;
        irq_update(s);
        return;
    }
    if (late) {
        s->int_masked &= ~late;
        set_reg32(s, CSR_INT, reg32(s, CSR_INT) | late);
        ict_fire(s, late);
    }
}

static void raise_cause(Iwl9State *s, bool hw, int bit)
{
    hwaddr causes = hw ? CSR_MSIX_HW_INT_CAUSES_AD : CSR_MSIX_FH_INT_CAUSES_AD;
    hwaddr mask = hw ? CSR_MSIX_HW_INT_MASK_AD : CSR_MSIX_FH_INT_MASK_AD;
    PCIDevice *pd = PCI_DEVICE(s);
    int vec;

    if (!msix_enabled(pd)) {
        raise_int(s, hw ? BIT(bit) : bit < 16 ? CSR_INT_BIT_FH_RX :
                     bit == MSIX_FH_CAUSE_FH_ERR ? CSR_INT_BIT_HW_ERR : CSR_INT_BIT_FH_TX);
        return;
    }
    set_reg32(s, causes, reg32(s, causes) | BIT(bit));
    if (reg32(s, mask) & BIT(bit)) {
        DBG(s, "%s cause %d masked", hw ? "hw" : "fh", bit);
        return;
    }
    vec = cause_vector(s, hw, bit);
    if (s->msix_automask & BIT(vec)) {
        DBG(s, "%s cause %d: vector %d is not armed", hw ? "hw" : "fh", bit, vec);
        return;                                 /* it fires when the driver arms the vector again */
    }
    if (!mode_enabled(s, UREG_CHICK_MSIX_ENABLE)) {
        return;
    }
    DBG(s, "%s cause %d -> vector %d", hw ? "hw" : "fh", bit, vec);
    s->msix_automask |= BIT(vec);
    msix_notify(pd, vec);
}

/* CSR_MSIX_AUTOMASK_ST_AD: the device masks a vector when it fires; writing its bit arms it again, and causes that
 * came meanwhile fire at once */
static void msix_arm(Iwl9State *s, uint32_t vectors)
{
    uint32_t fh = reg32(s, CSR_MSIX_FH_INT_CAUSES_AD) & ~reg32(s, CSR_MSIX_FH_INT_MASK_AD);
    uint32_t hw = reg32(s, CSR_MSIX_HW_INT_CAUSES_AD) & ~reg32(s, CSR_MSIX_HW_INT_MASK_AD);
    uint32_t fire = 0;
    int i;

    s->msix_automask &= ~vectors;
    for (i = 0; i < 32; i++) {
        if (fh & BIT(i)) {
            fire |= BIT(cause_vector(s, false, i));
        }
        if (hw & BIT(i)) {
            fire |= BIT(cause_vector(s, true, i));
        }
    }
    fire &= vectors;
    for (i = 0; i < MSIX_VECTORS; i++) {
        if ((fire & BIT(i)) && mode_enabled(s, UREG_CHICK_MSIX_ENABLE)) {
            s->msix_automask |= BIT(i);
            msix_notify(PCI_DEVICE(s), i);
        }
    }
}

/* ---- peripheral registers and device memory (through HBUS) ---------------------------------------------- */

static uint32_t prph_read(Iwl9State *s, uint32_t addr)
{
    const uint8_t *mac = s->conf.macaddr.a;

    addr &= 0xfffff;
    switch (addr) {
    case PRPH(RFH_GEN_STATUS):
        return RXF_DMA_IDLE;                    /* the RX DMA stops at once when told to */
    case SCD_SRAM_BASE_ADDR:
        return IWL_9000_SCD_BASE;
    case WFMP_MAC_ADDR_0:
        return mac[3] | mac[2] << 8 | mac[1] << 16 | (uint32_t)mac[0] << 24;
    case WFMP_MAC_ADDR_1:
        return mac[5] | mac[4] << 8;
    }
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->prph, GUINT_TO_POINTER(addr)));
}

static uint64_t prph_read64(Iwl9State *s, uint32_t addr)
{
    return prph_read(s, addr) | (uint64_t)prph_read(s, addr + 4) << 32;
}

static void rxq_flush(Iwl9State *s, int qid);

static void rxq_drop_pending(RxQ *q)
{
    while (!g_queue_is_empty(&q->pending)) {
        g_byte_array_free(g_queue_pop_head(&q->pending), true);
    }
}

/* the driver enables RX queues: their rings were written before (RFH_Q_*), the ring and buffer sizes in DMA_CFG */
static void rfh_activate(Iwl9State *s, uint32_t active)
{
    uint32_t cfg = prph_read(s, RFH_RXF_DMA_CFG);
    uint32_t rb = (cfg >> 16) & 0xf;
    int i;

    switch (rb) {
    case 0x1: s->rb_bytes = 1 * KiB; break;
    case 0x2: s->rb_bytes = 2 * KiB; break;
    case 0x4: s->rb_bytes = 4 * KiB; break;
    case 0x8: s->rb_bytes = 8 * KiB; break;
    case 0x9: s->rb_bytes = 12 * KiB; break;
    default:  s->rb_bytes = 4 * KiB; break;
    }
    for (i = 0; i < NUM_RXQ; i++) {
        RxQ *q = &s->rxq[i];

        rxq_drop_pending(q);
        q->valid = false;
        if (!(active & BIT(i))) {
            continue;
        }
        q->free_ba = prph_read64(s, RFH_Q_FRBDCB_BA_LSB(i));
        q->used_ba = prph_read64(s, RFH_Q_URBDCB_BA_LSB(i));
        q->stts_ba = prph_read64(s, RFH_Q_URBD_STTS_WPTR_LSB(i));
        q->size = 1u << ((cfg >> 20) & 0xf);
        q->idx = q->widx = 0;
        q->valid = true;
    }
    DBG(s, "rx: queues 0x%04x active, %u RBDs, %u-byte RBs", active & 0xffff, 1u << ((cfg >> 20) & 0xf),
        s->rb_bytes);
}

static void prph_write(Iwl9State *s, uint32_t addr, uint32_t val)
{
    addr &= 0xfffff;
    g_hash_table_insert(s->prph, GUINT_TO_POINTER(addr), GUINT_TO_POINTER(val));
    if (addr == RFH_RXF_RXQ_ACTIVE) {
        rfh_activate(s, val);
    }
}

static uint32_t sram_read(Iwl9State *s, uint32_t addr)
{
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->sram, GUINT_TO_POINTER(addr)));
}

static void sram_write(Iwl9State *s, uint32_t addr, uint32_t val)
{
    g_hash_table_insert(s->sram, GUINT_TO_POINTER(addr), GUINT_TO_POINTER(val));
}

/* ---- RX: packets from the "firmware" to the host ------------------------------------------------------- */

static bool rxq_has_free(RxQ *q)
{
    return q->valid && (q->idx & (q->size - 1)) != (q->widx & (q->size - 1));
}

/* puts as many waiting packets as fit into the next free RB, ends it with the invalid-frame marker, hands it
 * back (used RBD + rb_status) and interrupts */
static void rxq_flush(Iwl9State *s, int qid)
{
    RxQ *q = &s->rxq[qid];
    PCIDevice *pd = PCI_DEVICE(s);

    while (!g_queue_is_empty(&q->pending) && rxq_has_free(q)) {
        uint32_t slot = q->idx & (q->size - 1);
        uint64_t bd = 0;
        uint64_t buf;
        uint32_t vid, off = 0;
        uint8_t le[8];

        pci_dma_read(pd, q->free_ba + slot * 8, &bd, 8);
        bd = le64_to_cpu(bd);
        buf = bd & ~0xfffULL;
        vid = bd & 0xfff;

        while (!g_queue_is_empty(&q->pending)) {
            GByteArray *pkt = g_queue_peek_head(&q->pending);
            uint32_t need = ROUND_UP(pkt->len, FH_RSCSR_FRAME_ALIGN);

            if (off + need > s->rb_bytes) {
                if (off == 0) {
                    BAD("packet of %u bytes does not fit an RB of %u\n",
                                  pkt->len, s->rb_bytes);
                    g_byte_array_free(g_queue_pop_head(&q->pending), true);
                    continue;
                }
                break;
            }
            pci_dma_write(pd, buf + off, pkt->data, pkt->len);
            off += need;
            g_byte_array_free(g_queue_pop_head(&q->pending), true);
        }
        if (off + 4 <= s->rb_bytes) {
            stl_le_p(le, FH_RSCSR_FRAME_INVALID);
            pci_dma_write(pd, buf + off, le, 4);
        }
        stl_le_p(le, vid);
        pci_dma_write(pd, q->used_ba + slot * 4, le, 4);
        q->idx = (q->idx + 1) & (q->size - 1);  /* drivers mask it, so whether a card wraps here is not known */
        stw_le_p(le, q->idx);           /* closed_rb_num */
        stw_le_p(le + 2, q->idx);       /* closed_fr_num */
        pci_dma_write(pd, q->stts_ba, le, 4);
        DBG(s, "rxq %d: rb vid %u, %u bytes, closed %u", qid, vid, off, q->idx);
        raise_cause(s, false, qid);
    }
}

/* a packet as the driver reads it: le32 len_n_flags (length of header + payload, queue in bits 16..),
 * then the 4-byte command header (cmd, group, sequence) and the payload */
static void rx_packet(Iwl9State *s, int qid, uint8_t group, uint8_t cmd, uint16_t seq, const void *data,
                      size_t len)
{
    GByteArray *pkt;
    uint8_t hdr[8];

    if (s->hung) {
        return;
    }
    pkt = g_byte_array_sized_new(8 + len);
    stl_le_p(hdr, (4 + len) | ((uint32_t)qid << FH_RSCSR_RXQ_POS));
    hdr[4] = cmd;
    hdr[5] = group;
    stw_le_p(hdr + 6, seq);
    g_byte_array_append(pkt, hdr, 8);
    if (len) {
        g_byte_array_append(pkt, data, len);
    }
    g_queue_push_tail(&s->rxq[qid].pending, pkt);
    rxq_flush(s, qid);
}

static void notify(Iwl9State *s, uint8_t group, uint8_t cmd, const void *data, size_t len)
{
    DBG(s, "notif %02x.%02x len %zu", group, cmd, len);
    rx_packet(s, 0, group, cmd, SEQ_RX_FRAME, data, len);
}

/* ---- firmware download and boot --------------------------------------------------------------------------- */

static void fw_reset(Iwl9State *s)
{
    int i;

    timer_del(s->boot_timer);
    timer_del(s->scan_timer);
    timer_del(s->te_timer);
    timer_del(s->beacon_timer);
    timer_del(s->link_timer);
    s->scanning = false;
    s->bss = NULL;
    s->associated = false;
    memset(&s->link, 0, sizeof(s->link));
    memset(s->keys, 0, sizeof(s->keys));
    memset(s->sta, 0, sizeof(s->sta));
    memset(s->mac, 0, sizeof(s->mac));
    memset(s->phy, 0, sizeof(s->phy));
    memset(s->binding, 0, sizeof(s->binding));
    s->te_active = s->paging_set = s->dqa_set = false;
    s->phy_db_seen = 0;
    s->hung = false;
    s->fw = FW_OFF;
    s->fw_chunks = s->fw_bytes = 0;
    for (i = 0; i < NUM_RXQ; i++) {
        rxq_drop_pending(&s->rxq[i]);
        s->rxq[i].valid = false;
        s->rxq[i].idx = s->rxq[i].widx = 0;
    }
    for (i = 0; i < IWL_GEN1_TXQS; i++) {
        s->txq[i] = (TxQ){};
    }
}

/* the driver started the service channel: one chunk of a firmware section goes from host memory to the device's
 * (here it is only read, to see that the address is good), and the "done" interrupt tells the driver to go on */
static void fw_load_chunk(Iwl9State *s)
{
    uint32_t dst = reg32(s, FH_SRVC_CHNL_SRAM_ADDR_REG);
    uint32_t ctrl1 = reg32(s, FH_TFDIB_CTRL1_REG(FH_SRVC_CHNL));
    uint64_t src = reg32(s, FH_TFDIB_CTRL0_REG(FH_SRVC_CHNL)) | (uint64_t)(ctrl1 >> 28) << 32;
    uint32_t len = ctrl1 & 0x0fffffff;
    g_autofree uint8_t *buf = g_malloc(MAX(len, 1));

    if (len == 0 || len > 0x20000) {
        BAD("firmware chunk of %u bytes\n", len);
        return;
    }
    if (pci_dma_read(PCI_DEVICE(s), src, buf, len) != MEMTX_OK) {
        BAD("firmware chunk at 0x%" PRIx64 " is not memory\n", src);
    }
    if (s->fw_chunks == 0) {
        DBG(s, "firmware download starts (first chunk %u bytes for 0x%08x)", len, dst);
    }
    s->fw = FW_LOADING;
    s->fw_chunks++;
    s->fw_bytes += len;
    raise_cause(s, false, MSIX_FH_CAUSE_D2S_CH0);
}

static void fw_start(Iwl9State *s)
{
    if (s->fw != FW_LOADING) {
        BAD("CPU2 said to be loaded, but nothing was downloaded\n");
        return;
    }
    DBG(s, "firmware downloaded: %u chunks, %u bytes; booting", s->fw_chunks, s->fw_bytes);
    s->fw = FW_BOOTING;
    /* the firmware takes a few milliseconds to come up on the real card */
    timer_mod(s->boot_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 5);
}

static void fw_booted(void *opaque)
{
    Iwl9State *s = opaque;
    IwlAliveNtfV3 alive = {};

    s->fw = FW_ALIVE;
    s->boots++;
    /* the command queue is the driver's from now on; its first command follows the ALIVE */
    s->txq[CMD_QUEUE] = (TxQ){ .valid = true };
    alive.status = cpu_to_le16(IWL_ALIVE_STATUS_OK);
    alive.lmac.ucode_major = cpu_to_le32(46);
    alive.lmac.error_event_table_ptr = cpu_to_le32(s->lmac_err_table);
    alive.lmac.scd_base_ptr = cpu_to_le32(IWL_9000_SCD_BASE);
    alive.umac.umac_major = cpu_to_le32(46);
    alive.umac.error_info_addr = cpu_to_le32(s->umac_err_table);
    DBG(s, "firmware alive (boot %u)", s->boots);
    raise_cause(s, true, MSIX_HW_CAUSE_ALIVE);
    notify(s, LEGACY_GROUP, UCODE_ALIVE_NTFY, &alive, sizeof(alive));
}

/* ---- commands --------------------------------------------------------------------------------------------- */

static void respond(Iwl9State *s, const IwlHcmd *c, const void *data, size_t len)
{
    rx_packet(s, 0, c->group, c->cmd, c->seq, data, len);
}

static void respond_status(Iwl9State *s, const IwlHcmd *c, uint32_t status)
{
    uint32_t st = cpu_to_le32(status);

    respond(s, c, &st, 4);
}

/* ---- frames from the air ---------------------------------------------------------------------------------- */

/* 1 Mb/s CCK on 2.4 GHz, 6 Mb/s OFDM on 5 GHz, antenna A: the version-1 rate format of this firmware */
static uint32_t legacy_rate_v1(int channel)
{
    return RATE_MCS_ANT_A_V1 | (channel <= 14 ? RATE_MCS_CCK_MSK_V1 | IWL_RATE_1M_PLCP : IWL_RATE_6M_PLCP);
}

/* a rate in the version-1 format in 100 kbit/s; 0 if it is none (HT and VHT rates count as the rate they start at) */
static unsigned rate_v1_100k(uint32_t r)
{
    static const struct { uint8_t plcp; uint16_t rate; } ofdm[] = {
        { 13, 60 }, { 15, 90 }, { 5, 120 }, { 7, 180 }, { 9, 240 }, { 11, 360 }, { 1, 480 }, { 3, 540 },
    };
    unsigned i, plcp = r & 0xff;

    if (r & RATE_MCS_HT_VHT_MSK_V1) {
        return 65;
    }
    if (r & RATE_MCS_CCK_MSK_V1) {
        return plcp == 10 || plcp == 20 || plcp == 55 || plcp == 110 ? plcp : 0;
    }
    for (i = 0; i < ARRAY_SIZE(ofdm); i++) {
        if (ofdm[i].plcp == plcp) {
            return ofdm[i].rate;
        }
    }
    return 0;
}

/* an 802.11 frame (no FCS) as the firmware hands it to the host: REPLY_RX_MPDU_CMD, 48-byte descriptor */
static void rx_mpdu(Iwl9State *s, const uint8_t *frame, size_t len, int channel, int rssi, uint32_t extra_status)
{
    g_autofree uint8_t *p = g_malloc0(IWL_RX_DESC_SIZE_V1 + len + 2);
    IwlRxMpduDesc *d = (IwlRxMpduDesc *)p;
    unsigned hdrlen = (frame[0] & 0x0c) == 0x08 ? anx_ap_header_len(frame) : 24, front, pad;

    /* the firmware aligns the payload: 2 bytes after the MAC header, and after the CCMP header where it decrypted */
    front = hdrlen + ((extra_status & IWL_RX_MPDU_STATUS_DECRYPTED) ? 8 : 0);
    pad = front & 3;
    d->mpdu_len = cpu_to_le16(len + pad);
    d->mac_flags2 = ((hdrlen / 2) & IWL_RX_MPDU_MFLG2_HDR_LEN_MASK) | (pad ? IWL_RX_MPDU_MFLG2_PAD : 0);
    memcpy(p + IWL_RX_DESC_SIZE_V1, frame, MIN(front, len));
    if (len > front) {
        memcpy(p + IWL_RX_DESC_SIZE_V1 + front + pad, frame + front, len - front);
    }
    d->mac_phy_band = (channel <= 14 ? PHY_BAND_24 : PHY_BAND_5) << 6;
    d->status = cpu_to_le32(IWL_RX_MPDU_STATUS_CRC_OK | IWL_RX_MPDU_STATUS_OVERRUN_OK | extra_status);
    d->reorder_data = cpu_to_le32(IWL_RX_REORDER_DATA_INVALID_BAID << 24);
    d->rate_n_flags = cpu_to_le32(legacy_rate_v1(channel));
    d->energy_a = -rssi;
    d->energy_b = -rssi;
    d->channel = channel;
    d->gp2_on_air_rise = cpu_to_le32(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
    d->tsf_on_air_rise = cpu_to_le64(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
    rx_packet(s, 0, LEGACY_GROUP, REPLY_RX_MPDU_CMD, SEQ_RX_FRAME, p, IWL_RX_DESC_SIZE_V1 + len + pad);
}

/* ---- the air: the access point at the other end ------------------------------------------------------------ */

/* the key the firmware decrypts with: a group key by its number, or the pairwise one */
static IwlKey9 *key_find(Iwl9State *s, bool group, uint32_t id)
{
    int i;

    for (i = 0; i < NUM_KEY_SLOTS; i++) {
        IwlKey9 *k = &s->keys[i];

        if (k->valid && k->group == group && (!group || k->id == id)) {
            return k;
        }
    }
    return NULL;
}

static bool ap_is_off(Iwl9State *s, const AnxAP *ap)
{
    int n;

    for (n = 0; ap && n < ANX_AP_COUNT && n < 32; n++) {
        if (anx_ap(n) == ap) {
            if ((n == 2 && !s->roam_ap) || (n == 3 && !s->ap5) || (n == 4 && !s->hidden_ap)) {
                return true;                    /* the extra access points exist only when asked for */
            }
            return s->aps_off & (1u << n);
        }
    }
    return false;
}

static void ap_send(Iwl9State *s, uint8_t *frame, size_t len, uint32_t extra_status)
{
    if (ap_is_off(s, s->bss)) {
        return;
    }
    rx_mpdu(s, frame, len, s->bss->channel, s->bss->rssi, extra_status);
    if (anx_ap_retry(frame)) {
        rx_mpdu(s, frame, len, s->bss->channel, s->bss->rssi, extra_status);    /* the same frame once more */
    }
}

static void ap_beacon(void *opaque)
{
    Iwl9State *s = opaque;
    uint8_t frame[ANX_AP_MGMT_MAX];

    if (!s->bss) {
        return;
    }
    ap_send(s, frame, anx_ap_beacon(s->bss, frame), 0);
    for (int i = 0; i < NUM_CTX && s->associated; i++) {
        /* what the beacons ask for may change: a second is enough to notice */
        const IwlMacCtxCmd *m = &s->mac[i].c;

        if (!s->mac[i].valid || !m->is_assoc || !(le32_to_cpu(m->protection_flags) & BIT(3)) == !s->ap_opts.protect ||
            s->bss->channel > 14) {
            s->stale_beacons = 0;
        } else if (++s->stale_beacons == 10) {
            BAD("the access point turned protection %s a second ago, the MAC context does not say so\n",
                s->ap_opts.protect ? "on" : "off");
        }
        break;
    }
    timer_mod(s->beacon_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 102400);
}

static void ap_send_packet(Iwl9State *s, const uint8_t *eth, size_t len);

static void ap_send_eapol(void *opaque, const uint8_t *eapol, size_t len)
{
    Iwl9State *s = opaque;
    g_autofree uint8_t *eth = g_malloc(14 + len);
    g_autofree uint8_t *frame = g_malloc(14 + len + ANX_AP_DATA_ROOM);
    size_t n;

    memcpy(eth, s->link.sta, 6);
    memcpy(eth + 6, s->bss->bssid, 6);
    stw_be_p(eth + 12, ETH_TYPE_EAPOL);
    memcpy(eth + 14, eapol, len);
    if (anx_ap_port_open(&s->link)) {
        DBG(s, "ap: eapol %zu bytes to the client, protected", len);
        ap_send_packet(s, eth, 14 + len);
        return;
    }
    n = anx_ap_data_frame(&s->link, eth, 14 + len, false, false, frame);
    DBG(s, "ap: eapol %zu bytes to the client", len);
    ap_send(s, frame, n, 0);
}

/* a packet to the client: the firmware decrypts it with the installed key and hands it up with the CCMP header
 * still there, the MIC gone and the status saying so */
static void ap_send_packet(Iwl9State *s, const uint8_t *eth, size_t len)
{
    g_autofree uint8_t *frame = g_malloc(len + ANX_AP_DATA_ROOM);
    bool protect = s->bss->password != NULL;
    bool group = eth[0] & 1;
    uint32_t status = 0;
    size_t n;

    if (!s->associated || !anx_ap_port_open(&s->link)) {
        return;                                 /* the port opens once the keys are agreed */
    }
    n = anx_ap_data_frame(&s->link, eth, len, protect, true, frame);
    if (!n) {
        return;
    }
    if (protect) {
        IwlKey9 *k = key_find(s, group, frame[anx_ap_header_len(frame) + 3] >> 6);
        const uint8_t *tk = group ? s->link.gtk : anx_ap_tk(&s->link);

        if (!k || memcmp(k->key, tk, 16)) {
            DBG(s, "rx: %s frame dropped, %s", group ? "group" : "unicast", k ? "MIC failure" : "no key");
            return;
        }
        if (group) {
            const uint8_t *h = frame + anx_ap_header_len(frame);
            uint64_t pn = h[0] | h[1] << 8 | (uint64_t)ldl_le_p(h + 4) << 16;

            if (pn <= k->rx_pn) {
                DBG(s, "rx: group frame dropped, its number 0x%" PRIx64 " is not above 0x%" PRIx64, pn, k->rx_pn);
                return;
            }
            k->rx_pn = pn;
        }
        n -= IEEE80211_CCMP_MIC_LEN;
        status = IWL_RX_MPDU_STATUS_SEC_CCM | IWL_RX_MPDU_STATUS_DECRYPTED | IWL_RX_MPDU_STATUS_MIC_OK;
    }
    DBG(s, "ap: %zu-byte %s packet to the client, type 0x%04x%s%s", len, group ? "group" : "unicast",
        lduw_be_p(eth + 12), protect ? ", decrypted with the installed key" : "",
        protect && group ? (s->link.gtk_idx == 2 ? " 2" : " 1") : "");
    ap_send(s, frame, n, status);
}

/* no answer to four repeats of a key agreement message: the access point lets the client go */
static void ap_gone(void *opaque, uint16_t reason)
{
    Iwl9State *s = opaque;
    uint8_t out[ANX_AP_MGMT_MAX];

    if (s->bss) {
        ap_send(s, out, anx_ap_deauth(s->bss, s->link.sta, reason, out), 0);
    }
}

static void ap_link_start(void *opaque)
{
    Iwl9State *s = opaque;
    uint8_t sta[6];

    if (s->associated) {
        /* the link is cleared before the address is taken in: pass a copy */
        memcpy(sta, s->link.sta, 6);
        anx_ap_link_start(&s->link, s->bss, sta, ap_send_eapol, s);
        s->link.gone = ap_gone;
        s->link.qos |= s->ap_qos_always;
    }
}

static void ap_leave(Iwl9State *s)
{
    timer_del(s->beacon_timer);
    timer_del(s->link_timer);
    s->bss = NULL;
    s->associated = false;
    memset(&s->link, 0, sizeof(s->link));
}

static void ap_rx_mgmt(Iwl9State *s, const uint8_t *f, size_t len)
{
    const AnxAP *ap = anx_ap_by_bssid(f + 4);
    const uint8_t *sta = f + 10;
    uint8_t out[ANX_AP_MGMT_MAX];
    uint16_t alg;
    size_t n;
    int i;

    switch (f[0] & 0xfc) {
    case 0x40:                                  /* probe request: every access point whose name it asks for */
        for (i = 0; i < ANX_AP_COUNT; i++) {
            const AnxAP *a = anx_ap(i);
            const uint8_t *ie = f + 24;

            if ((ap && ap != a) || ap_is_off(s, a)) {
                continue;
            }
            if (a->hidden && (len < 26 || ie[0] != 0 || !ie[1])) {
                continue;
            }
            if (len >= 26 && ie[0] == 0 && ie[1] &&
                (ie[1] != strlen(a->ssid) || memcmp(ie + 2, a->ssid, ie[1]))) {
                continue;
            }
            n = anx_ap_probe_response(a, sta, out);
            rx_mpdu(s, out, n, a->channel, a->rssi, 0);
        }
        break;
    case 0xb0:                                  /* authentication: open system only */
        if (!ap || len < 30 || lduw_le_p(f + 26) != 1) {
            break;
        }
        alg = lduw_le_p(f + 24);
        if (s->bss != ap || memcmp(s->link.sta, sta, 6)) {
            ap_leave(s);
            s->bss = ap;
            memcpy(s->link.sta, sta, 6);
            ap_beacon(s);
        }
        DBG(s, "ap %s: authentication (algorithm %u) from %02x:%02x:%02x:%02x:%02x:%02x", ap->ssid, alg,
            sta[0], sta[1], sta[2], sta[3], sta[4], sta[5]);
        n = anx_ap_auth_response(ap, sta, alg, alg == 0 ? 0 : 13 /* algorithm not supported */, out);
        ap_send(s, out, n, 0);
        break;
    case 0x00:                                  /* (re)association request */
    case 0x20:
        if (!ap || ap != s->bss) {
            break;
        }
        alg = anx_ap_assoc_request(ap, f, len);
        DBG(s, "ap %s: association, status %u", ap->ssid, alg);
        n = anx_ap_assoc_response(ap, sta, (f[0] & 0xfc) == 0x20, alg, out);
        s->associated = alg == 0;
        ap_send(s, out, n, 0);
        if (alg) {
            break;
        }
        timer_mod(s->link_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->eapol_delay);
        break;
    case 0xa0:                                  /* disassociation, deauthentication */
    case 0xc0:
        if (ap && ap == s->bss) {
            DBG(s, "ap %s: the client left (reason %u)", ap->ssid, len >= 26 ? lduw_le_p(f + 24) : 0);
            ap_leave(s);
        }
        break;
    }
}

/* the TCP or UDP checksum, which the driver leaves to the firmware when it sets L4_EN (it zeroes the field) */
static void l4_checksum(uint8_t *eth, size_t len)
{
    uint8_t *ip = eth + 14, *l4;
    size_t l4len;
    uint32_t sum;
    uint16_t csum;
    uint8_t proto;
    unsigned off;

    if (len < 14 + 20) {
        return;
    }
    switch (lduw_be_p(eth + 12)) {
    case 0x0800:
        proto = ip[9];
        l4 = ip + (ip[0] & 0xf) * 4;
        l4len = lduw_be_p(ip + 2) - (ip[0] & 0xf) * 4;
        sum = net_checksum_add(8, ip + 12);
        break;
    case 0x86dd:
        if (len < 14 + 40) {
            return;
        }
        proto = ip[6];
        l4 = ip + 40;
        l4len = lduw_be_p(ip + 4);
        sum = net_checksum_add(32, ip + 8);
        break;
    default:
        return;
    }
    off = proto == 6 ? 16 : proto == 17 ? 6 : 0;
    if (!off || l4 + l4len > eth + len || l4len < off + 2) {
        return;
    }
    stw_be_p(l4 + off, 0);
    sum += proto + l4len + net_checksum_add(l4len, l4);
    csum = net_checksum_finish(sum);
    stw_be_p(l4 + off, (proto == 17 && !csum) ? 0xffff : csum);
}

/* a data frame the client sent; KEY: what the firmware encrypted it with; CSUM: the firmware was to fill in the
 * TCP/UDP checksum */
static void ap_rx_data(Iwl9State *s, const uint8_t *f, size_t len, const IwlKey9 *key, bool csum)
{
    g_autofree uint8_t *eth = g_malloc(len);
    size_t n;

    if (!s->associated || s->link.state < 0) {
        return;
    }
    if ((f[1] & 0x40) && (!key || (s->link.state < 2 && !s->link.rekey) ||
                          memcmp(key->key, anx_ap_tk(&s->link), 16))) {
        DBG(s, "ap: protected frame it cannot decrypt (the client's key is not the agreed one)");
        return;
    }
    n = anx_ap_data_to_eth(&s->link, f, len, false, eth);
    if (n < 14) {
        return;                                 /* null data and such: nothing for the network */
    }
    if (lduw_be_p(eth + 12) == ETH_TYPE_EAPOL) {
        int r = anx_ap_eapol(&s->link, eth + 14, n - 14);

        DBG(s, "ap: eapol %zu bytes from the client: %s", n - 14,
            r == 3 ? "new pairwise key in use" : r == 2 ? "new group key in use" : r > 0 ? "keys agreed" :
            r < 0 ? "refused" : "go on");
        return;
    }
    if (!anx_ap_port_open(&s->link)) {
        return;                                 /* the port is closed until the keys are agreed */
    }
    if (csum) {
        l4_checksum(eth, n);
    }
    DBG(s, "ap: %zu-byte packet from the client, type 0x%04x%s%s", n, lduw_be_p(eth + 12),
        (f[1] & 0x40) ? ", encrypted by the firmware" : "", csum ? ", L4 checksum filled in" : "");
    qemu_send_packet(qemu_get_queue(s->nic), eth, n);
    if (anx_ap_echoes(eth)) {
        ap_send_packet(s, eth, n);              /* the access point repeats a client's broadcast to its network */
    }
}

static void ap_rx(Iwl9State *s, const uint8_t *f, size_t len, const IwlKey9 *key, bool csum)
{
    if (ap_is_off(s, anx_ap_by_bssid(f + 4))) {
        return;
    }
    switch (f[0] & 0x0c) {
    case 0x00:
        ap_rx_mgmt(s, f, len);
        break;
    case 0x08:
        ap_rx_data(s, f, len, key, csum);
        break;
    }
}

/* ---- scan -------------------------------------------------------------------------------------------------- */

static void scan_done(void *opaque)
{
    Iwl9State *s = opaque;
    IwlUmacScanComplete c = {};
    int i, n;

    if (!s->scanning) {
        return;
    }
    /* every access point on a channel that was asked for answers: its beacon (the probe response would
     * carry the same elements) */
    for (n = 0; n < ANX_AP_COUNT; n++) {
        const AnxAP *ap = anx_ap(n);
        uint8_t frame[ANX_AP_MGMT_MAX];
        size_t len;

        for (i = 0; i < s->scan_n; i++) {
            if (s->scan_channels[i] == ap->channel) {
                break;
            }
        }
        if (i == s->scan_n || ap_is_off(s, ap)) {
            continue;
        }
        if (ap->hidden && s->scan_chan_probe[i] && s->scan_ssid_len == strlen(ap->ssid) &&
            !memcmp(s->scan_ssid, ap->ssid, s->scan_ssid_len)) {
            len = anx_ap_probe_response(ap, s->link.sta[0] ? s->link.sta : s->conf.macaddr.a, frame);
            DBG(s, "scan: %s on channel %d answers the directed probe", ap->ssid, ap->channel);
        } else {
            len = anx_ap_beacon(ap, frame);
            DBG(s, "scan: %s on channel %d%s", ap->ssid, ap->channel, ap->hidden ? " (beacon without its name)" : "");
        }
        rx_mpdu(s, frame, len, ap->channel, ap->rssi, 0);
    }
    s->scanning = false;
    c.uid = cpu_to_le32(s->scan_uid);
    c.last_schedule = 1;
    c.last_iter = 1;
    c.status = IWL_SCAN_OFFLOAD_COMPLETED;
    notify(s, LEGACY_GROUP, SCAN_COMPLETE_UMAC, &c, sizeof(c));
}

/* SCAN_REQ_UMAC, version 8: the channels follow the 52-byte header, the directed SSIDs sit in the "tail" after
 * room for all 52 channels the firmware supports */
static uint32_t nvm_channel_flags(int idx);

static void cmd_scan_req(Iwl9State *s, const IwlHcmd *c)
{
    uint16_t flags;
    int i, n;

    if (c->len < SCAN_V8_CHANNELS_OFF + SCAN_V8_NUM_CHANNELS * 8) {
        BAD("scan request of %u bytes\n", c->len);
        respond_status(s, c, 1);
        return;
    }
    s->scan_uid = ldl_le_p(c->data + SCAN_V8_UID_OFF);
    flags = lduw_le_p(c->data + SCAN_V8_GEN_FLAGS_OFF);
    for (i = 0; i < NUM_CTX; i++) {
        if (s->mac[i].valid && s->mac[i].c.is_assoc && (!ldl_le_p(c->data + SCAN_V8_MAX_OUT_OFF) ||
                                                        !ldl_le_p(c->data + SCAN_V8_SUSPEND_OFF))) {
            BAD("scan while associated without a limit for the time away from the access point's channel\n");
        }
    }
    n = c->data[SCAN_V8_COUNT_OFF];
    s->scan_n = 0;
    for (i = 0; i < n && i < SCAN_V8_NUM_CHANNELS; i++) {
        uint32_t off = SCAN_V8_CHANNELS_OFF + i * 8;

        uint8_t ch = c->data[off + 4];
        uint32_t f = nvm_channel_flags(ch <= 14 ? ch - 1 : 14 + (ch - 36) / 4);

        if (!(f & NVM_CHANNEL_VALID)) {
            BAD("scan of channel %u, which the NVM does not have\n", ch);
        }
        /* the SSID bitmap (bit 0: direct_scan[0]); drivers set it on every channel, and the firmware only listens
         * where the NVM does not say "active" */
        s->scan_chan_probe[s->scan_n] = (ldl_le_p(c->data + off) & 1) && (f & NVM_CHANNEL_ACTIVE) &&
                                        !(flags & SCAN_V8_GEN_FLAGS_PASSIVE);
        s->scan_channels[s->scan_n++] = c->data[off + 4];
    }
    s->scan_ssid_len = 0;
    if (c->len >= SCAN_V8_DIRECT_SSID_OFF + 34 && c->data[SCAN_V8_DIRECT_SSID_OFF] == 0 &&
        c->data[SCAN_V8_DIRECT_SSID_OFF + 1] <= 32) {
        s->scan_ssid_len = c->data[SCAN_V8_DIRECT_SSID_OFF + 1];
        memcpy(s->scan_ssid, c->data + SCAN_V8_DIRECT_SSID_OFF + 2, s->scan_ssid_len);
    }
    DBG(s, "scan uid %u: %d channels%s", s->scan_uid, s->scan_n, s->scan_ssid_len ? ", with a directed SSID" : "");
    s->scanning = true;
    respond_status(s, c, 0);
    timer_mod(s->scan_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 20 + s->scan_n);
}

static void cmd_scan_abort(Iwl9State *s, const IwlHcmd *c)
{
    respond_status(s, c, 0);
    if (s->scanning) {
        IwlUmacScanComplete n = {};

        timer_del(s->scan_timer);
        s->scanning = false;
        n.uid = cpu_to_le32(s->scan_uid);
        n.status = IWL_SCAN_OFFLOAD_ABORTED;
        notify(s, LEGACY_GROUP, SCAN_COMPLETE_UMAC, &n, sizeof(n));
    }
}

/* ---- NVM, calibration --------------------------------------------------------------------------------------- */

/* 2.4 GHz 1..14, then 5 GHz 36..181 in steps of 4: the "extended" NVM channel list (51 entries) */
static uint32_t nvm_channel_flags(int idx)
{
    const uint32_t base = NVM_CHANNEL_VALID | NVM_CHANNEL_IBSS | NVM_CHANNEL_ACTIVE | NVM_CHANNEL_20MHZ |
                          NVM_CHANNEL_40MHZ;
    int ch;

    /* without "active" the card may listen on a channel, not send a probe request: the world's 12, 13 and the radar
     * channels */
    if (idx < 14) {
        return idx == 13 ? 0 : idx >= 11 ? base & ~NVM_CHANNEL_ACTIVE : base;   /* 14 is Japan-only 802.11b: off */
    }
    ch = 36 + (idx - 14) * 4;
    if ((ch >= 36 && ch <= 64) || (ch >= 100 && ch <= 144) || (ch >= 149 && ch <= 165)) {
        uint32_t f = base | NVM_CHANNEL_80MHZ | NVM_CHANNEL_160MHZ;

        if (ch >= 52 && ch <= 144) {
            f |= NVM_CHANNEL_RADAR;
            f &= ~NVM_CHANNEL_ACTIVE;
        }
        if (ch >= 149) {
            f &= ~NVM_CHANNEL_160MHZ;
        }
        return f;
    }
    return 0;
}

/* the sections a 9000's NVM has, with what drivers take from them: the NVM version and the number of MAC
 * addresses (SW), the radio (PHY_SKU), the channels and whether the firmware wants a country (REGULATORY), the
 * MAC address again (MAC_OVERRIDE) */
static void nvm_build(Iwl9State *s)
{
    int i;

    memset(s->nvm_hw, 0, sizeof(s->nvm_hw));
    stw_le_p(s->nvm_hw + 2 * 0x0a, s->subsystem_id);
    memset(s->nvm_sw, 0, sizeof(s->nvm_sw));
    stl_le_p(s->nvm_sw, NVM_VERSION_JF);
    stl_le_p(s->nvm_sw + 2 * 3, 1);
    memset(s->nvm_calib, 0, sizeof(s->nvm_calib));
    memset(s->nvm_reg, 0, sizeof(s->nvm_reg));
    for (i = 0; i < IWL_NVM_NUM_CHANNELS_EXT; i++) {
        stw_le_p(s->nvm_reg + 2 * i, nvm_channel_flags(i));
    }
    stw_le_p(s->nvm_reg + 2 * NVM_LAR_OFFSET_OLD, s->lar ? NVM_LAR_ENABLED : 0);
    memset(s->nvm_mac, 0, sizeof(s->nvm_mac));
    memcpy(s->nvm_mac + 2, s->conf.macaddr.a, 6);
    memset(s->nvm_phy_sku, 0, sizeof(s->nvm_phy_sku));
    /* antennas for TX and RX (bits 24..31): A and B, or A alone with the JF1 radio (9461, 9462); then the radio's
     * type, step and dash as its RF id has them */
    stl_le_p(s->nvm_phy_sku, ((reg32(s, CSR_HW_RF_ID) >> 12) == (IWL_JF1_RF_ID >> 12) ? 0x11000000 : 0x33000000) |
                             (reg32(s, CSR_HW_RF_ID) & 0x00ffffff));
    stl_le_p(s->nvm_phy_sku + 4, NVM_MAC_SKU_FLAGS_BAND_2_4_ENABLED | NVM_MAC_SKU_FLAGS_BAND_5_2_ENABLED |
                                 NVM_MAC_SKU_FLAGS_802_11N_ENABLED | NVM_MAC_SKU_FLAGS_802_11AC_ENABLED);
}

static void cmd_nvm_access(Iwl9State *s, const IwlHcmd *c)
{
    IwlNvmAccessCmd a = {};
    uint8_t r[8 + 2048];
    const uint8_t *sec = NULL;
    uint32_t size = 0, off, n = 0, status = 0;

    memcpy(&a, c->data, MIN(c->len, sizeof(a)));
    off = le16_to_cpu(a.offset);
    switch (le16_to_cpu(a.type)) {
    case NVM_SECTION_TYPE_HW_9000: sec = s->nvm_hw; size = sizeof(s->nvm_hw); break;
    case NVM_SECTION_TYPE_SW: sec = s->nvm_sw; size = sizeof(s->nvm_sw); break;
    case NVM_SECTION_TYPE_REGULATORY: sec = s->nvm_reg; size = sizeof(s->nvm_reg); break;
    case NVM_SECTION_TYPE_CALIBRATION: sec = s->nvm_calib; size = sizeof(s->nvm_calib); break;
    case NVM_SECTION_TYPE_MAC_OVERRIDE: sec = s->nvm_mac; size = sizeof(s->nvm_mac); break;
    case NVM_SECTION_TYPE_PHY_SKU: sec = s->nvm_phy_sku; size = sizeof(s->nvm_phy_sku); break;
    }
    if (a.op_code == 1) {
        DBG(s, "NVM write to section %u ignored", le16_to_cpu(a.type));
    } else if (!sec || off >= size) {
        status = 1;                             /* READ_NVM_CHUNK_NOT_VALID_ADDRESS */
    } else {
        n = MIN(MIN(le16_to_cpu(a.length), size - off), sizeof(r) - 8);
        memcpy(r + 8, sec + off, n);
    }
    stw_le_p(r, off);
    stw_le_p(r + 2, n);
    stw_le_p(r + 4, le16_to_cpu(a.type));
    stw_le_p(r + 6, status);
    DBG(s, "NVM section %u offset %u: %s%u bytes", le16_to_cpu(a.type), off, status ? "none, " : "", n);
    respond(s, c, r, 8 + n);
}

/* the INIT image calibrates when told the PHY configuration: it hands the results to the driver (which gives them
 * to the runtime image later) and says it is done. The runtime image takes the same command; saying "done" again
 * there is harmless, and which image runs is not visible at this interface. */
static void cmd_phy_cfg(Iwl9State *s, const IwlHcmd *c)
{
    /* the driver insists on getting all four kinds of result, the per-channel-group ones with one group (0) */
    static const uint8_t types[] = { IWL_PHY_DB_CFG, IWL_PHY_DB_CALIB_NCH, IWL_PHY_DB_CALIB_CHG_PAPD,
                                     IWL_PHY_DB_CALIB_CHG_TXP };
    uint8_t n[4 + 16] = {};
    uint32_t zero = 0;
    int i;

    respond_status(s, c, 0);
    for (i = 0; i < ARRAY_SIZE(types); i++) {
        stw_le_p(n, types[i]);
        stw_le_p(n + 2, sizeof(n) - 4);
        notify(s, LEGACY_GROUP, CALIB_RES_NOTIF_PHY_DB, n, sizeof(n));
    }
    notify(s, LEGACY_GROUP, INIT_COMPLETE_NOTIF, &zero, sizeof(zero));
}

/* LAR: the answer is the "world" domain ("ZZ") whatever was asked, with the NVM's channel flags as the map */
static void cmd_mcc_update(Iwl9State *s, const IwlHcmd *c)
{
    struct QEMU_PACKED {
        uint32_t status;
        uint16_t mcc;
        uint8_t cap, source_id;
        uint16_t time, geo_info;
        uint32_t n_channels;
        uint32_t channels[IWL_NVM_NUM_CHANNELS_EXT];
    } r = {};                                   /* iwl_mcc_update_resp_v3 */
    int i;

    r.mcc = cpu_to_le16('Z' << 8 | 'Z');
    r.source_id = c->len >= 3 ? c->data[2] : 0;
    r.n_channels = cpu_to_le32(IWL_NVM_NUM_CHANNELS_EXT);
    for (i = 0; i < IWL_NVM_NUM_CHANNELS_EXT; i++) {
        r.channels[i] = cpu_to_le32(nvm_channel_flags(i) & 0xffff);
    }
    DBG(s, "MCC update: answered \"ZZ\", %d channels", IWL_NVM_NUM_CHANNELS_EXT);
    respond(s, c, &r, sizeof(r));
}

/* ---- stations, queues, keys, time events ----------------------------------------------------------------- */

/* the driver picked the queue and wrote its first index (HBUS_TARG_WRPTR); this tells the firmware whose frames
 * it carries and where its sequence numbers start */
static void cmd_scd_queue_cfg(Iwl9State *s, const IwlHcmd *c)
{
    IwlScdTxqCfgCmd q = {};
    uint8_t r[4];
    TxQ *t;

    memcpy(&q, c->data, MIN(c->len, sizeof(q)));
    r[0] = q.token;
    r[1] = q.sta_id;
    r[2] = q.tid;
    r[3] = q.scd_queue;
    respond(s, c, r, sizeof(r));
    if (q.scd_queue >= IWL_GEN1_TXQS || q.scd_queue == CMD_QUEUE) {
        BAD("SCD_QUEUE_CFG for queue %u\n", q.scd_queue);
        return;
    }
    t = &s->txq[q.scd_queue];
    switch (q.action) {
    case 0:
        DBG(s, "txq %u disabled", q.scd_queue);
        *t = (TxQ){};
        break;
    case 1:
        t->ssn = le16_to_cpu(q.ssn) & 0xfff;
        t->rd = t->ssn & 0xff;
        t->sta_id = q.sta_id;
        t->tid = q.tid;
        t->valid = true;
        t->primed = false;
        DBG(s, "txq %u: station %u tid %u fifo %u from %u, TFDs at 0x%" PRIx64, q.scd_queue, q.sta_id, q.tid,
            q.tx_fifo, t->ssn, txq_base(s, q.scd_queue));
        qemu_bh_schedule(s->bh);
        break;
    case 2:
        t->tid = q.tid;
        break;
    }
}

static void cmd_add_sta_key(Iwl9State *s, const IwlHcmd *c)
{
    IwlAddStaKeyV1 k = {};
    uint16_t flags;
    IwlKey9 *key;

    memcpy(&k, c->data, MIN(c->len, sizeof(k)));
    respond_status(s, c, ADD_STA_SUCCESS);
    if (k.key_offset >= NUM_KEY_SLOTS) {
        BAD("key slot %u\n", k.key_offset);
        return;
    }
    key = &s->keys[k.key_offset];
    flags = le16_to_cpu(k.key_flags);
    if (flags & STA_KEY_NOT_VALID) {
        DBG(s, "key slot %u removed", k.key_offset);
        key->valid = false;
        return;
    }
    if ((flags & STA_KEY_FLG_EN_MSK) != STA_KEY_FLG_CCM) {
        qemu_log_mask(LOG_UNIMP, "iwl-9000: key of cipher type %u: only CCMP is modelled\n", flags & 7);
        key->valid = false;
        return;
    }
    *key = (IwlKey9){
        .valid = true,
        .sta_id = k.sta_id,
        .id = (flags >> STA_KEY_FLG_KEYID_POS) & 3,
        .group = flags & STA_KEY_MULTICAST,
    };
    memcpy(key->key, k.key, 32);
    if (key->group) {
        /* as iwlmvm writes it: most significant byte first, with a hole at bytes 2 and 3. Whether this firmware refuses
         * older numbers is not known; if it does, one that is too high silences every broadcast */
        static const uint8_t at[6] = { 0, 1, 4, 5, 6, 7 };
        uint64_t sent = MAX(s->link.pn[1], s->link.pn_next);

        for (int i = 0; i < 6; i++) {
            key->rx_pn = key->rx_pn << 8 | k.rx_secur_seq_cnt[at[i]];
        }
        if (key->rx_pn > sent) {
            BAD("group key %u starts at packet number 0x%" PRIx64 ", the access point is at 0x%" PRIx64 "\n", key->id,
                key->rx_pn, sent);
        }
    }
    DBG(s, "key slot %u: %s key %u (flags 0x%04x) for station %u", k.key_offset, key->group ? "group" : "pairwise",
        key->id, flags, k.sta_id);
}

/*
 * The contexts: a PHY (channel), a MAC (our side of a network), a binding of the two, and a station (the other
 * side).  The real firmware asserts when one refers to another that does not exist or that is still in use.
 */
static void cmd_phy_context(Iwl9State *s, const IwlHcmd *c)
{
    IwlPhyCtxCmdV1 p = {};
    uint32_t id, action;
    PhyCtx *x;

    memcpy(&p, c->data, MIN(c->len, sizeof(p)));
    respond_status(s, c, 0);
    id = le32_to_cpu(p.id_and_color) & 0xff;
    action = le32_to_cpu(p.action);
    if (id >= NUM_CTX) {
        BAD("PHY context %u\n", id);
        return;
    }
    x = &s->phy[id];
    if (action == FW_CTXT_ACTION_REMOVE) {
        if (!x->valid) {
            BAD("PHY context %u removed, but it was never added\n", id);
        }
        *x = (PhyCtx){};
        return;
    }
    if ((action == FW_CTXT_ACTION_ADD) == x->valid) {
        BAD("PHY context %u %s\n", id, x->valid ? "added twice" : "modified before it was added");
    }
    if (!s->paging_set || !s->dqa_set || (s->phy_db_seen & 0x36) != 0x36) {
        BAD("PHY context before the runtime image was set up (paging %d, DQA %d, PHY DB sections 0x%02x of 0x36)\n",
            s->paging_set, s->dqa_set, s->phy_db_seen);
    }
    *x = (PhyCtx){ .valid = true, .channel = le32_to_cpu(p.channel), .band = p.band,
                   .rxchain = le32_to_cpu(p.rxchain_info) };
    if (p.band != (x->channel <= 14 ? PHY_BAND_24 : PHY_BAND_5)) {
        BAD("PHY context %u: channel %u is not in band %u\n", id, x->channel, p.band);
    }
    if (!(x->rxchain & 0xe) || !(x->rxchain & 0xc00) || !p.txchain_info) {
        BAD("PHY context %u: no antennas (receive chains 0x%x, transmit 0x%x)\n", id, x->rxchain,
            le32_to_cpu(p.txchain_info));
    }
    DBG(s, "phy %u: channel %u, receive chains 0x%x", id, x->channel, x->rxchain);
}

/*
 * Once associated, the MAC context has to say what the access point's beacons do: the rates to acknowledge at (the
 * basic ones, and the mandatory ones below the lowest of them: what iwlmvm sends), the slot, protection from 802.11b
 * stations, and when the beacons with waiting broadcasts come.  The firmware acts on them; nobody sees it here.
 */
static void mac_check(Iwl9State *s, const IwlMacCtxCmd *m)
{
    static const uint8_t cck[4] = { 2, 4, 11, 22 }, ofdm[8] = { 12, 18, 24, 36, 48, 72, 96, 108 };
    const AnxAP *ap = anx_ap_by_bssid(m->bssid_addr);
    unsigned bc = 0, bo = 0, period = 1, prot = 0, i, j, k;
    bool g24, slot;
    uint8_t ies[ANX_AP_MGMT_MAX];
    size_t n;

    if (!ap) {
        BAD("MAC context associated with an unknown network\n");
        return;
    }
    g24 = ap->channel <= 14;
    n = anx_ap_ies(ap, ies);
    for (i = 0; i + 2 <= n && i + 2 + ies[i + 1] <= n; i += 2 + ies[i + 1]) {
        const uint8_t *e = ies + i + 2;

        switch (ies[i]) {
        case 1:
        case 50:
            for (j = 0; j < ies[i + 1]; j++) {
                for (k = 0; k < 4; k++) {
                    bc |= e[j] == (cck[k] | 0x80) ? BIT(k) : 0;
                }
                for (k = 0; k < 8; k++) {
                    bo |= e[j] == (ofdm[k] | 0x80) ? BIT(k) : 0;
                }
            }
            break;
        case 5:
            period = e[1];
            break;
        case 42:
            prot = (e[0] & 2) ? BIT(3) : 0;
            break;
        }
    }
    bo |= 0x01 | ((bo & 0x07) ? 0 : 0x04) | ((bo & 0x1f) ? 0 : 0x10);
    bc |= 0x01 | ((bc & 0x03) ? 0 : 0x02) | ((bc & 0x07) ? 0 : 0x04) | (bc ? 0 : 0x08);
    slot = !g24 || (anx_ap_capability(ap) & 0x0400);
    if ((g24 && le32_to_cpu(m->cck_rates) != bc) || le32_to_cpu(m->ofdm_rates) != bo) {
        BAD("MAC context: answers at the rates cck 0x%x ofdm 0x%x, the network's are 0x%x 0x%x\n",
            le32_to_cpu(m->cck_rates), le32_to_cpu(m->ofdm_rates), bc, bo);
    }
    if (!!le32_to_cpu(m->short_slot) != slot) {
        BAD("MAC context: short slot %u, the network's is %u\n", le32_to_cpu(m->short_slot), slot);
    }
    if ((le32_to_cpu(m->protection_flags) & BIT(3)) != prot) {
        BAD("MAC context: protection 0x%x, the network asks for 0x%x\n", le32_to_cpu(m->protection_flags), prot);
    }
    if (le32_to_cpu(m->dtim_interval) != 100 * period || le32_to_cpu(m->bi) != 100) {
        BAD("MAC context: beacons every %u, DTIM every %u; the network's: 100, %u\n", le32_to_cpu(m->bi),
            le32_to_cpu(m->dtim_interval), 100 * period);
    }
    if (!m->dtim_time || !m->dtim_tsf || !m->assoc_beacon_arrive_time) {
        BAD("MAC context: associated, but no time of a beacon\n");
    }
}

static void cmd_mac_context(Iwl9State *s, const IwlHcmd *c)
{
    IwlMacCtxCmd m = {};
    uint32_t id, action;
    MacCtx *x;
    int i;

    memcpy(&m, c->data, MIN(c->len, sizeof(m)));
    respond_status(s, c, 0);
    id = le32_to_cpu(m.id_and_color) & 0xff;
    action = le32_to_cpu(m.action);
    if (id >= NUM_CTX) {
        BAD("MAC context %u\n", id);
        return;
    }
    x = &s->mac[id];
    if (action == FW_CTXT_ACTION_REMOVE) {
        if (!x->valid) {
            BAD("MAC context %u removed, but it was never added\n", id);
        }
        for (i = 0; i < NUM_CTX; i++) {
            if (s->binding[i].valid && (s->binding[i].macs[0] & 0xff) == id) {
                BAD("MAC context %u removed while it is bound to a channel\n", id);
            }
        }
        *x = (MacCtx){};
        return;
    }
    if ((action == FW_CTXT_ACTION_ADD) == x->valid) {
        BAD("MAC context %u %s\n", id, x->valid ? "added twice" : "modified before it was added");
    }
    x->valid = true;
    x->c = m;
    if (m.is_assoc) {
        mac_check(s, &m);
    }
    DBG(s, "mac %u: assoc %u aid %u, cck 0x%x ofdm 0x%x prot 0x%x short slot 0x%x filter 0x%x, dtim %u", id,
        le32_to_cpu(m.is_assoc), le32_to_cpu(m.assoc_id), le32_to_cpu(m.cck_rates), le32_to_cpu(m.ofdm_rates),
        le32_to_cpu(m.protection_flags), le32_to_cpu(m.short_slot), le32_to_cpu(m.filter_flags),
        le32_to_cpu(m.dtim_interval));
}

static void cmd_binding(Iwl9State *s, const IwlHcmd *c)
{
    uint32_t id = ldl_le_p(c->data) & 0xff, action = ldl_le_p(c->data + 4);
    Binding b = { .valid = true, .phy = ldl_le_p(c->data + 20) & 0xff };
    int i;

    respond_status(s, c, 0);
    if (id >= NUM_CTX) {
        BAD("binding %u\n", id);
        return;
    }
    if (action == FW_CTXT_ACTION_REMOVE) {
        if (!s->binding[id].valid) {
            BAD("binding %u removed, but it was never added\n", id);
        }
        s->binding[id] = (Binding){};
        return;
    }
    for (i = 0; i < 3; i++) {
        b.macs[i] = ldl_le_p(c->data + 8 + 4 * i);
    }
    if (b.phy >= NUM_CTX || !s->phy[b.phy].valid || (b.macs[0] & 0xff) >= NUM_CTX ||
        !s->mac[b.macs[0] & 0xff].valid) {
        BAD("binding %u of MAC context %u to PHY context %u: one of them does not exist\n", id, b.macs[0] & 0xff,
            b.phy);
        return;
    }
    s->binding[id] = b;
}

static void cmd_add_sta(Iwl9State *s, const IwlHcmd *c)
{
    IwlAddStaCmd a = {};
    Station *x;

    memcpy(&a, c->data, MIN(c->len, sizeof(a)));
    if (a.sta_id >= NUM_STATIONS) {
        BAD("station %u\n", a.sta_id);
        respond_status(s, c, 2);
        return;
    }
    x = &s->sta[a.sta_id];
    if (a.add_modify & 1) {
        if (!x->valid) {
            BAD("station %u modified before it was added\n", a.sta_id);
            respond_status(s, c, ADD_STA_MODIFY_NON_EXISTING_STA);
            return;
        }
        if (a.modify_mask & STA_MODIFY_QUEUES) {
            x->queues = le32_to_cpu(a.tfd_queue_msk);
        }
    } else {
        if (x->valid) {
            BAD("station %u added twice\n", a.sta_id);
        }
        *x = (Station){ .valid = true, .mac_id = le32_to_cpu(a.mac_id_n_color) & 0xff,
                        .queues = le32_to_cpu(a.tfd_queue_msk) };
        memcpy(x->addr, a.addr, 6);
    }
    if (le32_to_cpu(a.station_flags_msk) & STA_FLG_DRAIN_FLOW) {
        x->draining = le32_to_cpu(a.station_flags) & STA_FLG_DRAIN_FLOW;
        DBG(s, "station %u: %s", a.sta_id, x->draining ? "draining" : "not draining");
    }
    respond_status(s, c, ADD_STA_SUCCESS);
}

/* frames of a station that the scheduler still has */
static uint32_t sta_pending(Iwl9State *s, uint8_t sta)
{
    uint32_t n = 0;
    int q;

    for (q = 1; q < IWL_GEN1_TXQS; q++) {
        if (s->txq[q].valid && s->txq[q].sta_id == sta) {
            n += (s->txq[q].wr - s->txq[q].rd) & 0xff;
        }
    }
    return n;
}

static void cmd_remove_sta(Iwl9State *s, const IwlHcmd *c)
{
    uint8_t id = c->len ? c->data[0] : 0xff;

    respond_status(s, c, 0);
    if (id >= NUM_STATIONS || !s->sta[id].valid) {
        BAD("station %u removed, but it was never added\n", id);
        return;
    }
    if (sta_pending(s, id)) {
        BAD("station %u removed with %u frames still queued for it\n", id, sta_pending(s, id));
    }
    s->sta[id] = (Station){};
}

static void cmd_lq(Iwl9State *s, const IwlHcmd *c)
{
    IwlLqCmd q = {};
    int i;

    memcpy(&q, c->data, MIN(c->len, sizeof(q)));
    respond_status(s, c, 0);
    if (q.sta_id >= NUM_STATIONS || !s->sta[q.sta_id].valid) {
        BAD("rate table for station %u, which does not exist\n", q.sta_id);
        return;
    }
    s->sta[q.sta_id].lq = q;
    s->sta[q.sta_id].lq_set = true;
    if (s->debug) {
        g_autoptr(GString) t = g_string_new(NULL);

        for (i = 0; i < LQ_MAX_RETRY_NUM; i++) {
            g_string_append_printf(t, " %u", rate_v1_100k(le32_to_cpu(q.rs_table[i])));
        }
        DBG(s, "rate table of station %u, flags 0x%x, in 100 kbit/s:%s", q.sta_id, q.flags, t->str);
    }
}

static void cmd_paging(Iwl9State *s, const IwlHcmd *c)
{
    uint32_t flags = ldl_le_p(c->data), bits = ldl_le_p(c->data + 4), n = ldl_le_p(c->data + 8), i;
    g_autofree uint8_t *page = g_malloc(32 * KiB);

    respond_status(s, c, 0);
    if ((flags & 0x300) != 0x300 || bits != 15 || !n || n >= FW_PAGING_BLOCKS || !(flags & 0xff) ||
        (flags & 0xff) > 8) {
        BAD("paging: flags 0x%x, blocks of 2^%u, %u of them\n", flags, bits, n);
        return;
    }
    for (i = 0; i <= n; i++) {
        uint64_t pa = (uint64_t)ldl_le_p(c->data + 12 + 4 * i) << 12;
        size_t len = i == 0 ? 4 * KiB : i == n ? (flags & 0xff) * 4 * KiB : 32 * KiB;

        if (!pa || pci_dma_read(PCI_DEVICE(s), pa, page, len) != MEMTX_OK || buffer_is_zero(page, len)) {
            BAD("paging: block %u at 0x%" PRIx64 " holds nothing\n", i, pa);
            return;
        }
    }
    s->paging_set = true;
}

static void txq_flush(Iwl9State *s, int qid);

static void cmd_txpath_flush(Iwl9State *s, const IwlHcmd *c)
{
    uint32_t queues = ldl_le_p(c->data);
    int q;

    respond_status(s, c, 0);
    for (q = 1; q < IWL_GEN1_TXQS; q++) {
        if ((queues & BIT(q)) && s->txq[q].valid) {
            txq_flush(s, q);
        }
    }
}

static void te_end(void *opaque)
{
    Iwl9State *s = opaque;

    s->te_active = false;
    if (!s->te_tell_end) {
        return;
    }
    s->te.action = cpu_to_le32(TE_V2_NOTIF_HOST_EVENT_END);
    s->te.timestamp = cpu_to_le32(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
    notify(s, LEGACY_GROUP, TIME_EVENT_NOTIFICATION, &s->te, sizeof(s->te));
}

/* the firmware is always free to sit on the channel: a time event starts at once and ends when its time is up,
 * and tells the driver both if it asked to know */
static void cmd_time_event(Iwl9State *s, const IwlHcmd *c)
{
    IwlTimeEventCmd t = {};
    IwlTimeEventResp r = {};
    uint32_t policy;

    memcpy(&t, c->data, MIN(c->len, sizeof(t)));
    policy = le16_to_cpu(t.policy);
    r.status = 0;                               /* OpenBSD's iwm(4) takes 0 for success; Linux does not look */
    r.id_and_color = t.id_and_color;
    r.id = t.id;
    switch (le32_to_cpu(t.action)) {
    case FW_CTXT_ACTION_ADD:
        if ((le32_to_cpu(t.id_and_color) & 0xff) >= NUM_CTX || !s->mac[le32_to_cpu(t.id_and_color) & 0xff].valid) {
            BAD("time event for MAC context %u, which does not exist\n", le32_to_cpu(t.id_and_color) & 0xff);
        }
        s->te_active = true;
        s->te_uid++;
        r.unique_id = cpu_to_le32(s->te_uid);
        respond(s, c, &r, sizeof(r));
        s->te = (IwlTimeEventNotif){
            .timestamp = cpu_to_le32(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL)),
            .unique_id = r.unique_id,
            .id_and_color = t.id_and_color,
            .action = cpu_to_le32(TE_V2_NOTIF_HOST_EVENT_START),
            .status = cpu_to_le32(1),
        };
        DBG(s, "time event %u: type %u for %u TU", s->te_uid, le32_to_cpu(t.id), le32_to_cpu(t.duration));
        if (policy & TE_V2_NOTIF_HOST_EVENT_START) {
            notify(s, LEGACY_GROUP, TIME_EVENT_NOTIFICATION, &s->te, sizeof(s->te));
        }
        s->te_tell_end = policy & TE_V2_NOTIF_HOST_EVENT_END;
        timer_mod(s->te_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + le32_to_cpu(t.duration) * 1024ULL);
        return;
    default:                                    /* modify, remove: the event's unique id in the command */
        s->te_active = false;
        r.unique_id = t.id;
        timer_del(s->te_timer);
        respond(s, c, &r, sizeof(r));
        return;
    }
}

/* the driver checks that the RX queues have caught up: the firmware answers on each of them with the payload */
static void cmd_rxq_sync(Iwl9State *s, const IwlHcmd *c)
{
    uint32_t mask, count;
    g_autofree uint8_t *n = NULL;
    int i;

    respond_status(s, c, 0);
    if (c->len < 12) {
        return;
    }
    mask = ldl_le_p(c->data + 4);
    count = MIN(ldl_le_p(c->data + 8), c->len - 12);
    n = g_malloc0(4 + count);
    stl_le_p(n, count);
    memcpy(n + 4, c->data + 12, count);
    for (i = 0; i < NUM_RXQ; i++) {
        if ((mask & BIT(i)) && s->rxq[i].valid) {
            rx_packet(s, i, DATA_PATH_GROUP, RX_QUEUES_NOTIFICATION, SEQ_RX_FRAME, n, 4 + count);
        }
    }
}

/*
 * The sizes of the commands in the versions the -46 firmware has (its TLV_FW_VERSIONS and API flags; the same
 * numbers Linux sends).  The real firmware asserts on another one.
 */
static bool cmd_size_ok(const IwlHcmd *c)
{
    static const struct { uint16_t id, min, max; } sizes[] = {
        { WIDE(LONG_GROUP, 0x03), 0, 0 },               /* ECHO_CMD */
        { WIDE(LONG_GROUP, PHY_CONTEXT_CMD), 40, 40 },
        { WIDE(LONG_GROUP, 0x0c), 88, 88 },             /* SCAN_CFG_CMD, with the 52 channels */
        { WIDE(LONG_GROUP, SCAN_REQ_UMAC), 1688, 1688 },
        { WIDE(LONG_GROUP, SCAN_ABORT_UMAC), 8, 8 },
        { WIDE(LONG_GROUP, ADD_STA_KEY), 64, 64 },
        { WIDE(LONG_GROUP, ADD_STA), 48, 48 },
        { WIDE(LONG_GROUP, REMOVE_STA), 4, 4 },
        { WIDE(LONG_GROUP, SCD_QUEUE_CFG), 12, 12 },
        { WIDE(LONG_GROUP, TXPATH_FLUSH), 8, 8 },
        { WIDE(LONG_GROUP, MAC_CONTEXT_CMD), 148, 148 },
        { WIDE(LONG_GROUP, TIME_EVENT_CMD), 36, 36 },
        { WIDE(LONG_GROUP, BINDING_CONTEXT_CMD), 24, 24 },
        { WIDE(LONG_GROUP, 0x48), 4, 4 },               /* LEDS_CMD */
        { WIDE(LONG_GROUP, LQ_CMD), 88, 88 },
        { WIDE(LONG_GROUP, FW_PAGING_BLOCK_CMD), 144, 144 },
        { WIDE(LONG_GROUP, PHY_CONFIGURATION_CMD), 12, 12 },
        { WIDE(LONG_GROUP, PHY_DB_CMD), 5, 4096 },
        { WIDE(LONG_GROUP, 0x77), 4, 4 },               /* POWER_TABLE_CMD (the device's) */
        { WIDE(LONG_GROUP, NVM_ACCESS_CMD), 8, 4096 },
        { WIDE(LONG_GROUP, 0x98), 4, 4 },               /* TX_ANT_CONFIGURATION_CMD */
        { WIDE(LONG_GROUP, 0x9b), 8, 8 },               /* BT_CONFIG */
        { WIDE(LONG_GROUP, STATISTICS_CMD), 4, 4 },
        { WIDE(LONG_GROUP, 0xa9), 40, 40 },             /* MAC_PM_POWER_TABLE */
        { WIDE(LONG_GROUP, MCC_UPDATE_CMD), 28, 28 },
        { WIDE(LONG_GROUP, 0xd0), 12, 1024 },           /* MCAST_FILTER_CMD */
        { WIDE(LONG_GROUP, 0xd1), 92, 92 },             /* REPLY_SF_CFG_CMD */
        { WIDE(LONG_GROUP, 0xd2), 44, 44 },             /* REPLY_BEACON_FILTERING_CMD */
        { WIDE(SYSTEM_GROUP, 0x01), 8, 8 },             /* SOC_CONFIGURATION_CMD */
        { WIDE(DATA_PATH_GROUP, DQA_ENABLE_CMD), 4, 4 },
        { WIDE(0x04, 0x04), 20, 20 },                   /* PHY_OPS: TEMP_REPORTING_THRESHOLDS_CMD */
    };
    uint16_t id = WIDE(c->group, c->cmd);
    int i;

    for (i = 0; i < ARRAY_SIZE(sizes); i++) {
        if (sizes[i].id == id && (c->len < sizes[i].min || c->len > sizes[i].max)) {
            BAD("command %02x.%02x has %u bytes, should have %u\n", c->group, c->cmd, c->len, sizes[i].min);
            return false;
        }
    }
    return true;
}

static void handle_cmd(Iwl9State *s, const IwlHcmd *c)
{
    static const uint8_t stats[IWL_NOTIF_STATISTICS_SIZE];      /* nothing measured */
    static const uint8_t smem[IWL_SHARED_MEM_CFG_SIZE];
    uint16_t id = (c->group << 8) | c->cmd;

    DBG(s, "cmd %02x.%02x v%u seq 0x%04x len %u", c->group, c->cmd, c->version, c->seq, c->len);
    if (s->debug) {
        g_autoptr(GString) h = g_string_new(NULL);

        for (uint32_t i = 0; i < c->len && i < 160; i++) {
            g_string_append_printf(h, "%02x", c->data[i]);
        }
        DBG(s, "  %s", h->str);
    }
    if (!cmd_size_ok(c)) {
        respond_status(s, c, 1);
        return;
    }
    switch (id) {
    case WIDE(LONG_GROUP, PHY_CONTEXT_CMD):
        cmd_phy_context(s, c);
        break;
    case WIDE(LONG_GROUP, MAC_CONTEXT_CMD):
        cmd_mac_context(s, c);
        break;
    case WIDE(LONG_GROUP, BINDING_CONTEXT_CMD):
        cmd_binding(s, c);
        break;
    case WIDE(LONG_GROUP, REMOVE_STA):
        cmd_remove_sta(s, c);
        break;
    case WIDE(LONG_GROUP, LQ_CMD):
        cmd_lq(s, c);
        break;
    case WIDE(LONG_GROUP, FW_PAGING_BLOCK_CMD):
        cmd_paging(s, c);
        break;
    case WIDE(LONG_GROUP, TXPATH_FLUSH):
        cmd_txpath_flush(s, c);
        break;
    case WIDE(LONG_GROUP, PHY_DB_CMD):
        s->phy_db_seen |= BIT(lduw_le_p(c->data) & 0x1f);
        respond_status(s, c, 0);
        break;
    case WIDE(DATA_PATH_GROUP, DQA_ENABLE_CMD):
        s->dqa_set = true;
        respond_status(s, c, 0);
        break;
    case WIDE(LONG_GROUP, NVM_ACCESS_CMD):
        cmd_nvm_access(s, c);
        break;
    case WIDE(LONG_GROUP, PHY_CONFIGURATION_CMD):
        cmd_phy_cfg(s, c);
        break;
    case WIDE(LONG_GROUP, ADD_STA):
        cmd_add_sta(s, c);
        break;
    case WIDE(LONG_GROUP, ADD_STA_KEY):
        cmd_add_sta_key(s, c);
        break;
    case WIDE(LONG_GROUP, SCD_QUEUE_CFG):
        cmd_scd_queue_cfg(s, c);
        break;
    case WIDE(LONG_GROUP, TIME_EVENT_CMD):
        cmd_time_event(s, c);
        break;
    case WIDE(LONG_GROUP, SCAN_REQ_UMAC):
        cmd_scan_req(s, c);
        break;
    case WIDE(LONG_GROUP, SCAN_ABORT_UMAC):
        cmd_scan_abort(s, c);
        break;
    case WIDE(LONG_GROUP, MCC_UPDATE_CMD):
        if (s->lar) {
            cmd_mcc_update(s, c);
        } else {
            respond_status(s, c, 0);
        }
        break;
    case WIDE(LONG_GROUP, STATISTICS_CMD):
        respond(s, c, stats, sizeof(stats));
        break;
    case WIDE(SYSTEM_GROUP, SHARED_MEM_CFG_CMD):
        respond(s, c, smem, sizeof(smem));
        break;
    case WIDE(DATA_PATH_GROUP, TRIGGER_RX_QUEUES_NOTIF_CMD):
        cmd_rxq_sync(s, c);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "iwl-9000: command %02x.%02x (v%u, %u bytes) answered with status 0\n",
                      c->group, c->cmd, c->version, c->len);
        respond_status(s, c, 0);
        break;
    }
}

/* ---- TX ------------------------------------------------------------------------------------------------------ */

/* reads one gen1 TFD and the buffers it points to */
static void tfd_gather(Iwl9State *s, int qid, uint32_t slot, GByteArray *buf)
{
    PCIDevice *pd = PCI_DEVICE(s);
    uint8_t tfd[IWL_GEN1_TFD_SIZE];
    unsigned ntbs, i;

    pci_dma_read(pd, txq_base(s, qid) + (uint64_t)slot * IWL_GEN1_TFD_SIZE, tfd, sizeof(tfd));
    ntbs = tfd[3] & 0x1f;
    for (i = 0; i < ntbs && i < IWL_GEN1_NUM_TBS; i++) {
        uint32_t lo = ldl_le_p(tfd + 4 + i * 6);
        uint16_t hi_n_len = lduw_le_p(tfd + 4 + i * 6 + 4);
        uint64_t addr = lo | (uint64_t)(hi_n_len & 0xf) << 32;
        uint32_t len = hi_n_len >> 4;
        uint8_t *p;

        if (!len) {
            continue;
        }
        g_byte_array_set_size(buf, buf->len + len);
        p = buf->data + buf->len - len;
        pci_dma_read(pd, addr, p, len);
    }
}

/*
 * The byte-count table: one le16 per TFD, which the scheduler plans transmissions with.  Bits 0-11 are the frame's
 * length in dwords, rounded up: the TX command's len (MAC header, CCMP header, payload) plus 4 bytes of CRC, 4 of
 * delimiter and what encryption appends; bits 12-15 the station.  The first 64 entries of a queue are there twice,
 * the second time past its end.  This model finds the frame through the TFD and does not need the table, so check it
 * against what Linux writes (iwl_txq_gen1_update_byte_cnt_tbl): a driver that gets it wrong works here and not on a
 * card.
 */
typedef enum { BC_OK, BC_WRONG, BC_UNUSED } BcCheck;

static uint16_t bc_read(Iwl9State *s, int qid, uint32_t entry)
{
    uint64_t ba = (uint64_t)prph_read(s, SCD_DRAM_BASE_ADDR) << 10;
    uint16_t v = 0;

    pci_dma_read(PCI_DEVICE(s), ba + (qid * IWL_GEN1_BC_ENTRIES + entry) * sizeof(v), &v, sizeof(v));
    return le16_to_cpu(v);
}

static BcCheck byte_count_check(Iwl9State *s, int qid, uint32_t slot, const IwlTxCmdV6 *tx)
{
    unsigned len = le16_to_cpu(tx->len) + 4 + 4;
    uint16_t want, got = bc_read(s, qid, slot);

    /* 0 or 1: never written, or taken back when the last frame in this slot was done */
    if ((got & 0xfff) <= 1) {
        return BC_UNUSED;
    }
    switch (tx->sec_ctl & TX_CMD_SEC_MSK) {
    case TX_CMD_SEC_CCM:
        len += 8;                               /* MIC */
        break;
    case TX_CMD_SEC_TKIP:
        len += 4;                               /* ICV */
        break;
    case TX_CMD_SEC_WEP:
        len += 4 + 4;                           /* IV, ICV */
        break;
    }
    want = DIV_ROUND_UP(len, 4) | tx->sta_id << 12;
    if (got != want) {
        BAD("txq %d: byte-count entry %u is 0x%04x, should be 0x%04x for a "
                      "%u-byte frame (security 0x%x) of station %u; frame not sent\n", qid, slot, got, want,
                      le16_to_cpu(tx->len), tx->sec_ctl, tx->sta_id);
        return BC_WRONG;
    }
    if (slot < IWL_GEN1_BC_DUP) {
        got = bc_read(s, qid, IWL_GEN1_TXQ_SIZE + slot);
        if (got != want) {
            BAD("txq %d: the second copy of byte-count entry %u (at %u) is "
                          "0x%04x, should be 0x%04x; frame not sent\n", qid, slot, IWL_GEN1_TXQ_SIZE + slot, got,
                          want);
            return BC_WRONG;
        }
    }
    return BC_OK;
}

static void txq_process_cmd(Iwl9State *s, uint32_t slot)
{
    g_autoptr(GByteArray) buf = g_byte_array_new();
    IwlHcmd c = {};

    tfd_gather(s, CMD_QUEUE, slot, buf);
    if (buf->len < 4) {
        BAD("command TFD %u with %u bytes\n", slot, buf->len);
        return;
    }
    c.cmd = buf->data[0];
    c.group = buf->data[1];
    c.seq = lduw_le_p(buf->data + 2);
    if (c.group) {
        /* wide header: cmd, group, sequence, length, reserved, version */
        if (buf->len < 8) {
            return;
        }
        c.len = MIN(lduw_le_p(buf->data + 4), buf->len - 8);
        c.version = buf->data[7];
        c.data = buf->data + 8;
    } else {
        c.data = buf->data + 4;
        c.len = buf->len - 4;
    }
    handle_cmd(s, &c);
}

/*
 * What has to be true before a frame can leave the antenna: the station is known and the queue is one of its own;
 * its MAC context is bound to a PHY context; that is on the access point's channel, and the firmware is there (in a
 * time event, or associated).  Returns the station, or NULL: the frame goes nowhere.
 */
static Station *air_ready(Iwl9State *s, int qid, const IwlTxCmdV6 *tx, const uint8_t *frame)
{
    Station *sta = tx->sta_id < NUM_STATIONS ? &s->sta[tx->sta_id] : NULL;
    const AnxAP *ap = anx_ap_by_bssid(frame + 4);
    PhyCtx *phy = NULL;
    uint32_t mac;
    int i;

    if (!sta || !sta->valid) {
        BAD("txq %d: frame for station %u, which was not added\n", qid, tx->sta_id);
        return NULL;
    }
    if (!(sta->queues & BIT(qid))) {
        BAD("txq %d: frame for station %u, which has the queues 0x%x\n", qid, tx->sta_id, sta->queues);
        return NULL;
    }
    if (!(frame[4] & 1) && memcmp(sta->addr, frame + 4, 6)) {
        BAD("txq %d: frame to another address than its station %u has\n", qid, tx->sta_id);
        return NULL;
    }
    mac = sta->mac_id;
    for (i = 0; i < NUM_CTX && !phy; i++) {
        if (s->binding[i].valid && (s->binding[i].macs[0] & 0xff) == mac) {
            phy = &s->phy[s->binding[i].phy];
        }
    }
    if (mac >= NUM_CTX || !s->mac[mac].valid || !phy || !phy->valid) {
        BAD("txq %d: frame on MAC context %u, which is not bound to a channel\n", qid, mac);
        return NULL;
    }
    if (ap && phy->channel != ap->channel) {
        BAD("txq %d: frame to \"%s\" on channel %u, which is on channel %u\n", qid, ap->ssid, phy->channel,
            ap->channel);
        return NULL;
    }
    if (!s->mac[mac].c.is_assoc && !s->te_active) {
        BAD("txq %d: frame (fc 0x%04x) before the association and outside of a time event\n", qid,
            lduw_le_p(frame));
        return NULL;
    }
    return sta;
}

static bool attempt_lost(Iwl9State *s, unsigned rate)
{
    if (s->max_rate && rate > s->max_rate) {
        return true;
    }
    /* a fixed sequence that has no pattern at the length of a retry ladder: runs can be repeated */
    return s->loss && ((++s->attempt * 2654435761u) >> 16) % 100 < s->loss;
}

/*
 * The frame goes out until it is acknowledged or the retry limit is reached: at the rate in the TX command, or (flag
 * STA_RATE) attempt by attempt down the station's rate table, which every attempt takes one entry of.  Returns the
 * number of attempts; RATE is the one the last attempt had.
 */
static unsigned air_send(Iwl9State *s, int qid, TxQ *q, const IwlTxCmdV6 *tx, const uint8_t *frame, unsigned len,
                         uint32_t *rate, bool *ok)
{
    bool table = le32_to_cpu(tx->tx_flags) & TX_CMD_FLG_STA_RATE;
    unsigned limit = MAX(tx->data_retry_limit, 1), n;
    const AnxAP *ap = anx_ap_by_bssid(frame + 4);
    Station *sta = air_ready(s, qid, tx, frame);
    bool data = (frame[0] & 0x0c) == 0x08;

    *ok = false;
    if (!sta) {
        return 1;
    }
    if (table && !sta->lq_set) {
        BAD("txq %d: frame at the station's rate, but station %u has no rate table\n", qid, tx->sta_id);
        return 1;
    }
    if (data != (tx->tid_tspec != IWL_MAX_TID_COUNT)) {
        BAD("txq %d: frame (fc 0x%04x) with TID %u\n", qid, lduw_le_p(frame), tx->tid_tspec);
    }
    for (n = 1; ; n++) {
        unsigned r;

        *rate = le32_to_cpu(table ? sta->lq.rs_table[MIN(tx->initial_rate_index + n - 1, LQ_MAX_RETRY_NUM - 1)] :
                            tx->rate_n_flags);
        r = rate_v1_100k(*rate);
        if (!r || !(*rate & RATE_MCS_ANT_MSK_V1) || ((*rate & RATE_MCS_CCK_MSK_V1) && ap && ap->channel > 14)) {
            BAD("txq %d: 0x%x is not a rate this frame can have (fc 0x%04x, %s)\n", qid, *rate, lduw_le_p(frame),
                table ? "from the rate table" : "from the command");
            return n;
        }
        if (!attempt_lost(s, r) && ((frame[4] & 1) || (ap && !ap_is_off(s, ap) && anx_ap_hears_rate(ap, r / 5)))) {
            *ok = true;
            return n;
        }
        if (n == limit) {
            return n;
        }
    }
}

/* the device keeps its retry counts in the command's scratch word, in host memory, at the address the driver gives:
 * a wrong one writes over something else */
static void scratch_update(Iwl9State *s, int qid, uint32_t slot, const IwlTxCmdV6 *tx, unsigned failures)
{
    uint64_t want, got = le32_to_cpu(tx->dram_lsb_ptr) | (uint64_t)tx->dram_msb_ptr << 32;
    uint8_t tfd[16], v[4] = { 0, failures, 0, 0 };

    pci_dma_read(PCI_DEVICE(s), txq_base(s, qid) + (uint64_t)slot * IWL_GEN1_TFD_SIZE, tfd, sizeof(tfd));
    want = (ldl_le_p(tfd + 4) | (uint64_t)(lduw_le_p(tfd + 8) & 0xf) << 32) + 4 + offsetof(IwlTxCmdV6, scratch);
    if (got != want) {
        BAD("txq %d: the scratch pointer is 0x%" PRIx64 ", the command's scratch word is at 0x%" PRIx64 "\n", qid,
            got, want);
        return;
    }
    pci_dma_write(PCI_DEVICE(s), want, v, sizeof(v));
}

/*
 * A frame on a data queue: the 4-byte command header, the 56-byte TX command, the MAC header (with 2 bytes of
 * padding after it when the flags say so), then the rest of the frame.  For an encrypted frame the driver has put
 * the CCMP header in already (with the packet number) and gives the key in the TX command or by its slot; the
 * firmware encrypts the rest (which stays in clear here) and adds the MIC.
 */
static void txq_process_frame(Iwl9State *s, int qid, TxQ *q, uint32_t slot, uint16_t fail)
{
    g_autoptr(GByteArray) buf = g_byte_array_new();
    const size_t cmd_end = 4 + sizeof(IwlTxCmdV6);
    IwlTxCmdV6 tx;
    IwlTxRespV3 r = {};
    IwlKey9 inline_key = {}, *key = NULL;
    g_autofree uint8_t *frame = NULL;
    const uint8_t *mh;
    unsigned hdrlen, pad, flen, tries;
    uint32_t rate = 0;
    uint16_t seq, fc;
    bool ok = false;
    BcCheck bc;

    tfd_gather(s, qid, slot, buf);
    if (buf->len < cmd_end + 24) {
        BAD("txq %d: TFD %u with %u bytes\n", qid, slot, buf->len);
        return;
    }
    seq = lduw_le_p(buf->data + 2);
    memcpy(&tx, buf->data + 4, sizeof(tx));
    bc = byte_count_check(s, qid, slot, &tx);
    if (bc == BC_UNUSED) {
        /* the pointers wrap at the ring's own size, so a jump too far is one over entries that hold no frame */
        BAD("txq %d: write pointer %u goes past TFD %u, which has no frame "
                      "(byte-count entry 0x%04x); ignored from there\n", qid, q->wr, slot, bc_read(s, qid, slot));
        q->rd = q->wr = slot;
        return;
    }
    mh = buf->data + cmd_end;
    fc = lduw_le_p(mh);
    hdrlen = 24;
    if ((fc & 0x000c) == 0x0008) {              /* data */
        hdrlen += (fc & 0x0080) ? 2 : 0;        /* QoS */
        hdrlen += (fc & 0x0080) && (fc & 0x8000) ? 4 : 0;       /* HT control */
    }
    pad = (le32_to_cpu(tx.tx_flags) & TX_CMD_FLG_MH_PAD) ? 2 : 0;
    flen = le16_to_cpu(tx.len);
    if (flen < hdrlen || cmd_end + pad + flen > buf->len) {
        BAD("txq %d: bad TX command (header %u, frame %u, TBs %u)\n",
                      qid, hdrlen, flen, buf->len);
        return;
    }
    frame = g_malloc(flen);
    memcpy(frame, mh, hdrlen);
    memcpy(frame + hdrlen, mh + hdrlen + pad, flen - hdrlen);
    if ((fc & 0x000c) != 0x0008 || !(fc & 0x0080)) {
        /* the firmware numbers management and non-QoS frames (TX_CMD_FLG_SEQ_CTL) */
        stw_le_p(frame + 22, (q->ssn & 0xfff) << 4);
    }
    if (fc & 0x4000) {
        if (tx.sec_ctl & TX_CMD_SEC_KEY_FROM_TABLE) {
            if (tx.key[0] < NUM_KEY_SLOTS && s->keys[tx.key[0]].valid) {
                key = &s->keys[tx.key[0]];
            }
        } else if ((tx.sec_ctl & TX_CMD_SEC_MSK) == TX_CMD_SEC_CCM) {
            inline_key.valid = true;
            memcpy(inline_key.key, tx.key, 16);
            key = &inline_key;
        }
        if (!key) {
            BAD("txq %d: protected frame without a key\n", qid);
        }
    }
    /* one that is thrown away (flush, drain) never gets near the air: nothing to check there */
    tries = fail ? 0 : air_send(s, qid, q, &tx, frame, flen, &rate, &ok);
    DBG(s, "txq %d: frame fc 0x%04x, %u bytes to %02x:%02x:%02x:%02x:%02x:%02x, flags 0x%x sec 0x%x sta %u, %u00 "
        "kbit/s, %u attempts%s", qid, fc, flen, frame[4], frame[5], frame[6], frame[7], frame[8], frame[9],
        le32_to_cpu(tx.tx_flags), tx.sec_ctl, tx.sta_id, rate_v1_100k(rate), tries, ok ? "" : ", lost");
    ok &= bc == BC_OK && !fail;
    scratch_update(s, qid, slot, &tx, tries - ok);

    q->ssn = (q->ssn + 1) & 0xfff;
    r.frame_count = 1;
    r.failure_frame = tries - ok;
    r.initial_rate = cpu_to_le32(rate);
    r.seq_ctl = cpu_to_le16(lduw_le_p(frame + 22));
    r.byte_cnt = tx.len;
    r.tlc_info = (le32_to_cpu(tx.tx_flags) & TX_CMD_FLG_STA_RATE) && tx.sta_id < NUM_STATIONS ?
                 (s->sta[tx.sta_id].lq.flags >> 1 & 7) << 4 : 0;
    r.ra_tid = (tx.sta_id << 4) | (q->tid & 0xf);
    r.frame_ctrl = cpu_to_le16(fc);
    r.status = cpu_to_le16(fail ? fail : ok ? TX_STATUS_SUCCESS : TX_STATUS_FAIL_LONG_LIMIT);
    r.sequence = cpu_to_le16(seq);
    r.scd_ssn = cpu_to_le32(q->ssn);
    rx_packet(s, 0, LEGACY_GROUP, TX_CMD, seq, &r, sizeof(r));

    if (ok) {
        ap_rx(s, frame, flen, key, le16_to_cpu(tx.offload_assist) & TX_CMD_OFFLD_L4_EN);
    }
}

/* TXPATH_FLUSH: the frames a queue still has are given back as not sent */
static void txq_flush(Iwl9State *s, int qid)
{
    TxQ *q = &s->txq[qid];
    unsigned n = 0;

    while (q->valid && q->rd != q->wr) {
        uint32_t slot = q->rd;

        q->rd = (q->rd + 1) & 0xff;
        txq_process_frame(s, qid, q, slot, TX_STATUS_FAIL_FIFO_FLUSHED);
        n++;
    }
    DBG(s, "txq %d: flushed, %u frames", qid, n);
}

static void iwl_bh(void *opaque)
{
    Iwl9State *s = opaque;
    int i;

    if (s->fw != FW_ALIVE || s->hung) {
        return;
    }
    for (i = 0; i < IWL_GEN1_TXQS; i++) {
        TxQ *q = &s->txq[i];

        if (i != CMD_QUEUE && s->tx_hold) {
            continue;                           /* tx-hold: data queues wait (commands go on) */
        }
        while (q->valid && q->rd != q->wr) {
            uint32_t slot = q->rd;

            q->rd = (q->rd + 1) & 0xff;
            if (i == CMD_QUEUE) {
                txq_process_cmd(s, slot);
            } else {
                txq_process_frame(s, i, q, slot, s->sta[q->sta_id & 0xf].draining ? TX_STATUS_FAIL_DRAIN_FLOW : 0);
            }
        }
    }
}

/* ---- BAR0 ------------------------------------------------------------------------------------------------ */

/* a device that was reset is gone from the bus for a while; drivers leave it alone for 5 ms */
static void reset_settled(Iwl9State *s, const char *what, hwaddr a)
{
    if (s->reset_at) {
        int64_t us = (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->reset_at) / 1000;

        s->reset_at = 0;
        if (us < 4000) {
            BAD("%s of register 0x%03x %d us after a reset; the device needs 5 ms\n", what, (unsigned)a, (int)us);
        }
    }
}

static uint64_t iwl_read(void *opaque, hwaddr a, unsigned size)
{
    Iwl9State *s = opaque;
    uint32_t v;

    reset_settled(s, "read", a);
    switch (a) {
    case HBUS_TARG_PRPH_RDAT:
        v = prph_read(s, s->prph_raddr);
        DBG(s, "prph read 0x%05x = 0x%08x", s->prph_raddr & 0xfffff, v);
        return v;
    case HBUS_TARG_MEM_RDAT:
        v = sram_read(s, s->mem_raddr);
        s->mem_raddr += 4;
        return v;
    }
    switch (size) {
    case 1:
        return s->regs[a];
    case 2:
        return lduw_le_p(&s->regs[a]);
    default:
        return reg32(s, a);
    }
}

static void iwl_write(void *opaque, hwaddr a, uint64_t val, unsigned size)
{
    Iwl9State *s = opaque;
    uint32_t v = val;

    reset_settled(s, "write", a);
    if (size == 1) {
        s->regs[a] = v;
        return;
    }
    if (size == 2) {
        stw_le_p(&s->regs[a], v);
        return;
    }
    if (a >= RFH_Q0_FRBDCB_WIDX_TRG && a < RFH_Q0_FRBDCB_WIDX_TRG + 4 * NUM_RXQ) {
        int q = (a - RFH_Q0_FRBDCB_WIDX_TRG) / 4;

        if (s->rxq[q].valid && (v >= s->rxq[q].size || (v & 7))) {
            BAD("rxq %d: write index %u: not a multiple of 8 inside a ring of %u\n", q, v, s->rxq[q].size);
        }
        s->rxq[q].widx = v;
        DBG(s, "rxq %d widx %u", q, v);
        rxq_flush(s, q);
        return;
    }
    switch (a) {
    case CSR_RESET:
        if (v & CSR_RESET_REG_FLAG_SW_RESET) {
            DBG(s, "sw reset");
            if (s->fw != FW_OFF && (prph_read(s, RFH_RXF_DMA_CFG) || prph_read(s, SCD_TXFACT) ||
                                    !((reg32(s, CSR_RESET) | v) & CSR_RESET_REG_FLAG_STOP_MASTER))) {
                BAD("reset with DMA going on (receive 0x%x, scheduler 0x%x, bus master %s)\n",
                    prph_read(s, RFH_RXF_DMA_CFG), prph_read(s, SCD_TXFACT),
                    ((reg32(s, CSR_RESET) | v) & CSR_RESET_REG_FLAG_STOP_MASTER) ? "stopped" : "running");
            }
            fw_reset(s);
            set_reg32(s, CSR_MSIX_FH_INT_CAUSES_AD, 0);
            set_reg32(s, CSR_MSIX_HW_INT_CAUSES_AD, 0);
            set_reg32(s, FH_UCODE_LOAD_STATUS, 0);
            set_reg32(s, CSR_INT, 0);
            s->int_masked = 0;
            s->ict_on = false;
            irq_update(s);
            /* the interrupt set-up does not survive a reset */
            memset(&s->regs[CSR_MSIX_RX_IVAR(0)], 0, 16);
            memset(&s->regs[CSR_MSIX_IVAR(0)], 0, 48);
            prph_write(s, UREG_CHICK, 0);
            prph_write(s, SCD_TXFACT, 0);
            s->msix_automask = 0;
            s->chick_told = false;
            s->reset_at = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
        if (v & CSR_RESET_REG_FLAG_FORCE_NMI) {
            BAD("driver forced an NMI (it thinks the firmware hung)\n");
        }
        v &= ~(CSR_RESET_REG_FLAG_SW_RESET | CSR_RESET_REG_FLAG_FORCE_NMI);
        if (v & CSR_RESET_REG_FLAG_STOP_MASTER) {
            v |= CSR_RESET_REG_FLAG_MASTER_DISABLED;
        } else {
            v &= ~CSR_RESET_REG_FLAG_MASTER_DISABLED;
        }
        set_reg32(s, a, v);
        return;
    case CSR_GP_CNTRL:
        /* the MAC clock runs while the driver asks for access or has set INIT_DONE; never going to sleep;
         * the RF-kill bit reads 1 while the radio is allowed */
        v &= ~(CSR_GP_CNTRL_REG_FLAG_MAC_CLOCK_READY | CSR_GP_CNTRL_REG_FLAG_GOING_TO_SLEEP);
        if (v & (CSR_GP_CNTRL_REG_FLAG_INIT_DONE | CSR_GP_CNTRL_REG_FLAG_MAC_ACCESS_REQ)) {
            v |= CSR_GP_CNTRL_REG_FLAG_MAC_CLOCK_READY;
        }
        v &= ~CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW;
        v |= s->rfkill ? 0 : CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW;
        set_reg32(s, a, v);
        return;
    case CSR_HW_REV:
    case CSR_HW_RF_ID:
    case FH_TSSR_TX_STATUS_REG:
        return;                                 /* read-only */
    case CSR_INT:
        set_reg32(s, a, reg32(s, a) & ~v);     /* write 1 to clear */
        if (!s->ict_on) {
            s->int_masked &= ~v;
        }
        if (!msi_enabled(PCI_DEVICE(s)) && !msix_enabled(PCI_DEVICE(s))) {
            irq_update(s);
        }
        return;
    case CSR_INT_MASK:
        set_reg32(s, a, v);
        if (!msix_enabled(PCI_DEVICE(s))) {
            int_mask_written(s);
        }
        return;
    case CSR_DRAM_INT_TBL_REG:
        set_reg32(s, a, v);
        s->ict_on = v & CSR_DRAM_INT_TBL_ENABLE;
        s->ict_ba = (uint64_t)(v & 0x07ffffff) << 12;
        s->ict_idx = 0;
        DBG(s, "interrupt cause table %s at 0x%" PRIx64, s->ict_on ? "on" : "off", s->ict_ba);
        return;
    case CSR_UCODE_DRV_GP1_SET:
        set_reg32(s, CSR_UCODE_DRV_GP1, reg32(s, CSR_UCODE_DRV_GP1) | v);
        return;
    case CSR_UCODE_DRV_GP1_CLEAR:
        set_reg32(s, CSR_UCODE_DRV_GP1, reg32(s, CSR_UCODE_DRV_GP1) & ~v);
        return;
    case CSR_MSIX_FH_INT_CAUSES_AD:
    case CSR_MSIX_HW_INT_CAUSES_AD:
        set_reg32(s, a, reg32(s, a) & ~v);     /* write 1 to clear */
        return;
    case CSR_MSIX_AUTOMASK_ST_AD:
        msix_arm(s, v);
        return;
    case FH_TCSR_CHNL_TX_CONFIG_REG(FH_SRVC_CHNL):
        set_reg32(s, a, v);
        if (v & FH_TCSR_TX_CONFIG_DMA_ENABLE) {
            fw_load_chunk(s);
        }
        return;
    case FH_UCODE_LOAD_STATUS:
        /* the driver sets a bit per section it loaded for CPU1 (low half) and CPU2 (high half), and all of a
         * CPU's bits when it is complete: both complete start the firmware */
        set_reg32(s, a, v);
        DBG(s, "ucode load status 0x%08x", v);
        if (v == 0xffffffff) {
            fw_start(s);
        }
        return;
    case HBUS_TARG_PRPH_WADDR:
        s->prph_waddr = v;
        return;
    case HBUS_TARG_PRPH_RADDR:
        s->prph_raddr = v;
        return;
    case HBUS_TARG_PRPH_WDAT:
        DBG(s, "prph write 0x%05x = 0x%08x", s->prph_waddr & 0xfffff, v);
        prph_write(s, s->prph_waddr, v);
        return;
    case HBUS_TARG_MEM_RADDR:
        s->mem_raddr = v;
        return;
    case HBUS_TARG_MEM_WADDR:
        s->mem_waddr = v;
        return;
    case HBUS_TARG_MEM_WDAT:
        sram_write(s, s->mem_waddr, v);
        s->mem_waddr += 4;
        return;
    case HBUS_TARG_WRPTR: {
        /* the index in bits 0..7, the queue above it: an index that was not wrapped at 256 lands on another queue */
        unsigned qid = v >> 8, wr = v & 0xff;
        TxQ *q;

        if (qid >= IWL_GEN1_NUM_QUEUES) {
            BAD("write pointer 0x%08x: no queue %u; ignored\n", v, qid);
            return;
        }
        q = &s->txq[qid];
        if (!q->valid) {
            /* where the queue will start, written once just before it is enabled */
            if (s->fw == FW_ALIVE && q->primed) {
                BAD("txq %u: write pointer %u for a queue that is not "
                              "enabled\n", qid, wr);
            }
            q->primed = true;
            q->rd = q->wr = wr;
            return;
        }
        if (wr == q->rd && wr == q->wr) {
            return;                             /* the first index, written before the queue is turned on */
        }
        if (!prph_read(s, SCD_TXFACT) || !reg32(s, FH_KW_MEM_ADDR_REG) ||
            !(reg32(s, FH_TCSR_CHNL_TX_CONFIG_REG(0)) & FH_TCSR_TX_CONFIG_DMA_ENABLE)) {
            BAD("write pointer for queue %u, but the scheduler (0x%x), the TX channel (0x%x) or the keep-warm page "
                "(0x%x) is not set up; ignored\n", qid, prph_read(s, SCD_TXFACT),
                reg32(s, FH_TCSR_CHNL_TX_CONFIG_REG(0)), reg32(s, FH_KW_MEM_ADDR_REG));
            return;
        }
        if (qid == CMD_QUEUE && ((wr - q->rd) & 0xff) > IWL_GEN1_CMD_WINDOW) {
            BAD("command queue: write pointer %u with the read pointer at %u: "
                          "more than the %u commands a driver keeps; ignored\n", wr, q->rd, IWL_GEN1_CMD_WINDOW);
            return;
        }
        q->wr = wr;
        qemu_bh_schedule(s->bh);
        return;
    }
    }
    set_reg32(s, a, v);
}

static const MemoryRegionOps iwl_ops = {
    .read = iwl_read,
    .write = iwl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ---- the network behind the access points ------------------------------------------------------------------ */

static ssize_t iwl_net_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    Iwl9State *s = qemu_get_nic_opaque(nc);

    if (s->fw == FW_ALIVE && s->bss && size >= 14 && ((buf[0] & 1) || !memcmp(buf, s->link.sta, 6))) {
        ap_send_packet(s, buf, size);
    }
    return size;
}

static NetClientInfo iwl_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .receive = iwl_net_receive,
};

/* ---- device ---------------------------------------------------------------------------------------------- */

static void iwl_reset_regs(Iwl9State *s)
{
    Iwl9Class *k = IWL_9000_BASE_GET_CLASS(s);
    const uint8_t *mac = s->conf.macaddr.a;

    memset(s->regs, 0, sizeof(s->regs));
    set_reg32(s, CSR_HW_REV, k->hw_rev);
    set_reg32(s, CSR_HW_RF_ID, s->rf_id ? s->rf_id : k->rf_id);
    set_reg32(s, CSR_GP_CNTRL, s->rfkill ? 0 : CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW);
    set_reg32(s, FH_TSSR_TX_STATUS_REG, 0xffff0000);
    set_reg32(s, CSR_MSIX_FH_INT_MASK_AD, 0xffffffff);
    set_reg32(s, CSR_MSIX_HW_INT_MASK_AD, 0xffffffff);
    /* the MAC address, the way the card's OTP shows it in CSR (bytes 3..0 in the first word, 5..4 in the second) */
    set_reg32(s, CSR_MAC_ADDR0_OTP, mac[3] | mac[2] << 8 | mac[1] << 16 | (uint32_t)mac[0] << 24);
    set_reg32(s, CSR_MAC_ADDR1_OTP, mac[5] | mac[4] << 8);
    g_hash_table_remove_all(s->prph);
    g_hash_table_remove_all(s->sram);
    nvm_build(s);
}

static void iwl_reset(DeviceState *dev)
{
    Iwl9State *s = IWL_9000_BASE(dev);

    fw_reset(s);
    s->ict_on = false;
    s->int_masked = 0;
    iwl_reset_regs(s);
}

static void iwl_realize(PCIDevice *pd, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(pd);
    Iwl9Class *k = IWL_9000_BASE_GET_CLASS(s);
    int i;

    if (s->device_id) {
        pci_set_word(pd->config + PCI_DEVICE_ID, s->device_id);
    }
    if (s->subsystem_id) {
        pci_set_word(pd->config + PCI_SUBSYSTEM_ID, s->subsystem_id);
    } else {
        s->subsystem_id = pci_get_word(pd->config + PCI_SUBSYSTEM_ID);
    }
    if (!s->lmac_err_table) {
        s->lmac_err_table = k->lmac_err_table;
    }
    if (!s->umac_err_table) {
        s->umac_err_table = k->umac_err_table;
    }
    anx_ap_options(&s->ap_opts);
    pd->config[PCI_INTERRUPT_PIN] = 1;
    memory_region_init_io(&s->bar0, OBJECT(s), &iwl_ops, s, "iwl-9000-bar0", BAR0_SIZE);
    pci_register_bar(pd, 0, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64, &s->bar0);
    if (pcie_endpoint_cap_init(pd, 0x40) < 0) {
        error_setg(errp, "iwl-9000: PCIe capability");
        return;
    }
    if (pci_pm_init(pd, 0xc8, errp) < 0) {
        return;
    }
    if (msi_init(pd, 0xd0, 1, true, false, errp) < 0) {
        return;
    }
    if (msix_init(pd, MSIX_VECTORS, &s->bar0, 0, MSIX_TABLE_OFF, &s->bar0, 0, MSIX_PBA_OFF, 0xb0, errp) < 0) {
        return;
    }
    for (i = 0; i < MSIX_VECTORS; i++) {
        msix_vector_use(pd, i);
    }
    s->prph = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->sram = g_hash_table_new(g_direct_hash, g_direct_equal);
    for (i = 0; i < NUM_RXQ; i++) {
        g_queue_init(&s->rxq[i].pending);
    }
    s->boot_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, fw_booted, s);
    s->scan_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, scan_done, s);
    s->te_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, te_end, s);
    s->beacon_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, ap_beacon, s);
    s->link_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, ap_link_start, s);
    s->bh = qemu_bh_new_guarded(iwl_bh, s, &DEVICE(pd)->mem_reentrancy_guard);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&iwl_net_info, &s->conf, object_get_typename(OBJECT(s)), DEVICE(pd)->id,
                          &DEVICE(pd)->mem_reentrancy_guard, s);
    iwl_reset_regs(s);
}

static void iwl_exit(PCIDevice *pd)
{
    Iwl9State *s = IWL_9000_BASE(pd);

    fw_reset(s);
    anx_ap_link_stop(&s->link);
    timer_free(s->boot_timer);
    timer_free(s->scan_timer);
    timer_free(s->te_timer);
    timer_free(s->beacon_timer);
    timer_free(s->link_timer);
    qemu_bh_delete(s->bh);
    msix_uninit(pd, &s->bar0, &s->bar0);
    msi_uninit(pd);
    qemu_del_nic(s->nic);
    g_hash_table_destroy(s->prph);
    g_hash_table_destroy(s->sram);
}

static const Property iwl_props[] = {
    DEFINE_NIC_PROPERTIES(Iwl9State, conf),
    DEFINE_PROP_UINT32("device-id", Iwl9State, device_id, 0),
    DEFINE_PROP_UINT32("subsystem-id", Iwl9State, subsystem_id, 0),
    DEFINE_PROP_UINT32("rf-id", Iwl9State, rf_id, 0),  /* 0x108110: the 9462's and 9461's radio */
    DEFINE_PROP_UINT32("lmac-err-table", Iwl9State, lmac_err_table, 0),
    DEFINE_PROP_UINT32("umac-err-table", Iwl9State, umac_err_table, 0),
    DEFINE_PROP_BOOL("debug", Iwl9State, debug, false),
    DEFINE_PROP_UINT32("eapol-delay", Iwl9State, eapol_delay, 20),
    DEFINE_PROP_BOOL("roam-ap", Iwl9State, roam_ap, false),
    DEFINE_PROP_BOOL("lar", Iwl9State, lar, false),
    DEFINE_PROP_BOOL("ap5", Iwl9State, ap5, false),
    DEFINE_PROP_BOOL("hidden-ap", Iwl9State, hidden_ap, false),
    DEFINE_PROP_BOOL("ap-qos-always", Iwl9State, ap_qos_always, false),
    ANX_AP_PROPS(Iwl9State, ap_opts),
};

/* test aids, as in the AX200 model (qom-set DEV fw-crash|gtk-rekey|ptk-rekey on, tx-hold on|off) */
static bool iwl_get_false(Object *obj, Error **errp)
{
    return false;
}

static void iwl_set_fw_crash(Object *obj, bool value, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(obj);

    if (!value || s->fw != FW_ALIVE) {
        return;
    }
    DBG(s, "firmware crash (fw-crash)");
    fw_reset(s);
    for (int i = 0; i < 40; i++) {
        sram_write(s, s->lmac_err_table + 4 * i, 0);
    }
    for (int i = 0; i < 15; i++) {
        sram_write(s, s->umac_err_table + 4 * i, 0);
    }
    sram_write(s, s->lmac_err_table, 1);                    /* valid */
    sram_write(s, s->lmac_err_table + 4, 0x00000035);       /* error_id: SYSASSERT */
    sram_write(s, s->lmac_err_table + 4 * 7, 0x4d4f444c);   /* data1: "MODL" */
    sram_write(s, s->umac_err_table, 1);
    sram_write(s, s->umac_err_table + 4, 0x20000035);
    sram_write(s, s->umac_err_table + 4 * 6, 0x4d4f444c);
    raise_cause(s, true, MSIX_HW_CAUSE_SW_ERR);
}

static bool iwl_get_rfkill(Object *obj, Error **errp)
{
    return IWL_9000_BASE(obj)->rfkill;
}

static void iwl_set_rfkill(Object *obj, bool value, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(obj);

    if (s->rfkill == value) {
        return;
    }
    s->rfkill = value;
    if (!s->prph) {
        return;                                 /* set on the command line: not realized yet */
    }
    set_reg32(s, CSR_GP_CNTRL, (reg32(s, CSR_GP_CNTRL) & ~CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW) |
                               (value ? 0 : CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW));
    DBG(s, "radio switch %s", value ? "off" : "on");
    raise_cause(s, true, MSIX_HW_CAUSE_RF_KILL);
}

static void iwl_set_fw_hang(Object *obj, bool value, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(obj);

    if (value && s->fw == FW_ALIVE) {
        DBG(s, "firmware hangs (fw-hang)");
        s->hung = true;
    }
}

static void iwl_set_fh_error(Object *obj, bool value, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(obj);

    if (value && s->fw == FW_ALIVE) {
        DBG(s, "DMA error (fh-err)");
        s->hung = true;
        raise_cause(s, false, MSIX_FH_CAUSE_FH_ERR);
    }
}

static void iwl_set_ct_kill(Object *obj, bool value, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(obj);

    if (value && s->fw == FW_ALIVE) {
        uint8_t n[4] = { 115, 0, 0, 0 };        /* degrees */

        DBG(s, "too hot (ct-kill)");
        raise_cause(s, true, MSIX_HW_CAUSE_CT_KILL);
        notify(s, PHY_OPS_GROUP, CT_KILL_NOTIFICATION, n, sizeof(n));
    }
}

/* as in the AX200 model: access point N announces channel CH in five beacons and goes there (N*1000+CH) */
static void iwl_set_ap_switch(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(obj);
    uint32_t val;

    if (visit_type_uint32(v, name, &val, errp) && anx_ap(val / 1000)) {
        DBG(s, "ap %u goes to channel %u", val / 1000, val % 1000);
        anx_ap_switch_channel(anx_ap(val / 1000), val % 1000, 5);
    }
}

/* 802.11b stations come and go: what ap-protection= says, at run time */
static bool iwl_get_ap_b_stations(Object *obj, Error **errp)
{
    return IWL_9000_BASE(obj)->ap_opts.protect;
}

static void iwl_set_ap_b_stations(Object *obj, bool value, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(obj);

    s->ap_opts.protect = value;
    anx_ap_options(&s->ap_opts);
}

static void iwl_set_gtk_rekey(Object *obj, bool value, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(obj);

    if (value && s->associated) {
        bool ok = anx_ap_group_rekey(&s->link);

        DBG(s, "ap: group key handshake %s", ok ? "started" : "not possible now");
    }
}

static void iwl_set_ptk_rekey(Object *obj, bool value, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(obj);

    if (value && s->associated) {
        bool ok = anx_ap_pairwise_rekey(&s->link);

        DBG(s, "ap: pairwise rekey %s", ok ? "started" : "not possible now");
    }
}

static bool iwl_get_tx_hold(Object *obj, Error **errp)
{
    return IWL_9000_BASE(obj)->tx_hold;
}

static void iwl_set_tx_hold(Object *obj, bool value, Error **errp)
{
    Iwl9State *s = IWL_9000_BASE(obj);

    s->tx_hold = value;
    if (!value && s->bh) {                      /* (set with -device: there is no queue yet) */
        qemu_bh_schedule(s->bh);
    }
}

static void iwl_instance_init(Object *obj)
{
    Iwl9State *s = IWL_9000_BASE(obj);

    object_property_add_uint32_ptr(obj, "aps-off", &s->aps_off, OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "max-rate", &s->max_rate, OBJ_PROP_FLAG_READWRITE);
    object_property_add_uint32_ptr(obj, "loss", &s->loss, OBJ_PROP_FLAG_READWRITE);
    object_property_add_bool(obj, "fw-crash", iwl_get_false, iwl_set_fw_crash);
    object_property_add_bool(obj, "gtk-rekey", iwl_get_false, iwl_set_gtk_rekey);
    object_property_add_bool(obj, "ptk-rekey", iwl_get_false, iwl_set_ptk_rekey);
    object_property_add_bool(obj, "tx-hold", iwl_get_tx_hold, iwl_set_tx_hold);
    object_property_add_bool(obj, "rf-kill", iwl_get_rfkill, iwl_set_rfkill);
    object_property_add(obj, "ap-switch", "uint32", NULL, iwl_set_ap_switch, NULL, NULL);
    object_property_add_bool(obj, "ap-b-stations", iwl_get_ap_b_stations, iwl_set_ap_b_stations);
    object_property_add_bool(obj, "fw-hang", iwl_get_false, iwl_set_fw_hang);
    object_property_add_bool(obj, "fh-err", iwl_get_false, iwl_set_fh_error);
    object_property_add_bool(obj, "ct-kill", iwl_get_false, iwl_set_ct_kill);
}

static void iwl_base_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = iwl_realize;
    k->exit = iwl_exit;
    k->vendor_id = PCI_VENDOR_ID_INTEL;
    k->subsystem_vendor_id = PCI_VENDOR_ID_INTEL;
    k->class_id = PCI_CLASS_NETWORK_OTHER;
    device_class_set_legacy_reset(dc, iwl_reset);
    device_class_set_props(dc, iwl_props);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static void iwl_9260_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    Iwl9Class *c = IWL_9000_BASE_CLASS(klass);

    k->device_id = 0x2526;
    k->subsystem_id = 0x0014;           /* the M.2 9260NGW */
    k->revision = 0x29;
    c->hw_rev = IWL_9260_HW_REV;
    c->rf_id = IWL_JF2_RF_ID;
    c->lmac_err_table = 0x00813af4;     /* iwlwifi-9260-th-b0-jf-b0-46's runtime image */
    c->umac_err_table = 0x008800c4;
    dc->desc = "Intel Wireless-AC 9260 (modelled at the driver interface)";
}

static void iwl_9560_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    Iwl9Class *c = IWL_9000_BASE_CLASS(klass);

    k->device_id = 0x9df0;              /* Cannon Point-LP; device-id= for a370, 31dc, 30dc, 271b, 271c */
    k->subsystem_id = 0x0034;
    k->revision = 0x11;
    c->hw_rev = IWL_9560_HW_REV;
    c->rf_id = IWL_JF2_RF_ID;
    c->lmac_err_table = 0x00813a30;     /* iwlwifi-9000-pu-b0-jf-b0-46's runtime image */
    c->umac_err_table = 0x008800c4;
    dc->desc = "Intel Wireless-AC 9560, CNVi (modelled at the driver interface)";
}

static const TypeInfo iwl_types[] = {
    {
        .name = TYPE_IWL_9000_BASE,
        .parent = TYPE_PCI_DEVICE,
        .instance_size = sizeof(Iwl9State),
        .instance_init = iwl_instance_init,
        .class_size = sizeof(Iwl9Class),
        .class_init = iwl_base_class_init,
        .abstract = true,
        .interfaces = (const InterfaceInfo[]) {
            { INTERFACE_PCIE_DEVICE },
            { },
        },
    },
    {
        .name = TYPE_IWL_9260,
        .parent = TYPE_IWL_9000_BASE,
        .class_init = iwl_9260_class_init,
    },
    {
        .name = TYPE_IWL_9560,
        .parent = TYPE_IWL_9000_BASE,
        .class_init = iwl_9560_class_init,
    },
};

DEFINE_TYPES(iwl_types)
