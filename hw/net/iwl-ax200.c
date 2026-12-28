/*
 * Intel Wi-Fi 6 AX200 (8086:2723), modelled at the level its driver talks to it, and its integrated (CNVi)
 * siblings on the same host interface: the AX201, AX101 and AX203 (Qu/QuZ MAC in the chipset, HR radio), as the
 * types iwl-ax201, iwl-ax101 and iwl-ax203 (see the variant table below).
 *
 * Not a radio and not Intel's firmware: the firmware runs on the card's own CPUs and cannot run here, so this
 * device answers the way the firmware does at the host interface the driver sees (PCIe registers, the context
 * info boot, the RX/TX rings in host memory, commands and notifications). What the driver expects was read from
 * the Linux driver (drivers/net/wireless/intel/iwlwifi); no code was taken from it.
 *
 * Stages: (1) registers and the NIC handshake, (2) context info boot and ALIVE, (3) commands and NVM,
 * (4) scan, (5) data queues and association, (6) WPA2 with the keys in the "firmware", (7) data to a QEMU netdev.
 * docs/MODEL.md has where each stands.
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
#include "migration/vmstate.h"
#include "migration/qemu-file-types.h"
#include "system/runstate.h"
#include "iwl-ax200.h"
#include "iwl-gen3.h"
#include "anx_wifi_ap.h"

#define TYPE_IWL_AX200 "iwl-ax200"
#define TYPE_IWL_AX201 "iwl-ax201"
#define TYPE_IWL_AX101 "iwl-ax101"
#define TYPE_IWL_AX203 "iwl-ax203"
#define TYPE_IWL_AX210 "iwl-ax210"
#define TYPE_IWL_AX211 "iwl-ax211"
#define TYPE_IWL_AX211_MA "iwl-ax211-ma"
OBJECT_DECLARE_TYPE(IwlState, IwlClass, IWL_AX200)

/*
 * What tells the cards of this family apart at the host interface: the PCI ids, the MAC type and step in CSR_HW_REV
 * and the radio in CSR_HW_RF_ID (from which the driver picks its firmware file), whether the MAC is integrated
 * (CNVi: the driver then sets the boot-time LTR through peripheral registers and tells the firmware about the
 * platform's crystal in SOC_CONFIGURATION_CMD), the antennas the NVM reports, and the error-table addresses of the
 * firmware the driver loads (its debug-address TLVs 55 and 54, which the driver checks ALIVE against).
 * Every value can be overridden per instance (device-id, subsystem-id, hw-rev, rf-id, antennas, lmac-err-table,
 * umac-err-table), e.g. -device iwl-ax201,device-id=0x34f0,hw-rev=0x331 for an Ice Lake AX201 on Qu B0 firmware.
 */
typedef struct IwlVariant {
    const char *type;
    const char *desc;
    uint16_t device_id;
    uint16_t subsystem_id;
    uint32_t hw_rev;
    uint32_t rf_id;
    bool integrated;
    uint8_t antennas;
    uint32_t lmac_err_table;
    uint32_t umac_err_table;
    bool gen3;                  /* the AX210 generation's host interface (iwl-gen3.c.inc) */
    uint32_t sku_id;            /* gen3: ALIVE's SKU id (word 0), which names a section of the PNVM file */
} IwlVariant;

static const IwlVariant iwl_variants[] = {
    /* the retail AX200NGW, discrete; iwlwifi-cc-a0-77 */
    { TYPE_IWL_AX200, "Intel Wi-Fi 6 AX200 (modelled at the driver interface)",
      0x2723, 0x0084, IWL_AX200_HW_REV, IWL_AX200_RF_ID, false, 0x3, 0x004dff20, 0x00880128 },
    /* Comet Lake PCH (8086:02f0) with the AX201 module (subsystem 0x0074: RF id nibble 7 = HR); QuZ, so
     * iwlwifi-QuZ-a0-hr-b0-77. Qu-b0/Qu-c0 parts (Ice Lake 34f0, Jasper Lake 4df0) take hw-rev=0x331/0x332 */
    { TYPE_IWL_AX201, "Intel Wi-Fi 6 AX201 160MHz, CNVi (modelled at the driver interface)",
      0x02f0, 0x0074, IWL_QUZ_A0_HW_REV, IWL_RF_ID_HR2_B0, true, 0x3, 0x004affe0, 0x00880128 },
    /* Jasper Lake PCH (8086:4df0) with the 1x1 AX101 (HR1, subsystem 0x0244); Qu C0, iwlwifi-Qu-c0-hr-b0-77 */
    { TYPE_IWL_AX101, "Intel Wi-Fi 6 AX101, CNVi (modelled at the driver interface)",
      0x4df0, 0x0244, IWL_QU_C0_HW_REV, IWL_RF_ID_HR1_B0, true, 0x1, 0x004affe0, 0x00880128 },
    /* the AX203: HR2 limited to 80 MHz, which the subsystem id says (bit 9); on QuZ here (Comet Lake 06f0) */
    { TYPE_IWL_AX203, "Intel Wi-Fi 6 AX203, CNVi (modelled at the driver interface)",
      0x06f0, 0x0274, IWL_QUZ_A0_HW_REV, IWL_RF_ID_HR2_B0, true, 0x3, 0x004affe0, 0x00880128 },
    /* the AX210 generation (gen3 = true, the transport in iwl-gen3.c.inc): the M.2 AX210 (Ty MAC, GF radio,
     * iwlwifi-ty-a0-gf-a0), and the CNVi AX211 of 12th to 14th generation Core (So MAC, GF radio,
     * iwlwifi-so-a0-gf-a0). Other So parts by device-id; with rf-id=0x10a100 the radio is an HR one, the
     * 12th-generation AX201/AX203 (iwlwifi-so-a0-hr-b0). Error tables of the -89 files, which Linux 7.3 loads; the
     * SKU id names a section that the linux-firmware PNVM files have. */
    { TYPE_IWL_AX210, "Intel Wi-Fi 6E AX210 160MHz (modelled at the driver interface)",
      0x2725, 0x0024, IWL_TY_HW_REV, IWL_RF_ID_GF_A0, false, 0x3, 0x004f2358, 0x00471488, true, 0x000610d0 },
    { TYPE_IWL_AX211, "Intel Wi-Fi 6E AX211 160MHz, CNVi (modelled at the driver interface)",
      0x51f0, 0x0090, IWL_SO_HW_REV, IWL_RF_ID_GF_A0, true, 0x3, 0x004f3208, 0x004745a0, true, 0x000610d1 },
    /* the same module on Meteor Lake (Ma MAC, B step: iwlwifi-ma-b0-gf-a0-89, whose station commands are the MLD
     * API) */
    { TYPE_IWL_AX211_MA, "Intel Wi-Fi 6E AX211 160MHz on Meteor Lake, CNVi (modelled at the driver interface)",
      0x7e40, 0x0090, IWL_MA_B0_HW_REV, IWL_RF_ID_GF_A0, true, 0x3, 0x002f7208, 0x0024b5c0, true, 0x000610d1 },
};

struct IwlClass {
    PCIDeviceClass parent_class;
    const IwlVariant *variant;
};

#define BAR0_SIZE           (16 * KiB)
#define MSIX_VECTORS        16
#define MSIX_TABLE_OFF      0x2000
#define MSIX_PBA_OFF        0x3000
#define NUM_RXQ             16
#define NUM_TXQ             512
#define NUM_KEYS            8

typedef struct RxQ {
    bool valid;
    uint64_t free_ba;       /* free RBDs: le64 (buffer address | 12-bit vid) */
    uint64_t used_ba;       /* used RBDs: le32 vid */
    uint64_t stts_ba;       /* struct rb_status, closed_rb_num first */
    uint32_t size;          /* entries, power of two */
    uint32_t idx;           /* 12-bit running count of RBs handed back */
    uint32_t widx;          /* driver's write index: free RBDs up to here */
    GQueue pending;         /* GByteArray packets waiting for a free RB */
} RxQ;

#define IWL_WRPTR_MOD 256       /* TX write pointers wrap here */
#define IWL_WRPTR_MOD_GEN3 65536
#define WRPTR_MOD(s) ((s)->gen3 ? IWL_WRPTR_MOD_GEN3 : IWL_WRPTR_MOD)

typedef struct TxQ {
    bool valid;
    uint64_t tfd_ba;
    uint64_t bc_ba;
    uint32_t size;
    uint32_t rd;
    uint32_t wr;
    uint32_t sta_mask;      /* data queues: whose frames (one bit per firmware station) and which TID */
    uint8_t tid;
    uint16_t next_seq;      /* the firmware numbers QoS data frames itself */
} TxQ;

/* a key the driver installed: the firmware encrypts and decrypts with it */
typedef struct IwlKey {
    bool valid;
    uint32_t sta_mask;
    uint32_t id;
    uint32_t flags;
    uint8_t key[32];
    uint64_t tx_pn;
} IwlKey;

/* what the firmware keeps between commands (iwl-ax200-fw.c.inc) */
typedef struct FwPhy {
    bool valid;
    uint8_t band;
    uint32_t channel;
    uint32_t chains;
} FwPhy;
typedef struct FwMac {
    bool valid, legacy;
    uint8_t bssid[6];
    uint32_t assoc, aid, cck, ofdm, protection, short_preamble, short_slot, bi, dtim_interval;
    uint64_t dtim_tsf;
} FwMac;
typedef struct FwLink {                 /* a MAC on a PHY context: a binding, or a link of the MLD API */
    bool valid, active;
    uint8_t mac, phy;
} FwLink;
typedef struct FwSta {
    bool valid, tlc, drain;
    uint8_t mac;
    uint8_t addr[6];
} FwSta;

struct IwlState {
    PCIDevice parent_obj;
    MemoryRegion bar0;
    uint8_t regs[BAR0_SIZE];
    GHashTable *prph;
    GHashTable *sram;
    uint32_t prph_raddr, prph_waddr, mem_raddr, mem_waddr;

    enum { FW_OFF, FW_BOOTING, FW_ALIVE, FW_HUNG } fw;
    bool kicked;                /* the context info was read; CPU_INIT_RUN starts the firmware */
    struct {
        FwPhy phy[3];
        FwMac mac[4];
        FwLink link[4];
        FwSta sta[16];
        bool thermal;           /* TEMP_REPORTING_THRESHOLDS_CMD came: the firmware looks after the heat */
        uint32_t scan_chains;   /* SCAN_CFG_CMD's receive chains */
        uint64_t told;          /* the complaints made already */
    } fwc;
    unsigned beacons;           /* since the association */
    bool scan_away;             /* a scan without an out-of-channel limit, while associated */
    uint16_t mcc;               /* the country last set */

    /* the chip around the firmware */
    int64_t reset_done;         /* a software reset is under way until then (ns) */
    bool dirty;                 /* reset with the persistence bit set: the reset did not clean it */
    bool gated;                 /* integrated: a power-gating cycle was made since the last start */
    uint64_t ivars[2];          /* interrupt table entries written since the last reset (0x2880..) */
    uint32_t vec_masked;        /* vectors masked by the hardware until the driver re-arms them */
    bool rf_kill;               /* the radio switch is off (rf-kill) */
    bool rb_wraps;              /* rb-count-wraps: closed_rb_num counts modulo the ring, not modulo 4096 */
    bool persistence;           /* persistence-bit: set when power comes on, as after some firmware */
    bool no_5ghz;               /* sku-no-5ghz: the NVM says this card has no 5 GHz */
    uint32_t rb_bytes;
    uint32_t cmd_queue;
    RxQ rxq[NUM_RXQ];
    TxQ txq[NUM_TXQ];
    QEMUTimer *boot_timer;
    QEMUBH *bh;
    VMChangeStateEntry *vm_state;   /* (the queues looked at again when the machine goes on: after a resume) */

    /* scan in progress: the channels asked for, answered when scan_timer fires */
    QEMUTimer *scan_timer;
    bool scanning;
    uint32_t scan_uid;
    uint8_t scan_channels[SCAN_MAX_CHANNELS];
    int scan_n;

    /* session protection: the firmware stays on the channel for an association */
    QEMUTimer *session_timer;
    IwlSessionProtNotif session;

    /* the access point the client authenticated with, and how far it got */
    const AnxAP *bss;
    bool associated;
    AnxAPLink link;
    AnxAPOptions ap_opts;
    QEMUTimer *beacon_timer;
    QEMUTimer *link_timer;
    IwlKey keys[NUM_KEYS];

    /* the network behind the access points */
    NICState *nic;
    NICConf conf;

    /* identity (0: the variant's value) */
    uint32_t device_id;
    uint32_t subsystem_id;
    uint32_t hw_rev;
    uint32_t rf_id;
    uint8_t antennas;
    bool integrated;

    /* the AX210 generation (iwl-gen3.c.inc) */
    bool gen3;
    uint32_t sku_id;
    char *fw_file, *pnvm_file;      /* what the driver under test loads, to compare with what it hands over */
    bool otp_blank;                 /* CSR_HW_RF_ID has no radio type */
    IwlGen3State g3;

    uint32_t lmac_err_table;
    uint32_t umac_err_table;
    bool debug;
    bool msi;               /* offer MSI next to MSI-X, as the cards do */
    /* test aid, settable at run time (qom-set DEV aps-off MASK): bit n switches simulated access point n off, so
     * it sends nothing (no beacons, scan answers, responses or data) and acknowledges nothing, as if it had gone
     * out of range; clearing the bit brings it back */
    uint32_t aps_off;
    uint32_t eapol_delay;
    bool roam_ap;
    bool lar;
    bool ap5;
    bool hidden_ap;                 /* an open network that hides its name, "anathema-hidden" on channel 6 */
    uint8_t scan_ssid[32];          /* the scan's direct_scan[0], and whether its channels ask for it (bit 0) */
    uint8_t scan_ssid_len;
    bool scan_chan_probe[SCAN_MAX_CHANNELS];                       /* an open 5 GHz network, "anathema-5g" on channel 36 */
    bool tx_hold;                   /* test aid: data queues are not served (a busy medium) */                       /* NVM says LAR: the driver must ask MCC_UPDATE for the channel map */                   /* a second BSS of "anathema" (channel 1, -60 dBm, 02:61:6e:61:74:04) */           /* ms from the association response to message 1 of the 4-way handshake */
};

static bool bring_up_ok(IwlState *s);
static uint64_t g3_rxb_free(IwlState *s, RxQ *q, uint32_t slot, uint32_t *vid);
static void g3_rxb_done(IwlState *s, RxQ *q, uint32_t slot, uint32_t vid, uint32_t closed);
static void g3_rxb_stale(IwlState *s, uint64_t buf, uint32_t off);

#define DBG(s, fmt, ...) do { \
    if ((s)->debug) { \
        qemu_log("iwl-ax200: " fmt "\n", ## __VA_ARGS__); \
    } \
} while (0)

/* ---- register file --------------------------------------------------------------------------------------- */

static uint32_t reg32(IwlState *s, hwaddr a)
{
    return ldl_le_p(&s->regs[a]);
}

static void set_reg32(IwlState *s, hwaddr a, uint32_t v)
{
    stl_le_p(&s->regs[a], v);
}

/* ---- interrupts (MSI-X) ---------------------------------------------------------------------------------- */

/* the vector a cause goes to: RX queues have their own IVAR bytes, the other FH causes (bits 16..31) and the HW
 * causes share one table, FH first */
static int cause_vector(IwlState *s, bool hw, int bit)
{
    hwaddr at = !hw && bit < 16 ? CSR_MSIX_RX_IVAR(bit) : CSR_MSIX_IVAR(hw ? bit + 16 : bit - 16);
    unsigned n = at - CSR_MSIX_RX_IVAR(0);

    if (!(s->ivars[n / 64] & BIT_ULL(n % 64))) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: %s cause %d raised, and its interrupt table entry was not written "
                      "since the last reset, which clears the table\n", hw ? "hw" : "fh", bit);
    }
    return s->regs[at] & 0x0f;
}

static void raise_vector(IwlState *s, int vec)
{
    if (s->vec_masked & BIT(vec)) {
        return;                         /* the driver has not re-armed it: the cause waits */
    }
    s->vec_masked |= BIT(vec);          /* the hardware masks a vector when it fires */
    msix_notify(PCI_DEVICE(s), vec);
    /* and clears the causes whose table entry does not say NON_AUTO_CLEAR (bit 7) */
    for (int bit = 0; bit < 64; bit++) {
        bool hw = bit >= 32;
        hwaddr causes = hw ? CSR_MSIX_HW_INT_CAUSES_AD : CSR_MSIX_FH_INT_CAUSES_AD;
        int b = bit & 31;
        uint8_t ivar = s->regs[!hw && b < 16 ? CSR_MSIX_RX_IVAR(b) : CSR_MSIX_IVAR(hw ? b + 16 : b - 16)];

        if ((ivar & 0x8f) == vec) {
            set_reg32(s, causes, reg32(s, causes) & ~BIT(b));
        }
    }
}

/* the driver re-arms vectors (write 1 to clear): causes that came meanwhile fire now */
static void rearm_vectors(IwlState *s, uint32_t v)
{
    int hw, bit;

    s->vec_masked &= ~v;
    for (hw = 0; hw < 2; hw++) {
        uint32_t causes = reg32(s, hw ? CSR_MSIX_HW_INT_CAUSES_AD : CSR_MSIX_FH_INT_CAUSES_AD) &
                          ~reg32(s, hw ? CSR_MSIX_HW_INT_MASK_AD : CSR_MSIX_FH_INT_MASK_AD);

        for (bit = 0; bit < 32; bit++) {
            if ((causes & BIT(bit)) && (v & BIT(cause_vector(s, hw, bit)))) {
                raise_vector(s, cause_vector(s, hw, bit));
            }
        }
    }
}

static uint32_t prph_read(IwlState *s, uint32_t addr);
static void rx_dma_cfg(IwlState *s, uint32_t val);

/* the key of a peripheral register in s->prph: 20 bits of address on the 22000 family, 24 on the AX210 generation, whose
 * UMAC registers are also UMAC_PRPH_GEN3 further up */
static uint32_t prph_key(IwlState *s, uint32_t addr)
{
    return s->gen3 ? addr & 0x00ffffff : PRPH(addr);
}

static uint32_t umac_prph(IwlState *s, uint32_t addr)
{
    return s->gen3 ? addr + UMAC_PRPH_GEN3 : addr;
}

static uint32_t rx_dma_reg(IwlState *s)
{
    return s->gen3 ? RFH_RXF_DMA_CFG_AX210 + UMAC_PRPH_GEN3 : RFH_RXF_DMA_CFG;
}

static void raise_cause(IwlState *s, bool hw, int bit)
{
    hwaddr causes = hw ? CSR_MSIX_HW_INT_CAUSES_AD : CSR_MSIX_FH_INT_CAUSES_AD;
    hwaddr mask = hw ? CSR_MSIX_HW_INT_MASK_AD : CSR_MSIX_FH_INT_MASK_AD;
    PCIDevice *pd = PCI_DEVICE(s);
    int vec;

    set_reg32(s, causes, reg32(s, causes) | BIT(bit));
    if (reg32(s, mask) & BIT(bit)) {
        DBG(s, "%s cause %d masked", hw ? "hw" : "fh", bit);
        return;
    }
    if (!msix_enabled(pd)) {
        /*
         * The card offers MSI as well, and an OS enables that unless its driver asks for MSI-X. The MSI-X cause and
         * mask registers this driver unmasked do nothing then: a card signals through CSR_INT and the ICT instead,
         * which a driver that set up MSI-X never looks at. No interrupt reaches it, here as on a card.
         */
        if (msi_enabled(pd)) {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: %s cause %d unmasked for MSI-X, but the OS enabled MSI: no "
                          "interrupt (the driver has to ask for MSI-X)\n", hw ? "hw" : "fh", bit);
        } else {
            qemu_log_mask(LOG_UNIMP, "iwl-ax200: interrupt with MSI-X off (INTx and the ICT are not modelled)\n");
        }
        return;
    }
    if (!(prph_read(s, umac_prph(s, UREG_CHICK)) & UREG_CHICK_MSIX_ENABLE) &&
        !(hw && bit == MSIX_HW_CAUSE_RF_KILL)) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: MSI-X is on, but UREG_CHICK does not say so since the last reset: no "
                      "interrupt\n");
        return;
    }
    vec = cause_vector(s, hw, bit);
    DBG(s, "%s cause %d -> vector %d", hw ? "hw" : "fh", bit, vec);
    raise_vector(s, vec);
}

/* ---- RX: packets from the "firmware" to the host ------------------------------------------------------- */

static bool rxq_has_free(RxQ *q)
{
    return q->valid && (q->idx & (q->size - 1)) != (q->widx & (q->size - 1));
}

/* puts as many waiting packets as fit into the next free RB, ends it with the invalid-frame marker, hands it
 * back (used RBD + rb_status) and interrupts */
static void rxq_flush(IwlState *s, int qid)
{
    RxQ *q = &s->rxq[qid];
    PCIDevice *pd = PCI_DEVICE(s);

    while (!g_queue_is_empty(&q->pending) && rxq_has_free(q)) {
        uint32_t slot = q->idx & (q->size - 1);
        uint64_t bd = 0;
        uint64_t buf;
        uint32_t vid, off = 0;
        uint8_t le[8];

        if (s->gen3) {
            buf = g3_rxb_free(s, q, slot, &vid);
        } else {
            pci_dma_read(pd, q->free_ba + slot * 8, &bd, 8);
            bd = le64_to_cpu(bd);
            buf = bd & ~0xfffULL;
            vid = bd & 0xfff;
        }

        while (!g_queue_is_empty(&q->pending)) {
            GByteArray *pkt = g_queue_peek_head(&q->pending);
            uint32_t need = ROUND_UP(pkt->len, FH_RSCSR_FRAME_ALIGN);

            if (off + need > s->rb_bytes) {
                if (off == 0) {
                    qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: packet of %u bytes does not fit an RB of %u\n",
                                  pkt->len, s->rb_bytes);
                    g_byte_array_free(g_queue_pop_head(&q->pending), true);
                    continue;
                }
                break;
            }
            pci_dma_write(pd, buf + off, pkt->data, pkt->len);
            off += need;
            g_byte_array_free(g_queue_pop_head(&q->pending), true);
            if (s->gen3) {
                break;                          /* this generation puts one packet in a buffer */
            }
        }
        if (s->gen3) {
            g3_rxb_stale(s, buf, off);          /* and nothing that says it was the last */
        } else if (off + 4 <= s->rb_bytes) {
            stl_le_p(le, FH_RSCSR_FRAME_INVALID);
            pci_dma_write(pd, buf + off, le, 4);
        }
        q->idx = (q->idx + 1) & (s->rb_wraps ? q->size - 1 : 0xfff);
        if (s->gen3) {
            g3_rxb_done(s, q, slot, vid, q->idx);
        } else {
            stl_le_p(le, vid);
            pci_dma_write(pd, q->used_ba + slot * 4, le, 4);
            stw_le_p(le, q->idx);           /* closed_rb_num */
            stw_le_p(le + 2, q->idx);       /* closed_fr_num */
            pci_dma_write(pd, q->stts_ba, le, 4);
        }
        DBG(s, "rxq %d: rb vid %u, %u bytes, closed %u", qid, vid, off, q->idx);
        raise_cause(s, false, qid);
    }
}

/* a packet as the driver reads it: le32 len_n_flags (length of header + payload, queue in bits 16..),
 * then the 4-byte command header (cmd, group, sequence) and the payload */
static void rx_packet(IwlState *s, int qid, uint8_t group, uint8_t cmd, uint16_t seq, const void *data,
                      size_t len)
{
    GByteArray *pkt;
    uint8_t hdr[8];

    if (s->fw == FW_HUNG) {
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

static void notify(IwlState *s, uint8_t group, uint8_t cmd, const void *data, size_t len)
{
    DBG(s, "notif %02x.%02x len %zu", group, cmd, len);
    rx_packet(s, 0, group, cmd, SEQ_RX_FRAME, data, len);
}

/* ---- firmware boot (context info) ------------------------------------------------------------------------ */

static void fw_reset(IwlState *s)
{
    int i;

    timer_del(s->boot_timer);
    timer_del(s->scan_timer);
    timer_del(s->session_timer);
    timer_del(s->beacon_timer);
    timer_del(s->link_timer);
    s->scanning = false;
    s->bss = NULL;
    s->associated = false;
    memset(&s->link, 0, sizeof(s->link));
    memset(s->keys, 0, sizeof(s->keys));
    memset(&s->fwc, 0, sizeof(s->fwc));
    s->scan_away = false;
    s->kicked = false;
    s->fw = FW_OFF;
    for (i = 0; i < NUM_RXQ; i++) {
        RxQ *q = &s->rxq[i];

        while (!g_queue_is_empty(&q->pending)) {
            g_byte_array_free(g_queue_pop_head(&q->pending), true);
        }
        q->valid = false;
        q->idx = q->widx = 0;
    }
    for (i = 0; i < NUM_TXQ; i++) {
        s->txq[i] = (TxQ){};
    }
}

#include "iwl-gen3.c.inc"

static void ctxt_info_kick(IwlState *s, uint64_t ba)
{
    PCIDevice *pd = PCI_DEVICE(s);
    IwlCtxtInfo ci;
    uint32_t flags, cb, rbsz;

    fw_reset(s);
    pci_dma_read(pd, ba, &ci, sizeof(ci));
    flags = le32_to_cpu(ci.control_flags);
    cb = (flags & CTXT_INFO_RB_CB_SIZE) >> 4;
    rbsz = (flags & CTXT_INFO_RB_SIZE) >> 9;
    switch (rbsz) {
    case 0x2: s->rb_bytes = 2 * KiB; break;
    case 0x4: s->rb_bytes = 4 * KiB; break;
    case 0x8: s->rb_bytes = 8 * KiB; break;
    case 0xa: s->rb_bytes = 16 * KiB; break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: context info RB size code 0x%x\n", rbsz);
        s->rb_bytes = 4 * KiB;
    }
    s->rxq[0] = (RxQ){
        .valid = true,
        .free_ba = le64_to_cpu(ci.free_rbd_addr),
        .used_ba = le64_to_cpu(ci.used_rbd_addr),
        .stts_ba = le64_to_cpu(ci.status_wr_ptr),
        .size = 1u << cb,
    };
    g_queue_init(&s->rxq[0].pending);
    s->cmd_queue = 0;
    s->txq[0] = (TxQ){
        .valid = true,
        .tfd_ba = le64_to_cpu(ci.cmd_queue_addr),
        .size = 1u << (ci.cmd_queue_size + 3),
    };
    DBG(s, "context info at 0x%" PRIx64 ": mac_id 0x%x, flags 0x%x, rxq0 %u x %u bytes, cmd queue %u, "
        "umac img0 0x%" PRIx64, ba, le16_to_cpu(ci.mac_id), flags, s->rxq[0].size, s->rb_bytes,
        s->txq[0].size, le64_to_cpu(ci.umac_img[0]));
    if (ci.version || le16_to_cpu(ci.size) != sizeof(ci) / 4 || !(flags & CTXT_INFO_TFD_FORMAT_LONG)) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: context info version %u, %u dwords, flags 0x%x: not what the boot "
                      "ROM takes\n", le16_to_cpu(ci.version), le16_to_cpu(ci.size), flags);
        return;
    }
    if (!ci.umac_img[0] || !ci.lmac_img[0]) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: context info without firmware sections\n");
        return;
    }
    s->kicked = true;
}

/* what has to have happened around the CPU before it starts; false when it does not start without */
static bool bring_up_ok(IwlState *s)
{
    if (s->dirty) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: the persistence bit (HPM_DEBUG) was set through the reset, so the "
                      "device was not cleaned: the firmware does not start\n");
        return false;
    }
    if (s->integrated && !s->gen3 && !s->gated) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: integrated part started without the power-gating cycle "
                      "(HPM_HIPM_GEN_CFG) and the second reset: some do not come up then\n");
    }
    if (!(reg32(s, CSR_GIO_CHICKEN_BITS) & CSR_GIO_CHICKEN_BITS_L1A_NO_L0S_RX) ||
        (reg32(s, CSR_DBG_HPET_MEM_REG) & CSR_DBG_HPET_MEM_REG_VAL) != CSR_DBG_HPET_MEM_REG_VAL ||
        !(reg32(s, CSR_HW_IF_CONFIG_REG) & CSR_HW_IF_CONFIG_REG_HAP_WAKE) ||
        !(reg32(s, CSR_GIO_REG) & CSR_GIO_REG_VAL_L0S_DISABLED)) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: started without the PCIe work-arounds (GIO_CHICKEN 0x%x, HPET_MEM "
                      "0x%x, HW_IF_CONFIG 0x%x, GIO_REG 0x%x): errors under load on a card\n",
                      reg32(s, CSR_GIO_CHICKEN_BITS), reg32(s, CSR_DBG_HPET_MEM_REG), reg32(s, CSR_HW_IF_CONFIG_REG),
                      reg32(s, CSR_GIO_REG));
    }
    s->gated = false;
    return true;
}

/* UREG_CPU_INIT_RUN: the CPU starts, with what the context info said */
static void cpu_init_run(IwlState *s)
{
    if (!s->kicked) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: CPU_INIT_RUN without a context info\n");
        return;
    }
    s->kicked = false;
    if (!bring_up_ok(s)) {
        return;
    }
    s->fw = FW_BOOTING;
    /* the firmware takes a few milliseconds to come up on the real card */
    timer_mod(s->boot_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 5);
}

static void fw_booted(void *opaque)
{
    IwlState *s = opaque;
    IwlAliveNtfV6 alive = {};

    s->fw = FW_ALIVE;
    rx_dma_cfg(s, 1);
    alive.status = cpu_to_le16(IWL_ALIVE_STATUS_OK);
    alive.lmac[0].ucode_major = cpu_to_le32(77);
    alive.lmac[0].ver_type = 0;
    alive.lmac[0].ver_subtype = 0;
    /* must match the firmware file's debug-address TLVs, which the driver checks the ALIVE against */
    alive.lmac[0].error_event_table_ptr = cpu_to_le32(s->lmac_err_table);
    alive.umac.umac_major = cpu_to_le32(77);
    alive.umac.error_info_addr = cpu_to_le32(s->umac_err_table);
    if (s->gen3) {
        g3_alive(s, &alive);
    }
    if (s->gen3) {
        raise_cause(s, true, MSIX_HW_CAUSE_IML);    /* the image loader has finished (integrated parts poll for it) */
    }
    /* the RFH is "configured" now: the driver restocks the RX queue on this interrupt */
    raise_cause(s, true, MSIX_HW_CAUSE_ALIVE);
    notify(s, LEGACY_GROUP, UCODE_ALIVE_NTFY, &alive, sizeof(alive));
}

/* ---- commands --------------------------------------------------------------------------------------------- */

static void respond(IwlState *s, const IwlHcmd *c, const void *data, size_t len)
{
    rx_packet(s, 0, c->group, c->cmd, c->seq, data, len);
}

static void respond_status(IwlState *s, const IwlHcmd *c, uint32_t status)
{
    uint32_t st = cpu_to_le32(status);

    respond(s, c, &st, 4);
}

#include "iwl-ax200-fw.c.inc"

/* ---- frames from the air ---------------------------------------------------------------------------------- */

/* 1 Mb/s CCK on 2.4 GHz, 6 Mb/s OFDM on 5 GHz, antenna A: every frame is "sent" at the basic rate */
static uint32_t legacy_rate(int channel)
{
    return (channel <= 14 ? RATE_MCS_MOD_TYPE_CCK : RATE_MCS_MOD_TYPE_LEGACY_OFDM) | (1u << RATE_MCS_ANT_POS);
}

/* an 802.11 frame (no FCS) as the firmware hands it to the host: REPLY_RX_MPDU_CMD with the 48-byte
 * descriptor ("v1" layout, rates in the version-2 format) */
static void rx_mpdu(IwlState *s, const uint8_t *frame, size_t len, int channel, int rssi, uint32_t extra_status)
{
    g_autofree uint8_t *p = g_malloc0(IWL_RX_DESC_SIZE_V1 + len + 2);
    IwlRxMpduDesc *d = (IwlRxMpduDesc *)p;
    bool g24 = channel <= 14;
    unsigned hdrlen = 24, front, pad;

    if (s->gen3) {
        g3_rx_mpdu(s, frame, len, channel, g24 ? PHY_BAND_24 : PHY_BAND_5, rssi, extra_status);
        return;
    }

    if ((frame[0] & 0x0c) == 0x08) {            /* data: QoS data has 2 more bytes of header */
        hdrlen = anx_ap_header_len(frame);
    }
    /* the firmware aligns the payload: 2 bytes after the MAC header, and after the CCMP header where it decrypted */
    front = hdrlen + ((extra_status & IWL_RX_MPDU_STATUS_DECRYPTED) ? IEEE80211_CCMP_HDR_LEN : 0);
    pad = front & 3;
    d->mpdu_len = cpu_to_le16(len + pad);
    d->mac_flags2 = ((hdrlen / 2) & IWL_RX_MPDU_MFLG2_HDR_LEN_MASK) | (pad ? IWL_RX_MPDU_MFLG2_PAD : 0);
    d->mac_phy_band = (g24 ? PHY_BAND_24 : PHY_BAND_5) << 6;
    d->status = cpu_to_le32(IWL_RX_MPDU_STATUS_CRC_OK | IWL_RX_MPDU_STATUS_OVERRUN_OK | extra_status);
    /* not part of a block-ack session */
    d->reorder_data = cpu_to_le32(IWL_RX_REORDER_DATA_INVALID_BAID << 24);
    d->rate_n_flags = cpu_to_le32(legacy_rate(channel));
    d->energy_a = -rssi;
    d->energy_b = -rssi;
    d->channel = channel;
    d->gp2_on_air_rise = cpu_to_le32(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
    d->tsf_on_air_rise = cpu_to_le64(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
    memcpy(p + IWL_RX_DESC_SIZE_V1, frame, MIN(front, len));
    if (len > front) {
        memcpy(p + IWL_RX_DESC_SIZE_V1 + front + pad, frame + front, len - front);
    }
    rx_packet(s, 0, LEGACY_GROUP, REPLY_RX_MPDU_CMD, SEQ_RX_FRAME, p, IWL_RX_DESC_SIZE_V1 + len + pad);
}

/* ---- the air: the access point at the other end ------------------------------------------------------------ */

/* the key the firmware would use: the pairwise one of a station for TX, by number for group frames received */
static IwlKey *key_find(IwlState *s, bool group, uint32_t sta_mask, uint32_t id)
{
    int i;

    for (i = 0; i < NUM_KEYS; i++) {
        IwlKey *k = &s->keys[i];

        if (!k->valid || (k->flags & IWL_SEC_KEY_FLAG_CIPHER_MASK) != IWL_SEC_KEY_FLAG_CIPHER_CCMP ||
            !!(k->flags & IWL_SEC_KEY_FLAG_MCAST_KEY) != group) {
            continue;
        }
        if (group ? k->id == id : (k->sta_mask & sta_mask) != 0) {
            return k;
        }
    }
    return NULL;
}

static bool ap_is_off(IwlState *s, const AnxAP *ap)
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

/* a frame from the access point the client is with, as the firmware would pass it up */
static void ap_send(IwlState *s, uint8_t *frame, size_t len, uint32_t extra_status)
{
    if (ap_is_off(s, s->bss) || s->rf_kill || !fw_receives(s)) {
        return;
    }
    rx_mpdu(s, frame, len, s->bss->channel, s->bss->rssi, extra_status);
    if (anx_ap_retry(frame)) {
        rx_mpdu(s, frame, len, s->bss->channel, s->bss->rssi, extra_status);    /* the same frame once more */
    }
}

static void ap_beacon(void *opaque)
{
    IwlState *s = opaque;
    uint8_t frame[ANX_AP_MGMT_MAX];

    if (!s->bss) {
        return;
    }
    /* the firmware only passes beacons up while a station context sits on the channel, so only the access
     * point the client is with sends them: mac80211 takes the DTIM period and its "AP alive" from them */
    ap_send(s, frame, anx_ap_beacon(s->bss, frame), 0);
    if (s->associated && ++s->beacons == 10) {
        fw_check_associated(s);
    }
    timer_mod(s->beacon_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 102400);
}

static void ap_send_packet(IwlState *s, const uint8_t *eth, size_t len);

/* EAPOL from the access point's side of the key agreement, as an unprotected data frame; once the keys are
 * agreed (a group key handshake) it goes protected with the pairwise key, as any other packet to the client */
static void ap_send_eapol(void *opaque, const uint8_t *eapol, size_t len)
{
    IwlState *s = opaque;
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

/*
 * A network packet from the access point to the client.  On a protected network the firmware decrypts it with the
 * key the driver installed, and hands it up with the CCMP header still there, the MIC gone and the status saying
 * so; a key that is missing or not the access point's means the frame never makes it to the host.
 */
static void ap_send_packet(IwlState *s, const uint8_t *eth, size_t len)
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
        IwlKey *k = key_find(s, group, ~0u, frame[anx_ap_header_len(frame) + 3] >> 6);
        const uint8_t *tk = group ? s->link.gtk : anx_ap_tk(&s->link);

        if (!k || memcmp(k->key, tk, 16)) {
            DBG(s, "rx: %s frame dropped, %s", group ? "group" : "unicast", k ? "MIC failure" : "no key");
            return;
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
    IwlState *s = opaque;
    uint8_t out[ANX_AP_MGMT_MAX];

    if (s->bss) {
        ap_send(s, out, anx_ap_deauth(s->bss, s->link.sta, reason, out), 0);
    }
}

/* a moment after the association response, the way an access point starts the key agreement: the client has
 * to have taken the response in first */
static void ap_link_start(void *opaque)
{
    IwlState *s = opaque;

    uint8_t sta[6];

    if (s->associated) {
        /* the link is cleared before the address is taken in: pass a copy */
        memcpy(sta, s->link.sta, 6);
        anx_ap_link_start(&s->link, s->bss, sta, ap_send_eapol, s);
        s->link.gone = ap_gone;
    }
}

static void ap_leave(IwlState *s)
{
    timer_del(s->beacon_timer);
    timer_del(s->link_timer);
    s->bss = NULL;
    s->associated = false;
    memset(&s->link, 0, sizeof(s->link));
}

/* a management frame the client sent: the access point it is for answers (open-system authentication only) */
static void ap_rx_mgmt(IwlState *s, const uint8_t *f, size_t len)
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
                continue;                       /* not asked, or switched off (aps-off, roam-ap) */
            }
            if (a->hidden && (len < 26 || ie[0] != 0 || !ie[1])) {
                continue;                       /* a hidden network answers only probes that name it */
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
            /* a new access point, or the same one from another station address (the driver changed its MAC
             * address): a new link */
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
        s->beacons = 0;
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
        /* the extension headers the driver lets through to here: hop-by-hop, routing, destination options */
        while ((proto == 0 || proto == 43 || proto == 60) && l4 + 8 <= eth + len) {
            size_t hl = (l4[1] + 1) * 8;

            if (hl > l4len) {
                return;
            }
            proto = l4[0];
            l4 += hl;
            l4len -= hl;
        }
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

/* a data frame the client sent, as it went on the air */
static void ap_rx_data(IwlState *s, const uint8_t *f, size_t len, const IwlKey *key, bool csum)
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

/* whether the frame reached someone who acknowledges it (or needs no acknowledgement) */
static bool ap_acks(IwlState *s, const uint8_t *f)
{
    const AnxAP *ap = anx_ap_by_bssid(f + 4);

    return (f[4] & 1) || (ap && !ap_is_off(s, ap));
}

/* a frame the client sent, as it went on the air; KEY: what the firmware encrypted it with; CSUM: the firmware
 * was to fill in the TCP/UDP checksum */
static void ap_rx(IwlState *s, const uint8_t *f, size_t len, const IwlKey *key, bool csum)
{
    /* a switched-off access point hears nothing; the others still do (a client that lost its AP may go to
     * another one; probe requests are answered per access point in ap_rx_mgmt) */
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
    IwlState *s = opaque;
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
        if (i == s->scan_n) {
            continue;
        }
        if (ap_is_off(s, ap)) {
            DBG(s, "scan: %s is switched off", ap->ssid);
            continue;
        }
        if (ap->hidden && s->scan_chan_probe[i] && s->scan_ssid_len == strlen(ap->ssid) &&
            !memcmp(s->scan_ssid, ap->ssid, s->scan_ssid_len)) {
            /* the firmware probed for it by name on this channel: the probe response names it */
            len = anx_ap_probe_response(ap, s->link.sta[0] ? s->link.sta : s->conf.macaddr.a, frame);
            DBG(s, "scan: %s on channel %d answers the directed probe", ap->ssid, ap->channel);
        } else {
            len = anx_ap_beacon(ap, frame);
            DBG(s, "scan: %s on channel %d%s", ap->ssid, ap->channel, ap->hidden ? " (beacon without its name)" : "");
        }
        rx_mpdu(s, frame, len, ap->channel, ap->rssi, 0);
    }
    s->scanning = s->scan_away = false;
    c.uid = cpu_to_le32(s->scan_uid);
    c.last_schedule = 1;
    c.last_iter = 1;
    c.status = IWL_SCAN_OFFLOAD_COMPLETED;
    notify(s, LEGACY_GROUP, SCAN_COMPLETE_UMAC, &c, sizeof(c));
}

/* 2.4 GHz 1..14, then 5 GHz 36..144 and 149..181 in steps of 4: the "extended" NVM channel list (51 entries) */
static uint32_t nvm_channel_flags(IwlState *s, int idx)
{
    const uint32_t base = NVM_CHANNEL_VALID | NVM_CHANNEL_IBSS | NVM_CHANNEL_ACTIVE | NVM_CHANNEL_20MHZ |
                          NVM_CHANNEL_40MHZ;
    int ch;

    if (idx < 14) {
        /* channel 14 is Japan-only 802.11b: off; the US end at 11 */
        return idx == 13 || (idx >= 11 && s->mcc == 0x5553) ? 0 : base;
    }
    if (s->no_5ghz) {
        return base;                            /* (the SKU flags say no; the profile alone does not) */
    }
    ch = 36 + (idx - 14) * 4 + (idx >= 42);
    if ((ch >= 36 && ch <= 64) || (ch >= 100 && ch <= 144) || (ch >= 149 && ch <= 165)) {
        uint32_t f = base | NVM_CHANNEL_80MHZ | NVM_CHANNEL_160MHZ;

        if (ch >= 52 && ch <= 144) {
            f |= NVM_CHANNEL_RADAR;
        }
        if (ch >= 149) {
            f &= ~NVM_CHANNEL_160MHZ;
        }
        return f;
    }
    return 0;
}

/* by channel number, and with the bands the card has */
static uint32_t channel_flags(IwlState *s, int ch)
{
    int idx = ch >= 1 && ch <= 14 ? ch - 1 : ch >= 36 && ch <= 144 && !(ch % 4) ? 14 + (ch - 36) / 4 :
              ch >= 149 && ch <= 181 && ch % 4 == 1 ? 42 + (ch - 149) / 4 : -1;

    return idx < 0 || (s->no_5ghz && ch > 14) ? 0 : nvm_channel_flags(s, idx);
}

static void cmd_scan_req(IwlState *s, const IwlHcmd *c)
{
    int i, n;
    bool linked;

    if (c->len < SCAN_REQ_CHANNELS_OFF) {
        respond_status(s, c, 1);
        return;
    }
    s->scan_uid = ldl_le_p(c->data);
    n = c->data[SCAN_REQ_COUNT_OFF];
    s->scan_n = 0;
    if (!s->fwc.thermal) {
        BAD_ONCE(s, T_THERMAL, "no TEMP_REPORTING_THRESHOLDS_CMD since the start: nobody looks after the heat");
    }
    if (!s->fwc.scan_chains) {
        BAD_ONCE(s, T_SCAN_CHAINS, "scan without receive chains (SCAN_CFG_CMD)");
    }
    for (i = 0; i < n && SCAN_REQ_CHANNELS_OFF + i * 8 + 8 <= c->len; i++) {
        uint8_t ch = c->data[SCAN_REQ_CHANNELS_OFF + i * 8 + 4], band = c->data[SCAN_REQ_CHANNELS_OFF + i * 8 + 5];

        unsigned want = ch > 14 ? PHY_BAND_5 : PHY_BAND_24;

        /* from version 17 on (the AX210 generation's -89 firmware) the band is in the flags, bits 30 and 31 */
        if (s->gen3 && band != want) {
            band = ldl_le_p(c->data + SCAN_REQ_CHANNELS_OFF + i * 8) >> 30;
        }
        if (!(channel_flags(s, ch) & NVM_CHANNEL_VALID) || band != want) {
            BAD(s, "scan refused: channel %u in band %u is not one this card may use here", ch, band);
            respond_status(s, c, 1);
            return;
        }
    }
    for (i = 0, linked = false; i < ARRAY_SIZE(s->fwc.mac); i++) {
        linked |= s->fwc.mac[i].valid && s->fwc.mac[i].assoc;
    }
    s->scan_away = linked && (!ldl_le_p(c->data + SCAN_REQ_MAX_OUT_OFF) ||
                                     !ldl_le_p(c->data + SCAN_REQ_MAX_OUT_OFF + 8));
    if (s->scan_away) {
        BAD_ONCE(s, T_SCAN_OUT, "scan while associated without max_out_of_time and suspend_time: off the access point's "
                 "channel for all of it");
    }
    for (i = 0; i < n && s->scan_n < SCAN_MAX_CHANNELS; i++) {
        uint32_t off = SCAN_REQ_CHANNELS_OFF + i * 8;

        if (off + 8 > c->len) {
            break;
        }
        s->scan_chan_probe[s->scan_n] = ldl_le_p(c->data + off) & 1;   /* SSID bitmap: direct_scan[0] */
        s->scan_channels[s->scan_n++] = c->data[off + 4];
    }
    /* probe_params.direct_scan[0] of iwl_scan_req_umac_v17 (id, len, ssid[32]) */
    s->scan_ssid_len = 0;
    if (c->len >= SCAN_REQ_DIRECT_SSID_OFF + 34 && c->data[SCAN_REQ_DIRECT_SSID_OFF] == 0 &&
        c->data[SCAN_REQ_DIRECT_SSID_OFF + 1] <= 32) {
        s->scan_ssid_len = c->data[SCAN_REQ_DIRECT_SSID_OFF + 1];
        memcpy(s->scan_ssid, c->data + SCAN_REQ_DIRECT_SSID_OFF + 2, s->scan_ssid_len);
    }
    DBG(s, "scan uid %u: %d channels", s->scan_uid, s->scan_n);
    s->scanning = true;
    respond_status(s, c, 0);
    /* a real scan dwells on each channel; a short while for all of them is enough here */
    timer_mod(s->scan_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 20 + s->scan_n * (s->scan_away ? 60 : 1));
}

static void cmd_scan_abort(IwlState *s, const IwlHcmd *c)
{
    respond_status(s, c, 0);
    if (s->scanning) {
        IwlUmacScanComplete n = {};

        timer_del(s->scan_timer);
        s->scanning = s->scan_away = false;
        n.uid = cpu_to_le32(s->scan_uid);
        n.status = IWL_SCAN_OFFLOAD_ABORTED;
        notify(s, LEGACY_GROUP, SCAN_COMPLETE_UMAC, &n, sizeof(n));
    }
}

static void cmd_nvm_get_info(IwlState *s, const IwlHcmd *c)
{
    IwlNvmGetInfoRspV4 r = {};
    int i;

    r.nvm_version = cpu_to_le16(0x0a1d);
    r.n_hw_addrs = 1;
    r.mac_sku_flags = cpu_to_le32(NVM_MAC_SKU_FLAGS_BAND_2_4_ENABLED |
                                  (s->no_5ghz ? 0 : NVM_MAC_SKU_FLAGS_BAND_5_2_ENABLED) |
                                  NVM_MAC_SKU_FLAGS_802_11N_ENABLED | NVM_MAC_SKU_FLAGS_802_11AC_ENABLED |
                                  NVM_MAC_SKU_FLAGS_802_11AX_ENABLED);
    r.tx_chains = cpu_to_le32(s->antennas);
    r.rx_chains = cpu_to_le32(s->antennas);
    /* without lar=on, no LAR: the channel list below is the regulatory answer, no MCC exchange. With it (as on
     * most real cards), the driver asks MCC_UPDATE for the channel map */
    r.lar_enabled = cpu_to_le32(s->lar ? 1 : 0);
    r.n_channels = cpu_to_le32(IWL_NVM_NUM_CHANNELS_EXT);
    for (i = 0; i < IWL_NVM_NUM_CHANNELS_EXT; i++) {
        r.channel_profile[i] = cpu_to_le32(nvm_channel_flags(s, i));
    }
    respond(s, c, &r, sizeof(r));
}

/* data queues live in host memory like the command queue; the firmware picks their numbers */
static void cmd_scd_queue_cfg(IwlState *s, const IwlHcmd *c)
{
    IwlScdQueueCfgCmd q = {};
    IwlTxQueueCfgRsp r = {};
    uint32_t op;
    int i;

    memcpy(&q, c->data, MIN(c->len, sizeof(q)));
    op = le32_to_cpu(q.operation);
    switch (op) {
    case IWL_SCD_QUEUE_ADD:
        for (i = 1; i < NUM_TXQ && s->txq[i].valid; i++) {
        }
        if (i == NUM_TXQ || le32_to_cpu(q.u.add.cb_size) > 12) {
            r.flags = cpu_to_le16(1);
            respond(s, c, &r, sizeof(r));
            return;
        }
        for (int sta = 0; sta < ARRAY_SIZE(s->fwc.sta); sta++) {
            if ((le32_to_cpu(q.u.add.sta_mask) & BIT(sta)) && !s->fwc.sta[sta].valid) {
                fw_assert(s, "TX queue for station %d, which does not exist", sta);
                return;
            }
        }
        s->txq[i] = (TxQ){
            .valid = true,
            .tfd_ba = le64_to_cpu(q.u.add.tfdq_dram_addr),
            .bc_ba = le64_to_cpu(q.u.add.bc_dram_addr),
            .size = 1u << (le32_to_cpu(q.u.add.cb_size) + 3),
            .sta_mask = le32_to_cpu(q.u.add.sta_mask),
            .tid = q.u.add.tid,
        };
        DBG(s, "txq %d: sta mask 0x%x tid %u, %u TFDs at 0x%" PRIx64, i, s->txq[i].sta_mask, s->txq[i].tid,
            s->txq[i].size, s->txq[i].tfd_ba);
        r.queue_number = cpu_to_le16(i);
        respond(s, c, &r, sizeof(r));
        return;
    case IWL_SCD_QUEUE_REMOVE:
    case IWL_SCD_QUEUE_MODIFY:
        for (i = 1; i < NUM_TXQ; i++) {
            TxQ *t = &s->txq[i];

            if (!t->valid || t->sta_mask != le32_to_cpu(q.u.remove.sta_mask) ||
                t->tid != le32_to_cpu(q.u.remove.tid)) {
                continue;
            }
            if (op == IWL_SCD_QUEUE_REMOVE) {
                if (t->rd != t->wr) {
                    fw_assert(s, "TX queue %d removed with %u frames in it (no drain and flush)", i,
                              (t->wr - t->rd) & (t->size - 1));
                    return;
                }
                DBG(s, "txq %d removed", i);
                *t = (TxQ){};
            } else {
                t->sta_mask = le32_to_cpu(q.u.modify.new_sta_mask);
            }
            r.queue_number = cpu_to_le16(i);
            break;
        }
        respond(s, c, &r, sizeof(r));
        return;
    }
    respond_status(s, c, 1);
}

static void cmd_sec_key(IwlState *s, const IwlHcmd *c)
{
    IwlSecKeyCmd k = {};
    uint32_t action, mcast;
    int i, free = -1;

    memcpy(&k, c->data, MIN(c->len, sizeof(k)));
    action = le32_to_cpu(k.action);
    respond_status(s, c, 0);
    for (i = 0; i < NUM_KEYS; i++) {
        IwlKey *key = &s->keys[i];

        if (!key->valid) {
            free = free < 0 ? i : free;
            continue;
        }
        switch (action) {
        case FW_CTXT_ACTION_ADD:
            mcast = le32_to_cpu(k.u.add.key_flags) & IWL_SEC_KEY_FLAG_MCAST_KEY;
            if (key->id == le32_to_cpu(k.u.add.key_id) && (key->flags & IWL_SEC_KEY_FLAG_MCAST_KEY) == mcast &&
                (key->sta_mask & le32_to_cpu(k.u.add.sta_mask))) {
                key->valid = false;             /* replaced */
                free = free < 0 ? i : free;
            }
            break;
        case FW_CTXT_ACTION_MODIFY:
            if (key->id == le32_to_cpu(k.u.modify.key_id) && key->sta_mask == le32_to_cpu(k.u.modify.old_sta_mask)) {
                key->sta_mask = le32_to_cpu(k.u.modify.new_sta_mask);
            }
            break;
        case FW_CTXT_ACTION_REMOVE:
            mcast = le32_to_cpu(k.u.remove.key_flags) & IWL_SEC_KEY_FLAG_MCAST_KEY;
            if (key->id == le32_to_cpu(k.u.remove.key_id) && (key->flags & IWL_SEC_KEY_FLAG_MCAST_KEY) == mcast &&
                (key->sta_mask & le32_to_cpu(k.u.remove.sta_mask))) {
                DBG(s, "key %u (%s) removed", key->id, mcast ? "group" : "pairwise");
                key->valid = false;
            }
            break;
        }
    }
    if (action != FW_CTXT_ACTION_ADD) {
        return;
    }
    if (free < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: no room for another key\n");
        return;
    }
    s->keys[free] = (IwlKey){
        .valid = true,
        .sta_mask = le32_to_cpu(k.u.add.sta_mask),
        .id = le32_to_cpu(k.u.add.key_id),
        .flags = le32_to_cpu(k.u.add.key_flags),
        .tx_pn = le64_to_cpu(k.u.add.tx_seq),
    };
    memcpy(s->keys[free].key, k.u.add.key, sizeof(k.u.add.key));
    DBG(s, "key %u (%s, flags 0x%x) for sta mask 0x%x", s->keys[free].id,
        (s->keys[free].flags & IWL_SEC_KEY_FLAG_MCAST_KEY) ? "group" : "pairwise", s->keys[free].flags,
        s->keys[free].sta_mask);
}

/* what still waits in the station's queues (tx-hold) is thrown away; the answer says which queues it has and where
 * they stood before and after */
static void cmd_txpath_flush(IwlState *s, const IwlHcmd *c)
{
    IwlTxPathFlushCmd f = {};
    IwlTxPathFlushRsp r = {};
    uint32_t sta;
    int i, n = 0;

    memcpy(&f, c->data, MIN(c->len, sizeof(f)));
    sta = le32_to_cpu(f.sta_id);
    for (i = 1; i < NUM_TXQ && n < IWL_TX_FLUSH_QUEUE_RSP && sta < 32; i++) {
        TxQ *q = &s->txq[i];

        if (!q->valid || !(q->sta_mask & BIT(sta)) || !(le16_to_cpu(f.tid_mask) & BIT(q->tid))) {
            continue;
        }
        r.queues[n].tid = cpu_to_le16(q->tid);
        r.queues[n].queue_num = cpu_to_le16(i);
        r.queues[n].read_before_flush = cpu_to_le16(q->rd & (q->size - 1));
        if (q->rd != q->wr) {
            DBG(s, "txq %d: %u frames flushed", i, (q->wr - q->rd) & (q->size - 1));
            q->rd = q->wr;
        }
        r.queues[n].read_after_flush = cpu_to_le16(q->rd & (q->size - 1));
        n++;
    }
    r.sta_id = cpu_to_le16(sta);
    r.num_flushed_queues = cpu_to_le16(n);
    respond(s, c, &r, sizeof(r));
}

/* numbers that keep the driver content: the signal of the access point, nothing measured */
static void cmd_statistics(IwlState *s, const IwlHcmd *c)
{
    IwlStatsOperNtfyV15 n = {};
    uint32_t energy = s->bss ? -s->bss->rssi : 0;
    int i;

    respond(s, c, NULL, 0);
    n.type = FW_STATISTICS_OPERATIONAL;
    n.version = 15;
    n.size = cpu_to_le16(sizeof(n));
    if (c->len >= 4 && (ldl_le_p(c->data) & IWL_STATISTICS_FLG_CLEAR)) {
        n.flags = cpu_to_le32(IWL_STATISTICS_FLG_CLEAR);
    }
    for (i = 0; i < IWL_STATS_MAC_COUNT; i++) {
        n.per_mac[i].beacon_filter_average_energy = cpu_to_le32(energy);
        n.per_mac[i].beacon_average_energy = cpu_to_le32(energy);
    }
    for (i = 0; i < IWL_STATS_STA_COUNT; i++) {
        n.per_sta_average_energy[i] = cpu_to_le32(energy);
    }
    notify(s, LEGACY_GROUP, STATISTICS_NOTIFICATION, &n, sizeof(n));
}

static void session_end(void *opaque)
{
    IwlState *s = opaque;

    s->session.start = 0;
    notify(s, MAC_CONF_GROUP, SESSION_PROTECTION_NOTIF, &s->session, sizeof(s->session));
}

/* the firmware is always free to sit on the channel, so a session starts at once and ends when its time is up;
 * mac80211 waits for the start before it sends the authentication */
static void cmd_session_protection(IwlState *s, const IwlHcmd *c)
{
    IwlSessionProtCmd p = {};

    memcpy(&p, c->data, MIN(c->len, sizeof(p)));
    respond_status(s, c, 0);
    if (le32_to_cpu(p.action) == FW_CTXT_ACTION_REMOVE) {
        /* the driver forgets the session when it removes it: no end notification */
        timer_del(s->session_timer);
        return;
    }
    if (le32_to_cpu(p.action) != FW_CTXT_ACTION_ADD) {
        return;
    }
    s->session = (IwlSessionProtNotif){
        .mac_link_id = cpu_to_le32(le32_to_cpu(p.id_and_color) & 0xff),
        .status = cpu_to_le32(1),
        .start = cpu_to_le32(1),
        .conf_id = p.conf_id,
    };
    notify(s, MAC_CONF_GROUP, SESSION_PROTECTION_NOTIF, &s->session, sizeof(s->session));
    timer_mod(s->session_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + le32_to_cpu(p.duration_tu) * 1024ULL);
}

/* MCC_UPDATE_CMD (LAR): the answer is the "world" domain ("ZZ") whatever was asked, with the NVM's channel
 * flags as the map (the US without channels 12 and 13). Layout: iwl_mcc_update_resp_v4 (notification version 5 for this firmware, below 8) */
static void cmd_mcc_update(IwlState *s, const IwlHcmd *c)
{
    struct QEMU_PACKED {
        uint32_t status;
        uint16_t mcc, cap, time, geo_info;
        uint8_t source_id, reserved[3];
        uint32_t n_channels;
        uint32_t channels[IWL_NVM_NUM_CHANNELS_EXT];
    } r = {};
    int i;

    r.status = cpu_to_le32(0);                  /* MCC_RESP_NEW_CHAN_PROFILE */
    /* "ZZ" asks for the NVM's own domain; a country is taken as told */
    s->mcc = c->len >= 2 ? lduw_le_p(c->data) : 0;
    r.mcc = cpu_to_le16(s->mcc);
    r.source_id = c->len >= 3 ? c->data[2] : 0;
    r.n_channels = cpu_to_le32(IWL_NVM_NUM_CHANNELS_EXT);
    for (i = 0; i < IWL_NVM_NUM_CHANNELS_EXT; i++) {
        r.channels[i] = cpu_to_le32(nvm_channel_flags(s, i) & 0xffff);
    }
    DBG(s, "MCC update: \"%c%c\" (source %u), %d channels", s->mcc >> 8, s->mcc & 0xff, r.source_id,
        IWL_NVM_NUM_CHANNELS_EXT);
    respond(s, c, &r, sizeof(r));
}

/*
 * What the platform's crystal and LTR need, per CNVi PCI id (the driver's per-id configuration, pcie/drv.c and
 * cfg/22000.c): the crystal start-up latency in us, the LTR apply delay code, and whether the low-latency crystal
 * flag goes with it. Unknown ids: no expectation.
 */
static bool cnvi_soc_expect(uint16_t dev, uint32_t *latency, uint32_t *delay, bool *low)
{
    switch (dev) {
    case 0x02f0: case 0x06f0:
        *latency = 500; *delay = 1; *low = false;       /* 200 us */
        return true;
    case 0x34f0: case 0x3df0: case 0x4df0:
        *latency = 1820; *delay = 3; *low = false;      /* 1820 us */
        return true;
    case 0x7e40: case 0x2729:                           /* Ma (AX210 generation) */
        *latency = 0; *delay = 0; *low = false;
        return true;
    case 0x7af0: case 0x7f70:                           /* So (AX210 generation) */
        *latency = 500; *delay = 1; *low = false;       /* 200 us */
        return true;
    case 0x43f0: case 0xa0f0:
    case 0x51f0: case 0x51f1: case 0x54f0: case 0x7a70:
        *latency = 12000; *delay = 2; *low = true;      /* 2500 us */
        return true;
    }
    return false;
}

/* SOC_CONFIGURATION_CMD (v1/v2): the firmware learns whether it is on a discrete card or a CNVi, and the CNVi's
 * crystal latency and LTR delay. Real firmware relies on it; the model only checks it against the part */
static void cmd_soc_config(IwlState *s, const IwlHcmd *c)
{
    uint32_t flags = c->len >= 4 ? ldl_le_p(c->data) : 0, latency = c->len >= 8 ? ldl_le_p(c->data + 4) : 0;
    uint32_t want_lat, want_delay;
    bool want_low;

    DBG(s, "soc config: flags 0x%x (%s, LTR delay %u%s), crystal latency %u us", flags,
        (flags & SOC_CONFIG_CMD_FLAGS_DISCRETE) ? "discrete" : "integrated",
        (flags & SOC_FLAGS_LTR_APPLY_DELAY_MASK) >> 2,
        (flags & SOC_CONFIG_CMD_FLAGS_LOW_LATENCY) ? ", low-latency crystal" : "", latency);
    if (!!(flags & SOC_CONFIG_CMD_FLAGS_DISCRETE) == s->integrated) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: SOC_CONFIGURATION_CMD says %s, the part is %s\n",
                      s->integrated ? "discrete" : "integrated", s->integrated ? "integrated (CNVi)" : "discrete");
    } else if (s->integrated && cnvi_soc_expect(s->device_id, &want_lat, &want_delay, &want_low) &&
               (latency != want_lat || ((flags & SOC_FLAGS_LTR_APPLY_DELAY_MASK) >> 2) != want_delay ||
                !!(flags & SOC_CONFIG_CMD_FLAGS_LOW_LATENCY) != want_low)) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: SOC_CONFIGURATION_CMD for 8086:%04x: latency %u, LTR delay %u, "
                      "low-latency %d; this platform wants %u, %u, %d\n", s->device_id, latency,
                      (flags & SOC_FLAGS_LTR_APPLY_DELAY_MASK) >> 2, !!(flags & SOC_CONFIG_CMD_FLAGS_LOW_LATENCY),
                      want_lat, want_delay, want_low);
    }
    respond_status(s, c, 0);
}

static void handle_cmd(IwlState *s, const IwlHcmd *c)
{
    uint16_t id = (c->group << 8) | c->cmd;
    uint32_t zero = 0;

    DBG(s, "cmd %02x.%02x v%u seq 0x%04x len %u", c->group, c->cmd, c->version, c->seq, c->len);
    if (!fw_length_ok(s, c)) {
        return;                                 /* the firmware is gone */
    }
    if (s->gen3 && g3_handle_cmd(s, c)) {
        return;
    }
    switch (id) {
    /* the contexts: what each needs to be there, and what it is checked for, is in iwl-ax200-fw.c.inc */
#define CTXT_CMD(_id, _fn) case _id: if (_fn) { respond_status(s, c, 0); } break
    CTXT_CMD(WIDE(LONG_GROUP, 0x08), fw_phy_context(s, c));
    CTXT_CMD(WIDE(DATA_PATH_GROUP, 0x08), fw_rlc_config(s, c));
    CTXT_CMD(WIDE(LONG_GROUP, 0x28), fw_mac_context(s, c));
    CTXT_CMD(WIDE(LONG_GROUP, 0x2b), fw_binding(s, c));
    CTXT_CMD(WIDE(LONG_GROUP, 0x18), fw_add_sta(s, c));
    CTXT_CMD(WIDE(LONG_GROUP, 0x19), fw_remove_sta(s, c->data[0]));
    CTXT_CMD(WIDE(MAC_CONF_GROUP, 0x08), fw_mac_config(s, c));
    CTXT_CMD(WIDE(MAC_CONF_GROUP, 0x09), fw_link_config(s, c));
    CTXT_CMD(WIDE(MAC_CONF_GROUP, 0x0a), fw_sta_config(s, c));
    CTXT_CMD(WIDE(MAC_CONF_GROUP, 0x0c), fw_remove_sta(s, ldl_le_p(c->data)));
    CTXT_CMD(WIDE(DATA_PATH_GROUP, 0x0f), fw_tlc_config(s, c));
    case WIDE(LONG_GROUP, 0x0c):                /* SCAN_CFG_CMD: ..., TX chains, RX chains */
        s->fwc.scan_chains = ldl_le_p(c->data + 8);
        respond_status(s, c, 0);
        break;
    case WIDE(PHY_OPS_GROUP, 0x04):             /* TEMP_REPORTING_THRESHOLDS_CMD */
        s->fwc.thermal = true;
        respond_status(s, c, 0);
        break;
    case WIDE(REGULATORY_AND_NVM_GROUP, NVM_ACCESS_COMPLETE):
        respond_status(s, c, 0);
        /* a unified image finishes its init once the NVM is settled */
        notify(s, LEGACY_GROUP, INIT_COMPLETE_NOTIF, &zero, 4);
        break;
    case WIDE(LONG_GROUP, 0xc8):                /* MCC_UPDATE_CMD */
        if (s->lar) {
            cmd_mcc_update(s, c);
            break;
        }
        respond_status(s, c, 0);
        break;
    case WIDE(REGULATORY_AND_NVM_GROUP, NVM_GET_INFO):
        cmd_nvm_get_info(s, c);
        break;
    case WIDE(LONG_GROUP, SCAN_REQ_UMAC):
        cmd_scan_req(s, c);
        break;
    case WIDE(LONG_GROUP, SCAN_ABORT_UMAC):
        cmd_scan_abort(s, c);
        break;
    case WIDE(DATA_PATH_GROUP, SCD_QUEUE_CONFIG_CMD):
        cmd_scd_queue_cfg(s, c);
        break;
    case WIDE(LONG_GROUP, TXPATH_FLUSH):
        cmd_txpath_flush(s, c);
        break;
    case WIDE(LONG_GROUP, STATISTICS_CMD):
        cmd_statistics(s, c);
        break;
    case WIDE(DATA_PATH_GROUP, SEC_KEY_CMD):
        cmd_sec_key(s, c);
        break;
    case WIDE(MAC_CONF_GROUP, SESSION_PROTECTION_CMD):
        cmd_session_protection(s, c);
        break;
    case WIDE(SYSTEM_GROUP, SOC_CONFIGURATION_CMD):
        cmd_soc_config(s, c);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "iwl-ax200: command %02x.%02x (v%u, %u bytes) answered with status 0\n",
                      c->group, c->cmd, c->version, c->len);
        respond_status(s, c, 0);
        break;
    }
}

/* reads one TFD and appends the buffers it points to; returns the number of buffers (TBs) the TFD lists */
static unsigned tfd_gather(IwlState *s, TxQ *q, uint32_t slot, GByteArray *buf)
{
    PCIDevice *pd = PCI_DEVICE(s);
    uint8_t tfd[IWL_TFD_SIZE];
    unsigned ntbs, i;

    pci_dma_read(pd, q->tfd_ba + (uint64_t)slot * IWL_TFD_SIZE, tfd, sizeof(tfd));
    ntbs = lduw_le_p(tfd) & 0x1f;
    for (i = 0; i < ntbs && i < IWL_TFH_NUM_TBS; i++) {
        uint16_t len = lduw_le_p(tfd + 2 + i * 10);
        uint64_t addr = ldq_le_p(tfd + 2 + i * 10 + 2);
        uint8_t *p;

        if (!len) {
            continue;
        }
        g_byte_array_set_size(buf, buf->len + len);
        p = buf->data + buf->len - len;
        pci_dma_read(pd, addr, p, len);
    }
    return ntbs;
}

/*
 * The byte-count table: one le16 per TFD of a data queue, which the scheduler uses to fetch the TFD and to size the
 * transmission.  Bits 0-11 are the length of the 802.11 frame (the TX command's len: header and payload, without
 * the command, the padding, or the CCMP header) in dwords, rounded up.  Bits 12-15 are how many 64-byte chunks of the
 * TFD itself are in use, minus one.  This model finds the frame through the TFD and does not need the table, so
 * check it: a driver that gets it wrong works here and not on a card.  The AX210 generation has the length in bytes
 * in bits 0-13 and the chunks in bits 14-15.
 */
static bool byte_count_ok(IwlState *s, int qid, TxQ *q, uint32_t slot, unsigned flen, unsigned ntbs)
{
    unsigned chunks = DIV_ROUND_UP(2 + ntbs * 10, 64) - 1;
    uint16_t want = s->gen3 ? flen | (chunks << 14) : DIV_ROUND_UP(flen, 4) | (chunks << 12);
    uint16_t got;

    pci_dma_read(PCI_DEVICE(s), q->bc_ba + slot * sizeof(got), &got, sizeof(got));
    got = le16_to_cpu(got);
    if (got == want) {
        return true;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: txq %d: byte-count entry %u is 0x%04x, should be 0x%04x for a %u-byte "
                  "frame in %u TBs; frame not sent\n", qid, slot, got, want, flen, ntbs);
    return false;
}

static void txq_process_cmd(IwlState *s, TxQ *q, uint32_t slot)
{
    g_autoptr(GByteArray) buf = g_byte_array_new();
    IwlHcmd c = {};

    tfd_gather(s, q, slot, buf);
    if (buf->len < 4) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: command TFD %u with %u bytes\n", slot, buf->len);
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
        c.len = lduw_le_p(buf->data + 4);
        c.version = buf->data[7];
        c.data = buf->data + 8;
        if (c.len > buf->len - 8) {
            c.len = buf->len - 8;
        }
    } else {
        c.data = buf->data + 4;
        c.len = buf->len - 4;
    }
    handle_cmd(s, &c);
}

/*
 * A frame on a data queue.  The TBs hold, back to back: the 4-byte command header, the TX command, the MAC header
 * (2 bytes of padding after it when its length is not a multiple of 4), then the payload.  The firmware sends it
 * and answers with a TX_CMD response; here "sending" is handing it to the access point.
 */
static void txq_process_frame(IwlState *s, int qid, TxQ *q, uint32_t slot)
{
    g_autoptr(GByteArray) buf = g_byte_array_new();
    size_t cmd_end = 4 + sizeof(IwlTxCmdGen2);
    IwlTxCmdGen2 tx;
    IwlTxResp r = {};
    IwlKey *key = NULL;
    g_autofree uint8_t *frame = NULL;
    unsigned hdrlen, pad, flen, sta, ntbs;
    uint16_t seq, len;
    uint32_t offload, flags, rate_n_flags;
    unsigned rate = 0;
    const AnxAP *ap;
    FwPhy *phy;
    bool sent;

    ntbs = tfd_gather(s, q, slot, buf);
    if (s->gen3 ? !g3_tx_cmd(buf, &len, &flags, &offload, &rate_n_flags, &cmd_end) : buf->len < cmd_end) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: txq %d: TFD %u with %u bytes\n", qid, slot, buf->len);
        return;
    }
    seq = lduw_le_p(buf->data + 2);
    if (!s->gen3) {
        memcpy(&tx, buf->data + 4, sizeof(tx));
        len = le16_to_cpu(tx.len);
        flags = le32_to_cpu(tx.flags);
        offload = le16_to_cpu(tx.offload_assist);
        rate_n_flags = le32_to_cpu(tx.rate_n_flags);
    }
    hdrlen = ((offload >> TX_CMD_OFFLD_MH_SIZE_POS) & TX_CMD_OFFLD_MH_SIZE_MASK) * 2;
    pad = (offload & TX_CMD_OFFLD_PAD) ? 2 : 0;
    flen = len;
    if (hdrlen < 10 || flen < hdrlen || cmd_end + pad + flen > buf->len) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: txq %d: bad TX command (header %u, frame %u, TBs %u)\n",
                      qid, hdrlen, flen, buf->len);
        return;
    }
    sent = byte_count_ok(s, qid, q, slot, flen, ntbs);
    sta = q->sta_mask ? ctz32(q->sta_mask) : 0;
    phy = fw_sta_phy(s, sta);
    if (!phy || !phy->valid) {
        BAD_ONCE(s, T_NOSTA, "frame for station %u, whose MAC is on no PHY context", sta);
        sent = false;
    } else if (s->fwc.sta[sta].drain || s->rf_kill) {
        sent = false;
    } else if (flags & IWL_TX_FLAGS_CMD_RATE) {
        rate = fw_tx_rate(s, rate_n_flags, phy->channel);
    } else if (!s->fwc.sta[sta].tlc) {
        BAD_ONCE(s, T_TLC, "frame without a rate, and the firmware was never told the station's rates "
                 "(TLC_MNG_CONFIG_CMD): not sent");
        sent = false;
    }
    frame = g_malloc(flen + IEEE80211_CCMP_HDR_LEN);
    memcpy(frame, buf->data + cmd_end, hdrlen);
    memcpy(frame + hdrlen, buf->data + cmd_end + hdrlen + pad, flen - hdrlen);
    if ((frame[0] & 0x8c) == 0x88 && hdrlen >= 26) {
        /* QoS data: sequence numbers are the firmware's job in this API */
        stw_le_p(frame + 22, (q->next_seq << 4) | (lduw_le_p(frame + 22) & 0xf));
        q->next_seq = (q->next_seq + 1) & 0xfff;
    }
    if ((frame[0] & 0x0c) == 0x08 && !(flags & IWL_TX_FLAGS_ENCRYPT_DIS)) {
        /* the firmware encrypts: it puts in the CCMP header with the key's next packet number; the payload stays
         * in clear here, the access point side takes it that way (and checks the key was the agreed one) */
        key = key_find(s, false, q->sta_mask, 0);
        if (key && !(key->flags & IWL_SEC_KEY_FLAG_NO_TX)) {
            uint64_t pn = ++key->tx_pn;
            uint8_t *ch = frame + hdrlen;

            memmove(ch + IEEE80211_CCMP_HDR_LEN, ch, flen - hdrlen);
            ch[0] = pn;
            ch[1] = pn >> 8;
            ch[2] = 0;
            ch[3] = 0x20 | (key->id << 6);
            ch[4] = pn >> 16;
            ch[5] = pn >> 24;
            ch[6] = pn >> 32;
            ch[7] = pn >> 40;
            frame[1] |= 0x40;
            flen += IEEE80211_CCMP_HDR_LEN;
        } else {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: txq %d: frame to encrypt but no key for the station\n",
                          qid);
            key = NULL;
        }
    }
    DBG(s, "txq %d: frame fc 0x%04x, %u bytes to %02x:%02x:%02x:%02x:%02x:%02x, flags 0x%x", qid,
        lduw_le_p(frame), flen, frame[4], frame[5], frame[6], frame[7], frame[8], frame[9], flags);

    ap = anx_ap_by_bssid(frame + 4);
    if (sent && ap && (ap->channel != phy->channel || (rate && !anx_ap_hears_rate(ap, rate)))) {
        if (ap->channel != phy->channel) {
            DBG(s, "frame on channel %u, the access point is on %u", phy->channel, ap->channel);
        } else {
            BAD_ONCE(s, T_SLOW, "frame at %u.%u Mb/s: the access point does not take that rate", rate / 2, rate % 2 * 5);
        }
        sent = false;                           /* on the air, but nobody acknowledges it */
    }
    r.frame_count = 1;
    r.initial_rate = cpu_to_le32(legacy_rate(s->bss ? s->bss->channel : 1));
    r.seq_ctl = cpu_to_le16(lduw_le_p(frame + 22));
    r.byte_cnt = cpu_to_le16(len);
    r.ra_tid = (sta << 4) | (q->tid & 0xf);
    r.frame_ctrl = cpu_to_le16(lduw_le_p(frame));
    r.tx_queue = cpu_to_le16(qid);
    r.status = cpu_to_le16(sent && ap_acks(s, frame) ? TX_STATUS_SUCCESS : s->fwc.sta[sta & 15].drain ?
                           TX_STATUS_FAIL_DRAIN_FLOW : TX_STATUS_FAIL_LONG_LIMIT);
    r.sequence = r.seq_ctl;
    r.scd_ssn = cpu_to_le32((slot + 1) & (q->size - 1));
    rx_packet(s, 0, LEGACY_GROUP, TX_CMD, seq, &r, sizeof(r));

    if (sent) {
        ap_rx(s, frame, flen, key, offload & TX_CMD_OFFLD_L4_EN);
    }
}

static void txq_kick(IwlState *s, int qid)
{
    TxQ *q = &s->txq[qid];

    if (!q->valid) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: write pointer for unknown queue %d\n", qid);
        return;
    }
    while ((q->rd & (q->size - 1)) != (q->wr & (q->size - 1))) {
        uint32_t slot = q->rd & (q->size - 1);

        if (qid == (int)s->cmd_queue) {
            txq_process_cmd(s, q, slot);
        } else {
            txq_process_frame(s, qid, q, slot);
        }
        if (!q->valid) {
            return;                             /* the firmware asserted over it */
        }
        q->rd = (q->rd + 1) & (WRPTR_MOD(s) - 1);             /* as the write pointer */
    }
}

static void iwl_bh(void *opaque)
{
    IwlState *s = opaque;
    int i;

    if (s->fw != FW_ALIVE) {
        return;
    }
    for (i = 0; i < NUM_TXQ; i++) {
        if (i > 0 && s->tx_hold) {
            break;                              /* tx-hold: data queues wait (the command queue, 0, goes on) */
        }
        if (s->txq[i].valid && s->txq[i].rd != s->txq[i].wr) {
            txq_kick(s, i);
        }
    }
}

/* the machine goes on (after a resume, too): what the device does by itself is looked at again */
static void iwl_vm_state(void *opaque, bool running, RunState state)
{
    IwlState *s = opaque;

    if (running && s->fw == FW_ALIVE) {
        for (int i = 0; i < NUM_RXQ; i++) {
            if (s->rxq[i].valid && !g_queue_is_empty(&s->rxq[i].pending)) {
                rxq_flush(s, i);
            }
        }
        qemu_bh_schedule(s->bh);
    }
}

/* ---- peripheral registers and device memory (through HBUS) ---------------------------------------------- */

/* the receive DMA: the running firmware turns it on, the driver off before it stops the card */
static void rx_dma_cfg(IwlState *s, uint32_t val)
{
    g_hash_table_insert(s->prph, GUINT_TO_POINTER(prph_key(s, rx_dma_reg(s))), GUINT_TO_POINTER(val));
    g_hash_table_insert(s->prph, GUINT_TO_POINTER(prph_key(s, s->gen3 ? RFH_GEN_STATUS_AX210 + UMAC_PRPH_GEN3 :
                                                            RFH_GEN_STATUS)),
                        GUINT_TO_POINTER(val ? 0 : RFH_GEN_STATUS_RXF_DMA_IDLE));
}

static bool rx_dma_on(IwlState *s)
{
    return s->fw == FW_ALIVE && prph_read(s, rx_dma_reg(s));
}

static bool mac_access_ok(IwlState *s, const char *what, uint32_t addr)
{
    uint32_t v = reg32(s, CSR_GP_CNTRL);

    /* the persistence bit and its write protection are looked at before anything runs */
    if (PRPH(addr) == PRPH(HPM_DEBUG) || PRPH(addr) == PRPH(PREG_PRPH_WPROT_22000)) {
        return true;
    }
    if (!(v & CSR_GP_CNTRL_REG_FLAG_MAC_CLOCK_READY) || !(v & CSR_GP_CNTRL_REG_FLAG_MAC_ACCESS_REQ)) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: %s 0x%06x without MAC access (GP_CNTRL 0x%08x)\n", what, addr, v);
        return false;
    }
    return true;
}

static uint32_t prph_read(IwlState *s, uint32_t addr)
{
    uint32_t val;

    if (s->gen3 && g3_prph_read(s, addr, &val)) {
        return val;
    }
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->prph, GUINT_TO_POINTER(prph_key(s, addr))));
}

static void prph_write(IwlState *s, uint32_t addr, uint32_t val)
{
    uint32_t old = prph_read(s, addr);

    addr = prph_key(s, addr);
    if (addr == PRPH(HPM_UMAC_LTR) || addr == PRPH(HPM_MAC_LTR_CSR)) {
        DBG(s, "boot-time LTR (integrated way): prph 0x%06x = 0x%08x", addr, val);
        if (!s->integrated) {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: LTR through prph 0x%06x on a discrete part "
                          "(that is the CNVi way)\n", addr);
        }
    }
    if (addr == PRPH(HPM_HIPM_GEN_CFG) && (old & HPM_HIPM_GEN_CFG_CR_FORCE_ACTIVE) &&
        !(val & HPM_HIPM_GEN_CFG_CR_FORCE_ACTIVE) && (val & HPM_HIPM_GEN_CFG_CR_PG_EN) &&
        (val & HPM_HIPM_GEN_CFG_CR_SLP_EN)) {
        DBG(s, "power-gating cycle");
        s->gated = true;                        /* (the reset that has to follow is checked at the start) */
    }
    g_hash_table_insert(s->prph, GUINT_TO_POINTER(addr), GUINT_TO_POINTER(val));
    if (addr == prph_key(s, rx_dma_reg(s))) {   /* it stops at once */
        rx_dma_cfg(s, val);
    }
    if (s->gen3) {
        g3_prph_write(s, addr, val);
    } else if (addr == PRPH(UREG_CPU_INIT_RUN) && val == 1) {
        cpu_init_run(s);
    }
}

static uint32_t sram_read(IwlState *s, uint32_t addr)
{
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->sram, GUINT_TO_POINTER(addr)));
}

static void sram_write(IwlState *s, uint32_t addr, uint32_t val)
{
    g_hash_table_insert(s->sram, GUINT_TO_POINTER(addr), GUINT_TO_POINTER(val));
}

/* ---- BAR0 ------------------------------------------------------------------------------------------------ */

static uint64_t iwl_read(void *opaque, hwaddr a, unsigned size)
{
    IwlState *s = opaque;
    uint32_t v;

    switch (a) {
    case HBUS_TARG_PRPH_RDAT:
        mac_access_ok(s, "prph read", s->prph_raddr);
        v = prph_read(s, s->prph_raddr);
        DBG(s, "prph read 0x%06x = 0x%08x", s->prph_raddr & 0xffffff, v);
        return v;
    case HBUS_TARG_MEM_RDAT:
        mac_access_ok(s, "memory read", s->mem_raddr);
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

static void chip_reset(IwlState *s);

static void iwl_write(void *opaque, hwaddr a, uint64_t val, unsigned size)
{
    IwlState *s = opaque;
    uint32_t v = val;

    if (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < s->reset_done) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: register 0x%03x written within 5 ms of a software reset: lost\n",
                      (unsigned)a);
        return;
    }
    if (size == 1) {
        s->regs[a] = v;
        if (a >= CSR_MSIX_RX_IVAR(0) && a < CSR_MSIX_RX_IVAR(0) + 128) {
            s->ivars[(a - CSR_MSIX_RX_IVAR(0)) / 64] |= BIT_ULL((a - CSR_MSIX_RX_IVAR(0)) % 64);
        }
        return;
    }
    if (size == 2) {
        stw_le_p(&s->regs[a], v);
        return;
    }
    if (a >= RFH_Q0_FRBDCB_WIDX_TRG && a < RFH_Q0_FRBDCB_WIDX_TRG + 4 * NUM_RXQ) {
        int q = (a - RFH_Q0_FRBDCB_WIDX_TRG) / 4;

        if ((v & 7) || (s->rxq[q].valid && v >= s->rxq[q].size)) {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: rxq %d: free-buffer write index %u: it has to be a position in "
                          "the ring of %u, and a multiple of 8\n", q, v, s->rxq[q].size);
            return;
        }
        s->rxq[q].widx = v;
        DBG(s, "rxq %d widx %u", q, v);
        rxq_flush(s, q);
        return;
    }
    switch (a) {
    case CSR_HW_IF_CONFIG_REG:
        /* the card always lets the driver own it (no CSME here) */
        set_reg32(s, a, v);
        return;
    case CSR_RESET:
        if (v & CSR_RESET_REG_FLAG_SW_RESET) {
            DBG(s, "sw reset");
            if (rx_dma_on(s)) {
                qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: software reset with the receive DMA running "
                              "(RFH_RXF_DMA_CFG not cleared)\n");
            }
            if (s->fw == FW_ALIVE && !(reg32(s, CSR_RESET) & CSR_RESET_REG_FLAG_MASTER_DISABLED)) {
                qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: software reset under a running firmware without stopping the "
                              "bus master first (STOP_MASTER): it may be writing to memory\n");
            }
            fw_reset(s);
            chip_reset(s);
            s->dirty = prph_read(s, HPM_DEBUG) & HPM_DEBUG_PERSISTENCE_BIT;
            s->reset_done = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 4500 * SCALE_US;  /* 5 ms, less a clock's error */
        }
        if (v & CSR_RESET_REG_FLAG_FORCE_NMI) {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: driver forced an NMI (it thinks the firmware hung)\n");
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
         * the RF-kill switch reads "radio on" */
        v &= ~(CSR_GP_CNTRL_REG_FLAG_MAC_CLOCK_READY | CSR_GP_CNTRL_REG_FLAG_GOING_TO_SLEEP);
        if (v & (CSR_GP_CNTRL_REG_FLAG_INIT_DONE | CSR_GP_CNTRL_REG_FLAG_MAC_ACCESS_REQ)) {
            v |= CSR_GP_CNTRL_REG_FLAG_MAC_CLOCK_READY;
        }
        v = s->rf_kill ? v & ~CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW : v | CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW;
        set_reg32(s, a, v);
        return;
    case CSR_HW_REV:
    case CSR_HW_RF_ID:
        return;                                 /* read-only */
    case CSR_LTR_LONG_VAL_AD:
        DBG(s, "boot-time LTR (discrete way): CSR_LTR_LONG_VAL_AD = 0x%08x", v);
        if (s->integrated) {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: CSR_LTR_LONG_VAL_AD written on an integrated part "
                          "(CNVi takes the LTR through HPM_UMAC_LTR)\n");
        }
        break;
    case CSR_UCODE_DRV_GP1_SET:
        set_reg32(s, CSR_UCODE_DRV_GP1, reg32(s, CSR_UCODE_DRV_GP1) | v);
        return;
    case CSR_UCODE_DRV_GP1_CLEAR:
        set_reg32(s, CSR_UCODE_DRV_GP1, reg32(s, CSR_UCODE_DRV_GP1) & ~v);
        return;
    case CSR_CTXT_INFO_BA + 4:
        set_reg32(s, a, v);
        if (s->gen3) {
            return;
        }
        ctxt_info_kick(s, ((uint64_t)v << 32) | reg32(s, CSR_CTXT_INFO_BA));
        return;
    case CSR_MSIX_FH_INT_CAUSES_AD:
    case CSR_MSIX_HW_INT_CAUSES_AD:
        set_reg32(s, a, reg32(s, a) & ~v);     /* write 1 to clear */
        return;
    case CSR_MSIX_AUTOMASK_ST_AD:
        rearm_vectors(s, v);
        return;
    case HBUS_TARG_PRPH_WADDR:
        s->prph_waddr = v;
        return;
    case HBUS_TARG_PRPH_RADDR:
        s->prph_raddr = v;
        return;
    case HBUS_TARG_PRPH_WDAT:
        DBG(s, "prph write 0x%06x = 0x%08x", s->prph_waddr & 0xffffff, v);
        if (mac_access_ok(s, "prph write", s->prph_waddr)) {
            prph_write(s, s->prph_waddr, v);
        }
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
        int q = (v >> 16) & 0x1ff;

        if (q < NUM_TXQ) {
            /*
             * The pointer counts modulo 256 whatever the queue's size (iwlwifi's max_tfd_queue_size for this family;
             * 65536 for the AX210 generation),
             * so one that wraps at a smaller ring's size looks like a jump far ahead: more TFDs than the ring has.
             */
            unsigned mod = WRPTR_MOD(s);
            unsigned wr = v & 0xffff, pending = (wr - s->txq[q].rd) & (mod - 1);

            if (s->txq[q].valid && (wr >= mod || pending > s->txq[q].size)) {
                qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: txq %d: write pointer %u with the read pointer at %u: the "
                              "ring has %u TFDs and the pointers wrap at %u; ignored\n", q, wr,
                              s->txq[q].rd & (mod - 1), s->txq[q].size, mod);
                return;
            }
            s->txq[q].wr = wr;
            qemu_bh_schedule(s->bh);
        }
        return;
    }
    }
    set_reg32(s, a, v);
}

/* what a software reset does to the registers around the firmware */
static void chip_reset(IwlState *s)
{
    set_reg32(s, CSR_MSIX_FH_INT_CAUSES_AD, 0);
    set_reg32(s, CSR_MSIX_HW_INT_CAUSES_AD, 0);
    set_reg32(s, CSR_MSIX_FH_INT_MASK_AD, 0xffffffff);
    set_reg32(s, CSR_MSIX_HW_INT_MASK_AD, 0xffffffff);
    memset(s->regs + CSR_MSIX_RX_IVAR(0), 0, 128);
    memset(s->ivars, 0, sizeof(s->ivars));
    s->vec_masked = 0;
    set_reg32(s, CSR_GIO_CHICKEN_BITS, 0);
    set_reg32(s, CSR_DBG_HPET_MEM_REG, 0);
    set_reg32(s, CSR_GIO_REG, 0);
    set_reg32(s, CSR_HW_IF_CONFIG_REG, reg32(s, CSR_HW_IF_CONFIG_REG) & ~(CSR_HW_IF_CONFIG_REG_HAP_WAKE |
              (s->gen3 ? CSR_AUTO_FUNC_BOOT_ENA : 0)));
    set_reg32(s, CSR_GP_CNTRL, s->rf_kill ? 0 : CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW);
    g_hash_table_remove(s->prph, GUINT_TO_POINTER(prph_key(s, umac_prph(s, UREG_CHICK))));
}

static const MemoryRegionOps iwl_ops = {
    .read = iwl_read,
    .write = iwl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ---- the network behind the access points ------------------------------------------------------------------ */

/* a packet from the network: the access point passes on what is for its client, or for everyone */
static ssize_t iwl_net_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    IwlState *s = qemu_get_nic_opaque(nc);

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

static void iwl_reset_regs(IwlState *s)
{
    const uint8_t *mac = s->conf.macaddr.a;
    int i;

    memset(s->regs, 0, sizeof(s->regs));
    set_reg32(s, CSR_HW_REV, s->hw_rev);
    set_reg32(s, CSR_HW_RF_ID, s->otp_blank ? 0 : s->rf_id);
    set_reg32(s, CSR_GP_CNTRL, s->rf_kill ? 0 : CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW);
    /* everything masked until the driver opens it */
    set_reg32(s, CSR_MSIX_FH_INT_MASK_AD, 0xffffffff);
    set_reg32(s, CSR_MSIX_HW_INT_MASK_AD, 0xffffffff);
    /* the MAC address, the way the card's OTP shows it in CSR (bytes 3..0 in the first word, 5..4 in the
     * second; the driver flips them back) */
    set_reg32(s, CSR_MAC_ADDR0_OTP, mac[3] | mac[2] << 8 | mac[1] << 16 | (uint32_t)mac[0] << 24);
    set_reg32(s, CSR_MAC_ADDR1_OTP, mac[5] | mac[4] << 8);
    g_hash_table_remove_all(s->prph);
    g_hash_table_remove_all(s->sram);
    if (s->persistence) {
        g_hash_table_insert(s->prph, GUINT_TO_POINTER(PRPH(HPM_DEBUG)), GUINT_TO_POINTER(HPM_DEBUG_PERSISTENCE_BIT));
    }
    s->dirty = s->persistence;
    s->gated = false;
    s->reset_done = 0;
    memset(s->ivars, 0, sizeof(s->ivars));
    s->vec_masked = 0;
    for (i = 0; i < NUM_RXQ; i++) {
        g_queue_init(&s->rxq[i].pending);
    }
}

static void iwl_reset(DeviceState *dev)
{
    IwlState *s = IWL_AX200(dev);

    fw_reset(s);
    iwl_reset_regs(s);
}

static void iwl_realize(PCIDevice *pd, Error **errp)
{
    IwlState *s = IWL_AX200(pd);
    const IwlVariant *v = IWL_AX200_GET_CLASS(s)->variant;
    int i;

    s->device_id = s->device_id ? s->device_id : v->device_id;
    s->subsystem_id = s->subsystem_id ? s->subsystem_id : v->subsystem_id;
    s->hw_rev = s->hw_rev ? s->hw_rev : v->hw_rev;
    s->rf_id = s->rf_id ? s->rf_id : v->rf_id;
    s->antennas = s->antennas ? s->antennas : v->antennas;
    s->lmac_err_table = s->lmac_err_table ? s->lmac_err_table : v->lmac_err_table;
    s->umac_err_table = s->umac_err_table ? s->umac_err_table : v->umac_err_table;
    /* the PCI id says whether the MAC is the chipset's: -global iwl-ax200.device-id=0x02f0 makes the AX200 type a
     * CNVi one too (with hw-rev and rf-id to go with it) */
    anx_ap_options(&s->ap_opts);
    s->integrated = cnvi_soc_expect(s->device_id, &(uint32_t){ 0 }, &(uint32_t){ 0 }, &(bool){ false }) ||
                    (v->integrated && s->device_id != 0x2723);
    s->gen3 = v->gen3;
    if (s->gen3) {
        g3_identity(s, v);
    }
    if (s->device_id > 0xffff || s->subsystem_id > 0xffff) {
        error_setg(errp, "iwl-ax200: device-id and subsystem-id are 16-bit");
        return;
    }
    pci_set_word(pd->config + PCI_DEVICE_ID, s->device_id);
    pci_set_word(pd->config + PCI_SUBSYSTEM_ID, s->subsystem_id);
    pd->config[PCI_INTERRUPT_PIN] = 1;
    memory_region_init_io(&s->bar0, OBJECT(s), &iwl_ops, s, "iwl-bar0", BAR0_SIZE);
    pci_register_bar(pd, 0, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64, &s->bar0);
    if (pcie_endpoint_cap_init(pd, 0x40) < 0) {
        error_setg(errp, "iwl-ax200: PCIe capability");
        return;
    }
    if (pci_pm_init(pd, 0xc8, errp) < 0) {
        return;
    }
    if (msix_init(pd, MSIX_VECTORS, &s->bar0, 0, MSIX_TABLE_OFF, &s->bar0, 0, MSIX_PBA_OFF, 0xb0, errp) < 0) {
        return;
    }
    for (i = 0; i < MSIX_VECTORS; i++) {
        msix_vector_use(pd, i);
    }
    /* as on the cards: one 64-bit MSI vector next to MSI-X (msi=off leaves it out) */
    if (s->msi && msi_init(pd, 0xd0, 1, true, false, errp) < 0) {
        return;
    }
    s->prph = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->sram = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->boot_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, fw_booted, s);
    s->scan_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, scan_done, s);
    s->session_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, session_end, s);
    s->beacon_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, ap_beacon, s);
    s->link_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, ap_link_start, s);
    s->bh = qemu_bh_new_guarded(iwl_bh, s, &DEVICE(pd)->mem_reentrancy_guard);
    s->vm_state = qemu_add_vm_change_state_handler(iwl_vm_state, s);
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&iwl_net_info, &s->conf, object_get_typename(OBJECT(s)), DEVICE(pd)->id,
                          &DEVICE(pd)->mem_reentrancy_guard, s);
    iwl_reset_regs(s);
}

static void iwl_exit(PCIDevice *pd)
{
    IwlState *s = IWL_AX200(pd);

    fw_reset(s);
    anx_ap_link_stop(&s->link);
    timer_free(s->boot_timer);
    timer_free(s->scan_timer);
    timer_free(s->session_timer);
    timer_free(s->beacon_timer);
    timer_free(s->link_timer);
    qemu_bh_delete(s->bh);
    qemu_del_vm_change_state_handler(s->vm_state);
    msix_uninit(pd, &s->bar0, &s->bar0);
    msi_uninit(pd);
    qemu_del_nic(s->nic);
    g_hash_table_destroy(s->prph);
    g_hash_table_destroy(s->sram);
}

/*
 * Migration (a machine suspended to a file and resumed; same QEMU build on both ends). The registers, the
 * peripheral and SRAM words written, what the firmware keeps between commands, the queues with the packets waiting for
 * a receive buffer, the keys, a scan or session under way, the access point the client is with and its link, and the
 * access points' own state (anx_wifi_ap.c). Plain structs of numbers go as their bytes. The timers go as timers; what
 * the device does by itself (its TX queues, packets waiting) is looked at again once the machine goes on.
 */
static void iwl_put_table(QEMUFile *f, GHashTable *t)
{
    GHashTableIter it;
    gpointer k, v;

    qemu_put_be32(f, g_hash_table_size(t));
    g_hash_table_iter_init(&it, t);
    while (g_hash_table_iter_next(&it, &k, &v)) {
        qemu_put_be32(f, GPOINTER_TO_UINT(k));
        qemu_put_be32(f, GPOINTER_TO_UINT(v));
    }
}

static void iwl_get_table(QEMUFile *f, GHashTable *t)
{
    uint32_t n = qemu_get_be32(f);

    g_hash_table_remove_all(t);
    while (n--) {
        uint32_t k = qemu_get_be32(f);
        uint32_t v = qemu_get_be32(f);

        g_hash_table_insert(t, GUINT_TO_POINTER(k), GUINT_TO_POINTER(v));
    }
}

#define IWL_PUT_RAW(f, x) qemu_put_buffer((f), (const uint8_t *)&(x), sizeof(x))
#define IWL_GET_RAW(f, x) qemu_get_buffer((f), (uint8_t *)&(x), sizeof(x))

static int iwl_state_put(QEMUFile *f, void *pv, size_t size, const VMStateField *field, JSONWriter *vmdesc)
{
    IwlState *s = pv;
    int bss = -1;

    qemu_put_buffer(f, s->regs, BAR0_SIZE);
    iwl_put_table(f, s->prph);
    iwl_put_table(f, s->sram);
    qemu_put_be32(f, s->prph_raddr);
    qemu_put_be32(f, s->prph_waddr);
    qemu_put_be32(f, s->mem_raddr);
    qemu_put_be32(f, s->mem_waddr);
    qemu_put_be32(f, s->fw);
    qemu_put_byte(f, s->kicked);
    IWL_PUT_RAW(f, s->fwc);
    qemu_put_be32(f, s->beacons);
    qemu_put_byte(f, s->scan_away);
    qemu_put_be16(f, s->mcc);
    qemu_put_be64(f, s->reset_done);
    qemu_put_byte(f, s->dirty);
    qemu_put_byte(f, s->gated);
    qemu_put_be64(f, s->ivars[0]);
    qemu_put_be64(f, s->ivars[1]);
    qemu_put_be32(f, s->vec_masked);
    qemu_put_byte(f, s->rf_kill);
    qemu_put_be32(f, s->rb_bytes);
    qemu_put_be32(f, s->cmd_queue);
    for (int i = 0; i < NUM_RXQ; i++) {
        RxQ *q = &s->rxq[i];

        qemu_put_byte(f, q->valid);
        qemu_put_be64(f, q->free_ba);
        qemu_put_be64(f, q->used_ba);
        qemu_put_be64(f, q->stts_ba);
        qemu_put_be32(f, q->size);
        qemu_put_be32(f, q->idx);
        qemu_put_be32(f, q->widx);
        qemu_put_be32(f, g_queue_get_length(&q->pending));
        for (GList *l = q->pending.head; l; l = l->next) {
            GByteArray *pkt = l->data;

            qemu_put_be32(f, pkt->len);
            qemu_put_buffer(f, pkt->data, pkt->len);
        }
    }
    IWL_PUT_RAW(f, s->txq);
    qemu_put_byte(f, s->scanning);
    qemu_put_be32(f, s->scan_uid);
    IWL_PUT_RAW(f, s->scan_channels);
    qemu_put_be32(f, s->scan_n);
    IWL_PUT_RAW(f, s->scan_ssid);
    qemu_put_byte(f, s->scan_ssid_len);
    IWL_PUT_RAW(f, s->scan_chan_probe);
    IWL_PUT_RAW(f, s->session);
    for (int i = 0; i < ANX_AP_COUNT; i++) {
        if (s->bss && s->bss == anx_ap(i)) {
            bss = i;
        }
    }
    qemu_put_sbyte(f, bss);
    qemu_put_byte(f, s->associated);
    anx_ap_link_save(f, &s->link);
    IWL_PUT_RAW(f, s->keys);
    IWL_PUT_RAW(f, s->g3);
    qemu_put_be32(f, s->aps_off);
    qemu_put_byte(f, s->tx_hold);
    anx_ap_save(f);
    return 0;
}

static int iwl_state_get(QEMUFile *f, void *pv, size_t size, const VMStateField *field)
{
    IwlState *s = pv;
    int8_t bss;
    int ret;

    qemu_get_buffer(f, s->regs, BAR0_SIZE);
    iwl_get_table(f, s->prph);
    iwl_get_table(f, s->sram);
    s->prph_raddr = qemu_get_be32(f);
    s->prph_waddr = qemu_get_be32(f);
    s->mem_raddr = qemu_get_be32(f);
    s->mem_waddr = qemu_get_be32(f);
    s->fw = qemu_get_be32(f);
    s->kicked = qemu_get_byte(f);
    IWL_GET_RAW(f, s->fwc);
    s->beacons = qemu_get_be32(f);
    s->scan_away = qemu_get_byte(f);
    s->mcc = qemu_get_be16(f);
    s->reset_done = qemu_get_be64(f);
    s->dirty = qemu_get_byte(f);
    s->gated = qemu_get_byte(f);
    s->ivars[0] = qemu_get_be64(f);
    s->ivars[1] = qemu_get_be64(f);
    s->vec_masked = qemu_get_be32(f);
    s->rf_kill = qemu_get_byte(f);
    s->rb_bytes = qemu_get_be32(f);
    s->cmd_queue = qemu_get_be32(f);
    for (int i = 0; i < NUM_RXQ; i++) {
        RxQ *q = &s->rxq[i];
        uint32_t n;

        q->valid = qemu_get_byte(f);
        q->free_ba = qemu_get_be64(f);
        q->used_ba = qemu_get_be64(f);
        q->stts_ba = qemu_get_be64(f);
        q->size = qemu_get_be32(f);
        q->idx = qemu_get_be32(f);
        q->widx = qemu_get_be32(f);
        while (!g_queue_is_empty(&q->pending)) {
            g_byte_array_unref(g_queue_pop_head(&q->pending));
        }
        n = qemu_get_be32(f);
        while (n--) {
            uint32_t len = qemu_get_be32(f);
            GByteArray *pkt;

            if (len > 64 * KiB) {
                return -EINVAL;
            }
            pkt = g_byte_array_sized_new(len);
            g_byte_array_set_size(pkt, len);
            qemu_get_buffer(f, pkt->data, len);
            g_queue_push_tail(&q->pending, pkt);
        }
    }
    IWL_GET_RAW(f, s->txq);
    s->scanning = qemu_get_byte(f);
    s->scan_uid = qemu_get_be32(f);
    IWL_GET_RAW(f, s->scan_channels);
    s->scan_n = qemu_get_be32(f);
    IWL_GET_RAW(f, s->scan_ssid);
    s->scan_ssid_len = qemu_get_byte(f);
    IWL_GET_RAW(f, s->scan_chan_probe);
    IWL_GET_RAW(f, s->session);
    bss = qemu_get_sbyte(f);
    if (bss >= ANX_AP_COUNT || s->scan_n < 0 || s->scan_n > SCAN_MAX_CHANNELS) {
        return -EINVAL;
    }
    s->bss = bss >= 0 ? anx_ap(bss) : NULL;
    s->associated = qemu_get_byte(f);
    ret = anx_ap_link_load(f, &s->link, ap_send_eapol, ap_gone, s);
    if (ret) {
        return ret;
    }
    IWL_GET_RAW(f, s->keys);
    IWL_GET_RAW(f, s->g3);
    s->aps_off = qemu_get_be32(f);
    s->tx_hold = qemu_get_byte(f);
    return anx_ap_load(f);
}

static const VMStateInfo iwl_state_info = {
    .name = "iwl-ax200-state",
    .get = iwl_state_get,
    .put = iwl_state_put,
};

static const VMStateDescription vmstate_iwl = {
    .name = TYPE_IWL_AX200,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, IwlState),
        VMSTATE_MSIX(parent_obj, IwlState),
        VMSTATE_TIMER_PTR(boot_timer, IwlState),
        VMSTATE_TIMER_PTR(scan_timer, IwlState),
        VMSTATE_TIMER_PTR(session_timer, IwlState),
        VMSTATE_TIMER_PTR(beacon_timer, IwlState),
        VMSTATE_TIMER_PTR(link_timer, IwlState),
        {
            .name = "state",
            .info = &iwl_state_info,
            .flags = VMS_SINGLE,
            .size = 0,
            .offset = 0,
        },
        VMSTATE_END_OF_LIST()
    },
};

static const Property iwl_props[] = {
    DEFINE_NIC_PROPERTIES(IwlState, conf),
    DEFINE_PROP_BOOL("debug", IwlState, debug, false),
    DEFINE_PROP_BOOL("msi", IwlState, msi, true),
    /* identity, 0 = the variant's (the table at the top) */
    DEFINE_PROP_UINT32("device-id", IwlState, device_id, 0),
    DEFINE_PROP_UINT32("subsystem-id", IwlState, subsystem_id, 0),
    DEFINE_PROP_UINT32("hw-rev", IwlState, hw_rev, 0),
    DEFINE_PROP_UINT32("rf-id", IwlState, rf_id, 0),
    DEFINE_PROP_UINT8("antennas", IwlState, antennas, 0),
    /* gen3: word 0 of the SKU id in ALIVE, which picks the PNVM section (0: the card has none, the driver loads no
     * PNVM); 0xffffffff = the variant's */
    DEFINE_PROP_UINT32("sku-id", IwlState, sku_id, UINT32_MAX),
    DEFINE_PROP_STRING("fw-file", IwlState, fw_file),
    DEFINE_PROP_STRING("pnvm-file", IwlState, pnvm_file),
    DEFINE_PROP_BOOL("otp-blank", IwlState, otp_blank, false),
    /* the error-table addresses of the firmware the variant's driver loads (its debug-address TLVs 55 and 54;
     * cc-a0-77: 0x004dff20/0x00880128, Qu/QuZ-hr-b0-77: 0x004affe0/0x00880128); 0 = the variant's */
    DEFINE_PROP_UINT32("lmac-err-table", IwlState, lmac_err_table, 0),
    /* how soon the access point starts the key agreement after its association response (real ones: at
     * once); 0 makes message 1 race the driver's own post-association set-up */
    DEFINE_PROP_UINT32("eapol-delay", IwlState, eapol_delay, 20),
    DEFINE_PROP_BOOL("roam-ap", IwlState, roam_ap, false),
    DEFINE_PROP_BOOL("lar", IwlState, lar, false),
    DEFINE_PROP_BOOL("ap5", IwlState, ap5, false),
    DEFINE_PROP_BOOL("hidden-ap", IwlState, hidden_ap, false),
    ANX_AP_PROPS(IwlState, ap_opts),
    /* whether closed_rb_num counts modulo the ring or modulo 4096 is not known; drivers have to take both */
    DEFINE_PROP_BOOL("rb-count-wraps", IwlState, rb_wraps, false),
    DEFINE_PROP_BOOL("persistence-bit", IwlState, persistence, true),
    DEFINE_PROP_BOOL("sku-no-5ghz", IwlState, no_5ghz, false),
    DEFINE_PROP_UINT32("umac-err-table", IwlState, umac_err_table, 0),
};

static void iwl_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    const IwlVariant *v = data ? data : &iwl_variants[0];

    IWL_AX200_CLASS(klass)->variant = v;
    if (data) {
        /* a sibling: inherits everything from iwl-ax200, but its own identity */
        k->device_id = v->device_id;
        k->subsystem_id = v->subsystem_id;
        dc->desc = v->desc;
        return;
    }

    k->realize = iwl_realize;
    k->exit = iwl_exit;
    k->vendor_id = PCI_VENDOR_ID_INTEL;
    k->device_id = v->device_id;
    k->subsystem_vendor_id = PCI_VENDOR_ID_INTEL;
    k->subsystem_id = v->subsystem_id;
    k->revision = 0x1a;
    k->class_id = PCI_CLASS_NETWORK_OTHER;
    device_class_set_legacy_reset(dc, iwl_reset);
    device_class_set_props(dc, iwl_props);
    dc->vmsd = &vmstate_iwl;
    dc->desc = v->desc;
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

/* test aid (qom-set DEV fw-crash on): the running firmware "asserts": it stops (as after a reset, so nothing more
 * is answered until the driver reloads it) and raises the SW_ERR interrupt cause, as a real firmware assert does */
static bool iwl_get_fw_crash(Object *obj, Error **errp)
{
    return false;
}

static void iwl_set_fw_crash(Object *obj, bool value, Error **errp)
{
    IwlState *s = IWL_AX200(obj);

    if (!value || s->fw != FW_ALIVE) {
        return;
    }
    DBG(s, "firmware crash (fw-crash)");
    fw_crash(s);
}

/* what the firmware leaves behind when it asserts, and the interrupt */
static void fw_crash(IwlState *s)
{
    uint32_t told = s->fwc.told;

    fw_reset(s);
    s->fwc.told = told;
    /* the error logs a real firmware leaves at the addresses its ALIVE gave (fw/dump.c's iwl_error_event_table
     * and iwl_umac_error_event_table): valid, error_id, and a recognisable data1 ("MODL"); the rest zero */
    for (int i = 0; i < 40; i++) {
        sram_write(s, s->lmac_err_table + 4 * i, 0);
    }
    for (int i = 0; i < 15; i++) {
        sram_write(s, s->umac_err_table + 4 * i, 0);
    }
    sram_write(s, s->lmac_err_table, 1);                    /* valid */
    sram_write(s, s->lmac_err_table + 4, 0x00000035);       /* error_id: SYSASSERT */
    sram_write(s, s->lmac_err_table + 4 * 7, 0x4d4f444c);   /* data1 */
    sram_write(s, s->umac_err_table, 1);
    sram_write(s, s->umac_err_table + 4, 0x20000035);
    sram_write(s, s->umac_err_table + 4 * 6, 0x4d4f444c);
    raise_cause(s, true, MSIX_HW_CAUSE_SW_ERR);
}

/* test aid (qom-set DEV gtk-rekey on): the access point starts a group key handshake with the client, as real
 * ones do every so often; its group frames switch to the new key once the client has answered */
static bool iwl_get_gtk_rekey(Object *obj, Error **errp)
{
    return false;
}

static void iwl_set_gtk_rekey(Object *obj, bool value, Error **errp)
{
    IwlState *s = IWL_AX200(obj);

    if (value && s->associated) {
        bool ok = anx_ap_group_rekey(&s->link);         /* (not inside DBG, which drops its arguments) */

        DBG(s, "ap: group key handshake %s", ok ? "started" : "not possible now");
    }
}

/* test aid (qom-set DEV ptk-rekey on): the access point starts a new 4-way handshake on the open link (a
 * pairwise rekey, as APs with a PTK lifetime do); data keeps the old key until the client's fourth message */
static bool iwl_get_ptk_rekey(Object *obj, Error **errp)
{
    return false;
}

static void iwl_set_ptk_rekey(Object *obj, bool value, Error **errp)
{
    IwlState *s = IWL_AX200(obj);

    if (value && s->associated) {
        bool ok = anx_ap_pairwise_rekey(&s->link);

        DBG(s, "ap: pairwise rekey %s", ok ? "started" : "not possible now");
    }
}

/* test aid (qom-set DEV tx-hold on|off): while on, frames on the data queues are not sent and not answered,
 * so the driver's TX ring fills up as on a congested channel; off sends everything that waited */
static bool iwl_get_tx_hold(Object *obj, Error **errp)
{
    return IWL_AX200(obj)->tx_hold;
}

static void iwl_set_tx_hold(Object *obj, bool value, Error **errp)
{
    IwlState *s = IWL_AX200(obj);

    s->tx_hold = value;
    DBG(s, "tx-hold %s", value ? "on" : "off");
    if (!value && s->bh) {                      /* (set with -device: there is no queue yet) */
        qemu_bh_schedule(s->bh);
    }
}

/* test aid (qom-set DEV fw-hang on): the firmware stops answering and receiving, and raises nothing */
static void iwl_set_fw_hang(Object *obj, bool value, Error **errp)
{
    IwlState *s = IWL_AX200(obj);

    if (value && s->fw == FW_ALIVE) {
        DBG(s, "firmware hangs (fw-hang)");
        s->fw = FW_HUNG;
    }
}

/* test aid (qom-set DEV rf-kill on|off): the machine's radio switch */
static bool iwl_get_rf_kill(Object *obj, Error **errp)
{
    return IWL_AX200(obj)->rf_kill;
}

static void iwl_set_rf_kill(Object *obj, bool value, Error **errp)
{
    IwlState *s = IWL_AX200(obj);
    uint32_t v = reg32(s, CSR_GP_CNTRL);

    s->rf_kill = value;
    DBG(s, "radio switch %s", value ? "off" : "on");
    set_reg32(s, CSR_GP_CNTRL, value ? v & ~CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW :
                                       v | CSR_GP_CNTRL_REG_FLAG_HW_RF_KILL_SW);
    raise_cause(s, true, MSIX_HW_CAUSE_RF_KILL);
}

/* test aid (qom-set DEV ct-kill on): the card is too hot; the firmware says so and the interrupt cause comes */
static void iwl_set_ct_kill(Object *obj, bool value, Error **errp)
{
    IwlState *s = IWL_AX200(obj);
    const uint8_t n[4] = { 118, 0, 1, 0 };      /* degrees, sensors, scheme */

    if (value && s->fw == FW_ALIVE) {
        DBG(s, "critical temperature (ct-kill)");
        notify(s, PHY_OPS_GROUP, CT_KILL_NOTIFICATION, n, sizeof(n));
        raise_cause(s, true, MSIX_HW_CAUSE_CT_KILL);
    }
}

/* test aid (qom-set DEV fh-err on): the DMA engine (flow handler) fails */
static void iwl_set_fh_err(Object *obj, bool value, Error **errp)
{
    IwlState *s = IWL_AX200(obj);

    if (value && s->fw == FW_ALIVE) {
        DBG(s, "flow handler error (fh-err)");
        fw_reset(s);
        raise_cause(s, false, MSIX_FH_CAUSE_FH_ERR);
    }
}

static bool iwl_get_false(Object *obj, Error **errp)
{
    return false;
}

/* test aid (qom-set DEV ap-switch N*1000+CH): access point N announces channel CH in five beacons and goes there */
static void iwl_set_ap_switch(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    IwlState *s = IWL_AX200(obj);
    uint32_t val;

    if (visit_type_uint32(v, name, &val, errp) && anx_ap(val / 1000)) {
        DBG(s, "ap %u goes to channel %u", val / 1000, val % 1000);
        anx_ap_switch_channel(anx_ap(val / 1000), val % 1000, 5);
    }
}

/* test aid (qom-set DEV mcc-chub '"US"'): the firmware found out the country (from beacons, say) and tells the host */
static void iwl_set_mcc_chub(Object *obj, const char *value, Error **errp)
{
    IwlState *s = IWL_AX200(obj);
    const uint8_t n[4] = { value[0] ? value[1] : 0, value[0], 1 /* MCC_SOURCE_ME */, 0 };

    if (s->fw == FW_ALIVE && s->lar) {
        notify(s, LEGACY_GROUP, MCC_CHUB_UPDATE_CMD, n, sizeof(n));
    }
}

static void iwl_instance_init(Object *obj)
{
    IwlState *s = IWL_AX200(obj);

    object_property_add_uint32_ptr(obj, "aps-off", &s->aps_off, OBJ_PROP_FLAG_READWRITE);
    object_property_add_bool(obj, "fw-crash", iwl_get_fw_crash, iwl_set_fw_crash);
    object_property_add_bool(obj, "gtk-rekey", iwl_get_gtk_rekey, iwl_set_gtk_rekey);
    object_property_add_bool(obj, "ptk-rekey", iwl_get_ptk_rekey, iwl_set_ptk_rekey);
    object_property_add_bool(obj, "tx-hold", iwl_get_tx_hold, iwl_set_tx_hold);
    object_property_add_bool(obj, "fw-hang", iwl_get_false, iwl_set_fw_hang);
    object_property_add_bool(obj, "rf-kill", iwl_get_rf_kill, iwl_set_rf_kill);
    object_property_add_bool(obj, "ct-kill", iwl_get_false, iwl_set_ct_kill);
    object_property_add_bool(obj, "fh-err", iwl_get_false, iwl_set_fh_err);
    object_property_add(obj, "ap-switch", "uint32", NULL, iwl_set_ap_switch, NULL, NULL);
    object_property_add_str(obj, "mcc-chub", NULL, iwl_set_mcc_chub);
    object_property_add_bool(obj, "rx-split", g3_get_split, g3_set_split);
}

static const TypeInfo iwl_types[] = {
    {
        .name = TYPE_IWL_AX200,
        .parent = TYPE_PCI_DEVICE,
        .instance_size = sizeof(IwlState),
        .instance_init = iwl_instance_init,
        .class_size = sizeof(IwlClass),
        .class_init = iwl_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { INTERFACE_PCIE_DEVICE },
            { },
        },
    },
    { .name = TYPE_IWL_AX201, .parent = TYPE_IWL_AX200, .class_init = iwl_class_init, .class_data = &iwl_variants[1] },
    { .name = TYPE_IWL_AX101, .parent = TYPE_IWL_AX200, .class_init = iwl_class_init, .class_data = &iwl_variants[2] },
    { .name = TYPE_IWL_AX203, .parent = TYPE_IWL_AX200, .class_init = iwl_class_init, .class_data = &iwl_variants[3] },
    { .name = TYPE_IWL_AX210, .parent = TYPE_IWL_AX200, .class_init = iwl_class_init, .class_data = &iwl_variants[4] },
    { .name = TYPE_IWL_AX211, .parent = TYPE_IWL_AX200, .class_init = iwl_class_init, .class_data = &iwl_variants[5] },
    { .name = TYPE_IWL_AX211_MA, .parent = TYPE_IWL_AX200, .class_init = iwl_class_init, .class_data = &iwl_variants[6] },
};

DEFINE_TYPES(iwl_types)
