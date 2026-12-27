/*
 * Qualcomm WCN6855 / QCA6390 model: what the transport (wcn6855.c) and the "firmware" (wcn6855_fw.c) share.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_NET_WCN6855_H
#define HW_NET_WCN6855_H

#include "hw/pci/pci_device.h"
#include "qemu/bswap.h"
#include "net/net.h"
#include "qom/object.h"
#include "anx_wifi_ap.h"

#define TYPE_WCN6855 "wcn6855"
OBJECT_DECLARE_SIMPLE_TYPE(WcnState, WCN6855)

#define PCI_DEVICE_WCN6855      0x1103
#define PCI_DEVICE_QCA6390      0x1101

#define WINDOW_START            0x80000
#define SHADOW_NUM              36
#define NUM_CHANNELS    128
#define NUM_EVENT_RINGS 8

/* copy engines, as both drivers lay them out */
#define CE_HTC_CTRL_UL  0
#define CE_T2H_HTT      1               /* HTT and HTC control */
#define CE_T2H_WMI      2
#define CE_WMI_UL       3
#define CE_HTT_UL       4

/* HTC endpoints this firmware hands out */
#define EP_CTRL         0
#define EP_WMI          1
#define EP_HTT          2

/* ------------------------------------------------------------------ rings ("SRNG") */

typedef enum {
    RT_REO2SW, RT_REO2TCL, RT_SW2REO, RT_REO_CMD, RT_REO_STATUS,
    RT_SW2TCL, RT_TCL_CMD, RT_TCL_STATUS,
    RT_CE_SRC, RT_CE_DST, RT_CE_STATUS,
    RT_WBM_IDLE, RT_SW2WBM, RT_WBM2SW,
} RingType;


/*
 * One ring in host memory. Source rings: the host produces, we consume (tp is ours, written to the host's copy at
 * ptr_addr). Destination rings: we produce (hp is ours). Pointers and sizes count 32-bit words.
 */
typedef struct Ring {
    RingType type;
    int num;
    bool dst;
    uint32_t r0, r2;            /* addresses of the configuration group and of the head pointer */
    bool enabled;
    uint64_t base;
    uint32_t size, esize;
    uint64_t ptr_addr;
    uint32_t hp, tp;
    uint8_t loop;
    bool msi, irq;
    uint64_t msi_addr;
    uint32_t msi_data;
} Ring;

#define MAX_RINGS 80

/* a ring the host tells us about with HTT SRING_SETUP: its pointers are in host memory only */
typedef struct LmacRing {
    bool valid;
    uint64_t base;
    uint32_t size, esize;
    uint64_t hp_addr, tp_addr;
    uint32_t hp, tp;
    uint32_t id;
    bool msi;
    uint64_t msi_addr;
    uint32_t msi_data;
} LmacRing;

#define WCN_MAX_PEERS   16
#define WCN_MAX_SCAN    64

#define TID_NON_QOS     16

/* a reorder queue of the host's: frames of that traffic class go through it */
typedef struct WcnQueue {
    bool valid;
    uint64_t addr;
    bool pn_check;                      /* the reorder block compares packet numbers */
    uint64_t pn;                        /* the last one */
    int seq;                            /* the last sequence number, -1: none yet */
} WcnQueue;

typedef struct WcnPeer {
    bool valid, assoc;
    uint8_t mac[6];
    uint32_t vdev;
    uint16_t id;
    uint8_t key[16];
    bool has_key;
    WcnQueue q[TID_NON_QOS + 1];
} WcnPeer;

/* a data frame as it is in the air */
typedef struct WcnAir {
    uint8_t *f;
    size_t len;
    bool protect, group;
} WcnAir;

#define REG_RULES       5

typedef struct WcnRule {
    uint16_t lo, hi, flags, dbm;        /* MHz; the highest power */
} WcnRule;

/* what the firmware would keep */
typedef struct WcnFw {
    uint8_t mac[6];                     /* the card's own address */
    bool vdev;
    uint32_t vdev_id, vdev_type;
    uint8_t vdev_mac[6];
    uint32_t chan_mhz;
    bool up;
    WcnPeer peer[WCN_MAX_PEERS];

    bool scanning;
    uint32_t scan_id, scan_req, scan_vdev;
    uint32_t scan_freq[WCN_MAX_SCAN];
    int scan_n, scan_i;
    uint8_t scan_ssid[32];
    uint32_t scan_ssid_len;
    bool scan_passive;
    QEMUTimer *scan_timer;

    GByteArray *ext2;                   /* the second service-ready event, to be sent */
    QEMUTimer *ext2_timer, *cc_timer;
    char cc[2];                         /* the country whose rules count */
    WcnRule rule[REG_RULES];
    bool scan_11d;                      /* the driver has asked for the country */

    const AnxAP *bss;
    bool associated;
    AnxAPLink link;
    QEMUTimer *beacon_timer, *link_timer, *refill_timer;
    uint32_t beacons, missed;
    uint8_t gtk[4][16];
    bool has_gtk[4];

    GQueue rx;                          /* Ethernet frames for the client, waiting for buffers */
    uint64_t tx_frames, rx_frames, rx_dropped;

    uint32_t vparam[128];               /* what the driver set on the interface, and which of it */
    bool vparam_set[128];
    uint32_t tx_tries;
    uint32_t tx_limit[2];               /* 2.4 and 5 GHz, half dBm; 0: not set */
    bool list_fresh;                    /* the driver sent its channel list after the country's rules */
    int64_t rules_at;
    WcnAir last, old;                   /* the last frame to the client alone, and one to be replayed */
    bool redo;                          /* that one is to be sent once more: its acknowledgement was lost */
    uint32_t since_old;
    bool said_tid, said_clear;          /* complained about already, this association */
    uint32_t csa_left;                  /* beacons until the access point changes channel */
} WcnFw;

typedef struct Chan {
    bool started;
    uint64_t base, len, rp, wp;
    uint32_t er;
} Chan;

struct WcnState {
    PCIDevice parent_obj;
    MemoryRegion bar0;

    uint32_t low[WINDOW_START / 4];     /* the BAR below the window, where not computed */
    GHashTable *soc;                    /* other registers, by address on the chip */
    GHashTable *ring_regs;              /* address -> Ring * | register kind */
    Ring rings[MAX_RINGS];
    int num_rings;

    uint32_t shadow[SHADOW_NUM];
    int num_shadow;

    uint32_t ee;
    uint32_t mhi_state;
    bool ready;
    QEMUTimer *mhi_timer;               /* runs while an MHI reset is being carried out */
    Chan chan[NUM_CHANNELS];
    uint64_t cmd_rp;
    uint64_t er_wp[NUM_EVENT_RINGS];
    uint64_t er_rp[NUM_EVENT_RINGS];
    bool er_init[NUM_EVENT_RINGS];
    GQueue events;                      /* MhiEvent waiting for room in their ring */
    GQueue dl;                          /* QRTR packets (GByteArray) for the host */
    bool hello_sent, server_sent;
    uint32_t host_node;

    /* the "firmware" */
    bool fw_running;
    uint32_t bdf_bytes;
    GQueue ce_tx[12];                   /* messages waiting for a host buffer on that copy engine */
    LmacRing lmac[32];
    WcnFw fw;

    QEMUBH *bh;
    NICState *nic;
    NICConf conf;
    uint32_t device_id;
    bool debug;
    /* the card's identity: CARD_DEFAULT is what the chip of that device-id says */
    uint32_t sub_vendor, sub_device, revision;
    uint32_t soc_major, soc_minor, soc_sub;     /* registers 0x224 and 0x1910010 */
    uint32_t chip_id, chip_family, board_id, soc_id, fw_version;        /* what the QMI capability answer says */
    /* the trace (wcn6855_trace.c) */
    bool trace;
    uint32_t trace_limit, tr_seq;
    GHashTable *tr_count;
    uint32_t aps_off;
    bool ap5, ap5_wpa, roam_ap, hidden_ap;
    bool services;                      /* the optional services, as a real firmware has them */
    char *country;                      /* what the access points say about where this is */
    /* how the access points behave (see the properties) */
    AnxAPOptions ap_opts;
    uint8_t erp, dtim;
    uint32_t csa, tx_fail;
    bool no_msi;
    bool hung;                          /* the firmware has stopped without a word */
    bool hung_from_start;               /* it never answers, not after a reset either */
    bool said_msi;
    GChecksum *bdf;
    char *bdf_want;
};

#define DBG(s, fmt, ...) do { \
    if ((s)->debug) { \
        qemu_log("wcn6855: " fmt "\n", ## __VA_ARGS__); \
    } \
} while (0)

static inline bool is_6855(WcnState *s)
{
    return s->device_id == PCI_DEVICE_WCN6855;
}

#define CARD_DEFAULT    UINT32_MAX

/* kinds of lines that are counted, above the register's address or the ring's number */
#define TR_REG_W        (1ull << 60)
#define TR_REG_R        (2ull << 60)
#define TR_RING         (3ull << 60)
#define TR_REFILL       (4ull << 60)
#define TR_IRQ          (5ull << 60)

void wcn_tr_line(WcnState *s, const char *fmt, ...) G_GNUC_PRINTF(2, 3);
bool wcn_tr_more(WcnState *s, uint64_t key);
void wcn_tr_counts(WcnState *s);
void wcn_tr_words(WcnState *s, const char *what, const void *p, size_t len);
void wcn_tr_bytes(WcnState *s, const char *what, const void *p, size_t len);
void wcn_tr_wmi(WcnState *s, bool to_chip, const uint8_t *p, size_t len);
void wcn_tr_htc(WcnState *s, bool to_chip, int ce, const uint8_t *p, size_t len);
void wcn_tr_qmi(WcnState *s, bool to_chip, const uint8_t *p, size_t len);
void wcn_tr_ctx(WcnState *s, const char *kind, int n, uint64_t addr);
void wcn_tr_config(WcnState *s, uint32_t addr, uint32_t val, int len);
#define TR(s, ...) do { \
    if ((s)->trace) { \
        wcn_tr_line(s, __VA_ARGS__); \
    } \
} while (0)

/* an address in two words, of whose second one MASK is the address; (ldl_le_p() is signed: no "|" with it) */
static inline uint64_t wcn_addr(const uint8_t *low, const uint8_t *high, uint32_t mask)
{
    return (uint32_t)ldl_le_p(low) | (uint64_t)((uint32_t)ldl_le_p(high) & mask) << 32;
}

/* transport */
const char *wcn_ring_name(RingType t);
void wcn_reg_label(WcnState *s, uint64_t key, char *out, size_t n);
uint32_t wcn_soc_get(WcnState *s, uint32_t addr);
uint32_t wcn_dma_le32(WcnState *s, uint64_t addr);
uint64_t wcn_dma_le64(WcnState *s, uint64_t addr);
void wcn_dma_set32(WcnState *s, uint64_t addr, uint32_t v);
void wcn_ring_irq(WcnState *s, bool msi, uint64_t addr, uint32_t data);
bool wcn_ring_pending(Ring *r);
bool wcn_ring_get(WcnState *s, Ring *r, void *entry);
bool wcn_ring_room(Ring *r);
void wcn_ring_add(WcnState *s, Ring *r, uint8_t *entry);
Ring *wcn_ring_find(WcnState *s, RingType t, int num);
void wcn_kick(WcnState *s);
void wcn_htc_send(WcnState *s, int ce, uint8_t ep, const void *body, size_t len, const void *trailer, size_t tlen);
void wcn_wmi_send(WcnState *s, uint32_t id, const void *tlvs, size_t len);

/* firmware */
void wcn_fw_init(WcnState *s);
void wcn_fw_stop(WcnState *s);
void wcn_fw_create(WcnState *s);
void wcn_fw_destroy(WcnState *s);
void wcn_wmi_hello(WcnState *s);
void wcn_wmi_command(WcnState *s, const uint8_t *p, size_t len);
void wcn_htt_message(WcnState *s, const uint8_t *p, size_t len);
void wcn_data_run(WcnState *s);
void wcn_fw_replay(WcnState *s);
void wcn_fw_csa(WcnState *s);
bool wcn_net_can_receive(NetClientState *nc);
ssize_t wcn_net_receive(NetClientState *nc, const uint8_t *buf, size_t size);

#endif
