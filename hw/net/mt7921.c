/*
 * MediaTek MT7921 (14c3:7961) and MT7922 (14c3:0616) Wi-Fi cards, modelled at the level their driver talks to them.
 *
 * Not a radio and not MediaTek's firmware: the firmware runs on the card's own processors and cannot run here, so
 * this device answers the way the firmware does at the host interface the driver sees: the registers behind the 1 MiB
 * BAR (with its remap window into the chip's bus), the WFDMA rings in host memory, the patch and RAM firmware
 * download, and the MCU's commands and events ("connac2": TXD/RXD and the command header). What the driver expects
 * was read from the Linux driver (drivers/net/wireless/mediatek/mt76: mt792x, mt7921, mt76_connac); no code was taken
 * from it.
 *
 * On the air: the simulated access points of anx_wifi_ap.c, shared with the Intel models. The card is a soft-MAC one
 * (authentication and association frames come from the host), so the model uses their frames as they are on the air.
 *
 * Checks (guest errors): what real hardware or firmware would refuse or get wrong without a word. A frame is not
 * sent on a channel the radio is not tuned to, or with no valid power limit for it (SET_RATE_TX_POWER, after
 * SET_CHAN_DOMAIN), nor before a country record (SET_CLC); a limit above the domain's maximum is flagged. TXDs, TXPs,
 * DMA descriptors and command headers are checked field by field against what the hardware reads; so are tokens
 * (one frame each until it is given back), EDCA windows, and slot/SIFS timing for the band.
 *
 * Test aids (qom-set /machine/peripheral/ID PROP VALUE): aps-off MASK, gtk-rekey on, ptk-rekey on, fw-crash on,
 * tx-hold on|off; tx-lose N (the chip never reports every Nth frame as done), ap-csa CH (the joined access point
 * announces a move to that channel, then makes it), ap-long-slot on|off (an 802.11b station came to its network),
 * ap-deauth on (it says goodbye to everyone at once), rfkill on|off (the machine's radio switch is off), irq-dead on|off
 * (no interrupt reaches the host).
 * Device properties: device-id, mac, debug, trace, eapol-delay, roam-ap, ap5, hidden-ap, and the access points' own
 * (ap-long-beacon, ap-retry-every, ... in anx_wifi_ap.h).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/msi.h"
#include "hw/pci/pcie.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "net/net.h"
#include "net/eth.h"
#include "qom/object.h"
#include "anx_wifi_ap.h"

#define ETH_TYPE_EAPOL              0x888e

#define TYPE_MT7921 "mt7921"
OBJECT_DECLARE_SIMPLE_TYPE(Mt7921State, MT7921)

/* ---- the host interface (offsets in BAR0) ------------------------------------------------------------------ */

#define BAR0_SIZE                   (1 * MiB)

#define WFDMA0                      0xd4000
#define WFDMA_RST                   (WFDMA0 + 0x100)
#define WFDMA_MCU_CMD               (WFDMA0 + 0x1f0)    /* software interrupt cause from the MCU, W1C */
#define WFDMA_HOST_INT_STA          (WFDMA0 + 0x200)    /* W1C */
#define WFDMA_HOST_INT_ENA          (WFDMA0 + 0x204)
#define WFDMA_GLO_CFG               (WFDMA0 + 0x208)
#define   GLO_CFG_TX_DMA_EN             (1u << 0)
#define   GLO_CFG_TX_DMA_BUSY           (1u << 1)
#define   GLO_CFG_RX_DMA_EN             (1u << 2)
#define   GLO_CFG_RX_DMA_BUSY           (1u << 3)
#define   GLO_CFG_TX_WB_DDONE           (1u << 6)
#define   GLO_CFG_RX_WB_DDONE           (1u << 13)
#define WFDMA_RST_DTX_PTR           (WFDMA0 + 0x20c)
#define WFDMA_RST_DRX_PTR           (WFDMA0 + 0x280)
#define WFDMA_TX_RINGS              (WFDMA0 + 0x300)    /* 16 bytes each: base, size, cpu index, dma index */
#define WFDMA_RX_RINGS              (WFDMA0 + 0x500)
#define NUM_TX_RINGS                32
#define NUM_RX_RINGS                8

#define TXRING_DATA                 0
#define TXRING_FWDL                 16
#define TXRING_MCU                  17
#define RXRING_EVENT_BOOT           0       /* events before the RAM firmware runs */
#define RXRING_DATA                 2
#define RXRING_EVENT                4       /* events from the running firmware */

#define PCIE_MAC_INT_ENABLE         0x10188
#define HIF_REMAP_L1                0xfe24c /* low 16 bits: which 64 KiB of the chip's bus the window shows */
#define L1_WINDOW                   0x40000
#define L1_WINDOW_SIZE              0x10000
#define CONN_ON_LPCTL               0xe0010 /* chip 0x7c060010: who owns the chip, host or firmware */
#define   LPCTL_HOST_SET_OWN            (1u << 0)
#define   LPCTL_HOST_CLR_OWN            (1u << 1)
#define   LPCTL_OWN_SYNC                (1u << 2)
#define CONN_ON_MISC                0xe00f0 /* chip 0x7c0600f0 */
#define   MISC_FW_PWR_ON                1u      /* the boot ROM runs: ready for a download */
#define   MISC_FW_N9_RDY                3u      /* the RAM firmware runs */

/* chip bus addresses (through the L1 window) */
#define CHIP_WFSYS_SW_RST_B         0x18000140
#define   WFSYS_SW_RST_B                (1u << 0)
#define   WFSYS_SW_INIT_DONE            (1u << 4)
#define CHIP_TOP_LPCR_HOST_BAND0    0x18060010
#define   LPCR_HOST_FW_OWN              (1u << 0)
#define   LPCR_HOST_DRV_OWN             (1u << 1)
#define CHIP_HW_BOUND               0x70010020
#define CHIP_HW_CHIPID              0x70010200
#define CHIP_HW_REV                 0x70010204

/* DMA descriptors (struct mt76_desc: buf0, ctrl, buf1, info) */
#define DESC_SD_LEN1(c)             ((c) & 0x3fff)
#define DESC_LAST_SEC1              (1u << 14)
#define DESC_SD_LEN0(c)             (((c) >> 16) & 0x3fff)
#define DESC_LAST_SEC0              (1u << 30)
#define DESC_DMA_DONE               (1u << 31)

/* ---- TXD (8 dwords), the TXP that follows it on the data ring, RXD (6 dwords and groups) ------------------ */

#define TXD_SIZE                    32
#define TXD1_HDR_FORMAT(d)          (((d) >> 16) & 3)
#define   HDR_FORMAT_802_3              0
#define   HDR_FORMAT_CMD                1
#define   HDR_FORMAT_802_11             2
#define TXD1_WLAN_IDX(d)            ((d) & 0x3ff)
#define TXD3_PROTECT_FRAME          (1u << 1)
#define TXD5_TX_STATUS_HOST         (1u << 10)
#define TXD5_PID(d)                 ((d) & 0xff)
#define PACKET_ID_FIRST             3

#define TXP_MSDU_IDS                4       /* le16 each, bit 15 valid */
#define TXP_BUF0                    8       /* two of: buf0 le32, len0 le16, len1 le16, buf1 le32 */
#define TXP_LEN_LAST                0x8000
#define TXP_LEN_MASK                0x0fff

#define PKT_TYPE_TXS                0
#define PKT_TYPE_NORMAL             2
#define PKT_TYPE_TXRX_NOTIFY        6
#define PKT_TYPE_RX_EVENT           7

#define RXD1_GROUP_1                (1u << 11)
#define RXD1_GROUP_2                (1u << 12)
#define RXD1_GROUP_3                (1u << 13)
#define RXD1_SEC_MODE(m)            ((uint32_t)(m) << 16)
#define   SEC_MODE_CCMP                 4
#define RXD2_HDR_OFFSET(n)          ((uint32_t)(n) << 14)   /* in 2 bytes, before the frame */
#define RXD3_CH_FREQ(c)             ((uint32_t)(c) << 8)
#define RXD3_ADDR_TYPE(t)           ((uint32_t)(t) << 16)
#define   ADDR_TYPE_U2M                 1
#define   ADDR_TYPE_MCAST               2
#define   ADDR_TYPE_BCAST               3
#define PRXV0_TX_RATE(r)            ((r) & 0x7f)
#define PRXV0_TX_MODE(m)            ((uint32_t)(m) << 24)
#define   PHY_TYPE_CCK                  0
#define   PHY_TYPE_OFDM                 1
#define OFDM_6M_HW_RATE             11

/* TX status (TXS): 8 dwords after the 2-dword header of a PKT_TYPE_TXS packet */
#define TXS0_ACK_TIMEOUT            (1u << 16)
#define TXS0_TX_STATUS_HOST         (1u << 15)
#define TXS0_TXS_FORMAT_MPDU        0

/* TX free (PKT_TYPE_TXRX_NOTIFY) */
#define TXFREE_PAIR                 (1u << 31)
#define TXFREE_WLAN_ID(w)           ((uint32_t)(w) << 14)
#define TXFREE_MSDU_ID(t)           ((uint32_t)(t) << 16)
#define TXFREE_COUNT(n)             ((uint32_t)(n))

/* ---- MCU commands and events ------------------------------------------------------------------------------- */

#define MCU_HDR                     32      /* after the TXD: len, pq_id|cid, ... */
#define MCU_PQ_ID_LEGACY            0x8000  /* pq_id of an ordinary command; a unified one has its cid there */

enum {                                      /* ordinary commands (cid) */
    CMD_TARGET_ADDRESS_LEN_REQ  = 0x01,
    CMD_FW_START_REQ            = 0x02,
    CMD_NIC_POWER_CTRL          = 0x04,
    CMD_PATCH_START_REQ         = 0x05,
    CMD_PATCH_FINISH_REQ        = 0x07,
    CMD_PATCH_SEM_CONTROL       = 0x10,
    CMD_EXT_CID                 = 0xed,
    CE_START_HW_SCAN            = 0x03,
    CE_SET_CHAN_DOMAIN          = 0x0f,
    CE_CANCEL_HW_SCAN           = 0x1b,
    CE_SET_EDCA_PARMS           = 0x1d,
    CE_SET_CLC                  = 0x5c,
    CE_SET_RATE_TX_POWER        = 0x5d,
    CE_GET_NIC_CAPAB            = 0x8a,
    CE_REG_READ                 = 0xc0,
    CE_FWLOG_2_HOST             = 0xc5,
    CE_GET_TXPWR                = 0xd0,
};
enum {                                      /* extended commands (cid 0xed, ext_cid) */
    EXT_EFUSE_ACCESS            = 0x01,
    EXT_THERMAL_CTRL            = 0x2c,
    EXT_MAC_INIT_CTRL           = 0x46,
    EXT_SET_RX_PATH             = 0x4e,
    EXT_WF_RF_PIN_CTRL          = 0xbd,
};
enum {                                      /* unified commands (cid) */
    UNI_DEV_INFO_UPDATE         = 0x01,
    UNI_BSS_INFO_UPDATE         = 0x02,
    UNI_STA_REC_UPDATE          = 0x03,
    UNI_ROC                     = 0x27,
};
#define UNI_OPTION_ACK              (1u << 0)

#define DL_MODE_ENCRYPT             (1u << 0)
#define DL_MODE_NEED_RSP            (1u << 31)

enum { PATCH_SEM_RELEASE = 0, PATCH_SEM_GET = 1 };
enum { PATCH_NOT_DL_SEM_FAIL, PATCH_IS_DL, PATCH_NOT_DL_SEM_SUCCESS, PATCH_REL_SEM_SUCCESS };

#define EVENT_HDR                   36      /* 6 RXD dwords, len, type, eid, seq, option, rsv, ext_eid, rsv[2], s2d */
#define EVENT_GENERIC               0x01
#define EVENT_SCAN_DONE             0x0d
#define EVENT_BSS_BEACON_LOSS       0x13
#define EVENT_EXT                   0xed
#define UNI_EVENT_ROC               0x27
#define EVENT_OPTION_UNSOLICITED    (1u << 2)

enum {                                      /* GET_NIC_CAPAB elements */
    NIC_CAP_MAC_ADDR            = 0x07,
    NIC_CAP_PHY                 = 0x08,
    NIC_CAP_6G                  = 0x18,
    NIC_CAP_CHIP_CAP            = 0x20,
};

#define STA_REC_BASIC               0x00
#define STA_REC_KEY_V2              0x11
#define STA_REC_WTBL                0x0d
#define CONN_STATE_DISCONNECT       0
#define MCU_CIPHER_CCMP             5
#define MCU_CIPHER_BIP_CMAC_128     10

#define NUM_STA                     20      /* station records (wcid) the driver may use */
#define NUM_KEYS                    16
#define RXQ_LIMIT                   512     /* packets kept for a ring with no free buffers */

typedef struct MtRing {
    uint32_t base, size, cpu, dma;
} MtRing;

typedef struct MtKey {
    bool valid;
    uint16_t wcid;
    uint8_t id;
    uint8_t cipher;
    uint8_t key[32];
} MtKey;

typedef struct MtSta {
    bool valid;
    uint8_t addr[6];
    uint8_t state;
    bool wtbl;                      /* a WTBL entry: the hardware can send to it */
    uint8_t peer[6];
} MtSta;

#define NUM_TOKENS                  8192

struct Mt7921State {
    PCIDevice parent_obj;
    MemoryRegion bar0, bar2, bar4;
    uint32_t regs[BAR0_SIZE / 4];
    GHashTable *chip;               /* chip-bus registers with no behaviour of their own */

    MtRing tx[NUM_TX_RINGS], rx[NUM_RX_RINGS];
    GQueue rxq[NUM_RX_RINGS];       /* GByteArray, waiting for free buffers */
    bool rx_blocked;                /* the netdev was told to wait */
    QEMUBH *bh;
    uint32_t int_sta;
    bool irq_level;

    /* the firmware's download and state */
    enum { FW_OFF, FW_PATCHED, FW_STARTING, FW_RUNNING } fw;
    bool fw_own;                    /* LPCTL: the host gave the chip to its firmware */
    uint32_t dl_addr, dl_len, dl_got;
    uint32_t dl_regions, dl_bytes;
    QEMUTimer *fw_timer;

    /* what the driver told the firmware about the interface */
    uint8_t own_mac[6];
    MtSta sta[NUM_STA];
    MtKey keys[NUM_KEYS];

    /* a scan in progress */
    QEMUTimer *scan_timer;
    bool scanning;
    uint8_t scan_seq;
    uint8_t scan_channels[64];
    int scan_n;
    uint8_t scan_ssid[32];
    uint8_t scan_ssid_len;

    /* remain on channel (granted after a moment) */
    QEMUTimer *roc_timer;
    uint8_t roc_req[24];
    uint8_t roc_chan;               /* granted: the radio is there until roc_until */
    int64_t roc_until;
    uint8_t bss_chan;               /* our BSS's channel (RLM), while it is joined */
    bool bss_joined;

    /* the radio rules the driver gave the firmware */
    char dom_alpha2[2];
    uint8_t dom_flags[256];
    bool dom_valid[256];
    bool power_ok[256];             /* a valid limit for the 20 MHz channel */
    int8_t power[256][16];          /* its CCK, OFDM limits (half dBm) */
    bool clc_seen;
    bool power_unread;              /* a power table came and no register was read since */
    bool mac_on, rx_path;           /* MAC_INIT_CTRL, SET_RX_PATH came: the radio works at all */
    uint32_t warned;                /* checks reported once each */
    uint8_t tokens[NUM_TOKENS / 8]; /* in the chip's hands */

    /* the access point the client authenticated with */
    const AnxAP *bss;
    bool associated;
    AnxAPLink link;
    QEMUTimer *beacon_timer;
    QEMUTimer *link_timer;
    uint32_t beacons_lost;
    uint8_t csa_from;               /* the joined access point's channel when it announced a move, and since when */
    int64_t csa_since;
    bool long_slot;
    int64_t slot_since;
    uint32_t tx_reports;
    uint8_t rx_pad;
    bool rfkill, irq_dead;
    int64_t rfkill_since;

    NICState *nic;
    NICConf conf;

    uint32_t device_id;
    uint32_t aps_off;
    uint32_t eapol_delay;
    uint32_t tx_lose;
    AnxAPOptions ap_opts;
    bool trace;                     /* log every command and TX descriptor in hex (to compare drivers) */
    bool debug, roam_ap, ap5, hidden_ap, tx_hold;
};

/* a check failed: what the hardware would not do, or do differently, in the driver's words */
#define BAD(s, fmt, ...) qemu_log_mask(LOG_GUEST_ERROR, "mt7921: error: " fmt "\n", ## __VA_ARGS__)
#define BAD_ONCE(s, bit, fmt, ...) do { \
    if (!((s)->warned & (1u << (bit)))) { \
        (s)->warned |= 1u << (bit); \
        BAD(s, fmt, ## __VA_ARGS__); \
    } \
} while (0)

#define DBG(s, fmt, ...) do { \
    if ((s)->debug) { \
        qemu_log("mt7921: " fmt "\n", ## __VA_ARGS__); \
    } \
} while (0)

static void mt_rx_frame(Mt7921State *s, const uint8_t *frame, size_t len, int channel, int rssi, bool decrypted,
                        uint64_t pn);
static int radio_chan(Mt7921State *s);

static int64_t now_ms(void)
{
    return qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
}

static void trace_hex(Mt7921State *s, const char *what, const uint8_t *d, size_t len)
{
    g_autoptr(GString) h = NULL;

    if (!s->trace) {
        return;
    }
    h = g_string_new(NULL);
    for (size_t i = 0; i < len; i++) {
        g_string_append_printf(h, i && i % 4 == 0 ? " %02x" : "%02x", d[i]);
    }
    qemu_log("mt7921: trace %s %zu: %s\n", what, len, h->str);
}

/* ---- registers --------------------------------------------------------------------------------------------- */

static uint32_t chip_id(Mt7921State *s)
{
    /* the RZ608 (0608) is an MT7921 and the RZ616 (0616) an MT7922; the chip id register says which */
    return (s->device_id == 0x0616 || s->device_id == 0x7922) ? 0x7922 : 0x7961;
}

static uint32_t chip_read(Mt7921State *s, uint32_t a)
{
    switch (a) {
    case CHIP_HW_CHIPID:
        return chip_id(s);
    case CHIP_HW_REV:
        return 0x8a10;
    case CHIP_HW_BOUND:
        return 0;                           /* bit 7 set would make it an MT7920 */
    case CHIP_TOP_LPCR_HOST_BAND0:
        return s->fw_own ? LPCR_HOST_FW_OWN : 0;
    case CHIP_WFSYS_SW_RST_B: {
        uint32_t v = GPOINTER_TO_UINT(g_hash_table_lookup(s->chip, GUINT_TO_POINTER(a)));

        return v | ((v & WFSYS_SW_RST_B) ? WFSYS_SW_INIT_DONE : 0);
    }
    default:
        return GPOINTER_TO_UINT(g_hash_table_lookup(s->chip, GUINT_TO_POINTER(a)));
    }
}

static void fw_stop(Mt7921State *s, const char *why);

static void chip_write(Mt7921State *s, uint32_t a, uint32_t v)
{
    switch (a) {
    case CHIP_TOP_LPCR_HOST_BAND0:
        if (v & LPCR_HOST_DRV_OWN) {
            s->fw_own = false;
        }
        if (v & LPCR_HOST_FW_OWN) {
            s->fw_own = true;
        }
        return;
    case CHIP_WFSYS_SW_RST_B:
        if (!(v & WFSYS_SW_RST_B)) {
            fw_stop(s, "Wi-Fi subsystem reset");
        }
        g_hash_table_insert(s->chip, GUINT_TO_POINTER(a), GUINT_TO_POINTER(v & WFSYS_SW_RST_B));
        return;
    default:
        g_hash_table_insert(s->chip, GUINT_TO_POINTER(a), GUINT_TO_POINTER(v));
        return;
    }
}

static void mt_irq_update(Mt7921State *s)
{
    PCIDevice *pd = PCI_DEVICE(s);
    bool level = (s->int_sta & s->regs[WFDMA_HOST_INT_ENA / 4]) && s->regs[PCIE_MAC_INT_ENABLE / 4];

    if (level == s->irq_level) {
        return;
    }
    s->irq_level = level;
    if (s->irq_dead) {
        return;
    }
    if (msi_enabled(pd)) {
        if (level) {
            msi_notify(pd, 0);
        }
    } else {
        pci_set_irq(pd, level);
    }
}

static void mt_raise(Mt7921State *s, uint32_t bits)
{
    s->int_sta |= bits;
    mt_irq_update(s);
}

static uint32_t tx_done_bit(int ring)
{
    switch (ring) {
    case TXRING_FWDL:
        return 1u << 26;
    case TXRING_MCU:
        return 1u << 27;
    default:
        return ring < 15 ? 1u << (4 + ring) : 1u << 30;
    }
}

static uint32_t rx_done_bit(int ring)
{
    switch (ring) {
    case 4:
        return 1u << 22;
    case 5:
        return 1u << 23;
    default:
        return 1u << ring;
    }
}

/* ---- RX rings: device to host ------------------------------------------------------------------------------ */

static void rx_flush_ring(Mt7921State *s, int n)
{
    PCIDevice *pd = PCI_DEVICE(s);
    MtRing *r = &s->rx[n];
    bool any = false;

    if (!(s->regs[WFDMA_GLO_CFG / 4] & GLO_CFG_RX_DMA_EN) || !r->size || !r->base) {
        return;
    }
    while (!g_queue_is_empty(&s->rxq[n]) && r->dma != r->cpu) {
        GByteArray *p = g_queue_peek_head(&s->rxq[n]);
        uint32_t off = 0;
        bool fits = true;

        /* one packet over as many buffers as it takes (LAST_SEC0 on the last) */
        {
            uint32_t d = r->dma, left = p->len;
            while (left) {
                uint32_t desc[4];
                if (d == r->cpu) {
                    fits = false;
                    break;
                }
                pci_dma_read(pd, r->base + d * 16, desc, 16);
                uint32_t room = DESC_SD_LEN0(le32_to_cpu(desc[1]));
                if (!room) {
                    room = 2048;
                }
                left -= MIN(left, room);
                d = (d + 1) % r->size;
            }
        }
        if (!fits) {
            break;
        }
        while (off < p->len) {
            uint32_t desc[4], room, n_bytes, ctrl;
            uint64_t buf;

            pci_dma_read(pd, r->base + r->dma * 16, desc, 16);
            room = DESC_SD_LEN0(le32_to_cpu(desc[1]));
            if (!room) {
                room = 2048;
            }
            n_bytes = MIN(room, p->len - off);
            buf = le32_to_cpu(desc[0]) | (uint64_t)(le32_to_cpu(desc[2]) & 0xf) << 32;
            pci_dma_write(pd, buf, p->data + off, n_bytes);
            off += n_bytes;
            ctrl = DESC_DMA_DONE | (n_bytes << 16) | (off == p->len ? DESC_LAST_SEC0 : 0);
            desc[1] = cpu_to_le32(ctrl);
            desc[3] = 0;
            pci_dma_write(pd, r->base + r->dma * 16 + 4, &desc[1], 4);
            pci_dma_write(pd, r->base + r->dma * 16 + 12, &desc[3], 4);
            r->dma = (r->dma + 1) % r->size;
        }
        g_queue_pop_head(&s->rxq[n]);
        g_byte_array_unref(p);
        any = true;
    }
    if (any) {
        mt_raise(s, rx_done_bit(n));
    }
    if (n == RXRING_DATA && s->rx_blocked && g_queue_get_length(&s->rxq[n]) < RXQ_LIMIT / 2) {
        s->rx_blocked = false;
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

static void rx_push(Mt7921State *s, int n, const void *data, size_t len)
{
    GByteArray *p;

    if (g_queue_get_length(&s->rxq[n]) >= RXQ_LIMIT * 2) {
        DBG(s, "rx ring %d: no buffers, packet dropped", n);
        return;
    }
    p = g_byte_array_sized_new(len);
    g_byte_array_append(p, data, len);
    g_queue_push_tail(&s->rxq[n], p);
    rx_flush_ring(s, n);
}

/* ---- events from the MCU ----------------------------------------------------------------------------------- */

/* an event: LEN bytes of payload after the 36-byte header; ext: extended event id or 0 */
static void mcu_event(Mt7921State *s, uint8_t eid, uint8_t ext, uint8_t seq, uint8_t option, const void *payload,
                      size_t len)
{
    g_autofree uint8_t *p = g_malloc0(EVENT_HDR + len);
    int ring = s->fw == FW_RUNNING ? RXRING_EVENT : RXRING_EVENT_BOOT;

    stl_le_p(p, (EVENT_HDR + len) | (uint32_t)PKT_TYPE_RX_EVENT << 27);
    stw_le_p(p + 24, EVENT_HDR - 24 + len);
    stw_le_p(p + 26, 0xe000);
    p[28] = eid;
    p[29] = seq;
    p[30] = option;
    p[32] = ext;
    if (len) {
        memcpy(p + EVENT_HDR, payload, len);
    }
    rx_push(s, ring, p, EVENT_HDR + len);
}

/* the answer to a unified command: which command, and its status */
static void uni_result(Mt7921State *s, uint8_t cid, uint8_t seq, uint32_t status)
{
    uint8_t r[8] = { 0 };

    r[0] = cid;
    stl_le_p(r + 4, status);
    mcu_event(s, EVENT_GENERIC, 0, seq, UNI_OPTION_ACK, r, sizeof(r));
}

/* the ROM's answers to the download commands put their status where the extended event id would be */
static void rom_result(Mt7921State *s, uint8_t seq, uint8_t status)
{
    uint8_t p[EVENT_HDR] = { 0 };

    stl_le_p(p, EVENT_HDR | (uint32_t)PKT_TYPE_RX_EVENT << 27);
    stw_le_p(p + 24, EVENT_HDR - 24);
    p[28] = EVENT_GENERIC;
    p[29] = seq;
    p[32] = status;
    rx_push(s, s->fw == FW_RUNNING ? RXRING_EVENT : RXRING_EVENT_BOOT, p, sizeof(p));
}

/* ---- the firmware ------------------------------------------------------------------------------------------ */

static void ap_leave(Mt7921State *s)
{
    timer_del(s->beacon_timer);
    timer_del(s->link_timer);
    s->bss = NULL;
    s->associated = false;
    s->beacons_lost = 0;
    memset(&s->link, 0, sizeof(s->link));
}

static void fw_stop(Mt7921State *s, const char *why)
{
    int i;

    if (s->fw != FW_OFF) {
        DBG(s, "firmware stopped: %s", why);
    }
    s->fw = FW_OFF;
    s->tx_hold = false;                     /* a reset ends a hang */
    s->scanning = false;
    timer_del(s->fw_timer);
    timer_del(s->scan_timer);
    timer_del(s->roc_timer);
    ap_leave(s);
    memset(s->sta, 0, sizeof(s->sta));
    memset(s->keys, 0, sizeof(s->keys));
    s->roc_chan = s->bss_chan = 0;
    s->bss_joined = s->clc_seen = s->power_unread = s->mac_on = s->rx_path = false;
    memset(s->dom_valid, 0, sizeof(s->dom_valid));
    memset(s->power_ok, 0, sizeof(s->power_ok));
    memset(s->tokens, 0, sizeof(s->tokens));
    s->warned = 0;
    s->dl_len = s->dl_got = s->dl_regions = s->dl_bytes = 0;
    for (i = 0; i < NUM_RX_RINGS; i++) {
        g_queue_clear_full(&s->rxq[i], (GDestroyNotify)g_byte_array_unref);
    }
}

static void fw_started(void *opaque)
{
    Mt7921State *s = opaque;

    if (s->fw == FW_STARTING) {
        s->fw = FW_RUNNING;
        DBG(s, "RAM firmware running (%u regions, %u bytes downloaded)", s->dl_regions, s->dl_bytes);
    }
}

static void fw_download(Mt7921State *s, const uint8_t *d, size_t len)
{
    s->dl_got += len;
    s->dl_bytes += len;
    if (s->dl_got > s->dl_len) {
        qemu_log_mask(LOG_GUEST_ERROR, "mt7921: firmware download of %u bytes to 0x%08x overran (%u)\n",
                      s->dl_len, s->dl_addr, s->dl_got);
    } else if (s->dl_got == s->dl_len) {
        s->dl_regions++;
        DBG(s, "downloaded %u bytes to 0x%08x", s->dl_len, s->dl_addr);
    }
}

static void download_req(Mt7921State *s, uint8_t seq, const uint8_t *d, size_t len)
{
    if (s->dl_got != s->dl_len) {
        qemu_log_mask(LOG_GUEST_ERROR, "mt7921: a new download before the last one ended (%u of %u bytes)\n",
                      s->dl_got, s->dl_len);
    }
    s->dl_addr = len >= 4 ? ldl_le_p(d) : 0;
    s->dl_len = len >= 8 ? ldl_le_p(d + 4) : 0;
    s->dl_got = 0;
    if (len >= 12) {
        /* the pinned files: the MT7922's are encrypted, the MT7961's are not */
        uint32_t mode = ldl_le_p(d + 8);

        if (!(mode & DL_MODE_NEED_RSP) || !!(mode & DL_MODE_ENCRYPT) != (chip_id(s) == 0x7922)) {
            BAD(s, "firmware section 0x%08x: download mode 0x%08x (answer wanted, encrypted as the file is)", s->dl_addr,
                mode);
        }
    }
    rom_result(s, seq, 0);
}

static void cmd_nic_capab(Mt7921State *s, uint8_t seq)
{
    uint8_t p[4 + 4 * (8 + 16)] = { 0 }, *d = p + 4;
    int n = 0;

#define CAP(type, length) ({ stl_le_p(d, type); stl_le_p(d + 4, length); d += 8; n++; d; })
    CAP(NIC_CAP_MAC_ADDR, 8);
    memcpy(d, s->conf.macaddr.a, 6);
    d += 8;
    CAP(NIC_CAP_PHY, 12);
    d[0] = 1;                   /* HT */
    d[1] = 1;                   /* VHT */
    d[2] = 1;                   /* 5 GHz */
    d[3] = chip_id(s) == 0x7922 ? 3 : 2;    /* the widest channel: 160 or 80 MHz */
    d[4] = 2;                   /* two streams */
    d[10] = 3;                  /* paths for 2.4 and 5 GHz */
    d[11] = 1;                  /* HE */
    d += 12;
    CAP(NIC_CAP_6G, 4);
    d[0] = chip_id(s) == 0x7922;
    d += 4;
    CAP(NIC_CAP_CHIP_CAP, 8);
    /* the MT7922's firmware answers SET_CLC (both ways get tested); both have a pin for the radio switch */
    d[0] = (chip_id(s) == 0x7922 ? 1 : 0) | 1 << 3;
    d += 8;
#undef CAP
    stw_le_p(p, n);
    mcu_event(s, EVENT_GENERIC, 0, seq, 0, p, d - p);
}

static MtKey *key_find(Mt7921State *s, bool group, int wcid, int id)
{
    int i;

    for (i = 0; i < NUM_KEYS; i++) {
        MtKey *k = &s->keys[i];

        if (!k->valid || k->cipher != MCU_CIPHER_CCMP) {
            continue;
        }
        if (group ? k->id == id && k->id != 0 : k->wcid == wcid && k->id == 0) {
            return k;
        }
    }
    return NULL;
}

static void sta_key(Mt7921State *s, uint16_t wcid, const uint8_t *t, size_t len)
{
    int i, j, n;
    bool add;

    if (len < 8) {
        return;
    }
    add = t[4] == 0;
    n = MIN(t[5], 2);
    for (i = 0; i < NUM_KEYS; i++) {
        if (s->keys[i].valid && s->keys[i].wcid == wcid && (!add || n == 0)) {
            DBG(s, "key %u of station %u removed", s->keys[i].id, wcid);
            s->keys[i].valid = false;
        }
    }
    if (!add) {
        return;
    }
    for (i = 0; i < n && 8 + (i + 1) * 36 <= len; i++) {
        const uint8_t *k = t + 8 + i * 36;
        MtKey *slot = NULL;

        if (k[0] == MCU_CIPHER_BIP_CMAC_128) {
            continue;
        }
        for (j = 0; j < NUM_KEYS; j++) {
            if (s->keys[j].valid && s->keys[j].wcid == wcid && s->keys[j].id == k[2] && s->keys[j].cipher == k[0]) {
                slot = &s->keys[j];
                if (!memcmp(slot->key, k + 4, 16)) {
                    BAD(s, "key %u of station %u installed again: its packet numbers start over (key reinstallation)",
                        slot->id, wcid);
                }
            }
        }
        for (j = 0; !slot && j < NUM_KEYS; j++) {
            if (!s->keys[j].valid) {
                slot = &s->keys[j];
            }
        }
        if (!slot) {
            break;
        }
        slot->valid = true;
        slot->wcid = wcid;
        slot->cipher = k[0];
        slot->id = k[2];
        memcpy(slot->key, k + 4, 32);
        DBG(s, "key %u of station %u installed (cipher %u, %u bytes)", slot->id, wcid, slot->cipher, k[3]);
    }
}

static void cmd_sta_rec(Mt7921State *s, uint8_t seq, const uint8_t *d, size_t len)
{
    uint16_t wcid;
    size_t o = 8;

    if (len < 8) {
        uni_result(s, UNI_STA_REC_UPDATE, seq, 1);
        return;
    }
    wcid = d[1] | d[6] << 8;
    while (o + 4 <= len) {
        uint16_t tag = lduw_le_p(d + o), tl = lduw_le_p(d + o + 2);
        const uint8_t *t = d + o;

        if (tl < 4 || o + tl > len) {
            break;
        }
        if (tag == STA_REC_BASIC && tl >= 20 && wcid < NUM_STA) {
            MtSta *st = &s->sta[wcid];
            uint8_t state = t[8];

            if (state == CONN_STATE_DISCONNECT) {
                if (st->valid) {
                    DBG(s, "station %u removed", wcid);
                }
                st->valid = false;
                for (int i = 0; i < NUM_KEYS; i++) {
                    if (s->keys[i].wcid == wcid) {
                        s->keys[i].valid = false;
                    }
                }
            } else {
                st->valid = true;
                st->state = state;
                memcpy(st->addr, t + 12, 6);
                DBG(s, "station %u: %02x:%02x:%02x:%02x:%02x:%02x, type 0x%x, state %u, aid %u", wcid, t[12], t[13],
                    t[14], t[15], t[16], t[17], ldl_le_p(t + 4), state, lduw_le_p(t + 10));
            }
        } else if (tag == STA_REC_KEY_V2) {
            sta_key(s, wcid, t, tl);
        } else if (tag == STA_REC_WTBL && tl >= 12 && wcid < NUM_STA) {
            /* the nested WTBL request: operation, then TLVs; a generic one says whom the entry sends to */
            size_t w = 12;
            MtSta *st = &s->sta[wcid];

            if (t[5] == 1) {                /* WTBL_RESET_AND_SET: a new entry (empty: none) */
                st->wtbl = false;
            }
            while (w + 4 <= tl) {
                uint16_t wt = lduw_le_p(t + w), wl = lduw_le_p(t + w + 2);

                if (wl < 4 || w + wl > tl) {
                    BAD(s, "station %u: damaged WTBL request", wcid);
                    break;
                }
                if (wt == 0 && wl >= 10) {
                    memcpy(st->peer, t + w + 4, 6);
                    st->wtbl = !!(st->peer[0] | st->peer[1] | st->peer[2] | st->peer[3] | st->peer[4] | st->peer[5]);
                }
                w += wl;
            }
        }
        o += tl;
    }
    uni_result(s, UNI_STA_REC_UPDATE, seq, 0);
}

static void cmd_dev_info(Mt7921State *s, uint8_t seq, const uint8_t *d, size_t len)
{
    /* header (omac, band, pad), then DEV_INFO_ACTIVE: tag, len, active, link, address */
    if (len >= 4 + 12 && lduw_le_p(d + 4) == 0 && d[8]) {
        memcpy(s->own_mac, d + 10, 6);
        DBG(s, "interface address %02x:%02x:%02x:%02x:%02x:%02x", d[10], d[11], d[12], d[13], d[14], d[15]);
    }
    uni_result(s, UNI_DEV_INFO_UPDATE, seq, 0);
}

static void roc_granted(void *opaque)
{
    Mt7921State *s = opaque;
    const uint8_t *q = s->roc_req;          /* the roc_acquire_tlv the driver sent */
    uint8_t e[4 + 20] = { 0 }, *g = e + 4;

    stw_le_p(g, 0);                         /* UNI_EVENT_ROC_GRANT */
    stw_le_p(g + 2, 20);
    g[4] = q[4];                            /* bss_idx */
    g[5] = q[5];                            /* token */
    g[6] = 0;                               /* granted */
    g[7] = q[6];                            /* primary channel */
    g[8] = q[7];                            /* sco */
    g[9] = q[8];                            /* band */
    g[10] = q[9];                           /* bandwidth */
    g[11] = q[10];                          /* centre channel */
    g[12] = q[11];
    g[13] = q[15];                          /* reqtype */
    g[14] = 0;                              /* dbdc band */
    memcpy(g + 16, q + 16, 4);              /* the interval it may stay */
    DBG(s, "remain on channel %u granted (type %u, %u ms)", q[6], q[15], ldl_le_p(q + 16));
    s->roc_chan = q[6];
    s->roc_until = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + ldl_le_p(q + 16);
    mcu_event(s, UNI_EVENT_ROC, 0, 0, EVENT_OPTION_UNSOLICITED, e, sizeof(e));
}

static void cmd_scan(Mt7921State *s, const uint8_t *d, size_t len)
{
    int i, n;

    /* struct mt76_connac_hw_scan_req */
    if (len < 8 + 4 * 36 + 8 + 64) {
        return;
    }
    s->scan_seq = d[0];
    s->scan_ssid_len = 0;
    if (d[4] && (d[3] & (1 << 2))) {
        uint32_t l = ldl_le_p(d + 8);

        if (l <= 32) {
            s->scan_ssid_len = l;
            memcpy(s->scan_ssid, d + 12, l);
        }
    }
    {
        const uint8_t *c = d + 8 + 4 * 36 + 8;    /* channels[32], after ssids[4] and the times */

        n = MIN(d[8 + 4 * 36 + 7], 32);
        s->scan_n = 0;
        if (d[8 + 4 * 36 + 6] == 4) {
            for (i = 0; i < n; i++) {
                s->scan_channels[s->scan_n++] = c[i * 2 + 1];
            }
            /* version 1: 32 more after the elements (ies_len, 600 bytes of elements, 2 counts, a time) */
            if (d[7] >= 1) {
                const uint8_t *x = c + 32 * 2 + 2 + 600;

                if (x + 4 + 64 <= d + len) {
                    for (i = 0; i < MIN(x[0], 32); i++) {
                        s->scan_channels[s->scan_n++] = x[4 + i * 2 + 1];
                    }
                }
            }
        } else {
            for (i = 1; i <= 14; i++) {
                s->scan_channels[s->scan_n++] = i;
            }
            for (i = 36; i <= 165 && s->scan_n < 64; i += 4) {
                s->scan_channels[s->scan_n++] = i;
            }
        }
    }
    if (s->rfkill && now_ms() - s->rfkill_since > 10000) {
        BAD_ONCE(s, 4, "scan: the radio switch has been off for %d s", (int)((now_ms() - s->rfkill_since) / 1000));
    }
    if (s->bss_joined && !(d[6] & (1 << 5))) {
        BAD(s, "scan while joined in one go (no SCAN_FUNC_SPLIT_SCAN): the link is deaf for all of it");
    }
    if (d[2] && !lduw_le_p(d + 8 + 4 * 36 + 8 + 64)) {
        BAD_ONCE(s, 5, "scan: probe requests without elements: no supported rates, which some access points ignore");
    }
    DBG(s, "scan %u: %d channels%s%.*s", s->scan_seq, s->scan_n, s->scan_ssid_len ? ", for " : "",
        s->scan_ssid_len, s->scan_ssid);
    s->scanning = true;
    timer_mod(s->scan_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 20 + s->scan_n);
}

/* ap-long-slot: an 802.11b station joined the network: long slots, and an ERP element that says so (a beacon or probe
 * response of the shared access point, changed in place) */
static size_t ap_slots(Mt7921State *s, const AnxAP *ap, uint8_t *f, size_t len)
{
    if (s->long_slot && ap->channel <= 14) {
        stw_le_p(f + 34, lduw_le_p(f + 34) & ~0x0400);
        for (size_t i = 36; i + 2 <= len; i += 2 + f[i + 1]) {
            if (f[i] == 42) {
                f[i + 2] = 3;
            }
        }
    }
    return len;
}

static bool ap_is_off(Mt7921State *s, const AnxAP *ap)
{
    int n;

    if (s->rfkill) {
        return true;                        /* a radio that is off hears and reaches nobody */
    }
    for (n = 0; ap && n < ANX_AP_COUNT; n++) {
        if (anx_ap(n) == ap) {
            if ((n == 2 && !s->roam_ap) || (n == 3 && !s->ap5) || (n == 4 && !s->hidden_ap)) {
                return true;
            }
            return s->aps_off & (1u << n);
        }
    }
    return false;
}

static void scan_done(void *opaque)
{
    Mt7921State *s = opaque;
    uint8_t e[412] = { 0 };
    int i, n;

    if (!s->scanning) {
        return;
    }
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
        if (ap->hidden && s->scan_ssid_len == strlen(ap->ssid) && !memcmp(s->scan_ssid, ap->ssid, s->scan_ssid_len)) {
            len = anx_ap_probe_response(ap, s->own_mac[0] | s->own_mac[5] ? s->own_mac : s->conf.macaddr.a, frame);
        } else {
            len = anx_ap_beacon(ap, frame);
        }
        DBG(s, "scan: %s on channel %d", ap->ssid, ap->channel);
        mt_rx_frame(s, frame, ap_slots(s, ap, frame, len), ap->channel, ap->rssi, false, 0);
    }
    s->scanning = false;
    e[0] = s->scan_seq;
    e[4] = s->scan_n;
    mcu_event(s, EVENT_SCAN_DONE, 0, 0, 0, e, sizeof(e));
}

/* the efuse: the driver reads a block of 16 bytes at a time; an empty one with the MAC address in place */
static void cmd_efuse(Mt7921State *s, uint8_t seq, const uint8_t *d, size_t len)
{
    uint8_t r[4 + 4 + 16] = { 0 };
    uint32_t addr = len >= 4 ? ldl_le_p(d) & ~15u : 0;
    int i;

    stl_le_p(r, addr);
    stl_le_p(r + 4, 1);
    for (i = 0; i < 6; i++) {
        if (4 + i >= (int)addr && 4 + i < (int)addr + 16) {
            r[8 + 4 + i - addr] = s->conf.macaddr.a[i];
        }
    }
    mcu_event(s, EVENT_EXT, EXT_EFUSE_ACCESS, seq, 0, r, sizeof(r));
}

/* our BSS: joined (BASIC, connection state 0) and on which channel (RLM) */
static void cmd_bss_info(Mt7921State *s, const uint8_t *d, size_t len)
{
    size_t o = 4;

    while (o + 4 <= len) {
        uint16_t tag = lduw_le_p(d + o), tl = lduw_le_p(d + o + 2);

        if (tl < 4 || o + tl > len) {
            BAD(s, "BSS_INFO: damaged TLV at %zu", o);
            return;
        }
        if (tag == 0 && tl >= 12) {
            s->bss_joined = d[o + 4] && d[o + 12] == 0;
        } else if (tag == 2 && tl >= 8) {
            s->bss_chan = d[o + 4];
        }
        o += tl;
    }
}

/* the most a domain lets anyone transmit there, in half dBm (EIRP): the world domain's 20 dBm; a country the model has
 * no rules for gets 30 dBm, the highest any allows in these bands */
static int domain_max(Mt7921State *s, int ch)
{
    return s->dom_alpha2[0] == '0' && s->dom_alpha2[1] == '0' ? 40 : 60;
}

static void cmd_chan_domain(Mt7921State *s, const uint8_t *d, size_t len)
{
    int i, n;

    if (len < 12) {
        BAD(s, "SET_CHAN_DOMAIN: %zu bytes", len);
        return;
    }
    n = d[8] + d[9] + d[10];
    if (12 + n * 8 != len) {
        BAD(s, "SET_CHAN_DOMAIN: %d channels in %zu bytes", n, len);
        return;
    }
    memcpy(s->dom_alpha2, d, 2);
    memset(s->dom_valid, 0, sizeof(s->dom_valid));
    memset(s->power_ok, 0, sizeof(s->power_ok));    /* limits are for a domain: send them again */
    for (i = 0; i < d[8] + d[9]; i++) {
        uint16_t ch = lduw_le_p(d + 12 + i * 8);
        uint32_t fl = ldl_le_p(d + 12 + i * 8 + 4);

        if (ch < 256 && !(fl & 1)) {
            s->dom_valid[ch] = true;
            s->dom_flags[ch] = fl;
        }
    }
    DBG(s, "channel domain \"%c%c\": %u 2.4 GHz, %u 5 GHz, %u 6 GHz channels", d[0] ? d[0] : '-', d[1] ? d[1] : '-',
        d[8], d[9], d[10]);
}

/* per channel and rate, half dBm: 4 CCK, 8 OFDM, 17 HT, 48 VHT, 84 HE */
static void cmd_rate_power(Mt7921State *s, const uint8_t *d, size_t len)
{
    int i, j, n, band, bad = 0;

    if (len < 44 || 44 + d[4] * 162 != len || d[4] > 8 || !d[4]) {
        BAD(s, "SET_RATE_TX_POWER: %u channels in %zu bytes", len >= 5 ? d[4] : 0, len);
        return;
    }
    n = d[4];
    band = d[5];
    /* tables sent back to back can be lost for want of packet buffers; Linux 7.x reads a register after each */
    if (s->power_unread) {
        BAD(s, "SET_RATE_TX_POWER: band %d from channel %d: no register read since the last table", band, d[44]);
    }
    s->power_unread = true;
    if (band < 1 || band > 3) {
        BAD(s, "SET_RATE_TX_POWER: band %d", band);
        return;
    }
    if (memcmp(d + 8, s->dom_alpha2, 2)) {
        BAD(s, "SET_RATE_TX_POWER for \"%.2s\", the channel domain is \"%.2s\"", d + 8, s->dom_alpha2);
    }
    for (i = 0; i < n; i++) {
        const uint8_t *e = d + 44 + i * 162;
        const int8_t *v = (const int8_t *)e + 1;
        int ch = e[0], max = domain_max(s, ch), hi = -128;
        bool use = band < 3 && s->dom_valid[ch] && (band == 1) == (ch <= 14);

        if (!use) {
            continue;
        }
        /* the rates a 20 MHz legacy or HT station uses: CCK (2.4 GHz), OFDM, HT MCS 0-7 */
        for (j = band == 1 ? 0 : 4; j < 4 + 8 + 8; j++) {
            hi = MAX(hi, v[j]);
        }
        if (hi > max) {
            BAD(s, "SET_RATE_TX_POWER: channel %d allows %d.%d dBm, the domain \"%.2s\" at most %d dBm%s", ch, hi / 2,
                (hi & 1) * 5, s->dom_alpha2, max / 2, hi == 127 ? " (127: no limit at all)" : "");
            s->power_ok[ch] = false;
            bad++;
            continue;
        }
        s->power_ok[ch] = true;
        memcpy(s->power[ch], v, 12);
    }
    DBG(s, "power limits for %d channels of band %d%s%s", n, band, d[6] ? ", the last table" : "",
        bad ? " (some refused)" : "");
}

static void cmd_clc(Mt7921State *s, const uint8_t *d, size_t len)
{
    if (len < 76 || d[0] != 1 || lduw_le_p(d + 2) != len || d[4] > 2) {
        BAD(s, "SET_CLC: version %u, length %u in %zu bytes, index %u", len ? d[0] : 0, len >= 4 ? lduw_le_p(d + 2) : 0,
            len, len >= 5 ? d[4] : 0);
        return;
    }
    s->clc_seen = true;
    DBG(s, "country record %u for \"%c%c\" type %c%c, %zu bytes", d[4], d[8], d[9], d[10], d[11], len - 76);
}

/* EDCA: windows of 2^n - 1 slots, at most 32767, min not above max; AIFS 1..15 (mt7921_mcu_set_tx) */
static void cmd_edca(Mt7921State *s, const uint8_t *d, size_t len)
{
    int i;

    if (len < 4 * 10 + 4) {
        BAD(s, "SET_EDCA_PARMS: %zu bytes", len);
        return;
    }
    for (i = 0; i < 4; i++) {
        uint16_t mn = lduw_le_p(d + i * 10), mx = lduw_le_p(d + i * 10 + 2), aifs = lduw_le_p(d + i * 10 + 6);

        if ((mn & (mn + 1)) || (mx & (mx + 1)) || mn > mx || mx > 32767 || aifs < 1 || aifs > 15) {
            BAD(s, "SET_EDCA_PARMS: AC %d: CW %u..%u, AIFS %u (windows are 2^n - 1 slots)", i, mn, mx, aifs);
        }
    }
}

/* what the firmware holds for the channel it is on (the radio's): limits given, efuse, MAC */
static void cmd_get_txpwr(Mt7921State *s, uint8_t seq)
{
    uint8_t e[4 + 4 + 3 * 162] = { 0 };
    int ch = s->roc_chan ? s->roc_chan : s->bss_chan, k, i;

    e[0] = 0;
    stw_le_p(e + 2, sizeof(e));
    e[4] = ch;
    for (k = 0; k < 3; k++) {
        uint8_t *t = e + 8 + k * 162;

        t[0] = ch;
        for (i = 0; i < 12; i++) {
            int v = s->power_ok[ch] ? s->power[ch][i] : 127;

            t[1 + i] = k == 1 ? 40 : k == 2 ? MIN(v, 36) : v;     /* the efuse's 20 dBm; the MAC at most 18 */
        }
    }
    mcu_event(s, EVENT_GENERIC, 0, seq, 0, e, sizeof(e));
}

static void mcu_legacy(Mt7921State *s, uint8_t cid, uint8_t ext, uint8_t seq, uint8_t set_query, bool want_ack,
                       const uint8_t *d, size_t len)
{
    switch (cid) {
    case CMD_NIC_POWER_CTRL:
        /* power mode 1: back to the boot ROM, for a new download (no answer) */
        if (s->fw != FW_OFF) {
            fw_stop(s, "power control command");
        }
        return;
    case CMD_PATCH_SEM_CONTROL:
        if (len >= 4 && ldl_le_p(d) == PATCH_SEM_GET) {
            rom_result(s, seq, s->fw == FW_OFF ? PATCH_NOT_DL_SEM_SUCCESS : PATCH_IS_DL);
        } else {
            rom_result(s, seq, PATCH_REL_SEM_SUCCESS);
        }
        return;
    case CMD_PATCH_START_REQ:
    case CMD_TARGET_ADDRESS_LEN_REQ:
        if (s->fw == FW_RUNNING) {
            break;                          /* 0x01 and 0x05 mean other things to the running firmware */
        }
        download_req(s, seq, d, len);
        return;
    case CMD_PATCH_FINISH_REQ:
        if (s->fw == FW_RUNNING) {
            break;
        }
        if (s->dl_got != s->dl_len) {
            qemu_log_mask(LOG_GUEST_ERROR, "mt7921: patch finished with %u of %u bytes\n", s->dl_got, s->dl_len);
        }
        s->fw = FW_PATCHED;
        DBG(s, "ROM patch applied (%u sections, %u bytes)", s->dl_regions, s->dl_bytes);
        s->dl_regions = s->dl_bytes = 0;
        rom_result(s, seq, 0);
        return;
    case CMD_FW_START_REQ:
        if (s->fw == FW_RUNNING) {
            break;
        }
        rom_result(s, seq, 0);
        if (s->dl_got != s->dl_len || !s->dl_regions) {
            qemu_log_mask(LOG_GUEST_ERROR, "mt7921: firmware started without a complete download\n");
            return;
        }
        s->fw = FW_STARTING;
        timer_mod(s->fw_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 20);
        return;
    default:
        break;
    }
    if (s->fw != FW_RUNNING) {
        qemu_log_mask(LOG_GUEST_ERROR, "mt7921: command 0x%02x/0x%02x before the firmware runs\n", cid, ext);
        return;
    }
    switch (cid) {
    case CMD_EXT_CID:
        switch (ext) {
        case EXT_EFUSE_ACCESS:
            cmd_efuse(s, seq, d, len);
            return;
        case EXT_WF_RF_PIN_CTRL: {
            /* the radio switch's pin: 0 set it up, 1 read it (1: the radio may be on) */
            uint8_t e[2] = { !s->rfkill, 0 };

            if (len >= 1 && d[0] == 1) {
                mcu_event(s, EVENT_EXT, ext, seq, 0, e, sizeof(e));
            }
            return;
        }
        case EXT_THERMAL_CTRL: {
            uint8_t t[8] = { 0 };

            stl_le_p(t + 4, 45);            /* degrees */
            mcu_event(s, EVENT_EXT, ext, seq, 0, t, sizeof(t));
            return;
        }
        default:
            DBG(s, "command ext 0x%02x, %zu bytes", ext, len);
            if (ext == EXT_MAC_INIT_CTRL && len >= 1) {
                s->mac_on = d[0];
            } else if (ext == EXT_SET_RX_PATH) {
                s->rx_path = true;
            }
            if (want_ack) {
                uint8_t z[8] = { 0 };

                mcu_event(s, EVENT_EXT, ext, seq, 0, z, sizeof(z));
            }
            return;
        }
    case CE_START_HW_SCAN:
        cmd_scan(s, d, len);
        return;
    case CE_SET_CHAN_DOMAIN:
        cmd_chan_domain(s, d, len);
        if (s->debug && len >= 12) {
            int i, n = d[8] + d[9] + d[10];

            for (i = 0; i < n && 12 + (i + 1) * 8 <= len; i++) {
                DBG(s, "  channel %u flags 0x%x", lduw_le_p(d + 12 + i * 8), ldl_le_p(d + 12 + i * 8 + 4));
            }
        }
        return;
    case CE_CANCEL_HW_SCAN:
        DBG(s, "scan cancelled");
        s->scanning = false;
        timer_del(s->scan_timer);
        return;
    case CE_GET_NIC_CAPAB:
        cmd_nic_capab(s, seq);
        return;
    case CE_SET_CLC: {
        /* a country record: answered (which channels it allows) only when the driver asks, as chip_cap says */
        uint8_t r[4 + 68] = { 0 };

        cmd_clc(s, d, len);
        if (len > 7 && (d[7] & 1)) {
            stw_le_p(r + 6, 68);
            r[8] = 0xff;
            mcu_event(s, EVENT_GENERIC, 0, seq, 0, r, sizeof(r));
        }
        return;
    }
    case CE_SET_RATE_TX_POWER:
        cmd_rate_power(s, d, len);
        return;
    case CE_SET_EDCA_PARMS:
        cmd_edca(s, d, len);
        return;
    case CE_REG_READ:                       /* and REG_WRITE, when it is a set */
        if (set_query == 1 && len >= 8) {
            chip_write(s, ldl_le_p(d), ldl_le_p(d + 4));
        } else if (set_query == 0) {
            uint8_t r[8] = { 0 };

            s->power_unread = false;
            if (len >= 4) {
                memcpy(r, d, 4);
                stl_le_p(r + 4, chip_read(s, ldl_le_p(d)));
            }
            mcu_event(s, EVENT_GENERIC, 0, seq, 0, r, sizeof(r));
        }
        return;
    case CE_GET_TXPWR:
        cmd_get_txpwr(s, seq);
        return;
    default:
        DBG(s, "command 0x%02x, %zu bytes", cid, len);
        return;
    }
}

static void mcu_uni(Mt7921State *s, uint16_t cid, uint8_t seq, uint8_t option, const uint8_t *d, size_t len)
{
    if (s->fw != FW_RUNNING) {
        qemu_log_mask(LOG_GUEST_ERROR, "mt7921: unified command 0x%02x before the firmware runs\n", cid);
        return;
    }
    switch (cid) {
    case UNI_DEV_INFO_UPDATE:
        cmd_dev_info(s, seq, d, len);
        return;
    case UNI_STA_REC_UPDATE:
        cmd_sta_rec(s, seq, d, len);
        return;
    case UNI_ROC:
        if (len >= 4 + 24 && lduw_le_p(d + 4) == 0) {       /* UNI_ROC_ACQUIRE */
            memcpy(s->roc_req, d + 4, sizeof(s->roc_req));
            timer_mod(s->roc_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 5);
        } else {
            timer_del(s->roc_timer);
            s->roc_chan = 0;
        }
        if (option & UNI_OPTION_ACK) {
            uni_result(s, cid, seq, 0);
        }
        return;
    case UNI_BSS_INFO_UPDATE:
        cmd_bss_info(s, d, len);
        if (option & UNI_OPTION_ACK) {
            uni_result(s, cid, seq, 0);
        }
        return;
    default:
        DBG(s, "unified command 0x%02x, %zu bytes", cid, len);
        if (option & UNI_OPTION_ACK) {
            uni_result(s, cid, seq, 0);
        }
        return;
    }
}

/* ---- the air: the access points at the other end ----------------------------------------------------------- */

/* an 802.11 frame (no FCS) from the air, as the chip hands it up: a 6-dword RXD, group 1 (the CCMP packet number)
 * when it was decrypted (the CCMP header and MIC already taken out), group 2 (timestamps), group 3 (the P-RXV: rate
 * and signal) */
static void mt_rx_frame(Mt7921State *s, const uint8_t *frame, size_t len, int channel, int rssi, bool decrypted,
                        uint64_t pn)
{
    uint8_t pad = s->rx_pad++ % 8 == 0 ? 1 : 0;     /* now and then 2 bytes between the groups and the frame */
    size_t h = 24 + (decrypted ? 16 : 0) + 8 + 8 + pad * 2;
    g_autofree uint8_t *p = g_malloc0(h + len);
    bool uc = !(frame[4] & 1);
    uint32_t wcid = 0x3ff, rcpi = 2 * rssi + 220, d1;
    uint8_t *q = p + 24;
    int i;

    if (uc) {
        for (i = 0; i < NUM_STA; i++) {
            if (s->sta[i].valid && !memcmp(s->sta[i].addr, frame + 10, 6)) {
                wcid = i;
            }
        }
    }
    d1 = wcid | RXD1_GROUP_2 | RXD1_GROUP_3;
    if (decrypted) {
        d1 |= RXD1_GROUP_1 | RXD1_SEC_MODE(SEC_MODE_CCMP);
    }
    stl_le_p(p, (h + len) | (uint32_t)PKT_TYPE_NORMAL << 27);
    stl_le_p(p + 4, d1);
    stl_le_p(p + 8, RXD2_HDR_OFFSET(pad));
    stl_le_p(p + 12, RXD3_CH_FREQ(channel) |
             RXD3_ADDR_TYPE(uc ? ADDR_TYPE_U2M : (frame[4] == 0xff ? ADDR_TYPE_BCAST : ADDR_TYPE_MCAST)));
    if (decrypted) {
        stq_le_p(q, pn);                    /* the packet number, least significant byte first */
        q += 16;
    }
    stl_le_p(q, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));     /* group 2: when it came */
    q += 8;
    stl_le_p(q, (channel > 14 ? PRXV0_TX_MODE(PHY_TYPE_OFDM) | PRXV0_TX_RATE(OFDM_6M_HW_RATE)
                              : PRXV0_TX_MODE(PHY_TYPE_CCK)));
    stl_le_p(q + 4, rcpi | rcpi << 8 | rcpi << 16 | rcpi << 24);
    q += 8 + pad * 2;
    memcpy(q, frame, len);
    rx_push(s, RXRING_DATA, p, h + len);
}

/* a frame from the access point the client is with */
static void ap_send(Mt7921State *s, uint8_t *frame, size_t len, bool decrypted, uint64_t pn)
{
    if (ap_is_off(s, s->bss)) {
        return;
    }
    if (radio_chan(s) && radio_chan(s) != s->bss->channel) {
        return;                             /* it went to another channel, the client did not */
    }
    mt_rx_frame(s, frame, len, s->bss->channel, s->bss->rssi, decrypted, pn);
    if (anx_ap_retry(frame)) {
        mt_rx_frame(s, frame, len, s->bss->channel, s->bss->rssi, decrypted, pn);   /* the same frame once more */
    }
}

/* every 102.4 ms; a run of them the host would miss (the access point switched off) is reported by the firmware */
static void ap_beacon(void *opaque)
{
    Mt7921State *s = opaque;
    uint8_t frame[ANX_AP_MGMT_MAX];
    size_t n;

    if (!s->bss) {
        return;
    }
    n = anx_ap_beacon(s->bss, frame);       /* it goes on whether the client hears it or not */
    if (ap_is_off(s, s->bss) || (radio_chan(s) && radio_chan(s) != s->bss->channel)) {
        if (++s->beacons_lost == 20 && s->associated) {
            uint8_t e[4] = { 0 };

            DBG(s, "beacons lost: telling the host");
            mcu_event(s, EVENT_BSS_BEACON_LOSS, 0, 0, 0, e, sizeof(e));
        }
    } else {
        s->beacons_lost = 0;
        ap_send(s, frame, ap_slots(s, s->bss, frame, n), false, 0);
    }
    timer_mod(s->beacon_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 102400);
}

static void ap_send_packet(Mt7921State *s, const uint8_t *eth, size_t len);

/* EAPOL from the access point: in clear until the keys are agreed, protected after (a group key handshake) */
static void ap_send_eapol(void *opaque, const uint8_t *eapol, size_t len)
{
    Mt7921State *s = opaque;
    g_autofree uint8_t *eth = g_malloc(14 + len);
    g_autofree uint8_t *frame = g_malloc(14 + len + ANX_AP_DATA_ROOM);

    memcpy(eth, s->link.sta, 6);
    memcpy(eth + 6, s->bss->bssid, 6);
    stw_be_p(eth + 12, ETH_TYPE_EAPOL);
    memcpy(eth + 14, eapol, len);
    if (anx_ap_port_open(&s->link)) {
        ap_send_packet(s, eth, 14 + len);
        return;
    }
    DBG(s, "ap: eapol %zu bytes to the client", len);
    ap_send(s, frame, anx_ap_data_frame(&s->link, eth, 14 + len, false, false, frame), false, 0);
}

/* a network packet from the access point to the client. On a protected network the chip decrypts it with the key the
 * driver installed; without it, or with another one, the frame never reaches the host */
static void ap_send_packet(Mt7921State *s, const uint8_t *eth, size_t len)
{
    g_autofree uint8_t *frame = g_malloc(len + ANX_AP_DATA_ROOM);
    bool protect = s->bss->password != NULL, group = eth[0] & 1;
    uint64_t pn = 0;
    size_t n;

    if (!s->associated || !anx_ap_port_open(&s->link)) {
        return;
    }
    n = anx_ap_data_frame(&s->link, eth, len, protect, true, frame);
    if (!n) {
        return;
    }
    if (protect) {
        size_t hl = anx_ap_header_len(frame);
        const uint8_t *ch = frame + hl;
        MtKey *k;
        int i;

        pn = ch[0] | ch[1] << 8 | (uint64_t)ch[4] << 16 | (uint64_t)ch[5] << 24 | (uint64_t)ch[6] << 32 |
             (uint64_t)ch[7] << 40;
        if (group) {
            k = key_find(s, true, 0, ch[3] >> 6);
        } else {
            for (i = 0; i < NUM_STA; i++) {
                if (s->sta[i].valid && !memcmp(s->sta[i].addr, s->bss->bssid, 6)) {
                    break;
                }
            }
            k = i < NUM_STA ? key_find(s, false, i, 0) : NULL;
        }
        if (!k || memcmp(k->key, group ? s->link.gtk : anx_ap_tk(&s->link), 16)) {
            DBG(s, "rx: %s frame dropped, %s", group ? "group" : "unicast", k ? "MIC failure" : "no key");
            return;
        }
        /* take out the CCMP header and the MIC, as the chip does */
        memmove(frame + hl, frame + hl + 8, n - hl - 8 - 8);
        n -= 16;
    }
    DBG(s, "ap: %zu-byte %s packet to the client, type 0x%04x%s", len, group ? "group" : "unicast",
        lduw_be_p(eth + 12), protect ? ", decrypted" : "");
    ap_send(s, frame, n, protect, pn);
}

/* no answer to the repeats of a key agreement message: the access point lets the client go */
static void ap_gone(void *opaque, uint16_t reason)
{
    Mt7921State *s = opaque;
    uint8_t out[ANX_AP_MGMT_MAX];

    if (s->bss) {
        ap_send(s, out, anx_ap_deauth(s->bss, s->link.sta, reason, out), false, 0);
    }
}

static void ap_link_start(void *opaque)
{
    Mt7921State *s = opaque;
    uint8_t sta[6];

    if (s->associated) {
        memcpy(sta, s->link.sta, 6);
        anx_ap_link_start(&s->link, s->bss, sta, ap_send_eapol, s);
        s->link.gone = ap_gone;
    }
}

static void ap_rx_mgmt(Mt7921State *s, const uint8_t *f, size_t len)
{
    const AnxAP *ap = anx_ap_by_bssid(f + 4);
    const uint8_t *sta = f + 10;
    uint8_t out[ANX_AP_MGMT_MAX];
    uint16_t alg;
    size_t n;
    int i;

    switch (f[0] & 0xfc) {
    case 0x40:                              /* probe request */
        for (i = 0; i < ANX_AP_COUNT; i++) {
            const AnxAP *a = anx_ap(i);
            const uint8_t *ie = f + 24;

            if ((ap && ap != a) || ap_is_off(s, a)) {
                continue;
            }
            if (a->hidden && (len < 26 || ie[0] != 0 || !ie[1])) {
                continue;
            }
            if (len >= 26 && ie[0] == 0 && ie[1] && (ie[1] != strlen(a->ssid) || memcmp(ie + 2, a->ssid, ie[1]))) {
                continue;
            }
            n = anx_ap_probe_response(a, sta, out);
            mt_rx_frame(s, out, ap_slots(s, a, out, n), a->channel, a->rssi, false, 0);
        }
        break;
    case 0xb0:                              /* authentication: open system */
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
        DBG(s, "ap %s: authentication (algorithm %u) from %02x:%02x:%02x:%02x:%02x:%02x", ap->ssid, alg, sta[0],
            sta[1], sta[2], sta[3], sta[4], sta[5]);
        n = anx_ap_auth_response(ap, sta, alg, alg == 0 ? 0 : 13, out);
        ap_send(s, out, n, false, 0);
        break;
    case 0x00:                              /* (re)association request */
    case 0x20:
        if (!ap || ap != s->bss) {
            break;
        }
        alg = anx_ap_assoc_request(ap, f, len);
        DBG(s, "ap %s: association, status %u", ap->ssid, alg);
        n = anx_ap_assoc_response(ap, sta, (f[0] & 0xfc) == 0x20, alg, out);
        s->associated = alg == 0;
        ap_send(s, out, n, false, 0);
        if (alg) {
            break;
        }
        timer_mod(s->link_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + s->eapol_delay);
        break;
    case 0xa0:
    case 0xc0:
        if (ap && ap == s->bss) {
            DBG(s, "ap %s: the client left (reason %u)", ap->ssid, len >= 26 ? lduw_le_p(f + 24) : 0);
            ap_leave(s);
        }
        break;
    }
}

/* an Ethernet packet the client sent through the access point */
static void ap_rx_packet(Mt7921State *s, const uint8_t *eth, size_t n, bool protected, uint16_t wcid)
{
    if (!s->associated || s->link.state < 0 || n < 14) {
        return;
    }
    if (protected) {
        MtKey *k = key_find(s, false, wcid, 0);

        if (!k || memcmp(k->key, anx_ap_tk(&s->link), 16) || (s->link.state < 2 && !s->link.rekey)) {
            DBG(s, "ap: protected frame it cannot decrypt (the client's key is not the agreed one)");
            return;
        }
    }
    if (lduw_be_p(eth + 12) == ETH_TYPE_EAPOL) {
        int r = anx_ap_eapol(&s->link, eth + 14, n - 14);

        DBG(s, "ap: eapol %zu bytes from the client: %s", n - 14,
            r == 3 ? "new pairwise key in use" : r == 2 ? "new group key in use" : r > 0 ? "keys agreed" :
            r < 0 ? "refused" : "go on");
        return;
    }
    if (!anx_ap_port_open(&s->link) || (s->bss->password && !protected)) {
        return;
    }
    DBG(s, "ap: %zu-byte packet from the client, type 0x%04x%s", n, lduw_be_p(eth + 12),
        protected ? ", encrypted by the chip" : "");
    if (anx_ap_echoes(eth)) {
        ap_send_packet(s, eth, n);          /* for everyone in the network, the sender included */
    }
    qemu_send_packet(qemu_get_queue(s->nic), eth, n);
}

static void ap_rx_data(Mt7921State *s, const uint8_t *f, size_t len, bool protected, uint16_t wcid)
{
    size_t h = 24 + ((f[0] & 0x80) ? 2 : 0);
    g_autofree uint8_t *eth = NULL;

    if (!s->associated || (f[0] & 0x40) || len < h + 8 || (f[1] & 3) != 1 || memcmp(f + 4, s->bss->bssid, 6)) {
        return;
    }
    if (f[h] != 0xaa || f[h + 1] != 0xaa || f[h + 2] != 0x03) {
        return;
    }
    eth = g_malloc(len);
    memcpy(eth, f + 16, 6);
    memcpy(eth + 6, f + 10, 6);
    memcpy(eth + 12, f + h + 6, len - h - 6);
    ap_rx_packet(s, eth, len - h - 8 + 14, protected, wcid);
}

/* ---- TX rings: host to device ------------------------------------------------------------------------------ */

typedef struct TxFree {
    uint16_t token, wcid;
    uint8_t status;                 /* 0 sent, else dropped */
} TxFree;

/* the radio's channel now: a granted stay (ROC), else our joined BSS's */
static int radio_chan(Mt7921State *s)
{
    if (s->roc_chan && qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) > s->roc_until) {
        s->roc_chan = 0;
    }
    return s->roc_chan ? s->roc_chan : s->bss_joined ? s->bss_chan : 0;
}

/* whether the hardware would put this frame on the air at all; the reason when not */
static const char *tx_refused(Mt7921State *s, const uint8_t *ra, uint32_t txd2, uint32_t txd6)
{
    const AnxAP *ap = anx_ap_by_bssid(ra);
    int ch = radio_chan(s);

    if (!ch) {
        return "the radio is on no channel (no remain-on-channel granted, no joined BSS)";
    }
    if (!s->mac_on || !s->rx_path) {
        return "the MAC was not enabled (MAC_INIT_CTRL), or its paths not chosen (SET_RX_PATH)";
    }
    if (ap && ap->channel != ch) {
        return "the radio is on another channel than the access point";
    }
    if (!s->dom_valid[ch]) {
        return "the channel is not in the channel domain";
    }
    if (!s->power_ok[ch]) {
        return "no valid power limit for the channel";
    }
    if (!s->clc_seen) {
        return "no country record (SET_CLC) given";
    }
    if (txd2 & (1u << 31)) {
        /* a fixed rate must be one the band has: CCK only on 2.4 GHz, OFDM's hardware numbers 8..15 */
        uint32_t rate = (txd6 >> 16) & 0x3fff, mode = (rate >> 6) & 0xf, idx = rate & 0x3f;

        if ((mode == 0 && (ch > 14 || idx > 3)) || (mode == 1 && (idx < 8 || idx > 15)) || mode > 1) {
            return "the fixed rate is not one of the band's legacy rates";
        }
    }
    return NULL;
}

/* the token in the TXP is the chip's to give back; one frame each */
static bool token_take(Mt7921State *s, uint16_t t)
{
    if (s->tokens[t / 8] & (1u << (t % 8))) {
        return false;
    }
    s->tokens[t / 8] |= 1u << (t % 8);
    return true;
}

/* a frame from the data ring: TXD, TXP (the tokens and where the frame is), and the frame itself */
static void tx_data(Mt7921State *s, const uint8_t *d, size_t len, GArray *freed)
{
    PCIDevice *pd = PCI_DEVICE(s);
    uint32_t txd0, txd1, txd2, txd3, txd5, txd6, txd7;
    uint8_t frame[4096];
    size_t n = 0;
    uint16_t wcid, token;
    bool acked = false, protected, ok = true;
    const char *why = NULL;
    int i, fmt;

    if (len != TXD_SIZE + 32) {
        BAD(s, "tx: the descriptor's first buffer is %zu bytes, not TXD and TXP (64)", len);
        return;
    }
    txd0 = ldl_le_p(d);
    txd1 = ldl_le_p(d + 4);
    txd2 = ldl_le_p(d + 8);
    txd3 = ldl_le_p(d + 12);
    txd5 = ldl_le_p(d + 20);
    txd6 = ldl_le_p(d + 24);
    txd7 = ldl_le_p(d + 28);
    wcid = TXD1_WLAN_IDX(txd1);
    protected = txd3 & TXD3_PROTECT_FRAME;
    fmt = TXD1_HDR_FORMAT(txd1);
    token = lduw_le_p(d + TXD_SIZE);
    if (!(token & 0x8000) || lduw_le_p(d + TXD_SIZE + 2) || lduw_le_p(d + TXD_SIZE + 4) || lduw_le_p(d + TXD_SIZE + 6)) {
        BAD(s, "tx: TXP tokens %04x %04x %04x %04x: one valid token first, the rest empty", token,
            lduw_le_p(d + TXD_SIZE + 2), lduw_le_p(d + TXD_SIZE + 4), lduw_le_p(d + TXD_SIZE + 6));
        return;                             /* no token to give back: the frame is lost to the host for ever */
    }
    token &= 0x7fff;
    if (!token_take(s, token)) {
        BAD(s, "tx: token %u used again before the chip gave it back", token);
        return;
    }
    for (i = 0; i < 4; i++) {
        const uint8_t *e = d + TXD_SIZE + TXP_BUF0 + (i / 2) * 12;
        uint32_t a = ldl_le_p(e + ((i & 1) ? 8 : 0));
        uint16_t l = lduw_le_p(e + ((i & 1) ? 6 : 4));
        size_t take = MIN(l & TXP_LEN_MASK, sizeof(frame) - n);

        if (!take || !a) {
            BAD(s, "tx: TXP buffer %d: address 0x%08x, %u bytes", i, a, l & TXP_LEN_MASK);
            ok = false;
            break;
        }
        pci_dma_read(pd, a, frame + n, take);
        n += take;
        if (l & TXP_LEN_LAST) {
            break;
        }
        if (i == 3) {
            BAD(s, "tx: TXP without a last buffer");
            ok = false;
        }
    }
    /* the TXD, as the MAC reads it (mt76_connac2_mac_write_txwi) */
    if (ok && ((txd0 & 0xffff) != TXD_SIZE + n || ((txd0 >> 23) & 3) != 0 || !(txd1 & (1u << 31)) ||
               ((txd1 >> 24) & 0x3f) != 0 || ((txd3 >> 11) & 0x1f) == 0 || fmt == HDR_FORMAT_CMD || fmt == 3)) {
        BAD(s, "tx: TXD0 0x%08x TXD1 0x%08x TXD3 0x%08x for a %zu-byte frame (bytes, cut-through, long format, own "
            "MAC 0, retries, header format)", txd0, txd1, txd3, n);
        ok = false;
    }
    if (ok && (wcid >= NUM_STA || !s->sta[wcid].wtbl)) {
        BAD(s, "tx: WLAN index %u has no WTBL entry", wcid);
        ok = false;
    }
    if (ok && fmt == HDR_FORMAT_802_11) {
        uint32_t hl = (frame[0] & 0x0c) == 0x08 && (frame[0] & 0x80) ? 26 : 24, type = (frame[0] >> 2) & 3,
                 sub = frame[0] >> 4, q = txd0 >> 25;

        if (!!(frame[1] & 0x40) != protected) {
            BAD_ONCE(s, 6, "tx: the header says %sprotected, TXD3 the opposite", protected ? "not " : "");
        }
        if (n < 24 || ((txd1 >> 11) & 0x1f) * 2 != hl || (txd2 & 0x3f) != (type << 4 | sub) ||
            ((txd7 >> 16) & 0x3f) != (type << 4 | sub) || !!(txd2 & (1u << 10)) != (frame[4] & 1)) {
            BAD(s, "tx: TXD1 0x%08x TXD2 0x%08x TXD7 0x%08x do not describe the frame (type %u/%u, header %u)", txd1,
                txd2, txd7, type, sub, hl);
            ok = false;
        } else if (type == 0 && (q != 0x10 || !(txd2 & (1u << 31)))) {
            BAD(s, "tx: a management frame on queue 0x%02x%s", q, txd2 & (1u << 31) ? "" : " without a fixed rate");
            ok = false;
        } else if (type == 2 && q >= 0x10) {
            BAD(s, "tx: a data frame on queue 0x%02x (management)", q);
            ok = false;
        } else if (memcmp(frame + 10, s->own_mac, 6)) {
            BAD(s, "tx: transmitter %02x:%02x:%02x:%02x:%02x:%02x is not the interface's address", frame[10],
                frame[11], frame[12], frame[13], frame[14], frame[15]);
            ok = false;
        } else if (!(frame[4] & 1) && memcmp(frame + 4, s->sta[wcid].peer, 6)) {
            BAD(s, "tx: receiver is not WLAN index %u's peer", wcid);
            ok = false;
        }
    } else if (ok && (n < 14 || ((txd2 >> 4) & 3) != 2 || ((txd7 >> 20) & 3) != 2 || (txd0 >> 25) >= 0x10)) {
        BAD(s, "tx: 802.3 frame: TXD0 0x%08x TXD2 0x%08x TXD7 0x%08x", txd0, txd2, txd7);
        ok = false;
    }
    if (ok) {
        uint32_t icr = s->regs[0x210a4 / 4], sifs = (icr >> 16) & 0x7f, slot = (icr >> 24) & 0x7f;
        int ch = radio_chan(s);

        why = tx_refused(s, fmt == HDR_FORMAT_802_11 ? frame + 4 : s->sta[wcid].peer, txd2, txd6);
        /* a fixed-rate frame names its antennas itself: spatial extension 24 is both of this two-path card's, 0 the
         * first alone (it goes out, from one); bit 10 of TXD6 would take the index from the WTBL instead */
        if ((txd2 & (1u << 31)) && (((txd7 >> 11) & 0x1f) != 24 || (txd6 & (1u << 10)))) {
            BAD_ONCE(s, 1, "tx: fixed-rate frame with spatial extension index %u%s: one antenna of two",
                     (txd7 >> 11) & 0x1f, txd6 & (1u << 10) ? " taken from the WTBL" : "");
        }
        if (s->rfkill && now_ms() - s->rfkill_since > 10000) {
            BAD_ONCE(s, 7, "tx: the radio switch has been off for %d s", (int)((now_ms() - s->rfkill_since) / 1000));
        }
        if (s->csa_from && s->bss && s->bss->channel == s->csa_from && ch == s->csa_from &&
            now_ms() - s->csa_since > 400) {
            BAD_ONCE(s, 8, "tx: on channel %d, %d ms after the access point said to stop sending there", ch,
                     (int)(now_ms() - s->csa_since));
        }
        if (slot == 9 && s->long_slot && now_ms() - s->slot_since > 1000 && ch <= 14 && s->associated) {
            BAD_ONCE(s, 9, "tx: short slots, %d ms after the access point went to long ones",
                     (int)(now_ms() - s->slot_since));
        }
        if (why) {
            BAD(s, "tx: not sent on channel %d: %s", ch, why);
            ok = false;
        } else if ((sifs != 10 && sifs != 16) || (slot != 9 && slot != 20)) {
            /* never programmed (Linux 7.3.8 itself leaves 16 us on 2.4 GHz: its timing follows the phy's channel,
             * which channel contexts do not move) */
            BAD_ONCE(s, 0, "tx: MAC timing SIFS %u us, slot %u us on channel %d (mt792x_mac_set_timeing)", sifs, slot,
                     ch);
        }
    }
    if (ok) {
        trace_hex(s, "txd", d, len);
        trace_hex(s, "frame", frame, MIN(n, 64));
    }
    if (ok && fmt == HDR_FORMAT_802_3) {
        const AnxAP *ap = s->bss;

        acked = (frame[0] & 1) || (ap && !ap_is_off(s, ap));
        ap_rx_packet(s, frame, n, protected, wcid);
    } else if (ok) {
        const AnxAP *ap = anx_ap_by_bssid(frame + 4);

        acked = (frame[4] & 1) || (ap && !ap_is_off(s, ap));
        if (!ap || !ap_is_off(s, ap)) {
            if ((frame[0] & 0x0c) == 0x00) {
                ap_rx_mgmt(s, frame, n);
            } else if ((frame[0] & 0x0c) == 0x08) {
                ap_rx_data(s, frame, n, protected, wcid);
            }
        }
    }
    {
        TxFree f = { token, wcid, ok ? 0 : 1 };

        g_array_append_val(freed, f);
    }
    if ((txd5 & TXD5_TX_STATUS_HOST) && TXD5_PID(txd5) >= PACKET_ID_FIRST) {
        uint8_t t[8 + 32] = { 0 };

        stl_le_p(t, sizeof(t) | (uint32_t)PKT_TYPE_TXS << 27);
        stl_le_p(t + 8, TXS0_TXS_FORMAT_MPDU << 23 | TXS0_TX_STATUS_HOST | (acked ? 0 : TXS0_ACK_TIMEOUT));
        stl_le_p(t + 8 + 8, (uint32_t)wcid << 16);
        stl_le_p(t + 8 + 12, (uint32_t)TXD5_PID(txd5) << 24);
        rx_push(s, RXRING_DATA, t, sizeof(t));
    }
}

/* the tokens of frames that have gone out: the host may free them */
static void tx_free_notify(Mt7921State *s, GArray *freed)
{
    guint i = 0;

    for (guint k = 0; s->tx_lose && k < freed->len;) {
        TxFree *f = &g_array_index(freed, TxFree, k);

        if (++s->tx_reports % s->tx_lose == 0) {
            DBG(s, "token %u: done, but not reported (tx-lose)", f->token);
            s->tokens[f->token / 8] &= ~(1u << (f->token % 8));
            g_array_remove_index(freed, k);
        } else {
            k++;
        }
    }
    while (i < freed->len) {
        uint8_t p[8 + 4 * 128] = { 0 };
        uint32_t n = 0, words = 0;
        uint16_t wcid = 0xffff;

        while (i < freed->len && words < 126) {
            TxFree *f = &g_array_index(freed, TxFree, i);

            if (f->wcid != wcid) {
                wcid = f->wcid;
                stl_le_p(p + 8 + words++ * 4, TXFREE_PAIR | TXFREE_WLAN_ID(wcid));
            }
            stl_le_p(p + 8 + words++ * 4, TXFREE_MSDU_ID(f->token) | TXFREE_COUNT(1) | (uint32_t)f->status << 13);
            s->tokens[f->token / 8] &= ~(1u << (f->token % 8));
            n++;
            i++;
        }
        stl_le_p(p, (8 + words * 4) | n << 16 | (uint32_t)PKT_TYPE_TXRX_NOTIFY << 27);
        rx_push(s, RXRING_DATA, p, 8 + words * 4);
    }
}

static void tx_mcu(Mt7921State *s, const uint8_t *d, size_t len)
{
    uint16_t pq;

    if (len < MCU_HDR + 16) {
        return;
    }
    pq = lduw_le_p(d + MCU_HDR + 2);
    trace_hex(s, "mcu", d, len);
    {
        uint32_t t0 = ldl_le_p(d), t1 = ldl_le_p(d + 4);

        if ((t0 & 0xffff) != len || ((t0 >> 23) & 3) != 2 || (t0 >> 25) != 0x20 || !(t1 & (1u << 31)) ||
            ((t1 >> 16) & 3) != HDR_FORMAT_CMD || lduw_le_p(d + MCU_HDR) != len - 32 || d[MCU_HDR + 5] != 0xa0 ||
            !d[MCU_HDR + 7] || d[MCU_HDR + 7] > 15) {
            BAD(s, "command header: TXD0 0x%08x TXD1 0x%08x, length %u for %zu bytes, type 0x%02x, sequence %u", t0, t1,
                lduw_le_p(d + MCU_HDR), len, d[MCU_HDR + 5], d[MCU_HDR + 7]);
            return;
        }
    }
    if (pq == MCU_PQ_ID_LEGACY) {
        size_t h = MIN(len, 64);

        mcu_legacy(s, d[MCU_HDR + 4], d[MCU_HDR + 9], d[MCU_HDR + 7], d[MCU_HDR + 6], d[MCU_HDR + 11], d + h, len - h);
    } else {
        mcu_uni(s, pq, d[MCU_HDR + 7], d[MCU_HDR + 11], d + MCU_HDR + 16, len - MCU_HDR - 16);
    }
}

static void tx_ring(Mt7921State *s, int n, GArray *freed)
{
    PCIDevice *pd = PCI_DEVICE(s);
    MtRing *r = &s->tx[n];
    bool any = false;
    int budget = 256;

    while (r->dma != r->cpu && r->size && budget--) {
        g_autoptr(GByteArray) buf = g_byte_array_new();
        bool last = false;
        int segs = 0;

        while (!last && r->dma != r->cpu && segs++ < 32) {
            uint32_t desc[4], ctrl, l0, l1;
            guint at;

            pci_dma_read(pd, r->base + r->dma * 16, desc, 16);
            ctrl = le32_to_cpu(desc[1]);
            l0 = DESC_SD_LEN0(ctrl);
            l1 = DESC_SD_LEN1(ctrl);
            if (ctrl & DESC_DMA_DONE) {
                BAD(s, "tx ring %d: descriptor %u handed over with DMA_DONE still set (an old one?)", n, r->dma);
            }
            if (!l0 || (!(ctrl & DESC_LAST_SEC0) && !l1)) {
                BAD(s, "tx ring %d: descriptor %u: lengths %u and %u", n, r->dma, l0, l1);
            }
            at = buf->len;
            if (l0) {
                g_byte_array_set_size(buf, at + l0);
                pci_dma_read(pd, le32_to_cpu(desc[0]), buf->data + at, l0);
            }
            last = ctrl & DESC_LAST_SEC0;
            if (!last && l1) {
                at = buf->len;
                g_byte_array_set_size(buf, at + l1);
                pci_dma_read(pd, le32_to_cpu(desc[2]), buf->data + at, l1);
                last = ctrl & DESC_LAST_SEC1;
            }
            ctrl |= DESC_DMA_DONE;
            desc[1] = cpu_to_le32(ctrl);
            pci_dma_write(pd, r->base + r->dma * 16 + 4, &desc[1], 4);
            r->dma = (r->dma + 1) % r->size;
            any = true;
        }
        switch (n) {
        case TXRING_FWDL:
            fw_download(s, buf->data, buf->len);
            break;
        case TXRING_MCU:
            tx_mcu(s, buf->data, buf->len);
            break;
        default:
            if (s->fw == FW_RUNNING) {
                tx_data(s, buf->data, buf->len, freed);
            }
            break;
        }
    }
    if (any) {
        mt_raise(s, tx_done_bit(n));
    }
    if (r->dma != r->cpu && r->size) {
        qemu_bh_schedule(s->bh);
    }
}

static void mt_bh(void *opaque)
{
    Mt7921State *s = opaque;
    g_autoptr(GArray) freed = g_array_new(false, false, sizeof(TxFree));
    int n;

    if (!(s->regs[WFDMA_GLO_CFG / 4] & GLO_CFG_TX_DMA_EN)) {
        return;
    }
    tx_ring(s, TXRING_FWDL, freed);
    tx_ring(s, TXRING_MCU, freed);
    if (!s->tx_hold) {
        for (n = 0; n < 15; n++) {
            if (s->tx[n].size) {
                tx_ring(s, n, freed);
            }
        }
    }
    tx_free_notify(s, freed);
    for (n = 0; n < NUM_RX_RINGS; n++) {
        rx_flush_ring(s, n);
    }
}

/* ---- BAR0 -------------------------------------------------------------------------------------------------- */

static MtRing *ring_at(Mt7921State *s, hwaddr a, int *field, bool *tx)
{
    *field = (a & 15) / 4;
    if (a >= WFDMA_TX_RINGS && a < WFDMA_TX_RINGS + NUM_TX_RINGS * 16) {
        *tx = true;
        return &s->tx[(a - WFDMA_TX_RINGS) / 16];
    }
    if (a >= WFDMA_RX_RINGS && a < WFDMA_RX_RINGS + NUM_RX_RINGS * 16) {
        *tx = false;
        return &s->rx[(a - WFDMA_RX_RINGS) / 16];
    }
    return NULL;
}

static uint64_t mt_read(void *opaque, hwaddr a, unsigned size)
{
    Mt7921State *s = opaque;
    MtRing *r;
    int f;
    bool tx;

    if ((r = ring_at(s, a, &f, &tx))) {
        return f == 0 ? r->base : f == 1 ? r->size : f == 2 ? r->cpu : r->dma;
    }
    if (a >= L1_WINDOW && a < L1_WINDOW + L1_WINDOW_SIZE) {
        return chip_read(s, (s->regs[HIF_REMAP_L1 / 4] & 0xffff) << 16 | (a & 0xffff));
    }
    switch (a) {
    case WFDMA_HOST_INT_STA:
        return s->int_sta;
    case WFDMA_GLO_CFG:
        return s->regs[a / 4] & ~(GLO_CFG_TX_DMA_BUSY | GLO_CFG_RX_DMA_BUSY);
    case CONN_ON_LPCTL:
        return s->fw_own ? LPCTL_OWN_SYNC : 0;
    case CONN_ON_MISC:
        return s->fw == FW_RUNNING ? MISC_FW_N9_RDY : MISC_FW_PWR_ON;
    default:
        return s->regs[a / 4];
    }
}

static void mt_write(void *opaque, hwaddr a, uint64_t val, unsigned size)
{
    Mt7921State *s = opaque;
    uint32_t v = val;
    MtRing *r;
    int f, i;
    bool tx;

    if ((r = ring_at(s, a, &f, &tx))) {
        switch (f) {
        case 0:
            r->base = v;
            break;
        case 1:
            r->size = v & 0xfff;
            break;
        case 2:
            if (r->size && v >= r->size) {
                BAD(s, "%s ring %d: index %u beyond its %u descriptors", tx ? "tx" : "rx", (int)(r - (tx ? s->tx : s->rx)),
                    v, r->size);
            }
            r->cpu = v & 0xfff;
            if (tx && v && s->fw_own) {
                BAD(s, "tx ring %d started while the chip is its firmware's (LPCTL)", (int)(r - s->tx));
            }
            if (tx) {
                qemu_bh_schedule(s->bh);
            } else {
                rx_flush_ring(s, (a - WFDMA_RX_RINGS) / 16);
            }
            break;
        case 3:
            r->dma = v & 0xfff;
            break;
        }
        return;
    }
    if (a >= L1_WINDOW && a < L1_WINDOW + L1_WINDOW_SIZE) {
        chip_write(s, (s->regs[HIF_REMAP_L1 / 4] & 0xffff) << 16 | (a & 0xffff), v);
        return;
    }
    if (s->trace && a != WFDMA_HOST_INT_STA && a != WFDMA_HOST_INT_ENA && a != HIF_REMAP_L1 && s->regs[a / 4] != v) {
        qemu_log("mt7921: reg 0x%05x = 0x%08x (was 0x%08x)\n", (unsigned)a, v, s->regs[a / 4]);
    }
    switch (a) {
    case WFDMA_HOST_INT_STA:
        s->int_sta &= ~v;
        mt_irq_update(s);
        return;
    case WFDMA_HOST_INT_ENA:
    case PCIE_MAC_INT_ENABLE:
        s->regs[a / 4] = v;
        /* an enable with a cause already pending has to interrupt again */
        s->irq_level = false;
        mt_irq_update(s);
        return;
    case WFDMA_MCU_CMD:
        s->regs[a / 4] &= ~v;
        return;
    case WFDMA_RST_DTX_PTR:
        for (i = 0; i < NUM_TX_RINGS; i++) {
            if (v & (1u << i)) {
                s->tx[i].dma = s->tx[i].cpu = 0;
            }
        }
        return;
    case WFDMA_RST_DRX_PTR:
        for (i = 0; i < NUM_RX_RINGS; i++) {
            if (v & (1u << i)) {
                s->rx[i].dma = 0;
            }
        }
        return;
    case WFDMA_GLO_CFG: {
        uint32_t old = s->regs[a / 4];

        s->regs[a / 4] = v;
        if ((v & ~old) & (GLO_CFG_TX_DMA_EN | GLO_CFG_RX_DMA_EN)) {
            if ((v & (GLO_CFG_TX_WB_DDONE | GLO_CFG_RX_WB_DDONE)) != (GLO_CFG_TX_WB_DDONE | GLO_CFG_RX_WB_DDONE)) {
                BAD(s, "DMA started with GLO_CFG 0x%08x: finished descriptors are not written back", v);
            }
            qemu_bh_schedule(s->bh);
        }
        return;
    }
    case CONN_ON_LPCTL:
        if (v & LPCTL_HOST_SET_OWN) {
            s->fw_own = true;
        }
        if (v & LPCTL_HOST_CLR_OWN) {
            s->fw_own = false;
        }
        return;
    default:
        s->regs[a / 4] = v;
        return;
    }
}

static const MemoryRegionOps mt_ops = {
    .read = mt_read,
    .write = mt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

/* ---- the network behind the access points ------------------------------------------------------------------ */

static ssize_t mt_net_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    Mt7921State *s = qemu_get_nic_opaque(nc);

    if (s->fw != FW_RUNNING || !s->bss || size < 14 || (!(buf[0] & 1) && memcmp(buf, s->link.sta, 6))) {
        return size;
    }
    if (g_queue_get_length(&s->rxq[RXRING_DATA]) >= RXQ_LIMIT) {
        s->rx_blocked = true;               /* ask for it again once the host has given buffers back */
        return 0;
    }
    ap_send_packet(s, buf, size);
    return size;
}

static NetClientInfo mt_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .receive = mt_net_receive,
};

/* ---- device ------------------------------------------------------------------------------------------------ */

static void mt_reset_hold(Object *obj, ResetType type)
{
    Mt7921State *s = MT7921(obj);

    fw_stop(s, "device reset");
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->tx, 0, sizeof(s->tx));
    memset(s->rx, 0, sizeof(s->rx));
    g_hash_table_remove_all(s->chip);
    g_hash_table_insert(s->chip, GUINT_TO_POINTER(CHIP_WFSYS_SW_RST_B), GUINT_TO_POINTER(WFSYS_SW_RST_B));
    s->int_sta = 0;
    s->irq_level = false;
    s->fw_own = true;                       /* out of reset the chip sleeps until the host takes it */
    s->rx_blocked = false;
    memset(s->own_mac, 0, 6);
}

static void mt_realize(PCIDevice *pd, Error **errp)
{
    Mt7921State *s = MT7921(pd);

    pci_set_word(pd->config + PCI_DEVICE_ID, s->device_id);
    pci_set_word(pd->config + PCI_SUBSYSTEM_ID, s->device_id);
    pd->config[PCI_INTERRUPT_PIN] = 1;
    memory_region_init_io(&s->bar0, OBJECT(s), &mt_ops, s, "mt7921-bar0", BAR0_SIZE);
    memory_region_init_ram(&s->bar2, OBJECT(s), "mt7921-bar2", 16 * KiB, errp);
    memory_region_init_ram(&s->bar4, OBJECT(s), "mt7921-bar4", 4 * KiB, errp);
    if (*errp) {
        return;
    }
    pci_register_bar(pd, 0, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64 |
                     PCI_BASE_ADDRESS_MEM_PREFETCH, &s->bar0);
    pci_register_bar(pd, 2, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64 |
                     PCI_BASE_ADDRESS_MEM_PREFETCH, &s->bar2);
    pci_register_bar(pd, 4, PCI_BASE_ADDRESS_SPACE_MEMORY | PCI_BASE_ADDRESS_MEM_TYPE_64 |
                     PCI_BASE_ADDRESS_MEM_PREFETCH, &s->bar4);
    if (pcie_endpoint_cap_init(pd, 0x80) < 0) {
        error_setg(errp, "mt7921: PCIe capability");
        return;
    }
    /* MSI with 32 vectors, as the card offers (Linux takes one) */
    if (pci_pm_init(pd, 0xf8, errp) < 0 || msi_init(pd, 0xe0, 32, true, true, errp) < 0) {
        return;
    }
    anx_ap_options(&s->ap_opts);
    s->chip = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->fw_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, fw_started, s);
    s->scan_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, scan_done, s);
    s->roc_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, roc_granted, s);
    s->beacon_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, ap_beacon, s);
    s->link_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, ap_link_start, s);
    s->bh = qemu_bh_new_guarded(mt_bh, s, &DEVICE(pd)->mem_reentrancy_guard);
    for (int i = 0; i < NUM_RX_RINGS; i++) {
        g_queue_init(&s->rxq[i]);
    }
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    s->nic = qemu_new_nic(&mt_net_info, &s->conf, object_get_typename(OBJECT(s)), DEVICE(pd)->id,
                          &DEVICE(pd)->mem_reentrancy_guard, s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static void mt_exit(PCIDevice *pd)
{
    Mt7921State *s = MT7921(pd);

    fw_stop(s, "device removed");
    anx_ap_link_stop(&s->link);
    timer_free(s->fw_timer);
    timer_free(s->scan_timer);
    timer_free(s->roc_timer);
    timer_free(s->beacon_timer);
    timer_free(s->link_timer);
    qemu_bh_delete(s->bh);
    msi_uninit(pd);
    qemu_del_nic(s->nic);
    g_hash_table_destroy(s->chip);
}

static const Property mt_props[] = {
    DEFINE_NIC_PROPERTIES(Mt7921State, conf),
    /* 7961 MT7921 (also 0608, the RZ608); 0616 MT7922 (RZ616, also 7922) */
    DEFINE_PROP_UINT32("device-id", Mt7921State, device_id, 0x7961),
    DEFINE_PROP_BOOL("debug", Mt7921State, debug, false),
    DEFINE_PROP_BOOL("trace", Mt7921State, trace, false),
    DEFINE_PROP_UINT32("eapol-delay", Mt7921State, eapol_delay, 20),
    DEFINE_PROP_BOOL("roam-ap", Mt7921State, roam_ap, false),
    DEFINE_PROP_BOOL("ap5", Mt7921State, ap5, false),
    DEFINE_PROP_BOOL("hidden-ap", Mt7921State, hidden_ap, false),
    ANX_AP_PROPS(Mt7921State, ap_opts),
};

/* test aids: write-only switches */
static bool mt_get_false(Object *obj, Error **errp)
{
    return false;
}

static void mt_set_fw_crash(Object *obj, bool value, Error **errp)
{
    Mt7921State *s = MT7921(obj);

    if (value && s->fw == FW_RUNNING) {
        /* the firmware asserts: it stops answering and, as a real one, says so in a core dump event first */
        uint8_t e[64] = "model firmware assert (fw-crash)";

        DBG(s, "firmware crash (fw-crash)");
        mcu_event(s, 0xf0, 0, 0, 0, e, sizeof(e));
        fw_stop(s, "fw-crash");
    }
}

static void mt_set_gtk_rekey(Object *obj, bool value, Error **errp)
{
    Mt7921State *s = MT7921(obj);

    if (value && s->associated) {
        bool ok = anx_ap_group_rekey(&s->link);         /* not inside DBG: that does nothing without debug=on */

        DBG(s, "ap: group key handshake %s", ok ? "started" : "not possible now");
    }
}

static void mt_set_ptk_rekey(Object *obj, bool value, Error **errp)
{
    Mt7921State *s = MT7921(obj);

    if (value && s->associated) {
        bool ok = anx_ap_pairwise_rekey(&s->link);

        DBG(s, "ap: pairwise rekey %s", ok ? "started" : "not possible now");
    }
}

/* the access point stops: goodbye to everyone, and it forgets its stations */
static void mt_set_ap_deauth(Object *obj, bool value, Error **errp)
{
    static const uint8_t everyone[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    Mt7921State *s = MT7921(obj);
    uint8_t out[ANX_AP_MGMT_MAX];

    if (value && s->bss) {
        DBG(s, "ap %s: deauthenticates everyone", s->bss->ssid);
        ap_send(s, out, anx_ap_deauth(s->bss, everyone, 3, out), false, 0);
        s->associated = false;
    }
}

static bool mt_get_tx_hold(Object *obj, Error **errp)
{
    return MT7921(obj)->tx_hold;
}

static void mt_set_tx_hold(Object *obj, bool value, Error **errp)
{
    Mt7921State *s = MT7921(obj);

    s->tx_hold = value;
    if (!value && s->bh) {                      /* (set with -device: there is no queue yet) */
        qemu_bh_schedule(s->bh);
    }
}

static void mt_set_ap_csa(Object *obj, Visitor *v, const char *name, void *opaque, Error **errp)
{
    Mt7921State *s = MT7921(obj);
    uint8_t ch;

    if (visit_type_uint8(v, name, &ch, errp) && s->bss) {
        DBG(s, "ap %s: announces channel %u", s->bss->ssid, ch);
        anx_ap_switch_channel(s->bss, ch, 15);
        s->csa_from = s->bss->channel;
        s->csa_since = now_ms();
        s->warned &= ~(1u << 8);
    }
}

static bool mt_get_long_slot(Object *obj, Error **errp)
{
    return MT7921(obj)->long_slot;
}

static void mt_set_long_slot(Object *obj, bool value, Error **errp)
{
    Mt7921State *s = MT7921(obj);

    s->long_slot = value;
    s->slot_since = now_ms();
    s->warned &= ~(1u << 9);
}

static bool mt_get_rfkill(Object *obj, Error **errp)
{
    return MT7921(obj)->rfkill;
}

static void mt_set_rfkill(Object *obj, bool value, Error **errp)
{
    Mt7921State *s = MT7921(obj);

    s->rfkill = value;
    s->rfkill_since = now_ms();
    s->warned &= ~(1u << 4 | 1u << 7);
    DBG(s, "radio switch %s", value ? "off" : "on");
}

static bool mt_get_irq_dead(Object *obj, Error **errp)
{
    return MT7921(obj)->irq_dead;
}

static void mt_set_irq_dead(Object *obj, bool value, Error **errp)
{
    MT7921(obj)->irq_dead = value;
}

static void mt_instance_init(Object *obj)
{
    Mt7921State *s = MT7921(obj);

    object_property_add_uint32_ptr(obj, "aps-off", &s->aps_off, OBJ_PROP_FLAG_READWRITE);
    object_property_add_bool(obj, "fw-crash", mt_get_false, mt_set_fw_crash);
    object_property_add_bool(obj, "gtk-rekey", mt_get_false, mt_set_gtk_rekey);
    object_property_add_bool(obj, "ptk-rekey", mt_get_false, mt_set_ptk_rekey);
    object_property_add_bool(obj, "tx-hold", mt_get_tx_hold, mt_set_tx_hold);
    object_property_add_uint32_ptr(obj, "tx-lose", &s->tx_lose, OBJ_PROP_FLAG_READWRITE);
    object_property_add(obj, "ap-csa", "uint8", NULL, mt_set_ap_csa, NULL, NULL);
    object_property_add_bool(obj, "ap-deauth", mt_get_false, mt_set_ap_deauth);
    object_property_add_bool(obj, "ap-long-slot", mt_get_long_slot, mt_set_long_slot);
    object_property_add_bool(obj, "rfkill", mt_get_rfkill, mt_set_rfkill);
    object_property_add_bool(obj, "irq-dead", mt_get_irq_dead, mt_set_irq_dead);
}

static void mt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    k->realize = mt_realize;
    k->exit = mt_exit;
    k->vendor_id = 0x14c3;                  /* MediaTek */
    k->device_id = 0x7961;
    k->subsystem_vendor_id = 0x14c3;
    k->subsystem_id = 0x7961;
    k->revision = 0x00;
    k->class_id = PCI_CLASS_NETWORK_OTHER;
    rc->phases.hold = mt_reset_hold;
    device_class_set_props(dc, mt_props);
    dc->desc = "MediaTek MT7921/MT7922 Wi-Fi (modelled at the driver interface)";
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo mt_types[] = {
    {
        .name = TYPE_MT7921,
        .parent = TYPE_PCI_DEVICE,
        .instance_size = sizeof(Mt7921State),
        .instance_init = mt_instance_init,
        .class_init = mt_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { INTERFACE_PCIE_DEVICE },
            { },
        },
    },
};

DEFINE_TYPES(mt_types)
