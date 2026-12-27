/*
 * Qualcomm WCN6855 / QCA6390 model: the "firmware".  WMI commands and events, HTT, the data path between the
 * driver's rings and the simulated access points (anx_wifi_ap.c), which stand in for the radio.
 *
 * Message layouts follow what Linux's ath11k and OpenBSD's qwx(4) read and write; no code was taken from them.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "net/net.h"
#include "net/checksum.h"
#include "wcn6855.h"

/* ------------------------------------------------------------------ WMI */

enum {
    WMI_INIT_CMDID = 0x1,
    WMI_START_SCAN_CMDID = 0x3001, WMI_STOP_SCAN_CMDID = 0x3002,
    WMI_VDEV_CREATE_CMDID = 0x5001, WMI_VDEV_DELETE_CMDID = 0x5002, WMI_VDEV_START_REQUEST_CMDID = 0x5003,
    WMI_VDEV_RESTART_REQUEST_CMDID = 0x5004, WMI_VDEV_UP_CMDID = 0x5005, WMI_VDEV_STOP_CMDID = 0x5006,
    WMI_VDEV_DOWN_CMDID = 0x5007, WMI_VDEV_INSTALL_KEY_CMDID = 0x5009,
    WMI_PEER_CREATE_CMDID = 0x6001, WMI_PEER_DELETE_CMDID = 0x6002, WMI_PEER_ASSOC_CMDID = 0x6005,
    WMI_MGMT_TX_SEND_CMDID = 0x7008,
    WMI_REQUEST_STATS_CMDID = 0x16001,
    WMI_SET_CURRENT_COUNTRY_CMDID = 0x3a001, WMI_11D_SCAN_START_CMDID = 0x3a002, WMI_11D_SCAN_STOP_CMDID = 0x3a003,
    WMI_PDEV_SET_PARAM_CMDID = 0x4003, WMI_SCAN_CHAN_LIST_CMDID = 0x3003, WMI_VDEV_SET_PARAM_CMDID = 0x5008,
    WMI_PEER_REORDER_QUEUE_SETUP_CMDID = 0x6013, WMI_PEER_REORDER_QUEUE_REMOVE_CMDID = 0x6014,

    WMI_SERVICE_READY_EVENTID = 0x1, WMI_READY_EVENTID = 0x2,
    WMI_SERVICE_AVAILABLE_EVENTID = 0x3, WMI_SERVICE_READY_EXT_EVENTID = 0x4009,
    WMI_SERVICE_READY_EXT2_EVENTID = 0x4022,
    WMI_SCAN_EVENTID = 0x3001,
    WMI_VDEV_START_RESP_EVENTID = 0x5001, WMI_VDEV_STOPPED_EVENTID = 0x5002,
    WMI_VDEV_INSTALL_KEY_COMPLETE_EVENTID = 0x5003, WMI_VDEV_DELETE_RESP_EVENTID = 0x5006,
    WMI_PEER_ASSOC_CONF_EVENTID = 0x6006, WMI_PEER_DELETE_RESP_EVENTID = 0x6007,
    WMI_MGMT_RX_EVENTID = 0x7001, WMI_MGMT_TX_COMPLETION_EVENTID = 0x7006,
    WMI_ROAM_EVENTID = 0xb001,
    WMI_UPDATE_STATS_EVENTID = 0x1d004,
    WMI_REG_CHAN_LIST_CC_EVENTID = 0x3a001, WMI_11D_NEW_COUNTRY_EVENTID = 0x3a002,
    WMI_REG_CHAN_LIST_CC_EXT_EVENTID = 0x3a003,
};

enum {
    TAG_ARRAY_UINT32 = 0x10, TAG_ARRAY_BYTE = 0x11, TAG_ARRAY_STRUCT = 0x12, TAG_ARRAY_FIXED_STRUCT = 0x13,
    TAG_SERVICE_READY_EVENT = 0x20, TAG_READY_EVENT = 0x23, TAG_SCAN_EVENT = 0x24,
    TAG_VDEV_START_RESPONSE_EVENT = 0x28, TAG_VDEV_STOPPED_EVENT = 0x29, TAG_VDEV_INSTALL_KEY_COMPLETE_EVENT = 0x2a,
    TAG_MGMT_RX_HDR = 0x2c, TAG_ROAM_EVENT = 0x30, TAG_STATS_EVENT = 0x46, TAG_CHANNEL = 0x50,
    TAG_MGMT_TX_COMPL_EVENT = 0x1a7, TAG_SERVICE_READY_EXT_EVENT = 0x1ac, TAG_PEER_ASSOC_CONF_EVENT = 0x1b2,
    TAG_VDEV_DELETE_RESP_EVENT = 0x1c2, TAG_PEER_DELETE_RESP_EVENT = 0x1c3,
    TAG_MAC_PHY_CAPABILITIES = 0x210, TAG_HW_MODE_CAPABILITIES = 0x211, TAG_SOC_MAC_PHY_HW_MODE_CAPS = 0x212,
    TAG_HAL_REG_CAPABILITIES_EXT = 0x213, TAG_SOC_HAL_REG_CAPABILITIES = 0x214,
    TAG_PER_CHAIN_RSSI_STATS = 0x220, TAG_RSSI_STATS = 0x221,
    TAG_SERVICE_AVAILABLE_EVENT = 0x22f, TAG_DMA_RING_CAPABILITIES = 0x2bf,
    TAG_REGULATORY_RULE_STRUCT = 0x260, TAG_REG_CHAN_LIST_CC_EVENT = 0x261, TAG_11D_NEW_COUNTRY_EVENT = 0x264,
    TAG_REGULATORY_RULE_EXT_STRUCT = 0x3a9, TAG_REG_CHAN_LIST_CC_EXT_EVENT = 0x3aa,
};

#define NOISE_FLOOR     (-95)
#define ENC_CCMP_128    6
#define ENC_OPEN        7
#define CIPHER_AES_CCM  4

static void put_tlv(GByteArray *b, uint16_t tag, const void *p, uint32_t len)
{
    uint8_t h[4];
    static const uint8_t zero[4];

    stl_le_p(h, ROUND_UP(len, 4) | (uint32_t)tag << 16);
    g_byte_array_append(b, h, 4);
    g_byte_array_append(b, p, len);
    if (len & 3) {
        g_byte_array_append(b, zero, 4 - (len & 3));
    }
}

static void put_words(GByteArray *b, uint16_t tag, const uint32_t *w, int n)
{
    g_autofree uint8_t *p = g_malloc(n * 4);

    for (int i = 0; i < n; i++) {
        stl_le_p(p + i * 4, w[i]);
    }
    put_tlv(b, tag, p, n * 4);
}

static void put_array(GByteArray *b, uint16_t tag, GByteArray *inner)
{
    put_tlv(b, tag, inner->data, inner->len);
    g_byte_array_unref(inner);
}

static void wmi_event(WcnState *s, uint32_t id, GByteArray *b)
{
    wcn_wmi_send(s, id, b->data, b->len);
    g_byte_array_unref(b);
}

static void wmi_simple(WcnState *s, uint32_t id, uint16_t tag, const uint32_t *w, int n)
{
    GByteArray *b = g_byte_array_new();

    put_words(b, tag, w, n);
    wmi_event(s, id, b);
}

static void mac_words(const uint8_t *mac, uint32_t *w)
{
    w[0] = ldl_le_p(mac);
    w[1] = lduw_le_p(mac + 4);
}

/* a command's parts: the Nth TLV with TAG (any tag if 0) */
static const uint8_t *cmd_tlv(const uint8_t *p, size_t len, uint16_t tag, int nth, uint32_t *tlen)
{
    size_t o = 0;

    while (o + 4 <= len) {
        uint32_t h = ldl_le_p(p + o), l = h & 0xffff;

        if (o + 4 + l > len) {
            break;
        }
        if ((!tag || h >> 16 == tag) && nth-- == 0) {
            *tlen = l;
            return p + o + 4;
        }
        o += 4 + l;
    }
    *tlen = 0;
    return NULL;
}

/*
 * The optional services these firmwares announce, by number.  No boot log with the bit map of a real card was to be
 * had: these are the ones the drivers act on that ath11k's history says were made for or tested on the WCN6855
 * (QCA6390: the older ones), plus the plain abilities every firmware has.  services=off is a firmware with none.
 */
enum {
    SVC_11D_OFFLOAD = 118, SVC_SPOOF_MAC = 155, SVC_DB2DBM = 178, SVC_EXT2_MSG = 220, SVC_PASSIVE_SCAN_START = 263,
    SVC_SCAN_PER_CHANNEL = 265, SVC_REG_CC_EXT = 281, SVC_11D_FOR_HOST_SCAN = 357, SVC_BITS = 384
};
static const uint16_t svc_both[] = {
    0, 1, 3, 4, 8, 9, 16, 17, 18, 29, 35, 47, 65, 76, 77, 79, 92, 98, 113, 117, SVC_11D_OFFLOAD, 127, SVC_SPOOF_MAC, 174,
    219, SVC_EXT2_MSG,
};
static const uint16_t svc_6855[] = {
    SVC_DB2DBM, 246, SVC_PASSIVE_SCAN_START, SVC_SCAN_PER_CHANNEL, SVC_REG_CC_EXT, SVC_11D_FOR_HOST_SCAN,
};

#define HW_POWER        60

static bool svc(WcnState *s, int n)
{
    if (!s->services) {
        return false;
    }
    for (int i = 0; i < ARRAY_SIZE(svc_both); i++) {
        if (svc_both[i] == n) {
            return true;
        }
    }
    for (int i = 0; is_6855(s) && i < ARRAY_SIZE(svc_6855); i++) {
        if (svc_6855[i] == n) {
            return true;
        }
    }
    return false;
}

/* after HTC's set-up: what this firmware can do */
void wcn_wmi_hello(WcnState *s)
{
    GByteArray *b = g_byte_array_new(), *a;
    uint32_t w[64] = { 0 };

    /* service ready: fixed part, then the service bit map: 128 services, four to a word */
    w[0] = is_6855(s) ? 0x1100a3e7 : 0x10121a8a;
    w[7] = 0x3;                         /* phy capability: 2.4 and 5 GHz */
    w[9] = 2;                           /* RF chains */
    w[10] = 1;                          /* HT */
    w[13] = w[14] = HW_POWER;           /* least and most transmit power: the same (says ath11k), half dBm */
    w[17] = 4096;                       /* longest beacon elements */
    w[19] = 64;                         /* scan channels */
    w[26] = 1;                          /* MACs */
    w[29] = 0x03030303;                 /* chain masks */
    w[31] = 1024;                       /* transmit descriptors */
    put_words(b, TAG_SERVICE_READY_EVENT, w, 32);
    memset(w, 0, sizeof(w));
    for (int i = 0; i < 128; i++) {
        w[i / 4] |= (uint32_t)svc(s, i) << (i % 4);
    }
    put_words(b, TAG_ARRAY_UINT32, w, 32);
    wmi_event(s, WMI_SERVICE_READY_EVENTID, b);
    memset(w, 0, sizeof(w));
    if (s->services) {                  /* the rest of the map, 32 to a word: 128 to 255, then 256 to 383 */
        b = g_byte_array_new();
        w[0] = 128;
        for (int i = 128; i < 256; i++) {
            w[1 + (i - 128) / 32] |= (uint32_t)svc(s, i) << (i % 32);
        }
        put_words(b, TAG_SERVICE_AVAILABLE_EVENT, w, 5);
        memset(w, 0, sizeof(w));
        for (int i = 256; i < SVC_BITS; i++) {
            w[(i - 256) / 32] |= (uint32_t)svc(s, i) << (i % 32);
        }
        put_words(b, TAG_ARRAY_UINT32, w, 4);
        memset(w, 0, sizeof(w));
        wmi_event(s, WMI_SERVICE_AVAILABLE_EVENTID, b);
    }

    b = g_byte_array_new();
    put_words(b, TAG_SERVICE_READY_EXT_EVENT, w, 19);
    w[0] = 1;                           /* one hardware mode */
    put_words(b, TAG_SOC_MAC_PHY_HW_MODE_CAPS, w, 2);
    a = g_byte_array_new();
    w[0] = 1;                           /* both bands at once ("DBS"), on ... */
    w[1] = 0x3;                         /* ... two PHYs */
    w[2] = 1;
    put_words(a, TAG_HW_MODE_CAPABILITIES, w, 3);
    put_array(b, TAG_ARRAY_STRUCT, a);
    a = g_byte_array_new();
    for (int phy = 0; phy < 2; phy++) {
        memset(w, 0, sizeof(w));
        w[0] = 1;
        w[1] = phy + 1;                 /* pdev */
        w[2] = phy;
        w[4] = phy == 0 ? 2 : 1;        /* PHY 0 is 5 GHz, PHY 1 2.4 GHz */
        w[6] = 1;
        w[7] = 1;                       /* HT */
        w[12] = w[13] = 3;
        w[14] = 2;
        w[15] = 1;
        w[20] = w[21] = 3;
        w[11] = w[19] = 0xfffafffa;     /* HE: two streams, MCS 0 to 11 */
        w[22] = 0x02;                   /* HE in 40 MHz at 2.4 GHz, 40 and 80 at 5 GHz */
        w[25] = 0x04;
        w[49] = phy;                    /* LMAC */
        w[54] = 2312;
        w[55] = 2732;
        w[56] = 5150;
        w[57] = 5895;
        put_words(a, TAG_MAC_PHY_CAPABILITIES, w, 59);
    }
    put_array(b, TAG_ARRAY_STRUCT, a);
    w[0] = 2;
    put_words(b, TAG_SOC_HAL_REG_CAPABILITIES, w, 1);
    a = g_byte_array_new();
    for (int phy = 0; phy < 2; phy++) {
        uint32_t r[10] = { phy, 0, 0, 0, 0, 0x1ffff, 2312, 2732, 5150, 5895 };

        put_words(a, TAG_HAL_REG_CAPABILITIES_EXT, r, 10);
    }
    put_array(b, TAG_ARRAY_STRUCT, a);
    wmi_event(s, WMI_SERVICE_READY_EXT_EVENTID, b);
    if (svc(s, SVC_EXT2_MSG)) {         /* ... and more: the buffers spectral scans would need, for each PHY */
        b = g_byte_array_new();
        a = g_byte_array_new();
        for (int phy = 0; phy < 2; phy++) {
            uint32_t d[5] = { phy + 1, 0, 64, 2048, 4 };

            put_words(a, TAG_DMA_RING_CAPABILITIES, d, 5);
        }
        put_array(b, TAG_ARRAY_STRUCT, a);
        timer_mod(s->fw.ext2_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 20);
        s->fw.ext2 = b;
    }
}

static void ext2_tick(void *opaque)
{
    WcnState *s = opaque;

    if (s->fw.ext2) {
        GByteArray *b = s->fw.ext2;

        s->fw.ext2 = NULL;
        wmi_event(s, WMI_SERVICE_READY_EXT2_EVENTID, b);
    }
}

/*
 * The regulatory rules: no 6 GHz, as no simulated access point is there.  A country's UNII-2 channels want radar
 * detection; the world domain ("00", when nobody has said where this is) listens before it sends on all of 5 GHz.
 */
enum { RULE_NO_IR = 1 << 1, RULE_RADAR = 1 << 3 };

static void send_channel_list(WcnState *s, const char *cc)
{
    static const struct Rule {
        uint16_t lo, hi, bw, dbm, flags;
    } country[] = {                     /* the United States; every other country gets Europe's */
        { 2402, 2472, 40, 30, 0 }, { 5170, 5250, 80, 23, 0 }, { 5250, 5330, 80, 23, RULE_RADAR },
        { 5490, 5730, 160, 23, RULE_RADAR }, { 5735, 5895, 80, 30, 0 },
    }, europe[] = {
        { 2402, 2482, 40, 20, 0 }, { 5170, 5250, 80, 23, 0 }, { 5250, 5330, 80, 20, RULE_RADAR },
        { 5490, 5710, 160, 27, RULE_RADAR }, { 5735, 5875, 80, 14, 0 },
    }, world[] = {
        { 2402, 2472, 40, 20, 0 }, { 5170, 5250, 80, 20, RULE_NO_IR }, { 5250, 5330, 80, 20, RULE_NO_IR | RULE_RADAR },
        { 5490, 5730, 160, 20, RULE_NO_IR | RULE_RADAR }, { 5735, 5835, 80, 20, RULE_NO_IR },
    };
    const struct Rule *rules = !strcmp(cc, "US") ? country : cc[0] >= 'A' ? europe : world;
    GByteArray *b = g_byte_array_new(), *a = g_byte_array_new();
    uint32_t w[78] = { 0 };
    bool ext = svc(s, SVC_REG_CC_EXT);

    QEMU_BUILD_BUG_ON(ARRAY_SIZE(country) != REG_RULES || ARRAY_SIZE(world) != REG_RULES ||
                      ARRAY_SIZE(europe) != REG_RULES);
    s->fw.list_fresh = false;
    s->fw.rules_at = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    DBG(s, "rules of country \"%c%c\"", cc[0], cc[1]);
    s->fw.cc[0] = cc[0];
    s->fw.cc[1] = cc[1];
    for (int i = 0; i < REG_RULES; i++) {
        s->fw.rule[i] = (WcnRule) { rules[i].lo, rules[i].hi, rules[i].flags, rules[i].dbm };
    }
    w[2] = (uint8_t)cc[0] | (uint8_t)cc[1] << 8;
    w[3] = 2;
    w[4] = 840;
    w[6] = 1;                           /* FCC */
    w[7] = 0x1f;
    w[8] = 20;
    w[9] = 40;
    w[10] = 20;
    w[11] = 160;
    w[12] = 1;
    w[13] = REG_RULES - 1;
    /* (the extended form goes on with sixteen kinds of 6 GHz rules, here none of any) */
    put_words(b, ext ? TAG_REG_CHAN_LIST_CC_EXT_EVENT : TAG_REG_CHAN_LIST_CC_EVENT, w, ext ? 78 : 14);
    for (int i = 0; i < REG_RULES; i++) {
        uint32_t r[4] = { rules[i].lo | rules[i].hi << 16, rules[i].bw | rules[i].dbm << 16, rules[i].flags, 0 };

        put_words(a, ext ? TAG_REGULATORY_RULE_EXT_STRUCT : TAG_REGULATORY_RULE_STRUCT, r, ext ? 4 : 3);
    }
    put_array(b, TAG_ARRAY_STRUCT, a);
    wmi_event(s, ext ? WMI_REG_CHAN_LIST_CC_EXT_EVENTID : WMI_REG_CHAN_LIST_CC_EVENTID, b);
}

/* the firmware's own search for the country: it reads what the access points around say (here: 11d-country) */
static void country_found(WcnState *s)
{
    const char *cc = s->country && strlen(s->country) == 2 ? s->country : "US";
    uint32_t w = (uint8_t)cc[0] | (uint8_t)cc[1] << 8;

    if (s->fw.scan_11d) {
        s->fw.scan_11d = false;
        DBG(s, "the access points say this is \"%s\"", cc);
        wmi_simple(s, WMI_11D_NEW_COUNTRY_EVENTID, TAG_11D_NEW_COUNTRY_EVENT, &w, 1);
    }
}

static const WcnRule *rule_for(WcnState *s, uint32_t mhz)
{
    for (int i = 0; i < REG_RULES; i++) {
        if (mhz >= s->fw.rule[i].lo + 10 && mhz + 10 <= s->fw.rule[i].hi) {
            return &s->fw.rule[i];
        }
    }
    return NULL;
}

/* whether the rules let the firmware send on a channel unasked: -1 not a channel of this country at all */
static int channel_rule(WcnState *s, uint32_t mhz)
{
    const WcnRule *r = rule_for(s, mhz);

    return r ? r->flags : -1;
}

/* the driver's channels: those of the country, marked passive where they are, and no more power than is allowed */
static void channel_list(WcnState *s, const uint8_t *p, size_t len)
{
    uint32_t al, n = 0;
    const uint8_t *a = cmd_tlv(p, len, TAG_ARRAY_STRUCT, 0, &al);

    for (uint32_t o = 0; a && o + 28 <= al; o += 28, n++) {
        uint32_t mhz = ldl_le_p(a + o + 4), info = ldl_le_p(a + o + 16), reg1 = ldl_le_p(a + o + 20);
        const WcnRule *r = rule_for(s, mhz);

        if (!r) {
            qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: channel list: %u MHz is no channel in country \"%c%c\"\n", mhz,
                          s->fw.cc[0], s->fw.cc[1]);
            continue;
        }
        if (r->flags && !(info & 1u << 7)) {
            qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: channel list: %u MHz is to be listened to only, and is not marked "
                          "passive\n", mhz);
        }
        if (((reg1 >> 8) & 0xff) > r->dbm * 2 || ((reg1 >> 16) & 0xff) > r->dbm * 2) {
            qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: channel list: %u/%u half dBm on %u MHz, where the rules allow %u "
                          "dBm\n", (reg1 >> 8) & 0xff, (reg1 >> 16) & 0xff, mhz, r->dbm);
        }
    }
    DBG(s, "channel list: %u channels", n);
    s->fw.list_fresh = true;
}

static void wmi_init(WcnState *s)
{
    uint32_t w[15] = { 0 };

    mac_words(s->fw.mac, w + 6);
    w[11] = 512;                        /* peers */
    wmi_simple(s, WMI_READY_EVENTID, TAG_READY_EVENT, w, 15);
    send_channel_list(s, svc(s, SVC_11D_OFFLOAD) ? "00" : "US");
}

/* ------------------------------------------------------------------ management frames */

enum {
    VDEV_BEACON_INTERVAL = 0x3, VDEV_SLOT_TIME = 0x7, VDEV_PREAMBLE = 0x8, VDEV_DTIM_PERIOD = 0xd, VDEV_MGMT_RATE = 0x19,
    VDEV_PROTECTION_MODE = 0x1a,
};

static uint32_t ap_freq(WcnState *s, const AnxAP *ap)
{
    return ap->channel > 14 ? 5000 + 5 * ap->channel : 2407 + 5 * ap->channel;
}

static bool ap_is_off(WcnState *s, const AnxAP *ap)
{
    for (int i = 0; ap && i < ANX_AP_ALL; i++) {
        if (anx_ap(i) == ap) {
            if ((i == 2 && !s->roam_ap) || (i == 3 && !s->ap5) || (i == 4 && !s->hidden_ap) ||
                (i == ANX_AP_5G_WPA && !s->ap5_wpa) || i == ANX_AP_6G) {
                return true;
            }
            return s->aps_off & (1u << i);
        }
    }
    return true;
}

/* in range, and on the channel the interface was started on */
static bool ap_heard(WcnState *s, const AnxAP *ap)
{
    return ap && !ap_is_off(s, ap) && ap_freq(s, ap) == s->fw.chan_mhz;
}

/*
 * What these tests want beyond anx_wifi_ap.c's access points: the 802.11b protection element and the DTIM period are as
 * the properties say.
 */
static void ap_dress(WcnState *s, uint8_t *f, size_t len)
{
    uint8_t sub = f[0] & 0xf0;
    size_t i;

    if (sub != 0x80 && sub != 0x50) {
        return;
    }
    for (i = 36; i + 2 <= len && i + 2 + f[i + 1] <= len; i += 2 + f[i + 1]) {
        if (f[i] == 5 && f[i + 1] >= 4) {
            f[i + 2] = s->fw.beacons % s->dtim;
            f[i + 3] = s->dtim;
        } else if (f[i] == 42 && f[i + 1] >= 1 && s->erp) {
            f[i + 2] = s->erp;
        }
    }
}

static void mgmt_rx(WcnState *s, const AnxAP *ap, uint8_t *f, size_t len)
{
    GByteArray *b = g_byte_array_new();
    uint32_t w[17] = { 0 };

    if (!len) {
        g_byte_array_unref(b);
        return;
    }
    ap_dress(s, f, len);
    w[0] = ap->channel;
    w[1] = ap->rssi - NOISE_FLOOR;
    w[2] = s->ap_opts.no_low_rates ? 12000 : w[0] > 14 ? 6000 : 1000;     /* rate, kb/s */
    w[3] = w[0] > 14 ? 0 : 1;            /* 11A, 11B */
    w[4] = len;
    w[11] = ap->rssi;
    w[15] = 0;                                  /* pdev */
    w[16] = ap_freq(s, ap);
    put_words(b, TAG_MGMT_RX_HDR, w, 17);
    put_tlv(b, TAG_ARRAY_BYTE, f, len);
    wmi_event(s, WMI_MGMT_RX_EVENTID, b);
}

static void link_drop(WcnState *s)
{
    s->fw.associated = false;
    anx_ap_link_stop(&s->fw.link);
    s->fw.link = (AnxAPLink) { 0 };
    timer_del(s->fw.link_timer);
}

static void ap_send_eapol(void *opaque, const uint8_t *eapol, size_t len);

/* a management frame from the client, as it went on the air */
static void ap_rx_mgmt(WcnState *s, const uint8_t *f, size_t len)
{
    const AnxAP *ap = anx_ap_by_bssid(f + 4);
    uint8_t out[ANX_AP_MGMT_MAX];
    const uint8_t *sta = f + 10;
    uint16_t status;

    if (len < 24) {
        return;
    }
    switch (f[0] & 0xf0) {
    case 0xb0:                                  /* authentication */
        if (ap_heard(s, ap) && len >= 30) {
            uint16_t alg = lduw_le_p(f + 24);

            link_drop(s);
            DBG(s, "ap %s: authentication, algorithm %u", ap->ssid, alg);
            mgmt_rx(s, ap, out, anx_ap_auth_response(ap, sta, alg, alg == 0 ? 0 : 13, out));
        }
        break;
    case 0x00:                                  /* association, reassociation */
    case 0x20:
        if (ap_heard(s, ap)) {
            link_drop(s);
            s->fw.said_tid = s->fw.said_clear = false;
            s->fw.beacons = 0;
            status = anx_ap_assoc_request(ap, f, len);
            s->fw.bss = ap;
            s->fw.associated = status == 0;
            s->fw.link.ap = ap;
            memcpy(s->fw.link.sta, sta, 6);
            DBG(s, "ap %s: association, status %u", ap->ssid, status);
            mgmt_rx(s, ap, out, anx_ap_assoc_response(ap, sta, (f[0] & 0xf0) == 0x20, status, out));
        }
        break;
    case 0xa0:                                  /* disassociation, deauthentication */
    case 0xc0:
        if (ap && ap == s->fw.bss) {
            DBG(s, "ap %s: the client leaves", ap->ssid);
            link_drop(s);
        }
        break;
    case 0x40:                                  /* probe request */
        for (int i = 0; i < ANX_AP_ALL; i++) {
            const AnxAP *a = anx_ap(i);

            if (!ap_is_off(s, a) && ap_freq(s, a) == s->fw.chan_mhz) {
                mgmt_rx(s, a, out, anx_ap_probe_response(a, sta, out));
            }
        }
        break;
    }
}

/*
 * The rate management frames leave at, in units of 500 kb/s: what the host set for the interface, or the lowest of the
 * band.  (The code is ath11k's: 802.11b or not, then the number the PHY has for it.)
 */
static unsigned mgmt_rate(WcnState *s)
{
    static const uint8_t ofdm[8] = { 96, 48, 24, 12, 108, 72, 36, 18 }, cck[8] = { 22, 11, 4, 2, 22, 11, 4, 2 };
    uint32_t v = s->fw.vparam[VDEV_MGMT_RATE];

    if (!s->fw.vparam_set[VDEV_MGMT_RATE]) {
        return s->fw.chan_mhz < 3000 ? 2 : 12;
    }
    return (v >> 8 & 7) == 1 ? cck[v & 7] : ofdm[v & 7];
}

static void wmi_mgmt_tx(WcnState *s, const uint8_t *p, size_t len)
{
    uint32_t l, w[5] = { 0 }, flen;
    const uint8_t *c = cmd_tlv(p, len, 0, 0, &l);
    g_autofree uint8_t *frame = NULL;
    const AnxAP *ap;
    bool heard;
    uint64_t a;

    if (!c || l < 32) {
        return;
    }
    flen = ldl_le_p(c + 20);
    a = ldl_le_p(c + 12) | (uint64_t)ldl_le_p(c + 16) << 32;
    if (flen < 24 || flen > 4096) {
        return;
    }
    frame = g_malloc(flen);
    pci_dma_read(PCI_DEVICE(s), a, frame, flen);
    wcn_tr_bytes(s, "air > management frame", frame, flen);
    w[0] = ldl_le_p(c + 4);
    ap = anx_ap_by_bssid(frame + 4);
    heard = !ap || anx_ap_hears_rate(ap, mgmt_rate(s));
    if (!heard) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: a management frame (0x%02x) leaves at %u kb/s: %s does not hear it\n",
                      frame[0], mgmt_rate(s) * 500, ap->ssid);
    }
    w[1] = (frame[4] & 1) || (heard && ap_heard(s, ap)) ? 0 : 2;     /* acknowledged, or not */
    DBG(s, "management frame 0x%02x from the host, %u bytes, %u MHz", frame[0], flen, ldl_le_p(c + 8));
    wmi_simple(s, WMI_MGMT_TX_COMPLETION_EVENTID, TAG_MGMT_TX_COMPL_EVENT, w, 5);
    if (heard) {
        ap_rx_mgmt(s, frame, flen);
    }
}

/* ------------------------------------------------------------------ scan */

enum { SCAN_STARTED = 1, SCAN_COMPLETED = 2, SCAN_BSS_CHANNEL = 4, SCAN_FOREIGN_CHANNEL = 8 };

static void scan_event(WcnState *s, uint32_t type, uint32_t reason, uint32_t freq)
{
    uint32_t w[7] = { type, reason, freq, s->fw.scan_req, s->fw.scan_id, s->fw.scan_vdev,
                      qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) };

    wmi_simple(s, WMI_SCAN_EVENTID, TAG_SCAN_EVENT, w, 7);
}

/* one channel a tick: every access point there sends its beacon, and answers a probe */
static void scan_tick(void *opaque)
{
    WcnState *s = opaque;
    WcnFw *f = &s->fw;
    uint32_t freq;

    if (!f->scanning) {
        return;
    }
    if (f->scan_i >= f->scan_n) {
        f->scanning = false;
        scan_event(s, SCAN_COMPLETED, 0, 0);
        if (svc(s, SVC_11D_FOR_HOST_SCAN)) {
            country_found(s);
        }
        return;
    }
    freq = f->scan_freq[f->scan_i++];
    scan_event(s, SCAN_FOREIGN_CHANNEL, 0, freq);
    for (int i = 0; i < ANX_AP_ALL; i++) {
        const AnxAP *ap = anx_ap(i);
        uint8_t out[ANX_AP_MGMT_MAX];

        if (ap_freq(s, ap) != freq || ap_is_off(s, ap)) {
            continue;
        }
        mgmt_rx(s, ap, out, anx_ap_beacon(ap, out));
        if (!f->scan_passive && channel_rule(s, freq) == 0 && (!ap->hidden || (f->scan_ssid_len == strlen(ap->ssid) &&
                                                 !memcmp(f->scan_ssid, ap->ssid, f->scan_ssid_len)))) {
            mgmt_rx(s, ap, out, anx_ap_probe_response(ap, f->vdev_mac, out));
        }
    }
    timer_mod(f->scan_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 10);
}

static void wmi_scan(WcnState *s, const uint8_t *p, size_t len)
{
    WcnFw *f = &s->fw;
    uint32_t l, al;
    const uint8_t *c = cmd_tlv(p, len, 0, 0, &l), *a;

    if (!c || l < 21 * 4) {
        return;
    }
    f->scan_id = ldl_le_p(c);
    f->scan_req = ldl_le_p(c + 4);
    f->scan_vdev = ldl_le_p(c + 8);
    f->scan_passive = ldl_le_p(c + 14 * 4) & 1;
    f->scan_n = f->scan_i = 0;
    f->scan_ssid_len = 0;
    a = cmd_tlv(p, len, TAG_ARRAY_UINT32, 0, &al);
    for (uint32_t i = 0; a && i + 4 <= al && f->scan_n < WCN_MAX_SCAN; i += 4) {
        f->scan_freq[f->scan_n++] = ldl_le_p(a + i) & 0xffff;
    }
    a = cmd_tlv(p, len, TAG_ARRAY_FIXED_STRUCT, 0, &al);
    if (a && al >= 36 && ldl_le_p(a) <= 32) {
        f->scan_ssid_len = ldl_le_p(a);
        memcpy(f->scan_ssid, a + 4, f->scan_ssid_len);
    }
    DBG(s, "scan of %d channels%s", f->scan_n, f->scan_passive ? ", passive" : "");
    if (!f->list_fresh && qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) > f->rules_at + 1000) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: scan with a channel list from before the rules of country \"%c%c\"\n",
                      f->cc[0], f->cc[1]);
    }
    for (int i = 0; i < f->scan_n; i++) {
        if (channel_rule(s, f->scan_freq[i]) < 0) {
            qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: scan of %u MHz, which is no channel in country \"%c%c\"\n",
                          f->scan_freq[i], f->cc[0], f->cc[1]);
        }
    }
    f->scanning = true;
    scan_event(s, SCAN_STARTED, 0, 0);
    timer_mod(f->scan_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 5);
}

/* ------------------------------------------------------------------ HTT */

static void htt_event(WcnState *s, const uint32_t *w, int n)
{
    g_autofree uint8_t *p = g_malloc(n * 4);

    for (int i = 0; i < n; i++) {
        stl_le_p(p + i * 4, w[i]);
    }
    wcn_htc_send(s, CE_T2H_HTT, EP_HTT, p, n * 4, NULL, 0);
}

void wcn_htt_message(WcnState *s, const uint8_t *p, size_t len)
{
    uint32_t w0;

    if (len < 4) {
        return;
    }
    w0 = ldl_le_p(p);
    switch (w0 & 0xff) {
    case 0: {                                   /* version? */
        uint32_t v = 0 | 3u << 16 | 0x20 << 8;

        htt_event(s, &v, 1);
        break;
    }
    case 0xb: {                                 /* a ring of the host's */
        uint32_t id = (w0 >> 16) & 0xff, pdev = (w0 >> 8) & 0xff, i1;
        LmacRing *r;

        if (len < 13 * 4) {
            break;
        }
        for (r = s->lmac; r < s->lmac + ARRAY_SIZE(s->lmac); r++) {
            if (!r->valid || r->id == (pdev << 8 | id)) {
                break;
            }
        }
        if (r == s->lmac + ARRAY_SIZE(s->lmac)) {
            break;
        }
        i1 = ldl_le_p(p + 12);
        *r = (LmacRing) {
            .valid = true,
            .id = pdev << 8 | id,
            .base = ldl_le_p(p + 4) | (uint64_t)ldl_le_p(p + 8) << 32,
            .size = i1 & 0xffff,
            .esize = (i1 >> 16) & 0xff,
            .hp_addr = ldl_le_p(p + 16) | (uint64_t)ldl_le_p(p + 20) << 32,
            .tp_addr = ldl_le_p(p + 24) | (uint64_t)ldl_le_p(p + 28) << 32,
            .msi_addr = ldl_le_p(p + 32) | (uint64_t)ldl_le_p(p + 36) << 32,
            .msi_data = ldl_le_p(p + 40),
        };
        r->msi = r->msi_addr != 0;
        DBG(s, "HTT: ring %u of pdev %u at 0x%" PRIx64 ", %u entries", id, pdev, r->base,
            r->esize ? r->size / r->esize : 0);
        TR(s, "ring > host ring %u of pdev %u: base 0x%" PRIx64 ", %u words in entries of %u, hp 0x%" PRIx64 ", tp 0x%" PRIx64
           ", message 0x%" PRIx64 " = 0x%x", id, pdev, r->base, r->size, r->esize, r->hp_addr, r->tp_addr, r->msi_addr,
           r->msi_data);
        break;
    }
    case 0xc:                                   /* what each ring should receive */
    case 0x10:                                  /* statistics */
    case 0x11:
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "wcn6855: HTT message 0x%x\n", w0 & 0xff);
        break;
    }
}

/* ------------------------------------------------------------------ peers, keys */

static WcnPeer *peer_find(WcnState *s, const uint8_t *mac)
{
    for (int i = 0; i < WCN_MAX_PEERS; i++) {
        if (s->fw.peer[i].valid && !memcmp(s->fw.peer[i].mac, mac, 6)) {
            return &s->fw.peer[i];
        }
    }
    return NULL;
}

static void peer_create(WcnState *s, uint32_t vdev, const uint8_t *mac)
{
    WcnPeer *p = peer_find(s, mac);
    uint32_t w[4];
    int i;

    for (i = 0; !p && i < WCN_MAX_PEERS; i++) {
        if (!s->fw.peer[i].valid) {
            p = &s->fw.peer[i];
        }
    }
    if (!p) {
        return;
    }
    *p = (WcnPeer) { .valid = true, .vdev = vdev, .id = p - s->fw.peer + 1 };
    memcpy(p->mac, mac, 6);
    w[0] = 3 | vdev << 8 | (uint32_t)p->id << 16;       /* the address has this number now */
    w[1] = ldl_le_p(mac);
    w[2] = lduw_le_p(mac + 4) | (uint32_t)p->id << 16;
    w[3] = p->id;
    htt_event(s, w, 4);
}

static void peer_delete(WcnState *s, const uint8_t *mac)
{
    WcnPeer *p = peer_find(s, mac);
    uint32_t w[3];

    if (!p) {
        return;
    }
    w[0] = 4 | p->vdev << 8 | (uint32_t)p->id << 16;
    w[1] = ldl_le_p(mac);
    w[2] = lduw_le_p(mac + 4);
    p->valid = false;
    htt_event(s, w, 3);
    w[0] = p->vdev;
    w[2] = lduw_le_p(mac + 4);
    wmi_simple(s, WMI_PEER_DELETE_RESP_EVENTID, TAG_PEER_DELETE_RESP_EVENT, w, 3);
}

static void wmi_install_key(WcnState *s, const uint8_t *p, size_t len)
{
    uint32_t l, kl, w[6] = { 0 }, flags, cipher, idx, klen;
    const uint8_t *c = cmd_tlv(p, len, 0, 0, &l), *k = cmd_tlv(p, len, TAG_ARRAY_BYTE, 0, &kl);
    WcnPeer *peer;

    if (!c || l < 21 * 4) {
        return;
    }
    idx = ldl_le_p(c + 12);
    flags = ldl_le_p(c + 16);
    cipher = ldl_le_p(c + 20);
    klen = ldl_le_p(c + 80);
    peer = peer_find(s, c + 4);
    DBG(s, "key %u, flags 0x%x, cipher %u, %u bytes%s", idx, flags, cipher, klen, peer ? "" : " (no such peer)");
    if (cipher == CIPHER_AES_CCM && klen == 16 && k && kl >= 16) {
        if (flags & 1) {
            memcpy(s->fw.gtk[idx & 3], k, 16);
            s->fw.has_gtk[idx & 3] = true;
        } else if (peer) {
            memcpy(peer->key, k, 16);
            peer->has_key = true;
        }
    } else if (cipher == 0) {                   /* a key taken away */
        if (flags & 1) {
            s->fw.has_gtk[idx & 3] = false;
        } else if (peer) {
            peer->has_key = false;
        }
    }
    w[0] = ldl_le_p(c);
    w[1] = ldl_le_p(c + 4);
    w[2] = ldl_le_p(c + 8);
    w[3] = idx;
    w[4] = flags;
    wmi_simple(s, WMI_VDEV_INSTALL_KEY_COMPLETE_EVENTID, TAG_VDEV_INSTALL_KEY_COMPLETE_EVENT, w, 6);
}

/* ------------------------------------------------------------------ statistics */

enum { STAT_PDEV = 4, STAT_VDEV = 8, STAT_RSSI_PER_CHAIN = 0x100 };

/* the driver asks for one kind at a time and waits for that kind's answer */
static void send_stats(WcnState *s, uint32_t what)
{
    WcnFw *f = &s->fw;
    uint32_t w[57] = { 0 }, ev[11] = { what };
    GByteArray *b = g_byte_array_new(), *a;
    int rssi = f->bss ? f->bss->rssi : NOISE_FLOOR;

    ev[1] = !!(what & STAT_PDEV);
    ev[2] = !(what & STAT_PDEV) && (what & STAT_VDEV);
    put_words(b, TAG_STATS_EVENT, ev, 11);
    if (what & STAT_PDEV) {
        w[0] = NOISE_FLOOR;
        put_words(b, TAG_ARRAY_BYTE, w, 57);
    } else if (what & STAT_VDEV) {
        w[0] = f->vdev_id;
        w[1] = w[2] = rssi - (svc(s, SVC_DB2DBM) ? 0 : NOISE_FLOOR);    /* dBm, or over the noise in dB */
        w[3] = f->tx_frames;
        w[7] = f->rx_frames;
        put_words(b, TAG_ARRAY_BYTE, w, 41);
    } else {
        put_words(b, TAG_ARRAY_BYTE, w, 0);
    }
    if (what & STAT_RSSI_PER_CHAIN) {
        w[0] = 1;
        put_words(b, TAG_PER_CHAIN_RSSI_STATS, w, 1);
        w[0] = f->vdev_id;
        for (int i = 0; i < 16; i++) {          /* eight chains of beacons, eight of data: dBm, -1 no chain */
            w[1 + i] = i % 8 < 2 ? rssi : -1;
        }
        mac_words(f->bss ? f->bss->bssid : f->vdev_mac, w + 17);
        a = g_byte_array_new();
        put_words(a, TAG_RSSI_STATS, w, 19);
        put_array(b, TAG_ARRAY_STRUCT, a);
    }
    wmi_event(s, WMI_UPDATE_STATS_EVENTID, b);
}

/* ------------------------------------------------------------------ commands */

/* a reorder queue: the host has written its descriptor, the chip will go by it */
static void queue_setup(WcnState *s, const uint8_t *c, uint32_t l)
{
    WcnPeer *peer = l >= 24 ? peer_find(s, c + 4) : NULL;
    uint32_t tid, d[4];
    uint64_t a;

    if (!peer) {
        return;
    }
    tid = ldl_le_p(c + 12);
    a = ldl_le_p(c + 16) | (uint64_t)ldl_le_p(c + 20) << 32;
    for (int i = 0; i < 4; i++) {
        d[i] = wcn_dma_le32(s, a + i * 4);
    }
    if (tid > TID_NON_QOS || (a & 127) || (d[0] & 0xff) != 0x84 || (d[1] & 0xffff) != tid || !(d[2] & 1)) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: reorder queue for TID %u at 0x%" PRIx64 ": no valid descriptor "
                      "(0x%x 0x%x 0x%x)\n", tid, a, d[0], d[1], d[2]);
        return;
    }
    peer->q[tid] = (WcnQueue) { .valid = true, .addr = a, .pn_check = d[2] & 1u << 19, .seq = -1 };
}

static void wmi_command(WcnState *s, uint32_t id, const uint8_t *p, size_t len)
{
    WcnFw *f = &s->fw;
    uint32_t l, w[12] = { 0 };
    const uint8_t *c = cmd_tlv(p, len, 0, 0, &l);

    if (!c) {
        return;
    }
    switch (id) {
    case WMI_INIT_CMDID:
        wmi_init(s);
        break;
    case WMI_START_SCAN_CMDID:
        wmi_scan(s, p, len);
        break;
    case WMI_STOP_SCAN_CMDID:
        if (f->scanning) {
            timer_del(f->scan_timer);
            f->scanning = false;
            scan_event(s, SCAN_COMPLETED, 1, 0);        /* cancelled */
        }
        break;
    case WMI_VDEV_CREATE_CMDID:
        if (l >= 20) {
            f->vdev = true;
            f->vdev_id = ldl_le_p(c);
            f->vdev_type = ldl_le_p(c + 4);
            memcpy(f->vdev_mac, c + 12, 6);
            DBG(s, "vdev %u, type %u, %02x:%02x:%02x:%02x:%02x:%02x", f->vdev_id, f->vdev_type, f->vdev_mac[0],
                f->vdev_mac[1], f->vdev_mac[2], f->vdev_mac[3], f->vdev_mac[4], f->vdev_mac[5]);
        }
        break;
    case WMI_VDEV_DELETE_CMDID:
        f->vdev = false;
        w[0] = ldl_le_p(c);
        wmi_simple(s, WMI_VDEV_DELETE_RESP_EVENTID, TAG_VDEV_DELETE_RESP_EVENT, w, 1);
        break;
    case WMI_VDEV_START_REQUEST_CMDID:
    case WMI_VDEV_RESTART_REQUEST_CMDID: {
        uint32_t cl;
        const uint8_t *ch = cmd_tlv(p, len, TAG_CHANNEL, 0, &cl);

        if (l < 8) {
            break;
        }
        if (ch && cl >= 4) {
            f->chan_mhz = ldl_le_p(ch);
        }
        if (ch && cl >= 24) {
            const WcnRule *rule = rule_for(s, f->chan_mhz);
            uint32_t reg1 = ldl_le_p(ch + 16);

            if (!rule || ((reg1 >> 8) & 0xff) > rule->dbm || ((reg1 >> 16) & 0xff) > rule->dbm) {
                qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: vdev start on %u MHz with %u/%u dBm, where the rules allow %u\n",
                              f->chan_mhz, (reg1 >> 8) & 0xff, (reg1 >> 16) & 0xff, rule ? rule->dbm : 0);
            }
        }
        DBG(s, "vdev start on %u MHz", f->chan_mhz);
        if (is_6855(s)) {               /* (says ath11k: this firmware forgets it at each start) */
            f->vparam_set[VDEV_MGMT_RATE] = false;
        }
        w[0] = ldl_le_p(c);
        w[1] = ldl_le_p(c + 4);
        w[2] = id == WMI_VDEV_RESTART_REQUEST_CMDID;
        w[4] = 3;
        w[9] = 30 * 2;
        wmi_simple(s, WMI_VDEV_START_RESP_EVENTID, TAG_VDEV_START_RESPONSE_EVENT, w, 10);
        break;
    }
    case WMI_VDEV_STOP_CMDID:
        w[0] = ldl_le_p(c);
        wmi_simple(s, WMI_VDEV_STOPPED_EVENTID, TAG_VDEV_STOPPED_EVENT, w, 1);
        break;
    case WMI_VDEV_UP_CMDID:
        f->up = true;
        if (f->associated && f->bss) {
            timer_mod(f->beacon_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 10);
            timer_mod(f->link_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 50);
        }
        break;
    case WMI_VDEV_DOWN_CMDID:
        f->up = false;
        timer_del(f->beacon_timer);
        break;
    case WMI_PEER_CREATE_CMDID:
        if (l >= 12) {
            peer_create(s, ldl_le_p(c), c + 4);
        }
        break;
    case WMI_PEER_DELETE_CMDID:
        if (l >= 12) {
            peer_delete(s, c + 4);
        }
        break;
    case WMI_PEER_ASSOC_CMDID:
        if (l >= 12) {
            WcnPeer *peer = peer_find(s, c);

            if (peer) {
                peer->assoc = true;
            }
            w[0] = ldl_le_p(c + 8);
            w[1] = ldl_le_p(c);
            w[2] = ldl_le_p(c + 4);
            wmi_simple(s, WMI_PEER_ASSOC_CONF_EVENTID, TAG_PEER_ASSOC_CONF_EVENT, w, 3);
        }
        break;
    case WMI_VDEV_INSTALL_KEY_CMDID:
        wmi_install_key(s, p, len);
        break;
    case WMI_MGMT_TX_SEND_CMDID:
        wmi_mgmt_tx(s, p, len);
        break;
    case WMI_SET_CURRENT_COUNTRY_CMDID: {
        char cc[3] = { 0 };

        if (l >= 8) {
            cc[0] = c[4];
            cc[1] = c[5];
        }
        send_channel_list(s, cc[0] >= 'A' && cc[0] <= 'Z' ? cc : "00");
        break;
    }
    case WMI_PDEV_SET_PARAM_CMDID:
        DBG(s, "pdev parameter %u = %u", l >= 12 ? ldl_le_p(c + 4) : 0, l >= 12 ? ldl_le_p(c + 8) : 0);
        if (l >= 12 && (ldl_le_p(c + 4) == 3 || ldl_le_p(c + 4) == 4)) {        /* transmit power limit, 2.4 and 5 GHz */
            f->tx_limit[ldl_le_p(c + 4) - 3] = ldl_le_p(c + 8);
        }
        break;
    case WMI_SCAN_CHAN_LIST_CMDID:
        channel_list(s, p, len);
        break;
    case WMI_VDEV_SET_PARAM_CMDID:
        if (l >= 12 && ldl_le_p(c + 4) < ARRAY_SIZE(f->vparam)) {
            f->vparam[ldl_le_p(c + 4)] = ldl_le_p(c + 8);
            f->vparam_set[ldl_le_p(c + 4)] = true;
        }
        break;
    case WMI_PEER_REORDER_QUEUE_SETUP_CMDID:
        queue_setup(s, c, l);
        break;
    case WMI_PEER_REORDER_QUEUE_REMOVE_CMDID: {
        WcnPeer *peer = l >= 16 ? peer_find(s, c + 4) : NULL;

        for (int i = 0; peer && i <= TID_NON_QOS; i++) {
            if (ldl_le_p(c + 12) & 1u << i) {
                peer->q[i].valid = false;
            }
        }
        break;
    }
    case WMI_11D_SCAN_START_CMDID:
        if (!svc(s, SVC_11D_OFFLOAD)) {
            qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: 11d scan asked of a firmware that has none\n");
            break;
        }
        f->scan_11d = true;
        if (!svc(s, SVC_11D_FOR_HOST_SCAN)) {   /* a scan of its own, at once */
            timer_mod(f->cc_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 200);
        }
        break;
    case WMI_11D_SCAN_STOP_CMDID:
        f->scan_11d = false;
        break;
    case WMI_REQUEST_STATS_CMDID:
        send_stats(s, ldl_le_p(c));
        break;
    default:
        DBG(s, "WMI command 0x%x: nothing to do", id);
        break;
    }
}

void wcn_wmi_command(WcnState *s, const uint8_t *p, size_t len)
{
    uint32_t id;

    if (len < 4) {
        return;
    }
    id = ldl_le_p(p) & 0xffffff;
    DBG(s, "WMI command 0x%x, %zu bytes", id, len);
    wmi_command(s, id, p + 4, len - 4);
}

/* ------------------------------------------------------------------ data */

/* the ring the host gives us receive buffers in */
static LmacRing *refill_ring(WcnState *s)
{
    LmacRing *found = NULL;

    for (LmacRing *r = s->lmac; r < s->lmac + ARRAY_SIZE(s->lmac) && r->valid; r++) {
        if ((r->id & 0xff) == 5) {              /* "host to firmware": the one that counts if there is one */
            return r;
        }
        if ((r->id & 0xff) == 0 && !found) {
            found = r;
        }
    }
    return found;
}

static bool refill_get(WcnState *s, uint8_t *e)
{
    LmacRing *r = refill_ring(s);

    if (!r || !r->size || r->esize != 2) {
        return false;
    }
    r->hp = wcn_dma_le32(s, r->hp_addr);
    if (r->hp == r->tp || r->hp >= r->size) {
        return false;
    }
    pci_dma_read(PCI_DEVICE(s), r->base + r->tp * 4ull, e, 8);
    if (wcn_tr_more(s, TR_REFILL | r->id)) {
        wcn_tr_line(s, "refill > ring %u of pdev %u [%u]: %08x %08x", r->id & 0xff, r->id >> 8, r->tp / 2, ldl_le_p(e),
                    ldl_le_p(e + 4));
    }
    r->tp += r->esize;
    if (r->tp >= r->size) {
        r->tp = 0;
    }
    wcn_dma_set32(s, r->tp_addr, r->tp);
    return true;
}

static bool refill_ready(WcnState *s)
{
    LmacRing *r = refill_ring(s);

    return r && r->size && r->esize == 2 && wcn_dma_le32(s, r->hp_addr) != r->tp;
}

/* where the fields both drivers read are, in the descriptor in front of each received packet */
typedef struct RxLayout {
    uint16_t size, msdu_end, attn, msdu_start, mpdu_start, mpdu_end, hdr_tag;
    uint16_t me_info2, me_info4, ms_info1, mp_info1, mp_info2, mp_pn, mp_peer, mp_info6;
    uint32_t first, last;
    uint8_t tid_shift;
} RxLayout;

static const RxLayout rx_ipq8074 = {
    .size = 384, .msdu_end = 4, .attn = 76, .msdu_start = 92, .mpdu_start = 132, .mpdu_end = 232, .hdr_tag = 256,
    .me_info2 = 20, .me_info4 = 0, .ms_info1 = 4, .mp_info1 = 8, .mp_info2 = 12, .mp_pn = 16, .mp_peer = 6,
    .mp_info6 = 52, .first = 1u << 14, .last = 1u << 15, .tid_shift = 14,
};
static const RxLayout rx_wcn6855 = {
    .size = 392, .msdu_end = 4, .attn = 84, .msdu_start = 100, .mpdu_start = 144, .mpdu_end = 240, .hdr_tag = 264,
    .me_info2 = 40, .me_info4 = 20, .ms_info1 = 4, .mp_info1 = 44, .mp_info2 = 28, .mp_pn = 12, .mp_peer = 42,
    .mp_info6 = 52, .first = 1u << 28, .last = 1u << 29, .tid_shift = 15,
};

#define HDR_LEN         24              /* the access point's data frames carry no QoS field */

static uint64_t air_pn(const WcnAir *a)
{
    const uint8_t *iv = a->f + anx_ap_header_len(a->f);

    return iv[0] | iv[1] << 8 | (uint64_t)iv[4] << 16 | (uint64_t)iv[5] << 24 | (uint64_t)iv[6] << 32 |
           (uint64_t)iv[7] << 40;
}

static unsigned air_tid(const WcnAir *a)
{
    return anx_ap_header_len(a->f) == 26 ? a->f[24] & 15 : TID_NON_QOS;
}

/*
 * The reorder block's part, for a frame to the client alone: true to hand it on.  With a queue for its TID the chip
 * drops what was received already and, when told to look at packet numbers, what is replayed.  Without one it does
 * neither, and the frame leaves by the exception ring (*ERR).
 */
static bool reorder(WcnState *s, WcnPeer *peer, const WcnAir *a, bool *err)
{
    unsigned tid = air_tid(a);
    WcnQueue *q = &peer->q[tid];
    uint16_t seq = lduw_le_p(a->f + 22) >> 4;

    *err = !q->valid;
    if (*err) {
        if (!s->fw.said_tid) {
            s->fw.said_tid = true;
            qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: rx: no reorder queue for TID %u%s: they leave by "
                          "the exception ring, with no check for repeats and replays\n", tid,
                          tid == TID_NON_QOS ? " (frames without QoS)" : "");
        }
        return true;
    }
    if ((a->f[1] & 8) && q->seq == seq) {
        DBG(s, "rx: repeated frame %u dropped by the reorder block", seq);
        return false;
    }
    q->seq = seq;
    if (a->protect) {
        uint64_t pn = air_pn(a);

        if (q->pn_check && pn <= q->pn) {
            DBG(s, "rx: replayed packet number %" PRIu64 " dropped by the reorder block", pn);
            return false;
        }
        if (!q->pn_check && pn <= q->pn) {
            qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: rx: a replayed frame goes to the host: the packet number check of "
                          "TID %u is not on\n", tid);
        }
        q->pn = MAX(q->pn, pn);
    }
    return true;
}

static void air_set(WcnAir *to, const WcnAir *from)
{
    g_free(to->f);
    *to = *from;
    to->f = from->f ? g_memdup2(from->f, from->len) : NULL;
}

/* one data frame from the air: descriptor, "native Wi-Fi" header, LLC and payload */
static bool rx_air(WcnState *s, const WcnAir *a)
{
    WcnFw *f = &s->fw;
    const RxLayout *l = is_6855(s) ? &rx_wcn6855 : &rx_ipq8074;
    Ring *reo = wcn_ring_find(s, RT_REO2SW, 0), *wbm = wcn_ring_find(s, RT_WBM2SW, 3);
    const uint8_t *air = a->f;
    bool group = a->group, protect = a->protect, err = false;
    uint8_t buf[2048] = { 0 }, e[8], rd[64] = { 0 };
    uint64_t addr;
    size_t n = a->len, hdr = anx_ap_header_len(air), body, mlen;
    bool qos = hdr == 26;
    WcnPeer *peer = f->bss ? peer_find(s, f->bss->bssid) : NULL;
    uint32_t v;
    uint16_t seq = lduw_le_p(air + 22) >> 4;

    if (!peer || !reo || !wcn_ring_room(reo) || !wbm || !wcn_ring_room(wbm) || !refill_ready(s)) {
        return false;
    }
    body = hdr + (protect ? 8 : 0);
    mlen = HDR_LEN + n - body - (protect ? 8 : 0);
    if (l->size + mlen > sizeof(buf) || (!group && !reorder(s, peer, a, &err))) {
        return true;
    }

    stl_le_p(buf + l->msdu_end - 4, 210 << 1);
    stl_le_p(buf + l->attn - 4, 211 << 1);
    stl_le_p(buf + l->msdu_start - 4, 209 << 1);
    stl_le_p(buf + l->mpdu_start - 4, 207 << 1);
    stl_le_p(buf + l->mpdu_end - 4, 208 << 1);
    stl_le_p(buf + l->hdr_tag, 214 << 1);

    stl_le_p(buf + l->msdu_end + l->me_info2, l->first | l->last | (group && !l->me_info4 ? 1u << 25 : 0));
    if (l->me_info4) {
        stl_le_p(buf + l->msdu_end + l->me_info4, 1u << 12 | 1u << 13 | (group ? 1u << 9 : 0));
    }
    stl_le_p(buf + l->attn + 4, 1 | (group ? 1u << 2 : 0) | 1u << 6 | (protect ? 1u << 24 : 0));
    stl_le_p(buf + l->attn + 8, (group ? 1u << 8 : 0) | 1u << 31);
    stl_le_p(buf + l->msdu_start + l->ms_info1, mlen);
    stl_le_p(buf + l->msdu_start + 8, 1 << 8 | (group ? 1u << 16 : 0));         /* decapsulation: native Wi-Fi */
    stl_le_p(buf + l->msdu_start + 20, (uint8_t)(f->bss->rssi - NOISE_FLOOR) | 1u << 24);
    stl_le_p(buf + l->msdu_start + 28, f->bss->channel | ap_freq(s, f->bss) << 16);
    v = 0x5f | 1u << 16 | (uint32_t)seq << 20;          /* which header fields are valid; from the AP */
    if (protect) {
        v |= 1u << 9 | 1u << 18;
    }
    if (qos) {
        v |= 1u << 7;
    }
    stl_le_p(buf + l->mpdu_start + l->mp_info1, v);
    stl_le_p(buf + l->mpdu_start + l->mp_info2, (protect ? ENC_CCMP_128 : ENC_OPEN) << 2 |
             (qos ? (uint32_t)(air[24] & 15) << (l->me_info4 ? 15 : 14) : 0));
    stw_le_p(buf + l->mpdu_start + l->mp_peer, peer->id);
    if (protect) {
        const uint8_t *iv = air + hdr;

        stl_le_p(buf + l->mpdu_start + l->mp_pn, iv[0] | iv[1] << 8 | iv[4] << 16 | (uint32_t)iv[5] << 24);
        stl_le_p(buf + l->mpdu_start + l->mp_pn + 4, iv[6] | iv[7] << 8);
    }
    stl_le_p(buf + l->mpdu_start + l->mp_info6, (mlen & 0x3fff) | 1u << 14 | (group ? 1u << 15 : 0) |
             (qos ? 0 : 1u << 19));
    memcpy(buf + l->mpdu_start + 56, air, 24);          /* frame control, duration, addresses, sequence */
    memcpy(buf + l->hdr_tag + 8, air, MIN(n, 120));     /* the header as it was on the air, and what follows it */

    memcpy(buf + l->size, air, HDR_LEN);
    buf[l->size] &= ~0x80;                              /* "native Wi-Fi" has no QoS field */
    memcpy(buf + l->size + HDR_LEN, air + body, mlen - HDR_LEN);

    refill_get(s, e);
    addr = ldl_le_p(e) | (uint64_t)(ldl_le_p(e + 4) & 0xff) << 32;
    pci_dma_write(PCI_DEVICE(s), addr, buf, l->size + mlen);

    memcpy(rd, e, 8);
    if (err) {                                  /* from the reorder block; pushed for an error: no queue (code 0) */
        stl_le_p(rd + 8, 2);
        stl_le_p(rd + 16, 1u << 9 | 1u << 10);
        wcn_ring_add(s, wbm, rd);
        f->rx_frames++;
        return true;
    }
    stl_le_p(rd + 8, 1 | (uint32_t)seq << 8 | (protect ? 1u << 24 : 0) | (group ? 1u << 28 : 0));
    stl_le_p(rd + 12, peer->id);
    stl_le_p(rd + 16, 3 | (uint32_t)mlen << 3 | (group ? 1u << 26 : 0));
    stl_le_p(rd + 28, 1u << 9);                 /* pushed because it was routed here, TID 0 */
    wcn_ring_add(s, reo, rd);
    f->rx_frames++;
    return true;
}

/* one network packet from the access point */
static bool rx_deliver(WcnState *s, const uint8_t *eth, size_t len)
{
    WcnFw *f = &s->fw;
    bool protect = anx_ap_port_open(&f->link) && f->link.ap && f->link.ap->password;
    g_autofree uint8_t *air = NULL;
    WcnAir a = { .group = eth[0] & 1, .protect = protect };
    WcnPeer *peer = f->bss ? peer_find(s, f->bss->bssid) : NULL;

    if (!peer || !refill_ready(s)) {
        return false;
    }
    if (protect) {
        const uint8_t *k = a.group ? f->gtk[f->link.gtk_idx & 3] : peer->key;

        if (a.group ? !f->has_gtk[f->link.gtk_idx & 3] || memcmp(k, f->link.gtk, 16) :
                      !peer->has_key || memcmp(k, anx_ap_tk(&f->link), 16)) {
            DBG(s, "rx: a %s frame the client has no key for, dropped", a.group ? "group" : "pairwise");
            f->rx_dropped++;
            return true;
        }
    }
    a.f = air = g_malloc(len + ANX_AP_DATA_ROOM + 16);
    a.len = anx_ap_data_frame(&f->link, eth, len, protect, true, air);
    if (!a.len) {
        return true;
    }
    if (!rx_air(s, &a)) {
        /* (the packet number is used up: the next try takes the next) */
        return false;
    }
    if (!a.group) {
        f->redo = anx_ap_retry(air);            /* the same frame again, marked as a retry */
        air_set(&f->last, &a);
        f->since_old++;
    }
    return true;
}

static void rx_queue(WcnState *s, const uint8_t *eth, size_t len)
{
    if (g_queue_get_length(&s->fw.rx) >= 512) {
        s->fw.rx_dropped++;
        return;
    }
    g_queue_push_tail(&s->fw.rx, g_bytes_new(eth, len));
    wcn_kick(s);
}

/* four repeats of a key agreement message without an answer: the access point lets the client go */
static void ap_gone(void *opaque, uint16_t reason)
{
    WcnState *s = opaque;
    uint8_t out[ANX_AP_MGMT_MAX];

    if (s->fw.bss) {
        mgmt_rx(s, s->fw.bss, out, anx_ap_deauth(s->fw.bss, s->fw.link.sta, reason, out));
    }
}

static void ap_send_eapol(void *opaque, const uint8_t *eapol, size_t len)
{
    WcnState *s = opaque;
    g_autofree uint8_t *eth = g_malloc(14 + len);

    memcpy(eth, s->fw.link.sta, 6);
    memcpy(eth + 6, s->fw.bss->bssid, 6);
    stw_be_p(eth + 12, 0x888e);
    memcpy(eth + 14, eapol, len);
    DBG(s, "ap: %zu bytes of EAPOL to the client", len);
    rx_queue(s, eth, 14 + len);
}

/* what the client sent: an 802.11 frame in clear, or already a network packet */
static void ap_rx_data(WcnState *s, uint8_t *f, size_t len, uint32_t encap, uint32_t encrypt, bool csum)
{
    WcnFw *fw = &s->fw;
    g_autofree uint8_t *eth = g_malloc(len + 64);
    size_t n;
    WcnPeer *peer;

    if (!fw->associated || !ap_heard(s, fw->bss) || fw->link.state < 0 || len < 14) {
        return;
    }
    peer = peer_find(s, fw->bss->bssid);
    if (encap == 2) {
        memcpy(eth, f, len);
        n = len;
    } else {
        bool prot = f[1] & 0x40;

        /* the encryption type counts in raw mode only: with native Wi-Fi the peer's key decides */
        if (prot && ((encap == 0 && encrypt != ENC_CCMP_128) || !peer || !peer->has_key ||
                     memcmp(peer->key, anx_ap_tk(&fw->link), 16))) {
            DBG(s, "ap: protected frame it cannot decrypt (encryption type %u, %s)", encrypt,
                !peer ? "no peer" : !peer->has_key ? "no key" : "key not the agreed one");
            return;
        }
        /*
         * Both drivers mark every data frame once the pairwise key is in (EAPOL may still be on its way from before).
         * Whether the firmware goes by the mark or by the key alone is not known: take the worse case, in which an
         * unmarked frame goes out in clear and the access point throws it away.
         */
        if (!prot && peer && peer->has_key && fw->bss->password && len >= 32 && lduw_be_p(f + 30) != 0x888e) {
            if (!fw->said_clear) {
                fw->said_clear = true;
                qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: tx: a data frame on a link with keys is not marked "
                              "\"protected\" (frame control 0x%04x)\n", lduw_le_p(f));
            }
            return;
        }
        f[1] &= ~0x40;                  /* the chip encrypts after this point, the access point decrypts */
        n = anx_ap_data_to_eth(&fw->link, f, len, false, eth);
        if (n < 14) {
            return;
        }
    }
    if (lduw_be_p(eth + 12) == 0x888e) {
        int r = anx_ap_eapol(&fw->link, eth + 14, n - 14);

        DBG(s, "ap: %zu bytes of EAPOL from the client: %s", n - 14, r > 0 ? "keys agreed" : r < 0 ? "refused" :
            "go on");
        if (r < 0) {
            uint8_t out[ANX_AP_MGMT_MAX];

            mgmt_rx(s, fw->bss, out, anx_ap_deauth(fw->bss, fw->link.sta, 15, out));
        }
        return;
    }
    if (fw->bss->password && !anx_ap_port_open(&fw->link)) {
        return;
    }
    if (csum) {
        net_checksum_calculate(eth, n, CSUM_ALL);
    }
    fw->tx_frames++;
    if (anx_ap_echoes(eth)) {      /* the access point sends it on to its other clients, so we hear it as well */
        rx_queue(s, eth, n);
    }
    qemu_send_packet(qemu_get_queue(s->nic), eth, n);
}

static void tcl_run(WcnState *s, Ring *r)
{
    uint8_t d[64];

    while (wcn_ring_pending(r)) {
        uint32_t ba1, i0, i1, len, rbm;
        uint64_t addr;
        Ring *wbm;
        uint8_t c[32] = { 0 };

        /* where completions go decides whether this can be taken now */
        pci_dma_read(PCI_DEVICE(s), r->base + r->tp * 4ull, d, MIN(r->esize * 4, sizeof(d)));
        ba1 = ldl_le_p(d + 8);
        rbm = (ba1 >> 8) & 7;
        wbm = rbm >= 3 ? wcn_ring_find(s, RT_WBM2SW, rbm - 3) : NULL;
        if (wbm && wbm->enabled && !wcn_ring_room(wbm)) {
            break;
        }
        wcn_ring_get(s, r, d);
        i0 = ldl_le_p(d + 12);
        i1 = ldl_le_p(d + 16);
        addr = ldl_le_p(d + 4) | (uint64_t)(ba1 & 0xff) << 32;
        len = i1 & 0xffff;
        if (i0 & 1) {
            qemu_log_mask(LOG_UNIMP, "wcn6855: TCL extension descriptor\n");
        } else if (len && len <= 4096) {
            g_autofree uint8_t *f = g_malloc(len);

            pci_dma_read(PCI_DEVICE(s), addr + ((i1 >> 23) & 0x1ff), f, len);
            if (wcn_tr_more(s, TR_RING | (r - s->rings) | 1u << 16)) {
                wcn_tr_bytes(s, "air > data frame's first bytes", f, MIN(len, 64));
            }
            ap_rx_data(s, f, len, (i0 >> 2) & 3, (i0 >> 4) & 0xf, (i1 >> 16) & 0x1f);
        }
        if (wbm && wbm->enabled) {
            WcnPeer *peer = s->fw.bss ? peer_find(s, s->fw.bss->bssid) : NULL;

            memcpy(c, d + 4, 8);                /* the buffer, back to the host; released by TQM, acknowledged */
            stl_le_p(c + 12, 1u << 24);
            if (s->tx_fail && ++s->fw.tx_tries % s->tx_fail == 0) {
                stl_le_p(c + 8, 1u << 13);      /* given up after the retries: "frame removed" */
            }
            stl_le_p(c + 16, (uint8_t)(s->fw.bss ? s->fw.bss->rssi - (svc(s, SVC_DB2DBM) ? 0 : NOISE_FLOOR) : 0) |
                     1u << 8 | 1u << 9 | 1u << 10);
            stl_le_p(c + 28, peer ? peer->id : 0);
            wcn_ring_add(s, wbm, c);
        }
    }
}

/*
 * The reorder block's commands.  Nothing is reordered here, so there is nothing to change, flush or count; the host
 * frees its queue descriptors when each command's status comes back.
 */
static void reo_cmd_run(WcnState *s)
{
    Ring *cmd = wcn_ring_find(s, RT_REO_CMD, 0), *st = wcn_ring_find(s, RT_REO_STATUS, 0);
    uint8_t d[256], e[256];

    if (!cmd || !cmd->enabled || cmd->esize * 4 > sizeof(d) || !st || st->esize * 4 > sizeof(e)) {
        return;
    }
    while (wcn_ring_pending(cmd) && (!st->enabled || wcn_ring_room(st))) {
        uint32_t tag, info, status;

        wcn_ring_get(s, cmd, d);
        tag = (ldl_le_p(d) >> 1) & 0x1ff;
        info = ldl_le_p(d + 4);
        if (tag == 419) {                               /* a queue's packet number check, on or off */
            uint64_t a = ldl_le_p(d + 8) | (uint64_t)(ldl_le_p(d + 12) & 0xff) << 32;

            for (int i = 0; i < WCN_MAX_PEERS * (TID_NON_QOS + 1); i++) {
                WcnQueue *q = &s->fw.peer[i / (TID_NON_QOS + 1)].q[i % (TID_NON_QOS + 1)];

                if (q->valid && q->addr == a && (ldl_le_p(d + 12) & 1u << 19)) {
                    q->pn_check = ldl_le_p(d + 16) & 1u << 27;
                    q->pn = 0;
                }
            }
        }
        status = tag == 419 ? 153 :                     /* update a queue */
                 tag >= 306 && tag <= 309 ? tag + 5 :   /* statistics, flush a queue or the cache, unblock */
                 tag == 341 ? 342 : 0;                  /* flush the timeout list */
        if (!(info & 0x10000) || !status || !st->enabled) {
            continue;
        }
        memset(e, 0, sizeof(e));
        stl_le_p(e, status << 1 | (uint32_t)(st->esize * 4 - 4) << 10);
        stl_le_p(e + 4, info & 0xffff);                 /* the command's number; carried out */
        stl_le_p(e + 8, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
        wcn_ring_add(s, st, e);
    }
}

/* rings the host only gives things back through: taken and forgotten */
static void drain(WcnState *s, RingType t)
{
    Ring *r = wcn_ring_find(s, t, 0);
    uint8_t d[256];

    while (r && r->enabled && r->esize * 4 <= sizeof(d) && wcn_ring_pending(r)) {
        wcn_ring_get(s, r, d);
    }
}

void wcn_data_run(WcnState *s)
{
    GBytes *b;
    bool room = false;

    reo_cmd_run(s);
    drain(s, RT_SW2WBM);
    drain(s, RT_SW2REO);
    drain(s, RT_TCL_CMD);

    for (int i = 0; i < 3; i++) {
        Ring *r = wcn_ring_find(s, RT_SW2TCL, i);

        if (r && r->enabled) {
            tcl_run(s, r);
        }
    }
    while ((b = g_queue_peek_head(&s->fw.rx)) || s->fw.redo) {
        const uint8_t *p;
        gsize n;

        if (s->fw.redo) {
            if (!rx_air(s, &s->fw.last)) {
                timer_mod(s->fw.refill_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 200);
                break;
            }
            s->fw.redo = false;
            continue;
        }
        if (s->fw.old.f && s->fw.since_old >= 20) {     /* somebody sends an old frame again, newly numbered */
            s->fw.old.f[1] &= ~8;
            stw_le_p(s->fw.old.f + 22, lduw_le_p(s->fw.last.f + 22) + (1 << 4));
            if (rx_air(s, &s->fw.old)) {
                air_set(&s->fw.old, &(WcnAir) { 0 });
            }
        }
        p = g_bytes_get_data(b, &n);
        if (s->fw.associated && s->fw.up && !rx_deliver(s, p, n)) {
            /* no buffer: the host refills through memory alone, so look again in a moment */
            timer_mod(s->fw.refill_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + 200);
            break;
        }
        g_bytes_unref(g_queue_pop_head(&s->fw.rx));
        room = true;
    }
    if (room && s->nic) {
        qemu_flush_queued_packets(qemu_get_queue(s->nic));
    }
}

bool wcn_net_can_receive(NetClientState *nc)
{
    WcnState *s = qemu_get_nic_opaque(nc);

    return g_queue_get_length(&s->fw.rx) < 256;
}

ssize_t wcn_net_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    WcnState *s = qemu_get_nic_opaque(nc);
    WcnFw *f = &s->fw;

    if (!f->associated || !f->up || !f->bss || ap_is_off(s, f->bss) || size < 14 || size > 1514 ||
        (f->bss->password && !anx_ap_port_open(&f->link)) || (!(buf[0] & 1) && memcmp(buf, f->link.sta, 6))) {
        return size;
    }
    rx_queue(s, buf, size);
    return size;
}

/* ------------------------------------------------------------------ timers */

static void refill_tick(void *opaque)
{
    wcn_kick(opaque);
}

/* the interface has had two seconds: do its settings fit the access point's beacons? */
static void link_check(WcnState *s)
{
    WcnFw *f = &s->fw;
    uint8_t out[ANX_AP_MGMT_MAX];
    int ch = f->bss->channel;
    const WcnRule *r;
    uint16_t cap;
    uint32_t want;

    anx_ap_probe_response(f->bss, f->vdev_mac, out);
    cap = lduw_le_p(out + 34);
#define CHECK(param, expect, what) do { \
        want = (expect); \
        if (f->vparam_set[param] ? f->vparam[param] != want : want != 0) { \
            qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: associated, and " what " is %s0x%x, not 0x%x\n", \
                          f->vparam_set[param] ? "" : "not set, ", f->vparam[param], want); \
        } \
    } while (0)
    CHECK(VDEV_SLOT_TIME, ch > 14 || (cap & 0x400) ? 2 : 1, "the slot time (1 long, 2 short)");
    /* the lowest basic rate: 1 Mbit/s 802.11b, or 6 or 12 Mbit/s OFDM */
    CHECK(VDEV_MGMT_RATE, s->ap_opts.no_low_rates ? 0x10000002 : ch > 14 ? 0x10000003 : 0x10000103, "the rate of management frames");
    CHECK(VDEV_DTIM_PERIOD, s->dtim, "the DTIM period");
    if (ch <= 14) {
        CHECK(VDEV_PROTECTION_MODE, s->erp ? !!(s->erp & 2) : anx_ap_protection(f->bss), "the 802.11b protection");
        CHECK(VDEV_PREAMBLE, s->erp & 4 ? 1 : 2, "the preamble (1 long, 2 short)");
    }
#undef CHECK
    r = rule_for(s, ap_freq(s, f->bss));
    want = f->tx_limit[ch > 14];
    want = want ?: HW_POWER;            /* (the host need not say what the chip does anyway) */
    if (r && want > r->dbm * 2) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn6855: associated, and the transmit power limit is %u half dBm, where the rules "
                      "allow %u dBm\n", want, r->dbm);
    }
}

static void beacon_tick(void *opaque)
{
    WcnState *s = opaque;
    WcnFw *f = &s->fw;
    uint8_t out[ANX_AP_MGMT_MAX];

    if (!f->up || !f->bss || !f->associated) {
        return;
    }
    if (!ap_heard(s, f->bss)) {
        if (++f->missed == 20) {                /* about two seconds without one */
            uint32_t w[3] = { f->vdev_id, 2, 0 };

            DBG(s, "beacons missed");
            wmi_simple(s, WMI_ROAM_EVENTID, TAG_ROAM_EVENT, w, 3);
        }
    } else {
        f->missed = 0;
        size_t n = anx_ap_beacon(f->bss, out);

        if (f->beacons++ % 10 == 0 || s->fw.csa_left) {     /* the firmware need not pass on every one */
            mgmt_rx(s, f->bss, out, n);
        }
        s->fw.csa_left -= !!s->fw.csa_left;
        if (f->beacons == 20) {
            link_check(s);
        }
    }
    timer_mod(f->beacon_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 102);
}

/* the driver has set the link up: the access point starts the key agreement */
static void link_tick(void *opaque)
{
    WcnState *s = opaque;

    if (s->fw.associated && s->fw.bss && s->fw.link.state == 0) {
        uint8_t sta[6];

        memcpy(sta, s->fw.link.sta, 6);
        anx_ap_link_start(&s->fw.link, s->fw.bss, sta, ap_send_eapol, s);
        s->fw.link.gone = ap_gone;
    }
}

static void cc_tick(void *opaque)
{
    country_found(opaque);
}

void wcn_fw_create(WcnState *s)
{
    s->fw.ext2_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, ext2_tick, s);
    s->fw.cc_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, cc_tick, s);
    s->fw.scan_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, scan_tick, s);
    s->fw.beacon_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, beacon_tick, s);
    s->fw.link_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, link_tick, s);
    s->fw.refill_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, refill_tick, s);
    g_queue_init(&s->fw.rx);
}

void wcn_fw_destroy(WcnState *s)
{
    timer_free(s->fw.ext2_timer);
    timer_free(s->fw.cc_timer);
    timer_free(s->fw.scan_timer);
    timer_free(s->fw.beacon_timer);
    timer_free(s->fw.link_timer);
    timer_free(s->fw.refill_timer);
}

void wcn_fw_init(WcnState *s)
{
    memcpy(s->fw.mac, s->conf.macaddr.a, 6);
}

void wcn_fw_stop(WcnState *s)
{
    WcnFw *f = &s->fw;

    if (f->scan_timer) {
        timer_del(f->scan_timer);
        timer_del(f->beacon_timer);
        timer_del(f->refill_timer);
        timer_del(f->ext2_timer);
        timer_del(f->cc_timer);
        link_drop(s);
    }
    g_queue_clear_full(&f->rx, (GDestroyNotify)g_bytes_unref);
    air_set(&f->last, &(WcnAir) { 0 });
    air_set(&f->old, &(WcnAir) { 0 });
    f->redo = false;
    memset(f->vparam_set, 0, sizeof(f->vparam_set));
    memset(f->tx_limit, 0, sizeof(f->tx_limit));
    if (f->ext2) {
        g_byte_array_unref(f->ext2);
        f->ext2 = NULL;
    }
    f->scan_11d = false;
    f->vdev = f->up = f->scanning = f->associated = false;
    f->bss = NULL;
    memset(f->peer, 0, sizeof(f->peer));
    memset(f->has_gtk, 0, sizeof(f->has_gtk));
}

/* run-time aids */

/* an old frame of this link is sent again later, as somebody who recorded it would */
void wcn_fw_replay(WcnState *s)
{
    air_set(&s->fw.old, &s->fw.last);
    s->fw.since_old = 0;
}

/* the access point announces that it moves to channel s->csa, in ten beacons' time */
void wcn_fw_csa(WcnState *s)
{
    if (s->fw.associated && s->csa) {
        s->fw.csa_left = 10;
        anx_ap_switch_channel(s->fw.bss, s->csa, 10);
    }
}
