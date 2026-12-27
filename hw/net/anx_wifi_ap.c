/*
 * Written by the same author for an earlier QEMU Wi-Fi model and reused here, unchanged except
 * for the group key handshake (anx_ap_group_rekey, state 4), added for the AX200 model's gtk-rekey, the
 * pairwise rekey (anx_ap_pairwise_rekey, the rekey flag), added for its ptk-rekey, and
 * a third access point (a second BSS of "anathema") that the AX200 model shows only with roam-ap=on, and a
 * fourth (open, 5 GHz, OFDM rates) only with ap5=on, and a fifth (open, hidden name) only with hidden-ap=on.
 * Since then made to behave as real ones do (AnxAPOptions): they number their frames, send one twice now and then,
 * say a message of the key agreement again when no answer comes, send a client's broadcasts back to it, read the
 * association request before they accept it, and can do WMM, long beacons, no low rates and a channel switch.
 * The access points the emulated Wi-Fi chips find.
 *
 * Two networks: "anathema" with the password "anathema" (WPA2 with AES: RSN, pairwise and
 * group cipher CCMP, key management PSK), and "anathema-open", open.  Most chips modelled here
 * do the radio's work themselves and hand the system plain network packets, so nothing is
 * encrypted; but the key agreement runs between the guest's wpa_supplicant and the access
 * point, as EAPOL packets, and a program that asks for a Wi-Fi password gets a true answer:
 * the right one joins, a wrong one fails in the second message's check sum and the access
 * point lets the client go, as a real one does.  For a chip that leaves the 802.11 frames to
 * the system the end of this file has the access point's frames, and CCMP.
 *
 * IEEE 802.11-2016, 12.7 (the 4-way handshake, the key hierarchy) and RFC 3394 (the wrapping
 * of the group key).  HMAC-SHA1 from GLib, AES from QEMU's own.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/guest-random.h"
#include "qemu/timer.h"
#include "crypto/aes.h"
#include "migration/qemu-file-types.h"
#include "qemu/log.h"
#include "anx_wifi_ap.h"

static AnxAPOptions opt = { .wmm = true, .echo = true, .retry_every = 64 };

/* what an access point keeps beside its description */
static struct {
    uint16_t seq, seq_qos;          /* sequence numbers of the frames it sends */
    uint32_t beacons;               /* for the DTIM count */
    uint8_t switch_to;              /* a channel switch under way: the channel, and the beacons until then */
    unsigned switch_in;
    /* the client's association request */
    uint8_t sta[6];
    bool qos;
    uint8_t rsn[2 + 255];
    size_t rsn_len;
} ap_state[ANX_AP_ALL];

static AnxAP aps[ANX_AP_ALL] = {
    /* BSSIDs: locally administered, then "anat" and an index */
    { .ssid = "anathema-open", .bssid = { 0x02, 0x61, 0x6e, 0x61, 0x74, 0x02 }, .channel = 6, .rssi = -40 },
    { .ssid = "anathema", .password = "anathema",
      .bssid = { 0x02, 0x61, 0x6e, 0x61, 0x74, 0x03 }, .channel = 11, .rssi = -48 },
    /* a second access point of the WPA2 network, weaker, for roaming tests (AX200 model: roam-ap) */
    { .ssid = "anathema", .password = "anathema",
      .bssid = { 0x02, 0x61, 0x6e, 0x61, 0x74, 0x04 }, .channel = 1, .rssi = -60 },
    /* an open network on 5 GHz (AX200 model: ap5) */
    { .ssid = "anathema-5g", .bssid = { 0x02, 0x61, 0x6e, 0x61, 0x74, 0x05 }, .channel = 36, .rssi = -52 },
    /* an open network that hides its name (AX200 model: hidden-ap) */
    { .ssid = "anathema-hidden", .bssid = { 0x02, 0x61, 0x6e, 0x61, 0x74, 0x06 }, .channel = 6, .rssi = -45,
      .hidden = true },
    /* from here on only for chip models that ask for them (ANX_AP_ALL): WPA2 on 5 GHz, and one on 6 GHz (primary
     * scanning channel 37) that wants SAE, as 6 GHz demands: it can be seen, its key agreement is not modelled */
    { .ssid = "qemu-test-5g-wpa", .password = "qemu-test",
      .bssid = { 0x02, 0x51, 0x45, 0x4d, 0x55, 0x07 }, .channel = 36, .rssi = -50 },
    { .ssid = "qemu-test-6g", .password = "qemu-test", .bssid = { 0x02, 0x51, 0x45, 0x4d, 0x55, 0x08 }, .channel = 37,
      .rssi = -55, .band6 = true },
};
static bool aps_ready;

/* the RSN element: capabilities with room for 16 replay counters, as most access points say, so it is not the same as
 * the client's and a client that compares message 3 with its own element is found out */
static const uint8_t rsn_ie[] = { 0x30, 0x14, 0x01, 0x00,
                                  0x00, 0x0f, 0xac, 0x04,               /* group: CCMP */
                                  0x01, 0x00, 0x00, 0x0f, 0xac, 0x04,   /* pairwise: CCMP */
                                  0x01, 0x00, 0x00, 0x0f, 0xac, 0x02,   /* key management: PSK */
                                  0x0c, 0x00 };

/* the same for SAE, with management frame protection required (6 GHz) */
static const uint8_t rsn_sae_ie[] = { 0x30, 0x14, 0x01, 0x00, 0x00, 0x0f, 0xac, 0x04, 0x01, 0x00, 0x00, 0x0f, 0xac, 0x04,
                                      0x01, 0x00, 0x00, 0x0f, 0xac, 0x08, 0xcc, 0x00 };
/*
 * What a 6 GHz beacon carries instead of the HT and VHT elements: HE capabilities (two streams, 20 to 80 MHz), HE
 * operation with the 6 GHz part (primary channel, 20 MHz), the 6 GHz band capabilities; and "hash to element only".
 */
static const uint8_t he_cap_ie[] = { 255, 22, 35, 0x01, 0, 0, 0, 0, 0, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                     0xfa, 0xff, 0xfa, 0xff };
static const uint8_t he_oper_ie[] = { 255, 12, 36, 0, 0, 0x02, 1, 0xfc, 0xff, 0 /* primary */, 0, 0 /* centre */, 0, 6 };
static const uint8_t he_6g_ie[] = { 255, 3, 59, 0, 0 };
static const uint8_t rsnx_ie[] = { 244, 1, 0x20 };

void anx_ap_options(const AnxAPOptions *o)
{
    opt = *o;
}

static int ap_index(const AnxAP *ap)
{
    return ap - aps;
}

static uint16_t ap_next_seq(const AnxAP *ap, bool qos)
{
    uint16_t *n = qos ? &ap_state[ap_index(ap)].seq_qos : &ap_state[ap_index(ap)].seq;
    uint16_t v = *n;

    *n = (v + 1) & 0xfff;
    return v << 4;
}

static void hmac_sha1(const uint8_t *key, size_t klen, const uint8_t *a, size_t alen,
                      const uint8_t *b, size_t blen, uint8_t out[20])
{
    GHmac *h = g_hmac_new(G_CHECKSUM_SHA1, key, klen);
    gsize n = 20;

    g_hmac_update(h, a, alen);
    if (blen) {
        g_hmac_update(h, b, blen);
    }
    g_hmac_get_digest(h, out, &n);
    g_hmac_unref(h);
}

/* PBKDF2 with HMAC-SHA1, 4096 rounds: the password and the network's name make the key */
static void pmk_from_password(const char *password, const char *ssid, uint8_t pmk[32])
{
    uint8_t out[40];
    int block, i, j;

    for (block = 1; block <= 2; block++) {
        uint8_t u[20], t[20], index[4];

        stl_be_p(index, block);
        hmac_sha1((const uint8_t *)password, strlen(password), (const uint8_t *)ssid, strlen(ssid), index, 4, u);
        memcpy(t, u, 20);
        for (i = 1; i < 4096; i++) {
            hmac_sha1((const uint8_t *)password, strlen(password), u, 20, NULL, 0, u);
            for (j = 0; j < 20; j++) {
                t[j] ^= u[j];
            }
        }
        memcpy(out + (block - 1) * 20, t, 20);
    }
    memcpy(pmk, out, 32);
}

static void aps_init(void)
{
    int i;

    if (!aps_ready) {
        for (i = 0; i < ANX_AP_ALL; i++) {
            if (aps[i].password) {
                pmk_from_password(aps[i].password, aps[i].ssid, aps[i].pmk);
            }
        }
        aps_ready = true;
    }
}

const AnxAP *anx_ap(int n)
{
    aps_init();
    return n >= 0 && n < ANX_AP_ALL ? &aps[n] : NULL;
}

const AnxAP *anx_ap_by_bssid(const uint8_t *bssid)
{
    int i;

    for (i = 0; i < ANX_AP_ALL; i++) {
        if (!memcmp(aps[i].bssid, bssid, 6)) {
            return anx_ap(i);
        }
    }
    return NULL;
}

const AnxAP *anx_ap_by_ssid(const uint8_t *ssid, size_t len)
{
    int i;

    for (i = 0; i < ANX_AP_ALL; i++) {
        if (strlen(aps[i].ssid) == len && !memcmp(aps[i].ssid, ssid, len)) {
            return anx_ap(i);
        }
    }
    return NULL;
}

uint16_t anx_ap_capability(const AnxAP *ap)
{
    /* an access point, short slots; "privacy", short preambles on 2.4 GHz, QoS */
    return 0x0401 | (ap->password ? 0x0010 : 0) | (ap->channel <= 14 ? 0x0020 : 0) | (opt.wmm ? 0x0200 : 0);
}

static size_t ap_ies(const AnxAP *ap, uint8_t *out, bool hide);

size_t anx_ap_ies(const AnxAP *ap, uint8_t *out)
{
    return ap_ies(ap, out, false);
}

/* the rates element; on 2.4 GHz the rest of the rates go in a second one (EXT) */
static const uint8_t *ap_rates(const AnxAP *ap, const uint8_t **ext)
{
    static const uint8_t rates[] = { 1, 8, 0x82, 0x84, 0x8b, 0x96, 0x24, 0x30, 0x48, 0x6c };
    static const uint8_t more[] = { 50, 4, 0x0c, 0x12, 0x18, 0x60 };
    /* 5 GHz: OFDM only, 6, 12 and 24 Mb/s basic */
    static const uint8_t rates5[] = { 1, 8, 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c };
    /* "minimum rate 12 Mb/s", as many networks are set up: 12 and 24 basic */
    static const uint8_t high[] = { 1, 6, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c };

    *ext = NULL;
    if (opt.no_low_rates) {
        return high;
    }
    if (ap->channel > 14) {
        return rates5;
    }
    *ext = more;
    return rates;
}

/* a group key has been in use for a while when a client gets it: its packet numbers are past 16 bits */
static uint64_t group_key_age(void)
{
    uint16_t r;

    qemu_guest_getrandom_nofail(&r, sizeof(r));
    return 0x12340000ULL + r;
}

static uint8_t *put(uint8_t *p, const uint8_t *ie)
{
    memcpy(p, ie, 2 + ie[1]);
    return p + 2 + ie[1];
}

static const uint8_t wmm_ie[] = { 0xdd, 24, 0x00, 0x50, 0xf2, 2, 1, 1, 0, 0,    /* WMM parameter element */
                                  0x03, 0xa4, 0x00, 0x00, 0x27, 0xa4, 0x00, 0x00,       /* best effort, background */
                                  0x42, 0x43, 0x5e, 0x00, 0x62, 0x32, 0x2f, 0x00 };     /* video, voice */

static size_t ap_ies(const AnxAP *ap, uint8_t *out, bool hide)
{
    const uint8_t *ext, *rates = ap_rates(ap, &ext);
    uint8_t *p = out;
    size_t n = hide ? 0 : strlen(ap->ssid);

    *p++ = 0; *p++ = n; memcpy(p, ap->ssid, n); p += n;
    p = put(p, rates);
    if (!ap->band6) {
        *p++ = 3; *p++ = 1; *p++ = ap->channel;
    }
    /* traffic indication: a DTIM every other beacon, nothing buffered */
    *p++ = 5; *p++ = 4; *p++ = ap_state[ap_index(ap)].beacons & 1; *p++ = 2; *p++ = 0; *p++ = 0;
    if (ap_state[ap_index(ap)].switch_in) {
        *p++ = 37; *p++ = 3; *p++ = 1; *p++ = ap_state[ap_index(ap)].switch_to; *p++ = ap_state[ap_index(ap)].switch_in;
    }
    if (ap->channel <= 14) {
        *p++ = 42; *p++ = 1; *p++ = opt.protect ? 3 : 0;        /* ERP: whether 802.11b stations are here */
    }
    if (ext) {
        p = put(p, ext);
    }
    if (opt.wmm) {
        p = put(p, wmm_ie);
    }
    if (opt.long_beacon) {
        for (int i = 0; i < 3; i++) {
            *p++ = 0xdd; *p++ = 198; *p++ = 0x02; *p++ = 0x61; *p++ = 0x6e; *p++ = i;
            memset(p, 0x5a, 194); p += 194;
        }
    }
    if (ap->band6) {
        p = put(p, rsn_sae_ie);
        p = put(p, rsnx_ie);
        p = put(p, he_cap_ie);
        p = put(p, he_oper_ie);
        p[-5] = p[-3] = ap->channel;
        p = put(p, he_6g_ie);
    } else if (ap->password) {
        memcpy(p, rsn_ie, sizeof(rsn_ie)); p += sizeof(rsn_ie);
    }
    return p - out;
}

void anx_ap_switch_channel(const AnxAP *ap, uint8_t channel, unsigned beacons)
{
    ap_state[ap_index(ap)].switch_to = channel;
    ap_state[ap_index(ap)].switch_in = MAX(beacons, 1);
}

bool anx_ap_hears_rate(const AnxAP *ap, unsigned rate)
{
    const uint8_t *ext, *rates = ap_rates(ap, &ext);
    unsigned lowest = 0xff;
    bool known = false;

    for (; rates; rates = ext, ext = NULL) {
        for (int i = 0; i < rates[1]; i++) {
            unsigned r = rates[2 + i] & 0x7f;

            known |= r == rate;
            if (rates[2 + i] & 0x80) {
                lowest = MIN(lowest, r);
            }
        }
    }
    return known && rate >= lowest;
}

bool anx_ap_is_basic(const AnxAP *ap, unsigned rate)
{
    const uint8_t *ext, *rates = ap_rates(ap, &ext);

    return memchr(rates + 2, rate | 0x80, rates[1]) != NULL;    /* (the second element has none) */
}

bool anx_ap_protection(const AnxAP *ap)
{
    return opt.protect && ap->channel <= 14;
}

static unsigned retry_n;            /* frames to clients counted for ap-retry-every */

bool anx_ap_retry(uint8_t *frame)
{
    if (!opt.retry_every || (frame[4] & 1) || ++retry_n % opt.retry_every) {
        return false;
    }
    frame[1] |= 0x08;
    return true;
}

bool anx_ap_echoes(const uint8_t *eth)
{
    return opt.echo && (eth[0] & 1);
}

static size_t ap_beacon(const AnxAP *ap, uint8_t *out, bool hide);

size_t anx_ap_beacon(const AnxAP *ap, uint8_t *out)
{
    size_t n = ap_beacon(ap, out, ap->hidden);
    int i = ap_index(ap);

    ap_state[i].beacons++;
    if (ap_state[i].switch_in && --ap_state[i].switch_in == 0) {
        aps[i].channel = ap_state[i].switch_to;
    }
    return n;
}

static size_t ap_beacon(const AnxAP *ap, uint8_t *out, bool hide)
{
    uint8_t *p = out;

    stw_le_p(p, 0x0080);                                /* a beacon */
    stw_le_p(p + 2, 0);
    memset(p + 4, 0xff, 6);
    memcpy(p + 10, ap->bssid, 6);
    memcpy(p + 16, ap->bssid, 6);
    stw_le_p(p + 22, ap_next_seq(ap, false));
    p += 24;
    stq_le_p(p, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL)); /* the access point's clock */
    stw_le_p(p + 8, 100);                               /* a beacon every 102.4 ms */
    stw_le_p(p + 10, anx_ap_capability(ap));
    p += 12;
    return p - out + ap_ies(ap, p, hide);
}

/* ---- the key agreement ---- */

#define KEY_INFO_V2         0x0002      /* HMAC-SHA1 check sum, AES key wrap */
#define KEY_INFO_PAIRWISE   0x0008
#define KEY_INFO_INSTALL    0x0040
#define KEY_INFO_ACK        0x0080
#define KEY_INFO_MIC        0x0100
#define KEY_INFO_SECURE     0x0200
#define KEY_INFO_ENCRYPTED  0x1000

/* the packet: 4 bytes of 802.1X header, then the key descriptor */
enum { E_TYPE = 4, E_INFO = 5, E_KEYLEN = 7, E_REPLAY = 9, E_NONCE = 17, E_RSC = 65, E_MIC = 81, E_DATALEN = 97, E_DATA = 99 };

/* PRF-384: the pairwise keys from the master key, both addresses and both nonces */
static void ptk_derive(AnxAPLink *l, const uint8_t *snonce)
{
    static const char label[] = "Pairwise key expansion";
    uint8_t data[sizeof(label) + 76 + 1], *d = data + sizeof(label), digest[20];
    const uint8_t *aa = l->ap->bssid;
    int i;

    memcpy(data, label, sizeof(label));                 /* with its closing zero */
    if (memcmp(aa, l->sta, 6) < 0) {
        memcpy(d, aa, 6); memcpy(d + 6, l->sta, 6);
    } else {
        memcpy(d, l->sta, 6); memcpy(d + 6, aa, 6);
    }
    if (memcmp(l->anonce, snonce, 32) < 0) {
        memcpy(d + 12, l->anonce, 32); memcpy(d + 44, snonce, 32);
    } else {
        memcpy(d + 12, snonce, 32); memcpy(d + 44, l->anonce, 32);
    }
    for (i = 0; i < 3; i++) {
        d[76] = i;
        hmac_sha1(l->ap->pmk, 32, data, sizeof(data), NULL, 0, digest);
        memcpy(l->ptk + i * 20, digest, MIN(20, 48 - i * 20));
    }
}

static void eapol_mic(const AnxAPLink *l, const uint8_t *eapol, size_t len, uint8_t mic[16])
{
    g_autofree uint8_t *copy = g_memdup2(eapol, len);
    uint8_t digest[20];

    memset(copy + E_MIC, 0, 16);
    hmac_sha1(l->ptk, 16, copy, len, NULL, 0, digest);
    memcpy(mic, digest, 16);
}

/* RFC 3394: LEN bytes (a multiple of 8) wrapped with KEK into LEN + 8 */
static void aes_wrap(const uint8_t *kek, const uint8_t *in, size_t len, uint8_t *out)
{
    AES_KEY key;
    uint8_t a[8], b[16];
    size_t n = len / 8, i, j;

    AES_set_encrypt_key(kek, 128, &key);
    memset(a, 0xa6, 8);
    memcpy(out + 8, in, len);
    for (j = 0; j < 6; j++) {
        for (i = 1; i <= n; i++) {
            memcpy(b, a, 8);
            memcpy(b + 8, out + 8 * i, 8);
            AES_encrypt(b, b, &key);
            memcpy(a, b, 8);
            a[7] ^= n * j + i;
            a[6] ^= (n * j + i) >> 8;
            memcpy(out + 8 * i, b + 8, 8);
        }
    }
    memcpy(out, a, 8);
}

/* the waiting message once more, with the next replay counter */
static void eapol_say(AnxAPLink *l)
{
    uint8_t p[E_DATA + ANX_AP_KEY_DATA_MAX] = { 0 };
    size_t len = E_DATA + l->msg_len;

    p[0] = 2;                           /* 802.1X-2004 */
    p[1] = 3;                           /* a key packet */
    stw_be_p(p + 2, len - 4);
    p[E_TYPE] = 2;                      /* RSN */
    stw_be_p(p + E_INFO, l->msg_info);
    stw_be_p(p + E_KEYLEN, (l->msg_info & KEY_INFO_PAIRWISE) ? 16 : 0); /* reserved in the group key messages */
    stq_be_p(p + E_REPLAY, ++l->replay);
    memcpy(p + E_NONCE, l->anonce, 32);
    if (l->msg_info & KEY_INFO_ENCRYPTED) {
        /* the group key goes with the number its last frame had (RSC, little-endian): the client takes none up to it */
        stq_le_p(p + E_RSC, l->state == 4 ? l->pn_next : l->pn[1]);
    }
    stw_be_p(p + E_DATALEN, l->msg_len);
    memcpy(p + E_DATA, l->msg_data, l->msg_len);
    if (l->msg_info & KEY_INFO_MIC) {
        eapol_mic(l, p, len, p + E_MIC);
    }
    l->send(l->opaque, p, len);
}

/*
 * The repeats.  The timers are kept here, not in the link, because the chip models clear a link by writing zeros over
 * it; SERIAL then no longer matches.
 */
typedef struct Waiter {
    QEMUTimer *timer;
    AnxAPLink *link;
    uint64_t serial;
} Waiter;
static GHashTable *waiters;
static uint64_t next_serial;

static bool waiting(const AnxAPLink *l)
{
    return l->ap && (l->state == 1 || l->state == 2 || l->state == 4);
}

static void eapol_timeout(void *opaque)
{
    Waiter *w = opaque;
    AnxAPLink *l = w->link;

    if (!l || l->serial != w->serial || !waiting(l)) {
        return;
    }
    if (l->tries >= 4) {
        uint16_t reason = l->state == 4 ? 16 : 15;

        qemu_log_mask(LOG_GUEST_ERROR, "anx-wifi-ap: no answer to %s after four tries: the access point lets the client "
                      "go (reason %u)\n", l->state == 1 ? "message 1" : l->state == 2 ? "message 3" : "the group key",
                      reason);
        l->state = -1;
        if (l->gone) {
            l->gone(l->opaque, reason);
        }
        return;
    }
    l->tries++;
    eapol_say(l);
    timer_mod(w->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 1000);
}

static void eapol_send(AnxAPLink *l, uint16_t info, const uint8_t *keydata, size_t datalen)
{
    Waiter *w;

    if (!waiters) {
        waiters = g_hash_table_new(g_direct_hash, g_direct_equal);
    }
    w = g_hash_table_lookup(waiters, l);
    if (!w) {
        w = g_new0(Waiter, 1);
        w->link = l;
        w->timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, eapol_timeout, w);
        g_hash_table_insert(waiters, l, w);
    }
    assert(datalen <= sizeof(l->msg_data));
    l->msg_info = info;
    l->msg_len = datalen;
    if (datalen) {
        memcpy(l->msg_data, keydata, datalen);
    }
    l->tries = 1;
    l->lost = 0;
    l->replay_first = l->replay + 1;
    l->serial = w->serial = ++next_serial;
    timer_mod(w->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 100);
    eapol_say(l);
}

void anx_ap_link_stop(AnxAPLink *l)
{
    Waiter *w = waiters ? g_hash_table_lookup(waiters, l) : NULL;

    if (w) {
        g_hash_table_remove(waiters, l);
        timer_free(w->timer);
        g_free(w);
    }
}

/* whether an answer with REPLAY is to the message said last or one of its repeats, and was not lost on the air */
static bool answers(AnxAPLink *l, uint64_t replay)
{
    if (replay < l->replay_first || replay > l->replay) {
        return false;
    }
    if (l->lost < opt.lose_answers) {
        l->lost++;                      /* (ap-lose-answers) */
        return false;
    }
    return true;
}

void anx_ap_link_start(AnxAPLink *l, const AnxAP *ap, const uint8_t *sta,
                         void (*send)(void *opaque, const uint8_t *eapol, size_t len), void *opaque)
{
    memset(l, 0, sizeof(*l));
    l->ap = ap;
    l->send = send;
    l->opaque = opaque;
    memcpy(l->sta, sta, 6);
    l->qos = opt.wmm && ap_state[ap_index(ap)].qos && !memcmp(ap_state[ap_index(ap)].sta, l->sta, 6);
    if (!ap->password) {
        l->state = 3;
        return;
    }
    qemu_guest_getrandom_nofail(l->anonce, 32);
    qemu_guest_getrandom_nofail(l->gtk, 16);
    l->gtk_idx = 1;
    l->pn[1] = group_key_age();
    l->state = 1;
    eapol_send(l, KEY_INFO_V2 | KEY_INFO_PAIRWISE | KEY_INFO_ACK, NULL, 0);
}

int anx_ap_eapol(AnxAPLink *l, const uint8_t *eapol, size_t len)
{
    uint8_t mic[16];
    uint16_t info;

    if (!l->ap || l->state <= 0 || l->state == 3 || len < E_DATA || eapol[1] != 3) {
        return l->state == 3 ? 1 : 0;
    }
    if (l->state == 4) {
        /* group message 2: the client has the new group key; it goes into use */
        uint16_t gi = lduw_be_p(eapol + E_INFO);

        len = MIN(len, 4 + (size_t)lduw_be_p(eapol + 2));
        if (!(gi & KEY_INFO_MIC) || (gi & KEY_INFO_PAIRWISE)) {
            return 0;
        }
        eapol_mic(l, eapol, len, mic);
        if (memcmp(mic, eapol + E_MIC, 16) || !answers(l, ldq_be_p(eapol + E_REPLAY))) {
            return 0;
        }
        memcpy(l->gtk, l->gtk_next, 16);
        l->gtk_idx = l->gtk_idx == 1 ? 2 : 1;
        l->pn[1] = l->pn_next;
        l->state = 3;
        return 2;
    }
    info = lduw_be_p(eapol + E_INFO);
    if (!(info & KEY_INFO_MIC) || !(info & KEY_INFO_PAIRWISE)) {
        return 0;
    }
    len = MIN(len, 4 + (size_t)lduw_be_p(eapol + 2));
    if (l->state == 1) {
        /* the second message: the client's nonce; its check sum proves the password */
        uint8_t data[sizeof(rsn_ie) + 6 + 16 + 16], wrapped[sizeof(data) + 8], *d = data;
        const uint8_t *rsn = ap_state[ap_index(l->ap)].rsn;
        size_t n, rsn_len = ap_state[ap_index(l->ap)].rsn_len;

        if (!answers(l, ldq_be_p(eapol + E_REPLAY))) {
            return 0;
        }
        ptk_derive(l, eapol + E_NONCE);
        eapol_mic(l, eapol, len, mic);
        if (memcmp(mic, eapol + E_MIC, 16)) {
            if (l->rekey) {
                /* not this client's answer: keep the link on the old key */
                memcpy(l->ptk, l->ptk_old, 48);
                l->rekey = false;
                l->state = 3;
                return 0;
            }
            l->state = -1;
            return -1;
        }
        n = lduw_be_p(eapol + E_DATALEN);
        if (rsn_len && !memcmp(ap_state[ap_index(l->ap)].sta, l->sta, 6) &&
            (n < rsn_len || E_DATA + n > len || memcmp(eapol + E_DATA, rsn, rsn_len))) {
            qemu_log_mask(LOG_GUEST_ERROR, "anx-wifi-ap: message 2 does not repeat the RSN element of the association "
                          "request: refused (reason 17)\n");
            l->state = -1;
            return -1;
        }
        /* the third: "install the keys", with the group key wrapped in the key-encryption key */
        memcpy(d, rsn_ie, sizeof(rsn_ie)); d += sizeof(rsn_ie);
        *d++ = 0xdd; *d++ = 22; *d++ = 0x00; *d++ = 0x0f; *d++ = 0xac; *d++ = 1;
        *d++ = l->gtk_idx;              /* key number 1 */
        *d++ = 0;
        memcpy(d, l->gtk, 16); d += 16;
        n = d - data;
        if (n % 8) {
            *d++ = 0xdd;
            while ((d - data) % 8) {
                *d++ = 0;
            }
            n = d - data;
        }
        aes_wrap(l->ptk + 16, data, n, wrapped);
        l->state = 2;
        eapol_send(l, KEY_INFO_V2 | KEY_INFO_PAIRWISE | KEY_INFO_INSTALL | KEY_INFO_ACK | KEY_INFO_MIC |
                      KEY_INFO_SECURE | KEY_INFO_ENCRYPTED, wrapped, n + 8);
        return 0;
    }
    /* the fourth: the client has the keys */
    eapol_mic(l, eapol, len, mic);
    if (memcmp(mic, eapol + E_MIC, 16) || !(info & KEY_INFO_SECURE) || !answers(l, ldq_be_p(eapol + E_REPLAY))) {
        return 0;                       /* not for this agreement, or message 2 once more */
    }
    l->state = 3;
    if (l->rekey) {
        l->rekey = false;               /* the new pairwise key goes into use */
        l->pn[0] = 0;
        return 3;
    }
    return 1;
}

bool anx_ap_group_rekey(AnxAPLink *l)
{
    uint8_t data[24], wrapped[sizeof(data) + 8], *d = data;

    if (!l->ap || !l->ap->password || l->state != 3) {
        return false;
    }
    qemu_guest_getrandom_nofail(l->gtk_next, 16);
    l->pn_next = group_key_age();
    /* the GTK KDE alone, with the other key number */
    *d++ = 0xdd; *d++ = 22; *d++ = 0x00; *d++ = 0x0f; *d++ = 0xac; *d++ = 1;
    *d++ = l->gtk_idx == 1 ? 2 : 1;
    *d++ = 0;
    memcpy(d, l->gtk_next, 16);
    aes_wrap(l->ptk + 16, data, sizeof(data), wrapped);
    l->state = 4;
    eapol_send(l, KEY_INFO_V2 | KEY_INFO_ACK | KEY_INFO_MIC | KEY_INFO_SECURE | KEY_INFO_ENCRYPTED,
               wrapped, sizeof(wrapped));
    return true;
}

bool anx_ap_pairwise_rekey(AnxAPLink *l)
{
    if (!l->ap || !l->ap->password || l->state != 3) {
        return false;
    }
    memcpy(l->ptk_old, l->ptk, 48);
    l->rekey = true;
    qemu_guest_getrandom_nofail(l->anonce, 32);
    l->state = 1;
    eapol_send(l, KEY_INFO_V2 | KEY_INFO_PAIRWISE | KEY_INFO_ACK, NULL, 0);
    return true;
}

/* ---- 802.11 frames, for the chips that leave them to the system ---- */

static const uint8_t llc_snap[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };

static uint8_t *mgmt_header(uint8_t *p, uint16_t fc, const AnxAP *ap, const uint8_t *sta)
{
    stw_le_p(p, fc);
    stw_le_p(p + 2, 0);
    memcpy(p + 4, sta, 6);
    memcpy(p + 10, ap->bssid, 6);
    memcpy(p + 16, ap->bssid, 6);
    stw_le_p(p + 22, ap_next_seq(ap, false));
    return p + 24;
}

size_t anx_ap_probe_response(const AnxAP *ap, const uint8_t *sta, uint8_t *out)
{
    size_t n = ap_beacon(ap, out, false);           /* what a beacon says (with the name), said to one station */

    stw_le_p(out, 0x0050);
    memcpy(out + 4, sta, 6);
    return n;
}

size_t anx_ap_auth_response(const AnxAP *ap, const uint8_t *sta, uint16_t algorithm, uint16_t status, uint8_t *out)
{
    uint8_t *p = mgmt_header(out, 0x00b0, ap, sta);

    stw_le_p(p, algorithm);
    stw_le_p(p + 2, 2);                         /* the second frame of the exchange */
    stw_le_p(p + 4, status);
    return p + 6 - out;
}

uint16_t anx_ap_assoc_request(const AnxAP *ap, const uint8_t *f, size_t len)
{
    size_t at = (f[0] & 0xfc) == 0x20 ? 34 : 28;        /* after the capabilities, the interval (and the old one) */
    const uint8_t *ssid = NULL, *rates[2] = { NULL, NULL }, *rsn = NULL, *ext, *mine = ap_rates(ap, &ext);
    int i = ap_index(ap), k, j;
    bool qos = false;
    uint16_t status = 0;

    for (; at + 2 <= len && at + 2 + f[at + 1] <= len; at += 2 + f[at + 1]) {
        const uint8_t *e = f + at;

        switch (e[0]) {
        case 0: ssid = e; break;
        case 1: rates[0] = e; break;
        case 50: rates[1] = e; break;
        case 48: rsn = e; break;
        case 0xdd:
            qos |= e[1] >= 7 && !memcmp(e + 2, wmm_ie + 2, 4);          /* WMM information or parameters */
            break;
        }
    }
    if (at != len) {
        qemu_log_mask(LOG_GUEST_ERROR, "anx-wifi-ap: association request with a cut element\n");
        status = 1;
    } else if (!ssid || ssid[1] != strlen(ap->ssid) || memcmp(ssid + 2, ap->ssid, ssid[1])) {
        qemu_log_mask(LOG_GUEST_ERROR, "anx-wifi-ap: association request for another network's name\n");
        status = 1;
    }
    for (; mine && !status; mine = ext, ext = NULL) {
        for (j = 0; j < mine[1]; j++) {
            bool has = !(mine[2 + j] & 0x80);           /* the client must have every basic rate */

            for (k = 0; k < 2 && !has; k++) {
                has = rates[k] && memchr(rates[k] + 2, mine[2 + j] & 0x7f, rates[k][1]);
                has |= rates[k] && memchr(rates[k] + 2, mine[2 + j], rates[k][1]);
            }
            if (!has) {
                qemu_log_mask(LOG_GUEST_ERROR, "anx-wifi-ap: association request without the basic rate %u.%u Mb/s\n",
                              (mine[2 + j] & 0x7f) / 2, (mine[2 + j] & 1) * 5);
                status = 18;
                break;
            }
        }
    }
    if (ap->password && !status) {
        /* version, group cipher, one pairwise cipher, one key management: what rsn_ie says, or it is refused */
        status = !rsn ? 40 : rsn[1] < 18 || lduw_le_p(rsn + 2) != 1 ? 40 : memcmp(rsn + 4, rsn_ie + 4, 4) ? 41 :
                 memcmp(rsn + 8, rsn_ie + 8, 6) ? 42 : memcmp(rsn + 14, rsn_ie + 14, 6) ? 43 : 0;
        if (status) {
            qemu_log_mask(LOG_GUEST_ERROR, "anx-wifi-ap: association request's RSN element refused (status %u)\n",
                          status);
        }
    }
    memcpy(ap_state[i].sta, f + 10, 6);
    ap_state[i].qos = qos;
    ap_state[i].rsn_len = ap->password && rsn ? 2 + rsn[1] : 0;
    memcpy(ap_state[i].rsn, rsn ? rsn : rsn_ie, ap_state[i].rsn_len);
    return status;
}

size_t anx_ap_assoc_response(const AnxAP *ap, const uint8_t *sta, bool reassoc, uint16_t status, uint8_t *out)
{
    uint8_t *p = mgmt_header(out, reassoc ? 0x0030 : 0x0010, ap, sta);
    const uint8_t *ext, *rates = ap_rates(ap, &ext);

    stw_le_p(p, anx_ap_capability(ap));
    stw_le_p(p + 2, status);
    stw_le_p(p + 4, 0xc001);                    /* the client's number here: 1 */
    p = put(p + 6, rates);
    if (ext) {
        p = put(p, ext);
    }
    if (opt.wmm) {
        p = put(p, wmm_ie);
    }
    return p - out;
}

size_t anx_ap_deauth(const AnxAP *ap, const uint8_t *sta, uint16_t reason, uint8_t *out)
{
    uint8_t *p = mgmt_header(out, 0x00c0, ap, sta);

    stw_le_p(p, reason);
    return p + 2 - out;
}

/*
 * CCMP (IEEE 802.11-2016, 12.5.3; CCM is RFC 3610 with an 8-byte check sum and a 2-byte
 * length): LEN bytes of DATA in place, either way; HDR is the frame's 802.11 header (24 bytes,
 * 26 with a QoS field), CH the 8 bytes of CCMP header after it.  MIC: the check sum as it
 * follows the encrypted payload on the air.
 */
static void ccmp(const uint8_t *tk, const uint8_t *hdr, size_t hdrlen, const uint8_t *ch,
                 uint8_t *data, size_t len, bool decrypt, uint8_t mic[8])
{
    bool qos = (hdr[0] & 0x80) && hdrlen >= 26;
    uint8_t aad[32] = { 0 }, b[16], x[16], s[16];
    AES_KEY key;
    size_t i, at;

    AES_set_encrypt_key(tk, 128, &key);
    /* what of the header is protected with the payload: not what a repeat of the frame changes */
    aad[1] = qos ? 24 : 22;
    aad[2] = hdr[0] & 0x8f;
    aad[3] = (hdr[1] & (qos ? 0x47 : 0xc7)) | 0x40;
    memcpy(aad + 4, hdr + 4, 18);
    aad[22] = hdr[22] & 0x0f;
    if (qos) {
        aad[24] = hdr[24] & 0x0f;
    }
    /* first block: flags, the nonce (priority, the sender, the packet number), the length */
    b[0] = 0x59;
    b[1] = qos ? hdr[24] & 0x0f : 0;
    memcpy(b + 2, hdr + 10, 6);
    b[8] = ch[7]; b[9] = ch[6]; b[10] = ch[5]; b[11] = ch[4]; b[12] = ch[1]; b[13] = ch[0];
    stw_be_p(b + 14, len);
    AES_encrypt(b, x, &key);
    for (at = 0; at < 32; at += 16) {
        for (i = 0; i < 16; i++) {
            x[i] ^= aad[at + i];
        }
        AES_encrypt(x, x, &key);
    }
    b[0] = 0x01;
    for (at = 0; at < len; at += 16) {
        size_t n = MIN(16, len - at);

        stw_be_p(b + 14, at / 16 + 1);
        AES_encrypt(b, s, &key);
        for (i = 0; i < n; i++) {
            if (decrypt) {
                data[at + i] ^= s[i];
                x[i] ^= data[at + i];
            } else {
                x[i] ^= data[at + i];
                data[at + i] ^= s[i];
            }
        }
        AES_encrypt(x, x, &key);
    }
    stw_be_p(b + 14, 0);
    AES_encrypt(b, s, &key);
    for (i = 0; i < 8; i++) {
        mic[i] = x[i] ^ s[i];
    }
}

size_t anx_ap_data_frame(AnxAPLink *l, const uint8_t *eth, size_t size, bool protect, bool clear, uint8_t *out)
{
    uint8_t *p = out, *ch = NULL, *body;
    bool group = eth[0] & 1, qos = l->qos && !group;
    size_t hdr = qos ? 26 : 24;

    if (size < 14) {
        return 0;
    }
    stw_le_p(p, 0x0208 | (qos ? 0x0080 : 0) | (protect ? 0x4000 : 0));  /* (QoS) data, from the access point */
    stw_le_p(p + 2, 0);
    memcpy(p + 4, eth, 6);
    memcpy(p + 10, l->ap->bssid, 6);
    memcpy(p + 16, eth + 6, 6);
    stw_le_p(p + 22, ap_next_seq(l->ap, qos));
    if (qos) {
        stw_le_p(p + 24, 0);                            /* best effort */
    }
    p += hdr;
    if (protect) {
        uint64_t pn = ++l->pn[group];                   /* never one twice with a key */

        ch = p;
        p[0] = pn; p[1] = pn >> 8; p[2] = 0;
        p[3] = 0x20 | (group ? l->gtk_idx << 6 : 0);    /* long packet number; the key's number */
        p[4] = pn >> 16; p[5] = pn >> 24; p[6] = pn >> 32; p[7] = pn >> 40;
        p += 8;
    }
    body = p;
    memcpy(p, llc_snap, 6);
    memcpy(p + 6, eth + 12, 2);
    memcpy(p + 8, eth + 14, size - 14);
    p += 8 + size - 14;
    if (protect) {
        ccmp(group ? l->gtk : anx_ap_tk(l), out, hdr, ch, body, p - body, false, p);
        if (clear) {
            /* as it was before: the same key stream once more */
            uint8_t mic[8];

            ccmp(group ? l->gtk : anx_ap_tk(l), out, hdr, ch, body, p - body, true, mic);
        }
        p += 8;
    }
    return p - out;
}

size_t anx_ap_data_to_eth(const AnxAPLink *l, const uint8_t *frame, size_t len, bool encrypted, uint8_t *eth)
{
    size_t hdr = 24 + (frame[0] & 0x80 ? 2 : 0), n;
    g_autofree uint8_t *body = NULL;

    /* data with a payload, to the access point and not on to another one */
    if (len < hdr || (frame[0] & 0x4c) != 0x08 || (frame[1] & 3) != 1 || !l->ap || memcmp(frame + 4, l->ap->bssid, 6)) {
        return 0;
    }
    n = len - hdr;
    body = g_memdup2(frame + hdr, n);
    if (frame[1] & 0x40) {
        if (n < 8 + (encrypted ? 8 : 0) || !(body[3] & 0x20) || (l->state < 2 && !l->rekey)) {
            return 0;
        }
        n -= 8;
        if (encrypted) {
            uint8_t mic[8];

            n -= 8;
            ccmp(anx_ap_tk(l), frame, hdr, body, body + 8, n, true, mic);
            if (memcmp(mic, body + 8 + n, 8)) {
                return 0;
            }
        }
        memmove(body, body + 8, n);
    }
    if (n < 8 || memcmp(body, llc_snap, 6)) {
        return 0;
    }
    memcpy(eth, frame + 16, 6);
    memcpy(eth + 6, frame + 10, 6);
    memcpy(eth + 12, body + 6, n - 6);
    return 6 + n;
}

/*
 * Migration (a machine suspended to a file and resumed). What the access points keep beside their description: their
 * sequence numbers, beacon counts, channel switches and the client's association request, the channels they are on,
 * and the counters of repeats; and a client's link (the key agreement and its keys), which the chip model keeps in its
 * own state and saves with it. Pointers are saved as what they point to (the access point by its index) and put back
 * on load; a link waiting for an answer has its repeat timer set again, as just said once more.
 */
void anx_ap_save(QEMUFile *f)
{
    for (int i = 0; i < ANX_AP_COUNT; i++) {
        qemu_put_be16(f, ap_state[i].seq);
        qemu_put_be16(f, ap_state[i].seq_qos);
        qemu_put_be32(f, ap_state[i].beacons);
        qemu_put_byte(f, ap_state[i].switch_to);
        qemu_put_be32(f, ap_state[i].switch_in);
        qemu_put_buffer(f, ap_state[i].sta, 6);
        qemu_put_byte(f, ap_state[i].qos);
        qemu_put_be32(f, ap_state[i].rsn_len);
        qemu_put_buffer(f, ap_state[i].rsn, sizeof(ap_state[i].rsn));
        qemu_put_byte(f, aps[i].channel);
    }
    qemu_put_be64(f, next_serial);
    qemu_put_be32(f, retry_n);
}

int anx_ap_load(QEMUFile *f)
{
    aps_init();
    for (int i = 0; i < ANX_AP_COUNT; i++) {
        ap_state[i].seq = qemu_get_be16(f) & 0xfff;
        ap_state[i].seq_qos = qemu_get_be16(f) & 0xfff;
        ap_state[i].beacons = qemu_get_be32(f);
        ap_state[i].switch_to = qemu_get_byte(f);
        ap_state[i].switch_in = qemu_get_be32(f);
        qemu_get_buffer(f, ap_state[i].sta, 6);
        ap_state[i].qos = qemu_get_byte(f);
        ap_state[i].rsn_len = qemu_get_be32(f);
        qemu_get_buffer(f, ap_state[i].rsn, sizeof(ap_state[i].rsn));
        aps[i].channel = qemu_get_byte(f);
        if (ap_state[i].rsn_len > sizeof(ap_state[i].rsn)) {
            return -EINVAL;
        }
    }
    next_serial = qemu_get_be64(f);
    retry_n = qemu_get_be32(f);
    return 0;
}

void anx_ap_link_save(QEMUFile *f, const AnxAPLink *l)
{
    qemu_put_sbyte(f, l->ap ? ap_index(l->ap) : -1);
    qemu_put_buffer(f, l->sta, 6);
    qemu_put_buffer(f, l->anonce, 32);
    qemu_put_buffer(f, l->ptk, 48);
    qemu_put_buffer(f, l->gtk, 16);
    qemu_put_be64(f, l->replay);
    qemu_put_be32(f, l->state);
    qemu_put_byte(f, l->gtk_idx);
    qemu_put_buffer(f, l->gtk_next, 16);
    qemu_put_be64(f, l->pn[0]);
    qemu_put_be64(f, l->pn[1]);
    qemu_put_be64(f, l->pn_next);
    qemu_put_byte(f, l->rekey);
    qemu_put_buffer(f, l->ptk_old, 48);
    qemu_put_be64(f, l->replay_first);
    qemu_put_be16(f, l->msg_info);
    qemu_put_be32(f, l->msg_len);
    qemu_put_buffer(f, l->msg_data, sizeof(l->msg_data));
    qemu_put_be32(f, l->tries);
    qemu_put_be32(f, l->lost);
    qemu_put_byte(f, l->qos);
}

int anx_ap_link_load(QEMUFile *f, AnxAPLink *l, void (*send)(void *opaque, const uint8_t *eapol, size_t len),
                     void (*gone)(void *opaque, uint16_t reason), void *opaque)
{
    int8_t ap = qemu_get_sbyte(f);

    anx_ap_link_stop(l);
    memset(l, 0, sizeof(*l));
    if (ap >= ANX_AP_COUNT) {
        return -EINVAL;
    }
    l->ap = ap >= 0 ? anx_ap(ap) : NULL;
    qemu_get_buffer(f, l->sta, 6);
    qemu_get_buffer(f, l->anonce, 32);
    qemu_get_buffer(f, l->ptk, 48);
    qemu_get_buffer(f, l->gtk, 16);
    l->replay = qemu_get_be64(f);
    l->state = (int32_t)qemu_get_be32(f);
    l->gtk_idx = qemu_get_byte(f);
    qemu_get_buffer(f, l->gtk_next, 16);
    l->pn[0] = qemu_get_be64(f);
    l->pn[1] = qemu_get_be64(f);
    l->pn_next = qemu_get_be64(f);
    l->rekey = qemu_get_byte(f);
    qemu_get_buffer(f, l->ptk_old, 48);
    l->replay_first = qemu_get_be64(f);
    l->msg_info = qemu_get_be16(f);
    l->msg_len = qemu_get_be32(f);
    qemu_get_buffer(f, l->msg_data, sizeof(l->msg_data));
    l->tries = qemu_get_be32(f);
    l->lost = qemu_get_be32(f);
    l->qos = qemu_get_byte(f);
    if (l->msg_len > sizeof(l->msg_data)) {
        return -EINVAL;
    }
    if (l->ap) {
        l->send = send;
        l->gone = gone;
        l->opaque = opaque;
    }
    if (waiting(l)) {
        /* the message waiting for its answer is said again in 100 ms, as after its first time */
        Waiter *w;

        if (!waiters) {
            waiters = g_hash_table_new(g_direct_hash, g_direct_equal);
        }
        w = g_new0(Waiter, 1);
        w->link = l;
        w->timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, eapol_timeout, w);
        g_hash_table_insert(waiters, l, w);
        l->serial = w->serial = ++next_serial;
        timer_mod(w->timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 100);
    }
    return 0;
}
