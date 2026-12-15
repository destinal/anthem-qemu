/*
 * Written by the same author for an earlier QEMU Wi-Fi model and reused here, unchanged except
 * for the group key handshake (anx_ap_group_rekey, state 4), added for the AX200 model's gtk-rekey, the
 * pairwise rekey (anx_ap_pairwise_rekey, the rekey flag), added for its ptk-rekey, and
 * a third access point (a second BSS of "anathema") that the AX200 model shows only with roam-ap=on, and a
 * fourth (open, 5 GHz, OFDM rates) only with ap5=on, and a fifth (open, hidden name) only with hidden-ap=on.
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
#include "anx_wifi_ap.h"

static AnxAP aps[ANX_AP_COUNT] = {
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
};
static bool aps_ready;

static const uint8_t rsn_ie[] = { 0x30, 0x14, 0x01, 0x00,
                                  0x00, 0x0f, 0xac, 0x04,               /* group: CCMP */
                                  0x01, 0x00, 0x00, 0x0f, 0xac, 0x04,   /* pairwise: CCMP */
                                  0x01, 0x00, 0x00, 0x0f, 0xac, 0x02,   /* key management: PSK */
                                  0x00, 0x00 };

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
        for (i = 0; i < ANX_AP_COUNT; i++) {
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
    return n >= 0 && n < ANX_AP_COUNT ? &aps[n] : NULL;
}

const AnxAP *anx_ap_by_bssid(const uint8_t *bssid)
{
    int i;

    for (i = 0; i < ANX_AP_COUNT; i++) {
        if (!memcmp(aps[i].bssid, bssid, 6)) {
            return anx_ap(i);
        }
    }
    return NULL;
}

const AnxAP *anx_ap_by_ssid(const uint8_t *ssid, size_t len)
{
    int i;

    for (i = 0; i < ANX_AP_COUNT; i++) {
        if (strlen(aps[i].ssid) == len && !memcmp(aps[i].ssid, ssid, len)) {
            return anx_ap(i);
        }
    }
    return NULL;
}

uint16_t anx_ap_capability(const AnxAP *ap)
{
    return 0x0401 | (ap->password ? 0x0010 : 0);        /* an access point, short slots; "privacy" */
}

static size_t ap_ies(const AnxAP *ap, uint8_t *out, bool hide);

size_t anx_ap_ies(const AnxAP *ap, uint8_t *out)
{
    return ap_ies(ap, out, false);
}

static size_t ap_ies(const AnxAP *ap, uint8_t *out, bool hide)
{
    static const uint8_t rates[8] = { 0x82, 0x84, 0x8b, 0x96, 0x24, 0x30, 0x48, 0x6c };
    /* 5 GHz: OFDM only, 6, 12 and 24 Mb/s basic */
    static const uint8_t rates5[8] = { 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c };
    uint8_t *p = out;
    size_t n = hide ? 0 : strlen(ap->ssid);

    *p++ = 0; *p++ = n; memcpy(p, ap->ssid, n); p += n;
    *p++ = 1; *p++ = 8; memcpy(p, ap->channel > 14 ? rates5 : rates, 8); p += 8;
    *p++ = 3; *p++ = 1; *p++ = ap->channel;
    if (ap->password) {
        memcpy(p, rsn_ie, sizeof(rsn_ie)); p += sizeof(rsn_ie);
    }
    return p - out;
}

static size_t ap_beacon(const AnxAP *ap, uint8_t *out, bool hide);

size_t anx_ap_beacon(const AnxAP *ap, uint8_t *out)
{
    return ap_beacon(ap, out, ap->hidden);
}

static size_t ap_beacon(const AnxAP *ap, uint8_t *out, bool hide)
{
    uint8_t *p = out;

    stw_le_p(p, 0x0080);                                /* a beacon */
    stw_le_p(p + 2, 0);
    memset(p + 4, 0xff, 6);
    memcpy(p + 10, ap->bssid, 6);
    memcpy(p + 16, ap->bssid, 6);
    stw_le_p(p + 22, 0);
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
enum { E_TYPE = 4, E_INFO = 5, E_KEYLEN = 7, E_REPLAY = 9, E_NONCE = 17, E_MIC = 81, E_DATALEN = 97, E_DATA = 99 };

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

static void eapol_send(AnxAPLink *l, uint16_t info, const uint8_t *keydata, size_t datalen)
{
    uint8_t p[E_DATA + 128] = { 0 };
    size_t len = E_DATA + datalen;

    p[0] = 2;                           /* 802.1X-2004 */
    p[1] = 3;                           /* a key packet */
    stw_be_p(p + 2, len - 4);
    p[E_TYPE] = 2;                      /* RSN */
    stw_be_p(p + E_INFO, info);
    stw_be_p(p + E_KEYLEN, (info & KEY_INFO_PAIRWISE) ? 16 : 0);     /* reserved in the group key messages */
    stq_be_p(p + E_REPLAY, ++l->replay);
    memcpy(p + E_NONCE, l->anonce, 32);
    stw_be_p(p + E_DATALEN, datalen);
    if (datalen) {
        memcpy(p + E_DATA, keydata, datalen);
    }
    if (info & KEY_INFO_MIC) {
        eapol_mic(l, p, len, p + E_MIC);
    }
    l->send(l->opaque, p, len);
}

void anx_ap_link_start(AnxAPLink *l, const AnxAP *ap, const uint8_t *sta,
                         void (*send)(void *opaque, const uint8_t *eapol, size_t len), void *opaque)
{
    memset(l, 0, sizeof(*l));
    l->ap = ap;
    l->send = send;
    l->opaque = opaque;
    memcpy(l->sta, sta, 6);
    if (!ap->password) {
        l->state = 3;
        return;
    }
    qemu_guest_getrandom_nofail(l->anonce, 32);
    qemu_guest_getrandom_nofail(l->gtk, 16);
    l->gtk_idx = 1;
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
        if (!(gi & KEY_INFO_MIC) || (gi & KEY_INFO_PAIRWISE) || ldq_be_p(eapol + E_REPLAY) != l->replay) {
            return 0;
        }
        eapol_mic(l, eapol, len, mic);
        if (memcmp(mic, eapol + E_MIC, 16)) {
            return 0;
        }
        memcpy(l->gtk, l->gtk_next, 16);
        l->gtk_idx = l->gtk_idx == 1 ? 2 : 1;
        l->pn[1] = 0;
        l->state = 3;
        return 2;
    }
    info = lduw_be_p(eapol + E_INFO);
    if (!(info & KEY_INFO_MIC) || ldq_be_p(eapol + E_REPLAY) != l->replay) {
        return 0;
    }
    len = MIN(len, 4 + (size_t)lduw_be_p(eapol + 2));
    if (l->state == 1) {
        /* the second message: the client's nonce; its check sum proves the password */
        uint8_t data[sizeof(rsn_ie) + 6 + 16 + 16], wrapped[sizeof(data) + 8], *d = data;
        size_t n;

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
    if (memcmp(mic, eapol + E_MIC, 16)) {
        return 0;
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
    /* the GTK KDE alone, with the other key number; the receive counter (RSC) of the new key is 0 */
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
    stw_le_p(p + 22, 0);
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

size_t anx_ap_assoc_response(const AnxAP *ap, const uint8_t *sta, bool reassoc, uint16_t status, uint8_t *out)
{
    uint8_t *p = mgmt_header(out, reassoc ? 0x0030 : 0x0010, ap, sta), ies[64];
    const uint8_t *rates;

    anx_ap_ies(ap, ies);
    rates = ies + 2 + ies[1];                   /* the element after the network's name */
    stw_le_p(p, anx_ap_capability(ap));
    stw_le_p(p + 2, status);
    stw_le_p(p + 4, 0xc001);                    /* the client's number here: 1 */
    p += 6;
    memcpy(p, rates, 2 + rates[1]);
    return p + 2 + rates[1] - out;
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
    bool group = eth[0] & 1;

    if (size < 14) {
        return 0;
    }
    stw_le_p(p, 0x0208 | (protect ? 0x4000 : 0));       /* data, from the access point */
    stw_le_p(p + 2, 0);
    memcpy(p + 4, eth, 6);
    memcpy(p + 10, l->ap->bssid, 6);
    memcpy(p + 16, eth + 6, 6);
    stw_le_p(p + 22, 0);
    p += 24;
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
        ccmp(group ? l->gtk : anx_ap_tk(l), out, 24, ch, body, p - body, false, p);
        if (clear) {
            /* as it was before: the same key stream once more */
            uint8_t mic[8];

            ccmp(group ? l->gtk : anx_ap_tk(l), out, 24, ch, body, p - body, true, mic);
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
