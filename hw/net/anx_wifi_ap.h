/*
 * Written by the same author for an earlier QEMU Wi-Fi model and reused here.
 * The access points the emulated Wi-Fi chips find: what they announce, and the far side of
 * the WPA2 key agreement for the one with a password.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef ANX_WIFI_AP_H
#define ANX_WIFI_AP_H

#define ANX_AP_COUNT  5     /* the third (a second "anathema" BSS), fourth (5 GHz) and fifth (hidden) only where a chip model enables them */

/* and two more behind those (5 GHz with WPA2; 6 GHz) for chip models that go through all of them */
#define ANX_AP_5G_WPA 5
#define ANX_AP_6G     6
#define ANX_AP_ALL    7

typedef struct AnxAP {
    const char *ssid;
    const char *password;           /* NULL: an open network */
    uint8_t bssid[6];
    uint8_t channel;                /* 2.4 GHz */
    int8_t rssi;
    uint8_t pmk[32];
    bool band6;                     /* the channel is one of the 6 GHz band */
    bool hidden;                    /* beacons carry an empty SSID; only probes that name it are answered */
} AnxAP;

/*
 * How the access points behave, beyond what each must do.  A chip model puts ANX_AP_PROPS in its property list (with an
 * AnxAPOptions in its state) and calls anx_ap_options() when it is realized; without that the defaults below hold.
 */
typedef struct AnxAPOptions {
    bool long_beacon;       /* ap-long-beacon: 600 bytes of vendor elements before the RSN one, so that it ends past 512 */
    bool no_low_rates;      /* ap-no-low-rates: 12 Mb/s is the lowest basic rate; what comes slower is not heard */
    bool wmm;               /* ap-wmm: the WMM parameter element; QoS data to a client that asks for it (on) */
    bool protect;           /* ap-protection: 802.11b stations about, so 802.11g frames need protection (ERP element) */
    bool echo;              /* ap-echo: a client's broadcast goes out again to everyone, the client too (on) */
    uint32_t lose_answers;  /* ap-lose-answers: the client's first N answers to each message of the key agreement are
                             * lost on the air, so the access point says it again (0; it gives up at 4) */
    uint32_t retry_every;   /* ap-retry-every: one in N frames to the client comes twice, the second time with the
                             * Retry bit, as when an acknowledgement is lost (64; 0: never) */
} AnxAPOptions;
#define ANX_AP_PROPS(_state, _field)                                                        \
    DEFINE_PROP_BOOL("ap-long-beacon", _state, _field.long_beacon, false),                  \
    DEFINE_PROP_BOOL("ap-no-low-rates", _state, _field.no_low_rates, false),                \
    DEFINE_PROP_BOOL("ap-wmm", _state, _field.wmm, true),                                   \
    DEFINE_PROP_BOOL("ap-protection", _state, _field.protect, false),                       \
    DEFINE_PROP_BOOL("ap-echo", _state, _field.echo, true),                                 \
    DEFINE_PROP_UINT32("ap-lose-answers", _state, _field.lose_answers, 0),                  \
    DEFINE_PROP_UINT32("ap-retry-every", _state, _field.retry_every, 64)
void anx_ap_options(const AnxAPOptions *o);

#define ANX_AP_KEY_DATA_MAX 128
/* a client's key agreement with one of them */
typedef struct AnxAPLink {
    const AnxAP *ap;
    uint8_t sta[6];
    uint8_t anonce[32], ptk[48];    /* ptk: KCK 16, KEK 16, TK 16 */
    uint8_t gtk[16];
    uint64_t replay;
    int state;                      /* 0 none, 1 first message sent, 2 third sent, 3 done, -1 refused,
                                     * 4 done and a group key handshake under way */
    uint8_t gtk_idx;                /* the group key's number: 1, then 2, 1, ... with each rekey */
    uint8_t gtk_next[16];           /* the group key being handed out (state 4) */
    void (*send)(void *opaque, const uint8_t *eapol, size_t len);
    void *opaque;
    uint64_t pn[2];                 /* packet numbers of protected frames sent: to the client alone, to all */
    uint64_t pn_next;               /* where the group key being handed out starts (state 4) */
    bool rekey;                     /* a new 4-way handshake while the port is open (states 1, 2): data still
                                     * goes under ptk_old until the client's fourth message */
    uint8_t ptk_old[48];
    /* the message waiting for its answer, said again after 100 ms and then every second, four times in all; each time
     * with the next replay counter, and an answer to any of them counts */
    uint64_t replay_first;
    uint16_t msg_info;
    uint8_t msg_data[ANX_AP_KEY_DATA_MAX];
    size_t msg_len;
    unsigned tries, lost;
    uint64_t serial;                /* tells the timer this agreement from one that took its place */
    bool qos;                       /* the client does WMM: what goes to it alone is QoS data */
    /* optional, set after anx_ap_link_start(): the access point gave up and lets the client go (REASON: 15, 16) */
    void (*gone)(void *opaque, uint16_t reason);
} AnxAPLink;

const AnxAP *anx_ap(int n);
const AnxAP *anx_ap_by_bssid(const uint8_t *bssid);
const AnxAP *anx_ap_by_ssid(const uint8_t *ssid, size_t len);

/* capability field of beacons; the information elements (SSID, rates, channel, RSN) */
uint16_t anx_ap_capability(const AnxAP *ap);
size_t anx_ap_ies(const AnxAP *ap, uint8_t *out);
/* a whole beacon as sent on the air: 24 bytes of header, 12 of fixed fields, the elements */
size_t anx_ap_beacon(const AnxAP *ap, uint8_t *out);

/*
 * After the client has associated: for a network with a password the access point sends the
 * first message of four (through SEND: the EAPOL packet, what follows the type 0x888e in a
 * frame).  anx_ap_eapol() takes the client's packets: 0 goes on, 1 the keys are agreed,
 * -1 refused (a wrong password shows in the second message's check sum).
 */
void anx_ap_link_start(AnxAPLink *l, const AnxAP *ap, const uint8_t *sta,
                         void (*send)(void *opaque, const uint8_t *eapol, size_t len), void *opaque);
int anx_ap_eapol(AnxAPLink *l, const uint8_t *eapol, size_t len);
/* no more repeats for this link: before its memory goes away (a cleared link is left alone by itself) */
void anx_ap_link_stop(AnxAPLink *l);
/* start a group key handshake (a new group key, the other key number); true if started. The new key is used
 * for group frames once the client has answered. */
bool anx_ap_group_rekey(AnxAPLink *l);
/* start a new 4-way handshake on an open link (a pairwise rekey); true if started. Frames keep the old pairwise
 * key until the client's fourth message, then switch to the new one. */
bool anx_ap_pairwise_rekey(AnxAPLink *l);
/* the pairwise key the data path uses now: the old one while a pairwise rekey is under way */
static inline const uint8_t *anx_ap_tk(const AnxAPLink *l)
{
    return (l->rekey ? l->ptk_old : l->ptk) + 32;
}
/* whether the port is open: keys agreed, or being agreed again */
static inline bool anx_ap_port_open(const AnxAPLink *l)
{
    return l->state >= 3 || l->rekey;
}

/*
 * For chips that leave the 802.11 frames to the system ("soft MAC"): the access point's frames
 * as they are on the air, without the check sum at the end.  Each returns the frame's length and carries the access
 * point's next sequence number (one count for management and plain data, one for QoS data).
 */
#define ANX_AP_MGMT_MAX   1024    /* room for any of the management frames, the beacon too */
/*
 * The client's (re)association request, the whole frame: the status to answer with, 0 when its network name, rates and
 * RSN element are acceptable.  Remembers the RSN element (the second message of the key agreement has to repeat it) and
 * whether the client does WMM.
 */
uint16_t anx_ap_assoc_request(const AnxAP *ap, const uint8_t *frame, size_t len);
/* whether the access point hears a frame sent at RATE (units of 500 kb/s): its supported rates, and nothing below the
 * lowest basic one */
bool anx_ap_hears_rate(const AnxAP *ap, unsigned rate);
/* whether RATE is one of the network's basic rates; whether it asks for 802.11g protection */
bool anx_ap_is_basic(const AnxAP *ap, unsigned rate);
bool anx_ap_protection(const AnxAP *ap);
/*
 * After a frame from the access point was handed to the chip: whether it comes a second time (ap-retry-every).  If so
 * the Retry bit is set in FRAME, which goes out again as it is: same sequence number, same packet number.
 */
bool anx_ap_retry(uint8_t *frame);
/* whether a packet from the client goes out again to all of its network, itself included (broadcast and multicast):
 * the model then sends ETH to its client like any packet from the network */
bool anx_ap_echoes(const uint8_t *eth);
/* the access point announces (channel switch element, in BEACONS beacons) that it goes to CHANNEL, then is there */
void anx_ap_switch_channel(const AnxAP *ap, uint8_t channel, unsigned beacons);
/* the length of a frame's 802.11 header: 24, and for QoS data 26 */
static inline size_t anx_ap_header_len(const uint8_t *frame)
{
    return (frame[0] & 0x8c) == 0x88 ? 26 : 24;
}
size_t anx_ap_probe_response(const AnxAP *ap, const uint8_t *sta, uint8_t *out);
size_t anx_ap_auth_response(const AnxAP *ap, const uint8_t *sta, uint16_t algorithm, uint16_t status, uint8_t *out);
size_t anx_ap_assoc_response(const AnxAP *ap, const uint8_t *sta, bool reassoc, uint16_t status, uint8_t *out);
size_t anx_ap_deauth(const AnxAP *ap, const uint8_t *sta, uint16_t reason, uint8_t *out);

/*
 * A network packet (Ethernet: to, from, type, payload) as a data frame from the access point:
 * header, LLC/SNAP, payload.  PROTECT: with a CCMP header and the 8 bytes of its check sum
 * (the pairwise key for a packet to the client alone, the group key - number 1 - for one to
 * all); CLEAR: the payload between them is left unencrypted, as a chip that decrypts by itself
 * hands a frame on.  OUT needs SIZE + ANX_AP_DATA_ROOM bytes.
 */
#define ANX_AP_DATA_ROOM  40
size_t anx_ap_data_frame(AnxAPLink *l, const uint8_t *eth, size_t size, bool protect, bool clear, uint8_t *out);
/*
 * A data frame from the client to the access point, made a network packet: the length, or 0
 * (not a data frame with a payload, not for this access point, or its check sum is wrong).
 * A protected frame is decrypted with the pairwise key when ENCRYPTED; otherwise its payload
 * is taken to be in clear with no check sum after it (a chip that was to encrypt it itself).
 * ETH needs LEN bytes.
 */
size_t anx_ap_data_to_eth(const AnxAPLink *l, const uint8_t *frame, size_t len, bool encrypted, uint8_t *eth);

/*
 * Migration: the access points' own state (once per machine, from the chip model's state) and a client's link (the
 * chip model's, with the callbacks and opaque pointer it started the link with: they are not saved).
 */
void anx_ap_save(QEMUFile *f);
int anx_ap_load(QEMUFile *f);
void anx_ap_link_save(QEMUFile *f, const AnxAPLink *l);
int anx_ap_link_load(QEMUFile *f, AnxAPLink *l, void (*send)(void *opaque, const uint8_t *eapol, size_t len),
                     void (*gone)(void *opaque, uint16_t reason), void *opaque);

#endif
