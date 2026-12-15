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

typedef struct AnxAP {
    const char *ssid;
    const char *password;           /* NULL: an open network */
    uint8_t bssid[6];
    uint8_t channel;                /* 2.4 GHz */
    int8_t rssi;
    uint8_t pmk[32];
    bool hidden;                    /* beacons carry an empty SSID; only probes that name it are answered */
} AnxAP;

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
    bool rekey;                     /* a new 4-way handshake while the port is open (states 1, 2): data still
                                     * goes under ptk_old until the client's fourth message */
    uint8_t ptk_old[48];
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
 * as they are on the air, without the check sum at the end.  Each returns the frame's length;
 * the sequence number in bytes 22, 23 is left 0 for the sender to count.
 */
#define ANX_AP_MGMT_MAX   160     /* room for any of the management frames, the beacon too */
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

#endif
