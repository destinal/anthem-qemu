/*
 * The firmware's side of the AX200 model (included by iwl-ax200.c): what the real firmware keeps between commands - PHY,
 * MAC, binding and link contexts, stations, queues - and what it needs before it receives or sends.
 *
 * A wrong order of commands makes the real firmware assert, so it does here (fw_assert: the error is logged and raised
 * as after any firmware crash).  What is only wrong in a field is logged as a guest error, once per thing.
 *
 * The station commands exist in two generations, and this firmware (-77) takes both: the older MAC_CONTEXT, BINDING and
 * ADD_STA (OpenBSD's iwx, macOS), and MAC_CONFIG, LINK_CONFIG and STA_CONFIG of the MLD API (Linux 7.3).  Both fill
 * the same tables.  Layouts: Linux's fw/api/{phy-ctxt,datapath,mac,mac-cfg,binding,sta}.h; no code was taken from it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#define BAD(s, fmt, ...) qemu_log_mask(LOG_GUEST_ERROR, "iwl-ax200: " fmt "\n", ## __VA_ARGS__)
/* the same complaint only once until the firmware starts again */
#define BAD_ONCE(s, bit, fmt, ...) do {                                                     \
    if (!((s)->fwc.told & BIT_ULL(bit))) {                                                  \
        (s)->fwc.told |= BIT_ULL(bit);                                                      \
        BAD(s, fmt, ## __VA_ARGS__);                                                        \
    }                                                                                       \
} while (0)
enum { T_CHAINS, T_OFF_CHANNEL, T_TLC, T_THERMAL, T_SCAN_OUT, T_ASSOC, T_EDCA, T_RATES, T_SLOT, T_PROT, T_DTIM, T_AID,
       T_ANT, T_SLOW, T_CCK5, T_NOSTA, T_SCAN_CHAINS, T_BSSID, T_PREAMBLE };

static void fw_crash(IwlState *s);

#define fw_assert(s, fmt, ...) do {                                                         \
    BAD(s, "the firmware asserts: " fmt, ## __VA_ARGS__);                                   \
    fw_crash(s);                                                                            \
} while (0)

/* ---- PHY contexts ---- */

/* PHY_CONTEXT_CMD version 4: id, action, channel, band, width, control position, -, lmac, rxchain_info, ... */
static bool fw_phy_context(IwlState *s, const IwlHcmd *c)
{
    uint32_t id = ldl_le_p(c->data) & 0xff, action = ldl_le_p(c->data + 4), ch = ldl_le_p(c->data + 8);
    uint8_t band = c->data[12];
    uint32_t chains = ldl_le_p(c->data + 20);
    int i;

    if (id >= ARRAY_SIZE(s->fwc.phy)) {
        fw_assert(s, "PHY context %u", id);
        return false;
    }
    switch (action) {
    case FW_CTXT_ACTION_ADD:
        if (s->fwc.phy[id].valid) {
            fw_assert(s, "PHY context %u added twice", id);
            return false;
        }
        break;
    case FW_CTXT_ACTION_MODIFY:
        if (!s->fwc.phy[id].valid) {
            fw_assert(s, "PHY context %u changed, but it was never added", id);
            return false;
        }
        if (s->fwc.phy[id].band != band) {
            /* capability BINDING_CDB_SUPPORT: a context belongs to its band; remove and add it */
            fw_assert(s, "PHY context %u moved to another band by MODIFY", id);
            return false;
        }
        break;
    case FW_CTXT_ACTION_REMOVE:
        for (i = 0; i < ARRAY_SIZE(s->fwc.link); i++) {
            if (s->fwc.link[i].active && s->fwc.link[i].phy == id) {
                fw_assert(s, "PHY context %u removed while a MAC is bound to it", id);
                return false;
            }
        }
        if (!s->fwc.phy[id].valid) {
            fw_assert(s, "PHY context %u removed, but it was never added", id);
            return false;
        }
        s->fwc.phy[id].valid = false;
        return true;
    default:
        fw_assert(s, "PHY context action %u", action);
        return false;
    }
    if (ch > 14 ? band != PHY_BAND_5 : band != PHY_BAND_24) {
        fw_assert(s, "PHY context %u: channel %u in band %u", id, ch, band);
        return false;
    }
    s->fwc.phy[id].valid = true;
    s->fwc.phy[id].band = band;
    s->fwc.phy[id].channel = ch;
    s->fwc.phy[id].chains = chains;             /* with RLC_CONFIG_CMD version 2 they come in that one */
    return true;
}

/* RLC_CONFIG_CMD version 2: the PHY context and its receive chains (bits 1-3 the antennas, 10-11 and 12-13 how many) */
static bool fw_rlc_config(IwlState *s, const IwlHcmd *c)
{
    uint32_t id = ldl_le_p(c->data), chains = ldl_le_p(c->data + 4), ants = (chains >> 1) & 7;

    if (id >= ARRAY_SIZE(s->fwc.phy) || !s->fwc.phy[id].valid) {
        fw_assert(s, "RLC_CONFIG for PHY context %u, which does not exist", id);
        return false;
    }
    if (!ants || (ants & ~s->antennas) || !((chains >> 10) & 3)) {
        BAD(s, "RLC_CONFIG: receive chains 0x%x on a card with antennas 0x%x", chains, s->antennas);
    }
    s->fwc.phy[id].chains = chains;
    DBG(s, "phy %u: receive antennas 0x%x, %u/%u chains", id, ants, (chains >> 10) & 3, (chains >> 12) & 3);
    return true;
}

/* ---- MAC contexts, bindings, links ---- */

/* the rates of acknowledgements: the basic ones, and the mandatory ones below the lowest of them */
static void fw_check_rates(IwlState *s, const AnxAP *ap, uint32_t cck, uint32_t ofdm)
{
    static const uint8_t r_cck[] = { 2, 4, 11, 22 }, r_ofdm[] = { 12, 18, 24, 36, 48, 72, 96, 108 };
    unsigned low_cck = 0xff, low_ofdm = 0xff;
    int i;

    for (i = 0; i < 4; i++) {
        low_cck = anx_ap_is_basic(ap, r_cck[i]) ? MIN(low_cck, r_cck[i]) : low_cck;
    }
    for (i = 0; i < 8; i++) {
        low_ofdm = anx_ap_is_basic(ap, r_ofdm[i]) ? MIN(low_ofdm, r_ofdm[i]) : low_ofdm;
    }
    for (i = 0; i < 8; i++) {
        bool mandatory = r_ofdm[i] == 12 || r_ofdm[i] == 24 || r_ofdm[i] == 48;

        if ((ofdm & BIT(i)) && !anx_ap_is_basic(ap, r_ofdm[i]) && !(mandatory && r_ofdm[i] < low_ofdm)) {
            BAD_ONCE(s, T_RATES, "acknowledgements at %u Mb/s, which is no basic rate of the network (OFDM set 0x%x)",
                     r_ofdm[i] / 2, ofdm);
        }
    }
    for (i = 0; i < 4 && ap->channel <= 14; i++) {
        if ((cck & BIT(i)) && !anx_ap_is_basic(ap, r_cck[i]) && r_cck[i] > low_cck) {
            BAD_ONCE(s, T_RATES, "acknowledgements at a CCK rate that is no basic rate of the network (set 0x%x)", cck);
        }
    }
}

/*
 * Five iwl_ac_qos entries (cw_min, cw_max, aifsn, fifos_mask, txop).  fifos_mask says which TX FIFO an entry is for; on
 * this generation FIFO 0 is the command queue's and 1 to 4 are background, best effort, video and voice.  Linux puts
 * the access categories in entries 0 to 3 (as the structure's description says), OpenBSD's iwx in 1 to 4: so only the
 * masks are checked here.
 */
static void fw_check_edca(IwlState *s, const uint8_t *ac)
{
    unsigned fifos = 0;
    int i;

    for (i = 0; i < 5; i++) {
        uint8_t mask = ac[i * 8 + 5];

        if (mask && (!is_power_of_2(mask) || (fifos & mask) || !lduw_le_p(ac + i * 8 + 2))) {
            BAD_ONCE(s, T_EDCA, "EDCA entry %d: FIFO mask 0x%x, cw_max %u", i, mask, lduw_le_p(ac + i * 8 + 2));
        }
        fifos |= mask;
    }
    if (fifos != 0x1e) {
        BAD_ONCE(s, T_EDCA, "EDCA parameters for TX FIFOs 0x%x; the data FIFOs are 1 to 4 (0x1e), 0 is the command "
                 "queue's", fifos);
    }
}

/* MAC_CONTEXT_CMD version 5 (iwl_mac_ctx_cmd) */
static bool fw_mac_context(IwlState *s, const IwlHcmd *c)
{
    const uint8_t *d = c->data;
    uint32_t id = ldl_le_p(d) & 0xff, action = ldl_le_p(d + 4);
    FwMac *m = &s->fwc.mac[id & 3];
    int i;

    if (id >= ARRAY_SIZE(s->fwc.mac) || (action == FW_CTXT_ACTION_ADD) == m->valid) {
        fw_assert(s, "MAC context %u: action %u, and it is%s there", id, action, m->valid ? "" : " not");
        return false;
    }
    if (action == FW_CTXT_ACTION_REMOVE) {
        if (s->fwc.link[id].active) {
            fw_assert(s, "MAC context %u removed while it is bound to a PHY context", id);
            return false;
        }
        for (i = 0; i < ARRAY_SIZE(s->fwc.sta); i++) {
            if (s->fwc.sta[i].valid && s->fwc.sta[i].mac == id) {
                fw_assert(s, "MAC context %u removed while station %d belongs to it", id, i);
                return false;
            }
        }
        *m = (FwMac){};
        return true;
    }
    m->valid = true;
    memcpy(m->bssid, d + 24, 6);
    m->cck = ldl_le_p(d + 32);
    m->ofdm = ldl_le_p(d + 36);
    m->protection = ldl_le_p(d + 40);
    m->short_preamble = ldl_le_p(d + 44);
    m->short_slot = ldl_le_p(d + 48);
    fw_check_edca(s, d + 60);
    m->assoc = ldl_le_p(d + 100);
    m->dtim_tsf = ldq_le_p(d + 108);
    m->bi = ldl_le_p(d + 116);
    m->dtim_interval = ldl_le_p(d + 124);
    m->aid = ldl_le_p(d + 136);
    m->legacy = true;
    return true;
}

/* BINDING_CONTEXT_CMD version 2: id, action, three MACs, PHY, lmac */
static bool fw_binding(IwlState *s, const IwlHcmd *c)
{
    uint32_t action = ldl_le_p(c->data + 4), mac = ldl_le_p(c->data + 8), phy = ldl_le_p(c->data + 20) & 0xff;
    int i;

    if (action == FW_CTXT_ACTION_REMOVE) {
        for (i = 0; i < ARRAY_SIZE(s->fwc.link); i++) {
            if (s->fwc.link[i].active && s->fwc.link[i].phy == phy) {
                s->fwc.link[i].active = false;
                return true;
            }
        }
        fw_assert(s, "binding removed, but there is none on PHY context %u", phy);
        return false;
    }
    mac &= 0xff;
    if (phy >= ARRAY_SIZE(s->fwc.phy) || !s->fwc.phy[phy].valid || mac >= ARRAY_SIZE(s->fwc.mac) ||
        !s->fwc.mac[mac].valid) {
        fw_assert(s, "binding of MAC %u to PHY %u, and one of them does not exist", mac, phy);
        return false;
    }
    s->fwc.link[mac] = (FwLink){ .valid = true, .active = true, .mac = mac, .phy = phy };
    return true;
}

/* MAC_CONFIG_CMD (MLD): id, action, type, address, filter flags, ..., client data (is_assoc first) */
static bool fw_mac_config(IwlState *s, const IwlHcmd *c)
{
    uint32_t id = ldl_le_p(c->data) & 0xff, action = ldl_le_p(c->data + 4);
    FwMac *m = &s->fwc.mac[id & 3];

    if (id >= ARRAY_SIZE(s->fwc.mac) || (action == FW_CTXT_ACTION_ADD) == m->valid) {
        fw_assert(s, "MAC %u: action %u, and it is%s there", id, action, m->valid ? "" : " not");
        return false;
    }
    if (action == FW_CTXT_ACTION_REMOVE) {
        *m = (FwMac){};
        return true;
    }
    m->valid = true;
    m->assoc = c->data[36];
    m->aid = lduw_le_p(c->data + 40);
    return true;
}

/* LINK_CONFIG_CMD (MLD): what the bits of modify_mask say is taken in */
static bool fw_link_config(IwlState *s, const IwlHcmd *c)
{
    const uint8_t *d = c->data;
    uint32_t action = ldl_le_p(d), id = ldl_le_p(d + 4), mac = ldl_le_p(d + 8) & 0xff, phy = ldl_le_p(d + 12);
    uint32_t mask = ldl_le_p(d + 24);
    FwLink *l = &s->fwc.link[id & 3];
    FwMac *m;

    if (id >= ARRAY_SIZE(s->fwc.link) || (action == FW_CTXT_ACTION_ADD) == l->valid) {
        fw_assert(s, "link %u: action %u, and it is%s there", id, action, l->valid ? "" : " not");
        return false;
    }
    if (action == FW_CTXT_ACTION_REMOVE) {
        *l = (FwLink){};
        return true;
    }
    if (action == FW_CTXT_ACTION_ADD) {
        *l = (FwLink){ .valid = true, .mac = mac & 3 };
    }
    if (mask & BIT(0)) {                        /* LINK_CONTEXT_MODIFY_ACTIVE */
        l->active = ldl_le_p(d + 28);
        l->phy = phy & 0xff;
        if (l->active && (l->phy >= ARRAY_SIZE(s->fwc.phy) || !s->fwc.phy[l->phy].valid)) {
            fw_assert(s, "link %u active on PHY context %u, which does not exist", id, l->phy);
            return false;
        }
    }
    m = &s->fwc.mac[l->mac];
    if (mask & BIT(1)) {                        /* rates, preamble, slot */
        m->cck = ldl_le_p(d + 36);
        m->ofdm = ldl_le_p(d + 40);
        m->short_preamble = ldl_le_p(d + 44);
        m->short_slot = ldl_le_p(d + 48);
    }
    if (mask & BIT(2)) {
        m->protection = ldl_le_p(d + 52) & BIT(0) ? BIT(3) : 0; /* LINK_PROT_FLG_TGG_PROTECT, kept as the older bit */
    }
    if (mask & BIT(3)) {                        /* QoS parameters */
        fw_check_edca(s, d + 60);
    }
    if (mask & BIT(4)) {                        /* beacon timing */
        m->bi = ldl_le_p(d + 136);
        m->dtim_interval = ldl_le_p(d + 140);
    }
    return true;
}

/* ---- stations ---- */

static bool fw_sta_has_queue(IwlState *s, uint32_t sta)
{
    int i;

    for (i = 1; i < NUM_TXQ; i++) {
        if (s->txq[i].valid && (s->txq[i].sta_mask & BIT(sta))) {
            return true;
        }
    }
    return false;
}

/* ADD_STA version 12 (iwl_mvm_add_sta_cmd) */
static bool fw_add_sta(IwlState *s, const IwlHcmd *c)
{
    const uint8_t *d = c->data;
    uint32_t mac = ldl_le_p(d + 4) & 0xff, flags = ldl_le_p(d + 20), msk = ldl_le_p(d + 24);
    uint8_t id = d[16];
    bool modify = d[0] & 1;

    if (id >= ARRAY_SIZE(s->fwc.sta) || s->fwc.sta[id].valid != modify) {
        fw_assert(s, "station %u %s", id, modify ? "changed, but it was never added" : "added twice");
        return false;
    }
    if (mac >= ARRAY_SIZE(s->fwc.mac) || !s->fwc.mac[mac].valid) {
        fw_assert(s, "station %u for MAC context %u, which does not exist", id, mac);
        return false;
    }
    if (!modify) {
        s->fwc.sta[id] = (FwSta){ .valid = true, .mac = mac };
        memcpy(s->fwc.sta[id].addr, d + 8, 6);
    }
    if (msk & BIT(12)) {                        /* STA_FLG_DRAIN_FLOW */
        s->fwc.sta[id].drain = flags & BIT(12);
    }
    return true;
}

/* STA_CONFIG_CMD (MLD): id, link, two addresses; adds or changes */
static bool fw_sta_config(IwlState *s, const IwlHcmd *c)
{
    uint32_t id = ldl_le_p(c->data), link = ldl_le_p(c->data + 4);

    if (id >= ARRAY_SIZE(s->fwc.sta) || link >= ARRAY_SIZE(s->fwc.link) || !s->fwc.link[link].valid) {
        fw_assert(s, "station %u on link %u, which does not exist", id, link);
        return false;
    }
    if (!s->fwc.sta[id].valid) {
        s->fwc.sta[id] = (FwSta){ .valid = true };
    }
    s->fwc.sta[id].mac = s->fwc.link[link].mac;
    memcpy(s->fwc.sta[id].addr, c->data + 16, 6);
    return true;
}

static bool fw_remove_sta(IwlState *s, uint32_t id)
{
    if (id >= ARRAY_SIZE(s->fwc.sta) || !s->fwc.sta[id].valid) {
        fw_assert(s, "station %u removed, but it was never added", id);
        return false;
    }
    if (fw_sta_has_queue(s, id)) {
        fw_assert(s, "station %u removed while it has a TX queue", id);
        return false;
    }
    s->fwc.sta[id] = (FwSta){};
    return true;
}

/* TLC_MNG_CONFIG_CMD version 4: the station, then mode, chains, rates: from now on it picks rates for it */
static bool fw_tlc_config(IwlState *s, const IwlHcmd *c)
{
    uint8_t id = c->data[0];

    if (id >= ARRAY_SIZE(s->fwc.sta) || !s->fwc.sta[id].valid) {
        fw_assert(s, "rate scaling for station %u, which does not exist", id);
        return false;
    }
    if (!(c->data[6] & s->antennas)) {
        BAD(s, "rate scaling with TX chains 0x%x on a card with antennas 0x%x", c->data[6], s->antennas);
    }
    s->fwc.sta[id].tlc = true;
    return true;
}

/* ---- what all that is for ---- */

/* the PHY context a station's frames go out on, or NULL */
static FwPhy *fw_sta_phy(IwlState *s, uint32_t sta)
{
    int i;

    for (i = 0; sta < ARRAY_SIZE(s->fwc.sta) && s->fwc.sta[sta].valid && i < ARRAY_SIZE(s->fwc.link); i++) {
        FwLink *l = &s->fwc.link[i];

        if (l->active && l->mac == s->fwc.sta[sta].mac) {
            return &s->fwc.phy[l->phy];
        }
    }
    return NULL;
}

/* whether the radio receives on the channel of the access point the client is with */
static bool fw_receives(IwlState *s)
{
    int i;

    if (s->scan_away) {
        return false;                           /* off on a scan that was given no limit */
    }
    for (i = 0; i < ARRAY_SIZE(s->fwc.link); i++) {
        FwPhy *p = &s->fwc.phy[s->fwc.link[i].phy];

        if (!s->fwc.link[i].active || p->channel != s->bss->channel) {
            continue;
        }
        if (!((p->chains >> 1) & 7)) {
            BAD_ONCE(s, T_CHAINS, "the PHY context was never given receive antennas (RLC_CONFIG_CMD): nothing from the "
                     "access point is received");
            return false;
        }
        return true;
    }
    return false;
}

/* a second after the association: what the driver told the firmware about this network against what it is */
static void fw_check_associated(IwlState *s)
{
    uint16_t cap = anx_ap_capability(s->bss);
    FwMac *m = NULL;
    int i;

    for (i = 0; i < ARRAY_SIZE(s->fwc.link); i++) {
        if (s->fwc.link[i].active) {
            m = &s->fwc.mac[s->fwc.link[i].mac];
        }
    }
    if (!m || !m->valid || !m->assoc) {
        BAD_ONCE(s, T_ASSOC, "associated, but the firmware's MAC context does not say so");
        return;
    }
    fw_check_rates(s, s->bss, m->cck, m->ofdm);
    if (m->legacy && memcmp(m->bssid, s->bss->bssid, 6)) {
        BAD_ONCE(s, T_BSSID, "the MAC context has another BSSID than the access point");
    }
    if ((m->aid & 0x3fff) != 1) {
        BAD_ONCE(s, T_AID, "the MAC context has association id %u, the access point gave 1", m->aid);
    }
    if (!!m->short_slot != !!(cap & 0x0400)) {
        BAD_ONCE(s, T_SLOT, "the network uses %s slots, the MAC context says %s", cap & 0x0400 ? "short" : "long",
                 m->short_slot ? "short" : "long");
    }
    if (s->bss->channel <= 14 && !!(m->protection & BIT(3)) != anx_ap_protection(s->bss)) {
        BAD_ONCE(s, T_PROT, "the network %s 802.11g protection, the MAC context says %s",
                 anx_ap_protection(s->bss) ? "asks for" : "needs no", m->protection & BIT(3) ? "on" : "off");
    }
    if (m->bi != 100 || m->dtim_interval != 200 || (m->legacy && !m->dtim_tsf)) {
        BAD_ONCE(s, T_DTIM, "beacon timing: interval %u, DTIM interval %u, DTIM clock %s; the network has 100 and 200",
                 m->bi, m->dtim_interval, m->legacy ? m->dtim_tsf ? "set" : "not set" : "-");
    }
}

/* a TX command's rate (the version-2 format) when the driver picks it; returns it in 500 kb/s, 0: not a legacy one */
static unsigned fw_tx_rate(IwlState *s, uint32_t r, int channel)
{
    static const uint8_t cck[] = { 2, 4, 11, 22 }, ofdm[] = { 12, 18, 24, 36, 48, 72, 96, 108 };
    unsigned ant = (r >> 14) & 3, mod = (r >> 8) & 7;

    if (!ant || (ant & ~s->antennas)) {
        BAD_ONCE(s, T_ANT, "frame sent on antennas 0x%x, the card has 0x%x", ant, s->antennas);
    }
    if (mod > 1) {
        return 0;
    }
    if (mod == 0 && channel > 14) {
        BAD_ONCE(s, T_CCK5, "frame at a CCK rate on 5 GHz");
    }
    return mod ? ofdm[r & 7] : cck[r & 3];
}

/* ---- command lengths ---- */

/* the sizes of the structures this firmware's command versions (its TLV 48) have; 0: any */
static bool fw_length_ok(IwlState *s, const IwlHcmd *c)
{
    static const struct { uint16_t id, len; } sizes[] = {
        { WIDE(LONG_GROUP, 0x08), 32 }, { WIDE(LONG_GROUP, 0x0c), 12 }, { WIDE(LONG_GROUP, 0x0d), 1940 },
        { WIDE(LONG_GROUP, 0x0e), 8 }, { WIDE(LONG_GROUP, 0x18), 48 }, { WIDE(LONG_GROUP, 0x19), 4 },
        { WIDE(LONG_GROUP, 0x1e), 8 }, { WIDE(LONG_GROUP, 0x28), 148 }, { WIDE(LONG_GROUP, 0x2b), 28 },
        { WIDE(LONG_GROUP, 0x6a), 28 }, { WIDE(LONG_GROUP, 0x77), 4 }, { WIDE(LONG_GROUP, 0x98), 4 },
        { WIDE(LONG_GROUP, 0x9b), 8 }, { WIDE(LONG_GROUP, 0xa9), 40 }, { WIDE(LONG_GROUP, 0xc8), 28 },
        { WIDE(LONG_GROUP, 0xd1), 92 }, { WIDE(LONG_GROUP, 0xd2), 60 },
        { WIDE(SYSTEM_GROUP, 0x01), 8 }, { WIDE(SYSTEM_GROUP, 0x03), 4 },
        { WIDE(MAC_CONF_GROUP, 0x05), 24 }, { WIDE(MAC_CONF_GROUP, 0x08), 52 }, { WIDE(MAC_CONF_GROUP, 0x09), 208 },
        { WIDE(MAC_CONF_GROUP, 0x0a), 96 }, { WIDE(MAC_CONF_GROUP, 0x0c), 4 },
        { WIDE(PHY_OPS_GROUP, 0x04), 20 },
        { WIDE(DATA_PATH_GROUP, 0x08), 32 }, { WIDE(DATA_PATH_GROUP, 0x0f), 28 }, { WIDE(DATA_PATH_GROUP, 0x17), 36 },
        { WIDE(DATA_PATH_GROUP, 0x18), 80 },
        { WIDE(REGULATORY_AND_NVM_GROUP, 0x00), 4 }, { WIDE(REGULATORY_AND_NVM_GROUP, 0x02), 4 },
    };
    uint16_t id = WIDE(c->group, c->cmd);
    int i;

    for (i = 0; i < ARRAY_SIZE(sizes); i++) {
        if (sizes[i].id == id && c->len != sizes[i].len) {
            fw_assert(s, "command %02x.%02x with %u bytes, its structure has %u", c->group, c->cmd, c->len,
                      sizes[i].len);
            return false;
        }
    }
    return true;
}
