/*
 * The AX210 generation's host interface for the Intel Wi-Fi model (iwl-ax200.c includes this file; the layouts are in
 * iwl-gen3.h). The firmware behaviour (commands, scan, the access points) is the AX200's; this file is the transport:
 *
 *  - boot: the context information (a small structure) points at a "peripheral scratch" with the firmware sections and
 *    the receive ring, and a separate image loader (IML) has to be there; the auto-function-boot bit of
 *    CSR_HW_IF_CONFIG_REG enables it and UREG_CPU_INIT_RUN starts it;
 *  - after ALIVE the driver finds the card's section of the PNVM file by the SKU id ALIVE carries, puts it in host
 *    memory, writes its address into the peripheral scratch and rings a doorbell; the firmware answers with
 *    PNVM_INIT_COMPLETE (a card without a SKU id, or a driver without the file, rings the doorbell all the same);
 *  - receive: the driver gives 16-byte transfer descriptors, gets 32-byte completion descriptors and a 16-bit count
 *    of closed buffers; a received frame comes with the 64-byte "v3" descriptor;
 *  - transmit: TX_CMD version 10, and write pointers that run on to 16 bits.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

static uint32_t legacy_rate(int channel);
static void respond_status(IwlState *s, const IwlHcmd *c, uint32_t status);

/* the generation's identity beyond the PCI ids: the SKU id, and for a So part with an HR radio the error tables of
 * its own firmware file (iwlwifi-so-a0-hr-b0-89) unless the instance sets them */
static void g3_identity(IwlState *s, const IwlVariant *v)
{
    uint32_t rf_type = (s->rf_id >> 12) & 0xfff;

    s->g3.sku_id[0] = s->sku_id == UINT32_MAX ? v->sku_id : s->sku_id;
    if ((rf_type == 0x10a || rf_type == 0x10c) && s->lmac_err_table == v->lmac_err_table &&
        s->umac_err_table == v->umac_err_table) {
        s->lmac_err_table = 0x004f7cb8;
        s->umac_err_table = 0x00472db8;
    }
}

/* ---- the files the driver loads, when the test names them (fw-file, pnvm-file) ---------------------------- */

/* walks an iwlwifi TLV file; NULL at the end */
static const uint8_t *g3_tlv(const uint8_t *p, const uint8_t *end, uint32_t *type, uint32_t *len)
{
    if (end - p < 8) {
        return NULL;
    }
    *type = ldl_le_p(p);
    *len = ldl_le_p(p + 4);
    return *len <= end - p - 8 ? p + 8 : NULL;
}

static bool g3_guest_has(IwlState *s, uint64_t addr, const uint8_t *want, uint32_t len)
{
    g_autofree uint8_t *got = g_malloc(len);

    return addr && pci_dma_read(PCI_DEVICE(s), addr, got, len) == MEMTX_OK && !memcmp(got, want, len);
}

/* the image loader and the three section lists against the firmware file, byte for byte: the card's ROM checks their
 * signatures, so anything else does not boot.  True when there is no file to compare with. */
static bool g3_image_ok(IwlState *s)
{
    static const char *const list[] = { "LMAC", "UMAC", "paging" };
    static const uint32_t at[] = { 64 * 8, 0, 128 * 8 };    /* in the image map: umac, lmac, virtual */
    uint64_t iml = ((uint64_t)reg32(s, CSR_IML_DATA_ADDR + 4) << 32) | reg32(s, CSR_IML_DATA_ADDR), entry;
    const uint8_t *p, *d, *end;
    uint32_t type, len;
    int part = 0, n = 0, total = 0;
    g_autofree char *file = NULL;
    size_t size;

    if (!s->fw_file) {
        return true;
    }
    if (!g_file_get_contents(s->fw_file, &file, &size, NULL) || size < 88) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: cannot read fw-file %s\n", s->fw_file);
        return false;
    }
    end = (const uint8_t *)file + size;
    for (p = (const uint8_t *)file + 88; (d = g3_tlv(p, end, &type, &len)); p = d + ROUND_UP(len, 4)) {
        if (type == 52 && (reg32(s, CSR_IML_SIZE_ADDR) != len || !g3_guest_has(s, iml, d, len))) {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: the image loader is not the firmware file's\n");
            return false;
        }
        if ((type != 19 && type != 24) || len < 4) {
            continue;
        }
        if (ldl_le_p(d) == 0xffffcccc || ldl_le_p(d) == 0xaaaabbbb) {
            part = ldl_le_p(d) == 0xffffcccc ? 1 : 2;
            n = 0;
            continue;
        }
        if (n >= 64) {
            break;
        }
        pci_dma_read(PCI_DEVICE(s), s->g3.scratch_ba + IWL_PRPH_SCRATCH_DRAM_OFF + at[part] + n * 8, &entry, 8);
        if (!g3_guest_has(s, le64_to_cpu(entry), d + 4, len - 4)) {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: %s section %d is not the firmware file's\n", list[part], n);
            return false;
        }
        n++;
        total++;
    }
    DBG(s, "the image loader and %d firmware sections are the file's", total);
    return total > 0;
}

/* whether the firmware file takes its PNVM in pieces, through an array of addresses (capability 32) */
static bool g3_fw_fragmented(IwlState *s)
{
    const uint8_t *p, *d, *end;
    uint32_t type, len;
    g_autofree char *file = NULL;
    size_t size;

    if (!s->fw_file || !g_file_get_contents(s->fw_file, &file, &size, NULL) || size < 88) {
        return false;
    }
    end = (const uint8_t *)file + size;
    for (p = (const uint8_t *)file + 88; (d = g3_tlv(p, end, &type, &len)); p = d + ROUND_UP(len, 4)) {
        if (type == 30 && len >= 8 && ldl_le_p(d) == 1) {
            return ldl_le_p(d + 4) & 1;
        }
    }
    return false;
}

/* the PNVM the driver handed over against this card's section of the file, in the form this firmware takes; 0 is good */
static uint32_t g3_pnvm_check(IwlState *s, uint64_t base, uint32_t size)
{
    uint32_t mac = (s->hw_rev >> 4) & 0xfff, rf = (s->rf_id >> 12) & 0xfff, type, len, total = 0;
    bool frag = g3_fw_fragmented(s), mine = false, hw = false, found = false;
    const uint8_t *p, *d, *end, *seg[64];
    uint32_t seglen[64];
    int n = 0, i;
    g_autofree char *file = NULL;
    size_t fsize;

    if (!s->pnvm_file || !s->fw_file) {
        return 0;
    }
    if (!g_file_get_contents(s->pnvm_file, &file, &fsize, NULL)) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: cannot read pnvm-file %s\n", s->pnvm_file);
        return 1;
    }
    end = (const uint8_t *)file + fsize;
    for (p = (const uint8_t *)file; (d = g3_tlv(p, end, &type, &len)); p = d + ROUND_UP(len, 4)) {
        if (type == 64 && len >= 12) {          /* the next SKU's section */
            if (mine && hw && n) {
                break;
            }
            mine = ldl_le_p(d) == s->g3.sku_id[0] && ldl_le_p(d + 4) == s->g3.sku_id[1] &&
                   ldl_le_p(d + 8) == s->g3.sku_id[2];
            hw = false;
            n = total = 0;
        } else if (mine && type == 58 && len >= 4) {
            hw |= lduw_le_p(d) == mac && lduw_le_p(d + 2) == rf;
        } else if (mine && type == 19 && len > 4 && ldl_le_p(d) != 0xddddeeee && n < 64) {
            seg[n] = d + 4;
            seglen[n++] = len - 4;
            total += len - 4;
        }
    }
    found = mine && hw && n;
    if (!found || !size) {
        if (found != !!size) {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: the PNVM file has %s section for this card, the driver gave %u "
                          "bytes\n", found ? "a" : "no", size);
            return 2;
        }
        return 0;
    }
    if (size != total) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: PNVM of %u bytes, this card's section has %u\n", size, total);
        return 3;
    }
    for (i = 0; i < n; i++) {
        uint64_t at = base;

        if (frag) {
            pci_dma_read(PCI_DEVICE(s), base + i * 8, &at, 8);
            at = le64_to_cpu(at);
        }
        if (!g3_guest_has(s, at, seg[i], seglen[i])) {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: PNVM payload %d is not the file's (this firmware takes them %s)\n",
                          i, frag ? "through an array of addresses" : "back to back");
            return 4;
        }
        base += frag ? 0 : seglen[i];
    }
    DBG(s, "the PNVM is this card's section of the file, %d payloads %s", n, frag ? "in pieces" : "back to back");
    return 0;
}

/* a free receive buffer: its tag and address from the transfer descriptor */
static uint64_t g3_rxb_free(IwlState *s, RxQ *q, uint32_t slot, uint32_t *vid)
{
    IwlRxTransferDesc td;

    pci_dma_read(PCI_DEVICE(s), q->free_ba + (uint64_t)slot * sizeof(td), &td, sizeof(td));
    *vid = le16_to_cpu(td.rbid);
    return le64_to_cpu(td.addr);
}

/* hand a filled buffer back: a completion descriptor with its tag, then the closed count */
static void g3_rxb_done(IwlState *s, RxQ *q, uint32_t slot, uint32_t vid, uint32_t closed)
{
    IwlRxCompletionDesc cd = { .rbid = cpu_to_le16(vid), .flags = s->g3.split };
    uint16_t stts = cpu_to_le16(closed);

    pci_dma_write(PCI_DEVICE(s), q->used_ba + (uint64_t)slot * sizeof(cd), &cd, sizeof(cd));
    pci_dma_write(PCI_DEVICE(s), q->stts_ba, &stts, sizeof(stts));
}

/*
 * What follows the one packet in a buffer.  The card writes the packet and no more, so after it stands what an earlier,
 * longer packet left: bytes a neighbour chose, if that was one of his frames.  Here it is the worst case made certain:
 * at the next 64-byte boundary, where a driver that looks for a second packet would look, a received deauthentication
 * from the access point the client is with.  A driver that stops after the first packet, as this generation's must,
 * never sees it; one that walks the buffer loses its link.  The same trick with the status bits "decrypted" and "MIC
 * ok" would put a neighbour's data frame into a WPA2 network.
 */
static void g3_rxb_stale(IwlState *s, uint64_t buf, uint32_t off)
{
    uint8_t p[8 + sizeof(IwlRxMpduDescV3) + 26] = {};
    IwlRxMpduDescV3 *d = (IwlRxMpduDescV3 *)(p + 8);
    uint8_t *f = p + 8 + sizeof(*d);

    if (!s->bss || !s->associated || off + sizeof(p) > s->rb_bytes) {
        return;                                 /* the bytes that are there stay */
    }
    stl_le_p(p, sizeof(p) - 4);
    p[4] = REPLY_RX_MPDU_CMD;
    stw_le_p(p + 6, SEQ_RX_FRAME);
    d->mpdu_len = cpu_to_le16(26);
    d->mac_flags2 = 12;
    d->mac_phy_band = (s->bss->channel <= 14 ? PHY_BAND_24 : PHY_BAND_5) << 6;
    d->status = cpu_to_le32(IWL_RX_MPDU_STATUS_CRC_OK | IWL_RX_MPDU_STATUS_OVERRUN_OK);
    d->reorder_data = cpu_to_le32(IWL_RX_REORDER_DATA_INVALID_BAID << 24);
    d->energy_a = d->energy_b = -s->bss->rssi;
    d->channel = s->bss->channel;
    f[0] = 0xc0;                                /* deauthentication, reason 7 */
    memcpy(f + 4, s->link.sta, 6);
    memcpy(f + 10, s->bss->bssid, 6);
    memcpy(f + 16, s->bss->bssid, 6);
    f[24] = 7;
    pci_dma_write(PCI_DEVICE(s), buf + off, p, sizeof(p));
}

/* test aid (qom-set DEV rx-split on): a packet too big for one buffer, as a faulty firmware or a sniffer gets: the
 * first descriptor says that it goes on, and the second buffer holds the rest, which is no packet but could read as one
 * (the same deauthentication as in g3_rxb_stale, at its start) */
static bool g3_get_split(Object *obj, Error **errp)
{
    return false;
}

static void g3_set_split(Object *obj, bool value, Error **errp)
{
    IwlState *s = IWL_AX200(obj);
    RxQ *q = &s->rxq[0];
    uint8_t head[64] = {};
    uint32_t vid;
    uint64_t buf;
    int i;

    if (!value || !s->gen3 || !s->associated || !g_queue_is_empty(&q->pending)) {
        return;
    }
    stl_le_p(head, s->rb_bytes + 100);
    head[4] = REPLY_RX_MPDU_CMD;
    stw_le_p(head + 6, SEQ_RX_FRAME);
    for (i = 0; i < 2 && rxq_has_free(q); i++) {
        buf = g3_rxb_free(s, q, q->idx & (q->size - 1), &vid);
        if (i) {
            g3_rxb_stale(s, buf, 0);
        } else {
            pci_dma_write(PCI_DEVICE(s), buf, head, sizeof(head));
        }
        s->g3.split = i == 0;
        q->idx = (q->idx + 1) & 0xfff;
        g3_rxb_done(s, q, (q->idx - 1) & (q->size - 1), vid, q->idx);
    }
    s->g3.split = false;
    DBG(s, "a packet split over two buffers");
    raise_cause(s, false, 0);
}

static void g3_kick(IwlState *s)
{
    PCIDevice *pd = PCI_DEVICE(s);
    uint64_t ba = ((uint64_t)reg32(s, CSR_CTXT_INFO_ADDR + 4) << 32) | reg32(s, CSR_CTXT_INFO_ADDR);
    uint32_t iml_size = reg32(s, CSR_IML_SIZE_ADDR);
    IwlCtxtInfoV2 ci;
    IwlPrphScratchCtrl sc;
    uint64_t umac0, lmac0;
    uint32_t flags, ext;

    if (!ba) {
        return;                                 /* the boot bit without a context information: nothing to boot */
    }
    fw_reset(s);
    pci_dma_read(pd, ba, &ci, sizeof(ci));
    s->g3.ctxt_ba = ba;
    s->g3.scratch_ba = le64_to_cpu(ci.prph_scratch_base_addr);
    if (!s->g3.scratch_ba) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: context info without a peripheral scratch\n");
        return;
    }
    pci_dma_read(pd, s->g3.scratch_ba, &sc, sizeof(sc));
    pci_dma_read(pd, s->g3.scratch_ba + IWL_PRPH_SCRATCH_DRAM_OFF, &umac0, 8);
    pci_dma_read(pd, s->g3.scratch_ba + IWL_PRPH_SCRATCH_DRAM_OFF + 64 * 8, &lmac0, 8);
    flags = le32_to_cpu(sc.control_flags);
    ext = (flags >> IWL_PRPH_SCRATCH_RB_SIZE_EXT_SHIFT) & 0xf;
    s->rb_bytes = ext == 8 ? 8 * KiB : ext == 9 ? 12 * KiB : ext == 10 ? 16 * KiB :
                  (flags & IWL_PRPH_SCRATCH_RB_SIZE_4K) ? 4 * KiB : 2 * KiB;
    s->rxq[0] = (RxQ){
        .valid = true,
        .free_ba = le64_to_cpu(sc.free_rbd_addr),
        .used_ba = le64_to_cpu(ci.mcr_base_addr),
        .stts_ba = le64_to_cpu(ci.cr_head_idx_arr_base_addr),
        .size = 1u << MIN(le16_to_cpu(ci.mcr_size), 12),
    };
    g_queue_init(&s->rxq[0].pending);
    s->cmd_queue = 0;
    s->txq[0] = (TxQ){
        .valid = true,
        .tfd_ba = le64_to_cpu(ci.mtr_base_addr),
        .size = 1u << (MIN(le16_to_cpu(ci.mtr_size), 12) + 3),
    };
    DBG(s, "gen3 context info at 0x%" PRIx64 ": mac_id 0x%x, flags 0x%x, rxq0 %u x %u bytes, cmd queue %u, "
        "umac img0 0x%" PRIx64 ", IML %u bytes", ba, le16_to_cpu(sc.mac_id), flags, s->rxq[0].size, s->rb_bytes,
        s->txq[0].size, le64_to_cpu(umac0), iml_size);
    if (!umac0 || !lmac0) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: peripheral scratch without firmware sections\n");
        return;
    }
    if (!iml_size || !reg32(s, CSR_IML_DATA_ADDR)) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: no image loader (IML): the firmware would not start\n");
        return;
    }
    if ((flags & (IWL_PRPH_SCRATCH_MTR_MODE | IWL_PRPH_SCRATCH_MTR_FORMAT)) !=
        (IWL_PRPH_SCRATCH_MTR_MODE | IWL_PRPH_SCRATCH_MTR_FORMAT)) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: scratch flags 0x%x: the firmware would look for other command "
                      "descriptors or answer elsewhere\n", flags);
        return;
    }
    if (!ci.tr_tail_idx_arr_base_addr || !ci.cr_tail_idx_arr_base_addr || !ci.prph_info_base_addr) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: no index arrays: the card would write to address 0\n");
        return;
    }
    if (!g3_image_ok(s) || !bring_up_ok(s)) {
        return;
    }
    s->g3.pnvm_done = false;
    s->g3.pnvm_size = 0;
    s->fw = FW_BOOTING;
    timer_mod(s->boot_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 5);
}

/* the PNVM doorbell: look at what the driver put in the peripheral scratch, then say it is done */
static void g3_pnvm_doorbell(IwlState *s)
{
    IwlPrphScratchCtrl sc;
    uint32_t status = 0;

    if (s->fw != FW_ALIVE) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: PNVM doorbell before ALIVE\n");
        return;
    }
    pci_dma_read(PCI_DEVICE(s), s->g3.scratch_ba, &sc, sizeof(sc));
    s->g3.pnvm_size = le32_to_cpu(sc.pnvm_size);
    if (s->g3.pnvm_size && !sc.pnvm_base_addr) {
        qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: PNVM size %u without an address\n", s->g3.pnvm_size);
    }
    DBG(s, "PNVM doorbell: %u bytes at 0x%" PRIx64 "%s", s->g3.pnvm_size, le64_to_cpu(sc.pnvm_base_addr),
        s->g3.pnvm_size ? "" : " (none: the driver found no section for this card)");
    status = cpu_to_le32(g3_pnvm_check(s, le64_to_cpu(sc.pnvm_base_addr), s->g3.pnvm_size));
    s->g3.pnvm_done = true;
    notify(s, REGULATORY_AND_NVM_GROUP, PNVM_INIT_COMPLETE_NTFY, &status, sizeof(status));
}

/* a peripheral register write on this generation (after the register file took it) */
static void g3_prph_write(IwlState *s, uint32_t addr, uint32_t val)
{
    addr &= 0x00ffffff;
    switch (addr) {
    case UREG_CPU_INIT_RUN + UMAC_PRPH_GEN3:
        if (!val || s->fw != FW_OFF) {
            break;
        }
        if (!(reg32(s, CSR_HW_IF_CONFIG_REG) & CSR_AUTO_FUNC_BOOT_ENA)) {
            qemu_log_mask(LOG_GUEST_ERROR, "iwl-gen3: CPU init run without the auto-function-boot bit\n");
            break;
        }
        g3_kick(s);
        break;
    case UREG_DOORBELL_TO_ISR6 + UMAC_PRPH_GEN3:
        if (val & UREG_DOORBELL_TO_ISR6_PNVM) {
            g3_pnvm_doorbell(s);
        }
        if ((val & UREG_DOORBELL_TO_ISR6_RESET_HANDSHAKE) == UREG_DOORBELL_TO_ISR6_RESET_HANDSHAKE) {
            /* the driver is about to reset the card and lets the firmware come to rest first */
            DBG(s, "reset handshake");
            raise_cause(s, true, MSIX_HW_CAUSE_RESET_DONE);
        }
        break;
    }
}

/* a peripheral register this generation answers by itself; true with the value in *VAL */
static bool g3_prph_read(IwlState *s, uint32_t addr, uint32_t *val)
{
    uint32_t rf = (s->rf_id >> 12) & 0xfff, step = (s->rf_id >> 8) & 0xf;
    uint32_t owner = GPOINTER_TO_UINT(g_hash_table_lookup(s->prph, GUINT_TO_POINTER(WFPM_CTRL_REG + UMAC_PRPH_GEN3)));

    switch (addr & 0x00ffffff) {
    case SD_REG_VER_GEN2:
        if (!(owner & WFPM_AUX_CTL_AUX_IF_MAC_OWNER)) {
            *val = PRPH_NO_ACCESS;
            return true;
        }
        *val = (rf == 0x10d ? 0x410 : rf == 0x10a ? 0x504 : rf == 0x10c ? 0x501 : 0) | step << 24 |
               (s->rf_id & BIT(28) ? BIT(19) : 0);
        return true;
    case WFPM_OTP_CFG1_ADDR + UMAC_PRPH_GEN3:
        *val = s->rf_id & BIT(28) ? BIT(4) : 0;
        return true;
    }
    return false;
}

/* ALIVE on this generation carries the SKU id the driver picks the PNVM section by */
static void g3_alive(IwlState *s, IwlAliveNtfV6 *a)
{
    int i;

    for (i = 0; i < 3; i++) {
        a->sku_id[i] = cpu_to_le32(s->g3.sku_id[i]);
    }
}

/* an 802.11 frame to the host with the 64-byte descriptor (see rx_mpdu) */
static void g3_rx_mpdu(IwlState *s, const uint8_t *frame, size_t len, int channel, int band, int rssi,
                       uint32_t extra_status)
{
    g_autofree uint8_t *p = g_malloc0(sizeof(IwlRxMpduDescV3) + len + 2);
    IwlRxMpduDescV3 *d = (IwlRxMpduDescV3 *)p;
    unsigned hdrlen = (frame[0] & 0x0c) == 0x08 ? anx_ap_header_len(frame) : 24;
    unsigned front = hdrlen + ((extra_status & IWL_RX_MPDU_STATUS_DECRYPTED) ? IEEE80211_CCMP_HDR_LEN : 0);
    unsigned pad = front & 3;                   /* as in rx_mpdu: the firmware aligns the payload */

    d->mpdu_len = cpu_to_le16(len + pad);
    d->mac_flags2 = ((hdrlen / 2) & IWL_RX_MPDU_MFLG2_HDR_LEN_MASK) | (pad ? IWL_RX_MPDU_MFLG2_PAD : 0);
    d->mac_phy_band = band << 6;
    d->status = cpu_to_le32(IWL_RX_MPDU_STATUS_CRC_OK | IWL_RX_MPDU_STATUS_OVERRUN_OK | extra_status);
    d->reorder_data = cpu_to_le32(IWL_RX_REORDER_DATA_INVALID_BAID << 24);
    d->rate_n_flags = cpu_to_le32(legacy_rate(band == PHY_BAND_24 ? channel : 36));
    d->energy_a = -rssi;
    d->energy_b = -rssi;
    d->channel = channel;
    d->gp2_on_air_rise = cpu_to_le32(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
    d->tsf_on_air_rise = cpu_to_le64(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
    memcpy(p + sizeof(*d), frame, MIN(front, len));
    if (len > front) {
        memcpy(p + sizeof(*d) + front + pad, frame + front, len - front);
    }
    rx_packet(s, 0, LEGACY_GROUP, REPLY_RX_MPDU_CMD, SEQ_RX_FRAME, p, sizeof(*d) + len + pad);
}

/* the fields of a TX command the model uses, from either layout: the frame length, the flags, the offload word,
 * and where the MAC header starts in the TFD's buffers */
static bool g3_tx_cmd(const GByteArray *buf, uint16_t *len, uint32_t *flags, uint32_t *offload, uint32_t *rate,
                      size_t *hdr_off)
{
    IwlTxCmdGen3 tx;

    if (buf->len < 4 + sizeof(tx)) {
        return false;
    }
    memcpy(&tx, buf->data + 4, sizeof(tx));
    *len = le16_to_cpu(tx.len);
    *flags = le16_to_cpu(tx.flags);
    *offload = le32_to_cpu(tx.offload_assist);
    *rate = le32_to_cpu(tx.rate_n_flags);
    *hdr_off = 4 + sizeof(tx);
    return true;
}

/* numbers that keep the driver content (see cmd_statistics): the signal of the access point, nothing measured */
static void g3_cmd_system_statistics(IwlState *s, const IwlHcmd *c)
{
    uint32_t energy = cpu_to_le32(s->bss ? -s->bss->rssi : 0);
    uint32_t cfg = c->len >= 4 ? ldl_le_p(c->data) : 0;
    uint32_t stamp = cpu_to_le32(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL));
    IwlStatsOperV3 o = { .time_stamp = stamp };
    IwlStatsOperPart1V4 p1 = { .time_stamp = stamp };
    int i;

    respond_status(s, c, 0);
    if (!(cfg & IWL_STATS_CFG_FLG_ON_DEMAND)) {
        return;                                 /* periodic statistics configured or disabled: none are sent */
    }
    for (i = 0; i < IWL_STATS_LINKS; i++) {
        o.per_link[i].beacon_filter_average_energy = energy;
        o.per_link[i].beacon_average_energy = energy;
    }
    for (i = 0; i < 16; i++) {
        o.per_sta_average_energy[i] = energy;
    }
    notify(s, STATISTICS_GROUP, STATISTICS_OPER_NOTIF, &o, sizeof(o));
    notify(s, STATISTICS_GROUP, STATISTICS_OPER_PART1_NOTIF, &p1, sizeof(p1));
    notify(s, SYSTEM_GROUP, SYSTEM_STATISTICS_END_NOTIF, &stamp, sizeof(stamp));
}

/* commands only this generation's firmware has; true if handled */
static bool g3_handle_cmd(IwlState *s, const IwlHcmd *c)
{
    switch (WIDE(c->group, c->cmd)) {
    case WIDE(SYSTEM_GROUP, SYSTEM_STATISTICS_CMD):
        g3_cmd_system_statistics(s, c);
        return true;
    }
    return false;
}
