/*
 * Qualcomm WCN6855 / QCA6390 model: the trace.  With trace=on everything the driver and the chip tell each other goes to
 * the log (-D FILE), one line each, so that two drivers can be compared line by line:
 *
 *     T number seconds.microseconds kind fields...
 *
 * ">" is to the chip, "<" from it.  32-bit words are printed as numbers (eight digits), byte strings as they lie in memory.
 * What repeats without end (doorbells, descriptors) is printed trace-limit times for each register or ring, then only
 * counted; writing the property trace-mark starts a new part of the trace, with the counts told and begun again.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "hw/pci/pci_device.h"
#include "wcn6855.h"
#include "wcn6855_names.h"

static const char *name_of(const WcnName *t, int n, uint32_t id)
{
    for (int i = 0; i < n; i++) {
        if (t[i].id == id) {
            return t[i].name;
        }
    }
    return "?";
}

void wcn_tr_line(WcnState *s, const char *fmt, ...)
{
    FILE *f = qemu_log_trylock();
    int64_t us = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
    va_list ap;

    if (f) {
        fprintf(f, "T %u %u.%06u ", ++s->tr_seq, (uint32_t)(us / 1000000), (uint32_t)(us % 1000000));
        va_start(ap, fmt);
        vfprintf(f, fmt, ap);
        va_end(ap);
        fputc('\n', f);
        qemu_log_unlock(f);
    }
}

/* whether one more line of this kind may be printed; KEY is a register or an address no register has */
bool wcn_tr_more(WcnState *s, uint64_t key)
{
    uint32_t n;

    if (!s->trace) {
        return false;
    }
    n = GPOINTER_TO_UINT(g_hash_table_lookup(s->tr_count, GSIZE_TO_POINTER(key))) + 1;
    g_hash_table_insert(s->tr_count, GSIZE_TO_POINTER(key), GUINT_TO_POINTER(n));
    return !s->trace_limit || n <= s->trace_limit;
}

static int by_key(gconstpointer a, gconstpointer b, gpointer unused)
{
    uint64_t x = GPOINTER_TO_SIZE(a), y = GPOINTER_TO_SIZE(b);

    return x < y ? -1 : x > y;
}

static void key_text(WcnState *s, uint64_t key, char *out, size_t n)
{
    static const char *const kind[] = {
        [TR_REG_W >> 60] = "reg w", [TR_REG_R >> 60] = "reg r", [TR_RING >> 60] = "ring", [TR_REFILL >> 60] = "refill",
        [TR_IRQ >> 60] = "irq",
    };
    uint32_t v = key;

    if (key >> 60 == TR_RING >> 60) {
        snprintf(out, n, "%s %s%d", v >> 16 ? "frames of" : "entries of", wcn_ring_name(s->rings[v & 0xffff].type),
                 s->rings[v & 0xffff].num);
    } else {
        char l[40];

        wcn_reg_label(s, key, l, sizeof(l));
        snprintf(out, n, "%s 0x%08x%s%s", kind[key >> 60] ?: "?", v, *l ? " " : "", l);
    }
}

/* what was only counted; then everything counts from zero again */
void wcn_tr_counts(WcnState *s)
{
    GList *k, *i;

    if (!s->trace) {
        return;
    }
    k = g_list_sort_with_data(g_hash_table_get_keys(s->tr_count), by_key, NULL);
    for (i = k; i; i = i->next) {
        uint32_t n = GPOINTER_TO_UINT(g_hash_table_lookup(s->tr_count, i->data));

        if (s->trace_limit && n > s->trace_limit) {
            char b[96];

            key_text(s, GPOINTER_TO_SIZE(i->data), b, sizeof(b));
            wcn_tr_line(s, "count %s: %u in all, the first %u above", b, n, s->trace_limit);
        }
    }
    g_list_free(k);
    g_hash_table_remove_all(s->tr_count);
}

/* ------------------------------------------------------------------ forms */

static void add_words(GString *o, const uint8_t *p, size_t len)
{
    size_t i;

    for (i = 0; i + 4 <= len; i += 4) {
        g_string_append_printf(o, "%s%08x", i ? " " : "", ldl_le_p(p + i));
    }
    for (; i < len; i++) {
        g_string_append_printf(o, "%s%02x", i & 3 ? "" : " +", p[i]);
    }
}

static void add_bytes(GString *o, const uint8_t *p, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        g_string_append_printf(o, "%02x", p[i]);
    }
}

/* long ones by their length and hash */
static void add_data(GString *o, const uint8_t *p, size_t len)
{
    if (len > 512) {
        g_autofree char *sum = g_compute_checksum_for_data(G_CHECKSUM_SHA256, p, len);

        g_string_append_printf(o, "sha256:%.16s", sum);
    } else {
        add_bytes(o, p, len);
    }
}

void wcn_tr_words(WcnState *s, const char *what, const void *p, size_t len)
{
    g_autoptr(GString) o = g_string_new(NULL);

    if (s->trace) {
        add_words(o, p, len);
        wcn_tr_line(s, "%s: %s", what, o->str);
    }
}

void wcn_tr_bytes(WcnState *s, const char *what, const void *p, size_t len)
{
    g_autoptr(GString) o = g_string_new(NULL);

    if (s->trace) {
        add_bytes(o, p, len);
        wcn_tr_line(s, "%s, %zu bytes: %s", what, len, o->str);
    }
}

/* tag and length, then the words; byte arrays as bytes, arrays of structures in brackets */
static void add_wmi(GString *o, const uint8_t *p, size_t len, int depth)
{
    size_t i = 0;

    while (i + 4 <= len) {
        uint32_t h = ldl_le_p(p + i), l = h & 0xffff, tag = h >> 16;

        if (i + 4 + l > len) {
            break;
        }
        g_string_append_printf(o, " {0x%x:%u ", tag, l);
        if (tag == 0x11) {
            add_bytes(o, p + i + 4, l);
        } else if (tag == 0x12 && depth < 3) {
            add_wmi(o, p + i + 4, l, depth + 1);
        } else {
            add_words(o, p + i + 4, l);
        }
        g_string_append_c(o, '}');
        i += 4 + l;
    }
    if (i < len) {
        g_string_append(o, " rest ");
        add_bytes(o, p + i, len - i);
    }
}

/* P: the HTC header, the WMI header, the TLVs */
void wcn_tr_wmi(WcnState *s, bool to_chip, const uint8_t *p, size_t len)
{
    g_autoptr(GString) o = g_string_new(NULL);
    uint32_t id;

    if (!s->trace || len < 12) {
        return;
    }
    id = ldl_le_p(p + 8) & 0xffffff;
    add_wmi(o, p + 12, len - 12, 0);
    wcn_tr_line(s, "wmi %c 0x%05x %s, htc %08x %08x, wmi %08x, %zu bytes:%s", to_chip ? '>' : '<', id,
                to_chip ? name_of(wmi_cmd_names, ARRAY_SIZE(wmi_cmd_names), id) :
                          name_of(wmi_event_names, ARRAY_SIZE(wmi_event_names), id),
                ldl_le_p(p), ldl_le_p(p + 4), ldl_le_p(p + 8), len - 12, o->str);
}

void wcn_tr_htc(WcnState *s, bool to_chip, int ce, const uint8_t *p, size_t len)
{
    static const char *const ctl[] = { "?", "ready", "connect service", "connect answer", "set-up complete",
                                       "set-up complete (ext)" };
    static const struct {
        uint8_t t;
        const char *n;
    } to[] = { { 0, "version request" }, { 2, "aggregation" }, { 0xb, "ring set-up" }, { 0xc, "ring selection" },
               { 0x10, "ext statistics" }, { 0x11, "ppdu statistics" } },
      from[] = { { 0, "version" }, { 3, "peer map" }, { 4, "peer unmap" }, { 0x1e, "peer map v2" }, { 0x1f, "peer unmap v2" } };
    g_autoptr(GString) o = g_string_new(NULL);
    const char *n = "";
    uint8_t ep;

    if (!s->trace || len < 8) {
        return;
    }
    ep = p[0];
    if (ep == EP_WMI) {
        wcn_tr_wmi(s, to_chip, p, len);
        return;
    }
    if (ep == EP_CTRL && len >= 12) {
        uint32_t m = ldl_le_p(p + 8) & 0xffff;

        n = p[1] & 2 ? "credits" : m < ARRAY_SIZE(ctl) ? ctl[m] : "?";
    } else if (ep == EP_HTT && len >= 12) {
        n = "?";
        for (int i = 0; i < (to_chip ? ARRAY_SIZE(to) : ARRAY_SIZE(from)); i++) {
            if ((to_chip ? to[i].t : from[i].t) == p[8]) {
                n = to_chip ? to[i].n : from[i].n;
            }
        }
    }
    add_words(o, p + 8, len - 8);
    wcn_tr_line(s, "%s %c ce %d, htc %08x %08x, %s, %zu bytes: %s", ep == EP_HTT ? "htt" : "htc", to_chip ? '>' : '<', ce,
                ldl_le_p(p), ldl_le_p(p + 4), n, len - 8, o->str);
}

/* P: the QMI header (kind, transaction, message, length) and its TLVs */
void wcn_tr_qmi(WcnState *s, bool to_chip, const uint8_t *p, size_t len)
{
    static const WcnName names[] = {
        { 0x20, "IND_REGISTER" }, { 0x21, "FW_READY" }, { 0x22, "WLAN_MODE" }, { 0x23, "WLAN_CFG" }, { 0x24, "TARGET_CAP" },
        { 0x25, "BDF_DOWNLOAD" }, { 0x2f, "WLAN_INI" }, { 0x34, "HOST_CAP" }, { 0x35, "REQUEST_MEM" }, { 0x36, "RESPOND_MEM" },
        { 0x37, "FW_MEM_READY" }, { 0x38, "FW_INIT_DONE" }, { 0x3c, "M3_INFO" }, { 0x4c, "DEVICE_INFO" },
    };
    static const char *const kinds[] = { "request", "?", "answer", "?", "indication" };
    g_autoptr(GString) o = g_string_new(NULL);
    size_t i = 7;

    if (!s->trace || len < 7) {
        return;
    }
    while (i + 3 <= len && i + 3 + lduw_le_p(p + i + 1) <= len) {
        uint16_t l = lduw_le_p(p + i + 1);

        g_string_append_printf(o, " {0x%02x:%u ", p[i], l);
        add_data(o, p + i + 3, l);
        g_string_append_c(o, '}');
        i += 3 + l;
    }
    if (i < len) {
        g_string_append(o, " rest ");
        add_data(o, p + i, len - i);
    }
    wcn_tr_line(s, "qmi %c 0x%02x %s %s, transaction %u, %u bytes:%s", to_chip ? '>' : '<', lduw_le_p(p + 3),
                name_of(names, ARRAY_SIZE(names), lduw_le_p(p + 3)), kinds[MIN(p[0], 4)], lduw_le_p(p + 1),
                lduw_le_p(p + 5), o->str);
}

/* one MHI context: 44 bytes at ADDR */
void wcn_tr_ctx(WcnState *s, const char *kind, int n, uint64_t addr)
{
    uint8_t c[44];

    if (s->trace) {
        pci_dma_read(PCI_DEVICE(s), addr, c, sizeof(c));
        wcn_tr_line(s, "mhi context %s %d at 0x%" PRIx64 ": %08x %08x %08x, base 0x%" PRIx64 ", length 0x%" PRIx64
                    ", rp 0x%" PRIx64 ", wp 0x%" PRIx64, kind, n, addr, ldl_le_p(c), ldl_le_p(c + 4), ldl_le_p(c + 8),
                    ldq_le_p(c + 12), ldq_le_p(c + 20), ldq_le_p(c + 28), ldq_le_p(c + 36));
    }
}

/* ------------------------------------------------------------------ PCI configuration */

static const char *cap_name(PCIDevice *d, uint32_t addr, uint32_t *off)
{
    static const WcnName caps[] = { { PCI_CAP_ID_PM, "PM" }, { PCI_CAP_ID_MSI, "MSI" }, { PCI_CAP_ID_EXP, "PCIe" } };
    int best = 0;

    if (addr >= PCI_CONFIG_SPACE_SIZE) {
        *off = addr;
        return "ext";
    }
    for (int p = d->config[PCI_CAPABILITY_LIST]; p; p = d->config[p + 1]) {
        if (p <= addr && p > best) {
            best = p;
        }
    }
    *off = addr - best;
    return best ? name_of(caps, ARRAY_SIZE(caps), d->config[best]) : "header";
}

void wcn_tr_config(WcnState *s, uint32_t addr, uint32_t val, int len)
{
    uint32_t off;
    const char *n;

    if (s->trace) {
        n = cap_name(PCI_DEVICE(s), addr, &off);
        wcn_tr_line(s, "cfg w 0x%03x %d 0x%0*x %s+0x%x", addr, len, len * 2, val, n, off);
    }
}
