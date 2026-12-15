/*
 * A PCI device that answers with another device's identity
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/pci/pci_identity.h"
#include "system/reset.h"

typedef struct Patch {
    PCIDevice *dev;
    unsigned off, len;
    bool late;
    uint8_t *data, *was, *was_wmask;
} Patch;

static GPtrArray *patches;
static bool late_shown, tables_read;

static void patch_show(Patch *p)
{
    memcpy(p->dev->config + p->off, p->data, p->len);
    memset(p->dev->wmask + p->off, 0, p->len);
}

static void patch_hide(Patch *p)
{
    memcpy(p->dev->config + p->off, p->was, p->len);
    memcpy(p->dev->wmask + p->off, p->was_wmask, p->len);
}

/* A reset starts the firmware again, and a device's own reset may have rewritten its registers. */
static void identity_reset(void *opaque)
{
    for (unsigned i = 0; i < patches->len; i++) {
        Patch *p = g_ptr_array_index(patches, i);

        if (!p->late) {
            patch_show(p);
        } else if (late_shown) {
            patch_hide(p);
        }
    }
    late_shown = tables_read = false;
}

void pci_identity_tables_read(void)
{
    tables_read = true;
}

void pci_identity_firmware_done(void)
{
    if (!patches || late_shown || !tables_read) {
        return;
    }
    late_shown = true;
    for (unsigned i = 0; i < patches->len; i++) {
        Patch *p = g_ptr_array_index(patches, i);

        if (p->late) {
            /* what the firmware programmed up to now is what the next start has to find */
            patch_show(p);
        }
    }
}

void pci_identity_patch(PCIDevice *d, unsigned off, const uint8_t *data, unsigned len, bool late)
{
    Patch *p = g_new0(Patch, 1);

    assert(off + len <= pci_config_size(d));
    if (!patches) {
        patches = g_ptr_array_new();
        qemu_register_reset(identity_reset, NULL);
    }
    p->dev = PCI_DEVICE(object_ref(OBJECT(d)));
    p->off = off;
    p->len = len;
    p->late = late;
    p->data = g_memdup2(data, len);
    p->was = g_memdup2(d->config + off, len);
    p->was_wmask = g_memdup2(d->wmask + off, len);
    g_ptr_array_add(patches, p);
    if (!late) {
        patch_show(p);
    }
}

bool pci_identity_apply(PCIDevice *d, const char *file, bool late, Error **errp)
{
    g_autofree char *buf = NULL;
    g_autoptr(GError) err = NULL;
    const uint8_t *c;
    gsize len;

    if (!g_file_get_contents(file, &buf, &len, &err)) {
        error_setg(errp, "x-identity: %s", err->message);
        return false;
    }
    if (len < PCI_CONFIG_HEADER_SIZE) {
        error_setg(errp, "x-identity: %s is no config space (%zu bytes)", file, (size_t)len);
        return false;
    }
    c = (const uint8_t *)buf;
    if ((c[PCI_HEADER_TYPE] & 0x7f) != (d->config[PCI_HEADER_TYPE] & 0x7f)) {
        error_setg(errp, "x-identity: %s has header type %u, this device %u", file,
                   c[PCI_HEADER_TYPE] & 0x7f, d->config[PCI_HEADER_TYPE] & 0x7f);
        return false;
    }
    pci_identity_patch(d, PCI_VENDOR_ID, c + PCI_VENDOR_ID, 4, late);
    pci_identity_patch(d, PCI_REVISION_ID, c + PCI_REVISION_ID, 4, late);
    /* the multifunction bit; the type is the same, see above */
    pci_identity_patch(d, PCI_HEADER_TYPE, c + PCI_HEADER_TYPE, 1, late);
    /* a model that raises INTx needs its pin, so a recorded 0 is not taken over */
    if (c[PCI_INTERRUPT_PIN]) {
        pci_identity_patch(d, PCI_INTERRUPT_PIN, c + PCI_INTERRUPT_PIN, 1, late);
    }
    if (d->identity_copy) {
        /* OFFSET+LENGTH[:OFFSET+LENGTH...], in hexadecimal */
        g_auto(GStrv) l = g_strsplit(d->identity_copy, ":", -1);

        for (unsigned i = 0; l[i]; i++) {
            unsigned off, n;

            if (sscanf(l[i], "%x+%x", &off, &n) != 2 || !n || off + n > len || off + n > pci_config_size(d)) {
                error_setg(errp, "x-identity-copy: '%s' is not OFFSET+LENGTH in %s", l[i], file);
                return false;
            }
            pci_identity_patch(d, off, c + off, n, late);
        }
    }
    if ((c[PCI_HEADER_TYPE] & 0x7f) == PCI_HEADER_TYPE_NORMAL) {
        pci_identity_patch(d, PCI_SUBSYSTEM_VENDOR_ID, c + PCI_SUBSYSTEM_VENDOR_ID, 4, late);
    } else {
        /* a bridge has its subsystem in a capability */
        uint8_t mine = pci_find_capability(d, PCI_CAP_ID_SSVID);
        unsigned n = 48, pos = c[PCI_CAPABILITY_LIST] & ~3;

        while (mine && n-- && pos >= PCI_CONFIG_HEADER_SIZE && pos + 8 <= len) {
            if (c[pos] == PCI_CAP_ID_SSVID) {
                pci_identity_patch(d, mine + PCI_SSVID_VENDOR_ID, c + pos + PCI_SSVID_VENDOR_ID, 4, late);
                break;
            }
            pos = c[pos + 1] & ~3;
        }
    }
    return true;
}
