/*
 * pci-recorded-stub: a PCI function nothing models, as a recording of its config space shows it
 *
 *   -device pci-recorded-stub,config=FILE,bars=0:0x1000:m64+2:0x20:io
 *
 * The identity and the capabilities are the recorded ones. The BARs have the given sizes; their registers keep what
 * is written and read zero before that. It never raises an interrupt. A driver that binds to it finds hardware that
 * does not answer, which is better than no device: the tree, the IDs and the firmware's names are right.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/pci_recorded_stub.h"
#include "migration/vmstate.h"
#include "trace.h"

#define TYPE_PCI_RECORDED_STUB "pci-recorded-stub"
OBJECT_DECLARE_SIMPLE_TYPE(RecordedStub, PCI_RECORDED_STUB)

/* registers beyond this are read as zero and lost when written */
#define STUB_KEPT 0x10000

void (*pci_recorded_stub_note)(PCIDevice *d, int bar, uint64_t addr, unsigned size, bool write, uint64_t val);

typedef struct StubBar {
    RecordedStub *s;
    MemoryRegion mr;
    uint8_t *regs;
    unsigned kept;
    int nr;
} StubBar;

struct RecordedStub {
    PCIDevice parent_obj;

    char *config;
    char *bars;
    StubBar bar[PCI_NUM_REGIONS];
};

static uint64_t stub_read(void *opaque, hwaddr addr, unsigned size)
{
    StubBar *b = opaque;
    uint64_t v = addr + size <= b->kept ? ldn_le_p(b->regs + addr, size) : 0;

    trace_pci_recorded_stub_read(PCI_SLOT(b->s->parent_obj.devfn), PCI_FUNC(b->s->parent_obj.devfn), b->nr, addr,
                                 size, v);
    if (pci_recorded_stub_note) {
        pci_recorded_stub_note(&b->s->parent_obj, b->nr, addr, size, false, v);
    }
    return v;
}

static void stub_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    StubBar *b = opaque;

    trace_pci_recorded_stub_write(PCI_SLOT(b->s->parent_obj.devfn), PCI_FUNC(b->s->parent_obj.devfn), b->nr, addr,
                                  size, val);
    if (pci_recorded_stub_note) {
        pci_recorded_stub_note(&b->s->parent_obj, b->nr, addr, size, true, val);
    }
    if (addr + size <= b->kept) {
        stn_le_p(b->regs + addr, size, val);
    }
}

static const MemoryRegionOps stub_ops = {
    .read = stub_read,
    .write = stub_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8, .unaligned = true },
    .impl = { .min_access_size = 1, .max_access_size = 8, .unaligned = true },
};

static bool stub_bar(RecordedStub *s, const char *spec, Error **errp)
{
    PCIDevice *d = PCI_DEVICE(s);
    g_auto(GStrv) f = g_strsplit(spec, ":", 3);
    uint8_t type;
    unsigned nr;
    uint64_t size;
    StubBar *b;

    if (g_strv_length(f) != 3 || qemu_strtoui(f[0], NULL, 0, &nr) || nr > 5 ||
        qemu_strtou64(f[1], NULL, 0, &size) || !is_power_of_2(size)) {
        error_setg(errp, "bars: '%s' is not NUMBER:SIZE:io|m32|m64[p]", spec);
        return false;
    }
    if (!strcmp(f[2], "io")) {
        type = PCI_BASE_ADDRESS_SPACE_IO;
    } else if (g_str_has_prefix(f[2], "m64") || g_str_has_prefix(f[2], "m32")) {
        type = PCI_BASE_ADDRESS_SPACE_MEMORY;
        type |= f[2][1] == '6' ? PCI_BASE_ADDRESS_MEM_TYPE_64 : 0;
        type |= f[2][3] == 'p' ? PCI_BASE_ADDRESS_MEM_PREFETCH : 0;
    } else {
        error_setg(errp, "bars: '%s' is not NUMBER:SIZE:io|m32|m64[p]", spec);
        return false;
    }
    b = &s->bar[nr];
    b->s = s;
    b->nr = nr;
    b->kept = MIN(size, STUB_KEPT);
    b->regs = g_malloc0(b->kept);
    memory_region_init_io(&b->mr, OBJECT(s), &stub_ops, b, "pci-recorded-stub", size);
    pci_register_bar(d, nr, type, &b->mr);
    return true;
}

static void stub_realize(PCIDevice *d, Error **errp)
{
    RecordedStub *s = PCI_RECORDED_STUB(d);
    g_autofree char *buf = NULL;
    g_autoptr(GError) err = NULL;
    gsize len;
    unsigned pos, n = 48;
    uint8_t *c;

    if (!s->config || !g_file_get_contents(s->config, &buf, &len, &err)) {
        error_setg(errp, "config: %s", err ? err->message : "not set");
        return;
    }
    c = (uint8_t *)buf;
    if (len < PCI_CONFIG_SPACE_SIZE || (c[PCI_HEADER_TYPE] & 0x7f) != PCI_HEADER_TYPE_NORMAL) {
        error_setg(errp, "config: %s is no config space of an ordinary function", s->config);
        return;
    }
    memcpy(d->config, c, 4);
    memcpy(d->config + PCI_REVISION_ID, c + PCI_REVISION_ID, 4);
    memcpy(d->config + PCI_SUBSYSTEM_VENDOR_ID, c + PCI_SUBSYSTEM_VENDOR_ID, 4);
    d->config[PCI_INTERRUPT_PIN] = c[PCI_INTERRUPT_PIN];
    memcpy(d->config + PCI_CONFIG_HEADER_SIZE, c + PCI_CONFIG_HEADER_SIZE,
           PCI_CONFIG_SPACE_SIZE - PCI_CONFIG_HEADER_SIZE);
    if (c[PCI_STATUS] & PCI_STATUS_CAP_LIST) {
        d->config[PCI_STATUS] |= PCI_STATUS_CAP_LIST;
        d->config[PCI_CAPABILITY_LIST] = c[PCI_CAPABILITY_LIST];
        for (pos = c[PCI_CAPABILITY_LIST] & ~3; n-- && pos >= PCI_CONFIG_HEADER_SIZE && pos < 0xf0;
             pos = c[pos + 1] & ~3) {
            if (c[pos] == PCI_CAP_ID_PM) {
                /* starts in D0, whatever it was in when it was recorded */
                d->config[pos + PCI_PM_CTRL] &= ~PCI_PM_CTRL_STATE_MASK;
                d->wmask[pos + PCI_PM_CTRL] = PCI_PM_CTRL_STATE_MASK;
            } else if (c[pos] == PCI_CAP_ID_MSI) {
                bool wide = c[pos + PCI_MSI_FLAGS] & PCI_MSI_FLAGS_64BIT;

                /* off at power-on; what a driver programs is kept */
                d->config[pos + PCI_MSI_FLAGS] &= ~PCI_MSI_FLAGS_ENABLE;
                memset(d->config + pos + PCI_MSI_ADDRESS_LO, 0, wide ? 10 : 6);
                d->wmask[pos + PCI_MSI_FLAGS] = PCI_MSI_FLAGS_ENABLE | PCI_MSI_FLAGS_QSIZE;
                memset(d->wmask + pos + PCI_MSI_ADDRESS_LO, 0xff, wide ? 10 : 6);
            }
        }
    }
    if (s->bars) {
        g_auto(GStrv) l = g_strsplit(s->bars, "+", -1);

        for (unsigned i = 0; l[i]; i++) {
            if (*l[i] && !stub_bar(s, l[i], errp)) {
                return;
            }
        }
    }
}

static void stub_exit(PCIDevice *d)
{
    RecordedStub *s = PCI_RECORDED_STUB(d);

    for (unsigned i = 0; i < PCI_NUM_REGIONS; i++) {
        g_free(s->bar[i].regs);
    }
}

static void stub_reset(DeviceState *dev)
{
    RecordedStub *s = PCI_RECORDED_STUB(dev);

    for (unsigned i = 0; i < PCI_NUM_REGIONS; i++) {
        if (s->bar[i].regs) {
            memset(s->bar[i].regs, 0, s->bar[i].kept);
        }
    }
}

static const Property stub_properties[] = {
    DEFINE_PROP_STRING("config", RecordedStub, config),
    DEFINE_PROP_STRING("bars", RecordedStub, bars),
};

static const VMStateDescription stub_vmstate = {
    .name = TYPE_PCI_RECORDED_STUB,
    .unmigratable = 1,
};

static void stub_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = stub_realize;
    k->exit = stub_exit;
    k->vendor_id = PCI_VENDOR_ID_INTEL;
    k->class_id = PCI_CLASS_OTHERS;
    device_class_set_legacy_reset(dc, stub_reset);
    device_class_set_props(dc, stub_properties);
    dc->vmsd = &stub_vmstate;
    dc->desc = "A PCI function that shows a recorded config space and does nothing";
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo stub_info = {
    .name = TYPE_PCI_RECORDED_STUB,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(RecordedStub),
    .class_init = stub_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { }
    },
};

static void stub_register(void)
{
    type_register_static(&stub_info);
}

type_init(stub_register)
