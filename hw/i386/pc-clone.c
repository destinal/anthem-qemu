/*
 * pc-clone: present the machine a hardware profile was recorded from
 *
 *   -device pc-clone,bundle=DIR[,trace=FILE]
 *
 * DIR/clone.json, made from a profile by clone-prepare, says what is different from an ordinary q35:
 *
 *   tables     the machine's own ACPI tables, presented in place of the generated ones
 *   memory     firmware memory the tables name by address: RAM at that address, reserved in the memory map
 *   reserved   other ranges the memory map reserves
 *   pm         where the tables expect the ACPI registers, and the commands that switch ACPI on and off
 *   irq        the interrupt input of each PCI slot and pin, as the tables' _PRT has it
 *   registers  blocks of chipset registers nothing models: they keep what is written, read as given or as zero
 *   config     config space of the host bridge and the LPC bridge
 *   ec         the ports of an embedded controller, which answers and has zeros to say
 *   superio    the configuration ports of a Super I/O chip, and its ID
 *
 * Every access of the guest to an address nothing answers, and to the register blocks above, is noted in FILE: one
 * line the first time, one with the count when QEMU ends. That is the list of what is still to be modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qemu/notify.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "qobject/qdict.h"
#include "qobject/qjson.h"
#include "qobject/qlist.h"
#include "qobject/qnum.h"
#include "qobject/qstring.h"
#include "hw/acpi/ich9.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/loader.h"
#include "hw/display/vga.h"
#include "hw/i386/pc-clone.h"
#include "hw/i386/pc.h"
#include "hw/nvram/fw_cfg.h"
#include "hw/misc/pci_recorded_stub.h"
#include "hw/pci/pci_bus.h"
#include "hw/pci/pci_identity.h"
#include "hw/southbridge/ich9.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/system.h"
#include "e820_memory_layout.h"

#define GPE_HALF_MAX 32

typedef struct Access {
    uint64_t count, first, last;
    const char *where;
    char space;
    bool write;
    uint8_t size;
    uint64_t addr;
} Access;

typedef struct RegBlock {
    PCCloneState *s;
    MemoryRegion mr;
    char *name;
    uint64_t base;
    uint8_t fill;
    char space;
    GHashTable *bytes;          /* offset -> value + 1 */
    GHashTable *reset_bytes;
} RegBlock;

typedef struct Table {
    char sig[5];
    gsize len;
    uint8_t *data;
} Table;

struct PCCloneState {
    DeviceState parent_obj;

    char *bundle;
    char *trace;

    FILE *trace_file;
    GHashTable *accesses;
    MemoryRegion bg_mem, bg_io;
    GPtrArray *blocks;
    GPtrArray *tables;

    ICH9LPCState *lpc;
    MemoryRegion pm_evt, pm_tmr, pm_tco, pm_cnt, pm_gpe;
    unsigned gpe_half;
    uint8_t gpe_sts[GPE_HALF_MAX], gpe_en[GPE_HALF_MAX];

    struct {
        MemoryRegion data, cmd;
        uint8_t ram[256], status, out, last, addr;
        bool got_addr;
    } ec;
    struct {
        MemoryRegion io;
        uint8_t index, unlock, ldn;
        uint8_t regs[16][256];      /* 0x00 to 0x2f are the same in all */
        uint16_t id;
    } sio;
    Notifier exit;
};

PCCloneState *pc_clone_find(void)
{
    return (PCCloneState *)object_resolve_path_type("", TYPE_PC_CLONE, NULL);
}

/* ---- the list of accesses ---- */

static guint access_hash(gconstpointer v)
{
    const Access *a = v;
    return g_int64_hash(&a->addr) ^ (a->space << 8) ^ (a->write << 4) ^ a->size;
}

static gboolean access_equal(gconstpointer x, gconstpointer y)
{
    const Access *a = x, *b = y;
    return a->addr == b->addr && a->space == b->space && a->write == b->write && a->size == b->size;
}

static const char *space_name(char space)
{
    return space == 'm' ? "mem" : space == 'p' ? "pci" : "io";
}

static void note(PCCloneState *s, char space, const char *where, uint64_t addr, unsigned size, bool write,
                 uint64_t val)
{
    Access key = { .space = space, .write = write, .size = size, .addr = addr }, *a;

    if (!s->trace_file) {
        return;
    }
    a = g_hash_table_lookup(s->accesses, &key);
    if (a) {
        a->count++;
        a->last = val;
        return;
    }
    a = g_memdup2(&key, sizeof(key));
    a->count = 1;
    a->first = a->last = val;
    a->where = where;
    g_hash_table_add(s->accesses, a);
    fprintf(s->trace_file, "first %" PRId64 " %s %s 0x%" PRIx64 " %u 0x%" PRIx64 " %s\n",
            qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL), space_name(space), write ? "write" : "read",
            addr, size, val, where);
    fflush(s->trace_file);
}

static void clone_exit(Notifier *n, void *opaque)
{
    PCCloneState *s = container_of(n, PCCloneState, exit);
    GHashTableIter it;
    gpointer k;

    if (!s->trace_file) {
        return;
    }
    g_hash_table_iter_init(&it, s->accesses);
    while (g_hash_table_iter_next(&it, &k, NULL)) {
        Access *a = k;
        fprintf(s->trace_file, "total %" PRIu64 " %s %s 0x%" PRIx64 " %u 0x%" PRIx64 " 0x%" PRIx64 " %s\n",
                a->count, space_name(a->space), a->write ? "write" : "read", a->addr, a->size,
                a->first, a->last, a->where);
    }
    fclose(s->trace_file);
    s->trace_file = NULL;
}

/* nothing is there: reads are all ones, as from a real bus, and writes are lost */
static uint64_t nowhere(unsigned size)
{
    return size >= 8 ? UINT64_MAX : (1ULL << (size * 8)) - 1;
}

static uint64_t bg_mem_read(void *opaque, hwaddr addr, unsigned size)
{
    PCCloneState *s = opaque;
    note(s, 'm', "nothing", s->bg_mem.addr + addr, size, false, nowhere(size));
    return nowhere(size);
}

static void bg_mem_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PCCloneState *s = opaque;
    note(s, 'm', "nothing", s->bg_mem.addr + addr, size, true, val);
}

static uint64_t bg_io_read(void *opaque, hwaddr addr, unsigned size)
{
    note(opaque, 'i', "nothing", addr, size, false, nowhere(size));
    return nowhere(size);
}

static void bg_io_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    note(opaque, 'i', "nothing", addr, size, true, val);
}

static const MemoryRegionOps bg_mem_ops = {
    .read = bg_mem_read,
    .write = bg_mem_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8, .unaligned = true },
    .impl = { .min_access_size = 1, .max_access_size = 8, .unaligned = true },
};

static const MemoryRegionOps bg_io_ops = {
    .read = bg_io_read,
    .write = bg_io_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4, .unaligned = true },
    .impl = { .min_access_size = 1, .max_access_size = 4, .unaligned = true },
};

/* ---- register blocks ---- */

static uint64_t block_read(void *opaque, hwaddr addr, unsigned size)
{
    RegBlock *b = opaque;
    uint64_t v = 0;

    for (unsigned i = 0; i < size; i++) {
        guint x = GPOINTER_TO_UINT(g_hash_table_lookup(b->bytes, GUINT_TO_POINTER((guint)(addr + i))));
        v |= (uint64_t)(x ? x - 1 : b->fill) << (8 * i);
    }
    note(b->s, b->space, b->name, b->base + addr, size, false, v);
    return v;
}

static void block_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RegBlock *b = opaque;

    note(b->s, b->space, b->name, b->base + addr, size, true, val);
    for (unsigned i = 0; i < size; i++) {
        g_hash_table_insert(b->bytes, GUINT_TO_POINTER((guint)(addr + i)),
                            GUINT_TO_POINTER((guint)((val >> (8 * i)) & 0xff) + 1));
    }
}

static const MemoryRegionOps block_ops = {
    .read = block_read,
    .write = block_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8, .unaligned = true },
    .impl = { .min_access_size = 1, .max_access_size = 8, .unaligned = true },
};

static void copy_byte(gpointer k, gpointer v, gpointer to)
{
    g_hash_table_insert(to, k, v);
}

static void sio_reset(PCCloneState *s);

static void clone_reset(void *opaque)
{
    PCCloneState *s = opaque;

    for (unsigned i = 0; i < s->blocks->len; i++) {
        RegBlock *b = g_ptr_array_index(s->blocks, i);
        g_hash_table_remove_all(b->bytes);
        g_hash_table_foreach(b->reset_bytes, copy_byte, b->bytes);
    }
    memset(s->gpe_sts, 0, sizeof(s->gpe_sts));
    memset(s->gpe_en, 0, sizeof(s->gpe_en));
    memset(s->ec.ram, 0, sizeof(s->ec.ram));
    s->ec.status = s->ec.last = 0;
    sio_reset(s);
}

/* ---- ACPI registers where the tables say ---- */

static uint64_t cnt_read(void *opaque, hwaddr addr, unsigned size)
{
    PCCloneState *s = opaque;
    return (s->lpc->pm.acpi_regs.pm1.cnt.cnt >> (8 * addr)) & nowhere(size);
}

/* A PCH wants 5, 6 and 7 for S3, S4 and S5 (the tables' _S3 to _S5); QEMU's registers 1, 2 and 0. */
static void cnt_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PCCloneState *s = opaque;
    ICH9LPCPMRegs *pm = &s->lpc->pm;
    uint64_t v = addr ? (pm->acpi_regs.pm1.cnt.cnt & 0xff) | (val << 8) :
                 size == 1 ? (pm->acpi_regs.pm1.cnt.cnt & 0xff00) | val : val;

    if (v & ACPI_BITMASK_SLEEP_ENABLE) {
        unsigned typ = (v >> 10) & 7;

        typ = typ == 5 ? 1 : typ == 6 ? pm->s4_val : typ == 7 ? 0 : 3;
        v = (v & ~(7ULL << 10)) | typ << 10;
    }
    memory_region_dispatch_write(&pm->acpi_regs.pm1.cnt.io, 0, v, MO_16 | MO_LE, MEMTXATTRS_UNSPECIFIED);
}

static const MemoryRegionOps cnt_ops = {
    .read = cnt_read,
    .write = cnt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 2 },
    .impl = { .min_access_size = 1, .max_access_size = 2 },
};

/* General purpose events: status and enable bits work; nothing raises one yet. */
static uint64_t gpe_read(void *opaque, hwaddr addr, unsigned size)
{
    PCCloneState *s = opaque;
    return addr < s->gpe_half ? s->gpe_sts[addr] : s->gpe_en[addr - s->gpe_half];
}

static void gpe_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PCCloneState *s = opaque;

    if (addr < s->gpe_half) {
        s->gpe_sts[addr] &= ~val;
    } else {
        s->gpe_en[addr - s->gpe_half] = val;
    }
}

static const MemoryRegionOps gpe_ops = {
    .read = gpe_read,
    .write = gpe_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static void smi_command(void *opaque, uint8_t val)
{
    /* the firmware's SMI handler is not here: whatever was asked of it does not happen */
    note(opaque, 'i', "SMI", 0xb2, 1, true, val);
}

static void clone_pm(PCCloneState *s, QDict *pm)
{
    ICH9LPCPMRegs *r = &s->lpc->pm;
    MemoryRegion *io = get_system_io();
    uint32_t base = qdict_get_int(pm, "base");
    Object *o = OBJECT(s);

    memory_region_init_alias(&s->pm_evt, o, "clone-pm1-evt", &r->acpi_regs.pm1.evt.io, 0, 4);
    memory_region_init_io(&s->pm_cnt, o, &cnt_ops, s, "clone-pm1-cnt", 2);
    memory_region_init_alias(&s->pm_tmr, o, "clone-pm-tmr", &r->acpi_regs.tmr.io, 0, 4);
    memory_region_add_subregion_overlap(io, base, &s->pm_evt, 2);
    memory_region_add_subregion_overlap(io, base + 4, &s->pm_cnt, 2);
    memory_region_add_subregion_overlap(io, base + 8, &s->pm_tmr, 2);

    s->gpe_half = MIN(qdict_get_int(pm, "gpe0_len") / 2, GPE_HALF_MAX);
    memory_region_init_io(&s->pm_gpe, o, &gpe_ops, s, "clone-gpe0", s->gpe_half * 2);
    memory_region_add_subregion_overlap(io, qdict_get_int(pm, "gpe0"), &s->pm_gpe, 2);

    if (r->enable_tco && qdict_haskey(pm, "tco")) {
        memory_region_init_alias(&s->pm_tco, o, "clone-tco", &r->tco_regs.io, 0, 32);
        memory_region_add_subregion_overlap(io, qdict_get_int(pm, "tco"), &s->pm_tco, 2);
    }
    s->lpc->acpi_enable_cmd = qdict_get_int(pm, "acpi_enable");
    s->lpc->acpi_disable_cmd = qdict_get_int(pm, "acpi_disable");
    s->lpc->smi_hook = smi_command;
    s->lpc->smi_hook_opaque = s;
}

/* ---- embedded controller: the ACPI protocol (ACPI 6.5, chapter 12) over 256 bytes that nobody else changes ---- */

#define EC_OBF 0x01
#define EC_CMD 0x08

static uint64_t ec_read(void *opaque, hwaddr addr, unsigned size)
{
    PCCloneState *s = opaque;

    s->ec.status &= ~EC_OBF;
    return s->ec.out;
}

static void ec_out(PCCloneState *s, uint8_t v)
{
    s->ec.out = v;
    s->ec.status |= EC_OBF;
}

static void ec_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PCCloneState *s = opaque;

    s->ec.status &= ~EC_CMD;
    if (s->ec.last == 0x80) {                           /* read: the address */
        ec_out(s, s->ec.ram[val]);
        note(s, 'i', "EC RAM", 0x6200 + val, 1, false, s->ec.ram[val]);
        s->ec.last = 0;
    } else if (s->ec.last == 0x81 && !s->ec.got_addr) { /* write: the address, then the value */
        s->ec.addr = val;
        s->ec.got_addr = true;
    } else if (s->ec.last == 0x81) {
        s->ec.ram[s->ec.addr] = val;
        note(s, 'i', "EC RAM", 0x6200 + s->ec.addr, 1, true, val);
        s->ec.last = 0;
    } else {
        note(s, 'i', "EC data", 0x62, 1, true, val);
    }
}

static uint64_t ec_cmd_read(void *opaque, hwaddr addr, unsigned size)
{
    PCCloneState *s = opaque;
    return s->ec.status;
}

static void ec_cmd_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PCCloneState *s = opaque;

    s->ec.status |= EC_CMD;
    s->ec.last = val;
    s->ec.got_addr = false;
    switch (val) {
    case 0x80:
    case 0x81:
        break;
    case 0x82:                                          /* burst on: acknowledged; off: nothing to say */
        ec_out(s, 0x90);
        break;
    case 0x83:
        break;
    case 0x84:                                          /* query: no event */
        ec_out(s, 0);
        break;
    default:
        note(s, 'i', "EC command", 0x66, 1, true, val);
    }
}

static const MemoryRegionOps ec_data_ops = {
    .read = ec_read,
    .write = ec_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static const MemoryRegionOps ec_cmd_ops = {
    .read = ec_cmd_read,
    .write = ec_cmd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

/* ---- Super I/O: the configuration registers of a Nuvoton chip, which are opened by writing 0x87 twice ---- */

static uint8_t *sio_reg(PCCloneState *s)
{
    return &s->sio.regs[s->sio.index < 0x30 ? 0 : s->sio.ldn & 15][s->sio.index];
}

static uint64_t sio_read(void *opaque, hwaddr addr, unsigned size)
{
    PCCloneState *s = opaque;
    uint8_t v;

    if (s->sio.unlock < 2) {
        return 0xff;
    }
    if (!addr) {
        return s->sio.index;
    }
    v = *sio_reg(s);
    note(s, 'i', "Super I/O", (s->sio.index < 0x30 ? 0 : s->sio.ldn) << 8 | s->sio.index, 1, false, v);
    return v;
}

static void sio_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    PCCloneState *s = opaque;

    if (!addr) {
        if (val == 0xaa) {
            s->sio.unlock = 0;
        } else if (s->sio.unlock < 2) {
            s->sio.unlock = val == 0x87 ? s->sio.unlock + 1 : 0;
        } else {
            s->sio.index = val;
        }
    } else if (s->sio.unlock == 2) {
        if (s->sio.index == 7) {
            s->sio.ldn = val;
        } else if (s->sio.index != 0x20 && s->sio.index != 0x21) {
            note(s, 'i', "Super I/O", (s->sio.index < 0x30 ? 0 : s->sio.ldn) << 8 | s->sio.index, 1, true, val);
            *sio_reg(s) = val;
        }
    }
}

static const MemoryRegionOps sio_ops = {
    .read = sio_read,
    .write = sio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static void sio_reset(PCCloneState *s)
{
    memset(s->sio.regs, 0, sizeof(s->sio.regs));
    s->sio.unlock = s->sio.index = s->sio.ldn = 0;
    s->sio.regs[0][0x20] = s->sio.id >> 8;
    s->sio.regs[0][0x21] = s->sio.id;
    /* logical device 2, the serial port, is QEMU's COM1; the hardware monitor (11) is off */
    s->sio.regs[2][0x30] = 1;
    s->sio.regs[2][0x60] = 0x03;
    s->sio.regs[2][0x61] = 0xf8;
    s->sio.regs[2][0x70] = 4;
}

static void clone_board(PCCloneState *s, QDict *conf)
{
    MemoryRegion *io = get_system_io();

    if (qdict_haskey(conf, "ec")) {
        QDict *d = qdict_get_qdict(conf, "ec");

        memory_region_init_io(&s->ec.data, OBJECT(s), &ec_data_ops, s, "clone-ec-data", 1);
        memory_region_init_io(&s->ec.cmd, OBJECT(s), &ec_cmd_ops, s, "clone-ec-cmd", 1);
        memory_region_add_subregion_overlap(io, qdict_get_int(d, "data"), &s->ec.data, 2);
        memory_region_add_subregion_overlap(io, qdict_get_int(d, "command"), &s->ec.cmd, 2);
    }
    if (qdict_haskey(conf, "superio")) {
        QDict *d = qdict_get_qdict(conf, "superio");

        s->sio.id = qdict_get_int(d, "id");
        sio_reset(s);
        memory_region_init_io(&s->sio.io, OBJECT(s), &sio_ops, s, "clone-superio", 2);
        memory_region_add_subregion_overlap(io, qdict_get_int(d, "port"), &s->sio.io, 2);
    }
}

static void stub_note(PCIDevice *d, int bar, uint64_t addr, unsigned size, bool write, uint64_t val)
{
    static const char *names[256];
    PCCloneState *s = pc_clone_find();
    unsigned bus = pci_dev_bus_num(d), id = (bus * 37 + d->devfn) & 255;

    if (!s) {
        return;
    }
    if (!names[id]) {
        names[id] = g_strdup_printf("PCI-%02x:%02x.%x-BAR%d", bus, PCI_SLOT(d->devfn), PCI_FUNC(d->devfn), bar);
    }
    /* told apart by the function, not by where the BAR is now */
    note(s, 'p', names[id], (uint64_t)bus << 40 | (uint64_t)d->devfn << 32 | addr, size, write, val);
}

/* ---- the bundle ---- */

static uint8_t *bundle_file(PCCloneState *s, const char *name, gsize *len, Error **errp)
{
    g_autofree char *path = g_build_filename(s->bundle, name, NULL);
    g_autoptr(GError) err = NULL;
    char *buf;

    if (!g_file_get_contents(path, &buf, len, &err)) {
        error_setg(errp, "pc-clone: %s", err->message);
        return NULL;
    }
    return (uint8_t *)buf;
}

static bool clone_tables(PCCloneState *s, QList *l, Error **errp)
{
    const QListEntry *e;

    QLIST_FOREACH_ENTRY(l, e) {
        const char *name = qstring_get_str(qobject_to(QString, qlist_entry_obj(e)));
        Table *t = g_new0(Table, 1);

        t->data = bundle_file(s, name, &t->len, errp);
        if (!t->data) {
            return false;
        }
        if (t->len < 36 || ldl_le_p(t->data + 4) != t->len) {
            error_setg(errp, "pc-clone: %s is no whole ACPI table", name);
            return false;
        }
        memcpy(t->sig, t->data, 4);
        g_ptr_array_add(s->tables, t);
    }
    return true;
}

static bool clone_memory(PCCloneState *s, QList *l, Error **errp)
{
    PCMachineState *pcms = PC_MACHINE(qdev_get_machine());
    const QListEntry *e;

    QLIST_FOREACH_ENTRY(l, e) {
        QDict *d = qobject_to(QDict, qlist_entry_obj(e));
        uint64_t base = qdict_get_int(d, "base"), size = qdict_get_int(d, "size");
        const QListEntry *p;
        MemoryRegion *mr;

        if (base < X86_MACHINE(pcms)->below_4g_mem_size) {
            error_setg(errp, "pc-clone: the firmware memory at 0x%" PRIx64 " is inside the guest's RAM:"
                       " -machine max-ram-below-4g=0x%" PRIx64, base, base);
            return false;
        }
        mr = g_new0(MemoryRegion, 1);
        if (!memory_region_init_ram(mr, OBJECT(s), "clone-firmware-memory[*]", size, errp)) {
            return false;
        }
        memory_region_add_subregion_overlap(get_system_memory(), base, mr, 1);
        e820_add_entry(base, size, E820_RESERVED);

        /* what the firmware left there, loaded again at every reset: [address, "file"] */
        QLIST_FOREACH_ENTRY(qdict_get_qlist(d, "load"), p) {
            QList *r = qobject_to(QList, qlist_entry_obj(p));
            const QListEntry *x = qlist_first(r);
            uint64_t at = qnum_get_uint(qobject_to(QNum, qlist_entry_obj(x)));
            g_autofree uint8_t *data = NULL;
            gsize len;

            data = bundle_file(s, qstring_get_str(qobject_to(QString, qlist_entry_obj(qlist_next(x)))), &len, errp);
            if (!data) {
                return false;
            }
            if (at < base || at + len > base + size) {
                error_setg(errp, "pc-clone: 0x%" PRIx64 " is outside the firmware memory", at);
                return false;
            }
            rom_add_blob_fixed_as("clone-firmware-memory", data, len, at, &address_space_memory);
        }
    }
    return true;
}

static void clone_registers(PCCloneState *s, QList *l)
{
    const QListEntry *e, *i;

    QLIST_FOREACH_ENTRY(l, e) {
        QDict *d = qobject_to(QDict, qlist_entry_obj(e));
        RegBlock *b = g_new0(RegBlock, 1);
        bool io = qdict_get_try_bool(d, "io", false);

        b->s = s;
        b->name = g_strdup(qdict_get_str(d, "name"));
        b->base = qdict_get_int(d, "base");
        b->fill = qdict_get_try_int(d, "fill", 0);
        b->space = io ? 'i' : 'm';
        b->bytes = g_hash_table_new(NULL, NULL);
        b->reset_bytes = g_hash_table_new(NULL, NULL);
        if (qdict_haskey(d, "init")) {
            /* [offset, size, value] */
            QLIST_FOREACH_ENTRY(qdict_get_qlist(d, "init"), i) {
                QList *r = qobject_to(QList, qlist_entry_obj(i));
                const QListEntry *x = qlist_first(r);
                uint64_t off = qnum_get_uint(qobject_to(QNum, qlist_entry_obj(x)));
                unsigned n = qnum_get_int(qobject_to(QNum, qlist_entry_obj(x = qlist_next(x))));
                uint64_t v = qnum_get_uint(qobject_to(QNum, qlist_entry_obj(qlist_next(x))));

                for (unsigned k = 0; k < n; k++) {
                    g_hash_table_insert(b->reset_bytes, GUINT_TO_POINTER((guint)(off + k)),
                                        GUINT_TO_POINTER((guint)((v >> (8 * k)) & 0xff) + 1));
                }
            }
        }
        memory_region_init_io(&b->mr, OBJECT(s), &block_ops, b, b->name, qdict_get_int(d, "size"));
        memory_region_add_subregion_overlap(io ? get_system_io() : get_system_memory(), b->base, &b->mr, -50);
        g_ptr_array_add(s->blocks, b);
    }
}

static bool clone_config(PCCloneState *s, QList *l, Error **errp)
{
    PCIBus *bus = PC_MACHINE(qdev_get_machine())->pcibus;
    const QListEntry *e, *p;

    QLIST_FOREACH_ENTRY(l, e) {
        QDict *d = qobject_to(QDict, qlist_entry_obj(e));
        unsigned devfn = PCI_DEVFN(qdict_get_int(d, "slot"), qdict_get_int(d, "function"));
        bool late = qdict_get_try_bool(d, "late", false);
        g_autofree char *path = g_build_filename(s->bundle, qdict_get_str(d, "identity"), NULL);
        PCIDevice *dev = pci_find_device(bus, 0, devfn);

        if (!dev) {
            error_setg(errp, "pc-clone: no device at 00:%02x.%x", PCI_SLOT(devfn), PCI_FUNC(devfn));
            return false;
        }
        if (!pci_identity_apply(dev, path, late, errp)) {
            return false;
        }
        /* [offset, "hex bytes"] */
        QLIST_FOREACH_ENTRY(qdict_get_qlist(d, "patch"), p) {
            QList *r = qobject_to(QList, qlist_entry_obj(p));
            const QListEntry *x = qlist_first(r);
            unsigned off = qnum_get_uint(qobject_to(QNum, qlist_entry_obj(x)));
            const char *hex = qstring_get_str(qobject_to(QString, qlist_entry_obj(qlist_next(x))));
            unsigned n = strlen(hex) / 2;
            g_autofree uint8_t *bytes = g_malloc(n);

            for (unsigned i = 0; i < n; i++) {
                bytes[i] = g_ascii_xdigit_value(hex[2 * i]) << 4 | g_ascii_xdigit_value(hex[2 * i + 1]);
            }
            if (off + n > PCI_CONFIG_SPACE_SIZE) {
                error_setg(errp, "pc-clone: a patch beyond config space");
                return false;
            }
            pci_identity_patch(dev, off, bytes, n, late);
        }
    }
    return true;
}

static bool clone_irqs(PCCloneState *s, QList *l, Error **errp)
{
    const QListEntry *e;

    /* [slot, pin (0-3), I/O APIC input] */
    QLIST_FOREACH_ENTRY(l, e) {
        QList *r = qobject_to(QList, qlist_entry_obj(e));
        const QListEntry *x = qlist_first(r);
        unsigned slot = qnum_get_int(qobject_to(QNum, qlist_entry_obj(x)));
        unsigned pin = qnum_get_int(qobject_to(QNum, qlist_entry_obj(x = qlist_next(x))));
        unsigned gsi = qnum_get_int(qobject_to(QNum, qlist_entry_obj(qlist_next(x))));

        if (slot >= PCI_SLOT_MAX || pin >= PCI_NUM_PINS || gsi < 16 || gsi > 23) {
            error_setg(errp, "pc-clone: slot %u pin %u on input %u: only 16 to 23 take PCI interrupts here",
                       slot, pin, gsi);
            return false;
        }
        s->lpc->irr_fixed[slot][pin] = gsi - 16 + 1;
    }
    ich9_lpc_update_irr(s->lpc);
    return true;
}

bool pc_clone_build_acpi(PCCloneState *s, GArray *offsets, GArray *blob, BIOSLinker *linker)
{
    unsigned facs = 0, dsdt = 0;
    bool have_facs = false;

    if (!s->tables->len) {
        return false;
    }
    /* what the FADT points to, then the FADT, then the rest in the profile's order */
    for (unsigned pass = 0; pass < 3; pass++) {
        for (unsigned i = 0; i < s->tables->len; i++) {
            Table *t = g_ptr_array_index(s->tables, i);
            bool first = !strcmp(t->sig, "FACS") || !strcmp(t->sig, "DSDT"), fadt = !strcmp(t->sig, "FACP");
            unsigned at;

            if (pass != (first ? 0 : fadt ? 1 : 2)) {
                continue;
            }
            acpi_data_push(blob, ROUND_UP(blob->len, 64) - blob->len);
            at = blob->len;
            g_array_append_vals(blob, t->data, t->len);
            if (!strcmp(t->sig, "FACS")) {
                facs = at;
                have_facs = true;
            } else if (!strcmp(t->sig, "DSDT")) {
                dsdt = at;
            } else {
                g_array_append_val(offsets, at);
            }
            if (fadt) {
                memset(blob->data + at + 36, 0, 8);
                if (t->len >= 148) {
                    memset(blob->data + at + 132, 0, 16);
                    bios_linker_loader_add_pointer(linker, ACPI_BUILD_TABLE_FILE, at + 140, 8,
                                                   ACPI_BUILD_TABLE_FILE, dsdt);
                }
                bios_linker_loader_add_pointer(linker, ACPI_BUILD_TABLE_FILE, at + 40, 4,
                                               ACPI_BUILD_TABLE_FILE, dsdt);
                if (have_facs) {
                    bios_linker_loader_add_pointer(linker, ACPI_BUILD_TABLE_FILE, at + 36, 4,
                                                   ACPI_BUILD_TABLE_FILE, facs);
                }
                blob->data[at + 9] = 0;
                bios_linker_loader_add_checksum(linker, ACPI_BUILD_TABLE_FILE, at, t->len, at + 9);
            }
        }
    }
    return true;
}

static void clone_realize(DeviceState *dev, Error **errp)
{
    PCCloneState *s = PC_CLONE(dev);
    PCMachineState *pcms = (PCMachineState *)object_dynamic_cast(qdev_get_machine(), TYPE_PC_MACHINE);
    g_autofree uint8_t *text = NULL;
    g_autofree char *json = NULL;
    g_autoptr(QDict) conf = NULL;
    QObject *o;
    gsize len;
    uint64_t hole;

    s->lpc = (ICH9LPCState *)object_resolve_path_type("", TYPE_ICH9_LPC_DEVICE, NULL);
    if (!pcms || !s->lpc) {
        error_setg(errp, "pc-clone needs a q35 machine");
        return;
    }
    if (!s->bundle) {
        error_setg(errp, "pc-clone: bundle= is not set (the folder clone-prepare made)");
        return;
    }
    text = bundle_file(s, "clone.json", &len, errp);
    if (!text) {
        return;
    }
    json = g_strndup((char *)text, len);
    o = qobject_from_json(json, errp);
    if (!o) {
        return;
    }
    conf = qobject_to(QDict, o);
    if (!conf || qdict_get_try_int(conf, "version", 0) != 1) {
        error_setg(errp, "pc-clone: clone.json is not of version 1");
        return;
    }
    s->accesses = g_hash_table_new(access_hash, access_equal);
    s->blocks = g_ptr_array_new();
    s->tables = g_ptr_array_new();
    if (s->trace) {
        s->trace_file = fopen(s->trace, "w");
        if (!s->trace_file) {
            error_setg_errno(errp, errno, "pc-clone: %s", s->trace);
            return;
        }
    }
    s->exit.notify = clone_exit;
    qemu_add_exit_notifier(&s->exit);

    /* behind everything else: what reaches these has no device */
    hole = X86_MACHINE(pcms)->below_4g_mem_size;
    memory_region_init_io(&s->bg_mem, OBJECT(s), &bg_mem_ops, s, "clone-nothing", 4 * GiB - hole);
    memory_region_add_subregion_overlap(get_system_memory(), hole, &s->bg_mem, -100);
    memory_region_init_io(&s->bg_io, OBJECT(s), &bg_io_ops, s, "clone-nothing-io", 0x10000);
    memory_region_add_subregion_overlap(get_system_io(), 0, &s->bg_io, -100);

    if (qdict_haskey(conf, "reserved")) {
        const QListEntry *e;

        /* [base, size]: ranges without RAM that the machine's memory map reserves */
        QLIST_FOREACH_ENTRY(qdict_get_qlist(conf, "reserved"), e) {
            QList *r = qobject_to(QList, qlist_entry_obj(e));
            const QListEntry *x = qlist_first(r);

            e820_add_entry(qnum_get_uint(qobject_to(QNum, qlist_entry_obj(x))),
                           qnum_get_uint(qobject_to(QNum, qlist_entry_obj(qlist_next(x)))), E820_RESERVED);
        }
    }
    if (!clone_tables(s, qdict_get_qlist(conf, "tables"), errp) ||
        !clone_memory(s, qdict_get_qlist(conf, "memory"), errp) ||
        !clone_config(s, qdict_get_qlist(conf, "config"), errp) ||
        !clone_irqs(s, qdict_get_qlist(conf, "irq"), errp)) {
        return;
    }
    clone_registers(s, qdict_get_qlist(conf, "registers"));
    clone_pm(s, qdict_get_qdict(conf, "pm"));
    clone_board(s, conf);
    pci_recorded_stub_note = stub_note;
    /*
     * The ACPI tables are read at the end of PCI enumeration, when the firmware's display driver has not looked for
     * QEMU's VGA yet. The first display mode after that says it has found it. Without a display the boot order says
     * so, which OVMF also looks at at its very start.
     */
    vga_mode_set_hook = pci_identity_firmware_done;
    fw_cfg_watch_file(X86_MACHINE(pcms)->fw_cfg, "bootorder", pci_identity_firmware_done);
    qemu_register_reset(clone_reset, s);
}

static const Property clone_properties[] = {
    DEFINE_PROP_STRING("bundle", PCCloneState, bundle),
    DEFINE_PROP_STRING("trace", PCCloneState, trace),
};

static void clone_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = clone_realize;
    dc->desc = "The machine a hardware profile was recorded from";
    dc->hotpluggable = false;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    device_class_set_props(dc, clone_properties);
}

static const TypeInfo clone_info = {
    .name = TYPE_PC_CLONE,
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(PCCloneState),
    .class_init = clone_class_init,
};

static void clone_register(void)
{
    type_register_static(&clone_info);
}

type_init(clone_register)
