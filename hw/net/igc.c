/*
 * QEMU Intel I225/I226 2.5 Gigabit Ethernet Controller (igc) Emulation
 *
 * Models the I226-V (8086:125c) by default; the "device-id" property
 * selects another member of the family, e.g. the I225-V (8086:15f3).
 *
 * Forked from QEMU's igb (82576) model, from which this file and
 * igc_core.c take most of their code:
 *
 * Copyright (c) 2020-2023 Red Hat, Inc.
 * Copyright (c) 2015 Ravello Systems LTD (http://ravellosystems.com)
 * Developed by Daynix Computing LTD (http://www.daynix.com)
 *
 * Authors:
 * Akihiko Odaki <akihiko.odaki@daynix.com>
 * Gal Hammmer <gal.hammer@sap.com>
 * Marcel Apfelbaum <marcel.apfelbaum@gmail.com>
 * Dmitry Fleytman <dmitry@daynix.com>
 * Leonid Bloch <leonid@daynix.com>
 * Yan Vugenfirer <yan@daynix.com>
 *
 * Based on work done by:
 * Nir Peleg, Tutis Systems Ltd. for Qumranet Inc.
 * Copyright (c) 2008 Qumranet
 * Based on work done by:
 * Copyright (c) 2007 Dan Aloni
 * Copyright (c) 2004 Antony T Curtis
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, see <http://www.gnu.org/licenses/>.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "net/eth.h"
#include "net/net.h"
#include "net/tap.h"
#include "qemu/module.h"
#include "qemu/range.h"
#include "system/system.h"
#include "hw/core/hw-error.h"
#include "hw/net/mii.h"
#include "hw/pci/pci.h"
#include "hw/pci/pcie.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"

#include "igb_common.h"
#include "igc_core.h"

#include "trace.h"
#include "qapi/error.h"
#include "qom/object.h"

#define TYPE_IGC "igc"
OBJECT_DECLARE_SIMPLE_TYPE(IGCState, IGC)

#define IGC_DEV_ID_I226_V   0x125c
#define IGC_DEV_ID_I225_V   0x15f3

struct IGCState {
    PCIDevice parent_obj;
    NICState *nic;
    NICConf conf;

    MemoryRegion mmio;
    MemoryRegion msix;

    IGCCore core;
    bool has_flr;
    uint16_t device_id;
    uint8_t revision;
};

/*
 * The I225/I226 expose a 1 MiB register BAR 0 and a 16 KiB MSI-X BAR 3,
 * and neither the flash BAR nor the I/O BAR of older parts.
 */
#define IGC_MMIO_IDX        0
#define IGC_MSIX_IDX        3

#define IGC_MMIO_SIZE       (1 * MiB)
#define IGC_MSIX_SIZE       (16 * KiB)

static void igc_write_config(PCIDevice *dev, uint32_t addr,
    uint32_t val, int len)
{
    IGCState *s = IGC(dev);

    pci_default_write_config(dev, addr, val, len);
    if (s->has_flr) {
        pcie_cap_flr_write_config(dev, addr, val, len);
    }

    if (range_covers_byte(addr, len, PCI_COMMAND) &&
        (dev->config[PCI_COMMAND] & PCI_COMMAND_MASTER)) {
        igc_start_recv(&s->core);
    }
}

static uint64_t
igc_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    IGCState *s = opaque;
    return igc_core_read(&s->core, addr, size);
}

static void
igc_mmio_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    IGCState *s = opaque;
    igc_core_write(&s->core, addr, val, size);
}

static const MemoryRegionOps mmio_ops = {
    .read = igc_mmio_read,
    .write = igc_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static bool
igc_nc_can_receive(NetClientState *nc)
{
    IGCState *s = qemu_get_nic_opaque(nc);
    return igc_can_receive(&s->core);
}

static ssize_t
igc_nc_receive_iov(NetClientState *nc, const struct iovec *iov, int iovcnt)
{
    IGCState *s = qemu_get_nic_opaque(nc);
    return igc_receive_iov(&s->core, iov, iovcnt);
}

static ssize_t
igc_nc_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    IGCState *s = qemu_get_nic_opaque(nc);
    return igc_receive(&s->core, buf, size);
}

static void
igc_set_link_status(NetClientState *nc)
{
    IGCState *s = qemu_get_nic_opaque(nc);
    igc_core_set_link_status(&s->core);
}

static NetClientInfo net_igc_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = igc_nc_can_receive,
    .receive = igc_nc_receive,
    .receive_iov = igc_nc_receive_iov,
    .link_status_changed = igc_set_link_status,
};

/*
 * The shadow RAM words the drivers read: the MAC address (0-2), the
 * compatibility word (3), subsystem and device IDs (0x0b-0x0d, filled in
 * by e1000x_core_prepare_eeprom), no alternate MAC address (0x37) and the
 * checksum word (0x3f) that makes words 0-0x3f sum to 0xbaba.
 */
static const uint16_t igc_eeprom_template[] = {
  /*        Address        |Compat.|   NVM image version   | ...   */
    0x0000, 0x0000, 0x0000, 0x0000, 0xffff, 0x2189, 0xffff, 0xffff,
  /*  PBA          |ICtrl1 | SSID  | SVID  | DevID |-------|ICtrl2 */
    0x1040, 0xffff, 0x0000, 0x0000, 0x8086, 0x0000, 0x0000, 0x0000,
    0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
    0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
    0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
    0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
  /*                                       |AltMacP|               */
    0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
  /*                                                       |CHKSUM */
    0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0x0000,
};

static void
igc_init_msix(IGCState *s)
{
    int i, res;

    res = msix_init(PCI_DEVICE(s), IGC_MSIX_VEC_NUM,
                    &s->msix,
                    IGC_MSIX_IDX, 0,
                    &s->msix,
                    IGC_MSIX_IDX, 0x2000,
                    0x70, NULL);

    if (res < 0) {
        trace_e1000e_msix_init_fail(res);
    } else {
        for (i = 0; i < IGC_MSIX_VEC_NUM; i++) {
            msix_vector_use(PCI_DEVICE(s), i);
        }
    }
}

static void
igc_cleanup_msix(IGCState *s)
{
    msix_unuse_all_vectors(PCI_DEVICE(s));
    msix_uninit(PCI_DEVICE(s), &s->msix, &s->msix);
}

static void
igc_init_net_peer(IGCState *s, PCIDevice *pci_dev, uint8_t *macaddr)
{
    DeviceState *dev = DEVICE(pci_dev);
    NetClientState *nc;
    int i;

    s->nic = qemu_new_nic(&net_igc_info, &s->conf,
        object_get_typename(OBJECT(s)), dev->id, &dev->mem_reentrancy_guard, s);

    s->core.max_queue_num = s->conf.peers.queues ? s->conf.peers.queues - 1 : 0;

    trace_e1000e_mac_set_permanent(MAC_ARG(macaddr));
    memcpy(s->core.permanent_mac, macaddr, sizeof(s->core.permanent_mac));

    qemu_format_nic_info_str(qemu_get_queue(s->nic), macaddr);

    /* Setup virtio headers */
    for (i = 0; i < s->conf.peers.queues; i++) {
        nc = qemu_get_subqueue(s->nic, i);
        if (!nc->peer || !qemu_has_vnet_hdr(nc->peer)) {
            trace_e1000e_cfg_support_virtio(false);
            return;
        }
    }

    trace_e1000e_cfg_support_virtio(true);
    s->core.has_vnet = true;

    for (i = 0; i < s->conf.peers.queues; i++) {
        nc = qemu_get_subqueue(s->nic, i);
        qemu_set_vnet_hdr_len(nc->peer, sizeof(struct virtio_net_hdr));
    }
}

static int
igc_add_pm_capability(PCIDevice *pdev, uint8_t offset, uint16_t pmc)
{
    Error *local_err = NULL;
    int ret = pci_pm_init(pdev, offset, &local_err);

    if (local_err) {
        error_report_err(local_err);
        return ret;
    }

    pci_set_word(pdev->config + offset + PCI_PM_PMC,
                 PCI_PM_CAP_VER_1_1 |
                 pmc);

    pci_set_word(pdev->wmask + offset + PCI_PM_CTRL,
                 PCI_PM_CTRL_STATE_MASK |
                 PCI_PM_CTRL_PME_ENABLE |
                 PCI_PM_CTRL_DATA_SEL_MASK);

    pci_set_word(pdev->w1cmask + offset + PCI_PM_CTRL,
                 PCI_PM_CTRL_PME_STATUS);

    return ret;
}

static void igc_pci_realize(PCIDevice *pci_dev, Error **errp)
{
    IGCState *s = IGC(pci_dev);
    uint8_t *macaddr;
    uint64_t dsn;
    int ret;

    trace_e1000e_cb_pci_realize();

    pci_dev->config_write = igc_write_config;

    pci_config_set_device_id(pci_dev->config, s->device_id);
    pci_config_set_revision(pci_dev->config, s->revision);
    pci_set_word(pci_dev->config + PCI_SUBSYSTEM_VENDOR_ID,
                 PCI_VENDOR_ID_INTEL);
    pci_set_word(pci_dev->config + PCI_SUBSYSTEM_ID, 0x0000);

    pci_dev->config[PCI_CACHE_LINE_SIZE] = 0x10;
    pci_dev->config[PCI_INTERRUPT_PIN] = 1;

    memory_region_init_io(&s->mmio, OBJECT(s), &mmio_ops, s,
                          "igc-mmio", IGC_MMIO_SIZE);
    pci_register_bar(pci_dev, IGC_MMIO_IDX,
                     PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio);

    memory_region_init(&s->msix, OBJECT(s), "igc-msix", IGC_MSIX_SIZE);
    pci_register_bar(pci_dev, IGC_MSIX_IDX,
                     PCI_BASE_ADDRESS_SPACE_MEMORY, &s->msix);

    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    macaddr = s->conf.macaddr.a;

    /* Add PCI capabilities in reverse order */
    assert(pcie_endpoint_cap_init(pci_dev, 0xa0) > 0);

    igc_init_msix(s);

    ret = msi_init(pci_dev, 0x50, 1, true, true, NULL);
    if (ret) {
        trace_e1000e_msi_init_fail(ret);
    }

    if (igc_add_pm_capability(pci_dev, 0x40, PCI_PM_CAP_DSI) < 0) {
        hw_error("Failed to initialize PM capability");
    }

    /* PCIe extended capabilities (in order) */
    if (s->has_flr) {
        pcie_cap_flr_init(pci_dev);
    }

    if (pcie_aer_init(pci_dev, 1, 0x100, 0x40, errp) < 0) {
        hw_error("Failed to initialize AER capability");
    }

    /* The serial number capability carries the MAC as an EUI-64. */
    dsn = ((uint64_t)macaddr[0] << 56) | ((uint64_t)macaddr[1] << 48) |
          ((uint64_t)macaddr[2] << 40) | (0xfffeULL << 24) |
          ((uint64_t)macaddr[3] << 16) | ((uint64_t)macaddr[4] << 8) |
          macaddr[5];
    pcie_dev_ser_num_init(pci_dev, 0x140, dsn);

    igc_init_net_peer(s, pci_dev, macaddr);

    s->core.owner = &s->parent_obj;
    s->core.owner_nic = s->nic;

    igc_core_pci_realize(&s->core,
                         igc_eeprom_template,
                         sizeof(igc_eeprom_template),
                         s->device_id,
                         macaddr);
}

static void igc_pci_uninit(PCIDevice *pci_dev)
{
    IGCState *s = IGC(pci_dev);

    trace_e1000e_cb_pci_uninit();

    igc_core_pci_uninit(&s->core);

    pcie_aer_exit(pci_dev);
    pcie_cap_exit(pci_dev);

    qemu_del_nic(s->nic);

    igc_cleanup_msix(s);
    msi_uninit(pci_dev);
}

static void igc_qdev_reset_hold(Object *obj, ResetType type)
{
    IGCState *s = IGC(obj);

    trace_e1000e_cb_qdev_reset_hold();

    igc_core_reset(&s->core);
}

static int igc_pre_save(void *opaque)
{
    IGCState *s = opaque;

    trace_e1000e_cb_pre_save();

    igc_core_pre_save(&s->core);

    return 0;
}

static int igc_post_load(void *opaque, int version_id)
{
    IGCState *s = opaque;

    trace_e1000e_cb_post_load();
    return igc_core_post_load(&s->core);
}

static const VMStateDescription igc_vmstate_tx_ctx = {
    .name = "igc-tx-ctx",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(vlan_macip_lens, struct e1000_adv_tx_context_desc),
        VMSTATE_UINT32(seqnum_seed, struct e1000_adv_tx_context_desc),
        VMSTATE_UINT32(type_tucmd_mlhl, struct e1000_adv_tx_context_desc),
        VMSTATE_UINT32(mss_l4len_idx, struct e1000_adv_tx_context_desc),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription igc_vmstate_tx = {
    .name = "igc-tx",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(ctx, struct igc_tx, 2, 0, igc_vmstate_tx_ctx,
                             struct e1000_adv_tx_context_desc),
        VMSTATE_UINT32(first_cmd_type_len, struct igc_tx),
        VMSTATE_UINT32(first_olinfo_status, struct igc_tx),
        VMSTATE_BOOL(first, struct igc_tx),
        VMSTATE_BOOL(skip_cp, struct igc_tx),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription igc_vmstate_intr_timer = {
    .name = "igc-intr-timer",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, IGCIntrDelayTimer),
        VMSTATE_BOOL(running, IGCIntrDelayTimer),
        VMSTATE_END_OF_LIST()
    }
};

#define VMSTATE_IGC_INTR_DELAY_TIMER_ARRAY(_f, _s, _num)            \
    VMSTATE_STRUCT_ARRAY(_f, _s, _num, 0,                           \
                         igc_vmstate_intr_timer, IGCIntrDelayTimer)

static const VMStateDescription igc_vmstate = {
    .name = "igc",
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_save = igc_pre_save,
    .post_load = igc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, IGCState),
        VMSTATE_MSIX(parent_obj, IGCState),

        VMSTATE_UINT8(core.rx_desc_len, IGCState),
        VMSTATE_UINT16_ARRAY(core.eeprom, IGCState, IGC_EEPROM_SIZE),
        VMSTATE_UINT16_ARRAY(core.phy, IGCState, MAX_PHY_REG_ADDRESS + 1),
        VMSTATE_UINT16_ARRAY(core.mmd_an, IGCState, IGC_MMD_AN_REGS),
        VMSTATE_UINT16(core.mmd_addr, IGCState),
        VMSTATE_UINT32_ARRAY(core.mac, IGCState, E1000E_MAC_SIZE),
        VMSTATE_UINT8_ARRAY(core.permanent_mac, IGCState, ETH_ALEN),

        VMSTATE_IGC_INTR_DELAY_TIMER_ARRAY(core.eitr, IGCState,
                                           IGC_INTR_NUM),

        VMSTATE_UINT32_ARRAY(core.eitr_guest_value, IGCState, IGC_INTR_NUM),

        VMSTATE_STRUCT_ARRAY(core.tx, IGCState, IGC_NUM_QUEUES, 0,
                             igc_vmstate_tx, struct igc_tx),

        VMSTATE_INT64(core.timadj, IGCState),

        VMSTATE_END_OF_LIST()
    }
};

static const Property igc_properties[] = {
    DEFINE_NIC_PROPERTIES(IGCState, conf),
    DEFINE_PROP_BOOL("x-pcie-flr-init", IGCState, has_flr, true),
    DEFINE_PROP_UINT16("device-id", IGCState, device_id, IGC_DEV_ID_I226_V),
    DEFINE_PROP_UINT8("revision", IGCState, revision, 4),
};

static void igc_class_init(ObjectClass *class, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(class);
    ResettableClass *rc = RESETTABLE_CLASS(class);
    PCIDeviceClass *c = PCI_DEVICE_CLASS(class);

    c->realize = igc_pci_realize;
    c->exit = igc_pci_uninit;
    c->vendor_id = PCI_VENDOR_ID_INTEL;
    c->device_id = IGC_DEV_ID_I226_V;
    c->revision = 4;
    c->class_id = PCI_CLASS_NETWORK_ETHERNET;

    rc->phases.hold = igc_qdev_reset_hold;

    dc->desc = "Intel I226-V 2.5 Gigabit Ethernet Controller";
    dc->vmsd = &igc_vmstate;

    device_class_set_props(dc, igc_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static void igc_instance_init(Object *obj)
{
    IGCState *s = IGC(obj);
    device_add_bootindex_property(obj, &s->conf.bootindex,
                                  "bootindex", "/ethernet-phy@0",
                                  DEVICE(obj));
}

static const TypeInfo igc_info = {
    .name = TYPE_IGC,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(IGCState),
    .class_init = igc_class_init,
    .instance_init = igc_instance_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { }
    },
};

static void igc_register_types(void)
{
    type_register_static(&igc_info);
}

type_init(igc_register_types)
