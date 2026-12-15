/*
 * Core code for QEMU Intel I225/I226 (igc) emulation
 *
 * Forked from the igb (82576) core: the igc family descends from it and
 * keeps its advanced descriptors, queue registers and MSI-X scheme.
 *
 * Copyright (c) 2026 Anthem contributors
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

#ifndef HW_NET_IGC_CORE_H
#define HW_NET_IGC_CORE_H

#define E1000E_MAC_SIZE         (0x8000)
#define IGC_EEPROM_SIZE         (1024)

/* The I225/I226 have four queue pairs and five MSI-X vectors. */
#define IGC_INTR_NUM            (5)
#define IGC_MSIX_VEC_NUM        (5)
#define IGC_NUM_QUEUES          (4)

/* MMD device 7 (auto-negotiation) registers the drivers reach via 13/14. */
#define IGC_MMD_AN_REGS         (0x40)

typedef struct IGCCore IGCCore;

enum { PHY_R = BIT(0),
       PHY_W = BIT(1),
       PHY_RW = PHY_R | PHY_W };

typedef struct IGCIntrDelayTimer_st {
    QEMUTimer *timer;
    bool running;
    uint32_t delay_reg;
    uint32_t delay_resolution_ns;
    IGCCore *core;
} IGCIntrDelayTimer;

struct IGCCore {
    uint32_t mac[E1000E_MAC_SIZE];
    uint16_t phy[MAX_PHY_REG_ADDRESS + 1];
    uint16_t mmd_an[IGC_MMD_AN_REGS];
    uint16_t mmd_addr;
    uint16_t eeprom[IGC_EEPROM_SIZE];

    uint8_t rx_desc_len;

    QEMUTimer *autoneg_timer;

    struct igc_tx {
        struct e1000_adv_tx_context_desc ctx[2];
        uint32_t first_cmd_type_len;
        uint32_t first_olinfo_status;

        bool first;
        bool skip_cp;

        struct NetTxPkt *tx_pkt;
    } tx[IGC_NUM_QUEUES];

    struct NetRxPkt *rx_pkt;

    bool has_vnet;
    int max_queue_num;

    IGCIntrDelayTimer eitr[IGC_INTR_NUM];

    uint32_t eitr_guest_value[IGC_INTR_NUM];

    uint8_t permanent_mac[ETH_ALEN];

    NICState *owner_nic;
    PCIDevice *owner;
    void (*owner_start_recv)(PCIDevice *d);

    int64_t timadj;
};

void
igc_core_write(IGCCore *core, hwaddr addr, uint64_t val, unsigned size);

uint64_t
igc_core_read(IGCCore *core, hwaddr addr, unsigned size);

void
igc_core_pci_realize(IGCCore        *regs,
                     const uint16_t *eeprom_templ,
                     uint32_t        eeprom_size,
                     uint16_t        device_id,
                     const uint8_t  *macaddr);

void
igc_core_reset(IGCCore *core);

void
igc_core_pre_save(IGCCore *core);

int
igc_core_post_load(IGCCore *core);

void
igc_core_set_link_status(IGCCore *core);

void
igc_core_pci_uninit(IGCCore *core);

bool
igc_can_receive(IGCCore *core);

ssize_t
igc_receive(IGCCore *core, const uint8_t *buf, size_t size);

ssize_t
igc_receive_iov(IGCCore *core, const struct iovec *iov, int iovcnt);

void
igc_start_recv(IGCCore *core);

#endif
