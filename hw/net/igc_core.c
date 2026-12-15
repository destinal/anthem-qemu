/*
 * Core code for QEMU Intel I225/I226 (igc) emulation
 *
 * Forked from QEMU's igb (82576) core. The igc family keeps the 82576's
 * advanced descriptors, per-queue registers and MSI-X scheme; what differs
 * is handled here: the moved interrupt and NVM registers, the IVAR layout,
 * the internal 2.5G PHY (with MMD access through registers 13/14), the
 * flash NVM, 2500 Mb/s link status, and no SR-IOV/VMDq.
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
#include "qemu/log.h"
#include "net/net.h"
#include "net/tap.h"
#include "hw/net/mii.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "system/runstate.h"

#include "net_tx_pkt.h"
#include "net_rx_pkt.h"

#include "igb_common.h"
#include "e1000x_common.h"
#include "igc_core.h"

#include "trace.h"

/*
 * Registers the I225/I226 moved away from their 82576 offsets. Accesses to
 * these are redirected to the igb register they correspond to.
 */
#define IGC_REG_ICR         0x01500
#define IGC_REG_ICS         0x01504
#define IGC_REG_IMS         0x01508
#define IGC_REG_IMC         0x0150C
#define IGC_REG_IAM         0x01510
#define IGC_REG_EERD        0x12014
#define IGC_REG_EEWR        0x12018

/* Registers the I225/I226 have and the 82576 does not (or not here). */
enum {
    IGC_TSSDP        = 0x0003C >> 2,
    IGC_LTRC         = 0x001A0 >> 2,
    IGC_RETX_CTL     = 0x0041C >> 2,
    IGC_I225_PHPM    = 0x00E14 >> 2,
    IGC_EEER         = 0x00E30 >> 2,
    IGC_EEE_SU       = 0x00E34 >> 2,
    IGC_IPCNFG       = 0x00E38 >> 2,
    IGC_DMACR        = 0x02508 >> 2,
    IGC_DMCTLX       = 0x02514 >> 2,
    IGC_FCRTC        = 0x02170 >> 2,
    IGC_TQAVCTRL     = 0x03570 >> 2,
    IGC_TXQCTL0      = 0x03344 >> 2,
    IGC_GTXOFFSET    = 0x03310 >> 2,
    IGC_BASET_L      = 0x03314 >> 2,
    IGC_BASET_H      = 0x03318 >> 2,
    IGC_QBVCYCLET    = 0x0331C >> 2,
    IGC_QBVCYCLET_S  = 0x03320 >> 2,
    IGC_STQT0        = 0x03324 >> 2,
    IGC_ENDQT0       = 0x03334 >> 2,
    IGC_TXARB        = 0x03354 >> 2,
    IGC_DMCTXTH      = 0x03550 >> 2,
    IGC_DTXMXPKTSZ   = 0x0355C >> 2,
    IGC_PSRTYPE0     = 0x05480 >> 2,
    IGC_VLANPQF      = 0x055B0 >> 2,
    IGC_FHFTSL       = 0x05804 >> 2,
    IGC_WUFC_EXT     = 0x0580C >> 2,
    IGC_LTRMINV      = 0x05BB0 >> 2,
    IGC_LTRMAXV      = 0x05BB4 >> 2,
    IGC_PCIEMISC     = 0x05BB8 >> 2,
    IGC_DMCRTRH      = 0x05DD0 >> 2,
    IGC_RERC         = 0x0402C >> 2,
    IGC_HTDPMC       = 0x0403C >> 2,
    IGC_RPTHC        = 0x04104 >> 2,
    IGC_HGPTC        = 0x04118 >> 2,
    IGC_RXDMTC       = 0x04120 >> 2,
    IGC_HGORCL       = 0x04128 >> 2,
    IGC_HGORCH       = 0x0412C >> 2,
    IGC_HGOTCL       = 0x04130 >> 2,
    IGC_HGOTCH       = 0x04134 >> 2,
    IGC_LENERRS      = 0x04138 >> 2,
    IGC_TLPIC        = 0x04148 >> 2,
    IGC_RLPIC        = 0x0414C >> 2,
    IGC_TSAUXC       = 0x0B640 >> 2,
    IGC_TSICR        = 0x0B66C >> 2,
    IGC_TSIM         = 0x0B674 >> 2,
    IGC_SYSTIMR      = 0x0B6F8 >> 2,
    IGC_FLSWCTL      = 0x12048 >> 2,
    IGC_FLSECU       = 0x12114 >> 2,
    IGC_PTM_CTRL     = 0x12540 >> 2,
    IGC_PTM_STAT     = 0x12544 >> 2,
    IGC_PTM_CYCLE_CTRL = 0x1254C >> 2,
    IGC_PCIE_DIG_DELAY = 0x12550 >> 2,
    IGC_PCIE_PHY_DELAY = 0x12554 >> 2,
};

#define IGC_EITR_NS_RES             256
#define IGC_CTRL_DEV_RST            BIT(29)
#define IGC_STATUS_SPEED_2500       BIT(22)
#define IGC_EECD_FLASH_DETECTED     BIT(19)
#define IGC_EECD_FLUPD              BIT(23)
#define IGC_EECD_FLUDONE            BIT(26)
#define IGC_PHPM_RST_COMPL          BIT(8)
#define IGC_FLSWCTL_DONE            BIT(30)
#define IGC_PTM_STAT_VALID          BIT(0)
#define IGC_PTM_CTRL_EN             BIT(30)

/* Internal PHY (GPY): ID, MMD access registers and the 2.5G AN registers */
#define IGC_I225_PHY_ID             0x67C9DC00
#define IGC_PHY_MMDAC               13
#define IGC_PHY_MMDAAD              14
#define IGC_PHY_GPHY_VERSION        0x1E
#define IGC_MMDAC_FUNC_MASK         0xC000
#define IGC_MMDAC_FUNC_ADDR         0x0000
#define IGC_MMDAC_DEVAD_MASK        0x001F
#define IGC_MMD_AN                  7
#define IGC_MMD_AN_MGBT_CTRL        0x20
#define IGC_MMD_AN_MGBT_STAT        0x21
#define IGC_MGBT_CTRL_2500_FD       BIT(7)
#define IGC_MGBT_STAT_LP_2500       BIT(5)

/*
 * The I225 packs two queue pairs into each IVAR register:
 * Rx(2n), Tx(2n), Rx(2n+1), Tx(2n+1) from the low byte up.
 */
static inline uint8_t igc_ivar_entry_rx(uint8_t i)
{
    return (i >> 1) * 4 + (i & 1) * 2;
}

static inline uint8_t igc_ivar_entry_tx(uint8_t i)
{
    return (i >> 1) * 4 + (i & 1) * 2 + 1;
}

#define E1000E_MAX_TX_FRAGS (64)

union e1000_rx_desc_union {
    struct e1000_rx_desc legacy;
    union e1000_adv_rx_desc adv;
};

typedef struct L2Header {
    struct eth_header eth;
    struct vlan_header vlan[2];
} L2Header;

typedef struct PTP2 {
    uint8_t message_id_transport_specific;
    uint8_t version_ptp;
    uint16_t message_length;
    uint8_t subdomain_number;
    uint8_t reserved0;
    uint16_t flags;
    uint64_t correction;
    uint8_t reserved1[5];
    uint8_t source_communication_technology;
    uint32_t source_uuid_lo;
    uint16_t source_uuid_hi;
    uint16_t source_port_id;
    uint16_t sequence_id;
    uint8_t control;
    uint8_t log_message_period;
} PTP2;

static ssize_t
igc_receive_internal(IGCCore *core, const struct iovec *iov, int iovcnt,
                     bool has_vnet, bool *external_tx);

static void igc_raise_interrupts(IGCCore *core, size_t index, uint32_t causes);
static void igc_reset(IGCCore *core, bool sw);

static inline void
igc_raise_legacy_irq(IGCCore *core)
{
    trace_e1000e_irq_legacy_notify(true);
    e1000x_inc_reg_if_not_full(core->mac, IAC);
    pci_set_irq(core->owner, 1);
}

static inline void
igc_lower_legacy_irq(IGCCore *core)
{
    trace_e1000e_irq_legacy_notify(false);
    pci_set_irq(core->owner, 0);
}

static void igc_msix_notify(IGCCore *core, unsigned int cause)
{
    uint32_t effective_eiac;

    if (cause >= IGC_MSIX_VEC_NUM) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "igc: Tried to use unavailable MSI-X vector %u", cause);
        return;
    }

    msix_notify(core->owner, cause);

    trace_e1000e_irq_icr_clear_eiac(core->mac[EICR], core->mac[EIAC]);
    effective_eiac = core->mac[EIAC] & BIT(cause);
    core->mac[EICR] &= ~effective_eiac;
}

static inline void
igc_intrmgr_rearm_timer(IGCIntrDelayTimer *timer)
{
    int64_t delay_ns = (int64_t) timer->core->mac[timer->delay_reg] *
                                 timer->delay_resolution_ns;

    trace_e1000e_irq_rearm_timer(timer->delay_reg << 2, delay_ns);

    timer_mod(timer->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + delay_ns);

    timer->running = true;
}

static void
igc_intmgr_timer_resume(IGCIntrDelayTimer *timer)
{
    if (timer->running) {
        igc_intrmgr_rearm_timer(timer);
    }
}

static void
igc_intrmgr_on_msix_throttling_timer(void *opaque)
{
    IGCIntrDelayTimer *timer = opaque;
    int idx = timer - &timer->core->eitr[0];

    timer->running = false;

    trace_e1000e_irq_msix_notify_postponed_vec(idx);
    igc_msix_notify(timer->core, idx);
}

static void
igc_intrmgr_initialize_all_timers(IGCCore *core, bool create)
{
    int i;

    for (i = 0; i < IGC_INTR_NUM; i++) {
        core->eitr[i].core = core;
        core->eitr[i].delay_reg = EITR0 + i;
        /*
         * EITR holds the interval in bits 14:2, in 1.024 us steps, so the raw
         * register value counts 256 ns (Linux igc: 648 = ~6000 ints/s).
         */
        core->eitr[i].delay_resolution_ns = IGC_EITR_NS_RES;
    }

    if (!create) {
        return;
    }

    for (i = 0; i < IGC_INTR_NUM; i++) {
        core->eitr[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                           igc_intrmgr_on_msix_throttling_timer,
                                           &core->eitr[i]);
    }
}

static void
igc_intrmgr_resume(IGCCore *core)
{
    int i;

    for (i = 0; i < IGC_INTR_NUM; i++) {
        igc_intmgr_timer_resume(&core->eitr[i]);
    }
}

static void
igc_intrmgr_reset(IGCCore *core)
{
    int i;

    for (i = 0; i < IGC_INTR_NUM; i++) {
        if (core->eitr[i].running) {
            timer_del(core->eitr[i].timer);
            igc_intrmgr_on_msix_throttling_timer(&core->eitr[i]);
        }
    }
}

static void
igc_intrmgr_pci_unint(IGCCore *core)
{
    int i;

    for (i = 0; i < IGC_INTR_NUM; i++) {
        timer_free(core->eitr[i].timer);
    }
}

static void
igc_intrmgr_pci_realize(IGCCore *core)
{
    igc_intrmgr_initialize_all_timers(core, true);
}

static inline bool
igc_rx_csum_enabled(IGCCore *core)
{
    return (core->mac[RXCSUM] & E1000_RXCSUM_PCSD) ? false : true;
}

static inline bool
igc_rx_use_legacy_descriptor(IGCCore *core)
{
    /*
     * TODO: If SRRCTL[n],DESCTYPE = 000b, the 82576 uses the legacy Rx
     * descriptor.
     */
    return false;
}

typedef struct E1000ERingInfo {
    int dbah;
    int dbal;
    int dlen;
    int dh;
    int dt;
    int idx;
} E1000ERingInfo;

static uint32_t
igc_rx_queue_desctyp_get(IGCCore *core, const E1000ERingInfo *r)
{
    return core->mac[E1000_SRRCTL(r->idx) >> 2] & E1000_SRRCTL_DESCTYPE_MASK;
}

static bool
igc_rx_use_ps_descriptor(IGCCore *core, const E1000ERingInfo *r)
{
    uint32_t desctyp = igc_rx_queue_desctyp_get(core, r);
    return desctyp == E1000_SRRCTL_DESCTYPE_HDR_SPLIT ||
           desctyp == E1000_SRRCTL_DESCTYPE_HDR_SPLIT_ALWAYS;
}

static inline bool
igc_rss_enabled(IGCCore *core)
{
    return (core->mac[MRQC] & 3) == E1000_MRQC_ENABLE_RSS_MQ &&
           !igc_rx_csum_enabled(core) &&
           !igc_rx_use_legacy_descriptor(core);
}

typedef struct E1000E_RSSInfo_st {
    bool enabled;
    uint32_t hash;
    uint32_t queue;
    uint32_t type;
} E1000E_RSSInfo;

static uint32_t
igc_rss_get_hash_type(IGCCore *core, struct NetRxPkt *pkt)
{
    bool hasip4, hasip6;
    EthL4HdrProto l4hdr_proto;

    assert(igc_rss_enabled(core));

    net_rx_pkt_get_protocols(pkt, &hasip4, &hasip6, &l4hdr_proto);

    if (hasip4) {
        trace_e1000e_rx_rss_ip4(l4hdr_proto, core->mac[MRQC],
                                E1000_MRQC_EN_TCPIPV4(core->mac[MRQC]),
                                E1000_MRQC_EN_IPV4(core->mac[MRQC]));

        if (l4hdr_proto == ETH_L4_HDR_PROTO_TCP &&
            E1000_MRQC_EN_TCPIPV4(core->mac[MRQC])) {
            return E1000_MRQ_RSS_TYPE_IPV4TCP;
        }

        if (l4hdr_proto == ETH_L4_HDR_PROTO_UDP &&
            (core->mac[MRQC] & E1000_MRQC_RSS_FIELD_IPV4_UDP)) {
            return E1000_MRQ_RSS_TYPE_IPV4UDP;
        }

        if (E1000_MRQC_EN_IPV4(core->mac[MRQC])) {
            return E1000_MRQ_RSS_TYPE_IPV4;
        }
    } else if (hasip6) {
        eth_ip6_hdr_info *ip6info = net_rx_pkt_get_ip6_info(pkt);

        bool ex_dis = core->mac[RFCTL] & E1000_RFCTL_IPV6_EX_DIS;
        bool new_ex_dis = core->mac[RFCTL] & E1000_RFCTL_NEW_IPV6_EXT_DIS;

        /*
         * Following two traces must not be combined because resulting
         * event will have 11 arguments totally and some trace backends
         * (at least "ust") have limitation of maximum 10 arguments per
         * event. Events with more arguments fail to compile for
         * backends like these.
         */
        trace_e1000e_rx_rss_ip6_rfctl(core->mac[RFCTL]);
        trace_e1000e_rx_rss_ip6(ex_dis, new_ex_dis, l4hdr_proto,
                                ip6info->has_ext_hdrs,
                                ip6info->rss_ex_dst_valid,
                                ip6info->rss_ex_src_valid,
                                core->mac[MRQC],
                                E1000_MRQC_EN_TCPIPV6EX(core->mac[MRQC]),
                                E1000_MRQC_EN_IPV6EX(core->mac[MRQC]),
                                E1000_MRQC_EN_IPV6(core->mac[MRQC]));

        if ((!ex_dis || !ip6info->has_ext_hdrs) &&
            (!new_ex_dis || !(ip6info->rss_ex_dst_valid ||
                              ip6info->rss_ex_src_valid))) {

            if (l4hdr_proto == ETH_L4_HDR_PROTO_TCP &&
                E1000_MRQC_EN_TCPIPV6EX(core->mac[MRQC])) {
                return E1000_MRQ_RSS_TYPE_IPV6TCPEX;
            }

            if (l4hdr_proto == ETH_L4_HDR_PROTO_UDP &&
                (core->mac[MRQC] & E1000_MRQC_RSS_FIELD_IPV6_UDP)) {
                return E1000_MRQ_RSS_TYPE_IPV6UDP;
            }

            if (E1000_MRQC_EN_IPV6EX(core->mac[MRQC])) {
                return E1000_MRQ_RSS_TYPE_IPV6EX;
            }

        }

        if (E1000_MRQC_EN_IPV6(core->mac[MRQC])) {
            return E1000_MRQ_RSS_TYPE_IPV6;
        }

    }

    return E1000_MRQ_RSS_TYPE_NONE;
}

static uint32_t
igc_rss_calc_hash(IGCCore *core, struct NetRxPkt *pkt, E1000E_RSSInfo *info)
{
    NetRxPktRssType type;

    assert(igc_rss_enabled(core));

    switch (info->type) {
    case E1000_MRQ_RSS_TYPE_IPV4:
        type = NetPktRssIpV4;
        break;
    case E1000_MRQ_RSS_TYPE_IPV4TCP:
        type = NetPktRssIpV4Tcp;
        break;
    case E1000_MRQ_RSS_TYPE_IPV6TCPEX:
        type = NetPktRssIpV6TcpEx;
        break;
    case E1000_MRQ_RSS_TYPE_IPV6:
        type = NetPktRssIpV6;
        break;
    case E1000_MRQ_RSS_TYPE_IPV6EX:
        type = NetPktRssIpV6Ex;
        break;
    case E1000_MRQ_RSS_TYPE_IPV4UDP:
        type = NetPktRssIpV4Udp;
        break;
    case E1000_MRQ_RSS_TYPE_IPV6UDP:
        type = NetPktRssIpV6Udp;
        break;
    default:
        g_assert_not_reached();
    }

    return net_rx_pkt_calc_rss_hash(pkt, type, (uint8_t *) &core->mac[RSSRK]);
}

static void
igc_rss_parse_packet(IGCCore *core, struct NetRxPkt *pkt, bool tx,
                     E1000E_RSSInfo *info)
{
    trace_e1000e_rx_rss_started();

    if (tx || !igc_rss_enabled(core)) {
        info->enabled = false;
        info->hash = 0;
        info->queue = 0;
        info->type = 0;
        trace_e1000e_rx_rss_disabled();
        return;
    }

    info->enabled = true;

    info->type = igc_rss_get_hash_type(core, pkt);

    trace_e1000e_rx_rss_type(info->type);

    if (info->type == E1000_MRQ_RSS_TYPE_NONE) {
        info->hash = 0;
        info->queue = 0;
        return;
    }

    info->hash = igc_rss_calc_hash(core, pkt, info);
    info->queue = E1000_RSS_QUEUE(&core->mac[RETA], info->hash);
}

static void
igc_tx_insert_vlan(IGCCore *core, uint16_t qn, struct igc_tx *tx,
    uint16_t vlan, bool insert_vlan)
{
    if (insert_vlan) {
        net_tx_pkt_setup_vlan_header_ex(tx->tx_pkt, vlan,
            core->mac[VET] & 0xffff);
    }
}

static bool
igc_setup_tx_offloads(IGCCore *core, struct igc_tx *tx)
{
    uint32_t idx = (tx->first_olinfo_status >> 4) & 1;

    if (tx->first_cmd_type_len & E1000_ADVTXD_DCMD_TSE) {
        uint32_t mss = tx->ctx[idx].mss_l4len_idx >> E1000_ADVTXD_MSS_SHIFT;
        if (!net_tx_pkt_build_vheader(tx->tx_pkt, true, true, mss)) {
            return false;
        }

        net_tx_pkt_update_ip_checksums(tx->tx_pkt);
        e1000x_inc_reg_if_not_full(core->mac, TSCTC);
        return true;
    }

    if ((tx->first_olinfo_status & E1000_ADVTXD_POTS_TXSM) &&
        !((tx->ctx[idx].type_tucmd_mlhl & E1000_ADVTXD_TUCMD_L4T_SCTP) ?
          net_tx_pkt_update_sctp_checksum(tx->tx_pkt) :
          net_tx_pkt_build_vheader(tx->tx_pkt, false, true, 0))) {
        return false;
    }

    if (tx->first_olinfo_status & E1000_ADVTXD_POTS_IXSM) {
        net_tx_pkt_update_ip_hdr_checksum(tx->tx_pkt);
    }

    return true;
}

static void igc_tx_pkt_mac_callback(void *core,
                                    const struct iovec *iov,
                                    int iovcnt,
                                    const struct iovec *virt_iov,
                                    int virt_iovcnt)
{
    igc_receive_internal(core, virt_iov, virt_iovcnt, true, NULL);
}

static bool
igc_tx_pkt_send(IGCCore *core, struct igc_tx *tx, int queue_index)
{
    int target_queue = MIN(core->max_queue_num, queue_index);
    NetClientState *queue = qemu_get_subqueue(core->owner_nic, target_queue);

    if (!igc_setup_tx_offloads(core, tx)) {
        return false;
    }

    net_tx_pkt_dump(tx->tx_pkt);

    if ((core->phy[MII_BMCR] & MII_BMCR_LOOPBACK) ||
        ((core->mac[RCTL] & E1000_RCTL_LBM_MAC) == E1000_RCTL_LBM_MAC)) {
        return net_tx_pkt_send_custom(tx->tx_pkt, false,
                                      igc_tx_pkt_mac_callback, core);
    } else {
        return net_tx_pkt_send(tx->tx_pkt, queue);
    }
}

static void
igc_on_tx_done_update_stats(IGCCore *core, struct NetTxPkt *tx_pkt, int qn)
{
    static const int PTCregs[6] = { PTC64, PTC127, PTC255, PTC511,
                                    PTC1023, PTC1522 };

    size_t tot_len = net_tx_pkt_get_total_len(tx_pkt) + 4;

    e1000x_increase_size_stats(core->mac, PTCregs, tot_len);
    e1000x_inc_reg_if_not_full(core->mac, TPT);
    e1000x_grow_8reg_if_not_full(core->mac, TOTL, tot_len);

    switch (net_tx_pkt_get_packet_type(tx_pkt)) {
    case ETH_PKT_BCAST:
        e1000x_inc_reg_if_not_full(core->mac, BPTC);
        break;
    case ETH_PKT_MCAST:
        e1000x_inc_reg_if_not_full(core->mac, MPTC);
        break;
    case ETH_PKT_UCAST:
        break;
    default:
        g_assert_not_reached();
    }

    e1000x_inc_reg_if_not_full(core->mac, GPTC);
    e1000x_grow_8reg_if_not_full(core->mac, GOTCL, tot_len);
}

static void
igc_process_tx_desc(IGCCore *core,
                    PCIDevice *dev,
                    struct igc_tx *tx,
                    union e1000_adv_tx_desc *tx_desc,
                    int queue_index)
{
    struct e1000_adv_tx_context_desc *tx_ctx_desc;
    uint32_t cmd_type_len;
    uint32_t idx;
    uint64_t buffer_addr;
    uint16_t length;

    cmd_type_len = le32_to_cpu(tx_desc->read.cmd_type_len);

    if (cmd_type_len & E1000_ADVTXD_DCMD_DEXT) {
        if ((cmd_type_len & E1000_ADVTXD_DTYP_DATA) ==
            E1000_ADVTXD_DTYP_DATA) {
            /* advanced transmit data descriptor */
            if (tx->first) {
                tx->first_cmd_type_len = cmd_type_len;
                tx->first_olinfo_status = le32_to_cpu(tx_desc->read.olinfo_status);
                tx->first = false;
            }
        } else if ((cmd_type_len & E1000_ADVTXD_DTYP_CTXT) ==
                   E1000_ADVTXD_DTYP_CTXT) {
            /* advanced transmit context descriptor */
            tx_ctx_desc = (struct e1000_adv_tx_context_desc *)tx_desc;
            idx = (le32_to_cpu(tx_ctx_desc->mss_l4len_idx) >> 4) & 1;
            tx->ctx[idx].vlan_macip_lens = le32_to_cpu(tx_ctx_desc->vlan_macip_lens);
            tx->ctx[idx].seqnum_seed = le32_to_cpu(tx_ctx_desc->seqnum_seed);
            tx->ctx[idx].type_tucmd_mlhl = le32_to_cpu(tx_ctx_desc->type_tucmd_mlhl);
            tx->ctx[idx].mss_l4len_idx = le32_to_cpu(tx_ctx_desc->mss_l4len_idx);
            return;
        } else {
            /* unknown descriptor type */
            return;
        }
    } else {
        /* legacy descriptor */

        /* TODO: Implement a support for legacy descriptors (7.2.2.1). */
    }

    buffer_addr = le64_to_cpu(tx_desc->read.buffer_addr);
    length = cmd_type_len & 0xFFFF;

    if (!tx->skip_cp) {
        if (!net_tx_pkt_add_raw_fragment_pci(tx->tx_pkt, dev,
                                             buffer_addr, length)) {
            tx->skip_cp = true;
        }
    }

    if (cmd_type_len & E1000_TXD_CMD_EOP) {
        if (!tx->skip_cp && net_tx_pkt_parse(tx->tx_pkt)) {
            idx = (tx->first_olinfo_status >> 4) & 1;
            igc_tx_insert_vlan(core, queue_index, tx,
                tx->ctx[idx].vlan_macip_lens >> IGB_TX_FLAGS_VLAN_SHIFT,
                !!(tx->first_cmd_type_len & E1000_TXD_CMD_VLE));

            if ((tx->first_cmd_type_len & E1000_ADVTXD_MAC_TSTAMP) &&
                (core->mac[TSYNCTXCTL] & E1000_TSYNCTXCTL_ENABLED) &&
                !(core->mac[TSYNCTXCTL] & E1000_TSYNCTXCTL_VALID)) {
                core->mac[TSYNCTXCTL] |= E1000_TSYNCTXCTL_VALID;
                e1000x_timestamp(core->mac, core->timadj, TXSTMPL, TXSTMPH);
            }

            if (igc_tx_pkt_send(core, tx, queue_index)) {
                igc_on_tx_done_update_stats(core, tx->tx_pkt, queue_index);
            }
        }

        tx->first = true;
        tx->skip_cp = false;
        net_tx_pkt_reset(tx->tx_pkt, net_tx_pkt_unmap_frag_pci, dev);
    }
}

static uint32_t igc_tx_wb_eic(IGCCore *core, int queue_idx)
{
    uint32_t n, ent = 0;

    n = igc_ivar_entry_tx(queue_idx);
    ent = (core->mac[IVAR0 + n / 4] >> (8 * (n % 4))) & 0xff;

    return (ent & E1000_IVAR_VALID) ? BIT(ent & 0x1f) : 0;
}

static uint32_t igc_rx_wb_eic(IGCCore *core, int queue_idx)
{
    uint32_t n, ent = 0;

    n = igc_ivar_entry_rx(queue_idx);
    ent = (core->mac[IVAR0 + n / 4] >> (8 * (n % 4))) & 0xff;

    return (ent & E1000_IVAR_VALID) ? BIT(ent & 0x1f) : 0;
}

static inline bool
igc_ring_empty(IGCCore *core, const E1000ERingInfo *r)
{
    return core->mac[r->dh] == core->mac[r->dt] ||
                core->mac[r->dt] >= core->mac[r->dlen] / E1000_RING_DESC_LEN;
}

static inline uint64_t
igc_ring_base(IGCCore *core, const E1000ERingInfo *r)
{
    uint64_t bah = core->mac[r->dbah];
    uint64_t bal = core->mac[r->dbal];

    return (bah << 32) + bal;
}

static inline uint64_t
igc_ring_head_descr(IGCCore *core, const E1000ERingInfo *r)
{
    return igc_ring_base(core, r) + E1000_RING_DESC_LEN * core->mac[r->dh];
}

static inline void
igc_ring_advance(IGCCore *core, const E1000ERingInfo *r, uint32_t count)
{
    core->mac[r->dh] += count;

    if (core->mac[r->dh] * E1000_RING_DESC_LEN >= core->mac[r->dlen]) {
        core->mac[r->dh] = 0;
    }
}

static inline uint32_t
igc_ring_free_descr_num(IGCCore *core, const E1000ERingInfo *r)
{
    trace_e1000e_ring_free_space(r->idx, core->mac[r->dlen],
                                 core->mac[r->dh],  core->mac[r->dt]);

    if (core->mac[r->dh] <= core->mac[r->dt]) {
        return core->mac[r->dt] - core->mac[r->dh];
    }

    if (core->mac[r->dh] > core->mac[r->dt]) {
        return core->mac[r->dlen] / E1000_RING_DESC_LEN +
               core->mac[r->dt] - core->mac[r->dh];
    }

    g_assert_not_reached();
}

static inline bool
igc_ring_enabled(IGCCore *core, const E1000ERingInfo *r)
{
    return core->mac[r->dlen] > 0;
}

typedef struct IGB_TxRing_st {
    const E1000ERingInfo *i;
    struct igc_tx *tx;
} IGC_TxRing;

static inline int
igc_mq_queue_idx(int base_reg_idx, int reg_idx)
{
    return (reg_idx - base_reg_idx) / 16;
}

static inline void
igc_tx_ring_init(IGCCore *core, IGC_TxRing *txr, int idx)
{
    static const E1000ERingInfo i[IGC_NUM_QUEUES] = {
        { TDBAH0, TDBAL0, TDLEN0, TDH0, TDT0, 0 },
        { TDBAH1, TDBAL1, TDLEN1, TDH1, TDT1, 1 },
        { TDBAH2, TDBAL2, TDLEN2, TDH2, TDT2, 2 },
        { TDBAH3, TDBAL3, TDLEN3, TDH3, TDT3, 3 }
    };

    assert(idx < ARRAY_SIZE(i));

    txr->i     = &i[idx];
    txr->tx    = &core->tx[idx];
}

typedef struct E1000E_RxRing_st {
    const E1000ERingInfo *i;
} E1000E_RxRing;

static inline void
igc_rx_ring_init(IGCCore *core, E1000E_RxRing *rxr, int idx)
{
    static const E1000ERingInfo i[IGC_NUM_QUEUES] = {
        { RDBAH0, RDBAL0, RDLEN0, RDH0, RDT0, 0 },
        { RDBAH1, RDBAL1, RDLEN1, RDH1, RDT1, 1 },
        { RDBAH2, RDBAL2, RDLEN2, RDH2, RDT2, 2 },
        { RDBAH3, RDBAL3, RDLEN3, RDH3, RDT3, 3 }
    };

    assert(idx < ARRAY_SIZE(i));

    rxr->i      = &i[idx];
}

static uint32_t
igc_txdesc_writeback(IGCCore *core, dma_addr_t base,
                     union e1000_adv_tx_desc *tx_desc,
                     const E1000ERingInfo *txi)
{
    PCIDevice *d;
    uint32_t cmd_type_len = le32_to_cpu(tx_desc->read.cmd_type_len);
    uint64_t tdwba;

    tdwba = core->mac[E1000_TDWBAL(txi->idx) >> 2];
    tdwba |= (uint64_t)core->mac[E1000_TDWBAH(txi->idx) >> 2] << 32;

    if (!(cmd_type_len & E1000_TXD_CMD_RS)) {
        return 0;
    }

    d = core->owner;

    if (tdwba & 1) {
        uint32_t buffer = cpu_to_le32(core->mac[txi->dh]);
        pci_dma_write(d, tdwba & ~3, &buffer, sizeof(buffer));
    } else {
        uint32_t status = le32_to_cpu(tx_desc->wb.status) | E1000_TXD_STAT_DD;

        tx_desc->wb.status = cpu_to_le32(status);
        pci_dma_write(d, base + offsetof(union e1000_adv_tx_desc, wb),
            &tx_desc->wb, sizeof(tx_desc->wb));
    }

    return igc_tx_wb_eic(core, txi->idx);
}

static inline bool
igc_tx_enabled(IGCCore *core, const E1000ERingInfo *txi)
{
    uint16_t qn = txi->idx;

    return (core->mac[TCTL] & E1000_TCTL_EN) &&
        (core->mac[TXDCTL0 + (qn * 16)] & E1000_TXDCTL_QUEUE_ENABLE);
}

static void
igc_start_xmit(IGCCore *core, const IGC_TxRing *txr)
{
    PCIDevice *d;
    dma_addr_t base;
    union e1000_adv_tx_desc desc;
    const E1000ERingInfo *txi = txr->i;
    uint32_t eic = 0;

    if (!igc_tx_enabled(core, txi)) {
        trace_e1000e_tx_disabled();
        return;
    }

    d = core->owner;

    while (!igc_ring_empty(core, txi)) {
        base = igc_ring_head_descr(core, txi);

        pci_dma_read(d, base, &desc, sizeof(desc));

        trace_e1000e_tx_descr((void *)(intptr_t)desc.read.buffer_addr,
                              desc.read.cmd_type_len, desc.wb.status);

        igc_process_tx_desc(core, d, txr->tx, &desc, txi->idx);
        igc_ring_advance(core, txi, 1);
        eic |= igc_txdesc_writeback(core, base, &desc, txi);
    }

    if (eic) {
        igc_raise_interrupts(core, EICR, eic);
        igc_raise_interrupts(core, ICR, E1000_ICR_TXDW);
    }

    net_tx_pkt_reset(txr->tx->tx_pkt, net_tx_pkt_unmap_frag_pci, d);
}

static uint32_t
igc_rxbufsize(IGCCore *core, const E1000ERingInfo *r)
{
    uint32_t srrctl = core->mac[E1000_SRRCTL(r->idx) >> 2];
    uint32_t bsizepkt = srrctl & E1000_SRRCTL_BSIZEPKT_MASK;
    if (bsizepkt) {
        return bsizepkt << E1000_SRRCTL_BSIZEPKT_SHIFT;
    }

    return e1000x_rxbufsize(core->mac[RCTL]);
}

static bool
igc_has_rxbufs(IGCCore *core, const E1000ERingInfo *r, size_t total_size)
{
    uint32_t bufs = igc_ring_free_descr_num(core, r);
    uint32_t bufsize = igc_rxbufsize(core, r);

    trace_e1000e_rx_has_buffers(r->idx, bufs, total_size, bufsize);

    return total_size <= bufs / (core->rx_desc_len / E1000_MIN_RX_DESC_LEN) *
                         bufsize;
}

static uint32_t
igc_rxhdrbufsize(IGCCore *core, const E1000ERingInfo *r)
{
    uint32_t srrctl = core->mac[E1000_SRRCTL(r->idx) >> 2];
    return (srrctl & E1000_SRRCTL_BSIZEHDRSIZE_MASK) >>
           E1000_SRRCTL_BSIZEHDRSIZE_SHIFT;
}

void
igc_start_recv(IGCCore *core)
{
    int i;

    trace_e1000e_rx_start_recv();

    for (i = 0; i <= core->max_queue_num; i++) {
        qemu_flush_queued_packets(qemu_get_subqueue(core->owner_nic, i));
    }
}

bool
igc_can_receive(IGCCore *core)
{
    int i;

    if (!e1000x_rx_ready(core->owner, core->mac)) {
        return false;
    }

    for (i = 0; i < IGC_NUM_QUEUES; i++) {
        E1000E_RxRing rxr;
        if (!(core->mac[RXDCTL0 + (i * 16)] & E1000_RXDCTL_QUEUE_ENABLE)) {
            continue;
        }

        igc_rx_ring_init(core, &rxr, i);
        if (igc_ring_enabled(core, rxr.i) && igc_has_rxbufs(core, rxr.i, 1)) {
            trace_e1000e_rx_can_recv();
            return true;
        }
    }

    trace_e1000e_rx_can_recv_rings_full();
    return false;
}

ssize_t
igc_receive(IGCCore *core, const uint8_t *buf, size_t size)
{
    const struct iovec iov = {
        .iov_base = (uint8_t *)buf,
        .iov_len = size
    };

    return igc_receive_iov(core, &iov, 1);
}

static inline bool
igc_rx_l3_cso_enabled(IGCCore *core)
{
    return !!(core->mac[RXCSUM] & E1000_RXCSUM_IPOFLD);
}

static inline bool
igc_rx_l4_cso_enabled(IGCCore *core)
{
    return !!(core->mac[RXCSUM] & E1000_RXCSUM_TUOFLD);
}

static bool igc_rx_is_oversized(IGCCore *core, const struct eth_header *ehdr,
                                size_t size, size_t vlan_num,
                                bool lpe, uint16_t rlpml)
{
    size_t vlan_header_size = sizeof(struct vlan_header) * vlan_num;
    size_t header_size = sizeof(struct eth_header) + vlan_header_size;
    return lpe ? size + ETH_FCS_LEN > rlpml : size > header_size + ETH_MTU;
}

static uint16_t igc_receive_assign(IGCCore *core, const struct iovec *iov,
                                   size_t iovcnt, size_t iov_ofs,
                                   const L2Header *l2_header, size_t size,
                                   E1000E_RSSInfo *rss_info,
                                   uint16_t *etqf, bool *ts, bool *external_tx)
{
    const struct eth_header *ehdr = &l2_header->eth;
    uint32_t ra[2], *macp;
    uint16_t queues = 0;
    size_t vlan_num = 0;
    PTP2 ptp2;
    bool lpe;
    uint16_t rlpml;

    memset(rss_info, 0, sizeof(E1000E_RSSInfo));
    *ts = false;

    if (external_tx) {
        *external_tx = false;
    }

    if (core->mac[CTRL_EXT] & BIT(26)) {
        if (be16_to_cpu(ehdr->h_proto) == core->mac[VET] >> 16 &&
            be16_to_cpu(l2_header->vlan[0].h_proto) == (core->mac[VET] & 0xffff)) {
            vlan_num = 2;
        }
    } else {
        if (be16_to_cpu(ehdr->h_proto) == (core->mac[VET] & 0xffff)) {
            vlan_num = 1;
        }
    }

    lpe = !!(core->mac[RCTL] & E1000_RCTL_LPE);
    rlpml = core->mac[RLPML];
    if (!(core->mac[RCTL] & E1000_RCTL_SBP) &&
        igc_rx_is_oversized(core, ehdr, size, vlan_num, lpe, rlpml)) {
        trace_e1000x_rx_oversized(size);
        return queues;
    }

    for (*etqf = 0; *etqf < 8; (*etqf)++) {
        if ((core->mac[ETQF0 + *etqf] & E1000_ETQF_FILTER_ENABLE) &&
            be16_to_cpu(ehdr->h_proto) == (core->mac[ETQF0 + *etqf] & E1000_ETQF_ETYPE_MASK)) {
            if ((core->mac[ETQF0 + *etqf] & E1000_ETQF_1588) &&
                (core->mac[TSYNCRXCTL] & E1000_TSYNCRXCTL_ENABLED) &&
                !(core->mac[TSYNCRXCTL] & E1000_TSYNCRXCTL_VALID) &&
                iov_to_buf(iov, iovcnt, iov_ofs + ETH_HLEN, &ptp2, sizeof(ptp2)) >= sizeof(ptp2) &&
                (ptp2.version_ptp & 15) == 2 &&
                ptp2.message_id_transport_specific == ((core->mac[TSYNCRXCFG] >> 8) & 255)) {
                e1000x_timestamp(core->mac, core->timadj, RXSTMPL, RXSTMPH);
                *ts = true;
                core->mac[TSYNCRXCTL] |= E1000_TSYNCRXCTL_VALID;
                core->mac[RXSATRL] = le32_to_cpu(ptp2.source_uuid_lo);
                core->mac[RXSATRH] = le16_to_cpu(ptp2.source_uuid_hi) |
                                     (le16_to_cpu(ptp2.sequence_id) << 16);
            }
            break;
        }
    }

    if (vlan_num &&
        !e1000x_rx_vlan_filter(core->mac, l2_header->vlan + vlan_num - 1)) {
        return queues;
    }

    {
        bool accepted = e1000x_rx_group_filter(core->mac, ehdr);
        if (!accepted) {
            for (macp = core->mac + RA2; macp < core->mac + RA2 + 16; macp += 2) {
                if (!(macp[1] & E1000_RAH_AV)) {
                    continue;
                }
                ra[0] = cpu_to_le32(macp[0]);
                ra[1] = cpu_to_le32(macp[1]);
                if (!memcmp(ehdr->h_dest, (uint8_t *)ra, ETH_ALEN)) {
                    trace_e1000x_rx_flt_ucast_match((int)(macp - core->mac - RA2) / 2,
                                                    MAC_ARG(ehdr->h_dest));

                    accepted = true;
                    break;
                }
            }
        }

        if (accepted) {
            igc_rss_parse_packet(core, core->rx_pkt, false, rss_info);
            queues = BIT(rss_info->queue);
        }
    }

    return queues;
}

static inline void
igc_read_lgcy_rx_descr(IGCCore *core, struct e1000_rx_desc *desc,
                       hwaddr *buff_addr)
{
    *buff_addr = le64_to_cpu(desc->buffer_addr);
}

static inline void
igc_read_adv_rx_single_buf_descr(IGCCore *core, union e1000_adv_rx_desc *desc,
                                 hwaddr *buff_addr)
{
    *buff_addr = le64_to_cpu(desc->read.pkt_addr);
}

static inline void
igc_read_adv_rx_split_buf_descr(IGCCore *core, union e1000_adv_rx_desc *desc,
                                hwaddr *buff_addr)
{
    buff_addr[0] = le64_to_cpu(desc->read.hdr_addr);
    buff_addr[1] = le64_to_cpu(desc->read.pkt_addr);
}

typedef struct IGBBAState {
    uint16_t written[IGB_MAX_PS_BUFFERS];
    uint8_t cur_idx;
} IGBBAState;

typedef struct IGBSplitDescriptorData {
    bool sph;
    bool hbo;
    size_t hdr_len;
} IGBSplitDescriptorData;

typedef struct IGCPacketRxDMAState {
    size_t size;
    size_t total_size;
    size_t ps_hdr_len;
    size_t desc_size;
    size_t desc_offset;
    uint32_t rx_desc_packet_buf_size;
    uint32_t rx_desc_header_buf_size;
    struct iovec *iov;
    size_t iov_ofs;
    bool do_ps;
    bool is_first;
    IGBBAState bastate;
    hwaddr ba[IGB_MAX_PS_BUFFERS];
    IGBSplitDescriptorData ps_desc_data;
} IGCPacketRxDMAState;

static inline void
igc_read_rx_descr(IGCCore *core,
                  union e1000_rx_desc_union *desc,
                  IGCPacketRxDMAState *pdma_st,
                  const E1000ERingInfo *r)
{
    uint32_t desc_type;

    if (igc_rx_use_legacy_descriptor(core)) {
        igc_read_lgcy_rx_descr(core, &desc->legacy, &pdma_st->ba[1]);
        pdma_st->ba[0] = 0;
        return;
    }

    /* advanced header split descriptor */
    if (igc_rx_use_ps_descriptor(core, r)) {
        igc_read_adv_rx_split_buf_descr(core, &desc->adv, &pdma_st->ba[0]);
        return;
    }

    /* descriptor replication modes not supported */
    desc_type = igc_rx_queue_desctyp_get(core, r);
    if (desc_type != E1000_SRRCTL_DESCTYPE_ADV_ONEBUF) {
        trace_igb_wrn_rx_desc_modes_not_supp(desc_type);
    }

    /* advanced single buffer descriptor */
    igc_read_adv_rx_single_buf_descr(core, &desc->adv, &pdma_st->ba[1]);
    pdma_st->ba[0] = 0;
}

static void
igc_verify_csum_in_sw(IGCCore *core,
                      struct NetRxPkt *pkt,
                      uint32_t *status_flags,
                      EthL4HdrProto l4hdr_proto)
{
    bool csum_valid;
    uint32_t csum_error;

    if (igc_rx_l3_cso_enabled(core)) {
        if (!net_rx_pkt_validate_l3_csum(pkt, &csum_valid)) {
            trace_e1000e_rx_metadata_l3_csum_validation_failed();
        } else {
            csum_error = csum_valid ? 0 : E1000_RXDEXT_STATERR_IPE;
            *status_flags |= E1000_RXD_STAT_IPCS | csum_error;
        }
    } else {
        trace_e1000e_rx_metadata_l3_cso_disabled();
    }

    if (!igc_rx_l4_cso_enabled(core)) {
        trace_e1000e_rx_metadata_l4_cso_disabled();
        return;
    }

    if (!net_rx_pkt_validate_l4_csum(pkt, &csum_valid)) {
        trace_e1000e_rx_metadata_l4_csum_validation_failed();
        return;
    }

    csum_error = csum_valid ? 0 : E1000_RXDEXT_STATERR_TCPE;
    *status_flags |= E1000_RXD_STAT_TCPCS | csum_error;

    if (l4hdr_proto == ETH_L4_HDR_PROTO_UDP) {
        *status_flags |= E1000_RXD_STAT_UDPCS;
    }
}

static void
igc_build_rx_metadata_common(IGCCore *core,
                             struct NetRxPkt *pkt,
                             bool is_eop,
                             uint32_t *status_flags,
                             uint16_t *vlan_tag)
{
    struct virtio_net_hdr *vhdr;
    bool hasip4, hasip6, csum_valid;
    EthL4HdrProto l4hdr_proto;

    *status_flags = E1000_RXD_STAT_DD;

    /* No additional metadata needed for non-EOP descriptors */
    if (!is_eop) {
        goto func_exit;
    }

    *status_flags |= E1000_RXD_STAT_EOP;

    net_rx_pkt_get_protocols(pkt, &hasip4, &hasip6, &l4hdr_proto);
    trace_e1000e_rx_metadata_protocols(hasip4, hasip6, l4hdr_proto);

    /* VLAN state */
    if (net_rx_pkt_is_vlan_stripped(pkt)) {
        *status_flags |= E1000_RXD_STAT_VP;
        *vlan_tag = cpu_to_le16(net_rx_pkt_get_vlan_tag(pkt));
        trace_e1000e_rx_metadata_vlan(*vlan_tag);
    }

    /* RX CSO information */
    if (hasip6 && (core->mac[RFCTL] & E1000_RFCTL_IPV6_XSUM_DIS)) {
        trace_e1000e_rx_metadata_ipv6_sum_disabled();
        goto func_exit;
    }

    vhdr = net_rx_pkt_get_vhdr(pkt);

    if (!(vhdr->flags & VIRTIO_NET_HDR_F_DATA_VALID) &&
        !(vhdr->flags & VIRTIO_NET_HDR_F_NEEDS_CSUM)) {
        trace_e1000e_rx_metadata_virthdr_no_csum_info();
        igc_verify_csum_in_sw(core, pkt, status_flags, l4hdr_proto);
        goto func_exit;
    }

    if (igc_rx_l3_cso_enabled(core)) {
        *status_flags |= hasip4 ? E1000_RXD_STAT_IPCS : 0;
    } else {
        trace_e1000e_rx_metadata_l3_cso_disabled();
    }

    if (igc_rx_l4_cso_enabled(core)) {
        switch (l4hdr_proto) {
        case ETH_L4_HDR_PROTO_SCTP:
            if (!net_rx_pkt_validate_l4_csum(pkt, &csum_valid)) {
                trace_e1000e_rx_metadata_l4_csum_validation_failed();
                goto func_exit;
            }
            if (!csum_valid) {
                *status_flags |= E1000_RXDEXT_STATERR_TCPE;
            }
            /* fall through */
        case ETH_L4_HDR_PROTO_TCP:
            *status_flags |= E1000_RXD_STAT_TCPCS;
            break;

        case ETH_L4_HDR_PROTO_UDP:
            *status_flags |= E1000_RXD_STAT_TCPCS | E1000_RXD_STAT_UDPCS;
            break;

        default:
            break;
        }
    } else {
        trace_e1000e_rx_metadata_l4_cso_disabled();
    }

func_exit:
    trace_e1000e_rx_metadata_status_flags(*status_flags);
    *status_flags = cpu_to_le32(*status_flags);
}

static inline void
igc_write_lgcy_rx_descr(IGCCore *core, struct e1000_rx_desc *desc,
                        struct NetRxPkt *pkt,
                        const E1000E_RSSInfo *rss_info,
                        uint16_t length)
{
    uint32_t status_flags;

    assert(!rss_info->enabled);

    memset(desc, 0, sizeof(*desc));
    desc->length = cpu_to_le16(length);
    igc_build_rx_metadata_common(core, pkt, pkt != NULL,
                                 &status_flags,
                                 &desc->special);

    desc->errors = (uint8_t) (le32_to_cpu(status_flags) >> 24);
    desc->status = (uint8_t) le32_to_cpu(status_flags);
}

static bool
igc_rx_ps_descriptor_split_always(IGCCore *core, const E1000ERingInfo *r)
{
    uint32_t desctyp = igc_rx_queue_desctyp_get(core, r);
    return desctyp == E1000_SRRCTL_DESCTYPE_HDR_SPLIT_ALWAYS;
}

static uint16_t
igc_rx_desc_get_packet_type(IGCCore *core, struct NetRxPkt *pkt, uint16_t etqf)
{
    uint16_t pkt_type;
    bool hasip4, hasip6;
    EthL4HdrProto l4hdr_proto;

    if (etqf < 8) {
        pkt_type = BIT(11) | etqf;
        return pkt_type;
    }

    net_rx_pkt_get_protocols(pkt, &hasip4, &hasip6, &l4hdr_proto);

    if (hasip6 && !(core->mac[RFCTL] & E1000_RFCTL_IPV6_DIS)) {
        eth_ip6_hdr_info *ip6hdr_info = net_rx_pkt_get_ip6_info(pkt);
        pkt_type = ip6hdr_info->has_ext_hdrs ? E1000_ADVRXD_PKT_IP6E :
                                               E1000_ADVRXD_PKT_IP6;
    } else if (hasip4) {
        pkt_type = E1000_ADVRXD_PKT_IP4;
    } else {
        pkt_type = 0;
    }

    switch (l4hdr_proto) {
    case ETH_L4_HDR_PROTO_TCP:
        pkt_type |= E1000_ADVRXD_PKT_TCP;
        break;
    case ETH_L4_HDR_PROTO_UDP:
        pkt_type |= E1000_ADVRXD_PKT_UDP;
        break;
    case ETH_L4_HDR_PROTO_SCTP:
        pkt_type |= E1000_ADVRXD_PKT_SCTP;
        break;
    default:
        break;
    }

    return pkt_type;
}

static inline void
igc_write_adv_rx_descr(IGCCore *core, union e1000_adv_rx_desc *desc,
                       struct NetRxPkt *pkt,
                       const E1000E_RSSInfo *rss_info, uint16_t etqf, bool ts,
                       uint16_t length)
{
    bool hasip4, hasip6;
    EthL4HdrProto l4hdr_proto;
    uint16_t rss_type = 0, pkt_type;
    bool eop = (pkt != NULL);
    uint32_t adv_desc_status_error = 0;
    memset(&desc->wb, 0, sizeof(desc->wb));

    desc->wb.upper.length = cpu_to_le16(length);
    igc_build_rx_metadata_common(core, pkt, eop,
                                 &desc->wb.upper.status_error,
                                 &desc->wb.upper.vlan);

    if (!eop) {
        return;
    }

    net_rx_pkt_get_protocols(pkt, &hasip4, &hasip6, &l4hdr_proto);

    if ((core->mac[RXCSUM] & E1000_RXCSUM_PCSD) != 0) {
        if (rss_info->enabled) {
            desc->wb.lower.hi_dword.rss = cpu_to_le32(rss_info->hash);
            rss_type = rss_info->type;
            trace_igb_rx_metadata_rss(desc->wb.lower.hi_dword.rss, rss_type);
        }
    } else if (hasip4) {
            adv_desc_status_error |= E1000_RXD_STAT_IPIDV;
            desc->wb.lower.hi_dword.csum_ip.ip_id =
                cpu_to_le16(net_rx_pkt_get_ip_id(pkt));
            trace_e1000e_rx_metadata_ip_id(
                desc->wb.lower.hi_dword.csum_ip.ip_id);
    }

    if (ts) {
        adv_desc_status_error |= BIT(16);
    }

    pkt_type = igc_rx_desc_get_packet_type(core, pkt, etqf);
    trace_e1000e_rx_metadata_pkt_type(pkt_type);
    desc->wb.lower.lo_dword.pkt_info = cpu_to_le16(rss_type | (pkt_type << 4));
    desc->wb.upper.status_error |= cpu_to_le32(adv_desc_status_error);
}

static inline void
igc_write_adv_ps_rx_descr(IGCCore *core,
                          union e1000_adv_rx_desc *desc,
                          struct NetRxPkt *pkt,
                          const E1000E_RSSInfo *rss_info,
                          const E1000ERingInfo *r,
                          uint16_t etqf,
                          bool ts,
                          IGCPacketRxDMAState *pdma_st)
{
    size_t pkt_len;
    uint16_t hdr_info = 0;

    if (pdma_st->do_ps) {
        pkt_len = pdma_st->bastate.written[1];
    } else {
        pkt_len = pdma_st->bastate.written[0] + pdma_st->bastate.written[1];
    }

    igc_write_adv_rx_descr(core, desc, pkt, rss_info, etqf, ts, pkt_len);

    hdr_info = (pdma_st->ps_desc_data.hdr_len << E1000_ADVRXD_HDR_LEN_OFFSET) &
               E1000_ADVRXD_ADV_HDR_LEN_MASK;
    hdr_info |= pdma_st->ps_desc_data.sph ? E1000_ADVRXD_HDR_SPH : 0;
    desc->wb.lower.lo_dword.hdr_info = cpu_to_le16(hdr_info);

    desc->wb.upper.status_error |= cpu_to_le32(
        pdma_st->ps_desc_data.hbo ? E1000_ADVRXD_ST_ERR_HBO_OFFSET : 0);
}

static inline void
igc_write_rx_descr(IGCCore *core,
                   union e1000_rx_desc_union *desc,
                   struct NetRxPkt *pkt,
                   const E1000E_RSSInfo *rss_info,
                   uint16_t etqf,
                   bool ts,
                   IGCPacketRxDMAState *pdma_st,
                   const E1000ERingInfo *r)
{
    if (igc_rx_use_legacy_descriptor(core)) {
        igc_write_lgcy_rx_descr(core, &desc->legacy, pkt, rss_info,
                                pdma_st->bastate.written[1]);
    } else if (igc_rx_use_ps_descriptor(core, r)) {
        igc_write_adv_ps_rx_descr(core, &desc->adv, pkt, rss_info, r, etqf, ts,
                                  pdma_st);
    } else {
        igc_write_adv_rx_descr(core, &desc->adv, pkt, rss_info,
                               etqf, ts, pdma_st->bastate.written[1]);
    }
}

static inline void
igc_pci_dma_write_rx_desc(IGCCore *core, PCIDevice *dev, dma_addr_t addr,
                          union e1000_rx_desc_union *desc, dma_addr_t len)
{
    if (igc_rx_use_legacy_descriptor(core)) {
        struct e1000_rx_desc *d = &desc->legacy;
        size_t offset = offsetof(struct e1000_rx_desc, status);
        uint8_t status = d->status;

        d->status &= ~E1000_RXD_STAT_DD;
        pci_dma_write(dev, addr, desc, len);

        if (status & E1000_RXD_STAT_DD) {
            d->status = status;
            pci_dma_write(dev, addr + offset, &status, sizeof(status));
        }
    } else {
        union e1000_adv_rx_desc *d = &desc->adv;
        size_t offset =
            offsetof(union e1000_adv_rx_desc, wb.upper.status_error);
        uint32_t status = d->wb.upper.status_error;

        d->wb.upper.status_error &= ~E1000_RXD_STAT_DD;
        pci_dma_write(dev, addr, desc, len);

        if (status & E1000_RXD_STAT_DD) {
            d->wb.upper.status_error = status;
            pci_dma_write(dev, addr + offset, &status, sizeof(status));
        }
    }
}

static void
igc_update_rx_stats(IGCCore *core, const E1000ERingInfo *rxi,
                    size_t pkt_size, size_t pkt_fcs_size)
{
    eth_pkt_types_e pkt_type = net_rx_pkt_get_packet_type(core->rx_pkt);
    e1000x_update_rx_total_stats(core->mac, pkt_type, pkt_size, pkt_fcs_size);
}

static inline bool
igc_rx_descr_threshold_hit(IGCCore *core, const E1000ERingInfo *rxi)
{
    return igc_ring_free_descr_num(core, rxi) ==
           ((core->mac[E1000_SRRCTL(rxi->idx) >> 2] >> 20) & 31) * 16;
}

static bool
igc_do_ps(IGCCore *core,
          const E1000ERingInfo *r,
          struct NetRxPkt *pkt,
          IGCPacketRxDMAState *pdma_st)
{
    bool hasip4, hasip6;
    EthL4HdrProto l4hdr_proto;
    bool fragment;
    bool split_always;
    size_t bheader_size;
    size_t total_pkt_len;

    if (!igc_rx_use_ps_descriptor(core, r)) {
        return false;
    }

    total_pkt_len = net_rx_pkt_get_total_len(pkt);
    bheader_size = igc_rxhdrbufsize(core, r);
    split_always = igc_rx_ps_descriptor_split_always(core, r);
    if (split_always && total_pkt_len <= bheader_size) {
        pdma_st->ps_hdr_len = total_pkt_len;
        pdma_st->ps_desc_data.hdr_len = total_pkt_len;
        return true;
    }

    net_rx_pkt_get_protocols(pkt, &hasip4, &hasip6, &l4hdr_proto);

    if (hasip4) {
        fragment = net_rx_pkt_get_ip4_info(pkt)->fragment;
    } else if (hasip6) {
        fragment = net_rx_pkt_get_ip6_info(pkt)->fragment;
    } else {
        pdma_st->ps_desc_data.hdr_len = bheader_size;
        goto header_not_handled;
    }

    if (fragment && (core->mac[RFCTL] & E1000_RFCTL_IPFRSP_DIS)) {
        pdma_st->ps_desc_data.hdr_len = bheader_size;
        goto header_not_handled;
    }

    /* no header splitting for SCTP */
    if (!fragment && (l4hdr_proto == ETH_L4_HDR_PROTO_UDP ||
                      l4hdr_proto == ETH_L4_HDR_PROTO_TCP)) {
        pdma_st->ps_hdr_len = net_rx_pkt_get_l5_hdr_offset(pkt);
    } else {
        pdma_st->ps_hdr_len = net_rx_pkt_get_l4_hdr_offset(pkt);
    }

    pdma_st->ps_desc_data.sph = true;
    pdma_st->ps_desc_data.hdr_len = pdma_st->ps_hdr_len;

    if (pdma_st->ps_hdr_len > bheader_size) {
        pdma_st->ps_desc_data.hbo = true;
        goto header_not_handled;
    }

    return true;

header_not_handled:
    if (split_always) {
        pdma_st->ps_hdr_len = bheader_size;
        return true;
    }

    return false;
}

static void
igc_truncate_to_descriptor_size(IGCPacketRxDMAState *pdma_st, size_t *size)
{
    if (pdma_st->do_ps && pdma_st->is_first) {
        if (*size > pdma_st->rx_desc_packet_buf_size + pdma_st->ps_hdr_len) {
            *size = pdma_st->rx_desc_packet_buf_size + pdma_st->ps_hdr_len;
        }
    } else {
        if (*size > pdma_st->rx_desc_packet_buf_size) {
            *size = pdma_st->rx_desc_packet_buf_size;
        }
    }
}

static inline void
igc_write_hdr_frag_to_rx_buffers(IGCCore *core,
                                 PCIDevice *d,
                                 IGCPacketRxDMAState *pdma_st,
                                 const char *data,
                                 dma_addr_t data_len)
{
    assert(data_len <= pdma_st->rx_desc_header_buf_size -
                       pdma_st->bastate.written[0]);
    pci_dma_write(d,
                  pdma_st->ba[0] + pdma_st->bastate.written[0],
                  data, data_len);
    pdma_st->bastate.written[0] += data_len;
    pdma_st->bastate.cur_idx = 1;
}

static void
igc_write_header_to_rx_buffers(IGCCore *core,
                               struct NetRxPkt *pkt,
                               PCIDevice *d,
                               IGCPacketRxDMAState *pdma_st,
                               size_t *copy_size)
{
    size_t iov_copy;
    size_t ps_hdr_copied = 0;

    if (!pdma_st->is_first) {
        /* Leave buffer 0 of each descriptor except first */
        /* empty                                          */
        pdma_st->bastate.cur_idx = 1;
        return;
    }

    do {
        iov_copy = MIN(pdma_st->ps_hdr_len - ps_hdr_copied,
                       pdma_st->iov->iov_len - pdma_st->iov_ofs);

        igc_write_hdr_frag_to_rx_buffers(core, d, pdma_st,
                                         pdma_st->iov->iov_base,
                                         iov_copy);

        *copy_size -= iov_copy;
        ps_hdr_copied += iov_copy;

        pdma_st->iov_ofs += iov_copy;
        if (pdma_st->iov_ofs == pdma_st->iov->iov_len) {
            pdma_st->iov++;
            pdma_st->iov_ofs = 0;
        }
    } while (ps_hdr_copied < pdma_st->ps_hdr_len);

    pdma_st->is_first = false;
}

static void
igc_write_payload_frag_to_rx_buffers(IGCCore *core,
                                     PCIDevice *d,
                                     IGCPacketRxDMAState *pdma_st,
                                     const char *data,
                                     dma_addr_t data_len)
{
    while (data_len > 0) {
        assert(pdma_st->bastate.cur_idx < IGB_MAX_PS_BUFFERS);

        uint32_t cur_buf_bytes_left =
            pdma_st->rx_desc_packet_buf_size -
            pdma_st->bastate.written[pdma_st->bastate.cur_idx];
        uint32_t bytes_to_write = MIN(data_len, cur_buf_bytes_left);

        trace_igb_rx_desc_buff_write(
            pdma_st->bastate.cur_idx,
            pdma_st->ba[pdma_st->bastate.cur_idx],
            pdma_st->bastate.written[pdma_st->bastate.cur_idx],
            data,
            bytes_to_write);

        pci_dma_write(d,
                      pdma_st->ba[pdma_st->bastate.cur_idx] +
                      pdma_st->bastate.written[pdma_st->bastate.cur_idx],
                      data, bytes_to_write);

        pdma_st->bastate.written[pdma_st->bastate.cur_idx] += bytes_to_write;
        data += bytes_to_write;
        data_len -= bytes_to_write;

        if (pdma_st->bastate.written[pdma_st->bastate.cur_idx] ==
            pdma_st->rx_desc_packet_buf_size) {
            pdma_st->bastate.cur_idx++;
        }
    }
}

static void
igc_write_payload_to_rx_buffers(IGCCore *core,
                                struct NetRxPkt *pkt,
                                PCIDevice *d,
                                IGCPacketRxDMAState *pdma_st,
                                size_t *copy_size)
{
    static const uint32_t fcs_pad;
    size_t iov_copy;

    /* Copy packet payload */
    while (*copy_size) {
        iov_copy = MIN(*copy_size, pdma_st->iov->iov_len - pdma_st->iov_ofs);
        igc_write_payload_frag_to_rx_buffers(core, d,
                                             pdma_st,
                                             pdma_st->iov->iov_base +
                                             pdma_st->iov_ofs,
                                             iov_copy);

        *copy_size -= iov_copy;
        pdma_st->iov_ofs += iov_copy;
        if (pdma_st->iov_ofs == pdma_st->iov->iov_len) {
            pdma_st->iov++;
            pdma_st->iov_ofs = 0;
        }
    }

    if (pdma_st->desc_offset + pdma_st->desc_size >= pdma_st->total_size) {
        /* Simulate FCS checksum presence in the last descriptor */
        igc_write_payload_frag_to_rx_buffers(core, d,
                                             pdma_st,
                                             (const char *) &fcs_pad,
                                             e1000x_fcs_len(core->mac));
    }
}

static void
igc_write_to_rx_buffers(IGCCore *core,
                        struct NetRxPkt *pkt,
                        PCIDevice *d,
                        IGCPacketRxDMAState *pdma_st)
{
    size_t copy_size;

    if (!(pdma_st->ba)[1] || (pdma_st->do_ps && !(pdma_st->ba[0]))) {
        /* as per intel docs; skip descriptors with null buf addr */
        trace_e1000e_rx_null_descriptor();
        return;
    }

    if (pdma_st->desc_offset >= pdma_st->size) {
        return;
    }

    pdma_st->desc_size = pdma_st->total_size - pdma_st->desc_offset;
    igc_truncate_to_descriptor_size(pdma_st, &pdma_st->desc_size);
    copy_size = pdma_st->size - pdma_st->desc_offset;
    igc_truncate_to_descriptor_size(pdma_st, &copy_size);

    /* For PS mode copy the packet header first */
    if (pdma_st->do_ps) {
        igc_write_header_to_rx_buffers(core, pkt, d, pdma_st, &copy_size);
    } else {
        pdma_st->bastate.cur_idx = 1;
    }

    igc_write_payload_to_rx_buffers(core, pkt, d, pdma_st, &copy_size);
}

static void
igc_write_packet_to_guest(IGCCore *core, struct NetRxPkt *pkt,
                          const E1000E_RxRing *rxr,
                          const E1000E_RSSInfo *rss_info,
                          uint16_t etqf, bool ts)
{
    PCIDevice *d;
    dma_addr_t base;
    union e1000_rx_desc_union desc;
    const E1000ERingInfo *rxi;
    size_t rx_desc_len;

    IGCPacketRxDMAState pdma_st = {0};
    pdma_st.is_first = true;
    pdma_st.size = net_rx_pkt_get_total_len(pkt);
    pdma_st.total_size = pdma_st.size + e1000x_fcs_len(core->mac);

    rxi = rxr->i;
    rx_desc_len = core->rx_desc_len;
    pdma_st.rx_desc_packet_buf_size = igc_rxbufsize(core, rxi);
    pdma_st.rx_desc_header_buf_size = igc_rxhdrbufsize(core, rxi);
    pdma_st.iov = net_rx_pkt_get_iovec(pkt);
    d = core->owner;

    pdma_st.do_ps = igc_do_ps(core, rxi, pkt, &pdma_st);

    do {
        memset(&pdma_st.bastate, 0, sizeof(IGBBAState));
        bool is_last = false;

        if (igc_ring_empty(core, rxi)) {
            return;
        }

        base = igc_ring_head_descr(core, rxi);
        pci_dma_read(d, base, &desc, rx_desc_len);
        trace_e1000e_rx_descr(rxi->idx, base, rx_desc_len);

        igc_read_rx_descr(core, &desc, &pdma_st, rxi);

        igc_write_to_rx_buffers(core, pkt, d, &pdma_st);
        pdma_st.desc_offset += pdma_st.desc_size;
        if (pdma_st.desc_offset >= pdma_st.total_size) {
            is_last = true;
        }

        igc_write_rx_descr(core, &desc,
                           is_last ? pkt : NULL,
                           rss_info,
                           etqf, ts,
                           &pdma_st,
                           rxi);
        igc_pci_dma_write_rx_desc(core, d, base, &desc, rx_desc_len);
        igc_ring_advance(core, rxi, rx_desc_len / E1000_MIN_RX_DESC_LEN);
    } while (pdma_st.desc_offset < pdma_st.total_size);

    igc_update_rx_stats(core, rxi, pdma_st.size, pdma_st.total_size);
}

static bool
igc_rx_strip_vlan(IGCCore *core, const E1000ERingInfo *rxi)
{
    return e1000x_vlan_enabled(core->mac);
}

static inline void
igc_rx_fix_l4_csum(IGCCore *core, struct NetRxPkt *pkt)
{
    struct virtio_net_hdr *vhdr = net_rx_pkt_get_vhdr(pkt);

    if (vhdr->flags & VIRTIO_NET_HDR_F_NEEDS_CSUM) {
        net_rx_pkt_fix_l4_csum(pkt);
    }
}

ssize_t
igc_receive_iov(IGCCore *core, const struct iovec *iov, int iovcnt)
{
    return igc_receive_internal(core, iov, iovcnt, core->has_vnet, NULL);
}

static ssize_t
igc_receive_internal(IGCCore *core, const struct iovec *iov, int iovcnt,
                     bool has_vnet, bool *external_tx)
{
    uint16_t queues = 0;
    uint32_t causes = 0;
    uint32_t ecauses = 0;
    union {
        L2Header l2_header;
        uint8_t octets[ETH_ZLEN];
    } buf;
    struct iovec min_iov;
    size_t size, orig_size;
    size_t iov_ofs = 0;
    E1000E_RxRing rxr;
    E1000E_RSSInfo rss_info;
    uint16_t etqf;
    bool ts;
    size_t total_size;
    int strip_vlan_index;
    int i;

    trace_e1000e_rx_receive_iov(iovcnt);

    if (external_tx) {
        *external_tx = true;
    }

    if (!e1000x_hw_rx_enabled(core->mac)) {
        return -1;
    }

    /* Pull virtio header in */
    if (has_vnet) {
        net_rx_pkt_set_vhdr_iovec(core->rx_pkt, iov, iovcnt);
        iov_ofs = sizeof(struct virtio_net_hdr);
    } else {
        net_rx_pkt_unset_vhdr(core->rx_pkt);
    }

    orig_size = iov_size(iov, iovcnt);
    size = orig_size - iov_ofs;

    /* Pad to minimum Ethernet frame length */
    if (size < sizeof(buf)) {
        iov_to_buf(iov, iovcnt, iov_ofs, &buf, size);
        memset(&buf.octets[size], 0, sizeof(buf) - size);
        e1000x_inc_reg_if_not_full(core->mac, RUC);
        min_iov.iov_base = &buf;
        min_iov.iov_len = size = sizeof(buf);
        iovcnt = 1;
        iov = &min_iov;
        iov_ofs = 0;
    } else {
        iov_to_buf(iov, iovcnt, iov_ofs, &buf, sizeof(buf.l2_header));
    }

    net_rx_pkt_set_packet_type(core->rx_pkt,
                               get_eth_packet_type(&buf.l2_header.eth));
    net_rx_pkt_set_protocols(core->rx_pkt, iov, iovcnt, iov_ofs);

    queues = igc_receive_assign(core, iov, iovcnt, iov_ofs,
                                &buf.l2_header, size,
                                &rss_info, &etqf, &ts, external_tx);
    if (!queues) {
        trace_e1000e_rx_flt_dropped();
        return orig_size;
    }

    for (i = 0; i < IGC_NUM_QUEUES; i++) {
        if (!(queues & BIT(i)) ||
            !(core->mac[RXDCTL0 + (i * 16)] & E1000_RXDCTL_QUEUE_ENABLE)) {
            continue;
        }

        igc_rx_ring_init(core, &rxr, i);

        if (!igc_rx_strip_vlan(core, rxr.i)) {
            strip_vlan_index = -1;
        } else if (core->mac[CTRL_EXT] & BIT(26)) {
            strip_vlan_index = 1;
        } else {
            strip_vlan_index = 0;
        }

        net_rx_pkt_attach_iovec_ex(core->rx_pkt, iov, iovcnt, iov_ofs,
                                   strip_vlan_index,
                                   core->mac[VET] & 0xffff,
                                   core->mac[VET] >> 16);

        total_size = net_rx_pkt_get_total_len(core->rx_pkt) +
            e1000x_fcs_len(core->mac);

        if (!igc_has_rxbufs(core, rxr.i, total_size)) {
            causes |= E1000_ICS_RXO;
            trace_e1000e_rx_not_written_to_guest(rxr.i->idx);
            continue;
        }

        causes |= E1000_ICR_RXDW;

        igc_rx_fix_l4_csum(core, core->rx_pkt);
        igc_write_packet_to_guest(core, core->rx_pkt, &rxr, &rss_info, etqf, ts);

        /* Check if receive descriptor minimum threshold hit */
        if (igc_rx_descr_threshold_hit(core, rxr.i)) {
            causes |= E1000_ICS_RXDMT0;
        }

        ecauses |= igc_rx_wb_eic(core, rxr.i->idx);

        trace_e1000e_rx_written_to_guest(rxr.i->idx);
    }

    trace_e1000e_rx_interrupt_set(causes);
    igc_raise_interrupts(core, EICR, ecauses);
    igc_raise_interrupts(core, ICR, causes);

    return orig_size;
}

static inline bool
igc_have_autoneg(IGCCore *core)
{
    return core->phy[MII_BMCR] & MII_BMCR_AUTOEN;
}

static void igc_update_flowctl_status(IGCCore *core)
{
    if (igc_have_autoneg(core) && core->phy[MII_BMSR] & MII_BMSR_AN_COMP) {
        trace_e1000e_link_autoneg_flowctl(true);
        core->mac[CTRL] |= E1000_CTRL_TFCE | E1000_CTRL_RFCE;
    } else {
        trace_e1000e_link_autoneg_flowctl(false);
    }
}

static inline void
igc_link_down(IGCCore *core)
{
    e1000x_update_regs_on_link_down(core->mac, core->phy);
    igc_update_flowctl_status(core);
}

static inline void
igc_set_phy_ctrl(IGCCore *core, uint16_t val)
{
    /* bits 0-5 reserved; MII_BMCR_[ANRESTART,RESET] are self clearing */
    core->phy[MII_BMCR] = val & ~(0x3f | MII_BMCR_RESET | MII_BMCR_ANRESTART);

    if ((val & MII_BMCR_ANRESTART) && igc_have_autoneg(core)) {
        e1000x_restart_autoneg(core->mac, core->phy, core->autoneg_timer);
    }
}

void igc_core_set_link_status(IGCCore *core)
{
    NetClientState *nc = qemu_get_queue(core->owner_nic);
    uint32_t old_status = core->mac[STATUS];

    trace_e1000e_link_status_changed(nc->link_down ? false : true);

    if (nc->link_down) {
        e1000x_update_regs_on_link_down(core->mac, core->phy);
    } else {
        if (igc_have_autoneg(core) &&
            !(core->phy[MII_BMSR] & MII_BMSR_AN_COMP)) {
            e1000x_restart_autoneg(core->mac, core->phy,
                                   core->autoneg_timer);
        } else {
            e1000x_update_regs_on_link_up(core->mac, core->phy);
            igc_start_recv(core);
        }
    }

    if (core->mac[STATUS] != old_status) {
        igc_raise_interrupts(core, ICR, E1000_ICR_LSC);
    }
}

static void
igc_set_ctrl(IGCCore *core, int index, uint32_t val)
{
    trace_e1000e_core_ctrl_write(index, val);

    /* RST and DEV_RST are self clearing */
    core->mac[CTRL] = val & ~(E1000_CTRL_RST | IGC_CTRL_DEV_RST);
    core->mac[CTRL_DUP] = core->mac[CTRL];

    trace_e1000e_link_set_params(
        !!(val & E1000_CTRL_ASDE),
        (val & E1000_CTRL_SPD_SEL) >> E1000_CTRL_SPD_SHIFT,
        !!(val & E1000_CTRL_FRCSPD),
        !!(val & E1000_CTRL_FRCDPX),
        !!(val & E1000_CTRL_RFCE),
        !!(val & E1000_CTRL_TFCE));

    if (val & (E1000_CTRL_RST | IGC_CTRL_DEV_RST)) {
        trace_e1000e_core_ctrl_sw_reset();
        igc_reset(core, true);
    }

    if (val & E1000_CTRL_PHY_RST) {
        trace_e1000e_core_ctrl_phy_reset();
        core->mac[STATUS] |= E1000_STATUS_PHYRA;
        core->mac[IGC_I225_PHPM] |= IGC_PHPM_RST_COMPL;
    }
}

static void
igc_set_rfctl(IGCCore *core, int index, uint32_t val)
{
    trace_e1000e_rx_set_rfctl(val);

    if (!(val & E1000_RFCTL_ISCSI_DIS)) {
        trace_e1000e_wrn_iscsi_filtering_not_supported();
    }

    if (!(val & E1000_RFCTL_NFSW_DIS)) {
        trace_e1000e_wrn_nfsw_filtering_not_supported();
    }

    if (!(val & E1000_RFCTL_NFSR_DIS)) {
        trace_e1000e_wrn_nfsr_filtering_not_supported();
    }

    core->mac[RFCTL] = val;
}

static void
igc_calc_rxdesclen(IGCCore *core)
{
    if (igc_rx_use_legacy_descriptor(core)) {
        core->rx_desc_len = sizeof(struct e1000_rx_desc);
    } else {
        core->rx_desc_len = sizeof(union e1000_adv_rx_desc);
    }
    trace_e1000e_rx_desc_len(core->rx_desc_len);
}

static void
igc_set_rx_control(IGCCore *core, int index, uint32_t val)
{
    core->mac[RCTL] = val;
    trace_e1000e_rx_set_rctl(core->mac[RCTL]);

    if (val & E1000_RCTL_DTYP_MASK) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "igb: RCTL.DTYP must be zero for compatibility");
    }

    if (val & E1000_RCTL_EN) {
        igc_calc_rxdesclen(core);
        igc_start_recv(core);
    }
}

static inline bool
igc_postpone_interrupt(IGCIntrDelayTimer *timer)
{
    if (timer->running) {
        trace_e1000e_irq_postponed_by_xitr(timer->delay_reg << 2);

        return true;
    }

    if (timer->core->mac[timer->delay_reg] != 0) {
        igc_intrmgr_rearm_timer(timer);
    }

    return false;
}

static inline bool
igc_eitr_should_postpone(IGCCore *core, int idx)
{
    return igc_postpone_interrupt(&core->eitr[idx]);
}

static void igc_send_msix(IGCCore *core, uint32_t causes)
{
    int vector;

    for (vector = 0; vector < IGC_INTR_NUM; ++vector) {
        if ((causes & BIT(vector)) && !igc_eitr_should_postpone(core, vector)) {

            trace_e1000e_irq_msix_notify_vec(vector);
            igc_msix_notify(core, vector);
        }
    }
}

static inline void
igc_fix_icr_asserted(IGCCore *core)
{
    core->mac[ICR] &= ~E1000_ICR_ASSERTED;
    if (core->mac[ICR]) {
        core->mac[ICR] |= E1000_ICR_ASSERTED;
    }

    trace_e1000e_irq_fix_icr_asserted(core->mac[ICR]);
}

static void igc_raise_interrupts(IGCCore *core, size_t index, uint32_t causes)
{
    uint32_t old_causes = core->mac[ICR] & core->mac[IMS];
    uint32_t old_ecauses = core->mac[EICR] & core->mac[EIMS];
    uint32_t raised_causes;
    uint32_t raised_ecauses;
    uint32_t int_alloc;

    trace_e1000e_irq_set(index << 2,
                         core->mac[index], core->mac[index] | causes);

    core->mac[index] |= causes;

    if (core->mac[GPIE] & E1000_GPIE_MSIX_MODE) {
        raised_causes = core->mac[ICR] & core->mac[IMS] & ~old_causes;

        if (raised_causes & E1000_ICR_DRSTA) {
            int_alloc = core->mac[IVAR_MISC] & 0xff;
            if (int_alloc & E1000_IVAR_VALID) {
                core->mac[EICR] |= BIT(int_alloc & 0x1f);
            }
        }
        /* Check if other bits (excluding the TCP Timer) are enabled. */
        if (raised_causes & ~E1000_ICR_DRSTA) {
            int_alloc = (core->mac[IVAR_MISC] >> 8) & 0xff;
            if (int_alloc & E1000_IVAR_VALID) {
                core->mac[EICR] |= BIT(int_alloc & 0x1f);
            }
        }

        raised_ecauses = core->mac[EICR] & core->mac[EIMS] & ~old_ecauses;
        if (!raised_ecauses) {
            return;
        }

        igc_send_msix(core, raised_ecauses);
    } else {
        igc_fix_icr_asserted(core);

        raised_causes = core->mac[ICR] & core->mac[IMS] & ~old_causes;
        if (!raised_causes) {
            return;
        }

        core->mac[EICR] |= (raised_causes & E1000_ICR_DRSTA) | E1000_EICR_OTHER;

        if (msix_enabled(core->owner)) {
            trace_e1000e_irq_msix_notify_vec(0);
            msix_notify(core->owner, 0);
        } else if (msi_enabled(core->owner)) {
            trace_e1000e_irq_msi_notify(raised_causes);
            msi_notify(core->owner, 0);
        } else {
            igc_raise_legacy_irq(core);
        }
    }
}

static void igc_lower_interrupts(IGCCore *core, size_t index, uint32_t causes)
{
    trace_e1000e_irq_clear(index << 2,
                           core->mac[index], core->mac[index] & ~causes);

    core->mac[index] &= ~causes;

    trace_e1000e_irq_pending_interrupts(core->mac[ICR] & core->mac[IMS],
                                        core->mac[ICR], core->mac[IMS]);

    if (!(core->mac[ICR] & core->mac[IMS]) &&
        !(core->mac[GPIE] & E1000_GPIE_MSIX_MODE)) {
        core->mac[EICR] &= ~E1000_EICR_OTHER;

        if (!msix_enabled(core->owner) && !msi_enabled(core->owner)) {
            igc_lower_legacy_irq(core);
        }
    }
}

static void igc_set_eics(IGCCore *core, int index, uint32_t val)
{
    bool msix = !!(core->mac[GPIE] & E1000_GPIE_MSIX_MODE);
    uint32_t mask = msix ? E1000_EICR_MSIX_MASK : E1000_EICR_LEGACY_MASK;

    trace_igb_irq_write_eics(val, msix);
    igc_raise_interrupts(core, EICR, val & mask);
}

static void igc_set_eims(IGCCore *core, int index, uint32_t val)
{
    bool msix = !!(core->mac[GPIE] & E1000_GPIE_MSIX_MODE);
    uint32_t mask = msix ? E1000_EICR_MSIX_MASK : E1000_EICR_LEGACY_MASK;

    trace_igb_irq_write_eims(val, msix);
    igc_raise_interrupts(core, EIMS, val & mask);
}

static void igc_w1c(IGCCore *core, int index, uint32_t val)
{
    core->mac[index] &= ~val;
}

static void igc_set_eimc(IGCCore *core, int index, uint32_t val)
{
    bool msix = !!(core->mac[GPIE] & E1000_GPIE_MSIX_MODE);
    uint32_t mask = msix ? E1000_EICR_MSIX_MASK : E1000_EICR_LEGACY_MASK;

    trace_igb_irq_write_eimc(val, msix);

    /* Interrupts are disabled via a write to EIMC and reflected in EIMS. */
    igc_lower_interrupts(core, EIMS, val & mask);
}

static void igc_set_eiac(IGCCore *core, int index, uint32_t val)
{
    bool msix = !!(core->mac[GPIE] & E1000_GPIE_MSIX_MODE);

    if (msix) {
        trace_igb_irq_write_eiac(val);

        /*
         * TODO: When using IOV, the bits that correspond to MSI-X vectors
         * that are assigned to a VF are read-only.
         */
        core->mac[EIAC] |= (val & E1000_EICR_MSIX_MASK);
    }
}

static void igc_set_eiam(IGCCore *core, int index, uint32_t val)
{
    bool msix = !!(core->mac[GPIE] & E1000_GPIE_MSIX_MODE);

    /*
     * TODO: When using IOV, the bits that correspond to MSI-X vectors that
     * are assigned to a VF are read-only.
     */
    core->mac[EIAM] |=
        ~(val & (msix ? E1000_EICR_MSIX_MASK : E1000_EICR_LEGACY_MASK));

    trace_igb_irq_write_eiam(val, msix);
}

static void igc_set_eicr(IGCCore *core, int index, uint32_t val)
{
    bool msix = !!(core->mac[GPIE] & E1000_GPIE_MSIX_MODE);

    /*
     * TODO: In IOV mode, only bit zero of this vector is available for the PF
     * function.
     */
    uint32_t mask = msix ? E1000_EICR_MSIX_MASK : E1000_EICR_LEGACY_MASK;

    trace_igb_irq_write_eicr(val, msix);
    igc_lower_interrupts(core, EICR, val & mask);
}

static inline void
igc_autoneg_timer(void *opaque)
{
    IGCCore *core = opaque;
    if (!qemu_get_queue(core->owner_nic)->link_down) {
        e1000x_update_regs_on_autoneg_done(core->mac, core->phy);
        igc_start_recv(core);

        igc_update_flowctl_status(core);
        /* signal link status change to the guest */
        igc_raise_interrupts(core, ICR, E1000_ICR_LSC);
    }
}

static inline uint16_t
igc_get_reg_index_with_offset(const uint16_t *mac_reg_access, hwaddr addr)
{
    uint16_t index = (addr & 0x1ffff) >> 2;
    return index + (mac_reg_access[index] & 0xfffe);
}

/*
 * The internal GPY PHY: the IEEE clause 22 registers, the MMD access pair
 * (13/14) through which the drivers reach the 2.5G auto-negotiation
 * registers in MMD 7, and vendor registers that read as stored.
 */
static const char igc_phy_regcap[MAX_PHY_REG_ADDRESS + 1] = {
    [MII_BMCR]                   = PHY_RW,
    [MII_BMSR]                   = PHY_R,
    [MII_PHYID1]                 = PHY_R,
    [MII_PHYID2]                 = PHY_R,
    [MII_ANAR]                   = PHY_RW,
    [MII_ANLPAR]                 = PHY_R,
    [MII_ANER]                   = PHY_R,
    [MII_ANNP]                   = PHY_RW,
    [MII_ANLPRNP]                = PHY_R,
    [MII_CTRL1000]               = PHY_RW,
    [MII_STAT1000]               = PHY_R,
    [IGC_PHY_MMDAC]              = PHY_RW,
    [IGC_PHY_MMDAAD]             = PHY_RW,
    [MII_EXTSTAT]                = PHY_R,
    [16 ... 29]                  = PHY_RW,
    [IGC_PHY_GPHY_VERSION]       = PHY_R,
    [31]                         = PHY_RW,
};

static uint16_t *igc_mmd_reg(IGCCore *core)
{
    uint16_t devad = core->phy[IGC_PHY_MMDAC] & IGC_MMDAC_DEVAD_MASK;

    if (devad == IGC_MMD_AN && core->mmd_addr < IGC_MMD_AN_REGS) {
        return &core->mmd_an[core->mmd_addr];
    }
    return NULL;
}

static uint16_t
igc_phy_reg_read(IGCCore *core, uint32_t addr)
{
    if (addr == IGC_PHY_MMDAAD) {
        uint16_t *reg;

        if ((core->phy[IGC_PHY_MMDAC] & IGC_MMDAC_FUNC_MASK) ==
            IGC_MMDAC_FUNC_ADDR) {
            return core->mmd_addr;
        }
        reg = igc_mmd_reg(core);
        trace_igc_mmd_read(core->phy[IGC_PHY_MMDAC] & IGC_MMDAC_DEVAD_MASK,
                           core->mmd_addr, reg ? *reg : 0);
        return reg ? *reg : 0;
    }
    return core->phy[addr];
}

static void
igc_phy_reg_write(IGCCore *core, uint32_t addr, uint16_t data)
{
    assert(addr <= MAX_PHY_REG_ADDRESS);

    if (addr == MII_BMCR) {
        igc_set_phy_ctrl(core, data);
    } else if (addr == IGC_PHY_MMDAAD) {
        uint16_t *reg;

        if ((core->phy[IGC_PHY_MMDAC] & IGC_MMDAC_FUNC_MASK) ==
            IGC_MMDAC_FUNC_ADDR) {
            core->mmd_addr = data;
            return;
        }
        trace_igc_mmd_write(core->phy[IGC_PHY_MMDAC] & IGC_MMDAC_DEVAD_MASK,
                            core->mmd_addr, data);
        reg = igc_mmd_reg(core);
        if (reg && core->mmd_addr == IGC_MMD_AN_MGBT_CTRL) {
            *reg = data;
        }
    } else {
        core->phy[addr] = data;
    }
}

static void
igc_set_mdic(IGCCore *core, int index, uint32_t val)
{
    uint32_t data = val & E1000_MDIC_DATA_MASK;
    uint32_t addr = ((val & E1000_MDIC_REG_MASK) >> E1000_MDIC_REG_SHIFT);

    /*
     * The internal PHY answers at any MDIO address; Linux and the BSDs
     * address it as 0.
     */
    if (val & E1000_MDIC_OP_READ) {
        if (!(igc_phy_regcap[addr] & PHY_R)) {
            trace_igb_core_mdic_read_unhandled(addr);
            val |= E1000_MDIC_ERROR;
        } else {
            val = (val ^ data) | igc_phy_reg_read(core, addr);
            trace_igb_core_mdic_read(addr, val);
        }
    } else if (val & E1000_MDIC_OP_WRITE) {
        if (!(igc_phy_regcap[addr] & PHY_W)) {
            trace_igb_core_mdic_write_unhandled(addr);
            val |= E1000_MDIC_ERROR;
        } else {
            trace_igb_core_mdic_write(addr, data);
            igc_phy_reg_write(core, addr, data);
        }
    }
    core->mac[MDIC] = val | E1000_MDIC_READY;

    if (val & E1000_MDIC_INT_EN) {
        igc_raise_interrupts(core, ICR, E1000_ICR_MDAC);
    }
}

static void
igc_set_rdt(IGCCore *core, int index, uint32_t val)
{
    core->mac[index] = val & 0xffff;
    trace_e1000e_rx_set_rdt(igc_mq_queue_idx(RDT0, index), val);
    igc_start_recv(core);
}

static void
igc_set_status(IGCCore *core, int index, uint32_t val)
{
    if ((val & E1000_STATUS_PHYRA) == 0) {
        core->mac[index] &= ~E1000_STATUS_PHYRA;
    }
}

static void
igc_set_ctrlext(IGCCore *core, int index, uint32_t val)
{
    trace_igb_link_set_ext_params(!!(val & E1000_CTRL_EXT_ASDCHK),
                                  !!(val & E1000_CTRL_EXT_SPD_BYPS),
                                  !!(val & E1000_CTRL_EXT_PFRSTD));

    /* Zero self-clearing bits */
    val &= ~(E1000_CTRL_EXT_ASDCHK | E1000_CTRL_EXT_EE_RST);
    core->mac[CTRL_EXT] = val;

}

static void
igc_set_pbaclr(IGCCore *core, int index, uint32_t val)
{
    int i;

    core->mac[PBACLR] = val & E1000_PBACLR_VALID_MASK;

    if (!msix_enabled(core->owner)) {
        return;
    }

    for (i = 0; i < IGC_INTR_NUM; i++) {
        if (core->mac[PBACLR] & BIT(i)) {
            msix_clr_pending(core->owner, i);
        }
    }
}

static void
igc_set_fcrth(IGCCore *core, int index, uint32_t val)
{
    core->mac[FCRTH] = val & 0xFFF8;
}

static void
igc_set_fcrtl(IGCCore *core, int index, uint32_t val)
{
    core->mac[FCRTL] = val & 0x8000FFF8;
}

#define IGC_LOW_BITS_SET_FUNC(num)                             \
    static void                                                \
    igc_set_##num##bit(IGCCore *core, int index, uint32_t val) \
    {                                                          \
        core->mac[index] = val & (BIT(num) - 1);               \
    }

IGC_LOW_BITS_SET_FUNC(4)
IGC_LOW_BITS_SET_FUNC(13)
IGC_LOW_BITS_SET_FUNC(16)

static void
igc_set_dlen(IGCCore *core, int index, uint32_t val)
{
    core->mac[index] = val & 0xffff0;
}

static void
igc_set_dbal(IGCCore *core, int index, uint32_t val)
{
    core->mac[index] = val & E1000_XDBAL_MASK;
}

static void
igc_set_tdt(IGCCore *core, int index, uint32_t val)
{
    IGC_TxRing txr;
    int qn = igc_mq_queue_idx(TDT0, index);

    core->mac[index] = val & 0xffff;

    igc_tx_ring_init(core, &txr, qn);
    igc_start_xmit(core, &txr);
}

static void
igc_set_ics(IGCCore *core, int index, uint32_t val)
{
    trace_e1000e_irq_write_ics(val);
    igc_raise_interrupts(core, ICR, val);
}

static void
igc_set_imc(IGCCore *core, int index, uint32_t val)
{
    trace_e1000e_irq_ims_clear_set_imc(val);
    igc_lower_interrupts(core, IMS, val);
}

static void
igc_set_ims(IGCCore *core, int index, uint32_t val)
{
    igc_raise_interrupts(core, IMS, val & 0x77D4FBFD);
}

static void igc_nsicr(IGCCore *core)
{
    /*
     * If GPIE.NSICR = 0, then the clear of IMS will occur only if at
     * least one bit is set in the IMS and there is a true interrupt as
     * reflected in ICR.INTA.
     */
    if ((core->mac[GPIE] & E1000_GPIE_NSICR) ||
        (core->mac[IMS] && (core->mac[ICR] & E1000_ICR_INT_ASSERTED))) {
        igc_lower_interrupts(core, IMS, core->mac[IAM]);
    }
}

static void igc_set_icr(IGCCore *core, int index, uint32_t val)
{
    igc_nsicr(core);
    igc_lower_interrupts(core, ICR, val);
}

static uint32_t
igc_mac_readreg(IGCCore *core, int index)
{
    return core->mac[index];
}

static uint32_t
igc_mac_ics_read(IGCCore *core, int index)
{
    trace_e1000e_irq_read_ics(core->mac[ICS]);
    return core->mac[ICS];
}

static uint32_t
igc_mac_ims_read(IGCCore *core, int index)
{
    trace_e1000e_irq_read_ims(core->mac[IMS]);
    return core->mac[IMS];
}

static uint32_t
igc_mac_swsm_read(IGCCore *core, int index)
{
    uint32_t val = core->mac[SWSM];
    core->mac[SWSM] = val | E1000_SWSM_SMBI;
    return val;
}

static uint32_t
igc_mac_eitr_read(IGCCore *core, int index)
{
    return core->eitr_guest_value[index - EITR0];
}

static uint32_t
igc_mac_icr_read(IGCCore *core, int index)
{
    uint32_t ret = core->mac[ICR];

    if (core->mac[GPIE] & E1000_GPIE_NSICR) {
        trace_igb_irq_icr_clear_gpie_nsicr();
        igc_lower_interrupts(core, ICR, 0xffffffff);
    } else if (core->mac[IMS] == 0) {
        trace_e1000e_irq_icr_clear_zero_ims();
        igc_lower_interrupts(core, ICR, 0xffffffff);
    } else if (core->mac[ICR] & E1000_ICR_INT_ASSERTED) {
        igc_lower_interrupts(core, ICR, 0xffffffff);
    } else if (!msix_enabled(core->owner)) {
        trace_e1000e_irq_icr_clear_nonmsix_icr_read();
        igc_lower_interrupts(core, ICR, 0xffffffff);
    }

    igc_nsicr(core);
    return ret;
}

static uint32_t
igc_mac_read_clr4(IGCCore *core, int index)
{
    uint32_t ret = core->mac[index];

    core->mac[index] = 0;
    return ret;
}

static uint32_t
igc_mac_read_clr8(IGCCore *core, int index)
{
    uint32_t ret = core->mac[index];

    core->mac[index] = 0;
    core->mac[index - 1] = 0;
    return ret;
}

static uint32_t
igc_get_ctrl(IGCCore *core, int index)
{
    uint32_t val = core->mac[CTRL];

    trace_e1000e_link_read_params(
        !!(val & E1000_CTRL_ASDE),
        (val & E1000_CTRL_SPD_SEL) >> E1000_CTRL_SPD_SHIFT,
        !!(val & E1000_CTRL_FRCSPD),
        !!(val & E1000_CTRL_FRCDPX),
        !!(val & E1000_CTRL_RFCE),
        !!(val & E1000_CTRL_TFCE));

    return val;
}

/*
 * The negotiated speed: the fastest mode both our advertisement and the
 * (always willing) link partner support. The I225 reports 2500 Mb/s as
 * SPEED_1000 plus SPEED_2500.
 */
static uint32_t igc_link_speed_bits(IGCCore *core)
{
    if (!(core->phy[MII_BMCR] & MII_BMCR_AUTOEN)) {
        if (core->phy[MII_BMCR] & MII_BMCR_SPEED1000) {
            return E1000_STATUS_SPEED_1000;
        }
        return (core->phy[MII_BMCR] & MII_BMCR_SPEED100) ?
               E1000_STATUS_SPEED_100 : E1000_STATUS_SPEED_10;
    }
    if (core->mmd_an[IGC_MMD_AN_MGBT_CTRL] & IGC_MGBT_CTRL_2500_FD) {
        return E1000_STATUS_SPEED_1000 | IGC_STATUS_SPEED_2500;
    }
    if (core->phy[MII_CTRL1000] & MII_CTRL1000_FULL) {
        return E1000_STATUS_SPEED_1000;
    }
    if (core->phy[MII_ANAR] & (MII_ANAR_TXFD | MII_ANAR_TX)) {
        return E1000_STATUS_SPEED_100;
    }
    return E1000_STATUS_SPEED_10;
}

static uint32_t igc_get_status(IGCCore *core, int index)
{
    uint32_t res = core->mac[STATUS];

    if (core->mac[CTRL] & E1000_CTRL_FRCDPX) {
        res |= (core->mac[CTRL] & E1000_CTRL_FD) ? E1000_STATUS_FD : 0;
    } else {
        res |= E1000_STATUS_FD;
    }

    if ((core->mac[CTRL] & E1000_CTRL_FRCSPD) ||
        (core->mac[CTRL_EXT] & E1000_CTRL_EXT_SPD_BYPS)) {
        switch (core->mac[CTRL] & E1000_CTRL_SPD_SEL) {
        case E1000_CTRL_SPD_10:
            res |= E1000_STATUS_SPEED_10;
            break;
        case E1000_CTRL_SPD_100:
            res |= E1000_STATUS_SPEED_100;
            break;
        case E1000_CTRL_SPD_1000:
        default:
            res |= E1000_STATUS_SPEED_1000;
            break;
        }
    } else {
        res |= igc_link_speed_bits(core);
    }

    if (!(core->mac[CTRL] & E1000_CTRL_GIO_MASTER_DISABLE)) {
        res |= E1000_STATUS_GIO_MASTER_ENABLE;
    }

    return res;
}

static void
igc_mac_writereg(IGCCore *core, int index, uint32_t val)
{
    core->mac[index] = val;
}

static void
igc_mac_setmacaddr(IGCCore *core, int index, uint32_t val)
{
    uint32_t macaddr[2];

    core->mac[index] = val;

    macaddr[0] = cpu_to_le32(core->mac[RA]);
    macaddr[1] = cpu_to_le32(core->mac[RA + 1]);
    qemu_format_nic_info_str(qemu_get_queue(core->owner_nic),
        (uint8_t *) macaddr);

    trace_e1000e_mac_set_sw(MAC_ARG(macaddr));
}

static void
igc_set_eecd(IGCCore *core, int index, uint32_t val)
{
    static const uint32_t ro_bits = E1000_EECD_PRES          |
                                    E1000_EECD_AUTO_RD       |
                                    E1000_EECD_SIZE_EX_MASK  |
                                    IGC_EECD_FLASH_DETECTED  |
                                    IGC_EECD_FLUDONE;

    /* A flash update (FLUPD) completes at once and is self clearing. */
    core->mac[EECD] = (core->mac[EECD] & ro_bits) |
                      (val & ~(ro_bits | IGC_EECD_FLUPD));
}

static void
igc_set_eerd(IGCCore *core, int index, uint32_t val)
{
    uint32_t addr = (val >> E1000_EERW_ADDR_SHIFT) & E1000_EERW_ADDR_MASK;
    uint32_t flags = 0;
    uint32_t data = 0;

    if ((addr < IGC_EEPROM_SIZE) && (val & E1000_EERW_START)) {
        data = core->eeprom[addr];
        flags = E1000_EERW_DONE;
    }

    core->mac[EERD] = flags                           |
                      (addr << E1000_EERW_ADDR_SHIFT) |
                      (data << E1000_EERW_DATA_SHIFT);
}

static void
igc_set_eitr(IGCCore *core, int index, uint32_t val)
{
    uint32_t eitr_num = index - EITR0;

    trace_igb_irq_eitr_set(eitr_num, val);

    core->eitr_guest_value[eitr_num] = val & ~E1000_EITR_CNT_IGNR;
    core->mac[index] = val & 0x7FFE;
}

static void
igc_update_rx_offloads(IGCCore *core)
{
    int cso_state = igc_rx_l4_cso_enabled(core);

    trace_e1000e_rx_set_cso(cso_state);

    if (core->has_vnet) {
        NetOffloads ol = {.csum = cso_state };

        qemu_set_offload(qemu_get_queue(core->owner_nic)->peer, &ol);
    }
}

static void
igc_set_rxcsum(IGCCore *core, int index, uint32_t val)
{
    core->mac[RXCSUM] = val;
    igc_update_rx_offloads(core);
}

static void
igc_set_gcr(IGCCore *core, int index, uint32_t val)
{
    uint32_t ro_bits = core->mac[GCR] & E1000_GCR_RO_BITS;
    core->mac[GCR] = (val & ~E1000_GCR_RO_BITS) | ro_bits;
}

static uint32_t igc_get_systiml(IGCCore *core, int index)
{
    e1000x_timestamp(core->mac, core->timadj, SYSTIML, SYSTIMH);
    return core->mac[SYSTIML];
}

static uint32_t igc_get_rxsatrh(IGCCore *core, int index)
{
    core->mac[TSYNCRXCTL] &= ~E1000_TSYNCRXCTL_VALID;
    return core->mac[RXSATRH];
}

static uint32_t igc_get_txstmph(IGCCore *core, int index)
{
    core->mac[TSYNCTXCTL] &= ~E1000_TSYNCTXCTL_VALID;
    return core->mac[TXSTMPH];
}

static void igc_set_timinca(IGCCore *core, int index, uint32_t val)
{
    e1000x_set_timinca(core->mac, &core->timadj, val);
}

static void igc_set_timadjh(IGCCore *core, int index, uint32_t val)
{
    core->mac[TIMADJH] = val;
    core->timadj += core->mac[TIMADJL] | ((int64_t)core->mac[TIMADJH] << 32);
}

static void igc_set_phpm(IGCCore *core, int index, uint32_t val)
{
    /* The internal PHY completes its reset at once. */
    core->mac[index] = val | IGC_PHPM_RST_COMPL;
}

static uint32_t igc_get_systimr(IGCCore *core, int index)
{
    /* Reading SYSTIMR latches SYSTIML/SYSTIMH. */
    e1000x_timestamp(core->mac, core->timadj, SYSTIML, SYSTIMH);
    return 0;
}

static uint32_t igc_get_ptm_stat(IGCCore *core, int index)
{
    /*
     * No PTM capability is exposed, so drivers should never start a cycle;
     * if one does, report it valid rather than let it time out.
     */
    if (core->mac[IGC_PTM_CTRL] & IGC_PTM_CTRL_EN) {
        return core->mac[index] | IGC_PTM_STAT_VALID;
    }
    return core->mac[index];
}

#define igc_getreg(x)    [x] = igc_mac_readreg
typedef uint32_t (*readops)(IGCCore *, int);
static const readops igc_macreg_readops[] = {
    igc_getreg(WUFC),
    igc_getreg(MANC),
    igc_getreg(TOTL),
    igc_getreg(RDT0),
    igc_getreg(RDT1),
    igc_getreg(RDT2),
    igc_getreg(RDT3),
    igc_getreg(RDBAH0),
    igc_getreg(RDBAH1),
    igc_getreg(RDBAH2),
    igc_getreg(RDBAH3),
    igc_getreg(TDBAL0),
    igc_getreg(TDBAL1),
    igc_getreg(TDBAL2),
    igc_getreg(TDBAL3),
    igc_getreg(RDLEN0),
    igc_getreg(RDLEN1),
    igc_getreg(RDLEN2),
    igc_getreg(RDLEN3),
    igc_getreg(SRRCTL0),
    igc_getreg(SRRCTL1),
    igc_getreg(SRRCTL2),
    igc_getreg(SRRCTL3),
    igc_getreg(LATECOL),
    igc_getreg(XONTXC),
    igc_getreg(TDFH),
    igc_getreg(TDFT),
    igc_getreg(TDFHS),
    igc_getreg(TDFTS),
    igc_getreg(TDFPC),
    igc_getreg(WUS),
    igc_getreg(RDFH),
    igc_getreg(RDFT),
    igc_getreg(RDFHS),
    igc_getreg(RDFTS),
    igc_getreg(RDFPC),
    igc_getreg(GORCL),
    igc_getreg(MGTPRC),
    igc_getreg(EERD),
    igc_getreg(EIAC),
    igc_getreg(MANC2H),
    igc_getreg(RXCSUM),
    igc_getreg(GSCL_3),
    igc_getreg(GSCN_2),
    igc_getreg(FCAH),
    igc_getreg(FCRTH),
    igc_getreg(FLOP),
    igc_getreg(RXSTMPH),
    igc_getreg(TXSTMPL),
    igc_getreg(TIMADJL),
    igc_getreg(RDH0),
    igc_getreg(RDH1),
    igc_getreg(RDH2),
    igc_getreg(RDH3),
    igc_getreg(TDT0),
    igc_getreg(TDT1),
    igc_getreg(TDT2),
    igc_getreg(TDT3),
    igc_getreg(TNCRS),
    igc_getreg(RJC),
    igc_getreg(IAM),
    igc_getreg(GSCL_2),
    igc_getreg(TIPG),
    igc_getreg(FLMNGCTL),
    igc_getreg(FLMNGCNT),
    igc_getreg(TSYNCTXCTL),
    igc_getreg(EEMNGDATA),
    igc_getreg(CTRL_EXT),
    igc_getreg(SYSTIMH),
    igc_getreg(EEMNGCTL),
    igc_getreg(FLMNGDATA),
    igc_getreg(TSYNCRXCTL),
    igc_getreg(LEDCTL),
    igc_getreg(TCTL),
    igc_getreg(TCTL_EXT),
    igc_getreg(DTXCTL),
    igc_getreg(RXPBS),
    igc_getreg(TDH0),
    igc_getreg(TDH1),
    igc_getreg(TDH2),
    igc_getreg(TDH3),
    igc_getreg(ECOL),
    igc_getreg(DC),
    igc_getreg(RLEC),
    igc_getreg(XOFFTXC),
    igc_getreg(RFC),
    igc_getreg(RNBC),
    igc_getreg(MGTPTC),
    igc_getreg(TIMINCA),
    igc_getreg(FACTPS),
    igc_getreg(GSCL_1),
    igc_getreg(GSCN_0),
    igc_getreg(PBACLR),
    igc_getreg(FCTTV),
    igc_getreg(RXSATRL),
    igc_getreg(TORL),
    igc_getreg(TDLEN0),
    igc_getreg(TDLEN1),
    igc_getreg(TDLEN2),
    igc_getreg(TDLEN3),
    igc_getreg(MCC),
    igc_getreg(WUC),
    igc_getreg(EECD),
    igc_getreg(FCRTV),
    igc_getreg(TXDCTL0),
    igc_getreg(TXDCTL1),
    igc_getreg(TXDCTL2),
    igc_getreg(TXDCTL3),
    igc_getreg(TXCTL0),
    igc_getreg(TXCTL1),
    igc_getreg(TXCTL2),
    igc_getreg(TXCTL3),
    igc_getreg(TDWBAL0),
    igc_getreg(TDWBAL1),
    igc_getreg(TDWBAL2),
    igc_getreg(TDWBAL3),
    igc_getreg(TDWBAH0),
    igc_getreg(TDWBAH1),
    igc_getreg(TDWBAH2),
    igc_getreg(TDWBAH3),
    igc_getreg(RCTL),
    igc_getreg(MDIC),
    igc_getreg(FCRUC),
    igc_getreg(VET),
    igc_getreg(RDBAL0),
    igc_getreg(RDBAL1),
    igc_getreg(RDBAL2),
    igc_getreg(RDBAL3),
    igc_getreg(TDBAH0),
    igc_getreg(TDBAH1),
    igc_getreg(TDBAH2),
    igc_getreg(TDBAH3),
    igc_getreg(SCC),
    igc_getreg(COLC),
    igc_getreg(XOFFRXC),
    igc_getreg(IPAV),
    igc_getreg(GOTCL),
    igc_getreg(MGTPDC),
    igc_getreg(GCR),
    igc_getreg(MFVAL),
    igc_getreg(FUNCTAG),
    igc_getreg(GSCL_4),
    igc_getreg(GSCN_3),
    igc_getreg(MRQC),
    igc_getreg(FCT),
    igc_getreg(FLA),
    igc_getreg(RXDCTL0),
    igc_getreg(RXDCTL1),
    igc_getreg(RXDCTL2),
    igc_getreg(RXDCTL3),
    igc_getreg(RXSTMPL),
    igc_getreg(TIMADJH),
    igc_getreg(FCRTL),
    igc_getreg(XONRXC),
    igc_getreg(RFCTL),
    igc_getreg(GSCN_1),
    igc_getreg(FCAL),
    igc_getreg(GPIE),
    igc_getreg(TXPBS),
    igc_getreg(RLPML),

    [TOTH]    = igc_mac_read_clr8,
    [GOTCH]   = igc_mac_read_clr8,
    [PRC64]   = igc_mac_read_clr4,
    [PRC255]  = igc_mac_read_clr4,
    [PRC1023] = igc_mac_read_clr4,
    [PTC64]   = igc_mac_read_clr4,
    [PTC255]  = igc_mac_read_clr4,
    [PTC1023] = igc_mac_read_clr4,
    [GPRC]    = igc_mac_read_clr4,
    [TPT]     = igc_mac_read_clr4,
    [RUC]     = igc_mac_read_clr4,
    [BPRC]    = igc_mac_read_clr4,
    [MPTC]    = igc_mac_read_clr4,
    [IAC]     = igc_mac_read_clr4,
    [ICR]     = igc_mac_icr_read,
    [STATUS]  = igc_get_status,
    [ICS]     = igc_mac_ics_read,
    /*
     * 8.8.10: Reading the IMC register returns the value of the IMS register.
     */
    [IMC]     = igc_mac_ims_read,
    [TORH]    = igc_mac_read_clr8,
    [GORCH]   = igc_mac_read_clr8,
    [PRC127]  = igc_mac_read_clr4,
    [PRC511]  = igc_mac_read_clr4,
    [PRC1522] = igc_mac_read_clr4,
    [PTC127]  = igc_mac_read_clr4,
    [PTC511]  = igc_mac_read_clr4,
    [PTC1522] = igc_mac_read_clr4,
    [GPTC]    = igc_mac_read_clr4,
    [TPR]     = igc_mac_read_clr4,
    [ROC]     = igc_mac_read_clr4,
    [MPRC]    = igc_mac_read_clr4,
    [BPTC]    = igc_mac_read_clr4,
    [TSCTC]   = igc_mac_read_clr4,
    [CTRL]    = igc_get_ctrl,
    [SWSM]    = igc_mac_swsm_read,
    [IMS]     = igc_mac_ims_read,
    [SYSTIML] = igc_get_systiml,
    [RXSATRH] = igc_get_rxsatrh,
    [TXSTMPH] = igc_get_txstmph,

    [CRCERRS ... MPC]      = igc_mac_readreg,
    [IP6AT ... IP6AT + 3]  = igc_mac_readreg,
    [IP4AT ... IP4AT + 6]  = igc_mac_readreg,
    [RA ... RA + 31]       = igc_mac_readreg,
    [RA2 ... RA2 + 31]     = igc_mac_readreg,
    [WUPM ... WUPM + 31]   = igc_mac_readreg,
    [MTA ... MTA + E1000_MC_TBL_SIZE - 1]    = igc_mac_readreg,
    [VFTA ... VFTA + E1000_VLAN_FILTER_TBL_SIZE - 1]  = igc_mac_readreg,
    [FFMT ... FFMT + 254]  = igc_mac_readreg,
    [MDEF ... MDEF + 7]    = igc_mac_readreg,
    [FTFT ... FTFT + 254]  = igc_mac_readreg,
    [RETA ... RETA + 31]   = igc_mac_readreg,
    [RSSRK ... RSSRK + 9]  = igc_mac_readreg,
    [MAVTV0 ... MAVTV3]    = igc_mac_readreg,
    [EITR0 ... EITR0 + IGC_INTR_NUM - 1] = igc_mac_eitr_read,

    /* IGC specific: */
    [FWSM]       = igc_mac_readreg,
    [SW_FW_SYNC] = igc_mac_readreg,
    [HTCBDPC]    = igc_mac_read_clr4,
    [EICR]       = igc_mac_read_clr4,
    [EIMS]       = igc_mac_readreg,
    [EIAM]       = igc_mac_readreg,
    [IVAR0 ... IVAR0 + 7] = igc_mac_readreg,
    igc_getreg(IVAR_MISC),
    igc_getreg(TSYNCRXCFG),
    [ETQF0 ... ETQF0 + 7] = igc_mac_readreg,
    [RQDPC0] = igc_mac_read_clr4,
    [RQDPC1] = igc_mac_read_clr4,
    [RQDPC2] = igc_mac_read_clr4,
    [RQDPC3] = igc_mac_read_clr4,

    /* I225/I226 registers */
    igc_getreg(IGC_LTRC),     igc_getreg(IGC_EEER),     igc_getreg(IGC_EEE_SU),
    igc_getreg(IGC_IPCNFG),   igc_getreg(IGC_DMACR),    igc_getreg(IGC_DMCTLX),
    igc_getreg(IGC_FCRTC),    igc_getreg(IGC_TQAVCTRL), igc_getreg(IGC_GTXOFFSET),
    igc_getreg(IGC_BASET_L),  igc_getreg(IGC_BASET_H),  igc_getreg(IGC_QBVCYCLET),
    igc_getreg(IGC_QBVCYCLET_S), igc_getreg(IGC_TXARB), igc_getreg(IGC_DMCTXTH),
    igc_getreg(IGC_DTXMXPKTSZ), igc_getreg(IGC_VLANPQF), igc_getreg(IGC_FHFTSL),
    igc_getreg(IGC_WUFC_EXT), igc_getreg(IGC_LTRMINV),  igc_getreg(IGC_LTRMAXV),
    igc_getreg(IGC_PCIEMISC), igc_getreg(IGC_DMCRTRH),  igc_getreg(IGC_TSAUXC),
    igc_getreg(IGC_TSIM),     igc_getreg(IGC_PTM_CYCLE_CTRL),
    igc_getreg(IGC_PCIE_DIG_DELAY), igc_getreg(IGC_PCIE_PHY_DELAY),
    igc_getreg(IGC_I225_PHPM), igc_getreg(IGC_TSICR),     igc_getreg(IGC_TSSDP),
    igc_getreg(IGC_RETX_CTL),
    /* statistics this model never counts: clear on read, always zero */
    [IGC_RERC]   = igc_mac_read_clr4, [IGC_HTDPMC] = igc_mac_read_clr4,
    [IGC_RPTHC]  = igc_mac_read_clr4, [IGC_HGPTC]  = igc_mac_read_clr4,
    [IGC_RXDMTC] = igc_mac_read_clr4, [IGC_HGORCL] = igc_mac_read_clr4,
    [IGC_HGORCH] = igc_mac_read_clr8, [IGC_HGOTCL] = igc_mac_read_clr4,
    [IGC_HGOTCH] = igc_mac_read_clr8, [IGC_LENERRS] = igc_mac_read_clr4,
    [IGC_TLPIC]  = igc_mac_read_clr4, [IGC_RLPIC]  = igc_mac_read_clr4,
    igc_getreg(IGC_FLSWCTL),  igc_getreg(IGC_FLSECU),   igc_getreg(IGC_PTM_CTRL),
    [IGC_TXQCTL0 ... IGC_TXQCTL0 + 3] = igc_mac_readreg,
    [IGC_STQT0 ... IGC_STQT0 + 3] = igc_mac_readreg,
    [IGC_ENDQT0 ... IGC_ENDQT0 + 3] = igc_mac_readreg,
    [IGC_PSRTYPE0 ... IGC_PSRTYPE0 + 3] = igc_mac_readreg,
    [IGC_SYSTIMR]   = igc_get_systimr,
    [IGC_PTM_STAT]  = igc_get_ptm_stat,
};
enum { IGC_NREADOPS = ARRAY_SIZE(igc_macreg_readops) };

#define igc_putreg(x)    [x] = igc_mac_writereg
typedef void (*writeops)(IGCCore *, int, uint32_t);
static const writeops igc_macreg_writeops[] = {
    igc_putreg(SWSM),
    igc_putreg(WUFC),
    igc_putreg(RDBAH0),
    igc_putreg(RDBAH1),
    igc_putreg(RDBAH2),
    igc_putreg(RDBAH3),
    igc_putreg(SRRCTL0),
    igc_putreg(SRRCTL1),
    igc_putreg(SRRCTL2),
    igc_putreg(SRRCTL3),
    igc_putreg(RXDCTL0),
    igc_putreg(RXDCTL1),
    igc_putreg(RXDCTL2),
    igc_putreg(RXDCTL3),
    igc_putreg(LEDCTL),
    igc_putreg(TCTL),
    igc_putreg(TCTL_EXT),
    igc_putreg(DTXCTL),
    igc_putreg(RXPBS),
    igc_putreg(RQDPC0),
    igc_putreg(FCAL),
    igc_putreg(FCRUC),
    igc_putreg(WUC),
    igc_putreg(WUS),
    igc_putreg(IPAV),
    igc_putreg(TDBAH0),
    igc_putreg(TDBAH1),
    igc_putreg(TDBAH2),
    igc_putreg(TDBAH3),
    igc_putreg(IAM),
    igc_putreg(MANC),
    igc_putreg(MANC2H),
    igc_putreg(MFVAL),
    igc_putreg(FACTPS),
    igc_putreg(FUNCTAG),
    igc_putreg(GSCL_1),
    igc_putreg(GSCL_2),
    igc_putreg(GSCL_3),
    igc_putreg(GSCL_4),
    igc_putreg(GSCN_0),
    igc_putreg(GSCN_1),
    igc_putreg(GSCN_2),
    igc_putreg(GSCN_3),
    igc_putreg(MRQC),
    igc_putreg(FLOP),
    igc_putreg(FLA),
    igc_putreg(TXDCTL0),
    igc_putreg(TXDCTL1),
    igc_putreg(TXDCTL2),
    igc_putreg(TXDCTL3),
    igc_putreg(TXCTL0),
    igc_putreg(TXCTL1),
    igc_putreg(TXCTL2),
    igc_putreg(TXCTL3),
    igc_putreg(TDWBAL0),
    igc_putreg(TDWBAL1),
    igc_putreg(TDWBAL2),
    igc_putreg(TDWBAL3),
    igc_putreg(TDWBAH0),
    igc_putreg(TDWBAH1),
    igc_putreg(TDWBAH2),
    igc_putreg(TDWBAH3),
    igc_putreg(TIPG),
    igc_putreg(RXSTMPH),
    igc_putreg(RXSTMPL),
    igc_putreg(RXSATRL),
    igc_putreg(RXSATRH),
    igc_putreg(TXSTMPL),
    igc_putreg(TXSTMPH),
    igc_putreg(SYSTIML),
    igc_putreg(SYSTIMH),
    igc_putreg(TIMADJL),
    igc_putreg(TSYNCRXCTL),
    igc_putreg(TSYNCTXCTL),
    igc_putreg(EEMNGCTL),
    igc_putreg(GPIE),
    igc_putreg(TXPBS),
    igc_putreg(RLPML),
    igc_putreg(VET),

    [TDH0]     = igc_set_16bit,
    [TDH1]     = igc_set_16bit,
    [TDH2]     = igc_set_16bit,
    [TDH3]     = igc_set_16bit,
    [TDT0]     = igc_set_tdt,
    [TDT1]     = igc_set_tdt,
    [TDT2]     = igc_set_tdt,
    [TDT3]     = igc_set_tdt,
    [MDIC]     = igc_set_mdic,
    [ICS]      = igc_set_ics,
    [RDH0]     = igc_set_16bit,
    [RDH1]     = igc_set_16bit,
    [RDH2]     = igc_set_16bit,
    [RDH3]     = igc_set_16bit,
    [RDT0]     = igc_set_rdt,
    [RDT1]     = igc_set_rdt,
    [RDT2]     = igc_set_rdt,
    [RDT3]     = igc_set_rdt,
    [IMC]      = igc_set_imc,
    [IMS]      = igc_set_ims,
    [ICR]      = igc_set_icr,
    [EECD]     = igc_set_eecd,
    [RCTL]     = igc_set_rx_control,
    [CTRL]     = igc_set_ctrl,
    [EERD]     = igc_set_eerd,
    [TDFH]     = igc_set_13bit,
    [TDFT]     = igc_set_13bit,
    [TDFHS]    = igc_set_13bit,
    [TDFTS]    = igc_set_13bit,
    [TDFPC]    = igc_set_13bit,
    [RDFH]     = igc_set_13bit,
    [RDFT]     = igc_set_13bit,
    [RDFHS]    = igc_set_13bit,
    [RDFTS]    = igc_set_13bit,
    [RDFPC]    = igc_set_13bit,
    [GCR]      = igc_set_gcr,
    [RXCSUM]   = igc_set_rxcsum,
    [TDLEN0]   = igc_set_dlen,
    [TDLEN1]   = igc_set_dlen,
    [TDLEN2]   = igc_set_dlen,
    [TDLEN3]   = igc_set_dlen,
    [RDLEN0]   = igc_set_dlen,
    [RDLEN1]   = igc_set_dlen,
    [RDLEN2]   = igc_set_dlen,
    [RDLEN3]   = igc_set_dlen,
    [TDBAL0]   = igc_set_dbal,
    [TDBAL1]   = igc_set_dbal,
    [TDBAL2]   = igc_set_dbal,
    [TDBAL3]   = igc_set_dbal,
    [RDBAL0]   = igc_set_dbal,
    [RDBAL1]   = igc_set_dbal,
    [RDBAL2]   = igc_set_dbal,
    [RDBAL3]   = igc_set_dbal,
    [STATUS]   = igc_set_status,
    [PBACLR]   = igc_set_pbaclr,
    [CTRL_EXT] = igc_set_ctrlext,
    [FCAH]     = igc_set_16bit,
    [FCT]      = igc_set_16bit,
    [FCTTV]    = igc_set_16bit,
    [FCRTV]    = igc_set_16bit,
    [FCRTH]    = igc_set_fcrth,
    [FCRTL]    = igc_set_fcrtl,
    [CTRL_DUP] = igc_set_ctrl,
    [RFCTL]    = igc_set_rfctl,
    [TIMINCA]  = igc_set_timinca,
    [TIMADJH]  = igc_set_timadjh,

    [IP6AT ... IP6AT + 3]    = igc_mac_writereg,
    [IP4AT ... IP4AT + 6]    = igc_mac_writereg,
    [RA]                     = igc_mac_writereg,
    [RA + 1]                 = igc_mac_setmacaddr,
    [RA + 2 ... RA + 31]     = igc_mac_writereg,
    [RA2 ... RA2 + 31]       = igc_mac_writereg,
    [WUPM ... WUPM + 31]     = igc_mac_writereg,
    [MTA ... MTA + E1000_MC_TBL_SIZE - 1] = igc_mac_writereg,
    [VFTA ... VFTA + E1000_VLAN_FILTER_TBL_SIZE - 1] = igc_mac_writereg,
    [FFMT ... FFMT + 254]    = igc_set_4bit,
    [MDEF ... MDEF + 7]      = igc_mac_writereg,
    [FTFT ... FTFT + 254]    = igc_mac_writereg,
    [RETA ... RETA + 31]     = igc_mac_writereg,
    [RSSRK ... RSSRK + 9]    = igc_mac_writereg,
    [MAVTV0 ... MAVTV3]      = igc_mac_writereg,
    [EITR0 ... EITR0 + IGC_INTR_NUM - 1] = igc_set_eitr,

    /* IGC specific: */
    [FWSM]     = igc_mac_writereg,
    [SW_FW_SYNC] = igc_mac_writereg,
    [EICR] = igc_set_eicr,
    [EICS] = igc_set_eics,
    [EIAC] = igc_set_eiac,
    [EIAM] = igc_set_eiam,
    [EIMC] = igc_set_eimc,
    [EIMS] = igc_set_eims,
    [IVAR0 ... IVAR0 + 7] = igc_mac_writereg,
    igc_putreg(IVAR_MISC),
    igc_putreg(TSYNCRXCFG),
    [ETQF0 ... ETQF0 + 7] = igc_mac_writereg,
    [UTA ... UTA + E1000_MC_TBL_SIZE - 1] = igc_mac_writereg,

    /* I225/I226 registers kept as plain storage */
    igc_putreg(IGC_LTRC),     igc_putreg(IGC_EEER),     igc_putreg(IGC_EEE_SU),
    igc_putreg(IGC_IPCNFG),   igc_putreg(IGC_DMACR),    igc_putreg(IGC_DMCTLX),
    igc_putreg(IGC_FCRTC),    igc_putreg(IGC_TQAVCTRL), igc_putreg(IGC_GTXOFFSET),
    igc_putreg(IGC_BASET_L),  igc_putreg(IGC_BASET_H),  igc_putreg(IGC_QBVCYCLET),
    igc_putreg(IGC_QBVCYCLET_S), igc_putreg(IGC_TXARB), igc_putreg(IGC_DMCTXTH),
    igc_putreg(IGC_DTXMXPKTSZ), igc_putreg(IGC_VLANPQF), igc_putreg(IGC_FHFTSL),
    igc_putreg(IGC_WUFC_EXT), igc_putreg(IGC_LTRMINV),  igc_putreg(IGC_LTRMAXV),
    igc_putreg(IGC_PCIEMISC), igc_putreg(IGC_DMCRTRH),  igc_putreg(IGC_TSAUXC),
    igc_putreg(IGC_TSIM),     igc_putreg(IGC_PTM_CYCLE_CTRL), igc_putreg(IGC_TSSDP),
    igc_putreg(IGC_RETX_CTL),
    /* Linux clears the per-queue drop counters by writing them */
    igc_putreg(RQDPC0), igc_putreg(RQDPC1), igc_putreg(RQDPC2), igc_putreg(RQDPC3),
    igc_putreg(IGC_PCIE_DIG_DELAY), igc_putreg(IGC_PCIE_PHY_DELAY),
    [IGC_TXQCTL0 ... IGC_TXQCTL0 + 3] = igc_mac_writereg,
    [IGC_STQT0 ... IGC_STQT0 + 3] = igc_mac_writereg,
    [IGC_ENDQT0 ... IGC_ENDQT0 + 3] = igc_mac_writereg,
    [IGC_PSRTYPE0 ... IGC_PSRTYPE0 + 3] = igc_mac_writereg,
    [IGC_I225_PHPM] = igc_set_phpm,
    [IGC_TSICR]     = igc_w1c,
    [IGC_FLSWCTL]   = igc_mac_writereg,
    [IGC_PTM_CTRL]  = igc_mac_writereg,
    [IGC_PTM_STAT]  = igc_w1c,
};
enum { IGC_NWRITEOPS = ARRAY_SIZE(igc_macreg_writeops) };

enum { MAC_ACCESS_PARTIAL = 1 };

/*
 * The array below combines alias offsets of the index values for the
 * MAC registers that have aliases, with the indication of not fully
 * implemented registers (lowest bit). This combination is possible
 * because all of the offsets are even.
 */
static const uint16_t mac_reg_access[E1000E_MAC_SIZE] = {
    /* Alias index offsets */
    [FCRTL_A] = 0x07fe,
    [RDFH_A]  = 0xe904, [RDFT_A]  = 0xe904,
    [TDFH_A]  = 0xed00, [TDFT_A]  = 0xed00,
    [RA_A ... RA_A + 31]      = 0x14f0,
    [VFTA_A ... VFTA_A + E1000_VLAN_FILTER_TBL_SIZE - 1] = 0x1400,

    [RDBAL0_A] = 0x2600,
    [RDBAH0_A] = 0x2600,
    [RDLEN0_A] = 0x2600,
    [SRRCTL0_A] = 0x2600,
    [RDH0_A] = 0x2600,
    [RDT0_A] = 0x2600,
    [RXDCTL0_A] = 0x2600,
    [RXCTL0_A] = 0x2600,
    [RQDPC0_A] = 0x2600,
    [RDBAL1_A] = 0x25D0,
    [RDBAL2_A] = 0x25A0,
    [RDBAL3_A] = 0x2570,
    [RDBAH1_A] = 0x25D0,
    [RDBAH2_A] = 0x25A0,
    [RDBAH3_A] = 0x2570,
    [RDLEN1_A] = 0x25D0,
    [RDLEN2_A] = 0x25A0,
    [RDLEN3_A] = 0x2570,
    [SRRCTL1_A] = 0x25D0,
    [SRRCTL2_A] = 0x25A0,
    [SRRCTL3_A] = 0x2570,
    [RDH1_A] = 0x25D0,
    [RDH2_A] = 0x25A0,
    [RDH3_A] = 0x2570,
    [RDT1_A] = 0x25D0,
    [RDT2_A] = 0x25A0,
    [RDT3_A] = 0x2570,
    [RXDCTL1_A] = 0x25D0,
    [RXDCTL2_A] = 0x25A0,
    [RXDCTL3_A] = 0x2570,
    [RXCTL1_A] = 0x25D0,
    [RXCTL2_A] = 0x25A0,
    [RXCTL3_A] = 0x2570,
    [RQDPC1_A] = 0x25D0,
    [RQDPC2_A] = 0x25A0,
    [RQDPC3_A] = 0x2570,
    [TDBAL0_A] = 0x2A00,
    [TDBAH0_A] = 0x2A00,
    [TDLEN0_A] = 0x2A00,
    [TDH0_A] = 0x2A00,
    [TDT0_A] = 0x2A00,
    [TXCTL0_A] = 0x2A00,
    [TDWBAL0_A] = 0x2A00,
    [TDWBAH0_A] = 0x2A00,
    [TDBAL1_A] = 0x29D0,
    [TDBAL2_A] = 0x29A0,
    [TDBAL3_A] = 0x2970,
    [TDBAH1_A] = 0x29D0,
    [TDBAH2_A] = 0x29A0,
    [TDBAH3_A] = 0x2970,
    [TDLEN1_A] = 0x29D0,
    [TDLEN2_A] = 0x29A0,
    [TDLEN3_A] = 0x2970,
    [TDH1_A] = 0x29D0,
    [TDH2_A] = 0x29A0,
    [TDH3_A] = 0x2970,
    [TDT1_A] = 0x29D0,
    [TDT2_A] = 0x29A0,
    [TDT3_A] = 0x2970,
    [TXDCTL0_A] = 0x2A00,
    [TXDCTL1_A] = 0x29D0,
    [TXDCTL2_A] = 0x29A0,
    [TXDCTL3_A] = 0x2970,
    [TXCTL1_A] = 0x29D0,
    [TXCTL2_A] = 0x29A0,
    [TXCTL3_A] = 0x29D0,
    [TDWBAL1_A] = 0x29D0,
    [TDWBAL2_A] = 0x29A0,
    [TDWBAL3_A] = 0x2970,
    [TDWBAH1_A] = 0x29D0,
    [TDWBAH2_A] = 0x29A0,
    [TDWBAH3_A] = 0x2970,

    /* Access options */
    [RDFH]  = MAC_ACCESS_PARTIAL,    [RDFT]  = MAC_ACCESS_PARTIAL,
    [RDFHS] = MAC_ACCESS_PARTIAL,    [RDFTS] = MAC_ACCESS_PARTIAL,
    [RDFPC] = MAC_ACCESS_PARTIAL,
    [TDFH]  = MAC_ACCESS_PARTIAL,    [TDFT]  = MAC_ACCESS_PARTIAL,
    [TDFHS] = MAC_ACCESS_PARTIAL,    [TDFTS] = MAC_ACCESS_PARTIAL,
    [TDFPC] = MAC_ACCESS_PARTIAL,    [EECD]  = MAC_ACCESS_PARTIAL,
    [FLA]   = MAC_ACCESS_PARTIAL,
    [FCAL]  = MAC_ACCESS_PARTIAL,    [FCAH]  = MAC_ACCESS_PARTIAL,
    [FCT]   = MAC_ACCESS_PARTIAL,    [FCTTV] = MAC_ACCESS_PARTIAL,
    [FCRTV] = MAC_ACCESS_PARTIAL,    [FCRTL] = MAC_ACCESS_PARTIAL,
    [FCRTH] = MAC_ACCESS_PARTIAL,
    [MAVTV0 ... MAVTV3] = MAC_ACCESS_PARTIAL
};

/*
 * Translate an I225 register offset into the offset of the 82576 register
 * the core code implements it with. Returns false for offsets that only
 * the 82576 decodes, and for the part of the 1 MiB BAR the I225 leaves
 * unused.
 */
static bool igc_remap_addr(hwaddr *addr)
{
    switch (*addr) {
    case IGC_REG_ICR:
        *addr = E1000_ICR;
        return true;
    case IGC_REG_ICS:
        *addr = E1000_ICS;
        return true;
    case IGC_REG_IMS:
        *addr = E1000_IMS;
        return true;
    case IGC_REG_IMC:
        *addr = E1000_IMC;
        return true;
    case IGC_REG_IAM:
        *addr = E1000_IAM;
        return true;
    case IGC_REG_EERD:
        *addr = E1000_EERD;
        return true;
    case E1000_ICR:
    case E1000_ICS:
    case E1000_IMS:
    case E1000_IMC:
    case E1000_IAM:
    case E1000_EERD:
    case IGC_REG_EEWR:
        return false;
    }
    return *addr < (E1000E_MAC_SIZE << 2);
}

void
igc_core_write(IGCCore *core, hwaddr addr, uint64_t val, unsigned size)
{
    uint16_t index;

    if (!igc_remap_addr(&addr)) {
        trace_e1000e_wrn_regs_write_unknown(addr, size, val);
        return;
    }
    index = igc_get_reg_index_with_offset(mac_reg_access, addr);

    if (index < IGC_NWRITEOPS && igc_macreg_writeops[index]) {
        if (mac_reg_access[index] & MAC_ACCESS_PARTIAL) {
            trace_e1000e_wrn_regs_write_trivial(index << 2);
        }
        trace_e1000e_core_write(index << 2, size, val);
        igc_macreg_writeops[index](core, index, val);
    } else if (index < IGC_NREADOPS && igc_macreg_readops[index]) {
        trace_e1000e_wrn_regs_write_ro(index << 2, size, val);
    } else {
        trace_e1000e_wrn_regs_write_unknown(index << 2, size, val);
    }
}

uint64_t
igc_core_read(IGCCore *core, hwaddr addr, unsigned size)
{
    uint64_t val;
    uint16_t index;

    if (!igc_remap_addr(&addr)) {
        trace_e1000e_wrn_regs_read_unknown(addr, size);
        return 0;
    }
    index = igc_get_reg_index_with_offset(mac_reg_access, addr);

    if (index < IGC_NREADOPS && igc_macreg_readops[index]) {
        if (mac_reg_access[index] & MAC_ACCESS_PARTIAL) {
            trace_e1000e_wrn_regs_read_trivial(index << 2);
        }
        val = igc_macreg_readops[index](core, index);
        trace_e1000e_core_read(index << 2, size, val);
        return val;
    } else {
        trace_e1000e_wrn_regs_read_unknown(index << 2, size);
    }
    return 0;
}

static void
igc_autoneg_resume(IGCCore *core)
{
    if (igc_have_autoneg(core) &&
        !(core->phy[MII_BMSR] & MII_BMSR_AN_COMP)) {
        qemu_get_queue(core->owner_nic)->link_down = false;
        timer_mod(core->autoneg_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 500);
    }
}

void
igc_core_pci_realize(IGCCore        *core,
                     const uint16_t *eeprom_templ,
                     uint32_t        eeprom_size,
                     uint16_t        device_id,
                     const uint8_t  *macaddr)
{
    int i;

    core->autoneg_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                       igc_autoneg_timer, core);
    igc_intrmgr_pci_realize(core);

    for (i = 0; i < IGC_NUM_QUEUES; i++) {
        net_tx_pkt_init(&core->tx[i].tx_pkt, E1000E_MAX_TX_FRAGS);
    }

    net_rx_pkt_init(&core->rx_pkt);

    e1000x_core_prepare_eeprom(core->eeprom,
                               eeprom_templ,
                               eeprom_size,
                               device_id,
                               macaddr);
    igc_update_rx_offloads(core);
}

void
igc_core_pci_uninit(IGCCore *core)
{
    int i;

    timer_free(core->autoneg_timer);

    igc_intrmgr_pci_unint(core);

    for (i = 0; i < IGC_NUM_QUEUES; i++) {
        net_tx_pkt_uninit(core->tx[i].tx_pkt);
    }

    net_rx_pkt_uninit(core->rx_pkt);
}

static const uint16_t
igc_phy_reg_init[] = {
    [MII_BMCR] = MII_BMCR_SPEED1000 |
                 MII_BMCR_FD        |
                 MII_BMCR_AUTOEN,

    [MII_BMSR] = MII_BMSR_EXTCAP    |
                 MII_BMSR_LINK_ST   |
                 MII_BMSR_AUTONEG   |
                 MII_BMSR_MFPS      |
                 MII_BMSR_EXTSTAT   |
                 MII_BMSR_10T_HD    |
                 MII_BMSR_10T_FD    |
                 MII_BMSR_100TX_HD  |
                 MII_BMSR_100TX_FD,

    [MII_PHYID1]            = IGC_I225_PHY_ID >> 16,
    [MII_PHYID2]            = (IGC_I225_PHY_ID & 0xfff0) | 3,
    [MII_ANAR]              = MII_ANAR_CSMACD | MII_ANAR_10 |
                              MII_ANAR_10FD | MII_ANAR_TX |
                              MII_ANAR_TXFD | MII_ANAR_PAUSE |
                              MII_ANAR_PAUSE_ASYM,
    [MII_ANLPAR]            = MII_ANLPAR_10 | MII_ANLPAR_10FD |
                              MII_ANLPAR_TX | MII_ANLPAR_TXFD |
                              MII_ANLPAR_T4 | MII_ANLPAR_PAUSE,
    [MII_ANER]              = MII_ANER_NP | MII_ANER_NWAY,
    [MII_ANNP]              = 0x1 | MII_ANNP_MP,
    [MII_CTRL1000]          = MII_CTRL1000_HALF | MII_CTRL1000_FULL |
                              MII_CTRL1000_PORT | MII_CTRL1000_MASTER,
    [MII_STAT1000]          = MII_STAT1000_HALF | MII_STAT1000_FULL |
                              MII_STAT1000_ROK | MII_STAT1000_LOK,
    [MII_EXTSTAT]           = MII_EXTSTAT_1000T_HD | MII_EXTSTAT_1000T_FD,
    /* GPY firmware version; Linux reports it as the NVM image version */
    [IGC_PHY_GPHY_VERSION]  = 0x8a1c,
};

static const uint32_t igc_mac_reg_init[] = {
    [LEDCTL]        = 2 | (3 << 8) | BIT(15) | (6 << 16) | (7 << 24),
    [EEMNGCTL]      = BIT(31),
    [TXDCTL0]       = E1000_TXDCTL_QUEUE_ENABLE,
    [RXDCTL0]       = E1000_RXDCTL_QUEUE_ENABLE | (1 << 16),
    [RXDCTL1]       = 1 << 16,
    [RXDCTL2]       = 1 << 16,
    [RXDCTL3]       = 1 << 16,
    [TIPG]          = 0x08 | (0x04 << 10) | (0x06 << 20),
    [CTRL]          = E1000_CTRL_FD | E1000_CTRL_LRST | E1000_CTRL_SPD_1000 |
                      E1000_CTRL_ADVD3WUC,
    [STATUS]        = E1000_STATUS_PHYRA,
    [EECD]          = E1000_EECD_PRES | E1000_EECD_AUTO_RD |
                      IGC_EECD_FLASH_DETECTED | IGC_EECD_FLUDONE |
                      (2 << E1000_EECD_SIZE_EX_SHIFT),
    [IGC_I225_PHPM] = IGC_PHPM_RST_COMPL,
    [IGC_FLSWCTL]   = IGC_FLSWCTL_DONE,
    [GCR]           = E1000_L0S_ADJUST |
                      E1000_GCR_CMPL_TMOUT_RESEND |
                      E1000_GCR_CAP_VER2 |
                      E1000_L1_ENTRY_LATENCY_MSB |
                      E1000_L1_ENTRY_LATENCY_LSB,
    [RXCSUM]        = E1000_RXCSUM_IPOFLD | E1000_RXCSUM_TUOFLD,
    [TXPBS]         = 0x28,
    [RXPBS]         = 0x40,
    [TCTL]          = E1000_TCTL_PSP | (0xF << E1000_CT_SHIFT) |
                      (0x40 << E1000_COLD_SHIFT) | (0x1 << 26) | (0xA << 28),
    [TCTL_EXT]      = 0x40 | (0x42 << 10),
    [DTXCTL]        = E1000_DTXCTL_8023LL | E1000_DTXCTL_SPOOF_INT,
    [VET]           = ETH_P_VLAN | (ETH_P_VLAN << 16),

    [RLPML]         = 0x2600,
    [TXCTL0]        = E1000_DCA_TXCTRL_DATA_RRO_EN |
                      E1000_DCA_TXCTRL_TX_WB_RO_EN |
                      E1000_DCA_TXCTRL_DESC_RRO_EN,
    [TXCTL1]        = E1000_DCA_TXCTRL_DATA_RRO_EN |
                      E1000_DCA_TXCTRL_TX_WB_RO_EN |
                      E1000_DCA_TXCTRL_DESC_RRO_EN,
    [TXCTL2]        = E1000_DCA_TXCTRL_DATA_RRO_EN |
                      E1000_DCA_TXCTRL_TX_WB_RO_EN |
                      E1000_DCA_TXCTRL_DESC_RRO_EN,
    [TXCTL3]        = E1000_DCA_TXCTRL_DATA_RRO_EN |
                      E1000_DCA_TXCTRL_TX_WB_RO_EN |
                      E1000_DCA_TXCTRL_DESC_RRO_EN,
};

static void igc_reset(IGCCore *core, bool sw)
{
    struct igc_tx *tx;
    int i;

    timer_del(core->autoneg_timer);

    igc_intrmgr_reset(core);

    memset(core->phy, 0, sizeof core->phy);
    memcpy(core->phy, igc_phy_reg_init, sizeof igc_phy_reg_init);
    memset(core->mmd_an, 0, sizeof core->mmd_an);
    core->mmd_an[IGC_MMD_AN_MGBT_CTRL] = IGC_MGBT_CTRL_2500_FD;
    core->mmd_an[IGC_MMD_AN_MGBT_STAT] = IGC_MGBT_STAT_LP_2500;
    core->mmd_addr = 0;

    for (i = 0; i < E1000E_MAC_SIZE; i++) {
        if (sw &&
            (i == RXPBS || i == TXPBS ||
             (i >= EITR0 && i < EITR0 + IGC_INTR_NUM))) {
            continue;
        }

        core->mac[i] = i < ARRAY_SIZE(igc_mac_reg_init) ?
                       igc_mac_reg_init[i] : 0;
    }

    if (qemu_get_queue(core->owner_nic)->link_down) {
        igc_link_down(core);
    }

    e1000x_reset_mac_addr(core->owner_nic, core->mac, core->permanent_mac);


    for (i = 0; i < ARRAY_SIZE(core->tx); i++) {
        tx = &core->tx[i];
        memset(tx->ctx, 0, sizeof(tx->ctx));
        tx->first = true;
        tx->skip_cp = false;
    }
}

void
igc_core_reset(IGCCore *core)
{
    igc_reset(core, false);
}

void igc_core_pre_save(IGCCore *core)
{
    int i;
    NetClientState *nc = qemu_get_queue(core->owner_nic);

    /*
     * If link is down and auto-negotiation is supported and ongoing,
     * complete auto-negotiation immediately. This allows us to look
     * at MII_BMSR_AN_COMP to infer link status on load.
     */
    if (nc->link_down && igc_have_autoneg(core)) {
        core->phy[MII_BMSR] |= MII_BMSR_AN_COMP;
        igc_update_flowctl_status(core);
    }

    for (i = 0; i < ARRAY_SIZE(core->tx); i++) {
        if (net_tx_pkt_has_fragments(core->tx[i].tx_pkt)) {
            core->tx[i].skip_cp = true;
        }
    }
}

int
igc_core_post_load(IGCCore *core)
{
    NetClientState *nc = qemu_get_queue(core->owner_nic);

    /*
     * nc.link_down can't be migrated, so infer link_down according
     * to link status bit in core.mac[STATUS].
     */
    nc->link_down = (core->mac[STATUS] & E1000_STATUS_LU) == 0;

    /*
     * we need to restart intrmgr timers, as an older version of
     * QEMU can have stopped them before migration
     */
    igc_intrmgr_resume(core);
    igc_autoneg_resume(core);

    igc_calc_rxdesclen(core);

    return 0;
}
