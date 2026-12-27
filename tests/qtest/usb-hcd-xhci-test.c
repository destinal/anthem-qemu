/*
 * QTest testcase for USB xHCI controller
 *
 * Copyright (c) 2014 HUAWEI TECHNOLOGIES CO., LTD.
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 */

#include "qemu/osdep.h"
#include "libqtest-single.h"
#include "libqos/usb.h"
#include "libqos/malloc-pc.h"
#include "qobject/qdict.h"

/* capability registers */
#define XHCI_CAPLENGTH          0x00
#define XHCI_HCSPARAMS1         0x04
#define XHCI_DBOFF              0x14
#define XHCI_RTSOFF             0x18
/* operational registers */
#define XHCI_USBCMD             0x00
#define XHCI_USBSTS             0x04
#define XHCI_CRCR               0x18
#define XHCI_DCBAAP             0x30
#define XHCI_CONFIG             0x38
#define XHCI_PORTSC(n)          (0x400 + 0x10 * (n))
/* interrupter 0, relative to the runtime registers */
#define XHCI_ERSTSZ             0x28
#define XHCI_ERSTBA             0x30
#define XHCI_ERDP               0x38

#define USBCMD_RS               (1 << 0)
#define USBCMD_HCRST            (1 << 1)
#define USBSTS_HCH              (1 << 0)
#define USBSTS_HCE              (1 << 12)
#define PORTSC_CCS              (1 << 0)
#define PORTSC_PR               (1 << 4)
#define PORTSC_PP               (1 << 9)
#define CRCR_RCS                (1 << 0)
#define ERDP_EHB                (1 << 3)

#define TRB_C                   (1 << 0)
#define TRB_TR_IOC              (1 << 5)
#define TRB_TR_IDT              (1 << 6)
#define TRB_TR_DIR              (1 << 16)
#define TRB_TR_TRT_IN           (3 << 16)
#define TRB_TR_SIA              (1U << 31)
#define TRB_TYPE(t)             ((t) << 10)
#define TRB_GET_TYPE(control)   (((control) >> 10) & 0x3f)
#define TRB_GET_CCODE(status)   ((status) >> 24)
#define TRB_GET_SLOT(control)   ((control) >> 24)

#define TR_NORMAL              1
#define TR_SETUP               2
#define TR_DATA                3
#define TR_STATUS              4
#define TR_ISOCH                5
#define CR_ENABLE_SLOT          9
#define CR_ADDRESS_DEVICE       11
#define CR_CONFIGURE_ENDPOINT   12
#define ER_TRANSFER             32
#define ER_COMMAND_COMPLETE     33
#define CC_SUCCESS              1
#define CC_TRB_ERROR            5

#define EP_TYPE_ISOCH_OUT       1
#define EP_TYPE_CONTROL         4
#define EP_TYPE_ISOCH_IN        5
#define EP_TYPE_INTR_IN         7

#define XHCI_RING_TRBS          64
#define XHCI_MICROFRAME_NS      125000
/* in the PCI hole of the pc machine, nothing is mapped there */
#define XHCI_UNASSIGNED_ADDR    0xf0000000

typedef struct XHCITest {
    QTestState *qts;
    QGuestAllocator alloc;
    QPCIBus *bus;
    struct qhc hc;
    uint32_t oper, runtime, doorbell;
    uint64_t dcbaa, cmd_ring, event_ring, input_ctx;
    unsigned int cmd_idx, event_idx;
    unsigned int port, slot;
} XHCITest;

static void wait_device_deleted_event(QTestState *qtest, const char *id)
{
    QDict *resp, *data;
    const char *device;

    /*
     * Other devices might get removed along with the removed device. Skip
     * these. The device of interest will be the last one.
     */
    for (;;) {
        resp = qtest_qmp_eventwait_ref(qtest, "DEVICE_DELETED");
        data = qdict_get_qdict(resp, "data");
        device = data ? qdict_get_try_str(data, "device") : NULL;
        if (device && !strcmp(device, id)) {
            qobject_unref(resp);
            break;
        }
        qobject_unref(resp);
    }
}

/*
 * Regression test for the xHCI-PCI "host" strong-link reference cycle.
 *
 * The xHCI PCI wrapper embeds an xhci-core child whose strong "host" link
 * points back at the PCI device, forming a refcount cycle. If
 * usb_xhci_pci_exit() does not break that cycle, the device's refcount never
 * reaches 0 on unplug, device_finalize() never runs, and therefore the
 * DEVICE_DELETED event (emitted from device_finalize()) is never sent.
 *
 * This test hot-plugs an xHCI controller into an ACPI-hotpluggable bus,
 * requests its removal and waits for DEVICE_DELETED. Without the fix the event
 * is never delivered (device_finalize() is blocked), so the test would
 * hang/time out.
 */
static void test_xhci_unplug_finalize(void)
{
    QTestState *qtest;
    const char *arch = qtest_get_arch();

    if (strcmp(arch, "i386") != 0 && strcmp(arch, "x86_64") != 0) {
        g_test_skip("Test only runs on x86 (ACPI PCI hotplug)");
        return;
    }
    if (!qtest_has_device("nec-usb-xhci")) {
        g_test_skip("Device nec-usb-xhci not available");
        return;
    }

    qtest = qtest_initf("-machine pc");

    qtest_qmp_device_add(qtest, "nec-usb-xhci", "xhci-finalize", "{}");

    /*
     * Request device removal. As the guest is not running, the unplug request
     * won't be processed until the next system reset, which performs the
     * removal and triggers device_finalize() (and thus DEVICE_DELETED).
     */
    qtest_qmp_device_del_send(qtest, "xhci-finalize");
    qtest_system_reset_nowait(qtest);
    wait_device_deleted_event(qtest, "xhci-finalize");

    qtest_quit(qtest);
}

static void test_xhci_hotplug(void)
{
    usb_test_hotplug(global_qtest, "xhci", "1", NULL);
}

static void test_usb_uas_hotplug(void)
{
    QTestState *qts = global_qtest;

    qtest_qmp_device_add(qts, "usb-uas", "uas", "{}");
    qtest_qmp_device_add(qts, "scsi-hd", "scsihd", "{'drive': 'drive0'}");

    /* TODO:
        UAS HBA driver in libqos, to check that
        added disk is visible after BUS rescan
    */

    qtest_qmp_device_del(qts, "scsihd");
    qtest_qmp_device_del(qts, "uas");
}

static void test_usb_ccid_hotplug(void)
{
    QTestState *qts = global_qtest;

    qtest_qmp_device_add(qts, "usb-ccid", "ccid", "{}");
    qtest_qmp_device_del(qts, "ccid");
    /* check the device can be added again */
    qtest_qmp_device_add(qts, "usb-ccid", "ccid", "{}");
    qtest_qmp_device_del(qts, "ccid");
}

static uint32_t xhci_readl(XHCITest *x, uint32_t off)
{
    return qpci_io_readl(x->hc.dev, x->hc.bar, off);
}

static void xhci_writel(XHCITest *x, uint32_t off, uint32_t val)
{
    qpci_io_writel(x->hc.dev, x->hc.bar, off, val);
}

static void xhci_writeq(XHCITest *x, uint32_t off, uint64_t val)
{
    xhci_writel(x, off, val);
    xhci_writel(x, off + 4, val >> 32);
}

static uint64_t xhci_alloc_page(XHCITest *x)
{
    uint64_t addr = guest_alloc(&x->alloc, 0x1000);

    qtest_memset(x->qts, addr, 0, 0x1000);
    return addr;
}

static void xhci_write_trb(XHCITest *x, uint64_t addr, uint64_t parameter,
                           uint32_t status, uint32_t control)
{
    qtest_writeq(x->qts, addr, parameter);
    qtest_writel(x->qts, addr + 8, status);
    qtest_writel(x->qts, addr + 12, control);
}

/* Fetch the next event if there is one. Does not advance the clock. */
static bool xhci_next_event(XHCITest *x, uint32_t *status, uint32_t *control)
{
    uint64_t addr = x->event_ring + 16 * x->event_idx;
    uint32_t c = qtest_readl(x->qts, addr + 12);

    if (!(c & TRB_C)) {
        return false;
    }
    if (status) {
        *status = qtest_readl(x->qts, addr + 8);
    }
    if (control) {
        *control = c;
    }
    x->event_idx++;
    g_assert_cmpuint(x->event_idx, <, XHCI_RING_TRBS);
    xhci_writeq(x, x->runtime + XHCI_ERDP, (addr + 16) | ERDP_EHB);
    return true;
}

/* Submit a command and return its completion code. */
static unsigned int xhci_submit_command(XHCITest *x, uint64_t parameter,
                                        uint32_t control, unsigned int *slot)
{
    uint32_t status;

    g_assert_cmpuint(x->cmd_idx, <, XHCI_RING_TRBS);
    xhci_write_trb(x, x->cmd_ring + 16 * x->cmd_idx++, parameter, 0,
                   control | TRB_C);
    xhci_writel(x, x->doorbell, 0);

    g_assert_true(xhci_next_event(x, &status, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_COMMAND_COMPLETE);
    if (slot) {
        *slot = TRB_GET_SLOT(control);
    }
    return TRB_GET_CCODE(status);
}

/* Submit a command that has to succeed and return the slot ID. */
static unsigned int xhci_command(XHCITest *x, uint64_t parameter,
                                 uint32_t control)
{
    unsigned int slot;

    g_assert_cmpuint(xhci_submit_command(x, parameter, control, &slot), ==,
                     CC_SUCCESS);
    return slot;
}

/*
 * Start qemu-xhci with one USB device, run the controller, enable a slot
 * for the device and fill in the input context for Address Device.
 */
static void xhci_test_init(XHCITest *x, const char *usb_device)
{
    uint64_t erst, ep0_ring;
    unsigned int maxports;

    memset(x, 0, sizeof(*x));
    /* pit=off: a long clock step would run the i8254 timer all the way */
    x->qts = qtest_initf("-machine pc,pit=off -nodefaults "
                         "-device qemu-xhci,id=xhci,addr=04.0 %s", usb_device);
    pc_alloc_init(&x->alloc, x->qts, ALLOC_NO_FLAGS);
    x->bus = qpci_new_pc(x->qts, NULL);
    qusb_pci_init_one(x->bus, &x->hc, QPCI_DEVFN(4, 0), 0);

    x->oper = qpci_io_readb(x->hc.dev, x->hc.bar, XHCI_CAPLENGTH);
    x->runtime = xhci_readl(x, XHCI_RTSOFF) & ~0x1f;
    x->doorbell = xhci_readl(x, XHCI_DBOFF) & ~0x3;
    maxports = xhci_readl(x, XHCI_HCSPARAMS1) >> 24;

    xhci_writel(x, x->oper + XHCI_USBCMD, USBCMD_HCRST);
    g_assert_false(xhci_readl(x, x->oper + XHCI_USBCMD) & USBCMD_HCRST);

    x->dcbaa = xhci_alloc_page(x);
    erst = xhci_alloc_page(x);
    x->cmd_ring = xhci_alloc_page(x);
    x->event_ring = xhci_alloc_page(x);
    x->input_ctx = xhci_alloc_page(x);

    xhci_writel(x, x->oper + XHCI_CONFIG, 1);
    xhci_writeq(x, x->oper + XHCI_DCBAAP, x->dcbaa);
    qtest_writeq(x->qts, erst, x->event_ring);
    qtest_writel(x->qts, erst + 8, XHCI_RING_TRBS);
    xhci_writel(x, x->runtime + XHCI_ERSTSZ, 1);
    xhci_writeq(x, x->runtime + XHCI_ERSTBA, erst);
    xhci_writeq(x, x->runtime + XHCI_ERDP, x->event_ring | ERDP_EHB);
    xhci_writeq(x, x->oper + XHCI_CRCR, x->cmd_ring | CRCR_RCS);
    xhci_writel(x, x->oper + XHCI_USBCMD, USBCMD_RS);
    g_assert_false(xhci_readl(x, x->oper + XHCI_USBSTS) & USBSTS_HCH);

    for (x->port = 0; x->port < maxports; x->port++) {
        if (xhci_readl(x, x->oper + XHCI_PORTSC(x->port)) & PORTSC_CCS) {
            break;
        }
    }
    g_assert_cmpuint(x->port, <, maxports);
    xhci_writel(x, x->oper + XHCI_PORTSC(x->port), PORTSC_PP | PORTSC_PR);
    while (xhci_next_event(x, NULL, NULL)) {
        /* drop the port status change events */
    }

    x->slot = xhci_command(x, 0, TRB_TYPE(CR_ENABLE_SLOT));
    qtest_writeq(x->qts, x->dcbaa + 8 * x->slot, xhci_alloc_page(x));

    /* input control context: add slot and ep0 */
    qtest_writel(x->qts, x->input_ctx + 0x04, 0x3);
    /* slot context: one context entry, root hub port */
    qtest_writel(x->qts, x->input_ctx + 0x20, 1 << 27);
    qtest_writel(x->qts, x->input_ctx + 0x24, (x->port + 1) << 16);
    /* ep0 context */
    ep0_ring = xhci_alloc_page(x);
    qtest_writel(x->qts, x->input_ctx + 0x44,
                 (64 << 16) | (EP_TYPE_CONTROL << 3));
    qtest_writeq(x->qts, x->input_ctx + 0x48, ep0_ring | 1);
}

/* xhci_test_init(), then bring the device to the Addressed state. */
static void xhci_test_start(XHCITest *x, const char *usb_device)
{
    xhci_test_init(x, usb_device);
    xhci_command(x, x->input_ctx,
                 TRB_TYPE(CR_ADDRESS_DEVICE) | (x->slot << 24));
}

/* Returns the address of the transfer ring. */
static uint64_t xhci_configure_ep(XHCITest *x, unsigned int epid,
                                  unsigned int type, unsigned int interval,
                                  unsigned int max_packet)
{
    uint64_t ring = xhci_alloc_page(x);
    uint64_t epctx = x->input_ctx + 0x20 * (epid + 1);

    qtest_memset(x->qts, x->input_ctx, 0, 0x1000);
    qtest_writel(x->qts, x->input_ctx + 0x04, (1 << epid) | 1);
    qtest_writel(x->qts, x->input_ctx + 0x20, epid << 27);
    qtest_writel(x->qts, x->input_ctx + 0x24, (x->port + 1) << 16);
    qtest_writel(x->qts, epctx + 0x00, interval << 16);
    qtest_writel(x->qts, epctx + 0x04, (max_packet << 16) | (type << 3));
    qtest_writeq(x->qts, epctx + 0x08, ring | 1);
    xhci_command(x, x->input_ctx,
                 TRB_TYPE(CR_CONFIGURE_ENDPOINT) | (x->slot << 24));
    return ring;
}

static void xhci_test_end(XHCITest *x)
{
    g_free(x->hc.dev);
    qpci_free_pc(x->bus);
    alloc_destroy(&x->alloc);
    qtest_quit(x->qts);
}

static bool xhci_test_supported(const char *usb_device)
{
    const char *arch = qtest_get_arch();

    if (strcmp(arch, "i386") != 0 && strcmp(arch, "x86_64") != 0) {
        g_test_skip("Test only runs on x86 (pc machine)");
        return false;
    }
    if (!qtest_has_device("qemu-xhci") || !qtest_has_device(usb_device)) {
        g_test_skip("Devices not available");
        return false;
    }
    return true;
}

/*
 * Address Device reads the output context pointer from the DCBAA. Point
 * DCBAAP at unassigned memory: the command has to fail instead of carrying
 * on with the zero the failed read leaves behind, which used to put the
 * contexts at guest address 0 and still report Success.
 */
static void test_xhci_address_device_dcbaa_read_error(void)
{
    uint8_t fill[64], low_mem[sizeof(fill)];
    unsigned int ccode;
    XHCITest x;

    if (!xhci_test_supported("usb-kbd")) {
        return;
    }

    xhci_test_init(&x, "-device usb-kbd");
    memset(fill, 0xaa, sizeof(fill));
    qtest_memwrite(x.qts, 0, fill, sizeof(fill));
    xhci_writeq(&x, x.oper + XHCI_DCBAAP, XHCI_UNASSIGNED_ADDR);

    ccode = xhci_submit_command(&x, x.input_ctx,
                                TRB_TYPE(CR_ADDRESS_DEVICE) | (x.slot << 24),
                                NULL);
    g_assert_cmpuint(ccode, ==, CC_TRB_ERROR);
    g_assert_cmphex(xhci_readl(&x, x.oper + XHCI_USBSTS) & USBSTS_HCE, ==,
                    USBSTS_HCE);
    qtest_memread(x.qts, 0, low_mem, sizeof(low_mem));
    g_assert_cmpmem(low_mem, sizeof(low_mem), fill, sizeof(fill));

    /* The failed command left the slot usable. */
    xhci_writeq(&x, x.oper + XHCI_DCBAAP, x.dcbaa);
    xhci_command(&x, x.input_ctx,
                 TRB_TYPE(CR_ADDRESS_DEVICE) | (x.slot << 24));

    xhci_test_end(&x);
}

/*
 * Firmware polls a keyboard, halts the controller and hands over to an
 * operating system, which reuses the memory of the rings and contexts. A key
 * pressed before the system resets the controller must not write there: the
 * endpoint context (state and dequeue pointer) used to land in its memory. A
 * controller that is only paused delivers the key when it runs again.
 */
static void test_xhci_halted_wakeup(void)
{
    uint8_t fill[0x1000], saved[0x1000], now[0x1000];
    uint64_t octx, ring, buf;
    uint32_t status, control;
    XHCITest x;

    if (!xhci_test_supported("usb-kbd")) {
        return;
    }

    xhci_test_start(&x, "-device usb-kbd");
    octx = qtest_readq(x.qts, x.dcbaa + 8 * x.slot);
    ring = xhci_configure_ep(&x, 3, EP_TYPE_INTR_IN, 7, 8);
    buf = xhci_alloc_page(&x);
    xhci_write_trb(&x, ring, buf, 8, TRB_TYPE(TR_NORMAL) | TRB_TR_IOC | TRB_C);
    xhci_writel(&x, x.doorbell + 4 * x.slot, 3);
    g_assert_false(xhci_next_event(&x, NULL, NULL));

    xhci_writel(&x, x.oper + XHCI_USBCMD, 0);
    g_assert_true(xhci_readl(&x, x.oper + XHCI_USBSTS) & USBSTS_HCH);
    qtest_memread(x.qts, octx, saved, sizeof(saved));
    memset(fill, 0xaa, sizeof(fill));
    qtest_memwrite(x.qts, octx, fill, sizeof(fill));
    qtest_memwrite(x.qts, buf, fill, sizeof(fill));

    qtest_qmp_assert_success(x.qts, "{'execute': 'input-send-event',"
        " 'arguments': {'events': [{'type': 'key', 'data': {'down': true,"
        " 'key': {'type': 'qcode', 'data': 'a'}}}]}}");
    qtest_clock_step(x.qts, 1000000000);
    qtest_memread(x.qts, octx, now, sizeof(now));
    g_assert_cmpmem(now, sizeof(now), fill, sizeof(fill));
    qtest_memread(x.qts, buf, now, sizeof(now));
    g_assert_cmpmem(now, sizeof(now), fill, sizeof(fill));
    g_assert_false(xhci_next_event(&x, NULL, NULL));

    qtest_memwrite(x.qts, octx, saved, sizeof(saved));
    xhci_writel(&x, x.oper + XHCI_USBCMD, USBCMD_RS);
    g_assert_true(xhci_next_event(&x, &status, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_TRANSFER);
    g_assert_cmpuint(TRB_GET_CCODE(status), ==, CC_SUCCESS);
    qtest_memread(x.qts, buf, now, 8);
    g_assert_cmpuint(now[2], ==, 0x04);     /* HID usage of A */

    xhci_test_end(&x);
}

/*
 * An isoch TD with SIA set is run at the next interval boundary. That has to
 * hold once the microframe index no longer fits in 32 bits as well.
 */
static void test_xhci_isoch_mfindex_32bit(void)
{
    const unsigned int interval = 6;
    uint32_t control;
    uint64_t ring;
    XHCITest x;

    if (!xhci_test_supported("usb-audio")) {
        return;
    }

    xhci_test_start(&x, "-audiodev none,id=snd0 "
                        "-device usb-audio,audiodev=snd0");
    ring = xhci_configure_ep(&x, 2, EP_TYPE_ISOCH_OUT, interval, 64);

    /* Go past 2^32 microframes and stop off an interval boundary. */
    qtest_clock_step(x.qts, (1ULL << 32) * XHCI_MICROFRAME_NS);
    qtest_clock_step(x.qts, 5 * XHCI_MICROFRAME_NS);

    xhci_write_trb(&x, ring, xhci_alloc_page(&x), 64,
                   TRB_TYPE(TR_ISOCH) | TRB_TR_SIA | TRB_TR_IOC | TRB_C);
    xhci_writel(&x, x.doorbell + 4 * x.slot, 2);
    g_assert_false(xhci_next_event(&x, NULL, NULL));

    /*
     * The streaming interface has not been enabled, so usb-audio stalls the
     * TD. What matters is when that happens.
     */
    qtest_clock_step(x.qts, XHCI_MICROFRAME_NS << interval);
    g_assert_true(xhci_next_event(&x, NULL, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_TRANSFER);

    xhci_test_end(&x);
}

static void test_xhci_intr_mfindex_32bit(void)
{
    const unsigned int interval = 6;
    const uint8_t expected[] = { 0, 0, 4, 0, 0, 0, 0, 0 };
    uint8_t report[sizeof(expected)];
    uint32_t status, control;
    uint64_t ring, data;
    XHCITest x;

    if (!xhci_test_supported("usb-kbd")) {
        return;
    }

    xhci_test_start(&x, "-device usb-kbd");
    ring = xhci_configure_ep(&x, 3, EP_TYPE_INTR_IN, interval, 8);
    data = xhci_alloc_page(&x);

    qtest_clock_step(x.qts, ((1ULL << 32) + 5) * XHCI_MICROFRAME_NS);
    /* A ready report makes an early transfer observable. */
    qtest_qmp_assert_success(x.qts,
        "{'execute': 'input-send-event', 'arguments': {'events': ["
        "{'type': 'key', 'data': {'down': true, "
        "'key': {'type': 'qcode', 'data': 'a'}}}]}}");

    xhci_write_trb(&x, ring, data, sizeof(report),
                   TRB_TYPE(TR_NORMAL) | TRB_TR_IOC | TRB_C);
    xhci_writel(&x, x.doorbell + 4 * x.slot, 3);
    g_assert_false(xhci_next_event(&x, NULL, NULL));

    qtest_clock_step(x.qts,
                     ((1U << interval) - 5) * XHCI_MICROFRAME_NS - 1);
    g_assert_false(xhci_next_event(&x, NULL, NULL));
    qtest_clock_step(x.qts, 1);
    g_assert_true(xhci_next_event(&x, &status, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_TRANSFER);
    g_assert_cmpuint(TRB_GET_CCODE(status), ==, CC_SUCCESS);
    qtest_memread(x.qts, data, report, sizeof(report));
    g_assert_cmpmem(report, sizeof(report), expected, sizeof(expected));

    xhci_test_end(&x);
}

/*
 * Configure Endpoint has to copy the slot context fields that describe a hub
 * from the input context to the output context.
 */
static void test_xhci_configure_hub_slot(void)
{
    const uint32_t dw0 = (3 << 27) | (1 << 26) | (1 << 25);
    const uint32_t dw1_ports = 8u << 24;
    const uint32_t dw2_ttt = 3 << 16;
    uint64_t ring, epctx, octx;
    XHCITest x;

    if (!xhci_test_supported("usb-hub")) {
        return;
    }

    xhci_test_start(&x, "-device usb-hub");
    ring = xhci_alloc_page(&x);
    epctx = x.input_ctx + 0x20 * 4;

    qtest_memset(x.qts, x.input_ctx, 0, 0x1000);
    qtest_writel(x.qts, x.input_ctx + 0x04, (1 << 3) | 1);
    qtest_writel(x.qts, x.input_ctx + 0x20, dw0);
    qtest_writel(x.qts, x.input_ctx + 0x24, ((x.port + 1) << 16) | dw1_ports);
    qtest_writel(x.qts, x.input_ctx + 0x28, dw2_ttt);
    qtest_writel(x.qts, epctx + 0x00, 8 << 16);
    qtest_writel(x.qts, epctx + 0x04, (2 << 16) | (EP_TYPE_INTR_IN << 3));
    qtest_writeq(x.qts, epctx + 0x08, ring | 1);
    xhci_command(&x, x.input_ctx,
                 TRB_TYPE(CR_CONFIGURE_ENDPOINT) | (x.slot << 24));

    octx = qtest_readq(x.qts, x.dcbaa + 8 * x.slot);
    g_assert_cmphex(qtest_readl(x.qts, octx) & (0x1fu << 25), ==,
                    dw0 & (0x1fu << 25));
    g_assert_cmphex(qtest_readl(x.qts, octx + 4) & (0xffu << 24), ==,
                    dw1_ports);
    g_assert_cmphex(qtest_readl(x.qts, octx + 8) & (0x3 << 16), ==, dw2_ttt);

    xhci_test_end(&x);
}

/*
 * One control transfer on endpoint 0, without data or with up to @len bytes
 * from the device into @buf. @ring is the next free TRB of the ep0 ring.
 */
static void xhci_control(XHCITest *x, uint64_t *ring, uint8_t type,
                         uint8_t request, uint16_t value, uint16_t index,
                         uint64_t buf, uint16_t len)
{
    uint64_t setup = type | ((uint64_t)request << 8) |
                     ((uint64_t)value << 16) | ((uint64_t)index << 32) |
                     ((uint64_t)len << 48);
    uint32_t status, control;

    xhci_write_trb(x, *ring, setup, 8,
                   TRB_TYPE(TR_SETUP) | TRB_TR_IDT | TRB_C |
                   (len ? TRB_TR_TRT_IN : 0));
    *ring += 16;
    if (len) {
        xhci_write_trb(x, *ring, buf, len,
                       TRB_TYPE(TR_DATA) | TRB_TR_DIR | TRB_C);
        *ring += 16;
    }
    xhci_write_trb(x, *ring, 0, 0,
                   TRB_TYPE(TR_STATUS) | TRB_TR_IOC | TRB_C |
                   (len ? 0 : TRB_TR_DIR));
    *ring += 16;
    xhci_writel(x, x->doorbell + 4 * x->slot, 1);

    g_assert_true(xhci_next_event(x, &status, &control));
    g_assert_cmpuint(TRB_GET_TYPE(control), ==, ER_TRANSFER);
    g_assert_cmpuint(TRB_GET_CCODE(status), ==, CC_SUCCESS);
}

/*
 * After Set Port Feature(PORT_RESET) a hub reports C_PORT_RESET and an
 * enabled port, but not C_PORT_ENABLE.
 */
static void test_xhci_hub_port_reset(void)
{
    uint64_t ring, buf;
    uint32_t port_status;
    XHCITest x;

    if (!xhci_test_supported("usb-hub") || !xhci_test_supported("usb-kbd")) {
        return;
    }

    xhci_test_start(&x, "-device usb-hub,port=1,bus=xhci.0 "
                        "-device usb-kbd,port=1.1,bus=xhci.0");
    ring = qtest_readq(x.qts, x.input_ctx + 0x48) & ~0xfULL;
    buf = xhci_alloc_page(&x);

    /* SetPortFeature(PORT_RESET), then GetPortStatus, both on port 1 */
    xhci_control(&x, &ring, 0x23, 3, 4, 1, 0, 0);
    xhci_control(&x, &ring, 0xa3, 0, 0, 1, buf, 4);

    port_status = qtest_readl(x.qts, buf);
    g_assert_true(port_status & (1 << 1));              /* PORT_ENABLE */
    g_assert_true(port_status & (1 << (16 + 4)));       /* C_PORT_RESET */
    g_assert_false(port_status & (1 << (16 + 1)));      /* C_PORT_ENABLE */

    xhci_test_end(&x);
}

/*
 * The endpoint type in the endpoint context is whatever the guest says. Tell
 * the controller that the interrupt endpoint of usb-kbd is isoch. The idle
 * keyboard NAKs, and the TD has to stay pending when first the kick timer and
 * then a doorbell retry it.
 */
static void test_xhci_isoch_ep_type_mismatch(void)
{
    uint64_t ring;
    XHCITest x;

    if (!xhci_test_supported("usb-kbd")) {
        return;
    }

    xhci_test_start(&x, "-device usb-kbd");
    ring = xhci_configure_ep(&x, 3, EP_TYPE_ISOCH_IN, 0, 8);

    xhci_write_trb(&x, ring, xhci_alloc_page(&x), 8,
                   TRB_TYPE(TR_ISOCH) | TRB_TR_SIA | TRB_TR_IOC | TRB_C);
    xhci_writel(&x, x.doorbell + 4 * x.slot, 3);
    qtest_clock_step(x.qts, 2 * XHCI_MICROFRAME_NS);
    xhci_writel(&x, x.doorbell + 4 * x.slot, 3);

    g_assert_false(xhci_next_event(&x, NULL, NULL));
    g_assert_cmphex(xhci_readl(&x, x.oper + XHCI_USBSTS) &
                    (USBSTS_HCH | USBSTS_HCE), ==, 0);

    xhci_test_end(&x);
}

int main(int argc, char **argv)
{
    int ret;

    g_test_init(&argc, &argv, NULL);

    qtest_add_func("/xhci/pci/hotplug", test_xhci_hotplug);
    qtest_add_func("/xhci/pci/unplug/finalize", test_xhci_unplug_finalize);
    if (qtest_has_device("usb-uas")) {
        qtest_add_func("/xhci/pci/hotplug/usb-uas", test_usb_uas_hotplug);
    }
    if (qtest_has_device("usb-ccid")) {
        qtest_add_func("/xhci/pci/hotplug/usb-ccid", test_usb_ccid_hotplug);
    }
    qtest_add_func("/xhci/pci/address-device/dcbaa-read-error",
                   test_xhci_address_device_dcbaa_read_error);
    qtest_add_func("/xhci/pci/halted/wakeup", test_xhci_halted_wakeup);
    qtest_add_func("/xhci/pci/isoch/mfindex-32bit",
                   test_xhci_isoch_mfindex_32bit);
    qtest_add_func("/xhci/pci/intr/mfindex-32bit",
                   test_xhci_intr_mfindex_32bit);
    qtest_add_func("/xhci/pci/configure-endpoint/hub-slot",
                   test_xhci_configure_hub_slot);
    qtest_add_func("/xhci/pci/hub/port-reset", test_xhci_hub_port_reset);
    qtest_add_func("/xhci/pci/isoch/ep-type-mismatch",
                   test_xhci_isoch_ep_type_mismatch);

    qtest_start("-device nec-usb-xhci,id=xhci"
                " -drive id=drive0,if=none,file=null-co://,"
                "file.read-zeroes=on,format=raw");
    ret = g_test_run();
    qtest_end();

    return ret;
}
