/*
 * A simulated webcam that behaves like the usual ones in the shops
 * ("-device usb-webcam"), for tests of a guest's camera and sound drivers.
 *
 * High speed composite device: USB Video Class 1.0 with an ISOCHRONOUS
 * endpoint and eleven alternate settings (up to 3 x 1020 bytes a microframe),
 * MJPEG and YUY2 from 640x480 to 1920x1080, a status endpoint, a processing
 * unit; and a USB Audio Class 1.0 microphone (mono, 16 bit, 1 kHz tone).
 * Written from the public USB-IF documents "Device Class Definition for Video
 * Devices" with its payload documents and "... for Audio Devices" 1.0.
 *
 * Like a sensor, it makes a picture every interval whether the host listens or
 * not. The number of the picture (modulo 32) is drawn into it, so that a guest
 * can count the lost ones. Properties:
 *   mic=off        no microphone
 *   dht=on         MJPEG with Huffman tables (many real cameras leave them out)
 *   idle-zero=on   empty packets between pictures instead of bare headers
 *   log=FILE       control requests and one line a second while streaming
 * Read with qom-get: frames, late (never sent, the host was too slow),
 * packets, mic-packets, alt.
 *
 * SPDX-License-Identifier: MIT
 */
#include "qemu/osdep.h"
#include <jpeglib.h>
#include <math.h>
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/usb/usb.h"
#include "migration/vmstate.h"
#include "hcd-xhci-pci.h"
#include "desc.h"

#define TYPE_USB_WEBCAM "usb-webcam"
OBJECT_DECLARE_SIMPLE_TYPE(WebcamState, USB_WEBCAM)

#define PHASES 32
#define HDR 12
#define CLOCK_HZ 48000000
#define PROBE_LEN 26            /* UVC 1.0 */
#define EP_VIDEO 1
#define EP_STATUS 2
#define EP_MIC 3

struct WebcamState {
    USBDevice dev;
    bool mic, dht, idle_zero;
    char *logname;
    FILE *log;

    uint8_t probe[PROBE_LEN], commit[PROBE_LEN];
    int16_t pu[2];
    uint8_t error_code, alt;
    bool sending;
    int64_t t0;                 /* time of picture 0 of this stream */
    int64_t index;              /* picture being sent, or sent last */
    uint32_t len, off, pts;
    uint8_t *yuy2;
    uint32_t frames, late, packets;
    int64_t log_ns, last_ns;
    uint32_t gap_us;

    uint32_t mic_rate, mic_packets;
    uint64_t mic_pos;
    uint8_t mic_alt, mic_mute;
    int16_t mic_volume;
};

typedef struct Mode {
    uint8_t format, frame;
    uint16_t w, h, payload;     /* payload: MJPEG only */
    uint32_t interval[2];
} Mode;

static const Mode modes[] = {
    { 1, 1, 640, 480, 800, { 333333, 666666 } },
    { 1, 2, 1280, 720, 1984, { 333333, 666666 } },
    { 1, 3, 1920, 1080, 3060, { 333333, 666666 } },
    { 2, 1, 640, 480, 0, { 333333, 666666 } },
    { 2, 2, 1280, 720, 0, { 1000000, 2000000 } },
    { 2, 3, 1920, 1080, 0, { 2000000, 5000000 } },
};

/* pictures are the same for every camera without / with Huffman tables */
static uint8_t *jpeg[2][3][PHASES];
static uint32_t jpeg_len[2][3][PHASES];

enum { STR_MANUFACTURER = 1, STR_PRODUCT, STR_SERIAL, STR_MIC };
static const USBDescStrings webcam_strings = {
    [STR_MANUFACTURER] = "QEMU",
    [STR_PRODUCT]      = "QEMU Iso Webcam",
    [STR_SERIAL]       = "1",
    [STR_MIC]          = "QEMU Webcam Microphone",
};

#define W16(v) (v) & 0xff, ((v) >> 8) & 0xff
#define W24(v) W16((v) & 0xffff), ((v) >> 16) & 0xff
#define W32(v) W16((uint32_t)(v) & 0xffff), W16((uint32_t)(v) >> 16)
#define FRAME_DESC(sub, i, w, h, a, b) \
    34, 0x24, sub, i, 0, W16(w), W16(h), \
    W32((uint32_t)((w) * (h) * 16ull * 10000000 / (b))), \
    W32((uint32_t)((w) * (h) * 16ull * 10000000 / (a))), W32((w) * (h) * 2), \
    W32(a), 2, W32(a), W32(b)

/* ---- video control: camera 1 -> processing 2 -> USB 3 ---- */
static const uint8_t vc_header[] = {
    13, 0x24, 0x01, W16(0x0100), W16(13 + 18 + 11 + 9), W32(CLOCK_HZ), 1, 1 };
static const uint8_t vc_camera[] = {
    18, 0x24, 0x02, 1, W16(0x0201), 0, 0, W16(0), W16(0), W16(0), 3, 0, 0, 0 };
static const uint8_t vc_process[] = {
    11, 0x24, 0x05, 2, 1, W16(0), 2, W16(0x0003), 0 };
static const uint8_t vc_output[] = {
    9, 0x24, 0x03, 3, W16(0x0101), 0, 2, 0 };
static const uint8_t vc_status_cs[] = { 5, 0x25, 0x03, W16(16) };

/* ---- video streaming ---- */
#define VS_TOTAL (15 + 11 + 3 * 34 + 6 + 27 + 3 * 34 + 6)
static const uint8_t vs_input[] = {
    15, 0x24, 0x01, 2, W16(VS_TOTAL), 0x80 | EP_VIDEO, 0, 3, 0, 0, 0, 1, 0, 0 };
static const uint8_t vs_mjpeg[] = { 11, 0x24, 0x06, 1, 3, 1, 1, 0, 0, 0, 0 };
static const uint8_t vs_mj1[] = { FRAME_DESC(7, 1, 640, 480, 333333, 666666) };
static const uint8_t vs_mj2[] = { FRAME_DESC(7, 2, 1280, 720, 333333, 666666) };
static const uint8_t vs_mj3[] = {
    FRAME_DESC(7, 3, 1920, 1080, 333333, 666666) };
static const uint8_t vs_yuy2[] = {
    27, 0x24, 0x04, 2, 3,
    'Y', 'U', 'Y', '2', 0, 0, 0x10, 0, 0x80, 0, 0, 0xaa, 0, 0x38, 0x9b, 0x71,
    16, 1, 0, 0, 0, 0 };
static const uint8_t vs_yu1[] = { FRAME_DESC(5, 1, 640, 480, 333333, 666666) };
static const uint8_t vs_yu2[] = {
    FRAME_DESC(5, 2, 1280, 720, 1000000, 2000000) };
static const uint8_t vs_yu3[] = {
    FRAME_DESC(5, 3, 1920, 1080, 2000000, 5000000) };
static const uint8_t vs_color[] = { 6, 0x24, 0x0d, 1, 1, 4 };

/* ---- microphone: terminal 1 -> feature unit 2 -> USB 3 ---- */
static const uint8_t ac_header[] = {
    9, 0x24, 0x01, W16(0x0100), W16(9 + 12 + 9 + 9), 1, 3 };
static const uint8_t ac_input[] = {
    12, 0x24, 0x02, 1, W16(0x0201), 0, 1, W16(0), 0, 0 };
static const uint8_t ac_feature[] = { 9, 0x24, 0x06, 2, 1, 1, 0x03, 0, 0 };
static const uint8_t ac_output[] = { 9, 0x24, 0x03, 3, W16(0x0101), 0, 2, 0 };
static const uint8_t as_general[] = { 7, 0x24, 0x01, 3, 1, W16(1) };
static const uint8_t as_format[] = {
    17, 0x24, 0x02, 1, 1, 2, 16, 3, W24(16000), W24(32000), W24(48000) };
static const uint8_t as_endpoint[] = { 7, 0x25, 0x01, 0x01, 0, W16(0) };

#define D(x) { .length = sizeof(x), .data = x }
static USBDescOther vc_descs[] = {
    D(vc_header), D(vc_camera), D(vc_process), D(vc_output) };
static USBDescOther vs_descs[] = {
    D(vs_input), D(vs_mjpeg), D(vs_mj1), D(vs_mj2), D(vs_mj3), D(vs_color),
    D(vs_yuy2), D(vs_yu1), D(vs_yu2), D(vs_yu3), D(vs_color) };
static USBDescOther ac_descs[] = {
    D(ac_header), D(ac_input), D(ac_feature), D(ac_output) };
static USBDescOther as_descs[] = { D(as_general), D(as_format) };

#define VS_ALT(n, size, mult) { \
    .bInterfaceNumber = 1, .bAlternateSetting = n, .bInterfaceClass = 0x0e, \
    .bInterfaceSubClass = 2, .bNumEndpoints = 1, \
    .eps = (USBDescEndpoint[]) { \
        { .bEndpointAddress = USB_DIR_IN | EP_VIDEO, \
          .bmAttributes = USB_ENDPOINT_XFER_ISOC | 4, \
          .wMaxPacketSize = (size) | ((mult) - 1) << 11, .bInterval = 1 } } }

static const uint16_t alt_size[] = {
    0, 192, 384, 512, 640, 800, 944, 1280, 1600, 1984, 2688, 3060 };

static const USBDescIface video_ifs[] = {
    {
        .bInterfaceNumber = 0, .bInterfaceClass = 0x0e,
        .bInterfaceSubClass = 1, .iInterface = STR_PRODUCT,
        .ndesc = ARRAY_SIZE(vc_descs), .descs = vc_descs, .bNumEndpoints = 1,
        .eps = (USBDescEndpoint[]) {
            { .bEndpointAddress = USB_DIR_IN | EP_STATUS,
              .bmAttributes = USB_ENDPOINT_XFER_INT, .wMaxPacketSize = 16,
              .bInterval = 8, .extra = (uint8_t *)vc_status_cs },
        },
    }, {
        .bInterfaceNumber = 1, .bInterfaceClass = 0x0e,
        .bInterfaceSubClass = 2,
        .ndesc = ARRAY_SIZE(vs_descs), .descs = vs_descs,
    },
    VS_ALT(1, 192, 1), VS_ALT(2, 384, 1), VS_ALT(3, 512, 1), VS_ALT(4, 640, 1),
    VS_ALT(5, 800, 1), VS_ALT(6, 944, 1), VS_ALT(7, 640, 2), VS_ALT(8, 800, 2),
    VS_ALT(9, 992, 2), VS_ALT(10, 896, 3), VS_ALT(11, 1020, 3),
};

static const USBDescIface audio_ifs[] = {
    {
        .bInterfaceNumber = 2, .bInterfaceClass = 1, .bInterfaceSubClass = 1,
        .iInterface = STR_MIC,
        .ndesc = ARRAY_SIZE(ac_descs), .descs = ac_descs,
    }, {
        .bInterfaceNumber = 3, .bInterfaceClass = 1, .bInterfaceSubClass = 2,
    }, {
        .bInterfaceNumber = 3, .bAlternateSetting = 1, .bInterfaceClass = 1,
        .bInterfaceSubClass = 2,
        .ndesc = ARRAY_SIZE(as_descs), .descs = as_descs, .bNumEndpoints = 1,
        .eps = (USBDescEndpoint[]) {
            { .bEndpointAddress = USB_DIR_IN | EP_MIC,
              .bmAttributes = USB_ENDPOINT_XFER_ISOC | 4, .wMaxPacketSize = 100,
              .bInterval = 4, .is_audio = 1, .extra = (uint8_t *)as_endpoint },
        },
    },
};

#define VIDEO_GROUP { \
    .bFirstInterface = 0, .bInterfaceCount = 2, .bFunctionClass = 0x0e, \
    .bFunctionSubClass = 3, .iFunction = STR_PRODUCT, \
    .nif = ARRAY_SIZE(video_ifs), .ifs = video_ifs }
#define AUDIO_GROUP { \
    .bFirstInterface = 2, .bInterfaceCount = 2, .bFunctionClass = 1, \
    .bFunctionSubClass = 2, .iFunction = STR_MIC, \
    .nif = ARRAY_SIZE(audio_ifs), .ifs = audio_ifs }
#define DEVICE(name, nifs, ngroups, ...) \
static const USBDescDevice name = { \
    .bcdUSB = 0x0200, .bDeviceClass = 0xef, .bDeviceSubClass = 2, \
    .bDeviceProtocol = 1, .bMaxPacketSize0 = 64, .bNumConfigurations = 1, \
    .confs = (USBDescConfig[]) { { \
        .bNumInterfaces = nifs, .bConfigurationValue = 1, \
        .bmAttributes = USB_CFG_ATT_ONE, .bMaxPower = 250, \
        .nif_groups = ngroups, \
        .if_groups = (USBDescIfaceAssoc[]) { __VA_ARGS__ } } } }
DEVICE(dev_mic, 4, 2, VIDEO_GROUP, AUDIO_GROUP);
DEVICE(dev_plain, 2, 1, VIDEO_GROUP);

#define IDENT(product) { \
    .idVendor = 0x46f4, .idProduct = product, .bcdDevice = 0x0100, \
    .iManufacturer = STR_MANUFACTURER, .iProduct = STR_PRODUCT, \
    .iSerialNumber = STR_SERIAL }
static const USBDesc desc_mic = {
    .id = IDENT(0x0e02), .full = &dev_mic, .high = &dev_mic,
    .str = webcam_strings };
static const USBDesc desc_plain = {
    .id = IDENT(0x0e03), .full = &dev_plain, .high = &dev_plain,
    .str = webcam_strings };

static void G_GNUC_PRINTF(2, 3) webcam_log(WebcamState *s, const char *fmt, ...)
{
    va_list ap;

    if (s->log) {
        fprintf(s->log, "%.6f ",
                qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9);
        va_start(ap, fmt);
        vfprintf(s->log, fmt, ap);
        va_end(ap);
    }
}

/* ---- the picture ---- */
/*
 * Upper half: eight bars; below it a white box that moves; below that six
 * cells, the picture's number modulo 32 (lowest bit left, white = 1) and an
 * odd parity cell; the last quarter is noise, which gives MJPEG the size that
 * a real scene has.
 */
static void webcam_pixel(int w, int h, int phase, int x, int y, uint8_t *c)
{
    static const uint8_t bar[8][3] = {
        { 255, 128, 128 }, { 226, 0, 149 }, { 179, 171, 0 }, { 150, 43, 21 },
        { 105, 213, 235 }, { 76, 85, 255 }, { 29, 255, 107 }, { 0, 128, 128 },
    };
    int box = w / 10;
    int bx = phase * (w - box) / (PHASES - 1);

    if (y >= h * 3 / 4) {
        uint32_t r = (x * 73856093u) ^ (y * 19349663u);
        r = (r ^ (r >> 13)) * 1274126177u;
        c[0] = 64 + ((r >> 16) & 127), c[1] = c[2] = 128;
    } else if (y >= h * 5 / 8) {
        int cell = x * 6 / w;
        bool on = cell < 5 ? (phase >> cell) & 1 : !(ctpop32(phase) & 1);
        c[0] = on ? 255 : 0, c[1] = c[2] = 128;
    } else if (y >= h / 2 && x >= bx && x < bx + box) {
        c[0] = 255, c[1] = c[2] = 128;
    } else {
        memcpy(c, bar[x * 8 / w], 3);
    }
}

/* one line of the picture as YCbCr 4:4:4, full range */
static void webcam_line(int w, int h, int phase, int y, uint8_t *line)
{
    for (int x = 0; x < w; x++) {
        webcam_pixel(w, h, phase, x, y, line + x * 3);
    }
}

static void webcam_draw_yuy2(uint8_t *p, int w, int h, int phase)
{
    g_autofree uint8_t *line = g_malloc(w * 3);
    int part = -1;

    for (int y = 0; y < h; y++, p += w * 2) {
        int now = y >= h * 3 / 4 ? 1000 + y : y >= h * 5 / 8 ? 2 : y >= h / 2;

        if (now == part) {      /* same as the line above */
            memcpy(p, p - w * 2, w * 2);
            continue;
        }
        part = now;
        webcam_line(w, h, phase, y, line);
        for (int x = 0; x < w; x += 2) {
            const uint8_t *c = line + x * 3;
            p[x * 2] = 16 + c[0] * 219 / 255;
            p[x * 2 + 1] = 16 + c[1] * 224 / 255;
            p[x * 2 + 2] = 16 + c[3] * 219 / 255;
            p[x * 2 + 3] = 16 + c[2] * 224 / 255;
        }
    }
}

/* take the Huffman tables out, as many cameras do (the standard ones apply) */
static uint32_t webcam_strip_dht(uint8_t *d, uint32_t len)
{
    uint32_t in = 2, out = 2;

    while (in + 4 <= len && d[in] == 0xff && d[in + 1] != 0xda) {
        uint32_t n = 2 + lduw_be_p(d + in + 2);
        if (d[in + 1] != 0xc4) {
            memmove(d + out, d + in, n);
            out += n;
        }
        in += n;
    }
    memmove(d + out, d + in, len - in);
    return out + len - in;
}

static void webcam_make_jpegs(bool dht)
{
    for (int m = 0; m < 3; m++) {
        int w = modes[m].w, h = modes[m].h;
        g_autofree uint8_t *line = g_malloc(w * 3);

        for (int i = 0; i < PHASES && !jpeg[dht][m][i]; i++) {
            struct jpeg_compress_struct c;
            struct jpeg_error_mgr err;
            unsigned long len = 0;
            unsigned char *data = NULL;

            c.err = jpeg_std_error(&err);
            jpeg_create_compress(&c);
            jpeg_mem_dest(&c, &data, &len);
            c.image_width = w;
            c.image_height = h;
            c.input_components = 3;
            c.in_color_space = JCS_YCbCr;
            jpeg_set_defaults(&c);
            jpeg_set_quality(&c, 80, TRUE);
            c.comp_info[0].h_samp_factor = 2;   /* 4:2:2 */
            c.comp_info[0].v_samp_factor = 1;
            c.dct_method = JDCT_IFAST;
            jpeg_start_compress(&c, TRUE);
            while (c.next_scanline < h) {
                JSAMPROW row = line;
                webcam_line(w, h, i, c.next_scanline, line);
                jpeg_write_scanlines(&c, &row, 1);
            }
            jpeg_finish_compress(&c);
            jpeg_destroy_compress(&c);
            jpeg[dht][m][i] = data;
            jpeg_len[dht][m][i] = dht ? len : webcam_strip_dht(data, len);
        }
    }
}

/* ---- video stream ---- */
static const Mode *webcam_mode(const uint8_t *probe)
{
    for (int i = 0; i < ARRAY_SIZE(modes); i++) {
        if (modes[i].format == probe[2] && modes[i].frame == probe[3]) {
            return &modes[i];
        }
    }
    return NULL;
}

/* what the host asked for, corrected to what this camera can do */
static void webcam_negotiate(uint8_t *p)
{
    const Mode *m;
    uint32_t want = ldl_le_p(p + 4), interval, payload;

    p[2] = p[2] == 2 ? 2 : 1;
    p[3] = MIN(MAX(p[3], 1), 3);
    m = webcam_mode(p);
    interval = want <= m->interval[0] ||
               want - m->interval[0] < (m->interval[1] - m->interval[0]) / 2 ?
               m->interval[0] : m->interval[1];
    payload = m->payload ? m->payload :
              DIV_ROUND_UP(m->w * m->h * 2ull * 1250, interval) + HDR;
    memset(p + 8, 0, PROBE_LEN - 8);
    stl_le_p(p + 4, interval);
    stl_le_p(p + 18, m->w * m->h * 2);
    stl_le_p(p + 22, payload);
}

static void webcam_stop(WebcamState *s)
{
    if (s->alt) {
        webcam_log(s, "stop: frames %u late %u packets %u longest gap %u us\n",
                   s->frames, s->late, s->packets, s->gap_us);
    }
    s->sending = false;
    s->alt = 0;
}

static void webcam_start(WebcamState *s, int alt)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    s->alt = alt;
    s->sending = false;
    s->t0 = now + 50 * SCALE_MS;
    s->index = -1;
    s->frames = s->late = s->packets = s->gap_us = 0;
    s->log_ns = now;
    s->last_ns = 0;
}

static void webcam_video(WebcamState *s, USBPacket *p)
{
    const Mode *m = webcam_mode(s->commit);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t step = ldl_le_p(s->commit + 4) * 100ll;
    size_t room = MIN(MIN(p->iov.size, alt_size[s->alt]),
                      ldl_le_p(s->commit + 22));
    uint32_t stc = muldiv64(now, CLOCK_HZ, NANOSECONDS_PER_SECOND);
    uint8_t h[HDR] = { HDR, 0x8c };
    XHCIPciState *hc;
    uint32_t n = 0;
    int phase;

    s->packets++;
    if (s->last_ns) {
        s->gap_us = MAX(s->gap_us, (now - s->last_ns) / 1000);
    }
    s->last_ns = now;
    if (s->log && now - s->log_ns >= NANOSECONDS_PER_SECOND) {
        s->log_ns += NANOSECONDS_PER_SECOND;
        webcam_log(s, "frames %u late %u packets %u longest gap %u us\n",
                   s->frames, s->late, s->packets, s->gap_us);
    }
    if (!s->sending && now >= s->t0) {
        int64_t k = (now - s->t0) / step;
        if (k > s->index) {
            s->late += k - s->index - 1;
            s->index = k;
            s->frames++;
            s->off = 0;
            s->pts = stc;
            s->sending = true;
            phase = k % PHASES;
            if (m->format == 1) {
                s->len = jpeg_len[s->dht][m->frame - 1][phase];
            } else {
                s->len = m->w * m->h * 2;
                webcam_draw_yuy2(s->yuy2, m->w, m->h, phase);
            }
        }
    }
    if (!s->sending && s->idle_zero) {
        return;
    }
    if (room < HDR) {
        return;
    }
    if (s->sending) {
        n = MIN(room - HDR, s->len - s->off);
    }
    h[1] |= s->index & 1;
    if (s->sending && s->off + n == s->len) {
        h[1] |= 2;
    }
    stl_le_p(h + 2, s->pts);
    stl_le_p(h + 6, stc);
    hc = (XHCIPciState *)object_dynamic_cast(
        OBJECT(usb_bus_from_device(&s->dev)->qbus.parent), TYPE_XHCI_PCI);
    if (hc) {
        stw_le_p(h + 10,
                 ((now - hc->xhci.mfindex_start) / SCALE_MS) & 0x7ff);
    }
    usb_packet_copy(p, h, HDR);
    if (n) {
        const uint8_t *from = m->format == 1 ?
            jpeg[s->dht][m->frame - 1][s->index % PHASES] : s->yuy2;
        usb_packet_copy(p, (void *)(from + s->off), n);
        s->off += n;
        s->sending = s->off < s->len;
    }
}

/* ---- microphone: 1 kHz, half of full scale, one packet a millisecond ---- */
static void webcam_mic(WebcamState *s, USBPacket *p)
{
    int n = MIN(s->mic_rate / 1000, p->iov.size / 2);
    int16_t out[48];

    for (int i = 0; i < n; i++, s->mic_pos++) {
        double t = (double)(s->mic_pos % s->mic_rate) / s->mic_rate;
        out[i] = s->mic_mute ? 0 :
                 (int16_t)cpu_to_le16((int)lrint(16384 * sin(2000 * M_PI * t)));
    }
    s->mic_packets++;
    usb_packet_copy(p, out, n * 2);
}

static void webcam_data(USBDevice *dev, USBPacket *p)
{
    WebcamState *s = USB_WEBCAM(dev);

    if (p->pid == USB_TOKEN_IN && p->ep->nr == EP_VIDEO && s->alt) {
        webcam_video(s, p);
    } else if (p->pid == USB_TOKEN_IN && p->ep->nr == EP_MIC && s->mic_alt) {
        webcam_mic(s, p);
    } else if (p->pid == USB_TOKEN_IN && p->ep->nr == EP_STATUS) {
        p->status = USB_RET_NAK;
    } else {
        p->status = USB_RET_STALL;
    }
}

/* ---- control requests ---- */
enum { SET_CUR = 0x01, GET_CUR = 0x81, GET_MIN, GET_MAX, GET_RES, GET_LEN,
       GET_INFO, GET_DEF };

/* a 16 bit control; returns the length of the answer, -1 = not known */
static int webcam_word(int16_t *v, int min, int max, int res, int def, int req,
                       int length, uint8_t *data)
{
    int x;

    switch (req) {
    case SET_CUR:
        if (length < 2) {
            return -1;
        }
        *v = MIN(MAX((int16_t)lduw_le_p(data), min), max);
        return 0;
    case GET_CUR: x = *v; break;
    case GET_MIN: x = min; break;
    case GET_MAX: x = max; break;
    case GET_RES: x = res; break;
    case GET_DEF: x = def; break;
    case GET_LEN: x = 2; break;
    case GET_INFO: data[0] = 3; return 1;
    default: return -1;
    }
    stw_le_p(data, x);
    return MIN(length, 2);
}

static int webcam_stream_ctl(WebcamState *s, int sel, int req, int length,
                             uint8_t *data)
{
    uint8_t *own = sel == 1 ? s->probe : s->commit;
    uint8_t p[PROBE_LEN];

    if (sel != 1 && sel != 2) {
        return -1;
    }
    memcpy(p, own, sizeof(p));
    switch (req) {
    case SET_CUR:
        if (length < PROBE_LEN) {
            return -1;
        }
        memcpy(p, data, PROBE_LEN);
        webcam_negotiate(p);
        memcpy(own, p, PROBE_LEN);
        webcam_log(s, "%s: format %d frame %d interval %u payload %u\n",
                   sel == 1 ? "probe" : "commit", p[2], p[3], ldl_le_p(p + 4),
                   ldl_le_p(p + 22));
        return 0;
    case GET_INFO:
        data[0] = 3;
        return 1;
    case GET_LEN:
        stw_le_p(data, PROBE_LEN);
        return 2;
    case GET_MIN:
    case GET_MAX:
        stl_le_p(p + 4, webcam_mode(p)->interval[req == GET_MAX]);
        webcam_negotiate(p);
        break;
    case GET_DEF:
        memset(p, 0, sizeof(p));
        webcam_negotiate(p);
        break;
    case GET_CUR:
        break;
    default:
        return -1;
    }
    memcpy(data, p, MIN(length, PROBE_LEN));
    return MIN(length, PROBE_LEN);
}

static int webcam_class(WebcamState *s, int request, int value, int index,
                        int length, uint8_t *data)
{
    int sel = value >> 8, req = request & 0xff, to = (request >> 8) & 0x7f;
    int entity = index >> 8, iface = index & 0xff;

    if (to == 0x21 && iface == 1 && !entity) {
        return webcam_stream_ctl(s, sel, req, length, data);
    }
    if (to == 0x21 && iface == 0 && !entity && sel == 2 && req != SET_CUR) {
        data[0] = req == GET_INFO ? 1 : s->error_code;
        return 1;
    }
    if (to == 0x21 && iface == 0 && entity == 2 && (sel == 2 || sel == 3)) {
        /* brightness, contrast */
        return webcam_word(&s->pu[sel - 2], sel == 2 ? -64 : 0,
                           sel == 2 ? 64 : 95, 1, sel == 2 ? 0 : 32, req,
                           length, data);
    }
    if (s->mic && to == 0x21 && iface == 2 && entity == 2) {
        if (sel == 1 && (req == SET_CUR || req == GET_CUR)) {
            if (req == SET_CUR) {
                s->mic_mute = data[0] & 1;
                return 0;
            }
            data[0] = s->mic_mute;
            return 1;
        }
        if (sel == 2 && req != GET_INFO && req != GET_LEN && req != GET_DEF) {
            return webcam_word(&s->mic_volume, 0, 0x1e00, 0x100, 0, req,
                               length, data);
        }
    }
    if (s->mic && to == 0x22 && iface == (0x80 | EP_MIC) && sel == 1) {
        uint32_t r = s->mic_rate;
        switch (req) {
        case SET_CUR:
            r = length < 3 ? 0 : data[0] | data[1] << 8 | data[2] << 16;
            webcam_log(s, "microphone rate %u\n", r);
            if (r != 16000 && r != 32000 && r != 48000) {
                return -1;
            }
            s->mic_rate = r;
            return 0;
        case GET_MIN: r = 16000; break;
        case GET_MAX: r = 48000; break;
        case GET_RES: r = 16000; break;
        case GET_CUR: break;
        default: return -1;
        }
        data[0] = r, data[1] = r >> 8, data[2] = r >> 16;
        return MIN(length, 3);
    }
    return -1;
}

static void webcam_control(USBDevice *dev, USBPacket *p, int request, int value,
                           int index, int length, uint8_t *data)
{
    WebcamState *s = USB_WEBCAM(dev);
    int n;

    if (usb_desc_handle_control(dev, p, request, value, index, length,
                                data) >= 0) {
        return;
    }
    n = (request >> 8 & 0x60) == 0x20 ?
        webcam_class(s, request, value, index, length, data) : -1;
    if (n < 0) {
        webcam_log(s, "stall: request %04x value %04x index %04x length %d\n",
                   request, value, index, length);
        s->error_code = 6;      /* invalid control */
        p->status = USB_RET_STALL;
        return;
    }
    p->actual_length = n;
}

static void webcam_set_interface(USBDevice *dev, int iface, int old, int value)
{
    WebcamState *s = USB_WEBCAM(dev);

    webcam_log(s, "interface %d setting %d (%d bytes)\n", iface, value,
               iface == 1 ? alt_size[value] : 0);
    if (iface == 1) {
        webcam_stop(s);
        if (value) {
            webcam_start(s, value);
        }
    } else if (iface == 3) {
        if (s->mic_alt) {
            webcam_log(s, "microphone stop: %u packets\n", s->mic_packets);
        }
        s->mic_alt = value;
        s->mic_pos = 0;
        s->mic_packets = 0;
    }
}

static void webcam_reset(USBDevice *dev)
{
    WebcamState *s = USB_WEBCAM(dev);

    webcam_stop(s);
    s->mic_alt = 0;
    s->mic_rate = 48000;
    s->error_code = 0;
}

static void webcam_realize(USBDevice *dev, Error **errp)
{
    WebcamState *s = USB_WEBCAM(dev);

    if (s->logname) {
        s->log = fopen(s->logname, "a");
        if (!s->log) {
            error_setg_file_open(errp, errno, s->logname);
            return;
        }
        setvbuf(s->log, NULL, _IOLBF, 0);
    }
    dev->usb_desc = s->mic ? &desc_mic : &desc_plain;
    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    webcam_make_jpegs(s->dht);
    s->yuy2 = g_malloc(1920 * 1080 * 2);
    s->pu[1] = 32;
    webcam_negotiate(s->probe);
    webcam_negotiate(s->commit);
    webcam_reset(dev);
    webcam_log(s, "plugged in\n");
}

static void webcam_unrealize(USBDevice *dev)
{
    WebcamState *s = USB_WEBCAM(dev);

    webcam_stop(s);
    webcam_log(s, "unplugged\n");
    if (s->log) {
        fclose(s->log);
    }
    g_free(s->yuy2);
}

static int webcam_post_load(void *opaque, int version_id)
{
    WebcamState *s = opaque;
    const Mode *m = webcam_mode(s->commit);

    if (!m || !webcam_mode(s->probe) || s->alt >= ARRAY_SIZE(alt_size) ||
        s->index < -1 || !ldl_le_p(s->commit + 4) ||
        (s->mic_rate != 16000 && s->mic_rate != 32000 &&
         s->mic_rate != 48000)) {
        return -EINVAL;
    }
    if (s->sending) {
        uint32_t len = m->format == 2 ? m->w * m->h * 2 :
            jpeg_len[s->dht][m->frame - 1][MAX(s->index, 0) % PHASES];
        if (s->index < 0 || s->len != len || s->off >= len) {
            return -EINVAL;
        }
        if (m->format == 2) {
            webcam_draw_yuy2(s->yuy2, m->w, m->h, s->index % PHASES);
        }
    }
    return 0;
}

static const VMStateDescription vmstate_webcam = {
    .name = TYPE_USB_WEBCAM,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = webcam_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_USB_DEVICE(dev, WebcamState),
        VMSTATE_UINT8_ARRAY(probe, WebcamState, PROBE_LEN),
        VMSTATE_UINT8_ARRAY(commit, WebcamState, PROBE_LEN),
        VMSTATE_INT16_ARRAY(pu, WebcamState, 2),
        VMSTATE_UINT8(error_code, WebcamState),
        VMSTATE_UINT8(alt, WebcamState),
        VMSTATE_BOOL(sending, WebcamState),
        VMSTATE_INT64(t0, WebcamState),
        VMSTATE_INT64(index, WebcamState),
        VMSTATE_UINT32(len, WebcamState),
        VMSTATE_UINT32(off, WebcamState),
        VMSTATE_UINT32(pts, WebcamState),
        VMSTATE_UINT32(frames, WebcamState),
        VMSTATE_UINT32(late, WebcamState),
        VMSTATE_UINT32(packets, WebcamState),
        VMSTATE_UINT32(mic_rate, WebcamState),
        VMSTATE_UINT32(mic_packets, WebcamState),
        VMSTATE_UINT64(mic_pos, WebcamState),
        VMSTATE_UINT8(mic_alt, WebcamState),
        VMSTATE_UINT8(mic_mute, WebcamState),
        VMSTATE_INT16(mic_volume, WebcamState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property webcam_properties[] = {
    DEFINE_PROP_BOOL("mic", WebcamState, mic, true),
    DEFINE_PROP_BOOL("dht", WebcamState, dht, false),
    DEFINE_PROP_BOOL("idle-zero", WebcamState, idle_zero, false),
    DEFINE_PROP_STRING("log", WebcamState, logname),
};

static void webcam_instance_init(Object *obj)
{
    WebcamState *s = USB_WEBCAM(obj);

    object_property_add_uint32_ptr(obj, "frames", &s->frames, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "late", &s->late, OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "packets", &s->packets,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint32_ptr(obj, "mic-packets", &s->mic_packets,
                                   OBJ_PROP_FLAG_READ);
    object_property_add_uint8_ptr(obj, "alt", &s->alt, OBJ_PROP_FLAG_READ);
}

static void webcam_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);

    uc->product_desc   = "QEMU Iso Webcam";
    uc->usb_desc       = &desc_mic;
    uc->realize        = webcam_realize;
    uc->unrealize      = webcam_unrealize;
    uc->handle_reset   = webcam_reset;
    uc->handle_control = webcam_control;
    uc->handle_data    = webcam_data;
    uc->set_interface  = webcam_set_interface;
    dc->vmsd           = &vmstate_webcam;
    device_class_set_props(dc, webcam_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo webcam_info = {
    .name          = TYPE_USB_WEBCAM,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(WebcamState),
    .instance_init = webcam_instance_init,
    .class_init    = webcam_class_init,
};

static void webcam_register_types(void)
{
    type_register_static(&webcam_info);
}

type_init(webcam_register_types)
