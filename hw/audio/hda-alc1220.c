/*
 * Realtek ALC1220 HD Audio codec
 *
 * Every node of the chip as a desktop board's recorded codec dump shows it, with behaviour behind the verbs: samples
 * go from the link through the converters, mixers and pins only where the driver has really set the path up, at the
 * gain it has set.  What the driver does is taken from Linux's sound/hda (codecs/realtek, codecs/generic.c,
 * common/proc.c) and the HD Audio 1.0a specification.
 *
 *   -audiodev wav,id=a0,path=out.wav
 *   -device intel-hda,id=hda,device-id=0x06c8 -device hda-alc1220,id=codec,bus=hda.0,audiodev=a0
 *
 * The microphone and line jacks deliver nothing unless told to: input-rear-mic=host (or input-front-mic, input-line-in)
 * records from the audiodev, so from the host's real microphone; tone: and file: are for tests.
 *
 * What a listener at the plugged analog outputs hears goes to the audiodev.  tap=PREFIX also writes what leaves each
 * plugged output jack to PREFIX-<jack>.wav (32-bit float, at the converters' own rate), for measurements.
 *
 * Copyright (c) 2026 the Anthem authors
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "hw/core/qdev-properties.h"
#include "hw/audio/model.h"
#include "intel-hda.h"
#include "intel-hda-defs.h"
#include "migration/vmstate.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qemu/audio.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "trace.h"

#define TYPE_HDA_ALC1220 "hda-alc1220"
OBJECT_DECLARE_SIMPLE_TYPE(ALC1220State, HDA_ALC1220)

#define N_NODES         0x27    /* 0x00 root, 0x01 audio function group, 0x02-0x26 widgets */
#define NID_AFG         0x01
#define NID_COEF        0x20
#define MAX_CONN        10
#define N_COEF          127
#define N_TAGS          16
#define MAX_CH          16
#define BLOCK           512     /* frames rendered at once */
#define RING            16384   /* frames kept for the host's audio backend */
#define TICK_NS         SCALE_MS
#define AUDIT_NS        (250 * SCALE_MS)
#define TWO_PI          (2 * M_PI)

#define GUEST_ERR(fmt, ...) \
    qemu_log_mask(LOG_GUEST_ERROR, "hda-alc1220: " fmt "\n", ## __VA_ARGS__)

/* widget types */
enum { W_OUT = 0x0, W_IN = 0x1, W_MIX = 0x2, W_PIN = 0x4, W_VENDOR = 0xf };

#define WTYPE(w)        (((w) >> 20) & 0xf)
#define WCAP_STEREO     0x001
#define WCAP_IN_AMP     0x002
#define WCAP_OUT_AMP    0x004
#define WCAP_UNSOL      0x080
#define WCAP_DIGITAL    0x200
#define WCAP_POWER      0x400

#define PINCAP_PRESENCE 0x00000004
#define PINCAP_HP       0x00000008
#define PINCAP_OUT      0x00000010
#define PINCAP_IN       0x00000020
#define PINCAP_EAPD     0x00010000

#define AMP_MUTE        0x80
#define AMP_GAIN        0x7f

typedef struct ALCNode {
    uint32_t wcap;
    uint32_t pincap;
    uint32_t amp_in;
    uint32_t amp_out;
    uint32_t pcm;
    uint8_t nconn;
    uint8_t conn[MAX_CONN];
} ALCNode;

/* mute | step size | steps | offset: a step is (step size + 1) / 4 dB, offset is the step that is 0 dB */
#define AMP(mute, step, nsteps, ofs) \
    ((uint32_t)(mute) << 31 | (step) << 16 | (nsteps) << 8 | (ofs))
#define AMP_DAC     AMP(0, 0x02, 0x57, 0x57)
#define AMP_ADC     AMP(1, 0x02, 0x3f, 0x17)
#define AMP_LOOP    AMP(1, 0x05, 0x1f, 0x17)
#define AMP_SWITCH  AMP(1, 0x00, 0x00, 0x00)
#define AMP_BOOST   AMP(0, 0x27, 0x03, 0x00)

#define PCM_DAC     0x001e07e0
#define PCM_ADC     0x000e07e0
#define PCM_AFG     0x000e05f0

#define VENDOR_NODE { .wcap = 0xf00000 }
#define DAC_NODE    { .wcap = 0x00041d, .amp_out = AMP_DAC, .pcm = PCM_DAC }
#define SUM_NODE(a, b) \
    { .wcap = 0x20010b, .amp_in = AMP_SWITCH, .nconn = 2, .conn = { a, b } }
#define INPUT_MIX \
    { .wcap = 0x20010b, .amp_in = AMP_SWITCH, .nconn = 10, \
      .conn = { 0x18, 0x19, 0x1a, 0x1b, 0x1d, 0x15, 0x16, 0x17, 0x12, 0x0b } }
#define OUT_PIN(cap, from) \
    { .wcap = 0x40058d, .pincap = cap, .amp_out = AMP_SWITCH, \
      .nconn = 1, .conn = { from } }
#define IO_PIN(cap) \
    { .wcap = 0x40058f, .pincap = cap, .amp_in = AMP_BOOST, \
      .amp_out = AMP_SWITCH, .nconn = 5, \
      .conn = { 0x0c, 0x0d, 0x0e, 0x0f, 0x26 } }

static const ALCNode alc_nodes[N_NODES] = {
    [0x02] = DAC_NODE,          /* front */
    [0x03] = DAC_NODE,          /* surround */
    [0x04] = DAC_NODE,          /* centre / LFE */
    [0x05] = DAC_NODE,          /* headphones */
    [0x06] = { .wcap = 0x000611, .pcm = PCM_AFG },      /* S/PDIF */
    [0x07] = VENDOR_NODE,
    [0x08] = { .wcap = 0x10051b, .amp_in = AMP_ADC, .pcm = PCM_ADC,
               .nconn = 1, .conn = { 0x23 } },
    [0x09] = { .wcap = 0x10051b, .amp_in = AMP_ADC, .pcm = PCM_DAC,
               .nconn = 1, .conn = { 0x22 } },
    [0x0a] = VENDOR_NODE,
    [0x0b] = { .wcap = 0x20010b, .amp_in = AMP_LOOP, .nconn = 8,
               .conn = { 0x18, 0x19, 0x1a, 0x1b, 0x1d, 0x15, 0x16, 0x17 } },
    [0x0c] = SUM_NODE(0x02, 0x0b),
    [0x0d] = SUM_NODE(0x03, 0x0b),
    [0x0e] = SUM_NODE(0x04, 0x0b),
    [0x0f] = SUM_NODE(0x05, 0x0b),
    [0x10] = VENDOR_NODE,
    [0x11] = VENDOR_NODE,
    [0x12] = { .wcap = 0x40040b, .pincap = 0x00000020, .amp_in = AMP_BOOST },
    [0x13] = VENDOR_NODE,
    [0x14] = OUT_PIN(0x0001001c, 0x0c),
    [0x15] = OUT_PIN(0x00000034, 0x0d),
    [0x16] = OUT_PIN(0x00000034, 0x0e),
    [0x17] = OUT_PIN(0x00000034, 0x0f),
    [0x18] = IO_PIN(0x00003734),
    [0x19] = IO_PIN(0x0000373c),
    [0x1a] = IO_PIN(0x00003734),
    [0x1b] = IO_PIN(0x0001373c),
    [0x1c] = VENDOR_NODE,
    [0x1d] = { .wcap = 0x400400, .pincap = 0x00000020 },
    [0x1e] = { .wcap = 0x400781, .pincap = 0x00000010,
               .nconn = 1, .conn = { 0x06 } },
    [0x1f] = VENDOR_NODE,
    [0x20] = { .wcap = 0xf00040 },
    [0x21] = VENDOR_NODE,
    [0x22] = INPUT_MIX,
    [0x23] = INPUT_MIX,
    [0x24] = VENDOR_NODE,
    [0x25] = DAC_NODE,
    [0x26] = SUM_NODE(0x25, 0x0b),
};

/* the pin defaults of an ASUS Z490 desktop board; pins= changes them */
static const uint32_t alc_default_pins[N_NODES] = {
    [0x12] = 0x411111f0, [0x14] = 0x01014010, [0x15] = 0x01011012,
    [0x16] = 0x01016011, [0x17] = 0x40370000, [0x18] = 0x01a19040,
    [0x19] = 0x02a19050, [0x1a] = 0x0181304f, [0x1b] = 0x02214020,
    [0x1d] = 0x40e7e629, [0x1e] = 0x01456130,
};

/* ---------------------------------------------------------------------- */

enum { J_LINE_OUT, J_SURROUND, J_CLFE, J_REAR_MIC, J_FRONT_MIC, J_LINE_IN,
       J_HEADPHONE, J_SPDIF, N_JACKS };

static const struct {
    const char *name;
    uint8_t nid;
    bool plugged;
} alc_jacks[N_JACKS] = {
    [J_LINE_OUT]  = { "line-out",   0x14, true },
    [J_SURROUND]  = { "surround",   0x15 },
    [J_CLFE]      = { "center-lfe", 0x16 },
    [J_REAR_MIC]  = { "rear-mic",   0x18 },
    [J_FRONT_MIC] = { "front-mic",  0x19 },
    [J_LINE_IN]   = { "line-in",    0x1a },
    [J_HEADPHONE] = { "headphone",  0x1b },
    [J_SPDIF]     = { "spdif",      0x1e },
};

typedef enum { SRC_NONE, SRC_HOST, SRC_TONE, SRC_FILE } SourceKind;

/* what is plugged into an input jack */
typedef struct ALCSource {
    char *spec;
    SourceKind kind;
    double hz[2];
    double level;       /* 1.0 is the ADC's full scale at 0 dB */
    float *pcm;         /* file: stereo frames, played in a loop */
    uint32_t frames;
    uint32_t rate;
} ALCSource;

typedef struct ALCTap {
    FILE *f;
    uint32_t rate;
    uint32_t frames;
    unsigned serial;
} ALCTap;

typedef struct ALCWidget {
    uint8_t amp_in[MAX_CONN][2];
    uint8_t amp_out[2];
    uint8_t sel;
    uint8_t pinctl;
    uint8_t eapd;
    uint8_t unsol;
    uint8_t power;
    uint8_t conv;       /* stream tag << 4 | first channel */
    uint8_t sdi;
    uint8_t proc;
    uint16_t fmt;
    uint32_t digi;
    uint32_t cfg;
} ALCWidget;

/* a running stream on the link */
typedef struct ALCLink {
    bool running;
    uint16_t fmt;       /* the controller's */
    uint32_t rate;
    uint32_t nch;
    uint32_t bytes;     /* of a sample's container */
    double frac;        /* output: position between prev[] and the next frame */
    float prev[MAX_CH];
    float *buf;         /* output: BLOCK frames of nch samples */
    int64_t start;      /* input: its own clock */
    int64_t done;
} ALCLink;

/* one evaluation of the signal graph */
typedef struct ALCRender {
    uint32_t gen;
    uint32_t rate;
    unsigned n;
    double t0;          /* seconds, for the sources */
    bool output;
} ALCRender;

struct ALC1220State {
    HDACodecDevice hda;

    /* properties */
    AudioBackend *audio_be;
    uint32_t vendor_id;
    uint32_t subsystem_id;
    uint32_t revision_id;
    uint32_t coef7;
    char *pins;
    char *tap_prefix;
    bool strict_reset;
    bool spdif_to_host;

    uint32_t pin_cfg[N_NODES];  /* what a power-on gives */
    ALCWidget w[N_NODES];
    uint16_t coef[N_COEF + 1];
    uint16_t coef_idx;
    uint8_t gpio[7];            /* verbs 0x715-0x71a */
    bool jack[N_JACKS];
    ALCSource src[N_JACKS];

    /* streams, by tag */
    ALCLink out[N_TAGS];
    ALCLink in[N_TAGS];
    uint32_t running_out, running_in;   /* bitmaps, for migration */
    uint32_t out_rate;
    int64_t out_start;
    int64_t out_done;
    double out_seconds;
    QEMUTimer *tick;
    bool in_tick;

    /* signal graph */
    uint32_t gen;
    uint32_t node_gen[N_NODES];
    bool node_live[N_NODES];
    float node_buf[N_NODES][2 * BLOCK];
    float src_buf[2 * BLOCK];

    /* host side */
    SWVoiceOut *vo;
    int32_t *ring;              /* stereo */
    uint32_t rpos, fill;
    bool vo_active;
    SWVoiceIn *vi;
    uint32_t vi_rate;
    int32_t *iring;
    uint32_t irpos, ifill;
    ALCTap tap[N_JACKS];

    /* diagnosis */
    QEMUTimer *audit;
    char *said[N_NODES];
};

static void alc_tick(void *opaque);

/* ---------------------------------------------------------------------- */
/* helpers                                                                */

static bool alc_fmt_rate(uint16_t fmt, uint32_t *rate)
{
    static const uint8_t mult[] = { 1, 2, 3, 4 };
    uint32_t m = (fmt >> 11) & 7, d = ((fmt >> 8) & 7) + 1;

    if (m > 3) {
        return false;
    }
    *rate = (fmt & 0x4000 ? 44100 : 48000) * mult[m] / d;
    return true;
}

static uint32_t alc_fmt_bits(uint16_t fmt)
{
    static const uint8_t bits[8] = { 8, 16, 20, 24, 32 };

    return bits[(fmt >> 4) & 7];
}

/* bit of the PCM capability for a rate, 0 if there is none */
static uint32_t alc_rate_bit(uint32_t rate)
{
    static const uint32_t rates[] = { 8000, 11025, 16000, 22050, 32000, 44100,
                                      48000, 88200, 96000, 176400, 192000,
                                      384000 };

    for (int i = 0; i < ARRAY_SIZE(rates); i++) {
        if (rates[i] == rate) {
            return 1u << i;
        }
    }
    return 0;
}

static uint32_t alc_bits_bit(uint32_t bits)
{
    switch (bits) {
    case 8:  return 1u << 16;
    case 16: return 1u << 17;
    case 20: return 1u << 18;
    case 24: return 1u << 19;
    case 32: return 1u << 20;
    }
    return 0;
}

/* NULL if the converter can do the format */
static const char *alc_bad_format(int nid, uint16_t fmt)
{
    uint32_t rate;

    if (fmt & 0x8000) {
        return (alc_nodes[nid].wcap & WCAP_DIGITAL) ? NULL : "not PCM";
    }
    if (!alc_fmt_rate(fmt, &rate) ||
        !(alc_rate_bit(rate) & alc_nodes[nid].pcm)) {
        return "a rate it does not have";
    }
    if (!(alc_bits_bit(alc_fmt_bits(fmt)) & alc_nodes[nid].pcm)) {
        return "a sample size it does not have";
    }
    return NULL;
}

static float alc_gain(uint32_t caps, uint8_t val)
{
    int step = ((caps >> 16) & 0x7f) + 1;
    int db4 = ((int)(val & AMP_GAIN) - (int)(caps & 0x7f)) * step;

    if ((val & AMP_MUTE) && (caps >> 31)) {
        return 0.0f;
    }
    return powf(10.0f, db4 / 80.0f);
}

/* the state a node is really in: never above its function group's */
static int alc_power(ALC1220State *s, int nid)
{
    int afg = s->w[NID_AFG].power;

    if (nid == NID_AFG || !(alc_nodes[nid].wcap & WCAP_POWER)) {
        return afg;
    }
    return MAX(afg, s->w[nid].power);
}

static int alc_jack_of(int nid)
{
    for (int j = 0; j < N_JACKS; j++) {
        if (alc_jacks[j].nid == nid) {
            return j;
        }
    }
    return -1;
}

static bool alc_eapd_on(ALC1220State *s, int nid)
{
    if (!(alc_nodes[nid].pincap & PINCAP_EAPD)) {
        return true;
    }
    /*
     * Coefficient 7 bit 1: the amplifier is not under the verb's control (Linux clears it, "change EAPD to verb
     * control").  Nothing else drives it in this model, so it is off then.
     */
    return (s->w[nid].eapd & 2) && !(s->coef[7] & 2);
}

/* why nothing leaves an output pin, NULL if its own settings let a signal out */
static const char *alc_pin_out_blocked(ALC1220State *s, int nid)
{
    ALCWidget *w = &s->w[nid];

    if (!(w->pinctl & 0x40)) {
        return "its output is not enabled";
    }
    if (alc_power(s, nid) != 0) {
        return "it is not in D0";
    }
    if (!alc_eapd_on(s, nid)) {
        return s->coef[7] & 2 ? "EAPD is not under verb control (coef 7)"
                              : "EAPD is off";
    }
    if ((alc_nodes[nid].wcap & WCAP_OUT_AMP) &&
        (w->amp_out[0] & AMP_MUTE) && (w->amp_out[1] & AMP_MUTE)) {
        return "its output amp is muted";
    }
    return NULL;
}

static bool alc_mic_biased(ALC1220State *s, int nid)
{
    int vref = s->w[nid].pinctl & 7;

    /* only a microphone needs a voltage: pin default device 0xa */
    return ((s->w[nid].cfg >> 20) & 0xf) != 0xa ||
           vref == 1 || vref == 4 || vref == 5;
}

/* ---------------------------------------------------------------------- */
/* input sources                                                          */

static void alc_source_clear(ALCSource *src)
{
    g_free(src->spec);
    g_free(src->pcm);
    memset(src, 0, sizeof(*src));
}

static bool alc_source_load_wav(ALCSource *src, const char *path, Error **errp)
{
    g_autofree char *data = NULL;
    g_autoptr(GError) gerr = NULL;
    gsize len, pos = 12;
    uint32_t fmt = 0, nch = 0, bits = 0;

    if (!g_file_get_contents(path, &data, &len, &gerr)) {
        error_setg(errp, "%s", gerr->message);
        return false;
    }
    if (len < 44 || memcmp(data, "RIFF", 4) || memcmp(data + 8, "WAVE", 4)) {
        error_setg(errp, "%s is not a WAV file", path);
        return false;
    }
    while (pos + 8 <= len) {
        uint32_t size = ldl_le_p(data + pos + 4);
        char *body = data + pos + 8;

        size = MIN(size, len - pos - 8);
        if (!memcmp(data + pos, "fmt ", 4) && size >= 16) {
            fmt = lduw_le_p(body);
            nch = lduw_le_p(body + 2);
            src->rate = ldl_le_p(body + 4);
            bits = lduw_le_p(body + 14);
        } else if (!memcmp(data + pos, "data", 4)) {
            uint32_t frame = nch * bits / 8;

            if (!nch || !src->rate ||
                !((fmt == 1 && bits == 16) || (fmt == 3 && bits == 32))) {
                error_setg(errp, "%s: only 16-bit PCM and 32-bit float", path);
                return false;
            }
            src->frames = size / frame;
            src->pcm = g_new0(float, 2 * (size_t)src->frames + 2);
            for (uint32_t i = 0; i < src->frames; i++) {
                for (int c = 0; c < 2; c++) {
                    char *p = body + i * frame + MIN(c, nch - 1) * bits / 8;

                    src->pcm[2 * i + c] = bits == 16 ?
                        (int16_t)lduw_le_p(p) / 32768.0f :
                        ((union { uint32_t u; float f; }){ ldl_le_p(p) }).f;
                }
            }
            return src->frames > 0;
        }
        pos += 8 + size + (size & 1);
    }
    error_setg(errp, "%s has no samples", path);
    return false;
}

/* none | host | tone:HZ[/HZ-RIGHT][@DBFS] | file:PATH */
static bool alc_source_parse(ALCSource *src, const char *spec, Error **errp)
{
    ALCSource n = { .spec = g_strdup(spec), .level = 1.0 };
    const char *p = NULL, *end;
    double db = -20.0;

    if (!*spec || !strcmp(spec, "none")) {
        n.kind = SRC_NONE;
    } else if (!strcmp(spec, "host")) {
        n.kind = SRC_HOST;
    } else if (strstart(spec, "file:", &p)) {
        n.kind = SRC_FILE;
        if (!alc_source_load_wav(&n, p, errp)) {
            alc_source_clear(&n);
            return false;
        }
    } else if (strstart(spec, "tone:", &p)) {
        n.kind = SRC_TONE;
        if (qemu_strtod(p, &end, &n.hz[0])) {
            goto bad;
        }
        n.hz[1] = n.hz[0];
        if (*end == '/' && qemu_strtod(end + 1, &end, &n.hz[1])) {
            goto bad;
        }
        if (*end == '@' && qemu_strtod(end + 1, &end, &db)) {
            goto bad;
        }
        if (*end) {
            goto bad;
        }
        n.level = pow(10.0, db / 20.0);
    } else {
        goto bad;
    }
    alc_source_clear(src);
    *src = n;
    return true;

bad:
    alc_source_clear(&n);
    error_setg(errp, "'%s': expected none, host, tone:HZ[/HZ][@DBFS] or file:PATH",
               spec);
    return false;
}

static void alc_host_in_cb(void *opaque, int avail)
{
    ALC1220State *s = opaque;

    while (avail >= 8 && s->ifill < RING) {
        uint32_t wpos = (s->irpos + s->ifill) % RING;
        uint32_t n = MIN(MIN(RING - wpos, RING - s->ifill), avail / 8);
        size_t got = audio_be_read(s->audio_be, s->vi, s->iring + 2 * wpos,
                                   n * 8) / 8;

        if (!got) {
            break;
        }
        s->ifill += got;
        avail -= got * 8;
    }
}

/* the host's recording device is opened only while a guest records from a jack that stands for it */
static void alc_host_in(ALC1220State *s, uint32_t rate)
{
    struct audsettings as = { .freq = rate, .nchannels = 2,
                              .fmt = AUDIO_FORMAT_S32,
                              .big_endian = HOST_BIG_ENDIAN };

    if (rate == s->vi_rate) {
        return;
    }
    if (s->vi) {
        audio_be_close_in(s->audio_be, s->vi);
        s->vi = NULL;
    }
    s->vi_rate = rate;
    s->irpos = s->ifill = 0;
    if (!rate) {
        return;
    }
    s->vi = audio_be_open_in(s->audio_be, NULL, "alc1220.in", s,
                             alc_host_in_cb, &as);
    if (s->vi) {
        audio_be_set_active_in(s->audio_be, s->vi, true);
    }
}

/* what an input jack's plug delivers; false: nothing */
static bool alc_source_render(ALC1220State *s, int jack, const ALCRender *r,
                              float *out)
{
    ALCSource *src = &s->src[jack];

    switch (src->kind) {
    case SRC_TONE:
        for (int c = 0; c < 2; c++) {
            double step = TWO_PI * src->hz[c] / r->rate;
            double phase = fmod(TWO_PI * src->hz[c] * r->t0, TWO_PI);

            for (unsigned i = 0; i < r->n; i++) {
                out[2 * i + c] = src->level * sin(phase + step * i);
            }
        }
        return true;
    case SRC_FILE:
        for (unsigned i = 0; i < r->n; i++) {
            double t = (r->t0 + (double)i / r->rate) * src->rate;
            uint64_t k = (uint64_t)t;
            float f = t - k;
            float *a = src->pcm + 2 * (k % src->frames);
            float *b = src->pcm + 2 * ((k + 1) % src->frames);

            out[2 * i] = a[0] + f * (b[0] - a[0]);
            out[2 * i + 1] = a[1] + f * (b[1] - a[1]);
        }
        return true;
    case SRC_HOST:
        if (r->output) {
            return false;       /* not looped back to the outputs */
        }
        alc_host_in(s, r->rate);
        memset(out, 0, r->n * 2 * sizeof(float));
        for (unsigned i = 0; i < r->n && s->ifill; i++) {
            out[2 * i] = s->iring[2 * s->irpos] / 2147483648.0f;
            out[2 * i + 1] = s->iring[2 * s->irpos + 1] / 2147483648.0f;
            s->irpos = (s->irpos + 1) % RING;
            s->ifill--;
        }
        return true;
    default:
        return false;
    }
}

/* ---------------------------------------------------------------------- */
/* the signal graph                                                       */

static const float *alc_eval(ALC1220State *s, const ALCRender *r, int nid);

static void alc_mix(float *dst, const float *a, unsigned n, float l, float r)
{
    for (unsigned i = 0; i < n; i++) {
        dst[2 * i] += a[2 * i] * l;
        dst[2 * i + 1] += a[2 * i + 1] * r;
    }
}

static bool alc_converter_ok(ALC1220State *s, int nid, const ALCLink *l)
{
    ALCWidget *w = &s->w[nid];

    return alc_power(s, nid) == 0 && w->fmt == l->fmt &&
           !alc_bad_format(nid, w->fmt) && !(w->fmt & 0x8000) &&
           (w->conv & 0xf) < l->nch &&
           (!(alc_nodes[nid].wcap & WCAP_DIGITAL) || (w->digi & 1));
}

static bool alc_eval_dac(ALC1220State *s, const ALCRender *r, int nid,
                         float *buf)
{
    ALCWidget *w = &s->w[nid];
    ALCLink *l = &s->out[w->conv >> 4];
    uint32_t ch = w->conv & 0xf, ch2;
    float gl = 1.0f, gr = 1.0f;

    if (!r->output || !(w->conv >> 4) || !l->running || !l->buf ||
        !alc_converter_ok(s, nid, l)) {
        return false;
    }
    /* a mono stream goes to both sides */
    ch2 = l->nch == 1 ? ch : ch + 1;
    if (alc_nodes[nid].wcap & WCAP_OUT_AMP) {
        gl = alc_gain(alc_nodes[nid].amp_out, w->amp_out[0]);
        gr = alc_gain(alc_nodes[nid].amp_out, w->amp_out[1]);
    }
    for (unsigned i = 0; i < r->n; i++) {
        buf[2 * i] = l->buf[i * l->nch + ch] * gl;
        buf[2 * i + 1] = ch2 < l->nch ? l->buf[i * l->nch + ch2] * gr : 0.0f;
    }
    return true;
}

static bool alc_eval_pin_in(ALC1220State *s, const ALCRender *r, int nid,
                            float *buf)
{
    ALCWidget *w = &s->w[nid];
    int jack = alc_jack_of(nid);
    uint32_t caps = alc_nodes[nid].amp_in;

    if (jack < 0 || !s->jack[jack] || !(w->pinctl & 0x20) ||
        alc_power(s, nid) != 0 || !alc_mic_biased(s, nid) ||
        !alc_source_render(s, jack, r, s->src_buf)) {
        return false;
    }
    memset(buf, 0, r->n * 2 * sizeof(float));
    alc_mix(buf, s->src_buf, r->n, caps ? alc_gain(caps, w->amp_in[0][0]) : 1,
            caps ? alc_gain(caps, w->amp_in[0][1]) : 1);
    return true;
}

static bool alc_eval_sum(ALC1220State *s, const ALCRender *r, int nid,
                         float *buf)
{
    const ALCNode *n = &alc_nodes[nid];
    ALCWidget *w = &s->w[nid];
    bool live = false;

    memset(buf, 0, r->n * 2 * sizeof(float));
    for (int i = 0; i < n->nconn; i++) {
        float gl = alc_gain(n->amp_in, w->amp_in[i][0]);
        float gr = alc_gain(n->amp_in, w->amp_in[i][1]);
        const float *a;

        if (gl == 0.0f && gr == 0.0f) {
            continue;
        }
        a = alc_eval(s, r, n->conn[i]);
        if (a) {
            alc_mix(buf, a, r->n, gl, gr);
            live = true;
        }
    }
    return live;
}

/* the signal a widget gives to the ones connected to it, NULL for silence */
static const float *alc_eval(ALC1220State *s, const ALCRender *r, int nid)
{
    float *buf = s->node_buf[nid];
    bool live = false;

    if (s->node_gen[nid] == r->gen) {
        return s->node_live[nid] ? buf : NULL;
    }
    switch (WTYPE(alc_nodes[nid].wcap)) {
    case W_OUT:
        live = alc_eval_dac(s, r, nid, buf);
        break;
    case W_MIX:
        live = alc_power(s, nid) == 0 && alc_eval_sum(s, r, nid, buf);
        break;
    case W_PIN:
        live = alc_eval_pin_in(s, r, nid, buf);
        break;
    }
    s->node_gen[nid] = r->gen;
    s->node_live[nid] = live;
    return live ? buf : NULL;
}

/* what leaves an output pin; false: silence */
static bool alc_pin_out(ALC1220State *s, const ALCRender *r, int nid,
                        float *out)
{
    const ALCNode *n = &alc_nodes[nid];
    ALCWidget *w = &s->w[nid];
    const float *a;

    memset(out, 0, r->n * 2 * sizeof(float));
    if (alc_pin_out_blocked(s, nid)) {
        return false;
    }
    a = alc_eval(s, r, n->conn[w->sel]);
    if (!a) {
        return false;
    }
    alc_mix(out, a, r->n,
            n->amp_out ? alc_gain(n->amp_out, w->amp_out[0]) : 1.0f,
            n->amp_out ? alc_gain(n->amp_out, w->amp_out[1]) : 1.0f);
    return true;
}

/* ---------------------------------------------------------------------- */
/* taps: what leaves each output jack, as a WAV file                      */

static void alc_tap_header(ALCTap *t)
{
    uint8_t h[44] = "RIFF....WAVEfmt ";
    uint32_t bytes = t->frames * 8;

    stl_le_p(h + 4, bytes + 36);
    stl_le_p(h + 16, 16);
    stw_le_p(h + 20, 3);        /* float */
    stw_le_p(h + 22, 2);
    stl_le_p(h + 24, t->rate);
    stl_le_p(h + 28, t->rate * 8);
    stw_le_p(h + 32, 8);
    stw_le_p(h + 34, 32);
    memcpy(h + 36, "data", 4);
    stl_le_p(h + 40, bytes);
    fseek(t->f, 0, SEEK_SET);
    fwrite(h, sizeof(h), 1, t->f);
    fseek(t->f, 0, SEEK_END);
    fflush(t->f);
}

static void alc_tap_close(ALCTap *t)
{
    if (t->f) {
        alc_tap_header(t);
        fclose(t->f);
        t->f = NULL;
    }
}

static void alc_tap_write(ALC1220State *s, int jack, uint32_t rate,
                          const float *buf, unsigned n)
{
    ALCTap *t = &s->tap[jack];

    if (t->f && t->rate != rate) {
        alc_tap_close(t);
    }
    if (!t->f) {
        g_autofree char *path = NULL;

        t->serial++;
        path = t->serial == 1 ?
            g_strdup_printf("%s-%s.wav", s->tap_prefix, alc_jacks[jack].name) :
            g_strdup_printf("%s-%s.%u.wav", s->tap_prefix,
                            alc_jacks[jack].name, t->serial);
        t->f = fopen(path, "wb");
        if (!t->f) {
            error_report("hda-alc1220: %s: %s", path, strerror(errno));
            g_free(s->tap_prefix);
            s->tap_prefix = NULL;
            return;
        }
        t->rate = rate;
        t->frames = 0;
        alc_tap_header(t);
    }
#if HOST_BIG_ENDIAN
#error the taps write host floats
#endif
    fwrite(buf, 8, n, t->f);
    t->frames += n;
}

/* ---------------------------------------------------------------------- */
/* streams                                                                */

static void alc_decode(const uint8_t *raw, float *dst, uint32_t samples,
                       uint32_t bytes)
{
    for (uint32_t i = 0; i < samples; i++) {
        dst[i] = bytes == 2 ? (int16_t)lduw_le_p(raw + 2 * i) / 32768.0f
                            : (int32_t)ldl_le_p(raw + 4 * i) / 2147483648.0f;
    }
}

/* n frames at the mixing rate from one link stream: at the stream's own rate, sample for sample, or interpolated */
static void alc_fetch(ALC1220State *s, int tag, unsigned n)
{
    ALCLink *l = &s->out[tag];
    double ratio = (double)l->rate / s->out_rate;
    unsigned need = ratio == 1.0 ? n : (unsigned)floor(l->frac + n * ratio);
    uint32_t frame = l->nch * l->bytes;
    g_autofree uint8_t *raw = g_malloc0(need * frame + 1);
    g_autofree float *pcm = NULL;

    if (need && !hda_codec_xfer(&s->hda, tag, true, raw, need * frame)) {
        memset(l->buf, 0, n * l->nch * sizeof(float));
        return;
    }
    if (ratio == 1.0) {
        alc_decode(raw, l->buf, n * l->nch, l->bytes);
        return;
    }
    pcm = g_new(float, (need + 1) * l->nch);
    memcpy(pcm, l->prev, l->nch * sizeof(float));
    alc_decode(raw, pcm + l->nch, need * l->nch, l->bytes);
    for (unsigned i = 0; i < n; i++) {
        double t = l->frac + (i + 1) * ratio;
        unsigned k = MIN((unsigned)t, need);
        float f = k < need ? t - k : 0;

        for (uint32_t c = 0; c < l->nch; c++) {
            float a = pcm[k * l->nch + c];
            float b = pcm[MIN(k + 1, need) * l->nch + c];

            l->buf[i * l->nch + c] = a + f * (b - a);
        }
    }
    memcpy(l->prev, pcm + need * l->nch, l->nch * sizeof(float));
    l->frac += n * ratio - need;
}

static void alc_render_out(ALC1220State *s, unsigned n)
{
    ALCRender r = { .gen = ++s->gen, .rate = s->out_rate, .n = n,
                    .t0 = s->out_seconds, .output = true };
    float jack[2 * BLOCK], sum[2 * BLOCK] = { 0 };

    for (int t = 1; t < N_TAGS; t++) {
        if (s->out[t].running) {
            alc_fetch(s, t, n);
        }
    }
    for (int j = 0; j < N_JACKS; j++) {
        int nid = alc_jacks[j].nid;
        bool live;

        if (!s->jack[j] || !(alc_nodes[nid].pincap & PINCAP_OUT)) {
            continue;
        }
        live = alc_pin_out(s, &r, nid, jack);
        /* an input jack is written only while it is turned into an output */
        if (s->tap_prefix && (live || j == J_LINE_OUT || j == J_SURROUND ||
                              j == J_CLFE || j == J_HEADPHONE ||
                              j == J_SPDIF)) {
            alc_tap_write(s, j, r.rate, jack, n);
        }
        if (live && (j != J_SPDIF || s->spdif_to_host)) {
            alc_mix(sum, jack, n, 1.0f, 1.0f);
        }
    }
    for (unsigned i = 0; i < n && s->fill < RING; i++, s->fill++) {
        uint32_t w = (s->rpos + s->fill) % RING;

        for (int c = 0; c < 2; c++) {
            float v = sum[2 * i + c];

            s->ring[2 * w + c] = v >= 1.0f ? INT32_MAX : v <= -1.0f ?
                INT32_MIN : (int32_t)(v * 2147483648.0f);
        }
    }
    s->out_seconds += (double)n / r.rate;
}

static void alc_host_out_cb(void *opaque, int avail)
{
    ALC1220State *s = opaque;
    int64_t target = s->out_rate / 48, off;

    while (avail >= 8 && s->fill) {
        uint32_t n = MIN(MIN(RING - s->rpos, s->fill), avail / 8);
        size_t done = audio_be_write(s->audio_be, s->vo, s->ring + 2 * s->rpos,
                                     n * 8) / 8;

        s->rpos = (s->rpos + done) % RING;
        s->fill -= done;
        avail -= done * 8;
        if (done < n) {
            break;
        }
    }
    if (!s->running_out) {
        if (!s->fill && s->vo_active) {
            audio_be_set_active_out(s->audio_be, s->vo, false);
            s->vo_active = false;
        }
        return;
    }
    /* follow the host's sound card when its clock is not ours: move the link's clock, never drop samples */
    off = (int64_t)s->fill - target;
    if (off > target / 2) {
        s->out_start += TICK_NS / 4;
    } else if (off < -target / 2) {
        s->out_start -= TICK_NS / 4;
    }
}

static void alc_out_clock(ALC1220State *s)
{
    uint32_t rate = 0;
    struct audsettings as = { .nchannels = 2, .fmt = AUDIO_FORMAT_S32,
                              .big_endian = HOST_BIG_ENDIAN };

    for (int t = 1; t < N_TAGS; t++) {
        if (s->out[t].running) {
            rate = MAX(rate, s->out[t].rate);
        }
    }
    if (!rate) {
        return;
    }
    if (rate == s->out_rate && s->running_out && s->out_start) {
        return;
    }
    s->out_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->out_done = 0;
    if (rate != s->out_rate || !s->vo) {
        s->out_rate = rate;
        as.freq = rate;
        s->vo = audio_be_open_out(s->audio_be, s->vo, "alc1220.out", s,
                                  alc_host_out_cb, &as);
        s->vo_active = false;
        s->fill = 0;
    }
    if (!s->vo_active) {
        /* a cushion of silence, so that the link runs at its own speed from the first sample on */
        while (s->fill < rate / 48) {
            uint32_t w = (s->rpos + s->fill++) % RING;

            s->ring[2 * w] = s->ring[2 * w + 1] = 0;
        }
        audio_be_set_active_out(s->audio_be, s->vo, true);
        s->vo_active = true;
    }
}

static void alc_run_out(ALC1220State *s, int64_t now)
{
    int64_t due;

    if (!s->running_out || !s->out_rate) {
        return;
    }
    due = muldiv64(MAX(now - s->out_start, 0), s->out_rate,
                   NANOSECONDS_PER_SECOND) - s->out_done;
    if (due > s->out_rate / 4) {
        /* the guest was held still: a gap, not a burst */
        s->out_start += muldiv64(due - s->out_rate / 100,
                                 NANOSECONDS_PER_SECOND, s->out_rate);
        due = s->out_rate / 100;
    }
    while (due > 0) {
        unsigned n = MIN(due, BLOCK);

        alc_render_out(s, n);
        s->out_done += n;
        due -= n;
    }
}

static void alc_render_in(ALC1220State *s, int tag, unsigned n)
{
    ALCLink *l = &s->in[tag];
    ALCRender r = { .gen = ++s->gen, .rate = l->rate, .n = n,
                    .t0 = (double)l->done / l->rate };
    uint32_t frame = l->nch * l->bytes;
    g_autofree uint8_t *raw = g_malloc0(n * frame);

    for (int nid = 0x08; nid <= 0x09; nid++) {
        ALCWidget *w = &s->w[nid];
        uint32_t ch = w->conv & 0xf;
        const float *a;
        float g[2];

        if (w->conv >> 4 != tag || !alc_converter_ok(s, nid, l)) {
            continue;
        }
        a = alc_eval(s, &r, alc_nodes[nid].conn[0]);
        if (!a) {
            continue;
        }
        g[0] = alc_gain(alc_nodes[nid].amp_in, w->amp_in[0][0]);
        g[1] = alc_gain(alc_nodes[nid].amp_in, w->amp_in[0][1]);
        for (unsigned i = 0; i < n; i++) {
            for (uint32_t c = 0; c < 2 && ch + c < l->nch; c++) {
                float v = a[2 * i + c] * g[c];
                uint8_t *p = raw + i * frame + (ch + c) * l->bytes;

                v = MAX(-1.0f, MIN(v, 1.0f));
                if (l->bytes == 2) {
                    stw_le_p(p, (int16_t)MIN(lrintf(v * 32768.0f), 32767));
                } else {
                    uint32_t mask = ~0u << (32 - alc_fmt_bits(l->fmt));

                    stl_le_p(p, (int32_t)MIN((double)v * 2147483648.0,
                                             2147483647.0) & mask);
                }
            }
        }
    }
    hda_codec_xfer(&s->hda, tag, false, raw, n * frame);
}

static void alc_run_in(ALC1220State *s, int64_t now)
{
    for (int t = 1; t < N_TAGS; t++) {
        ALCLink *l = &s->in[t];
        int64_t due;

        if (!l->running) {
            continue;
        }
        due = muldiv64(MAX(now - l->start, 0), l->rate,
                       NANOSECONDS_PER_SECOND) - l->done;
        if (due > l->rate / 4) {
            l->start += muldiv64(due - l->rate / 100, NANOSECONDS_PER_SECOND,
                                 l->rate);
            due = l->rate / 100;
        }
        while (due > 0) {
            unsigned n = MIN(due, BLOCK);

            alc_render_in(s, t, n);
            l->done += n;
            due -= n;
        }
    }
}

static void alc_advance(ALC1220State *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (s->in_tick) {
        return;
    }
    s->in_tick = true;
    alc_run_out(s, now);
    alc_run_in(s, now);
    s->in_tick = false;
}

static void alc_tick(void *opaque)
{
    ALC1220State *s = opaque;

    alc_advance(s);
    if (s->running_out | s->running_in) {
        timer_mod_anticipate_ns(s->tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                TICK_NS);
    }
}

static void alc_sync(HDACodecDevice *hda)
{
    alc_advance(HDA_ALC1220(hda));
}

static void alc_audit_soon(ALC1220State *s)
{
    if (s->running_out | s->running_in) {
        timer_mod(s->audit, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + AUDIT_NS);
    }
}

static void alc_link_stop(ALC1220State *s, int tag, bool output)
{
    ALCLink *l = output ? &s->out[tag] : &s->in[tag];

    if (!l->running) {
        return;
    }
    l->running = false;
    g_free(l->buf);
    l->buf = NULL;
    if (output) {
        s->running_out &= ~(1u << tag);
        alc_out_clock(s);
        if (!s->running_out) {
            s->out_start = 0;
            for (int j = 0; j < N_JACKS; j++) {
                if (s->tap[j].f) {
                    alc_tap_header(&s->tap[j]);
                }
            }
        }
    } else {
        s->running_in &= ~(1u << tag);
        if (!s->running_in) {
            alc_host_in(s, 0);
        }
    }
}

static void alc_stream(HDACodecDevice *hda, uint32_t tag, bool running,
                       bool output)
{
    ALC1220State *s = HDA_ALC1220(hda);
    ALCLink *l = output ? &s->out[tag] : &s->in[tag];
    uint32_t fmt, bits;

    if (tag == 0) {
        if (running) {
            GUEST_ERR("stream started with tag 0, which no converter takes");
        }
        return;
    }
    alc_link_stop(s, tag, output);
    if (!running) {
        return;
    }
    alc_advance(s);
    fmt = hda_codec_stream_format(hda, tag, output);
    bits = alc_fmt_bits(fmt);
    if (fmt > 0xffff || !alc_fmt_rate(fmt, &l->rate) || !bits) {
        GUEST_ERR("stream %u started with a bad format, 0x%04x", tag, fmt);
        return;
    }
    l->fmt = fmt;
    l->nch = (fmt & 0xf) + 1;
    l->bytes = bits == 8 ? 1 : bits == 16 ? 2 : 4;
    l->frac = 0;
    memset(l->prev, 0, sizeof(l->prev));
    if (l->bytes == 1) {
        GUEST_ERR("stream %u started with 8-bit samples", tag);
        return;
    }
    trace_hda_alc1220_stream(tag, output ? "out" : "in", l->rate, bits, l->nch);
    l->running = true;
    if (output) {
        l->buf = g_new0(float, BLOCK * l->nch);
        s->running_out |= 1u << tag;
        alc_out_clock(s);
    } else {
        l->start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        l->done = 0;
        s->running_in |= 1u << tag;
    }
    timer_mod_anticipate_ns(s->tick, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                            TICK_NS);
    alc_audit_soon(s);
}

/* ---------------------------------------------------------------------- */
/* diagnosis: paths a driver has only half set up                         */

/* said once for a node until it changes */
static void G_GNUC_PRINTF(3, 4) alc_say(ALC1220State *s, int nid,
                                        const char *fmt, ...)
{
    g_autofree char *msg = NULL;
    va_list ap;

    if (fmt) {
        va_start(ap, fmt);
        msg = g_strdup_vprintf(fmt, ap);
        va_end(ap);
    }
    if (msg && g_strcmp0(msg, s->said[nid])) {
        GUEST_ERR("node 0x%02x: %s", nid, msg);
    }
    g_free(s->said[nid]);
    s->said[nid] = g_steal_pointer(&msg);
}

/* does anything that nid takes in (by unmuted inputs) come from node from? */
static bool alc_hears(ALC1220State *s, int nid, int from, int depth)
{
    const ALCNode *n = &alc_nodes[nid];

    if (nid == from) {
        return true;
    }
    if (depth > 4 || (depth && WTYPE(n->wcap) != W_MIX) ||
        alc_power(s, nid) != 0) {
        return false;
    }
    if (WTYPE(n->wcap) == W_PIN) {
        return n->nconn && alc_hears(s, n->conn[s->w[nid].sel], from, depth + 1);
    }
    for (int i = 0; i < n->nconn; i++) {
        if ((s->w[nid].amp_in[i][0] & s->w[nid].amp_in[i][1] & AMP_MUTE) == 0 &&
            alc_hears(s, n->conn[i], from, depth + 1)) {
            return true;
        }
    }
    return false;
}

static void alc_audit_dac(ALC1220State *s, int nid)
{
    ALCWidget *w = &s->w[nid];
    ALCLink *l = &s->out[w->conv >> 4];
    g_autoptr(GString) why = g_string_new(NULL);
    const char *bad;

    if (!(w->conv >> 4) || !l->running) {
        alc_say(s, nid, NULL);
        return;
    }
    bad = alc_bad_format(nid, w->fmt);
    if (alc_power(s, nid) != 0) {
        alc_say(s, nid, "stream %u runs into it, but it is in D%d",
                w->conv >> 4, alc_power(s, nid));
        return;
    }
    if (bad || w->fmt != l->fmt || (w->conv & 0xf) >= l->nch) {
        alc_say(s, nid, "stream %u runs with format 0x%04x, the converter "
                "has 0x%04x from channel %u%s%s", w->conv >> 4, l->fmt,
                w->fmt, w->conv & 0xf, bad ? ": " : "", bad ?: "");
        return;
    }
    if ((alc_nodes[nid].wcap & WCAP_DIGITAL) && !(w->digi & 1)) {
        alc_say(s, nid, "stream %u runs into it, but its digital output is "
                "not enabled", w->conv >> 4);
        return;
    }
    for (int p = 0x12; p <= 0x1e; p++) {
        if (WTYPE(alc_nodes[p].wcap) != W_PIN || !alc_nodes[p].nconn) {
            continue;
        }
        bad = alc_pin_out_blocked(s, p);
        if (alc_hears(s, p, nid, 0)) {
            if (!bad) {
                alc_say(s, nid, NULL);
                return;
            }
            g_string_append_printf(why, "; pin 0x%02x takes it, but %s", p,
                                   bad);
        }
    }
    alc_say(s, nid, "stream %u runs into it and reaches no output%s",
            w->conv >> 4, why->len ? why->str :
            "; no pin selects an unmuted path from it");
}

static void alc_audit_pin(ALC1220State *s, int nid)
{
    ALCWidget *w = &s->w[nid];
    int from;

    /* an output that is on, with nothing to play */
    if (!alc_nodes[nid].nconn || !(w->pinctl & 0x40) || !s->running_out ||
        (w->amp_out[0] & w->amp_out[1] & AMP_MUTE)) {
        alc_say(s, nid, NULL);
        return;
    }
    if (alc_power(s, nid) != 0) {
        alc_say(s, nid, "output enabled, but it is in D%d", alc_power(s, nid));
        return;
    }
    from = alc_nodes[nid].conn[w->sel];
    if (WTYPE(alc_nodes[from].wcap) == W_MIX) {
        bool any = false;

        for (int i = 0; i < alc_nodes[from].nconn; i++) {
            any |= !(s->w[from].amp_in[i][0] & s->w[from].amp_in[i][1] &
                     AMP_MUTE);
        }
        if (!any) {
            alc_say(s, nid, "unmuted, but every input of mixer 0x%02x, which "
                    "it selects, is muted", from);
            return;
        }
    }
    alc_say(s, nid, NULL);
}

static void alc_audit_adc(ALC1220State *s, int nid)
{
    ALCWidget *w = &s->w[nid];
    ALCLink *l = &s->in[w->conv >> 4];
    int mix = alc_nodes[nid].conn[0];
    const char *bad = alc_bad_format(nid, w->fmt);
    bool any = false;

    if (!(w->conv >> 4) || !l->running) {
        alc_say(s, nid, NULL);
        return;
    }
    if (alc_power(s, nid) != 0) {
        alc_say(s, nid, "stream %u runs from it, but it is in D%d",
                w->conv >> 4, alc_power(s, nid));
        return;
    }
    if (bad || w->fmt != l->fmt || (w->conv & 0xf) >= l->nch) {
        alc_say(s, nid, "stream %u runs with format 0x%04x, the converter "
                "has 0x%04x%s%s", w->conv >> 4, l->fmt, w->fmt,
                bad ? ": " : "", bad ?: "");
        return;
    }
    for (int i = 0; i < alc_nodes[mix].nconn; i++) {
        int from = alc_nodes[mix].conn[i];

        if (s->w[mix].amp_in[i][0] & s->w[mix].amp_in[i][1] & AMP_MUTE) {
            continue;
        }
        if (WTYPE(alc_nodes[from].wcap) != W_PIN) {
            any = true;
        } else if (!(s->w[from].pinctl & 0x20)) {
            alc_say(s, nid, "records from pin 0x%02x, whose input is not "
                    "enabled", from);
            return;
        } else if (alc_power(s, from) != 0) {
            alc_say(s, nid, "records from pin 0x%02x, which is in D%d", from,
                    alc_power(s, from));
            return;
        } else if (!alc_mic_biased(s, from)) {
            alc_say(s, nid, "records from microphone pin 0x%02x without a "
                    "bias voltage", from);
            return;
        } else {
            any = true;
        }
    }
    if (!any) {
        alc_say(s, nid, "stream %u runs from it, but every input of mixer "
                "0x%02x is muted", w->conv >> 4, mix);
        return;
    }
    alc_say(s, nid, NULL);
}

static void alc_audit(void *opaque)
{
    ALC1220State *s = opaque;
    uint32_t taken = 0;

    for (int nid = 2; nid < N_NODES; nid++) {
        switch (WTYPE(alc_nodes[nid].wcap)) {
        case W_OUT:
            alc_audit_dac(s, nid);
            taken |= 1u << (s->w[nid].conv >> 4);
            break;
        case W_IN:
            alc_audit_adc(s, nid);
            break;
        case W_PIN:
            alc_audit_pin(s, nid);
            break;
        }
    }
    if (s->running_out & ~taken) {
        alc_say(s, NID_AFG, "output streams (tag bits 0x%x) run that no "
                "converter takes", s->running_out & ~taken);
    } else {
        alc_say(s, NID_AFG, NULL);
    }
}

/* ---------------------------------------------------------------------- */
/* verbs                                                                  */

static uint32_t alc_parameter(ALC1220State *s, int nid, uint8_t id)
{
    const ALCNode *n = &alc_nodes[nid];

    if (nid == 0) {
        switch (id) {
        case AC_PAR_VENDOR_ID:  return s->vendor_id;
        case AC_PAR_REV_ID:     return s->revision_id;
        case AC_PAR_NODE_COUNT: return 1 << 16 | 1;
        }
        return 0;
    }
    if (nid == NID_AFG) {
        switch (id) {
        case AC_PAR_NODE_COUNT:    return 2 << 16 | (N_NODES - 2);
        case AC_PAR_FUNCTION_TYPE: return 0x101;    /* audio, unsolicited */
        case AC_PAR_PCM:           return PCM_AFG;
        case AC_PAR_STREAM:        return 1;
        case AC_PAR_POWER_STATE:   return 0xc000001f;
        case AC_PAR_GPIO_CAP:      return 0x40000008;
        case AC_PAR_SUBSYSTEM_ID:  return s->subsystem_id;
        }
        return 0;
    }
    switch (id) {
    case AC_PAR_AUDIO_WIDGET_CAP: return n->wcap;
    case AC_PAR_PCM:              return n->pcm;
    case AC_PAR_STREAM:           return n->pcm ? 1 : 0;
    case AC_PAR_PIN_CAP:          return n->pincap;
    case AC_PAR_AMP_IN_CAP:       return n->amp_in;
    case AC_PAR_AMP_OUT_CAP:      return n->amp_out;
    case AC_PAR_CONNLIST_LEN:     return n->nconn;
    case AC_PAR_POWER_STATE:      return n->wcap & WCAP_POWER ? 0x8000000f : 0;
    case AC_PAR_PROC_CAP:         return nid == NID_COEF ? N_COEF << 8 : 0;
    }
    return 0;
}

static void alc_widget_reset(ALC1220State *s, int nid)
{
    const ALCNode *n = &alc_nodes[nid];
    uint32_t cfg = s->w[nid].cfg;
    ALCWidget *w = &s->w[nid];
    bool sum = WTYPE(n->wcap) == W_MIX && n->nconn == 2;

    memset(w, 0, sizeof(*w));
    w->cfg = cfg;
    w->power = 3;
    for (int i = 0; i < MAX_CONN; i++) {
        /*
         * Everything with a mute comes up muted, but the DACs' inputs of the mixers behind them: the recorded dump
         * has 0x26, which no driver had touched, that way.  strict-reset=on mutes those too.
         */
        bool open = sum && i == 0 && !s->strict_reset;

        w->amp_in[i][0] = w->amp_in[i][1] =
            (n->amp_in >> 31) && !open ? AMP_MUTE : 0;
    }
    w->amp_out[0] = w->amp_out[1] =
        n->amp_out >> 31 ? AMP_MUTE : n->amp_out & 0x7f;
    /*
     * EAPD comes up on: the dump has it on at 0x1b, where Linux never writes it.  strict-reset=on has it off, for a
     * driver that ought to turn it on itself.
     */
    w->eapd = (n->pincap & PINCAP_EAPD) && !s->strict_reset ? 2 : 0;
    /* as the untouched pins 0x17 and 0x1d have it */
    if (nid == 0x17 || nid == 0x1d) {
        w->pinctl = 0x20;
    }
}

static void alc_function_reset(ALC1220State *s)
{
    for (int t = 1; t < N_TAGS; t++) {
        alc_link_stop(s, t, true);
        alc_link_stop(s, t, false);
    }
    for (int nid = 0; nid < N_NODES; nid++) {
        alc_widget_reset(s, nid);
    }
    memset(s->coef, 0, sizeof(s->coef));
    s->coef[7] = s->coef7;
    s->coef_idx = 0;
    memset(s->gpio, 0, sizeof(s->gpio));
}

static uint32_t alc_set_amp(ALC1220State *s, int nid, uint16_t v)
{
    const ALCNode *n = &alc_nodes[nid];
    ALCWidget *w = &s->w[nid];
    uint8_t val = v & 0xff;

    for (int dir = 0; dir < 2; dir++) {
        uint32_t caps = dir ? n->amp_out : n->amp_in;
        int idx = dir ? 0 : (v >> 8) & 0xf;
        uint8_t *amp;

        if (!(v & (dir ? 0x8000 : 0x4000))) {
            continue;
        }
        if (!(n->wcap & (dir ? WCAP_OUT_AMP : WCAP_IN_AMP))) {
            GUEST_ERR("node 0x%02x has no %s amp (set to 0x%02x)", nid,
                      dir ? "output" : "input", val);
            continue;
        }
        if (!dir && idx && idx >= n->nconn) {
            GUEST_ERR("node 0x%02x has no input %d", nid, idx);
            continue;
        }
        if ((val & AMP_GAIN) > ((caps >> 8) & 0x7f)) {
            GUEST_ERR("node 0x%02x: gain 0x%02x is more than its 0x%02x steps",
                      nid, val & AMP_GAIN, (caps >> 8) & 0x7f);
            val = (val & AMP_MUTE) | ((caps >> 8) & 0x7f);
        }
        if ((val & AMP_MUTE) && !(caps >> 31)) {
            GUEST_ERR("node 0x%02x: its %s amp cannot mute", nid,
                      dir ? "output" : "input");
            val &= AMP_GAIN;
        }
        amp = dir ? w->amp_out : w->amp_in[idx];
        if (v & 0x2000) {
            amp[0] = val;
        }
        if (v & 0x1000) {
            amp[1] = val;
        }
    }
    return 0;
}

static uint32_t alc_get_amp(ALC1220State *s, int nid, uint16_t v)
{
    int side = v & 0x2000 ? 0 : 1, idx = v & 0xf;

    if (v & 0x8000) {
        return s->w[nid].amp_out[side];
    }
    return idx < MAX_CONN ? s->w[nid].amp_in[idx][side] : 0;
}

static uint32_t alc_conn_list(int nid, uint8_t first)
{
    const ALCNode *n = &alc_nodes[nid];
    uint32_t val = 0;

    for (int i = 0; i < 4 && first + i < n->nconn; i++) {
        val |= (uint32_t)n->conn[first + i] << (8 * i);
    }
    return val;
}

static void alc_set_fmt(ALC1220State *s, int nid, uint16_t fmt)
{
    const char *bad = alc_bad_format(nid, fmt);

    /* Linux leaves a converter that it has done with at 0 */
    if (bad && fmt) {
        GUEST_ERR("node 0x%02x: format 0x%04x is %s", nid, fmt, bad);
    }
    s->w[nid].fmt = fmt;
}

static void alc_command(HDACodecDevice *hda, uint32_t nid, uint32_t data)
{
    ALC1220State *s = HDA_ALC1220(hda);
    const ALCNode *n;
    ALCWidget *w;
    uint32_t verb, arg, resp = 0, type;
    bool pin, conv, changed = false;

    if ((data & 0x70000) == 0x70000) {
        verb = (data >> 8) & 0xfff;
        arg = data & 0xff;
    } else {
        verb = (data >> 8) & 0xf00;
        arg = data & 0xffff;
    }
    if (nid >= N_NODES) {
        GUEST_ERR("no node 0x%02x (verb 0x%03x)", nid, verb);
        goto out;
    }
    n = &alc_nodes[nid];
    w = &s->w[nid];
    type = nid < 2 ? W_VENDOR : WTYPE(n->wcap);
    pin = type == W_PIN;
    conv = type == W_OUT || type == W_IN;

    /* what is played so far is played with the old settings */
    if (!(verb & 0x800)) {
        alc_advance(s);
        changed = true;
    }

    switch (verb) {
    case AC_VERB_PARAMETERS:
        resp = alc_parameter(s, nid, arg);
        break;

    case AC_VERB_SET_STREAM_FORMAT:
        if (!conv) {
            goto unknown;
        }
        alc_set_fmt(s, nid, arg);
        break;
    case AC_VERB_GET_STREAM_FORMAT:
        if (!conv) {
            goto unknown;
        }
        resp = w->fmt;
        break;
    case AC_VERB_SET_AMP_GAIN_MUTE:
        alc_set_amp(s, nid, arg);
        break;
    case AC_VERB_GET_AMP_GAIN_MUTE:
        resp = alc_get_amp(s, nid, arg);
        break;

    /* the index moves on after every access */
    case AC_VERB_SET_COEF_INDEX:
    case AC_VERB_GET_COEF_INDEX:
    case AC_VERB_SET_PROC_COEF:
    case AC_VERB_GET_PROC_COEF:
        if (nid != NID_COEF) {
            goto unknown;
        }
        if (verb == AC_VERB_SET_COEF_INDEX) {
            s->coef_idx = arg;
        } else if (verb == AC_VERB_GET_COEF_INDEX) {
            resp = s->coef_idx;
        } else {
            if (s->coef_idx > N_COEF) {
                GUEST_ERR("no coefficient 0x%x", s->coef_idx);
            } else if (verb == AC_VERB_SET_PROC_COEF) {
                trace_hda_alc1220_coef(s->coef_idx, s->coef[s->coef_idx], arg);
                s->coef[s->coef_idx] = arg;
            } else {
                resp = s->coef[s->coef_idx];
            }
            s->coef_idx++;
        }
        break;

    case AC_VERB_SET_CONNECT_SEL:
        if (arg >= n->nconn) {
            GUEST_ERR("node 0x%02x has %u connections, not %u", nid, n->nconn,
                      arg + 1);
        } else if (type == W_MIX) {
            GUEST_ERR("node 0x%02x is a mixer, it has no selector", nid);
        } else {
            w->sel = arg;
        }
        break;
    case AC_VERB_GET_CONNECT_SEL:
        resp = w->sel;
        break;
    case AC_VERB_GET_CONNECT_LIST:
        resp = alc_conn_list(nid, arg);
        break;

    case AC_VERB_SET_PROC_STATE:
        w->proc = arg;
        break;
    case AC_VERB_GET_PROC_STATE:
        resp = w->proc;
        break;
    case AC_VERB_SET_SDI_SELECT:
        w->sdi = arg & 0xf;
        break;
    case AC_VERB_GET_SDI_SELECT:
        resp = w->sdi;
        break;

    case AC_VERB_SET_POWER_STATE:
        if (nid != NID_AFG && !(n->wcap & WCAP_POWER)) {
            goto unknown;
        }
        if ((arg & 0xf) > (nid == NID_AFG ? 4 : 3)) {
            GUEST_ERR("node 0x%02x has no power state %u", nid, arg & 0xf);
            break;
        }
        w->power = arg & 0xf;
        break;
    case AC_VERB_GET_POWER_STATE:
        if (nid == NID_AFG || (n->wcap & WCAP_POWER)) {
            resp = w->power | alc_power(s, nid) << 4;
        }
        break;

    case AC_VERB_SET_CHANNEL_STREAMID:
        if (!conv) {
            goto unknown;
        }
        w->conv = arg;
        break;
    case AC_VERB_GET_CONV:
        if (!conv) {
            goto unknown;
        }
        resp = w->conv;
        break;

    case AC_VERB_SET_PIN_WIDGET_CONTROL:
        if (!pin) {
            goto unknown;
        }
        if ((arg & 0x40) && !(n->pincap & PINCAP_OUT)) {
            GUEST_ERR("pin 0x%02x has no output", nid);
        }
        if ((arg & 0x20) && !(n->pincap & PINCAP_IN)) {
            GUEST_ERR("pin 0x%02x has no input", nid);
        }
        if ((arg & 0x80) && !(n->pincap & PINCAP_HP)) {
            GUEST_ERR("pin 0x%02x has no headphone amplifier", nid);
        }
        if ((arg & 7) && !(((n->pincap >> 8) & 0xff) & (1u << (arg & 7)))) {
            GUEST_ERR("pin 0x%02x has no reference voltage %u", nid, arg & 7);
        }
        w->pinctl = arg & 0xe7;
        break;
    case AC_VERB_GET_PIN_WIDGET_CONTROL:
        if (!pin) {
            goto unknown;
        }
        resp = w->pinctl;
        break;

    case AC_VERB_SET_UNSOLICITED_ENABLE:
        if (nid != NID_AFG && !(n->wcap & WCAP_UNSOL)) {
            goto unknown;
        }
        w->unsol = arg & 0xbf;
        break;
    case AC_VERB_GET_UNSOLICITED_RESPONSE:
        resp = w->unsol;
        break;

    case AC_VERB_SET_PIN_SENSE:
        if (!pin) {
            goto unknown;
        }
        break;
    case AC_VERB_GET_PIN_SENSE:
        if (!pin) {
            goto unknown;
        }
        if (n->pincap & PINCAP_PRESENCE) {
            int j = alc_jack_of(nid);

            resp = j >= 0 && s->jack[j] ? 0x80000000u : 0;
        }
        break;

    case AC_VERB_SET_EAPD_BTLENABLE:
        if (!(n->pincap & PINCAP_EAPD)) {
            goto unknown;
        }
        w->eapd = arg & 7;
        break;
    case AC_VERB_GET_EAPD_BTLENABLE:
        resp = w->eapd;
        break;

    case AC_VERB_SET_DIGI_CONVERT_1:
    case AC_VERB_SET_DIGI_CONVERT_2:
    case AC_VERB_SET_DIGI_CONVERT_3:
    case AC_VERB_SET_DIGI_CONVERT_3 + 1:
        if (!conv || !(n->wcap & WCAP_DIGITAL)) {
            goto unknown;
        }
        resp = verb >= AC_VERB_SET_DIGI_CONVERT_3 ?
            (verb - AC_VERB_SET_DIGI_CONVERT_3 + 2) * 8 :
            (verb - AC_VERB_SET_DIGI_CONVERT_1) * 8;
        w->digi = (w->digi & ~(0xffu << resp)) | arg << resp;
        resp = 0;
        break;
    case AC_VERB_GET_DIGI_CONVERT_1:
        if (!conv || !(n->wcap & WCAP_DIGITAL)) {
            goto unknown;
        }
        resp = w->digi;
        break;

    case AC_VERB_SET_GPIO_DATA ... AC_VERB_SET_GPIO_STICKY_MASK:
        if (nid != NID_AFG) {
            goto unknown;
        }
        s->gpio[verb - AC_VERB_SET_GPIO_DATA] = arg;
        break;
    case AC_VERB_GET_GPIO_DATA ... AC_VERB_GET_GPIO_STICKY_MASK:
        if (nid != NID_AFG) {
            goto unknown;
        }
        resp = s->gpio[verb - AC_VERB_GET_GPIO_DATA];
        break;

    case AC_VERB_SET_CONFIG_DEFAULT_BYTES_0 ...
         AC_VERB_SET_CONFIG_DEFAULT_BYTES_3:
        if (!pin) {
            goto unknown;
        }
        resp = (verb - AC_VERB_SET_CONFIG_DEFAULT_BYTES_0) * 8;
        w->cfg = (w->cfg & ~(0xffu << resp)) | arg << resp;
        resp = 0;
        break;
    case AC_VERB_GET_CONFIG_DEFAULT:
        if (!pin) {
            goto unknown;
        }
        resp = w->cfg;
        break;

    case AC_VERB_GET_SUBSYSTEM_ID:
        resp = s->subsystem_id;
        break;
    case AC_VERB_SET_CODEC_RESET:
        if (nid != NID_AFG) {
            goto unknown;
        }
        alc_function_reset(s);
        break;

    default:
    unknown:
        GUEST_ERR("node 0x%02x does not know verb 0x%03x (0x%x)", nid, verb,
                  arg);
        break;
    }
    if (changed) {
        alc_audit_soon(s);
    }
out:
    trace_hda_alc1220_verb(nid, verb, arg, resp);
    hda_codec_response(hda, true, resp);
}

/* ---------------------------------------------------------------------- */
/* properties that change while the machine runs                          */

static int alc_prop_index(const char *name, const char *prefix)
{
    const char *rest;

    for (int j = 0; j < N_JACKS; j++) {
        if (strstart(name, prefix, &rest) && !strcmp(rest, alc_jacks[j].name)) {
            return j;
        }
    }
    g_assert_not_reached();
}

static void alc_jack_get(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    ALC1220State *s = HDA_ALC1220(obj);

    visit_type_bool(v, name, &s->jack[alc_prop_index(name, "jack-")], errp);
}

static void alc_jack_set(Object *obj, Visitor *v, const char *name,
                         void *opaque, Error **errp)
{
    ALC1220State *s = HDA_ALC1220(obj);
    int j = alc_prop_index(name, "jack-"), nid = alc_jacks[j].nid;
    bool on;

    if (!visit_type_bool(v, name, &on, errp)) {
        return;
    }
    if (!DEVICE(obj)->realized) {
        s->jack[j] = on;
        return;
    }
    if (on == s->jack[j]) {
        return;
    }
    alc_advance(s);
    s->jack[j] = on;
    trace_hda_alc1220_jack(alc_jacks[j].name, on, s->w[nid].unsol);
    if ((s->w[nid].unsol & 0x80) &&
        (alc_nodes[nid].pincap & PINCAP_PRESENCE)) {
        hda_codec_response(&s->hda, false,
                           (uint32_t)(s->w[nid].unsol & 0x3f) << 26);
    }
    alc_audit_soon(s);
}

static void alc_input_get(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    ALC1220State *s = HDA_ALC1220(obj);
    char *spec = s->src[alc_prop_index(name, "input-")].spec;
    char *val = spec ? spec : (char *)"none";

    visit_type_str(v, name, &val, errp);
}

static void alc_input_set(Object *obj, Visitor *v, const char *name,
                          void *opaque, Error **errp)
{
    ALC1220State *s = HDA_ALC1220(obj);
    g_autofree char *val = NULL;

    if (visit_type_str(v, name, &val, errp)) {
        alc_source_parse(&s->src[alc_prop_index(name, "input-")], val, errp);
    }
}

static char *alc_tap_get(Object *obj, Error **errp)
{
    return g_strdup(HDA_ALC1220(obj)->tap_prefix ?: "");
}

/* a new prefix finishes the files of the old one; an empty one ends the recording */
static void alc_tap_set(Object *obj, const char *val, Error **errp)
{
    ALC1220State *s = HDA_ALC1220(obj);

    for (int j = 0; j < N_JACKS; j++) {
        alc_tap_close(&s->tap[j]);
        s->tap[j].serial = 0;
    }
    g_free(s->tap_prefix);
    s->tap_prefix = *val ? g_strdup(val) : NULL;
}

static int64_t alc_gain_cdb(uint32_t caps, uint8_t val)
{
    return ((int)(val & AMP_GAIN) - (int)(caps & 0x7f)) *
           (((int)(caps >> 16) & 0x7f) + 1) * 25;
}

/* one line for every output jack: what it plays, or why it is silent */
static char *alc_get_route(Object *obj, Error **errp)
{
    ALC1220State *s = HDA_ALC1220(obj);
    GString *o = g_string_new(NULL);

    for (int j = 0; j < N_JACKS; j++) {
        int nid = alc_jacks[j].nid, found = 0;
        const char *bad;

        if (!(s->w[nid].pinctl & 0x40)) {
            continue;
        }
        bad = alc_pin_out_blocked(s, nid);
        g_string_append_printf(o, "%s%s (0x%02x, %s): ", o->len ? "\n" : "",
                               alc_jacks[j].name, nid,
                               s->jack[j] ? "plugged" : "empty");
        for (int d = 2; d < N_NODES && !bad; d++) {
            if (WTYPE(alc_nodes[d].wcap) == W_OUT && alc_hears(s, nid, d, 0)) {
                uint32_t caps = alc_nodes[d].amp_out;

                found = d;
                g_string_append_printf(o, "dac 0x%02x stream %u channel %u",
                                       d, s->w[d].conv >> 4,
                                       s->w[d].conv & 0xf);
                if (caps) {
                    g_string_append_printf(o, " %.2f/%.2f dB",
                        alc_gain_cdb(caps, s->w[d].amp_out[0]) / 100.0,
                        alc_gain_cdb(caps, s->w[d].amp_out[1]) / 100.0);
                }
            }
        }
        if (bad || !found) {
            g_string_append_printf(o, "silent, %s", bad ?: "no DAC reaches it");
        }
    }
    return g_string_free(o, false);
}

/* ---------------------------------------------------------------------- */
/* device                                                                 */

/* pins=14:01014010/1b:02214020, in hexadecimal */
static bool alc_parse_pins(ALC1220State *s, Error **errp)
{
    g_auto(GStrv) list = g_strsplit(s->pins ?: "", "/", 0);

    memcpy(s->pin_cfg, alc_default_pins, sizeof(s->pin_cfg));
    for (int i = 0; list[i]; i++) {
        unsigned nid, cfg;
        char tail;

        if (sscanf(list[i], "%x:%x%c", &nid, &cfg, &tail) != 2 ||
            nid >= N_NODES || WTYPE(alc_nodes[nid].wcap) != W_PIN) {
            error_setg(errp, "pins: '%s' is not PIN:CONFIG", list[i]);
            return false;
        }
        s->pin_cfg[nid] = cfg;
    }
    return true;
}

static void alc_init(HDACodecDevice *hda, Error **errp)
{
    ALC1220State *s = HDA_ALC1220(hda);
    struct audsettings as = { .freq = 48000, .nchannels = 2,
                              .fmt = AUDIO_FORMAT_S32,
                              .big_endian = HOST_BIG_ENDIAN };

    if (!audio_be_check(&s->audio_be, errp) || !alc_parse_pins(s, errp)) {
        return;
    }
    s->ring = g_new0(int32_t, 2 * RING);
    s->iring = g_new0(int32_t, 2 * RING);
    s->tick = timer_new_ns(QEMU_CLOCK_VIRTUAL, alc_tick, s);
    s->audit = timer_new_ns(QEMU_CLOCK_VIRTUAL, alc_audit, s);
    s->out_rate = as.freq;
    s->vo = audio_be_open_out(s->audio_be, NULL, "alc1220.out", s,
                              alc_host_out_cb, &as);
    for (int nid = 0; nid < N_NODES; nid++) {
        s->w[nid].cfg = s->pin_cfg[nid];
    }
    alc_function_reset(s);
}

static void alc_exit(HDACodecDevice *hda)
{
    ALC1220State *s = HDA_ALC1220(hda);

    for (int t = 1; t < N_TAGS; t++) {
        alc_link_stop(s, t, true);
        alc_link_stop(s, t, false);
    }
    timer_free(s->tick);
    timer_free(s->audit);
    audio_be_close_out(s->audio_be, s->vo);
    for (int j = 0; j < N_JACKS; j++) {
        alc_tap_close(&s->tap[j]);
        alc_source_clear(&s->src[j]);
    }
    for (int nid = 0; nid < N_NODES; nid++) {
        g_free(s->said[nid]);
    }
    g_free(s->ring);
    g_free(s->iring);
    g_free(s->tap_prefix);
    s->tap_prefix = NULL;
}

/* link reset and machine reset; the pin defaults the firmware wrote last through a link reset, as on the chip */
static void alc_reset(DeviceState *dev)
{
    alc_function_reset(HDA_ALC1220(dev));
}

static void alc_instance_init(Object *obj)
{
    ALC1220State *s = HDA_ALC1220(obj);

    for (int j = 0; j < N_JACKS; j++) {
        s->jack[j] = alc_jacks[j].plugged;
        if (j == J_REAR_MIC || j == J_FRONT_MIC || j == J_LINE_IN) {
            alc_source_parse(&s->src[j], "none", &error_abort);
        }
    }
}

static int alc_post_load(void *opaque, int version)
{
    ALC1220State *s = opaque;
    uint32_t out = s->running_out, in = s->running_in;

    s->running_out = s->running_in = 0;
    for (int t = 1; t < N_TAGS; t++) {
        if (out & (1u << t)) {
            alc_stream(&s->hda, t, true, true);
        }
        if (in & (1u << t)) {
            alc_stream(&s->hda, t, true, false);
        }
    }
    return 0;
}

static const VMStateDescription vmstate_alc_widget = {
    .name = "hda-alc1220/widget",
    .version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_2DARRAY(amp_in, ALCWidget, MAX_CONN, 2),
        VMSTATE_UINT8_ARRAY(amp_out, ALCWidget, 2),
        VMSTATE_UINT8(sel, ALCWidget),
        VMSTATE_UINT8(pinctl, ALCWidget),
        VMSTATE_UINT8(eapd, ALCWidget),
        VMSTATE_UINT8(unsol, ALCWidget),
        VMSTATE_UINT8(power, ALCWidget),
        VMSTATE_UINT8(conv, ALCWidget),
        VMSTATE_UINT8(sdi, ALCWidget),
        VMSTATE_UINT8(proc, ALCWidget),
        VMSTATE_UINT16(fmt, ALCWidget),
        VMSTATE_UINT32(digi, ALCWidget),
        VMSTATE_UINT32(cfg, ALCWidget),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_alc1220 = {
    .name = "hda-alc1220",
    .version_id = 1,
    .post_load = alc_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(w, ALC1220State, N_NODES, 1, vmstate_alc_widget,
                             ALCWidget),
        VMSTATE_UINT16_ARRAY(coef, ALC1220State, N_COEF + 1),
        VMSTATE_UINT16(coef_idx, ALC1220State),
        VMSTATE_UINT8_ARRAY(gpio, ALC1220State, 7),
        VMSTATE_BOOL_ARRAY(jack, ALC1220State, N_JACKS),
        VMSTATE_UINT32(running_out, ALC1220State),
        VMSTATE_UINT32(running_in, ALC1220State),
        VMSTATE_END_OF_LIST()
    }
};

static const Property alc_properties[] = {
    DEFINE_AUDIO_PROPERTIES(ALC1220State, audio_be),
    DEFINE_PROP_UINT32("vendor-id", ALC1220State, vendor_id, 0x10ec1168),
    DEFINE_PROP_UINT32("subsystem-id", ALC1220State, subsystem_id, 0x10438724),
    DEFINE_PROP_UINT32("revision-id", ALC1220State, revision_id, 0x00100101),
    DEFINE_PROP_STRING("pins", ALC1220State, pins),
    /* coefficient 7 at reset; bit 1 set: EAPD is not under the verb's control */
    DEFINE_PROP_UINT32("coef7", ALC1220State, coef7, 0),
    /* every amp that can mute comes up muted and EAPD off: silent with a driver that counts on the reset state */
    DEFINE_PROP_BOOL("strict-reset", ALC1220State, strict_reset, false),
    DEFINE_PROP_BOOL("spdif-to-host", ALC1220State, spdif_to_host, false),
};

static void alc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    HDACodecDeviceClass *k = HDA_CODEC_DEVICE_CLASS(klass);

    k->init = alc_init;
    k->exit = alc_exit;
    k->command = alc_command;
    k->stream = alc_stream;
    k->sync = alc_sync;
    dc->desc = "Realtek ALC1220 HD Audio codec (desktop board)";
    dc->vmsd = &vmstate_alc1220;
    device_class_set_legacy_reset(dc, alc_reset);
    device_class_set_props(dc, alc_properties);

    for (int j = 0; j < N_JACKS; j++) {
        g_autofree char *jack = g_strdup_printf("jack-%s", alc_jacks[j].name);
        g_autofree char *in = g_strdup_printf("input-%s", alc_jacks[j].name);

        object_class_property_add(klass, jack, "bool", alc_jack_get,
                                  alc_jack_set, NULL, NULL);
        object_class_property_set_description(klass, jack,
            "something is plugged in (changes while running)");
        if (j == J_REAR_MIC || j == J_FRONT_MIC || j == J_LINE_IN) {
            object_class_property_add(klass, in, "str", alc_input_get,
                                      alc_input_set, NULL, NULL);
            object_class_property_set_description(klass, in,
                "none (the default), host (the audiodev's microphone), tone:HZ[/HZ][@DBFS] or file:WAV");
        }
    }
    object_class_property_add_str(klass, "tap", alc_tap_get, alc_tap_set);
    object_class_property_set_description(klass, "tap",
        "PREFIX: record what leaves each plugged output jack to "
        "PREFIX-<jack>.wav");
    object_class_property_add_str(klass, "route", alc_get_route, NULL);
    object_class_property_set_description(klass, "route",
        "what each enabled output plays, or why it is silent");
}

static const TypeInfo alc_info = {
    .name          = TYPE_HDA_ALC1220,
    .parent        = TYPE_HDA_CODEC_DEVICE,
    .instance_size = sizeof(ALC1220State),
    .instance_init = alc_instance_init,
    .class_init    = alc_class_init,
};

static void alc_register_types(void)
{
    type_register_static(&alc_info);
}

type_init(alc_register_types)
