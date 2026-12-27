// SPDX-License-Identifier: GPL-2.0-or-later
// cap: test program for usb-webcam in a Linux guest. "cap W H mj|yu SECONDS [LEAVE]", "cap wav FILE RATE"
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <setjmp.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/videodev2.h>
#include <jpeglib.h>
static jmp_buf J; static void bye(j_common_ptr c) { longjmp(J, 1); }
static long warn;
// luma of a decoded picture at x,y; returns phase or -1
static int look(unsigned char *p, int w, int h, int st, int bpp, int full) {
    int k = 0, par = 0; int y = h * 11 / 16;
#define Y(X, Yy) p[(size_t)(Yy) * st + (X) * bpp]
    for (int i = 0; i < 6; i++) { int on = Y(w * (2 * i + 1) / 12, y) > 128; par += on; if (i < 5) k |= on << i; }
    if (!(par & 1)) return -1;
    static const int bar[8] = { 255, 226, 179, 150, 105, 76, 29, 0 };
    for (int i = 0; i < 8; i++) { int want = full ? bar[i] : 16 + bar[i] * 219 / 255; if (abs(Y(w * (2 * i + 1) / 16, h / 4) - want) > 6) return -2; }
    int box = w / 10, bx = k * (w - box) / 31; if (Y(bx + box / 2, h * 9 / 16) < 225) return -3;
    return k;
}
static int unjpeg(unsigned char *d, size_t n, int w, int h, unsigned char *out) {
    struct jpeg_decompress_struct c; struct jpeg_error_mgr e; c.err = jpeg_std_error(&e); e.error_exit = bye;
    if (setjmp(J)) { jpeg_destroy_decompress(&c); return -1; }
    jpeg_create_decompress(&c); jpeg_mem_src(&c, d, n); jpeg_read_header(&c, TRUE); c.out_color_space = JCS_YCbCr; jpeg_start_decompress(&c);
    if (c.output_width != w || c.output_height != h) longjmp(J, 1);
    while (c.output_scanline < h) { JSAMPROW r = out + c.output_scanline * w * 3; jpeg_read_scanlines(&c, &r, 1); }
    jpeg_finish_decompress(&c); warn = e.num_warnings; jpeg_destroy_decompress(&c); return warn ? -1 : 0;
}
static int video(int w, int h, int mj, double secs) {
    int fd = open("/dev/video0", O_RDWR | O_NONBLOCK); struct v4l2_format f = { .type = 1 };
    f.fmt.pix.width = w; f.fmt.pix.height = h; f.fmt.pix.pixelformat = mj ? V4L2_PIX_FMT_MJPEG : V4L2_PIX_FMT_YUYV;
    if (fd < 0 || ioctl(fd, VIDIOC_S_FMT, &f) || f.fmt.pix.width != w || f.fmt.pix.height != h) { perror("fmt"); return 1; }
    struct v4l2_requestbuffers rb = { .count = 8, .type = 1, .memory = 1 }; unsigned char *m[8]; if (ioctl(fd, VIDIOC_REQBUFS, &rb)) { perror("reqbufs"); return 1; }
    for (int i = 0; i < 8; i++) { struct v4l2_buffer b = { .type = 1, .memory = 1, .index = i }; ioctl(fd, VIDIOC_QUERYBUF, &b); m[i] = mmap(0, b.length, 3, MAP_SHARED, fd, b.m.offset); ioctl(fd, VIDIOC_QBUF, &b); }
    unsigned char *out = malloc((size_t)w * h * 3); int t = 1, n = 0, bad = 0, lost = 0, last = -1, flag = 0, end = 0; double t0 = 0, tz = 0; size_t bytes = 0;
    if (ioctl(fd, VIDIOC_STREAMON, &t)) { perror("streamon"); return 1; }
    while (tz - t0 < secs) {
        struct pollfd pf = { fd, POLLIN }; struct v4l2_buffer b = { .type = 1, .memory = 1 };
        if (poll(&pf, 1, 3000) < 1) { puts("no picture for 3 s"); end = 1; break; }
        if (ioctl(fd, VIDIOC_DQBUF, &b)) { if (errno == EAGAIN && !(pf.revents & (POLLERR | POLLHUP))) continue; printf("stream ended: %s\n", strerror(errno)); end = 2; break; }
        tz = b.timestamp.tv_sec + b.timestamp.tv_usec / 1e6; if (!n) t0 = tz; bytes += b.bytesused; if (b.flags & V4L2_BUF_FLAG_ERROR) flag++;
        int k = mj ? (unjpeg(m[b.index], b.bytesused, w, h, out) ? -9 : look(out, w, h, w * 3, 3, 1)) : b.bytesused != w * h * 2 ? -8 : look(m[b.index], w, h, w * 2, 2, 0);
        if (k < 0) { if (!bad++) printf("first bad picture: nr %d code %d bytes %u\n", n, k, b.bytesused); } else { if (last >= 0) lost += (k - last - 1) & 31; last = k; }
        n++; ioctl(fd, VIDIOC_QBUF, &b);
    }
    ioctl(fd, VIDIOC_STREAMOFF, &t); close(fd);
    printf("RESULT video %dx%d %s pictures=%d bad=%d lost=%d flagged=%d rate=%.2f kB each=%.0f end=%d\n", w, h, mj ? "MJPEG" : "YUY2", n, bad, lost, flag, n > 1 ? (n - 1) / (tz - t0) : 0, n ? bytes / 1e3 / n : 0, end);
    return bad || lost || (end && secs < 100);
}
// the tone must be 1 kHz with amplitude 16384 and no jump: s[i] + s[i-2] = 2 cos(w) s[i-1]
static int wav(char *name, int rate) {
    static int16_t s[48000 * 20]; FILE *f = fopen(name, "rb"); if (!f) return 1; fseek(f, 44, 0); int n = fread(s, 2, 48000 * 20, f), jumps = 0, peak = 0, up = 0, a = 0; double c = 2 * cos(2000 * M_PI / rate);
    while (a < n && !s[a]) a++;
    for (int i = a + 2; i < n; i++) { if (fabs(s[i] + s[i - 2] - c * s[i - 1]) > 4) jumps++; if (abs(s[i]) > peak) peak = abs(s[i]); if (s[i - 1] < 0 && s[i] >= 0) up++; }
    printf("RESULT sound rate=%d samples=%d silent at start=%d peak=%d tone=%.1f Hz jumps=%d\n", rate, n, a, peak, up / ((double)(n - a) / rate), jumps); return jumps || peak < 16000;
}
int main(int c, char **v) { return !strcmp(v[1], "wav") ? wav(v[2], atoi(v[3])) : video(atoi(v[1]), atoi(v[2]), v[3][0] == 'm', atof(v[4])); }
