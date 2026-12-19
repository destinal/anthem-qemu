/*
 * nvmock-client: a small test client for nv-mock's GM204 board model, run in a Linux guest with no GPU driver.
 * It maps BAR0 through sysfs and uses only what the model documents (README, "Maxwell GM204"):
 *   ids        BOOT_0 / BOOT_42
 *   gpio PIN   the pin's level (PGPIO GPIO[i] 0xd610 + 4i, IN bit 14)
 *   edid PORT  read 256 bytes of EDID over the bit-banged I2C port (PGPIO I2C[i] 0xd014 + 0x20i: SCL_OUT 0,
 *              SDA_OUT 1, MODE 3:2 (1 bit-bang), SCL_IN 4, SDA_IN 5), VESA E-DDC at 0x50
 *   vblank N   enable head 0's VBLANK interrupt (0x6100c0) and count VBLANK status bits (0x6100bc, write 1 to reset)
 *              for N ms, and the PMC summary bit (0x100 bit 26)
 *   hpdwatch N count hot-plug edges in PGPIO GPIO_INTR_0/1 (0xdc00/0xdc80) for N ms
 * SPDX-License-Identifier: MIT
 */
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static volatile uint32_t *bar0;
#define R(o) bar0[(o) / 4]
static void W(uint32_t o, uint32_t v) { bar0[o / 4] = v; }
static void dly(void) { struct timespec t = { 0, 5000 }; nanosleep(&t, 0); }
static uint64_t now_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1000ull + t.tv_nsec / 1000000; }

static uint32_t port;
static void set(int scl, int sda) { W(0xd014 + port * 0x20, (uint32_t)scl | (uint32_t)sda << 1 | 1u << 2); dly(); }
static int sda_in(void) { return (R(0xd014 + port * 0x20) >> 5) & 1; }
static void start(void) { set(1, 1); set(1, 0); set(0, 0); }
static void stop(void) { set(0, 0); set(1, 0); set(1, 1); }
static int wbyte(uint8_t b)
{
    for (int i = 7; i >= 0; i--) { int d = (b >> i) & 1; set(0, d); set(1, d); set(0, d); }
    set(0, 1); set(1, 1); int nak = sda_in(); set(0, 1);
    return !nak;
}
static uint8_t rbyte(int ack)
{
    uint8_t b = 0;
    for (int i = 0; i < 8; i++) { set(0, 1); set(1, 1); b = b << 1 | sda_in(); }
    set(0, 1); set(0, !ack); set(1, !ack); set(0, !ack); set(0, 1);
    return b;
}

int main(int argc, char **argv)
{
    const char *res = getenv("NV_RES") ? getenv("NV_RES") : "/sys/bus/pci/devices/0000:01:00.0/resource0";
    int fd = open(res, O_RDWR | O_SYNC);
    if (fd < 0 || argc < 2) { fprintf(stderr, "usage: nvmock-client ids|gpio PIN|edid PORT|vblank MS|hpdwatch MS\n"); return 2; }
    bar0 = mmap(0, 16 << 20, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (bar0 == MAP_FAILED) { perror("mmap"); return 1; }
    if (!strcmp(argv[1], "ids")) {
        printf("BOOT_0 0x%08x BOOT_42 0x%08x\n", R(0x0), R(0xa00));
    } else if (!strcmp(argv[1], "gpio")) {
        int pin = atoi(argv[2]);
        printf("GPIO %d: 0x%08x level %u\n", pin, R(0xd610 + 4 * pin), (R(0xd610 + 4 * pin) >> 14) & 1);
    } else if (!strcmp(argv[1], "edid")) {
        uint8_t e[256]; int ok = 1;
        port = atoi(argv[2]);
        start();
        if (!wbyte(0xa0)) { stop(); printf("EDID port %u: no ACK at 0x50 (no monitor)\n", port); return 3; }
        ok &= wbyte(0x00);
        start();                            /* repeated start */
        ok &= wbyte(0xa1);
        for (int i = 0; i < 256; i++) e[i] = rbyte(i < 255);
        stop();
        uint8_t sum = 0; for (int i = 0; i < 128; i++) sum += e[i];
        printf("EDID port %u: %s, header %02x %02x %02x %02x %02x %02x %02x %02x, block 0 checksum %s, extensions %u\n",
               port, ok ? "acked" : "NAK in transfer", e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7],
               sum ? "BAD" : "ok", e[126]);
        /* first detailed timing descriptor (bytes 54-71): the preferred mode */
        unsigned clk = (e[54] | e[55] << 8) * 10, ha = e[56] | (e[58] & 0xf0) << 4, va = e[59] | (e[61] & 0xf0) << 4;
        unsigned hb = e[57] | (e[58] & 0x0f) << 8, vb = e[60] | (e[61] & 0x0f) << 8;
        printf("EDID preferred mode %ux%u, %u kHz pixel clock, %.2f Hz; input byte 0x%02x\n", ha, va, clk,
               clk * 1000.0 / ((ha + hb) * (va + vb)), e[0x14]);
    } else if (!strcmp(argv[1], "vblank")) {
        int ms = atoi(argv[2]), n = 0, summary = 0;
        W(0x6100c0, 1);
        uint64_t end = now_ms() + ms;
        while (now_ms() < end) {
            if (R(0x6100bc) & 1) { n++; if (R(0x100) & (1u << 26)) summary++; W(0x6100bc, 1); }
            usleep(500);
        }
        W(0x6100c0, 0);
        printf("VBLANK on head 0: %d in %d ms (%.1f Hz), PMC summary seen %d times\n", n, ms, n * 1000.0 / ms, summary);
    } else if (!strcmp(argv[1], "hpdwatch")) {
        int ms = atoi(argv[2]);
        W(0xdc00, 0xffffffff); W(0xdc80, 0xffffffff);
        uint64_t end = now_ms() + ms;
        uint32_t a = 0, b = 0;
        while (now_ms() < end) { a |= R(0xdc00); b |= R(0xdc80); usleep(2000); }
        printf("GPIO_INTR_0 0x%08x GPIO_INTR_1 0x%08x (rise 15:0, fall 31:16)\n", a, b);
    }
    return 0;
}
