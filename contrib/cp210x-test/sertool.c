/*
 * sertool: the guest side of the usb-cp210x check (contrib/cp210x-test).
 *
 *   sertool echo DEV BAUD BYTES   raw 8N1 at BAUD, send BYTES of pattern while
 *                                 reading them back from the host's echo
 *   sertool line DEV SPEC         set the line: e.g. 7O2, 5N1, 8M1, 8S1, 6E1
 *   sertool mget DEV              print TIOCMGET
 *   sertool mset DEV dtr|rts|both, sertool mclr DEV dtr|rts|both
 *   sertool break DEV             tcsendbreak()
 *   sertool hangup DEV BAUD       open, raise DTR, set B0 (hang up), close
 *   sertool brkin DEV SECONDS     with INPCK PARMRK, wait for a break from the
 *                                 host and report it (\377 \0 \0)
 *   sertool esc DEV               with INPCK (event insertion on in cp210x),
 *                                 bytes equal to the escape 0xec come back
 *
 * Copyright (c) 2026 Anthem contributors
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static int open_tty(const char *dev)
{
    int fd = open(dev, O_RDWR | O_NOCTTY);

    if (fd < 0) {
        fprintf(stderr, "open %s: %s\n", dev, strerror(errno));
        exit(1);
    }
    return fd;
}

static speed_t baud_const(int baud)
{
    switch (baud) {
    case 300: return B300;
    case 1200: return B1200;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    case 1000000: return B1000000;
    }
    fprintf(stderr, "unsupported baud %d\n", baud);
    exit(1);
}

static void make_raw(int fd, int baud)
{
    struct termios t;

    tcgetattr(fd, &t);
    cfmakeraw(&t);
    t.c_cflag |= CLOCAL | CREAD;
    t.c_cflag &= ~CRTSCTS;
    cfsetispeed(&t, baud_const(baud));
    cfsetospeed(&t, baud_const(baud));
    if (tcsetattr(fd, TCSANOW, &t)) {
        perror("tcsetattr");
        exit(1);
    }
}

static double now(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

static int do_echo(const char *dev, int baud, size_t n)
{
    unsigned char *out = malloc(n), *in = malloc(n);
    size_t sent = 0, got = 0, i;
    double t0, deadline;
    int fd = open_tty(dev);

    for (i = 0; i < n; i++) {
        out[i] = (i * 131 + (i >> 8) * 7) & 0xff;
    }
    make_raw(fd, baud);
    tcflush(fd, TCIOFLUSH);
    t0 = now();
    deadline = t0 + 30;
    while (got < n && now() < deadline) {
        struct pollfd p = { fd, POLLIN | (sent < n ? POLLOUT : 0), 0 };

        if (poll(&p, 1, 1000) <= 0) {
            continue;
        }
        if (p.revents & POLLOUT) {
            size_t chunk = n - sent > 4096 ? 4096 : n - sent;
            ssize_t w = write(fd, out + sent, chunk);

            if (w > 0) {
                sent += w;
            }
        }
        if (p.revents & POLLIN) {
            ssize_t r = read(fd, in + got, n - got);
            if (r > 0) {
                got += r;
            }
        }
    }
    close(fd);
    if (got != n || memcmp(in, out, n)) {
        for (i = 0; i < got && in[i] == out[i]; i++) {
        }
        printf("ECHO FAIL baud %d: sent %zu, got %zu, "
               "first difference at %zu\n", baud, sent, got, i);
        return 1;
    }
    printf("ECHO PASS baud %d: %zu bytes both ways in %.2f s\n", baud, n,
           now() - t0);
    return 0;
}

static int do_line(const char *dev, const char *spec)
{
    static const tcflag_t size[] = { CS5, CS6, CS7, CS8 };
    struct termios t;
    int fd = open_tty(dev);

    tcgetattr(fd, &t);
    t.c_cflag &= ~(CSIZE | PARENB | PARODD | CMSPAR | CSTOPB);
    if (spec[0] >= '5' && spec[0] <= '8') {
        t.c_cflag |= size[spec[0] - '5'];
    } else {
        t.c_cflag |= CS8;
    }
    if (spec[1] == 'O' || spec[1] == 'M') {
        t.c_cflag |= PARENB | PARODD;
    } else if (spec[1] == 'E' || spec[1] == 'S') {
        t.c_cflag |= PARENB;
    }
    if (spec[1] == 'M' || spec[1] == 'S') {
        t.c_cflag |= CMSPAR;
    }
    if (spec[2] == '2') {
        t.c_cflag |= CSTOPB;
    }
    if (tcsetattr(fd, TCSANOW, &t)) {
        perror("tcsetattr");
        return 1;
    }
    tcgetattr(fd, &t);
    printf("LINE %s: cflag 0x%x\n", spec, (unsigned)t.c_cflag);
    close(fd);
    return 0;
}

static int lines(const char *which)
{
    if (!strcmp(which, "dtr")) {
        return TIOCM_DTR;
    }
    if (!strcmp(which, "rts")) {
        return TIOCM_RTS;
    }
    return TIOCM_DTR | TIOCM_RTS;
}

static void print_tiocm(int m)
{
    printf("TIOCM 0x%03x:%s%s%s%s%s%s\n", m, m & TIOCM_DTR ? " DTR" : "",
           m & TIOCM_RTS ? " RTS" : "", m & TIOCM_CTS ? " CTS" : "",
           m & TIOCM_DSR ? " DSR" : "", m & TIOCM_CD ? " CD" : "",
           m & TIOCM_RI ? " RI" : "");
}

static int do_brkin(const char *dev, int seconds)
{
    struct termios t;
    unsigned char buf[64];
    double deadline = now() + seconds;
    int fd = open_tty(dev);

    make_raw(fd, 115200);
    tcgetattr(fd, &t);
    t.c_iflag |= INPCK | PARMRK;
    t.c_iflag &= ~(IGNBRK | BRKINT | IGNPAR);
    tcsetattr(fd, TCSANOW, &t);
    tcflush(fd, TCIFLUSH);
    printf("BRKIN waiting\n");
    fflush(stdout);
    while (now() < deadline) {
        struct pollfd p = { fd, POLLIN, 0 };
        ssize_t r, i;

        if (poll(&p, 1, 500) <= 0) {
            continue;
        }
        r = read(fd, buf, sizeof(buf));
        for (i = 0; i + 2 < r; i++) {
            if (buf[i] == 0xff && buf[i + 1] == 0 && buf[i + 2] == 0) {
                printf("BRKIN PASS: break arrived as \\377 \\0 \\0\n");
                close(fd);
                return 0;
            }
        }
        printf("BRKIN got %zd bytes:", r);
        for (i = 0; i < r; i++) {
            printf(" %02x", buf[i]);
        }
        printf("\n");
    }
    printf("BRKIN FAIL: no break\n");
    close(fd);
    return 1;
}

static int do_esc(const char *dev)
{
    static const unsigned char out[] = { 0xec, 0xec, 'A', 'B', 0xec };
    unsigned char in[sizeof(out)];
    size_t got = 0;
    double deadline = now() + 5;
    struct termios t;
    int fd = open_tty(dev);

    make_raw(fd, 115200);
    tcgetattr(fd, &t);
    t.c_iflag |= INPCK;
    tcsetattr(fd, TCSANOW, &t);
    tcflush(fd, TCIFLUSH);
    if (write(fd, out, sizeof(out)) != sizeof(out)) {
        perror("write");
    }
    while (got < sizeof(in) && now() < deadline) {
        struct pollfd p = { fd, POLLIN, 0 };
        ssize_t r;

        if (poll(&p, 1, 500) <= 0) {
            continue;
        }
        r = read(fd, in + got, sizeof(in) - got);
        if (r > 0) {
            got += r;
        }
    }
    close(fd);
    if (got != sizeof(out) || memcmp(in, out, got)) {
        printf("ESC FAIL: got %zu bytes\n", got);
        return 1;
    }
    printf("ESC PASS: ec ec 41 42 ec through event insertion\n");
    return 0;
}

int main(int argc, char **argv)
{
    int fd, m;

    if (argc < 3) {
        fprintf(stderr, "usage: see the source\n");
        return 2;
    }
    if (!strcmp(argv[1], "echo") && argc == 5) {
        return do_echo(argv[2], atoi(argv[3]), atoi(argv[4]));
    }
    if (!strcmp(argv[1], "line") && argc == 4) {
        return do_line(argv[2], argv[3]);
    }
    if (!strcmp(argv[1], "esc")) {
        return do_esc(argv[2]);
    }
    if (!strcmp(argv[1], "brkin") && argc == 4) {
        return do_brkin(argv[2], atoi(argv[3]));
    }
    fd = open_tty(argv[2]);
    if (!strcmp(argv[1], "mget")) {
        if (ioctl(fd, TIOCMGET, &m)) {
            perror("TIOCMGET");
            return 1;
        }
        print_tiocm(m);
    } else if (!strcmp(argv[1], "mset") && argc == 4) {
        m = lines(argv[3]);
        if (ioctl(fd, TIOCMBIS, &m)) {
            perror("TIOCMBIS");
            return 1;
        }
        ioctl(fd, TIOCMGET, &m);
        print_tiocm(m);
    } else if (!strcmp(argv[1], "mclr") && argc == 4) {
        m = lines(argv[3]);
        if (ioctl(fd, TIOCMBIC, &m)) {
            perror("TIOCMBIC");
            return 1;
        }
        ioctl(fd, TIOCMGET, &m);
        print_tiocm(m);
    } else if (!strcmp(argv[1], "break")) {
        if (tcsendbreak(fd, 0)) {
            perror("tcsendbreak");
            return 1;
        }
        printf("BREAK sent\n");
    } else if (!strcmp(argv[1], "hangup") && argc == 4) {
        struct termios t;

        make_raw(fd, atoi(argv[3]));
        tcgetattr(fd, &t);
        cfsetospeed(&t, B0);
        cfsetispeed(&t, B0);
        tcsetattr(fd, TCSANOW, &t);
        ioctl(fd, TIOCMGET, &m);
        printf("HANGUP (B0): ");
        print_tiocm(m);
    } else {
        fprintf(stderr, "bad command\n");
        return 2;
    }
    close(fd);
    return 0;
}
