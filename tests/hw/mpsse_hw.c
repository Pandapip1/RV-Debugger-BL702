/*
 * MPSSE checks against a real board, through libftdi1.  Not run in CI: it
 * needs the debugger plugged in with one JTAG device on the chain.
 *
 *   cc -o mpsse_hw mpsse_hw.c $(pkg-config --cflags --libs libftdi1)
 *   ./mpsse_hw [ir_length]          (default 8, Gowin GW1N)
 *
 * The device is put in BYPASS, so whatever is shifted in comes back out one
 * TCK later.  This exercises long data commands, long reads and the clock
 * commands without depending on the device's other registers.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <ftdi.h>

static struct ftdi_context *ftdi;
static int failures;

static void die(const char *what)
{
    fprintf(stderr, "%s: %s\n", what, ftdi_get_error_string(ftdi));
    exit(2);
}

/* Write cmd and read want bytes, concurrently, as OpenOCD does. */
static void xfer(const uint8_t *cmd, int len, uint8_t *in, int want)
{
    struct ftdi_transfer_control *r = NULL;
    struct ftdi_transfer_control *w;

    if (want) {
        r = ftdi_read_data_submit(ftdi, in, want);
        if (!r) {
            die("read submit");
        }
    }
    w = ftdi_write_data_submit(ftdi, (uint8_t *)cmd, len);
    if (!w || ftdi_transfer_data_done(w) != len) {
        die("write");
    }
    if (r && ftdi_transfer_data_done(r) != want) {
        die("read");
    }
}

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

static uint8_t *buf_put(uint8_t *p, const uint8_t *d, size_t n)
{
    memcpy(p, d, n);
    return p + n;
}

#define PUT(p, ...) do { const uint8_t b_[] = { __VA_ARGS__ }; (p) = buf_put((p), b_, sizeof(b_)); } while (0)

static int ir_len = 8;

/* Reset, load BYPASS (all ones), go to Shift-DR. */
static uint8_t *to_bypass_shift_dr(uint8_t *p)
{
    PUT(p, 0x4b, 0x05, 0x1f, 0x4b, 0x00, 0x00); /* TLR, RTI */
    PUT(p, 0x4b, 0x03, 0x03);                   /* Shift-IR */
    for (int i = 0; i < ir_len - 1; i++) {
        PUT(p, 0x1b, 0x00, 0x01);
    }
    PUT(p, 0x4b, 0x00, 0x81);                   /* last IR bit, Exit1-IR */
    PUT(p, 0x4b, 0x03, 0x03);                   /* Update-IR, Select-DR, Capture-DR, Shift-DR */
    return p;
}

static void report(const char *name, int ok, const char *detail)
{
    printf("%s %s %s\n", ok ? "ok  " : "FAIL", name, detail);
    failures += !ok;
}

/* One read/write data command of n bytes through BYPASS. */
static void loopback(int n)
{
    uint8_t *cmd = malloc(n + 64);
    uint8_t *data = malloc(n);
    uint8_t *in = malloc(n);
    uint8_t *p = to_bypass_shift_dr(cmd);
    char detail[96];

    for (int i = 0; i < n; i++) {
        data[i] = (uint8_t)(i * 37 + (i >> 8));
    }
    PUT(p, 0x39, (uint8_t)((n - 1) & 0xff), (uint8_t)((n - 1) >> 8));
    p = buf_put(p, data, n);
    PUT(p, 0x4b, 0x02, 0x03, 0x87);             /* Exit1, Update, RTI */

    xfer(cmd, (int)(p - cmd), in, n);

    int bad = -1;
    for (int i = 0; i < n * 8 && bad < 0; i++) {
        int want = i == 0 ? 0 : (data[(i - 1) / 8] >> ((i - 1) % 8)) & 1;
        if (((in[i / 8] >> (i % 8)) & 1) != want) {
            bad = i;
        }
    }
    snprintf(detail, sizeof(detail), "%d bytes in one 0x39 command%s", n, bad < 0 ? "" : ": bit mismatch");
    if (bad >= 0) {
        snprintf(detail, sizeof(detail), "%d bytes: first wrong bit %d", n, bad);
    }
    char name[32];
    snprintf(name, sizeof(name), "loopback_%d", n);
    report(name, bad < 0, detail);
    free(cmd);
    free(data);
    free(in);
}

/* A long write-only command must be shifted as data: the last bit written
 * comes out of BYPASS on the next clock. */
static void write_only(int n, uint8_t last)
{
    uint8_t *cmd = malloc(n + 64);
    uint8_t *p = to_bypass_shift_dr(cmd);
    uint8_t in[1];
    char name[32], detail[64];

    PUT(p, 0x19, (uint8_t)((n - 1) & 0xff), (uint8_t)((n - 1) >> 8));
    memset(p, 0, n);
    p[n - 1] = last;
    p += n;
    PUT(p, 0x3b, 0x00, 0x00);                   /* 1 bit, read */
    PUT(p, 0x4b, 0x02, 0x03, 0x87);

    xfer(cmd, (int)(p - cmd), in, 1);
    int got = (in[0] >> 7) & 1;
    int want = (last >> 7) & 1;
    snprintf(name, sizeof(name), "write_only_%d", n);
    snprintf(detail, sizeof(detail), "last data bit came out as %d, want %d", got, want);
    report(name, got == want, detail);
    free(cmd);
}

/* 0x8f: (n+1)*8 clocks.  At divisor d (divide-by-5 on) TCK is 6 MHz/(1+d). */
static void clock_time(uint16_t div, uint16_t n)
{
    uint8_t cmd[16], in[1], *p = cmd;
    char name[32], detail[96];
    double f = 6e6 / (1 + div);
    double want = (n + 1) * 8.0 / f;

    PUT(p, 0x8b, 0x86, (uint8_t)div, (uint8_t)(div >> 8));
    PUT(p, 0x8f, (uint8_t)n, (uint8_t)(n >> 8));
    PUT(p, 0x81, 0x87);
    double t0 = now();
    xfer(cmd, (int)(p - cmd), in, 1);
    double t = now() - t0;
    snprintf(name, sizeof(name), "clock_8f_div%u", div);
    snprintf(detail, sizeof(detail), "%u clocks took %.1f ms, at least %.1f ms expected", (n + 1) * 8,
             t * 1e3, want * 1e3);
    report(name, t >= want && t < want * 1.5 + 0.02, detail);
}

int main(int argc, char **argv)
{
    if (argc > 1) {
        ir_len = atoi(argv[1]);
    }
    ftdi = ftdi_new();
    if (!ftdi || ftdi_set_interface(ftdi, INTERFACE_A) < 0) {
        die("init");
    }
    if (ftdi_usb_open(ftdi, 0x0403, 0x6010) < 0) {
        die("open 0403:6010");
    }
    if (ftdi_usb_reset(ftdi) < 0 || ftdi_tcioflush(ftdi) < 0 ||
        ftdi_set_latency_timer(ftdi, 2) < 0 || ftdi_set_bitmode(ftdi, 0x0b, BITMODE_MPSSE) < 0) {
        die("mpsse setup");
    }

    loopback(1024);
    loopback(1025);
    loopback(16384);
    loopback(65536);
    write_only(2001, 0x80);
    write_only(16384, 0x80);
    write_only(65536, 0x80);
    clock_time(5, 18749);   /* 150,000 clocks at 1 MHz */
    clock_time(0, 18749);   /* at 6 MHz */

    ftdi_usb_close(ftdi);
    ftdi_free(ftdi);
    printf("%d failed\n", failures);
    return failures != 0;
}
