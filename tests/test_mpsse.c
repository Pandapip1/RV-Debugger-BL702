/*
 * MPSSE behaviour of the usb2uartjtag firmware, run on a host against a
 * simulated USB host and JTAG TAP (sim/).  Each case sends an MPSSE stream
 * the way OpenOCD, openFPGALoader or the Gowin programmer would.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim/sim.h"

struct stream {
    uint8_t *buf;
    size_t len;
    size_t cap;
};

static void put(struct stream *s, const uint8_t *data, size_t len)
{
    if (s->len + len > s->cap) {
        s->cap = (s->len + len) * 2 + 64;
        s->buf = realloc(s->buf, s->cap);
    }
    memcpy(s->buf + s->len, data, len);
    s->len += len;
}

#define PUT(s, ...) do { const uint8_t b_[] = { __VA_ARGS__ }; put((s), b_, sizeof(b_)); } while (0)

/* Test-Logic-Reset, then Run-Test/Idle. */
static void tap_reset(struct stream *s)
{
    PUT(s, 0x4b, 0x05, 0x1f, 0x4b, 0x00, 0x00);
}

/* Run-Test/Idle -> load an 8-bit instruction -> Run-Test/Idle. */
static void load_ir(struct stream *s, uint8_t ir)
{
    PUT(s, 0x4b, 0x03, 0x03);
    PUT(s, 0x1b, 0x06, ir & 0x7f);
    PUT(s, 0x4b, 0x00, (uint8_t)((ir & 0x80) | 0x01));
    PUT(s, 0x4b, 0x01, 0x01);
}

/* Run-Test/Idle -> Shift-DR. */
static void enter_shift_dr(struct stream *s)
{
    PUT(s, 0x4b, 0x02, 0x01);
}

/* Shift-DR -> Run-Test/Idle, shifting one more bit (0). */
static void leave_shift_dr(struct stream *s)
{
    PUT(s, 0x4b, 0x00, 0x01);
    PUT(s, 0x4b, 0x01, 0x01);
}

/* One MPSSE byte-shift command of n bytes (1..65536). */
static void shift_bytes(struct stream *s, uint8_t opcode, const uint8_t *data, size_t n)
{
    PUT(s, opcode, (uint8_t)((n - 1) & 0xff), (uint8_t)((n - 1) >> 8));
    put(s, data, n);
}

static uint8_t *pattern(size_t n, uint32_t seed)
{
    uint8_t *p = malloc(n);
    for (size_t i = 0; i < n; i++) {
        seed = seed * 1103515245u + 12345u;
        p[i] = (uint8_t)(seed >> 16);
    }
    return p;
}

static int failures;

#define CHECK(cond, ...) do {                         \
    if (!(cond)) {                                    \
        printf("    FAIL %s:%d: ", __FILE__, __LINE__); \
        printf(__VA_ARGS__);                          \
        printf("\n");                                 \
        return 1;                                     \
    }                                                 \
} while (0)

static int dr_matches(const uint8_t *data, size_t n)
{
    CHECK(sim.tap.dr_len >= n * 8, "DR got %u bits, want %zu", sim.tap.dr_len, n * 8);
    for (size_t i = 0; i < n * 8; i++) {
        int want = (data[i / 8] >> (i % 8)) & 1;
        CHECK(sim_dr_bit((uint32_t)i) == want, "DR bit %zu is %d, want %d", i, !want, want);
    }
    return 0;
}

static int test_idcode(void)
{
    struct stream s = { 0 };
    const uint8_t zeros[4] = { 0 };

    sim_reset();
    tap_reset(&s);
    enter_shift_dr(&s);
    shift_bytes(&s, 0x39, zeros, 4);
    leave_shift_dr(&s);
    sim_run(s.buf, s.len, 4);

    CHECK(sim.in_len == 4, "got %zu response bytes, want 4", sim.in_len);
    uint32_t id = sim.in[0] | sim.in[1] << 8 | sim.in[2] << 16 | (uint32_t)sim.in[3] << 24;
    CHECK(id == SIM_IDCODE, "IDCODE 0x%08x, want 0x%08x", id, SIM_IDCODE);
    free(s.buf);
    return 0;
}

static int test_bad_opcode(void)
{
    struct stream s = { 0 };

    sim_reset();
    PUT(&s, 0xaa);
    sim_run(s.buf, s.len, 2);

    CHECK(sim.in_len == 2 && sim.in[0] == 0xfa && sim.in[1] == 0xaa,
          "bad command answered with %zu bytes", sim.in_len);
    free(s.buf);
    return 0;
}

static int write_only_data(size_t n, uint8_t first)
{
    struct stream s = { 0 };
    uint8_t *data = pattern(n, (uint32_t)n);
    data[0] = first;

    sim_reset();
    tap_reset(&s);
    load_ir(&s, 0x17);
    enter_shift_dr(&s);
    shift_bytes(&s, 0x19, data, n);
    leave_shift_dr(&s);
    sim_run(s.buf, s.len, 0);

    int r = dr_matches(data, n);
    free(data);
    free(s.buf);
    return r;
}

static int test_write_2001_bytes(void)
{
    return write_only_data(2001, 0xa5);
}

/* OpenOCD sends bitstreams in data commands of up to 16 KiB; Gowin's own
 * programmer sends up to 64 KiB.  All of it is data. */
static int test_write_16k_leading_zero(void)
{
    return write_only_data(16384, 0x00);
}

static int test_write_64k_leading_zero(void)
{
    return write_only_data(65536, 0x00);
}

/* A long read through BYPASS: every TDO byte comes back, delayed one bit.
 * OpenOCD reads its whole 16 KiB bitstream command back like this. */
static int read_bypass(size_t n)
{
    struct stream s = { 0 };
    uint8_t *data = pattern(n, (uint32_t)n + 1);

    sim_reset();
    tap_reset(&s);
    load_ir(&s, SIM_IR_BYPASS);
    enter_shift_dr(&s);
    shift_bytes(&s, 0x39, data, n);
    leave_shift_dr(&s);
    sim_run(s.buf, s.len, n);

    CHECK(sim.in_len == n, "got %zu response bytes, want %zu", sim.in_len, n);
    for (size_t i = 0; i < n * 8; i++) {
        int want = i == 0 ? 0 : (data[(i - 1) / 8] >> ((i - 1) % 8)) & 1;
        int got = (sim.in[i / 8] >> (i % 8)) & 1;
        CHECK(got == want, "TDO bit %zu is %d, want %d", i, got, want);
    }
    free(data);
    free(s.buf);
    return 0;
}

static int test_read_16k(void)
{
    return read_bypass(16384);
}

static int test_read_64k(void)
{
    return read_bypass(65536);
}

/* 0x8e clocks n+1 times, 0x8f (n+1)*8 times, with TDI and TMS unchanged. */
static int test_clock_only(void)
{
    struct stream s = { 0 };

    sim_reset();
    tap_reset(&s);
    PUT(&s, 0x4b, 0x00, 0x80); /* stay in Run-Test/Idle, TDI high */
    sim_run(s.buf, s.len, 0);
    uint64_t before = sim.tck_cycles;
    s.len = 0;
    PUT(&s, 0x8e, 0x06, 0x8f, 0x01, 0x00, 0x81, 0x87);
    sim_run(s.buf, s.len, 1);

    CHECK(sim.tck_cycles - before == 7 + 16, "%llu clocks, want 23",
          (unsigned long long)(sim.tck_cycles - before));
    CHECK(!sim.tms && sim.tdi, "TMS %d TDI %d after the clocks, want 0 1", sim.tms, sim.tdi);
    CHECK(sim.in_len == 1, "got %zu response bytes, want 1 (the 0x81 answer)", sim.in_len);
    free(s.buf);
    return 0;
}

static int tck_after(const uint8_t *cmd, size_t len, uint32_t want)
{
    struct stream s = { 0 };

    sim_reset();
    put(&s, cmd, len);
    sim_run(s.buf, s.len, 0);
    CHECK(sim.tck_hz == want, "TCK %u Hz, want %u Hz", sim.tck_hz, want);
    free(s.buf);
    return 0;
}

/* TCK = 6 MHz / (1 + divisor) with divide-by-5 on (the reset state, and
 * all an FT2232D has), 30 MHz / (1 + divisor) with it off. */
static int test_tck_rate(void)
{
    static const uint8_t reset[] = { 0x87 };
    static const uint8_t ocd_2mhz[] = { 0x86, 0x02, 0x00 };
    static const uint8_t ofl_6mhz[] = { 0x86, 0x00, 0x00 };
    static const uint8_t one_mhz[] = { 0x8b, 0x86, 0x05, 0x00 };
    static const uint8_t gowin_2m5[] = { 0x8a, 0x97, 0x8d, 0x86, 0x0b, 0x00 };
    static const uint8_t gowin_15m[] = { 0x8a, 0x97, 0x8d, 0x86, 0x01, 0x00 };
    static const uint8_t div5_back_on[] = { 0x8a, 0x86, 0x0b, 0x00, 0x8b };
    static const uint8_t slowest[] = { 0x86, 0xff, 0xff };

    return tck_after(reset, sizeof(reset), 6000000) ||
           tck_after(ocd_2mhz, sizeof(ocd_2mhz), 2000000) ||
           tck_after(ofl_6mhz, sizeof(ofl_6mhz), 6000000) ||
           tck_after(one_mhz, sizeof(one_mhz), 1000000) ||
           tck_after(gowin_2m5, sizeof(gowin_2m5), 2500000) ||
           tck_after(gowin_15m, sizeof(gowin_15m), 15000000) ||
           tck_after(div5_back_on, sizeof(div5_back_on), 500000) ||
           tck_after(slowest, sizeof(slowest), 91);
}

/* 0x94/0x95/0x9c/0x9d clock until GPIOL1 changes; this debugger has no
 * GPIOL1, so they are bad commands, and the stream stays in step. */
static int test_gpiol1_wait_is_bad_command(void)
{
    static const uint8_t ops[] = { 0x94, 0x95, 0x9c, 0x9d };
    struct stream s = { 0 };

    sim_reset();
    for (size_t i = 0; i < sizeof(ops); i++) {
        PUT(&s, ops[i]);
    }
    PUT(&s, 0x81);
    sim_run(s.buf, s.len, 9);

    CHECK(sim.in_len == 9, "got %zu response bytes, want 9", sim.in_len);
    for (size_t i = 0; i < sizeof(ops); i++) {
        CHECK(sim.in[2 * i] == 0xfa && sim.in[2 * i + 1] == ops[i], "0x%02x not answered as bad", ops[i]);
    }
    uint64_t clocks = sim.tck_cycles;
    CHECK(clocks == 0, "%llu clocks", (unsigned long long)clocks);
    free(s.buf);
    return 0;
}

struct test {
    const char *name;
    int (*run)(void);
};

static const struct test tests[] = {
    { "idcode", test_idcode },
    { "bad_opcode", test_bad_opcode },
    { "write_2001_bytes", test_write_2001_bytes },
    { "write_16k_leading_zero", test_write_16k_leading_zero },
    { "write_64k_leading_zero", test_write_64k_leading_zero },
    { "read_16k", test_read_16k },
    { "read_64k", test_read_64k },
    { "clock_only", test_clock_only },
    { "tck_rate", test_tck_rate },
    { "gpiol1_wait_is_bad_command", test_gpiol1_wait_is_bad_command },
};

int main(void)
{
    for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
        int r = tests[i].run();
        printf("%s %s\n", r ? "FAIL" : "ok  ", tests[i].name);
        failures += r;
    }
    printf("%d of %zu failed\n", failures, sizeof(tests) / sizeof(tests[0]));
    return failures != 0;
}
