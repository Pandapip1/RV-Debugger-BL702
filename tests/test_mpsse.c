/*
 * MPSSE behaviour of the usb2uartjtag firmware, run on a host against a
 * simulated USB host and JTAG TAP (sim/).  Each case sends an MPSSE stream
 * the way OpenOCD, openFPGALoader or the Gowin programmer would.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim/sim.h"
#include "hal_usb.h"
#include "ring_buffer.h"
#include "usbd_core.h"
#include "usbd_ftdi.h"
#include "mpsse.h"
#include "ftdi_ep.h"

extern void usbd_cdc_jtag_in(uint8_t ep);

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

/* The host stops reading an IN endpoint while an armed packet waits.  A send
 * on that busy endpoint must return after one look at its ready bit (the
 * factory firmware spins 0xFFFFFF polls, about 4.4 s, with the JTAG engine
 * stopped); the data stays queued and goes out on the next endpoint-free
 * event once the host reads again. */
static int busy_in_check(uint8_t ep, Ring_Buffer_Type *rb, void (*send)(Ring_Buffer_Type *rb, uint8_t ep),
                         const uint8_t *data, size_t n)
{
    uint8_t idx = USB_EP_GET_IDX(ep);
    uint8_t got[1024];
    size_t got_len = 0;

    sim.host_in_paused = true;
    send(rb, ep);
    CHECK(sim.ep[idx].rdy, "first packet not armed");
    uint64_t polls = sim.ep[idx].rdy_polls;
    send(rb, ep);
    CHECK(sim.ep[idx].rdy_polls - polls <= 1, "send polled a busy endpoint %llu times",
          (unsigned long long)(sim.ep[idx].rdy_polls - polls));

    sim.host_in_paused = false;
    for (size_t step = 0; got_len < n && step < n; step++) {
        uint8_t packet[64];
        int k = sim_host_take_in(idx, packet);
        if (k > 0) {
            CHECK(got_len + (size_t)k <= sizeof(got), "more data than sent");
            memcpy(got + got_len, packet, (size_t)k);
            got_len += (size_t)k;
        }
        if (!sim.ep[idx].rdy) {
            send(rb, ep);
        }
    }
    CHECK(got_len == n && memcmp(got, data, n) == 0, "host got %zu of %zu bytes intact", got_len, n);
    return 0;
}

static void send_jtag(Ring_Buffer_Type *rb, uint8_t ep)
{
    (void)rb;
    usbd_cdc_jtag_in(ep);
}

static void send_ring(Ring_Buffer_Type *rb, uint8_t ep)
{
    usb_dc_ftdi_send_from_ringbuffer(rb, ep);
}

static int test_busy_jtag_in(void)
{
    enum { N = 300 };
    uint8_t *data = pattern(N, 7);

    sim_reset();
    mpsse_respond(data, N);
    int r = busy_in_check(JTAG_IN_EP, NULL, send_jtag, data, N);
    free(data);
    return r;
}

static int test_busy_uart_in(void)
{
    enum { N = 300 };
    static uint8_t buf[1024];
    Ring_Buffer_Type rb;
    uint8_t *data = pattern(N, 11);

    sim_reset();
    Ring_Buffer_Init(&rb, buf, sizeof(buf), NULL, NULL);
    Ring_Buffer_Write(&rb, data, N);
    int r = busy_in_check(CDC_IN_EP, &rb, send_ring, data, N);
    free(data);
    return r;
}

/* An armed OUT endpoint has nothing to read yet: a receive must return after
 * one look and take the packet on the OUT-done event. */
static int test_busy_uart_out(void)
{
    static uint8_t buf[1024];
    Ring_Buffer_Type rb;
    uint8_t idx = USB_EP_GET_IDX(CDC_OUT_EP);
    uint8_t *data = pattern(40, 13);
    uint8_t got[40];

    sim_reset();
    Ring_Buffer_Init(&rb, buf, sizeof(buf), NULL, NULL);
    sim.ep[idx].rdy = true;
    uint64_t polls = sim.ep[idx].rdy_polls;
    usb_dc_ftdi_receive_to_ringbuffer(&rb, CDC_OUT_EP);
    CHECK(sim.ep[idx].rdy_polls - polls <= 1, "receive polled a busy endpoint %llu times",
          (unsigned long long)(sim.ep[idx].rdy_polls - polls));
    CHECK(Ring_Buffer_Get_Length(&rb) == 0, "received data from an armed endpoint");

    memcpy(sim.ep[idx].fifo, data, sizeof(got));
    sim.ep[idx].len = sizeof(got);
    sim.ep[idx].pos = 0;
    sim.ep[idx].rdy = false;
    usb_dc_ftdi_receive_to_ringbuffer(&rb, CDC_OUT_EP);
    CHECK(Ring_Buffer_Read(&rb, got, sizeof(got)) == sizeof(got) && memcmp(got, data, sizeof(got)) == 0,
          "OUT packet not received intact");
    CHECK(sim.ep[idx].rdy, "OUT endpoint not re-armed");
    free(data);
    return 0;
}

static usb_dc_device_t usb_dev;

static void usb_dev_init(void)
{
    memset(&usb_dev, 0, sizeof(usb_dev));
    for (int i = 0; i < SIM_EPS; i++) {
        uint8_t type = i ? USBD_EP_TYPE_BULK : USBD_EP_TYPE_CTRL;
        usb_dev.in_ep[i] = (usb_dc_ep_state_t){ .ep_ena = 1, .ep_cfg = { .ep_addr = (uint8_t)(USB_EP_DIR_IN | i),
                                                .ep_mps = USB_FS_MAX_PACKET_SIZE, .ep_type = type } };
        usb_dev.out_ep[i] = (usb_dc_ep_state_t){ .ep_ena = 1, .ep_cfg = { .ep_addr = (uint8_t)i,
                                                 .ep_mps = USB_FS_MAX_PACKET_SIZE, .ep_type = type } };
    }
}

/* A device always accepts a SETUP packet (USB 2.0): the SETUP read takes the
 * EP0 FIFO even while EP0 is still armed from the previous transfer. */
static int test_setup_while_ep0_armed(void)
{
    const uint8_t setup[8] = { 0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00 };
    uint8_t got[8] = { 0 };
    uint32_t n = 0;

    sim_reset();
    usb_dev_init();
    memcpy(sim.ep[0].fifo, setup, sizeof(setup));
    sim.ep[0].len = sizeof(setup);
    sim.ep[0].rdy = true;
    uint64_t polls = sim.ep[0].rdy_polls;
    int r = usb_dc_ep_read_setup(&usb_dev.parent, got, sizeof(got), &n);
    CHECK(r == USB_DC_OK && n == sizeof(setup) && memcmp(got, setup, sizeof(setup)) == 0,
          "SETUP read returned %d with %u bytes", r, n);
    CHECK(sim.ep[0].rdy_polls == polls, "SETUP read polled EP0 ready %llu times",
          (unsigned long long)(sim.ep[0].rdy_polls - polls));
    return 0;
}

/* Every other endpoint read and write on a busy endpoint returns busy after
 * one look at its ready bit. */
static int test_sdk_busy_endpoints(void)
{
    uint8_t data[16] = { 0 };
    uint32_t n = 0;

    sim_reset();
    usb_dev_init();
    const uint8_t eps[] = { JTAG_IN_EP, CDC_IN_EP, JTAG_OUT_EP, CDC_OUT_EP, USB_CONTROL_IN_EP0, USB_CONTROL_OUT_EP0 };
    for (size_t i = 0; i < sizeof(eps); i++) {
        uint8_t idx = USB_EP_GET_IDX(eps[i]);
        sim.ep[idx].rdy = true;
        uint64_t polls = sim.ep[idx].rdy_polls;
        int r = USB_EP_DIR_IS_IN(eps[i]) ? usb_dc_ep_write(&usb_dev.parent, eps[i], data, sizeof(data), &n)
                                         : usb_dc_ep_read(&usb_dev.parent, eps[i], data, sizeof(data), &n);
        CHECK(sim.ep[idx].rdy_polls - polls <= 1 && r == -USB_DC_EP_BUSY_ERR,
              "ep 0x%02x: returned %d after %llu ready polls", eps[i], r,
              (unsigned long long)(sim.ep[idx].rdy_polls - polls));
        sim.ep[idx].rdy = false;
    }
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
    { "busy_jtag_in", test_busy_jtag_in },
    { "busy_uart_in", test_busy_uart_in },
    { "busy_uart_out", test_busy_uart_out },
    { "setup_while_ep0_armed", test_setup_while_ep0_armed },
    { "sdk_busy_endpoints", test_sdk_busy_endpoints },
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
