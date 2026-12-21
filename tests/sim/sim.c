#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim.h"
#include "jtag_port.h"
#include "ring_buffer.h"
#include "usbd_core.h"
#include "usbd_ftdi.h"

struct sim sim;
struct device *usb_fs;

extern void jtag_ringbuffer_init(void);
extern void jtag_process(void);
extern void usbd_cdc_jtag_out(uint8_t ep);
extern void usbd_cdc_jtag_in(uint8_t ep);

enum {
    TLR, RTI,
    SEL_DR, CAP_DR, SH_DR, EX1_DR, PAU_DR, EX2_DR, UPD_DR,
    SEL_IR, CAP_IR, SH_IR, EX1_IR, PAU_IR, EX2_IR, UPD_IR,
};

static const int tap_next[16][2] = {
    [TLR] = { RTI, TLR },        [RTI] = { RTI, SEL_DR },
    [SEL_DR] = { CAP_DR, SEL_IR }, [CAP_DR] = { SH_DR, EX1_DR },
    [SH_DR] = { SH_DR, EX1_DR },  [EX1_DR] = { PAU_DR, UPD_DR },
    [PAU_DR] = { PAU_DR, EX2_DR }, [EX2_DR] = { SH_DR, UPD_DR },
    [UPD_DR] = { RTI, SEL_DR },   [SEL_IR] = { CAP_IR, TLR },
    [CAP_IR] = { SH_IR, EX1_IR }, [SH_IR] = { SH_IR, EX1_IR },
    [EX1_IR] = { PAU_IR, UPD_IR }, [PAU_IR] = { PAU_IR, EX2_IR },
    [EX2_IR] = { SH_IR, UPD_IR },  [UPD_IR] = { RTI, SEL_DR },
};

static int tap_tdo(const struct sim_tap *t)
{
    if (t->state == SH_IR) {
        return t->ir_shift & 1;
    }
    if (t->state == SH_DR) {
        if (t->ir == SIM_IR_IDCODE) {
            return t->idcode_shift & 1;
        }
        if (t->ir == SIM_IR_BYPASS) {
            return t->bypass;
        }
        return 0;
    }
    return 0;
}

/* One TCK cycle: TDO is sampled before the rising edge moves the TAP. */
static int tap_clock(struct sim_tap *t, int tms, int tdi)
{
    int tdo = tap_tdo(t);

    switch (t->state) {
        case CAP_IR:
            t->ir_shift = 0x01;
            break;
        case SH_IR:
            t->ir_shift = (uint8_t)((t->ir_shift >> 1) | (tdi << (SIM_IR_LEN - 1)));
            break;
        case CAP_DR:
            t->idcode_shift = SIM_IDCODE;
            t->bypass = 0;
            t->dr_len = 0;
            break;
        case SH_DR:
            t->idcode_shift = (t->idcode_shift >> 1) | ((uint32_t)tdi << 31);
            t->bypass = (uint8_t)tdi;
            if (t->ir != SIM_IR_IDCODE && t->ir != SIM_IR_BYPASS && t->dr_len < SIM_DR_MAX_BITS) {
                t->dr_bits[t->dr_len / 8] = (uint8_t)((t->dr_bits[t->dr_len / 8] & ~(1u << (t->dr_len % 8))) |
                                                      (tdi << (t->dr_len % 8)));
                t->dr_len++;
            }
            break;
        default:
            break;
    }

    int next = tap_next[t->state][tms];
    if (next == UPD_IR) {
        t->ir = t->ir_shift;
    }
    if (next == UPD_DR) {
        t->dr_updates++;
    }
    if (next == TLR) {
        t->ir = SIM_IR_IDCODE;
    }
    t->state = next;
    return tdo;
}

static int clock_pin(int tms, int tdi)
{
    sim.tms = tms;
    sim.tdi = tdi;
    sim.tck_cycles++;
    return tap_clock(&sim.tap, tms, tdi);
}

bool sim_dr_bit(uint32_t i)
{
    return (sim.tap.dr_bits[i / 8] >> (i % 8)) & 1;
}

/* ---- jtag_port.h on the simulated pins ---- */

void jtag_port_init(void)
{
    sim.tms = false;
    sim.tdi = false;
}

void jtag_port_shift_bytes(bool lsb_first, const uint8_t *tdi, uint8_t *tdo, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        uint8_t out = tdi[i];
        uint8_t in = 0;
        for (int bit = 0; bit < 8; bit++) {
            if (lsb_first) {
                in = (uint8_t)((in >> 1) | (clock_pin(sim.tms, out & 1) << 7));
                out >>= 1;
            } else {
                in = (uint8_t)((in << 1) | clock_pin(sim.tms, (out >> 7) & 1));
                out <<= 1;
            }
        }
        if (tdo) {
            tdo[i] = in;
        }
    }
}

uint8_t jtag_port_shift_bits(bool lsb_first, uint8_t tdi, uint32_t nbits)
{
    uint8_t in = 0;
    for (uint32_t bit = 0; bit < nbits; bit++) {
        if (lsb_first) {
            in = (uint8_t)((in >> 1) | (clock_pin(sim.tms, tdi & 1) << 7));
            tdi >>= 1;
        } else {
            in = (uint8_t)((in << 1) | clock_pin(sim.tms, (tdi >> 7) & 1));
            tdi <<= 1;
        }
    }
    return in;
}

uint8_t jtag_port_shift_tms(uint8_t tms, uint32_t nbits)
{
    uint8_t in = 0;
    int tdi = (tms >> 7) & 1;
    for (uint32_t bit = 0; bit < nbits; bit++) {
        in = (uint8_t)((in >> 1) | (clock_pin(tms & 1, tdi) << 7));
        tms >>= 1;
    }
    return in;
}

void jtag_port_set_frequency(uint32_t hz)
{
    sim.tck_hz = hz;
}

void jtag_port_clock(uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        clock_pin(sim.tms, sim.tdi);
    }
}

/* ---- the USB device side the firmware calls ---- */

void cpu_global_irq_disable(void)
{
}

void cpu_global_irq_enable(void)
{
}

int usbd_ep_read(const uint8_t ep, uint8_t *data, uint32_t max_data_len, uint32_t *read_bytes)
{
    if (ep != JTAG_OUT_EP) {
        abort();
    }
    if (data == NULL) {
        sim.out_armed = true;
        return 0;
    }
    uint32_t n = 0;
    if (sim.out_armed && sim.out_pos < sim.out_len) {
        n = (uint32_t)(sim.out_len - sim.out_pos);
        if (n > max_data_len) {
            n = max_data_len;
        }
        memcpy(data, sim.out + sim.out_pos, n);
        sim.out_pos += n;
        sim.out_armed = false;
    }
    *read_bytes = n;
    return 0;
}

static void in_append(const uint8_t *data, uint32_t len)
{
    if (sim.in_len + len > sim.in_cap) {
        sim.in_cap = (sim.in_len + len) * 2;
        sim.in = realloc(sim.in, sim.in_cap);
    }
    memcpy(sim.in + sim.in_len, data, len);
    sim.in_len += len;
}

/* One IN packet: two FTDI status bytes, up to 62 data bytes (host strips the status). */
uint16_t usb_dc_ftdi_send_from_ringbuffer(struct device *dev, Ring_Buffer_Type *rb, uint8_t ep)
{
    uint8_t packet[62];
    (void)dev;
    if (ep != JTAG_IN_EP) {
        abort();
    }
    uint32_t n = Ring_Buffer_Read(rb, packet, sizeof(packet));
    in_append(packet, n);
    return 0;
}

/* ---- host ---- */

void sim_reset(void)
{
    if (!sim.tap.dr_bits) {
        sim.tap.dr_bits = calloc(SIM_DR_MAX_BITS / 8, 1);
    }
    uint8_t *dr_bits = sim.tap.dr_bits;
    uint8_t *in = sim.in;
    size_t in_cap = sim.in_cap;
    memset(&sim, 0, sizeof(sim));
    sim.tap.dr_bits = dr_bits;
    sim.tap.state = TLR;
    sim.tap.ir = SIM_IR_IDCODE;
    sim.in = in;
    sim.in_cap = in_cap;
    sim.out_armed = true;
    jtag_ringbuffer_init();
    jtag_port_init();
}

void sim_run(const uint8_t *stream, size_t len, size_t want_in)
{
    sim.out = stream;
    sim.out_len = len;
    sim.out_pos = 0;

    unsigned idle = 0;
    for (unsigned long step = 0; step < 100000000ul && idle < 64; step++) {
        size_t out_before = sim.out_pos;
        size_t in_before = sim.in_len;

        usbd_cdc_jtag_out(JTAG_OUT_EP);
        usbd_cdc_jtag_in(JTAG_IN_EP);
        jtag_process();

        bool sent_all = sim.out_pos == sim.out_len && sim.out_armed;
        if (sent_all && sim.in_len >= want_in) {
            break;
        }
        idle = (sim.out_pos == out_before && sim.in_len == in_before) ? idle + 1 : 0;
    }
}
