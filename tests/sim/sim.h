/*
 * Host simulation of the usb2uartjtag JTAG path: a USB host, the JTAG
 * endpoints, the pins and one JTAG TAP.  The firmware's own jtag_process.c
 * and mpsse.c run on top of it.
 */
#ifndef SIM_H
#define SIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SIM_IR_LEN      8
#define SIM_IR_IDCODE   0x11
#define SIM_IR_BYPASS   0xff
#define SIM_IDCODE      0x0100681bu

/* Any other instruction selects a data register that records every bit
 * shifted into it; it shifts out zeros. */
#define SIM_DR_MAX_BITS (1u << 20)

struct sim_tap {
    int state;
    uint8_t ir;
    uint8_t ir_shift;
    uint32_t idcode_shift;
    uint8_t bypass;
    uint8_t *dr_bits;
    uint32_t dr_len;
    uint32_t dr_updates;
};

/* One data endpoint of the USB controller: RDY set means armed (an IN packet
 * waits for the host, or an OUT endpoint waits for host data). */
#define SIM_EPS 5
#define SIM_FTDI_STATUS_LEN 2

struct sim_ep {
    bool rdy;
    uint8_t fifo[64];
    uint32_t len;
    uint32_t pos;
    uint64_t rdy_polls;
};

struct sim {
    struct sim_tap tap;
    bool tms;
    bool tdi;
    uint64_t tck_cycles;
    uint32_t tck_hz;

    const uint8_t *out;
    size_t out_len;
    size_t out_pos;
    bool out_armed;

    uint8_t *in;
    size_t in_len;
    size_t in_cap;

    struct sim_ep ep[SIM_EPS];
    bool host_in_paused;
    uint64_t time_us;
};

extern struct sim sim;

/* Reset the simulation: TAP in Test-Logic-Reset, endpoint armed. */
void sim_reset(void);

/*
 * Send stream to the JTAG OUT endpoint in 64-byte packets and run the
 * firmware until it has consumed it, then keep reading the IN endpoint
 * until want_in response bytes have arrived or nothing more comes.
 * While OUT data is waiting the host keeps it queued, so a re-armed OUT
 * endpoint receives its next packet at once, as a busy USB host does.
 */
void sim_run(const uint8_t *stream, size_t len, size_t want_in);

/* Let the host take the armed IN packet of endpoint ep_idx, unless the host is
 * paused: copies its payload (after the FTDI status bytes) to data and returns
 * the payload length, or -1 when no packet was taken. */
int sim_host_take_in(uint8_t ep_idx, uint8_t data[64]);

/* Bits recorded by the recording data register in its last Shift-DR. */
bool sim_dr_bit(uint32_t i);

#endif
