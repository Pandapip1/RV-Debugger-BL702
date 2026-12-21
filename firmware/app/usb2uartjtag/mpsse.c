/**
 * @file mpsse.c
 * @brief FTDI MPSSE command engine
 *
 * Copyright (c) 2021 Sipeed team
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.
 * The ASF licenses this file to you under the Apache License, Version 2.0
 * (the "License"); you may not use this file except in compliance with
 * the License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 */
#include "mpsse.h"
#include "jtag_port.h"

/* Opcode bits, FTDI AN_108. */
#define MPSSE_LSB_FIRST (1 << 3)
#define MPSSE_DO_READ   (1 << 5)

#define MPSSE_CHUNK 64

/* Master clock with divide-by-5 on (FT2232D, and FT2232H after reset) and
 * off (FT2232H); TCK = master / (2 * (1 + divisor)). */
#define MPSSE_MASTER_CLOCK_DIV5 12000000u
#define MPSSE_MASTER_CLOCK      60000000u

static void update_tck(const struct mpsse *m)
{
    uint32_t master = m->divide_by_5 ? MPSSE_MASTER_CLOCK_DIV5 : MPSSE_MASTER_CLOCK;
    jtag_port_set_frequency(master / (2u * (1u + m->divisor)));
}

void mpsse_init(struct mpsse *m)
{
    m->phase = MPSSE_OPCODE;
    m->opcode = 0;
    m->count = 0;
    m->divisor = 0;
    m->divide_by_5 = true;
    update_tck(m);
}

static void respond_byte(uint8_t data)
{
    mpsse_respond(&data, 1);
}

enum opcode_kind {
    OPCODE_NO_ARGS,
    OPCODE_TWO_ARGS,
    OPCODE_SET_DIVISOR,
    OPCODE_DIVIDE_BY_5_OFF,
    OPCODE_DIVIDE_BY_5_ON,
    OPCODE_READ_PINS,
    OPCODE_SHIFT_BYTES,
    OPCODE_SHIFT_BITS,
    OPCODE_CLOCK_BITS,
    OPCODE_CLOCK_BYTES,
    OPCODE_BAD,
};

static enum opcode_kind classify(uint8_t opcode)
{
    switch (opcode) {
        case 0x80:
        case 0x82: /* set data bits: the JTAG pins are fixed by the board */
            return OPCODE_TWO_ARGS;

        case 0x86: /* clock divisor */
            return OPCODE_SET_DIVISOR;

        case 0x8a: /* disable clock divide by 5 */
            return OPCODE_DIVIDE_BY_5_OFF;

        case 0x8b: /* enable clock divide by 5 */
            return OPCODE_DIVIDE_BY_5_ON;

        case 0x81:
        case 0x83: /* read data bits */
            return OPCODE_READ_PINS;

        case 0x84:
        case 0x85: /* loopback */
        case 0x87: /* send immediate */
        case 0x8c: /* enable 3-phase clocking */
        case 0x8d: /* disable 3-phase clocking */
        case 0x96: /* enable adaptive clocking */
        case 0x97: /* disable adaptive clocking */
            return OPCODE_NO_ARGS;

        case 0x19:
        case 0x1d:
        case 0x39:
        case 0x3d:
        case 0x11:
        case 0x15:
        case 0x31:
        case 0x35:
            return OPCODE_SHIFT_BYTES;

        case 0x6b:
        case 0x6f:
        case 0x4b:
        case 0x4f:
        case 0x3b:
        case 0x3f:
        case 0x1b:
        case 0x1f:
        case 0x13:
        case 0x17:
            return OPCODE_SHIFT_BITS;

        case 0x8e: /* clock n+1 bits, no data */
            return OPCODE_CLOCK_BITS;

        case 0x8f: /* clock (n+1)*8 bits, no data */
            return OPCODE_CLOCK_BYTES;

        default:
            return OPCODE_BAD;
    }
}

/* Response bytes a command answers with as soon as its opcode arrives. */
static uint32_t opcode_response_len(uint8_t opcode)
{
    switch (classify(opcode)) {
        case OPCODE_READ_PINS:
            return 1;
        case OPCODE_BAD:
            return 2;
        default:
            return 0;
    }
}

static void start_opcode(struct mpsse *m, uint8_t opcode)
{
    m->opcode = opcode;

    switch (classify(opcode)) {
        case OPCODE_NO_ARGS:
            break;

        case OPCODE_TWO_ARGS:
            m->count = 2;
            m->phase = MPSSE_ARGS;
            break;

        case OPCODE_SET_DIVISOR:
            m->phase = MPSSE_DIVISOR_L;
            break;

        case OPCODE_DIVIDE_BY_5_OFF:
            m->divide_by_5 = false;
            update_tck(m);
            break;

        case OPCODE_DIVIDE_BY_5_ON:
            m->divide_by_5 = true;
            update_tck(m);
            break;

        case OPCODE_READ_PINS:
            respond_byte(opcode - 0x80);
            break;

        case OPCODE_SHIFT_BYTES:
            m->phase = MPSSE_BYTES_LEN_L;
            break;

        case OPCODE_SHIFT_BITS:
            m->phase = MPSSE_BITS_LEN;
            break;

        case OPCODE_CLOCK_BITS:
            m->phase = MPSSE_CLOCK_BITS_LEN;
            break;

        case OPCODE_CLOCK_BYTES:
            m->phase = MPSSE_CLOCK_BYTES_LEN_L;
            break;

        case OPCODE_BAD: /* bad command: 0xfa, then the opcode */
            respond_byte(0xfa);
            respond_byte(opcode);
            break;
    }
}

static uint32_t shift_bytes(struct mpsse *m, const uint8_t *in, uint32_t len)
{
    bool lsb_first = (m->opcode & MPSSE_LSB_FIRST) != 0;
    bool read = (m->opcode & MPSSE_DO_READ) != 0;
    uint32_t n = len < m->count ? len : m->count;
    uint8_t tdo[MPSSE_CHUNK];

    if (n > MPSSE_CHUNK) {
        n = MPSSE_CHUNK;
    }
    if (read) {
        uint32_t space = mpsse_response_space();
        if (n > space) {
            n = space;
        }
        if (n == 0) {
            return 0;
        }
    }
    jtag_port_shift_bytes(lsb_first, in, read ? tdo : 0, n);
    if (read) {
        mpsse_respond(tdo, n);
    }
    m->count -= n;
    if (m->count == 0) {
        m->phase = MPSSE_OPCODE;
    }
    return n;
}

static void shift_bits(struct mpsse *m, uint8_t data)
{
    uint8_t opcode = m->opcode;
    uint8_t tdo;

    if (opcode & 0x40) {
        tdo = jtag_port_shift_tms(data, m->count);
    } else if (opcode & MPSSE_LSB_FIRST) {
        tdo = jtag_port_shift_bits(true, data, m->count);
    } else {
        tdo = jtag_port_shift_bits(false, data, m->count);
    }

    if (opcode & MPSSE_DO_READ) {
        respond_byte(tdo);
    }
    m->phase = MPSSE_OPCODE;
}

uint32_t mpsse_execute(struct mpsse *m, const uint8_t *in, uint32_t len)
{
    uint32_t pos = 0;

    while (pos < len) {
        switch (m->phase) {
            case MPSSE_OPCODE:
                if (opcode_response_len(in[pos]) > mpsse_response_space()) {
                    return pos;
                }
                start_opcode(m, in[pos++]);
                break;

            case MPSSE_ARGS:
                pos++;
                if (--m->count == 0) {
                    m->phase = MPSSE_OPCODE;
                }
                break;

            case MPSSE_DIVISOR_L:
                m->divisor = in[pos++];
                m->phase = MPSSE_DIVISOR_H;
                break;

            case MPSSE_DIVISOR_H:
                m->divisor |= (uint16_t)(in[pos++] << 8);
                update_tck(m);
                m->phase = MPSSE_OPCODE;
                break;

            case MPSSE_BYTES_LEN_L:
                m->count = in[pos++];
                m->phase = MPSSE_BYTES_LEN_H;
                break;

            case MPSSE_BYTES_LEN_H:
                m->count |= (uint32_t)in[pos++] << 8;
                m->count++;
                m->phase = MPSSE_BYTES_DATA;
                break;

            case MPSSE_BYTES_DATA: {
                uint32_t n = shift_bytes(m, in + pos, len - pos);
                if (n == 0) {
                    return pos;
                }
                pos += n;
                break;
            }

            case MPSSE_BITS_LEN:
                m->count = (uint32_t)in[pos++] + 1;
                m->phase = MPSSE_BITS_DATA;
                break;

            case MPSSE_CLOCK_BITS_LEN:
                jtag_port_clock((uint32_t)in[pos++] + 1);
                m->phase = MPSSE_OPCODE;
                break;

            case MPSSE_CLOCK_BYTES_LEN_L:
                m->count = in[pos++];
                m->phase = MPSSE_CLOCK_BYTES_LEN_H;
                break;

            case MPSSE_CLOCK_BYTES_LEN_H:
                m->count |= (uint32_t)in[pos++] << 8;
                jtag_port_clock((m->count + 1) * 8);
                m->phase = MPSSE_OPCODE;
                break;

            case MPSSE_BITS_DATA:
                if ((m->opcode & MPSSE_DO_READ) && mpsse_response_space() == 0) {
                    return pos;
                }
                shift_bits(m, in[pos++]);
                break;
        }
    }

    return pos;
}
