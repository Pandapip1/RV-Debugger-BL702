/**
 * @file jtag_gpio.c
 * @brief JTAG pin operations by GPIO bit-banging, paced from the cycle counter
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
#include "hal_clock.h"
#include "hal_gpio.h"
#include "risc-v/Core/Include/riscv_encoding.h"
#include "io_cfg.h"
#include "jtag_gpio.h"

#define GPIO_IN  (*(volatile uint32_t *)0x40000180)
#define GPIO_OUT (*(volatile uint32_t *)0x40000188)

#define TCK_HIGH() (GPIO_OUT |= (1 << TCK_PIN))
#define TCK_LOW()  (GPIO_OUT &= ~(1 << TCK_PIN))
#define TDI_SET(b) ((b) ? (GPIO_OUT |= (1 << TDI_PIN)) : (GPIO_OUT &= ~(1 << TDI_PIN)))
#define TMS_SET(b) ((b) ? (GPIO_OUT |= (1 << TMS_PIN)) : (GPIO_OUT &= ~(1 << TMS_PIN)))
#define TDO()      ((GPIO_IN >> TDO_PIN) & 1)

/* TCK half period in CPU cycles, rounded up so TCK is never faster than
 * asked.  Each edge waits for its deadline on the cycle counter, so the
 * time spent in the loop itself does not add to the period. */
static uint32_t half_period;
static uint32_t deadline;

static inline void edges_start(void)
{
    deadline = read_csr(mcycle);
}

static inline void wait_half_period(void)
{
    deadline += half_period;
    while ((int32_t)(read_csr(mcycle) - deadline) < 0) {
    }
}

void jtag_gpio_set_frequency(uint32_t hz)
{
    uint32_t cpu_hz = system_clock_get(SYSTEM_CLOCK_FCLK);
    half_period = (cpu_hz + 2 * hz - 1) / (2 * hz);
}

void jtag_gpio_init(void)
{
    gpio_set_mode(TMS_PIN, GPIO_OUTPUT_MODE);
    gpio_set_mode(TDI_PIN, GPIO_OUTPUT_MODE);
    gpio_set_mode(TCK_PIN, GPIO_OUTPUT_MODE);
    gpio_set_mode(TDO_PIN, GPIO_INPUT_MODE);

    TMS_SET(0);
    TDI_SET(0);
    TCK_LOW();
}

static inline uint32_t clock_bit(uint32_t tdi)
{
    TCK_LOW();
    TDI_SET(tdi);
    wait_half_period();
    TCK_HIGH();
    uint32_t tdo = TDO();
    wait_half_period();
    return tdo;
}

void jtag_gpio_shift_bytes(bool lsb_first, const uint8_t *tdi, uint8_t *tdo, uint32_t n)
{
    edges_start();
    for (uint32_t i = 0; i < n; i++) {
        uint8_t out = tdi[i];
        uint8_t in = 0;

        for (uint32_t bit = 0; bit < 8; bit++) {
            if (lsb_first) {
                in = (in >> 1) | (clock_bit(out & 0x01) << 7);
                out >>= 1;
            } else {
                in = (in << 1) | clock_bit(out & 0x80);
                out <<= 1;
            }
        }

        if (tdo) {
            tdo[i] = in;
        }
    }
    TCK_LOW();
}

uint8_t jtag_gpio_shift_bits(bool lsb_first, uint8_t tdi, uint32_t nbits)
{
    uint8_t in = 0;

    edges_start();
    for (uint32_t bit = 0; bit < nbits; bit++) {
        if (lsb_first) {
            in = (in >> 1) | (clock_bit(tdi & 0x01) << 7);
            tdi >>= 1;
        } else {
            in = (in << 1) | clock_bit(tdi & 0x80);
            tdi <<= 1;
        }
    }
    TCK_LOW();

    return in;
}

uint8_t jtag_gpio_shift_tms(uint8_t tms, uint32_t nbits)
{
    uint8_t in = 0;

    TDI_SET(tms & 0x80);
    edges_start();
    for (uint32_t bit = 0; bit < nbits; bit++) {
        TCK_LOW();
        TMS_SET(tms & 0x01);
        tms >>= 1;
        wait_half_period();
        TCK_HIGH();
        in = (in >> 1) | (TDO() << 7);
        wait_half_period();
    }
    TCK_LOW();

    return in;
}

void jtag_gpio_clock(uint32_t n)
{
    edges_start();
    for (uint32_t i = 0; i < n; i++) {
        TCK_LOW();
        wait_half_period();
        TCK_HIGH();
        wait_half_period();
    }
    TCK_LOW();
}

void jtag_gpio_claim_pins(void)
{
    gpio_set_mode(TDI_PIN, GPIO_OUTPUT_MODE);
    gpio_set_mode(TCK_PIN, GPIO_OUTPUT_MODE);
    gpio_set_mode(TDO_PIN, GPIO_INPUT_MODE);
}

bool jtag_gpio_tdi(void)
{
    return (GPIO_OUT >> TDI_PIN) & 1;
}

void jtag_gpio_set_tdi(bool level)
{
    TDI_SET(level);
}
