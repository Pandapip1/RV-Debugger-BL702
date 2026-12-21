/**
 * @file jtag_port_gpio.c
 * @brief JTAG pin operations by GPIO bit-banging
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
#include "hal_gpio.h"
#include "io_cfg.h"
#include "jtag_port.h"

#define GPIO_IN  (*(volatile uint32_t *)0x40000180)
#define GPIO_OUT (*(volatile uint32_t *)0x40000188)

#define TCK_HIGH() (GPIO_OUT |= (1 << TCK_PIN))
#define TCK_LOW()  (GPIO_OUT &= ~(1 << TCK_PIN))
#define TDI_SET(b) ((b) ? (GPIO_OUT |= (1 << TDI_PIN)) : (GPIO_OUT &= ~(1 << TDI_PIN)))
#define TMS_SET(b) ((b) ? (GPIO_OUT |= (1 << TMS_PIN)) : (GPIO_OUT &= ~(1 << TMS_PIN)))
#define TDO()      ((GPIO_IN >> TDO_PIN) & 1)

#define IDLE_CLOCK_HALF_NOPS 2

void jtag_port_init(void)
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
    TCK_HIGH();
    return TDO();
}

void jtag_port_shift_bytes(bool lsb_first, const uint8_t *tdi, uint8_t *tdo, uint32_t n)
{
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
        TCK_LOW();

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

uint8_t jtag_port_shift_tms(uint8_t tms, uint32_t nbits)
{
    uint8_t in = 0;

    TDI_SET(tms & 0x80);
    for (uint32_t bit = 0; bit < nbits; bit++) {
        TCK_LOW();
        TMS_SET(tms & 0x01);
        tms >>= 1;
        TCK_HIGH();
        in = (in >> 1) | (TDO() << 7);
    }
    TCK_LOW();

    return in;
}

void jtag_port_clocks(uint32_t n)
{
    TMS_SET(0);
    TDI_SET(0);
    for (uint32_t i = 0; i < n; i++) {
        TCK_LOW();
        for (volatile uint32_t delay = 0; delay < IDLE_CLOCK_HALF_NOPS; delay++) {
            __asm volatile("nop" ::: "memory");
        }
        TCK_HIGH();
        for (volatile uint32_t delay = 0; delay < IDLE_CLOCK_HALF_NOPS; delay++) {
            __asm volatile("nop" ::: "memory");
        }
    }
    TCK_LOW();
}
