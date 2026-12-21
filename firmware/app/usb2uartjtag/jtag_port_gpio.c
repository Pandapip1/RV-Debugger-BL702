/**
 * @file jtag_port_gpio.c
 * @brief jtag_port.h on GPIO bit-banging, for boards whose JTAG pins are not SPI pins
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
#include "jtag_gpio.h"
#include "jtag_port.h"

void jtag_port_init(void)
{
    jtag_gpio_init();
}

void jtag_port_set_frequency(uint32_t hz)
{
    jtag_gpio_set_frequency(hz);
}

void jtag_port_shift_bytes(bool lsb_first, const uint8_t *tdi, uint8_t *tdo, uint32_t n)
{
    jtag_gpio_shift_bytes(lsb_first, tdi, tdo, n);
}

uint8_t jtag_port_shift_bits(bool lsb_first, uint8_t tdi, uint32_t nbits)
{
    return jtag_gpio_shift_bits(lsb_first, tdi, nbits);
}

uint8_t jtag_port_shift_tms(uint8_t tms, uint32_t nbits)
{
    return jtag_gpio_shift_tms(tms, nbits);
}

void jtag_port_clock(uint32_t n)
{
    jtag_gpio_clock(n);
}
