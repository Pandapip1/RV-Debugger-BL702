/**
 * @file jtag_gpio.h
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
#ifndef _JTAG_GPIO_H
#define _JTAG_GPIO_H

#include <stdbool.h>
#include <stdint.h>

/* The same operations as jtag_port.h, on the GPIO pins of io_cfg.h. */
void jtag_gpio_init(void);

/* TCK frequency for the operations that follow, in Hz. */
void jtag_gpio_set_frequency(uint32_t hz);

/* Shift n whole bytes on TDI; tdo receives TDO bytes, or is NULL. */
void jtag_gpio_shift_bytes(bool lsb_first, const uint8_t *tdi, uint8_t *tdo, uint32_t n);

/*
 * Shift nbits (1..8) of tdi.  Returns TDO the way MPSSE reports it: LSB
 * first fills from bit 7 down, MSB first fills from bit 0 up.
 */
uint8_t jtag_gpio_shift_bits(bool lsb_first, uint8_t tdi, uint32_t nbits);

/*
 * Clock nbits (1..7) of tms, LSB first, with TDI held at bit 7 of tms.
 * Returns TDO filled from bit 7 down.
 */
uint8_t jtag_gpio_shift_tms(uint8_t tms, uint32_t nbits);

/* n TCK cycles with TDI and TMS unchanged. */
void jtag_gpio_clock(uint32_t n);

/* Give TCK, TDI and TDO back to GPIO, keeping the output levels. */
void jtag_gpio_claim_pins(void);

/* TDI level, for code that drives TDI by other means in between. */
bool jtag_gpio_tdi(void);
void jtag_gpio_set_tdi(bool level);

#endif
