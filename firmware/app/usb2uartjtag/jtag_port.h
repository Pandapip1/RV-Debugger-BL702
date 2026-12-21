/**
 * @file jtag_port.h
 * @brief JTAG pin operations used by the MPSSE engine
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
#ifndef _JTAG_PORT_H
#define _JTAG_PORT_H

#include <stdbool.h>
#include <stdint.h>

/*
 * TCK idles low.  TDI changes after a falling edge and TDO is sampled on the
 * rising edge, as FTDI's MPSSE does for JTAG.  TMS keeps its last value.
 */
void jtag_port_init(void);

/* TCK frequency for the operations that follow, in Hz. */
void jtag_port_set_frequency(uint32_t hz);

/* Shift n whole bytes on TDI; tdo receives TDO bytes, or is NULL. */
void jtag_port_shift_bytes(bool lsb_first, const uint8_t *tdi, uint8_t *tdo, uint32_t n);

/*
 * Shift nbits (1..8) of tdi.  Returns TDO the way MPSSE reports it: LSB
 * first fills from bit 7 down, MSB first fills from bit 0 up.
 */
uint8_t jtag_port_shift_bits(bool lsb_first, uint8_t tdi, uint32_t nbits);

/*
 * Clock nbits (1..7) of tms, LSB first, with TDI held at bit 7 of tms.
 * Returns TDO filled from bit 7 down.
 */
uint8_t jtag_port_shift_tms(uint8_t tms, uint32_t nbits);

/* n TCK cycles with TDI and TMS unchanged. */
void jtag_port_clock(uint32_t n);

#endif
