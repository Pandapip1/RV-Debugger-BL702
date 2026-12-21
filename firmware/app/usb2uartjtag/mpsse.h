/**
 * @file mpsse.h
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
#ifndef _MPSSE_H
#define _MPSSE_H

#include <stdbool.h>
#include <stdint.h>

enum mpsse_phase {
    MPSSE_OPCODE,
    MPSSE_ARGS,
    MPSSE_DIVISOR_L,
    MPSSE_DIVISOR_H,
    MPSSE_BYTES_LEN_L,
    MPSSE_BYTES_LEN_H,
    MPSSE_BYTES_DATA,
    MPSSE_BITS_LEN,
    MPSSE_BITS_DATA,
    MPSSE_CLOCK_BITS_LEN,
    MPSSE_CLOCK_BYTES_LEN_L,
    MPSSE_CLOCK_BYTES_LEN_H,
};

struct mpsse {
    enum mpsse_phase phase;
    uint8_t opcode;
    uint32_t count;
    uint16_t divisor;
    bool divide_by_5;
};

void mpsse_init(struct mpsse *m);

/*
 * Execute the command bytes in[0..len).  A command may span calls.
 * Stops early, before a step whose response would not fit in
 * mpsse_response_space(), as an FTDI stalls when its TX buffer is full.
 * Returns the number of bytes consumed.
 */
uint32_t mpsse_execute(struct mpsse *m, const uint8_t *in, uint32_t len);

/* Provided by the caller: queue response bytes for the host. */
void mpsse_respond(const uint8_t *data, uint32_t len);

/* Provided by the caller: how many response bytes can be queued now. */
uint32_t mpsse_response_space(void);

#endif
