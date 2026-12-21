/**
 * @file jtag_port_spi.c
 * @brief jtag_port.h with TCK and TDI/TDO driven by SPI0 and DMA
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
#include "bl702_dma.h"
#include "bl702_glb.h"
#include "bl702_spi.h"
#include "io_cfg.h"
#include "jtag_gpio.h"
#include "jtag_port.h"

/*
 * Whole bytes are shifted by SPI0 in mode 0 (SCLK idles low, MOSI changes
 * after the falling edge, MISO is sampled on the rising edge), which is
 * MPSSE's JTAG timing, so their TCK comes from the SPI clock divider and
 * not from software.  BL702 pads carry SPI0 by pin number mod 4: 0 MOSI,
 * 1 MISO, 3 SCLK.  Bit and TMS commands, which SPI frames cannot express,
 * use the GPIO port at the same rate.
 */
_Static_assert(TDI_PIN % 4 == 0 && TDO_PIN % 4 == 1 && TCK_PIN % 4 == 3,
               "jtag_port_spi.c needs TDI on an SPI0 MOSI pad, TDO on MISO and TCK on SCLK");

#define SPI_TX_FIFO_ADDR (SPI_BASE + 0x88)
#define SPI_RX_FIFO_ADDR (SPI_BASE + 0x8C)
#define SPI_DMA_TX       DMA_CH4
#define SPI_DMA_RX       DMA_CH5

/* Largest SPI0 period: two data phases of at most 255 SPI clocks, and the
 * GLB SPI clock divider of at most 32. */
#define SPI_PHASE_MAX   255u
#define SPI_CLK_DIV_MAX 32u

/* One DMA transfer moves at most 4095 bytes. */
#define SPI_DMA_MAX 4095u

static GLB_GPIO_Type spi_pins[] = { TDI_PIN, TDO_PIN, TCK_PIN };
static bool spi_usable;
static uint32_t spi_hz;
static uint8_t spi_discard;

/*
 * Pick the GLB SPI clock divider and the two data phase lengths whose
 * period is the shortest one not shorter than 1/hz.
 */
static void spi_set_frequency(uint32_t hz)
{
    uint32_t bclk = system_clock_get(SYSTEM_CLOCK_BCLK);
    uint32_t want = (bclk + hz - 1) / hz;
    uint32_t best = 0, best_div = 0, best_period = 0;

    for (uint32_t div = 1; div <= SPI_CLK_DIV_MAX; div++) {
        uint32_t period = (want + div - 1) / div;
        if (period < 2) {
            period = 2;
        }
        if (period > 2 * SPI_PHASE_MAX) {
            continue;
        }
        if (best == 0 || period * div < best) {
            best = period * div;
            best_div = div;
            best_period = period;
        }
    }

    spi_usable = best != 0;
    if (!spi_usable) {
        return;
    }

    SPI_ClockCfg_Type clock = {
        .startLen = 1,
        .stopLen = 1,
        .dataPhase0Len = (uint8_t)(best_period / 2),
        .dataPhase1Len = (uint8_t)(best_period - best_period / 2),
        .intervalLen = 1,
    };
    GLB_Set_SPI_CLK(ENABLE, (uint8_t)(best_div - 1));
    SPI_ClockConfig(SPI_ID_0, &clock);
}

void jtag_port_init(void)
{
    jtag_gpio_init();

    GLB_Set_SPI_0_ACT_MOD_Sel(GLB_SPI_PAD_ACT_AS_MASTER);
    GLB_AHB_Slave1_Clock_Gate(DISABLE, BL_AHB_SLAVE1_SPI);
    GLB_AHB_Slave1_Clock_Gate(DISABLE, BL_AHB_SLAVE1_DMA);

    SPI_CFG_Type cfg = {
        .deglitchEnable = DISABLE,
        .continuousEnable = ENABLE,
        .byteSequence = SPI_BYTE_INVERSE_BYTE0_FIRST,
        .bitSequence = SPI_BIT_INVERSE_LSB_FIRST,
        .clkPhaseInv = SPI_CLK_PHASE_INVERSE_0,
        .clkPolarity = SPI_CLK_POLARITY_LOW,
        .frameSize = SPI_FRAME_SIZE_8,
    };
    SPI_Init(SPI_ID_0, &cfg);
    SPI_RxIgnoreDisable(SPI_ID_0);

    SPI_FifoCfg_Type fifo = {
        .txFifoThreshold = 1,
        .rxFifoThreshold = 0,
        .txFifoDmaEnable = ENABLE,
        .rxFifoDmaEnable = ENABLE,
    };
    SPI_FifoConfig(SPI_ID_0, &fifo);

    DMA_Enable();

    if (spi_hz) {
        spi_set_frequency(spi_hz);
    }
}

void jtag_port_set_frequency(uint32_t hz)
{
    jtag_gpio_set_frequency(hz);
    spi_hz = hz;
    spi_set_frequency(hz);
}

static void spi_bit_order(bool lsb_first)
{
    uint32_t cr = BL_RD_REG(SPI_BASE, SPI_CONFIG);
    cr = lsb_first ? BL_SET_REG_BIT(cr, SPI_CR_SPI_BIT_INV) : BL_CLR_REG_BIT(cr, SPI_CR_SPI_BIT_INV);
    BL_WR_REG(SPI_BASE, SPI_CONFIG, cr);
}

static void dma_start(DMA_Chan_Type ch, DMA_Trans_Dir_Type dir, uint32_t src, uint32_t dst, uint32_t n,
                      bool src_inc, bool dst_inc)
{
    DMA_Channel_Cfg_Type cfg = {
        .srcDmaAddr = src,
        .destDmaAddr = dst,
        .transfLength = n,
        .dir = dir,
        .ch = ch,
        .srcTransfWidth = DMA_TRNS_WIDTH_8BITS,
        .dstTransfWidth = DMA_TRNS_WIDTH_8BITS,
        .srcBurstSzie = DMA_BURST_SIZE_1,
        .dstBurstSzie = DMA_BURST_SIZE_1,
        .dstAddMode = DISABLE,
        .dstMinMode = DISABLE,
        .fixCnt = 0,
        .srcAddrInc = src_inc,
        .destAddrInc = dst_inc,
        .srcPeriph = dir == DMA_TRNS_P2M ? DMA_REQ_SPI_RX : DMA_REQ_NONE,
        .dstPeriph = dir == DMA_TRNS_M2P ? DMA_REQ_SPI_TX : DMA_REQ_NONE,
    };
    DMA_Channel_Init(&cfg);
    DMA_Channel_Enable(ch);
}

/*
 * Shift n (1..4095) bytes through SPI0, from tdi or, when tdi_repeat, n
 * times the byte at tdi; TDO bytes go to tdo or are dropped.  TCK and
 * TDI/TDO are SPI pads meanwhile.
 */
static void spi_shift(bool lsb_first, const uint8_t *tdi, bool tdi_repeat, uint8_t *tdo, uint32_t n)
{
    uint8_t last = tdi_repeat ? tdi[0] : tdi[n - 1];
    bool last_tdi = lsb_first ? (last >> 7) & 1 : last & 1;

    spi_bit_order(lsb_first);
    SPI_ClrTxFifo(SPI_ID_0);
    SPI_ClrRxFifo(SPI_ID_0);

    GLB_GPIO_Func_Init(GPIO_FUN_SPI, spi_pins, sizeof(spi_pins) / sizeof(spi_pins[0]));

    dma_start(SPI_DMA_RX, DMA_TRNS_P2M, SPI_RX_FIFO_ADDR, (uint32_t)(tdo ? tdo : &spi_discard), n, false,
              tdo != 0);
    dma_start(SPI_DMA_TX, DMA_TRNS_M2P, (uint32_t)tdi, SPI_TX_FIFO_ADDR, n, !tdi_repeat, false);
    SPI_Enable(SPI_ID_0, SPI_WORK_MODE_MASTER);

    while (DMA_Channel_Is_Busy(SPI_DMA_RX) == SET) {
    }

    SPI_Disable(SPI_ID_0, SPI_WORK_MODE_MASTER);
    DMA_Channel_Disable(SPI_DMA_TX);
    DMA_Channel_Disable(SPI_DMA_RX);

    /* Back to GPIO with TDI where SPI left it; TCK is low on both sides. */
    jtag_gpio_set_tdi(last_tdi);
    jtag_gpio_claim_pins();
}

void jtag_port_shift_bytes(bool lsb_first, const uint8_t *tdi, uint8_t *tdo, uint32_t n)
{
    if (!spi_usable) {
        jtag_gpio_shift_bytes(lsb_first, tdi, tdo, n);
        return;
    }
    while (n) {
        uint32_t chunk = n < SPI_DMA_MAX ? n : SPI_DMA_MAX;
        spi_shift(lsb_first, tdi, false, tdo, chunk);
        tdi += chunk;
        if (tdo) {
            tdo += chunk;
        }
        n -= chunk;
    }
}

uint8_t jtag_port_shift_bits(bool lsb_first, uint8_t tdi, uint32_t nbits)
{
    return jtag_gpio_shift_bits(lsb_first, tdi, nbits);
}

uint8_t jtag_port_shift_tms(uint8_t tms, uint32_t nbits)
{
    return jtag_gpio_shift_tms(tms, nbits);
}

/* Whole bytes of clocks go through SPI with TDI held at its level. */
void jtag_port_clock(uint32_t n)
{
    uint8_t level = jtag_gpio_tdi() ? 0xff : 0x00;

    while (spi_usable && n >= 8) {
        uint32_t bytes = n / 8 < SPI_DMA_MAX ? n / 8 : SPI_DMA_MAX;
        spi_shift(true, &level, true, 0, bytes);
        n -= bytes * 8;
    }
    jtag_gpio_clock(n);
}
