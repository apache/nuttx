/****************************************************************************
 * boards/arm/stm32h7/mthCoreH743-v1/src/stm32_ws2812.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <syslog.h>
#include <errno.h>
#include <string.h>
#include <stdlib.h>

#include <nuttx/cache.h>
#include <nuttx/timers/pwm.h>
#include <nuttx/leds/ws2812.h>

#include "arm_internal.h"
#include "stm32_gpio.h"
#include "hardware/stm32_pinmap.h"
#include "hardware/stm32_rcc.h"
#include "hardware/stm32_tim.h"
#include "hardware/stm32_dmamux.h"
#include "hardware/stm32_dma.h"

#ifndef CONFIG_WS2812_NON_SPI_DRIVER
#  error "This driver requires CONFIG_WS2812_NON_SPI_DRIVER=y in menuconfig"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define WS2812_PWM_FREQ       800000  /* 800 kHz (1.25 us per bit) */

/* At 240 MHz, each non-inverted PWM period takes 300 timer ticks.
 * A zero stays high for 84 ticks (350 ns), a one for 156 (650 ns).
 */

#define WS2812_ARR_VALUE      (300 - 1)
#define WS2812_CCR_BIT0       84
#define WS2812_CCR_BIT1       156

/* Reserve space for 100 LEDs and trailing zero pulses. */

#define WS2812_MAX_LEDS 100
#define MAX_LED_PULSES ((WS2812_MAX_LEDS * 24) + 4)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct stm32_ws2812_priv_s
{
  struct ws2812_dev_s        dev;
  uint16_t                   num_leds;
  uint32_t                  *dma_buffer;
  size_t                     buf_size;
  size_t                     total_pulses;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int stm32_ws2812_open(FAR struct file *filep);
static int stm32_ws2812_close(FAR struct file *filep);
static ssize_t stm32_ws2812_write(FAR struct file *filep,
                                  FAR const char *data, size_t len);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct stm32_ws2812_priv_s g_ws2812_priv;

static uint32_t g_ws2812_dmabuf[MAX_LED_PULSES]
  locate_data(".sram1") aligned_data(32);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static int stm32_ws2812_open(FAR struct file *filep)
{
  return OK;
}

static int stm32_ws2812_close(FAR struct file *filep)
{
  return OK;
}

/****************************************************************************
 * Name: stm32_ws2812_write
 ****************************************************************************/

static ssize_t stm32_ws2812_write(FAR struct file *filep,
                                  FAR const char *data, size_t len)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct ws2812_dev_s *dev = inode->i_private;
  FAR struct stm32_ws2812_priv_s *priv =
    (FAR struct stm32_ws2812_priv_s *)dev;
  size_t num_leds_to_update;
  size_t bit_offset = 0;
  int i;
  int bit;

  if (!data || len == 0)
    {
      return -EINVAL;
    }

  num_leds_to_update = len / 4;
  if (num_leds_to_update > priv->num_leds)
    {
      num_leds_to_update = priv->num_leds;
    }

  /* Encode each pixel in GRB order using PWM mode 1. */

  for (i = 0; i < num_leds_to_update; i++)
    {
      uint8_t r = data[i * 4 + 2];
      uint8_t g = data[i * 4 + 1];
      uint8_t b = data[i * 4 + 0];

      uint32_t grb = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;

      for (bit = 23; bit >= 0; bit--)
        {
          if ((grb >> bit) & 1)
            {
              priv->dma_buffer[bit_offset++] = WS2812_CCR_BIT1;
            }
          else
            {
              priv->dma_buffer[bit_offset++] = WS2812_CCR_BIT0;
            }
        }
    }

  /* With CCR1 preload enabled, the first zero ends the final bit and
   * the second keeps PA0 low after DMA stops.
   */

  priv->dma_buffer[bit_offset++] = 0;
  priv->dma_buffer[bit_offset++] = 0;

  /* Clean the data cache before DMA reads the pulses. */

  up_clean_dcache((uintptr_t)priv->dma_buffer,
                  (uintptr_t)priv->dma_buffer +
                  (bit_offset * sizeof(uint32_t)));

  /* Stop TIM2 and disable DMA requests before reconfiguration. */

  modifyreg32(STM32_TIM2_BASE + STM32_GTIM_CR1_OFFSET, GTIM_CR1_CEN, 0);
  modifyreg32(STM32_TIM2_BASE + STM32_GTIM_DIER_OFFSET, GTIM_DIER_CC1DE, 0);

  putreg32(0, STM32_DMA1_S0CR);
  while (getreg32(STM32_DMA1_S0CR) & DMA_SCR_EN);

  /* Clear DMA error flags. */

  putreg32(0x3d, STM32_DMA1_BASE + STM32_DMA_LIFCR_OFFSET);
  putreg32(0x21, STM32_DMA1_BASE + STM32_DMA_S0FCR_OFFSET);

  /* Use DMAR to update CCR1 (DBA = 13, DBL = one word). */

  putreg32((uint32_t)(STM32_TIM2_BASE + STM32_GTIM_DMAR_OFFSET),
           STM32_DMA1_S0PAR);
  putreg32((uint32_t)priv->dma_buffer, STM32_DMA1_S0M0AR);
  putreg32(bit_offset, STM32_DMA1_S0NDTR);

  uint32_t cr = DMA_SCR_DIR_M2P     |
                DMA_SCR_MINC        |
                DMA_SCR_PSIZE_32BITS |
                DMA_SCR_MSIZE_32BITS |
                (3 << 16)           |
                DMA_SCR_EN;

  putreg32(cr, STM32_DMA1_S0CR);

  putreg32(WS2812_ARR_VALUE, STM32_TIM2_BASE + STM32_GTIM_ARR_OFFSET);
  putreg32(0, STM32_TIM2_BASE + STM32_GTIM_CCR1_OFFSET);
  putreg32(0, STM32_TIM2_BASE + STM32_GTIM_CNT_OFFSET);
  putreg32(0, STM32_TIM2_BASE + STM32_GTIM_SR_OFFSET);

  /* Enable timer DMA requests. */

  modifyreg32(STM32_TIM2_BASE + STM32_GTIM_DIER_OFFSET, 0, GTIM_DIER_CC1DE);

  /* Disable one-pulse mode for continuous counting. */

  modifyreg32(STM32_TIM2_BASE + STM32_GTIM_CR1_OFFSET, GTIM_CR1_OPM, 0);

  /* Start the timer. */

  modifyreg32(STM32_TIM2_BASE + STM32_GTIM_CR1_OFFSET, 0, GTIM_CR1_CEN);

  /* Return without waiting.  PA0 goes low after the transfer. */

  return len;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int stm32_ws2812_initialize(FAR const char *devpath, uint16_t num_leds)
{
  int ret;

  if (num_leds == 0 || num_leds > WS2812_MAX_LEDS)
    {
      return -EINVAL;
    }

  syslog(LOG_INFO, "WS2812: Initializing Pure Direct NON-INVERTED "
         "PWM Mode 1 driver on PA0\n");

  modifyreg32(STM32_RCC_AHB2ENR, 0, (1 << 29) | (1 << 30));
  modifyreg32(STM32_RCC_AHB1ENR, 0, RCC_AHB1ENR_DMA1EN);
  modifyreg32(STM32_RCC_AHB4ENR, 0, (1 << 28));

  modifyreg32(STM32_RCC_APB1LENR, 0, RCC_APB1LENR_TIM2EN);
  modifyreg32(STM32_RCC_APB1LRSTR, RCC_APB1LRSTR_TIM2RST, 0);

  stm32_configgpio(GPIO_ALT | GPIO_AF1 | GPIO_PUSHPULL |
                   GPIO_PORTA | GPIO_PIN0 | GPIO_SPEED_50MHz);

  memset(&g_ws2812_priv, 0, sizeof(struct stm32_ws2812_priv_s));
  g_ws2812_priv.num_leds = num_leds;

  g_ws2812_priv.dev.open  = stm32_ws2812_open;
  g_ws2812_priv.dev.close = stm32_ws2812_close;
  g_ws2812_priv.dev.write = stm32_ws2812_write;
  g_ws2812_priv.dev.read  = NULL;
  g_ws2812_priv.dev.nleds = num_leds;

  g_ws2812_priv.total_pulses = MAX_LED_PULSES;
  g_ws2812_priv.buf_size = MAX_LED_PULSES * sizeof(uint32_t);
  g_ws2812_priv.dma_buffer = g_ws2812_dmabuf;
  memset(g_ws2812_priv.dma_buffer, 0, g_ws2812_priv.buf_size);

  putreg32(0, STM32_TIM2_BASE + STM32_GTIM_PSC_OFFSET);
  putreg32(WS2812_ARR_VALUE, STM32_TIM2_BASE + STM32_GTIM_ARR_OFFSET);
  putreg32(0, STM32_TIM2_BASE + STM32_GTIM_CCR1_OFFSET);

  uint32_t dcr = (0 << 8) | 0x0d;

  putreg32(dcr, STM32_TIM2_BASE + STM32_GTIM_DCR_OFFSET);

  /* Enable CCR1 preload for stable PWM mode 1 timing. */

  uint32_t ccmr1 = getreg32(STM32_TIM2_BASE + STM32_GTIM_CCMR1_OFFSET);

  ccmr1 &= ~GTIM_CCMR1_OC1M_MASK;
  ccmr1 |= (GTIM_CCMR_MODE_PWM1 << GTIM_CCMR1_OC1M_SHIFT);
  ccmr1 |= GTIM_CCMR1_OC1PE;
  putreg32(ccmr1, STM32_TIM2_BASE + STM32_GTIM_CCMR1_OFFSET);

  /* Select active-high output (CC1P = 0). */

  uint32_t ccer = getreg32(STM32_TIM2_BASE + STM32_GTIM_CCER_OFFSET);

  ccer |= GTIM_CCER_CC1E;
  ccer &= ~GTIM_CCER_CC1P;
  putreg32(ccer, STM32_TIM2_BASE + STM32_GTIM_CCER_OFFSET);

  putreg32(GTIM_EGR_UG, STM32_TIM2_BASE + STM32_GTIM_EGR_OFFSET);
  putreg32(0, STM32_TIM2_BASE + STM32_GTIM_SR_OFFSET);

  uint32_t cr1 = getreg32(STM32_TIM2_BASE + STM32_GTIM_CR1_OFFSET);

  cr1 &= ~(GTIM_CR1_UDIS | GTIM_CR1_URS | GTIM_CR1_CEN);
  putreg32(cr1, STM32_TIM2_BASE + STM32_GTIM_CR1_OFFSET);

  putreg32(18, STM32_DMAMUX1_C0CR);

  ret = ws2812_register(devpath, &g_ws2812_priv.dev);
  if (ret < 0)
    {
      return ret;
    }

  return OK;
}
