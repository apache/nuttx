/****************************************************************************
 * arch/arm/include/stm32h7/stm32h7_adc.h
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

#ifndef __ARCH_ARM_INCLUDE_STM32H7_STM32H7_ADC_H
#define __ARCH_ARM_INCLUDE_STM32H7_STM32H7_ADC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdint.h>
#include <nuttx/compiler.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/analog/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* STM32-specific ADC ioctls.  The hardware SMPR encoding and the zero-copy
 * DMA capture API must not leak into the common NuttX ADC API; these
 * commands occupy the AN_STM32 block of include/nuttx/analog/ioctl.h.
 *
 * ANIOC_STM32_ADC_DMA_START: Start a circular or stream DMA capture session
 * IN: struct adc_stm32_dma_start_s * (halfint selects sub-mode)
 * OUT: None; -EINVAL if DMA is not configured for the block, -EBUSY if a
 * capture is already running
 *
 * ANIOC_STM32_ADC_DMA_STOP: Stop the DMA capture session and the
 * trigger timer
 * IN: None
 * OUT: None
 *
 * ANIOC_STM32_ADC_DMA_GET_EVENT: Wait (blocking) for a half-transfer
 * DMA event
 * IN: None
 * OUT: struct adc_stm32_dma_event_s * with zero-copy pointer to the
 * ready half
 *
 * ANIOC_STM32_ADC_INFO: Query ADC capabilities and current runtime state
 * IN: None
 * OUT: struct adc_stm32_info_s *
 *
 * ANIOC_STM32_ADC_SET_CONFIG: Apply a new sample time code and resolution
 * IN: struct adc_stm32_config_s *; -EINVAL for an invalid combination,
 * -EBUSY while a capture is running or a conversion is armed (RM0433
 * SMPR/RES write window)
 * OUT: None
 */

#define ANIOC_STM32_ADC_DMA_START         _ANIOCW(AN_STM32_FIRST + 2, \
                                                  struct adc_stm32_dma_start_s)
#define ANIOC_STM32_ADC_DMA_STOP          _ANIOC(AN_STM32_FIRST + 3)
#define ANIOC_STM32_ADC_DMA_GET_EVENT     _ANIOCR(AN_STM32_FIRST + 4, \
                                                  struct adc_stm32_dma_event_s)
#define ANIOC_STM32_ADC_INFO              _ANIOCR(AN_STM32_FIRST + 5, \
                                                  struct adc_stm32_info_s)
#define ANIOC_STM32_ADC_SET_CONFIG        _ANIOCW(AN_STM32_FIRST + 6, \
                                                  struct adc_stm32_config_s)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* STM32-specific ADC ioctl argument structures (ANIOC_STM32_ADC_*).  The
 * hardware SMPR encoding and the zero-copy DMA capture API are not part of
 * the common NuttX ADC API, so these definitions live in this chip header,
 * which applications include as <arch/chip/stm32h7_adc.h>.
 */

struct adc_stm32_dma_start_s
{
  uint8_t halfint; /* 0 = circular over the whole buffer,
                    * 1 = stream with half-buffer events */
};

struct adc_stm32_dma_event_s
{
  FAR uint16_t *buffer; /* Ready half of the DMA buffer (zero-copy) */
  int half;             /* 0 = first half, 1 = second half */
};

struct adc_stm32_info_s
{
  uint8_t  sample_bits;          /* ADC resolution in bits */
  uint8_t  dma_enabled;          /* 1 if circular DMA capture is running */
  uint8_t  halfint_enabled;      /* Current half-interrupt state */
  uint32_t dma_buffer_size;      /* DMA buffer length in samples */
  uint32_t dma_timer_frequency;  /* Trigger timer frequency in Hz */
  uint32_t lost_halves;          /* Lost/overflowed half events counter */
  FAR uint16_t *dma_buffer;      /* Pointer to the full DMA buffer */
  uint8_t  smpr;                 /* Sample time code (hardware encoding,
                                  * STM32H7 SMPR1/SMPR2, RM0433):
                                  * 0-7 = 1.5-810.5 ADC clock cycles */
};

struct adc_stm32_config_s
{
  uint8_t smpr;       /* Sample time selection code (hardware encoding,
                      * STM32H7 SMPR1/SMPR2, RM0433):
                      * 0-7 = 1.5-810.5 ADC clock cycles) */
  uint8_t resolution; /* Conversion resolution in bits:
                      * 8/10/12/14/16 */
};

#endif /* __ARCH_ARM_INCLUDE_STM32H7_STM32H7_ADC_H */
