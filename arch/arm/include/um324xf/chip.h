/****************************************************************************
 * arch/arm/include/um324xf/chip.h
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

#ifndef __ARCH_ARM_INCLUDE_UM324XF_CHIP_H
#define __ARCH_ARM_INCLUDE_UM324XF_CHIP_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Unicmicro UM324xF Family Capabilities (UM3241F / UM3242F)
 *
 * Core: ARM Cortex-M4F (r0p1) up to 336 MHz, FPU + 8-region MPU
 * Internal Flash: 512 KB eFlash (64 x 8 KB pages) at 0x00000000
 * Internal SRAM:
 *   - SRAM0: 128 KB (0 wait-state) at 0x20000000
 *   - SRAM1:  32 KB at 0x20020000 (160 KB contiguous general SRAM)
 *   - SRAM2:  32 KB streaming SRAM at 0x20028000 (DMA read, CPU/DMA write)
 *   - BKSRAM:  4 KB retention SRAM at 0x40c00000
 * External QSPI Memory Window:
 *   - Read/Write DAC window at 0x38000000 (up to 64 MB; 2 MB APS1604M SiP)
 *   - Read-only Code alias at 0x00080000 (immediately contiguous to eFlash)
 */

#if defined(CONFIG_ARCH_CHIP_UM3241F) || defined(CONFIG_ARCH_CHIP_UM3242F)
#  define UM324XF_NATIM                 2   /* Advanced timers: TIM0, TIM7 */
#  define UM324XF_NGTIM                 10  /* General timers: TIM1..4, TIM8..13 */
#  define UM324XF_NBTIM                 2   /* Basic timers: TIM5, TIM6 */
#  define UM324XF_NTIM                  14  /* All 14 timers have 32-bit CNT/ARR/CCR */
#  define UM324XF_NDMA                  2   /* DMA0, DMA1 (8 channels each) */
#  define UM324XF_NSPI                  4   /* SPI0..SPI3 */
#  define UM324XF_NQSPIMEM              1   /* QSPI with DAC + 2 KB QSPICACHE */
#  define UM324XF_NUART                 6   /* 16550-compatible UART0..UART5 */
#  define UM324XF_NUSART                2   /* Synchronous/async USART6..USART7 */
#  define UM324XF_NLPUART               1   /* Low-power LPUART */
#  define UM324XF_NI2C                  3   /* DesignWare I2C0..I2C2 */
#  define UM324XF_NCAN                  2   /* Classic CAN 2.0A/B CAN0..CAN1 */
#  define UM324XF_NUSBDEV               1   /* Full-Speed USB 2.0 Device (EP0..EP4) */
#  define UM324XF_NSDIO                 1   /* SD/SDIO/eMMC host */
#  define UM324XF_NADC                  2   /* 12-bit SAR ADC0..ADC1 */
#  define UM324XF_NDAC                  1   /* Dual-channel 12-bit DAC */
#  define UM324XF_NGPIO_PORTS           6   /* GPIOA, GPIOB, GPIOC, GPIOD, GPIOE, GPIOH */
#  define UM324XF_NCRC                  1   /* Hardware CRC */
#  define UM324XF_NSHA                  1   /* Hardware SHA accelerator */
#  define UM324XF_NRNG                  1   /* Hardware TRNG */
#else
#  error "Unsupported UM324xF chip variant"
#endif

/* NVIC priority levels: UM324xF implements 4 priority bits (16 levels) */

#define NVIC_SYSH_PRIORITY_MIN          0xf0 /* All bits[7:4] set -> minimum priority */
#define NVIC_SYSH_PRIORITY_DEFAULT      0x80 /* Midpoint default priority */
#define NVIC_SYSH_PRIORITY_MAX          0x00 /* Zero is maximum priority */
#define NVIC_SYSH_PRIORITY_STEP         0x10 /* Four bits of interrupt priority used */

#endif /* __ARCH_ARM_INCLUDE_UM324XF_CHIP_H */
