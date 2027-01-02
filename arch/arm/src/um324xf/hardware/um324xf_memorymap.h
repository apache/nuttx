/****************************************************************************
 * arch/arm/src/um324xf/hardware/um324xf_memorymap.h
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

#ifndef __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_MEMORYMAP_H
#define __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_MEMORYMAP_H

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* System Memory Regions ****************************************************/

#define UM324XF_FLASH_BASE        0x00000000ul /* 512 KB internal eFlash */
#define UM324XF_FLASH_SIZE        0x00080000ul
#define UM324XF_FLASH_ALIAS_BASE  0x08000000ul /* eFlash alias */

#define UM324XF_QSPI_CODE_BASE    0x00080000ul /* QSPI read-only code alias */
#define UM324XF_QSPI_MEM_BASE     0x38000000ul /* QSPI read/write DAC window */
#define UM324XF_PSRAM_TOTAL_SIZE  0x00200000ul /* 2 MB APS1604M SiP PSRAM */
#define UM324XF_PSRAM_CODE_SIZE   0x00180000ul /* 1536 KB cold-code partition */
#define UM324XF_PSRAM_DATA_BASE   0x38180000ul /* 512 KB data partition */
#define UM324XF_PSRAM_DATA_SIZE   0x00080000ul

#define UM324XF_USER_OPT_BASE     0x04000000ul /* 8 KB User Option area */
#define UM324XF_OTP_BASE          0x04002000ul /* 8 KB OTP area */
#define UM324XF_UID_BASE          0x04008048ul /* 128-bit Unique Device ID */

#define UM324XF_SRAM0_BASE        0x20000000ul /* 128 KB 0-wait-state SRAM0 */
#define UM324XF_SRAM0_SIZE        0x00020000ul
#define UM324XF_SRAM1_BASE        0x20020000ul /* 32 KB general SRAM1 */
#define UM324XF_SRAM1_SIZE        0x00008000ul
#define UM324XF_SRAM_GEN_END      0x20028000ul /* End of 160 KB general SRAM */

#define UM324XF_SRAM2_BASE        0x20028000ul /* 32 KB streaming DMA SRAM2 */
#define UM324XF_SRAM2_SIZE        0x00008000ul

#define UM324XF_QSPICACHE_BASE    0x3cfffc00ul /* 2 KB QSPI I-Cache control */
#define UM324XF_PERIPH_BASE       0x40000000ul
#define UM324XF_EMC_DATA_BASE     0x68000000ul
#define UM324XF_EMC_BASE          0x6a000000ul

/* Bus Base Addresses *******************************************************/

#define UM324XF_AHB0PERIPH_BASE   0x40000000ul
#define UM324XF_ANALOG_BASE       0x40080000ul
#define UM324XF_APB0PERIPH_BASE   0x40b00000ul
#define UM324XF_BKSRAM_BASE       0x40c00000ul /* 4 KB retention SRAM */
#define UM324XF_APB3PERIPH_BASE   0x40e00000ul
#define UM324XF_AHB1PERIPH_BASE   0x45000000ul
#define UM324XF_APB1PERIPH_BASE   0x46000000ul
#define UM324XF_APB2PERIPH_BASE   0x47000000ul

/* AHB0 Peripherals *********************************************************/

#define UM324XF_EFC_BASE          0x40000000ul
#define UM324XF_EMAC_BASE         0x40100000ul
#define UM324XF_DCMI_BASE         0x40200000ul
#define UM324XF_SDIO_BASE         0x40500000ul
#define UM324XF_DMA0_BASE         0x40700000ul
#define UM324XF_DMA1_BASE         0x40800000ul
#define UM324XF_USB_BASE          0x40900000ul
#define UM324XF_CRC_BASE          0x40a00000ul

/* AHB1 Peripherals *********************************************************/

#define UM324XF_GPIOA_BASE        0x45000000ul
#define UM324XF_GPIOB_BASE        0x45000400ul
#define UM324XF_GPIOC_BASE        0x45000800ul
#define UM324XF_GPIOD_BASE        0x45000c00ul
#define UM324XF_GPIOE_BASE        0x45001000ul
#define UM324XF_GPIOH_BASE        0x45001c00ul
#define UM324XF_AES_BASE          0x45100000ul
#define UM324XF_SHA_BASE          0x45200000ul
#define UM324XF_CORDIC_BASE       0x45400000ul

/* APB0 Peripherals (max 168 MHz) *******************************************/

#define UM324XF_RTC_BASE          0x40b00000ul
#define UM324XF_PMU_BASE          0x40b00100ul
#define UM324XF_RCM_BASE          0x40b01000ul
#define UM324XF_SYSCFG_BASE       0x40b02000ul
#define UM324XF_UART1_BASE        0x40b03000ul
#define UM324XF_USART6_BASE       0x40b04000ul
#define UM324XF_WWDT_BASE         0x40b05000ul
#define UM324XF_IWDT_BASE         0x40b06000ul
#define UM324XF_LPUART_BASE       0x40b07000ul
#define UM324XF_LPTIM0_BASE       0x40b09000ul
#define UM324XF_LPTIM1_BASE       0x40b0a000ul
#define UM324XF_RNG_BASE          0x40b0d000ul

/* APB1 Peripherals (max 336 MHz) *******************************************/

#define UM324XF_SPI0_BASE         0x46001000ul
#define UM324XF_UART2_BASE        0x46003000ul
#define UM324XF_UART3_BASE        0x46004000ul
#define UM324XF_UART4_BASE        0x46005000ul
#define UM324XF_UART5_BASE        0x46006000ul
#define UM324XF_I2C0_BASE         0x46007000ul
#define UM324XF_I2C1_BASE         0x46008000ul
#define UM324XF_I2C2_BASE         0x46009000ul
#define UM324XF_TIM1_BASE         0x4600a000ul
#define UM324XF_TIM2_BASE         0x4600a400ul
#define UM324XF_TIM3_BASE         0x4600a800ul
#define UM324XF_TIM4_BASE         0x4600ac00ul
#define UM324XF_TIM5_BASE         0x4600b000ul
#define UM324XF_TIM6_BASE         0x4600b400ul
#define UM324XF_DAC_BASE          0x4600c000ul
#define UM324XF_TIM11_BASE        0x4600d000ul
#define UM324XF_TIM12_BASE        0x4600e000ul
#define UM324XF_TIM13_BASE        0x4600f000ul

/* APB2 Peripherals (max 336 MHz) *******************************************/

#define UM324XF_SPI1_BASE         0x47000000ul
#define UM324XF_SPI2_BASE         0x47001000ul
#define UM324XF_SPI3_BASE         0x47002000ul
#define UM324XF_TIM0_BASE         0x47004000ul
#define UM324XF_TIM7_BASE         0x47005000ul
#define UM324XF_ADC0_BASE         0x47006000ul
#define UM324XF_ADC1_BASE         0x47007000ul
#define UM324XF_TIM8_BASE         0x47009000ul
#define UM324XF_TIM9_BASE         0x4700a000ul
#define UM324XF_TIM10_BASE        0x4700b000ul
#define UM324XF_USART7_BASE       0x4700c000ul
#define UM324XF_I2S0_BASE         0x4700d000ul
#define UM324XF_I2S1_BASE         0x4700e000ul
#define UM324XF_UART0_BASE        0x4700f000ul

/* APB3 Peripherals (max 84 MHz) ********************************************/

#define UM324XF_CAN0_BASE         0x40e00000ul
#define UM324XF_CAN1_BASE         0x40e01000ul
#define UM324XF_QSPI_BASE         0x40e02000ul
#define UM324XF_ICACHE_BASE       0x40e03000ul
#define UM324XF_DCACHE_BASE       0x40e04000ul

#endif /* __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_MEMORYMAP_H */
