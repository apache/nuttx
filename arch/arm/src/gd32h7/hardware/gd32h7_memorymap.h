/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_memorymap.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_MEMORYMAP_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_MEMORYMAP_H

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The address map is the same on the GD32H73x/75x and the GD32H77x/78x
 * lines (gd32h73x_75x.h and gd32h77x_78x.h of the GigaDevice firmware
 * libraries).  A peripheral that a part does not have reads as reserved.
 */

/* Memories */

#define GD32H7_ITCM_BASE         0x00000000  /* ITCM RAM */
#define GD32H7_FLASH_BASE        0x08000000  /* Main flash */
#define GD32H7_DTCM_BASE         0x20000000  /* DTCM RAM */
#define GD32H7_AXISRAM_BASE      0x24000000  /* AXI SRAM (+ shared RAM) */
#define GD32H7_SRAM0_BASE        0x30000000  /* SRAM0, 16 KB */
#define GD32H7_SRAM1_BASE        0x30004000  /* SRAM1, 16 KB */
#define GD32H7_BKPSRAM_BASE      0x38800000  /* Backup SRAM, 4 KB */
#define GD32H7_EXMC_BANK0_BASE   0x60000000  /* EXMC NOR/PSRAM/SRAM */
#define GD32H7_OSPI1_MEM_BASE    0x70000000  /* OSPI1 memory window */
#define GD32H7_EXMC_BANK2_BASE   0x80000000  /* EXMC NAND */
#define GD32H7_OSPI0_MEM_BASE    0x90000000  /* OSPI0 memory window */
#define GD32H7_SDRAM0_BASE       0xc0000000  /* EXMC SDRAM device 0 */
#define GD32H7_SDRAM1_BASE       0xd0000000  /* EXMC SDRAM device 1 */

/* Device electronic signature: the 96-bit unique device ID, also the
 * serial number of the USBHS device library of the firmware libraries.
 */

#define GD32H7_UID_BASE          0x1ff0f7e8  /* 96-bit unique ID */

/* One time programmable memory of the GD32H77x/78x, 0x1fff0000-0x1fff19ff
 * (hardware/gd32h77x_78x_nvmc.h).  The system memory below it
 * (0x1fef0000-0x1ffeffff) holds the GigaDevice boot loader and has no
 * program interface.
 */

#define GD32H7_OTP_BASE          0x1fff0000  /* OTP, H77x/78x */

/* Bus bases */

#define GD32H7_APB1_BASE         0x40000000
#define GD32H7_APB2_BASE         0x40010000
#define GD32H7_AHB1_BASE         0x40020000
#define GD32H7_AHB2_BASE         0x48000000
#define GD32H7_APB3_BASE         0x50000000
#define GD32H7_AHB3_BASE         0x51000000
#define GD32H7_APB4_BASE         0x58000000
#define GD32H7_AHB4_BASE         0x58020000

/* APB1 peripherals */

#define GD32H7_TIMER1_BASE       0x40000000
#define GD32H7_TIMER2_BASE       0x40000400
#define GD32H7_TIMER3_BASE       0x40000800
#define GD32H7_TIMER4_BASE       0x40000c00
#define GD32H7_TIMER5_BASE       0x40001000
#define GD32H7_TIMER6_BASE       0x40001400
#define GD32H7_SPI1_BASE         0x40003800
#define GD32H7_SPI2_BASE         0x40003c00
#define GD32H7_RSPDIF_BASE       0x40004000
#define GD32H7_USART1_BASE       0x40004400
#define GD32H7_USART2_BASE       0x40004800
#define GD32H7_UART3_BASE        0x40004c00
#define GD32H7_UART4_BASE        0x40005000
#define GD32H7_I2C0_BASE         0x40005400
#define GD32H7_I2C1_BASE         0x40005800
#define GD32H7_I2C3_BASE         0x40005c00
#define GD32H7_DAC_BASE          0x40007400
#define GD32H7_UART6_BASE        0x40007800
#define GD32H7_UART7_BASE        0x40007c00
#define GD32H7_CTC_BASE          0x40008400
#define GD32H7_MDIO_BASE         0x40009400
#define GD32H7_I2C2_BASE         0x4000c000
#define GD32H7_TIMER22_BASE      0x4000e000
#define GD32H7_TIMER23_BASE      0x4000e400
#define GD32H7_TIMER30_BASE      0x4000e800
#define GD32H7_TIMER31_BASE      0x4000ec00
#define GD32H7_TIMER50_BASE      0x4000f000
#define GD32H7_TIMER51_BASE      0x4000f400

/* APB2 peripherals */

#define GD32H7_TIMER0_BASE       0x40010000
#define GD32H7_TIMER7_BASE       0x40010400
#define GD32H7_USART0_BASE       0x40011000
#define GD32H7_USART5_BASE       0x40011400
#define GD32H7_ADC0_BASE         0x40012400
#define GD32H7_ADC1_BASE         0x40012800
#define GD32H7_ADC2_BASE         0x40012c00
#define GD32H7_SPI0_BASE         0x40013000
#define GD32H7_SPI3_BASE         0x40013400
#define GD32H7_SPI5_BASE         0x40013800
#define GD32H7_TIMER14_BASE      0x40014000
#define GD32H7_TIMER15_BASE      0x40014400
#define GD32H7_TIMER16_BASE      0x40014800
#define GD32H7_SPI4_BASE         0x40015000
#define GD32H7_SAI0_BASE         0x40015800
#define GD32H7_SAI1_BASE         0x40015c00
#define GD32H7_SAI2_BASE         0x40016000
#define GD32H7_HPDF_BASE         0x40017000
#define GD32H7_TRIGSEL_BASE      0x40018400
#define GD32H7_EDOUT_BASE        0x40018800
#define GD32H7_CAN0_BASE         0x4001a000
#define GD32H7_CAN1_BASE         0x4001b000
#define GD32H7_CAN2_BASE         0x4001c000
#define GD32H7_TIMER40_BASE      0x4001d000
#define GD32H7_TIMER41_BASE      0x4001d400
#define GD32H7_TIMER42_BASE      0x4001d800
#define GD32H7_TIMER43_BASE      0x4001dc00
#define GD32H7_TIMER44_BASE      0x4001f000

/* APB3 peripherals */

#define GD32H7_TLI_BASE          0x50001000
#define GD32H7_WWDGT_BASE        0x50003000

/* APB4 peripherals */

#define GD32H7_EXTI_BASE         0x58000000
#define GD32H7_SYSCFG_BASE       0x58000400
#define GD32H7_CMP_BASE          0x58003800
#define GD32H7_VREF_BASE         0x58003c00
#define GD32H7_RTC_BASE          0x58004000
#define GD32H7_FWDGT_BASE        0x58004800
#define GD32H7_PMU_BASE          0x58005800
#define GD32H7_LPDTS_BASE        0x58006800

/* AHB1 peripherals */

#define GD32H7_DMA0_BASE         0x40020000
#define GD32H7_DMA1_BASE         0x40020400
#define GD32H7_DMAMUX_BASE       0x40020800
#ifdef CONFIG_GD32H7_GD32H73X_75X
#  define GD32H7_EFUSE_BASE        0x40022800
#endif
#define GD32H7_ENET0_BASE        0x40028000
#define GD32H7_ENET1_BASE        0x4002a000
#define GD32H7_USBHS0_BASE       0x40040000
#define GD32H7_USBHS1_BASE       0x40080000

/* AHB2 peripherals */

#define GD32H7_DCI_BASE          0x48020000
#define GD32H7_CAU_BASE          0x48021000
#define GD32H7_HAU_BASE          0x48021400
#define GD32H7_TRNG_BASE         0x48021800
#define GD32H7_SDIO1_BASE        0x48022400
#define GD32H7_CPDM_BASE         0x48022800
#define GD32H7_RAMECCMU1_BASE    0x48023000
#define GD32H7_TMU_BASE          0x48024400
#define GD32H7_FAC_BASE          0x48024800

/* AHB3 peripherals */

#define GD32H7_AXIIM_BASE        0x51000000
#define GD32H7_MDMA_BASE         0x52000000
#define GD32H7_IPA_BASE          0x52001000
#define GD32H7_FMC_BASE          0x52002000  /* NVMC on the H77x/78x */
#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define GD32H7_DSI_BASE          0x52003000
#else
#  define GD32H7_FLEXRAMC_BASE     0x52003000
#endif
#define GD32H7_EXMC_BASE         0x52004000
#define GD32H7_OSPI0_BASE        0x52005000
#define GD32H7_SDIO0_BASE        0x52007000
#define GD32H7_RAMECCMU0_BASE    0x52009000
#define GD32H7_OSPI1_BASE        0x5200a000
#define GD32H7_OSPIM_BASE        0x5200b400
#define GD32H7_RTDEC0_BASE       0x5200b800
#define GD32H7_RTDEC1_BASE       0x5200bc00

/* AHB4 peripherals */

#define GD32H7_GPIOA_BASE        0x58020000
#define GD32H7_GPIOB_BASE        0x58020400
#define GD32H7_GPIOC_BASE        0x58020800
#define GD32H7_GPIOD_BASE        0x58020c00
#define GD32H7_GPIOE_BASE        0x58021000
#define GD32H7_GPIOF_BASE        0x58021400
#define GD32H7_GPIOG_BASE        0x58021800
#define GD32H7_GPIOH_BASE        0x58021c00
#define GD32H7_GPIOJ_BASE        0x58022400
#define GD32H7_GPIOK_BASE        0x58022800
#define GD32H7_RCU_BASE          0x58024400
#define GD32H7_CRC_BASE          0x58024c00
#define GD32H7_HWSEM_BASE        0x58026400

/* GD32H77x/78x only */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define GD32H7_EDIM_BASE         0x4000c400
#  define GD32H7_RDCM_BASE         0x40016400
#  define GD32H7_SAI3_BASE         0x40016800
#  define GD32H7_PKCAU_BASE        0x48000000
#  define GD32H7_GPSI_BASE         0x48020200
#  define GD32H7_FFT_BASE          0x48024000
#  define GD32H7_ESC_BASE          0x5f000000
#endif

/* Cortex-M7 private peripherals */

#define GD32H7_DBG_BASE          0xe00e1000

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_MEMORYMAP_H */
