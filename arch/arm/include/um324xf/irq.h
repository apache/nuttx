/****************************************************************************
 * arch/arm/include/um324xf/irq.h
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

/* This file should never be included directly but, rather,
 * only indirectly through nuttx/irq.h
 */

#ifndef __ARCH_ARM_INCLUDE_UM324XF_IRQ_H
#define __ARCH_ARM_INCLUDE_UM324XF_IRQ_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <arch/um324xf/chip.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Processor Exceptions (vectors 0-15) */

#define UM324XF_IRQ_RESERVED            (0)  /* Reserved vector */
#define UM324XF_IRQ_NMI                 (2)  /* Vector  2: Non-Maskable Interrupt */
#define UM324XF_IRQ_HARDFAULT           (3)  /* Vector  3: Hard fault */
#define UM324XF_IRQ_MEMFAULT            (4)  /* Vector  4: Memory management (MPU) */
#define UM324XF_IRQ_BUSFAULT            (5)  /* Vector  5: Bus fault */
#define UM324XF_IRQ_USAGEFAULT          (6)  /* Vector  6: Usage fault */
#define UM324XF_IRQ_SVCALL              (11) /* Vector 11: SVC call */
#define UM324XF_IRQ_DBGMONITOR          (12) /* Vector 12: Debug Monitor */
#define UM324XF_IRQ_PENDSV              (14) /* Vector 14: Pendable system service */
#define UM324XF_IRQ_SYSTICK             (15) /* Vector 15: System tick */

/* External Interrupts (vectors >= 16)
 * Hardware peripheral indices on UM324xF are 0-based (UART0..5, SPI0..3,
 * I2C0..2, CAN0..1, TIM0..13, ADC0..1, DMA0..1).
 */

#define UM324XF_IRQ_FIRST               (16)

#define UM324XF_IRQ_WWDT                (UM324XF_IRQ_FIRST + 0)   /*  0: Window Watchdog */
#define UM324XF_IRQ_LVD                 (UM324XF_IRQ_FIRST + 1)   /*  1: Low Voltage Detection */
#define UM324XF_IRQ_RTC_TAMPER          (UM324XF_IRQ_FIRST + 2)   /*  2: RTC Tamper & Timestamp */
#define UM324XF_IRQ_EFC                 (UM324XF_IRQ_FIRST + 4)   /*  4: Embedded Flash Controller */
#define UM324XF_IRQ_RCM                 (UM324XF_IRQ_FIRST + 5)   /*  5: Reset and Clock Module */
#define UM324XF_IRQ_EXTI0               (UM324XF_IRQ_FIRST + 6)   /*  6: EXTI Line 0 */
#define UM324XF_IRQ_EXTI1               (UM324XF_IRQ_FIRST + 7)   /*  7: EXTI Line 1 */
#define UM324XF_IRQ_EXTI2               (UM324XF_IRQ_FIRST + 8)   /*  8: EXTI Line 2 */
#define UM324XF_IRQ_EXTI3               (UM324XF_IRQ_FIRST + 9)   /*  9: EXTI Line 3 */
#define UM324XF_IRQ_EXTI4               (UM324XF_IRQ_FIRST + 10)  /* 10: EXTI Line 4 */
#define UM324XF_IRQ_DMA0_CH0            (UM324XF_IRQ_FIRST + 11)  /* 11: DMA0 Channel 0 */
#define UM324XF_IRQ_DMA0_CH1            (UM324XF_IRQ_FIRST + 12)  /* 12: DMA0 Channel 1 */
#define UM324XF_IRQ_DMA0_CH2            (UM324XF_IRQ_FIRST + 13)  /* 13: DMA0 Channel 2 */
#define UM324XF_IRQ_DMA0_CH3            (UM324XF_IRQ_FIRST + 14)  /* 14: DMA0 Channel 3 */
#define UM324XF_IRQ_DMA0_CH4            (UM324XF_IRQ_FIRST + 15)  /* 15: DMA0 Channel 4 */
#define UM324XF_IRQ_DMA0_CH5            (UM324XF_IRQ_FIRST + 16)  /* 16: DMA0 Channel 5 */
#define UM324XF_IRQ_DMA0_CH6            (UM324XF_IRQ_FIRST + 17)  /* 17: DMA0 Channel 6 */
#define UM324XF_IRQ_DMA0_CH7            (UM324XF_IRQ_FIRST + 18)  /* 18: DMA0 Channel 7 */
#define UM324XF_IRQ_ADC0                (UM324XF_IRQ_FIRST + 19)  /* 19: ADC0 global */
#define UM324XF_IRQ_ADC1                (UM324XF_IRQ_FIRST + 20)  /* 20: ADC1 global */
#define UM324XF_IRQ_CAN0                (UM324XF_IRQ_FIRST + 21)  /* 21: CAN0 global */
#define UM324XF_IRQ_CAN1                (UM324XF_IRQ_FIRST + 22)  /* 22: CAN1 global */
#define UM324XF_IRQ_EXTI9_5             (UM324XF_IRQ_FIRST + 23)  /* 23: EXTI Lines [9:5] */
#define UM324XF_IRQ_TIM0_BRK_TIM8       (UM324XF_IRQ_FIRST + 24)  /* 24: TIM0 Break / TIM8 */
#define UM324XF_IRQ_TIM0_UP_TIM9        (UM324XF_IRQ_FIRST + 25)  /* 25: TIM0 Update / TIM9 */
#define UM324XF_IRQ_TIM0_TRG_COM_TIM10  (UM324XF_IRQ_FIRST + 26)  /* 26: TIM0 Trigger/Com / TIM10 */
#define UM324XF_IRQ_TIM0_CC             (UM324XF_IRQ_FIRST + 27)  /* 27: TIM0 Capture Compare */
#define UM324XF_IRQ_TIM1                (UM324XF_IRQ_FIRST + 28)  /* 28: TIM1 global */
#define UM324XF_IRQ_TIM2                (UM324XF_IRQ_FIRST + 29)  /* 29: TIM2 global */
#define UM324XF_IRQ_TIM3                (UM324XF_IRQ_FIRST + 30)  /* 30: TIM3 global */
#define UM324XF_IRQ_I2C0                (UM324XF_IRQ_FIRST + 31)  /* 31: I2C0 global */
#define UM324XF_IRQ_I2C1                (UM324XF_IRQ_FIRST + 32)  /* 32: I2C1 global */
#define UM324XF_IRQ_SPI0                (UM324XF_IRQ_FIRST + 35)  /* 35: SPI0 global */
#define UM324XF_IRQ_SPI1                (UM324XF_IRQ_FIRST + 36)  /* 36: SPI1 global */
#define UM324XF_IRQ_UART0               (UM324XF_IRQ_FIRST + 37)  /* 37: UART0 global */
#define UM324XF_IRQ_UART1               (UM324XF_IRQ_FIRST + 38)  /* 38: UART1 global */
#define UM324XF_IRQ_UART2               (UM324XF_IRQ_FIRST + 39)  /* 39: UART2 global */
#define UM324XF_IRQ_EXTI15_10           (UM324XF_IRQ_FIRST + 40)  /* 40: EXTI Lines [15:10] */
#define UM324XF_IRQ_RTC_ALARM           (UM324XF_IRQ_FIRST + 41)  /* 41: RTC Alarm */
#define UM324XF_IRQ_TIM7_BRK_TIM11      (UM324XF_IRQ_FIRST + 43)  /* 43: TIM7 Break / TIM11 */
#define UM324XF_IRQ_TIM7_UP_TIM12       (UM324XF_IRQ_FIRST + 44)  /* 44: TIM7 Update / TIM12 */
#define UM324XF_IRQ_TIM7_TRG_COM_TIM13  (UM324XF_IRQ_FIRST + 45)  /* 45: TIM7 Trigger/Com / TIM13 */
#define UM324XF_IRQ_TIM7_CC             (UM324XF_IRQ_FIRST + 46)  /* 46: TIM7 Capture Compare */
#define UM324XF_IRQ_SDIO                (UM324XF_IRQ_FIRST + 47)  /* 47: SDIO global */
#define UM324XF_IRQ_TIM4                (UM324XF_IRQ_FIRST + 50)  /* 50: TIM4 global */
#define UM324XF_IRQ_SPI2                (UM324XF_IRQ_FIRST + 51)  /* 51: SPI2 global */
#define UM324XF_IRQ_UART3               (UM324XF_IRQ_FIRST + 52)  /* 52: UART3 global */
#define UM324XF_IRQ_UART4               (UM324XF_IRQ_FIRST + 53)  /* 53: UART4 global */
#define UM324XF_IRQ_TIM5                (UM324XF_IRQ_FIRST + 54)  /* 54: TIM5 global */
#define UM324XF_IRQ_TIM6                (UM324XF_IRQ_FIRST + 55)  /* 55: TIM6 global */
#define UM324XF_IRQ_DMA1_CH0            (UM324XF_IRQ_FIRST + 56)  /* 56: DMA1 Channel 0 */
#define UM324XF_IRQ_DMA1_CH1            (UM324XF_IRQ_FIRST + 57)  /* 57: DMA1 Channel 1 */
#define UM324XF_IRQ_DMA1_CH2            (UM324XF_IRQ_FIRST + 58)  /* 58: DMA1 Channel 2 */
#define UM324XF_IRQ_DMA1_CH3            (UM324XF_IRQ_FIRST + 59)  /* 59: DMA1 Channel 3 */
#define UM324XF_IRQ_DMA1_CH4            (UM324XF_IRQ_FIRST + 60)  /* 60: DMA1 Channel 4 */
#define UM324XF_IRQ_EMAC                (UM324XF_IRQ_FIRST + 61)  /* 61: Ethernet MAC */
#define UM324XF_IRQ_SPI3                (UM324XF_IRQ_FIRST + 62)  /* 62: SPI3 global */
#define UM324XF_IRQ_TS                  (UM324XF_IRQ_FIRST + 64)  /* 64: Temperature Sensor */
#define UM324XF_IRQ_OPA0                (UM324XF_IRQ_FIRST + 65)  /* 65: OPA0 */
#define UM324XF_IRQ_OPA1                (UM324XF_IRQ_FIRST + 66)  /* 66: OPA1 */
#define UM324XF_IRQ_DAC                 (UM324XF_IRQ_FIRST + 67)  /* 67: DAC global */
#define UM324XF_IRQ_DMA1_CH5            (UM324XF_IRQ_FIRST + 68)  /* 68: DMA1 Channel 5 */
#define UM324XF_IRQ_DMA1_CH6            (UM324XF_IRQ_FIRST + 69)  /* 69: DMA1 Channel 6 */
#define UM324XF_IRQ_DMA1_CH7            (UM324XF_IRQ_FIRST + 70)  /* 70: DMA1 Channel 7 */
#define UM324XF_IRQ_UART5               (UM324XF_IRQ_FIRST + 71)  /* 71: UART5 global */
#define UM324XF_IRQ_I2C2                (UM324XF_IRQ_FIRST + 72)  /* 72: I2C2 global */
#define UM324XF_IRQ_USB                 (UM324XF_IRQ_FIRST + 73)  /* 73: USB Full-Speed Device */
#define UM324XF_IRQ_USART6              (UM324XF_IRQ_FIRST + 76)  /* 76: USART6 global */
#define UM324XF_IRQ_USART7              (UM324XF_IRQ_FIRST + 77)  /* 77: USART7 global */
#define UM324XF_IRQ_DCMI                (UM324XF_IRQ_FIRST + 78)  /* 78: DCMI global */
#define UM324XF_IRQ_AES                 (UM324XF_IRQ_FIRST + 79)  /* 79: AES global */
#define UM324XF_IRQ_SHA                 (UM324XF_IRQ_FIRST + 80)  /* 80: SHA global */
#define UM324XF_IRQ_FPU                 (UM324XF_IRQ_FIRST + 81)  /* 81: FPU global */
#define UM324XF_IRQ_ACMP0               (UM324XF_IRQ_FIRST + 82)  /* 82: ACMP0 */
#define UM324XF_IRQ_ACMP1               (UM324XF_IRQ_FIRST + 83)  /* 83: ACMP1 */
#define UM324XF_IRQ_ACMP2               (UM324XF_IRQ_FIRST + 84)  /* 84: ACMP2 */
#define UM324XF_IRQ_I2S0                (UM324XF_IRQ_FIRST + 85)  /* 85: I2S0 global */
#define UM324XF_IRQ_I2S1                (UM324XF_IRQ_FIRST + 86)  /* 86: I2S1 global */
#define UM324XF_IRQ_QSPI                (UM324XF_IRQ_FIRST + 90)  /* 90: QSPI global */
#define UM324XF_IRQ_IWDT                (UM324XF_IRQ_FIRST + 93)  /* 93: IWDT global */
#define UM324XF_IRQ_LPUART              (UM324XF_IRQ_FIRST + 107) /* 107: LPUART global */
#define UM324XF_IRQ_LPTIM0              (UM324XF_IRQ_FIRST + 109) /* 109: LPTIM0 global */
#define UM324XF_IRQ_LPTIM1              (UM324XF_IRQ_FIRST + 110) /* 110: LPTIM1 global */

#define UM324XF_IRQ_NEXTINTS            (111)
#define NR_IRQS                         (UM324XF_IRQ_FIRST + UM324XF_IRQ_NEXTINTS)

#endif /* __ARCH_ARM_INCLUDE_UM324XF_IRQ_H */
