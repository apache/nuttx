/****************************************************************************
 * arch/arm/include/gd32h7/irq.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_IRQ_H
#define __ARCH_ARM_INCLUDE_GD32H7_IRQ_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* IRQ numbers.  The IRQ number corresponds to the vector number and hence
 * maps directly to bits in the NVIC.
 */

/* Processor exceptions (vectors 0-15) */

#define GD32H7_IRQ_RESERVED            (0)  /* Reset stack pointer value */
                                            /* Vector 1: Reset */
#define GD32H7_IRQ_NMI                 (2)  /* Non-maskable interrupt */
#define GD32H7_IRQ_HARDFAULT           (3)  /* Hard fault */
#define GD32H7_IRQ_MEMFAULT            (4)  /* Memory management (MPU) */
#define GD32H7_IRQ_BUSFAULT            (5)  /* Bus fault */
#define GD32H7_IRQ_USAGEFAULT          (6)  /* Usage fault */
                                            /* Vectors 7-10: Reserved */
#define GD32H7_IRQ_SVCALL              (11) /* SVC call */
#define GD32H7_IRQ_DBGMONITOR          (12) /* Debug monitor */
                                            /* Vector 13: Reserved */
#define GD32H7_IRQ_PENDSV              (14) /* Pendable system service */
#define GD32H7_IRQ_SYSTICK             (15) /* System tick */

/* External interrupts (vectors >= 16).  The offsets are the IRQn_Type
 * values of the GigaDevice firmware libraries (gd32h73x_75x.h and
 * gd32h77x_78x.h), with "_Channel" shortened to "_CH".  The two lines use
 * the same numbers; the GD32H77x/78x adds the vectors at the end of this
 * list.  Four shared vectors have a different name in each line and get a
 * neutral name here:
 *
 *   LVD    VAVD_LVD_VOVD (H73x/75x), VAVD_LVD_VOVD_VUVD (H77x/78x)
 *   FLASH  FMC (H73x/75x), NVMC (H77x/78x)
 *   ADC0_1 ADC0_1 (H73x/75x), ADC0_1_RDCM (H77x/78x)
 *   OTP    EFUSE (H73x/75x), OTP (H77x/78x)
 *
 * A vector of a peripheral that a part does not have is reserved on that
 * part (for example ENET0 and SDIO0 on the GD32H75E).
 */

#define GD32H7_IRQ_EXTINT              (16)

#define GD32H7_IRQ_WWDGT               (GD32H7_IRQ_EXTINT + 0)
#define GD32H7_IRQ_LVD                 (GD32H7_IRQ_EXTINT + 1)
#define GD32H7_IRQ_TAMPER_STAMP_LXTAL  (GD32H7_IRQ_EXTINT + 2)
#define GD32H7_IRQ_RTC_WKUP            (GD32H7_IRQ_EXTINT + 3)
#define GD32H7_IRQ_FLASH               (GD32H7_IRQ_EXTINT + 4)
#define GD32H7_IRQ_RCU                 (GD32H7_IRQ_EXTINT + 5)
#define GD32H7_IRQ_EXTI0               (GD32H7_IRQ_EXTINT + 6)
#define GD32H7_IRQ_EXTI1               (GD32H7_IRQ_EXTINT + 7)
#define GD32H7_IRQ_EXTI2               (GD32H7_IRQ_EXTINT + 8)
#define GD32H7_IRQ_EXTI3               (GD32H7_IRQ_EXTINT + 9)
#define GD32H7_IRQ_EXTI4               (GD32H7_IRQ_EXTINT + 10)
#define GD32H7_IRQ_DMA0_CH0            (GD32H7_IRQ_EXTINT + 11)
#define GD32H7_IRQ_DMA0_CH1            (GD32H7_IRQ_EXTINT + 12)
#define GD32H7_IRQ_DMA0_CH2            (GD32H7_IRQ_EXTINT + 13)
#define GD32H7_IRQ_DMA0_CH3            (GD32H7_IRQ_EXTINT + 14)
#define GD32H7_IRQ_DMA0_CH4            (GD32H7_IRQ_EXTINT + 15)
#define GD32H7_IRQ_DMA0_CH5            (GD32H7_IRQ_EXTINT + 16)
#define GD32H7_IRQ_DMA0_CH6            (GD32H7_IRQ_EXTINT + 17)
#define GD32H7_IRQ_ADC0_1              (GD32H7_IRQ_EXTINT + 18)
#define GD32H7_IRQ_EXTI5_9             (GD32H7_IRQ_EXTINT + 23)
#define GD32H7_IRQ_TIMER0_BRK          (GD32H7_IRQ_EXTINT + 24)
#define GD32H7_IRQ_TIMER0_UP           (GD32H7_IRQ_EXTINT + 25)
#define GD32H7_IRQ_TIMER0_TRG_CMT      (GD32H7_IRQ_EXTINT + 26)
#define GD32H7_IRQ_TIMER0_CH           (GD32H7_IRQ_EXTINT + 27)
#define GD32H7_IRQ_TIMER1              (GD32H7_IRQ_EXTINT + 28)
#define GD32H7_IRQ_TIMER2              (GD32H7_IRQ_EXTINT + 29)
#define GD32H7_IRQ_TIMER3              (GD32H7_IRQ_EXTINT + 30)
#define GD32H7_IRQ_I2C0_EV             (GD32H7_IRQ_EXTINT + 31)
#define GD32H7_IRQ_I2C0_ER             (GD32H7_IRQ_EXTINT + 32)
#define GD32H7_IRQ_I2C1_EV             (GD32H7_IRQ_EXTINT + 33)
#define GD32H7_IRQ_I2C1_ER             (GD32H7_IRQ_EXTINT + 34)
#define GD32H7_IRQ_SPI0                (GD32H7_IRQ_EXTINT + 35)
#define GD32H7_IRQ_SPI1                (GD32H7_IRQ_EXTINT + 36)
#define GD32H7_IRQ_USART0              (GD32H7_IRQ_EXTINT + 37)
#define GD32H7_IRQ_USART1              (GD32H7_IRQ_EXTINT + 38)
#define GD32H7_IRQ_USART2              (GD32H7_IRQ_EXTINT + 39)
#define GD32H7_IRQ_EXTI10_15           (GD32H7_IRQ_EXTINT + 40)
#define GD32H7_IRQ_RTC_ALARM           (GD32H7_IRQ_EXTINT + 41)
#define GD32H7_IRQ_TIMER7_BRK          (GD32H7_IRQ_EXTINT + 43)
#define GD32H7_IRQ_TIMER7_UP           (GD32H7_IRQ_EXTINT + 44)
#define GD32H7_IRQ_TIMER7_TRG_CMT      (GD32H7_IRQ_EXTINT + 45)
#define GD32H7_IRQ_TIMER7_CH           (GD32H7_IRQ_EXTINT + 46)
#define GD32H7_IRQ_DMA0_CH7            (GD32H7_IRQ_EXTINT + 47)
#define GD32H7_IRQ_EXMC                (GD32H7_IRQ_EXTINT + 48)
#define GD32H7_IRQ_SDIO0               (GD32H7_IRQ_EXTINT + 49)
#define GD32H7_IRQ_TIMER4              (GD32H7_IRQ_EXTINT + 50)
#define GD32H7_IRQ_SPI2                (GD32H7_IRQ_EXTINT + 51)
#define GD32H7_IRQ_UART3               (GD32H7_IRQ_EXTINT + 52)
#define GD32H7_IRQ_UART4               (GD32H7_IRQ_EXTINT + 53)
#define GD32H7_IRQ_TIMER5_DAC_UDR      (GD32H7_IRQ_EXTINT + 54)
#define GD32H7_IRQ_TIMER6              (GD32H7_IRQ_EXTINT + 55)
#define GD32H7_IRQ_DMA1_CH0            (GD32H7_IRQ_EXTINT + 56)
#define GD32H7_IRQ_DMA1_CH1            (GD32H7_IRQ_EXTINT + 57)
#define GD32H7_IRQ_DMA1_CH2            (GD32H7_IRQ_EXTINT + 58)
#define GD32H7_IRQ_DMA1_CH3            (GD32H7_IRQ_EXTINT + 59)
#define GD32H7_IRQ_DMA1_CH4            (GD32H7_IRQ_EXTINT + 60)
#define GD32H7_IRQ_ENET0               (GD32H7_IRQ_EXTINT + 61)
#define GD32H7_IRQ_ENET0_WKUP          (GD32H7_IRQ_EXTINT + 62)
#define GD32H7_IRQ_DMA1_CH5            (GD32H7_IRQ_EXTINT + 68)
#define GD32H7_IRQ_DMA1_CH6            (GD32H7_IRQ_EXTINT + 69)
#define GD32H7_IRQ_DMA1_CH7            (GD32H7_IRQ_EXTINT + 70)
#define GD32H7_IRQ_USART5              (GD32H7_IRQ_EXTINT + 71)
#define GD32H7_IRQ_I2C2_EV             (GD32H7_IRQ_EXTINT + 72)
#define GD32H7_IRQ_I2C2_ER             (GD32H7_IRQ_EXTINT + 73)
#define GD32H7_IRQ_USBHS0_EP1_OUT      (GD32H7_IRQ_EXTINT + 74)
#define GD32H7_IRQ_USBHS0_EP1_IN       (GD32H7_IRQ_EXTINT + 75)
#define GD32H7_IRQ_USBHS0_WKUP         (GD32H7_IRQ_EXTINT + 76)
#define GD32H7_IRQ_USBHS0              (GD32H7_IRQ_EXTINT + 77)
#define GD32H7_IRQ_DCI                 (GD32H7_IRQ_EXTINT + 78)
#define GD32H7_IRQ_CAU                 (GD32H7_IRQ_EXTINT + 79)
#define GD32H7_IRQ_HAU_TRNG            (GD32H7_IRQ_EXTINT + 80)
#define GD32H7_IRQ_FPU                 (GD32H7_IRQ_EXTINT + 81)
#define GD32H7_IRQ_UART6               (GD32H7_IRQ_EXTINT + 82)
#define GD32H7_IRQ_UART7               (GD32H7_IRQ_EXTINT + 83)
#define GD32H7_IRQ_SPI3                (GD32H7_IRQ_EXTINT + 84)
#define GD32H7_IRQ_SPI4                (GD32H7_IRQ_EXTINT + 85)
#define GD32H7_IRQ_SPI5                (GD32H7_IRQ_EXTINT + 86)
#define GD32H7_IRQ_SAI0                (GD32H7_IRQ_EXTINT + 87)
#define GD32H7_IRQ_TLI                 (GD32H7_IRQ_EXTINT + 88)
#define GD32H7_IRQ_TLI_ER              (GD32H7_IRQ_EXTINT + 89)
#define GD32H7_IRQ_IPA                 (GD32H7_IRQ_EXTINT + 90)
#define GD32H7_IRQ_SAI1                (GD32H7_IRQ_EXTINT + 91)
#define GD32H7_IRQ_OSPI0               (GD32H7_IRQ_EXTINT + 92)
#define GD32H7_IRQ_I2C3_EV             (GD32H7_IRQ_EXTINT + 95)
#define GD32H7_IRQ_I2C3_ER             (GD32H7_IRQ_EXTINT + 96)
#define GD32H7_IRQ_RSPDIF              (GD32H7_IRQ_EXTINT + 97)
#define GD32H7_IRQ_DMAMUX_OVR          (GD32H7_IRQ_EXTINT + 102)
#define GD32H7_IRQ_HPDF_INT0           (GD32H7_IRQ_EXTINT + 110)
#define GD32H7_IRQ_HPDF_INT1           (GD32H7_IRQ_EXTINT + 111)
#define GD32H7_IRQ_HPDF_INT2           (GD32H7_IRQ_EXTINT + 112)
#define GD32H7_IRQ_HPDF_INT3           (GD32H7_IRQ_EXTINT + 113)
#define GD32H7_IRQ_SAI2                (GD32H7_IRQ_EXTINT + 114)
#define GD32H7_IRQ_TIMER14             (GD32H7_IRQ_EXTINT + 116)
#define GD32H7_IRQ_TIMER15             (GD32H7_IRQ_EXTINT + 117)
#define GD32H7_IRQ_TIMER16             (GD32H7_IRQ_EXTINT + 118)
#define GD32H7_IRQ_MDIO                (GD32H7_IRQ_EXTINT + 120)
#define GD32H7_IRQ_MDMA                (GD32H7_IRQ_EXTINT + 122)
#define GD32H7_IRQ_SDIO1               (GD32H7_IRQ_EXTINT + 124)
#define GD32H7_IRQ_HWSEM               (GD32H7_IRQ_EXTINT + 125)
#define GD32H7_IRQ_ADC2                (GD32H7_IRQ_EXTINT + 127)
#define GD32H7_IRQ_CMP0_1              (GD32H7_IRQ_EXTINT + 137)
#define GD32H7_IRQ_CTC                 (GD32H7_IRQ_EXTINT + 144)
#define GD32H7_IRQ_RAMECCMU            (GD32H7_IRQ_EXTINT + 145)
#define GD32H7_IRQ_OSPI1               (GD32H7_IRQ_EXTINT + 150)
#define GD32H7_IRQ_RTDEC0              (GD32H7_IRQ_EXTINT + 151)
#define GD32H7_IRQ_RTDEC1              (GD32H7_IRQ_EXTINT + 152)
#define GD32H7_IRQ_FAC                 (GD32H7_IRQ_EXTINT + 153)
#define GD32H7_IRQ_TMU                 (GD32H7_IRQ_EXTINT + 154)
#define GD32H7_IRQ_TIMER22             (GD32H7_IRQ_EXTINT + 161)
#define GD32H7_IRQ_TIMER23             (GD32H7_IRQ_EXTINT + 162)
#define GD32H7_IRQ_TIMER30             (GD32H7_IRQ_EXTINT + 163)
#define GD32H7_IRQ_TIMER31             (GD32H7_IRQ_EXTINT + 164)
#define GD32H7_IRQ_TIMER40             (GD32H7_IRQ_EXTINT + 165)
#define GD32H7_IRQ_TIMER41             (GD32H7_IRQ_EXTINT + 166)
#define GD32H7_IRQ_TIMER42             (GD32H7_IRQ_EXTINT + 167)
#define GD32H7_IRQ_TIMER43             (GD32H7_IRQ_EXTINT + 168)
#define GD32H7_IRQ_TIMER44             (GD32H7_IRQ_EXTINT + 169)
#define GD32H7_IRQ_TIMER50             (GD32H7_IRQ_EXTINT + 170)
#define GD32H7_IRQ_TIMER51             (GD32H7_IRQ_EXTINT + 171)
#define GD32H7_IRQ_USBHS1_EP1_OUT      (GD32H7_IRQ_EXTINT + 172)
#define GD32H7_IRQ_USBHS1_EP1_IN       (GD32H7_IRQ_EXTINT + 173)
#define GD32H7_IRQ_USBHS1_WKUP         (GD32H7_IRQ_EXTINT + 174)
#define GD32H7_IRQ_USBHS1              (GD32H7_IRQ_EXTINT + 175)
#define GD32H7_IRQ_ENET1               (GD32H7_IRQ_EXTINT + 176)
#define GD32H7_IRQ_ENET1_WKUP          (GD32H7_IRQ_EXTINT + 177)
#define GD32H7_IRQ_CAN0_WKUP           (GD32H7_IRQ_EXTINT + 179)
#define GD32H7_IRQ_CAN0_MESSAGE        (GD32H7_IRQ_EXTINT + 180)
#define GD32H7_IRQ_CAN0_BUSOFF         (GD32H7_IRQ_EXTINT + 181)
#define GD32H7_IRQ_CAN0_ERROR          (GD32H7_IRQ_EXTINT + 182)
#define GD32H7_IRQ_CAN0_FASTERROR      (GD32H7_IRQ_EXTINT + 183)
#define GD32H7_IRQ_CAN0_TEC            (GD32H7_IRQ_EXTINT + 184)
#define GD32H7_IRQ_CAN0_REC            (GD32H7_IRQ_EXTINT + 185)
#define GD32H7_IRQ_CAN1_WKUP           (GD32H7_IRQ_EXTINT + 186)
#define GD32H7_IRQ_CAN1_MESSAGE        (GD32H7_IRQ_EXTINT + 187)
#define GD32H7_IRQ_CAN1_BUSOFF         (GD32H7_IRQ_EXTINT + 188)
#define GD32H7_IRQ_CAN1_ERROR          (GD32H7_IRQ_EXTINT + 189)
#define GD32H7_IRQ_CAN1_FASTERROR      (GD32H7_IRQ_EXTINT + 190)
#define GD32H7_IRQ_CAN1_TEC            (GD32H7_IRQ_EXTINT + 191)
#define GD32H7_IRQ_CAN1_REC            (GD32H7_IRQ_EXTINT + 192)
#define GD32H7_IRQ_CAN2_WKUP           (GD32H7_IRQ_EXTINT + 193)
#define GD32H7_IRQ_CAN2_MESSAGE        (GD32H7_IRQ_EXTINT + 194)
#define GD32H7_IRQ_CAN2_BUSOFF         (GD32H7_IRQ_EXTINT + 195)
#define GD32H7_IRQ_CAN2_ERROR          (GD32H7_IRQ_EXTINT + 196)
#define GD32H7_IRQ_CAN2_FASTERROR      (GD32H7_IRQ_EXTINT + 197)
#define GD32H7_IRQ_CAN2_TEC            (GD32H7_IRQ_EXTINT + 198)
#define GD32H7_IRQ_CAN2_REC            (GD32H7_IRQ_EXTINT + 199)
#define GD32H7_IRQ_OTP                 (GD32H7_IRQ_EXTINT + 200)
#define GD32H7_IRQ_I2C0_WKUP           (GD32H7_IRQ_EXTINT + 201)
#define GD32H7_IRQ_I2C1_WKUP           (GD32H7_IRQ_EXTINT + 202)
#define GD32H7_IRQ_I2C2_WKUP           (GD32H7_IRQ_EXTINT + 203)
#define GD32H7_IRQ_I2C3_WKUP           (GD32H7_IRQ_EXTINT + 204)
#define GD32H7_IRQ_LPDTS               (GD32H7_IRQ_EXTINT + 205)
#define GD32H7_IRQ_LPDTS_WKUP          (GD32H7_IRQ_EXTINT + 206)
#define GD32H7_IRQ_TIMER0_DEC          (GD32H7_IRQ_EXTINT + 207)
#define GD32H7_IRQ_TIMER7_DEC          (GD32H7_IRQ_EXTINT + 208)
#define GD32H7_IRQ_TIMER1_DEC          (GD32H7_IRQ_EXTINT + 209)
#define GD32H7_IRQ_TIMER2_DEC          (GD32H7_IRQ_EXTINT + 210)
#define GD32H7_IRQ_TIMER3_DEC          (GD32H7_IRQ_EXTINT + 211)
#define GD32H7_IRQ_TIMER4_DEC          (GD32H7_IRQ_EXTINT + 212)
#define GD32H7_IRQ_TIMER22_DEC         (GD32H7_IRQ_EXTINT + 213)
#define GD32H7_IRQ_TIMER23_DEC         (GD32H7_IRQ_EXTINT + 214)
#define GD32H7_IRQ_TIMER30_DEC         (GD32H7_IRQ_EXTINT + 215)
#define GD32H7_IRQ_TIMER31_DEC         (GD32H7_IRQ_EXTINT + 216)

/* GD32H77x/78x only */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#define GD32H7_IRQ_HPDF_INT4           (GD32H7_IRQ_EXTINT + 109)
#define GD32H7_IRQ_SAI3                (GD32H7_IRQ_EXTINT + 146)
#define GD32H7_IRQ_FFT                 (GD32H7_IRQ_EXTINT + 155)
#define GD32H7_IRQ_ESC_SYNC0           (GD32H7_IRQ_EXTINT + 156)
#define GD32H7_IRQ_ESC_SYNC1           (GD32H7_IRQ_EXTINT + 157)
#define GD32H7_IRQ_ESC                 (GD32H7_IRQ_EXTINT + 158)
#define GD32H7_IRQ_CPU_DCACHE_ERR      (GD32H7_IRQ_EXTINT + 217)
#define GD32H7_IRQ_CPU_ICACHE_ERR      (GD32H7_IRQ_EXTINT + 218)
#define GD32H7_IRQ_VOVD_VUVD_FILTER    (GD32H7_IRQ_EXTINT + 219)
#define GD32H7_IRQ_TIMER0_CH_BRK       (GD32H7_IRQ_EXTINT + 221)
#define GD32H7_IRQ_TIMER7_CH_BRK       (GD32H7_IRQ_EXTINT + 222)
#define GD32H7_IRQ_DSI                 (GD32H7_IRQ_EXTINT + 223)
#define GD32H7_IRQ_PKCAU               (GD32H7_IRQ_EXTINT + 224)
#define GD32H7_IRQ_ESC_BRIDGE          (GD32H7_IRQ_EXTINT + 225)
#define GD32H7_IRQ_EDIM                (GD32H7_IRQ_EXTINT + 226)
#endif

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define GD32H7_IRQ_NEXTINT           227
#else
#  define GD32H7_IRQ_NEXTINT           217
#endif

#define NR_IRQS             (GD32H7_IRQ_EXTINT + GD32H7_IRQ_NEXTINT)

#endif /* __ARCH_ARM_INCLUDE_GD32H7_IRQ_H */
