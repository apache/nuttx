/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_dma.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_DMA_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_DMA_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* DMA0 and DMA1 have 8 channels each, with a 4-word FIFO per channel.  The
 * DMA request multiplexer (DMAMUX) routes a peripheral request to each
 * channel: DMAMUX channels 0..7 feed DMA0 channels 0..7 and DMAMUX
 * channels 8..15 feed DMA1 channels 0..7.  DMA0 and DMA1 reach the AXI
 * SRAM, SRAM0/1, the backup SRAM, the external memories and the AHB/APB
 * peripherals, but not the ITCM and the DTCM.
 */

#define GD32H7_DMA_NCHANNELS          8   /* Channels per controller */
#define GD32H7_DMAMUX_NCHANNELS       16  /* Request multiplexer channels */

/* Register offsets *********************************************************/

#define GD32H7_DMA_INTF0_OFFSET       0x0000  /* Interrupt flag 0 (ch 0..3) */
#define GD32H7_DMA_INTF1_OFFSET       0x0004  /* Interrupt flag 1 (ch 4..7) */
#define GD32H7_DMA_INTC0_OFFSET       0x0008  /* Flag clear 0 (ch 0..3) */
#define GD32H7_DMA_INTC1_OFFSET       0x000c  /* Flag clear 1 (ch 4..7) */

/* Channel n (n = 0..7) registers */

#define GD32H7_DMA_CH_OFFSET(n)       (0x0010 + 0x18 * (n))
#define GD32H7_DMA_CHCTL_OFFSET       0x0000  /* Control */
#define GD32H7_DMA_CHCNT_OFFSET       0x0004  /* Counter */
#define GD32H7_DMA_CHPADDR_OFFSET     0x0008  /* Peripheral address */
#define GD32H7_DMA_CHM0ADDR_OFFSET    0x000c  /* Memory 0 address */
#define GD32H7_DMA_CHM1ADDR_OFFSET    0x0010  /* Memory 1 address */
#define GD32H7_DMA_CHFCTL_OFFSET      0x0014  /* FIFO control */

/* DMAMUX */

#define GD32H7_DMAMUX_RM_CHCFG_OFFSET(n) (0x0000 + ((n) << 2))
#define GD32H7_DMAMUX_RM_INTF_OFFSET  0x0080  /* Request mux. flags */
#define GD32H7_DMAMUX_RM_INTC_OFFSET  0x0084  /* Request mux. flag clear */
#define GD32H7_DMAMUX_RG_CHCFG_OFFSET(n) (0x0100 + ((n) << 2))
#define GD32H7_DMAMUX_RG_INTF_OFFSET  0x0140  /* Request generator flags */
#define GD32H7_DMAMUX_RG_INTC_OFFSET  0x0144  /* Request gen. flag clear */

/* Register addresses *******************************************************/

#define GD32H7_DMA_INTF0(b)           ((b) + GD32H7_DMA_INTF0_OFFSET)
#define GD32H7_DMA_INTF1(b)           ((b) + GD32H7_DMA_INTF1_OFFSET)
#define GD32H7_DMA_INTC0(b)           ((b) + GD32H7_DMA_INTC0_OFFSET)
#define GD32H7_DMA_INTC1(b)           ((b) + GD32H7_DMA_INTC1_OFFSET)

#define GD32H7_DMAMUX_RM_CHCFG(n) \
  (GD32H7_DMAMUX_BASE + GD32H7_DMAMUX_RM_CHCFG_OFFSET(n))
#define GD32H7_DMAMUX_RM_INTF \
  (GD32H7_DMAMUX_BASE + GD32H7_DMAMUX_RM_INTF_OFFSET)
#define GD32H7_DMAMUX_RM_INTC \
  (GD32H7_DMAMUX_BASE + GD32H7_DMAMUX_RM_INTC_OFFSET)

/* Register bit definitions *************************************************/

/* Interrupt flag and flag clear registers: six bits per channel.  Channels
 * 0..3 are in INTF0/INTC0 and channels 4..7 in INTF1/INTC1, at bit 0, 6,
 * 16 and 22.
 */

#define DMA_INT_SHIFT(n)              ((((n) & 3) * 6) + (((n) & 2) << 1))
#define DMA_INT_FEEIF                 (1 << 0)  /* FIFO error/exception */
#define DMA_INT_SDEIF                 (1 << 2)  /* Single data mode exc. */
#define DMA_INT_TAEIF                 (1 << 3)  /* Transfer access error */
#define DMA_INT_HTFIF                 (1 << 4)  /* Half transfer finish */
#define DMA_INT_FTFIF                 (1 << 5)  /* Full transfer finish */
#define DMA_INT_MASK                  0x3d

/* Channel control register (CHCTL) */

#define DMA_CHCTL_CHEN                (1 << 0)  /* Channel enable */
#define DMA_CHCTL_SDEIE               (1 << 1)  /* Single data exc. int. */
#define DMA_CHCTL_TAEIE               (1 << 2)  /* Access error int. */
#define DMA_CHCTL_HTFIE               (1 << 3)  /* Half transfer int. */
#define DMA_CHCTL_FTFIE               (1 << 4)  /* Full transfer int. */
#define DMA_CHCTL_TM_SHIFT            (6)       /* Transfer mode */
#define DMA_CHCTL_TM_MASK             (3 << DMA_CHCTL_TM_SHIFT)
#  define DMA_CHCTL_TM_P2M            (0 << DMA_CHCTL_TM_SHIFT)
#  define DMA_CHCTL_TM_M2P            (1 << DMA_CHCTL_TM_SHIFT)
#  define DMA_CHCTL_TM_M2M            (2 << DMA_CHCTL_TM_SHIFT)
#define DMA_CHCTL_CMEN                (1 << 8)  /* Circular mode */
#define DMA_CHCTL_PNAGA               (1 << 9)  /* Peripheral addr. incr. */
#define DMA_CHCTL_MNAGA               (1 << 10) /* Memory address incr. */
#define DMA_CHCTL_PWIDTH_SHIFT        (11)      /* Peripheral width */
#define DMA_CHCTL_PWIDTH_MASK         (3 << DMA_CHCTL_PWIDTH_SHIFT)
#  define DMA_CHCTL_PWIDTH_8BIT       (0 << DMA_CHCTL_PWIDTH_SHIFT)
#  define DMA_CHCTL_PWIDTH_16BIT      (1 << DMA_CHCTL_PWIDTH_SHIFT)
#  define DMA_CHCTL_PWIDTH_32BIT      (2 << DMA_CHCTL_PWIDTH_SHIFT)
#define DMA_CHCTL_MWIDTH_SHIFT        (13)      /* Memory width */
#define DMA_CHCTL_MWIDTH_MASK         (3 << DMA_CHCTL_MWIDTH_SHIFT)
#  define DMA_CHCTL_MWIDTH_8BIT       (0 << DMA_CHCTL_MWIDTH_SHIFT)
#  define DMA_CHCTL_MWIDTH_16BIT      (1 << DMA_CHCTL_MWIDTH_SHIFT)
#  define DMA_CHCTL_MWIDTH_32BIT      (2 << DMA_CHCTL_MWIDTH_SHIFT)
#define DMA_CHCTL_PAIF                (1 << 15) /* Periph. incr. fixed 4 */
#define DMA_CHCTL_PRIO_SHIFT          (16)      /* Priority level */
#define DMA_CHCTL_PRIO_MASK           (3 << DMA_CHCTL_PRIO_SHIFT)
#  define DMA_CHCTL_PRIO_LOW          (0 << DMA_CHCTL_PRIO_SHIFT)
#  define DMA_CHCTL_PRIO_MEDIUM       (1 << DMA_CHCTL_PRIO_SHIFT)
#  define DMA_CHCTL_PRIO_HIGH         (2 << DMA_CHCTL_PRIO_SHIFT)
#  define DMA_CHCTL_PRIO_ULTRA        (3 << DMA_CHCTL_PRIO_SHIFT)
#define DMA_CHCTL_SBMEN               (1 << 18) /* Switch-buffer mode */
#define DMA_CHCTL_MBS                 (1 << 19) /* Memory buffer select */
#define DMA_CHCTL_PBURST_SHIFT        (21)      /* Peripheral burst */
#define DMA_CHCTL_PBURST_MASK         (3 << DMA_CHCTL_PBURST_SHIFT)
#  define DMA_CHCTL_PBURST_SINGLE     (0 << DMA_CHCTL_PBURST_SHIFT)
#  define DMA_CHCTL_PBURST_INCR4      (1 << DMA_CHCTL_PBURST_SHIFT)
#  define DMA_CHCTL_PBURST_INCR8      (2 << DMA_CHCTL_PBURST_SHIFT)
#  define DMA_CHCTL_PBURST_INCR16     (3 << DMA_CHCTL_PBURST_SHIFT)
#define DMA_CHCTL_MBURST_SHIFT        (23)      /* Memory burst */
#define DMA_CHCTL_MBURST_MASK         (3 << DMA_CHCTL_MBURST_SHIFT)
#  define DMA_CHCTL_MBURST_SINGLE     (0 << DMA_CHCTL_MBURST_SHIFT)
#  define DMA_CHCTL_MBURST_INCR4      (1 << DMA_CHCTL_MBURST_SHIFT)
#  define DMA_CHCTL_MBURST_INCR8      (2 << DMA_CHCTL_MBURST_SHIFT)
#  define DMA_CHCTL_MBURST_INCR16     (3 << DMA_CHCTL_MBURST_SHIFT)

#define DMA_CHCTL_INT_MASK            (DMA_CHCTL_SDEIE | DMA_CHCTL_TAEIE | \
                                       DMA_CHCTL_HTFIE | DMA_CHCTL_FTFIE)

/* Channel counter register (CHCNT) */

#define DMA_CHCNT_MASK                0xffff

/* Channel FIFO control register (CHFCTL) */

#define DMA_CHFCTL_FCCV_SHIFT         (0)       /* FIFO critical value */
#define DMA_CHFCTL_FCCV_MASK          (3 << DMA_CHFCTL_FCCV_SHIFT)
#  define DMA_CHFCTL_FCCV_1WORD       (0 << DMA_CHFCTL_FCCV_SHIFT)
#  define DMA_CHFCTL_FCCV_2WORD       (1 << DMA_CHFCTL_FCCV_SHIFT)
#  define DMA_CHFCTL_FCCV_3WORD       (2 << DMA_CHFCTL_FCCV_SHIFT)
#  define DMA_CHFCTL_FCCV_4WORD       (3 << DMA_CHFCTL_FCCV_SHIFT)
#define DMA_CHFCTL_MDMEN              (1 << 2)  /* Multi-data (FIFO) mode */
#define DMA_CHFCTL_FCNT_SHIFT         (3)       /* FIFO counter */
#define DMA_CHFCTL_FCNT_MASK          (7 << DMA_CHFCTL_FCNT_SHIFT)
#define DMA_CHFCTL_FEEIE              (1 << 7)  /* FIFO exception int. */

/* DMAMUX request multiplexer channel configuration (RM_CHxCFG) */

#define DMAMUX_RM_CHCFG_MUXID_SHIFT   (0)       /* Request input */
#define DMAMUX_RM_CHCFG_MUXID_MASK    (0xff << DMAMUX_RM_CHCFG_MUXID_SHIFT)
#define DMAMUX_RM_CHCFG_SOIE          (1 << 8)  /* Sync overrun int. */
#define DMAMUX_RM_CHCFG_EVGEN         (1 << 9)  /* Event generation */
#define DMAMUX_RM_CHCFG_SYNCEN        (1 << 16) /* Synchronization */
#define DMAMUX_RM_CHCFG_SYNCP_SHIFT   (17)      /* Sync polarity */
#define DMAMUX_RM_CHCFG_SYNCP_MASK    (3 << DMAMUX_RM_CHCFG_SYNCP_SHIFT)
#define DMAMUX_RM_CHCFG_NBR_SHIFT     (19)      /* Requests to forward */
#define DMAMUX_RM_CHCFG_NBR_MASK      (0x1f << DMAMUX_RM_CHCFG_NBR_SHIFT)
#define DMAMUX_RM_CHCFG_SYNCID_SHIFT  (24)      /* Sync input */
#define DMAMUX_RM_CHCFG_SYNCID_MASK   (0x1f << DMAMUX_RM_CHCFG_SYNCID_SHIFT)

/* DMAMUX request inputs (MUXID) ********************************************/

#define DMAMUX_REQ_M2M           0
#define DMAMUX_REQ_GENERATOR0    1
#define DMAMUX_REQ_GENERATOR1    2
#define DMAMUX_REQ_GENERATOR2    3
#define DMAMUX_REQ_GENERATOR3    4
#define DMAMUX_REQ_GENERATOR4    5
#define DMAMUX_REQ_GENERATOR5    6
#define DMAMUX_REQ_GENERATOR6    7
#define DMAMUX_REQ_GENERATOR7    8
#define DMAMUX_REQ_ADC0          9
#define DMAMUX_REQ_ADC1          10
#define DMAMUX_REQ_TIMER0_CH0    11
#define DMAMUX_REQ_TIMER0_CH1    12
#define DMAMUX_REQ_TIMER0_CH2    13
#define DMAMUX_REQ_TIMER0_CH3    14
#define DMAMUX_REQ_TIMER0_MCH0   15
#define DMAMUX_REQ_TIMER0_MCH1   16
#define DMAMUX_REQ_TIMER0_MCH2   17
#define DMAMUX_REQ_TIMER0_MCH3   18
#define DMAMUX_REQ_TIMER0_UP     19
#define DMAMUX_REQ_TIMER0_TRG    20
#define DMAMUX_REQ_TIMER0_CMT    21
#define DMAMUX_REQ_TIMER1_CH0    22
#define DMAMUX_REQ_TIMER1_CH1    23
#define DMAMUX_REQ_TIMER1_CH2    24
#define DMAMUX_REQ_TIMER1_CH3    25
#define DMAMUX_REQ_TIMER1_UP     26
#define DMAMUX_REQ_TIMER1_TRG    27
#define DMAMUX_REQ_TIMER2_CH0    29
#define DMAMUX_REQ_TIMER2_CH1    30
#define DMAMUX_REQ_TIMER2_CH2    31
#define DMAMUX_REQ_TIMER2_CH3    32
#define DMAMUX_REQ_TIMER2_UP     33
#define DMAMUX_REQ_TIMER2_TRG    35
#define DMAMUX_REQ_TIMER3_CH0    36
#define DMAMUX_REQ_TIMER3_CH1    37
#define DMAMUX_REQ_TIMER3_CH2    38
#define DMAMUX_REQ_TIMER3_CH3    39
#define DMAMUX_REQ_TIMER3_TRG    41
#define DMAMUX_REQ_TIMER3_UP     42
#define DMAMUX_REQ_I2C0_RX       43
#define DMAMUX_REQ_I2C0_TX       44
#define DMAMUX_REQ_I2C1_RX       45
#define DMAMUX_REQ_I2C1_TX       46
#define DMAMUX_REQ_SPI0_RX       47
#define DMAMUX_REQ_SPI0_TX       48
#define DMAMUX_REQ_SPI1_RX       49
#define DMAMUX_REQ_SPI1_TX       50
#define DMAMUX_REQ_USART0_RX     51
#define DMAMUX_REQ_USART0_TX     52
#define DMAMUX_REQ_USART1_RX     53
#define DMAMUX_REQ_USART1_TX     54
#define DMAMUX_REQ_USART2_RX     55
#define DMAMUX_REQ_USART2_TX     56
#define DMAMUX_REQ_TIMER7_CH0    57
#define DMAMUX_REQ_TIMER7_CH1    58
#define DMAMUX_REQ_TIMER7_CH2    59
#define DMAMUX_REQ_TIMER7_CH3    60
#define DMAMUX_REQ_TIMER7_MCH0   61
#define DMAMUX_REQ_TIMER7_MCH1   62
#define DMAMUX_REQ_TIMER7_MCH2   63
#define DMAMUX_REQ_TIMER7_MCH3   64
#define DMAMUX_REQ_TIMER7_UP     65
#define DMAMUX_REQ_TIMER7_TRG    66
#define DMAMUX_REQ_TIMER7_CMT    67
#define DMAMUX_REQ_TIMER4_CH0    68
#define DMAMUX_REQ_TIMER4_CH1    69
#define DMAMUX_REQ_TIMER4_CH2    70
#define DMAMUX_REQ_TIMER4_CH3    71
#define DMAMUX_REQ_TIMER4_UP     72
#define DMAMUX_REQ_TIMER4_TRG    74
#define DMAMUX_REQ_SPI2_RX       75
#define DMAMUX_REQ_SPI2_TX       76
#define DMAMUX_REQ_UART3_RX      77
#define DMAMUX_REQ_UART3_TX      78
#define DMAMUX_REQ_UART4_RX      79
#define DMAMUX_REQ_UART4_TX      80
#define DMAMUX_REQ_DAC_CH0       81
#define DMAMUX_REQ_DAC_CH1       82
#define DMAMUX_REQ_TIMER5_UP     83
#define DMAMUX_REQ_TIMER6_UP     84
#define DMAMUX_REQ_USART5_RX     85
#define DMAMUX_REQ_USART5_TX     86
#define DMAMUX_REQ_I2C2_RX       87
#define DMAMUX_REQ_I2C2_TX       88
#define DMAMUX_REQ_DCI           89
#define DMAMUX_REQ_CAU_IN        90
#define DMAMUX_REQ_CAU_OUT       91
#define DMAMUX_REQ_HAU_IN        92
#define DMAMUX_REQ_UART6_RX      93
#define DMAMUX_REQ_UART6_TX      94
#define DMAMUX_REQ_UART7_RX      95
#define DMAMUX_REQ_UART7_TX      96
#define DMAMUX_REQ_SPI3_RX       97
#define DMAMUX_REQ_SPI3_TX       98
#define DMAMUX_REQ_SPI4_RX       99
#define DMAMUX_REQ_SPI4_TX       100
#define DMAMUX_REQ_SAI0_B0       101
#define DMAMUX_REQ_SAI0_B1       102
#define DMAMUX_REQ_RSPDIF_DATA   103
#define DMAMUX_REQ_RSPDIF_CS     104
#define DMAMUX_REQ_HPDF_FLT0     105
#define DMAMUX_REQ_HPDF_FLT1     106
#define DMAMUX_REQ_HPDF_FLT2     107
#define DMAMUX_REQ_HPDF_FLT3     108
#define DMAMUX_REQ_TIMER14_CH0   109
#define DMAMUX_REQ_TIMER14_CH1   110
#define DMAMUX_REQ_TIMER14_MCH0  111
#define DMAMUX_REQ_TIMER14_UP    112
#define DMAMUX_REQ_TIMER14_TRG   113
#define DMAMUX_REQ_TIMER14_CMT   114
#define DMAMUX_REQ_TIMER15_CH0   115
#define DMAMUX_REQ_TIMER15_MCH0  116
#define DMAMUX_REQ_TIMER15_UP    118
#define DMAMUX_REQ_TIMER16_CH0   119
#define DMAMUX_REQ_TIMER16_MCH0  120
#define DMAMUX_REQ_TIMER16_UP    122
#define DMAMUX_REQ_ADC2          123
#define DMAMUX_REQ_FAC_READ      124
#define DMAMUX_REQ_FAC_WRITE     125
#define DMAMUX_REQ_TMU_INPUT     126
#define DMAMUX_REQ_TMU_OUTPUT    127
#define DMAMUX_REQ_TIMER22_CH0   128
#define DMAMUX_REQ_TIMER22_CH1   129
#define DMAMUX_REQ_TIMER22_CH2   130
#define DMAMUX_REQ_TIMER22_CH3   131
#define DMAMUX_REQ_TIMER22_UP    132
#define DMAMUX_REQ_TIMER22_TRG   134
#define DMAMUX_REQ_TIMER23_CH0   135
#define DMAMUX_REQ_TIMER23_CH1   136
#define DMAMUX_REQ_TIMER23_CH2   137
#define DMAMUX_REQ_TIMER23_CH3   138
#define DMAMUX_REQ_TIMER23_UP    139
#define DMAMUX_REQ_TIMER23_TRG   141
#define DMAMUX_REQ_TIMER30_CH0   142
#define DMAMUX_REQ_TIMER30_CH1   143
#define DMAMUX_REQ_TIMER30_CH2   144
#define DMAMUX_REQ_TIMER30_CH3   145
#define DMAMUX_REQ_TIMER30_UP    146
#define DMAMUX_REQ_TIMER30_TRG   148
#define DMAMUX_REQ_TIMER31_CH0   149
#define DMAMUX_REQ_TIMER31_CH1   150
#define DMAMUX_REQ_TIMER31_CH2   151
#define DMAMUX_REQ_TIMER31_CH3   152
#define DMAMUX_REQ_TIMER31_UP    154
#define DMAMUX_REQ_TIMER31_TRG   155
#define DMAMUX_REQ_TIMER40_CH0   156
#define DMAMUX_REQ_TIMER40_MCH0  157
#define DMAMUX_REQ_TIMER40_CMT   158
#define DMAMUX_REQ_TIMER40_UP    159
#define DMAMUX_REQ_TIMER41_CH0   160
#define DMAMUX_REQ_TIMER41_MCH0  161
#define DMAMUX_REQ_TIMER41_CMT   162
#define DMAMUX_REQ_TIMER41_UP    163
#define DMAMUX_REQ_TIMER42_CH0   164
#define DMAMUX_REQ_TIMER42_MCH0  165
#define DMAMUX_REQ_TIMER42_CMT   166
#define DMAMUX_REQ_TIMER42_UP    167
#define DMAMUX_REQ_TIMER43_CH0   168
#define DMAMUX_REQ_TIMER43_MCH0  169
#define DMAMUX_REQ_TIMER43_CMT   170
#define DMAMUX_REQ_TIMER43_UP    171
#define DMAMUX_REQ_TIMER44_CH0   172
#define DMAMUX_REQ_TIMER44_MCH0  173
#define DMAMUX_REQ_TIMER44_CMT   174
#define DMAMUX_REQ_TIMER44_UP    175
#define DMAMUX_REQ_TIMER50_UP    176
#define DMAMUX_REQ_TIMER51_UP    177
#define DMAMUX_REQ_SAI1_B0       178
#define DMAMUX_REQ_SAI1_B1       179
#define DMAMUX_REQ_SAI2_B0       180
#define DMAMUX_REQ_SAI2_B1       181
#define DMAMUX_REQ_SPI5_RX       182
#define DMAMUX_REQ_SPI5_TX       183
#define DMAMUX_REQ_I2C3_RX       184
#define DMAMUX_REQ_I2C3_TX       185
#define DMAMUX_REQ_CAN0          186
#define DMAMUX_REQ_CAN1          187
#define DMAMUX_REQ_CAN2          188
#define DMAMUX_REQ_TIMER40_CH1   189
#define DMAMUX_REQ_TIMER40_TRG   190
#define DMAMUX_REQ_TIMER41_CH1   191
#define DMAMUX_REQ_TIMER41_TRG   192
#define DMAMUX_REQ_TIMER42_CH1   193
#define DMAMUX_REQ_TIMER42_TRG   194
#define DMAMUX_REQ_TIMER43_CH1   195
#define DMAMUX_REQ_TIMER43_TRG   196
#define DMAMUX_REQ_TIMER44_CH1   197
#define DMAMUX_REQ_TIMER44_TRG   198

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define DMAMUX_REQ_SAI3_B0     209
#  define DMAMUX_REQ_SAI3_B1     210
#endif

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_DMA_H */
