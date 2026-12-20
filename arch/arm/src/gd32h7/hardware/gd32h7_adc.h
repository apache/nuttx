/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_adc.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_ADC_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_ADC_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The GD32H7 has three ADCs.  ADC0 and ADC1 are 14-bit converters that
 * share one clock configuration (ADC_SYNCCTL of ADC0) and one interrupt;
 * ADC2 is a 12-bit converter with its own ADC_SYNCCTL and interrupt.
 *
 * The routine sequence holds up to 16 conversions.  Each entry carries the
 * channel number and its own sample time; the entries are spread over
 * RSQ8 (rank 0) .. RSQ0 (rank 15), two per register from rank 1 on.
 */

#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define GD32H7_ADC_NCHANNELS        22  /* Channels 0..21 */
#else
#  define GD32H7_ADC_NCHANNELS        21  /* Channels 0..20 */
#endif
#define GD32H7_ADC_MAX_SAMPLES        16  /* Length of the routine sequence */

/* Internal channels.  The switches of VBAT / 4, VREFINT (GD32H73x/75x
 * only) and the temperature sensors are in ADC_CTL1 of ADC2, also for the
 * channels of ADC1.  VREFINT is always connected on the GD32H77x/78x, and
 * the DAC channels follow the output mode of the DAC.
 */

#define ADC0_CHANNEL_DAC0_OUT0        20  /* DAC0 OUT0 */
#ifdef CONFIG_GD32H7_GD32H77X_78X
#  define ADC0_CHANNEL_VREFINT        21  /* Internal reference */
#endif
#define ADC1_CHANNEL_VBAT             16  /* VBAT / 4, VBATEN */
#define ADC1_CHANNEL_VREFINT          17  /* Internal reference */
#define ADC1_CHANNEL_DAC0_OUT1        20  /* DAC0 OUT1 */
#define ADC2_CHANNEL_VBAT             17  /* VBAT / 4, VBATEN */
#define ADC2_CHANNEL_TEMP             18  /* Temperature sensor, TSVEN1 */
#ifdef CONFIG_GD32H7_GD32H73X_75X
#  define ADC2_CHANNEL_VREFINT        19  /* Internal reference */
#endif
#define ADC2_CHANNEL_HPTEMP           20  /* Precise sensor, TSVEN2 */

/* Register offsets *********************************************************/

#define GD32H7_ADC_STAT_OFFSET        0x0000  /* Status register */
#define GD32H7_ADC_CTL0_OFFSET        0x0004  /* Control register 0 */
#define GD32H7_ADC_CTL1_OFFSET        0x0008  /* Control register 1 */
#define GD32H7_ADC_WDHT0_OFFSET       0x001c  /* Watchdog 0 high threshold */
#define GD32H7_ADC_WDLT0_OFFSET       0x0020  /* Watchdog 0 low threshold */
#define GD32H7_ADC_RDATA_OFFSET       0x0064  /* Routine data register */
#define GD32H7_ADC_OVSAMPCTL_OFFSET   0x0080  /* Oversampling control */
#define GD32H7_ADC_WD1SR_OFFSET       0x00a0  /* Watchdog 1 channel select */
#define GD32H7_ADC_WD2SR_OFFSET       0x00a4  /* Watchdog 2 channel select */
#define GD32H7_ADC_WDHT1_OFFSET       0x00a8  /* Watchdog 1 high threshold */
#define GD32H7_ADC_WDLT1_OFFSET       0x00ac  /* Watchdog 1 low threshold */
#define GD32H7_ADC_WDHT2_OFFSET       0x00b0  /* Watchdog 2 high threshold */
#define GD32H7_ADC_WDLT2_OFFSET       0x00b4  /* Watchdog 2 low threshold */
#define GD32H7_ADC_DIFCTL_OFFSET      0x00b8  /* Differential mode control */

/* Indexed registers: IOFF0..3, RSQ0..8, ISQ0..2 and IDATA0..3 */

#define GD32H7_ADC_IOFF_OFFSET(n)     (0x000c + ((n) << 2))
#define GD32H7_ADC_RSQ_OFFSET(n)      (0x0024 + ((n) << 2))
#define GD32H7_ADC_ISQ_OFFSET(n)      (0x0048 + ((n) << 2))
#define GD32H7_ADC_IDATA_OFFSET(n)    (0x0054 + ((n) << 2))
#define GD32H7_ADC_SSTAT_OFFSET       0x0300  /* Summary status (ADC0 only) */
#define GD32H7_ADC_SYNCCTL_OFFSET     0x0304  /* Sync control register */
#define GD32H7_ADC_SYNCDATA0_OFFSET   0x0308  /* Sync data 0 (ADC0 only) */
#define GD32H7_ADC_SYNCDATA1_OFFSET   0x030c  /* Sync data 1 (ADC0 only) */

/* Register addresses *******************************************************/

#define GD32H7_ADC_STAT(b)            ((b) + GD32H7_ADC_STAT_OFFSET)
#define GD32H7_ADC_CTL0(b)            ((b) + GD32H7_ADC_CTL0_OFFSET)
#define GD32H7_ADC_CTL1(b)            ((b) + GD32H7_ADC_CTL1_OFFSET)
#define GD32H7_ADC_IOFF(b,n)          ((b) + GD32H7_ADC_IOFF_OFFSET(n))
#define GD32H7_ADC_WDHT0(b)           ((b) + GD32H7_ADC_WDHT0_OFFSET)
#define GD32H7_ADC_WDLT0(b)           ((b) + GD32H7_ADC_WDLT0_OFFSET)
#define GD32H7_ADC_RSQ(b,n)           ((b) + GD32H7_ADC_RSQ_OFFSET(n))
#define GD32H7_ADC_ISQ(b,n)           ((b) + GD32H7_ADC_ISQ_OFFSET(n))
#define GD32H7_ADC_IDATA(b,n)         ((b) + GD32H7_ADC_IDATA_OFFSET(n))
#define GD32H7_ADC_RDATA(b)           ((b) + GD32H7_ADC_RDATA_OFFSET)
#define GD32H7_ADC_OVSAMPCTL(b)       ((b) + GD32H7_ADC_OVSAMPCTL_OFFSET)
#define GD32H7_ADC_WD1SR(b)           ((b) + GD32H7_ADC_WD1SR_OFFSET)
#define GD32H7_ADC_WD2SR(b)           ((b) + GD32H7_ADC_WD2SR_OFFSET)
#define GD32H7_ADC_WDHT1(b)           ((b) + GD32H7_ADC_WDHT1_OFFSET)
#define GD32H7_ADC_WDLT1(b)           ((b) + GD32H7_ADC_WDLT1_OFFSET)
#define GD32H7_ADC_WDHT2(b)           ((b) + GD32H7_ADC_WDHT2_OFFSET)
#define GD32H7_ADC_WDLT2(b)           ((b) + GD32H7_ADC_WDLT2_OFFSET)
#define GD32H7_ADC_DIFCTL(b)          ((b) + GD32H7_ADC_DIFCTL_OFFSET)
#define GD32H7_ADC_SYNCCTL(b)         ((b) + GD32H7_ADC_SYNCCTL_OFFSET)

#define GD32H7_ADC_SSTAT              (GD32H7_ADC0_BASE + \
                                       GD32H7_ADC_SSTAT_OFFSET)
#define GD32H7_ADC_SYNCDATA0          (GD32H7_ADC0_BASE + \
                                       GD32H7_ADC_SYNCDATA0_OFFSET)
#define GD32H7_ADC_SYNCDATA1          (GD32H7_ADC0_BASE + \
                                       GD32H7_ADC_SYNCDATA1_OFFSET)

/* Register bit definitions *************************************************/

/* Status register.  The flags are cleared by writing 0; EOC is also cleared
 * by reading ADC_RDATA.
 */

#define ADC_STAT_WDE0                 (1 << 0)   /* Watchdog 0 event */
#define ADC_STAT_EOC                  (1 << 1)   /* End of conversion */
#define ADC_STAT_EOIC                 (1 << 2)   /* End of inserted seq. */
#define ADC_STAT_STIC                 (1 << 3)   /* Inserted sequence start */
#define ADC_STAT_STRC                 (1 << 4)   /* Routine sequence start */
#define ADC_STAT_ROVF                 (1 << 5)   /* Routine data overflow */
#define ADC_STAT_WDE1                 (1 << 30)  /* Watchdog 1 event */
#define ADC_STAT_WDE2                 (1u << 31) /* Watchdog 2 event */

/* Control register 0 */

#define ADC_CTL0_WD0CHSEL_SHIFT       (0)        /* Watchdog 0 channel */
#define ADC_CTL0_WD0CHSEL_MASK        (0x1f << ADC_CTL0_WD0CHSEL_SHIFT)
#define ADC_CTL0_EOCIE                (1 << 5)   /* EOC interrupt enable */
#define ADC_CTL0_WDE0IE               (1 << 6)   /* WDE0 interrupt enable */
#define ADC_CTL0_EOICIE               (1 << 7)   /* EOIC interrupt enable */
#define ADC_CTL0_SM                   (1 << 8)   /* Scan mode */
#define ADC_CTL0_WD0SC                (1 << 9)   /* Watchdog 0 single chan */
#define ADC_CTL0_ICA                  (1 << 10)  /* Inserted auto convert */
#define ADC_CTL0_DISRC                (1 << 11)  /* Discontinuous routine */
#define ADC_CTL0_DISIC                (1 << 12)  /* Discontinuous inserted */
#define ADC_CTL0_DISNUM_SHIFT         (13)       /* Discontinuous count */
#define ADC_CTL0_DISNUM_MASK          (7 << ADC_CTL0_DISNUM_SHIFT)
#define ADC_CTL0_IWD0EN               (1 << 22)  /* Inserted watchdog 0 */
#define ADC_CTL0_RWD0EN               (1 << 23)  /* Routine watchdog 0 */
#define ADC_CTL0_DRES_SHIFT           (24)       /* Data resolution */
#define ADC_CTL0_DRES_MASK            (3 << ADC_CTL0_DRES_SHIFT)
#  define ADC_CTL0_DRES(n)            ((n) << ADC_CTL0_DRES_SHIFT)
#define ADC_CTL0_ROVFIE               (1 << 26)  /* ROVF interrupt enable */
#define ADC_CTL0_WDE1IE               (1 << 30)  /* WDE1 interrupt enable */
#define ADC_CTL0_WDE2IE               (1u << 31) /* WDE2 interrupt enable */

/* DRES encoding.  ADC0/ADC1: 0=14, 1=12, 2=10, 3=8 bits.
 * ADC2: 0=12, 1=10, 2=8, 3=6 bits.
 */

/* Control register 1 */

#define ADC_CTL1_ADCON                (1 << 0)   /* ADC on */
#define ADC_CTL1_CTN                  (1 << 1)   /* Continuous mode */
#define ADC_CTL1_CLB                  (1 << 2)   /* Start calibration */
#define ADC_CTL1_RSTCLB               (1 << 3)   /* Reset calibration */
#define ADC_CTL1_CALNUM_SHIFT         (4)        /* 2^n calibrations */
#define ADC_CTL1_CALNUM_MASK          (7 << ADC_CTL1_CALNUM_SHIFT)
#  define ADC_CTL1_CALNUM(n)          ((n) << ADC_CTL1_CALNUM_SHIFT)
#define ADC_CTL1_DMA                  (1 << 8)   /* DMA request enable */
#define ADC_CTL1_DDM                  (1 << 9)   /* DMA disable mode */
#define ADC_CTL1_EOCM                 (1 << 10)  /* EOC after each conv. */
#define ADC_CTL1_DAL                  (1 << 11)  /* Left data alignment */
#define ADC_CTL1_HPDFCFG              (1 << 12)  /* HPDF mode */
#define ADC_CTL1_ETMIC_SHIFT          (20)       /* Inserted ext. trigger */
#define ADC_CTL1_ETMIC_MASK           (3 << ADC_CTL1_ETMIC_SHIFT)
#define ADC_CTL1_SWICST               (1 << 22)  /* SW start inserted */
#define ADC_CTL1_TSVEN1               (1 << 23)  /* Temperature sensor */
#ifdef CONFIG_GD32H7_GD32H73X_75X
#  define ADC_CTL1_INREFEN            (1 << 24)  /* VREFINT channel */
#endif
#define ADC_CTL1_VBATEN               (1 << 25)  /* VBAT channel */
#ifdef CONFIG_GD32H7_GD32H73X_75X
#  define ADC_CTL1_CALMOD             (1 << 27)  /* Offset-only calibration */
#endif
#define ADC_CTL1_ETMRC_SHIFT          (28)       /* Routine ext. trigger */
#define ADC_CTL1_ETMRC_MASK           (3 << ADC_CTL1_ETMRC_SHIFT)
#  define ADC_CTL1_ETMRC_DISABLE      (0 << ADC_CTL1_ETMRC_SHIFT)
#  define ADC_CTL1_ETMRC_RISING       (1 << ADC_CTL1_ETMRC_SHIFT)
#  define ADC_CTL1_ETMRC_FALLING      (2 << ADC_CTL1_ETMRC_SHIFT)
#  define ADC_CTL1_ETMRC_BOTH         (3 << ADC_CTL1_ETMRC_SHIFT)
#define ADC_CTL1_SWRCST               (1 << 30)  /* SW start routine */
#define ADC_CTL1_TSVEN2               (1u << 31) /* HP temperature sensor */

/* Routine sequence registers RSQ0..RSQ8.  Each 16-bit half holds one
 * entry: the channel number and the sample time (RSMP + 3.5 ADC clock
 * cycles on ADC0/ADC1, RSMP + 2.5 on ADC2).
 */

#define ADC_RSQX_RSQN_SHIFT           (0)        /* Channel number */
#define ADC_RSQX_RSQN_MASK            (0x1f << ADC_RSQX_RSQN_SHIFT)
#define ADC_RSQX_RSMPN_SHIFT          (5)        /* Sample time */
#define ADC_RSQX_RSMPN_MASK           (0x3ff << ADC_RSQX_RSMPN_SHIFT)
#define ADC_RSQ_ENTRY_SHIFT           (16)       /* Second entry of a reg. */
#define ADC_RSQ0_RL_SHIFT             (20)       /* Sequence length - 1 */
#define ADC_RSQ0_RL_MASK              (0xf << ADC_RSQ0_RL_SHIFT)
#  define ADC_RSQ0_RL(n)              (((n) - 1) << ADC_RSQ0_RL_SHIFT)

#define ADC_RSMP_MAX_ADC01            807        /* 810.5 cycles */
#define ADC_RSMP_MAX_ADC2             638        /* 640.5 cycles */

/* Routine data register: 32 bits on ADC0/ADC1 (up to 24 bits with
 * oversampling), 16 bits on ADC2
 */

#define ADC_RDATA_MASK                0x0000ffff
#define ADC01_RDATA_MASK              0x00ffffff

/* Watchdog thresholds: 24 bits on ADC0/ADC1, 12 bits on ADC2 */

#define ADC01_WDT_MAX                 0x00ffffff
#define ADC2_WDT_MAX                  0x00000fff

/* Oversampling control register */

#define ADC_OVSAMPCTL_OVSEN           (1 << 0)   /* Oversampling enable */
#define ADC_OVSAMPCTL_OVSS_SHIFT      (5)        /* Oversampling shift */
#define ADC_OVSAMPCTL_OVSS_MASK       (0xf << ADC_OVSAMPCTL_OVSS_SHIFT)
#  define ADC_OVSAMPCTL_OVSS(n)       ((n) << ADC_OVSAMPCTL_OVSS_SHIFT)
#define ADC_OVSAMPCTL_TOVS            (1 << 9)   /* Triggered oversampling */
#define ADC_OVSAMPCTL_OVSR_SHIFT      (16)       /* Oversampling ratio - 1 */
#define ADC_OVSAMPCTL_OVSR_MASK       (0x3ff << ADC_OVSAMPCTL_OVSR_SHIFT)
#  define ADC_OVSAMPCTL_OVSR(n)       (((n) - 1) << ADC_OVSAMPCTL_OVSR_SHIFT)

#define ADC_OVSR_MAX_ADC01            1024       /* Largest ratio */
#define ADC_OVSR_MAX_ADC2             256
#define ADC_OVSS_MAX_ADC01            11         /* Largest shift */
#define ADC_OVSS_MAX_ADC2             8

/* Sync control register.  The one of ADC0 serves ADC0 and ADC1. */

#define ADC_SYNCCTL_SYNCM_SHIFT       (0)        /* Sync mode */
#define ADC_SYNCCTL_SYNCM_MASK        (0xf << ADC_SYNCCTL_SYNCM_SHIFT)
#define ADC_SYNCCTL_SYNCDLY_SHIFT     (8)        /* Sync delay */
#define ADC_SYNCCTL_SYNCDLY_MASK      (0xf << ADC_SYNCCTL_SYNCDLY_SHIFT)
#define ADC_SYNCCTL_SYNCDDM           (1 << 13)  /* Sync DMA disable mode */
#define ADC_SYNCCTL_SYNCDMA_SHIFT     (14)       /* Sync DMA mode */
#define ADC_SYNCCTL_SYNCDMA_MASK      (3 << ADC_SYNCCTL_SYNCDMA_SHIFT)
#define ADC_SYNCCTL_ADCSCK_SHIFT      (16)       /* HCLK/n, n=2,4..16 */
#define ADC_SYNCCTL_ADCSCK_MASK       (0xf << ADC_SYNCCTL_ADCSCK_SHIFT)
#  define ADC_SYNCCTL_ADCSCK_ASYNC    (0 << ADC_SYNCCTL_ADCSCK_SHIFT)
#  define ADC_SYNCCTL_ADCSCK_DIV(n)   (((n) / 2 + 7) << \
                                       ADC_SYNCCTL_ADCSCK_SHIFT)
#define ADC_SYNCCTL_ADCCK_SHIFT       (20)       /* Async clock prescaler */
#define ADC_SYNCCTL_ADCCK_MASK        (0xf << ADC_SYNCCTL_ADCCK_SHIFT)

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_ADC_H */
