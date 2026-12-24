/****************************************************************************
 * arch/arm/src/gd32h7/hardware/gd32h7_rdcm.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RDCM_H
#define __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RDCM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "gd32h7_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Resolver to digital converter module (RDCM), GD32H77x/78x only.  It
 * shares the interrupt vector of ADC0 and ADC1.  The flags of the CS
 * register are cleared by writing zero to them.
 */

/* Register addresses *******************************************************/

#define GD32H7_RDCM_CS           (GD32H7_RDCM_BASE + 0x0000)
#define GD32H7_RDCM_CTL          (GD32H7_RDCM_BASE + 0x0004)
#define GD32H7_RDCM_EXCFG0       (GD32H7_RDCM_BASE + 0x0008)
#define GD32H7_RDCM_EXCFG1       (GD32H7_RDCM_BASE + 0x000c)
#define GD32H7_RDCM_HFCFG0       (GD32H7_RDCM_BASE + 0x0010)
#define GD32H7_RDCM_HFCFG1       (GD32H7_RDCM_BASE + 0x0014)
#define GD32H7_RDCM_RFMCFG0      (GD32H7_RDCM_BASE + 0x0018)
#define GD32H7_RDCM_RFMCFG1      (GD32H7_RDCM_BASE + 0x001c)
#define GD32H7_RDCM_ZTCFG0       (GD32H7_RDCM_BASE + 0x0020)
#define GD32H7_RDCM_ZTCFG1       (GD32H7_RDCM_BASE + 0x0024)
#define GD32H7_RDCM_MCACFG       (GD32H7_RDCM_BASE + 0x0028)
#define GD32H7_RDCM_DEMCFG       (GD32H7_RDCM_BASE + 0x002c)
#define GD32H7_RDCM_CSGCFG0      (GD32H7_RDCM_BASE + 0x0030)
#define GD32H7_RDCM_CSGCFG1      (GD32H7_RDCM_BASE + 0x0034)
#define GD32H7_RDCM_CICCFG0      (GD32H7_RDCM_BASE + 0x0038)
#define GD32H7_RDCM_CICCFG1      (GD32H7_RDCM_BASE + 0x003c)
#define GD32H7_RDCM_CDCNT        (GD32H7_RDCM_BASE + 0x0040)
#define GD32H7_RDCM_NPMCFG       (GD32H7_RDCM_BASE + 0x0044)
#define GD32H7_RDCM_TRKGAINCFG   (GD32H7_RDCM_BASE + 0x0048)
#define GD32H7_RDCM_TRKINTCFG    (GD32H7_RDCM_BASE + 0x004c)
#define GD32H7_RDCM_TRKCMPCFG    (GD32H7_RDCM_BASE + 0x0050)
#define GD32H7_RDCM_VSFCFG       (GD32H7_RDCM_BASE + 0x0054)
#define GD32H7_RDCM_HFDATA       (GD32H7_RDCM_BASE + 0x0058)
#define GD32H7_RDCM_RFMDATA      (GD32H7_RDCM_BASE + 0x005c)
#define GD32H7_RDCM_DEMDATA      (GD32H7_RDCM_BASE + 0x0060)
#define GD32H7_RDCM_TRKDATA      (GD32H7_RDCM_BASE + 0x0064)
#define GD32H7_RDCM_MONDATA      (GD32H7_RDCM_BASE + 0x0068)
#define GD32H7_RDCM_TSCTL        (GD32H7_RDCM_BASE + 0x006c)
#define GD32H7_RDCM_TSDATA       (GD32H7_RDCM_BASE + 0x0070)
#define GD32H7_RDCM_FIFOCS       (GD32H7_RDCM_BASE + 0x0074)
#define GD32H7_RDCM_FIFODATA     (GD32H7_RDCM_BASE + 0x0078)
#define GD32H7_RDCM_ETHCFG0      (GD32H7_RDCM_BASE + 0x007c)
#define GD32H7_RDCM_ETHCFG1      (GD32H7_RDCM_BASE + 0x0080)
#define GD32H7_RDCM_MTHCFG       (GD32H7_RDCM_BASE + 0x0084)
#define GD32H7_RDCM_TRKERRTHCFG  (GD32H7_RDCM_BASE + 0x0088)
#define GD32H7_RDCM_THCNT        (GD32H7_RDCM_BASE + 0x008c)
#define GD32H7_RDCM_SIMDI        (GD32H7_RDCM_BASE + 0x0100)
#define GD32H7_RDCM_DISWSEL      (GD32H7_RDCM_BASE + 0x0104)
#define GD32H7_RDCM_PWMCFG       (GD32H7_RDCM_BASE + 0x0108)
#define GD32H7_RDCM_POSDATA      (GD32H7_RDCM_BASE + 0x010c)
#define GD32H7_RDCM_VELDATA      (GD32H7_RDCM_BASE + 0x0110)

/* Register bit definitions *************************************************/

/* Control and status register (CS) */

#define RDCM_CS_RDCMEN                (1 << 0)   /* Bit 0: RDCM enable */
#define RDCM_CS_CALSEL_SHIFT          (1)        /* Bits 1-2: Main chain
                                                  * trigger */
#define RDCM_CS_CALSEL_MASK           (3 << RDCM_CS_CALSEL_SHIFT)
#  define RDCM_CALSEL_ADC0            0          /* ADC0 end of conversion */
#  define RDCM_CALSEL_ADC1            1          /* ADC1 end of conversion */
#  define RDCM_CALSEL_ADC0_OR_ADC1    2          /* Either of them */
#  define RDCM_CALSEL_EXTERNAL        3          /* TRIGSEL RDCM_MAINCAL */
#define RDCM_CS_GATEVSEL_SHIFT        (3)        /* Bits 3-4: Gate level */
#define RDCM_CS_GATEVSEL_MASK         (3 << RDCM_CS_GATEVSEL_SHIFT)
#  define RDCM_GATEVSEL_ALWAYS        0          /* No gate */
#  define RDCM_GATEVSEL_HIGH          1          /* Valid when high */
#  define RDCM_GATEVSEL_LOW           2          /* Valid when low */
#define RDCM_CS_TRKERRTHMS_SHIFT      (5)        /* Bits 5-6: Track error
                                                  * threshold match mode */
#define RDCM_CS_TRKERRTHMS_MASK       (3 << RDCM_CS_TRKERRTHMS_SHIFT)
#define RDCM_CS_TRKERRTHMIE           (1 << 7)   /* Bit 7: Track error */
#define RDCM_CS_MTHIE                 (1 << 8)   /* Bit 8: Monitor match */
#define RDCM_CS_QETHMIE               (1 << 9)   /* Bit 9: Q envelope */
#define RDCM_CS_IETHMIE               (1 << 10)  /* Bit 10: I envelope */
#define RDCM_CS_QZCDIE                (1 << 11)  /* Bit 11: Q zero crossing */
#define RDCM_CS_IZCDIE                (1 << 12)  /* Bit 12: I zero crossing */
#define RDCM_CS_TSCAPIE               (1 << 13)  /* Bit 13: Timestamp */
#define RDCM_CS_OVIE                  (1 << 14)  /* Bit 14: DMA overflow */
#define RDCM_CS_RESDIE                (1 << 15)  /* Bit 15: Result data */
#define RDCM_CS_INTEN_MASK            (0x0000ff80)
#define RDCM_CS_MTHMS_SHIFT           (17)       /* Bits 17-18: Monitor
                                                  * threshold match mode */
#define RDCM_CS_MTHMS_MASK            (3 << RDCM_CS_MTHMS_SHIFT)
#define RDCM_CS_QETHMS_SHIFT          (19)       /* Bits 19-20: Q envelope
                                                  * threshold match mode */
#define RDCM_CS_QETHMS_MASK           (3 << RDCM_CS_QETHMS_SHIFT)
#define RDCM_CS_IETHMS_SHIFT          (21)       /* Bits 21-22: I envelope
                                                  * threshold match mode */
#define RDCM_CS_IETHMS_MASK           (3 << RDCM_CS_IETHMS_SHIFT)
#define RDCM_CS_TRKERRTHMIF           (1 << 23)  /* Bit 23: Track error */
#define RDCM_CS_MTHMIF                (1 << 24)  /* Bit 24: Monitor match */
#define RDCM_CS_QETHMIF               (1 << 25)  /* Bit 25: Q envelope */
#define RDCM_CS_IETHMIF               (1 << 26)  /* Bit 26: I envelope */
#define RDCM_CS_QZCDIF                (1 << 27)  /* Bit 27: Q zero crossing */
#define RDCM_CS_IZCDIF                (1 << 28)  /* Bit 28: I zero crossing */
#define RDCM_CS_TSCAPIF               (1 << 29)  /* Bit 29: Timestamp */
#define RDCM_CS_OVIF                  (1 << 30)  /* Bit 30: DMA overflow */
#define RDCM_CS_RESDIF                (1u << 31) /* Bit 31: Result data */
#define RDCM_CS_FLAG_MASK             (0xff800000)

/* Values of the threshold match mode fields (TRKERRTHMS, MTHMS, QETHMS,
 * IETHMS)
 */

#define RDCM_THMS_RANGE               0          /* Inside the thresholds */
#define RDCM_THMS_OUT_RANGE           1          /* Outside */
#define RDCM_THMS_GREATER             2          /* Above the upper one */
#define RDCM_THMS_LESS                3          /* Below the lower one */

/* Control register (CTL) */

#define RDCM_CTL_IRFMEN               (1 << 0)   /* Bit 0: I mixer enable */
#define RDCM_CTL_IDEMEN               (1 << 1)   /* Bit 1: I demodulator */
#define RDCM_CTL_IDEMRST              (1 << 2)   /* Bit 2: I demod. reset */
#define RDCM_CTL_IZCDMS_SHIFT         (3)        /* Bits 3-4: I zero
                                                  * crossing detection */
#define RDCM_CTL_IZCDMS_MASK          (3 << RDCM_CTL_IZCDMS_SHIFT)
#define RDCM_CTL_CALETM_SHIFT         (5)        /* Bits 5-6: Main chain
                                                  * trigger edge */
#define RDCM_CTL_CALETM_MASK          (3 << RDCM_CTL_CALETM_SHIFT)
#define RDCM_CTL_TSCAPETM_SHIFT       (7)        /* Bits 7-8: Timestamp
                                                  * capture edge */
#define RDCM_CTL_TSCAPETM_MASK        (3 << RDCM_CTL_TSCAPETM_SHIFT)
#define RDCM_CTL_TRKERRTHMEN          (1 << 9)   /* Bit 9: Track error */
#define RDCM_CTL_MTHMEN               (1 << 10)  /* Bit 10: Monitor match */
#define RDCM_CTL_QETHMEN              (1 << 11)  /* Bit 11: Q envelope */
#define RDCM_CTL_IETHMEN              (1 << 12)  /* Bit 12: I envelope */
#define RDCM_CTL_TSCAPEN              (1 << 13)  /* Bit 13: Timestamp */
#define RDCM_CTL_FIFOEN               (1 << 14)  /* Bit 14: Result FIFO */
#define RDCM_CTL_OVDEN                (1 << 15)  /* Bit 15: Overflow detect */
#define RDCM_CTL_QRFMEN               (1 << 16)  /* Bit 16: Q mixer enable */
#define RDCM_CTL_QDEMEN               (1 << 17)  /* Bit 17: Q demodulator */
#define RDCM_CTL_QDEMRST              (1 << 18)  /* Bit 18: Q demod. reset */
#define RDCM_CTL_QZCDMS_SHIFT         (19)       /* Bits 19-20: Q zero
                                                  * crossing detection */
#define RDCM_CTL_QZCDMS_MASK          (3 << RDCM_CTL_QZCDMS_SHIFT)
#define RDCM_CTL_NCOETM_SHIFT         (22)       /* Bits 22-23: NCO trigger */
#define RDCM_CTL_NCOETM_MASK          (3 << RDCM_CTL_NCOETM_SHIFT)
#define RDCM_CTL_NCORST               (1 << 24)  /* Bit 24: NCO phase reset */
#define RDCM_CTL_EXCEN                (1 << 25)  /* Bit 25: Exciter enable */
#define RDCM_CTL_TRKEN                (1 << 26)  /* Bit 26: Track loop */
#define RDCM_CTL_RESDSEL_SHIFT        (27)       /* Bits 27-29: Result data */
#define RDCM_CTL_RESDSEL_MASK         (7 << RDCM_CTL_RESDSEL_SHIFT)
#define RDCM_CTL_DDSM                 (1 << 30)  /* Bit 30: DMA after last */
#define RDCM_CTL_DMAEN                (1u << 31) /* Bit 31: DMA enable */

/* Values of the edge fields (IZCDMS, QZCDMS, CALETM, TSCAPETM, NCOETM).
 * NCOETM 0 runs the NCOs from CK_RDCM divided by NCODIV + 1, the other
 * values on the edges of the TRIGSEL RDCM_NCO trigger.
 */

#define RDCM_EDGE_NONE                0
#define RDCM_EDGE_RISING              1
#define RDCM_EDGE_FALLING             2
#define RDCM_EDGE_BOTH                3

/* Exciter configuration registers (EXCFG0, EXCFG1) */

#define RDCM_EXCFG0_FEXC_SHIFT        (0)        /* Bits 0-13: Frequency */
#define RDCM_EXCFG0_FEXC_MASK         (0x3fff << RDCM_EXCFG0_FEXC_SHIFT)
#define RDCM_EXCFG0_PEXC_SHIFT        (16)       /* Bits 16-29: Phase */
#define RDCM_EXCFG0_PEXC_MASK         (0x3fff << RDCM_EXCFG0_PEXC_SHIFT)
#define RDCM_EXCFG1_AEXC_SHIFT        (0)        /* Bits 0-12: Amplitude */
#define RDCM_EXCFG1_AEXC_MASK         (0x1fff << RDCM_EXCFG1_AEXC_SHIFT)
#define RDCM_EXCFG1_NCODIV_SHIFT      (16)       /* Bits 16-29: NCO divider */
#define RDCM_EXCFG1_NCODIV_MASK       (0x3fff << RDCM_EXCFG1_NCODIV_SHIFT)

/* High pass filter registers (HFCFG0 I, HFCFG1 Q) */

#define RDCM_HFCFG_OFFSET_SHIFT       (0)        /* Bits 0-14: Offset */
#define RDCM_HFCFG_OFFSET_MASK        (0x7fff << RDCM_HFCFG_OFFSET_SHIFT)
#define RDCM_HFCFG_HFM_SHIFT          (16)       /* Bits 16-18: Filter rate,
                                                  * 0 disables it */
#define RDCM_HFCFG_HFM_MASK           (7 << RDCM_HFCFG_HFM_SHIFT)

/* Reference mixer registers (RFMCFG0 I, RFMCFG1 Q) */

#define RDCM_RFMCFG_PHASE_SHIFT       (0)        /* Bits 0-13: Phase */
#define RDCM_RFMCFG_PHASE_MASK        (0x3fff << RDCM_RFMCFG_PHASE_SHIFT)
#define RDCM_RFMCFG_FRE_SHIFT         (16)       /* Bits 16-29: Frequency */
#define RDCM_RFMCFG_FRE_MASK          (0x3fff << RDCM_RFMCFG_FRE_SHIFT)

/* Zero crossing registers (ZTCFG0, ZTCFG1), mismatch counter average
 * (MCACFG), demodulator (DEMCFG), CIC3 shift and gain (CSGCFG0, CSGCFG1),
 * CIC3 decimation (CICCFG0, CICCFG1) and decimation counters (CDCNT): the
 * I channel field is at bit 0 and the Q channel one at bit 16, except in
 * the CSGCFG and CICCFG pairs where register 0 is I and register 1 is Q.
 */

#define RDCM_CHAN_SHIFT(q)            ((q) ? 16 : 0)

#define RDCM_ZTCFG0_ZCTH_MASK         (0x3fff)   /* Bits 0-13: Threshold */
#define RDCM_ZTCFG1_ZTVAR_MASK        (0x3fff)   /* Bits 0-13: Variation */
#define RDCM_MCACFG_AVEM_MASK         (0xf)      /* Bits 0-3: Average */
#define RDCM_DEMCFG_FIR0EN            (1 << 0)   /* Bit 0: FIR0 enable */
#define RDCM_DEMCFG_FIR1EN            (1 << 1)   /* Bit 1: FIR1 enable */
#define RDCM_DEMCFG_FIR1DEC           (1 << 2)   /* Bit 2: FIR1 decimation
                                                  * by 1 instead of 2 */
#define RDCM_DEMCFG_CIC3EN            (1 << 3)   /* Bit 3: CIC3 enable */
#define RDCM_DEMCFG_MASK              (0xf)
#define RDCM_CSGCFG_GAIN_SHIFT        (0)        /* Bits 0-12: Gain */
#define RDCM_CSGCFG_GAIN_MASK         (0x1fff << RDCM_CSGCFG_GAIN_SHIFT)
#define RDCM_CSGCFG_CICSHIFT_SHIFT    (16)       /* Bits 16-21: Shift */
#define RDCM_CSGCFG_CICSHIFT_MASK     (0x3f << RDCM_CSGCFG_CICSHIFT_SHIFT)
#define RDCM_CICCFG_CICDFAC_SHIFT     (0)        /* Bits 0-8: Decimation */
#define RDCM_CICCFG_CICDFAC_MASK      (0x1ff << RDCM_CICCFG_CICDFAC_SHIFT)
#define RDCM_CICCFG_CICSVAL_SHIFT     (16)       /* Bits 16-24: Start value */
#define RDCM_CICCFG_CICSVAL_MASK      (0x1ff << RDCM_CICCFG_CICSVAL_SHIFT)
#define RDCM_CDCNT_MASK               (0x1ff)    /* Bits 0-8: Counter */

/* Track loop registers */

#define RDCM_NPMCFG_XFAC_SHIFT        (0)        /* Bits 0-15: Factor X */
#define RDCM_NPMCFG_XFAC_MASK         (0xffff << RDCM_NPMCFG_XFAC_SHIFT)
#define RDCM_NPMCFG_YFAC_SHIFT        (16)       /* Bits 16-31: Factor Y */
#define RDCM_NPMCFG_YFAC_MASK         (0xffffu << RDCM_NPMCFG_YFAC_SHIFT)
#define RDCM_TRKGAINCFG_MASK          (0x1fffffff)
#define RDCM_TRKINTCFG_VINTGAIN_SHIFT (0)        /* Bits 0-4: Velocity */
#define RDCM_TRKINTCFG_VINTGAIN_MASK  (0x1f << RDCM_TRKINTCFG_VINTGAIN_SHIFT)
#define RDCM_TRKINTCFG_PINTGAIN_SHIFT (16)       /* Bits 16-20: Position */
#define RDCM_TRKINTCFG_PINTGAIN_MASK  (0x1f << RDCM_TRKINTCFG_PINTGAIN_SHIFT)
#define RDCM_TRKCMPCFG_POLE_SHIFT     (0)        /* Bits 0-14: Pole */
#define RDCM_TRKCMPCFG_POLE_MASK      (0x7fff << RDCM_TRKCMPCFG_POLE_SHIFT)
#define RDCM_TRKCMPCFG_ZERO_SHIFT     (16)       /* Bits 16-30: Zero */
#define RDCM_TRKCMPCFG_ZERO_MASK      (0x7fff << RDCM_TRKCMPCFG_ZERO_SHIFT)
#define RDCM_VSFCFG_VSFM_MASK         (0xf)      /* Bits 0-3: Smoothing */

/* Data registers: HFDATA, RFMDATA and DEMDATA hold I in bits 0-15 and Q
 * in bits 16-31, TRKDATA the velocity in bits 0-15 and the position in
 * bits 16-31, MONDATA the track error in bits 0-15 and the monitor signal
 * in bits 16-31.  POSDATA and VELDATA hold a signed 16-bit value.
 */

#define RDCM_DATA_LO(v)               ((int16_t)((v) & 0xffff))
#define RDCM_DATA_HI(v)               ((int16_t)((uint32_t)(v) >> 16))

/* Timestamp registers (TSCTL, TSDATA) */

#define RDCM_TSCTL_TSCNT_MASK         (0xffff)   /* Bits 0-15: Counter */
#define RDCM_TSCTL_TSCLK_SHIFT        (16)       /* Bits 16-17: Prescaler */
#define RDCM_TSCTL_TSCLK_MASK         (3 << RDCM_TSCTL_TSCLK_SHIFT)
#define RDCM_TSDATA_TSVAL_MASK        (0xffff)   /* Bits 0-15: Captured */
#define RDCM_TSDATA_TSTRGF            (1u << 31) /* Bit 31: Trigger flag */

/* FIFO control and status register (FIFOCS) */

#define RDCM_FIFOCS_FIFOESEL_SHIFT    (0)        /* Bits 0-1: Event level */
#define RDCM_FIFOCS_FIFOESEL_MASK     (3 << RDCM_FIFOCS_FIFOESEL_SHIFT)
#define RDCM_FIFOCS_FIFOFH            (1 << 2)   /* Bit 2: Flush */
#define RDCM_FIFOCS_FIFONUM_SHIFT     (16)       /* Bits 16-18: Count */
#define RDCM_FIFOCS_FIFONUM_MASK      (7 << RDCM_FIFOCS_FIFONUM_SHIFT)
#define RDCM_FIFOCS_RERRF             (1 << 19)  /* Bit 19: Read error */
#define RDCM_FIFOCS_WERRF             (1 << 20)  /* Bit 20: Write error */

/* Threshold registers (ETHCFG0, ETHCFG1, MTHCFG, TRKERRTHCFG) */

#define RDCM_TH_LOWER_SHIFT           (0)        /* Bits 0-14: Lower */
#define RDCM_TH_LOWER_MASK            (0x7fff << RDCM_TH_LOWER_SHIFT)
#define RDCM_TH_UPPER_SHIFT           (16)       /* Bits 16-30: Upper */
#define RDCM_TH_UPPER_MASK            (0x7fff << RDCM_TH_UPPER_SHIFT)

/* Threshold match counters (THCNT) */

#define RDCM_THCNT_TRKERRTHCNT_SHIFT  (0)        /* Bits 0-13: Track error */
#define RDCM_THCNT_TRKERRTHCNT_MASK   (0x3fff << RDCM_THCNT_TRKERRTHCNT_SHIFT)
#define RDCM_THCNT_MTHCNT_SHIFT       (16)       /* Bits 16-29: Monitor */
#define RDCM_THCNT_MTHCNT_MASK        (0x3fff << RDCM_THCNT_MTHCNT_SHIFT)

/* Simulation data (SIMDI) and input selection (DISWSEL) */

#define RDCM_SIMDI_ISIMDI_SHIFT       (0)        /* Bits 0-13: I sample */
#define RDCM_SIMDI_ISIMDI_MASK        (0x3fff << RDCM_SIMDI_ISIMDI_SHIFT)
#define RDCM_SIMDI_QSIMDI_SHIFT       (16)       /* Bits 16-29: Q sample */
#define RDCM_SIMDI_QSIMDI_MASK        (0x3fff << RDCM_SIMDI_QSIMDI_SHIFT)
#define RDCM_DISWSEL_DISEL            (1 << 0)   /* Bit 0: SIMDI, not ADC */
#define RDCM_DISWSEL_ISIGNSEL         (1 << 1)   /* Bit 1: I sign from pin */
#define RDCM_DISWSEL_QSIGNSEL         (1 << 17)  /* Bit 17: Q sign from pin */

/* Exciter PWM register (PWMCFG) */

#define RDCM_PWMCFG_PWMGAIN_SHIFT     (0)        /* Bits 0-13: Gain */
#define RDCM_PWMCFG_PWMGAIN_MASK      (0x3fff << RDCM_PWMCFG_PWMGAIN_SHIFT)
#define RDCM_PWMCFG_PWMOFFSET_SHIFT   (16)       /* Bits 16-29: Offset */
#define RDCM_PWMCFG_PWMOFFSET_MASK    (0x3fff << RDCM_PWMCFG_PWMOFFSET_SHIFT)
#define RDCM_PWMCFG_BREVM             (1 << 30)  /* Bit 30: Bit reversed */
#define RDCM_PWMCFG_PWMEN             (1u << 31) /* Bit 31: PWM enable */

#endif /* __ARCH_ARM_SRC_GD32H7_HARDWARE_GD32H7_RDCM_H */
