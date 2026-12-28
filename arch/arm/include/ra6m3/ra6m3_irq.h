/****************************************************************************
 * arch/arm/include/ra6m3/ra6m3_irq.h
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

#ifndef __ARCH_ARM_INCLUDE_RA_RA6M3_IRQ_H
#define __ARCH_ARM_INCLUDE_RA_RA6M3_IRQ_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <arch/ra6m3/chip.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The ICU.IELSRn register selects the peripheral event delivered on
 * external interrupt line n; the NVIC external interrupt number equals the
 * IELSR channel number.
 */

/* Total number of IRQ numbers */
#  define RA_IRQ_IELSR0       (RA_IRQ_FIRST + 0)   /* 0:  Event selected in the ICU.IELSR0 register */
#  define RA_IRQ_IELSR1       (RA_IRQ_FIRST + 1)   /* 1:  Event selected in the ICU.IELSR1 register */
#  define RA_IRQ_IELSR2       (RA_IRQ_FIRST + 2)   /* 2:  Event selected in the ICU.IELSR2 register */
#  define RA_IRQ_IELSR3       (RA_IRQ_FIRST + 3)   /* 3:  Event selected in the ICU.IELSR3 register */
#  define RA_IRQ_IELSR4       (RA_IRQ_FIRST + 4)   /* 4:  Event selected in the ICU.IELSR4 register */
#  define RA_IRQ_IELSR5       (RA_IRQ_FIRST + 5)   /* 5:  Event selected in the ICU.IELSR5 register */
#  define RA_IRQ_IELSR6       (RA_IRQ_FIRST + 6)   /* 6:  Event selected in the ICU.IELSR6 register */
#  define RA_IRQ_IELSR7       (RA_IRQ_FIRST + 7)   /* 7:  Event selected in the ICU.IELSR7 register */
#  define RA_IRQ_IELSR8       (RA_IRQ_FIRST + 8)   /* 8:  Event selected in the ICU.IELSR8 register */
#  define RA_IRQ_IELSR9       (RA_IRQ_FIRST + 9)   /* 9:  Event selected in the ICU.IELSR9 register */
#  define RA_IRQ_IELSR10      (RA_IRQ_FIRST + 10)  /* 10:  Event selected in the ICU.IELSR10 register */
#  define RA_IRQ_IELSR11      (RA_IRQ_FIRST + 11)  /* 11:  Event selected in the ICU.IELSR11 register */
#  define RA_IRQ_IELSR12      (RA_IRQ_FIRST + 12)  /* 12:  Event selected in the ICU.IELSR12 register */
#  define RA_IRQ_IELSR13      (RA_IRQ_FIRST + 13)  /* 13:  Event selected in the ICU.IELSR13 register */
#  define RA_IRQ_IELSR14      (RA_IRQ_FIRST + 14)  /* 14:  Event selected in the ICU.IELSR14 register */
#  define RA_IRQ_IELSR15      (RA_IRQ_FIRST + 15)  /* 15:  Event selected in the ICU.IELSR15 register */
#  define RA_IRQ_IELSR16      (RA_IRQ_FIRST + 16)  /* 16:  Event selected in the ICU.IELSR16 register */
#  define RA_IRQ_IELSR17      (RA_IRQ_FIRST + 17)  /* 17:  Event selected in the ICU.IELSR17 register */
#  define RA_IRQ_IELSR18      (RA_IRQ_FIRST + 18)  /* 18:  Event selected in the ICU.IELSR18 register */
#  define RA_IRQ_IELSR19      (RA_IRQ_FIRST + 19)  /* 19:  Event selected in the ICU.IELSR19 register */
#  define RA_IRQ_IELSR20      (RA_IRQ_FIRST + 20)  /* 20:  Event selected in the ICU.IELSR20 register */
#  define RA_IRQ_IELSR21      (RA_IRQ_FIRST + 21)  /* 21:  Event selected in the ICU.IELSR21 register */
#  define RA_IRQ_IELSR22      (RA_IRQ_FIRST + 22)  /* 22:  Event selected in the ICU.IELSR22 register */
#  define RA_IRQ_IELSR23      (RA_IRQ_FIRST + 23)  /* 23:  Event selected in the ICU.IELSR23 register */
#  define RA_IRQ_IELSR24      (RA_IRQ_FIRST + 24)  /* 24:  Event selected in the ICU.IELSR24 register */
#  define RA_IRQ_IELSR25      (RA_IRQ_FIRST + 25)  /* 25:  Event selected in the ICU.IELSR25 register */
#  define RA_IRQ_IELSR26      (RA_IRQ_FIRST + 26)  /* 26:  Event selected in the ICU.IELSR26 register */
#  define RA_IRQ_IELSR27      (RA_IRQ_FIRST + 27)  /* 27:  Event selected in the ICU.IELSR27 register */
#  define RA_IRQ_IELSR28      (RA_IRQ_FIRST + 28)  /* 28:  Event selected in the ICU.IELSR28 register */
#  define RA_IRQ_IELSR29      (RA_IRQ_FIRST + 29)  /* 29:  Event selected in the ICU.IELSR29 register */
#  define RA_IRQ_IELSR30      (RA_IRQ_FIRST + 30)  /* 30:  Event selected in the ICU.IELSR30 register */
#  define RA_IRQ_IELSR31      (RA_IRQ_FIRST + 31)  /* 31:  Event selected in the ICU.IELSR31 register */
#  define RA_IRQ_NEXTINT      (32)

/* The RA6M3 ICU provides 32 IELSR links (IELSR00-31) fed from 96 selectable
 * event sources: RA_IRQ_NEXTINT = 32 is the chip's native link count, not a
 * trim.  Each enabled peripheral event is packed into a link from 0, so one
 * NVIC vector per link suffices.
 */

/****************************************************************************
 * Public Types
 ****************************************************************************/

#ifndef __ASSEMBLY__

/* IRQ numbers for the enabled ICU events.  The enum (like ra8m1) keeps
 * every consumer seeing the same number regardless of header expansion
 * order; route them in ra_attach_icu().
 */

enum ra_icu_event_irq_e
{
  RA_IRQ_EVT_START = RA_IRQ_FIRST - 1,  /* Not an IRQ: first event = FIRST */

#if defined(CONFIG_RA_SCI9_UART)
  SCI9_RXI,                             /* Receive data full */
  SCI9_TXI,                             /* Transmit data empty */
  SCI9_TEI,                             /* Transmit end */
  SCI9_ERI,                             /* Receive error */
#endif
};

#endif /* __ASSEMBLY__ */

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__
#ifdef __cplusplus
extern "C"
{
#endif

#ifdef __cplusplus
}
#endif
#endif

#endif /* __ARCH_ARM_INCLUDE_RA_RA6M3_IRQ_H */
