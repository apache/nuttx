/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_usbhost.h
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

#ifndef __ARCH_ARM_SRC_GD32H7_GD32H7_USBHOST_H
#define __ARCH_ARM_SRC_GD32H7_GD32H7_USBHOST_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/usb/usbhost.h>
#include <nuttx/usb/usbhost_trace.h>
#include <stdint.h>
#include <stdbool.h>

#if defined(CONFIG_GD32H7_USBHS0) && defined(CONFIG_USBHOST)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef HAVE_USBHOST_TRACE
enum usbhost_trace1codes_e
{
  __TRACE1_BASEVALUE = 0,           /* This will force the first value to be 1 */

  OTG_TRACE1_DEVDISCONN,            /* OTG ERROR: Host Port Device disconnected */
  OTG_TRACE1_IRQATTACH,             /* OTG ERROR: Failed to attach IRQ */
  OTG_TRACE1_TRNSFRFAILED,          /* OTG ERROR: Host Port Transfer Failed */
  OTG_TRACE1_SENDSETUP,             /* OTG ERROR: sendsetup() failed with: */
  OTG_TRACE1_SENDDATA,              /* OTG ERROR: senddata() failed with: */
  OTG_TRACE1_RECVDATA,              /* OTG ERROR: recvdata() failed with: */

#ifdef HAVE_USBHOST_TRACE_VERBOSE

  OTG_VTRACE1_CONNECTED,            /* OTG Host Port connected */
  OTG_VTRACE1_DISCONNECTED,         /* OTG Host Port disconnected */
  OTG_VTRACE1_GINT,                 /* OTG Handling Interrupt. Entry Point */
  OTG_VTRACE1_GINT_SOF,             /* OTG Handle the start of frame interrupt */
  OTG_VTRACE1_GINT_RXFLVL,          /* OTG Handle the RxFIFO non-empty interrupt */
  OTG_VTRACE1_GINT_NPTXFE,          /* OTG Handle the non-periodic TxFIFO empty interrupt */
  OTG_VTRACE1_GINT_PTXFE,           /* OTG Handle the periodic TxFIFO empty interrupt */
  OTG_VTRACE1_GINT_HC,              /* OTG Handle the host channels interrupt */
  OTG_VTRACE1_GINT_HPRT,            /* OTG Handle the host port interrupt */
  OTG_VTRACE1_GINT_HPRT_POCCHNG,    /* OTG  HPRT: Port Over-Current Change */
  OTG_VTRACE1_GINT_HPRT_PCDET,      /* OTG  HPRT: Port Connect Detect */
  OTG_VTRACE1_GINT_HPRT_PENCHNG,    /* OTG  HPRT: Port Enable Changed */
  OTG_VTRACE1_GINT_HPRT_LSDEV,      /* OTG  HPRT: Low Speed Device Connected */
  OTG_VTRACE1_GINT_HPRT_FSDEV,      /* OTG  HPRT: Full Speed Device Connected */
  OTG_VTRACE1_GINT_HPRT_LSFSSW,     /* OTG  HPRT: Host Switch: LS -> FS */
  OTG_VTRACE1_GINT_HPRT_FSLSSW,     /* OTG  HPRT: Host Switch: FS -> LS */
  OTG_VTRACE1_GINT_DISC,            /* OTG Handle the disconnect detected interrupt */
  OTG_VTRACE1_GINT_IPXFR,           /* OTG Handle the incomplete periodic transfer */

#endif

  __TRACE1_NSTRINGS,                /* Separates the format 1 from the format 2 strings */

  OTG_TRACE2_CLIP,                  /* OTG CLIP: chidx:  buflen: */

#ifdef HAVE_USBHOST_TRACE_VERBOSE

  OTG_VTRACE2_CHANWAKEUP_IN,        /* OTG IN Channel wake up with result */
  OTG_VTRACE2_CHANWAKEUP_OUT,       /* OTG OUT Channel wake up with result */
  OTG_VTRACE2_CTRLIN,               /* OTG CTRLIN */
  OTG_VTRACE2_CTRLOUT,              /* OTG CTRLOUT */
  OTG_VTRACE2_INTRIN,               /* OTG INTRIN */
  OTG_VTRACE2_INTROUT,              /* OTG INTROUT */
  OTG_VTRACE2_BULKIN,               /* OTG BULKIN */
  OTG_VTRACE2_BULKOUT,              /* OTG BULKOUT */
  OTG_VTRACE2_ISOCIN,               /* OTG ISOCIN */
  OTG_VTRACE2_ISOCOUT,              /* OTG ISOCOUT */
  OTG_VTRACE2_STARTTRANSFER,        /* OTG EP buflen */
  OTG_VTRACE2_CHANCONF_CTRL_IN,
  OTG_VTRACE2_CHANCONF_CTRL_OUT,
  OTG_VTRACE2_CHANCONF_INTR_IN,
  OTG_VTRACE2_CHANCONF_INTR_OUT,
  OTG_VTRACE2_CHANCONF_BULK_IN,
  OTG_VTRACE2_CHANCONF_BULK_OUT,
  OTG_VTRACE2_CHANCONF_ISOC_IN,
  OTG_VTRACE2_CHANCONF_ISOC_OUT,
  OTG_VTRACE2_CHANHALT,             /* Channel halted. chidx: , reason:  */

#endif

  __TRACE2_NSTRINGS                 /* Total number of enumeration values */
};

#  define TRACE1_FIRST     ((int)__TRACE1_BASEVALUE + 1)
#  define TRACE1_INDEX(id) ((int)(id) - TRACE1_FIRST)
#  define TRACE1_NSTRINGS  TRACE1_INDEX(__TRACE1_NSTRINGS + 1)

#  define TRACE2_FIRST     ((int)__TRACE1_NSTRINGS + 1)
#  define TRACE2_INDEX(id) ((int)(id) - TRACE2_FIRST)
#  define TRACE2_NSTRINGS  TRACE2_INDEX(__TRACE2_NSTRINGS)

#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: gd32_usbhost_initialize
 *
 * Description:
 *   Initialize the USBHS0 host controller.  See gd32h7_usbhost.c.
 *
 * Input Parameters:
 *   controller -- Must be zero.
 *
 * Returned Value:
 *   The USB host connection interface, or NULL on failure.
 *
 ****************************************************************************/

struct usbhost_connection_s *gd32_usbhost_initialize(int controller);

/****************************************************************************
 * Name: gd32_usbhost_vbusdrive
 *
 * Description:
 *   Enable or disable the 5 V supply to the USB host port.  Provided by the
 *   board logic, which owns the VBUS power switch.
 *
 * Input Parameters:
 *   iface  -- Must be zero.
 *   enable -- true: switch VBUS on; false: switch it off.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void gd32_usbhost_vbusdrive(int iface, bool enable);

#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* CONFIG_GD32H7_USBHS0 && CONFIG_USBHOST */
#endif /* __ARCH_ARM_SRC_GD32H7_GD32H7_USBHOST_H */
