/****************************************************************************
 * arch/arm/src/um324xf/hardware/um324xf_uart.h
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

#ifndef __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_UART_H
#define __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_UART_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/um324xf_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* UART0..UART5 Register Offsets (16550 with DesignWare extensions) *********/

#define UM324XF_UART_RBR_OFFSET   0x0000 /* Receive Buffer (DLAB=0, RO) */
#define UM324XF_UART_THR_OFFSET   0x0000 /* Transmit Holding (DLAB=0, WO) */
#define UM324XF_UART_DLL_OFFSET   0x0000 /* Divisor Latch Low (DLAB=1) */
#define UM324XF_UART_DLH_OFFSET   0x0004 /* Divisor Latch High (DLAB=1) */
#define UM324XF_UART_IER_OFFSET   0x0004 /* Interrupt Enable (DLAB=0) */
#define UM324XF_UART_IIR_OFFSET   0x0008 /* Interrupt ID (RO) */
#define UM324XF_UART_FCR_OFFSET   0x0008 /* FIFO Control (WO) */
#define UM324XF_UART_LCR_OFFSET   0x000c /* Line Control (only USR.BUSY=0) */
#define UM324XF_UART_MCR_OFFSET   0x0010 /* Modem Control */
#define UM324XF_UART_LSR_OFFSET   0x0014 /* Line Status */
#define UM324XF_UART_MSR_OFFSET   0x0018 /* Modem Status */
#define UM324XF_UART_USR_OFFSET   0x007c /* UART Status (read clears BUSY) */
#define UM324XF_UART_TFL_OFFSET   0x0080 /* Transmit FIFO Level */
#define UM324XF_UART_RFL_OFFSET   0x0084 /* Receive FIFO Level */
#define UM324XF_UART_HTX_OFFSET   0x00a4 /* Halt TX */
#define UM324XF_UART_DMASA_OFFSET 0x00a8 /* DMA Software Acknowledge */
#define UM324XF_UART_DLF_OFFSET   0x00c0 /* 6-bit Fractional Divisor (/64) */
#define UM324XF_UART_RAR_OFFSET   0x00c4 /* Receive Address */
#define UM324XF_UART_TAR_OFFSET   0x00c8 /* Transmit Address */
#define UM324XF_UART_LCRE_OFFSET  0x00cc /* Extended Line Control (9-bit) */

#define UM324XF_UART_FIFO_DEPTH   16

/* Interrupt Enable Register (IER) */

#define UART_IER_ERBFI            (1ul << 0) /* Received data available */
#define UART_IER_ETBEI            (1ul << 1) /* THR empty */
#define UART_IER_ELSI             (1ul << 2) /* Receiver line status */
#define UART_IER_PTIME            (1ul << 7) /* Programmable THRE mode */

/* Interrupt Identification Register (IIR) */

#define UART_IIR_IID_MASK         (0xful << 0)
#  define UART_IIR_IID_NONE       (0x1ul << 0)
#  define UART_IIR_IID_TXE        (0x2ul << 0)
#  define UART_IIR_IID_RXNE       (0x4ul << 0)
#  define UART_IIR_IID_LINE       (0x6ul << 0)
#  define UART_IIR_IID_BUSY       (0x7ul << 0) /* Clear by reading USR */
#  define UART_IIR_IID_TIMEOUT    (0xcul << 0) /* Clear by reading RBR */

/* FIFO Control Register (FCR, write-only) */

#define UART_FCR_FIFOE            (1ul << 0)
#define UART_FCR_RFIFOR           (1ul << 1)
#define UART_FCR_XFIFOR           (1ul << 2)
#define UART_FCR_TET_SHIFT        (4)
#  define UART_FCR_TET_EMPTY      (0ul << UART_FCR_TET_SHIFT)
#  define UART_FCR_TET_2          (1ul << UART_FCR_TET_SHIFT)
#  define UART_FCR_TET_4          (2ul << UART_FCR_TET_SHIFT)
#  define UART_FCR_TET_8          (3ul << UART_FCR_TET_SHIFT)
#define UART_FCR_RT_SHIFT         (6)
#  define UART_FCR_RT_1           (0ul << UART_FCR_RT_SHIFT)
#  define UART_FCR_RT_4           (1ul << UART_FCR_RT_SHIFT)
#  define UART_FCR_RT_8           (2ul << UART_FCR_RT_SHIFT)
#  define UART_FCR_RT_14          (3ul << UART_FCR_RT_SHIFT)

/* Line Control Register (LCR) */

#define UART_LCR_DLS_MASK         (3ul << 0)
#  define UART_LCR_DLS_5B         (0ul << 0)
#  define UART_LCR_DLS_6B         (1ul << 0)
#  define UART_LCR_DLS_7B         (2ul << 0)
#  define UART_LCR_DLS_8B         (3ul << 0)
#define UART_LCR_STOP             (1ul << 2)
#define UART_LCR_PEN              (1ul << 3)
#define UART_LCR_EPS              (1ul << 4)
#define UART_LCR_SEPS             (1ul << 5)
#define UART_LCR_BC               (1ul << 6)
#define UART_LCR_DLAB             (1ul << 7)

/* Modem Control Register (MCR) */

#define UART_MCR_RTS              (1ul << 1)
#define UART_MCR_LB               (1ul << 4)
#define UART_MCR_AFCE             (1ul << 5)
#define UART_MCR_SIRE             (1ul << 6)
#define UART_MCR_DMAE             (1ul << 7)

/* Line Status Register (LSR) */

#define UART_LSR_DR               (1ul << 0)
#define UART_LSR_OE               (1ul << 1)
#define UART_LSR_PE               (1ul << 2)
#define UART_LSR_FE               (1ul << 3)
#define UART_LSR_BI               (1ul << 4)
#define UART_LSR_THRE             (1ul << 5)
#define UART_LSR_TEMT             (1ul << 6)
#define UART_LSR_RFE              (1ul << 7)

/* UART Status Register (USR) */

#define UART_USR_BUSY             (1ul << 0)
#define UART_USR_TFNF             (1ul << 1)
#define UART_USR_TFE              (1ul << 2)
#define UART_USR_RFNE             (1ul << 3)
#define UART_USR_RFF              (1ul << 4)

/* Extended Line Control (LCRE) */

#define UART_LCRE_DLS_E           (1ul << 0) /* 9-bit data mode */

#endif /* __ARCH_ARM_SRC_UM324XF_HARDWARE_UM324XF_UART_H */
