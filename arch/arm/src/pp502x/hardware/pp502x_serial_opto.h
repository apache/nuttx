/****************************************************************************
 * arch/arm/src/pp502x/hardware/pp502x_serial_opto.h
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

#ifndef __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_SERIAL_OPTO_H
#define __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_SERIAL_OPTO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hardware/pp502x_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register Offsets *********************************************************/

#define PP502X_SERIAL_OPTO_CTRL_OFFSET     0x0000  /* Control */
#define PP502X_SERIAL_OPTO_STATUS_OFFSET   0x0004  /* Status */
#define PP502X_SERIAL_OPTO_TX_OFFSET       0x0020  /* Word to send */
#define PP502X_SERIAL_OPTO_RX_OFFSET       0x0040  /* Word received */

/* Register Addresses *******************************************************/

#define PP502X_SERIAL_OPTO_CTRL \
  (PP502X_SERIAL_OPTO_BASE + PP502X_SERIAL_OPTO_CTRL_OFFSET)
#define PP502X_SERIAL_OPTO_STATUS \
  (PP502X_SERIAL_OPTO_BASE + PP502X_SERIAL_OPTO_STATUS_OFFSET)
#define PP502X_SERIAL_OPTO_TX \
  (PP502X_SERIAL_OPTO_BASE + PP502X_SERIAL_OPTO_TX_OFFSET)
#define PP502X_SERIAL_OPTO_RX \
  (PP502X_SERIAL_OPTO_BASE + PP502X_SERIAL_OPTO_RX_OFFSET)

/* Register Bitfield Definitions ********************************************/

/* CTRL.  The fields of the timing value are not known, nor why the armed
 * state has one bit set after a read and two at the start.
 */

#define PP502X_SERIAL_OPTO_CTRL_START      (1 << 31) /* Send TX */
#define PP502X_SERIAL_OPTO_CTRL_ARM        (3 << 29) /* Receiver armed */
#define PP502X_SERIAL_OPTO_CTRL_REARM      (1 << 30) /* Armed, after a read */
#define PP502X_SERIAL_OPTO_CTRL_TIMING     0x000a1f00

/* STATUS.  Bits 27 and 26 are cleared by writing one.  What bits 27 and 24
 * report is not known.
 */

#define PP502X_SERIAL_OPTO_STATUS_BUSY     (1 << 31) /* Sending */
#define PP502X_SERIAL_OPTO_STATUS_BIT27    (1 << 27) /* Cleared with bit 26 */
#define PP502X_SERIAL_OPTO_STATUS_RXREADY  (1 << 26) /* A word is in RX */
#define PP502X_SERIAL_OPTO_STATUS_BIT24    (1 << 24) /* Set at start */
#define PP502X_SERIAL_OPTO_STATUS_ACK \
  (PP502X_SERIAL_OPTO_STATUS_BIT27 | PP502X_SERIAL_OPTO_STATUS_RXREADY)

#endif /* __ARCH_ARM_SRC_PP502X_HARDWARE_PP502X_SERIAL_OPTO_H */
