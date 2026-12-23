/****************************************************************************
 * arch/arm/include/gd32h7/gpsi.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_GPSI_H
#define __ARCH_ARM_INCLUDE_GD32H7_GPSI_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>
#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The general parallel slave interface (GPSI) of the GD32H77x/78x moves
 * blocks of 8-bit or 16-bit parallel words, clocked by the master on
 * GPSI_PDCK: read() receives a block and write() sends one, both by DMA.
 * The length of a transfer is a multiple of 4 bytes.  The configuration
 * selects the direction: read() fails with -EPERM in the transmit mode and
 * write() in the receive mode.
 */

#define _GPSIIOCBASE      (0xa6)

#define _GPSIIOCVALID(c)  (_IOC_TYPE(c)==_GPSIIOCBASE)
#define _GPSIIOC(nr)      _IO(_GPSIIOCBASE,nr)
#define _GPSIIOCR(nr,t)   _IOR(_GPSIIOCBASE,nr,t)
#define _GPSIIOCW(nr,t)   _IOW(_GPSIIOCBASE,nr,t)
#define _GPSIIOCWR(nr,t)  _IOWR(_GPSIIOCBASE,nr,t)

/* Set the configuration.  The interface runs only during a read() or a
 * write(): GPSI_RDY tells the master when the GPSI waits for data.
 *
 * struct gpsi_config_s *
 * return -EINVAL on a bad field
 */

#define GPSIIOC_SETCONFIG  _GPSIIOCW(0x0001, struct gpsi_config_s)

/* Get the configuration
 *
 * struct gpsi_config_s *
 */

#define GPSIIOC_GETCONFIG  _GPSIIOCR(0x0002, struct gpsi_config_s)

/* Get the status
 *
 * struct gpsi_status_s *
 */

#define GPSIIOC_GETSTATUS  _GPSIIOCR(0x0003, struct gpsi_status_s)

/* Stop the transfer in progress, if any: its read() or write() returns the
 * bytes moved so far, or -EINTR if none
 */

#define GPSIIOC_ABORT      _GPSIIOC(0x0004)

/* Direction (gpsi_config_s::dir) */

#define GPSI_DIR_RX        0   /* read(): the master drives the data */
#define GPSI_DIR_TX        1   /* write(): the GPSI drives the data */

/* Data lines (gpsi_config_s::width): D[7:0] or D[15:0] */

#define GPSI_WIDTH_8       8
#define GPSI_WIDTH_16      16

/* Use of the GPSI_DE (data enable) and GPSI_RDY (ready) handshake pins
 * (gpsi_config_s::sig), the SIGCFG field of the control register.
 */

#define GPSI_SIG_NONE      0   /* No handshake */
#define GPSI_SIG_RDY       1   /* RDY only */
#define GPSI_SIG_DE        2   /* DE only */
#define GPSI_SIG_DE_RDY    3   /* DE and RDY, each on its own pin */
#define GPSI_SIG_BIDIR_RDY 4   /* DE and RDY, bidirectional on the RDY pin */
#define GPSI_SIG_RDY_ONDE  5   /* RDY only, on the DE pin */
#define GPSI_SIG_DE_ONRDY  6   /* DE only, on the RDY pin */
#define GPSI_SIG_BIDIR_DE  7   /* DE and RDY, bidirectional on the DE pin */

/* Polarities (gpsi_config_s::flags) */

#define GPSI_FLAG_CKRISING (1 << 0) /* Data on the rising edge of PDCK
                                     * (see gpsi_config_s) */
#define GPSI_FLAG_DEHIGH   (1 << 1) /* GPSI_DE is active high */
#define GPSI_FLAG_RDYHIGH  (1 << 2) /* GPSI_RDY is active high */

/* FIFO state (gpsi_status_s::fifo), the bits of the status register */

#define GPSI_FIFO_4B       (1 << 2) /* Four bytes ready */
#define GPSI_FIFO_1B       (1 << 3) /* One byte ready */
#define GPSI_FIFO_2B       (1 << 4) /* Two bytes ready */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* GPSI_FLAG_CKRISING follows the clock polarity of the GD32 firmware
 * library: in the receive mode the GPSI samples the data on the rising
 * edge of GPSI_PDCK if it is set, on the falling edge if not; in the
 * transmit mode the bit has the same meaning for the receiver of the data.
 */

struct gpsi_config_s
{
  uint8_t  dir;      /* GPSI_DIR_RX or GPSI_DIR_TX */
  uint8_t  width;    /* GPSI_WIDTH_8 or GPSI_WIDTH_16 */
  uint8_t  sig;      /* GPSI_SIG_* */
  uint8_t  flags;    /* GPSI_FLAG_* */
  uint32_t timeout;  /* Milliseconds a read() or write() waits for the
                      * master, 0 to wait without limit */
};

struct gpsi_status_s
{
  uint32_t fifo;     /* GPSI_FIFO_* */
  uint32_t errors;   /* Overruns (receive) or underruns (transmit) since
                      * the device was opened */
  uint32_t last;     /* Bytes moved by the last read() or write() */
  uint8_t  busy;     /* 1 during a transfer */
};

#endif /* __ARCH_ARM_INCLUDE_GD32H7_GPSI_H */
