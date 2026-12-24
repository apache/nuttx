/****************************************************************************
 * arch/arm/include/gd32h7/mdio.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_MDIO_H
#define __ARCH_ARM_INCLUDE_GD32H7_MDIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* ioctl commands of the MDIO slave, /dev/mdio.
 *
 * The MDIO slave answers the IEEE 802.3 clause 45 frames (ST = 00) of an
 * MDIO host for one PHY address and one device address, as a CFP module
 * does.  The host first sends the register address in an address frame,
 * then writes or reads the register.  The data of a read frame has to be
 * in the transmit register a few MDC cycles after the address frame, too
 * early for an application, so the driver answers the reads from a table
 * of registers that the application fills with MDIOIOC_SETREG.  The
 * writes of the host go to the same table.
 *
 * read() returns the frames as struct mdio_frame_s, oldest first, for the
 * kinds of frame chosen with struct mdio_config_s events; poll() reports
 * POLLIN while some are queued.
 */

#define _MDIOIOCBASE         (0xa3)

#define _MDIOIOCVALID(c)     (_IOC_TYPE(c) == _MDIOIOCBASE)
#define _MDIOIOC(nr)         _IO(_MDIOIOCBASE, nr)
#define _MDIOIOCR(nr, t)     _IOR(_MDIOIOCBASE, nr, t)
#define _MDIOIOCW(nr, t)     _IOW(_MDIOIOCBASE, nr, t)
#define _MDIOIOCWR(nr, t)    _IOWR(_MDIOIOCBASE, nr, t)

/* Set the addresses the slave answers to, the timeout and the frames
 * queued for read(), and start answering.  The queue is emptied.
 * Argument: FAR const struct mdio_config_s *.
 */

#define MDIOIOC_CONFIGURE    _MDIOIOCW(1, struct mdio_config_s)

/* Write or read a register of the table.
 * Argument: FAR struct mdio_reg_s *.
 */

#define MDIOIOC_SETREG       _MDIOIOCW(2, struct mdio_reg_s)
#define MDIOIOC_GETREG       _MDIOIOCWR(3, struct mdio_reg_s)

/* Prepare the data of the next read frame, for a register outside the
 * table: the address frame event comes first, and the value has to be
 * written before the turnaround of the read frame.  Argument: uint16_t.
 */

#define MDIOIOC_SETTDATA     _MDIOIOCW(4, uint16_t)

/* The last frame received for this slave.
 * Argument: FAR struct mdio_frame_s *.
 */

#define MDIOIOC_GETFRAME     _MDIOIOCR(5, struct mdio_frame_s)

/* The PHY address the slave answers to, from the MDIO_A0-4 pins and the
 * software bits.  Argument: FAR uint8_t *.
 */

#define MDIOIOC_GETPHYADDR   _MDIOIOCR(6, uint8_t)

/* Read and clear the error flags (MDIO_STATUS_*).
 * Argument: FAR uint32_t *.
 */

#define MDIOIOC_GETSTATUS    _MDIOIOCR(7, uint32_t)

/* Frame kinds (struct mdio_frame_s type), the OP codes of clause 45 */

#define MDIO_FRAME_ADDRESS   0     /* Address frame: addr is the address */
#define MDIO_FRAME_WRITE     1     /* Write frame: data was written */
#define MDIO_FRAME_READINC   2     /* Post-read-increment: data was read */
#define MDIO_FRAME_READ      3     /* Read frame: data was read */
#define MDIO_FRAME_ERROR     4     /* Error: data holds MDIO_STATUS_* */

/* Frames queued for read() (struct mdio_config_s events) */

#define MDIO_EVENT(t)        (1 << (t))
#define MDIO_EVENT_ADDRESS   MDIO_EVENT(MDIO_FRAME_ADDRESS)
#define MDIO_EVENT_WRITE     MDIO_EVENT(MDIO_FRAME_WRITE)
#define MDIO_EVENT_READINC   MDIO_EVENT(MDIO_FRAME_READINC)
#define MDIO_EVENT_READ      MDIO_EVENT(MDIO_FRAME_READ)
#define MDIO_EVENT_ERROR     MDIO_EVENT(MDIO_FRAME_ERROR)

/* Error flags (MDIOIOC_GETSTATUS and MDIO_FRAME_ERROR) */

#define MDIO_STATUS_TANM     (1 << 8)  /* Wrong turnaround in a write */
#define MDIO_STATUS_TIMEOUT  (1 << 9)  /* No bit within the timeout */
#define MDIO_STATUS_UNDERRUN (1 << 10) /* Read with no data prepared */
#define MDIO_STATUS_OVERRUN  (1 << 11) /* Write data lost */
#define MDIO_STATUS_LOST     (1 << 15) /* Queue of read() full */

/* Device addresses (struct mdio_config_s devaddr) */

#define MDIO_DEVADDR_PMAPMD  1     /* PMA/PMD, the CFP one */
#define MDIO_DEVADDR_WIS     2
#define MDIO_DEVADDR_PCS     3
#define MDIO_DEVADDR_PHYXS   4
#define MDIO_DEVADDR_DTEXS   5

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct mdio_config_s
{
  uint8_t  phyaddr;   /* PHY address bits given by software */
  uint8_t  physel;    /* Bit n set: PHY address bit n from phyaddr; clear:
                       * from the MDIO_An pin */
  uint8_t  devaddr;   /* Device address, normally MDIO_DEVADDR_PMAPMD */
  bool     phy3bit;   /* 3-bit PHY address (the other bits ignored) */
  uint16_t timeout;   /* Bit timeout in PCLK1 cycles, 0 disables it */
  uint8_t  events;    /* MDIO_EVENT_* queued for read() */
};

struct mdio_reg_s
{
  uint16_t addr;      /* Register address */
  uint16_t value;     /* Register value */
};

struct mdio_frame_s
{
  uint8_t  type;      /* MDIO_FRAME_* */
  uint8_t  phyaddr;   /* PHY address of the frame */
  uint8_t  devaddr;   /* Device address of the frame */
  uint8_t  reserved;
  uint16_t addr;      /* Register address */
  uint16_t data;      /* Data written or read, or MDIO_STATUS_* */
};

#endif /* __ARCH_ARM_INCLUDE_GD32H7_MDIO_H */
