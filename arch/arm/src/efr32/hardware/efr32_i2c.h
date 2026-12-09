/****************************************************************************
 * arch/arm/src/efr32/hardware/efr32_i2c.h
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

#ifndef __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_I2C_H
#define __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_I2C_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include "hardware/efr32_memorymap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Register offsets *********************************************************/

#define EFR32_I2C_EN_OFFSET         0x0004  /* Enable */
#define EFR32_I2C_CTRL_OFFSET       0x0008  /* Control */
#define EFR32_I2C_CMD_OFFSET        0x000c  /* Command */
#define EFR32_I2C_STATE_OFFSET      0x0010  /* State */
#define EFR32_I2C_STATUS_OFFSET     0x0014  /* Status */
#define EFR32_I2C_CLKDIV_OFFSET     0x0018  /* Clock divider */
#define EFR32_I2C_RXDATA_OFFSET     0x0024  /* Receive buffer data */
#define EFR32_I2C_TXDATA_OFFSET     0x0034  /* Transmit buffer data */
#define EFR32_I2C_IF_OFFSET         0x003c  /* Interrupt flags */
#define EFR32_I2C_IEN_OFFSET        0x0040  /* Interrupt enables */

/* Register bit definitions *************************************************/

/* Enable */

#define I2C_EN_EN                   (1 << 0)

/* Control */

#define I2C_CTRL_CORERST            (1 << 0)  /* Reset the internal state */
#define I2C_CTRL_SLAVE              (1 << 1)  /* Addressable as follower */
#define I2C_CTRL_AUTOACK            (1 << 2)  /* Automatic ACK */
#define I2C_CTRL_AUTOSE             (1 << 3)  /* Automatic STOP when empty */
#define I2C_CTRL_AUTOSN             (1 << 4)  /* Automatic STOP on NACK */
#define I2C_CTRL_ARBDIS             (1 << 5)  /* Arbitration disable */
#define I2C_CTRL_GCAMEN             (1 << 6)  /* General call address match */
#define I2C_CTRL_TXBIL              (1 << 7)  /* TX buffer interrupt level */
#define I2C_CTRL_CLHR_SHIFT         (8)       /* Nlow:Nhigh 4:4, 6:3, 11:6 */
#define I2C_CTRL_CLHR_MASK          (0x3 << I2C_CTRL_CLHR_SHIFT)
#  define I2C_CTRL_CLHR_STANDARD    (0 << I2C_CTRL_CLHR_SHIFT)
#  define I2C_CTRL_CLHR_ASYMMETRIC  (1 << I2C_CTRL_CLHR_SHIFT)
#  define I2C_CTRL_CLHR_FAST        (2 << I2C_CTRL_CLHR_SHIFT)
#define I2C_CTRL_BITO_SHIFT         (12)      /* Bus idle timeout */
#define I2C_CTRL_BITO_MASK          (0x3 << I2C_CTRL_BITO_SHIFT)
#  define I2C_CTRL_BITO_OFF         (0 << I2C_CTRL_BITO_SHIFT)
#  define I2C_CTRL_BITO_40PCC       (1 << I2C_CTRL_BITO_SHIFT)
#  define I2C_CTRL_BITO_80PCC       (2 << I2C_CTRL_BITO_SHIFT)
#  define I2C_CTRL_BITO_160PCC      (3 << I2C_CTRL_BITO_SHIFT)
#define I2C_CTRL_GIBITO             (1 << 15) /* Go idle on bus idle timeout */
#define I2C_CTRL_CLTO_SHIFT         (16)      /* Clock low timeout */
#define I2C_CTRL_CLTO_MASK          (0x7 << I2C_CTRL_CLTO_SHIFT)
#  define I2C_CTRL_CLTO_OFF         (0 << I2C_CTRL_CLTO_SHIFT)
#  define I2C_CTRL_CLTO_40PCC       (1 << I2C_CTRL_CLTO_SHIFT)
#  define I2C_CTRL_CLTO_80PCC       (2 << I2C_CTRL_CLTO_SHIFT)
#  define I2C_CTRL_CLTO_160PCC      (3 << I2C_CTRL_CLTO_SHIFT)
#  define I2C_CTRL_CLTO_320PCC      (4 << I2C_CTRL_CLTO_SHIFT)
#  define I2C_CTRL_CLTO_1024PCC     (5 << I2C_CTRL_CLTO_SHIFT)
#define I2C_CTRL_SCLMONEN           (1 << 20) /* SCL monitor enable */
#define I2C_CTRL_SDAMONEN           (1 << 21) /* SDA monitor enable */

/* Command */

#define I2C_CMD_START               (1 << 0)  /* Send START condition */
#define I2C_CMD_STOP                (1 << 1)  /* Send STOP condition */
#define I2C_CMD_ACK                 (1 << 2)  /* Send ACK */
#define I2C_CMD_NACK                (1 << 3)  /* Send NACK */
#define I2C_CMD_CONT                (1 << 4)  /* Continue after a NACK */
#define I2C_CMD_ABORT               (1 << 5)  /* Abort transmission */
#define I2C_CMD_CLEARTX             (1 << 6)  /* Clear TX buffer */
#define I2C_CMD_CLEARPC             (1 << 7)  /* Clear pending commands */

/* State */

#define I2C_STATE_BUSY              (1 << 0)  /* Bus busy */
#define I2C_STATE_MASTER            (1 << 1)  /* Operating as leader */
#define I2C_STATE_TRANSMITTER       (1 << 2)  /* Operating as transmitter */
#define I2C_STATE_NACKED            (1 << 3)  /* NACK received */
#define I2C_STATE_BUSHOLD           (1 << 4)  /* Bus held by this module */
#define I2C_STATE_STATE_SHIFT       (5)       /* Transmission state */
#define I2C_STATE_STATE_MASK        (0x7 << I2C_STATE_STATE_SHIFT)
#  define I2C_STATE_STATE_IDLE      (0 << I2C_STATE_STATE_SHIFT)
#  define I2C_STATE_STATE_WAIT      (1 << I2C_STATE_STATE_SHIFT)
#  define I2C_STATE_STATE_START     (2 << I2C_STATE_STATE_SHIFT)
#  define I2C_STATE_STATE_ADDR      (3 << I2C_STATE_STATE_SHIFT)
#  define I2C_STATE_STATE_ADDRACK   (4 << I2C_STATE_STATE_SHIFT)
#  define I2C_STATE_STATE_DATA      (5 << I2C_STATE_STATE_SHIFT)
#  define I2C_STATE_STATE_DATAACK   (6 << I2C_STATE_STATE_SHIFT)

/* Status */

#define I2C_STATUS_PSTART           (1 << 0)  /* Pending START */
#define I2C_STATUS_PSTOP            (1 << 1)  /* Pending STOP */
#define I2C_STATUS_PACK             (1 << 2)  /* Pending ACK */
#define I2C_STATUS_PNACK            (1 << 3)  /* Pending NACK */
#define I2C_STATUS_PCONT            (1 << 4)  /* Pending continue */
#define I2C_STATUS_PABORT           (1 << 5)  /* Pending abort */
#define I2C_STATUS_TXC              (1 << 6)  /* TX complete */
#define I2C_STATUS_TXBL             (1 << 7)  /* TX buffer level */
#define I2C_STATUS_RXDATAV          (1 << 8)  /* RX data valid */
#define I2C_STATUS_RXFULL           (1 << 9)  /* RX FIFO full */
#define I2C_STATUS_TXBUFCNT_SHIFT   (10)      /* TX buffer count */
#define I2C_STATUS_TXBUFCNT_MASK    (0x3 << I2C_STATUS_TXBUFCNT_SHIFT)

/* Clock divider */

#define I2C_CLKDIV_DIV_SHIFT        (0)
#define I2C_CLKDIV_DIV_MASK         (0x1ff << I2C_CLKDIV_DIV_SHIFT)
#  define I2C_CLKDIV_DIV(n)         ((uint32_t)(n) << I2C_CLKDIV_DIV_SHIFT)
#define I2C_CLKDIV_DIV_MAX          511

/* Interrupt flags and enables */

#define I2C_INT_START               (1 << 0)  /* START condition sent */
#define I2C_INT_RSTART              (1 << 1)  /* Repeated START detected */
#define I2C_INT_ADDR                (1 << 2)  /* Address match */
#define I2C_INT_TXC                 (1 << 3)  /* Transfer completed */
#define I2C_INT_TXBL                (1 << 4)  /* TX buffer level */
#define I2C_INT_RXDATAV             (1 << 5)  /* RX data valid */
#define I2C_INT_ACK                 (1 << 6)  /* ACK received */
#define I2C_INT_NACK                (1 << 7)  /* NACK received */
#define I2C_INT_MSTOP               (1 << 8)  /* Leader STOP condition */
#define I2C_INT_ARBLOST             (1 << 9)  /* Arbitration lost */
#define I2C_INT_BUSERR              (1 << 10) /* Bus error */
#define I2C_INT_BUSHOLD             (1 << 11) /* Bus held */
#define I2C_INT_TXOF                (1 << 12) /* TX buffer overflow */
#define I2C_INT_RXUF                (1 << 13) /* RX buffer underflow */
#define I2C_INT_BITO                (1 << 14) /* Bus idle timeout */
#define I2C_INT_CLTO                (1 << 15) /* Clock low timeout */
#define I2C_INT_SSTOP               (1 << 16) /* Follower STOP condition */
#define I2C_INT_RXFULL              (1 << 17) /* RX buffer full */
#define I2C_INT_CLERR               (1 << 18) /* Clock low error */
#define I2C_INT_SCLERR              (1 << 19) /* SCL monitor error */
#define I2C_INT_SDAERR              (1 << 20) /* SDA monitor error */
#define I2C_INT_ALL                 (0x001fffff)

#endif /* __ARCH_ARM_SRC_EFR32_HARDWARE_EFR32_I2C_H */
