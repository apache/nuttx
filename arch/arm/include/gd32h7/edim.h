/****************************************************************************
 * arch/arm/include/gd32h7/edim.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_EDIM_H
#define __ARCH_ARM_INCLUDE_GD32H7_EDIM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>
#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The encoder interface module (EDIM) of the GD32H77x/78x is the master of
 * an absolute encoder: A-format, T-format (Tamagawa), EnDat 2.2 or BiSS-C,
 * on one of two pin groups.  EDIMIOC_SETUP selects the protocol, then each
 * transaction ioctl runs one exchange with the encoder by polling and
 * gives back the data registers and the status register of the protocol.
 * HIPERFACE DSL is not supported.
 */

#define _EDIMIOCBASE      (0xa7)

#define _EDIMIOCVALID(c)  (_IOC_TYPE(c)==_EDIMIOCBASE)
#define _EDIMIOC(nr)      _IO(_EDIMIOCBASE,nr)
#define _EDIMIOCR(nr,t)   _IOR(_EDIMIOCBASE,nr,t)
#define _EDIMIOCW(nr,t)   _IOW(_EDIMIOCBASE,nr,t)
#define _EDIMIOCWR(nr,t)  _IOWR(_EDIMIOCBASE,nr,t)

/* Select and configure the protocol, and connect it to a pin group
 *
 * struct edim_setup_s *, of which clock is set on return
 * return -EINVAL on a bad field or baud rate, -ENODEV if the board has no
 * pins for the group
 */

#define EDIMIOC_SETUP      _EDIMIOCWR(0x0001, struct edim_setup_s)

/* Read the position: one position frame, then the data registers
 *
 * struct edim_xfer_s *: in slave (A-format: EDIM_SLAVE_ALL for all the
 * encoders of the bus) and timeout; out status, ndata and data
 * return -ETIMEDOUT if the frame did not end
 */

#define EDIMIOC_POSITION   _EDIMIOCWR(0x0002, struct edim_xfer_s)

/* Read or write a register (EEPROM) of the encoder
 *
 * struct edim_xfer_s *: in slave, write, addr, size and data; out status,
 * ndata and data.  A-format: addr is the EEPROM address, data[0] the
 * 16-bit value.  T-format: addr is the EEPROM address, data[0] the 8-bit
 * value.  EnDat: addr is the MRS code of the memory area, data[0] the
 * parameter address and data[1] the value to write.  BiSS-C: addr is the
 * register address, size the number of bytes (1 to 64) and data[] the
 * bytes, four per word with the first one in the low byte.
 */

#define EDIMIOC_REGACCESS  _EDIMIOCWR(0x0003, struct edim_xfer_s)

/* Run a control operation
 *
 * struct edim_xfer_s *: in op (EDIM_CTRL_*), slave and timeout; out
 * status.  A-format: EDIM_CTRL_RESET_STATUS, EDIM_CTRL_RESET_POS,
 * EDIM_CTRL_RESET_TURNS, EDIM_CTRL_SET_ADDRESS.  T-format:
 * EDIM_CTRL_RESET_STATUS, EDIM_CTRL_RESET_POS, EDIM_CTRL_RESET_TURNS.
 * EnDat: EDIM_CTRL_RESET_STATUS.  BiSS-C: EDIM_CTRL_BISS_*, with slave
 * the value written to the first register data word.
 */

#define EDIMIOC_CONTROL    _EDIMIOCWR(0x0004, struct edim_xfer_s)

/* Run a raw command and read the data registers
 *
 * struct edim_xfer_s *: in cmd, arg and timeout; out status, ndata and
 * data.  A-format: cmd is the CMD register (slave address in bits 0-2,
 * command code in bits 3-7) and arg, if not zero, is written to the EEPROM
 * register (EDIM_AFMT_EEPROM_* commands) or to the IDCODE register (ID
 * write commands).  T-format: cmd is the command code of the DATAID
 * register and arg the EEPROM register.  EnDat: cmd is the CMD register
 * (mode command in bits 24-29, address in bits 16-23, parameter in bits
 * 0-15).  BiSS-C: cmd is the frame type (bits 1-3 of CCFG2, EDIM_BISS_*).
 */

#define EDIMIOC_RAW        _EDIMIOCWR(0x0005, struct edim_xfer_s)

/* Get the status register of the protocol, without clearing it
 *
 * uint32_t *
 */

#define EDIMIOC_GETSTATUS  _EDIMIOCR(0x0006, uint32_t)

/* Stop the protocol: clock off, pin group not connected */

#define EDIMIOC_STOP       _EDIMIOC(0x0007)

/* Protocols (edim_setup_s::proto) */

#define EDIM_PROTO_AFMT    0   /* A-format */
#define EDIM_PROTO_TFMT    1   /* T-format (Tamagawa) */
#define EDIM_PROTO_ENDAT   2   /* EnDat 2.2 */
#define EDIM_PROTO_BISS    3   /* BiSS-C */

/* BiSS-C CRC (edim_setup_s::crcpoly): 0 for none, the width of one of the
 * predefined polynomials (3: 0x0b, 4: 0x13, 5: 0x25, 6: 0x43, 7: 0x89,
 * 8: 0x12f, 16: 0x190d9), or EDIM_BISS_CRC_CUSTOM() of the low 8 bits of
 * a custom polynomial of up to 8 bits.
 */

#define EDIM_BISS_CRC_CUSTOM(p) (0x8000 | ((p) & 0xff))

/* Slave for the A-format broadcast commands (edim_xfer_s::slave) */

#define EDIM_SLAVE_ALL     0xff

/* Control operations (edim_xfer_s::op) */

#define EDIM_CTRL_RESET_STATUS      0  /* Clear the errors */
#define EDIM_CTRL_RESET_POS         1  /* Reset the single-turn position */
#define EDIM_CTRL_RESET_TURNS       2  /* Reset the multi-turn count */
#define EDIM_CTRL_SET_ADDRESS       3  /* A-format: set the address */
#define EDIM_CTRL_BISS_PD_ACTIVE    4  /* Command 0, IDA checked */
#define EDIM_CTRL_BISS_CC_STOP      5  /* Command 1, IDA checked */
#define EDIM_CTRL_BISS_ALL_PD_STOP  6  /* Command 0, always executed */
#define EDIM_CTRL_BISS_ALL_CC_ACT   7  /* Command 1, always executed */

/* BiSS-C frame types for EDIMIOC_RAW (edim_xfer_s::cmd) */

#define EDIM_BISS_DATA_CDM1         1  /* Data frame, CDM = 1 */
#define EDIM_BISS_DATA_CDM0         2  /* Data frame, CDM = 0 */
#define EDIM_BISS_DATA_CDSINV       3  /* Data frame, CDM = not CDS */
#define EDIM_BISS_CTRL              4  /* Control frame */
#define EDIM_BISS_CTRL_REDUCED      7  /* Reduced control frame */

/* Data words of edim_xfer_s */

#define EDIM_MAXDATA       24

/****************************************************************************
 * Public Types
 ****************************************************************************/

struct edim_setup_s
{
  uint8_t  proto;     /* EDIM_PROTO_* */
  uint8_t  group;     /* Pin group, 0 or 1 */
  uint8_t  nslaves;   /* A-format and BiSS-C: encoders on the bus, 1-8 */
  uint8_t  datalen;   /* EnDat: bits of the position, 1-63.  BiSS-C: bits
                       * of the process data of each slave, 1-64 */
  uint32_t baud;      /* A-format: 2500000, 4000000, 6670000, 8000000 or
                       * 16000000.  EnDat: TCLK of 16670000, 8330000,
                       * 4160000, 2000000, 1000000, 200000 or 100000.
                       * BiSS-C: MA clock in Hz.  T-format: ignored, the
                       * rate is 2.5 Mbit/s */
  uint8_t  t2;        /* A-format: T2 time factor, 0-255 */
  uint8_t  recovery;  /* EnDat: recovery time III code, 0-7 */
  uint8_t  filter;    /* EnDat: input filter code, 0-7 */
  uint8_t  reserved;
  uint16_t crcpoly;   /* BiSS-C: CRC of the process data, see above */
  uint16_t crcinit;   /* BiSS-C: initial value of the CRC */
  uint32_t clock;     /* Out: kernel clock of the protocol in Hz (APB1 for
                       * BiSS-C).  The baud rates assume 80 MHz for the
                       * A-format and the T-format and 100 MHz for EnDat,
                       * and scale with it */
};

struct edim_xfer_s
{
  uint8_t  slave;     /* Slave index, 0-7, or EDIM_SLAVE_ALL */
  uint8_t  op;        /* EDIMIOC_CONTROL: EDIM_CTRL_* */
  uint8_t  write;     /* EDIMIOC_REGACCESS: 1 to write */
  uint8_t  size;      /* EDIMIOC_REGACCESS (BiSS-C): bytes, 1-64 */
  uint32_t addr;      /* EDIMIOC_REGACCESS: address */
  uint32_t cmd;       /* EDIMIOC_RAW: command */
  uint32_t arg;       /* EDIMIOC_RAW: argument */
  uint32_t timeout;   /* Milliseconds, 0 for CONFIG_GD32H7_EDIM_TIMEOUT */
  uint32_t status;    /* Out: status register at the end.  The driver
                       * clears its flags before each exchange */
  uint32_t ndata;     /* Out: words in data */

  /* In: the values of EDIMIOC_REGACCESS.  Out: A-format 3 words per slave
   * (ENCRDATA0-2), T-format and EnDat RDATA0-3, BiSS-C 2 words per slave
   * (SnDATA0-1) or the register bytes read (four per word).
   */

  uint32_t data[EDIM_MAXDATA];
};

#endif /* __ARCH_ARM_INCLUDE_GD32H7_EDIM_H */
