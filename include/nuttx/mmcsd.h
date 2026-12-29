/****************************************************************************
 * include/nuttx/mmcsd.h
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

#ifndef __INCLUDE_NUTTX_MMCSD_H
#define __INCLUDE_NUTTX_MMCSD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* mmcsd ioctl */

#define MMC_IOC_CMD             _MMCSDIOCWR(0x0000, struct mmc_ioc_cmd)
#define MMC_IOC_MULTI_CMD       _MMCSDIOCD(0x0001, _IOC_RDWR)

#define MMC_IOC_RPMB_AUTHKEY    _MMCSDIOCW(0x0002, struct mmc_ioc_rpmb_authkey)

#define MMC_IOC_MAX_BYTES       (512L * 1024)
#define MMC_IOC_MAX_CMDS        255
#define mmc_ioc_cmd_set_data(ic, ptr) (ic).data_ptr = (uint64_t)(unsigned long)(ptr)

/* RPMB operation result codes (JESD84-B51), struct rpmb_frame 'result'.
 * MMC_RPMB_RES_NO_AUTH_KEY is the only valid result until the auth key
 * has been programmed and cannot occur afterwards (Table 20), so it is
 * an exclusive "device is keyless" discriminator.
 */

#define MMC_RPMB_RES_OK             0x0000
#define MMC_RPMB_RES_AUTH_FAILURE   0x0002
#define MMC_RPMB_RES_COUNT_FAILURE  0x0003
#define MMC_RPMB_RES_WRITE_FAILURE  0x0005
#define MMC_RPMB_RES_NO_AUTH_KEY    0x0007

/* RPMB frame geometry (JESD84-B51): auth key / MAC length */

#define MMC_RPMB_KEY_LEN            32

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* rpmb request */

enum rpmb_op_type
{
  MMC_RPMB_WRITE_KEY = 0x01,
  MMC_RPMB_READ_CNT  = 0x02,
  MMC_RPMB_WRITE     = 0x03,
  MMC_RPMB_READ      = 0x04,

  /* For internal usage only, do not use it directly */

  MMC_RPMB_READ_RESP = 0x05
};

struct rpmb_frame
{
  uint8_t  stuff[196];
  uint8_t  key_mac[32];
  uint8_t  data[256];
  uint8_t  nonce[16];
  uint32_t write_counter;
  uint16_t addr;
  uint16_t block_count;
  uint16_t result;
  uint16_t req_resp;
};

struct mmc_ioc_cmd
{
  /* Direction of data: nonzero = write, zero = read.
   * Bit 31 selects 'Reliable Write' for RPMB.
   */

  int write_flag;

  /* Application-specific command.  true = precede with CMD55 */

  int is_acmd;

  uint32_t opcode;
  uint32_t arg;
  uint32_t response[4];  /* CMD response */
  unsigned int flags;
  unsigned int blksz;
  unsigned int blocks;

  /* Sleep at least postsleep_min_us useconds, and at most
   * postsleep_max_us useconds *after* issuing command.  Needed for
   * some read commands for which cards have no other way of indicating
   * they're ready for the next command (i.e. there is no equivalent of
   * a "busy" indicator for read operations).
   */

  unsigned int postsleep_min_us;
  unsigned int postsleep_max_us;

  /* Override driver-computed timeouts.  Note the difference in units! */

  unsigned int data_timeout_ns;
  unsigned int cmd_timeout_ms;

  /* For 64-bit machines, the next member, ``uint64_t data_ptr``, wants to
   * be 8-byte aligned.  Make sure this struct is the same size when
   * built for 32-bit.
   */

  uint32_t pad;

  /* DAT buffer */

  uint64_t data_ptr;
};

/* struct mmc_ioc_multi_cmd - multi command information
 * num_of_cmds: Number of commands to send. Must be equal to or less than
 * MMC_IOC_MAX_CMDS.
 * cmds: Array of commands with length equal to 'num_of_cmds'
 */

struct mmc_ioc_multi_cmd
{
  uint64_t num_of_cmds;
  struct mmc_ioc_cmd cmds[1];
};

/* Argument of MMC_IOC_RPMB_AUTHKEY: fixed-size JEDEC key material. */

struct mmc_ioc_rpmb_authkey
{
  uint8_t key[MMC_RPMB_KEY_LEN];
};

/****************************************************************************
 * Public Functions Definitions
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: mmcsd_slotinitialize
 *
 * Description:
 *   Initialize one slot for operation using the MMC/SD interface
 *
 * Input Parameters:
 *   minor - The MMC/SD minor device number.  The MMC/SD device will be
 *     registered as /dev/mmcsdN where N is the minor number
 *   dev - And instance of an MMC/SD interface.  The MMC/SD hardware should
 *     be initialized and ready to use.
 *
 ****************************************************************************/

struct sdio_dev_s; /* See nuttx/sdio.h */
int mmcsd_slotinitialize(int minor, FAR struct sdio_dev_s *dev);

/****************************************************************************
 * Name: mmcsd_spislotinitialize
 *
 * Description:
 *   Initialize one slot for operation using the SPI MMC/SD interface
 *
 * Input Parameters:
 *   minor - The MMC/SD minor device number.  The MMC/SD device will be
 *     registered as /dev/mmcsdN where N is the minor number
 *   slotno - The slot number to use.  This is only meaningful for
 *     architectures that support multiple MMC/SD slots. This value must be
 *     in the range {0, ..., CONFIG_MMCSD_NSLOTS}.
 *   spi - And instance of an SPI interface obtained by called the
 *     appropriate xyz_spibus_initialize() function for the MCU "xyz" with
 *     the appropriate port number.
 *
 ****************************************************************************/

struct spi_dev_s; /* See nuttx/spi/spi.h */
int mmcsd_spislotinitialize(int minor, int slotno,
                            FAR struct spi_dev_s *spi);

/****************************************************************************
 * Name: rpmbblk_initialize
 *
 * Description:
 *   Register an RPMB-backed block device: the eMMC RPMB partition exposed
 *   as a 512-byte-sector block device whose reads and writes are
 *   authenticated RPMB transactions.  The RPMB connection to rpmbdev is
 *   established lazily on the first open of the block device, so
 *   registration does not depend on the RPMB device having appeared yet.
 *
 * Input Parameters:
 *   blkdev  - block device node to register (e.g. "/dev/rpmbblk")
 *   rpmbdev - RPMB character device serving the MMC ioctl protocol
 *             (e.g. "/dev/rpmb")
 *
 ****************************************************************************/

int rpmbblk_initialize(FAR const char *blkdev, FAR const char *rpmbdev);

#if defined(__cplusplus)
}
#endif

#endif /* __INCLUDE_NUTTX_MMCSD_H */
