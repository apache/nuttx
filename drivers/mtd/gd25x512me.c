/****************************************************************************
 * drivers/mtd/gd25x512me.c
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

/* Driver for the GigaDevice GD25X512ME, a 3 V 512 Mbit octal SPI NOR flash.
 *
 * The flash stays in its SPI protocol: the instruction goes on one line, and
 * the address and the data of a read or a program on eight lines (1-8-8).
 * No configuration register is written, so the flash answers the same way
 * after a reset of the MCU alone, and a boot loader still finds it in its
 * default state.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mtd/mtd.h>
#include <nuttx/signal.h>
#include <nuttx/spi/qspi.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Commands *****************************************************************/

#define GD25X_WREN              0x06  /* Write enable */
#define GD25X_RDSR              0x05  /* Read status register */
#define GD25X_RDID              0x9f  /* Read identification */
#define GD25X_READ              0xcc  /* Octal I/O fast read, 4-byte address */
#define GD25X_PP                0x8e  /* Octal page program, 4-byte address */
#define GD25X_SE                0x21  /* Erase 4 KB, 4-byte address */
#define GD25X_BE                0xdc  /* Erase 64 KB, 4-byte address */
#define GD25X_CE                0x60  /* Chip erase */

/* Dummy cycles of GD25X_READ: the default of the configuration register */

#define GD25X_READ_DUMMY        16

/* Status register **********************************************************/

#define GD25X_SR_WIP            (1 << 0)
#define GD25X_SR_WEL            (1 << 1)

/* Identification ***********************************************************/

#define GD25X_MANUFACTURER      0xc8
#define GD25X_MEMORY_TYPE       0x48
#define GD25X_CAPACITY          0x1a

/* Geometry *****************************************************************/

#define GD25X_PAGE_SHIFT        8
#define GD25X_PAGE_SIZE         (1 << GD25X_PAGE_SHIFT)
#define GD25X_SECTOR_SHIFT      12
#define GD25X_SECTOR_SIZE       (1 << GD25X_SECTOR_SHIFT)
#define GD25X_BLOCK_SIZE        (64 * 1024)
#define GD25X_BLOCK_SECTORS     (GD25X_BLOCK_SIZE / GD25X_SECTOR_SIZE)
#define GD25X_NSECTORS          16384
#define GD25X_NPAGES            (GD25X_FLASH_SIZE / GD25X_PAGE_SIZE)
#define GD25X_FLASH_SIZE        (GD25X_SECTOR_SIZE * GD25X_NSECTORS)
#define GD25X_ERASED_STATE      0xff

/* Longest times ************************************************************/

#define GD25X_PROGRAM_MS        40
#define GD25X_SECTOR_ERASE_MS   400
#define GD25X_BLOCK_ERASE_MS    1000
#define GD25X_CHIP_ERASE_MS     460000

/* Time between two reads of the status register during an erase */

#define GD25X_ERASE_POLL_US     1000

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct gd25x_dev_s
{
  struct mtd_dev_s mtd;         /* MTD interface, must be first */
  FAR struct qspi_dev_s *qspi;  /* QSPI interface of the flash */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd25x_lock
 ****************************************************************************/

static int gd25x_lock(FAR struct gd25x_dev_s *priv)
{
  int ret;

  ret = QSPI_LOCK(priv->qspi, true);
  if (ret < 0)
    {
      return ret;
    }

  QSPI_SETMODE(priv->qspi, CONFIG_GD25X512ME_QSPIMODE);
  QSPI_SETBITS(priv->qspi, 8);
  QSPI_SETFREQUENCY(priv->qspi, CONFIG_GD25X512ME_QSPI_FREQUENCY);
  return OK;
}

/****************************************************************************
 * Name: gd25x_unlock
 ****************************************************************************/

static void gd25x_unlock(FAR struct gd25x_dev_s *priv)
{
  QSPI_LOCK(priv->qspi, false);
}

/****************************************************************************
 * Name: gd25x_command
 *
 * Description:
 *   Send an instruction on one line, with an address if 'addrlen' is not
 *   zero and reading 'buflen' bytes if it is not zero.
 *
 ****************************************************************************/

static int gd25x_command(FAR struct gd25x_dev_s *priv, uint8_t cmd,
                         uint32_t addr, uint8_t addrlen,
                         FAR uint8_t *buffer, size_t buflen)
{
  struct qspi_cmdinfo_s info;

  info.flags   = (addrlen > 0 ? QSPICMD_ADDRESS : 0) |
                 (buflen > 0 ? QSPICMD_READDATA : 0);
  info.addrlen = addrlen;
  info.cmd     = cmd;
  info.buflen  = buflen;
  info.addr    = addr;
  info.buffer  = buffer;

  return QSPI_COMMAND(priv->qspi, &info);
}

/****************************************************************************
 * Name: gd25x_wait_ready
 *
 * Description:
 *   Wait for the end of a program or an erase.  An erase is long, so the
 *   CPU is released between two reads of the status register.
 *
 ****************************************************************************/

static int gd25x_wait_ready(FAR struct gd25x_dev_s *priv, uint32_t timeout,
                            bool erase)
{
  clock_t start = clock_systime_ticks();
  uint8_t status;
  bool late;
  int ret;

  for (; ; )
    {
      late = clock_systime_ticks() - start > MSEC2TICK(timeout) + 1;

      ret = gd25x_command(priv, GD25X_RDSR, 0, 0, &status, 1);
      if (ret < 0)
        {
          return ret;
        }

      if ((status & GD25X_SR_WIP) == 0)
        {
          return OK;
        }

      if (late)
        {
          ferr("ERROR: still busy after %" PRIu32 " ms\n", timeout);
          return -ETIMEDOUT;
        }

      if (erase)
        {
          nxsig_usleep(GD25X_ERASE_POLL_US);
        }
    }
}

/****************************************************************************
 * Name: gd25x_write_enable
 ****************************************************************************/

static int gd25x_write_enable(FAR struct gd25x_dev_s *priv)
{
  uint8_t status;
  int ret;

  ret = gd25x_command(priv, GD25X_WREN, 0, 0, NULL, 0);
  if (ret < 0)
    {
      return ret;
    }

  ret = gd25x_command(priv, GD25X_RDSR, 0, 0, &status, 1);
  if (ret < 0)
    {
      return ret;
    }

  return (status & GD25X_SR_WEL) != 0 ? OK : -EIO;
}

/****************************************************************************
 * Name: gd25x_read_id
 ****************************************************************************/

static int gd25x_read_id(FAR struct gd25x_dev_s *priv)
{
  uint8_t id[3];
  int ret;

  ret = gd25x_command(priv, GD25X_RDID, 0, 0, id, sizeof(id));
  if (ret < 0)
    {
      return ret;
    }

  finfo("ID: %02x %02x %02x\n", id[0], id[1], id[2]);

  if (id[0] != GD25X_MANUFACTURER || id[1] != GD25X_MEMORY_TYPE ||
      id[2] != GD25X_CAPACITY)
    {
      ferr("ERROR: unknown ID %02x %02x %02x\n", id[0], id[1], id[2]);
      return -ENODEV;
    }

  return OK;
}

/****************************************************************************
 * Name: gd25x_program
 *
 * Description:
 *   Program up to one page.  The range must not cross a page boundary.
 *
 ****************************************************************************/

static int gd25x_program(FAR struct gd25x_dev_s *priv, uint32_t addr,
                         FAR const uint8_t *buffer, size_t buflen)
{
  struct qspi_meminfo_s mem;
  int ret;

  ret = gd25x_write_enable(priv);
  if (ret < 0)
    {
      return ret;
    }

  mem.flags   = QSPIMEM_WRITE | QSPIMEM_OCTALIO;
  mem.addrlen = 4;
  mem.dummies = 0;
  mem.cmd     = GD25X_PP;
  mem.buflen  = buflen;
  mem.addr    = addr;
  mem.key     = 0;
  mem.buffer  = (FAR void *)buffer;

  ret = QSPI_MEMORY(priv->qspi, &mem);
  return ret < 0 ? ret : gd25x_wait_ready(priv, GD25X_PROGRAM_MS, false);
}

/****************************************************************************
 * Name: gd25x_erase
 ****************************************************************************/

static int gd25x_erase(FAR struct mtd_dev_s *dev, off_t startblock,
                       size_t nblocks)
{
  FAR struct gd25x_dev_s *priv = (FAR struct gd25x_dev_s *)dev;
  off_t block = startblock;
  size_t left = nblocks;
  size_t count;
  bool large;
  int ret;

  if (startblock < 0 || startblock > GD25X_NSECTORS ||
      nblocks > GD25X_NSECTORS - startblock)
    {
      return -EINVAL;
    }

  ret = gd25x_lock(priv);
  if (ret < 0)
    {
      return ret;
    }

  while (left > 0)
    {
      /* A whole block of 64 KB takes much less time than its sectors */

      large = left >= GD25X_BLOCK_SECTORS &&
              block % GD25X_BLOCK_SECTORS == 0;
      count = large ? GD25X_BLOCK_SECTORS : 1;

      ret = gd25x_write_enable(priv);
      if (ret < 0)
        {
          break;
        }

      ret = gd25x_command(priv, large ? GD25X_BE : GD25X_SE,
                          block << GD25X_SECTOR_SHIFT, 4, NULL, 0);
      if (ret < 0)
        {
          break;
        }

      ret = gd25x_wait_ready(priv, large ? GD25X_BLOCK_ERASE_MS :
                             GD25X_SECTOR_ERASE_MS, true);
      if (ret < 0)
        {
          break;
        }

      block += count;
      left  -= count;
    }

  gd25x_unlock(priv);
  return ret < 0 ? ret : (int)nblocks;
}

/****************************************************************************
 * Name: gd25x_read
 ****************************************************************************/

static ssize_t gd25x_read(FAR struct mtd_dev_s *dev, off_t offset,
                          size_t nbytes, FAR uint8_t *buffer)
{
  FAR struct gd25x_dev_s *priv = (FAR struct gd25x_dev_s *)dev;
  struct qspi_meminfo_s mem;
  int ret;

  if (offset < 0 || offset > GD25X_FLASH_SIZE ||
      nbytes > GD25X_FLASH_SIZE - offset)
    {
      return -EINVAL;
    }

  if (nbytes == 0)
    {
      return 0;
    }

  ret = gd25x_lock(priv);
  if (ret < 0)
    {
      return ret;
    }

  mem.flags   = QSPIMEM_READ | QSPIMEM_OCTALIO;
  mem.addrlen = 4;
  mem.dummies = GD25X_READ_DUMMY;
  mem.cmd     = GD25X_READ;
  mem.buflen  = nbytes;
  mem.addr    = offset;
  mem.key     = 0;
  mem.buffer  = buffer;

  ret = QSPI_MEMORY(priv->qspi, &mem);

  gd25x_unlock(priv);
  return ret < 0 ? ret : (ssize_t)nbytes;
}

/****************************************************************************
 * Name: gd25x_bread
 ****************************************************************************/

static ssize_t gd25x_bread(FAR struct mtd_dev_s *dev, off_t startblock,
                           size_t nblocks, FAR uint8_t *buffer)
{
  ssize_t ret;

  if (startblock < 0 || startblock > GD25X_NPAGES ||
      nblocks > GD25X_NPAGES - startblock)
    {
      return -EINVAL;
    }

  ret = gd25x_read(dev, startblock << GD25X_PAGE_SHIFT,
                   nblocks << GD25X_PAGE_SHIFT, buffer);
  return ret < 0 ? ret : (ssize_t)nblocks;
}

/****************************************************************************
 * Name: gd25x_write
 *
 * Description:
 *   Program any range of erased bytes, page by page.
 *
 ****************************************************************************/

static ssize_t gd25x_write(FAR struct mtd_dev_s *dev, off_t offset,
                           size_t nbytes, FAR const uint8_t *buffer)
{
  FAR struct gd25x_dev_s *priv = (FAR struct gd25x_dev_s *)dev;
  size_t done;
  size_t chunk;
  int ret;

  if (offset < 0 || offset > GD25X_FLASH_SIZE ||
      nbytes > GD25X_FLASH_SIZE - offset)
    {
      return -EINVAL;
    }

  ret = gd25x_lock(priv);
  if (ret < 0)
    {
      return ret;
    }

  for (done = 0; done < nbytes; done += chunk)
    {
      chunk = GD25X_PAGE_SIZE - ((offset + done) & (GD25X_PAGE_SIZE - 1));
      if (chunk > nbytes - done)
        {
          chunk = nbytes - done;
        }

      ret = gd25x_program(priv, offset + done, buffer + done, chunk);
      if (ret < 0)
        {
          break;
        }
    }

  gd25x_unlock(priv);
  return ret < 0 ? ret : (ssize_t)nbytes;
}

/****************************************************************************
 * Name: gd25x_bwrite
 ****************************************************************************/

static ssize_t gd25x_bwrite(FAR struct mtd_dev_s *dev, off_t startblock,
                            size_t nblocks, FAR const uint8_t *buffer)
{
  ssize_t ret;

  if (startblock < 0 || startblock > GD25X_NPAGES ||
      nblocks > GD25X_NPAGES - startblock)
    {
      return -EINVAL;
    }

  ret = gd25x_write(dev, startblock << GD25X_PAGE_SHIFT,
                    nblocks << GD25X_PAGE_SHIFT, buffer);
  return ret < 0 ? ret : (ssize_t)nblocks;
}

/****************************************************************************
 * Name: gd25x_chip_erase
 ****************************************************************************/

static int gd25x_chip_erase(FAR struct gd25x_dev_s *priv)
{
  int ret;

  ret = gd25x_lock(priv);
  if (ret < 0)
    {
      return ret;
    }

  ret = gd25x_write_enable(priv);
  if (ret == OK)
    {
      ret = gd25x_command(priv, GD25X_CE, 0, 0, NULL, 0);
    }

  if (ret == OK)
    {
      ret = gd25x_wait_ready(priv, GD25X_CHIP_ERASE_MS, true);
    }

  gd25x_unlock(priv);
  return ret;
}

/****************************************************************************
 * Name: gd25x_ioctl
 ****************************************************************************/

static int gd25x_ioctl(FAR struct mtd_dev_s *dev, int cmd,
                       unsigned long arg)
{
  FAR struct gd25x_dev_s *priv = (FAR struct gd25x_dev_s *)dev;
  int ret = -EINVAL;

  switch (cmd)
    {
      case MTDIOC_GEOMETRY:
        {
          FAR struct mtd_geometry_s *geo =
            (FAR struct mtd_geometry_s *)((uintptr_t)arg);

          if (geo != NULL)
            {
              memset(geo, 0, sizeof(*geo));
              geo->blocksize    = GD25X_PAGE_SIZE;
              geo->erasesize    = GD25X_SECTOR_SIZE;
              geo->neraseblocks = GD25X_NSECTORS;
              strlcpy(geo->model, "GD25X512ME", sizeof(geo->model));
              ret = OK;
            }
        }
        break;

      case BIOC_PARTINFO:
        {
          FAR struct partition_info_s *info =
            (FAR struct partition_info_s *)((uintptr_t)arg);

          if (info != NULL)
            {
              info->numsectors  = GD25X_NPAGES;
              info->sectorsize  = GD25X_PAGE_SIZE;
              info->startsector = 0;
              info->parent[0]   = '\0';
              ret = OK;
            }
        }
        break;

      case MTDIOC_BULKERASE:
        ret = gd25x_chip_erase(priv);
        break;

      case MTDIOC_ERASESTATE:
        {
          FAR uint8_t *state = (FAR uint8_t *)((uintptr_t)arg);

          if (state != NULL)
            {
              *state = GD25X_ERASED_STATE;
              ret = OK;
            }
        }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd25x512me_initialize
 *
 * Description:
 *   Create an initialized MTD device for a GD25X512ME octal SPI NOR flash.
 *   The QSPI interface must support QSPIMEM_OCTALIO.
 *
 * Input Parameters:
 *   qspi - QSPI interface of the flash
 *
 * Returned Value:
 *   The MTD device on success; NULL if the flash is not found.
 *
 ****************************************************************************/

FAR struct mtd_dev_s *gd25x512me_initialize(FAR struct qspi_dev_s *qspi)
{
  FAR struct gd25x_dev_s *priv;
  int ret;

  DEBUGASSERT(qspi != NULL);

  priv = kmm_zalloc(sizeof(*priv));
  if (priv == NULL)
    {
      return NULL;
    }

  priv->mtd.erase  = gd25x_erase;
  priv->mtd.bread  = gd25x_bread;
  priv->mtd.bwrite = gd25x_bwrite;
  priv->mtd.read   = gd25x_read;
#ifdef CONFIG_MTD_BYTE_WRITE
  priv->mtd.write  = gd25x_write;
#endif
  priv->mtd.ioctl  = gd25x_ioctl;
  priv->mtd.name   = "gd25x512me";
  priv->qspi       = qspi;

  /* The MCU may have been reset in the middle of an erase */

  ret = gd25x_lock(priv);
  if (ret == OK)
    {
      ret = gd25x_wait_ready(priv, GD25X_BLOCK_ERASE_MS, true);
      if (ret == OK)
        {
          ret = gd25x_read_id(priv);
        }

      gd25x_unlock(priv);
    }

  if (ret < 0)
    {
      kmm_free(priv);
      return NULL;
    }

  return &priv->mtd;
}
