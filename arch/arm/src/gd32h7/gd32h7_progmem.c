/****************************************************************************
 * arch/arm/src/gd32h7/gd32h7_progmem.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/irq.h>
#include <nuttx/mtd/mtd.h>
#include <nuttx/mutex.h>
#include <nuttx/progmem.h>

#include "arm_internal.h"
#include "hardware/gd32h7_fmc.h"
#include "hardware/gd32h7_memorymap.h"
#include "gd32h7_progmem.h"

#if defined(CONFIG_GD32H7_PROGMEM) || defined(CONFIG_GD32H7_ECNVM_MTD) || \
    defined(CONFIG_GD32H7_OTP)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The progmem region is either the end of the code flash (CNVM) or the
 * start of the extended flash (ECNVM) of the GD32H77x/78x.
 *
 * The CNVM is erased in 64 KB sectors and programmed 256 bits at a time,
 * with four doubleword stores, and an erased CNVM reads 0x00.  The CPU
 * fetches its code from the same flash and stops while an erase or a
 * program operation is in progress.
 *
 * In the ECNVM the region is in the first data area (DECNVM0 in the
 * GigaDevice firmware library, 1 MB on the P parts and 3 MB on the W
 * parts), outside of the banks that can hold the copy of the CNVM
 * described below.  The ECNVM is erased in 4 KB pages and programmed 64
 * bits at a time, and an erased ECNVM reads 0xff.
 *
 * With the progmem region in the CNVM, gd32h7_ecnvm_initialize() gives the
 * start of the same data area as an MTD device (CONFIG_GD32H7_ECNVM_MTD).
 * Both share the lock of the flash controller with the OTP (gd32h7_otp.c).
 *
 * The data integrity enhancement (option bytes NVMC_OBREPCTL, on from the
 * factory) keeps a copy of the first (DIESZ + 1) sectors of the CNVM in the
 * extended flash (ECNVM), and a power-on reset writes the copy over the
 * CNVM sectors that differ from it.  Programming the CNVM also programs the
 * copy, but erasing a CNVM sector does not erase its copy: the copy is
 * erased here as well, or the next power-on would restore the old data.
 * The address of the copy was measured on a GD32H779IWK: 0x08700000 plus
 * the offset in the CNVM, or 0x08500000 with the SWAP option byte.  On the
 * other parts a sector inside the copied area is not erased.
 */

/* Erase and program of the CNVM or of the ECNVM.  Without them the file only
 * gives the lock of the flash controller to the OTP (gd32h7_otp.c).
 */

#if defined(CONFIG_GD32H7_PROGMEM) || defined(CONFIG_GD32H7_ECNVM_MTD)
#  define NVMC_FLASH
#endif

#define CNVM_BASE           GD32H7_FLASH_BASE
#define ECNVM_BASE          (CNVM_BASE + 0x00200000)
#define SECTOR_SIZE         (64 * 1024)
#define ECNVM_PAGE_SIZE     (4 * 1024)

#define ERASED_CNVM         0x00
#define ERASED_ECNVM        0xffffffff

#define CNVM_PROG_SIZE      32
#define ECNVM_PROG_SIZE     8

#ifdef CONFIG_GD32H7_FLASH_CONFIG_W
#  define ECNVM_DATA_SIZE   (3 * 1024 * 1024)
#else
#  define ECNVM_DATA_SIZE   (1024 * 1024)
#endif

#ifdef CONFIG_GD32H7_PROGMEM
#define PROGMEM_SIZE        CONFIG_GD32H7_PROGMEM_SIZE

#ifdef CONFIG_GD32H7_PROGMEM_ECNVM
#  define PROGMEM_BASE      ECNVM_BASE
#  define BLOCK_SIZE        ECNVM_PAGE_SIZE
#  define PROG_SIZE         ECNVM_PROG_SIZE
#  define ERASED_STATE      0xff
#  define PROGMEM_MAX       ECNVM_DATA_SIZE
#else
#  define PROGMEM_BASE      (CNVM_BASE + GD32H7_CNVM_SIZE - PROGMEM_SIZE)
#  define BLOCK_SIZE        SECTOR_SIZE
#  define PROG_SIZE         CNVM_PROG_SIZE
#  define ERASED_STATE      ERASED_CNVM
#  define PROGMEM_MAX       GD32H7_CNVM_SIZE
#endif

#define PROGMEM_NBLOCKS     (PROGMEM_SIZE / BLOCK_SIZE)
#define PROGMEM_NPAGES      (PROGMEM_SIZE / PROG_SIZE)

#if (PROGMEM_SIZE % BLOCK_SIZE) != 0 || PROGMEM_SIZE == 0
#  error "CONFIG_GD32H7_PROGMEM_SIZE must be a multiple of the erase block"
#endif

#if PROGMEM_SIZE > PROGMEM_MAX
#  error "CONFIG_GD32H7_PROGMEM_SIZE is larger than the flash area"
#endif
#endif /* CONFIG_GD32H7_PROGMEM */

#ifdef CONFIG_GD32H7_ECNVM_MTD
#  define ECNVM_MTD_SIZE    CONFIG_GD32H7_ECNVM_MTD_SIZE

#  if (ECNVM_MTD_SIZE % ECNVM_PAGE_SIZE) != 0 || ECNVM_MTD_SIZE == 0
#    error "CONFIG_GD32H7_ECNVM_MTD_SIZE must be a multiple of 4 KB"
#  endif

#  if ECNVM_MTD_SIZE > ECNVM_DATA_SIZE
#    error "CONFIG_GD32H7_ECNVM_MTD_SIZE is larger than the ECNVM data area"
#  endif
#endif

#if defined(CONFIG_GD32H7_FLASH_CONFIG_W) && \
    defined(CONFIG_GD32H7_PROGMEM_CNVM)
#  define DIE_COPY_BANK0    0x08700000
#  define DIE_COPY_BANK1    0x08500000
#endif

#define NVMC_STAT_ERRORS    (NVMC_CNVM_STAT_WPERR | NVMC_CNVM_STAT_PGSERR | \
                             NVMC_CNVM_STAT_RPERR | NVMC_CNVM_STAT_RSERR)
#define ECNVM_STAT_ERRORS   (NVMC_ECNVM_STAT_WPERR | \
                             NVMC_ECNVM_STAT_PGSERR | \
                             NVMC_ECNVM_STAT_RPERR | NVMC_ECNVM_STAT_RSERR)

/* Polls of the busy flags.  The longest operation is the erase of a sector
 * of the ECNVM, up to 6 s.
 */

#define BUSY_TIMEOUT        0x40000000
#define BUSY_RISE           0xff

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_GD32H7_ECNVM_MTD
static int     ecnvm_erase(FAR struct mtd_dev_s *dev, off_t startblock,
                           size_t nblocks);
static ssize_t ecnvm_bread(FAR struct mtd_dev_s *dev, off_t startblock,
                           size_t nblocks, FAR uint8_t *buffer);
static ssize_t ecnvm_bwrite(FAR struct mtd_dev_s *dev, off_t startblock,
                            size_t nblocks, FAR const uint8_t *buffer);
static ssize_t ecnvm_read(FAR struct mtd_dev_s *dev, off_t offset,
                          size_t nbytes, FAR uint8_t *buffer);
static int     ecnvm_ioctl(FAR struct mtd_dev_s *dev, int cmd,
                           unsigned long arg);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static mutex_t g_progmem_lock = NXMUTEX_INITIALIZER;

#ifdef CONFIG_GD32H7_ECNVM_MTD
static struct mtd_dev_s g_ecnvm_mtd =
{
  .erase  = ecnvm_erase,
  .bread  = ecnvm_bread,
  .bwrite = ecnvm_bwrite,
  .read   = ecnvm_read,
  .ioctl  = ecnvm_ioctl,
  .name   = "ecnvm",
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32_nvmc_idle
 *
 * Description:
 *   Wait until the CNVM and the ECNVM are idle (programming the copied area
 *   of the CNVM also programs the ECNVM) and return -EIO on an error flag.
 *
 ****************************************************************************/

static int gd32_nvmc_idle(void)
{
  uint32_t timeout = BUSY_TIMEOUT;

  while (((getreg32(GD32H7_NVMC_CNVM_STAT) |
           getreg32(GD32H7_NVMC_ECNVM_STAT)) & NVMC_CNVM_STAT_BUSY) != 0)
    {
      if (--timeout == 0)
        {
          return -ETIMEDOUT;
        }
    }

  if ((getreg32(GD32H7_NVMC_CNVM_STAT) & NVMC_STAT_ERRORS) != 0 ||
      (getreg32(GD32H7_NVMC_ECNVM_STAT) & ECNVM_STAT_ERRORS) != 0)
    {
      return -EIO;
    }

  return OK;
}

#ifdef NVMC_FLASH
/****************************************************************************
 * Name: gd32_nvmc_wait
 *
 * Description:
 *   Wait for the end of an operation of the CNVM (stat is
 *   GD32H7_NVMC_CNVM_STAT) or of the ECNVM (GD32H7_NVMC_ECNVM_STAT).  The
 *   busy flag rises a few cycles after the start of the operation.
 *
 ****************************************************************************/

static int gd32_nvmc_wait(uint32_t stat)
{
  uint32_t n;

  for (n = 0; (getreg32(stat) & NVMC_CNVM_STAT_BUSY) == 0 && n < BUSY_RISE;
       n++)
    {
    }

  return gd32_nvmc_idle();
}
#endif

/****************************************************************************
 * Name: gd32_nvmc_unlock / gd32_nvmc_lock
 ****************************************************************************/

static int gd32_nvmc_unlock(void)
{
  if ((getreg32(GD32H7_NVMC_CNVM_CTL) & NVMC_CNVM_CTL_LK) != 0)
    {
      putreg32(NVMC_UNLOCK_KEY0, GD32H7_NVMC_CNVM_KEY);
      putreg32(NVMC_UNLOCK_KEY1, GD32H7_NVMC_CNVM_KEY);
    }

  if ((getreg32(GD32H7_NVMC_ECNVM_CTL) & NVMC_ECNVM_CTL_LK) != 0)
    {
      putreg32(NVMC_UNLOCK_KEY0, GD32H7_NVMC_ECNVM_KEY);
      putreg32(NVMC_UNLOCK_KEY1, GD32H7_NVMC_ECNVM_KEY);
    }

  if (((getreg32(GD32H7_NVMC_CNVM_CTL) | getreg32(GD32H7_NVMC_ECNVM_CTL)) &
       NVMC_CNVM_CTL_LK) != 0)
    {
      return -EACCES;
    }

  /* Clear the flags of the previous operations */

  putreg32(NVMC_CNVM_STAT_ENDF | NVMC_STAT_ERRORS, GD32H7_NVMC_CNVM_STAT);
  putreg32(NVMC_ECNVM_STAT_ENDF | ECNVM_STAT_ERRORS,
           GD32H7_NVMC_ECNVM_STAT);
  return gd32_nvmc_idle();
}

static void gd32_nvmc_lock(void)
{
  modifyreg32(GD32H7_NVMC_CNVM_CTL, 0, NVMC_CNVM_CTL_LK);
  modifyreg32(GD32H7_NVMC_ECNVM_CTL, 0, NVMC_ECNVM_CTL_LK);
}

#ifdef NVMC_FLASH
/****************************************************************************
 * Name: gd32_nvmc_flush
 *
 * Description:
 *   Drop what the CNVM read buffers (for a range of the CNVM) and the
 *   D-cache hold of a range that was erased or programmed.
 *
 ****************************************************************************/

static void gd32_nvmc_flush(uintptr_t addr, size_t size)
{
  uint32_t timeout = BUSY_RISE * 256;

  if (addr < ECNVM_BASE)
    {
      modifyreg32(GD32H7_NVMC_PERFCTL, 0, NVMC_PERFCTL_EMPTY_CNVM_BUF);
      while ((getreg32(GD32H7_NVMC_CS) & NVMC_CS_ECBBUSY) != 0 && --timeout)
        {
        }
    }

  up_invalidate_dcache(addr, addr + size);
}

/****************************************************************************
 * Name: gd32_die_copy
 *
 * Description:
 *   Return in copy the address of the copy of a CNVM sector in the ECNVM.
 *   Return 0 if the sector has a copy, -ENOENT if it has none, and
 *   -ENOTSUP if the address of the copy is not known.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_PROGMEM_CNVM
static int gd32_die_copy(uintptr_t addr, uintptr_t *copy)
{
  uint32_t rep = getreg32(GD32H7_NVMC_OBREPCTL_EFT);
  uint32_t nsectors = ((rep & NVMC_OBREPCTL_EFT_DIESZ_MASK) >>
                       NVMC_OBREPCTL_EFT_DIESZ_SHIFT) + 1;
  uintptr_t offset = addr - CNVM_BASE;

  if ((rep & NVMC_OBREPCTL_EFT_DIEEN) == 0 ||
      offset >= nsectors * SECTOR_SIZE)
    {
      return -ENOENT;
    }

#ifdef DIE_COPY_BANK0
  if ((getreg32(GD32H7_NVMC_OBSTAT0_EFT) & NVMC_OBSTAT0_EFT_SWAP) != 0)
    {
      *copy = DIE_COPY_BANK1 + offset;
    }
  else
    {
      *copy = DIE_COPY_BANK0 + offset;
    }

  return OK;
#else
  return -ENOTSUP;
#endif
}
#endif

/****************************************************************************
 * Name: gd32_erase
 *
 * Description:
 *   Erase a 64 KB sector of the CNVM (ctl, addreg and stat are the
 *   registers of the CNVM, cmd is NVMC_CNVM_CTL_SER), or a sector
 *   (NVMC_ECNVM_CTL_SER) or a 4 KB page (NVMC_ECNVM_CTL_PER) of the ECNVM.
 *   The SER, START and BUSY bits are at the same positions in both sets
 *   of registers.
 *
 ****************************************************************************/

static int gd32_erase(uint32_t ctl, uint32_t addreg, uint32_t stat,
                      uint32_t cmd, uintptr_t addr)
{
  int ret;

  modifyreg32(ctl, 0, cmd);
  putreg32(addr, addreg);
  modifyreg32(ctl, 0, NVMC_CNVM_CTL_START);
  ret = gd32_nvmc_wait(stat);
  modifyreg32(ctl, cmd, 0);
  return ret;
}

/****************************************************************************
 * Name: gd32_is_blank
 ****************************************************************************/

static bool gd32_is_blank(uintptr_t addr, size_t size, uint32_t erased)
{
  const uint32_t *p = (const uint32_t *)addr;
  size_t i;

  for (i = 0; i < size / sizeof(uint32_t); i++)
    {
      if (p[i] != erased)
        {
          return false;
        }
    }

  return true;
}

/****************************************************************************
 * Name: gd32_in_image
 *
 * Description:
 *   Return true if the range overlaps the firmware image in the flash: the
 *   sectors from the one that holds the start of the image (a header in
 *   front of the vectors included, as a bootloader puts there) to the end
 *   of its initialized data.  The flash below the image is free: a
 *   bootloader slot below the running image may be written.
 *
 ****************************************************************************/

static bool gd32_in_image(uintptr_t addr, size_t size)
{
  uintptr_t start = (uintptr_t)_stext & ~(uintptr_t)(SECTOR_SIZE - 1);
  uintptr_t end   = (uintptr_t)_eronly + (_edata - _sdata);

  return addr < end && addr + size > start;
}

/****************************************************************************
 * Name: gd32_ecnvm_erasepage
 *
 * Description:
 *   Erase a 4 KB page of the ECNVM and check that it reads erased.
 *
 ****************************************************************************/

#if defined(CONFIG_GD32H7_PROGMEM_ECNVM) || defined(CONFIG_GD32H7_ECNVM_MTD)
static int gd32_ecnvm_erasepage(uintptr_t addr)
{
  int ret;

  if (gd32_in_image(addr, ECNVM_PAGE_SIZE))
    {
      return -EFAULT;
    }

  ret = nxmutex_lock(&g_progmem_lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32_nvmc_unlock();
  if (ret >= 0)
    {
      ret = gd32_erase(GD32H7_NVMC_ECNVM_CTL, GD32H7_NVMC_ECNVM_ADDR,
                       GD32H7_NVMC_ECNVM_STAT, NVMC_ECNVM_CTL_PER, addr);
    }

  gd32_nvmc_lock();
  gd32_nvmc_flush(addr, ECNVM_PAGE_SIZE);
  nxmutex_unlock(&g_progmem_lock);

  if (ret >= 0 && !gd32_is_blank(addr, ECNVM_PAGE_SIZE, ERASED_ECNVM))
    {
      ret = -EIO;
    }

  if (ret < 0)
    {
      ferr("ERROR: Erase of the page at %08lx failed: %d\n",
           (unsigned long)addr, ret);
    }

  return ret;
}
#endif

/****************************************************************************
 * Name: gd32_program
 *
 * Description:
 *   Program count bytes at addr, in the CNVM (progsize CNVM_PROG_SIZE) or in
 *   the ECNVM (ECNVM_PROG_SIZE), and read them back.  addr and count are
 *   multiples of progsize: a unit of the flash is programmed once, with its
 *   ECC.
 *
 ****************************************************************************/

static ssize_t gd32_program(uintptr_t addr, FAR const void *buf,
                            size_t count, size_t progsize)
{
  FAR const uint8_t *src = buf;
  volatile uint64_t *dest;
  uint64_t data[CNVM_PROG_SIZE / sizeof(uint64_t)];
  bool ecnvm = addr >= ECNVM_BASE;
  uint32_t ctl = ecnvm ? GD32H7_NVMC_ECNVM_CTL : GD32H7_NVMC_CNVM_CTL;
  uint32_t stat = ecnvm ? GD32H7_NVMC_ECNVM_STAT : GD32H7_NVMC_CNVM_STAT;
  irqstate_t flags;
  size_t done;
  size_t i;
  int ret;

  if (gd32_in_image(addr, count))
    {
      return -EFAULT;
    }

  if ((addr % progsize) != 0 || (count % progsize) != 0)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&g_progmem_lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32_nvmc_unlock();

  if (ecnvm)
    {
      /* Program the ECNVM one doubleword at a time */

      modifyreg32(GD32H7_NVMC_PERFCTL, NVMC_PERFCTL_ECNVM_PG_SZ_MASK, 0);
    }

  for (done = 0; ret >= 0 && done < count; done += progsize)
    {
      memcpy(data, src + done, progsize);
      dest = (volatile uint64_t *)(addr + done);

      modifyreg32(ctl, 0, NVMC_CNVM_CTL_PG);
      UP_MB();

      /* The doublewords fill the program buffer of the flash */

      flags = enter_critical_section();
      for (i = 0; i < progsize / sizeof(uint64_t); i++)
        {
          dest[i] = data[i];
          UP_DMB();
        }

      leave_critical_section(flags);

      ret = gd32_nvmc_wait(stat);
      modifyreg32(ctl, NVMC_CNVM_CTL_PG, 0);
    }

  gd32_nvmc_lock();
  gd32_nvmc_flush(addr, count);
  nxmutex_unlock(&g_progmem_lock);

  if (ret >= 0 && memcmp((FAR const void *)addr, buf, count) != 0)
    {
      ret = -EIO;
    }

  if (ret < 0)
    {
      ferr("ERROR: Program of %zu bytes at %08lx failed: %d\n",
           count, (unsigned long)addr, ret);
      return ret;
    }

  return count;
}
#endif /* NVMC_FLASH */

/****************************************************************************
 * Name: ecnvm_erase / ecnvm_bread / ecnvm_bwrite / ecnvm_read
 *
 * Description:
 *   MTD methods of the ECNVM: 8 byte blocks (the program unit) in 4 KB
 *   erase blocks (the page), from the start of the ECNVM.
 *
 ****************************************************************************/

#ifdef CONFIG_GD32H7_ECNVM_MTD
static int ecnvm_erase(FAR struct mtd_dev_s *dev, off_t startblock,
                       size_t nblocks)
{
  size_t i;
  int ret;

  if (startblock < 0 ||
      startblock + nblocks > ECNVM_MTD_SIZE / ECNVM_PAGE_SIZE)
    {
      return -EINVAL;
    }

  for (i = 0; i < nblocks; i++)
    {
      ret = gd32_ecnvm_erasepage(ECNVM_BASE +
                                 (startblock + i) * ECNVM_PAGE_SIZE);
      if (ret < 0)
        {
          return ret;
        }
    }

  return nblocks;
}

static ssize_t ecnvm_bread(FAR struct mtd_dev_s *dev, off_t startblock,
                           size_t nblocks, FAR uint8_t *buffer)
{
  ssize_t ret;

  ret = ecnvm_read(dev, startblock * ECNVM_PROG_SIZE,
                   nblocks * ECNVM_PROG_SIZE, buffer);
  return ret < 0 ? ret : nblocks;
}

static ssize_t ecnvm_bwrite(FAR struct mtd_dev_s *dev, off_t startblock,
                            size_t nblocks, FAR const uint8_t *buffer)
{
  size_t size = nblocks * ECNVM_PROG_SIZE;
  ssize_t ret;

  if (startblock < 0 ||
      startblock * ECNVM_PROG_SIZE + size > ECNVM_MTD_SIZE)
    {
      return -EINVAL;
    }

  ret = gd32_program(ECNVM_BASE + startblock * ECNVM_PROG_SIZE, buffer,
                     size, ECNVM_PROG_SIZE);
  return ret < 0 ? ret : nblocks;
}

static ssize_t ecnvm_read(FAR struct mtd_dev_s *dev, off_t offset,
                          size_t nbytes, FAR uint8_t *buffer)
{
  if (offset < 0 || offset + nbytes > ECNVM_MTD_SIZE)
    {
      return -EINVAL;
    }

  memcpy(buffer, (FAR const void *)(ECNVM_BASE + offset), nbytes);
  return nbytes;
}

/****************************************************************************
 * Name: ecnvm_ioctl
 ****************************************************************************/

static int ecnvm_ioctl(FAR struct mtd_dev_s *dev, int cmd,
                       unsigned long arg)
{
  int ret;

  switch (cmd)
    {
      case MTDIOC_GEOMETRY:
        {
          FAR struct mtd_geometry_s *geo =
            (FAR struct mtd_geometry_s *)((uintptr_t)arg);

          if (geo == NULL)
            {
              return -EINVAL;
            }

          memset(geo, 0, sizeof(*geo));
          geo->blocksize    = ECNVM_PROG_SIZE;
          geo->erasesize    = ECNVM_PAGE_SIZE;
          geo->neraseblocks = ECNVM_MTD_SIZE / ECNVM_PAGE_SIZE;
          return OK;
        }

      case BIOC_PARTINFO:
        {
          FAR struct partition_info_s *info =
            (FAR struct partition_info_s *)((uintptr_t)arg);

          if (info == NULL)
            {
              return -EINVAL;
            }

          memset(info, 0, sizeof(*info));
          info->numsectors  = ECNVM_MTD_SIZE / ECNVM_PROG_SIZE;
          info->sectorsize  = ECNVM_PROG_SIZE;
          info->startsector = 0;
          return OK;
        }

      case BIOC_XIPBASE:
        {
          FAR void **ppv = (FAR void **)((uintptr_t)arg);

          if (ppv == NULL)
            {
              return -EINVAL;
            }

          *ppv = (FAR void *)ECNVM_BASE;
          return OK;
        }

      case MTDIOC_BULKERASE:
        ret = ecnvm_erase(dev, 0, ECNVM_MTD_SIZE / ECNVM_PAGE_SIZE);
        return ret < 0 ? ret : OK;

      case MTDIOC_ERASESTATE:
        {
          FAR uint8_t *result = (FAR uint8_t *)((uintptr_t)arg);

          if (result == NULL)
            {
              return -EINVAL;
            }

          *result = 0xff;
          return OK;
        }

      default:
        return -ENOTTY;
    }
}
#endif /* CONFIG_GD32H7_ECNVM_MTD */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gd32h7_nvmc_take
 ****************************************************************************/

int gd32h7_nvmc_take(bool program)
{
  int ret;

  ret = nxmutex_lock(&g_progmem_lock);
  if (ret < 0 || !program)
    {
      return ret;
    }

  ret = gd32_nvmc_unlock();
  if (ret < 0)
    {
      gd32_nvmc_lock();
      nxmutex_unlock(&g_progmem_lock);
    }

  return ret;
}

/****************************************************************************
 * Name: gd32h7_nvmc_give
 ****************************************************************************/

void gd32h7_nvmc_give(bool program)
{
  if (program)
    {
      gd32_nvmc_lock();
    }

  nxmutex_unlock(&g_progmem_lock);
}

/****************************************************************************
 * Name: gd32h7_ecnvm_initialize
 ****************************************************************************/

#ifdef CONFIG_GD32H7_ECNVM_MTD
FAR struct mtd_dev_s *gd32h7_ecnvm_initialize(void)
{
  return &g_ecnvm_mtd;
}
#endif

#ifdef CONFIG_GD32H7_PROGMEM

size_t up_progmem_pagesize(size_t page)
{
  return PROG_SIZE;
}

ssize_t up_progmem_getpage(size_t addr)
{
  if (addr < PROGMEM_BASE || addr >= PROGMEM_BASE + PROGMEM_SIZE)
    {
      return -EFAULT;
    }

  return (addr - PROGMEM_BASE) / PROG_SIZE;
}

size_t up_progmem_getaddress(size_t page)
{
  if (page >= PROGMEM_NPAGES)
    {
      return SIZE_MAX;
    }

  return PROGMEM_BASE + page * PROG_SIZE;
}

size_t up_progmem_neraseblocks(void)
{
  return PROGMEM_NBLOCKS;
}

bool up_progmem_isuniform(void)
{
  return true;
}

size_t up_progmem_erasesize(size_t block)
{
  return BLOCK_SIZE;
}

ssize_t up_progmem_ispageerased(size_t page)
{
  const uint8_t *p;
  size_t count = 0;
  size_t i;

  if (page >= PROGMEM_NPAGES)
    {
      return -EFAULT;
    }

  p = (const uint8_t *)up_progmem_getaddress(page);
  for (i = 0; i < PROG_SIZE; i++)
    {
      if (p[i] != ERASED_STATE)
        {
          count++;
        }
    }

  return count;
}

#ifdef CONFIG_GD32H7_PROGMEM_ECNVM
ssize_t up_progmem_eraseblock(size_t block)
{
  int ret;

  if (block >= PROGMEM_NBLOCKS)
    {
      return -EFAULT;
    }

  ret = gd32_ecnvm_erasepage(PROGMEM_BASE + block * BLOCK_SIZE);
  return ret < 0 ? ret : BLOCK_SIZE;
}

#else
ssize_t up_progmem_eraseblock(size_t block)
{
  uintptr_t addr = PROGMEM_BASE + block * SECTOR_SIZE;
  uintptr_t copy = 0;
  int hascopy;
  int ret;

  if (block >= PROGMEM_NBLOCKS || gd32_in_image(addr, SECTOR_SIZE))
    {
      return -EFAULT;
    }

  hascopy = gd32_die_copy(addr, &copy);
  if (hascopy == -ENOTSUP)
    {
      ferr("ERROR: Unknown copy of the CNVM sector at %08lx\n",
           (unsigned long)addr);
      return -ENOTSUP;
    }

  ret = nxmutex_lock(&g_progmem_lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32_nvmc_unlock();
  if (ret >= 0)
    {
      ret = gd32_erase(GD32H7_NVMC_CNVM_CTL, GD32H7_NVMC_CNVM_ADDR,
                       GD32H7_NVMC_CNVM_STAT, NVMC_CNVM_CTL_SER, addr);
    }

  if (ret >= 0 && hascopy == OK)
    {
      ret = gd32_erase(GD32H7_NVMC_ECNVM_CTL, GD32H7_NVMC_ECNVM_ADDR,
                       GD32H7_NVMC_ECNVM_STAT, NVMC_ECNVM_CTL_SER, copy);
      up_invalidate_dcache(copy, copy + SECTOR_SIZE);
      if (ret >= 0 && !gd32_is_blank(copy, SECTOR_SIZE, ERASED_ECNVM))
        {
          ret = -EIO;
        }
    }

  gd32_nvmc_lock();
  gd32_nvmc_flush(addr, SECTOR_SIZE);
  nxmutex_unlock(&g_progmem_lock);

  if (ret >= 0 && !gd32_is_blank(addr, SECTOR_SIZE, ERASED_CNVM))
    {
      ret = -EIO;
    }

  if (ret < 0)
    {
      ferr("ERROR: Erase of the sector at %08lx failed: %d\n",
           (unsigned long)addr, ret);
      return ret;
    }

  return SECTOR_SIZE;
}
#endif

ssize_t up_progmem_write(size_t addr, const void *buf, size_t count)
{
  if (addr < PROGMEM_BASE || addr + count > PROGMEM_BASE + PROGMEM_SIZE)
    {
      return -EFAULT;
    }

  return gd32_program(addr, buf, count, PROG_SIZE);
}

uint8_t up_progmem_erasestate(void)
{
  return ERASED_STATE;
}

#endif /* CONFIG_GD32H7_PROGMEM */
#endif /* CONFIG_GD32H7_PROGMEM || ECNVM_MTD || OTP */
