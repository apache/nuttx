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
#include <nuttx/mutex.h>
#include <nuttx/progmem.h>

#include "arm_internal.h"
#include "hardware/gd32h7_fmc.h"
#include "hardware/gd32h7_memorymap.h"

#ifdef CONFIG_GD32H7_PROGMEM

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

#define CNVM_BASE           GD32H7_FLASH_BASE
#define ECNVM_BASE          (CNVM_BASE + 0x00200000)
#define SECTOR_SIZE         (64 * 1024)
#define ECNVM_PAGE_SIZE     (4 * 1024)

#define ERASED_CNVM         0x00
#define ERASED_ECNVM        0xffffffff

#define PROGMEM_SIZE        CONFIG_GD32H7_PROGMEM_SIZE

#ifdef CONFIG_GD32H7_PROGMEM_ECNVM
#  define PROGMEM_BASE      ECNVM_BASE
#  define BLOCK_SIZE        ECNVM_PAGE_SIZE
#  define PROG_SIZE         8
#  define ERASED_STATE      0xff
#  ifdef CONFIG_GD32H7_FLASH_CONFIG_W
#    define PROGMEM_MAX     (3 * 1024 * 1024)
#  else
#    define PROGMEM_MAX     (1024 * 1024)
#  endif
#else
#  define PROGMEM_BASE      (CNVM_BASE + GD32H7_CNVM_SIZE - PROGMEM_SIZE)
#  define BLOCK_SIZE        SECTOR_SIZE
#  define PROG_SIZE         32
#  define ERASED_STATE      ERASED_CNVM
#  define PROGMEM_MAX       GD32H7_CNVM_SIZE
#endif

#ifdef CONFIG_GD32H7_PROGMEM_ECNVM
#  define PROG_CTL          GD32H7_NVMC_ECNVM_CTL
#  define PROG_STAT         GD32H7_NVMC_ECNVM_STAT
#else
#  define PROG_CTL          GD32H7_NVMC_CNVM_CTL
#  define PROG_STAT         GD32H7_NVMC_CNVM_STAT
#endif

#define PROGMEM_NBLOCKS     (PROGMEM_SIZE / BLOCK_SIZE)
#define PROGMEM_NPAGES      (PROGMEM_SIZE / PROG_SIZE)

#if (PROGMEM_SIZE % BLOCK_SIZE) != 0 || PROGMEM_SIZE == 0
#  error "CONFIG_GD32H7_PROGMEM_SIZE must be a multiple of the erase block"
#endif

#if PROGMEM_SIZE > PROGMEM_MAX
#  error "CONFIG_GD32H7_PROGMEM_SIZE is larger than the flash area"
#endif

#if defined(CONFIG_GD32H7_FLASH_CONFIG_W) && \
    !defined(CONFIG_GD32H7_PROGMEM_ECNVM)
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
 * Private Data
 ****************************************************************************/

static mutex_t g_progmem_lock = NXMUTEX_INITIALIZER;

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

/****************************************************************************
 * Name: gd32_nvmc_flush
 *
 * Description:
 *   Drop what the CNVM read buffers and the D-cache hold of a range that
 *   was erased or programmed.
 *
 ****************************************************************************/

static void gd32_nvmc_flush(uintptr_t addr, size_t size)
{
#ifndef CONFIG_GD32H7_PROGMEM_ECNVM
  uint32_t timeout = BUSY_RISE * 256;

  modifyreg32(GD32H7_NVMC_PERFCTL, 0, NVMC_PERFCTL_EMPTY_CNVM_BUF);
  while ((getreg32(GD32H7_NVMC_CS) & NVMC_CS_ECBBUSY) != 0 && --timeout)
    {
    }
#endif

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

#ifndef CONFIG_GD32H7_PROGMEM_ECNVM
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
 *   Return true if the range overlaps the firmware image in the flash.
 *
 ****************************************************************************/

static bool gd32_in_image(uintptr_t addr, size_t size)
{
  uintptr_t end = (uintptr_t)_eronly + (_edata - _sdata);

  return addr < end && addr + size > CNVM_BASE;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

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
  uintptr_t addr = PROGMEM_BASE + block * BLOCK_SIZE;
  int ret;

  if (block >= PROGMEM_NBLOCKS)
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
  gd32_nvmc_flush(addr, BLOCK_SIZE);
  nxmutex_unlock(&g_progmem_lock);

  if (ret >= 0 && !gd32_is_blank(addr, BLOCK_SIZE, ERASED_ECNVM))
    {
      ret = -EIO;
    }

  if (ret < 0)
    {
      ferr("ERROR: Erase of the page at %08lx failed: %d\n",
           (unsigned long)addr, ret);
      return ret;
    }

  return BLOCK_SIZE;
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
  const uint8_t *src = buf;
  volatile uint64_t *dest;
  uint64_t data[PROG_SIZE / sizeof(uint64_t)];
  irqstate_t flags;
  size_t done;
  int ret;
  int i;

  if (addr < PROGMEM_BASE || addr + count > PROGMEM_BASE + PROGMEM_SIZE ||
      gd32_in_image(addr, count))
    {
      return -EFAULT;
    }

  /* A word of the flash is programmed once, with its ECC */

  if ((addr % PROG_SIZE) != 0 || (count % PROG_SIZE) != 0)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&g_progmem_lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = gd32_nvmc_unlock();

#ifdef CONFIG_GD32H7_PROGMEM_ECNVM
  /* Program the ECNVM one doubleword at a time */

  modifyreg32(GD32H7_NVMC_PERFCTL, NVMC_PERFCTL_ECNVM_PG_SZ_MASK, 0);
#endif

  for (done = 0; ret >= 0 && done < count; done += PROG_SIZE)
    {
      memcpy(data, src + done, PROG_SIZE);
      dest = (volatile uint64_t *)(addr + done);

      modifyreg32(PROG_CTL, 0, NVMC_CNVM_CTL_PG);
      UP_MB();

      /* The doublewords fill the program buffer of the flash */

      flags = enter_critical_section();
      for (i = 0; i < PROG_SIZE / sizeof(uint64_t); i++)
        {
          dest[i] = data[i];
          UP_DMB();
        }

      leave_critical_section(flags);

      ret = gd32_nvmc_wait(PROG_STAT);
      modifyreg32(PROG_CTL, NVMC_CNVM_CTL_PG, 0);
    }

  gd32_nvmc_lock();
  gd32_nvmc_flush(addr, count);
  nxmutex_unlock(&g_progmem_lock);

  if (ret >= 0 && memcmp((const void *)addr, buf, count) != 0)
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

uint8_t up_progmem_erasestate(void)
{
  return ERASED_STATE;
}

#endif /* CONFIG_GD32H7_PROGMEM */
