/****************************************************************************
 * arch/arm/src/n32h7/n32_flash.c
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
#include <nuttx/progmem.h>
#include <nuttx/arch.h>
#include <nuttx/mutex.h>

#include <stdint.h>
#include <inttypes.h>
#include <string.h>
#include <errno.h>
#include <debug.h>

#include "arm_internal.h"
#include "n32_flash.h"

/****************************************************************************
 * Private Definitions
 ****************************************************************************/

/* ROM function addresses (Thumb mode entry points) */
#define ROM_WRITE_FUNC   ((uint32_t (*)(uint32_t, uint8_t*, uint32_t))0x1fff7b81)
#define ROM_ERASE_FUNC   ((uint32_t (*)(uint32_t))0x1fff7c81)

/* Return codes from ROM (as defined in SMU, but duplicated here) */
#define FLASH_SUCCESS           0
#define FLASH_BUS_ADDR_ERROR    1
#define FLASH_LOGIC_ADDR_ERROR  2
#define FLASH_RESTRICTED        3
#define FLASH_RDP_PROTECTED     4
#define FLASH_SECURE_AREA       5
#define FLASH_PFOER_AREA        6
#define FLASH_WRP_PROTECTED     7
#define FLASH_FAILED            8

/* Helper to check success */
#define FLASH_OP_OK(code)   ((code) == FLASH_SUCCESS)

/* How many times a block is read back before it counts as wrong, and how
 * many times a sector is erased before that
 */

#define N32_FLASH_READ_ATTEMPTS   3
#define N32_FLASH_ERASE_ATTEMPTS  2

/****************************************************************************
 * Private Data
 ****************************************************************************/

static mutex_t g_flash_lock = NXMUTEX_INITIALIZER;

/* Flash contents are read into this before they are compared */

static uint8_t g_flash_readback[N32_FLASH_PAGE_SIZE];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static bool n32_flash_valid_addr(uintptr_t addr, size_t len)
{
  return (addr >= (N32_FLASH_BASE | N32_MTD_FLASH_BASE) &&
          addr + len <= (N32_FLASH_BASE | N32_MTD_FLASH_BASE) +
          N32_MTD_FLASH_SIZE);
}

/* The flash is an xSPI device behind a memory window.  Reading more than
 * one line of it while interrupts are enabled brings back wrong bytes in a
 * few percent of the reads: under full load 126 of 2963 blocks read back
 * wrong, against 0 of 1482 with the interrupts masked.  The interrupts stay
 * masked for the whole read.
 */

static void n32_flash_read(uintptr_t addr, FAR uint8_t *buf, size_t len)
{
  irqstate_t flags = enter_critical_section();

  up_invalidate_dcache(addr, addr + len);
  memcpy(buf, (FAR const void *)addr, len);
  leave_critical_section(flags);
}

/* Read a range and count the bytes that differ from data, or that are not
 * erased when data is NULL.
 */

static size_t n32_flash_compare(uintptr_t addr, FAR const uint8_t *data,
                                size_t len)
{
  size_t count = 0;
  size_t off;
  size_t i;
  size_t n;

  for (off = 0; off < len; off += sizeof(g_flash_readback))
    {
      n = len - off;
      if (n > sizeof(g_flash_readback))
        {
          n = sizeof(g_flash_readback);
        }

      n32_flash_read(addr + off, g_flash_readback, n);
      for (i = 0; i < n; i++)
        {
          uint8_t expect = data ? data[off + i] : 0xff;

          if (g_flash_readback[i] != expect)
            {
              count++;
            }
        }
    }

  return count;
}

/* Read a range back until it equals data, or is erased when data is NULL.
 * A wrong read is repeated: every wrong read-back seen so far was a bad
 * read, never wrong flash contents.
 */

static int n32_flash_verify(uintptr_t addr, FAR const uint8_t *data,
                            size_t len, FAR const char *what)
{
  int attempt;

  for (attempt = 1; attempt <= N32_FLASH_READ_ATTEMPTS; attempt++)
    {
      if (n32_flash_compare(addr, data, len) == 0)
        {
          return OK;
        }

      fwarn("n32h7 flash: %08" PRIxPTR " reads back wrong "
            "after %s (%d of %d)\n", addr, what, attempt,
            N32_FLASH_READ_ATTEMPTS);
    }

  return -EIO;
}

/****************************************************************************
 * Public Functions – progmem API
 ****************************************************************************/

size_t up_progmem_pagesize(size_t page)
{
  return N32_FLASH_PAGE_SIZE;
}

size_t up_progmem_neraseblocks(void)
{
  return N32_FLASH_NBLOCKS;
}

bool up_progmem_isuniform(void)
{
  return true;
}

size_t up_progmem_erasesize(size_t block)
{
  if (block >= N32_FLASH_NBLOCKS)
    {
      return 0;
    }

  return N32_FLASH_SECTOR_SIZE;
}

size_t up_progmem_getaddress(size_t page)
{
  if (page >= N32_FLASH_NPAGES)
    {
      return SIZE_MAX;
    }

  return (N32_FLASH_BASE | N32_MTD_FLASH_BASE) + page * N32_FLASH_PAGE_SIZE;
}

ssize_t up_progmem_getpage(size_t addr)
{
  if (addr < (N32_FLASH_BASE | N32_MTD_FLASH_BASE) || addr >= (N32_FLASH_BASE
    | N32_MTD_FLASH_BASE) + N32_MTD_FLASH_SIZE)
    {
      return -EFAULT;
    }

  return (addr - (N32_FLASH_BASE | N32_MTD_FLASH_BASE)) /
         N32_FLASH_PAGE_SIZE;
}

ssize_t up_progmem_read(size_t addr, FAR void *buf, size_t count)
{
  if (!n32_flash_valid_addr(addr, count))
    {
      return -EFAULT;
    }

  n32_flash_read(addr, buf, count);
  return (ssize_t)count;
}

ssize_t up_progmem_ispageerased(size_t page)
{
  size_t addr = up_progmem_getaddress(page);
  ssize_t count;
  int attempt;
  int ret;

  if (addr == SIZE_MAX)
    {
      return -EFAULT;
    }

  ret = nxmutex_lock(&g_flash_lock);
  if (ret < 0)
    {
      return ret;
    }

  for (attempt = 1; ; attempt++)
    {
      count = (ssize_t)n32_flash_compare(addr, NULL, N32_FLASH_PAGE_SIZE);
      if (count == 0 || attempt >= N32_FLASH_READ_ATTEMPTS)
        {
          break;
        }
    }

  nxmutex_unlock(&g_flash_lock);
  return count;
}

ssize_t up_progmem_eraseblock(size_t block)
{
  int ret;
  uint32_t status;
  uintptr_t addr;
  int attempt;

  if (block >= N32_FLASH_NBLOCKS)
    {
      return -EFAULT;
    }

  addr = (N32_FLASH_BASE | N32_MTD_FLASH_BASE) + block *
         N32_FLASH_SECTOR_SIZE;

  ret = nxmutex_lock(&g_flash_lock);
  if (ret < 0)
    {
      return ret;
    }

  for (attempt = 1; ; attempt++)
    {
      /* Invalidate cache before erase */

      up_invalidate_dcache(addr, addr + N32_FLASH_SECTOR_SIZE);

      status = ROM_ERASE_FUNC(addr);
      if (!FLASH_OP_OK(status))
        {
          finfo("Erase failed, status=%" PRIu32 "\n", status);
          ret = -EIO;
          break;
        }

      /* Verify erased */

      if (n32_flash_verify(addr, NULL, N32_FLASH_SECTOR_SIZE,
                           "erase") == OK)
        {
          ret = (ssize_t)N32_FLASH_SECTOR_SIZE;
          break;
        }

      if (attempt >= N32_FLASH_ERASE_ATTEMPTS)
        {
          ret = -EIO;
          break;
        }
    }

  nxmutex_unlock(&g_flash_lock);
  return ret;
}

ssize_t up_progmem_write(size_t addr, const void *buf, size_t count)
{
  int ret;
  uint32_t status;

  if (!n32_flash_valid_addr(addr, count))
    {
      return -EFAULT;
    }

  ret = nxmutex_lock(&g_flash_lock);
  if (ret < 0)
    {
      return ret;
    }

  up_invalidate_dcache(addr, addr + count);

  status = ROM_WRITE_FUNC(addr, (uint8_t *)buf, count);
  if (!FLASH_OP_OK(status))
    {
      finfo("Write failed, status=%" PRIu32 "\n", status);
      ret = -EIO;
      goto unlock;
    }

  if (n32_flash_verify(addr, buf, count, "write") != OK)
    {
      ret = -EIO;
      goto unlock;
    }

  ret = (ssize_t)count;

unlock:
  nxmutex_unlock(&g_flash_lock);
  return ret;
}

uint8_t up_progmem_erasestate(void)
{
  return 0xff;
}
