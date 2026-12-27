/****************************************************************************
 * arch/arm/src/n32h7/n32_bbsram.c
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
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
 * implied.  See the License for the specific language governing
 * permissions and limitations under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * The 4 KiB backup SRAM as a set of small files.  The content survives
 * every reset while the board is powered and goes with the power.  Each
 * file starts with a header that carries its number, length, last write
 * time and a CRC over its content; a header that does not match what was
 * asked for, or a content that does not match the CRC, makes the file
 * start empty.  The files, the ioctl and the unlink are those of the
 * STM32 backup SRAM driver.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <poll.h>
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <time.h>

#include <nuttx/crc32.h>
#include <nuttx/cache.h>
#include <nuttx/fs/fs.h>
#include <nuttx/mutex.h>

#include "arm_internal.h"
#include "nvic.h"
#include "n32_bbsram.h"
#include "hardware/n32h76x_memorymap.h"

#ifdef CONFIG_N32H7_BBSRAM

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define MAX_OPENCNT             (255)

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* File header: the CRC covers the file number, the length, the time and the
 * data. The time is kept in two 32 bit words so that the header keeps the
 * 20 bytes a crash dump is sized with, whatever the size of time_t is.
 */

struct bbsramfh_s
{
  uint32_t        crc;
  uint8_t         fileno;
  uint8_t         dirty;
  uint16_t        len;
  uint32_t        sec;       /* seconds of the last write */
  uint32_t        nsec;      /* nanoseconds of the last write */
  uint8_t         data[];
};

#define BBSRAM_HEADER_SIZE      (sizeof(struct bbsramfh_s))
#define BBSRAM_CRCED_OFFSET     (sizeof(((struct bbsramfh_s *)0)->crc))
#define BBSRAM_CRCED_SIZE(l)    (BBSRAM_HEADER_SIZE - BBSRAM_CRCED_OFFSET + (l))
#define BBSRAM_ALIGNMENT_MASK   (BBSRAM_CRCED_OFFSET - 1)

/* A crash dump is sized as if the header had 20 bytes
 */

static_assert(BBSRAM_HEADER_SIZE <= 20,
              "a larger header would cut the dump short");

struct n32_bbsram_s
{
  mutex_t  lock;               /* For atomic accesses to this structure */
  uint8_t  refs;               /* Number of references */
  FAR struct bbsramfh_s *bbf;  /* The file in the backup SRAM */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int     n32_bbsram_open(struct file *filep);
static int     n32_bbsram_close(struct file *filep);
static off_t   n32_bbsram_seek(struct file *filep, off_t offset, int whence);
static ssize_t n32_bbsram_read(struct file *filep, char *buffer, size_t len);
static ssize_t n32_bbsram_write(struct file *filep, const char *buffer,
                                size_t len);
static int     n32_bbsram_ioctl(struct file *filep, int cmd,
                                unsigned long arg);
static int     n32_bbsram_poll(struct file *filep, struct pollfd_s *fds,
                               bool setup);
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int     n32_bbsram_unlink(struct inode *inode);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_n32_bbsram_fops =
{
  .open   = n32_bbsram_open,
  .close  = n32_bbsram_close,
  .read   = n32_bbsram_read,
  .write  = n32_bbsram_write,
  .seek   = n32_bbsram_seek,
  .ioctl  = n32_bbsram_ioctl,
  .poll   = n32_bbsram_poll,
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  .unlink = n32_bbsram_unlink
#endif
};

static struct n32_bbsram_s g_bbsram[CONFIG_N32H7_BBSRAM_FILES];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: bbsram_clean
 *
 * Description:
 *   Write the cached lines of a range of the backup SRAM out to the SRAM.
 *   A line that is only in the cache does not exist any more after the reset
 *   the data is kept for.
 *
 ****************************************************************************/

static void bbsram_clean(FAR const void *start, size_t len)
{
#if defined(CONFIG_ARCH_CORTEXM7) && defined(CONFIG_ARCH_DCACHE)
  /* The SRAM is write-back cacheable in the default memory map, and
   * up_clean_dcache() does nothing in a write-through configuration.
   */

  uintptr_t line = ((uintptr_t)start) & ~(ARCH_DCACHE_LINESIZE - 1);
  uintptr_t end  = ((uintptr_t)start) + len;

  UP_DSB();

  while (line < end)
    {
      putreg32(line, NVIC_DCCMVAC);
      line += ARCH_DCACHE_LINESIZE;
    }

  UP_MB();
#elif defined(CONFIG_ARCH_DCACHE)
  up_clean_dcache((uintptr_t)start, (uintptr_t)start + len);
#endif
}

/****************************************************************************
 * Name: n32_bbsram_crc
 *
 * Description:
 *   Calculates the CRC of the file
 *
 ****************************************************************************/

static uint32_t n32_bbsram_crc(FAR struct bbsramfh_s *pf)
{
  return crc32((FAR uint8_t *)pf + BBSRAM_CRCED_OFFSET,
               BBSRAM_CRCED_SIZE(pf->len));
}

/****************************************************************************
 * Name: n32_bbsram_open
 *
 * Description: Open the device
 *
 ****************************************************************************/

static int n32_bbsram_open(struct file *filep)
{
  struct inode *inode = filep->f_inode;
  FAR struct n32_bbsram_s *bbr;
  int ret;

  DEBUGASSERT(inode->i_private);
  bbr = inode->i_private;

  /* Increment the reference count */

  ret = nxmutex_lock(&bbr->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (bbr->refs == MAX_OPENCNT)
    {
      ret = -EMFILE;
    }
  else
    {
      bbr->refs++;
    }

  nxmutex_unlock(&bbr->lock);
  return ret;
}

/****************************************************************************
 * Name: n32_bbsram_internal_close
 *
 * Description:
 *   Close BBSRAM entry; Recalculate the time and crc
 *
 ****************************************************************************/

static int n32_bbsram_internal_close(FAR struct bbsramfh_s *bbf)
{
  struct timespec now;

  bbf->dirty = 0;
  clock_gettime(CLOCK_REALTIME, &now);
  bbf->sec  = (uint32_t)now.tv_sec;
  bbf->nsec = (uint32_t)now.tv_nsec;
  bbf->crc = n32_bbsram_crc(bbf);
  bbsram_clean(bbf, BBSRAM_HEADER_SIZE + bbf->len);
  return bbf->len;
}

/****************************************************************************
 * Name: n32_bbsram_close
 *
 * Description: close the device
 *
 ****************************************************************************/

static int n32_bbsram_close(struct file *filep)
{
  struct inode *inode = filep->f_inode;
  FAR struct n32_bbsram_s *bbr;
  int ret = OK;

  DEBUGASSERT(inode->i_private);
  bbr = inode->i_private;

  ret = nxmutex_lock(&bbr->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (bbr->refs == 0)
    {
      ret = -EIO;
    }
  else
    {
      bbr->refs--;

      if (bbr->refs == 0 && bbr->bbf->dirty)
        {
          /* Recalculate the time and crc */

          n32_bbsram_internal_close(bbr->bbf);
        }
    }

  nxmutex_unlock(&bbr->lock);
  return ret;
}

/****************************************************************************
 * Name: n32_bbsram_seek
 *
 * Description:
 *   Seek the file to the position
 *
 ****************************************************************************/

static off_t n32_bbsram_seek(struct file *filep, off_t offset, int whence)
{
  struct inode *inode = filep->f_inode;
  FAR struct n32_bbsram_s *bbr;
  off_t newpos;
  int ret;

  DEBUGASSERT(inode->i_private);
  bbr = inode->i_private;

  ret = nxmutex_lock(&bbr->lock);
  if (ret < 0)
    {
      return (off_t)ret;
    }

  /* Determine the new, requested file position */

  switch (whence)
    {
      case SEEK_CUR:
        newpos = filep->f_pos + offset;
        break;

      case SEEK_SET:
        newpos = offset;
        break;

      case SEEK_END:
        newpos = bbr->bbf->len + offset;
        break;

      default:
        nxmutex_unlock(&bbr->lock);
        return -EINVAL;
    }

  if (newpos >= 0)
    {
      filep->f_pos = newpos;
      ret = newpos;
    }
  else
    {
      ret = -EINVAL;
    }

  nxmutex_unlock(&bbr->lock);
  return ret;
}

/****************************************************************************
 * Name: n32_bbsram_read
 *
 * Description:
 *   Read from the file
 *
 ****************************************************************************/

static ssize_t n32_bbsram_read(struct file *filep, char *buffer, size_t len)
{
  struct inode *inode = filep->f_inode;
  FAR struct n32_bbsram_s *bbr;
  int ret;

  DEBUGASSERT(inode->i_private);
  bbr = inode->i_private;

  ret = nxmutex_lock(&bbr->lock);
  if (ret < 0)
    {
      return (ssize_t)ret;
    }

  /* Trim len if read would go beyond end of device */

  if ((filep->f_pos + len) > bbr->bbf->len)
    {
      len = bbr->bbf->len - filep->f_pos;
    }

  memcpy(buffer, &bbr->bbf->data[filep->f_pos], len);
  filep->f_pos += len;
  nxmutex_unlock(&bbr->lock);
  return len;
}

/****************************************************************************
 * Name: n32_bbsram_internal_write
 *
 * Description:
 *   Write to the file, at an offset
 *
 ****************************************************************************/

static ssize_t n32_bbsram_internal_write(FAR struct bbsramfh_s *bbf,
                                         FAR const char *buffer,
                                         off_t offset, size_t len)
{
  bbf->dirty = 1;
  memcpy(&bbf->data[offset], buffer, len);
  return len;
}

/****************************************************************************
 * Name: n32_bbsram_write
 *
 * Description:
 *   Write to the file
 *
 ****************************************************************************/

static ssize_t n32_bbsram_write(struct file *filep, const char *buffer,
                                size_t len)
{
  struct inode *inode = filep->f_inode;
  FAR struct n32_bbsram_s *bbr;
  ssize_t ret = -EFBIG;

  DEBUGASSERT(inode->i_private);
  bbr = inode->i_private;

  /* Forbid writes past the end of the device */

  if (filep->f_pos < bbr->bbf->len)
    {
      /* Clamp len to avoid crossing the end of the memory */

      if ((filep->f_pos + len) > bbr->bbf->len)
        {
          len = bbr->bbf->len - filep->f_pos;
        }

      ret = nxmutex_lock(&bbr->lock);
      if (ret < 0)
        {
          return (ssize_t)ret;
        }

      ret = n32_bbsram_internal_write(bbr->bbf, buffer, filep->f_pos, len);
      filep->f_pos += ret;
      nxmutex_unlock(&bbr->lock);
    }

  return ret;
}

/****************************************************************************
 * Name: n32_bbsram_poll
 *
 * Description:
 *   The file can always be read and written
 *
 ****************************************************************************/

static int n32_bbsram_poll(struct file *filep, struct pollfd_s *fds,
                           bool setup)
{
  if (setup)
    {
      poll_notify(&fds, 1, POLLIN | POLLOUT);
    }

  return OK;
}

/****************************************************************************
 * Name: n32_bbsram_ioctl
 *
 * Description:
 *   Return the descriptor of the file
 *
 ****************************************************************************/

static int n32_bbsram_ioctl(struct file *filep, int cmd, unsigned long arg)
{
  struct inode *inode = filep->f_inode;
  FAR struct n32_bbsram_s *bbr;
  int ret = -ENOTTY;

  DEBUGASSERT(inode->i_private);
  bbr = inode->i_private;

  if (cmd == N32_BBSRAM_GETDESC_IOCTL)
    {
      FAR struct bbsramd_s *desc = (FAR struct bbsramd_s *)((uintptr_t)arg);

      ret = nxmutex_lock(&bbr->lock);
      if (ret < 0)
        {
          return ret;
        }

      if (desc == NULL)
        {
          ret = -EINVAL;
        }
      else
        {
          desc->fileno             = bbr->bbf->fileno;
          desc->lastwrite.tv_sec   = bbr->bbf->sec;
          desc->lastwrite.tv_nsec  = bbr->bbf->nsec;
          desc->len                = bbr->bbf->len;
          desc->flags     = bbr->bbf->crc == n32_bbsram_crc(bbr->bbf) ?
                            BBSRAM_CRC_VALID : 0;
          desc->flags    |= bbr->bbf->dirty ? BBSRAM_DIRTY : 0;
          ret = OK;
        }

      nxmutex_unlock(&bbr->lock);
    }

  return ret;
}

/****************************************************************************
 * Name: n32_bbsram_unlink
 *
 * Description:
 *   Empty the file: its content and its time stamp are cleared, so that the
 *   next write to it, a crash dump, is seen as a new one.  The file stays
 *   where it is in the backup SRAM and is registered again at the next boot.
 *
 ****************************************************************************/

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int n32_bbsram_unlink(struct inode *inode)
{
  FAR struct n32_bbsram_s *bbr;
  int ret;

  DEBUGASSERT(inode->i_private);
  bbr = inode->i_private;

  ret = nxmutex_lock(&bbr->lock);
  if (ret < 0)
    {
      return ret;
    }

  memset(bbr->bbf->data, 0, bbr->bbf->len);
  bbr->bbf->sec  = 0;
  bbr->bbf->nsec = 0;
  bbr->bbf->crc = n32_bbsram_crc(bbr->bbf);
  bbsram_clean(bbr->bbf, BBSRAM_HEADER_SIZE + bbr->bbf->len);
  bbr->refs = 0;
  nxmutex_unlock(&bbr->lock);
  nxmutex_destroy(&bbr->lock);
  return 0;
}
#endif

/****************************************************************************
 * Name: n32_bbsram_probe
 *
 * Description:
 *   Based on the number of files defined and their sizes, find the files in
 *   the backup SRAM.  A file that is not there or does not check out is
 *   created empty.
 *
 ****************************************************************************/

static int n32_bbsram_probe(FAR const int *ent,
                            FAR struct n32_bbsram_s pdev[])
{
  FAR struct bbsramfh_s *pf = (FAR struct bbsramfh_s *)N32_BSRAM_BASE;
  int avail = N32_BBSRAM_SIZE;
  int ret = -EFBIG;
  int i;

  for (i = 0; i < CONFIG_N32H7_BBSRAM_FILES && ent[i] && avail > 0; i++)
    {
      int alloc;
      int size = ent[i];

      /* Use all that is left, the header included: the sizes add up to a
       * multiple of the alignment
       */

      if (size == -1)
        {
          size = avail - BBSRAM_HEADER_SIZE;
        }

      /* Add in header size and keep aligned */

      alloc  = size + BBSRAM_HEADER_SIZE + BBSRAM_ALIGNMENT_MASK;
      alloc &= ~BBSRAM_ALIGNMENT_MASK;

      /* Does it fit? */

      if (alloc > avail)
        {
          break;
        }

      /* Validate the file in the backup SRAM; the length and the number are
       * checked first so that the CRC does not run past the SRAM
       */

      if (pf->len != size || pf->fileno != i ||
          pf->crc != n32_bbsram_crc(pf))
        {
          memset(pf, 0, alloc);
          pf->fileno = i;
          pf->len    = size;
          pf->crc    = n32_bbsram_crc(pf);
          bbsram_clean(pf, alloc);
        }

      ret = i + 1;
      pdev[i].bbf = pf;
      nxmutex_init(&pdev[i].lock);
      pf = (FAR struct bbsramfh_s *)((FAR uint8_t *)pf + alloc);
      avail -= alloc;
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: n32_bbsraminitialize
 *
 * Description:
 *   Initialize the battery backed up SRAM driver.
 *
 * Input Parameters:
 *   devpath - the path to instantiate the files; the file number is appended
 *   sizes   - array of file sizes to create, the last entry 0;
 *             a size of -1 takes all the remaining space
 *
 * Returned Value:
 *   Number of files created on success; Negated errno on failure.
 *
 ****************************************************************************/

int n32_bbsraminitialize(FAR char *devpath, FAR int *sizes)
{
  char devname[32];
  int fcnt;
  int ret = OK;
  int i;

  if (devpath == NULL)
    {
      return -EINVAL;
    }

  i = strlen(devpath);
  if (i == 0 || i > sizeof(devname) - 3)
    {
      return -EINVAL;
    }

  memset(g_bbsram, 0, sizeof(g_bbsram));
  fcnt = n32_bbsram_probe(sizes, g_bbsram);

  for (i = 0; i < fcnt && ret >= OK; i++)
    {
      snprintf(devname, sizeof(devname), "%s%d", devpath, i);
      ret = register_driver(devname, &g_n32_bbsram_fops, 0600, &g_bbsram[i]);
    }

  return ret < OK ? ret : fcnt;
}

/****************************************************************************
 * Name: n32_bbsram_savepanic
 *
 * Description:
 *   Saves a crash dump in the file of the backup SRAM that is meant for it.
 *   Only the first dump of a crash is kept, and only while the file is
 *   empty: a dump of an earlier crash that was not read after the last reset
 *   is not written over.
 *
 * Input Parameters:
 *   fileno  - the file to write
 *   context - Pointer to the dump
 *   length  - The length of the data pointed to by context
 *
 * Returned Value:
 *   Length saved or negated errno:
 *     -ENXIO  the driver was not initialized (or its state was wiped)
 *     -ENOSPC a dump is already waiting
 *
 ****************************************************************************/

#ifdef CONFIG_N32H7_SAVE_CRASHDUMP
int n32_bbsram_savepanic(int fileno, FAR uint8_t *context, int length)
{
  FAR struct bbsramfh_s *bbf;
  int ret = -ENOSPC;

  /* On a bad day we could panic while panicking: only the first dump is
   * written.
   */

  static bool once = false;

  if (!once)
    {
      once = true;

      DEBUGASSERT(fileno > 0 && fileno < CONFIG_N32H7_BBSRAM_FILES);

      bbf = g_bbsram[fileno].bbf;

      /* The time stamp of 0 says that the file is empty; a dump that is
       * still waiting is left alone, the reboot would go round in circles.
       */

      if (bbf == NULL)
        {
          ret = -ENXIO;
        }
      else if (bbf->sec == 0 && bbf->nsec == 0)
        {
          if (length > bbf->len)
            {
              length = bbf->len;
            }

          n32_bbsram_internal_write(bbf, (FAR char *)context, 0, length);

          /* Fill with 0 if data is less then file size */

          if (bbf->len > length)
            {
              memset(&bbf->data[length], 0, bbf->len - length);
            }

          /* Seal the file */

          ret = n32_bbsram_internal_close(bbf);
        }
    }

  return ret;
}
#endif /* CONFIG_N32H7_SAVE_CRASHDUMP */

#endif /* CONFIG_N32H7_BBSRAM */
