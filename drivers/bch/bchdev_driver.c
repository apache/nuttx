/****************************************************************************
 * drivers/bch/bchdev_driver.c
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

#include <sys/types.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/ioctl.h>

#include <unistd.h>
#include <string.h>
#include <fcntl.h>
#include <sched.h>
#include <errno.h>
#include <poll.h>
#include <assert.h>
#include <nuttx/debug.h>

#include <nuttx/sched.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/drivers/drivers.h>

#include "bch.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if defined(CONFIG_FS_FILEMAP) && defined(CONFIG_BUILD_FLAT) && \
    !defined(CONFIG_BCH_ENCRYPTION) && !defined(CONFIG_BCH_FORCE_INDIRECT)
#  define BCH_HAVE_XIP 1
#endif

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int     bch_open(FAR struct file *filep);
static int     bch_close(FAR struct file *filep);
static off_t   bch_seek(FAR struct file *filep, off_t offset, int whence);
static ssize_t bch_read(FAR struct file *filep, FAR char *buffer,
                        size_t buflen);
static ssize_t bch_write(FAR struct file *filep, FAR const char *buffer,
                         size_t buflen);
static int     bch_ioctl(FAR struct file *filep, int cmd,
                         unsigned long arg);
#ifdef BCH_HAVE_XIP
static int     bch_mmap(FAR struct file *filep,
                        FAR struct mm_map_entry_s *entry);
#endif
static int     bch_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                        bool setup);
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int     bch_unlink(FAR struct inode *inode);
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

const struct file_operations g_bch_fops =
{
  bch_open,    /* open */
  bch_close,   /* close */
  bch_read,    /* read */
  bch_write,   /* write */
  bch_seek,    /* seek */
  bch_ioctl,   /* ioctl */
  NULL,        /* truncate */
  bch_poll,    /* poll */
  NULL,        /* readv */
  NULL         /* writev */
#ifdef CONFIG_FS_FILEMAP
#  ifdef BCH_HAVE_XIP
  , bch_mmap   /* mmap */
#  else
  , NULL       /* mmap */
#  endif
#endif
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  , bch_unlink /* unlink */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: bch_poll
 ****************************************************************************/

static int bch_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                    bool setup)
{
  if (setup)
    {
      poll_notify(&fds, 1, POLLIN | POLLOUT);
    }

  return OK;
}

/****************************************************************************
 * Name: bch_open
 *
 * Description: Open the block device
 *
 ****************************************************************************/

static int bch_open(FAR struct file *filep)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct bchlib_s *bch;
  int ret = OK;

  if (!nxsched_capable(PR_CAP_RAWIO))
    {
      return -EPERM;
    }

  DEBUGASSERT(inode->i_private);
  bch = inode->i_private;

  /* Increment the reference count */

  ret = nxmutex_lock(&bch->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (bch->refs == MAX_OPENCNT)
    {
      ret = -EMFILE;
    }
  else
    {
      bch->refs++;
    }

  nxmutex_unlock(&bch->lock);
  return ret;
}

/****************************************************************************
 * Name: bch_close
 *
 * Description: close the block device
 *
 ****************************************************************************/

static int bch_close(FAR struct file *filep)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct bchlib_s *bch;
  int ret = OK;

  DEBUGASSERT(inode->i_private);
  bch = inode->i_private;

  /* Get exclusive access */

  ret = nxmutex_lock(&bch->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Flush any dirty pages remaining in the cache */

  bchlib_flushsector(bch, false);

  /* Decrement the reference count (I don't use bchlib_decref() because I
   * want the entire close operation to be atomic wrt other driver
   * operations.
   */

  if (bch->refs == 0)
    {
      ret = -EIO;
    }
  else
    {
      bch->refs--;

      /* If the reference count decremented to zero AND if the character
       * driver has been unlinked, then teardown the BCH device now.
       */

      if (bch->refs == 0 && bch->unlinked)
        {
          /* Tear the driver down now.  bchlib_teardown() destroys and
           * frees the lock, so release it first.
           */

          nxmutex_unlock(&bch->lock);
          ret = bchlib_teardown((FAR void *)bch);

          /* bchlib_teardown() would only fail if there are outstanding
           * references on the device.  Since we know that is not true, it
           * should not fail at all.
           */

          DEBUGASSERT(ret >= 0);
          return ret;
        }
    }

  nxmutex_unlock(&bch->lock);
  return ret;
}

/****************************************************************************
 * Name: bch_seek
 ****************************************************************************/

static off_t bch_seek(FAR struct file *filep, off_t offset, int whence)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct bchlib_s *bch;
  off_t newpos;
  off_t ret;

  DEBUGASSERT(inode->i_private);

  bch = inode->i_private;
  ret = nxmutex_lock(&bch->lock);
  if (ret < 0)
    {
      return ret;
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
        newpos = (off_t)bch->sectsize * bch->nsectors + offset;
        break;

      default:

        /* Return EINVAL if the whence argument is invalid */

        nxmutex_unlock(&bch->lock);
        return -EINVAL;
    }

  /* Opengroup.org:
   *
   *  "The lseek() function shall allow the file offset to be set beyond the
   *   end of the existing data in the file. If data is later written at this
   *   point, subsequent reads of data in the gap shall return bytes with the
   *   value 0 until data is actually written into the gap."
   *
   * We can conform to the first part, but not the second. But return -EINVAL
   * if:
   *
   *  "...the resulting file offset would be negative for a regular file,
   *  block special file, or directory."
   */

  if (newpos >= 0)
    {
      filep->f_pos = newpos;
      ret = newpos;
    }
  else
    {
      ret = -EINVAL;
    }

  nxmutex_unlock(&bch->lock);
  return ret;
}

/****************************************************************************
 * Name: bch_read
 ****************************************************************************/

static ssize_t bch_read(FAR struct file *filep, FAR char *buffer, size_t len)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct bchlib_s *bch;
  ssize_t ret;

  DEBUGASSERT(inode->i_private);
  bch = inode->i_private;

  ret = nxmutex_lock(&bch->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = bchlib_read(bch, buffer, filep->f_pos, len);
  if (ret > 0)
    {
      filep->f_pos += ret;
    }

  nxmutex_unlock(&bch->lock);
  return ret;
}

/****************************************************************************
 * Name: bch_write
 ****************************************************************************/

static ssize_t bch_write(FAR struct file *filep, FAR const char *buffer,
                         size_t len)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct bchlib_s *bch;
  ssize_t ret = -EACCES;

  DEBUGASSERT(inode->i_private);
  bch = inode->i_private;

  if (!bch->readonly)
    {
      ret = nxmutex_lock(&bch->lock);
      if (ret < 0)
        {
          return ret;
        }

      ret = bchlib_write(bch, buffer, filep->f_pos, len);
      if (ret > 0)
        {
          filep->f_pos += ret;
        }

      nxmutex_unlock(&bch->lock);
    }

  return ret;
}

/****************************************************************************
 * Name: bch_ioctl
 *
 * Description:
 *   Handle IOCTL commands
 *
 ****************************************************************************/

static int bch_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct bchlib_s *bch;
  int ret = -ENOTTY;

  DEBUGASSERT(inode->i_private);
  bch = inode->i_private;

  /* Process the call according to the command */

  switch (cmd)
    {
      /* This isa request to get the private data structure */

      case DIOC_GETPRIV:
        {
          FAR struct bchlib_s **bchr =
            (FAR struct bchlib_s **)((uintptr_t)arg);

          ret = nxmutex_lock(&bch->lock);
          if (ret < 0)
            {
              return ret;
            }

          if (!bchr || bch->refs == MAX_OPENCNT)
            {
              ret   = -EINVAL;
            }
          else
            {
              bch->refs++;
              *bchr = bch;
              ret   = OK;
            }

          nxmutex_unlock(&bch->lock);
        }
        break;

      /* This is a required to return the geometry of the underlying block
       * driver.
       */

      case BIOC_GEOMETRY:
        {
          FAR struct geometry *geo = (FAR struct geometry *)((uintptr_t)arg);

          if (geo == NULL)
            {
              return -EINVAL;
            }

          DEBUGASSERT(bch->inode && bch->inode->u.i_bops &&
                      bch->inode->u.i_bops->geometry);

          ret = bch->inode->u.i_bops->geometry(bch->inode, geo);
          if (ret < 0)
            {
              ferr("ERROR: geometry failed: %d\n", -ret);
            }
          else if (!geo->geo_available)
            {
              ferr("ERROR: geometry failed: %d\n", -ret);
              ret = -ENODEV;
            }
        }
        break;

#ifdef CONFIG_BCH_ENCRYPTION
      /* This is a request to set the encryption key? */

      case DIOC_SETKEY:
        {
          if ((FAR void *)((uintptr_t)arg) == NULL)
            {
              return -EINVAL;
            }

          ret = nxmutex_lock(&bch->lock);
          if (ret < 0)
            {
              return ret;
            }

          memcpy(bch->key, (FAR void *)((uintptr_t)arg),
                 CONFIG_BCH_ENCRYPTION_KEY_SIZE);
          nxmutex_unlock(&bch->lock);
          ret = OK;
        }
        break;
#endif

      case BIOC_DISCARD:
        {
          /* Discard any cached sector data so the next read comes from the
           * device and a stale dirty flag cannot flush to sector (size_t)-1.
           */

          ret = nxmutex_lock(&bch->lock);
          if (ret < 0)
            {
              return ret;
            }

          bch->dirty  = false;
          bch->sector = (size_t)-1;
          nxmutex_unlock(&bch->lock);
          goto ioctl_default;
        }

      case BIOC_XIPBASE:
#ifdef BCH_HAVE_XIP
        if (bch->inode->u.i_bops->ioctl == NULL)
          {
            return -ENOTTY;
          }

        /* Fall through */
#else
        return -ENOTTY;
#endif
      case BIOC_FLUSH:
        {
          /* Flush any dirty pages remaining in the cache */

          ret = nxmutex_lock(&bch->lock);
          if (ret < 0)
            {
              return ret;
            }

          ret = bchlib_flushsector(bch, false);
          nxmutex_unlock(&bch->lock);
          if (ret < 0)
            {
              break;
            }

          /* Go through */
        }

      /* Pass the IOCTL command on to the contained block driver. */

ioctl_default:
      default:
        {
          FAR struct inode *bchinode = bch->inode;

          /* Does the block driver support the ioctl method? */

          if (bchinode->u.i_bops->ioctl != NULL)
            {
              ret = bchinode->u.i_bops->ioctl(bchinode, cmd, arg);

              /* Drivers may not support command BIOC_FLUSH */

              if (ret == -ENOTTY && (cmd == BIOC_FLUSH ||
                  cmd == BIOC_DISCARD))
                {
                  ret = 0;
                }
            }
        }
        break;
    }

  return ret;
}

#ifdef BCH_HAVE_XIP
/****************************************************************************
 * Name: bch_munmap
 ****************************************************************************/

static int bch_munmap(FAR struct task_group_s *group,
                      FAR struct mm_map_entry_s *entry,
                      FAR void *start, size_t length)
{
  FAR struct file *filep = entry->priv.p;
  int ret;

  if (start != entry->vaddr || length < entry->length)
    {
      return -ENOSYS;
    }

  ret = mm_map_remove(get_group_mm(group), entry);
  if (ret >= 0)
    {
      file_put(filep);
    }

  return ret;
}

/****************************************************************************
 * Name: bch_mmap
 ****************************************************************************/

static int bch_mmap(FAR struct file *filep, FAR struct mm_map_entry_s *entry)
{
  FAR struct bchlib_s *bch = filep->f_inode->i_private;
  FAR void *base = NULL;
  uintptr_t end;
  int ret;

  /* Let rammap make a private copy for a writable private mapping. */

  if ((entry->prot & PROT_WRITE) != 0 && (entry->flags & MAP_PRIVATE) != 0)
    {
      return -ENOTTY;
    }

  if (entry->offset < 0 || entry->length == 0 || entry->prot == PROT_NONE)
    {
      return -EINVAL;
    }

  if ((uintmax_t)entry->offset > UINTPTR_MAX - entry->length)
    {
      return -EOVERFLOW;
    }

  end = (uintptr_t)entry->offset + entry->length;
  if (bch->sectsize == 0 || (end - 1) / bch->sectsize >= bch->nsectors)
    {
      return -EINVAL;
    }

  ret = bch_ioctl(filep, BIOC_XIPBASE, (unsigned long)(uintptr_t)&base);
  if (ret < 0)
    {
      return ret;
    }

  if ((entry->prot & PROT_WRITE) != 0)
    {
      return -EACCES;
    }

  if (base == NULL)
    {
      return -ENODEV;
    }

  if ((uintptr_t)base > UINTPTR_MAX - end)
    {
      return -EOVERFLOW;
    }

  /* Keep the block device open until the last mapping is removed. */

  file_ref(filep);
  entry->vaddr  = (FAR uint8_t *)base + entry->offset;
  entry->priv.p = filep;
  entry->munmap = bch_munmap;

  ret = mm_map_add(get_current_mm(), entry);
  if (ret < 0)
    {
      file_put(filep);
    }

  return ret;
}
#endif

/****************************************************************************
 * Name: bch_unlink
 *
 * Handle unlinking of the BCH device
 *
 ****************************************************************************/

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int bch_unlink(FAR struct inode *inode)
{
  FAR struct bchlib_s *bch;
  int ret = OK;

  DEBUGASSERT(inode->i_private);
  bch = inode->i_private;

  /* Get exclusive access to the BCH device */

  ret = nxmutex_lock(&bch->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Indicate that the driver has been unlinked */

  bch->unlinked = true;

  /* If there are no open references to the driver then teardown the BCH
   * device now.
   */

  if (bch->refs == 0)
    {
      /* Tear the driver down now.  bchlib_teardown() destroys and frees
       * the lock, so release it first.
       */

      nxmutex_unlock(&bch->lock);
      ret = bchlib_teardown((FAR void *)bch);

      /* bchlib_teardown() would only fail if there are outstanding
       * references on the device.  Since we know that is not true, it
       * should not fail at all.
       */

      DEBUGASSERT(ret >= 0);
      return ret;
    }

  nxmutex_unlock(&bch->lock);
  return ret;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/
