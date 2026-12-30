/****************************************************************************
 * fs/shm/shmfs.c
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

#include <assert.h>
#include <debug.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <sys/param.h>

#include <nuttx/nuttx.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/mm/map.h>
#include <nuttx/arch.h>
#include <nuttx/pgalloc.h>
#include <nuttx/sched.h>

#include "shm/shmfs.h"
#include "inode/inode.h"
#include "sched/sched.h"

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int shmfs_close(FAR struct file *filep);
static ssize_t shmfs_read(FAR struct file *filep, FAR char *buffer,
                          size_t buflen);
static ssize_t shmfs_write(FAR struct file *filep, FAR const char *buffer,
                           size_t buflen);
static int shmfs_truncate(FAR struct file *filep, off_t length);

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int shmfs_unlink(FAR struct inode *inode);
#endif

#ifdef CONFIG_FS_FILEMAP
static int shmfs_mmap(FAR struct file *filep,
                      FAR struct mm_map_entry_s *entry);
static int shmfs_munmap(FAR struct task_group_s *group,
                        FAR struct mm_map_entry_s *entry,
                        FAR void *start,
                        size_t length);
static int shmfs_unmap_area(FAR struct task_group_s *group,
                            FAR void *vaddr, size_t length);
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

const struct file_operations g_shmfs_operations =
{
  NULL,             /* open */
  shmfs_close,      /* close */
  shmfs_read,       /* read */
  shmfs_write,      /* write */
  NULL,             /* seek */
  NULL,             /* ioctl */
  shmfs_truncate,   /* truncate */
  NULL,             /* poll */
  NULL,             /* readv */
  NULL,             /* writev */
#ifdef CONFIG_FS_FILEMAP
  shmfs_mmap,       /* mmap */
#endif
#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
  shmfs_unlink      /* unlink */
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: shmfs_copy
 *
 * Description:
 *   Copy data between a buffer and a memory object.  In the kernel build
 *   the object is a list of single pages from the page pool, which are not
 *   always contiguous: copy page by page through the kernel address of
 *   each page.  In the other builds the object is one block of memory.
 *
 ****************************************************************************/

static void shmfs_copy(FAR struct shmfs_object_s *sho, off_t pos,
                       FAR char *buffer, size_t len, bool write)
{
#ifdef CONFIG_BUILD_KERNEL
  FAR uintptr_t *pages = (FAR uintptr_t *)sho->paddr;
  FAR char *vaddr;
  size_t offset;
  size_t n;

  while (len > 0)
    {
      offset = pos % MM_PGSIZE;
      n      = MIN(len, MM_PGSIZE - offset);
      vaddr  = (FAR char *)up_addrenv_page_vaddr(pages[pos / MM_PGSIZE]) +
               offset;

      if (write)
        {
          memcpy(vaddr, buffer, n);
        }
      else
        {
          memcpy(buffer, vaddr, n);
        }

      pos    += n;
      buffer += n;
      len    -= n;
    }
#else
  if (write)
    {
      memcpy((FAR char *)sho->paddr + pos, buffer, len);
    }
  else
    {
      memcpy(buffer, (FAR char *)sho->paddr + pos, len);
    }
#endif
}

/****************************************************************************
 * Name: shmfs_copy_buffer
 *
 * Description:
 *   Copy the first len bytes of the object's backing store into paddr, a
 *   buffer returned by shmfs_alloc_buffer().
 *
 ****************************************************************************/

static void shmfs_copy_buffer(FAR void *paddr,
                              FAR struct shmfs_object_s *sho, size_t len)
{
#ifdef CONFIG_BUILD_KERNEL
  FAR uintptr_t *dst = paddr;
  FAR uintptr_t *src = sho->paddr;
  size_t n;
  size_t i;

  for (i = 0; len > 0; i++, len -= n)
    {
      n = MIN(len, MM_PGSIZE);
      memcpy((FAR void *)up_addrenv_page_vaddr(dst[i]),
             (FAR const void *)up_addrenv_page_vaddr(src[i]), n);
    }
#else
  memcpy(paddr, sho->paddr, len);
#endif
}

/****************************************************************************
 * Name: shmfs_read
 ****************************************************************************/

static ssize_t shmfs_read(FAR struct file *filep, FAR char *buffer,
                          size_t buflen)
{
  FAR struct shmfs_object_s *sho;
  ssize_t nread;
  off_t startpos;

  DEBUGASSERT(filep->f_inode->i_private != NULL);

  sho = filep->f_inode->i_private;

  nread = nxmutex_lock(&sho->lock);
  if (nread < 0)
    {
      return nread;
    }

  startpos = filep->f_pos;
  if (startpos < 0 || (size_t)startpos >= sho->length)
    {
      nread = 0;
      goto out;
    }

  /* Handle attempts to read beyond the end of the file without overflowing
   * off_t when buflen is large.
   */

  nread = MIN(buflen, sho->length - (size_t)startpos);

  /* Copy data from the memory object to the user buffer */

  if (sho->paddr != NULL)
    {
      shmfs_copy(sho, startpos, buffer, nread, false);
      filep->f_pos += nread;
    }
  else
    {
      DEBUGASSERT(sho->length == 0 && nread == 0);
    }

out:
  nxmutex_unlock(&sho->lock);
  return nread;
}

/****************************************************************************
 * Name: shmfs_write
 ****************************************************************************/

static ssize_t shmfs_write(FAR struct file *filep, FAR const char *buffer,
                           size_t buflen)
{
  FAR struct shmfs_object_s *sho;
  ssize_t nwritten;
  off_t startpos;

  DEBUGASSERT(filep->f_inode->i_private != NULL);

  sho = filep->f_inode->i_private;

  nwritten = nxmutex_lock(&sho->lock);
  if (nwritten < 0)
    {
      return nwritten;
    }

  /* Handle attempts to write beyond the end of the file.
   * Doesn't support shm auto expand, truncate first.
   */

  startpos = filep->f_pos;
  if (startpos < 0 || (size_t)startpos > sho->length ||
      buflen > sho->length - (size_t)startpos)
    {
      nwritten = -EFBIG;
      goto out;
    }

  nwritten = buflen;

  /* Copy data from the user buffer to the memory object */

  if (sho->paddr != NULL)
    {
      shmfs_copy(sho, startpos, (FAR char *)buffer, nwritten, true);
      filep->f_pos += nwritten;
    }
  else
    {
      DEBUGASSERT(sho->length == 0 && nwritten == 0);
    }

out:
  nxmutex_unlock(&sho->lock);
  return nwritten;
}

/****************************************************************************
 * Name: shmfs_release
 ****************************************************************************/

static int shmfs_release(FAR struct inode *inode)
{
  /* If the file has been unlinked previously, delete the contents.
   * The inode is released after this call, hence checking if i_crefs <= 1.
   */

  if (inode->i_parent == NULL && atomic_read(&inode->i_crefs) <= 1)
    {
      shmfs_free_object(inode->i_private);
      inode->i_private = NULL;
    }

  return OK;
}

/****************************************************************************
 * Name: shmfs_close
 ****************************************************************************/

static int shmfs_close(FAR struct file *filep)
{
  /* Release the shmfs object. The object gets deleted if no-one has
   * reference to it (either mmap or open file) and the object has been
   * unlinked
   */

  return shmfs_release(filep->f_inode);
}

/****************************************************************************
 * Name: shmfs_truncate
 ****************************************************************************/

static int shmfs_truncate(FAR struct file *filep, off_t length)
{
  FAR struct shmfs_object_s *object;
  int ret = OK;

  if (length < 0)
    {
      return -EINVAL;
    }

  if ((uintmax_t)length > SIZE_MAX)
    {
      return -EFBIG;
    }

  object = filep->f_inode->i_private;
  DEBUGASSERT(object != NULL);

  nxmutex_lock(&object->lock);

  if (object->length == length)
    {
      goto out;
    }

  /* A mapping points into the backing store, possibly from another task
   * group, so it can only be replaced while the object is not mapped.
   */

  if (atomic_read(&object->nmaps) > 0 ||
      mm_map_exist(get_current_mm(), filep->f_inode))
    {
      ret = -EBUSY;
      goto out;
    }

  if (length == 0)
    {
      shmfs_free_buffer(object);
      filep->f_inode->i_size = 0;
    }
  else
    {
      FAR void *newpaddr = shmfs_alloc_buffer(length);

      if (newpaddr == NULL)
        {
          ret = -ENOMEM;
          goto out;
        }

      if (object->paddr != NULL)
        {
          shmfs_copy_buffer(newpaddr, object,
                            MIN(object->length, (size_t)length));
        }

      shmfs_free_buffer(object);
      object->paddr = newpaddr;
      object->length = length;
      filep->f_inode->i_size = length;
    }

out:
  nxmutex_unlock(&object->lock);
  return ret;
}

/****************************************************************************
 * Name: shmfs_unlink
 ****************************************************************************/

#ifndef CONFIG_DISABLE_PSEUDOFS_OPERATIONS
static int shmfs_unlink(FAR struct inode *inode)
{
  /* The caller holds one reference, and the name one more while it is in
   * the tree.  Both are released after we return.  No more references
   * means no open fd/mmap.
   */

  if (atomic_read(&inode->i_crefs) <= (inode->i_parent != NULL ? 2 : 1))
    {
      shmfs_free_object(inode->i_private);
      inode->i_private = NULL;
    }

  return OK;
}
#endif

#ifdef CONFIG_FS_FILEMAP
/****************************************************************************
 * Name: shmfs_map_object
 ****************************************************************************/

static int shmfs_map_object(FAR struct shmfs_object_s *object,
                            FAR void **vaddr)
{
  int ret = OK;

#ifdef CONFIG_BUILD_KERNEL
  /* Map the physical pages of the shm object with MMU. */

  FAR struct tcb_s *tcb = this_task();
  FAR struct task_group_s *group = tcb->group;
  FAR uintptr_t *pages = (FAR uintptr_t *)object->paddr;
  uintptr_t mapaddr;
  unsigned int npages;

  /* Find a free vaddr space that satisfies length */

  mapaddr = (uintptr_t)vm_alloc_region(get_group_mm(group), 0,
                                       object->length);
  if (mapaddr == 0)
    {
      return -ENOMEM;
    }

  /* Convert the region size to pages */

  npages = MM_NPAGES(object->length);

  /* Map the memory to user virtual address space */

  ret = up_shmat(pages, npages, mapaddr);
  if (ret < 0)
    {
      vm_release_region(get_group_mm(group), (FAR void *)mapaddr,
                        object->length);
    }
  else
    {
      *vaddr = (FAR void *)mapaddr;
    }
#else
  /* Use the physical address directly */

  *vaddr = object->paddr;
#endif

  return ret;
}

/****************************************************************************
 * Name: shmfs_add_map
 ****************************************************************************/

static int shmfs_add_map(FAR struct mm_map_entry_s *entry,
                         FAR struct inode *inode)
{
  FAR struct shmfs_object_s *object = inode->i_private;
  FAR struct mm_map_s *mm = get_current_mm();
  int ret;

  ret = mm_map_lock();
  if (ret < 0)
    {
      return ret;
    }

  if (mm_map_find(mm, entry->vaddr, entry->length))
    {
      /* Reuse the existing record. It already owns the inode reference
       * and mapping count released in shmfs_munmap; a second one would
       * never be dropped, since only this record is unmapped.
       */

      mm_map_unlock();
      return OK;
    }

  entry->munmap = shmfs_munmap;
  entry->priv.p = (FAR void *)inode;

  /* Bump nmaps before publishing the record so it cannot be unmapped
   * before its count exists; ftruncate() checks it under object->lock.
   */

  atomic_add(&object->nmaps, 1);
  ret = mm_map_add(mm, entry);
  if (ret == OK)
    {
      inode_addref(inode);
    }
  else
    {
      atomic_sub(&object->nmaps, 1);
    }

  mm_map_unlock();
  return ret;
}

/****************************************************************************
 * Name: shmfs_mmap
 ****************************************************************************/

static int shmfs_mmap(FAR struct file *filep,
                      FAR struct mm_map_entry_s *entry)
{
  FAR struct shmfs_object_s *object;
  int ret = -EINVAL;

  /* We don't support offset at the moment, just mapping the whole object */

  if (entry->offset != 0)
    {
      return ret;
    }

  object = filep->f_inode->i_private;
  DEBUGASSERT(object != NULL);

  nxmutex_lock(&object->lock);

  /* Not truncated yet */

  if (object->paddr == NULL)
    {
      nxmutex_unlock(&object->lock);
      return -EINVAL;
    }

#ifndef CONFIG_BUILD_KERNEL
  /* Without an MMU mapping the object address is returned directly, so
   * a mapping longer than the page-rounded backing would expose adjacent
   * heap memory.
   */

  if (entry->length > ALIGN_UP(object->length, sysconf(_SC_PAGESIZE)))
    {
      nxmutex_unlock(&object->lock);
      return -EINVAL;
    }
#endif

  ret = shmfs_map_object(object, &entry->vaddr);

  nxmutex_unlock(&object->lock);

  if (ret >= 0)
    {
      ret = shmfs_add_map(entry, filep->f_inode);
      if (ret < 0)
        {
          shmfs_unmap_area(nxsched_self()->group, entry->vaddr,
                           entry->length);
          return ret;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: shmfs_unmap_object
 ****************************************************************************/

static int shmfs_unmap_area(FAR struct task_group_s *group,
                            FAR void *vaddr, size_t length)
{
  int ret = OK;

#ifdef CONFIG_BUILD_KERNEL
  unsigned int npages;

  /* A NULL group means the process is exiting and its MMU mappings must
   * not be touched; only the bookkeeping is left, as in shmdt().
   */

  if (group)
    {
      npages = MM_NPAGES(length);

      /* Unmap the memory from user virtual address space */

      ret = up_shmdt((uintptr_t)vaddr, npages);
      if (ret < 0)
        {
          return ret;
        }

      /* Free the virtual address space */

      vm_release_region(get_group_mm(group), vaddr, length);
    }
#endif

  return ret;
}

/****************************************************************************
 * Name: shmfs_munmap_partial
 *
 * Description:
 *   Shrink the mapping, or split it in two when the middle is unmapped.
 *   Each resulting mapping holds one inode reference.  The object's pages
 *   stay allocated until its last mapping is removed.
 *
 ****************************************************************************/

static int shmfs_munmap_partial(FAR struct task_group_s *group,
                                FAR struct mm_map_entry_s *entry,
                                FAR void *start, size_t length)
{
  FAR struct mm_map_s *mm = get_group_mm(group);
  FAR struct shmfs_object_s *object;
  FAR char *entry_end = (FAR char *)entry->vaddr + entry->length;
  FAR char *unmap_end = (FAR char *)start + length;
  off_t head;
  off_t tail;
  int ret;

#ifdef CONFIG_BUILD_KERNEL
  /* The MMU unmaps whole pages, so the bookkeeping must use the same
   * page-rounded range.
   */

  if (!MM_ISALIGNED(start))
    {
      return -EINVAL;
    }

  unmap_end = (FAR char *)MIN(MM_PGALIGNUP(unmap_end),
                              (uintptr_t)entry_end);
  length    = unmap_end - (FAR char *)start;
  if (start == entry->vaddr && unmap_end == entry_end)
    {
      return shmfs_munmap(group, entry, start, length);
    }
#endif

  head = (FAR char *)start - (FAR char *)entry->vaddr;
  tail = entry_end - unmap_end;

  if (head > 0 && tail > 0)
    {
      FAR struct mm_map_entry_s *added = NULL;
      struct mm_map_entry_s tailmap = *entry;

      tailmap.vaddr  = unmap_end;
      tailmap.length = tail;
      tailmap.offset = entry->offset + head + length;

      /* Track the tail before unmapping, so that a failure leaves only
       * this entry to undo.
       */

      ret = mm_map_add(mm, &tailmap);
      if (ret < 0)
        {
          return ret;
        }

      ret = shmfs_unmap_area(group, start, length);
      if (ret < 0)
        {
          do
            {
              added = mm_map_next(mm, added);
            }
          while (added != NULL && (added == entry ||
                 added->vaddr != tailmap.vaddr ||
                 added->length != tailmap.length));

          mm_map_remove(mm, added);
          return ret;
        }

      entry->length = head;
      inode_addref((FAR struct inode *)entry->priv.p);

      object = ((FAR struct inode *)entry->priv.p)->i_private;
      atomic_add(&object->nmaps, 1);
      return OK;
    }

  ret = shmfs_unmap_area(group, start, length);
  if (ret < 0)
    {
      return ret;
    }

  if (tail > 0)
    {
      entry->vaddr   = unmap_end;
      entry->offset += length;
      entry->length  = tail;
    }
  else
    {
      entry->length = head;
    }

  return OK;
}

/****************************************************************************
 * Name: shmfs_munmap
 ****************************************************************************/

static int shmfs_munmap(FAR struct task_group_s *group,
                        FAR struct mm_map_entry_s *entry,
                        FAR void *start,
                        size_t length)
{
  FAR struct shmfs_object_s *object;
  FAR struct inode *inode;
  int ret;

  if (start != entry->vaddr || length != entry->length)
    {
      return shmfs_munmap_partial(group, entry, start, length);
    }

  inode = (FAR struct inode *)entry->priv.p;

  /* Unmap the virtual memory area from the user's address space */

  ret = shmfs_unmap_area(group, entry->vaddr, entry->length);

  /* Release the shmfs object. The object gets deleted if no-one has
   * reference to it (either mmap or open file) and the object has been
   * unlinked
   */

  if (ret == OK)
    {
      object = inode->i_private;
      atomic_sub(&object->nmaps, 1);

      ret = shmfs_release(inode);
    }

  /* Unkeep the inode when unmapped, decrease refcount */

  if (ret == OK)
    {
      inode_release(inode);

      /* Remove the mapping. */

      ret = mm_map_remove(get_group_mm(group), entry);
    }

  return ret;
}
#endif /* CONFIG_FS_FILEMAP */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: shmfs_initialize
 *
 * Description:
 *   Create the directory of the shared memory objects
 *   (CONFIG_FS_SHMFS_VFS_PATH) at boot, so that it exists before the first
 *   object does.  Anyone can create an object in it (mode 1777).
 *
 ****************************************************************************/

void shmfs_initialize(void)
{
  int ret;

  ret = register_pseudodir(CONFIG_FS_SHMFS_VFS_PATH, 01777);
  if (ret < 0 && ret != -EEXIST)
    {
      ferr("ERROR: Failed to create %s: %d\n", CONFIG_FS_SHMFS_VFS_PATH,
           ret);
    }
}
