/****************************************************************************
 * fs/procfs/fs_procfs.c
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

#include <sys/param.h>
#include <sys/types.h>
#include <sys/mman.h>
#include <sys/statfs.h>
#include <sys/stat.h>

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <fnmatch.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/sched.h>
#include <nuttx/signal.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mm/mempool.h>
#include <nuttx/rwsem.h>
#include <nuttx/fs/fs.h>
#include <nuttx/fs/procfs.h>

#include "inode/inode.h"
#include "mount/mount.h"
#include "sched/sched.h"
#include "fs_heap.h"
#include "fs_procfs.h"

/****************************************************************************
 * External Definitions
 ****************************************************************************/

extern const struct procfs_operations g_clk_operations;
extern const struct procfs_operations g_cpuinfo_operations;
extern const struct procfs_operations g_cpuload_operations;
#ifdef CONFIG_SCHED_CRITMONITOR_PROCFS
extern const struct procfs_operations g_critmon_operations;
#endif
extern const struct procfs_operations g_fdt_operations;
#ifdef CONFIG_SCHED_IRQMONITOR_PROCFS
extern const struct procfs_operations g_irq_operations;
#endif
#ifdef CONFIG_DEBUG_IOB
extern const struct procfs_operations g_iobinfo_operations;
#endif
#if defined(CONFIG_LIBC_BACKTRACE_DEPTH) && CONFIG_LIBC_BACKTRACE_DEPTH > 0
extern const struct procfs_operations g_backtrace_operations;
#endif
extern const struct procfs_operations g_meminfo_operations;
extern const struct procfs_operations g_memdump_operations;
extern const struct procfs_operations g_mempool_operations;
#if !defined(CONFIG_FS_PROCFS_EXCLUDE_MEMINFO) && \
    defined(CONFIG_MM_HEAP_FORBID)
extern const struct procfs_operations g_mmforbid_operations;
#endif
extern const struct procfs_operations g_module_operations;
extern const struct procfs_operations g_pm_operations;
extern const struct procfs_operations g_proc_operations;
extern const struct procfs_operations g_tcbinfo_operations;
extern const struct procfs_operations g_thermal_operations;
extern const struct procfs_operations g_uptime_operations;
extern const struct procfs_operations g_version_operations;
extern const struct procfs_operations g_pressure_operations;
#if defined(CONFIG_FS_PROFILER) && defined(CONFIG_FS_PROCFS_PROFILER)
extern const struct procfs_operations g_fsprofile_operations;
#endif

/* This is not good.  These are implemented in other sub-systems.  Having to
 * deal with them here is not a good coupling. What is really needed is a
 * run-time procfs registration system vs. a build time, fixed procfs
 * configuration.
 */

extern const struct procfs_operations g_mount_operations;
extern const struct procfs_operations g_net_operations;
extern const struct procfs_operations g_netroute_operations;
extern const struct procfs_operations g_part_operations;
extern const struct procfs_operations g_smartfs_procfs_operations;

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Table of all known / pre-registered procfs handlers / participants. */

static const struct procfs_entry_s g_procfs_entries[] =
{
#ifndef CONFIG_FS_PROCFS_EXCLUDE_PROCESS
  { "[0-9]*/**",    &g_proc_operations,     PROCFS_UNKOWN_TYPE, 0    },
  { "[0-9]*",       &g_proc_operations,     PROCFS_DIR_TYPE,    0    },
#endif

#if defined(CONFIG_LIBC_BACKTRACE_DEPTH) && CONFIG_LIBC_BACKTRACE_DEPTH > 0
  { "backtrace",    &g_backtrace_operations, PROCFS_FILE_TYPE,  0666 },
#endif

#if defined(CONFIG_CLK) && !defined(CONFIG_FS_PROCFS_EXCLUDE_CLK)
  { "clk",          &g_clk_operations,      PROCFS_FILE_TYPE,   0444 },
#endif

#if defined(CONFIG_ARCH_HAVE_CPUINFO) && !defined(CONFIG_FS_PROCFS_EXCLUDE_CPUINFO)
  { "cpuinfo",      &g_cpuinfo_operations,  PROCFS_FILE_TYPE,   0444 },
#endif

#if !defined(CONFIG_SCHED_CPULOAD_NONE) && \
    !defined(CONFIG_FS_PROCFS_EXCLUDE_CPULOAD)
  { "cpuload",      &g_cpuload_operations,  PROCFS_FILE_TYPE,   0444 },
#endif

#ifdef CONFIG_SCHED_CRITMONITOR_PROCFS
  { "critmon",      &g_critmon_operations,  PROCFS_FILE_TYPE,   0666 },
#endif

#if defined(CONFIG_DEVICE_TREE) && !defined(CONFIG_FS_PROCFS_EXCLUDE_FDT)
  { "fdt",          &g_fdt_operations,      PROCFS_FILE_TYPE,   0444 },
#endif

#ifndef CONFIG_FS_PROCFS_EXCLUDE_BLOCKS
  { "fs/blocks",    &g_mount_operations,    PROCFS_FILE_TYPE,   0444 },
#endif

#ifndef CONFIG_FS_PROCFS_EXCLUDE_MOUNT
  { "fs/mount",     &g_mount_operations,    PROCFS_FILE_TYPE,   0444 },
#endif

#if defined(CONFIG_FS_SMARTFS) && !defined(CONFIG_FS_PROCFS_EXCLUDE_SMARTFS)
  { "fs/smartfs**", &g_smartfs_procfs_operations, PROCFS_UNKOWN_TYPE, 0 },
#endif

#ifndef CONFIG_FS_PROCFS_EXCLUDE_USAGE
  { "fs/usage",     &g_mount_operations,    PROCFS_FILE_TYPE,   0444 },
#endif

#ifdef CONFIG_SCHED_IRQMONITOR_PROCFS
  { "irqs",         &g_irq_operations,      PROCFS_FILE_TYPE,   0666 },
#endif

#ifdef CONFIG_DEBUG_IOB
  { "iobinfo",     &g_iobinfo_operations,  PROCFS_FILE_TYPE,   0444 },
#endif

#ifndef CONFIG_FS_PROCFS_EXCLUDE_MEMINFO
#  ifndef CONFIG_FS_PROCFS_EXCLUDE_MEMDUMP
  { "memdump",      &g_memdump_operations,  PROCFS_FILE_TYPE,   0666 },
#  endif
#  ifdef CONFIG_MM_HEAP_FORBID
  { "mmforbid",     &g_mmforbid_operations, PROCFS_FILE_TYPE,   0666 },
#  endif
  { "meminfo",      &g_meminfo_operations,  PROCFS_FILE_TYPE,   0444 },
#endif

#ifndef CONFIG_FS_PROCFS_EXCLUDE_MEMPOOL
  { "mempool",      &g_mempool_operations,  PROCFS_FILE_TYPE,   0666 },
#endif

#if defined(CONFIG_MODULE) && !defined(CONFIG_FS_PROCFS_EXCLUDE_MODULE)
  { "modules",      &g_module_operations,   PROCFS_FILE_TYPE,   0444 },
#endif

#if defined(CONFIG_NET) && !defined(CONFIG_FS_PROCFS_EXCLUDE_NET)
  { "net",          &g_net_operations,      PROCFS_DIR_TYPE,    0444 },
#  if defined(CONFIG_NET_ROUTE) && !defined(CONFIG_FS_PROCFS_EXCLUDE_ROUTE)
  { "net/route",    &g_netroute_operations, PROCFS_DIR_TYPE,    0444 },
  { "net/route/**", &g_netroute_operations, PROCFS_UNKOWN_TYPE, 0    },
#  endif
  { "net/**",       &g_net_operations,      PROCFS_UNKOWN_TYPE, 0    },
#endif

#if defined(CONFIG_MTD_PARTITION) && !defined(CONFIG_FS_PROCFS_EXCLUDE_PARTITIONS)
  { "partitions",   &g_part_operations,     PROCFS_FILE_TYPE,   0444 },
#endif

#if defined(CONFIG_PM) && defined(CONFIG_PM_PROCFS)
  { "pm",           &g_pm_operations,       PROCFS_DIR_TYPE,    0444 },
  { "pm/**",        &g_pm_operations,       PROCFS_UNKOWN_TYPE, 0    },
#endif

#ifdef CONFIG_FS_PROCFS_INCLUDE_PRESSURE
  { "pressure",     &g_pressure_operations, PROCFS_DIR_TYPE,    0555 },
  { "pressure/**",  &g_pressure_operations, PROCFS_FILE_TYPE,   0    },
#endif

#ifndef CONFIG_FS_PROCFS_EXCLUDE_PROCESS
  { "self",         &g_proc_operations,     PROCFS_DIR_TYPE,    0    },
  { "self/**",      &g_proc_operations,     PROCFS_UNKOWN_TYPE, 0    },
#endif

#if defined(CONFIG_ARCH_HAVE_TCBINFO) && !defined(CONFIG_FS_PROCFS_EXCLUDE_TCBINFO)
  { "tcbinfo",      &g_tcbinfo_operations,  PROCFS_FILE_TYPE,   0444 },
#endif

#ifdef CONFIG_THERMAL_PROCFS
  { "thermal",      &g_thermal_operations,  PROCFS_DIR_TYPE,    0444 },
  { "thermal/**",   &g_thermal_operations,  PROCFS_UNKOWN_TYPE, 0    },
#endif

#ifndef CONFIG_FS_PROCFS_EXCLUDE_UPTIME
  { "uptime",       &g_uptime_operations,   PROCFS_FILE_TYPE,   0444 },
#endif

#ifndef CONFIG_FS_PROCFS_EXCLUDE_VERSION
  { "version",      &g_version_operations,  PROCFS_FILE_TYPE,   0444 },
#endif
#if defined(CONFIG_FS_PROFILER) && defined(CONFIG_FS_PROCFS_PROFILER)
  { "profile",      &g_fsprofile_operations,  PROCFS_FILE_TYPE,   0444 },
#endif
};

#ifdef CONFIG_FS_PROCFS_REGISTER
static DEFINE_PER_CPU_BSS_BMP(struct dq_queue_s, g_procfs_dynentries);
#define g_procfs_dynentries this_cpu_var_bmp(g_procfs_dynentries)
static DEFINE_PER_CPU_BMP(rw_semaphore_t, g_procfs_dynlock) =
  RWSEM_INITIALIZER;
#define g_procfs_dynlock this_cpu_var_bmp(g_procfs_dynlock)
#endif

static const uint8_t g_procfs_entrycount = sizeof(g_procfs_entries) /
                                           sizeof(struct procfs_entry_s);

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

/* File system methods */

static int     procfs_open(FAR struct file *filep, FAR const char *relpath,
                 int oflags, mode_t mode);
static int     procfs_close(FAR struct file *filep);
static ssize_t procfs_read(FAR struct file *filep, FAR char *buffer,
                 size_t buflen);
static ssize_t procfs_write(FAR struct file *filep, FAR const char *buffer,
                 size_t buflen);
static int     procfs_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                 bool setup);
static int     procfs_ioctl(FAR struct file *filep, int cmd,
                 unsigned long arg);
#ifdef CONFIG_FS_FILEMAP
static int     procfs_mmap(FAR struct file *filep,
                 FAR struct mm_map_entry_s *map);
#endif

static int     procfs_dup(FAR const struct file *oldp,
                 FAR struct file *newp);
static int     procfs_fstat(FAR const struct file *filep,
                 FAR struct stat *buf);

static int     procfs_opendir(FAR struct inode *mountpt,
                 FAR const char *relpath, FAR struct fs_dirent_s **dir);
static int     procfs_closedir(FAR struct inode *mountpt,
                 FAR struct fs_dirent_s *dir);
static int     procfs_readdir(FAR struct inode *mountpt,
                 FAR struct fs_dirent_s *dir, FAR struct dirent *entry);
static int     procfs_rewinddir(FAR struct inode *mountpt,
                 FAR struct fs_dirent_s *dir);

static int     procfs_bind(FAR struct inode *blkdriver,
                 FAR const void *data, FAR void **handle);
static int     procfs_unbind(FAR void *handle, FAR struct inode **blkdriver,
                 unsigned int flags);
static int     procfs_statfs(FAR struct inode *mountpt,
                 FAR struct statfs *buf);

static int     procfs_stat(FAR struct inode *mountpt,
                 FAR const char *relpath, FAR struct stat *buf);
static int     procfs_unlink(FAR struct inode *mountpt,
                 FAR const char *relpath);

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* See fs_mount.c -- this structure is explicitly externed there.
 * We use the old-fashioned kind of initializers so that this will compile
 * with any compiler.
 */

const struct mountpt_operations g_procfs_operations =
{
  procfs_open,       /* open */
  procfs_close,      /* close */
  procfs_read,       /* read */
  procfs_write,      /* write */
  NULL,              /* seek */
  procfs_ioctl,      /* ioctl */
  NULL,              /* truncate */
  procfs_poll,       /* poll */
  NULL,              /* readv */
  NULL,              /* writev */
#ifdef CONFIG_FS_FILEMAP
  procfs_mmap,       /* mmap */
#endif

  NULL,              /* sync */
  procfs_dup,        /* dup */
  procfs_fstat,      /* fstat */
  NULL,              /* fchstat */

  procfs_opendir,    /* opendir */
  procfs_closedir,   /* closedir */
  procfs_readdir,    /* readdir */
  procfs_rewinddir,  /* rewinddir */

  procfs_bind,       /* bind */
  procfs_unbind,     /* unbind */
  procfs_statfs,     /* statfs */

  procfs_unlink,     /* unlink */
  NULL,              /* mkdir */
  NULL,              /* rmdir */
  NULL,              /* rename */
  procfs_stat,       /* stat */
  NULL               /* chstat */
};

/* Level 0 contains the directory of active tasks in addition to other
 * statically registered entries with custom handlers.  This structure
 * contains a snapshot of the active tasks when the directory is first
 * opened.
 */

struct procfs_level0_s
{
  struct procfs_dir_priv_s base;         /* Base struct for ProcFS dir */

  /* Our private data */

  uint8_t lastlen;                       /* Length of lastread */
  char lastread[NAME_MAX + 1];           /* Name of the last entry reported */
  pid_t pid[1];                          /* Snapshot of all active task IDs */
};

/* Level 1 is an internal virtual directory (such as /proc/fs) which
 * will contain one or more additional static entries based on the
 * configuration.
 */

struct procfs_level1_s
{
  struct procfs_dir_priv_s base;     /* Base struct for ProcFS dir */

  /* Our private data */

  uint8_t lastlen;                   /* Length of lastread */
  uint8_t subdirlen;                 /* Length of the subdir search */
  uint16_t firstindex;               /* Index of 1st entry matching this subdir */
  char lastread[NAME_MAX + 1];       /* Name of the last entry reported */
  char prefix[1];                    /* Subdir prefix for dynamic matching */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

#if CONFIG_FS_PROCFS_PREALLOC_LEVEL0 > 0

#define PROCFS_LEVEL0_BLKSIZE \
    (sizeof(struct procfs_level0_s) + \
     sizeof(pid_t) * CONFIG_FS_PROCFS_LEVEL0_MAX_PIDS)

/* Static mempool: prealloc slots, no dynamic expansion, per-CPU on BMP.
 * Requests that cannot be served fall back to the heap.
 */

MEMPOOL_DEFINE_BMP_WITH_ALLOC(g_procfs_level0_pool,
                              PROCFS_LEVEL0_BLKSIZE,
                              CONFIG_FS_PROCFS_PREALLOC_LEVEL0,
                              CONFIG_FS_PROCFS_PREALLOC_LEVEL0,
                              0, NULL, NULL);
#define g_procfs_level0_pool this_cpu_var_bmp(g_procfs_level0_pool)

#endif /* CONFIG_FS_PROCFS_PREALLOC_LEVEL0 > 0 */

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: procfs_level0_alloc
 *
 * Description:
 *   Allocate a zeroed level0 directory structure that can hold num PIDs.
 *   Use the pre-allocated pool when the request fits and a slot is free,
 *   otherwise fall back to the heap.
 *
 ****************************************************************************/

static FAR struct procfs_level0_s *procfs_level0_alloc(size_t num)
{
#if CONFIG_FS_PROCFS_PREALLOC_LEVEL0 > 0
  FAR struct procfs_level0_s *level0;

  if (num <= CONFIG_FS_PROCFS_LEVEL0_MAX_PIDS)
    {
      level0 = mempool_tryallocate(&g_procfs_level0_pool);
      if (level0 != NULL)
        {
          memset(level0, 0, PROCFS_LEVEL0_BLKSIZE);
          return level0;
        }
    }

  fwarn("WARNING: level0 falls back to heap, num=%zu\n", num);
#endif

  return fs_heap_zalloc(sizeof(struct procfs_level0_s) +
                        sizeof(pid_t) * num);
}

/****************************************************************************
 * Name: procfs_level0_free
 ****************************************************************************/

static void procfs_level0_free(FAR struct procfs_level0_s *level0)
{
#if CONFIG_FS_PROCFS_PREALLOC_LEVEL0 > 0
  if (mempool_member(&g_procfs_level0_pool, level0))
    {
      mempool_release(&g_procfs_level0_pool, level0);
      return;
    }
#endif

  fs_heap_free(level0);
}

#ifndef CONFIG_FS_PROCFS_EXCLUDE_PROCESS

/****************************************************************************
 * Name: procfs_enum
 ****************************************************************************/

static void procfs_enum(FAR struct tcb_s *tcb, FAR void *arg)
{
  FAR struct procfs_level0_s *dir = (FAR struct procfs_level0_s *)arg;
  int index;

  DEBUGASSERT(dir);

  /* Add the PID to the list */

  if (dir->base.index >= dir->base.nentries)
    {
      return;
    }

  index = dir->base.index;
  dir->pid[index] = tcb->pid;
  dir->base.index = index + 1;
}

/****************************************************************************
 * Name: procfs_sort_pid
 ****************************************************************************/

static void procfs_sort_pid(FAR struct procfs_level0_s *level0)
{
  pid_t pid;
  int i;
  int j;

  /* Sort the process id by Bubble.
   * FIXME: improve searching algorithm.
   */

  for (i = 0; i < level0->base.nentries; i++)
    {
      for (j = 0; j < level0->base.nentries - 1 - i; j++)
        {
          if (level0->pid[j] > level0->pid[j + 1])
            {
              pid = level0->pid[j];
              level0->pid[j] = level0->pid[j + 1];
              level0->pid[j + 1] = pid;
            }
        }
    }
}
#endif

/****************************************************************************
 * Name: procfs_open
 ****************************************************************************/

static int procfs_open(FAR struct file *filep, FAR const char *relpath,
                       int oflags, mode_t mode)
{
  FAR struct procfs_file_s *attr;
  int x;
  int ret = -ENOENT;

  finfo("Open '%s'\n", relpath);

  /* Perform the stat based on the procfs_entry operations */

  for (x = 0; x < g_procfs_entrycount; x++)
    {
      /* Test if the path matches this entry's specification */

      if (fnmatch(g_procfs_entries[x].pathpattern, relpath, 0) == 0)
        {
          mode = g_procfs_entries[x].mode;
          if (g_procfs_entries[x].type == PROCFS_DIR_TYPE)
            {
              return -EISDIR;
            }

          /* Check if the mode is set and if the user has the right
           * to read or write.
           */

          if (mode != 0 &&
              ((((oflags & O_ACCMODE) != O_WRONLY) && !(mode & S_IRUSR) &&
                !g_procfs_entries[x].ops->read) ||
               (((oflags & O_ACCMODE) != O_RDONLY) && !(mode & S_IWUSR) &&
                !g_procfs_entries[x].ops->write)))
            {
              return -EACCES;
            }

          /* Match found!  Stat using this procfs entry */

          DEBUGASSERT(g_procfs_entries[x].ops &&
                      g_procfs_entries[x].ops->open);

          filep->f_priv = (FAR void *)&g_procfs_entries[x];
          ret = g_procfs_entries[x].ops->open(filep, relpath, oflags, mode);
          if (ret == OK)
            {
              DEBUGASSERT(filep->f_priv);

              attr = filep->f_priv;
              attr->procfsentry = &g_procfs_entries[x];
              attr->ino = inode_hash(INODE_HASH_INIT, relpath);
              attr->relpath = fs_heap_strdup(relpath);
              if (attr->relpath == NULL)
                {
                  procfs_close(filep);
                  ret = -ENOMEM;
                }

              break;
            }
        }
    }

#ifdef CONFIG_FS_PROCFS_REGISTER
  if (ret == -ENOENT)
    {
      FAR struct procfs_entry_s *entry;

      procfs_rlock();

      dq_for_every_entry(&g_procfs_dynentries, entry,
                         struct procfs_entry_s, node)
        {
          if (fnmatch(entry->pathpattern, relpath, 0) == 0)
            {
              filep->f_priv = entry;
              ret = entry->ops->open(filep, relpath, oflags, mode);
              if (ret == OK)
                {
                  DEBUGASSERT(filep->f_priv);

                  attr = filep->f_priv;
                  attr->procfsentry = entry;
                  attr->ino = inode_hash(INODE_HASH_INIT, relpath);
                  attr->relpath = fs_heap_strdup(relpath);
                  if (attr->relpath == NULL)
                    {
                      procfs_close(filep);
                      ret = -ENOMEM;
                    }

                  break;
                }
            }
        }

      procfs_runlock();
    }
#endif

  return ret;
}

/****************************************************************************
 * Name: procfs_close
 ****************************************************************************/

static int procfs_close(FAR struct file *filep)
{
  FAR struct procfs_file_s *attr;
  FAR char *relpath;
  int ret = OK;

  /* Recover our private data from the struct file instance */

  attr = (FAR struct procfs_file_s *)filep->f_priv;
  DEBUGASSERT(attr);

  /* The handler frees attr, so save relpath first */

  relpath = attr->relpath;

  /* Release the file attributes structure */

  if (attr->procfsentry->ops->close != NULL)
    {
      ret = attr->procfsentry->ops->close(filep);
    }
  else
    {
      fs_heap_free(attr);
    }

  fs_heap_free(relpath);
  filep->f_priv = NULL;
  return ret;
}

/****************************************************************************
 * Name: procfs_read
 ****************************************************************************/

static ssize_t procfs_read(FAR struct file *filep, FAR char *buffer,
                           size_t buflen)
{
  FAR struct procfs_file_s *handler;

  finfo("buffer=%p buflen=%d\n", buffer, (int)buflen);

  /* Recover our private data from the struct file instance */

  handler = (FAR struct procfs_file_s *)filep->f_priv;
  DEBUGASSERT(handler);

  /* Call the handler's read routine */

  if (handler->procfsentry->ops->read)
    {
      return handler->procfsentry->ops->read(filep, buffer, buflen);
    }

  return 0;
}

/****************************************************************************
 * Name: procfs_write
 ****************************************************************************/

static ssize_t procfs_write(FAR struct file *filep, FAR const char *buffer,
                            size_t buflen)
{
  FAR struct procfs_file_s *handler;

  finfo("buffer=%p buflen=%d\n", buffer, (int)buflen);

  /* Recover our private data from the struct file instance */

  handler = (FAR struct procfs_file_s *)filep->f_priv;
  DEBUGASSERT(handler);

  /* Call the handler's write routine */

  if (handler->procfsentry->ops->write)
    {
      return handler->procfsentry->ops->write(filep, buffer, buflen);
    }

  return 0;
}

static int procfs_poll(FAR struct file *filep, FAR struct pollfd_s *fds,
                       bool setup)
{
  FAR struct procfs_file_s *handler;

  finfo("fds=%p setup=%d\n", fds, setup);

  /* Recover our private data from the struct file instance */

  handler = (FAR struct procfs_file_s *)filep->f_priv;
  DEBUGASSERT(handler);

  /* Call the handler's poll routine */

  if (handler->procfsentry->ops->poll)
    {
      return handler->procfsentry->ops->poll(filep, fds, setup);
    }

  return -ENOSYS;
}

/****************************************************************************
 * Name: procfs_ioctl
 ****************************************************************************/

static int procfs_ioctl(FAR struct file *filep, int cmd, unsigned long arg)
{
  finfo("cmd: %d arg: %08lx\n", cmd, arg);

  /* No IOCTL commands supported */

  return -ENOTTY;
}

#ifdef CONFIG_FS_FILEMAP
/****************************************************************************
 * Name: procfs_mmap
 *
 * Description:
 *   procfs content is generated on read and has no backing store to share,
 *   so a MAP_SHARED mapping is refused.  -ENOTTY lets file_mmap_() give a
 *   private mapping a copy through rammap().
 *
 ****************************************************************************/

static int procfs_mmap(FAR struct file *filep,
                       FAR struct mm_map_entry_s *map)
{
  if ((map->flags & MAP_SHARED) != 0)
    {
      return -ENODEV;
    }

  return -ENOTTY;
}
#endif

/****************************************************************************
 * Name: procfs_dup
 *
 * Description:
 *   Duplicate open file data in the new file structure.
 *
 ****************************************************************************/

static int procfs_dup(FAR const struct file *oldp, FAR struct file *newp)
{
  FAR struct procfs_file_s *handler;
  int ret;

  finfo("Dup %p->%p\n", oldp, newp);

  /* Recover our private data from the old struct file instance */

  handler = (FAR struct procfs_file_s *)oldp->f_priv;
  DEBUGASSERT(handler);

  if (handler->procfsentry->ops->open)
    {
      /* Open the new file the same way as procfs_open() does */

      newp->f_priv = (FAR void *)handler->procfsentry;
      ret = handler->procfsentry->ops->open(newp, handler->relpath,
                  oldp->f_oflags, handler->procfsentry->mode);
      if (ret == OK)
        {
          FAR struct procfs_file_s *newhandler;

          newhandler = (FAR struct procfs_file_s *)newp->f_priv;

          DEBUGASSERT(newhandler);
          newhandler->procfsentry = handler->procfsentry;
          newhandler->ino = handler->ino;
          newhandler->relpath = fs_heap_strdup(handler->relpath);
          if (newhandler->relpath == NULL)
            {
              procfs_close(newp);
              return -ENOMEM;
            }

          return ret;
        }
      else
        {
          return ret;
        }
    }

  return -ENOSYS;
}

/****************************************************************************
 * Name: procfs_fstat
 *
 * Description:
 *   Obtain information about an open file associated with the file
 *   descriptor 'fd', and will write it to the area pointed to by 'buf'.
 *
 ****************************************************************************/

static int procfs_fstat(FAR const struct file *filep, FAR struct stat *buf)
{
  FAR struct procfs_file_s *handler;

  finfo("buf=%p\n", buf);

  /* Recover our private data from the struct file instance */

  handler = (FAR struct procfs_file_s *)filep->f_priv;
  DEBUGASSERT(handler);

  /* The procfs file system contains only directory and data file entries.
   * Since the file has been opened, we know that this is a data file and,
   * at a minimum, readable.
   */

  memset(buf, 0, sizeof(struct stat));
  buf->st_ino  = handler->ino;
  buf->st_mode = S_IFREG | S_IROTH | S_IRGRP | S_IRUSR;

  /* If the write method is provided, then let's also claim that the file is
   * writable.
   */

  if (handler->procfsentry->ops->write != NULL)
    {
      buf->st_mode |= S_IWOTH | S_IWGRP | S_IWUSR;
    }

  return OK;
}

/****************************************************************************
 * Name: procfs_alloc_level1
 *
 * Description:
 *   Allocate and initialize a level1 directory entry for subdirectory
 *   enumeration.  Used by both the static and dynamic opendir paths.
 *
 ****************************************************************************/

static FAR struct procfs_level1_s *
procfs_alloc_level1(uint16_t firstindex, FAR const char *subdir,
                    uint8_t subdirlen)
{
  FAR struct procfs_level1_s *level1;

  /* The prefix is copied: a dynamic entry it came from may be removed
   * while the directory is open.
   */

  level1 = (FAR struct procfs_level1_s *)
     fs_heap_zalloc(sizeof(struct procfs_level1_s) + subdirlen);
  if (level1)
    {
      level1->base.level = 1;
      level1->base.index = firstindex;
      level1->firstindex = firstindex;
      level1->subdirlen = subdirlen;
      memcpy(level1->prefix, subdir, subdirlen);
    }

  return level1;
}

#ifdef CONFIG_FS_PROCFS_REGISTER
/****************************************************************************
 * Name: procfs_isdup
 *
 * Description:
 *   Test whether the first path segment of name is the name reported last.
 *   Entries sharing a directory are listed next to each other, so this
 *   skips every entry of a directory but the first.
 *
 ****************************************************************************/

static bool procfs_isdup(FAR const char *lastread, uint8_t lastlen,
                         FAR const char *name)
{
  return lastlen > 0 && strncmp(name, lastread, lastlen) == 0 &&
         name[lastlen] == '/';
}
#endif

/****************************************************************************
 * Name: procfs_setlast
 *
 * Description:
 *   Remember the first path segment of name as the name reported last.  It
 *   is copied, as the entry it comes from may be removed before the next
 *   readdir().
 *
 * Returned Value:
 *   The length of the segment.
 *
 ****************************************************************************/

static uint8_t procfs_setlast(FAR char *lastread, FAR const char *name)
{
  size_t len = MIN(strcspn(name, "/"), NAME_MAX);

  memcpy(lastread, name, len);
  lastread[len] = '\0';
  return len;
}

/****************************************************************************
 * Name: procfs_opendir
 *
 * Description:
 *   Open a directory for read access
 *
 ****************************************************************************/

static int procfs_opendir(FAR struct inode *mountpt, FAR const char *relpath,
                          FAR struct fs_dirent_s **dir)
{
  FAR struct procfs_level0_s *level0;
  uint32_t hash;

  finfo("relpath: \"%s\"\n", relpath ? relpath : "NULL");
  DEBUGASSERT(mountpt && dir && relpath);

  /* readdir() adds the name of each entry to the hash of this path */

  hash = inode_hash(INODE_HASH_INIT, relpath);
  if (relpath[0] != '\0')
    {
      hash = inode_hash(hash, "/");
    }

  /* The relative must be either:
   *
   * ""      - The top level directory of task/thread IDs
   * "<pid>" - The sub-directory of task/thread attributes
   */

  if (!relpath || relpath[0] == '\0')
    {
      size_t num = 0;

      /* The path refers to the top level directory.  Allocate the level0
       * dirent structure.
       */

#ifndef CONFIG_FS_PROCFS_EXCLUDE_PROCESS
      num = g_npidhash;
#endif

      level0 = procfs_level0_alloc(num);
      if (!level0)
        {
          ferr("ERROR: Failed to allocate the level0 directory structure\n");
          return -ENOMEM;
        }

      /* Take a snapshot of all currently active tasks.  Any new tasks
       * added between the opendir() and closedir() call will not be
       * visible.
       *
       * NOTE that interrupts must be disabled throughout the traversal.
       */

#ifndef CONFIG_FS_PROCFS_EXCLUDE_PROCESS
      level0->base.index = 0;
      level0->base.nentries = num;
      nxsched_foreach(procfs_enum, level0);
      level0->base.nentries = level0->base.index;
      level0->base.index = 0;
      procfs_sort_pid(level0);
#else
      level0->base.index = 0;
      level0->base.nentries = 0;
#endif

      /* Initialize lastread entries */

      level0->lastread[0] = '\0';
      level0->lastlen = 0;
      level0->base.procfsentry = NULL;
      level0->base.hash = hash;

      *dir = (FAR struct fs_dirent_s *)level0;
    }
  else
    {
      int x = 0;
      int ret;
      int len = strlen(relpath);

      /* Search the static array of procfs_entries */

      for (x = 0; x < g_procfs_entrycount; x++)
        {
          /* Test if the path matches this entry's specification */

          if (fnmatch(g_procfs_entries[x].pathpattern, relpath, 0) == 0)
            {
              /* Match found!  Call the handler's opendir routine.  If
               * successful, this opendir routine will create an entry
               * derived from struct procfs_dir_priv_s as dir.
               */

              DEBUGASSERT(g_procfs_entries[x].ops != NULL);

              if (g_procfs_entries[x].ops->opendir == NULL)
                {
                  return -ENOENT;
                }

              ret = g_procfs_entries[x].ops->opendir(relpath, dir);
              if (ret == OK)
                {
                  FAR struct procfs_dir_priv_s *dirpriv;

                  DEBUGASSERT(*dir);

                  /* Set the procfs_entry handler */

                  dirpriv = (FAR struct procfs_dir_priv_s *)(*dir);
                  dirpriv->procfsentry = &g_procfs_entries[x];
                  dirpriv->hash = hash;
                }

              return ret;
            }

          /* Test for a sub-string match (e.g. "ls /proc/fs") */

          else if (strncmp(g_procfs_entries[x].pathpattern, relpath,
                           len) == 0 &&
                   g_procfs_entries[x].pathpattern[len] == '/')
            {
              FAR struct procfs_level1_s *level1;

              level1 = procfs_alloc_level1(x, relpath, len);
              if (!level1)
                {
                  return -ENOMEM;
                }

              level1->base.hash = hash;
              *dir = (FAR struct fs_dirent_s *)level1;
              break;
            }
        }

      if (x == g_procfs_entrycount)
        {
#ifdef CONFIG_FS_PROCFS_REGISTER
          FAR struct procfs_entry_s *entry;

          ret = -ENOENT;
          procfs_rlock();

          dq_for_every_entry(&g_procfs_dynentries, entry,
                             struct procfs_entry_s, node)
            {
              if (fnmatch(entry->pathpattern, relpath, 0) == 0)
                {
                  if (entry->ops->opendir == NULL)
                    {
                      ret = -ENOENT;
                      break;
                    }

                  ret = entry->ops->opendir(relpath, dir);
                  if (ret == OK)
                    {
                      FAR struct procfs_dir_priv_s *dirpriv;

                      DEBUGASSERT(*dir);

                      /* Set the procfs_entry handler */

                      dirpriv = (FAR struct procfs_dir_priv_s *)(*dir);
                      dirpriv->procfsentry = entry;
                      dirpriv->hash = hash;
                    }

                  break;
                }

              /* Test for a sub-string match */

              else if (strncmp(entry->pathpattern, relpath, len) == 0 &&
                       entry->pathpattern[len] == '/')
                {
                  FAR struct procfs_level1_s *level1;

                  level1 = procfs_alloc_level1(g_procfs_entrycount, relpath,
                                               len);
                  if (!level1)
                    {
                      ret = -ENOMEM;
                      break;
                    }

                  level1->base.hash = hash;
                  *dir = (FAR struct fs_dirent_s *)level1;
                  ret = OK;
                  break;
                }
            }

          procfs_runlock();
          return ret;
#else
          return -ENOENT;
#endif
        }
    }

  return OK;
}

/****************************************************************************
 * Name: procfs_closedir
 *
 * Description: Close the directory listing
 *
 ****************************************************************************/

static int procfs_closedir(FAR struct inode *mountpt,
                           FAR struct fs_dirent_s *dir)
{
  FAR struct procfs_dir_priv_s *dirpriv;
  int ret = OK;

  DEBUGASSERT(mountpt && dir);

  dirpriv = (FAR struct procfs_dir_priv_s *)dir;

  if (dirpriv->procfsentry != NULL &&
      dirpriv->procfsentry->ops->closedir != NULL)
    {
      ret = dirpriv->procfsentry->ops->closedir(dir);
    }
  else if (dirpriv->level == 0)
    {
      procfs_level0_free((FAR struct procfs_level0_s *)dir);
    }
  else
    {
      fs_heap_free(dir);
    }

  return ret;
}

/****************************************************************************
 * Name: procfs_listed
 *
 * Description:
 *   Return true if an entry before 'index' already yields the directory
 *   entry 'name' ('len' bytes) under the directory 'dir' ('dirlen' bytes,
 *   0 for the procfs root).
 *
 ****************************************************************************/

static bool procfs_listed(unsigned int index, FAR const char *dir,
                          size_t dirlen, FAR const char *name, size_t len)
{
  unsigned int x;

  for (x = 0; x < index; x++)
    {
      FAR const char *path = g_procfs_entries[x].pathpattern;

      if (dirlen > 0)
        {
          if (strncmp(path, dir, dirlen) != 0 || path[dirlen] != '/')
            {
              continue;
            }

          path += dirlen + 1;
        }

      if (strncmp(path, name, len) == 0 &&
          (path[len] == '/' || path[len] == '*' || path[len] == '\0'))
        {
          return true;
        }
    }

  return false;
}

/****************************************************************************
 * Name: procfs_readdir
 *
 * Description: Read the next directory entry
 *
 ****************************************************************************/

static int procfs_readdir(FAR struct inode *mountpt,
                          FAR struct fs_dirent_s *dir,
                          FAR struct dirent *entry)
{
  FAR struct procfs_entry_s *pentry = NULL;
  FAR struct procfs_dir_priv_s *priv;
  FAR struct procfs_level0_s *level0;
  FAR const char *name = NULL;
  unsigned int index;
  size_t len;
  int ret = -ENOENT;

  DEBUGASSERT(mountpt && dir);
  priv = (FAR struct procfs_dir_priv_s *)dir;

  /* Are we reading the 1st directory level with dynamic PID and static
   * entries?
   */

  if (priv->level == 0)
    {
      level0 = (FAR struct procfs_level0_s *)priv;

#ifndef CONFIG_FS_PROCFS_EXCLUDE_PROCESS
      /* Skip the tasks of the snapshot of opendir() that have ended since:
       * the walk goes on with the next one, as on Linux.  A task has ended
       * when kill() does not find it (nxsig_kill_target()): its TCB can
       * stay in the table after its parent has waited for it.
       */

      while (priv->index < priv->nentries &&
             (!nxsched_verify_pid(level0->pid[priv->index]) ||
              nxsig_kill_target(level0->pid[priv->index]) < 0))
        {
          priv->index++;
        }
#endif

      /* Have we reached the end of the PID information */

      index = priv->index;
      if (index >= priv->nentries)
        {
          index -= priv->nentries;

          /* We must report the next static entry ... no more PID entries.
           * skip any entries with wildcards in the first segment of the
           * directory name.
           */

          while (index < g_procfs_entrycount)
            {
              pentry = (FAR struct procfs_entry_s *)
                       &g_procfs_entries[index];
              name = pentry->pathpattern;

              while (*name != '/' && *name != '\0')
                {
                  if (*name == '*' || *name == '[' || *name == '?')
                    {
                      /* Wildcard found.  Skip this entry */

                      index++;
                      name = NULL;
                      break;
                    }

                  name++;
                }

              /* Test if we skipped this entry */

              if (name != NULL)
                {
                  /* This entry is okay to report. Test if it has a
                   * duplicate first level name as the one we just reported.
                   * This could happen in the event of procfs_entry_s such
                   * as:
                   *
                   *    fs/smartfs
                   *    fs/nfs
                   *    fs/nxffs
                   */

                  name = g_procfs_entries[index].pathpattern;
                  if (!procfs_listed(index, NULL, 0, name,
                                     strcspn(name, "/")))
                    {
                      /* Not a duplicate, return the first segment of this
                       * entry
                       */

                      break;
                    }
                  else
                    {
                      /* Skip this entry ... duplicate 1st level name found */

                      index++;
                    }
                }
            }

          /* Test if we are at the end of the directory */

          if (index < g_procfs_entrycount)
            {
              /* Report the next static entry */

              level0->lastlen = procfs_setlast(level0->lastread, name);
              strlcpy(entry->d_name, name, level0->lastlen + 1);

              /* If the entry is a directory type OR if the reported name is
               * only a sub-string of the entry (meaning that it contains
               * '/'), then report this entry as a directory.
               */

              if (pentry->type == PROCFS_DIR_TYPE ||
                  level0->lastlen != strlen(name))
                {
                  entry->d_type = DTYPE_DIRECTORY;
                }
              else
                {
                  entry->d_type = DTYPE_FILE;
                }

              /* Advance to next entry for the next read */

              priv->index = priv->nentries + index + 1;
              ret = OK;
            }
#ifdef CONFIG_FS_PROCFS_REGISTER
          else
            {
              /* Static entries exhausted.  Enumerate unique first-level
               * names from dynamically registered entries.
               *
               * Use index as the node position counter (starting from
               * nentries + g_procfs_entrycount).  Walk the list, skip
               * nodes before priv->index (already reported), skip
               * first-level-name duplicates, return the first new entry.
               */

              index = priv->nentries + g_procfs_entrycount;
              procfs_rlock();

              dq_for_every_entry(&g_procfs_dynentries, pentry,
                                 struct procfs_entry_s, node)
                {
                  if (index < priv->index)
                    {
                      index++;
                      continue;
                    }

                  name = pentry->pathpattern;
                  if (procfs_isdup(level0->lastread, level0->lastlen, name))
                    {
                      index++;
                      continue;
                    }

                  level0->lastlen = procfs_setlast(level0->lastread, name);
                  strlcpy(entry->d_name, name, level0->lastlen + 1);
                  entry->d_type = name[level0->lastlen] == '/' ?
                      DTYPE_DIRECTORY : DTYPE_FILE;
                  priv->index = index + 1;
                  ret = OK;
                  break;
                }

              procfs_runlock();
            }
#endif
        }
#ifndef CONFIG_FS_PROCFS_EXCLUDE_PROCESS
      else
        {
          /* The pid referred to an active task/thread above */

          pid_t pid = level0->pid[index];

          /* Save the filename=pid and file type=directory */

          entry->d_type = DTYPE_DIRECTORY;
          procfs_snprintf(entry->d_name, NAME_MAX + 1, "%d", pid);

          /* Set up the next directory entry offset.  NOTE that we could use
           * the standard f_pos instead of our own private index.
           */

          level0->base.index = index + 1;
          ret = OK;
        }
#endif /* CONFIG_FS_PROCFS_EXCLUDE_PROCESS */
    }

  /* Are we reading an intermediate subdirectory? */

  else if (priv->level > 0 && priv->procfsentry == NULL)
    {
      FAR struct procfs_level1_s *level1;

      level1 = (FAR struct procfs_level1_s *)priv;

      /* procfs_register() appends to the table, so the entries of one
       * subdirectory need not be adjacent: scan the rest of the table and
       * skip names already reported.
       */

      while (level1->firstindex < g_procfs_entrycount &&
             level1->base.index < g_procfs_entrycount)
        {
          FAR const char *subdir =
            g_procfs_entries[level1->firstindex].pathpattern;

          index = level1->base.index++;
          name  = g_procfs_entries[index].pathpattern;
          if (strncmp(name, subdir, level1->subdirlen) != 0 ||
              name[level1->subdirlen] != '/')
            {
              continue;
            }

          /* Some of the search entries contain '**' wildcards.  When we
           * report the entry name, we must remove this wildcard search
           * specifier.
           */

          name += level1->subdirlen + 1;
          len   = strcspn(name, "/");
          while (len > 0 && name[len - 1] == '*')
            {
              len--;
            }

          if (len == 0 ||
              procfs_listed(index, subdir, level1->subdirlen, name, len))
            {
              continue;
            }

          level1->lastlen = procfs_setlast(level1->lastread, name);
          strlcpy(entry->d_name, name, len + 1);

          if (name[len] == '/')
            {
              entry->d_type = DTYPE_DIRECTORY;
            }
          else
            {
              entry->d_type = DTYPE_FILE;
            }

          ret = OK;
          break;
        }

#ifdef CONFIG_FS_PROCFS_REGISTER
      /* If static entries didn't match, enumerate dynamic entries
       * that share the same subdirectory prefix.
       *
       * Use index as the node position counter (starting from
       * g_procfs_entrycount).  Walk the list, skip nodes before
       * base.index, skip duplicates, return the first new entry.
       */

      if (ret != OK)
        {
          index = g_procfs_entrycount;
          procfs_rlock();

          dq_for_every_entry(&g_procfs_dynentries, pentry,
                             struct procfs_entry_s, node)
            {
              if (strncmp(pentry->pathpattern, level1->prefix,
                          level1->subdirlen) != 0 ||
                  pentry->pathpattern[level1->subdirlen] != '/')
                {
                  index++;
                  continue;
                }

              if (index < level1->base.index)
                {
                  index++;
                  continue;
                }

              name = &pentry->pathpattern[level1->subdirlen + 1];
              if (procfs_isdup(level1->lastread, level1->lastlen, name))
                {
                  index++;
                  continue;
                }

              level1->lastlen = procfs_setlast(level1->lastread, name);
              strlcpy(entry->d_name, name, level1->lastlen + 1);
              entry->d_type = name[level1->lastlen] == '/' ?
                  DTYPE_DIRECTORY : DTYPE_FILE;
              level1->base.index = index + 1;
              ret = OK;
              break;
            }

          procfs_runlock();
        }
#endif
    }
  else
    {
      /* We are performing a directory search of one of the subdirectories
       * and we must let the handler perform the read.
       */

      DEBUGASSERT(priv->procfsentry && priv->procfsentry->ops->readdir);
      ret = priv->procfsentry->ops->readdir(dir, entry);
    }

  if (ret >= 0)
    {
      entry->d_ino = inode_hash(priv->hash, entry->d_name);
    }

  return ret;
}

/****************************************************************************
 * Name: procfs_rewindir
 *
 * Description: Reset directory read to the first entry
 *
 ****************************************************************************/

static int procfs_rewinddir(FAR struct inode *mountpt,
                            FAR struct fs_dirent_s *dir)
{
  FAR struct procfs_dir_priv_s *priv;

  DEBUGASSERT(mountpt && dir);
  priv = (FAR struct procfs_dir_priv_s *)dir;

  if (priv->level > 0 && priv->procfsentry == NULL)
    {
      priv->index = ((FAR struct procfs_level1_s *)priv)->firstindex;
    }
  else
    {
      priv->index = 0;
    }

  return OK;
}

/****************************************************************************
 * Name: procfs_bind
 *
 * Description: This implements a portion of the mount operation. This
 *  function allocates and initializes the mountpoint private data and
 *  binds the block driver inode to the filesystem private data.  The final
 *  binding of the private data (containing the block driver) to the
 *  mountpoint is performed by mount().
 *
 ****************************************************************************/

static int procfs_bind(FAR struct inode *blkdriver, FAR const void *data,
                       FAR void **handle)
{
  return OK;
}

/****************************************************************************
 * Name: procfs_unbind
 *
 * Description: This implements the filesystem portion of the umount
 *   operation.
 *
 ****************************************************************************/

static int procfs_unbind(FAR void *handle, FAR struct inode **blkdriver,
                         unsigned int flags)
{
  return OK;
}

/****************************************************************************
 * Name: procfs_statfs
 *
 * Description: Return filesystem statistics
 *
 ****************************************************************************/

static int procfs_statfs(FAR struct inode *mountpt, FAR struct statfs *buf)
{
  /* Fill in the statfs info */

  buf->f_type    = PROCFS_MAGIC;
  buf->f_bsize   = 0;
  buf->f_blocks  = 0;
  buf->f_bfree   = 0;
  buf->f_bavail  = 0;
  buf->f_namelen = NAME_MAX;
  return OK;
}

/****************************************************************************
 * Name: procfs_stat
 *
 * Description: Return information about a file or directory
 *
 ****************************************************************************/

static int procfs_stat(FAR struct inode *mountpt, FAR const char *relpath,
                       FAR struct stat *buf)
{
  int ret = -ENOENT;

  /* Three path forms are accepted:
   *
   * ""      - The relative path refers to the top level directory
   * "<pid>" - If <pid> refers to a currently active task/thread, then it
   *   is a directory
   * "<pid>/<attr>" - If <attr> is a recognized attribute then, then it
   *   is a file.
   */

  memset(buf, 0, sizeof(struct stat));
  if (!relpath || relpath[0] == '\0')
    {
      /* The path refers to the top level directory.
       * It's a read-only directory.
       */

      buf->st_mode = S_IFDIR | S_IROTH | S_IRGRP | S_IRUSR |
                     S_IXOTH | S_IXGRP | S_IXUSR;
      ret = OK;
    }
  else
    {
      int x;
      int len = strlen(relpath);

      /* Perform the stat based on the procfs_entry operations */

      for (x = 0; x < g_procfs_entrycount; x++)
        {
          /* Test if the path matches this entry's specification */

          if (fnmatch(g_procfs_entries[x].pathpattern, relpath, 0) == 0)
            {
              /* Match found!  Stat using this procfs entry */

              if (g_procfs_entries[x].mode != 0)
                {
                  buf->st_mode = g_procfs_entries[x].mode;
                  buf->st_mode |= g_procfs_entries[x].type ==
                      PROCFS_DIR_TYPE ? S_IFDIR : S_IFREG;
                  ret = OK;
                }
              else
                {
                  DEBUGASSERT(g_procfs_entries[x].ops &&
                              g_procfs_entries[x].ops->stat);

                  ret = g_procfs_entries[x].ops->stat(relpath, buf);
                }

              break;
            }

          /* Test for an internal subdirectory stat */

          else if (strncmp(g_procfs_entries[x].pathpattern, relpath,
                           len) == 0 &&
                   g_procfs_entries[x].pathpattern[len] == '/')
            {
              /* It's an internal subdirectory */

              buf->st_mode = S_IFDIR | S_IROTH | S_IRGRP | S_IRUSR |
                             S_IXOTH | S_IXGRP | S_IXUSR;
              ret = OK;
              break;
            }
        }

#ifdef CONFIG_FS_PROCFS_REGISTER
      if (ret == -ENOENT)
        {
          FAR struct procfs_entry_s *entry;

          procfs_rlock();

          dq_for_every_entry(&g_procfs_dynentries, entry,
                             struct procfs_entry_s, node)
            {
              if (fnmatch(entry->pathpattern, relpath, 0) == 0)
                {
                  if (entry->mode != 0)
                    {
                      buf->st_mode = entry->mode;
                      buf->st_mode |= entry->type ==
                          PROCFS_DIR_TYPE ? S_IFDIR : S_IFREG;
                      buf->st_size = entry->size;
                      ret = OK;
                    }
                  else if (entry->ops && entry->ops->stat)
                    {
                      ret = entry->ops->stat(relpath, buf);
                    }

                  break;
                }

              /* Test for an internal subdirectory stat */

              else if (strncmp(entry->pathpattern, relpath, len) == 0 &&
                       entry->pathpattern[len] == '/')
                {
                  buf->st_mode = S_IFDIR | S_IROTH | S_IRGRP | S_IRUSR;
                  buf->st_mode |= S_IXOTH | S_IXGRP | S_IXUSR;
                  ret = OK;
                  break;
                }
            }

          procfs_runlock();
        }
#endif
    }

  if (ret >= 0)
    {
      buf->st_ino = inode_hash(INODE_HASH_INIT, relpath);
    }

  return ret;
}

static int procfs_unlink(FAR struct inode *mountpt,
                         FAR const char *relpath)
{
#ifdef CONFIG_FS_PROCFS_REGISTER
  FAR struct procfs_entry_s *entry;
  int ret = -ENOENT;

  procfs_wlock();

  dq_for_every_entry(&g_procfs_dynentries, entry,
                     struct procfs_entry_s, node)
    {
      if (fnmatch(entry->pathpattern, relpath, 0) == 0)
        {
          if (entry->ops && entry->ops->unlink)
            {
              procfs_unregister(entry);
              ret = entry->ops->unlink(entry, relpath);
            }
          else
            {
              ret = -EPERM;
            }

          break;
        }
    }

  procfs_wunlock();
  return ret;
#else
  return -ENOENT;
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: procfs_register
 *
 * Description:
 *   Add a new entry to the procfs file system.
 *
 *   The entry may be registered while the procfs file system is in use.
 *
 * Input Parameters:
 *   entry - Describes the entry to be registered.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure
 *
 ****************************************************************************/

#ifdef CONFIG_FS_PROCFS_REGISTER
int procfs_register(FAR struct procfs_entry_s *entry)
{
  FAR struct procfs_entry_s *e;

  if (entry == NULL || entry->ops == NULL)
    {
      return -EINVAL;
    }

  procfs_wlock();

  /* Insert sorted by pathpattern */

  dq_for_every_entry(&g_procfs_dynentries, e,
                     struct procfs_entry_s, node)
    {
      if (strcmp(entry->pathpattern, e->pathpattern) < 0)
        {
          dq_addbefore(&e->node, &entry->node, &g_procfs_dynentries);
          procfs_wunlock();
          return OK;
        }
    }

  dq_addlast(&entry->node, &g_procfs_dynentries);
  procfs_wunlock();
  return OK;
}

/****************************************************************************
 * Name: procfs_unregister
 *
 * Description:
 *   Remove a previously registered procfs entry from the file system.  A
 *   file opened through the entry before it was removed keeps using it, so
 *   the caller must keep the entry until such files are closed; entries
 *   created with procfs_create_*() are released with procfs_remove().
 *
 ****************************************************************************/

void procfs_unregister(FAR struct procfs_entry_s *entry)
{
  if (entry != NULL)
    {
      procfs_wlock();
      dq_rem(&entry->node, &g_procfs_dynentries);
      procfs_wunlock();
    }
}

/****************************************************************************
 * Name: procfs_foreach
 *
 * Description:
 *   Invoke callback for each dynamically registered entry.  The callback
 *   itself decides whether an entry is of interest.  Uses the safe
 *   iterator so the callback may unregister the entry.
 *
 ****************************************************************************/

void procfs_foreach(CODE void (*callback)(FAR struct procfs_entry_s *entry,
                                          FAR void *arg),
                    FAR void *arg)
{
  FAR struct procfs_entry_s *entry;
  FAR struct procfs_entry_s *tmp;

  procfs_wlock();

  dq_for_every_entry_safe(&g_procfs_dynentries, entry, tmp,
                          struct procfs_entry_s, node)
    {
      callback(entry, arg);
    }

  procfs_wunlock();
}

/****************************************************************************
 * Name: procfs_rlock
 ****************************************************************************/

void procfs_rlock(void)
{
  down_read(&g_procfs_dynlock);
}

/****************************************************************************
 * Name: procfs_runlock
 ****************************************************************************/

void procfs_runlock(void)
{
  up_read(&g_procfs_dynlock);
}

/****************************************************************************
 * Name: procfs_wlock
 ****************************************************************************/

void procfs_wlock(void)
{
  down_write(&g_procfs_dynlock);
}

/****************************************************************************
 * Name: procfs_wunlock
 ****************************************************************************/

void procfs_wunlock(void)
{
  up_write(&g_procfs_dynlock);
}
#endif
