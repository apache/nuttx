/****************************************************************************
 * fs/inode/inode.h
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

#ifndef __FS_INODE_INODE_H
#define __FS_INODE_INODE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include <sys/types.h>
#include <execinfo.h>
#include <stdint.h>
#include <stdbool.h>
#include <errno.h>
#include <dirent.h>
#include <sched.h>
#include <unistd.h>

#include <nuttx/kmalloc.h>
#include <nuttx/sched.h>
#include <nuttx/fs/fs.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_FS_BACKTRACE
#  define FS_ADD_BACKTRACE(fdp) \
     do \
       { \
          FAR struct tcb_s *tcb = nxsched_get_tcb(nxsched_gettid()); \
          if (tcb != NULL && tcb->group != NULL && \
              (tcb->group->tg_flags & GROUP_FLAG_FD_BACKTRACE) != 0) \
            { \
              (fdp)->f_backtrace = \
                backtrace_record(CONFIG_FS_BACKTRACE_SKIP); \
            } \
          else \
            { \
              (fdp)->f_backtrace = NULL; \
            } \
       } \
     while (0)
#  define FS_REMOVE_BACKTRACE(fdp) \
      do \
        { \
          backtrace_remove((fdp)->f_backtrace); \
          (fdp)->f_backtrace = NULL; \
        } \
      while (0)
#else
#  define FS_ADD_BACKTRACE(fd)
#  define FS_REMOVE_BACKTRACE(fd)
#endif

#define INODE_NLINK_INC  (1u << 16) /* Increment link count */
#define INODE_CREF_INC   (1u << 0)  /* Increment reference count */
#define INODE_NLINK_SHIFT 16        /* Shift to get link count */

/* The link count of a node, and true when a hard link names the node.
 * The count is the number of hard links, plus one for the first name while
 * the node is in the tree.  A node without a hard link counts 1, also out
 * of the tree.  Without CONFIG_FS_LINKS no hard link exists, and
 * INODE_NLINK_INC does not fit an unsigned int of 16 bits.
 */

#ifdef CONFIG_FS_LINKS
#  define INODE_GET_NLINK(i) \
     ((atomic_read(&(i)->i_crefs) >> INODE_NLINK_SHIFT) + \
      ((i)->i_parent != NULL || !INODE_HAS_LINKS(i) ? 1 : 0))
#  define INODE_HAS_LINKS(i) (atomic_read(&(i)->i_crefs) >= INODE_NLINK_INC)
#else
#  define INODE_GET_NLINK(i) 1
#  define INODE_HAS_LINKS(i) false
#endif

#define INODE_HASH_INIT  2166136261u /* Start of inode_hash() */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* This is the type of the argument to inode_search().
 *
 *  path     - INPUT:  Path of inode to find
 *             OUTPUT: Residual part of path not traversed
 *  peer     - INPUT:  (not used)
 *             OUTPUT: The inode to the "left" of the inode found.
 *  parent   - INPUT:  (not used)
 *             OUTPUT: The inode to the "above" of the inode found.
 *  relpath  - INPUT:  (not used)
 *             OUTPUT: If the returned inode is a mountpoint, this is the
 *                     relative path from the mountpoint.
 *             OUTPUT: If a symbolic link into a mounted file system is
 *                     detected while traversing the path, then the link
 *                     will be converted to a mountpoint inode if the
 *                     mountpoint link is in an intermediate node of the
 *                     path or at the final node of the path with
 *                     nofollow=true.
 *  nofollow - INPUT:  true: terminal node is returned; false: if the
 *                     terminal is a soft link, then return the inode of
 *                     the link target.
 *           - OUTPUT: (not used)
 *  buffer   - INPUT:  Not used
 *           - OUTPUT: May hold an allocated intermediate path which is
 *                     probably of no interest to the caller unless it holds
 *                     the relpath.
 */

struct inode_search_s
{
  FAR const char *path;      /* Path of inode to find */
  FAR struct inode *peer;    /* Node to the "left" for the found inode */
  FAR struct inode *parent;  /* Node "above" the found inode */
  FAR const char *relpath;   /* Relative path into the mountpoint */
  FAR char *buffer;          /* Path expansion buffer */
  bool nofollow;             /* true: Don't follow terminal soft link */
  bool trailing;             /* Original path ended in a slash after a name */
};

/* Callback used by foreach_inode to traverse all inodes in the pseudo-
 * file system.
 */

typedef int (*foreach_inode_t)(FAR struct inode *inode,
                               FAR char dirpath[PATH_MAX],
                               FAR void *arg);

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

DECLARE_PER_CPU_BMP(FAR struct inode *, g_root_inode);
#define g_root_inode this_cpu_var_bmp(g_root_inode)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: inode_root_reserve
 *
 * Description:
 *   Reserve the root node for the pseudo file system.
 *
 ****************************************************************************/

void inode_root_reserve(void);

/****************************************************************************
 * Name: inode_initialize
 *
 * Description:
 *   This is called from the OS initialization logic to configure the file
 *   system.
 *
 ****************************************************************************/

static inline void inode_initialize(void)
{
  inode_root_reserve();
}

/****************************************************************************
 * Name: inode_lock
 *
 * Description:
 *   Get writeable exclusive access to the in-memory inode tree.
 *
 ****************************************************************************/

void inode_lock(void);

/****************************************************************************
 * Name: inode_rlock
 *
 * Description:
 *   Get readable exclusive access to the in-memory inode tree.
 *
 ****************************************************************************/

void inode_rlock(void);

/****************************************************************************
 * Name: inode_unlock
 *
 * Description:
 *   Relinquish writeable exclusive access to the in-memory inode tree.
 *
 ****************************************************************************/

void inode_unlock(void);

/****************************************************************************
 * Name: inode_runlock
 *
 * Description:
 *   Relinquish read exclusive access to the in-memory inode tree.
 *
 ****************************************************************************/

void inode_runlock(void);

/****************************************************************************
 * Name: inode_search
 *
 * Description:
 *   Find the inode associated with 'path' returning the inode references
 *   and references to its companion nodes.
 *
 *   If a mountpoint is encountered in the search prior to encountering the
 *   terminal node, the search will terminate at the mountpoint inode.  That
 *   inode and the relative path from the mountpoint, 'relpath' will be
 *   returned.
 *
 *   inode_search will follow soft links in path leading up to the terminal
 *   node.  Whether or no inode_search() will deference that terminal node
 *   depends on the 'nofollow' input.
 *
 *   If a soft link is encountered that is not the terminal node in the path,
 *   that link WILL be deferenced unconditionally.
 *
 * Input Parameters:
 *   desc  - Search descriptor initialized with inode_search_setup()
 *   inode - OUTPUT: The found inode.  May be NULL if the caller only
 *           cares about existence (e.g. inode_reserve).
 *
 * Assumptions:
 *   The caller holds the inode tree lock (inode_lock() or inode_rlock())
 *   The descriptor was initialized with inode_search_setup()
 *
 ****************************************************************************/

int inode_search(FAR struct inode_search_s *desc, FAR struct inode **inode);

/****************************************************************************
 * Name: inode_search_setup
 *
 * Description:
 *   Initialize a search descriptor and make 'path' host-absolute: join
 *   $PWD if it is relative, prepend the chroot jail if one is installed,
 *   and canonicalize "." / "..".
 *
 ****************************************************************************/

int inode_search_setup(FAR struct inode_search_s *desc,
                       FAR const char *path, bool nofollow);

/****************************************************************************
 * Name: inode_search_release
 *
 * Description:
 *   Release any buffer allocated by inode_search_setup().
 *
 ****************************************************************************/

void inode_search_release(FAR struct inode_search_s *desc);

/****************************************************************************
 * Name: fs_cwd_join
 *
 * Description:
 *   Write the host path "<current directory>/<path>" of the caller to
 *   'buffer' for a relative 'path'.  The current directory is the kernel
 *   state of the task group, not the environment.
 *
 * Returned Value:
 *   The size that the result needs, with its NUL: if it is larger than
 *   'buflen', the result in 'buffer' is cut short and the caller tries
 *   again with a larger buffer.  -ENOENT if the current directory was
 *   removed, or if it is outside the chroot() root of the caller.
 *
 ****************************************************************************/

int fs_cwd_join(FAR const char *path, FAR char *buffer, size_t buflen);

/****************************************************************************
 * Name: fs_cwd_renamed, fs_cwd_removed, fs_cwd_busy, fs_cwd_unmounted
 *
 * Description:
 *   fs_cwd_renamed(): rename() moved the directory 'oldpath' to 'newpath'
 *   (the paths of the caller).  Each current directory at or below the
 *   old path gets the new path, and a current directory at the new path
 *   (an empty directory that the rename replaced) is removed.
 *
 *   fs_cwd_removed(): the directory 'path' (a path of the caller) was
 *   removed.  A current directory there gives ENOENT from now on.
 *
 *   Call them after the operation, without a lock of the inode tree.
 *   They resolve the directory of each path, and only when a task group
 *   has set a current directory.
 *
 *   fs_cwd_busy(): return true if a current directory is at or below the
 *   host path 'path'.
 *
 *   fs_cwd_unmounted(): the file system at the mount point 'mountpt' (host
 *   path 'path') was unmounted.  A current directory at or below it is
 *   removed, except one in another mount point below it.  The caller holds
 *   the inode tree lock.
 *
 ****************************************************************************/

#ifdef CONFIG_FS_CWD_TRACKING
void fs_cwd_renamed(FAR const char *oldpath, FAR const char *newpath);
void fs_cwd_removed(FAR const char *path);
bool fs_cwd_busy(FAR const char *path);
void fs_cwd_unmounted(FAR struct inode *mountpt, FAR const char *path);
#else
#  define fs_cwd_renamed(oldpath, newpath)
#  define fs_cwd_removed(path)
#endif

/****************************************************************************
 * Name: inode_find
 *
 * Description:
 *   This is called from the open() logic to get a reference to the inode
 *   associated with a path.  This is accomplished by calling inode_search().
 *   inode_find() is a simple wrapper around inode_search().  The primary
 *   difference between inode_find() and inode_search is that inode_find()
 *   will lock the inode tree and increment the reference count on the inode.
 *
 * Input Parameters:
 *   desc  - Search descriptor initialized with inode_search_setup()
 *   inode - OUTPUT: The found inode.  Must not be NULL.
 *
 ****************************************************************************/

int inode_find(FAR struct inode_search_s *desc, FAR struct inode **inode);

/* Check a resolved path without opening the directory. */

int inode_checkdir(FAR struct inode *inode, FAR const char *relpath);

/* Like inode_search_setup(), but reject a trailing slash with the lookup
 * error or -direrr for a directory.
 */

int inode_file_setup(FAR struct inode_search_s *desc, FAR const char *path,
                     bool nofollow, int direrr);

/****************************************************************************
 * Name: inode_stat
 *
 * Description:
 *   The inode_stat() function will obtain information about an 'inode' in
 *   the pseudo file system and will write it to the area pointed to by
 *   'buf'.
 *
 *   The 'buf' argument is a pointer to a stat structure, as defined in
 *   <sys/stat.h>, into which information is placed concerning the file.
 *
 * Input Parameters:
 *   inode   - The inode of interest
 *   buf     - The caller-provided location in which to return information
 *             about the inode.
 *   resolve - Whether to resolve the symbolic link:
 *               0: Don't resolve the symbolic line
 *               1: Resolve the symbolic link
 *             >=2: The recursive count in the resolving process
 *
 * Returned Value:
 *   Zero (OK) returned on success.  Otherwise, a negated errno value is
 *   returned to indicate the nature of the failure.
 *
 ****************************************************************************/

int inode_stat(FAR struct inode *inode, FAR struct stat *buf, int resolve);

/****************************************************************************
 * Name: inode_chstat
 *
 * Description:
 *   The inode_chstat() function will change information about an 'inode'
 *   in the pseudo file system according the area pointed to by 'buf'.
 *
 *   The 'buf' argument is a pointer to a stat structure, as defined in
 *   <sys/stat.h>, which information is placed concerning the file.
 *
 * Input Parameters:
 *   inode   - The inode of interest
 *   buf     - The caller provide location in which to apply information
 *             about the inode.
 *   flags   - The valid field in buf
 *   resolve - Whether to resolve the symbolic link
 *
 * Returned Value:
 *   Zero (OK) returned on success.  Otherwise, a negated errno value is
 *   returned to indicate the nature of the failure.
 *
 ****************************************************************************/

int inode_chstat(FAR struct inode *inode,
                 FAR const struct stat *buf, int flags, int resolve);

/****************************************************************************
 * Name: inode_unlink_notify
 *
 * Description:
 *   Call the unlink operation of a driver, shm or pipe node.
 *
 * Input Parameters:
 *   inode - The node whose name goes
 *
 * Returned Value:
 *   The result of the unlink operation, or OK if the node has none.
 *
 ****************************************************************************/

int inode_unlink_notify(FAR struct inode *inode);

/****************************************************************************
 * Name: inode_getpath
 *
 * Description:
 *   Given the full path from inode.
 *
 ****************************************************************************/

int inode_getpath(FAR struct inode *inode, FAR char *path, size_t len);

/****************************************************************************
 * Name: inode_free
 *
 * Description:
 *   Free resources used by an inode
 *
 ****************************************************************************/

void inode_free(FAR struct inode *inode);

/****************************************************************************
 * Name: inode_nextname
 *
 * Description:
 *   Given a path with node names separated by '/', return the next node
 *   name.
 *
 ****************************************************************************/

const char *inode_nextname(FAR const char *name);

/****************************************************************************
 * Name: inode_basename
 *
 * Description:
 *   Given a path with node names separated by '/', return name of last
 *   segment in the path.
 *
 ****************************************************************************/

FAR const char *inode_basename(FAR const char *name);

/****************************************************************************
 * Name: inode_reserve
 *
 * Description:
 *   Reserve an (initialized) inode the pseudo file system.
 *
 *   NOTE: Caller must hold the inode semaphore
 *
 * Input Parameters:
 *   path - The path to the inode to create
 *   mode - inmode privileges
 *   inode - The location to return the inode pointer
 *
 * Returned Value:
 *   Zero on success (with the inode point in 'inode'); A negated errno
 *   value is returned on failure:
 *
 *   EINVAL - 'path' is invalid for this operation
 *   EEXIST - An inode already exists at 'path'
 *   ENOENT - An intermediate directory of 'path' does not exist
 *   EACCES - Caller lacks permission on the parent directory
 *   ENOMEM - Failed to allocate in-memory resources for the operation
 *
 ****************************************************************************/

int inode_reserve(FAR const char *path,
                  mode_t mode, FAR struct inode **inode);

/****************************************************************************
 * Name: inode_reserve_path
 *
 * Description:
 *   Reserve an (initialized) inode the pseudo file system.
 *   If the intermediate nodes do not exist, then create their inodes.
 *
 *   NOTE: Caller must hold the inode semaphore
 *
 * Input Parameters:
 *   path - The path to the inode to create
 *   mode - inmode privileges
 *   inode - The location to return the inode pointer
 *
 * Returned Value:
 *   Same as inode_reserve(), except that missing intermediate directories
 *   are created instead of returning -ENOENT.
 *
 ****************************************************************************/

int inode_reserve_path(FAR const char *path,
                       mode_t mode, FAR struct inode **inode);

/****************************************************************************
 * Name: inode_remove
 *
 * Description:
 *   Given a path, remove a the node from the in-memory, inode tree that the
 *   path refers to and free all resources related to the inode.  If the
 *   inode is in-use, then it will be unlinked, but will not be freed until
 *   the last reference to the inode is released.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure, including
 *   -EACCES if the caller lacks write permission on the parent directory.
 *
 * Assumptions/Limitations:
 *   The caller must hold the inode semaphore
 *
 ****************************************************************************/

int inode_remove(FAR const char *path);

/****************************************************************************
 * Name: inode_addref
 *
 * Description:
 *   Increment the reference count on an inode (as when a file descriptor
 *   is dup'ed).
 *
 ****************************************************************************/

static inline void inode_addref(FAR struct inode *inode)
{
  if (inode)
    {
      atomic_add(&inode->i_crefs, 1);
    }
}

/****************************************************************************
 * Name: inode_release
 *
 * Description:
 *   This is called from close() logic when it no longer refers to the inode.
 *
 ****************************************************************************/

void inode_release(FAR struct inode *inode);

/* Caller already holds the inode tree lock (inode_lock/inode_rlock). */

#define INODE_CHECK_LOCKED  (1 << 0)

/* The access that a path needs on the inode from inode_find(): X_OK on a
 * mountpoint to go into the volume, nothing on the last path component.
 */

#define INODE_PATH_AMODE(desc) (*(desc)->relpath != '\0' ? X_OK : 0)

/****************************************************************************
 * Name: inode_checkperm
 *
 * Description:
 *   Check 'inode' for 'amode' access against stored owner/group/mode
 *   (pseudoFS nodes and mountpoint inodes used as traverse gates).
 *   Empty macros when CONFIG_FS_PERMISSION is disabled (zero cost).
 *
 ****************************************************************************/

/****************************************************************************
 * Name: inode_checkpathperm
 *
 * Description:
 *   Enforce directory search (X_OK) on the path leading to 'inode', and
 *   optionally check 'amode' on 'inode' itself.  Requires X_OK on every
 *   ancestor.  If 'amode' is non-zero, also requires that access on 'inode':
 *   use INODE_PATH_AMODE() when 'inode' comes from inode_find().
 *
 *   Takes the inode tree read lock unless INODE_CHECK_LOCKED is set in
 *   'flags' (caller already holds inode_lock/inode_rlock).
 *   Empty macros when CONFIG_FS_PERMISSION is disabled (zero cost).
 *
 ****************************************************************************/

#ifdef CONFIG_FS_PERMISSION
int inode_checkperm(FAR struct inode *inode, int amode);
int inode_checkpathperm(FAR struct inode *inode, int amode, int flags);
#else
#  define inode_checkperm(inode, amode)             0
#  define inode_checkpathperm(inode, amode, flags)  0
#  define fs_open_amode(oflags)                     0
#endif

/****************************************************************************
 * Name: inode_checkopenperm
 *
 * Description:
 *   Validate open access to 'inode' for 'oflags'.  Checks driver operation
 *   support, then mode bits for non-mountpoint inodes.  Mountpoints skip
 *   open-mode checks here; callers must use inode_checkpathperm() so
 *   parent / mountgates still require X_OK to traverse.
 *
 * Input Parameters:
 *   inode  - The inode to check
 *   oflags - Open flags (O_RDONLY / O_WRONLY / O_RDWR)
 *
 * Returned Value:
 *   Zero (OK) on success, or a negated errno on failure.
 *
 ****************************************************************************/

int inode_checkopenperm(FAR struct inode *inode, int oflags);

#ifdef CONFIG_FS_PERMISSION
int fs_checkmode(uid_t owner, gid_t group, mode_t mode, int amode);
int fs_open_amode(int oflags);
int fs_checkopenperm(uid_t owner, gid_t group, mode_t mode, int oflags);
#endif

/****************************************************************************
 * Name: foreach_inode
 *
 * Description:
 *   Visit each inode in the pseudo-file system.  The traversal is terminated
 *   when the callback 'handler' returns a non-zero value, or when all of
 *   the inodes have been visited.
 *
 *   NOTE 1: Use with caution... The pseudo-file system is locked throughout
 *   the traversal.
 *   NOTE 2: The search algorithm is recursive and could, in principle, use
 *   an indeterminate amount of stack space.  This will not usually be a
 *   real work issue.
 *
 ****************************************************************************/

int foreach_inode(foreach_inode_t handler, FAR void *arg, bool readonly);

/****************************************************************************
 * Name: inode_hash
 *
 * Description:
 *   Add a string to a 32-bit FNV-1a hash that starts at INODE_HASH_INIT.
 *   A file system that has no file serial numbers makes them from the hash
 *   of a path.  The result is never 0: programs skip a directory entry
 *   with d_ino 0.
 *
 ****************************************************************************/

static inline uint32_t inode_hash(uint32_t hash, FAR const char *str)
{
  while (*str != '\0')
    {
      hash ^= *str++ & 0xff;
      hash *= 16777619u;
    }

  return hash != 0 ? hash : 1;
}

/****************************************************************************
 * Name: dir_allocate
 *
 * Description:
 *   Allocate a directory instance and bind it to f_priv of filep.
 *
 ****************************************************************************/

#ifdef CONFIG_DISABLE_DIRECTORY_OPERATIONS
static inline int dir_allocate(FAR struct file *filep,
                               FAR const char *relpath)
{
  return -ENOSYS;
}
#else
int dir_allocate(FAR struct file *filep, FAR const char *relpath);
#endif

/****************************************************************************
 * Name: dir_fstat
 *
 * Description:
 *   fstat() of a directory opened with open().  Returns -ENOTTY if filep
 *   is not such a directory.
 *
 ****************************************************************************/

#ifdef CONFIG_DISABLE_DIRECTORY_OPERATIONS
static inline int dir_fstat(FAR struct file *filep, FAR struct stat *buf)
{
  return -ENOTTY;
}
#else
int dir_fstat(FAR struct file *filep, FAR struct stat *buf);
#endif

/****************************************************************************
 * Name: dir_isdirectory
 *
 * Description:
 *   Return true if filep is a directory opened with open().
 *
 ****************************************************************************/

#ifdef CONFIG_DISABLE_DIRECTORY_OPERATIONS
static inline bool dir_isdirectory(FAR struct file *filep)
{
  return false;
}
#else
bool dir_isdirectory(FAR struct file *filep);
#endif

/****************************************************************************
 * Name: pseudofile_create
 *
 * Description:
 *   Create the pseudo-file with specified path and mode, and alloc inode
 *   of this pseudo-file.
 *
 ****************************************************************************/

#ifdef CONFIG_PSEUDOFS_FILE
int pseudofile_create(FAR struct inode **node, FAR const char *path,
                      mode_t mode);
#endif

/****************************************************************************
 * Name: inode_is_pseudofile
 *
 * Description:
 *    Check inode whether is a pseudo file.
 *
 ****************************************************************************/

#ifdef CONFIG_PSEUDOFS_FILE
bool inode_is_pseudofile(FAR struct inode *inode);
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __FS_INODE_INODE_H */
