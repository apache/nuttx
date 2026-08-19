/****************************************************************************
 * fs/vfs/fs_pathcache.c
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

#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <string.h>

#include <nuttx/nuttx.h>
#include <nuttx/lib/lib.h>
#include <nuttx/lru_cache.h>

#include "inode/inode.h"
#include "fs_heap.h"
#include "vfs.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct pathcache_match_s
{
  FAR const char *path;
  size_t len;
};

/****************************************************************************
 * Private Functions Prototypes
 ****************************************************************************/

static void pathcache_get(FAR void *value);
static void pathcache_put(FAR void *value);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct lru_cache_s g_pathcache;
static const struct lru_cache_ops_s g_pathcache_ops =
{
  .get_cb = pathcache_get,
  .put_cb = pathcache_put,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pathcache_get
 *
 * Description:
 *   Increase reference count of a cached file entry.
 *
 * Input Parameters:
 *   value - Pointer to the cached file structure
 *
 ****************************************************************************/

static void pathcache_get(FAR void *value)
{
  FAR struct file *filep = value;

  atomic_add(&filep->f_refs, 1);
}

/****************************************************************************
 * Name: pathcache_put
 *
 * Description:
 *   Decrease reference count of a cached file entry.
 *
 * Input Parameters:
 *   value - Pointer to the cached file structure
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

static void pathcache_put(FAR void *value)
{
  FAR struct file *filep = value;

  if (atomic_sub(&filep->f_refs, 1) == 1)
    {
      /* Check if this is a directory or regular file */

      if (filep->f_oflags & O_DIRECTORY)
        {
          FAR struct fs_dirent_s *dir = filep->f_priv;
          FAR struct inode *inode = dir->fd_root;

          inode->u.i_mops->closedir(inode, dir);
        }
      else
        {
          /* Regular file: call close */

          filep->f_inode->u.i_mops->close(filep);
        }

      inode_release(filep->f_inode);
      file_deallocate(filep);
    }
}

/****************************************************************************
 * Name: pathcache_create
 *
 * Description:
 *   Create a cache entry from an opened file.
 *
 * Input Parameters:
 *   filep      - File structure of the opened file
 *   abspath    - Absolute path used as cache key
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure
 *
 ****************************************************************************/

static int pathcache_create(FAR struct file *filep, FAR char *abspath)
{
  FAR struct file *cached_file;
  FAR struct inode *inode;
  int ret;

  inode = filep->f_inode;

  /* Check if dup is supported */

  if (inode->u.i_mops->dup == NULL)
    {
      return -ENOSYS;
    }

  /* Allocate a new file structure for caching */

  cached_file = file_allocate();
  if (cached_file == NULL)
    {
      return -ENOMEM;
    }

  inode_addref(inode);

  /* Initialize cached_file's VFS fields */

  cached_file->f_oflags = O_RDONLY | O_DIRECT;
  cached_file->f_inode  = inode;

  /* Duplicate the file structure for caching */

  ret = inode->u.i_mops->dup(filep, cached_file);
  if (ret < 0)
    {
      goto errout_with_file;
    }

  /* Insert the entry into cache (internally locked) */

  ret = lru_cache_insert(&g_pathcache, abspath, strlen(abspath) + 1,
                         cached_file);
  if (ret < 0)
    {
      goto errout_with_cached_file;
    }

  return OK;

errout_with_cached_file:
  inode->u.i_mops->close(cached_file);

errout_with_file:
  inode_release(inode);
  file_deallocate(cached_file);
  return ret;
}

/****************************************************************************
 * Name: pathcache_is_match
 *
 * Description:
 *   Match callback to check if a cache entry belongs to the unmounting
 *   mountpoint.
 *
 * Input Parameters:
 *   cache - Pointer to the cache structure (unused)
 *   key   - The cache key
 *   value - Pointer to the cached file structure
 *   arg   - Pointer to the unmounting mountpoint inode
 *
 * Returned Value:
 *   1 if entry should be removed; 0 otherwise
 *
 ****************************************************************************/

static int
pathcache_is_match(FAR struct lru_cache_s *cache,
                   FAR const void *key, size_t keylen,
                   FAR void *value, FAR void *arg)
{
  /* Check if this file belongs to the unmounting mountpoint */

  return ((FAR struct file *)value)->f_inode == arg;
}

/****************************************************************************
 * Name: pathcache_is_child
 *
 * Description:
 *   Match everything below a path, excluding the path itself.
 *
 ****************************************************************************/

static int
pathcache_is_child(FAR struct lru_cache_s *cache,
                   FAR const void *key, size_t keylen,
                   FAR void *value, FAR void *arg)
{
  FAR struct pathcache_match_s *match = arg;
  FAR const char *path = key;

  if (keylen <= match->len ||
      memcmp(path, match->path, match->len) != 0)
    {
      return 0;
    }

  return path[match->len] == '/';
}

/****************************************************************************
 * Name: pathcache_strip
 *
 * Description:
 *   Turn a canonical path into its parent directory, in place.
 *
 ****************************************************************************/

static bool pathcache_strip(FAR char *path, FAR size_t *len)
{
  FAR char *slash = memrchr(path, '/', *len);

  if (slash == NULL)
    {
      return false;
    }

  if (slash == path)
    {
      path[1] = '\0';
      *len = 1;
    }
  else
    {
      *slash = '\0';
      *len = slash - path;
    }

  return true;
}

/****************************************************************************
 * Name: pathcache_lookup
 *
 * Description:
 *   Look up a cached object of the kind the caller can use.  Files and
 *   directories share one keyspace, so a kind mismatch is treated as a
 *   cache miss while leaving the entry available to the matching caller.
 *
 * Input Parameters:
 *   key   - The cache key
 *   isdir - True if the caller requires a directory
 *
 * Returned Value:
 *   The cached file structure, which the caller must pathcache_put(), or
 *   NULL if nothing of the requested kind is cached.
 *
 ****************************************************************************/

static FAR struct file *pathcache_lookup(FAR const char *key, bool isdir)
{
  FAR struct file *cached_file;

  cached_file = lru_cache_lookup(&g_pathcache, key, strlen(key) + 1);
  if (cached_file == NULL)
    {
      return NULL;
    }

  if (((cached_file->f_oflags & O_DIRECTORY) != 0) != isdir)
    {
      pathcache_put(cached_file);
      return NULL;
    }

  return cached_file;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pathcache_open
 *
 * Description:
 *   Open a file with caching support. First open stores a snapshot,
 *   subsequent opens duplicate from the cached snapshot.
 *
 * Input Parameters:
 *   filep   - File structure to populate
 *   relpath - Relative path within the mount point
 *   oflags  - Open flags
 *   mode    - File mode
 *   path    - Path passed to open (used as cache key)
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure
 *
 ****************************************************************************/

int pathcache_open(FAR struct file *filep, FAR const char *relpath,
                   int oflags, mode_t mode, FAR const char *path)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct file *cached_file = NULL;
  FAR char *pathbuffer;
  FAR char *abspath;
  int ret = OK;

  /* Get the canonical absolute path. */

  pathbuffer = lib_get_tempbuffer(PATH_MAX);
  if (pathbuffer == NULL)
    {
      return -ENOMEM;
    }

  if (lib_realpath(path, pathbuffer, true) < 0)
    {
      ret = -EINVAL;
      goto errout_with_pathbuffer;
    }

  abspath = pathbuffer;

  /* Look up for cached entry (internally locked) */

  cached_file = pathcache_lookup(abspath, false);

  /* Cache miss */

  if (cached_file == NULL)
    {
      /* A create changes the parent directory's contents.  Drop its cached
       * listing before entering the file system.
       */

      if (oflags & O_CREAT)
        {
          pathcache_remove(abspath, PATHCACHE_PARENT);
        }

      /* Open the file by inode */

      ret = inode->u.i_mops->open(filep, relpath, oflags, mode);
      if (ret < 0)
        {
          goto errout_with_pathbuffer;
        }

      /* File opened successfully. Now try to create a cache entry.
       * Only cache files opened in read-only mode here.
       * If caching fails for any reason, we still return success because
       * the file is already opened. Caching is just an optimization.
       */

      if (!(oflags & O_WRONLY))
        {
          pathcache_create(filep, abspath);
        }

      goto errout_with_pathbuffer;
    }
  else
    {
      /* Cache hit.
       * Duplicating the cached file into the provided file pointer.
       */

      inode->u.i_mops->dup(cached_file, filep);

      /* Put the cache entry every time we have finished using it.  Drop the
       * cached snapshot before a writable open or O_TRUNC changes the state
       * it describes.  O_TRUNC is independent of the access mode.
       */

      pathcache_put(cached_file);
      if ((oflags & O_ACCMODE) != O_RDONLY ||
          (oflags & O_TRUNC) != 0)
        {
          lru_cache_remove(&g_pathcache, abspath, strlen(abspath) + 1);
        }

      /* If the file is opened with O_TRUNC, truncate it */

      if (oflags & O_TRUNC)
        {
          ret = inode->u.i_mops->truncate(filep, 0);
          if (ret < 0)
            {
              goto errout_with_filep;
            }
        }

      /* If the file is opened with O_APPEND, seek to the end */

      if (oflags & O_APPEND)
        {
          ret = inode->u.i_mops->seek(filep, 0, SEEK_END);
          if (ret < 0)
            {
              goto errout_with_filep;
            }
        }

      goto errout_with_pathbuffer;
    }

errout_with_filep:
  inode->u.i_mops->close(filep);

errout_with_pathbuffer:
  lib_put_tempbuffer(pathbuffer);
  return ret;
}

/****************************************************************************
 * Name: pathcache_opendir
 *
 * Description:
 *   Open a directory with caching support.
 *
 * Input Parameters:
 *   inode   - Mountpoint inode
 *   relpath - Relative path within the mountpoint
 *   dir     - Pointer to receive the allocated directory structure
 *   path    - Absolute path, which has already been canonicalized
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure
 *
 ****************************************************************************/

int pathcache_opendir(FAR struct inode *inode, FAR const char *relpath,
                      FAR struct fs_dirent_s **dir, FAR const char *path)
{
  FAR struct file *cached_file;
  struct file tmpfile;
  int ret;

  /* Look up for cached entry (internally locked) */

  cached_file = pathcache_lookup(path, true);

  /* Cache miss */

  if (cached_file == NULL)
    {
      FAR struct fs_dirent_s *dirent;

      /* Call the real opendir implementation */

      ret = inode->u.i_mops->opendir(inode, relpath, dir);
      if (ret < 0)
        {
          return ret;
        }

      /* Allocate the cached file structure */

      cached_file = file_allocate();
      if (cached_file == NULL)
        {
          /* Allocation failed, but dir is already opened successfully.
           * Return OK - caching is optional.
           */

          return OK;
        }

      inode_addref(inode);

      /* Initialize the cached_file's VFS fields */

      cached_file->f_oflags = O_DIRECTORY;
      cached_file->f_inode  = inode;

      /* Prepare a temporary file structure with the opened directory */

      tmpfile.f_oflags = O_DIRECTORY;
      tmpfile.f_inode  = inode;
      tmpfile.f_priv   = *dir;

      /* Duplicate the directory structure into the cached_file */

      if (inode->u.i_mops->dup == NULL ||
          inode->u.i_mops->dup(&tmpfile, cached_file) < 0)
        {
          goto errout_with_file;
        }

      /* Set fd_root for the cached directory */

      dirent = cached_file->f_priv;
      dirent->fd_root = inode;

      /* Insert the cached_file into cache (internally locked) */

      if (lru_cache_insert(&g_pathcache, path, strlen(path) + 1,
                           cached_file) < 0)
        {
          goto errout_with_dir;
        }
    }
  else
    {
      /* Cache hit */

      tmpfile.f_oflags = O_DIRECTORY;
      tmpfile.f_inode  = inode;
      tmpfile.f_priv   = NULL;

      DEBUGASSERT(inode->u.i_mops->dup != NULL);
      ret = inode->u.i_mops->dup(cached_file, &tmpfile);

      /* Put the cache entry */

      pathcache_put(cached_file);

      if (ret < 0)
        {
          return ret;
        }

      /* Return the duplicated directory structure */

      *dir = tmpfile.f_priv;
    }

  return OK;

errout_with_dir:
  inode->u.i_mops->closedir(inode, cached_file->f_priv);

errout_with_file:
  inode_release(inode);
  file_deallocate(cached_file);
  return ret;
}

/****************************************************************************
 * Name: pathcache_remove
 *
 * Description:
 *   Remove the selected entries before an operation changes the file system
 *   namespace.
 *
 ****************************************************************************/

void pathcache_remove(FAR const char *path, int flags)
{
  struct pathcache_match_s match;
  FAR char *pathbuffer;
  FAR char *abspath;
  size_t len;

  DEBUGASSERT(path != NULL);

  pathbuffer = lib_get_tempbuffer(PATH_MAX);
  if (pathbuffer == NULL)
    {
      return;
    }

  if (lib_realpath(path, pathbuffer, true) < 0)
    {
      goto out;
    }

  abspath = pathbuffer;
  len = strlen(abspath);

  if ((flags & PATHCACHE_SUBTREE) != 0)
    {
      match.path = abspath;
      match.len = len;
      lru_cache_remove_if(&g_pathcache, pathcache_is_child, &match);
    }

  if ((flags & PATHCACHE_SELF) != 0)
    {
      lru_cache_remove(&g_pathcache, abspath, len + 1);
    }

  if ((flags & PATHCACHE_PARENT) != 0 && pathcache_strip(abspath, &len))
    {
      lru_cache_remove(&g_pathcache, abspath, len + 1);
    }

out:
  lib_put_tempbuffer(pathbuffer);
}

/****************************************************************************
 * Name: pathcache_close
 *
 * Description:
 *   Close a file with caching support.  For files opened with write
 *   access we drop any cache entry that may have been inserted by a
 *   concurrent reader while the write was in flight.  We deliberately
 *   do NOT insert a fresh cache entry here: the path passed in is
 *   obtained via F_GETPATH and may have been invalidated by a mid-open
 *   rename/unlink, and re-inserting under such a path would resurrect
 *   a dangling reference whose f_priv points to blocks the file system
 *   has already freed.  Rebuilding the cache is left to the next read
 *   open, which goes through the normal miss path.
 *
 * Input Parameters:
 *   filep   - File structure being closed
 *   path    - Absolute path (used as cache key)
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure
 *
 ****************************************************************************/

int pathcache_close(FAR struct file *filep, FAR const char *path)
{
  FAR char *pathbuffer;
  FAR char *abspath;
  int ret = OK;

  DEBUGASSERT(filep != NULL);

  /* The path is obtained by the caller via F_GETPATH and may be NULL.
   * This is an expected, benign condition rather than a fatal error, e.g.:
   *   - the file was unlinked before being closed, so its directory entry
   *     no longer resolves to a path (its cache entry, if any, was already
   *     invalidated at unlink time);
   *   - the underlying file system failed to reconstruct the path, or the
   *     temporary path buffer could not be allocated.
   * In all cases there is no valid key to look the cache up with, so simply
   * skip the cache cleanup instead of asserting and crashing the kernel.
   */

  if (path == NULL)
    {
      return OK;
    }

  /* Read-only files never touched the cache during close, and their
   * entry is still valid, so there is nothing to do.
   */

  if (!(filep->f_oflags & O_WRONLY))
    {
      return OK;
    }

  /* Get the canonical absolute path for locating the cache entry */

  pathbuffer = lib_get_tempbuffer(PATH_MAX);
  if (pathbuffer == NULL)
    {
      return -ENOMEM;
    }

  if (lib_realpath(path, pathbuffer, true) < 0)
    {
      ret = -EINVAL;
      goto errout_with_pathbuffer;
    }

  abspath = pathbuffer;

  /* Drop any entry a concurrent reader may have inserted while we
   * were holding the file open for write.  Such an entry would have
   * captured a mid-write snapshot of the file state.
   */

  lru_cache_remove(&g_pathcache, abspath, strlen(abspath) + 1);

errout_with_pathbuffer:
  lib_put_tempbuffer(pathbuffer);
  return ret;
}

/****************************************************************************
 * Name: pathcache_umount
 *
 * Description:
 *   Invalidate all cache entries belonging to a specific mountpoint
 *
 * Input Parameters:
 *   mountpt - Mountpoint inode being unmounted
 *
 ****************************************************************************/

void pathcache_umount(FAR struct inode *mountpt)
{
  lru_cache_remove_if(&g_pathcache, pathcache_is_match, mountpt);
}

/****************************************************************************
 * Name: pathcache_initialize
 *
 * Description:
 *   Initialize the pathcache
 *
 * Input Parameters:
 *   None
 *
 ****************************************************************************/

void pathcache_initialize(void)
{
  lru_cache_init(&g_pathcache, CONFIG_FS_PATHCACHE_MAX_ENTRIES,
                 CONFIG_FS_PATHCACHE_HASH_SIZE, &g_pathcache_ops);
}

/****************************************************************************
 * Name: pathcache_error
 *
 * Description:
 *   Remove a cached object after an operation reports an error that may
 *   make the reusable lower file state unreliable.
 *
 * Input Parameters:
 *   filep   - File structure that reported the error
 *   errcode - The negated errno value reported by the operation
 *
 ****************************************************************************/

void pathcache_error(FAR struct file *filep, int errcode)
{
  FAR char *path;

  DEBUGASSERT(filep != NULL);

  if (errcode == -ENOSYS || errcode == -ENOTTY)
    {
      return;
    }

  if (filep->f_inode == NULL || !INODE_IS_PATHCACHE(filep->f_inode))
    {
      return;
    }

  path = lib_get_tempbuffer(PATH_MAX);
  if (path != NULL && file_fcntl(filep, F_GETPATH, path) < 0)
    {
      lib_put_tempbuffer(path);
      path = NULL;
    }

  if (path != NULL)
    {
      pathcache_remove(path, PATHCACHE_SELF);
      lib_put_tempbuffer(path);
    }
}
