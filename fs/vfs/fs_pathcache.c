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
#include <dirent.h>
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

struct pathcache_listing_s
{
  int count;                    /* Number of entries in the listing */
  FAR struct dirent entries[];  /* Flexible array of directory entries */
};

struct pathcache_dirent_s
{
  struct fs_dirent_s pc_base;   /* fd_root / fd_path / fd_pathcache */
  FAR struct file *pc_cached;   /* The cached file holding the listing */
  int pc_pos;                   /* Current replay position */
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
static atomic_t g_pathcache_gen;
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
      /* A directory entry caches a snapshot listing of entry names, so it
       * is freed here; a regular file caches an open file object, so it is
       * closed.
       */

      if (filep->f_oflags & O_DIRECTORY)
        {
          fs_heap_free(filep->f_priv);
        }
      else
        {
          filep->f_inode->u.i_mops->close(filep);
        }

      inode_release(filep->f_inode);
      file_deallocate(filep);
    }
}

/****************************************************************************
 * Name: pathcache_gen_bump
 *
 * Description:
 *   Advance the invalidation generation.  A reader records the generation
 *   before opening a file and drops its snapshot if it changed, so a
 *   concurrent write does not leave a stale entry behind.
 *
 ****************************************************************************/

static void pathcache_gen_bump(void)
{
  atomic_add(&g_pathcache_gen, 1);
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
 *   gen_before - Invalidation generation recorded before the open
 *
 * Returned Value:
 *   OK on success; a negated errno value on failure
 *
 ****************************************************************************/

static int pathcache_create(FAR struct file *filep, FAR char *abspath,
                            int gen_before)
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

  /* The snapshot is inserted unready so a concurrent lookup cannot hit it
   * before the stale check below.  Drop it if an invalidation happened
   * while the file was being opened, otherwise publish it.
   */

  if (atomic_read(&g_pathcache_gen) != gen_before)
    {
      lru_cache_remove(&g_pathcache, abspath, strlen(abspath) + 1);
    }
  else
    {
      cached_file->f_pathcache_ready = true;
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

  if (!cached_file->f_pathcache_ready)
    {
      pathcache_put(cached_file);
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

  /* The snapshot is opened read-only, so only read-only opens use the
   * cache: a writable open would get a read-only descriptor, and O_EXCL
   * must fail on an existing file instead of hitting the cache.
   */

  if ((oflags & O_ACCMODE) != O_RDONLY ||
      ((oflags & O_CREAT) && (oflags & O_EXCL)))
    {
      /* A writable open invalidates the cached read-only snapshot, and a
       * create changes the parent directory's listing.
       */

      if ((oflags & O_ACCMODE) != O_RDONLY)
        {
          lru_cache_remove(&g_pathcache, abspath, strlen(abspath) + 1);
        }

      if (oflags & O_CREAT)
        {
          pathcache_remove(abspath, PATHCACHE_PARENT);
        }

      ret = inode->u.i_mops->open(filep, relpath, oflags, mode);
      if (ret >= 0)
        {
          /* A concurrent reader may have re-cached the file or the parent
           * listing while the open was in flight; invalidate them again.
           */

          pathcache_remove(abspath, PATHCACHE_SELF | PATHCACHE_PARENT);
        }

      goto errout_with_pathbuffer;
    }

  /* Look up for cached entry (internally locked) */

  cached_file = pathcache_lookup(abspath, false);

  /* Cache miss */

  if (cached_file == NULL)
    {
      int gen_before = atomic_read(&g_pathcache_gen);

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

      if (oflags & O_CREAT)
        {
          /* A concurrent reader may have re-cached the parent listing
           * while the create was in flight; invalidate it again.
           */

          pathcache_remove(abspath, PATHCACHE_PARENT);
        }

      /* File opened successfully. Now try to create a cache entry.
       * Only cache files opened in read-only mode here.
       * If caching fails for any reason, we still return success because
       * the file is already opened. Caching is just an optimization.
       */

      if (!(oflags & O_WRONLY))
        {
          pathcache_create(filep, abspath, gen_before);
        }

      goto errout_with_pathbuffer;
    }
  else
    {
      /* Cache hit.
       * Duplicating the cached file into the provided file pointer.
       */

      ret = inode->u.i_mops->dup(cached_file, filep);

      /* Put the cache entry every time we have finished using it. */

      pathcache_put(cached_file);
      if (ret < 0)
        {
          goto errout_with_pathbuffer;
        }

      /* Drop the cached snapshot before O_TRUNC changes the state it
       * describes.
       */

      if (oflags & O_TRUNC)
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
  FAR struct pathcache_dirent_s *pdir;
  FAR struct pathcache_listing_s *listing;
  FAR struct file *cached_file;
  FAR struct fs_dirent_s *tmpdir;
  FAR struct dirent entry;
  int count;
  int gen_before;
  int i;
  int ret;

  /* Find the cached listing, or snapshot it on a miss. */

  cached_file = pathcache_lookup(path, true);
  if (cached_file == NULL)
    {
      gen_before = atomic_read(&g_pathcache_gen);

      /* Open the real directory and snapshot its entry names. */

      ret = inode->u.i_mops->opendir(inode, relpath, &tmpdir);
      if (ret < 0)
        {
          return ret;
        }

      count = 0;

      /* readdir() returns 0 or a positive count per entry; only a negative
       * value means end-of-directory or error.
       */

      while (inode->u.i_mops->readdir(inode, tmpdir, &entry) >= 0)
        {
          count++;
        }

      listing = fs_heap_zalloc(sizeof(*listing) +
                               count * sizeof(struct dirent));
      if (listing == NULL)
        {
          inode->u.i_mops->closedir(inode, tmpdir);
          return -ENOMEM;
        }

      listing->count = count;
      if (count > 0)
        {
          ret = inode->u.i_mops->rewinddir(inode, tmpdir);
          if (ret < 0)
            {
              fs_heap_free(listing);
              inode->u.i_mops->closedir(inode, tmpdir);
              return ret;
            }

          for (i = 0; i < count; i++)
            {
              ret = inode->u.i_mops->readdir(inode, tmpdir,
                                            &listing->entries[i]);
              if (ret < 0)
                {
                  if (ret == -ENOENT)
                    {
                      /* A concurrent unlink removed an entry since the
                       * count above; truncate the snapshot.
                       */

                      break;
                    }

                  fs_heap_free(listing);
                  inode->u.i_mops->closedir(inode, tmpdir);
                  return ret;
                }
            }

          listing->count = i;
        }

      inode->u.i_mops->closedir(inode, tmpdir);

      cached_file = file_allocate();
      if (cached_file == NULL)
        {
          fs_heap_free(listing);
          return -ENOMEM;
        }

      inode_addref(inode);
      cached_file->f_oflags = O_DIRECTORY;
      cached_file->f_inode  = inode;
      cached_file->f_priv   = listing;

      /* Take the stream's reference before exposing the snapshot to the
       * cache: a concurrent invalidation between the insert and the get
       * would otherwise free the snapshot while we still hold it.
       */

      pathcache_get(cached_file);

      (void)lru_cache_insert(&g_pathcache, path, strlen(path) + 1,
                             cached_file);

      /* A concurrent change invalidated the cache while this opendir was
       * in flight; drop the stale listing, otherwise publish it.
       */

      if (atomic_read(&g_pathcache_gen) != gen_before)
        {
          lru_cache_remove(&g_pathcache, path, strlen(path) + 1);
        }
      else
        {
          cached_file->f_pathcache_ready = true;
        }
    }

  /* Build a replay stream over the snapshot. */

  pdir = fs_heap_zalloc(sizeof(*pdir));
  if (pdir == NULL)
    {
      pathcache_put(cached_file);
      return -ENOMEM;
    }

  pdir->pc_base.fd_pathcache = true;
  pdir->pc_cached = cached_file;
  pdir->pc_pos = 0;
  *dir = &pdir->pc_base;

  return OK;
}

/****************************************************************************
 * Name: pathcache_readdir
 *
 * Description:
 *   Return the next entry from a replayed directory snapshot.
 *
 ****************************************************************************/

int pathcache_readdir(FAR struct inode *mountpt,
                      FAR struct fs_dirent_s *dir, FAR struct dirent *entry)
{
  FAR struct pathcache_dirent_s *pdir =
    (FAR struct pathcache_dirent_s *)dir;
  FAR struct pathcache_listing_s *listing = pdir->pc_cached->f_priv;

  if (pdir->pc_pos >= listing->count)
    {
      return -ENOENT;
    }

  memcpy(entry, &listing->entries[pdir->pc_pos], sizeof(*entry));
  pdir->pc_pos++;
  return OK;
}

/****************************************************************************
 * Name: pathcache_rewinddir
 *
 * Description:
 *   Reset the replay position of a cached directory snapshot.
 *
 ****************************************************************************/

int pathcache_rewinddir(FAR struct inode *mountpt,
                        FAR struct fs_dirent_s *dir)
{
  FAR struct pathcache_dirent_s *pdir =
    (FAR struct pathcache_dirent_s *)dir;

  pdir->pc_pos = 0;
  return OK;
}

/****************************************************************************
 * Name: pathcache_closedir
 *
 * Description:
 *   Release the replay stream and its reference on the cached snapshot.
 *
 ****************************************************************************/

int pathcache_closedir(FAR struct inode *mountpt,
                       FAR struct fs_dirent_s *dir)
{
  FAR struct pathcache_dirent_s *pdir =
    (FAR struct pathcache_dirent_s *)dir;

  pathcache_put(pdir->pc_cached);
  fs_heap_free(pdir);
  return OK;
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

  pathcache_gen_bump();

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

  if ((filep->f_oflags & O_ACCMODE) == O_RDONLY)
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

  pathcache_gen_bump();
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
  pathcache_gen_bump();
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
