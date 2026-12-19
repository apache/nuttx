/****************************************************************************
 * fs/inode/fs_inodesearch.c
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

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <limits.h>
#include <assert.h>
#include <errno.h>

#include <nuttx/fs/fs.h>
#include <nuttx/sched.h>
#include <nuttx/lib/lib.h>

#include "inode/inode.h"

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int _inode_compare(FAR const char *fname, FAR struct inode *inode);
#ifdef CONFIG_FS_LINKS
static int _inode_linktarget(FAR struct inode **inode,
                             FAR struct inode_search_s *desc);
#endif
static int _inode_canonicalize(FAR char *path, FAR char *dst_min);

/****************************************************************************
 * Public Data
 ****************************************************************************/

#undef g_root_inode
DEFINE_PER_CPU_BSS_BMP(FAR struct inode *, g_root_inode);
#define g_root_inode this_cpu_var_bmp(g_root_inode)

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: _inode_isdot
 ****************************************************************************/

static inline bool _inode_isdot(FAR const char *name)
{
  return name[0] == '.' && (name[1] == '\0' || name[1] == '/');
}

/****************************************************************************
 * Name: _inode_compare
 *
 * Description:
 *   Compare two inode names
 *
 ****************************************************************************/

static int _inode_compare(FAR const char *fname, FAR struct inode *inode)
{
  FAR char *nname = inode->i_name;

  if (!fname)
    {
      return -1;
    }

  for (; ; )
    {
      /* At the end of the node name? */

      if (!*nname)
        {
          /* Yes.. also at the end of find name? */

          if (!*fname || *fname == '/')
            {
              /* Yes.. return match */

              return 0;
            }
          else
            {
              /* No... return find name > node name */

              return 1;
            }
        }

      /* At end of the find name? */

      else if (!*fname || *fname == '/')
        {
          /* Yes... return find name < node name */

          return -1;
        }

      /* Check for non-matching characters */

      else if (*fname > *nname)
        {
          return 1;
        }
      else if (*fname < *nname)
        {
          return -1;
        }

      /* Not at the end of either string and all of the
       * characters still match.  keep looking.
       */

      else
        {
          fname++;
          nname++;
        }
    }
}

/****************************************************************************
 * Name: _inode_linktarget
 *
 * Description:
 *   If the inode is a soft link, then (1) recursively look-up the inode
 *   referenced by the soft link, and (2) return the inode referenced by
 *   the soft link.
 *
 * Assumptions:
 *   The caller holds the inode tree lock (inode_lock() or inode_rlock())
 *
 ****************************************************************************/

#ifdef CONFIG_FS_LINKS
static int _inode_linktarget(FAR struct inode **inode,
                             FAR struct inode_search_s *desc)
{
  unsigned int count = 0;
  bool trailing;
  bool save;
  int ret = -ENOENT;

  DEBUGASSERT(desc != NULL && inode != NULL && *inode != NULL);

  /* An infinite loop is avoided only by the loop count. */

  save = desc->nofollow;
  trailing = desc->trailing;
  while (INODE_IS_SOFTLINK(*inode))
    {
      FAR const char *link = (FAR const char *)(*inode)->u.i_link;

      /* Reset and reinitialize the search descriptor.  */

      inode_search_release(desc);
      ret = inode_search_setup(desc, link, true);
      if (ret < 0)
        {
          break;
        }

      /* Look up inode associated with the target of the symbolic link */

      ret = inode_search(desc, inode);
      if (ret < 0)
        {
          break;
        }

      /* Limit the number of symbolic links that we pass through */

      if (++count > SYMLOOP_MAX)
        {
          ret = -ELOOP;
          break;
        }

      /* Set up for the next time through the loop */

      DEBUGASSERT(*inode != NULL);
    }

  desc->nofollow = save;
  desc->trailing = trailing;
  return ret;
}
#endif

/****************************************************************************
 * Name: _compute_path_depth
 ****************************************************************************/

static int _compute_path_depth(FAR const char *path)
{
  FAR const char *name = path;
  int depth = 0;

  /* After _inode_canonicalize(), path never contains ".." segments,
   * so we only need to count path components.
   */

  while (*name != '\0')
    {
      depth++;
      name = inode_nextname(name);
    }

  return depth;
}

/****************************************************************************
 * Name: _inode_canonicalize
 *
 * Description:
 *   Remove "." and ".." segments from an absolute path in-place.
 *   The path MUST start with '/'.  'dst_min' is the lowest write
 *   position ".." may pop to (path + 1 for the host root, or just
 *   past the chroot prefix).  ".." that would ascend beyond that
 *   floor is dropped.  Returns -ENAMETOOLONG if the canonicalized
 *   result is >= PATH_MAX bytes.
 *
 ****************************************************************************/

static int _inode_canonicalize(FAR char *path, FAR char *dst_min)
{
  /* Skip the initial '/' -- caller guarantees absolute path */

  FAR char *src = path + 1;
  FAR char *dst = path + 1;

  while (*src != '\0')
    {
      /* Skip duplicate slashes */

      if (*src == '/')
        {
          src++;
          continue;
        }

      /* Check for "." (current directory) */

      if (src[0] == '.' && (src[1] == '/' || src[1] == '\0'))
        {
          src += (src[1] == '/') ? 2 : 1;
          continue;
        }

      /* Check for ".." (parent directory) */

      if (src[0] == '.' && src[1] == '.' &&
          (src[2] == '/' || src[2] == '\0'))
        {
          if (dst > dst_min)
            {
              /* Remove trailing slash first */

              dst--;

              /* Scan backward to find the previous '/' */

              while (dst > dst_min && *(dst - 1) != '/')
                {
                  dst--;
                }
            }

          src += (src[2] == '/') ? 3 : 2;
          continue;
        }

      /* Regular path component: copy until end of segment (including '/') */

      do
        {
          if (dst != src)
            {
              *dst = *src;
            }

          dst++;
          src++;
        }
      while (*src != '\0' && *(src - 1) != '/');
    }

  /* Remove trailing slash (unless root "/") */

  if (dst > path + 1 && *(dst - 1) == '/')
    {
      dst--;
    }

  *dst = '\0';

  /* After canonicalization, check if the resolved path exceeds PATH_MAX */

  if ((dst - path) >= PATH_MAX)
    {
      return -ENAMETOOLONG;
    }

  return 0;
}

/****************************************************************************
 * Name: _inode_checkpath
 *
 * Description:
 *   Check path length constraints.  Returns 1 if the path is already a
 *   simple absolute path that needs no canonicalization.
 ****************************************************************************/

static int _inode_checkpath(FAR const char *path, FAR bool *trailing)
{
  bool is_simple = true;
  int namelen = 0;
  int pathlen = 0;
  bool dot = false;
  bool dotdot = false;

  if (*path == '\0')
    {
      return -ENOENT;
    }

  /* Check each segment of the path */

  while (pathlen < PATH_MAX)
    {
      if (*path == '/' || *path == '\0')
        {
          /* Remember how the last nonempty component ended. */

          if (namelen > 0)
            {
              *trailing = *path == '/';
            }

          if (is_simple && pathlen > 0 &&
              !(pathlen == 1 && namelen == 0 && *path == '\0'))
            {
              if (namelen == 0 || dot || dotdot)
                {
                  is_simple = false;
                }
            }

          if (*path == '\0')
            {
              break;
            }

          namelen = 0;
          dot = false;
          dotdot = false;
        }
      else
        {
          if (pathlen == 0)
            {
              is_simple = false;
            }

          if (++namelen > NAME_MAX)
            {
              return -ENAMETOOLONG;
            }

          if (namelen == 1)
            {
              dot = *path == '.';
              dotdot = dot;
            }
          else if (namelen == 2)
            {
              dot = false;
              dotdot = dotdot && *path == '.';
            }
          else
            {
              dot = false;
              dotdot = false;
            }
        }

      path++;
      pathlen++;
    }

  if (pathlen >= PATH_MAX)
    {
      return -ENAMETOOLONG;
    }

  return is_simple;
}

#ifdef CONFIG_FS_CHROOT
/****************************************************************************
 * Name: _inode_root_path
 *
 * Description:
 *   Return the calling group's jail prefix, or NULL if none is installed.
 *
 ****************************************************************************/

static FAR const char *_inode_root_path(void)
{
  FAR struct tcb_s *tcb = nxsched_self();

  if (tcb != NULL && tcb->group != NULL)
    {
      return tcb->group->tg_root;
    }

  return NULL;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: inode_search_release
 *
 * Description:
 *   Release any buffer allocated by inode_search_setup().
 *
 ****************************************************************************/

void inode_search_release(FAR struct inode_search_s *desc)
{
  if (desc->buffer != NULL)
    {
      lib_put_tempbuffer(desc->buffer);
      desc->buffer = NULL;
    }
}

/****************************************************************************
 * Name: inode_search_setup
 *
 * Description:
 *   Initialize a search descriptor and make 'path' host-absolute: join
 *   the current directory of the task group if it is relative, prepend the
 *   chroot jail to an absolute path if one is installed, and canonicalize
 *   "." / "..".  For simple absolute paths that already
 *   need no expansion or canonicalization, desc->path may point directly at
 *   the caller-provided path and desc->buffer will remain NULL.
 *
 ****************************************************************************/

int inode_search_setup(FAR struct inode_search_s *desc,
                       FAR const char *path, bool nofollow)
{
  FAR const char *root = NULL;
  FAR char *dst_min;
  size_t rootlen = 0;
  size_t buflen;
  int ret;

  desc->path     = path;
  desc->peer     = NULL;
  desc->parent   = NULL;
  desc->relpath  = NULL;
  desc->buffer   = NULL;
  desc->nofollow = nofollow;
  desc->trailing = false;

  if (path == NULL)
    {
      return -EINVAL;
    }

  ret = _inode_checkpath(path, &desc->trailing);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_FS_CHROOT
  root = _inode_root_path();
  if (root != NULL)
    {
      rootlen = strlen(root);
    }
#endif

  /* Fast path for the common case where the caller already passes a simple
   * absolute path.  Avoid allocating a PATH_MAX temporary buffer and copying
   * the string only to canonicalize it back to the same value.  Keep the
   * existing buffer path for nofollow searches so symbolic-link target
   * handling can continue to rely on a mutable path buffer.
   */

  if (root == NULL && !nofollow && ret > 0)
    {
      return OK;
    }

  /* For a relative path the absolute form is "<cwd>/<path>", with the
   * host path of the current directory of the task group (fs_cwd_join()).
   * That concatenation can exceed PATH_MAX even when the relative path
   * itself is within PATH_MAX: a relative path of PATH_MAX-1 bytes
   * is legal per pathconf(_PC_PATH_MAX), but the prefix added by the
   * cwd pushes the uncanonicalized form past the limit.  Then a second
   * buffer of the size that fs_cwd_join() gives holds the full absolute
   * form, so that ".." segments are
   * collapsed against the correct suffix; truncating first could
   * drop the trailing component and let ".." collapse the path onto
   * a directory (yielding the wrong errno, e.g. EISDIR, instead of
   * resolving the file).  _inode_canonicalize() still rejects any
   * result whose canonicalized length reaches PATH_MAX.
   */

  /* rootlen is for an absolute path and for the default directory.  For
   * a relative path fs_cwd_join() gives the size that it needs.
   */

  buflen = strlen(path) + 1 + rootlen;
  if (buflen < PATH_MAX)
    {
      buflen = PATH_MAX;
    }

  desc->buffer = lib_get_tempbuffer(buflen);
  if (desc->buffer == NULL)
    {
      return -ENOMEM;
    }

  if (*path != '/')
    {
      ret = fs_cwd_join(path, desc->buffer, buflen);
      if (ret > 0 && ret > buflen)
        {
          /* Too long for the first buffer: once more with the size */

          inode_search_release(desc);
          buflen = ret;
          desc->buffer = lib_get_tempbuffer(buflen);
          if (desc->buffer == NULL)
            {
              return -ENOMEM;
            }

          ret = fs_cwd_join(path, desc->buffer, buflen);
          if (ret > 0 && ret > buflen)
            {
              ret = -ENAMETOOLONG;
            }
        }

      if (ret < 0)
        {
          inode_search_release(desc);
          return ret;
        }
    }
  else if (root != NULL)
    {
      snprintf(desc->buffer, buflen, "%s%s", root, path);
    }
  else
    {
      strlcpy(desc->buffer, path, buflen);
    }

  desc->path = desc->buffer;

  /* Canonicalize the path to remove "." and ".." segments.  This ensures
   * that mountpoint relpath never contains ".." which most filesystems
   * (tmpfs, romfs, etc.) cannot resolve.  When a jail is installed,
   * dst_min keeps ".." from popping above tg_root.
   */

  dst_min = desc->buffer + 1;
#ifdef CONFIG_FS_CHROOT
  if (root != NULL)
    {
      dst_min = desc->buffer + rootlen;
      if (rootlen > 0 && root[rootlen - 1] != '/')
        {
          dst_min++;
        }
    }
#endif

  ret = _inode_canonicalize(desc->buffer, dst_min);
  if (ret < 0)
    {
      inode_search_release(desc);
    }

  return ret;
}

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
 * Assumptions:
 *   The caller holds the inode tree lock (inode_lock() or inode_rlock())
 *   The descriptor was initialized with inode_search_setup()
 *
 ****************************************************************************/

int inode_search(FAR struct inode_search_s *desc, FAR struct inode **inodep)
{
  FAR const char   *name;
  FAR struct inode *inode   = g_root_inode;
  FAR struct inode *left    = NULL;
  FAR struct inode *above   = NULL;
  FAR const char   *relpath = NULL;
  int ret = -ENOENT;

  DEBUGASSERT(desc != NULL && desc->path != NULL);

  name = desc->path;

  /* Traverse the pseudo file system node tree until either (1) all nodes
   * have been examined without finding the matching node, or (2) the
   * matching node is found.
   */

  while (inode != NULL)
    {
      int result = _inode_compare(name, inode);

      /* Case 1:  The name is less than the name of the node.
       * Since the names are ordered, these means that there
       * is no peer node with this name and that there can be
       * no match in the filesystem.
       */

      if (result < 0)
        {
          inode = NULL;
          break;
        }

      /* Case 2: the name is greater than the name of the node.
       * In this case, the name may still be in the list to the
       * "right"
       */

      else if (result > 0)
        {
          /* Continue looking to the "right" of this inode. */

          left  = inode;
          inode = inode->i_peer;
        }

      /* The names match */

      else
        {
          /* Now there are three remaining possibilities:
           *   (1) This is the node that we are looking for.
           *   (2) The node we are looking for is "below" this one.
           *   (3) This node is a mountpoint and will absorb all requests
           *       below this one
           */

          name = inode_nextname(name);
          if (*name == '\0' ||
              (INODE_IS_MOUNTPT(inode) && _compute_path_depth(name) > 0))
            {
              /* Either (1) we are at the end of the path, so this must be
               * the node we are looking for or else (2) this node is a
               * mountpoint and will handle the remaining part of the
               * pathname
               */

              relpath = name;
              ret = OK;
              break;
            }
          else
            {
              /* More nodes to be examined in the path "below" this one. */

#ifdef CONFIG_FS_LINKS
              /* Was the node a soft link?  If so, then we need need to
               * continue below the target of the link, not the link itself.
               */

              if (INODE_IS_SOFTLINK(inode))
                {
                  FAR struct inode *newnode = inode;
                  FAR char *rest;
                  int status;

                  /* name points into desc->buffer, which
                   * _inode_linktarget() releases and reuses for the link
                   * target.  Keep a copy of the rest of the path.
                   */

                  rest = lib_get_tempbuffer(PATH_MAX);
                  if (rest == NULL)
                    {
                      ret = -ENOMEM;
                      break;
                    }

                  strlcpy(rest, name, PATH_MAX);

                  /* If this intermediate inode in the is a soft link, then
                   * (1) recursively look-up the inode referenced by the
                   * soft link, and (2) continue searching with that inode
                   * instead.
                   */

                  status = _inode_linktarget(&newnode, desc);
                  if (status < 0)
                    {
                      /* Probably means that the target of the symbolic link
                       * does not exist.
                       */

                      lib_put_tempbuffer(rest);
                      ret = status;
                      break;
                    }

                  /* The node was a valid symbolic link and we have jumped
                   * to a different spot in the pseudo file system tree.
                   * Check if this took us to a mountpoint.
                   */

                  if (INODE_IS_MOUNTPT(newnode))
                    {
                      /* Return the mountpoint information.  NOTE that the
                       * last path to the link target was already set by
                       * _inode_linktarget().
                       */

                      inode   = newnode;
                      above   = desc->parent;
                      left    = desc->peer;
                      ret     = OK;

                      if (*desc->relpath != '\0')
                        {
                          /* desc->relpath ends desc->buffer, which holds
                           * at least PATH_MAX bytes: append the rest of
                           * the path to it.
                           */

                          strlcat(desc->buffer, "/", PATH_MAX);
                          strlcat(desc->buffer, rest, PATH_MAX);
                          lib_put_tempbuffer(rest);
                          relpath = desc->relpath;
                          break;
                        }
                    }

                  /* desc->buffer holds the rest of the path from now on */

                  lib_put_tempbuffer(desc->buffer);
                  desc->buffer = rest;

                  if (INODE_IS_MOUNTPT(newnode))
                    {
                      relpath = rest;
                      break;
                    }

                  /* Continue from this new inode */

                  name  = rest;
                  inode = newnode;
                }
#endif

              /* Keep looking at the next level "down" */

              above = inode;
              left  = NULL;
              inode = inode->i_child;
              if (!INODE_IS_PSEUDODIR(above))
                {
                  /* The prefix of the path is not a directory */

                  ret = -ENOTDIR;
                  break;
                }
            }
        }
    }

  /* The node may or may not be null as per one of the following four cases:
   *
   * With node = NULL
   *
   *   (1) We went left past the final peer:  The new node name is larger
   *       than any existing node name at that level.
   *   (2) We broke out in the middle of the list of peers because the name
   *       was not found in the ordered list.
   *   (3) We went down past the final parent:  The new node name is
   *       "deeper" than anything that we currently have in the tree.
   *
   * With node != NULL
   *
   *   (4) When the node matching the full path is found
   */

  desc->path    = name;
  desc->peer    = left;
  desc->parent  = above;
  desc->relpath = relpath;

#ifdef CONFIG_FS_LINKS
  if (ret >= 0)
    {
      DEBUGASSERT(inode != NULL);

      /* Is the terminal node a softlink? Should we follow it? */

      if (!desc->nofollow && INODE_IS_SOFTLINK(inode))
        {
          /* The terminating inode is a valid soft link:  Return the inode,
           * corresponding to link target.  _inode_linktarget() will follow
           * a link (or a series of links to links) and will return the
           * link target of the final symbolic link in the series.
           */

          ret = _inode_linktarget(&inode, desc);
          if (ret < 0)
            {
              /* The most likely cause for failure is that the target of the
               * symbolic link does not exist.
               */

              return ret;
            }
        }
      else if (!desc->nofollow && INODE_IS_HARDLINK(inode))
        {
          /* The terminating inode is a valid hard link */

          inode = inode->i_private;
          DEBUGASSERT(inode != NULL);
        }
    }
#endif

  if (inodep != NULL)
    {
      *inodep = inode;
    }

  return ret;
}

/****************************************************************************
 * Name: inode_nextname
 *
 * Description:
 *   Given a path with node names separated by '/', return the next path
 *   segment name.
 *
 ****************************************************************************/

FAR const char *inode_nextname(FAR const char *name)
{
  /* Search for the '/' delimiter or the NUL terminator at the end of the
   * path segment.
   */

  while (*name != '\0' && *name != '/')
    {
      name++;
    }

  /* If we found the '/' delimiter, then the path segment we want begins at
   * the next character (which might also be the NUL terminator).
   */

  while (*name == '/')
    {
      name++;
    }

  /* Skip single '.' path segment, but not '..'. This includes a lone
   * trailing '.' as the final path component (e.g. "/foo/."), which
   * refers to "foo" itself the same way "/foo/./" would -- without this,
   * a trailing '.' is instead treated as a literal child name to look up
   * under "foo" and fails to resolve, since no real node is ever named
   * ".", rather than resolving to the node the search already reached.
   */

  if (_inode_isdot(name))
    {
      if (*(name + 1) == '/')
        {
          /* If there is a '/' after '.',
           * continue searching from the next character
           */

          name = inode_nextname(name);
        }
      else
        {
          /* Lone trailing '.': point past it, at the terminating NUL,
           * the same as if the path had ended one character earlier.
           */

          name++;
        }
    }

  return name;
}
