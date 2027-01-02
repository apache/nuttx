/****************************************************************************
 * binfmt/binfmt_loadmodule.c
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

#include <sys/stat.h>
#include <sched.h>
#include <nuttx/debug.h>
#include <errno.h>
#include <string.h>

#include <nuttx/lib/lib.h>
#include <nuttx/envpath.h>
#include <nuttx/sched.h>
#include <nuttx/kmalloc.h>
#include <nuttx/binfmt/binfmt.h>
#include <nuttx/fs/fs.h>

#include "binfmt.h"

#ifndef CONFIG_BINFMT_DISABLE

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: load_default_priority
 *
 * Description:
 *   Set the default priority of the module to be loaded.  This may be
 *   changed (1) by the actions of the binary format's load() method if
 *   the binary format contains priority information, or (2) by the user
 *   between calls to load_module() and exec_module().
 *
 * Returned Value:
 *   Zero (OK) is returned on success; Otherwise a negated errno value is
 *   returned.
 *
 ****************************************************************************/

static int load_default_priority(FAR struct binary_s *bin)
{
  /* Save that as the priority of child thread */

  bin->priority = nxsched_self()->sched_priority;
  if (bin->priority <= 0)
    {
      bin->priority = SCHED_PRIORITY_DEFAULT;
    }

  return OK;
}

/****************************************************************************
 * Name: load_absmodule
 *
 * Description:
 *   Load a module into memory, bind it to an exported symbol table, and
 *   prep the module for execution.  filename is the path to the file to
 *   be loaded: absolute, or relative to the current working directory.
 *
 * Returned Value:
 *   Zero (OK) is returned on success; a negated errno value is returned on
 *   failure.
 *
 ****************************************************************************/

static int load_absmodule(FAR struct binary_s *bin, FAR const char *filename,
                          FAR const struct symtab_s *exports, int nexports)
{
  FAR struct binfmt_s *binfmt;
  struct stat buf;
  int first = -ENOEXEC;
  int ret = -ENOENT;

  binfo("Loading %s\n", filename);

  /* Traverse the list of registered binary format handlers.  Stop
   * when either (1) a handler recognized and loads the format, or
   * (2) no handler recognizes the format.
   */

  for (binfmt = g_binfmts; binfmt; binfmt = binfmt->next)
    {
      /* Use this handler to try to load the format */

      ret = binfmt->load(bin, filename, exports, nexports);
      if (ret == OK)
        {
          /* Successfully loaded -- break out with ret == 0 */

          binfo("Successfully loaded module %s\n", filename);

          /* Save the filename of the loaded module */

#ifdef CONFIG_BINFMT_STORE_FILENAME
          strlcpy(bin->fname, filename, sizeof(bin->fname));
#endif

          /* Save the unload method for use by unload_module.  A handler
           * without one that loaded another module through load_module()
           * (a script loads its interpreter) keeps that module's method.
           */

          if (binfmt->unload != NULL)
            {
              bin->unload = binfmt->unload;
            }

          binfmt_dumpmodule(bin);
          break;
        }

      /* -ENOEXEC is the "not my format" of a handler.  Keep the first other
       * error (a missing file, or -ENOMEM from a handler that knew the
       * format): the next handlers must not hide it.
       */

      if (first == -ENOEXEC && ret != -ENOEXEC)
        {
          first = ret;
        }

      if (ret == -EACCES)
        {
          /* Access explicitly denied -- stop here; do not let a fallback
           * loader bypass the execute-permission check that already ran.
           */

          break;
        }
    }

  if (ret == OK)
    {
      return OK;
    }

  /* A handler that is not for this format need not look at the file, so
   * only here do we know if a missing file is the reason.
   */

  if (first == -ENOEXEC)
    {
      ret = nx_stat(filename, &buf, 1);
      if (ret < 0)
        {
          return ret;
        }
    }

  return first;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: load_module
 *
 * Description:
 *   Load a module into memory, bind it to an exported symbol table, and
 *   prep the module for execution.
 *
 * Returned Value:
 *   This is a NuttX internal function so it follows the convention that
 *   0 (OK) is returned on success and a negated errno is returned on
 *   failure.
 *
 ****************************************************************************/

int load_module(FAR struct binary_s *bin, FAR const char *filename,
                FAR const struct symtab_s *exports, int nexports)
{
  int ret = -EINVAL;

  /* Verify that we were provided something to work with */

#ifdef CONFIG_DEBUG_FEATURES
  if (bin && filename)
#endif
    {
      /* The libraries the program needs go here */

      list_initialize(&bin->libraries);

      /* Set the default priority of the new program. */

      ret = load_default_priority(bin);
      if (ret < 0)
        {
          return ret;
        }

      /* An empty file name names no file (POSIX: ENOENT).  It is not a
       * bare file name to search for in PATH.
       */

      if (filename[0] == '\0')
        {
          return -ENOENT;
        }

      /* A bare file name (no '/') is searched for in PATH.  Any other path
       * is used as given: an absolute path, or a path relative to the
       * current working directory, as POSIX specifies for a name that
       * contains a '/'.
       */

#ifdef CONFIG_LIBC_ENVPATH
      if (strchr(filename, '/') == NULL)
        {
          FAR char *fullpath;
          ENVPATH_HANDLE handle;

          ret = -ENOENT;

          /* Initialize to traverse the PATH variable */

          handle = envpath_init("PATH");
          if (handle)
            {
              /* Get the next absolute file path */

              while ((fullpath = envpath_next(handle, filename)) != NULL)
                {
                  /* Try to load the file at this path */

                  ret = load_absmodule(bin, fullpath, exports, nexports);

                  /* Free the allocated fullpath */

                  lib_free(fullpath);

                  /* Break out of the loop with ret == OK on success */

                  if (ret == OK)
                    {
                      break;
                    }
                }

              /* Release the traversal handle */

              envpath_release(handle);

              /* On success, return immediately.  Otherwise fall through to
               * load_absmodule(filename) so that binfmts which resolve by
               * basename (e.g. the builtin loader) still get a chance when
               * no on-disk file was found via PATH.
               */

              if (ret == OK)
                {
                  return ret;
                }
            }
        }

#endif

      /* We already have the one and only path to the file to be
       * loaded.
       */

      ret = load_absmodule(bin, filename, exports, nexports);
    }

  return ret;
}

#endif /* CONFIG_BINFMT_DISABLE */
