/****************************************************************************
 * libs/libc/misc/lib_glob.c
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

#include <dirent.h>
#include <errno.h>
#include <fnmatch.h>
#include <glob.h>
#include <limits.h>
#include <pwd.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "libc.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct match_s
{
  FAR struct match_s *next;
  char name[1];
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int append(FAR struct match_s **tail, FAR const char *name,
                  size_t len, int mark);
static int do_glob(FAR char *buf, size_t pos, int type, FAR char *pat,
                   int flags,
                   CODE int (*errfunc)(FAR const char *path, int err),
                   FAR struct match_s **tail);
static int glob_home(FAR const char *user, FAR char *home);
static int ignore_err(FAR const char *path, int err);
static void freelist(FAR struct match_s *head);
static int sort(FAR const void *a, FAR const void *b);

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: append
 ****************************************************************************/

static int append(FAR struct match_s **tail, FAR const char *name,
                  size_t len, int mark)
{
  FAR struct match_s *new = lib_malloc(sizeof(struct match_s) + len + 1);

  if (new == NULL)
    {
      return -1;
    }

  (*tail)->next = new;
  new->next = NULL;
  memcpy(new->name, name, len + 1);
  if (mark && len && name[len - 1] != '/')
    {
      new->name[len] = '/';
      new->name[len + 1] = '\0';
    }

  *tail = new;
  return 0;
}

/****************************************************************************
 * Name: do_glob
 ****************************************************************************/

static int do_glob(FAR char *buf, size_t pos, int type, FAR char *pat,
                   int flags,
                   CODE int (*errfunc)(FAR const char *path, int err),
                   FAR struct match_s **tail)
{
  ptrdiff_t i = 0;
  ptrdiff_t j = 0;
  int in_bracket = 0;
  int overflow = 0;
  FAR char *p2;
  char saved_sep = '/';
  FAR DIR *dir;
  int old_errno;
  FAR struct dirent *de;
  int readerr;

  /* If GLOB_MARK is unused, we don't care about type. */

  if (!type && !(flags & GLOB_MARK))
    {
      type = DT_REG;
    }

  /* Special-case the remaining pattern being all slashes, in
   * which case we can use caller-passed type if it's a dir.
   */

  if (*pat && type != DT_DIR)
    {
      type = 0;
    }

  while (pos + 1 < PATH_MAX && *pat == '/')
    {
      buf[pos++] = *pat++;
    }

  /* Consume maximal [escaped-]literal prefix of pattern, copying
   * and un-escaping it to the running buffer as we go.
   */

  for (; pat[i] != '*' && pat[i] != '?'
       && (!in_bracket || pat[i] != ']'); i++)
    {
      if (!pat[i])
        {
          if (overflow)
            {
              return 0;
            }

          pat += i;
          pos += j;
          i = j = 0;
          break;
        }
      else if (pat[i] == '[')
        {
          in_bracket = 1;
        }
      else if (pat[i] == '\\' && !(flags & GLOB_NOESCAPE))
        {
          /* Backslashes inside a bracket are (at least by
           * our interpretation) non-special, so if next
           * char is ']' we have a complete expression.
           */

          if (in_bracket && pat[i + 1] == ']')
            {
              break;
            }

          /* Unpaired final backslash never matches. */

          if (!pat[i + 1])
            {
              return 0;
            }

          i++;
        }

      if (pat[i] == '/')
        {
          if (overflow)
            {
              return 0;
            }

          in_bracket = 0;
          pat += i + 1;
          i = -1;
          pos += j + 1;
          j = -1;
        }

      /* Only store a character if it fits in the buffer, but if
       * a potential bracket expression is open, the overflow
       * must be remembered and handled later only if the bracket
       * is unterminated (and thereby a literal), so as not to
       * disallow long bracket expressions with short matches.
       */

      if (pos + (j + 1) < PATH_MAX)
        {
          buf[pos + j++] = pat[i];
        }
      else if (in_bracket)
        {
          overflow = 1;
        }
      else
        {
          return 0;
        }

      /* If we consume any new components, the caller-passed type
       * or dummy type from above is no longer valid.
       */

      type = 0;
    }

  buf[pos] = 0;
  if (!*pat)
    {
      /* If we consumed any components above, or if GLOB_MARK is
       * requested and we don't yet know if the match is a dir,
       * we must confirm the file exists and/or determine its type.
       *
       * If marking dirs, symlink type is inconclusive; we need the
       * type for the symlink target, and therefore must try stat
       * first unless type is known not to be a symlink. Otherwise,
       * or if that fails, use lstat for determining existence to
       * avoid false negatives in the case of broken symlinks.
       */

      struct stat st;

      if ((flags & GLOB_MARK) && (!type || type == DT_LNK)
           && !stat(buf, &st))
        {
          if (S_ISDIR(st.st_mode))
            {
              type = DT_DIR;
            }
          else
            {
              type = DT_REG;
            }
        }

      if (!type && lstat(buf, &st))
        {
          if (get_errno() != ENOENT &&
              (errfunc(buf, get_errno()) || (flags & GLOB_ERR) != 0))
            {
              return GLOB_ABORTED;
            }

          return 0;
        }

      if (append(tail, buf, pos, (flags & GLOB_MARK) && type == DT_DIR))
        {
          return GLOB_NOSPACE;
        }

      return 0;
    }

  p2 = pat;
  in_bracket = 0;
  for (; *p2 != '\0'; p2++)
    {
      if (*p2 == '\\' && !(flags & GLOB_NOESCAPE) && p2[1] != '\0')
        {
          if (p2[1] == '/')
            {
              saved_sep = '\\';
              break;
            }

          p2++;
          continue;
        }

      if (!in_bracket)
        {
          if (*p2 == '[')
            {
              in_bracket = 1;
              if (p2[1] == '!' || p2[1] == '^')
                {
                  p2++;
                }

              if (p2[1] == ']')
                {
                  p2++;
                }
            }
          else if (*p2 == '/')
            {
              break;
            }
        }
      else if (*p2 == ']')
        {
          in_bracket = 0;
        }
    }

  if (*p2 == '\0')
    {
      p2 = NULL;
    }

  dir = opendir(pos ? buf : ".");
  if (!dir)
    {
      if (errfunc(buf, get_errno()) || (flags & GLOB_ERR) != 0)
        {
          return GLOB_ABORTED;
        }

      return 0;
    }

  old_errno = get_errno();
  while (set_errno(0), de = readdir(dir))
    {
      size_t l;
      int fnm_flags;
      int r;

      /* Quickly skip non-directories when there's pattern left. */

      if (p2 && de->d_type && de->d_type != DT_DIR && de->d_type != DT_LNK)
        {
          continue;
        }

      l = strlen(de->d_name);
      if (l >= PATH_MAX - pos)
        {
          continue;
        }

      if (p2)
        {
          *p2 = 0;
        }

      fnm_flags = ((flags & GLOB_NOESCAPE) ? FNM_NOESCAPE : 0)
                  | FNM_PERIOD;

      if (fnmatch(pat, de->d_name, fnm_flags))
        {
          if (p2)
            {
              *p2 = saved_sep;
            }

          continue;
        }

      strlcpy(buf + pos, de->d_name, l + 1);

      if (p2)
        {
          *p2 = saved_sep;
        }

      r = do_glob(buf, pos + l, de->d_type,
                  p2 ? (saved_sep == '\\' ? p2 + 1 : p2) : "",
                  flags, errfunc, tail);
      if (r)
        {
          closedir(dir);
          return r;
        }
    }

  readerr = get_errno();
  if (p2)
    {
      *p2 = saved_sep;
    }

  closedir(dir);
  if (readerr && (errfunc(buf, readerr) || (flags & GLOB_ERR) != 0))
    {
      return GLOB_ABORTED;
    }

  set_errno(old_errno);
  return 0;
}

/****************************************************************************
 * Name: ignore_err
 ****************************************************************************/

static int ignore_err(FAR const char *path, int err)
{
  UNUSED(path);
  UNUSED(err);

  return 0;
}

/****************************************************************************
 * Name: freelist
 ****************************************************************************/

static void freelist(FAR struct match_s *head)
{
  FAR struct match_s *match;
  FAR struct match_s *next;

  for (match = head->next; match; match = next)
    {
      next = match->next;
      lib_free(match);
    }
}

/****************************************************************************
 * Name: sort
 ****************************************************************************/

static int sort(FAR const void *a, FAR const void *b)
{
  return strcmp(*(FAR const char**)a, *(FAR const char**)b);
}

/****************************************************************************
 * Name: glob_home
 *
 * Description:
 *   Copy the home directory of a user to home (PATH_MAX bytes).  An empty
 *   user name is the calling user: then HOME is used when it is set, else
 *   the password database.
 *
 * Returned Value:
 *   Zero on success, GLOB_NOMATCH when the home directory is not known,
 *   GLOB_NOSPACE when there is no memory.
 *
 ****************************************************************************/

static int glob_home(FAR const char *user, FAR char *home)
{
  FAR const char *dir = NULL;
  FAR struct passwd *entry = NULL;
  FAR char *pwbuf = NULL;
  struct passwd pwd;
  int ret = 0;

  if (user[0] == '\0')
    {
      dir = getenv("HOME");
    }

  if (dir == NULL)
    {
      pwbuf = lib_get_tempbuffer(NSS_BUFLEN_PASSWD);
      if (pwbuf == NULL)
        {
          return GLOB_NOSPACE;
        }

      if (user[0] == '\0')
        {
          ret = getpwuid_r(getuid(), &pwd, pwbuf, NSS_BUFLEN_PASSWD, &entry);
        }
      else
        {
          ret = getpwnam_r(user, &pwd, pwbuf, NSS_BUFLEN_PASSWD, &entry);
        }

      if (ret == 0 && entry != NULL)
        {
          dir = entry->pw_dir;
        }
    }

  if (dir == NULL)
    {
      ret = ret == ENOMEM ? GLOB_NOSPACE : GLOB_NOMATCH;
    }
  else if (strlcpy(home, dir, PATH_MAX) >= PATH_MAX - 1)
    {
      ret = GLOB_NOMATCH;
    }

  if (pwbuf != NULL)
    {
      lib_put_tempbuffer(pwbuf);
    }

  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: glob
 ****************************************************************************/

int glob(FAR const char *pat, int flags,
         CODE int (*errfunc)(FAR const char *path, int err),
         FAR glob_t *g)
{
  struct match_s head;
  FAR struct match_s *tail = &head;
  size_t cnt;
  size_t i;
  size_t offs;
  int error = 0;
  FAR char *buf;

  if (pat == NULL || g == NULL)
    {
      set_errno(EINVAL);
      return GLOB_ABORTED;
    }

  head.next = NULL;
  head.name[0] = '\0';

  if (!(flags & GLOB_APPEND))
    {
      g->gl_offs = (flags & GLOB_DOOFFS) ? g->gl_offs : 0;
      g->gl_pathc = 0;
      g->gl_pathv = NULL;
    }
  else if (g->gl_pathv == NULL)
    {
      g->gl_offs = (flags & GLOB_DOOFFS) ? g->gl_offs : 0;
      g->gl_pathc = 0;
    }

  offs = g->gl_offs;

  buf = lib_get_pathbuffer();
  if (buf == NULL)
    {
      return GLOB_NOSPACE;
    }

  if (!errfunc)
    {
      errfunc = ignore_err;
    }

  if (*pat)
    {
      FAR char *p = strdup(pat);
      size_t pos = 0;
      FAR char *s;

      if (!p)
        {
          lib_put_pathbuffer(buf);
          return GLOB_NOSPACE;
        }

      buf[0] = 0;
      s = p;

      /* "~" or "~user" at the start of the pattern: the home directory
       * goes to buf, and the rest of the pattern after the "/" is matched
       * in it.
       */

      if ((flags & (GLOB_TILDE | GLOB_TILDE_CHECK)) != 0 && s[0] == '~')
        {
          FAR char *slash = strchr(s, '/');

          if (slash != NULL)
            {
              *slash = '\0';
            }

          error = glob_home(s + 1, buf);
          if (error == 0)
            {
              pos = strlen(buf);
              if (slash != NULL)
                {
                  buf[pos++] = '/';
                  buf[pos] = '\0';
                  s = slash + 1;
                }
              else
                {
                  s += strlen(s);
                }
            }
          else
            {
              /* Without GLOB_TILDE_CHECK an unknown home directory is not
               * an error: the pattern is used as it is.
               */

              if (slash != NULL)
                {
                  *slash = '/';
                }

              buf[0] = '\0';
              if (error == GLOB_NOMATCH && (flags & GLOB_TILDE_CHECK) == 0)
                {
                  error = 0;
                }
            }
        }

      if (error == 0)
        {
          error = do_glob(buf, pos, 0, s, flags, errfunc, &tail);
        }

      lib_free(p);
    }

  lib_put_pathbuffer(buf);
  if (error != 0)
    {
      freelist(&head);
      return error;
    }

  for (cnt = 0, tail = head.next; tail; tail = tail->next, cnt++)
    {
    }

  if (!cnt)
    {
      if (flags & GLOB_NOCHECK)
        {
          tail = &head;
          if (append(&tail, pat, strlen(pat), 0))
            {
              return GLOB_NOSPACE;
            }

          cnt++;
        }
      else
        {
          return GLOB_NOMATCH;
        }
    }

  if ((flags & GLOB_APPEND) && g->gl_pathv != NULL)
    {
      FAR char **pathv = lib_realloc(g->gl_pathv,
                        (offs + g->gl_pathc + cnt + 1) * sizeof(FAR char *));

      if (!pathv)
        {
          freelist(&head);
          return GLOB_NOSPACE;
        }

      g->gl_pathv = pathv;
      offs += g->gl_pathc;
    }
  else
    {
      g->gl_pathv = lib_malloc((offs + cnt + 1) * sizeof(FAR char *));
      if (!g->gl_pathv)
        {
          freelist(&head);
          return GLOB_NOSPACE;
        }

      for (i = 0; i < offs; i++)
        {
          g->gl_pathv[i] = NULL;
        }
    }

  for (i = 0, tail = head.next; i < cnt; tail = tail->next, i++)
    {
      g->gl_pathv[offs + i] = tail->name;
    }

  g->gl_pathv[offs + i] = NULL;
  g->gl_pathc += cnt;

  if (!(flags & GLOB_NOSORT))
    {
      qsort(g->gl_pathv + offs, cnt, sizeof(FAR char *), sort);
    }

  return 0;
}

/****************************************************************************
 * Name: globfree
 ****************************************************************************/

void globfree(FAR glob_t *g)
{
  size_t i;

  if (g == NULL)
    {
      return;
    }

  if (g->gl_pathv != NULL)
    {
      for (i = 0; i < g->gl_pathc; i++)
        {
          if (g->gl_pathv[g->gl_offs + i] != NULL)
            {
              lib_free(g->gl_pathv[g->gl_offs + i] -
                       offsetof(struct match_s, name));
            }
        }

      lib_free(g->gl_pathv);
    }

  g->gl_pathc = 0;
  g->gl_pathv = NULL;
}
