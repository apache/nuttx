/****************************************************************************
 * libs/libc/misc/lib_mntent.c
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

#include <limits.h>
#include <mntent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Size of the line buffer that getmntent() uses */

#define MNTENT_BUFSIZE (PATH_MAX + 64)

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct mntent g_mntent;
static char g_mntbuf[MNTENT_BUFSIZE];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mntent_unescape
 *
 * Description:
 *   Decode octal escape sequences (\040, \011, \012, \134, etc.) in place,
 *   as used by fstab and mtab files.
 *
 ****************************************************************************/

static void mntent_unescape(FAR char *s)
{
  FAR char *dst = s;
  FAR const char *src = s;

  while (*src != '\0')
    {
      if (src[0] == '\\' &&
          src[1] >= '0' && src[1] <= '3' &&
          src[2] >= '0' && src[2] <= '7' &&
          src[3] >= '0' && src[3] <= '7')
        {
          *dst++ = (char)(((src[1] - '0') << 6) |
                          ((src[2] - '0') << 3) |
                          (src[3] - '0'));
          src += 4;
        }
      else
        {
          *dst++ = *src++;
        }
    }

  *dst = '\0';
}

/****************************************************************************
 * Name: mntent_write_escaped
 *
 * Description:
 *   Write a field to an fstab/mtab stream, octal-escaping spaces, tabs,
 *   newlines, backslashes, and '#' characters so getmntent_r() can parse
 *   the entry back losslessly.
 *
 ****************************************************************************/

static int mntent_write_escaped(FAR FILE *stream, FAR const char *s)
{
  while (*s != '\0')
    {
      FAR const char *esc = NULL;

      switch (*s)
        {
          case ' ':
            esc = "\\040";
            break;

          case '\t':
            esc = "\\011";
            break;

          case '\n':
            esc = "\\012";
            break;

          case '\r':
            esc = "\\015";
            break;

          case '\\':
            esc = "\\134";
            break;

          case '#':
            esc = "\\043";
            break;

          default:
            break;
        }

      if (esc != NULL)
        {
          if (fputs(esc, stream) == EOF)
            {
              return -1;
            }
        }
      else if (fputc((unsigned char)*s, stream) == EOF)
        {
          return -1;
        }

      s++;
    }

  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: setmntent
 *
 * Description:
 *   Open a file system description file, such as MOUNTED.
 *
 ****************************************************************************/

FAR FILE *setmntent(FAR const char *filename, FAR const char *type)
{
  return fopen(filename, type);
}

/****************************************************************************
 * Name: getmntent_r
 *
 * Description:
 *   Read the next entry of a file system description file into mntbuf,
 *   with its strings in buf.  Two line formats are accepted: the one of
 *   MOUNTED ("<mount point> type <type>") and the one of fstab and mtab
 *   ("<fsname> <dir> <type> [<options> [<freq> [<passno>]]]").  Blank
 *   lines, comments and lines longer than buflen are skipped.
 *
 * Returned Value:
 *   mntbuf, or NULL at the end of the file.
 *
 ****************************************************************************/

FAR struct mntent *getmntent_r(FAR FILE *stream, FAR struct mntent *mntbuf,
                               FAR char *buf, int buflen)
{
  FAR char *field[6];
  FAR char *save;
  FAR char *p;
  size_t len;
  int n;
  int c;

  if (stream == NULL || mntbuf == NULL || buf == NULL || buflen <= 0)
    {
      return NULL;
    }

  while (fgets(buf, buflen, stream) != NULL)
    {
      len = strlen(buf);
      if (len > 0 && buf[len - 1] != '\n' && !feof(stream))
        {
          /* The line does not fit: skip the rest of it */

          while ((c = fgetc(stream)) != EOF && c != '\n')
            {
            }

          continue;
        }

      n = 0;
      for (p = strtok_r(buf, " \t\r\n", &save); p != NULL && n < 6;
           p = strtok_r(NULL, " \t\r\n", &save))
        {
          if (p[0] == '#')
            {
              break;
            }

          field[n++] = p;
        }

      if (n < 3)
        {
          continue;
        }

      if (n == 3 && strcmp(field[1], "type") == 0)
        {
          /* MOUNTED: "<mount point> type <type>".  The file system name is
           * not known; use the type, as for a virtual file system.
           */

          mntent_unescape(field[0]);
          mntent_unescape(field[2]);
          mntbuf->mnt_fsname = field[2];
          mntbuf->mnt_dir    = field[0];
          mntbuf->mnt_type   = field[2];
          mntbuf->mnt_opts   = (FAR char *)MNTOPT_RW;
          mntbuf->mnt_freq   = 0;
          mntbuf->mnt_passno = 0;
        }
      else
        {
          mntent_unescape(field[0]);
          mntent_unescape(field[1]);
          mntent_unescape(field[2]);
          if (n > 3)
            {
              mntent_unescape(field[3]);
            }

          mntbuf->mnt_fsname = field[0];
          mntbuf->mnt_dir    = field[1];
          mntbuf->mnt_type   = field[2];
          mntbuf->mnt_opts   = n > 3 ? field[3] :
                               (FAR char *)MNTOPT_DEFAULTS;
          mntbuf->mnt_freq   = n > 4 ? atoi(field[4]) : 0;
          mntbuf->mnt_passno = n > 5 ? atoi(field[5]) : 0;
        }

      return mntbuf;
    }

  return NULL;
}

/****************************************************************************
 * Name: getmntent
 *
 * Description:
 *   As getmntent_r(), with a static entry and buffer.
 *
 ****************************************************************************/

FAR struct mntent *getmntent(FAR FILE *stream)
{
  return getmntent_r(stream, &g_mntent, g_mntbuf, sizeof(g_mntbuf));
}

/****************************************************************************
 * Name: addmntent
 *
 * Description:
 *   Append an entry in the fstab and mtab format to the file.
 *
 * Returned Value:
 *   0 on success, 1 on failure.
 *
 ****************************************************************************/

int addmntent(FAR FILE *stream, FAR const struct mntent *mnt)
{
  FAR const char *opts;

  if (stream == NULL || mnt == NULL || mnt->mnt_fsname == NULL ||
      mnt->mnt_dir == NULL || mnt->mnt_type == NULL)
    {
      return 1;
    }

  if (fseek(stream, 0, SEEK_END) < 0)
    {
      return 1;
    }

  opts = (mnt->mnt_opts != NULL && mnt->mnt_opts[0] != '\0') ?
         mnt->mnt_opts : MNTOPT_DEFAULTS;

  if (mntent_write_escaped(stream, mnt->mnt_fsname) < 0 ||
      fputc(' ', stream) == EOF ||
      mntent_write_escaped(stream, mnt->mnt_dir) < 0 ||
      fputc(' ', stream) == EOF ||
      mntent_write_escaped(stream, mnt->mnt_type) < 0 ||
      fputc(' ', stream) == EOF ||
      mntent_write_escaped(stream, opts) < 0 ||
      fprintf(stream, " %d %d\n", mnt->mnt_freq, mnt->mnt_passno) < 0)
    {
      return 1;
    }

  return 0;
}

/****************************************************************************
 * Name: endmntent
 *
 * Description:
 *   Close a file opened with setmntent().
 *
 * Returned Value:
 *   Always 1.
 *
 ****************************************************************************/

int endmntent(FAR FILE *stream)
{
  if (stream != NULL)
    {
      fclose(stream);
    }

  return 1;
}

/****************************************************************************
 * Name: hasmntopt
 *
 * Description:
 *   Find the option opt in the comma-separated options of an entry.
 *
 * Returned Value:
 *   A pointer to the option in mnt->mnt_opts, or NULL.
 *
 ****************************************************************************/

FAR char *hasmntopt(FAR const struct mntent *mnt, FAR const char *opt)
{
  size_t len;
  FAR char *p;

  if (mnt == NULL || opt == NULL || opt[0] == '\0' || mnt->mnt_opts == NULL)
    {
      return NULL;
    }

  len = strlen(opt);
  p   = mnt->mnt_opts;

  while (p != NULL && *p != '\0')
    {
      if (strncmp(p, opt, len) == 0 &&
          (p[len] == '\0' || p[len] == ',' || p[len] == '='))
        {
          return p;
        }

      p = strchr(p, ',');
      if (p != NULL)
        {
          p++;
        }
    }

  return NULL;
}
