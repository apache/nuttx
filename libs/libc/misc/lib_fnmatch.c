/****************************************************************************
 * libs/libc/misc/lib_fnmatch.c
 *
 * SPDX-License-Identifier: BSD-2-Clause
 * SPDX-FileCopyrightText: 1995, 2000 by Jef Poskanzer <jef@mail.acme.com>.
 * SPDX-FileContributor: with extensions by Ken Pettit
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdbool.h>
#include <ctype.h>
#include <fnmatch.h>
#include <string.h>

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: fnmatch_eq
 *
 * Description:
 *   Compare one character of the pattern with one of the string.  With
 *   FNM_CASEFOLD, upper and lower case are the same.
 *
 ****************************************************************************/

static inline int fnmatch_eq(char p, char c, int flags)
{
  if (p == c)
    {
      return 1;
    }

  return (flags & FNM_CASEFOLD) != 0 &&
         tolower((unsigned char)p) == tolower((unsigned char)c);
}

/****************************************************************************
 * Name: fnmatch_range
 *
 * Description:
 *   Return non-zero if c is in the range first-last.  With FNM_CASEFOLD,
 *   the other case of c also matches.
 *
 ****************************************************************************/

static inline int fnmatch_range(unsigned char first, unsigned char last,
                                unsigned char c, int flags)
{
  unsigned char lc;
  unsigned char uc;

  if (c >= first && c <= last)
    {
      return 1;
    }

  if ((flags & FNM_CASEFOLD) == 0)
    {
      return 0;
    }

  lc = tolower(c);
  uc = toupper(c);
  return (lc >= first && lc <= last) || (uc >= first && uc <= last);
}

static inline bool fnmatch_leading_period(FAR const char *strstart,
                                          FAR const char *string, int flags)
{
  if ((flags & FNM_PERIOD) == 0 || *string != '.')
    {
      return false;
    }

  if (string == strstart)
    {
      return true;
    }

  return (flags & FNM_PATHNAME) != 0 && *(string - 1) == '/';
}

/****************************************************************************
 * Name: fnmatch_one
 *
 * Description:
 *   Does all of the work for one '|' delimited pattern
 *
 * Returned Value:
 *   Returns 0 (match) or 1 (no-match).
 *
 ****************************************************************************/

static int fnmatch_one(FAR const char *pattern, int patlen,
                       FAR const char *strstart, FAR const char *string,
                       int flags)
{
  FAR const char *bstart;
  FAR const char *p;
  char first;
  char last;
  bool neg;
  int pl;
  int i;

  for (p = pattern; p - pattern < patlen; p++, string++)
    {
      if (*p == '?' && *string != '\0')
        {
          if (((flags & FNM_PATHNAME) != 0 && *string == '/') ||
              fnmatch_leading_period(strstart, string, flags))
            {
              return FNM_NOMATCH;
            }

          continue;
        }

      /* Match single character from a set:  "[a-zA-Z]" for instance */

      if (*p == '[' && *string != '\0')
        {
          FAR const char *q = p + 1;

          /* 'i' tells if a character or a range of the set matches */

          i = 0;
          neg = (q - pattern < patlen && (*q == '!' || *q == '^'));
          if (neg)
            {
              q++;
            }

          bstart = q;
          while (q - pattern < patlen && (*q != ']' || q == bstart) &&
                 *q != '\0')
            {
              if (*q == '\\' && (flags & FNM_NOESCAPE) == 0)
                {
                  q++;
                  if (q - pattern >= patlen || *q == '\0')
                    {
                      break;
                    }
                }

              first = *q++;
              if (q - pattern < patlen && *q == '-' &&
                  (q + 1 - pattern) < patlen &&
                  q[1] != ']' && q[1] != '\0')
                {
                  q++;
                  if (*q == '\\' && (flags & FNM_NOESCAPE) == 0)
                    {
                      q++;
                      if (q - pattern >= patlen || *q == '\0')
                        {
                          break;
                        }
                    }

                  last = *q++;
                  if (fnmatch_range(first, last, *string, flags))
                    {
                      i = 1;
                    }
                }
              else if (fnmatch_eq(first, *string, flags))
                {
                  i = 1;
                }
            }

          if (q - pattern < patlen && *q == ']')
            {
              if (i == neg ||
                  ((flags & FNM_PATHNAME) != 0 && *string == '/') ||
                  fnmatch_leading_period(strstart, string, flags))
                {
                  return FNM_NOMATCH;
                }

              p = q;
              continue;
            }
        }

      if (*p == '*')
        {
          while (p - pattern < patlen && *p == '*')
            {
              p++;
            }

          if (fnmatch_leading_period(strstart, string, flags))
            {
              return FNM_NOMATCH;
            }

          if ((flags & FNM_PATHNAME) != 0)
            {
              /* With FNM_PATHNAME, wildcard stops at slash. */

              i = strcspn(string, "/");
            }
          else
            {
              i = strlen(string);
            }

          pl = patlen - (p - pattern);
          for (; i >= 0; i--)
            {
              if (fnmatch_one(p, pl, strstart, &string[i], flags) == 0)
                {
                  return 0;
                }
            }

          return FNM_NOMATCH;
        }

      if (*p == '\\' && (flags & FNM_NOESCAPE) == 0)
        {
          p++;
          if (p - pattern >= patlen)
            {
              return FNM_NOMATCH;
            }
        }

      if (*string == '\0' || !fnmatch_eq(*p, *string, flags))
        {
          return FNM_NOMATCH;
        }
    }

  /* With FNM_LEADING_DIR, the pattern can match the string up to a '/' */

  if (*string == '\0' ||
      ((flags & FNM_LEADING_DIR) != 0 && *string == '/'))
    {
      return 0;
    }

  return FNM_NOMATCH;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: fnmatch
 *
 * Description:
 *   Simple shell-style filename pattern matcher originally written by
 *   Jef Poskanzer and extended by Ken Pettit.  This pattern matcher handles
 *   '?', '*', sets like [a-zA-Z] and [!a-z], backslash escaping, and
 *   multiple patterns separated by '|'.
 *
 *   Of the flags, it handles FNM_PATHNAME, FNM_PERIOD, FNM_NOESCAPE,
 *   FNM_CASEFOLD, and FNM_LEADING_DIR.
 *
 * Returned Value:
 *   Returns 0 (match) or FNM_NOMATCH (no-match).
 *
 ****************************************************************************/

int fnmatch(FAR const char *pattern, const char *string, int flags)
{
  FAR const char *p;

  for (; ; )
    {
      bool in_bracket = false;
      FAR const char *bstart = NULL;

      for (p = pattern; *p != '\0'; p++)
        {
          if (*p == '\\' && (flags & FNM_NOESCAPE) == 0 && p[1] != '\0')
            {
              p++;
              continue;
            }

          if (!in_bracket)
            {
              if (*p == '[')
                {
                  in_bracket = true;
                  bstart = p + 1;
                  if (*bstart == '!' || *bstart == '^')
                    {
                      bstart++;
                    }
                }
              else if (*p == '|')
                {
                  break;
                }
            }
          else if (*p == ']' && p != bstart)
            {
              in_bracket = false;
            }
        }

      if (*p == '\0')
        {
          return fnmatch_one(pattern, p - pattern, string, string,
                             flags);
        }

      if (fnmatch_one(pattern, p - pattern, string, string, flags) == 0)
        {
          return 0;
        }

      pattern = p + 1;
    }
}
