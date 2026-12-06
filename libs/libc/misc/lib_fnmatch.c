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

#include <ctype.h>
#include <fnmatch.h>
#include <stdbool.h>
#include <stddef.h>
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

  lc = (unsigned char)tolower(c);
  uc = (unsigned char)toupper(c);
  return (lc >= first && lc <= last) || (uc >= first && uc <= last);
}

/****************************************************************************
 * Name: fnmatch_is_leading_period
 *
 * Description:
 *   Return true if string points to a leading '.' that FNM_PERIOD protects
 *   from wildcard and bracket matching.
 *
 ****************************************************************************/

static inline bool fnmatch_is_leading_period(FAR const char *string,
                                             FAR const char *strstart,
                                             int flags)
{
  if ((flags & FNM_PERIOD) == 0 || *string != '.')
    {
      return false;
    }

  return string == strstart ||
         ((flags & FNM_PATHNAME) != 0 && *(string - 1) == '/');
}

/****************************************************************************
 * Name: fnmatch_bracket
 *
 * Description:
 *   Match a bracket expression starting right after '[' up to patend.
 *
 * Returned Value:
 *   Returns 1 on match, 0 on mismatch, or -1 if '[' is unterminated.
 *
 ****************************************************************************/

static int fnmatch_bracket(FAR const char *p, FAR const char *patend,
                           char c, int flags, FAR const char **next)
{
  bool allow_rbracket = true;
  bool negate = false;
  bool matched = false;

  if (p < patend && (*p == '!' || *p == '^'))
    {
      negate = true;
      p++;
    }

  while (p < patend && (allow_rbracket || *p != ']'))
    {
      unsigned char first;

      allow_rbracket = false;
      if (*p == '\\' && (flags & FNM_NOESCAPE) == 0)
        {
          if (p + 1 >= patend)
            {
              return -1;
            }

          first = (unsigned char)p[1];
          p += 2;
        }
      else
        {
          first = (unsigned char)*p++;
        }

      if (p < patend && *p == '-' && p + 1 < patend && p[1] != ']')
        {
          unsigned char last;

          p++;
          if (*p == '\\' && (flags & FNM_NOESCAPE) == 0)
            {
              if (p + 1 >= patend)
                {
                  return -1;
                }

              last = (unsigned char)p[1];
              p += 2;
            }
          else
            {
              last = (unsigned char)*p++;
            }

          if (fnmatch_range(first, last, (unsigned char)c, flags))
            {
              matched = true;
            }
        }
      else if (fnmatch_eq((char)first, c, flags))
        {
          matched = true;
        }
    }

  if (p >= patend || *p != ']')
    {
      return -1;
    }

  *next = p;
  return (negate ? !matched : matched) ? 1 : 0;
}

/****************************************************************************
 * Name: fnmatch_next_alt
 *
 * Description:
 *   Find the next top-level '|' pattern separator, ignoring escaped '|'
 *   characters and '|' inside bracket expressions.
 *
 ****************************************************************************/

static FAR const char *fnmatch_next_alt(FAR const char *pattern, int flags)
{
  bool in_bracket = false;
  FAR const char *p;

  for (p = pattern; *p != '\0'; p++)
    {
      if (*p == '\\' && (flags & FNM_NOESCAPE) == 0 && p[1] != '\0')
        {
          p++;
          continue;
        }

      if (in_bracket)
        {
          if (*p == ']')
            {
              in_bracket = false;
            }
        }
      else if (*p == '[')
        {
          in_bracket = true;
          if (p[1] == '!' || p[1] == '^')
            {
              p++;
            }

          if (p[1] == ']')
            {
              p++;
            }
        }
      else if (*p == '|')
        {
          return p;
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: fnmatch_one
 *
 * Description:
 *   Does all of the work for one '|' delimited pattern.
 *
 * Returned Value:
 *   Returns 0 (match) or FNM_NOMATCH (1).
 *
 ****************************************************************************/

static int fnmatch_one(FAR const char *pattern, size_t patlen,
                       FAR const char *string, FAR const char *strstart,
                       int flags)
{
  FAR const char *patend = pattern + patlen;
  FAR const char *p;

  for (p = pattern; p < patend; p++, string++)
    {
      if (*p == '?')
        {
          if (*string == '\0' ||
              ((flags & FNM_PATHNAME) != 0 && *string == '/') ||
              fnmatch_is_leading_period(string, strstart, flags))
            {
              return FNM_NOMATCH;
            }

          continue;
        }

      /* Match single character from a set: "[a-zA-Z]" or "[!a-z]" */

      if (*p == '[')
        {
          FAR const char *next = p;
          int res;

          if (*string == '\0')
            {
              return FNM_NOMATCH;
            }

          res = fnmatch_bracket(p + 1, patend, *string, flags, &next);
          if (res >= 0)
            {
              if (res == 0 ||
                  ((flags & FNM_PATHNAME) != 0 && *string == '/') ||
                  fnmatch_is_leading_period(string, strstart, flags))
                {
                  return FNM_NOMATCH;
                }

              p = next;
              continue;
            }
        }

      if (*p == '*')
        {
          size_t remain;
          size_t i;

          while (p < patend && *p == '*')
            {
              p++;
            }

          if (fnmatch_is_leading_period(string, strstart, flags))
            {
              return FNM_NOMATCH;
            }

          if ((flags & FNM_PATHNAME) != 0)
            {
              i = strcspn(string, "/");
            }
          else
            {
              i = strlen(string);
            }

          remain = (size_t)(patend - p);
          for (; ; i--)
            {
              if (fnmatch_one(p, remain, &string[i], strstart, flags) == 0)
                {
                  return 0;
                }

              if (i == 0)
                {
                  break;
                }
            }

          return FNM_NOMATCH;
        }

      if (*p == '\\' && (flags & FNM_NOESCAPE) == 0)
        {
          p++;
          if (p >= patend)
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
 *   '?', '*', '**', sets like [a-zA-Z] and [!a-z], backslash escaping,
 *   and multiple patterns separated by '|'.
 *
 *   Handles FNM_PATHNAME, FNM_PERIOD, FNM_NOESCAPE, FNM_CASEFOLD, and
 *   FNM_LEADING_DIR.
 *
 * Returned Value:
 *   Returns 0 (match) or FNM_NOMATCH (1).
 *
 ****************************************************************************/

int fnmatch(FAR const char *pattern, const char *string, int flags)
{
  FAR const char *or;

  for (; ; )
    {
      or = fnmatch_next_alt(pattern, flags);
      if (or == NULL)
        {
          return fnmatch_one(pattern, strlen(pattern), string, string,
                             flags);
        }

      if (fnmatch_one(pattern, (size_t)(or - pattern), string, string,
                      flags) == 0)
        {
          return 0;
        }

      pattern = or + 1;
    }
}
