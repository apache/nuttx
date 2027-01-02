/****************************************************************************
 * libs/libc/stream/lib_libvscanf.c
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

#include <nuttx/streams.h>

#if defined(CONFIG_LIBC_PRINT_EXTENSION) && defined(CONFIG_LIBC_FLOATINGPOINT)
#  include <fixedmath.h>
#endif

#include <errno.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <ctype.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_LIBC_SCANSET
#  define SCANSET_MODS "["
#else
#  define SCANSET_MODS
#endif

#ifdef CONFIG_LIBC_FLOATINGPOINT
#  define FLOATINGPOINT_MODS "aAfFeEgG"
#else
#  define FLOATINGPOINT_MODS
#endif

#define MAXLN   128

#define HH_MOD -2
#define H_MOD  -1
#define NO_MOD  0
#define L_MOD   1
#define LL_MOD  2

/* %pq in a binary format (lib_bscanf()): a b16_t member, read as a real.
 * It is above L_MOD, so the text is converted as a double if there is one.
 */

#if defined(CONFIG_LIBC_PRINT_EXTENSION) && defined(CONFIG_LIBC_FLOATINGPOINT)
#  define B16_MOD 3
#endif

/* Support special access to CODE-space strings for Harvard architectures */

#ifdef CONFIG_ARCH_ROMGETC
#  define fmt_char(fmt)   up_romgetc(fmt)
#else
#  define fmt_char(fmt)   (*(fmt))
#endif

#define buf_arg(buf, type) \
  ((buf) = (FAR char *)(buf) + sizeof(*(type)0), \
  (type)((FAR char *)(buf) - sizeof(*(type)0)))

#define next_arg(varg, vabuf, type) \
  (varg) ? va_arg((vabuf).ap, type) : buf_arg((vabuf).buf, type)

#define buf_arg_width(buf, type, width) \
  ((buf) = (FAR char *)(buf) + (width), (type)((FAR char *)(buf) - (width)))

#define next_arg_width(varg, vabuf, type, width) \
  (varg) ? va_arg((vabuf).ap, type) : buf_arg_width((vabuf).buf, type, width)

/****************************************************************************
 * Private Types
 ****************************************************************************/

union vabuf_u
{
  FAR const void *buf;
  va_list ap;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vscanf_tob16
 *
 * Description:
 *   Store the b16_t nearest to value (ties away from zero), saturated at
 *   the b16_t limits.  The member may be in a packed structure.  With
 *   CONFIG_HAVE_DOUBLE the value and the rounding are in double, so the
 *   result is the nearest b16_t over the whole range.  Without it they are
 *   in float, whose 24-bit mantissa makes the result exact only below 256.
 *
 ****************************************************************************/

#ifdef B16_MOD
#  ifdef CONFIG_HAVE_DOUBLE
static void vscanf_tob16(FAR b16_t *pb16, double value)
#  else
static void vscanf_tob16(FAR b16_t *pb16, float value)
#  endif
{
  b16_t b16;

  value *= 65536;
  if (value < 0)
    {
      value -= 0.5;
    }
  else
    {
      value += 0.5;
    }

  if (value >= 2147483648.0)
    {
      b16 = b16MAX;
    }
  else if (value <= -2147483648.0)
    {
      b16 = (b16_t)b16MIN;
    }
  else
    {
      b16 = (b16_t)value;
    }

  memcpy(pb16, &b16, sizeof(b16));
}
#endif

/****************************************************************************
 * Name:  findscanset
 *
 * Description:
 *    Fill in the given table from the scanset at the given format.
 *    Return a pointer to the character the closing ']'.
 *    The table has a 1 wherever characters should be considered part of the
 *    scanset.
 *
 *    Function findscanset based on source function __sccl of FreeBSD
 *   (https://github.com/lattera/freebsd/blob/master/sys/kern/subr_scanf.c)
 *
 ****************************************************************************/

#ifdef CONFIG_LIBC_SCANSET
static FAR const char *findscanset(FAR const char *fmt,
                                   FAR unsigned char set[32])
{
  int c;
  int n;
  int v;
  int i;

  fmt++;                        /* Skip '[' */

  /* First `clear' the whole table */

  c = fmt_char(fmt++);                   /* First char hat => negated scanset */
  if (c == '^')
    {
      v = 1;                    /* Default => accept */
      c = fmt_char(fmt++);      /* Get new first char */
    }
  else
    {
      v = 0;                    /* Default => reject */
    }

  memset(set, 0, 32);
  if (c == 0)
    {
      goto doexit;
    }

  /* Now set the entries corresponding to the actual scanset to the opposite
   * of the above. The first character may be ']' (or '-') without being
   * special; the last character may be '-'.
   */

  for (; ; )
    {
      set[c / 8] |= (1 << (c % 8));     /* Take character c */

doswitch:
      n = fmt_char(fmt++);       /* Examine the next */
      switch (n)
        {
          case 0:                /* Format ended too soon */
          case ']':              /* End of scanset */
            goto doexit;

          case '-':
            /* A scanset of the form [01+-] is defined as "the digit 0, the
             * digit 1, the character +, the character -", but the effect of
             * a scanset such as [a-zA-Z0-9] is implementation defined.  The
             * V7 Unix scanf treats "a-z" as "the letters a through z", but
             * treats "a-a" as "the letter a, the character -, and the letter
             * a". For compatibility, the `-' is not considered to define a
             * range if the character following it is either a close bracket
             * (required by ANSI) or is not numerically greater than the
             * character* we just stored in the table (c).
             */

            n = fmt_char(fmt);
            if (n == ']' || n < c)
              {
                c = '-';
                break;            /* Resume the for (; ; ) */
              }

            fmt++;
            do
              {
                /* Fill in the range */

                c++;
                set[c / 8] |= (1 << (c % 8));     /* Take character c */
              }
            while (c < n);

            /* Alas, the V7 Unix scanf also treats formats such as [a-c-e] as
             * "the letters a through e".  This too is permitted by the
             * standard.
             */

            goto doswitch;

          default:                /* Just another character */
            c = n;
            break;
        }
    }

doexit:

  /* Default => accept */

  if (v)
    {
      for (i = 0; i < 32; i++)  /* Invert all */
        {
          set[i] ^= 0xff;
        }
    }

  return (fmt - 1);
}
#endif

/****************************************************************************
 * Name: vscanf_internal
 *
 * Description:
 *  Stream-oriented implementation that underlies scanf family:  scanf,
 *  fscanf, vfscanf, sscanf, vsscanf and bscanf.
 *
 ****************************************************************************/

static int vscanf_internal(FAR struct lib_instream_s *stream, FAR int *lastc,
                           FAR const IPTR char *fmt, bool varg,
                           union vabuf_u vabuf)
{
  int c;
  FAR char *tv;
  FAR const char *tc;
  int modifier;
  bool noassign;
  bool conv;
  int assigncount;
  int count;
  int ngetstart;
  int width;
  int fwidth;
  int base = 10;
  char tmp[MAXLN];

  FAR unsigned long long *plonglong = NULL;
  FAR unsigned long *plong = NULL;
  FAR unsigned int *pint = NULL;
  FAR unsigned short *pshort = NULL;
  FAR unsigned char *pchar = NULL;

#ifdef CONFIG_LIBC_SCANSET
  unsigned char set[32];        /* Bit field (256 / 8) */
#endif

  /* Parse the format, extracting values from the input buffer as needed */

  assigncount = 0;
  count       = 0;
  width       = 0;
  conv        = false;
  noassign    = false;
  modifier    = NO_MOD;
  ngetstart   = stream->nget;      /* for %n calculations */

  /* Make sure lastc is not NULL. */

  if (lastc == NULL)
    {
      lastc = &c;
    }

  /* Loop until all characters in the fmt string have been processed.  We may
   * have to continue loop after reaching the end the input data in order to
   * handle trailing %n format specifiers.
   */

  /* Get first character, we keep always the next character in c */

  c = lib_stream_getc(stream);

  while (fmt_char(fmt))
    {
      /* Skip over white spaces */

      if (isspace(fmt_char(fmt)))
        {
          while (isspace(c))
            {
              c = lib_stream_getc(stream);
            }
        }

      while (isspace(fmt_char(fmt)))
        {
          fmt++;
        }

      /* Check for a conversion specifier */

      if (fmt_char(fmt) == '%')
        {
          /* Check for qualifiers on the conversion specifier */

          fmt++;
          for (; fmt_char(fmt); fmt++)
            {
              if (strchr("diboupxXcsn"
                         FLOATINGPOINT_MODS
                         SCANSET_MODS
                         "%", fmt_char(fmt)))
                {
                  if (fmt_char(fmt) != '%')
                    {
                      conv = true;
                    }
                  break;
                }

              if (fmt_char(fmt) == '*')
                {
                  noassign = true;
                }
              else if (fmt_char(fmt) == 'L')
                {
                  /* A long double; a GNU extension makes it a long long for
                   * an integer conversion.
                   */

                  modifier = LL_MOD;
                }
              else if (fmt_char(fmt) == 'l')
                {
                  modifier = L_MOD;

                  if (*(fmt + 1) == 'l')
                    {
                      modifier = LL_MOD;
                      fmt++;
                    }
                }
              else if (fmt_char(fmt) == 'z' || fmt_char(fmt) == 't')
                {
                  /* Note: On NuttX, ptrdiff_t == intptr_t == ssize_t. */

                  if (sizeof(size_t) == sizeof(unsigned short))
                    {
                      modifier = H_MOD;
                    }
                  else if (sizeof(size_t) == sizeof(unsigned long))
                    {
                      modifier = L_MOD;
                    }
#if ULLONG_MAX != ULONG_MAX
                  else if (sizeof(size_t) == sizeof(unsigned long long))
                    {
                      modifier = LL_MOD;
                    }
#endif
                  else
                    {
                      /* The only known case that the default will be hit
                       * is the eZ80 which has sizeof(size_t) = 3 which is
                       * the same as the sizeof(int).
                       * Treat as integer with no size qualifier.
                       */

                      continue;
                    }
                }
              else if (fmt_char(fmt) == 'j')
                {
                  /* Same as long long if available. Otherwise, long. */

                  modifier = LL_MOD;
                }
              else if (fmt_char(fmt) == 'h' || fmt_char(fmt) == 'H')
                {
                  modifier = H_MOD;

                  if (*(fmt + 1) == 'h' || *(fmt + 1) == 'H')
                    {
                      modifier = HH_MOD;
                      fmt++;
                    }
                }
              else if (fmt_char(fmt) >= '1' && fmt_char(fmt) <= '9')
                {
                  for (tc = fmt; isdigit(fmt_char(fmt)); fmt++)
                    {
                    }

                  strlcpy(tmp, tc, fmt - tc + 1);
                  width = atoi(tmp);
                  fmt--;
                }
            }

#ifdef B16_MOD
          /* %pq in a binary format: a b16_t member, see the conversion of
           * a real below.  sscanf() keeps the standard %p.
           */

          if (!varg && fmt_char(fmt) == 'p' && *(fmt + 1) == 'q')
            {
              modifier = B16_MOD;
              fmt++;
            }
#endif

          /* Process %s: String conversion */

          if (fmt_char(fmt) == 's')
            {
              /* Get a pointer to the char * value.  We need to do this even
               * of we have reached the end of the input data in order to
               * update the 'ap' variable.
               */

              tv = NULL;        /* To avoid warnings about begin uninitialized */
              if (!noassign)
                {
                  tv = next_arg_width(varg, vabuf, FAR char *, width);
                }

              /* Skip over white space */

              while (isspace(c))
                {
                  c = lib_stream_getc(stream);
                }

              /* But we only perform the data conversion is we still have
               * bytes remaining in the input data stream.
               */

              if (c > 0)
                {
                  /* Use the actual field's width if 1) no fieldwidth
                   * specified or 2) the actual field's width is smaller
                   * than fieldwidth specified.
                   */

                  fwidth = 0;
                  while ((!width || (fwidth < width)) && (c > 0) &&
                         !isspace(c))
                    {
                      if (!noassign)
                        {
                          tv[fwidth] = c;
                        }

                      fwidth++;
                      c = lib_stream_getc(stream);
                    }

                  if (!noassign)
                    {
                      tv[fwidth] = '\0';
                      assigncount++;
                    }

                  count++;
                }
              else
                {
                  /* Input failure: there is no input left to convert */

                  break;
                }
            }

#ifdef CONFIG_LIBC_SCANSET
          /* Process %[: Scanset conversion */

          if (fmt_char(fmt) == '[')
            {
              fmt = findscanset(fmt, set);      /* find scanset */

              /* Get a pointer to the char * value.  We need to do this even
               * if we have reached the end of the input data in order to
               * update the 'ap' variable.
               */

              tv = NULL;        /* To avoid warnings about begin uninitialized */
              if (!noassign)
                {
                  tv = next_arg_width(varg, vabuf, FAR char *, width);
                }

              /* But we only perform the data conversion is we still have
               * bytes remaining in the input data stream.
               */

              if (c > 0)
                {
                  /* Use the actual field's width if 1) no fieldwidth
                   * specified or 2) the actual field's width is smaller
                   * than the fieldwidth specified.
                   */

                  fwidth = 0;
                  while ((!width || (fwidth < width)) && (c > 0)
                         && ((set[c / 8] & (1 << (c % 8))) != 0))
                    {
                      if (!noassign)
                        {
                          tv[fwidth] = c;
                        }

                      fwidth++;
                      c = lib_stream_getc(stream);
                    }

                  if (!fwidth)
                    {
                      *lastc = c;
                      return assigncount;
                    }

                  if (!noassign)
                    {
                      tv[fwidth] = '\0';
                      assigncount++;
                    }

                  count++;
                }
              else
                {
                  /* Input failure: there is no input left to convert */

                  break;
                }
            }
#endif

          /* Process %c: Character conversion */

          else if (fmt_char(fmt) == 'c')
            {
              /* Get a pointer to the char * value.  We need to do this even
               * if we have reached the end of the input data in order to
               * update the 'ap' variable.
               */

              tv = NULL;        /* To avoid warnings about being uninitialized */
              if (!noassign)
                {
                  tv = next_arg_width(varg, vabuf, FAR char *, width);
                }

              /* But we only perform the data conversion is we still have
               * bytes remaining in the input data stream.
               */

              if (c > 0)
                {
                  /* Was a field width specified? */

                  if (!width)
                    {
                      /* No, then width is this one single character */

                      width = 1;
                    }

                  /* Copy the character(s) (if we are making an assignment) */

                  fwidth = 0;
                  while ((fwidth < width) && c > 0)
                    {
                      if (!noassign)
                        {
                          tv[fwidth] = c;
                        }

                      fwidth++;
                      c = lib_stream_getc(stream);
                    }

                  if (fwidth != width)
                    {
                      *lastc = c;
                      return assigncount;
                    }

                  if (!noassign)
                    {
                      assigncount++;
                    }

                  count++;
                }
              else
                {
                  /* Input failure: there is no input left to convert */

                  break;
                }
            }

          /* Process %d, %o, %b, %p, %x, %u: Various integer conversions */

          else if (strchr("dobpxXui", fmt_char(fmt)))
            {
              bool sign;

              /* A pointer is converted as an unsigned integer of its own
               * size.  Select the length before the argument is fetched.
               */

              if (fmt_char(fmt) == 'p')
                {
                  if (sizeof(void *) == sizeof(unsigned short))
                    {
                      modifier = H_MOD;
                    }
                  else if (sizeof(void *) == sizeof(unsigned long))
                    {
                      modifier = L_MOD;
                    }
#if defined(CONFIG_HAVE_LONG_LONG) && ULLONG_MAX != ULONG_MAX
                  else if (sizeof(void *) == sizeof(unsigned long long))
                    {
                      modifier = LL_MOD;
                    }
#endif
                  else
                    {
                      modifier = NO_MOD;
                    }
                }

              /* Get a pointer to the integer value.  We need to do this even
               * if we have reached the end of the input data in order to
               * update the 'ap' variable.
               */

              if (!noassign)
                {
                  /* We have to check whether we need to return a long or an
                   * int.
                   */

                  switch (modifier)
                    {
                      case HH_MOD:
                        pchar = next_arg(varg, vabuf, FAR unsigned char *);
                        break;

                      case H_MOD:
                        pshort = next_arg(varg, vabuf, FAR unsigned short *);
                        break;

                      case NO_MOD:
                        pint = next_arg(varg, vabuf, FAR unsigned int *);
                        break;

                      default:
                      case L_MOD:
                        plong = next_arg(varg, vabuf, FAR unsigned long *);
                        break;

                      case LL_MOD:
                        plonglong = next_arg(varg, vabuf,
                                             FAR unsigned long long *);
                        break;
                    }
                }

              /* Skip over any white space before the integer string */

              while (isspace(c))
                {
                  c = lib_stream_getc(stream);
                }

              /* But we only perform the data conversion if we still have
               * bytes remaining in the input data stream.
               */

              if (c > 0)
                {
                  FAR char *endptr;
                  int prefix;
                  bool stopconv;
                  int errsave;
                  unsigned long tmplong = 0;
                  unsigned long long tmplonglong = 0;

                  /* Copy the real string into a temporary working buffer. */

                  if (!width || width > sizeof(tmp) - 1)
                    {
                      width = sizeof(tmp) - 1;
                    }

                  /* The base of the integer conversion depends on the
                   * specific conversion specification.
                   */

                  fwidth   = 0;
                  prefix   = 0;
                  stopconv = false;
                  sign     = false;

                  switch (fmt_char(fmt))
                    {
                      default:
                      case 'd':
                        sign = true;

                        /* FALLTHROUGH */

                      case 'u':
                        while (fwidth < width && !stopconv)
                          {
                            if (c == '-' || c == '+')
                              {
                                if (fwidth != 0)
                                  {
                                    stopconv = true;
                                  }
                              }
                            else if (!(c >= '0' && c <= '9'))
                              {
                                stopconv = true;
                              }

                            if (!stopconv)
                              {
                                tmp[fwidth++] = c;
                                c = lib_stream_getc(stream);
                              }
                          }

                        base = 10;
                        break;

                      case 'p':
                      case 'x':
                      case 'X':
                        while (fwidth < width && !stopconv)
                          {
                            if (c == '-' || c == '+')
                              {
                                if (fwidth != 0)
                                  {
                                    stopconv = true;
                                  }
                              }
                            else if (c == '0')
                              {
                                if (prefix == 0)
                                  {
                                    prefix = 1;
                                  }
                              }
                            else if (c == 'x' || c == 'X')
                              {
                                if (prefix == 1)
                                  {
                                    prefix = 2;
                                  }
                                else
                                  {
                                    stopconv = true;
                                  }
                              }
                            else if (!((c >= '0' && c <= '9') ||
                                       (c >= 'a' && c <= 'f') ||
                                       (c >= 'A' && c <= 'F')))
                              {
                                stopconv = true;
                              }
                            else
                              {
                                prefix = 2;
                              }

                            if (!stopconv)
                              {
                                tmp[fwidth++] = c;
                                c = lib_stream_getc(stream);
                              }
                          }

                        base = 16;
                        break;

                      case 'o':
                        while (fwidth < width && !stopconv)
                          {
                            if (c == '-' || c == '+')
                              {
                                if (fwidth != 0)
                                  {
                                    stopconv = true;
                                  }
                              }
                            else if (!(c >= '0' && c <= '7'))
                              {
                                stopconv = true;
                              }

                            if (!stopconv)
                              {
                                tmp[fwidth++] = c;
                                c = lib_stream_getc(stream);
                              }
                          }

                        base = 8;
                        break;

                      case 'b':  /* not official? */
                        while (fwidth < width && !stopconv)
                          {
                            if (c == '-' || c == '+')
                              {
                                if (fwidth != 0)
                                  {
                                    stopconv = true;
                                  }
                              }
                            else if (!(c >= '0' && c <= '1'))
                              {
                                stopconv = true;
                              }

                            if (!stopconv)
                              {
                                tmp[fwidth++] = c;
                                c = lib_stream_getc(stream);
                              }
                          }

                        base = 2;
                        break;

                      case 'i':
                        sign = true;
                        base = 10;

                        while (fwidth < width && !stopconv)
                          {
                            if (c == '-' || c == '+')
                              {
                                if (fwidth != 0)
                                  {
                                    stopconv = true;
                                  }
                              }
                            else if (c == '0')
                              {
                                if (prefix == 0)
                                  {
                                    prefix = 1;
                                    base = 8;
                                  }
                              }
                            else if (c == 'x' || c == 'X')
                              {
                                if (prefix == 1)
                                  {
                                    prefix = 2;
                                    base = 16;
                                  }
                                else
                                  {
                                    stopconv = true;
                                  }
                              }
                            else if (!((c >= '0' && c <= '7' &&
                                        base >= 8) ||
                                       (c >= '8' && c <= '9' &&
                                        base >= 10) ||
                                       (c >= 'a' && c <= 'f' &&
                                        base == 16) ||
                                       (c >= 'A' && c <= 'F' &&
                                        base == 16)))
                              {
                                stopconv = true;
                              }
                            else
                              {
                                prefix = 2;
                              }

                            if (!stopconv)
                              {
                                tmp[fwidth++] = c;
                                c = lib_stream_getc(stream);
                              }
                          }
                        break;
                    }

                  tmp[fwidth] = 0;

                  /* Perform the integer conversion */

                  /* Preserve the errno value */

                  errsave = get_errno();
                  set_errno(0);

                  switch (modifier)
                    {
                      case HH_MOD:
                      case H_MOD:
                      case NO_MOD:
                      default:
                        if (sign)
                          {
                            tmplong = strtol(tmp, &endptr, base);
                          }
                        else
                          {
                            tmplong = strtoul(tmp, &endptr, base);
                          }
                        break;

                      case LL_MOD:
                        if (sign)
                          {
                            tmplonglong = strtoll(tmp, &endptr, base);
                          }
                        else
                          {
                            tmplonglong = strtoull(tmp, &endptr, base);
                          }
                        break;
                    }

                  /* Check if the number was successfully converted */

                  if (tmp == endptr || *endptr != '\0' ||
                      get_errno() == ERANGE)
                    {
                      *lastc = c;
                      return assigncount;
                    }

                  set_errno(errsave);
                  if (!noassign)
                    {
                      /* We have to check whether we need to return a long or
                       * an int.
                       */

                      switch (modifier)
                        {
                          case HH_MOD:
                            *pchar = (unsigned char)tmplong;
                            break;

                          case H_MOD:
                            *pshort = (unsigned short)tmplong;
                            break;

                          case NO_MOD:
                            *pint = (unsigned int)tmplong;
                            break;

                          default:
                            *plong = tmplong;
                            break;

                          case LL_MOD:
                            *plonglong = tmplonglong;
                            break;
                        }

                      assigncount++;
                    }

                  count++;
                }
              else
                {
                  /* Input failure: there is no input left to convert */

                  break;
                }
            }

#ifdef CONFIG_LIBC_FLOATINGPOINT
          /* Process %a, %A, %f, %F, %e, %E, %g, and %G: Floating point
           * conversions.
           */

          else if (strchr("aAfFeEgG", fmt_char(fmt)) != NULL
#  ifdef B16_MOD
                   || modifier == B16_MOD
#  endif
                  )
            {
#ifdef CONFIG_HAVE_LONG_DOUBLE
              FAR long double *pld = NULL;
#endif

#ifdef CONFIG_HAVE_DOUBLE
              FAR double *pd = NULL;
#endif

#ifdef CONFIG_HAVE_FLOAT
              FAR float *pf = NULL;
#endif

#ifdef B16_MOD
              FAR b16_t *pb16 = NULL;
#endif

              /* Get a pointer to the double value.  We need to do this even
               * if we have reached the end of the input data in order to
               * update the 'ap' variable.
               */

              if (!noassign)
                {
                  /* We have to check whether we need to return a float or a
                   * double.
                   */

#ifdef B16_MOD
                  if (modifier == B16_MOD)
                    {
                      pb16 = next_arg(varg, vabuf, FAR b16_t *);
                    }
                  else
#endif
#ifdef CONFIG_HAVE_LONG_DOUBLE
                  if (modifier == LL_MOD)
                    {
                      pld = next_arg(varg, vabuf, FAR long double *);
                    }
                  else
#endif
#ifdef CONFIG_HAVE_DOUBLE
                  if (modifier >= L_MOD)
                    {
                      pd = next_arg(varg, vabuf, FAR double *);
                    }
                  else
#endif
#ifdef CONFIG_HAVE_FLOAT
                    {
                      pf = next_arg(varg, vabuf, FAR float *);
                    }
#endif
                }

              /* Skip over any white space before the real string */

              while (isspace(c))
                {
                  c = lib_stream_getc(stream);
                }

              /* But we only perform the data conversion is we still have
               * bytes remaining in the input data stream.
               */

              if (c > 0)
                {
#  if defined(CONFIG_HAVE_DOUBLE) || defined(CONFIG_HAVE_FLOAT)
                  FAR char *endptr;
#  endif
                  bool expnt;
                  bool dot;
                  bool sign;
                  bool stopconv;
                  int errsave;
#  ifdef CONFIG_HAVE_LONG_DOUBLE
                  long double ldvalue;
#  endif
#  ifdef CONFIG_HAVE_DOUBLE
                  double dvalue = 0.0;
#  endif
#  ifdef CONFIG_HAVE_FLOAT
                  float fvalue = 0.0f;
#  endif
                  /* Was a fieldwidth specified? */

                  if (!width || width > sizeof(tmp) - 1)
                    {
                      width = sizeof(tmp) - 1;
                    }

                  /* Copy the real string into a temporary working buffer. */

                  fwidth   = 0;
                  base     = 10;
                  expnt    = false;
                  sign     = false;
                  dot      = false;
                  stopconv = false;

                  while (fwidth < width && !stopconv)
                    {
                      if (c == '-' || c == '+')
                        {
                          if (!sign)
                            {
                              sign = true;
                            }
                          else
                            {
                              stopconv = true;
                            }
                        }
                      else if (c == 'x' || c == 'X')
                        {
                          if (fwidth && tmp[fwidth - 1] == '0')
                            {
                              base = 16;
                            }
                          else
                            {
                              stopconv = true;
                            }
                        }
                      else if (c == '.')
                        {
                          if (!dot)
                            {
                              dot = true;
                              sign = true;
                            }
                          else
                            {
                              stopconv = true;
                            }
                        }
                      else if (((c == 'e' || c == 'E') && base == 10) ||
                               ((c == 'p' || c == 'P') && base == 16))
                        {
                          if (!expnt)
                            {
                              expnt = true;
                              sign = false;
                            }
                          else
                            {
                              stopconv = true;
                            }
                        }
                      else if ((c >= '0' && c <= '9') ||
                               (c >= 'a' && c <= 'f') ||
                               (c >= 'A' && c <= 'F'))
                        {
                          sign = true;
                        }
                      else
                        {
                          stopconv = true;
                        }

                      if (!stopconv)
                        {
                          tmp[fwidth++] = c;
                          c = lib_stream_getc(stream);
                        }
                    }

                  tmp[fwidth] = 0;

                  /* Perform the floating point conversion */

                  /* Preserve the errno value */

                  errsave = get_errno();
                  set_errno(0);

#  ifdef CONFIG_HAVE_LONG_DOUBLE
                  if (modifier == LL_MOD)
                    {
                      /* Get the converted long double value */

                      ldvalue = strtold(tmp, &endptr);
                    }
                  else
#  endif
#  ifdef CONFIG_HAVE_DOUBLE
                  if (modifier >= L_MOD)
                    {
                      /* Get the converted double value */

                      dvalue = strtod(tmp, &endptr);
                    }
                  else
#  endif
#  ifdef CONFIG_HAVE_FLOAT
                    {
                      fvalue = strtof(tmp, &endptr);
                    }
#  endif

                  /* Check if the number was successfully converted */

#  if defined(CONFIG_HAVE_DOUBLE) || defined(CONFIG_HAVE_FLOAT)
                  if (tmp == endptr || get_errno() == ERANGE)
                    {
                      *lastc = c;
                      return assigncount;
                    }
#endif

                  set_errno(errsave);

                  if (!noassign)
                    {
                      /* We have to check whether we need to return a float
                       * or a double.
                       */

#  ifdef B16_MOD
                      if (modifier == B16_MOD)
                        {
                          /* Return the b16_t value */

#    ifdef CONFIG_HAVE_DOUBLE
                          vscanf_tob16(pb16, dvalue);
#    else
                          vscanf_tob16(pb16, fvalue);
#    endif
                        }
                      else
#  endif
#  ifdef CONFIG_HAVE_LONG_DOUBLE
                      if (modifier == LL_MOD)
                        {
                          /* Return the long double value */

                          *pld = ldvalue;
                        }
                      else
#  endif
#  ifdef CONFIG_HAVE_DOUBLE
                      if (modifier >= L_MOD)
                        {
                          /* Return the double value */

                          *pd = dvalue;
                        }
                      else
#  endif
                        {
                          /* Return the float value */

#  ifdef CONFIG_HAVE_FLOAT
                          *pf = fvalue;
#  endif
                        }

                      assigncount++;
                    }

                  count++;
                }
              else
                {
                  /* Input failure: there is no input left to convert */

                  break;
                }
            }
#endif

          /* Process %n: Character count */

          else if (fmt_char(fmt) == 'n')
            {
              if (!noassign)
                {
                  size_t nchars = (size_t) (stream->nget - ngetstart);

                  if (!lib_stream_eof(c))
                    {
                      /* One more character already read */

                      nchars--;
                    }

                  /* Note %n does not count as a conversion */

                  switch (modifier)
                    {
                      case HH_MOD:
                        pchar = next_arg(varg, vabuf, FAR unsigned char *);
                        *pchar = (unsigned char)nchars;
                        break;

                      case H_MOD:
                        pshort = next_arg(varg, vabuf, FAR unsigned short *);
                        *pshort = (unsigned short)nchars;
                        break;

                      case NO_MOD:
                        pint = next_arg(varg, vabuf, FAR unsigned int *);
                        *pint = (unsigned int)nchars;
                        break;

                      default:
                      case L_MOD:
                        plong = next_arg(varg, vabuf, FAR unsigned long *);
                        *plong = (unsigned long)nchars;
                        break;

                      case LL_MOD:
                        plonglong = next_arg(varg, vabuf,
                                             FAR unsigned long long *);
                        *plonglong = (unsigned long long)nchars;
                        break;
                    }
                }

              count++;
            }
          else if (fmt_char(fmt) == '%')
            {
              /* In the C Standard "%%" is a "conversion specification" and
               * the rule about consuming whitespace applies.
               */

              while (isspace(c))
                {
                  c = lib_stream_getc(stream);
                }

              if (c != '%')
                {
                  break;
                }
              else
                {
                  c = lib_stream_getc(stream);
                }
            }

          width    = 0;
          noassign = false;
          modifier = NO_MOD;

          fmt++;
        }

      /* It is not a conversion specifier */

      else if (c > 0)
        {
#if 0
          /* Skip over any leading spaces in the input buffer */

          while (isspace(c))
            {
              c = lib_stream_getc(stream);
            }
#endif

          /* Skip over matching characters in the buffer and format */

          if (fmt_char(fmt) != c)
            {
              break;
            }
          else
            {
              fmt++;
              c = lib_stream_getc(stream);
            }
        }
      else
        {
          /* NULL terminator encountered */

          break;
        }
    }

  /* The input also fails if it ends in the literal part of the format.  At
   * the end of the format there is nothing left to match.
   */

  if (lib_stream_eof(c) && fmt_char(fmt))
    {
      conv = true;
    }

  /* sscanf is required to return EOF if the input ends before the first
   * matching failure or conversion.
   */

  *lastc = c;
  return (count || !conv) ? assigncount : EOF;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lib_vscanf
 *
 * Description:
 *  Stream-oriented implementation that underlies scanf family:  scanf,
 *  fscanf, vfscanf, sscanf, and vsscanf
 *
 ****************************************************************************/

int lib_vscanf(FAR struct lib_instream_s *stream, FAR int *lastc,
               FAR const IPTR char *fmt, va_list ap)
{
  union vabuf_u vabuf;
  int ret;

  va_copy(vabuf.ap, ap);
  ret = vscanf_internal(stream, lastc, fmt, true, vabuf);
  va_end(vabuf.ap);

  return ret;
}

/****************************************************************************
 * Name: lib_scanf
 ****************************************************************************/

int lib_scanf(FAR struct lib_instream_s *stream, FAR int *lastc,
              FAR const IPTR char *fmt, ...)
{
  va_list ap;
  int     n;

  /* Let lib_vscanf do the real work */

  va_start(ap, fmt);
  n = lib_vscanf(stream, lastc, fmt, ap);
  va_end(ap);
  return n;
}

/****************************************************************************
 * Name: lib_oscanf
 *
 * Description:
 *  Convert data into a structure according to standard formatting protocols.
 *  For string arrays, please use "%{length}s" or "%{length}c" to specify
 *  the length.
 *
 ****************************************************************************/

int lib_oscanf(FAR struct lib_instream_s *stream, FAR int *lastc,
               FAR const IPTR char *fmt, FAR void *data)
{
  union vabuf_u vabuf =
    {
      data
    };

  return vscanf_internal(stream, lastc, fmt, false, vabuf);
}
