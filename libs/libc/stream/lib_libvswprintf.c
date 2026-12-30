/****************************************************************************
 * libs/libc/stream/lib_libvswprintf.c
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

#include <sys/param.h>
#include <sys/types.h>
#include <errno.h>
#include <limits.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <wchar.h>

#include <nuttx/streams.h>

#include "libc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The type of the argument of a conversion */

#define TYPE_NONE         0  /* An unknown conversion */
#define TYPE_INT          1
#define TYPE_LONG         2
#define TYPE_LONG_LONG    3
#define TYPE_DOUBLE       4
#define TYPE_LONG_DOUBLE  5
#define TYPE_POINTER      6

/* Where the value of an argument comes from.  A value above 0 is the number
 * of a numbered argument.
 */

#define ARG_NONE          0  /* The format has no '*' */
#define ARG_NEXT          -1 /* The next argument */

/* The longest narrow conversion: %-+ #0'*.*llpS */

#define SPEC_SIZE         16

/****************************************************************************
 * Private Types
 ****************************************************************************/

union warg_u
{
  int i;
  long l;
  long long ll;
#ifdef CONFIG_HAVE_DOUBLE
  double d;
#endif
#ifdef CONFIG_HAVE_LONG_DOUBLE
  long double ld;
#endif
  FAR void *p;
};

/* The arguments of the call */

struct wargs_s
{
  va_list ap;
#ifdef CONFIG_LIBC_NUMBERED_ARGS
  FAR union warg_u *values;  /* The numbered arguments */
  int nvalues;
#endif
};

/* One conversion of the wide format */

struct wconv_s
{
  char spec[SPEC_SIZE];  /* The same conversion for the narrow printf */
  uint8_t type;          /* TYPE_* of the argument */
  uint8_t nshort;        /* The number of 'h' */
  uint8_t nlong;         /* The number of 'l' */
  char conv;             /* The conversion character */
  int arg;               /* ARG_NEXT or a number */
  int width;
  int widtharg;          /* ARG_* or a number */
  int prec;              /* Negative: no precision */
  int precarg;           /* ARG_* or a number */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: vswprintf_number
 *
 * Description:
 *   Read a decimal number of the format, at most INT_MAX.
 *
 ****************************************************************************/

static int vswprintf_number(FAR const wchar_t **fmt)
{
  int n = 0;

  while (**fmt >= L'0' && **fmt <= L'9')
    {
      n = n > (INT_MAX - 9) / 10 ? INT_MAX : 10 * n + (**fmt - L'0');
      (*fmt)++;
    }

  return n;
}

/****************************************************************************
 * Name: vswprintf_argnumber
 *
 * Description:
 *   Read "n$".  Return ARG_NEXT if the format does not have it here.
 *
 ****************************************************************************/

static int vswprintf_argnumber(FAR const wchar_t **fmt)
{
#ifdef CONFIG_LIBC_NUMBERED_ARGS
  FAR const wchar_t *ptr = *fmt;
  int n = vswprintf_number(&ptr);

  if (*ptr == L'$' && n > 0)
    {
      *fmt = ptr + 1;
      return n;
    }
#endif

  return ARG_NEXT;
}

/****************************************************************************
 * Name: vswprintf_star
 *
 * Description:
 *   Read a width or a precision: a number, "*" or "*n$".
 *
 ****************************************************************************/

static int vswprintf_star(FAR const wchar_t **fmt, FAR int *arg)
{
  if (**fmt == L'*')
    {
      (*fmt)++;
      *arg = vswprintf_argnumber(fmt);
      return 0;
    }

  return vswprintf_number(fmt);
}

/****************************************************************************
 * Name: vswprintf_setlength
 *
 * Description:
 *   Set the length modifier of an integer type that has this size.
 *
 ****************************************************************************/

static void vswprintf_setlength(FAR struct wconv_s *conv, size_t size)
{
  conv->nshort = 0;
  conv->nlong  = 0;

  if (size == sizeof(signed char))
    {
      conv->nshort = 2;
    }
  else if (size < sizeof(int))
    {
      conv->nshort = 1;
    }
  else if (size > sizeof(int))
    {
      conv->nlong = size == sizeof(long) ? 1 : 2;
    }
}

/****************************************************************************
 * Name: vswprintf_wnlength
 *
 * Description:
 *   Read the C23 length wN or wfN, and leave fmt at its last digit.  Return
 *   false for any other N.
 *
 ****************************************************************************/

#ifdef CONFIG_LIBC_PRINTF_C23
static bool vswprintf_wnlength(FAR struct wconv_s *conv,
                               FAR const wchar_t **fmt)
{
  FAR const wchar_t *ptr = *fmt + 1;
  bool fast = *ptr == L'f';
  size_t size;

  if (fast)
    {
      ptr++;
    }

  switch (vswprintf_number(&ptr))
    {
      case 8:
        size = fast ? sizeof(int_fast8_t) : sizeof(int8_t);
        break;

      case 16:
        size = fast ? sizeof(int_fast16_t) : sizeof(int16_t);
        break;

      case 32:
        size = fast ? sizeof(int_fast32_t) : sizeof(int32_t);
        break;

      case 64:
        size = sizeof(int64_t);
        break;

      default:
        return false;
    }

  vswprintf_setlength(conv, size);
  *fmt = ptr - 1;
  return true;
}
#endif

/****************************************************************************
 * Name: vswprintf_length
 *
 * Description:
 *   Read the length modifiers.
 *
 ****************************************************************************/

static void vswprintf_length(FAR struct wconv_s *conv,
                             FAR const wchar_t **fmt)
{
  for (; ; (*fmt)++)
    {
      switch (**fmt)
        {
          case L'h':
            conv->nshort = conv->nshort > 0 ? 2 : 1;
            conv->nlong  = 0;
            break;

          case L'l':
            conv->nlong  = conv->nlong > 0 ? 2 : 1;
            conv->nshort = 0;
            break;

          case L'L':
            conv->nlong  = 2;
            conv->nshort = 0;
            break;

          case L'j':
            vswprintf_setlength(conv, sizeof(intmax_t));
            break;

          case L'z':
          case L't':
            vswprintf_setlength(conv, sizeof(size_t));
            break;

#ifdef CONFIG_LIBC_PRINTF_C23
          case L'w':
            if (!vswprintf_wnlength(conv, fmt))
              {
                return;
              }
            break;
#endif

          default:
            return;
        }
    }
}

/****************************************************************************
 * Name: vswprintf_parse
 *
 * Description:
 *   Read one conversion, after its '%'.  For an unknown conversion the type
 *   is TYPE_NONE, and fmt stays at the character that is not known.
 *
 ****************************************************************************/

static void vswprintf_parse(FAR struct wconv_s *conv,
                            FAR const wchar_t **fmt)
{
  FAR char *spec = conv->spec;
  int i;

  memset(conv, 0, sizeof(*conv));
  conv->arg  = vswprintf_argnumber(fmt);
  conv->prec = -1;

  /* The narrow printf gets each flag once */

  *spec++ = '%';
  while (**fmt != L'\0' && wcschr(L"-+ #0'", **fmt) != NULL)
    {
      if (strchr(conv->spec, **fmt) == NULL)
        {
          *spec++ = **fmt;
        }

      (*fmt)++;
    }

  conv->width = vswprintf_star(fmt, &conv->widtharg);
  if (**fmt == L'.')
    {
      (*fmt)++;
      conv->prec = vswprintf_star(fmt, &conv->precarg);
    }

  vswprintf_length(conv, fmt);

  switch (**fmt)
    {
#ifdef CONFIG_LIBC_PRINTF_C23
      case L'b':
      case L'B':
#endif
      case L'd':
      case L'i':
      case L'o':
      case L'u':
      case L'x':
      case L'X':
        conv->type = conv->nlong == 0 ? TYPE_INT :
                     conv->nlong == 1 ? TYPE_LONG : TYPE_LONG_LONG;
        break;

      case L'a':
      case L'A':
      case L'e':
      case L'E':
      case L'f':
      case L'F':
      case L'g':
      case L'G':
#ifdef CONFIG_HAVE_LONG_DOUBLE
        conv->type = conv->nlong == 2 ? TYPE_LONG_DOUBLE : TYPE_DOUBLE;
#else
        conv->type = TYPE_DOUBLE;
#endif
        break;

      case L'c':
        conv->type = TYPE_INT;
        break;

      case L'n':
      case L'p':
      case L's':
        conv->type = TYPE_POINTER;
        break;

      /* XSI: %C is %lc, and %S is %ls */

      case L'C':
        conv->type  = TYPE_INT;
        conv->nlong = 1;
        break;

      case L'S':
        conv->type  = TYPE_POINTER;
        conv->nlong = 1;
        break;

      default:
        return;
    }

  conv->conv = *(*fmt)++;

  /* The width and the precision are always arguments */

  *spec++ = '*';
  *spec++ = '.';
  *spec++ = '*';

  for (i = 0; i < conv->nshort; i++)
    {
      *spec++ = 'h';
    }

  for (i = 0; i < conv->nlong; i++)
    {
      *spec++ = 'l';
    }

  *spec++ = conv->conv;

#ifdef CONFIG_LIBC_PRINT_EXTENSION
  if (conv->conv == 'p' && **fmt != L'\0' &&
      wcschr(L"BVSsq", **fmt) != NULL)
    {
      *spec = *(*fmt)++;
    }
#endif
}

/****************************************************************************
 * Name: vswprintf_nextarg
 *
 * Description:
 *   Read the next argument of the call.
 *
 ****************************************************************************/

static void vswprintf_nextarg(FAR struct wargs_s *args, int type,
                              FAR union warg_u *value)
{
  switch (type)
    {
      case TYPE_INT:
        value->i = va_arg(args->ap, int);
        break;

      case TYPE_LONG:
        value->l = va_arg(args->ap, long);
        break;

      case TYPE_LONG_LONG:
        value->ll = va_arg(args->ap, long long);
        break;

#ifdef CONFIG_HAVE_DOUBLE
      case TYPE_DOUBLE:
        value->d = va_arg(args->ap, double);
        break;
#endif

#ifdef CONFIG_HAVE_LONG_DOUBLE
      case TYPE_LONG_DOUBLE:
        value->ld = va_arg(args->ap, long double);
        break;
#endif

      default:
        value->p = va_arg(args->ap, FAR void *);
        break;
    }
}

/****************************************************************************
 * Name: vswprintf_getarg
 *
 * Description:
 *   Get the next argument, or a numbered argument.  Return false if there
 *   is no such number.
 *
 ****************************************************************************/

static bool vswprintf_getarg(FAR struct wargs_s *args, int arg, int type,
                             FAR union warg_u *value)
{
#ifdef CONFIG_LIBC_NUMBERED_ARGS
  if (arg > args->nvalues)
    {
      return false;
    }

  if (arg > 0)
    {
      *value = args->values[arg - 1];
      return true;
    }
#endif

  vswprintf_nextarg(args, type, value);
  return true;
}

/****************************************************************************
 * Name: vswprintf_types
 *
 * Description:
 *   Find the types of the numbered arguments.
 *
 * Returned Value:
 *   The number of arguments that can be read: all of them before the first
 *   number that the format does not use.
 *
 ****************************************************************************/

#ifdef CONFIG_LIBC_NUMBERED_ARGS
static int vswprintf_types(FAR const wchar_t *fmt, FAR uint8_t *types)
{
  struct wconv_s conv;
  int n = 0;

  memset(types, TYPE_NONE, NL_ARGMAX);

  while ((fmt = wcschr(fmt, L'%')) != NULL)
    {
      if (*++fmt == L'%')
        {
          fmt++;
          continue;
        }

      vswprintf_parse(&conv, &fmt);
      if (conv.type == TYPE_NONE)
        {
          break;
        }

      if (conv.widtharg > 0 && conv.widtharg <= NL_ARGMAX)
        {
          types[conv.widtharg - 1] = TYPE_INT;
        }

      if (conv.precarg > 0 && conv.precarg <= NL_ARGMAX)
        {
          types[conv.precarg - 1] = TYPE_INT;
        }

      if (conv.arg > 0 && conv.arg <= NL_ARGMAX)
        {
          types[conv.arg - 1] = conv.type;
        }
    }

  while (n < NL_ARGMAX && types[n] != TYPE_NONE)
    {
      n++;
    }

  return n;
}
#endif

/****************************************************************************
 * Name: vswprintf_mbs
 *
 * Description:
 *   Convert at most max wide characters of a multibyte string, and write
 *   them if stream is not NULL.
 *
 * Returned Value:
 *   The number of wide characters, or (size_t)-1 with errno EILSEQ.
 *
 ****************************************************************************/

static size_t vswprintf_mbs(FAR struct lib_outstream_s *stream,
                            FAR const char *str, size_t max)
{
  mbstate_t ps;
  wchar_t wc;
  size_t count;
  size_t n;

  memset(&ps, 0, sizeof(ps));
  for (count = 0; count < max; count++)
    {
      n = mbrtowc(&wc, str, MB_LEN_MAX, &ps);
      if (n == 0)
        {
          break;
        }

      if (n > MB_LEN_MAX)
        {
          set_errno(EILSEQ);
          return (size_t)-1;
        }

      if (stream != NULL)
        {
          lib_stream_putc(stream, wc);
        }

      str += n;
    }

  return count;
}

/****************************************************************************
 * Name: vswprintf_text
 *
 * Description:
 *   Write %c and %s.  The width and the precision count wide characters, so
 *   the narrow printf cannot do it.
 *
 * Returned Value:
 *   The number of wide characters, or (size_t)-1 with errno EILSEQ.
 *
 ****************************************************************************/

static size_t vswprintf_text(FAR struct lib_outstream_s *stream,
                             FAR const struct wconv_s *conv,
                             FAR union warg_u *value)
{
  size_t max = conv->prec < 0 ? SIZE_MAX : conv->prec;
  int width = conv->width;
  bool left = false;
  FAR const wchar_t *ws = NULL;
  FAR const char *str = NULL;
  wchar_t wc;
  size_t len;
  size_t i;
  int pad;

#ifdef CONFIG_LIBC_PRINTF_LEFT_JUSTIFY
  left = width < 0 || strchr(conv->spec, '-') != NULL;
#endif

  if (width < 0)
    {
      width = width == INT_MIN ? INT_MAX : -width;
    }

  if (conv->type == TYPE_INT)
    {
      wc = value->i;
      if (conv->nlong == 0)
        {
          wint_t wi = btowc((unsigned char)value->i);

          if (wi == WEOF)
            {
              set_errno(EILSEQ);
              return (size_t)-1;
            }

          wc = wi;
        }

      ws  = &wc;
      len = 1;
    }
  else if (conv->nlong != 0 && value->p != NULL)
    {
      ws  = value->p;
      len = wcsnlen(ws, max);
    }
  else
    {
      str = value->p != NULL ? value->p : "(null)";
      len = vswprintf_mbs(NULL, str, max);
      if (len == (size_t)-1)
        {
          return len;
        }
    }

  pad = len < width ? width - len : 0;
  if (pad > 0 && !left)
    {
      lib_sprintf_internal(stream, "%*s", pad, "");
    }

  if (ws != NULL)
    {
      for (i = 0; i < len; i++)
        {
          lib_stream_putc(stream, ws[i]);
        }
    }
  else
    {
      vswprintf_mbs(stream, str, max);
    }

  if (pad > 0 && left)
    {
      lib_sprintf_internal(stream, "%*s", pad, "");
    }

  return len + pad;
}

/****************************************************************************
 * Name: vswprintf_store
 *
 * Description:
 *   Store the count of %n at the size of its length modifier.
 *
 ****************************************************************************/

#ifdef CONFIG_LIBC_PRINTF_PERCENT_N
static void vswprintf_store(FAR const struct wconv_s *conv, FAR void *ptr,
                            size_t count)
{
  if (ptr == NULL)
    {
      return;
    }

  if (conv->nlong == 2)
    {
      *(FAR long long *)ptr = count;
    }
  else if (conv->nlong == 1)
    {
      *(FAR long *)ptr = count;
    }
  else if (conv->nshort == 2)
    {
      *(FAR signed char *)ptr = count;
    }
  else if (conv->nshort == 1)
    {
      *(FAR short *)ptr = count;
    }
  else
    {
      *(FAR int *)ptr = count;
    }
}
#endif

/****************************************************************************
 * Name: vswprintf_narrow
 *
 * Description:
 *   Write a conversion with the narrow printf: its output is ASCII.
 *
 * Returned Value:
 *   The number of characters, or -1 with errno set.
 *
 ****************************************************************************/

static int vswprintf_narrow(FAR struct lib_outstream_s *stream,
                            FAR const struct wconv_s *conv,
                            FAR const union warg_u *value)
{
  FAR const char *spec = conv->spec;
  int width = conv->width;
  int prec = conv->prec;

  switch (conv->type)
    {
      case TYPE_INT:
        return lib_sprintf_internal(stream, spec, width, prec, value->i);

      case TYPE_LONG:
        return lib_sprintf_internal(stream, spec, width, prec, value->l);

      case TYPE_LONG_LONG:
        return lib_sprintf_internal(stream, spec, width, prec, value->ll);

#ifdef CONFIG_HAVE_DOUBLE
      case TYPE_DOUBLE:
        return lib_sprintf_internal(stream, spec, width, prec, value->d);
#endif

#ifdef CONFIG_HAVE_LONG_DOUBLE
      case TYPE_LONG_DOUBLE:
        return lib_sprintf_internal(stream, spec, width, prec, value->ld);
#endif

      default:
        return lib_sprintf_internal(stream, spec, width, prec, value->p);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: lib_vswprintf
 *
 * Description:
 *   The formatter of the wide printf functions, as lib_vsprintf() is for
 *   the narrow ones.  It reads the wide format and writes the text, %c and
 *   %s.  lib_vsprintf_internal() writes all other conversions.
 *
 * Input Parameters:
 *   stream - The output.  putc() gets a wide character, and puts() gets
 *            ASCII characters.
 *   fmt    - The wide format
 *   ap     - The arguments
 *
 * Returned Value:
 *   The number of wide characters, or -1 with errno set: EILSEQ for a
 *   character that has no conversion, or EOVERFLOW for more than INT_MAX
 *   characters.
 *
 ****************************************************************************/

int lib_vswprintf(FAR struct lib_outstream_s *stream,
                  FAR const wchar_t *fmt, va_list ap)
{
  struct wargs_s args;
  struct wconv_s conv;
  union warg_u value;
  size_t total = 0;
  size_t n;

#ifdef CONFIG_LIBC_NUMBERED_ARGS
  uint8_t types[NL_ARGMAX];
  int nvalues = vswprintf_types(fmt, types);
  union warg_u values[MAX(nvalues, 1)];
  int i;
#endif

  va_copy(args.ap, ap);

#ifdef CONFIG_LIBC_NUMBERED_ARGS
  for (i = 0; i < nvalues; i++)
    {
      vswprintf_nextarg(&args, types[i], &values[i]);
    }

  args.values  = values;
  args.nvalues = nvalues;
#endif

  while (*fmt != L'\0' && total <= INT_MAX)
    {
      if (*fmt != L'%' || *++fmt == L'%')
        {
          lib_stream_putc(stream, *fmt++);
          total++;
          continue;
        }

      vswprintf_parse(&conv, &fmt);
      if (conv.type == TYPE_NONE)
        {
          /* The size of the argument is not known, so read no more
           * arguments.  Print the rest of the format as it is.
           */

          lib_stream_putc(stream, L'%');
          for (total++; *fmt != L'\0'; total++)
            {
              lib_stream_putc(stream, *fmt++);
            }

          break;
        }

      if (conv.widtharg != ARG_NONE)
        {
          if (!vswprintf_getarg(&args, conv.widtharg, TYPE_INT, &value))
            {
              break;
            }

          conv.width = value.i;
        }

      if (conv.precarg != ARG_NONE)
        {
          if (!vswprintf_getarg(&args, conv.precarg, TYPE_INT, &value))
            {
              break;
            }

          conv.prec = value.i;
        }

      if (!vswprintf_getarg(&args, conv.arg, conv.type, &value))
        {
          break;
        }

      switch (conv.conv)
        {
          case 'n':
#ifdef CONFIG_LIBC_PRINTF_PERCENT_N
            vswprintf_store(&conv, value.p, total);
#endif
            continue;

          case 'c':
          case 'C':
          case 's':
          case 'S':
            n = vswprintf_text(stream, &conv, &value);
            break;

          default:
            n = vswprintf_narrow(stream, &conv, &value);
            break;
        }

      if (n == (size_t)-1)
        {
          va_end(args.ap);
          return -1;
        }

      total += n;
    }

  va_end(args.ap);

  if (total > INT_MAX)
    {
      set_errno(EOVERFLOW);
      return -1;
    }

  return total;
}
