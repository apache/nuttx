/****************************************************************************
 * libs/libc/machine/arch_libc.c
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

#include "libc.h"

#include <string.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The access checks below measure strings.  An architecture may provide
 * some of these functions without its own strlen() or strnlen(), so fall
 * back to the generic ones then.
 */

#ifdef CONFIG_LIBC_ARCH_STRLEN
#  define kasan_strlen(s)       ARCH_LIBCFUN(strlen)(s)
#else
#  define kasan_strlen(s)       strlen(s)
#endif

#ifdef CONFIG_LIBC_ARCH_STRNLEN
#  define kasan_strnlen(s, n)   ARCH_LIBCFUN(strnlen)(s, n)
#else
#  define kasan_strnlen(s, n)   strnlen(s, n)
#endif

/****************************************************************************
 * Public Functions prototypes
 ****************************************************************************/

#ifdef CONFIG_LIBC_ARCH_MEMCHR
FAR void *ARCH_LIBCFUN(memchr)(FAR const void *s, int c, size_t n);
#endif

#ifdef CONFIG_LIBC_ARCH_MEMCPY
FAR void *ARCH_LIBCFUN(memcpy)(FAR void *dest,
                               FAR const void *src, size_t n);
#endif

#ifdef CONFIG_LIBC_ARCH_MEMCMP
int ARCH_LIBCFUN(memcmp)(FAR const void *s1, FAR const void *s2, size_t n);
#endif

#ifdef CONFIG_LIBC_ARCH_MEMMOVE
FAR void *ARCH_LIBCFUN(memmove)(FAR void *dest,
                                FAR const void *src, size_t n);
#endif

#ifdef CONFIG_LIBC_ARCH_MEMSET
FAR void *ARCH_LIBCFUN(memset)(FAR void *s, int c, size_t n);
#endif

#ifdef CONFIG_LIBC_ARCH_STRCMP
int ARCH_LIBCFUN(strcmp)(FAR const char *s1, FAR const char *s2);
#endif

#ifdef CONFIG_LIBC_ARCH_STRCPY
FAR char *ARCH_LIBCFUN(strcpy)(FAR char *dest, FAR const char *src);
#endif

#ifdef CONFIG_LIBC_ARCH_STRLEN
size_t ARCH_LIBCFUN(strlen)(FAR const char *s);
#endif

#ifdef CONFIG_LIBC_ARCH_STRNCPY
FAR char *ARCH_LIBCFUN(strncpy)(FAR char *dest,
                                FAR const char *src, size_t n);
#endif

#ifdef CONFIG_LIBC_ARCH_STRCHR
FAR char *ARCH_LIBCFUN(strchr)(FAR const char *s, int c);
#endif

#ifdef CONFIG_LIBC_ARCH_STRCHRNUL
FAR char *ARCH_LIBCFUN(strchrnul)(FAR const char *s, int c);
#endif

#ifdef CONFIG_LIBC_ARCH_STRNCMP
int ARCH_LIBCFUN(strncmp)(FAR const char *s1, FAR const char *s2, size_t n);
#endif

#ifdef CONFIG_LIBC_ARCH_STRNLEN
size_t ARCH_LIBCFUN(strnlen)(FAR const char *s, size_t maxlen);
#endif

#ifdef CONFIG_LIBC_ARCH_STRRCHR
FAR char *ARCH_LIBCFUN(strrchr)(FAR const char *s, int c);
#endif

#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
extern void __asan_loadN(uintptr_t addr, size_t size);
#    endif
#    ifndef CONFIG_MM_KASAN_DISABLE_WRITES_CHECK
extern void __asan_storeN(uintptr_t addr, size_t size);
#    endif
#  endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_LIBC_ARCH_MEMCHR
#undef memchr
no_builtin("memchr")
FAR void *memchr(FAR const void *s, int c, size_t n)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)s, n);
#    endif
#  endif

  return ARCH_LIBCFUN(memchr)(s, c, n);
}
#endif

#ifdef CONFIG_LIBC_ARCH_MEMCPY
#undef memcpy
no_builtin("memcpy")
FAR void *memcpy(FAR void *dest, FAR const void *src, FAR size_t n)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_WRITES_CHECK
  __asan_storeN((uintptr_t)dest, n);
#    endif
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)src, n);
#    endif
#  endif
  return ARCH_LIBCFUN(memcpy)(dest, src, n);
}
#endif

#ifdef CONFIG_LIBC_ARCH_MEMCMP
#undef memcmp
no_builtin("memcmp")
int memcmp(FAR const void *s1, FAR const void *s2, size_t n)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)s1, n);
  __asan_loadN((uintptr_t)s2, n);
#   endif
#  endif
  return ARCH_LIBCFUN(memcmp)(s1, s2, n);
}
#endif

#ifdef CONFIG_LIBC_ARCH_MEMMOVE
FAR void *memmove(FAR void *dest, FAR const void *src, FAR size_t n)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_WRITES_CHECK
  __asan_storeN((uintptr_t)dest, n);
#    endif
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)src, n);
#    endif
#  endif
  return ARCH_LIBCFUN(memmove)(dest, src, n);
}
#endif

#ifdef CONFIG_LIBC_ARCH_MEMSET
#undef memset
no_builtin("memset")
FAR void *memset(FAR void *s, int c, FAR size_t n)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_WRITES_CHECK
  __asan_storeN((uintptr_t)s, n);
#    endif
#  endif
  return ARCH_LIBCFUN(memset)(s, c, n);
}
#endif

#ifdef CONFIG_LIBC_ARCH_STRCMP
#undef strcmp
no_builtin("strcmp")
int strcmp(FAR const char *s1, FAR const char *s2)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)s1, kasan_strlen(s1) + 1);
  __asan_loadN((uintptr_t)s2, kasan_strlen(s2) + 1);
#    endif
#  endif
  return ARCH_LIBCFUN(strcmp)(s1, s2);
}
#endif

#ifdef CONFIG_LIBC_ARCH_STRCPY
#undef strcpy
no_builtin("strcpy")
FAR char *strcpy(FAR char *dest, FAR const char *src)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_WRITES_CHECK
  __asan_storeN((uintptr_t)dest, kasan_strlen(src) + 1);
#    endif
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)src, kasan_strlen(src) + 1);
#    endif
#  endif
  return ARCH_LIBCFUN(strcpy)(dest, src);
}
#endif

#ifdef CONFIG_LIBC_ARCH_STRLEN
#undef strlen
no_builtin("strlen")
size_t strlen(FAR const char *s)
{
  size_t ret = ARCH_LIBCFUN(strlen)(s);
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)s, ret + 1);
  #  endif
#  endif
  return ret;
}
#endif

#ifdef CONFIG_LIBC_ARCH_STRNCPY
#undef strncpy
no_builtin("strncpy")
FAR char *strncpy(FAR char *dest, FAR const char *src, size_t n)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_WRITES_CHECK
  __asan_storeN((uintptr_t)dest, n);
#    endif
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)src, n);
#    endif
#endif
  return ARCH_LIBCFUN(strncpy)(dest, src, n);
}
#endif

#ifdef CONFIG_LIBC_ARCH_STRCHR
#undef strchr
no_builtin("strchr")
FAR char *strchr(FAR const char *s, int c)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)s, kasan_strlen(s) + 1);
#    endif
#  endif

  return ARCH_LIBCFUN(strchr)(s, c);
}
#endif

#ifdef CONFIG_LIBC_ARCH_STRCHRNUL
FAR char *strchrnul(FAR const char *s, int c)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)s, kasan_strlen(s) + 1);
#    endif
#  endif
  return ARCH_LIBCFUN(strchrnul)(s, c);
}
#endif

#ifdef CONFIG_LIBC_ARCH_STRNCMP
#undef strncmp
no_builtin("strncmp")
int strncmp(FAR const char *s1, FAR const char *s2, size_t n)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  size_t size_s1 = kasan_strnlen(s1, n);
  size_t size_s2 = kasan_strnlen(s2, n);
  size_t size;

  size = size_s1 < size_s2 ? size_s1 : size_s2;
  __asan_loadN((uintptr_t)s1, size);
  __asan_loadN((uintptr_t)s2, size);
#    endif
#  endif
  return ARCH_LIBCFUN(strncmp)(s1, s2, n);
}
#endif

#ifdef CONFIG_LIBC_ARCH_STRNLEN
size_t strnlen(FAR const char *s, size_t maxlen)
{
  size_t ret = ARCH_LIBCFUN(strnlen)(s, maxlen);
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)s, ret);
#    endif
#  endif

  return ret;
}
#endif

#ifdef CONFIG_LIBC_ARCH_STRRCHR
#undef strrchr
no_builtin("strrchr")
FAR char *strrchr(FAR const char *s, int c)
{
#  ifdef CONFIG_MM_KASAN_INSTRUMENT
#    ifndef CONFIG_MM_KASAN_DISABLE_READS_CHECK
  __asan_loadN((uintptr_t)s, kasan_strlen(s) + 1);
#    endif
#  endif
  return ARCH_LIBCFUN(strrchr)(s, c);
}
#endif
