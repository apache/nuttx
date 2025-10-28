/****************************************************************************
 * arch/xtensa/src/esp32s3/esp32s3_libc_stubs.c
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

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/time.h>
#include <sys/times.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <unistd.h>

#include <nuttx/compiler.h>
#include <nuttx/signal.h>
#include <nuttx/mutex.h>
#include <nuttx/lib/lib.h>
#include <nuttx/kmalloc.h>

#include "rom/esp32s3_libc_stubs.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ROM_MUTEX_MAGIC   0xbb10c433

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Forward declaration */

struct _reent;

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int _close_r(struct _reent *r, int fd)
{
  return nx_close(fd);
}

int _fstat_r(struct _reent *r, int fd, struct stat *statbuf)
{
  return nx_fstat(fd, statbuf);
}

int _getpid_r(struct _reent *r)
{
  return nxsched_getpid();
}

int _kill_r(struct _reent *r, int pid, int sig)
{
  return nxsig_kill(pid, sig);
}

int _link_r(struct _reent *r, const char *oldpath, const char *newpath)
{
  /* TODO */

  return 0;
}

int lseek_r(struct _reent *r, int fd, int offset, int whence)
{
  return nx_seek(fd, offset, whence);
}

int _open_r(struct _reent *r, const char *pathname, int flags, int mode)
{
  return nx_open(pathname, flags, mode);
}

int read_r(struct _reent *r, int fd, void *buf, int count)
{
  return nx_read(fd, buf, count);
}

int _rename_r(struct _reent *r, const char *oldpath, const char *newpath)
{
  return rename(oldpath, newpath);
}

void *_sbrk_r(struct _reent *r, ptrdiff_t increment)
{
  /* TODO: sbrk is only supported on Kernel mode */

  errno = -ENOMEM;
  return (void *)-1;
}

int _stat_r(struct _reent *r, const char *pathname, struct stat *statbuf)
{
  return nx_stat(pathname, statbuf, 1);
}

unsigned long _times_r(struct _reent *r, struct tms *buf)
{
  return times(buf);
}

int _unlink_r(struct _reent *r, const char *pathname)
{
  return nx_unlink(pathname);
}

int write_r(struct _reent *r, int fd, const void *buf, int count)
{
  return nx_write(fd, buf, count);
}

int _gettimeofday_r(struct _reent *r, struct timeval *tv, void *tz)
{
  return gettimeofday(tv, tz);
}

void *_malloc_r(struct _reent *r, size_t size)
{
  return lib_malloc(size);
}

void *_realloc_r(struct _reent *r, void *ptr, size_t size)
{
  return lib_realloc(ptr, size);
}

void *_calloc_r(struct _reent *r, size_t nmemb, size_t size)
{
  return lib_calloc(nmemb, size);
}

void _free_r(struct _reent *r, void *ptr)
{
  lib_free(ptr);
}

void _abort(void)
{
  abort();
}

void _raise_r(struct _reent *r)
{
  /* FIXME */
}

void _lock_init(_lock_t *lock)
{
  mutex_t *mutex = (mutex_t *)kmm_malloc(sizeof(mutex_t));

  nxmutex_init(mutex);

  *lock = (_lock_t)mutex;
}

void _lock_init_recursive(_lock_t *lock)
{
  rmutex_t *rmutex = (rmutex_t *)kmm_malloc(sizeof(rmutex_t));

  nxrmutex_init(rmutex);

  *lock = (_lock_t)rmutex;
}

void _lock_close(_lock_t *lock)
{
  mutex_t *mutex = (mutex_t *)(*lock);

  nxmutex_destroy(mutex);
  kmm_free(*lock);
  *lock = 0;
}

void _lock_close_recursive(_lock_t *lock)
{
  rmutex_t *rmutex = (rmutex_t *)(*lock);

  nxrmutex_destroy(rmutex);
  kmm_free(*lock);
  *lock = 0;
}

void _lock_acquire(_lock_t *lock)
{
  if ((*lock) == NULL)
    {
      mutex_t *mutex = (mutex_t *)kmm_malloc(sizeof(mutex_t));

      nxmutex_init(mutex);

      *lock = (_lock_t)mutex;
    }

  nxmutex_lock((mutex_t *)(*lock));
}

void _lock_acquire_recursive(_lock_t *lock)
{
  if ((*lock) == NULL)
    {
      rmutex_t *rmutex = (rmutex_t *)kmm_malloc(sizeof(rmutex_t));

      nxrmutex_init(rmutex);

      *lock = (_lock_t)rmutex;
    }

  nxrmutex_lock((rmutex_t *)(*lock));
}

int _lock_try_acquire(_lock_t *lock)
{
  if ((*lock) == NULL)
    {
      mutex_t *mutex = (mutex_t *)kmm_malloc(sizeof(mutex_t));

      nxmutex_init(mutex);

      *lock = (_lock_t)mutex;
    }

  return nxmutex_trylock((mutex_t *)(*lock));
}

int _lock_try_acquire_recursive(_lock_t *lock)
{
  if ((*lock) == NULL)
    {
      rmutex_t *rmutex = (rmutex_t *)kmm_malloc(sizeof(rmutex_t));

      nxrmutex_init(rmutex);

      *lock = (_lock_t)rmutex;
    }

  return nxrmutex_trylock((rmutex_t *)(*lock));
}

void _lock_release(_lock_t *lock)
{
  mutex_t *mutex = (mutex_t *)(*lock);

  nxmutex_unlock(mutex);
}

void _lock_release_recursive(_lock_t *lock)
{
  rmutex_t *rmutex = (rmutex_t *)(*lock);

  nxrmutex_unlock(rmutex);
}

void __retarget_lock_init(_lock_t *lock)
{
  _lock_init(lock);
}

void __retarget_lock_init_recursive(_lock_t *lock)
{
  _lock_init_recursive(lock);
}

void __retarget_lock_close(_lock_t lock)
{
  _lock_close(&lock);
}

void __retarget_lock_close_recursive(_lock_t lock)
{
  _lock_close_recursive(&lock);
}

void __retarget_lock_acquire(_lock_t lock)
{
  _lock_acquire(&lock);
}

void __retarget_lock_acquire_recursive(_lock_t lock)
{
  _lock_acquire_recursive(&lock);
}

int __retarget_lock_try_acquire(_lock_t lock)
{
  return _lock_try_acquire(&lock);
}

int __retarget_lock_try_acquire_recursive(_lock_t lock)
{
  return _lock_try_acquire_recursive(&lock);
}

void __retarget_lock_release(_lock_t lock)
{
  _lock_release(&lock);
}

void __retarget_lock_release_recursive(_lock_t lock)
{
  _lock_release_recursive(&lock);
}

struct _reent *__getreent(void)
{
  /* Newlib 3.3.0 in mask ROM places `int _errno` at offset 0 of
   * `struct _reent`.  ROM conversion routines (_strtol_r, _strtoul_r,
   * atoi, atol) only access r->_errno at offset 0, while _strdup_r,
   * _strndup_r, hmac_md5/hmac_md5_vector (via ROM malloc/free), and sbrk
   * pass the pointer opaquely to NuttX's _*_r stubs.
   *
   * The ROM stdio cluster in esp32s3.rom.newlib.ld (fflush, _fflush_r,
   * _fwalk, _fwalk_reent, __swbuf_r, __swbuf) does dereference r beyond
   * offset 0 (+4/+8/+12/+24/+216..+227), but is unreachable in NuttX:
   * NuttX's own fflush overrides the PROVIDE'd ROM fflush, and nothing
   * in NuttX or esp-hal-3rdparty references _fflush_r, _fwalk,
   * _fwalk_reent, __swbuf_r, or __swbuf (NuttX uses its own FILE stdio
   * and leaves __sinit = abort).
   *
   * Returning (struct _reent *)__errno() therefore routes ROM errno
   * writes directly into the calling task's per-thread NuttX errno
   * (tls_info_s.tl_errno, or g_errno before TLS init) with zero
   * per-task RAM overhead and full SMP/thread safety.
   */

  return (struct _reent *)__errno();
}

int _system_r(struct _reent *r, const char *command)
{
  /* TODO: Implement system() */

  return 0;
}

void noreturn_function __assert_func(const char *file, int line,
                                     const char *func, const char *expr)
{
  __assert(file, line, expr);
  code_unreachable();
}

void _cleanup_r(struct _reent *r)
{
}

/****************************************************************************
 * External Data
 ****************************************************************************/

/* Defined in esp32s3.rom.libc.ld (0x3fceffd0) */

extern struct _reent *_global_impure_ptr;

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Zero-initialized reentrancy buffer for ROM _global_impure_ptr.
 * Disassembly of esp32s3_rev0_rom.elf shows the ROM Newlib 3.3.0
 * struct _reent accesses _errno (+0), _stdin (+4), _stdout (+8),
 * _stderr (+12), __sdidinit (+24), and _glue (+216..+227: _next +216,
 * _niobs +220, _iobs +224 in _fwalk/_fwalk_reent) -- at least 228 bytes.
 * 64 words (256 bytes) covers the full measured layout with every field
 * zero so any walk via _global_impure_ptr sees an empty _glue chain
 * instead of dereferencing NULL or reading past the buffer.  ROM stdio
 * itself remains unsupported and unreferenced in NuttX.
 */

static uintptr_t g_rom_global_reent[64];

static const struct syscall_stub_table g_stub_table =
{
  .__getreent = &__getreent,
  ._malloc_r = &_malloc_r,
  ._free_r = &_free_r,
  ._realloc_r = &_realloc_r,
  ._calloc_r = &_calloc_r,
  ._abort = &_abort,
  ._system_r = &_system_r,
  ._rename_r = &_rename_r,
  ._times_r = &_times_r,
  ._gettimeofday_r = &_gettimeofday_r,
  ._raise_r = &_raise_r,
  ._unlink_r = &_unlink_r,
  ._link_r = &_link_r,
  ._stat_r = &_stat_r,
  ._fstat_r = &_fstat_r,
  ._sbrk_r = &_sbrk_r,
  ._getpid_r = &_getpid_r,
  ._kill_r = &_kill_r,
  ._exit_r = NULL,
  ._close_r = &_close_r,
  ._open_r = &_open_r,
  ._write_r = &write_r,
  ._lseek_r = &lseek_r,
  ._read_r = &read_r,
  ._retarget_lock_init = &__retarget_lock_init,
  ._retarget_lock_init_recursive = &__retarget_lock_init_recursive,
  ._retarget_lock_close = &__retarget_lock_close,
  ._retarget_lock_close_recursive = &__retarget_lock_close_recursive,
  ._retarget_lock_acquire = &__retarget_lock_acquire,
  ._retarget_lock_acquire_recursive = &__retarget_lock_acquire_recursive,
  ._retarget_lock_try_acquire = &__retarget_lock_try_acquire,
  ._retarget_lock_try_acquire_recursive =
    &__retarget_lock_try_acquire_recursive,
  ._retarget_lock_release = &__retarget_lock_release,
  ._retarget_lock_release_recursive = &__retarget_lock_release_recursive,
  ._printf_float = NULL,
  ._scanf_float = NULL,
  .__assert_func = &__assert_func,
  .__sinit = (void *)abort,
  ._cleanup_r = &_cleanup_r
};

/****************************************************************************
 * Name: esp_setup_syscall_table
 *
 * Description:
 *   Configure the syscall table used by the ROM code for calling C library
 *   functions.
 *   ROM code from Espressif's chips contains implementations of some of C
 *   library functions. Whenever a function in ROM needs to use a syscall,
 *   it calls a pointer to the corresponding syscall implementation defined
 *   in the syscall_stub_table struct.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   None.
 *
 ****************************************************************************/

void esp_setup_syscall_table(void)
{
  static_assert(sizeof(struct __lock) >= sizeof(mutex_t),
                "Invalid size of struct __lock");

  syscall_table_ptr = (struct syscall_stub_table *)&g_stub_table;
  _global_impure_ptr = (struct _reent *)g_rom_global_reent;

  /* Newlib 3.3.0 is used in ROM, built with _RETARGETABLE_LOCKING.
   * No access to lock variables for the purpose of ECO forward
   * compatibility, however we have an API to initialize lock variables used
   * in the ROM.
   */

  extern void esp_rom_newlib_init_common_mutexes(_lock_t, _lock_t);

  int magic_val = ROM_MUTEX_MAGIC;
  _lock_t magic_mutex = (_lock_t)&magic_val;

  esp_rom_newlib_init_common_mutexes(magic_mutex, magic_mutex);
}
