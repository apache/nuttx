/****************************************************************************
 * include/stdio.h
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

#ifndef __INCLUDE_STDIO_H
#define __INCLUDE_STDIO_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <stdarg.h>
#include <time.h>
#include <limits.h>

#include <nuttx/mutex.h>
#include <nuttx/queue.h>

/* Kernel code, and every program of a flat or protected build, still sees
 * the file system types through stdio.h.  The programs of a kernel build
 * cannot use them, and do not see them.
 */

#if !defined(CONFIG_BUILD_KERNEL) || defined(__KERNEL__)
#  include <nuttx/fs/fs.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* File System Definitions **************************************************/

#define FILENAME_MAX PATH_MAX
#define FOPEN_MAX    STREAM_MAX

/* The (default) size of the I/O buffers */

#if defined(CONFIG_STDIO_BUFFER_SIZE) && CONFIG_STDIO_BUFFER_SIZE > 0
#  define BUFSIZ   CONFIG_STDIO_BUFFER_SIZE
#else
#  define BUFSIZ   64
#endif

/* The following three definitions are for ANSI C, used by setvbuf */

#define _IOFBF     0               /* Fully buffered */
#define _IOLBF     1               /* Line buffered */
#define _IONBF     2               /* Unbuffered */

/* Stream flags for the fs_flags field of in struct file_struct */

#define __FS_FLAG_EOF   (1u << 0) /* EOF detected by a read operation */
#define __FS_FLAG_ERROR (1u << 1) /* Error detected by any operation */
#define __FS_FLAG_LBF   (1u << 2) /* Line buffered */
#define __FS_FLAG_UBF   (1u << 3) /* Buffer allocated by caller of setvbuf */
#define __FS_FLAG_WIDE  (1u << 4) /* Wide orientation, see fwide() */
#define __FS_FLAG_BYTE  (1u << 5) /* Byte orientation, unless WIDE is set */

/* File system error values */

#define EOF        (-1)

/* The first three _iob entries are reserved for standard I/O */

#define stdin      lib_get_stream(0)
#define stdout     lib_get_stream(1)
#define stderr     lib_get_stream(2)

/* Path to the directory where temporary files can be created */

#ifndef CONFIG_LIBC_TMPDIR
#  define CONFIG_LIBC_TMPDIR "/tmp"
#endif

#define P_tmpdir   CONFIG_LIBC_TMPDIR

/* Maximum size of character array to hold tmpnam() output. */

#ifndef CONFIG_LIBC_MAX_TMPFILE
#  define CONFIG_LIBC_MAX_TMPFILE 32
#endif

#define L_tmpnam   CONFIG_LIBC_MAX_TMPFILE

/* Size of character array to hold ctermid() output: "/dev/console" */

#define L_ctermid  13

/* The maximum number of unique temporary file names that can be generated */

#define TMP_MAX 308915776

#if defined(CONFIG_FS_LARGEFILE)
#  define tmpfile64 tmpfile
#  define fopen64   fopen
#  define freopen64 freopen
#  define fseeko64  fseeko
#  define ftello64  ftello
#  define fgetpos64 fgetpos
#  define fsetpos64 fsetpos
#endif

#define setlinebuf(stream)   setvbuf(stream, NULL, _IOLBF, 0)

#define feof_unlocked(stream)     feof(stream)
#define ferror_unlocked(stream)   ferror(stream)
#define fileno_unlocked(stream)   fileno(stream)

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

/* Definitions for custom stream operations with fopencookie. The
 * implementation is as defined in Standard C library (libc). The only
 * difference is that we use off_t instead of off64_t. This means
 * off_t is int64_t if CONFIG_FS_LARGEFILE is defined and int32_t if not.
 *
 * These callbacks can either lead to custom functions if fopencookie is used
 * or to standard file system functions if not.
 */

typedef CODE ssize_t cookie_read_function_t(FAR void *cookie, FAR char *buf,
                                            size_t size);
typedef CODE ssize_t cookie_write_function_t(FAR void *cookie,
                                             FAR const char *buf,
                                             size_t size);
typedef CODE off_t cookie_seek_function_t(FAR void *cookie,
                                          FAR off_t *offset,
                                          int whence);
typedef CODE int cookie_close_function_t(FAR void *cookie);

typedef struct cookie_io_functions_t
{
  FAR cookie_read_function_t *read;
  FAR cookie_write_function_t *write;
  FAR cookie_seek_function_t *seek;
  FAR cookie_close_function_t *close;
} cookie_io_functions_t;

/* The following structure defines the list of files used for standard C I/O.
 * Note that NuttX can support the standard C APIs with or without buffering
 *
 * When buffering is used, the following describes the usage of the I/O
 * buffer.
 * The buffer can be used for reading or writing -- but not both at the same
 * time.
 * An fflush is implied between each change in direction of access.
 *
 * The field fs_bufread determines whether the buffer is being used for
 * reading or for writing as follows:
 *
 *              BUFFER
 *     +----------------------+ <- fs_bufstart Points to the beginning of
 *     |                      |    the buffer.
 *     | WR: Buffered data    |                WR: Start of buffered write
 *     |                      |                    data.
 *     | RD: Already read     |                RD: Start of already read
 *     |                      |                    data.
 *     +----------------------+
 *     | WR: Available buffer | <- fs_bufpos   Points to next byte:
 *     | RD: Read-ahead data  |                WR: End+1 of buffered write
 *     |                      |                    data.
 *     |                      |                RD: Points to next char to
 *     |                      |                    return
 *     +----------------------+
 *     | WR: Available        | <- fs_bufread  Top+1 of buffered read data
 *     | RD: Available        |                WR: bufstart buffer used for
 *     |                      |                    writing.
 *     |                      |                RD: Pointer to last buffered
 *     |                      |                    read char+1
 *     +----------------------+
 *                              <- fs_bufend   Points to the end of the
 *                                             buffer+1
 */

#ifdef CONFIG_FILE_STREAM
struct file_struct
{
  sq_entry_t              fs_entry;     /* Entry of file stream */
  rmutex_t                fs_lock;      /* Recursive lock */
  cookie_io_functions_t   fs_iofunc;    /* Callbacks to user / system functions */
  FAR void               *fs_cookie;    /* Pointer to file descriptor / cookie struct */
#ifndef CONFIG_STDIO_DISABLE_BUFFERING
  FAR char               *fs_bufstart;  /* Pointer to start of buffer */
  FAR char               *fs_bufend;    /* Pointer to 1 past end of buffer */
  FAR char               *fs_bufpos;    /* Current position in buffer */
  FAR char               *fs_bufread;   /* Pointer to 1 past last buffered read char. */
#  if CONFIG_STDIO_BUFFER_SIZE > 0
  char                    fs_buffer[CONFIG_STDIO_BUFFER_SIZE];
#  endif
#endif
  uint16_t                fs_oflags;    /* Open mode flags */
  uint8_t                 fs_flags;     /* Stream flags */
#if CONFIG_NUNGET_CHARS > 0
  uint8_t                 fs_nungotten; /* The number of characters buffered for ungetc */
  char                    fs_ungotten[CONFIG_NUNGET_CHARS];
#endif
};
#endif /* CONFIG_FILE_STREAM */

/* Streams.  __FILE_defined and __DEFINED_FILE say that FILE is declared,
 * as in glibc and musl: headers such as gmp.h test them before they
 * declare their functions with FILE parameters.
 */

#define __FILE_defined 1
#define __DEFINED_FILE 1
typedef struct file_struct FILE;

/****************************************************************************
 * Public Data
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* ANSI-like File System Interfaces */

/* The standard streams, see stdin, stdout and stderr above */

FAR FILE *lib_get_stream(int fd);

/* Operations on streams (FILE) */

void   clearerr(FAR FILE *);
void   clearerr_unlocked(FAR FILE *);
int    fclose(FAR FILE *);
int    fflush(FAR FILE *);
int    fflush_unlocked(FAR FILE *);
int    feof(FAR FILE *);
int    ferror(FAR FILE *);
int    fileno(FAR FILE *);
int    fgetc(FAR FILE *);
int    fgetc_unlocked(FAR FILE *);
int    fgetpos(FAR FILE *, FAR fpos_t *);
FAR char *fgets(FAR char *, int, FAR FILE *);
FAR char *fgets_unlocked(FAR char *, int, FAR FILE *);
FAR FILE *fopen(FAR const char *, FAR const char *) fopen_like;
int    fprintf(FAR FILE *, FAR const IPTR char *, ...)
       printf_like(2, 3);
int    fputc(int, FAR FILE *);
int    fputc_unlocked(int, FAR FILE *);
int    fputs(FAR const IPTR char *, FAR FILE *);
int    fputs_unlocked(FAR const IPTR char *, FAR FILE *);
size_t fread(FAR void *, size_t, size_t, FAR FILE *);
size_t fread_unlocked(FAR void *, size_t, size_t,
                      FAR FILE *);
FAR FILE *freopen(FAR const char *, FAR const char *,
                  FAR FILE *);
int    fscanf(FAR FILE *, FAR const IPTR char *, ...)
       scanf_like(2, 3);
int    fseek(FAR FILE *, long int, int);
int    fseeko(FAR FILE *, off_t, int);
int    fsetpos(FAR FILE *, FAR const fpos_t *);
long   ftell(FAR FILE *);
off_t  ftello(FAR FILE *);
size_t fwrite(FAR const void *, size_t, size_t, FAR FILE *);
size_t fwrite_unlocked(FAR const void *, size_t, size_t, FAR FILE *);
int     getc(FAR FILE *);
int     getc_unlocked(FAR FILE *);
int     getchar(void);
int     getchar_unlocked(void);
ssize_t getdelim(FAR char **, size_t *, int, FAR FILE *);
ssize_t getline(FAR char **, size_t *, FAR FILE *);
FAR char *gets(FAR char *);
FAR char *gets_s(FAR char *, rsize_t);
void   rewind(FAR FILE *);

void   setbuf(FAR FILE *, FAR char *);
int    setvbuf(FAR FILE *, FAR char *, int, size_t);
void   setbuffer(FAR FILE *, FAR char *, size_t);

int    ungetc(int, FAR FILE *);

void flockfile(FAR FILE *);
int ftrylockfile(FAR FILE *);
void funlockfile(FAR FILE *);

/* Operations on the stdout stream, buffers, paths,
 * and the whole printf-family
 */

void   perror(FAR const char *);
int    printf(FAR const IPTR char *, ...) printf_like(1, 2);
int    putc(int, FAR FILE *);
int    putc_unlocked(int, FAR FILE *);
int    putchar(int);
int    putchar_unlocked(int);
int    puts(FAR const IPTR char *);
int    rename(FAR const char *, FAR const char *);
int    renameat(int, FAR const char *,
                int, FAR const char *);
int    sprintf(FAR char *, FAR const IPTR char *, ...)
       printf_like(2, 3);
int    asprintf(FAR char **, FAR const IPTR char *, ...)
       printf_like(2, 3);
int    snprintf(FAR char *, size_t,
                FAR const IPTR char *, ...) printf_like(3, 4);
int    sscanf(FAR const char *, FAR const IPTR char *, ...)
       scanf_like(2, 3);

int    scanf(FAR const IPTR char *, ...) scanf_like(1, 2);
int    vasprintf(FAR char **, FAR const IPTR char *, va_list)
       printf_like(2, 0);
int    vfprintf(FAR FILE *, FAR const IPTR char *,
                va_list) printf_like(2, 0);
int    vfscanf(FAR FILE *, FAR const IPTR char *, va_list)
       scanf_like(2, 0);
int    vprintf(FAR const IPTR char *, va_list) printf_like(1, 0);
int    vscanf(FAR const IPTR char *, va_list) scanf_like(1, 0);
int    vsnprintf(FAR char *, size_t, FAR const IPTR char *,
                 va_list) printf_like(3, 0);
int    vsprintf(FAR char *, FAR const IPTR char *, va_list)
       printf_like(2, 0);
int    vsscanf(FAR const char *, FAR const IPTR char *, va_list)
       scanf_like(2, 0);

/* Operations on file descriptors including:
 *
 * POSIX-like File System Interfaces (fdopen), and
 * Extensions from the Open Group Technical Standard, 2006, Extended API Set
 *   Part 1 (dprintf and vdprintf)
 */

FAR FILE *fdopen(int, FAR const char *) fopen_like;
int    dprintf(int, FAR const IPTR char *, ...) printf_like(2, 3);
int    vdprintf(int, FAR const IPTR char *, va_list)
       printf_like(2, 0);

/* Custom stream operation fopencookie. */

FAR FILE *fopencookie(FAR void *, FAR const char *,
                      cookie_io_functions_t);

/* Memory buffer stream */

FAR FILE *fmemopen(FAR void *, size_t, FAR const char *);
FAR FILE *open_memstream(FAR char **, FAR size_t *);

/* Operations on paths */

FAR FILE *tmpfile(void) fopen_like;
FAR char *tmpnam(FAR char *);
FAR char *tempnam(FAR const char *, FAR const char *) malloc_like;
int       remove(FAR const char *);

/* Controlling terminal */

FAR char *ctermid(FAR char *s);

/* Shell operations.  libc has them when pipes, posix_spawn() and
 * waitpid() are enabled.
 */

#ifndef __KERNEL__
int pclose(FILE *);
FILE *popen(FAR const char *, FAR const char *) popen_like;
#else
#define asprintf(p, f, ...) nx_asprintf(p, f, ##__VA_ARGS__)
#define vasprintf(p, f, a)  nx_vasprintf(p, f, a)
#endif

int nx_asprintf(FAR char **, FAR const IPTR char *, ...)
    printf_like(2, 3);
int nx_vasprintf(FAR char **, FAR const IPTR char *, va_list)
    printf_like(2, 0);

#if CONFIG_FORTIFY_SOURCE > 0
fortify_function(fgets) FAR char *fgets(FAR char *s, int n, FAR FILE *stream)
{
  fortify_assert((size_t)n <= fortify_size(s, 0));
  return __real_fgets(s, n, stream);
}

fortify_function(fread) size_t fread(FAR void *ptr, size_t size,
                                     size_t n_items, FAR FILE *stream)
{
  fortify_assert(n_items == 0 || (n_items * size) / n_items == size);
  fortify_assert(n_items * size <= fortify_size(ptr, 0));
  return __real_fread(ptr, size, n_items, stream);
}

fortify_function(fwrite) size_t fwrite(FAR const void *ptr, size_t size,
                                       size_t n_items, FAR FILE *stream)
{
  fortify_assert(n_items == 0 || (n_items * size) / n_items == size);
  fortify_assert(n_items * size <= fortify_size(ptr, 0));
  return __real_fwrite(ptr, size, n_items, stream);
}

fortify_function(vsnprintf) int vsnprintf(FAR char *buf, size_t size,
                                          FAR const IPTR char *format,
                                          va_list ap)
{
  fortify_assert(size <= fortify_size(buf, 0));
  return __real_vsnprintf(buf, size, format, ap);
}

fortify_function(vsprintf) int vsprintf(FAR char *dest,
                                        FAR const IPTR char *src,
                                        va_list ap)
{
  int ret;

  ret = __real_vsprintf(dest, src, ap);
  fortify_assert(ret == -1 || (size_t)ret <= fortify_size(dest, 0));
  return ret;
}

#ifdef fortify_va_arg_pack
fortify_function(snprintf) int snprintf(FAR char *buf, size_t size,
                                        FAR const IPTR char *format, ...)
{
  fortify_assert(size <= fortify_size(buf, 0));
  return __real_snprintf(buf, size, format, fortify_va_arg_pack());
}

fortify_function(sprintf) int sprintf(FAR char *buf,
                                      FAR const IPTR char *fmt,
                                      ...)
{
  int ret;

  ret = __real_sprintf(buf, fmt, fortify_va_arg_pack());
  fortify_assert(ret == -1 || (size_t)ret <= fortify_size(buf, 0));
  return ret;
}
#endif
#endif

#if defined(__cplusplus)
}
#endif

#endif /* __INCLUDE_STDIO_H */
