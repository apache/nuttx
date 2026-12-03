/****************************************************************************
 * include/fcntl.h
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

#ifndef __INCLUDE_FCNTL_H
#define __INCLUDE_FCNTL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/types.h>
#include <limits.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Open flag settings for open() (and related APIs) */

/* The access mode flags (O_RDONLY/O_WRONLY/O_RDWR) use the same values
 * as Linux (0/1/2) so that the FUSE wire protocol and other cross-
 * platform interfaces work without conversion.  The remaining flags
 * are also aligned with Linux where possible.
 */

#define O_RDONLY     (0U << 0)       /* Open for read access (only) */
#define O_WRONLY     (1U << 0)       /* Open for write access (only) */
#define O_RDWR       (2U << 0)       /* Open for both read & write access */
#define O_ACCMODE    (3U << 0)       /* Mask for access mode */
#ifndef NUTTX_NO_EXTENSIONS          /* See nuttx/compiler.h */
#define O_TEXT       (1U << 5)       /* Open the file in text (translated) mode. */
#endif
#define O_CREAT      (1U << 6)       /* Create file/sem/mq object */
#define O_EXCL       (1U << 7)       /* Name must not exist when opened  */
#define O_NOCTTY     (1U << 8)       /* Don't assign a controlling terminal */
#define O_TRUNC      (1U << 9)       /* Delete contents */
#define O_APPEND     (1U << 10)      /* Keep contents, append to end */
#define O_NONBLOCK   (1U << 11)      /* Don't wait for data */
#define O_DSYNC      (1U << 12)      /* Synchronize data on write */
#define O_ASYNC      (1U << 13)      /* Enable signal-driven I/O */
#define O_DIRECT     (1U << 14)      /* Avoid caching, write directly to hardware */
#define O_LARGEFILE  (1U << 15)      /* Large File */

#if UINT_MAX > 0xffff
#  define O_DIRECTORY  (1U << 16)    /* Must be a directory */
#  define O_NOFOLLOW   (1U << 17)    /* Don't follow links */
#  define O_NOATIME    (1U << 18)    /* Don't update the file last access time */
#  define O_CLOEXEC    (1U << 19)    /* Close on execute */
#  define __O_SYNC     (1U << 20)    /* Synchronize file (data+metadata) */
#  define O_PATH       (1U << 21)    /* Obtain a path-only fd (no I/O) */
#  define __O_TMPFILE  (1U << 22)    /* Create an unnamed temporary file */
#  define O_TMPFILE    (__O_TMPFILE | O_DIRECTORY)
#else
/* With a 16-bit int, the oflags argument of open() holds bits 0-15 only.
 * The flags that the VFS and the C library act on use the free bits 2-4.
 * O_NOATIME is only a hint and O_SYNC falls back to O_DSYNC; O_PATH and
 * O_TMPFILE are not available.
 */

#  define O_DIRECTORY  (1U << 2)     /* Must be a directory */
#  define O_CLOEXEC    (1U << 3)     /* Close on execute */
#  define O_NOFOLLOW   (1U << 4)     /* Don't follow links */
#  define O_NOATIME    0             /* Not supported */
#  define __O_SYNC     0             /* Not supported: O_SYNC is O_DSYNC */
#endif

#define O_NDELAY     O_NONBLOCK                  /* Synonym for O_NONBLOCK */
#define O_SYNC       (__O_SYNC | O_DSYNC)        /* Synchronize output on write */
#if UINT_MAX > 0xffff
#define O_RSYNC      (1U << 23)                  /* Synchronize input on read */
#else
#define O_RSYNC      O_SYNC                      /* Not supported: no spare bit */
#endif
#ifndef NUTTX_NO_EXTENSIONS                      /* See nuttx/compiler.h */
#define O_BINARY     0                           /* Open the file in binary mode */
#endif

/* This is the highest bit number used in the open flags bitset.  Bits above
 * this bit number may be used within NuttX for other, internal purposes.
 */

#if UINT_MAX > 0xffff
#  define _O_MAXBIT   23
#else
#  define _O_MAXBIT   15
#endif

/* Synonyms historically used as F_SETFL flags (BSD). */

#define FNDELAY     O_NONBLOCK       /* Don't wait for data */
#define FNONBLOCK   O_NONBLOCK       /* Don't wait for data */
#define FAPPEND     O_APPEND         /* Keep contents, append to end */
#define FSYNC       O_SYNC           /* Synchronize output on write */
#define FRSYNC      O_RSYNC          /* Synchronize input on read */
#define FASYNC      O_ASYNC          /* No counterpart in NuttX */

/* FFCNTL is all the bits that may be set via fcntl. */

#define FFCNTL      (FNONBLOCK | FNDELAY | FAPPEND | FSYNC | FASYNC | FRSYNC)

/* fcntl() commands */

#define F_DUPFD         0  /* Duplicate a file descriptor */
#define F_GETFD         1  /* Read the file descriptor flags */
#define F_GETFL         2  /* Read the file status flags */
#define F_GETLEASE      3  /* Indicates what type of lease is held on fd (linux) */
#define F_GETLK         4  /* Check if we could place a lock */
#define F_GETOWN        5  /* Get the pid receiving SIGIO and SIGURG signals for fd */
#define F_GETSIG        6  /* Get the signal sent */
#define F_NOTIFY        7  /* Provide notification when directory referred to by fd changes (linux) */
#define F_SETFD         8  /* Set the file descriptor flags to value */
#define F_SETFL         9  /* Set the file status flags to the value */
#define F_SETLEASE      10 /* Set or remove file lease (linux) */
#define F_SETLK         11 /* Acquire or release a lock on range of bytes */
#define F_SETLKW        12 /* Like F_SETLK, but wait for lock to become available */
#define F_SETOWN        13 /* Set pid that will receive SIGIO and SIGURG signals for fd */
#define F_SETSIG        14 /* Set the signal to be sent */
#define F_GETPATH       15 /* Get the path of the file descriptor(BSD/macOS) */
#define F_ADD_SEALS     16 /* Add the bit-mask argument arg to the set of seals of the inode */
#define F_GET_SEALS     17 /* Get (as the function result) the current set of seals of the inode */
#define F_DUPFD_CLOEXEC 18 /* Duplicate file descriptor with close-on-exit set.  */
#define F_SETPIPE_SZ    19 /* Modify the capacity of the pipe to arg bytes, but not larger than CONFIG_DEV_PIPE_MAXSIZE */
#define F_GETPIPE_SZ    20 /* Return the capacity of the pipe */

/* For posix fcntl() and lockf() */

#define F_RDLCK     0  /* Take out a read lease */
#define F_WRLCK     1  /* Take out a write lease */
#define F_UNLCK     2  /* Remove a lease */

/* Operations for bsd flock(), also used by the kernel implementation */

#define LOCK_SH     1  /* Shared lock */
#define LOCK_EX     2  /* Exclusive lock */
#define LOCK_NB     4  /* Or'd with one of the above to prevent blocking */
#define LOCK_UN     8  /* Remove lock */

/* close-on-exec flag for F_GETFD and F_SETFD */

#define FD_CLOEXEC  1

/* The flag for openat, faccessat, ... */

#define AT_FDCWD              -100   /* Special value used to indicate openat should use the current
                                      * working directory.
                                      */
#define AT_SYMLINK_NOFOLLOW   0x0100 /* Do not follow symbolic links. */
#define AT_EACCESS            0x0200 /* Test access permitted for effective IDs, not real IDs. */
#define AT_REMOVEDIR          0x0200 /* Remove directory instead of unlinking file. */
#define AT_SYMLINK_FOLLOW     0x0400 /* Follow symbolic links. */
#define AT_NO_AUTOMOUNT       0x0800 /* Suppress terminal automount traversal */
#define AT_EMPTY_PATH         0x1000 /* Allow empty relative pathname */
#define AT_STATX_SYNC_AS_STAT 0x0000 /* Do whatever stat() does (default) */
#define AT_STATX_FORCE_SYNC   0x2000 /* Force attributes to be sync'd */
#define AT_STATX_DONT_SYNC    0x4000 /* Do not sync, accept stale values */
#define AT_STATX_SYNC_TYPE    0x6000 /* Mask for the sync type values */
#define AT_RECURSIVE          0x8000 /* Apply to the entire subtree */

/* These are the notifications that can be received from F_NOTIFY (linux) */

#define DN_ACCESS   0  /* A file was accessed */
#define DN_MODIFY   1  /* A file was modified */
#define DN_CREATE   2  /* A file was created */
#define DN_DELETE   3  /* A file was unlinked */
#define DN_RENAME   4  /* A file was renamed */
#define DN_ATTRIB   5  /* Attributes of a file were changed */

/* Types of seals */

#define F_SEAL_SEAL         0x0001 /* Prevent further seals from being set */
#define F_SEAL_SHRINK       0x0002 /* Prevent file from shrinking */
#define F_SEAL_GROW         0x0004 /* Prevent file from growing */
#define F_SEAL_WRITE        0x0008 /* Prevent writes */
#define F_SEAL_FUTURE_WRITE 0x0010 /* Prevent future writes while mapped */

/* fallocate() mode flag */

#define FALLOC_FL_KEEP_SIZE      0x01 /* Allocate without changing st_size */
#define FALLOC_FL_PUNCH_HOLE     0x02 /* De-allocate a range (unsupported) */
#define FALLOC_FL_COLLAPSE_RANGE 0x08 /* Remove a range (unsupported) */
#define FALLOC_FL_ZERO_RANGE     0x10 /* Zero a range (unsupported) */
#define FALLOC_FL_INSERT_RANGE   0x20 /* Insert a hole (unsupported) */
#define FALLOC_FL_UNSHARE_RANGE  0x40 /* Unshare blocks (unsupported) */

/* posix_fadvise() advice values */

#define POSIX_FADV_NORMAL        0 /* No further special treatment */
#define POSIX_FADV_RANDOM        1 /* Expect random page references */
#define POSIX_FADV_SEQUENTIAL    2 /* Expect sequential page references */
#define POSIX_FADV_WILLNEED      3 /* Will need these pages */
#define POSIX_FADV_DONTNEED      4 /* Don't need these pages */
#define POSIX_FADV_NOREUSE       5 /* Data will be accessed once */

#if defined(CONFIG_FS_LARGEFILE)
#  define F_GETLK64         F_GETLK
#  define F_SETLK64         F_SETLK
#  define F_SETLKW64        F_SETLKW

#  define flock64           flock
#  define open64            open
#  define openat64          openat
#  define creat64           creat
#  define fallocate64       fallocate
#  define posix_fadvise64   posix_fadvise
#  define posix_fallocate64 posix_fallocate
#endif

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

/* struct flock is the third argument for F_GETLK, F_SETLK and F_SETLKW */

struct flock
{
  int16_t l_type;    /* Type of lock: F_RDLCK, F_WRLCK, F_UNLCK */
  int16_t l_whence;  /* How to interpret l_start: SEEK_SET, SEEK_CUR, SEEK_END */
  off_t   l_start;   /* Starting offset for lock */
  off_t   l_len;     /* Number of bytes to lock */
  pid_t   l_pid;     /* PID of process blocking our lock (F_GETLK only) */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

/* POSIX-like File System Interfaces */

int creat(FAR const char *pathname, mode_t mode);
int open(FAR const char *path, int oflag, ...);
int openat(int dirfd, FAR const char *path, int oflag, ...);
int fcntl(int fd, int cmd, ...);

int fallocate(int fd, int mode, off_t offset, off_t len);
int posix_fadvise(int fd, off_t offset, off_t len, int advice);
int posix_fallocate(int fd, off_t offset, off_t len);

#if defined(__cplusplus)
}
#endif

#endif /* __INCLUDE_FCNTL_H */
