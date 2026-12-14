/****************************************************************************
 * fs/procfs/fs_procfssimple.c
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

#include <sys/param.h>

#include <debug.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <nuttx/nuttx.h>
#include <nuttx/atomic.h>
#include <nuttx/fs/procfs.h>
#include <nuttx/kmalloc.h>

#include "fs_heap.h"
#include "fs_procfs.h"

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct simple_file_s
{
  struct procfs_file_s base;   /* Base open file structure */
  struct procfs_entry_s entry; /* Entry information */
  FAR void *value;             /* Pointer to variable or priv data */
  procfs_read_t read;          /* Read callback */
  procfs_write_t write;        /* Write callback */
  FAR const char *fmt;         /* Output format */
  atomic_t refs;               /* SIMPLE_REF_ENTRY + SIMPLE_REF_FILE each */
  char path[1];                /* Copy of the entry path */
};

/* procfs_open() keeps the path of each open file in its procfs_file_s, so
 * the entry cannot be shared by the open files.
 */

struct simple_open_s
{
  struct procfs_file_s base;   /* Base open file structure */
  FAR struct simple_file_s *file;
};

#define SIMPLE_FILE(filep) \
  (((FAR struct simple_open_s *)(filep)->f_priv)->file)

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* An entry is referenced by its registration until procfs_remove() and by
 * each open file.  Keeping the registration in bit 0 lets the count also
 * tell whether the entry was removed.
 */

#define SIMPLE_REF_ENTRY 1
#define SIMPLE_REF_FILE  2

#define PROCFS_DEFINE_READ(name, type)                                   \
static ssize_t procfs_read_##name(FAR struct file *filep,                \
                                  FAR char *buffer, size_t buflen,       \
                                  FAR void *priv)                        \
{                                                                        \
  FAR struct simple_file_s *file = SIMPLE_FILE(filep);                   \
  char line[32];                                                         \
  size_t linesize;                                                       \
  off_t offset = filep->f_pos;                                           \
  ssize_t ret;                                                           \
  linesize = procfs_snprintf(line, sizeof(line), file->fmt,              \
                             *(FAR const type *)priv);                   \
  ret = procfs_memcpy(line, linesize, buffer, buflen, &offset);          \
  if (ret > 0)                                                           \
    {                                                                    \
      filep->f_pos += ret;                                               \
    }                                                                    \
                                                                         \
  return ret;                                                            \
}

#define PROCFS_DEFINE_WRITE(name, type)                                  \
static ssize_t procfs_write_##name(FAR struct file *filep,               \
                                   FAR const char *buffer,               \
                                   size_t buflen, FAR void *priv)        \
{                                                                        \
  unsigned long long val;                                                \
  int ret = proc_simple_parse(buffer, buflen, &val);                     \
  if (ret < 0)                                                           \
    {                                                                    \
      return ret;                                                        \
    }                                                                    \
                                                                         \
  *(FAR type *)priv = (type)val;                                         \
  return buflen;                                                         \
}

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int proc_simple_open(FAR struct file *filep, FAR const char *relpath,
                            int oflags, mode_t mode);
static int proc_simple_close(FAR struct file *filep);
static ssize_t proc_simple_read(FAR struct file *filep, FAR char *buffer,
                                size_t buflen);
static ssize_t proc_simple_write(FAR struct file *filep,
                                 FAR const char *buffer,
                                 size_t buflen);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct procfs_operations g_simple_operations =
{
  proc_simple_open,
  proc_simple_close,
  proc_simple_read,
  proc_simple_write,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: proc_simple_refresh_size
 ****************************************************************************/

static void proc_simple_refresh_size(FAR struct simple_file_s *file)
{
  struct simple_open_s tmpopen;
  struct file tmpfile;
  char buf[32];
  ssize_t len;

  if (file->read == NULL)
    {
      return;
    }

  memset(&tmpfile, 0, sizeof(tmpfile));
  tmpopen.file = file;
  tmpfile.f_priv = &tmpopen;
  len = file->read(&tmpfile, buf, sizeof(buf), file->value);
  if (len > 0)
    {
      file->entry.size = len;
    }
}

/****************************************************************************
 * Name: proc_simple_parse
 *
 * Description:
 *   Parse a number written to a simple entry.
 *
 ****************************************************************************/

static int proc_simple_parse(FAR const char *buffer, size_t buflen,
                             FAR unsigned long long *val)
{
  char tmp[24];
  FAR char *endptr;

  /* The write is not NUL-terminated */

  buflen = MIN(buflen, sizeof(tmp) - 1);
  memcpy(tmp, buffer, buflen);
  tmp[buflen] = '\0';

  *val = strtoull(tmp, &endptr, 0);
  return endptr == tmp ? -EINVAL : OK;
}

/****************************************************************************
 * Name: proc_simple_open
 ****************************************************************************/

static int proc_simple_open(FAR struct file *filep, FAR const char *relpath,
                            int oflags, mode_t mode)
{
  FAR struct procfs_entry_s *entry =
    (FAR struct procfs_entry_s *)filep->f_priv;
  FAR struct simple_file_s *file =
    container_of(entry, struct simple_file_s, entry);
  int ret = OK;

  /* An open racing with procfs_remove() can still succeed, but the file
   * then sees the entry as removed.
   */

  if ((atomic_read(&file->refs) & SIMPLE_REF_ENTRY) == 0)
    {
      ret = -ENOENT;
    }
  else if (((oflags & O_ACCMODE) != O_WRONLY &&
            (file->read == NULL || (file->entry.mode & 0444) == 0)) ||
           ((oflags & O_ACCMODE) != O_RDONLY &&
            (file->write == NULL || (file->entry.mode & 0222) == 0)))
    {
      ret = -EACCES;
    }
  else
    {
      FAR struct simple_open_s *open;

      open = (FAR struct simple_open_s *)fs_heap_zalloc(sizeof(*open));
      if (open == NULL)
        {
          ret = -ENOMEM;
        }
      else
        {
          atomic_add(&file->refs, SIMPLE_REF_FILE);
          open->file = file;
          filep->f_priv = open;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: proc_simple_close
 ****************************************************************************/

static int proc_simple_close(FAR struct file *filep)
{
  FAR struct simple_file_s *file = SIMPLE_FILE(filep);

  fs_heap_free(filep->f_priv);
  if (atomic_sub(&file->refs, SIMPLE_REF_FILE) == SIMPLE_REF_FILE)
    {
      fs_heap_free(file);
    }

  return OK;
}

/****************************************************************************
 * Name: proc_simple_read
 ****************************************************************************/

static ssize_t proc_simple_read(FAR struct file *filep, FAR char *buffer,
                                size_t buflen)
{
  FAR struct simple_file_s *entry;
  ssize_t ret;

  DEBUGASSERT(filep != NULL);

  if (buffer == NULL)
    {
      return -EINVAL;
    }

  entry = SIMPLE_FILE(filep);
  DEBUGASSERT(entry != NULL);

  /* The lock makes procfs_unregister() in procfs_remove() wait until the
   * read ends.
   */

  procfs_rlock();
  ret = (atomic_read(&entry->refs) & SIMPLE_REF_ENTRY) == 0 ? -ENODEV :
        entry->read(filep, buffer, buflen, entry->value);
  procfs_runlock();
  return ret;
}

/****************************************************************************
 * Name: proc_simple_write
 ****************************************************************************/

static ssize_t proc_simple_write(FAR struct file *filep,
                                 FAR const char *buffer,
                                 size_t buflen)
{
  FAR struct simple_file_s *entry;
  ssize_t ret;

  DEBUGASSERT(filep != NULL);

  if (buffer == NULL || buflen == 0)
    {
      return -EINVAL;
    }

  entry = SIMPLE_FILE(filep);
  DEBUGASSERT(entry != NULL);

  procfs_wlock();

  if ((atomic_read(&entry->refs) & SIMPLE_REF_ENTRY) == 0)
    {
      ret = -ENODEV;
    }
  else if (entry->write == NULL)
    {
      ret = -EACCES;
    }
  else
    {
      ret = entry->write(filep, buffer, buflen, entry->value);

      /* Update size after write so stat reflects the new value length */

      if (ret > 0)
        {
          proc_simple_refresh_size(entry);
        }
    }

  procfs_wunlock();
  return ret;
}

static ssize_t procfs_read_blob(FAR struct file *filep, FAR char *buffer,
                                size_t buflen, FAR void *priv)
{
  FAR struct simple_file_s *file = SIMPLE_FILE(filep);
  off_t offset = filep->f_pos;
  ssize_t ret;

  ret = procfs_memcpy(priv, file->entry.size, buffer, buflen, &offset);
  filep->f_pos += ret;
  return ret;
}

static ssize_t procfs_read_str(FAR struct file *filep, FAR char *buffer,
                               size_t buflen, FAR void *priv)
{
  FAR struct simple_file_s *file = SIMPLE_FILE(filep);
  off_t offset = filep->f_pos;

  procfs_sprintf(buffer, buflen, &offset, file->fmt,
                 (FAR const char *)priv);

  offset = offset < 0 ? -offset : 0;
  filep->f_pos += offset;
  return offset;
}

PROCFS_DEFINE_READ(uint8, uint8_t)
PROCFS_DEFINE_WRITE(uint8, uint8_t)
PROCFS_DEFINE_READ(uint16, uint16_t)
PROCFS_DEFINE_WRITE(uint16, uint16_t)
PROCFS_DEFINE_READ(uint32, uint32_t)
PROCFS_DEFINE_WRITE(uint32, uint32_t)
PROCFS_DEFINE_READ(uint64, uint64_t)
PROCFS_DEFINE_WRITE(uint64, uint64_t)
PROCFS_DEFINE_READ(ulong, unsigned long)
PROCFS_DEFINE_WRITE(ulong, unsigned long)
PROCFS_DEFINE_READ(size, size_t)
PROCFS_DEFINE_WRITE(size, size_t)
PROCFS_DEFINE_READ(bool, bool)
PROCFS_DEFINE_WRITE(bool, bool)

/****************************************************************************
 * Name: procfs_create_var
 ****************************************************************************/

static FAR struct procfs_entry_s *
procfs_create_var(FAR const char *path, mode_t mode, FAR void *value,
                  procfs_read_t read, procfs_write_t write,
                  FAR const char *fmt, size_t size)
{
  FAR struct simple_file_s *file;
  size_t len = strlen(path);
  int ret;

  file = (FAR struct simple_file_s *)
    fs_heap_zalloc(sizeof(*file) + len);
  if (file == NULL)
    {
      ferr("ERROR: Failed to allocate simple_file_s\n");
      return NULL;
    }

  memcpy(file->path, path, len + 1);
  atomic_set(&file->refs, SIMPLE_REF_ENTRY);
  file->value = value;
  file->read = read;
  file->write = write;
  file->fmt = fmt;
  file->entry.pathpattern = file->path;
  file->entry.type = PROCFS_FILE_TYPE;
  file->entry.mode = mode;
  file->entry.ops = &g_simple_operations;
  file->entry.size = size;

  /* Compute initial size from read callback so stat reports it */

  if (file->entry.size == 0)
    {
      proc_simple_refresh_size(file);
    }

  ret = procfs_register(&file->entry);
  if (ret < 0)
    {
      fs_heap_free(file);
      ferr("ERROR: Failed to create file\n");
      return NULL;
    }

  return &file->entry;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

FAR struct procfs_entry_s *
procfs_create_uint8(FAR const char *path, mode_t mode,
                    FAR uint8_t *value, FAR const char *fmt)
{
  if (fmt == NULL)
    {
      fmt = "%" PRIu8 "\n";
    }

  return procfs_create_var(path, mode, value, procfs_read_uint8,
                           procfs_write_uint8, fmt, 0);
}

FAR struct procfs_entry_s *
procfs_create_uint16(FAR const char *path, mode_t mode,
                     FAR uint16_t *value, FAR const char *fmt)
{
  if (fmt == NULL)
    {
      fmt = "%" PRIu16 "\n";
    }

  return procfs_create_var(path, mode, value, procfs_read_uint16,
                           procfs_write_uint16, fmt, 0);
}

FAR struct procfs_entry_s *
procfs_create_uint32(FAR const char *path, mode_t mode,
                     FAR uint32_t *value, FAR const char *fmt)
{
  if (fmt == NULL)
    {
      fmt = "%" PRIu32 "\n";
    }

  return procfs_create_var(path, mode, value, procfs_read_uint32,
                           procfs_write_uint32, fmt, 0);
}

FAR struct procfs_entry_s *
procfs_create_uint64(FAR const char *path, mode_t mode,
                     FAR uint64_t *value, FAR const char *fmt)
{
  if (fmt == NULL)
    {
      fmt = "%" PRIu64 "\n";
    }

  return procfs_create_var(path, mode, value, procfs_read_uint64,
                           procfs_write_uint64, fmt, 0);
}

FAR struct procfs_entry_s *
procfs_create_ulong(FAR const char *path, mode_t mode,
                    FAR unsigned long *value, FAR const char *fmt)
{
  if (fmt == NULL)
    {
      fmt = "%lu\n";
    }

  return procfs_create_var(path, mode, value, procfs_read_ulong,
                           procfs_write_ulong, fmt, 0);
}

FAR struct procfs_entry_s *
procfs_create_size(FAR const char *path, mode_t mode,
                   FAR size_t *value, FAR const char *fmt)
{
  if (fmt == NULL)
    {
      fmt = "%zu\n";
    }

  return procfs_create_var(path, mode, value, procfs_read_size,
                           procfs_write_size, fmt, 0);
}

FAR struct procfs_entry_s *
procfs_create_bool(FAR const char *path, mode_t mode,
                   FAR bool *value, FAR const char *fmt)
{
  if (fmt == NULL)
    {
      fmt = "%d\n";
    }

  return procfs_create_var(path, mode, value, procfs_read_bool,
                           procfs_write_bool, fmt, 0);
}

FAR struct procfs_entry_s *
procfs_create_str(FAR const char *path, mode_t mode, FAR const char *str,
                  FAR const char *fmt)
{
  int len;

  if (fmt == NULL)
    {
      fmt = "%s\n";
    }

  len = snprintf(NULL, 0, fmt, str);
  len = MIN(len, LINEBUF_SIZE - 1);
  return procfs_create_var(path, mode & ~0222, (FAR void *)str,
                           procfs_read_str, NULL, fmt, len > 0 ? len : 0);
}

FAR struct procfs_entry_s *
procfs_create_blob(FAR const char *path, mode_t mode,
                   FAR const void *data, size_t size)
{
  return procfs_create_var(path, mode & ~0222, (FAR void *)data,
                           procfs_read_blob, NULL, NULL, size);
}

FAR struct procfs_entry_s *
procfs_create_custom(FAR const char *path, mode_t mode,
                     procfs_read_t read, procfs_write_t write,
                     FAR void *priv)
{
  return procfs_create_var(path, mode, priv, read, write, NULL, 0);
}

void procfs_remove(FAR struct procfs_entry_s *entry)
{
  FAR struct simple_file_s *file;

  if (entry == NULL || entry->ops != &g_simple_operations)
    {
      return;
    }

  file = container_of(entry, struct simple_file_s, entry);

  /* Turn the registration into a file reference: later opens, reads and
   * writes fail, and a close cannot free the entry while it is listed.
   * procfs_unregister() takes the write lock, so it also waits for the
   * reads and writes in progress in proc_simple_read() and
   * proc_simple_write().
   */

  atomic_add(&file->refs, SIMPLE_REF_FILE - SIMPLE_REF_ENTRY);
  procfs_unregister(entry);
  if (atomic_sub(&file->refs, SIMPLE_REF_FILE) == SIMPLE_REF_FILE)
    {
      fs_heap_free(file);
    }
}
