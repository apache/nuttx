/****************************************************************************
 * fs/v9fs/client.c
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
#include <fcntl.h>
#include <unistd.h>

#include <nuttx/semaphore.h>
#include <nuttx/kmalloc.h>
#include <nuttx/fs/fs.h>
#include <nuttx/lib/lib.h>

#include "client.h"
#include "fs_heap.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* 9P Magic Numbers */

#define V9FS_NOTAG             ((uint16_t)(~0))
#define V9FS_NOFID             ((uint32_t)(~0))
#define V9FS_HDRSZ             7          /* size[4] type[1] tag[2] */
#define V9FS_IOHDRSZ           24         /* Reserve enough space for
                                           * TWRITE/TREAD
                                           */
#define V9FS_READDIRHDRSZ      24         /* Reserve enough space for
                                           * READDIR
                                           */
#define V9FS_BIT8SZ            1          /* uint8  -> V9FS_BIT8SZ  */
#define V9FS_BIT16SZ           2          /* uint16 -> V9FS_BIT16SZ */
#define V9FS_BIT32SZ           4          /* uint32 -> V9FS_BIT32SZ */
#define V9FS_BIT64SZ           8          /* uint64 -> V9FS_BIT64SZ */
#define V9FS_DEFAULT_VERSION   "9P2000.L" /* Current implementations are
                                           * based on the "9P2000L"
                                           * protocol.
                                           */

/* 9P setattr valid bits */

#define V9FS_SETATTR_MODE      (1 << 0)
#define V9FS_SETATTR_UID       (1 << 1)
#define V9FS_SETATTR_GID       (1 << 2)
#define V9FS_SETATTR_SIZE      (1 << 3)
#define V9FS_SETATTR_ATIME     (1 << 4)
#define V9FS_SETATTR_MTIME     (1 << 5)
#define V9FS_SETATTR_CTIME     (1 << 6)
#define V9FS_SETATTR_ATIMESET  (1 << 7)
#define V9FS_SETATTR_MTIMESET  (1 << 8)

/* 9P2000.L open flags */

#define V9FS_RDONLY            00000000
#define V9FS_WRONLY            00000001
#define V9FS_RDWR              00000002
#define V9FS_CREATE            00000100
#define V9FS_EXCL              00000200
#define V9FS_NOCTTY            00000400
#define V9FS_TRUNC             00001000
#define V9FS_APPEND            00002000
#define V9FS_NONBLOCK          00004000
#define V9FS_DSYNC             00010000
#define V9FS_FASYNC            00020000
#define V9FS_DIRECT            00040000
#define V9FS_DIRECTORY         00200000
#define V9FS_NOFOLLOW          00400000
#define V9FS_NOATIME           01000000
#define V9FS_CLOEXEC           02000000
#define V9FS_SYNC              04000000

/* 9P2000.L stat flags */

#define V9FS_STATS_ALL         0x00003fff

/* 9P2000.L unlink flags */

/* 9P QID type bits */

#define V9FS_QTDIR             0x80       /* Directory */
#define V9FS_QTAPPEND          0x40       /* Append only */
#define V9FS_QTEXCL            0x20       /* Exclusive use */
#define V9FS_QTMOUNT           0x10       /* Mounted channel */
#define V9FS_QTAUTH            0x08       /* Authentication file */
#define V9FS_QTTMP             0x04       /* Temporary file */
#define V9FS_QTLINK            0x02       /* Symbolic link */
#define V9FS_QTHARDLINK        0x01       /* hard link */
#define V9FS_QTFILE            0x00       /* Regular file */

#define V9FS_REMOVEDIR         0x200

/* QID = uint8_t (type) + uint32_t (version) + uint64_t (path) */

#define V9FS_QIDSZ             (V9FS_BIT8SZ + V9FS_BIT32SZ + V9FS_BIT64SZ)

/****************************************************************************
 * Private Types
 ****************************************************************************/

enum v9fs_flags_e
{
  V9FS_TLERROR = 6,
  V9FS_RLERROR,
  V9FS_TSTATFS = 8,
  V9FS_RSTATFS,
  V9FS_TLOPEN = 12,
  V9FS_RLOPEN,
  V9FS_TLCREATE = 14,
  V9FS_RLCREATE,
  V9FS_TSYMLINK = 16,
  V9FS_RSYMLINK,
  V9FS_TRENAME = 20,
  V9FS_RRENAME,
  V9FS_TREADLINK = 22,
  V9FS_RREADLINK,
  V9FS_TGETATTR = 24,
  V9FS_RGETATTR,
  V9FS_TSETATTR = 26,
  V9FS_RSETATTR,
  V9FS_TREADDIR = 40,
  V9FS_RREADDIR,
  V9FS_TFSYNC = 50,
  V9FS_RFSYNC,
  V9FS_TLINK = 70,
  V9FS_RLINK,
  V9FS_TMKDIR = 72,
  V9FS_RMKDIR,
  V9FS_TRENAMEAT = 74,
  V9FS_RRENAMEAT,
  V9FS_TUNLINKAT = 76,
  V9FS_RUNLINKAT,
  V9FS_TVERSION = 100,
  V9FS_RVERSION,
  V9FS_TATTACH = 104,
  V9FS_RATTACH,
  V9FS_TERROR = 106,
  V9FS_RERROR,
  V9FS_TWALK = 110,
  V9FS_RWALK,
  V9FS_TREAD = 116,
  V9FS_RREAD,
  V9FS_TWRITE = 118,
  V9FS_RWRITE,
  V9FS_TCLUNK = 120,
  V9FS_RCLUNK,
  V9FS_TREMOVE = 122,
  V9FS_RREMOVE,
  V9FS_TSTAT = 124,
  V9FS_RSTAT,
  V9FS_TWSTAT = 126,
  V9FS_RWSTAT,
};

begin_packed_struct struct v9fs_qid_s
{
  uint8_t  type;
  uint32_t version;
  uint64_t path;
} end_packed_struct;

begin_packed_struct struct v9fs_header_s
{
  uint32_t size;
  uint8_t type;
  uint16_t tag;
} end_packed_struct;

begin_packed_struct struct v9fs_attach_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint32_t afid;
  uint8_t buffer[2 * (V9FS_BIT16SZ + NAME_MAX) + V9FS_BIT32SZ];
} end_packed_struct;

begin_packed_struct struct v9fs_rattach_s
{
  struct v9fs_header_s header;
  struct v9fs_qid_s qid;
} end_packed_struct;

begin_packed_struct struct v9fs_clunk_s
{
  struct v9fs_header_s header;
  uint32_t fid;
} end_packed_struct;

#define v9fs_remove_s v9fs_clunk_s

begin_packed_struct struct v9fs_version_s
{
  struct v9fs_header_s header;
  uint32_t msize;
  uint16_t version_len;
  char version[NAME_MAX];
} end_packed_struct;

begin_packed_struct struct v9fs_setattr_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint32_t valid;
  uint32_t mode;
  uint32_t uid;
  uint32_t gid;
  uint64_t size;
  uint64_t atime_sec;
  uint64_t atime_nsec;
  uint64_t mtime_sec;
  uint64_t mtime_nsec;
} end_packed_struct;

begin_packed_struct struct v9fs_mkdir_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint16_t name_len;
  uint8_t buffer[NAME_MAX + V9FS_BIT32SZ * 2];
} end_packed_struct;

#define v9fs_rmkdir_s v9fs_rattach_s

begin_packed_struct struct v9fs_unlink_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint16_t name_len;
  uint8_t buffer[NAME_MAX + V9FS_BIT32SZ];
} end_packed_struct;

begin_packed_struct struct v9fs_lerror_s
{
  struct v9fs_header_s header;
  uint32_t ecode;
} end_packed_struct;

begin_packed_struct struct v9fs_open_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint32_t flags;
} end_packed_struct;

begin_packed_struct struct v9fs_ropen_s
{
  struct v9fs_header_s header;
  struct v9fs_qid_s qid;
  uint32_t iounit;
} end_packed_struct;

begin_packed_struct struct v9fs_create_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint16_t name_len;
  uint8_t buffer[NAME_MAX + V9FS_BIT32SZ * 3];
} end_packed_struct;

#define v9fs_rcreate_s v9fs_ropen_s

begin_packed_struct struct v9fs_walk_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint32_t newfid;
  uint16_t nwname;
} end_packed_struct;

begin_packed_struct struct v9fs_rwalk_s
{
  struct v9fs_header_s header;
  uint16_t nwqid;
  struct v9fs_qid_s wqid[1];
} end_packed_struct;

begin_packed_struct struct v9fs_write_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint64_t offset;
  uint32_t count;
} end_packed_struct;

begin_packed_struct struct v9fs_rwrite_s
{
  struct v9fs_header_s header;
  uint32_t count;
} end_packed_struct;

#define v9fs_read_s v9fs_write_s
#define v9fs_rread_s v9fs_rwrite_s

#define v9fs_readdir_s v9fs_write_s
#define v9fs_rreaddir_s v9fs_rwrite_s

begin_packed_struct struct v9fs_fsync_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint32_t datasync;
} end_packed_struct;

begin_packed_struct struct v9fs_rename_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint32_t newfid;
  uint16_t name_len;
  uint8_t buffer[NAME_MAX];
} end_packed_struct;

begin_packed_struct struct v9fs_stat_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint64_t mask;
} end_packed_struct;

begin_packed_struct struct v9fs_rstat_s
{
  struct v9fs_header_s header;
  uint64_t valid;
  struct v9fs_qid_s qid;
  uint32_t mode;
  uint32_t uid;
  uint32_t gid;
  uint64_t nlink;
  uint64_t rdev;
  uint64_t size;
  uint64_t blksize;
  uint64_t blocks;
  uint64_t atime_sec;
  uint64_t atime_nsec;
  uint64_t mtime_sec;
  uint64_t mtime_nsec;
  uint64_t ctime_sec;
  uint64_t ctime_nsec;
  uint64_t btime_sec;
  uint64_t btime_nsec;
  uint64_t gen;
  uint64_t data_version;
} end_packed_struct;

#define v9fs_statfs_s v9fs_clunk_s

begin_packed_struct struct v9fs_rstatfs_s
{
  struct v9fs_header_s header;
  uint32_t type;    /* Type of file system (see below) */
  uint32_t bsize;   /* Optimal transfer block size */
  uint64_t blocks;  /* Total data blocks in file system */
  uint64_t bfree;   /* Free blocks in fs */
  uint64_t bavail;  /* Free blocks avail to non-superuser */
  uint64_t files;   /* Total file nodes in file system */
  uint64_t ffree;   /* Free file nodes in fs */
  uint64_t fsid;    /* File system id */
  uint32_t namelen; /* Maximum length of filenames */
} end_packed_struct;

begin_packed_struct struct v9fs_symlink_s
{
  struct v9fs_header_s header;
  uint32_t fid;
  uint16_t name_len;
  uint8_t buffer[NAME_MAX + V9FS_BIT16SZ + PATH_MAX + V9FS_BIT32SZ];
} end_packed_struct;

#define v9fs_rsymlink_s v9fs_rattach_s

begin_packed_struct struct v9fs_link_s
{
  struct v9fs_header_s header;
  uint32_t dfid;
  uint32_t fid;
  uint16_t name_len;
  uint8_t buffer[NAME_MAX];
} end_packed_struct;

begin_packed_struct struct v9fs_readlink_s
{
  struct v9fs_header_s header;
  uint32_t fid;
} end_packed_struct;

begin_packed_struct struct v9fs_rreadlink_s
{
  struct v9fs_header_s header;
  uint16_t target_len;
  uint8_t target[];
} end_packed_struct;

struct v9fs_map_s
{
  int original;
  int conversion;
};

struct v9fs_fid_s
{
  uint32_t iounit;
  uint32_t refcount;
  char relpath[1];
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: v9fs_qid_ino
 *
 * Description:
 *   Return the file serial number (st_ino, d_ino) for a qid path.  The
 *   qid path identifies the file on the server; it is folded into ino_t
 *   and never 0, because programs such as GNU make skip directory entries
 *   with d_ino 0.
 *
 ****************************************************************************/

static inline ino_t v9fs_qid_ino(uint64_t path)
{
  ino_t ino = (ino_t)(path ^ (path >> 32));

  return ino != 0 ? ino : 1;
}

/****************************************************************************
 * v9fs_get_tagid
 ****************************************************************************/

static inline uint16_t v9fs_get_tagid(FAR struct v9fs_client_s *client)
{
  uint16_t tag;

  nxmutex_lock(&client->lock);
  tag = client->tag_id;
  client->tag_id++;
  if (client->tag_id == V9FS_NOTAG)
    {
      /* Bypassing V9FS_NOTAG */

      client->tag_id = 1;
    }

  nxmutex_unlock(&client->lock);
  return tag;
}

/****************************************************************************
 * v9fs_map_setattr_flags
 ****************************************************************************/

static uint32_t v9fs_map_setattr_flags(int flags)
{
  uint32_t rflags = 0;
  size_t i;
  static const struct v9fs_map_s flags_map[] =
    {
      { CH_STAT_MODE,  V9FS_SETATTR_MODE },
      { CH_STAT_UID,   V9FS_SETATTR_UID },
      { CH_STAT_GID,   V9FS_SETATTR_GID },
      { CH_STAT_SIZE,  V9FS_SETATTR_SIZE },
      { CH_STAT_ATIME, V9FS_SETATTR_ATIME | V9FS_SETATTR_ATIMESET },
      { CH_STAT_MTIME, V9FS_SETATTR_MTIME | V9FS_SETATTR_MTIMESET },
    };

  for (i = 0; i < nitems(flags_map); i++)
    {
      if (flags & flags_map[i].original)
        {
          rflags |= flags_map[i].conversion;
        }
    }

  return rflags;
}

/****************************************************************************
 * v9fs_map_open_flags
 ****************************************************************************/

static uint32_t v9fs_map_open_flags(int flags)
{
  uint32_t rflags = 0;
  size_t i;
  static const struct v9fs_map_s flags_map[] =
    {
      { O_CREAT,     V9FS_CREATE },
      { O_NOCTTY,    V9FS_NOCTTY },
      { O_TRUNC,     V9FS_TRUNC},
      { O_APPEND,    V9FS_APPEND },
      { O_NONBLOCK,  V9FS_NONBLOCK },
      { O_DSYNC,     V9FS_DSYNC },
      { FASYNC,      V9FS_FASYNC },
      { O_DIRECT,    V9FS_DIRECT },
      { O_DIRECTORY, V9FS_DIRECTORY },
      { O_NOFOLLOW,  V9FS_NOFOLLOW },
      { O_NOATIME,   V9FS_NOATIME },
      { O_CLOEXEC,   V9FS_CLOEXEC },
      { O_EXCL,      V9FS_EXCL },
      { O_SYNC,      V9FS_SYNC},
    };

  switch (flags & 3)
    {
      case O_RDONLY:
        rflags |= V9FS_RDONLY;
        break;

      case O_WRONLY:
        rflags |= V9FS_WRONLY;
        break;

      case O_RDWR:
        rflags |= V9FS_RDWR;
        break;
    }

  for (i = 0; i < nitems(flags_map); i++)
    {
      if (flags & flags_map[i].original)
        {
          rflags |= flags_map[i].conversion;
        }
    }

  return rflags;
}

/****************************************************************************
 * v9fs_fid_create
 ****************************************************************************/

static int v9fs_fid_create(FAR struct v9fs_client_s *client,
                           FAR const char *relpath)
{
  FAR struct v9fs_fid_s *fid;
  unsigned long id;
  size_t len;
  int ret;

  len = strlen(relpath);
  fid = fs_heap_zalloc(sizeof(struct v9fs_fid_s) + len);
  if (fid == NULL)
    {
      return -ENOMEM;
    }

  fid->refcount = 1;
  nxmutex_lock(&client->lock);
  ret = idr_alloc(client->fids, fid, 0, INT_MAX, &id);
  nxmutex_unlock(&client->lock);
  if (ret >= 0)
    {
      memcpy(fid->relpath, relpath, len + 1);
      return (int)id;
    }

  /* Failed to initialize fid */

  fs_heap_free(fid);
  return ret;
}

/****************************************************************************
 * v9fs_fid_destroy
 ****************************************************************************/

static void v9fs_fid_destroy(FAR struct v9fs_client_s *client,
                             uint32_t fid)
{
  FAR struct v9fs_fid_s *fidp;

  nxmutex_lock(&client->lock);
  fidp = idr_find(client->fids, fid);
  if (fidp == NULL)
    {
      nxmutex_unlock(&client->lock);
      return;
    }

  idr_remove(client->fids, fid);
  nxmutex_unlock(&client->lock);
  fs_heap_free(fidp);
}

/****************************************************************************
 * v9fs_client_rpc
 ****************************************************************************/

static int v9fs_client_rpc(FAR struct v9fs_transport_s *transport,
                           FAR struct iovec *wiov, size_t wcount,
                           FAR struct iovec *riov, size_t rcount,
                           uint16_t tag)
{
  struct v9fs_payload_s payload;
  int ret;

  nxsem_init(&payload.resp, 0, 0);
  payload.wiov = wiov;
  payload.riov = riov;
  payload.wcount = wcount;
  payload.rcount = rcount;
  payload.tag = tag;
  payload.ret = -EIO;

  ret = v9fs_transport_request(transport, &payload);
  if (ret < 0)
    {
      nxsem_destroy(&payload.resp);
      return ret;
    }

  /* The transport writes the reply into payload and into the buffers of
   * the caller, all on the stack: wait for it even if a signal wakes this
   * thread.
   */

  nxsem_wait_uninterruptible(&payload.resp);

  nxsem_destroy(&payload.resp);

  return payload.ret;
}

/****************************************************************************
 * v9fs_client_clunk
 ****************************************************************************/

static int v9fs_client_clunk(FAR struct v9fs_client_s *client,
                             uint32_t fid)
{
  struct v9fs_clunk_s request;
  struct v9fs_lerror_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  int ret;

  /* size[4] Tclunk tag[2] fid[4]
   * size[4] Rclunk tag[2]
   */

  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ;
  request.header.type = V9FS_TCLUNK;
  request.header.tag = v9fs_get_tagid(client);
  request.fid = fid;

  /* A free buffer is reserved at the time of receipt to handle whether
   * there is an error number message
   */

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;

  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);

  /* Even if the clunk returns an error, the fid is no longer valid for
   * the server, so we need to remove the fid on the client side.
   */

  v9fs_fid_destroy(client, fid);
  return ret;
}

/****************************************************************************
 * v9fs_client_attach
 ****************************************************************************/

static int v9fs_client_attach(FAR struct v9fs_client_s *client, uint32_t fid,
                              FAR const char *uname, FAR const char *aname,
                              uint32_t uid)
{
  struct v9fs_attach_s request;
  struct v9fs_rattach_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  uint16_t uname_len = strlen(uname);
  uint16_t aname_len = strlen(aname);
  off_t offset = 0;
  uint32_t newfid;
  int ret;

  /* size[4] Tattach tag[2] fid[4] afid[4] uname[s] aname[s] n_uname[4]
   * size[4] Rattach tag[2] qid[13]
   */

  ret = v9fs_fid_create(client, "");
  if (ret < 0)
    {
      return ret;
    }

  newfid = ret;
  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 3 + V9FS_BIT16SZ * 2 +
                        uname_len + aname_len;
  request.header.type = V9FS_TATTACH;
  request.header.tag = v9fs_get_tagid(client);
  request.fid = newfid;
  request.afid = fid;

  memcpy(&request.buffer[offset], &uname_len, V9FS_BIT16SZ);
  offset += V9FS_BIT16SZ;
  memcpy(&request.buffer[offset], uname, uname_len);
  offset += uname_len;
  memcpy(&request.buffer[offset], &aname_len, V9FS_BIT16SZ);
  offset += V9FS_BIT16SZ;
  memcpy(&request.buffer[offset], aname, aname_len);
  offset += aname_len;
  memcpy(&request.buffer[offset], &uid, V9FS_BIT32SZ);

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ * 3 + V9FS_BIT16SZ * 2 +
                    uname_len + aname_len;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_QIDSZ;

  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);
  if (ret < 0)
    {
      v9fs_fid_destroy(client, newfid);
      return ret;
    }

  return newfid;
}

/****************************************************************************
 * v9fs_client_version
 ****************************************************************************/

static int v9fs_client_version(FAR struct v9fs_client_s *client)
{
  struct v9fs_version_s request;
  struct v9fs_version_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  int len = strlen(V9FS_DEFAULT_VERSION);
  int ret;

  /* size[4] Tversion tag[2] msize[4] version[s]
   * size[4] Rversion tag[2] msize[4] version[s]
   */

  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT16SZ + len;
  request.header.type = V9FS_TVERSION;
  request.header.tag = V9FS_NOTAG;
  request.msize = client->msize;
  request.version_len = len;
  memcpy(request.version, V9FS_DEFAULT_VERSION, len);

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT16SZ + len;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT16SZ + len;

  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);
  if (ret < 0)
    {
      return ret;
    }

  if (memcmp(response.version, V9FS_DEFAULT_VERSION, len))
    {
      return -EREMOTEIO;
    }

  if (response.msize < client->msize)
    {
      client->msize = response.msize;
    }

  return 0;
}

/****************************************************************************
 * v9fs_client_root
 *
 * Description:
 *   Return the root fid of the effective user of the caller.  The server
 *   gives new files the user of the fid that creates them, so each user
 *   attaches with its own uid when it first uses the mount.
 *
 ****************************************************************************/

static int v9fs_client_root(FAR struct v9fs_client_s *client)
{
#ifdef CONFIG_SCHED_USER_IDENTITY
  FAR struct v9fs_root_s *root;
  FAR struct v9fs_root_s *entry;
  uid_t uid = geteuid();
  int ret;

  if (uid == client->root_uid)
    {
      return client->root_fid;
    }

  nxmutex_lock(&client->lock);
  for (root = client->roots; root != NULL; root = root->next)
    {
      if (root->uid == uid)
        {
          nxmutex_unlock(&client->lock);
          return root->fid;
        }
    }

  nxmutex_unlock(&client->lock);

  entry = fs_heap_malloc(sizeof(struct v9fs_root_s));
  if (entry == NULL)
    {
      return -ENOMEM;
    }

  ret = v9fs_client_attach(client, V9FS_NOFID, client->uname,
                           client->aname, uid);
  if (ret < 0)
    {
      fs_heap_free(entry);
      return ret;
    }

  entry->uid = uid;
  entry->fid = ret;

  /* Another thread of the same user can attach at the same time */

  nxmutex_lock(&client->lock);
  for (root = client->roots; root != NULL; root = root->next)
    {
      if (root->uid == uid)
        {
          break;
        }
    }

  if (root == NULL)
    {
      entry->next = client->roots;
      client->roots = entry;
      nxmutex_unlock(&client->lock);
      return entry->fid;
    }

  nxmutex_unlock(&client->lock);
  v9fs_client_clunk(client, entry->fid);
  fs_heap_free(entry);
  return root->fid;
#else
  return client->root_fid;
#endif
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * v9fs_client_statfs
 ****************************************************************************/

int v9fs_client_statfs(FAR struct v9fs_client_s *client,
                       FAR struct statfs *buf)
{
  struct v9fs_statfs_s request;
  struct v9fs_rstatfs_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  int ret;

  /* size[4] Tstatfs tag[2] fid[4]
   * size[4] Rstatfs tag[2] type[4] bsize[4] blocks[8] bfree[8] bavail[8]
   *                        files[8] ffree[8] fsid[8] namelen[4]
   */

  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ;
  request.header.type = V9FS_TSTATFS;
  request.header.tag = v9fs_get_tagid(client);
  request.fid = client->root_fid;

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;
  riov[0].iov_base = &response;
  riov[0].iov_len = sizeof(response);

  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);
  if (ret < 0)
    {
      return ret;
    }

  buf->f_bsize   = response.bsize;
  buf->f_blocks  = response.blocks;
  buf->f_bfree   = response.bfree;
  buf->f_bavail  = response.bavail;
  buf->f_files   = response.files;
  buf->f_ffree   = response.ffree;
  buf->f_namelen = response.namelen;
  buf->f_type    = V9FS_MAGIC;

  return 0;
}

/****************************************************************************
 * v9fs_client_stat
 ****************************************************************************/

int v9fs_client_stat(FAR struct v9fs_client_s *client, uint32_t fid,
                     FAR struct stat *buf)
{
  struct v9fs_stat_s request;
  struct v9fs_rstat_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  int ret;

  /* size[4] Tgetattr tag[2] fid[4] request_mask[8]
   * size[4] Rgetattr tag[2] valid[8] qid[13] mode[4] uid[4] gid[4] nlink[8]
   *         rdev[8] size[8] blksize[8] blocks[8]
   *         atime_sec[8] atime_nsec[8] mtime_sec[8] mtime_nsec[8]
   *         ctime_sec[8] ctime_nsec[8] btime_sec[8] btime_nsec[8]
   *         gen[8] data_version[8]
   */

  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT64SZ;
  request.header.type = V9FS_TGETATTR;
  request.header.tag = v9fs_get_tagid(client);
  request.fid = fid;
  request.mask = V9FS_STATS_ALL;

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT64SZ;
  riov[0].iov_base = &response;
  riov[0].iov_len = sizeof(response);

  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);
  if (ret < 0)
    {
      return ret;
    }

  buf->st_ino   = v9fs_qid_ino(response.qid.path);
  buf->st_mode  = response.mode;
  buf->st_uid   = response.uid;
  buf->st_gid   = response.gid;
  buf->st_nlink = response.nlink;
  buf->st_rdev  = response.rdev;
  buf->st_size  = response.size;
  buf->st_blksize = response.blksize;
  buf->st_blocks  = response.blocks;
  buf->st_atim.tv_sec  = response.atime_sec;
  buf->st_atim.tv_nsec = response.atime_nsec;
  buf->st_mtim.tv_sec  = response.mtime_sec;
  buf->st_mtim.tv_nsec = response.mtime_nsec;
  buf->st_ctim.tv_sec = response.ctime_sec;
  buf->st_ctim.tv_nsec = response.ctime_nsec;

  return 0;
}

/****************************************************************************
 * v9fs_client_getsize
 ****************************************************************************/

off_t v9fs_client_getsize(FAR struct v9fs_client_s *client, uint32_t fid)
{
  struct stat buf;
  int ret;

  ret = v9fs_client_stat(client, fid, &buf);
  if (ret < 0)
    {
      return ret;
    }

  return buf.st_size;
}

/****************************************************************************
 * v9fs_client_chstat
 ****************************************************************************/

int v9fs_client_chstat(FAR struct v9fs_client_s *client, uint32_t fid,
                       FAR const struct stat *buf, int flags)
{
  struct v9fs_setattr_s request;
  struct v9fs_lerror_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  struct stat st;
  int ret;

  /* A server can store the mode as it is (QEMU security_model=mapped-xattr),
   * so keep the file type in it.
   */

  st.st_mode = 0;
  if ((flags & CH_STAT_MODE) != 0)
    {
      ret = v9fs_client_stat(client, fid, &st);
      if (ret < 0)
        {
          return ret;
        }
    }

  /* size[4] Tsetattr tag[2] fid[4] valid[4] mode[4] uid[4] gid[4] size[8]
   *                  atime_sec[8] atime_nsec[8] mtime_sec[8] mtime_nsec[8]
   * size[4] Rsetattr tag[2]
   */

  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 5 + V9FS_BIT64SZ * 5;
  request.header.type = V9FS_TSETATTR;
  request.header.tag = v9fs_get_tagid(client);

  request.fid = fid;
  request.valid = v9fs_map_setattr_flags(flags);
  request.mode = (st.st_mode & S_IFMT) | (buf->st_mode & 07777);
  request.uid = buf->st_uid;
  request.gid = buf->st_gid;
  request.size = buf->st_size;
  request.atime_sec = buf->st_atim.tv_sec;
  request.atime_nsec = buf->st_atim.tv_nsec;
  request.mtime_sec = buf->st_mtim.tv_sec;
  request.mtime_nsec = buf->st_mtim.tv_nsec;

  /* A free buffer is reserved at the time of receipt to handle whether
   * there is an error number message
   */

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ * 5 + V9FS_BIT64SZ * 5;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;

  return v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                         request.header.tag);
}

/****************************************************************************
 * v9fs_client_read
 ****************************************************************************/

ssize_t v9fs_client_read(FAR struct v9fs_client_s *client, uint32_t fid,
                         FAR void *buffer, off_t offset, size_t buflen)
{
  FAR char *bufptr = (FAR char *)buffer;
  FAR struct v9fs_fid_s *fidp;
  struct v9fs_read_s request;
  struct v9fs_rread_s response;
  struct iovec wiov[1];
  struct iovec riov[2];
  size_t nread = 0;
  int ret = 0;

  /* size[4] Tread tag[2] fid[4] offset[8] count[4]
   * size[4] Rread tag[2] count[4] data[count]
   */

  fidp = idr_find(client->fids, fid);
  if (fidp == NULL)
    {
      return -ENOENT;
    }

  while (buflen > 0)
    {
      request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT64SZ +
                            V9FS_BIT32SZ;
      request.header.type = V9FS_TREAD;
      request.header.tag = v9fs_get_tagid(client);
      request.fid = fid;
      request.offset = offset;
      request.count = buflen > fidp->iounit ? fidp->iounit : buflen;

      wiov[0].iov_base = &request;
      wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT64SZ +
                        V9FS_BIT32SZ;
      riov[0].iov_base = &response;
      riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;
      riov[1].iov_base = bufptr;
      riov[1].iov_len = request.count;

      ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 2,
                            request.header.tag);
      if (ret < 0)
        {
          break;
        }

      if (response.count == 0)
        {
          break;
        }

      nread += response.count;
      offset += response.count;
      bufptr += response.count;
      buflen -= response.count;

      /* Fewer bytes than asked: the end of the file.  Another request
       * would only return 0.
       */

      if (response.count < request.count)
        {
          break;
        }
    }

  return nread ? nread : ret;
}

/****************************************************************************
 * v9fs_client_readdir
 ****************************************************************************/

ssize_t v9fs_client_readdir(FAR struct v9fs_client_s *client, uint32_t fid,
                            FAR void *buffer, off_t offset, size_t buflen)
{
  FAR struct v9fs_fid_s *fidp;
  struct v9fs_readdir_s request;
  struct v9fs_rreaddir_s response;
  struct iovec wiov[1];
  struct iovec riov[2];
  int ret;

  /* size[4] Treaddir tag[2] fid[4] offset[8] count[4]
   * size[4] Rreaddir tag[2] count[4] data[count]
   */

  fidp = idr_find(client->fids, fid);
  if (fidp == NULL)
    {
      return -ENOENT;
    }

  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT64SZ +
                        V9FS_BIT32SZ;
  request.header.type = V9FS_TREADDIR;
  request.header.tag = v9fs_get_tagid(client);
  request.fid = fid;
  request.offset = offset;
  request.count = buflen > fidp->iounit ? fidp->iounit : buflen;

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT64SZ + V9FS_BIT32SZ;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;
  riov[1].iov_base = buffer;
  riov[1].iov_len = request.count;

  /* A server can fail a Treaddir when a name of the directory goes away
   * while it reads the directory (QEMU since 10.0 gets the attributes of
   * each name).  No removal through this mount runs at the same time.
   */

  down_read(&client->dirlock);
  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 2,
                        request.header.tag);
  up_read(&client->dirlock);
  if (ret < 0)
    {
      return ret;
    }

  return response.count;
}

/****************************************************************************
 * v9fs_client_convertdir
 ****************************************************************************/

ssize_t v9fs_client_convertdir(FAR const uint8_t *buffer, size_t bufsize,
                               off_t head, FAR off_t *offset,
                               FAR struct dirent *entry)
{
  uint64_t qidpath;
  uint64_t off;
  uint16_t name_len;
  off_t next = head;

  /* Ensure there is enough data for the fixed parts
   * (qid, offset, type, name_len)
   */

  if (bufsize - head < V9FS_QIDSZ + V9FS_BIT64SZ + V9FS_BIT8SZ +
                       V9FS_BIT16SZ)
    {
      return -EIO;
    }

  /* The qid part (13 Bytes): type, version, then the path that identifies
   * the file.
   */

  memcpy(&qidpath, buffer + next + V9FS_BIT8SZ + V9FS_BIT32SZ,
         sizeof(uint64_t));
  entry->d_ino = v9fs_qid_ino(qidpath);
  next += V9FS_QIDSZ;

  /* Read the offset (8 bytes) */

  memcpy(&off, buffer + next, sizeof(uint64_t));
  next += sizeof(uint64_t);

  /* Read the type (1 byte) */

  memcpy(&entry->d_type, buffer + next, sizeof(uint8_t));
  next += sizeof(uint8_t);

  /* Read the name_len (2 bytes) */

  memcpy(&name_len, buffer + next, sizeof(uint16_t));
  next += sizeof(uint16_t);

  /* Ensure there is enough data for the name */

  if (bufsize - next < name_len)
    {
      return -EIO;
    }

  /* Copy the file name to entry->d_name and null-terminate it.
   * If the name exceeds NAME_MAX, skip this entry silently.
   */

  if (name_len > NAME_MAX)
    {
      entry->d_name[0] = '\0';
    }
  else
    {
      memcpy(entry->d_name, buffer + next, name_len);
      entry->d_name[name_len] = '\0';
    }

  next += name_len;
  *offset = off;

  return next - head;
}

/****************************************************************************
 * v9fs_client_write
 ****************************************************************************/

ssize_t v9fs_client_write(FAR struct v9fs_client_s *client, uint32_t fid,
                          FAR const void *buffer, off_t offset,
                          size_t buflen)
{
  FAR const char *bufptr = (FAR const char *)buffer;
  FAR struct v9fs_fid_s *fidp;
  struct v9fs_write_s request;
  struct v9fs_rwrite_s response;
  struct iovec wiov[2];
  struct iovec riov[1];
  size_t nwrite = 0;
  int ret = 0;

  /* size[4] Twrite tag[2] fid[4] offset[8] count[4] data[count]
   * size[4] Rwrite tag[2] count[4]
   */

  fidp = idr_find(client->fids, fid);
  if (fidp == NULL)
    {
      return -ENOENT;
    }

  while (buflen > 0)
    {
      request.count = buflen > fidp->iounit ? fidp->iounit : buflen;
      request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT64SZ +
                            V9FS_BIT32SZ + request.count;
      request.header.type = V9FS_TWRITE;
      request.header.tag = v9fs_get_tagid(client);
      request.fid = fid;
      request.offset = offset;

      wiov[0].iov_base = &request;
      wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ + V9FS_BIT64SZ +
                        V9FS_BIT32SZ;
      wiov[1].iov_base = (FAR void *)bufptr;
      wiov[1].iov_len = request.count;
      riov[0].iov_base = &response;
      riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;

      ret = v9fs_client_rpc(client->transport, wiov, 2, riov, 1,
                            request.header.tag);
      if (ret < 0)
        {
          break;
        }

      nwrite += response.count;
      offset += response.count;
      bufptr += response.count;
      buflen -= response.count;
    }

  return nwrite ? nwrite : ret;
}

/****************************************************************************
 * v9fs_client_fsync
 ****************************************************************************/

int v9fs_client_fsync(FAR struct v9fs_client_s *client, uint32_t fid)
{
  struct v9fs_fsync_s request;
  struct v9fs_lerror_s response;
  struct iovec wiov[1];
  struct iovec riov[1];

  /* size[4] Tfsync tag[2] fid[4] datasync[4]
   * size[4] Rfsync tag[2]
   * 0x01 - Sync data only
   * 0x00 - Complete update data (including timestamps and permissions)
   */

  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 2;
  request.header.type = V9FS_TFSYNC;
  request.header.tag = v9fs_get_tagid(client);
  request.fid = fid;
  request.datasync = 0;

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ * 2;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;

  return v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                         request.header.tag);
}

/****************************************************************************
 * v9fs_client_rename
 ****************************************************************************/

int v9fs_client_rename(FAR struct v9fs_client_s *client, uint32_t fid,
                       uint32_t newfid, FAR const char *name)
{
  struct v9fs_rename_s request;
  struct v9fs_lerror_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  int ret;

  /* size[4] Trename tag[2] fid[4] dfid[4] name[s]
   * size[4] Rrename tag[2]
   */

  request.name_len = strlen(name);
  request.fid = fid;
  request.newfid = newfid;
  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 2 + V9FS_BIT16SZ +
                         request.name_len;
  request.header.type = V9FS_TRENAME;
  request.header.tag = v9fs_get_tagid(client);
  memcpy(&request.buffer, name, request.name_len);

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ * 2 + V9FS_BIT16SZ +
                    request.name_len;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;

  down_write(&client->dirlock);
  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);
  up_write(&client->dirlock);
  return ret;
}

/****************************************************************************
 * v9fs_client_remove
 ****************************************************************************/

int v9fs_client_remove(FAR struct v9fs_client_s *client, uint32_t fid)
{
  struct v9fs_remove_s request;
  struct v9fs_lerror_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  int ret;

  /* size[4] Tremove tag[2] fid[4]
   * size[4] Rremove tag[2]
   */

  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ;
  request.header.type = V9FS_TREMOVE;
  request.header.tag = v9fs_get_tagid(client);
  request.fid = fid;

  /* A free buffer is reserved at the time of receipt to handle whether
   * there is an error number message
   */

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;

  down_write(&client->dirlock);
  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);
  up_write(&client->dirlock);
  return ret;
}

/****************************************************************************
 * v9fs_client_unlink
 ****************************************************************************/

int v9fs_client_unlink(FAR struct v9fs_client_s *client, uint32_t fid,
                       FAR const char *name, bool isdir)
{
  struct v9fs_unlink_s request;
  struct v9fs_lerror_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  int flags = isdir ? V9FS_REMOVEDIR : 0;
  int ret;

  /* size[4] Tunlinkat tag[2] dirfd[4] name[s] flags[4]
   * size[4] Runlinkat tag[2]
   */

  request.name_len = strlen(name);
  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 2 + V9FS_BIT16SZ +
                        request.name_len;
  request.header.type = V9FS_TUNLINKAT;
  request.header.tag = v9fs_get_tagid(client);
  request.fid = fid;
  memcpy(&request.buffer, name, request.name_len);
  memcpy(&request.buffer[request.name_len], &flags, V9FS_BIT32SZ);

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ * 2 + V9FS_BIT16SZ +
                    request.name_len;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;

  down_write(&client->dirlock);
  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);
  up_write(&client->dirlock);
  return ret;
}

/****************************************************************************
 * v9fs_client_mkdir
 ****************************************************************************/

int v9fs_client_mkdir(FAR struct v9fs_client_s *client, uint32_t fid,
                      FAR const char *name, int mode)
{
  struct v9fs_mkdir_s request;
  struct v9fs_rmkdir_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  uint32_t gid = getegid();
  off_t offset = 0;

  /* size[4] Tmkdir tag[2] dfid[4] name[s] mode[4] gid[4]
   * size[4] Rmkdir tag[2] qid[13]
   */

  request.fid = fid;
  request.name_len = strlen(name);
  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 3 + V9FS_BIT16SZ +
                        request.name_len;
  request.header.type = V9FS_TMKDIR;
  request.header.tag = v9fs_get_tagid(client);
  memcpy(&request.buffer[offset], name, request.name_len);
  offset += request.name_len;
  memcpy(&request.buffer[offset], &mode, V9FS_BIT32SZ);
  offset += V9FS_BIT32SZ;
  memcpy(&request.buffer[offset], &gid, V9FS_BIT32SZ);

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ * 3 + V9FS_BIT16SZ +
                    request.name_len;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_QIDSZ;

  return v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                         request.header.tag);
}

/****************************************************************************
 * v9fs_client_create
 ****************************************************************************/

int v9fs_client_create(FAR struct v9fs_client_s *client, uint32_t fid,
                       FAR const char *name, int oflags, int mode)
{
  FAR struct v9fs_fid_s *fidp;
  struct v9fs_create_s request;
  struct v9fs_rcreate_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  uint32_t flags = v9fs_map_open_flags(oflags);
  uint32_t gid = getegid();
  off_t offset = 0;
  int ret;

  /* size[4] Tlcreate tag[2] fid[4] name[s] flags[4] mode[4] gid[4]
   * size[4] Rlcreate tag[2] qid[13] iounit[4]
   */

  fidp = idr_find(client->fids, fid);
  if (fidp == NULL)
    {
      return -ENOENT;
    }

  request.fid = fid;
  request.name_len = strlen(name);
  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 4 + V9FS_BIT16SZ +
                        request.name_len;
  request.header.type = V9FS_TLCREATE;
  request.header.tag = v9fs_get_tagid(client);
  memcpy(&request.buffer[offset], name, request.name_len);
  offset += request.name_len;
  memcpy(&request.buffer[offset], &flags, V9FS_BIT32SZ);
  offset += V9FS_BIT32SZ;
  memcpy(&request.buffer[offset], &mode, V9FS_BIT32SZ);
  offset += V9FS_BIT32SZ;
  memcpy(&request.buffer[offset], &gid, V9FS_BIT32SZ);

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ * 4 + V9FS_BIT16SZ +
                    request.name_len;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_QIDSZ + V9FS_BIT32SZ;

  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);
  if (ret < 0)
    {
      return ret;
    }

  fidp->iounit = response.iounit;
  if (!fidp->iounit || fidp->iounit > client->msize - V9FS_IOHDRSZ)
    {
      fidp->iounit = client->msize - V9FS_IOHDRSZ;
    }

  return 0;
}

/****************************************************************************
 * v9fs_client_open
 ****************************************************************************/

int v9fs_client_open(FAR struct v9fs_client_s *client,
                     uint32_t fid, int oflags)
{
  FAR struct v9fs_fid_s *fidp;
  struct v9fs_open_s request;
  struct v9fs_ropen_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  int ret;

  /* size[4] Tlopen tag[2] fid[4] flags[4]
   * size[4] Rlopen tag[2] qid[13] iounit[4]
   */

  fidp = idr_find(client->fids, fid);
  if (fidp == NULL)
    {
      return -ENOENT;
    }

  request.fid = fid;
  request.flags = v9fs_map_open_flags(oflags);
  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 2;
  request.header.type = V9FS_TLOPEN;
  request.header.tag = v9fs_get_tagid(client);

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ * 2;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_QIDSZ + V9FS_BIT32SZ;

  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);
  if (ret < 0)
    {
      return ret;
    }

  fidp->iounit = response.iounit;
  if (!fidp->iounit || fidp->iounit > client->msize - V9FS_IOHDRSZ)
    {
      fidp->iounit = client->msize - V9FS_IOHDRSZ;
    }

  /* Return 1 for a directory: the caller must not read it as a file */

  return (response.qid.type & V9FS_QTDIR) != 0 ? 1 : 0;
}

/****************************************************************************
 * v9fs_client_getname
 ****************************************************************************/

int v9fs_client_getname(FAR struct v9fs_client_s *client, uint32_t fid,
                        FAR char *path)
{
  FAR struct v9fs_fid_s *fidp;

  nxmutex_lock(&client->lock);
  fidp = idr_find(client->fids, fid);
  if (fidp == NULL)
    {
      nxmutex_unlock(&client->lock);
      return -ENOENT;
    }

  strlcat(path, fidp->relpath, PATH_MAX);
  nxmutex_unlock(&client->lock);
  return 0;
}

#ifdef CONFIG_FS_LINKS
/****************************************************************************
 * v9fs_is_last_qid_symlink
 ****************************************************************************/

static inline bool
v9fs_is_last_qid_symlink(FAR struct v9fs_rwalk_s *response,
                         FAR char *response_payload)
{
  FAR struct v9fs_qid_s *qids = (FAR struct v9fs_qid_s *)response_payload;

  if (response->nwqid == 1)
    {
      return (response->wqid[0].type & V9FS_QTLINK) != 0;
    }

  if (response->nwqid > 1)
    {
      return (qids[response->nwqid - 2].type & V9FS_QTLINK) != 0;
    }

  return false;
}

/****************************************************************************
 * v9fs_build_path_to_component
 ****************************************************************************/

static int v9fs_build_path_to_component(FAR const char *path,
                                        int target_comp,
                                        FAR char *out_path,
                                        size_t out_size)
{
  FAR const char *start = path;
  FAR const char *end;
  FAR char *dest = out_path;
  size_t remaining = out_size;
  int comp_idx = 0;
  size_t len;

  while (comp_idx < target_comp && *start != '\0')
    {
      while (*start == '/')
        {
          start++;
        }

      end = strchr(start, '/');
      if (end == NULL)
        {
          /* Last component - copy remaining path */

          len = strlen(start);
          if (len >= remaining)
            {
              return -ENAMETOOLONG;
            }

          memcpy(dest, start, len);
          dest[len] = '\0';
          return 0;
        }

      /* Copy component */

      len = end - start;
      if (len >= remaining - 1)
        {
          return -ENAMETOOLONG;
        }

      memcpy(dest, start, len);
      dest += len;
      remaining -= len;
      comp_idx++;

      /* Add separator only if not the last component */

      if (comp_idx < target_comp)
        {
          *dest++ = '/';
          remaining--;
        }

      start = end + 1;
    }

  *dest = '\0';
  return 0;
}
#endif

/****************************************************************************
 * v9fs_client_walk_impl
 ****************************************************************************/

static int v9fs_client_walk_impl(FAR struct v9fs_client_s *client,
                                 uint32_t root, FAR const char *path,
                                 FAR const char **childname,
                                 FAR struct v9fs_rwalk_s *response,
                                 FAR char *response_payload,
                                 FAR uint16_t *nwname_out)
{
  struct v9fs_walk_s request;
  FAR char *request_payload;
  FAR const char *start;
  FAR const char *end;
  struct iovec wiov[2];
  struct iovec riov[2];
  uint16_t nwname = 0;
  uint32_t newfid = V9FS_NOFID;
  size_t total_len = 0;
  size_t offset = 0;
  size_t name_len;
  int ret;

  /* size[4] Twalk tag[2] fid[4] newfid[4] nwname[2] nwname*(wname[s])
   * size[4] Rwalk tag[2] nwqid[2] nwqid*(wqid[13])
   */

  /* Parse path info, We need to skip parsing the root path */

  start = path;
  while (*start != '\0')
    {
      end = strchr(start, '/');
      if (end == NULL)
        {
          if (childname == NULL)
            {
              nwname++;
              total_len += strlen(start);
            }

          break;
        }
      else if (end != start)
        {
          nwname++;
          total_len += end - start;
        }

      start = end + 1;
    }

  if (nwname_out != NULL)
    {
      *nwname_out = nwname;
    }

  /* Request = sizeof(struct v9fs_walk_s) + nwname * sizeof(uint16_t) +
   *           total_len
   * Response = sizeof(struct v9fs_rwalk_s) + V9FS_QIDSZ * (nwname + 1)
   * When PATH_MAX = 255, we support a maximum recursive depth of
   * (255 - 7 - 2) / 13 = 18 layers, PATH MAX size affects recursion depth
   */

  total_len += V9FS_BIT16SZ * nwname;
  if (total_len > PATH_MAX || nwname * V9FS_QIDSZ > PATH_MAX)
    {
      return -ENAMETOOLONG;
    }

  request_payload = lib_get_pathbuffer();
  if (request_payload == NULL)
    {
      return -ENOMEM;
    }

  ret = v9fs_fid_create(client, path);
  if (ret < 0)
    {
      goto err;
    }

  newfid = ret;
  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 2 + V9FS_BIT16SZ +
                        total_len;
  request.header.type = V9FS_TWALK;
  request.header.tag = v9fs_get_tagid(client);
  request.fid = root;
  request.newfid = newfid;
  request.nwname = nwname;
  start = path;
  while (*start != '\0')
    {
      end = strchr(start, '/');
      if (end == start)
        {
          start++;
          continue;
        }

      if (end == NULL)
        {
          if (childname != NULL)
            {
              *childname = start;
              break;
            }

          name_len = strlen(start);
          end = start + name_len - 1;
        }
      else
        {
          name_len = end - start;
        }

      memcpy(&request_payload[offset], &name_len, sizeof(uint16_t));
      offset += sizeof(uint16_t);
      memcpy(&request_payload[offset], start, name_len);
      offset += name_len;
      start = end + 1;
    }

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ * 2 + V9FS_BIT16SZ;
  wiov[1].iov_base = request_payload;
  wiov[1].iov_len = total_len;
  riov[0].iov_base = response;
  riov[0].iov_len = sizeof(*response);
  riov[1].iov_base = response_payload;

  /* First qid is in response.wqid[0], remaining (nwname-1) qids in
   * response_payload
   */

  riov[1].iov_len = V9FS_QIDSZ * (nwname - 1);

  ret = v9fs_client_rpc(client->transport, wiov, total_len ? 2 : 1,
                        riov, nwname > 1 ? 2 : 1, request.header.tag);
  if (ret < 0)
    {
      v9fs_fid_destroy(client, newfid);
      goto err;
    }

  /* Per 9P protocol specification:
   * - nwqid is either nwname (full success) or the index of the first
   *   elementwise walk that failed
   * - nwqid cannot be zero unless nwname is zero
   * - Only if nwqid == nwname will newfid be affected; otherwise newfid
   *   should be unaffected (destroyed on client side)
   *
   * Walk results:
   * 1. nwqid == nwname: fully successful, newfid represents the target file
   * 2. 0 < nwqid < nwname: partial success, walk stopped (possibly at
   *    symlink or non-existent path), newfid should be destroyed
   */

  if (response->nwqid != nwname)
    {
      ret = -ENOENT;
      v9fs_fid_destroy(client, newfid);
    }

err:
  lib_put_pathbuffer(request_payload);
  return ret < 0 ? ret : newfid;
}

/****************************************************************************
 * v9fs_client_walk_internal
 ****************************************************************************/

static int v9fs_client_walk_internal(FAR struct v9fs_client_s *client,
                                     uint32_t root, FAR const char *path,
                                     FAR const char **childname,
                                     bool nofollow,
                                     int symloop_count)
{
  struct v9fs_rwalk_s response;
  FAR char *response_payload;
  uint16_t nwname;
  int fid;
  int ret;
#ifdef CONFIG_FS_LINKS
  FAR char *symlink_path = NULL;
  FAR const char *name = NULL;
  FAR char *readlink_buf;
  FAR char *new_path;
  bool is_symlink;

  if (symloop_count >= SYMLOOP_MAX)
    {
      return -ELOOP;
    }
#endif

  response_payload = lib_get_pathbuffer();
  if (response_payload == NULL)
    {
      return -ENOMEM;
    }

  ret = fid = v9fs_client_walk_impl(client, root, path, childname,
                                    &response, response_payload, &nwname);

#ifdef CONFIG_FS_LINKS
  /* Handle walk failure that might be caused by symlink */

  if (ret < 0)
    {
      /* Case 1: Partial walk failed (ENOENT), check if stopped at symlink */

      if (ret == -ENOENT && response.header.type == V9FS_RWALK &&
          v9fs_is_last_qid_symlink(&response, response_payload))
        {
          symlink_path = lib_get_pathbuffer();
          if (symlink_path == NULL)
            {
              ret = -ENOMEM;
              goto errout_with_response;
            }

          ret = v9fs_build_path_to_component(path, response.nwqid,
                                             symlink_path, PATH_MAX);
          if (ret < 0)
            {
              goto errout_with_symlink;
            }

          fid = v9fs_client_walk_impl(client, root, symlink_path, NULL,
                                      &response, response_payload,
                                      NULL);
          if (fid < 0)
            {
              ret = fid;
              goto errout_with_symlink;
            }
        }

      /* Case 2: ENOTDIR - some servers (e.g., qemu 6.2.0) return lerror
       * instead of rwalk even on partial success. Any component could be
       * a symlink, so we need to walk each component to find it.
       */

      else if (ret == -ENOTDIR)
        {
          FAR const char *start = path;
          FAR const char *end;
          int comp_count = 0;
          int comp_idx;

          /* Count path components */

          while (*start != '\0')
            {
              while (*start == '/')
                {
                  start++;
                }

              if (*start == '\0')
                {
                  break;
                }

              comp_count++;
              end = strchr(start, '/');
              if (end == NULL)
                {
                  break;
                }

              start = end + 1;
            }

          symlink_path = lib_get_pathbuffer();
          if (symlink_path == NULL)
            {
              ret = -ENOMEM;
              goto errout_with_response;
            }

          /* Try walking each component to find the symlink */

          for (comp_idx = 1; comp_idx <= comp_count; comp_idx++)
            {
              ret = v9fs_build_path_to_component(path, comp_idx,
                                                 symlink_path, PATH_MAX);
              if (ret < 0)
                {
                  goto errout_with_symlink;
                }

              fid = v9fs_client_walk_impl(client, root, symlink_path,
                                          NULL, &response,
                                          response_payload, NULL);
              if (fid < 0)
                {
                  /* Walk failed, no point trying longer paths */

                  break;
                }

              /* Check if this component is a symlink */

              if (v9fs_is_last_qid_symlink(&response, response_payload))
                {
                  /* Found the symlink, process it */

                  break;
                }

              /* Not a symlink, clean up and try next component */

              v9fs_fid_put(client, fid);
              fid = -1;
            }

          if (fid < 0)
            {
              /* No symlink found, return the original ENOTDIR error */

              ret = -ENOTDIR;
              goto errout_with_symlink;
            }
        }

      /* Case 3: Other errors */

      else
        {
          goto errout_with_response;
        }
    }

  /* Check if we need to follow a symlink */

  is_symlink = v9fs_is_last_qid_symlink(&response, response_payload);

  if (is_symlink &&
      (response.nwqid < nwname || childname != NULL || !nofollow))
    {
      FAR const char *start = path;
      FAR const char *end;
      int comp_idx = 0;

      readlink_buf = lib_get_pathbuffer();
      if (readlink_buf == NULL)
        {
          ret = -ENOMEM;
          goto errout_with_fid;
        }

      new_path = lib_get_pathbuffer();
      if (new_path == NULL)
        {
          ret = -ENOMEM;
          goto errout_with_readlink;
        }

      ret = v9fs_client_readlink(client, fid, readlink_buf, PATH_MAX - 1);
      if (ret < 0)
        {
          goto errout_with_newpath;
        }

      readlink_buf[ret] = '\0';

      /* Only relative symlinks are supported */

      if (readlink_buf[0] == '/')
        {
          ret = -ENOTSUP;
          goto errout_with_newpath;
        }

      /* Find the end of symlink component in original path */

      while (comp_idx < response.nwqid - 1 && *start != '\0')
        {
          end = strchr(start, '/');
          if (end != start)
            {
              comp_idx++;
            }

          if (end == NULL)
            {
              break;
            }

          start = end + 1;
        }

      while (*start == '/')
        {
          start++;
        }

      end = strchr(start, '/');
      if (end == NULL)
        {
          end = start + strlen(start);
        }

      /* Construct: prefix + symlink_target + suffix */

      snprintf(new_path, PATH_MAX, "%.*s%s%s",
               (int)(start - path), path, readlink_buf, end);
      ret = v9fs_client_walk_internal(client, root, new_path,
                                      childname != NULL ? &name : NULL,
                                      nofollow, symloop_count + 1);

      /* new_path is released below.  Its last component is copied from
       * the suffix of path, so point the child name into path instead.
       */

      if (ret >= 0 && name != NULL)
        {
          *childname = path + strlen(path) - strlen(name);
        }

      goto errout_with_newpath;
    }

  /* Success path */

  goto errout_with_symlink;

errout_with_newpath:
  lib_put_pathbuffer(new_path);

errout_with_readlink:
  lib_put_pathbuffer(readlink_buf);

errout_with_fid:
  v9fs_fid_put(client, fid);

errout_with_symlink:
  if (symlink_path != NULL)
    {
      lib_put_pathbuffer(symlink_path);
    }

errout_with_response:
#endif
  lib_put_pathbuffer(response_payload);
  return ret;
}

/****************************************************************************
 * v9fs_client_walk
 ****************************************************************************/

int v9fs_client_walk(FAR struct v9fs_client_s *client, FAR const char *path,
                     FAR const char **childname, bool nofollow)
{
  int root;

  root = v9fs_client_root(client);
  if (root < 0)
    {
      return root;
    }

  return v9fs_client_walk_internal(client, root, path, childname,
                                   nofollow, 0);
}

/****************************************************************************
 * v9fs_client_init
 ****************************************************************************/

int v9fs_client_init(FAR struct v9fs_client_s *client,
                     FAR const char *data)
{
  FAR const char *options;
  FAR char *aname;
  char transport[NAME_MAX];
  char uname[NAME_MAX] =
    {
      0
    };

  size_t length;
  int ret;

  aname = lib_get_pathbuffer();
  if (aname == NULL)
    {
      return -ENOMEM;
    }

  aname[0] = '\0';

  /* Parse commandline */

  options = data;
  while (*options != '\0')
    {
      FAR const char *sep = strchr(options, ',');

      length = sep ? sep - options : strlen(options);

      if (strncmp(options, "uname=", 6) == 0)
        {
          strlcpy(uname, options + 6, length - 5);
        }
      else if (strncmp(options, "aname=", 6) == 0)
        {
          strlcpy(aname, options + 6, length - 5);
        }
      else if (strncmp(options, "trans=", 6) == 0)
        {
          strlcpy(transport, options + 6, length - 5);
        }
      else if (strncmp(options, "msize=", 6) == 0)
        {
          client->msize = atoi(options + 6);
        }

      /* The last option has no comma after it */

      options += length;
      if (*options == ',')
        {
          options++;
        }
    }

  if (client->msize == 0)
    {
      /* Set default size */

      client->msize = (CONFIG_V9FS_DEFAULT_MSIZE + V9FS_IOHDRSZ);
    }

  /* Initialize the client function */

  ret = v9fs_transport_create(&client->transport, transport, data);
  if (ret < 0)
    {
      lib_put_pathbuffer(aname);
      return ret;
    }

  client->fids = idr_init_base(1);
  if (client->fids == NULL)
    {
      v9fs_transport_destroy(client->transport);
      lib_put_pathbuffer(aname);
      return -ENOMEM;
    }

  nxmutex_init(&client->lock);
  init_rwsem(&client->dirlock);

  /* Do Version */

  ret = v9fs_client_version(client);
  if (ret < 0)
    {
      goto out;
    }

  /* Do Attach */

  ret = v9fs_client_attach(client, V9FS_NOFID, uname, aname, geteuid());
  if (ret < 0)
    {
      goto out;
    }

  client->root_fid = ret;
  client->tag_id = 1;

#ifdef CONFIG_SCHED_USER_IDENTITY
  /* Keep the names for the attach of other users */

  client->root_uid = geteuid();
  client->uname = fs_heap_strdup(uname);
  client->aname = fs_heap_strdup(aname);
  if (client->uname == NULL || client->aname == NULL)
    {
      fs_heap_free(client->uname);
      fs_heap_free(client->aname);
      v9fs_client_clunk(client, client->root_fid);
      ret = -ENOMEM;
      goto out;
    }
#endif

  lib_put_pathbuffer(aname);
  return 0;

out:
  v9fs_transport_destroy(client->transport);
  nxmutex_destroy(&client->lock);
  destroy_rwsem(&client->dirlock);
  idr_destroy(client->fids);
  lib_put_pathbuffer(aname);
  return ret;
}

/****************************************************************************
 * v9fs_client_uninit
 ****************************************************************************/

int v9fs_client_uninit(FAR struct v9fs_client_s *client)
{
#ifdef CONFIG_SCHED_USER_IDENTITY
  FAR struct v9fs_root_s *root;
#endif
  int ret;

  ret = v9fs_client_clunk(client, client->root_fid);
  if (ret < 0)
    {
      return ret;
    }

#ifdef CONFIG_SCHED_USER_IDENTITY
  while ((root = client->roots) != NULL)
    {
      client->roots = root->next;
      v9fs_client_clunk(client, root->fid);
      fs_heap_free(root);
    }

  fs_heap_free(client->uname);
  fs_heap_free(client->aname);
#endif

  v9fs_transport_destroy(client->transport);
  nxmutex_destroy(&client->lock);
  destroy_rwsem(&client->dirlock);
  idr_destroy(client->fids);
  return 0;
}

/****************************************************************************
 * v9fs_transport_done
 ****************************************************************************/

void v9fs_transport_done(FAR struct v9fs_payload_s *cookie, int ret)
{
  FAR struct v9fs_lerror_s *error = cookie->riov[0].iov_base;

  /* Receive message = riov[0] (Header) + iov[1] (Payload) + ...
   * So we first check if the type on the rheader is RLERROR. If it is,
   * it means that payload[1] is ecode.
   */

  if (error->header.type == V9FS_RLERROR)
    {
      /* Therefore, we assign the error code to the ecode of the cookie
       * and check it in the next process
       */

      cookie->ret = -error->ecode;
    }
  else
    {
      cookie->ret = ret;
    }

  nxsem_post(&cookie->resp);
}

/****************************************************************************
 * v9fs_fid_put
 ****************************************************************************/

int v9fs_fid_put(FAR struct v9fs_client_s *client, uint32_t fid)
{
  FAR struct v9fs_fid_s *fidp;

  nxmutex_lock(&client->lock);
  fidp = idr_find(client->fids, fid);
  if (fidp == NULL)
    {
      nxmutex_unlock(&client->lock);
      return -ENOENT;
    }

  fidp->refcount--;
  if (fidp->refcount > 0)
    {
      nxmutex_unlock(&client->lock);
      return fidp->refcount;
    }

  nxmutex_unlock(&client->lock);
  return v9fs_client_clunk(client, fid);
}

/****************************************************************************
 * v9fs_fid_get
 ****************************************************************************/

int v9fs_fid_get(FAR struct v9fs_client_s *client, uint32_t fid)
{
  FAR struct v9fs_fid_s *fidp;

  nxmutex_lock(&client->lock);
  fidp = idr_find(client->fids, fid);
  if (fidp == NULL)
    {
      nxmutex_unlock(&client->lock);
      return -ENOENT;
    }

  fidp->refcount++;
  nxmutex_unlock(&client->lock);
  return 0;
}

/****************************************************************************
 * v9fs_parse_size
 ****************************************************************************/

ssize_t v9fs_parse_size(FAR const void *buffer)
{
  FAR const struct v9fs_header_s *ptr = buffer;

  return ptr->size;
}

#ifdef CONFIG_FS_LINKS
/****************************************************************************
 * v9fs_client_symlink
 ****************************************************************************/

int v9fs_client_symlink(FAR struct v9fs_client_s *client, uint32_t fid,
                        FAR const char *name, FAR const char *symtgt,
                        int mode)
{
  FAR struct v9fs_symlink_s *request;
  FAR char *sbuf;
  struct v9fs_rsymlink_s response;
  struct iovec wiov[1];
  struct iovec riov[1];
  uint32_t gid = getegid();
  off_t offset = 0;
  uint16_t symtgt_len;
  size_t name_len;
  uint16_t tag;
  int ret;

  /* size[4] Tsymlink tag[2] fid[4] name[s] symtgt[s] gid[4]
   * size[4] Rsymlink tag[2] qid[13]
   */

  name_len = strlen(name);
  symtgt_len = strnlen(symtgt, PATH_MAX);
  if (name_len > NAME_MAX || symtgt_len >= PATH_MAX)
    {
      return -ENAMETOOLONG;
    }

  /* The request is too big for the stack */

  sbuf = lib_get_tempbuffer(sizeof(struct v9fs_symlink_s));
  if (sbuf == NULL)
    {
      return -ENOMEM;
    }

  request = (FAR struct v9fs_symlink_s *)sbuf;

  tag = v9fs_get_tagid(client);
  request->fid = fid;
  request->name_len = name_len;
  request->header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 2 +
                         V9FS_BIT16SZ * 2 + name_len + symtgt_len;
  request->header.type = V9FS_TSYMLINK;
  request->header.tag = tag;

  memcpy(&request->buffer[offset], name, name_len);
  offset += name_len;
  memcpy(&request->buffer[offset], &symtgt_len, V9FS_BIT16SZ);
  offset += V9FS_BIT16SZ;
  memcpy(&request->buffer[offset], symtgt, symtgt_len);
  offset += symtgt_len;
  memcpy(&request->buffer[offset], &gid, V9FS_BIT32SZ);

  wiov[0].iov_base = request;
  wiov[0].iov_len = request->header.size;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_QIDSZ;

  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1, tag);
  lib_put_tempbuffer(sbuf);
  return ret;
}

/****************************************************************************
 * v9fs_client_link
 ****************************************************************************/

int v9fs_client_link(FAR struct v9fs_client_s *client, uint32_t dfid,
                     uint32_t fid, FAR const char *name)
{
  struct v9fs_link_s request;
  struct v9fs_lerror_s response;
  struct iovec wiov[1];
  struct iovec riov[1];

  /* size[4] Tlink tag[2] dfid[4] fid[4] name[s]
   * size[4] Rlink tag[2]
   */

  if (strlen(name) > NAME_MAX)
    {
      return -ENAMETOOLONG;
    }

  request.dfid = dfid;
  request.fid = fid;
  request.name_len = strlen(name);
  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ * 2 + V9FS_BIT16SZ +
                        request.name_len;
  request.header.type = V9FS_TLINK;
  request.header.tag = v9fs_get_tagid(client);
  memcpy(&request.buffer, name, request.name_len);

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ * 2 + V9FS_BIT16SZ +
                    request.name_len;
  riov[0].iov_base = &response;
  riov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;

  return v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                         request.header.tag);
}

/****************************************************************************
 * v9fs_client_readlink
 ****************************************************************************/

ssize_t v9fs_client_readlink(FAR struct v9fs_client_s *client, uint32_t fid,
                             FAR char *buffer, size_t buflen)
{
  struct v9fs_readlink_s request;
  FAR struct v9fs_rreadlink_s *response;
  struct iovec wiov[1];
  struct iovec riov[1];
  FAR char *rbuf;
  size_t len;
  int ret;

  /* size[4] Treadlink tag[2] fid[4]
   * size[4] Rreadlink tag[2] target[s]
   *
   * The response is too big for the stack.
   */

  rbuf = lib_get_tempbuffer(sizeof(struct v9fs_rreadlink_s) + PATH_MAX);
  if (rbuf == NULL)
    {
      return -ENOMEM;
    }

  response = (FAR struct v9fs_rreadlink_s *)rbuf;

  request.fid = fid;
  request.header.size = V9FS_HDRSZ + V9FS_BIT32SZ;
  request.header.type = V9FS_TREADLINK;
  request.header.tag = v9fs_get_tagid(client);

  wiov[0].iov_base = &request;
  wiov[0].iov_len = V9FS_HDRSZ + V9FS_BIT32SZ;
  riov[0].iov_base = response;
  riov[0].iov_len = sizeof(struct v9fs_rreadlink_s) + PATH_MAX;

  ret = v9fs_client_rpc(client->transport, wiov, 1, riov, 1,
                        request.header.tag);
  if (ret < 0)
    {
      goto out;
    }

  if (response->target_len > PATH_MAX)
    {
      ret = -EIO;
      goto out;
    }

  /* Like readlink(), truncate the target to the size of the buffer */

  len = MIN(response->target_len, buflen);
  memcpy(buffer, response->target, len);
  ret = len;

out:
  lib_put_tempbuffer(rbuf);
  return ret;
}
#endif
