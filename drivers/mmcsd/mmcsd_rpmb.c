/****************************************************************************
 * drivers/mmcsd/mmcsd_rpmb.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.
 * The ASF licenses this file to you under the Apache License, Version 2.0
 * (the "License"); you may not use this file except in compliance with
 * the License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 ****************************************************************************/

/* RPMB stack: a JEDEC JESD84-B51 frame engine (HMAC-SHA256 MAC, CSPRNG
 * nonces, write-counter caching, COUNT_FAILURE detection surfaced as
 * -EAGAIN) exposed as a 512-byte-sector block device, so a filesystem
 * can be mounted directly on the authenticated partition.
 *
 * Layers:
 *   Frame engine + block device - this file
 *   Key store                   - this file (MMC_IOC_RPMB_AUTHKEY)
 *   Transport                   - any character device speaking the MMC
 *                                 ioctl protocol
 *
 * Every response (DATA_READ, GET_WRITE_COUNTER, RESULT_READ) is
 * verified: MAC over the frame tail plus an echo check of the nonce
 * this side drew from the CSPRNG (rpmb_verify_resp()).
 *
 * Sector mapping: one 512-byte sector spans two 256-byte RPMB blocks,
 * so the RPMB frame address is the sector number * 2.  Reads and writes
 * are one single-block authenticated transaction per RPMB block: the
 * JEDEC multi-block MAC chains over concatenated data and is not
 * implemented here.
 *
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <crypto/cryptodev.h>
#include <debug.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/endian.h>
#include <sys/types.h>

#include <nuttx/fs/fs.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mmcsd.h>
#include <nuttx/mutex.h>

#include "mmcsd_extcsd.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define MMC_RPMB_FRAME_SIZE           sizeof(struct rpmb_frame)
#define MMC_RPMB_DATA_LEN             256
#define MMC_RPMB_MAC_LEN              32
#define MMC_RPMB_NONCE_LEN            16

/* MAC-protected frame tail (JEDEC JESD84-B51): data+nonce+write_counter+
 * address+block_count+result+req_resp, excluding the leading stuff[196]
 * and key_mac[32].
 */

#define MMC_RPMB_MAC_INPUT_OFFSET     offsetof(struct rpmb_frame, data)
#define MMC_RPMB_MAC_INPUT_SIZE       (MMC_RPMB_FRAME_SIZE - \
                                       MMC_RPMB_MAC_INPUT_OFFSET)

#define MMC_RPMB_SECTOR_SIZE          512

/* One 512-byte sector spans two 256-byte RPMB blocks. */

#define MMC_RPMB_BLOCKS_PER_SECTOR    (MMC_RPMB_SECTOR_SIZE / \
                                       MMC_RPMB_DATA_LEN)

/* RPMB frame addresses are 16-bit, which caps the addressable partition
 * at 32768 sectors regardless of a larger RPMB_SIZE_MULT.
 */

#define MMC_RPMB_MAX_NSECTORS         ((UINT16_MAX + 1u) / \
                                       MMC_RPMB_BLOCKS_PER_SECTOR)

#define MMC_RPMB_EXT_CSD_SIZE         512

/* Capacity of the stored transport device path */

#define MMC_RPMB_DEVPATH_SIZE         32

/* Number of MMC commands per ioctl transaction.
 *
 * READ / GET_COUNTER: 2 cmds
 *   cmds[0] = outgoing request frame  (write)
 *   cmds[1] = incoming response frame (read)
 *
 * WRITE: 3 cmds (JEDEC JESD84-B51 3-cmd sequence)
 *   cmds[0] = outgoing DATA_WRITE frame (reliable write + postsleep)
 *   cmds[1] = outgoing RESULT_READ request
 *   cmds[2] = incoming response frame (read)
 */

#define MMC_RPMB_IOC_NR_CMDS          2
#define MMC_RPMB_IOC_NR_CMDS_WRITE    3

/* eMMC standard commands used by the RPMB frame sequences */

#define MMC_RPMB_READ_MULTIPLE_BLOCK  18
#define MMC_RPMB_WRITE_MULTIPLE_BLOCK 25
#define MMC_RPMB_CMD_SEND_EXT_CSD     8

/* eMMC command flags: R1 response, ADTC (addressed data transfer) */

#define MMC_RPMB_RSP_R1               ((1 << 0) | (1 << 2) | (1 << 4))
#define MMC_RPMB_CMD_ADTC             (1 << 5)

/* CMD23 argument bit: reliable write */

#define MMC_CMD23_ARG_REL_WR          (1u << 31)

/* Postsleep window for reliable-write stability */

#define MMC_RPMB_WRITE_POSTSLEEP_MIN  20000
#define MMC_RPMB_WRITE_POSTSLEEP_MAX  50000

/* Response msg_type (JESD84-B51): the device echoes the request message
 * type in the high byte (0100h-0400h).
 */

#define MMC_RPMB_RESP(req)            ((uint16_t)((req) << 8))

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* Stack layout of an MMC_IOC_MULTI_CMD request with a fixed command
 * count: layout-compatible with struct mmc_ioc_multi_cmd (the header
 * followed by the command array), pinned by the asserts below.  The
 * index into cmds[] stays inside its declared size.
 */

struct rpmb_mmc_ioc_cmd
{
  uint64_t num_of_cmds;
  struct mmc_ioc_cmd cmds[MMC_RPMB_IOC_NR_CMDS_WRITE];
};

static_assert(offsetof(struct rpmb_mmc_ioc_cmd, num_of_cmds) ==
              offsetof(struct mmc_ioc_multi_cmd, num_of_cmds),
              "header offset drift");

static_assert(offsetof(struct rpmb_mmc_ioc_cmd, cmds) ==
              offsetof(struct mmc_ioc_multi_cmd, cmds),
              "cmds offset drift");

/* Block-driver private state: the RPMB transport connection, the
 * authentication key, and the cached protocol state.  One lock guards
 * everything: it serializes the multi-command RPMB ioctl sequences
 * and the key injection against each other.
 */

struct rpmbblk_priv_s
{
  mutex_t           lock;                  /* Serializes RPMB ioctl sequences
                                            * and guards every field below. */
  struct file       file;                  /* RPMB transport connection to
                                            * /dev/rpmb. */
  uint8_t           key[MMC_RPMB_KEY_LEN]; /* Auth key, set once by
                                            * rpmbblk_inject_key(). */
  uint32_t          counter;               /* Cached write counter.  0 = not
                                            * synced yet. */
  uint64_t          mac_sid;               /* Cryptodev HMAC session.  0 =
                                            * none. */
  char              rpmbdev[MMC_RPMB_DEVPATH_SIZE];
  uint32_t          nsectors;              /* 512-byte sectors from EXT_CSD
                                            * at init; written once under
                                            * lock.  0 = not initialized;
                                            * readers rely on VFS
                                            * open-first ordering. */
  bool              key_set;

  /* Frame buffers reused under lock across all transactions -- no
   * per-I/O allocation.
   */

  struct rpmb_frame req;
  struct rpmb_frame resp;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int rpmbblk_open(FAR struct inode *inode);
static ssize_t rpmbblk_read(FAR struct inode *inode,
                            FAR unsigned char *buffer,
                            blkcnt_t startsector, unsigned int nsectors);
static ssize_t rpmbblk_write(FAR struct inode *inode,
                             FAR const unsigned char *buffer,
                             blkcnt_t startsector, unsigned int nsectors);
static int rpmbblk_geometry(FAR struct inode *inode,
                            FAR struct geometry *geometry);
static int rpmbblk_ioctl(FAR struct inode *inode, int cmd,
                         unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct block_operations g_rpmbblk_bops =
{
  rpmbblk_open,     /* open     */
  NULL,             /* close    */
  rpmbblk_read,     /* read     */
  rpmbblk_write,    /* write    */
  rpmbblk_geometry, /* geometry */
  rpmbblk_ioctl     /* ioctl    */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* Generate a 16-byte nonce from the CSPRNG.  Unpredictability is the
 * security property: a captured response cannot be replayed because the
 * next read draws a nonce the attacker cannot predict.
 */

static void rpmb_make_nonce(FAR uint8_t nonce[MMC_RPMB_NONCE_LEN])
{
  arc4random_buf(nonce, MMC_RPMB_NONCE_LEN);
}

/* Compute HMAC-SHA256 over the frame tail (data[] through req_resp, 284
 * bytes) into out, leaving the frame unmodified so responses can be
 * verified without destroying the key_mac they carry.
 *
 * The MAC runs through a cryptodev session bound to priv->key: whichever
 * backend registered HMAC-SHA256 (software, virtio-crypto, hardware)
 * executes it.  The session is created lazily on first use so the
 * backend only has to be up by the first authenticated transaction,
 * not by key-injection time.  Caller holds priv->lock.
 */

static int rpmb_make_mac(FAR struct rpmbblk_priv_s *priv,
                         FAR const struct rpmb_frame *frame,
                         FAR uint8_t out[MMC_RPMB_MAC_LEN])
{
  struct cryptodesc crd;
  struct cryptop crp;
  int ret;

  if (priv->mac_sid == 0)
    {
      struct cryptoini crie;

      memset(&crie, 0, sizeof(crie));
      crie.cri_alg  = CRYPTO_SHA2_256_HMAC;
      crie.cri_klen = MMC_RPMB_KEY_LEN * 8;
      crie.cri_key  = (caddr_t)priv->key;

      ret = crypto_newsession(&priv->mac_sid, &crie, 1);
      if (ret < 0)
        {
          return ret;
        }
    }

  memset(&crp, 0, sizeof(crp));
  memset(&crd, 0, sizeof(crd));

  crd.crd_alg = CRYPTO_SHA2_256_HMAC;

  crd.crd_skip = 0;
  crd.crd_len  = MMC_RPMB_MAC_INPUT_SIZE;

  crp.crp_sid   = priv->mac_sid;
  crp.crp_ilen  = MMC_RPMB_MAC_INPUT_SIZE;
  crp.crp_olen  = MMC_RPMB_MAC_LEN;
  crp.crp_buf   = (FAR void *)((FAR const uint8_t *)frame +
                                MMC_RPMB_MAC_INPUT_OFFSET);
  crp.crp_mac   = (caddr_t)out;
  crp.crp_desc  = &crd;
  crp.crp_flags = CRYPTO_F_NOQUEUE;

  ret = crypto_invoke(&crp);
  if (ret == 0 && crp.crp_etype != 0)
    {
      if (crp.crp_etype == -EAGAIN)
        {
          crypto_freesession(priv->mac_sid);
          priv->mac_sid = 0;
        }

      ret = crp.crp_etype;
    }

  return ret;
}

/* Constant-time MAC comparison: no early exit on the first differing byte,
 * so a response-forging attacker gets no timing oracle on how many
 * leading bytes of the key_mac were guessed right.
 */

static bool rpmb_check_mac(FAR const uint8_t a[MMC_RPMB_MAC_LEN],
                           FAR const uint8_t b[MMC_RPMB_MAC_LEN])
{
  uint8_t diff = 0;
  int i;

  for (i = 0; i < MMC_RPMB_MAC_LEN; i++)
    {
      diff |= a[i] ^ b[i];
    }

  return diff == 0;
}

/* MAC authenticates the frame, the nonce echo proves freshness; neither
 * alone suffices -- an old MAC'd response replays, the plaintext nonce
 * can be copied.  The MAC covers the whole frame tail and the nonce is
 * this transaction's CSPRNG draw, so a party on the transport path can
 * serve neither forged nor replayed data.  Single-frame only:
 * multi-block responses MAC the concatenated data plus the final
 * frame's tail, not built here.
 */

static int rpmb_verify_resp(FAR struct rpmbblk_priv_s *priv,
                            FAR const struct rpmb_frame *resp,
                            FAR const uint8_t nonce[MMC_RPMB_NONCE_LEN])
{
  uint8_t mac[MMC_RPMB_MAC_LEN];
  int ret;

  ret = rpmb_make_mac(priv, resp, mac);
  if (ret < 0)
    {
      return ret;
    }

  if (!rpmb_check_mac(mac, resp->key_mac))
    {
      return -EACCES;
    }

  if (memcmp(resp->nonce, nonce, MMC_RPMB_NONCE_LEN) != 0)
    {
      return -EACCES;
    }

  return OK;
}

/* Populate one RPMB frame and compute its key_mac.  All multi-byte fields
 * are serialized big-endian per JEDEC.
 */

static int rpmb_fill_frame(FAR struct rpmbblk_priv_s *priv,
                           FAR struct rpmb_frame *frame,
                           uint16_t req_resp, uint16_t addr,
                           uint32_t counter,
                           FAR const uint8_t *data,
                           FAR const uint8_t nonce[MMC_RPMB_NONCE_LEN])
{
  int ret;

  memset(frame, 0, sizeof(*frame));

  frame->req_resp      = htobe16(req_resp);
  frame->addr          = htobe16(addr);
  frame->block_count   = htobe16(1);
  frame->write_counter = htobe32(counter);
  memcpy(frame->data, data, MMC_RPMB_DATA_LEN);
  memcpy(frame->nonce, nonce, MMC_RPMB_NONCE_LEN);

  ret = rpmb_make_mac(priv, frame, frame->key_mac);
  if (ret < 0)
    {
      return ret;
    }

  return OK;
}

static void rpmb_set_single_cmd(FAR struct mmc_ioc_cmd *ioc,
                                uint32_t opcode, int write_flag,
                                unsigned int blocks)
{
  ioc->opcode     = opcode;
  ioc->write_flag = write_flag;
  ioc->arg        = 0;
  ioc->blksz      = MMC_RPMB_FRAME_SIZE;
  ioc->blocks     = blocks;
  ioc->flags      = MMC_RPMB_RSP_R1 | MMC_RPMB_CMD_ADTC;
}

/* send the request frame with CMD25 and bring back the response frame
 * with CMD18 -- directly for the read-class operations (JEDEC has no
 * result-read round for GET_COUNTER / AUTH_DATA_READ), through the
 * RESULT_READ register for the write class (reliable write, result
 * request, response).  Only the req_resp echo is checked here; result
 * interpretation and MAC verification stay with the caller, which owns
 * the nonce.
 */

static int rpmb_send_frame(FAR struct rpmbblk_priv_s *priv,
                           uint16_t req_type, bool write)
{
  struct rpmb_mmc_ioc_cmd ioc;
  FAR struct rpmb_frame *req = &priv->req;
  FAR struct rpmb_frame *resp = &priv->resp;
  int ret;

  memset(&ioc, 0, sizeof(ioc));

  if (write)
    {
      /* resp doubles as the transient RESULT_READ request: the device
       * consumes only its req_resp before the response overwrites the
       * frame.
       */

      resp->req_resp = htobe16(MMC_RPMB_READ_RESP);

      rpmb_set_single_cmd(&ioc.cmds[0], MMC_RPMB_WRITE_MULTIPLE_BLOCK,
                          1 | MMC_CMD23_ARG_REL_WR, 1);
      ioc.cmds[0].postsleep_min_us = MMC_RPMB_WRITE_POSTSLEEP_MIN;
      ioc.cmds[0].postsleep_max_us = MMC_RPMB_WRITE_POSTSLEEP_MAX;
      mmc_ioc_cmd_set_data(ioc.cmds[0], req);

      rpmb_set_single_cmd(&ioc.cmds[1], MMC_RPMB_WRITE_MULTIPLE_BLOCK,
                          1, 1);
      mmc_ioc_cmd_set_data(ioc.cmds[1], resp);

      rpmb_set_single_cmd(&ioc.cmds[2], MMC_RPMB_READ_MULTIPLE_BLOCK,
                          0, 1);
      mmc_ioc_cmd_set_data(ioc.cmds[2], resp);

      ioc.num_of_cmds = MMC_RPMB_IOC_NR_CMDS_WRITE;
    }
  else
    {
      rpmb_set_single_cmd(&ioc.cmds[0], MMC_RPMB_WRITE_MULTIPLE_BLOCK,
                          1, 1);
      mmc_ioc_cmd_set_data(ioc.cmds[0], req);

      rpmb_set_single_cmd(&ioc.cmds[1], MMC_RPMB_READ_MULTIPLE_BLOCK,
                          0, 1);
      mmc_ioc_cmd_set_data(ioc.cmds[1], resp);

      ioc.num_of_cmds = MMC_RPMB_IOC_NR_CMDS;
    }

  ret = file_ioctl(&priv->file, MMC_IOC_MULTI_CMD,
                   (unsigned long)(FAR struct mmc_ioc_multi_cmd *)&ioc);
  if (ret < 0)
    {
      return ret;
    }

  if (be16toh(resp->req_resp) != MMC_RPMB_RESP(req_type))
    {
      return -EIO;
    }

  return OK;
}

/* Shared tail of the two read-class probe paths (GET_COUNTER and
 * AUTH_DATA_READ): classify the result, then verify the response.
 * NO_AUTH_KEY is checked before the MAC -- a keyless device produces
 * none, so verify_resp() would misread "not programmed" as "forged";
 * Table 20 makes 0x0007 an exclusive discriminator, so it cannot alias
 * an already-keyed device.  Returns 0, -ENOKEY, or the errno from
 * result/MAC/nonce rejection.
 */

static int rpmb_check_resp(FAR struct rpmbblk_priv_s *priv,
                           FAR const struct rpmb_frame *resp,
                           FAR const uint8_t nonce[MMC_RPMB_NONCE_LEN])
{
  switch (be16toh(resp->result))
    {
      case MMC_RPMB_RES_OK:
        return rpmb_verify_resp(priv, resp, nonce);
      case MMC_RPMB_RES_NO_AUTH_KEY:
        return -ENOKEY;

      default:
        return -EIO;
    }
}

/* One read-class probe transaction (GET_WRITE_COUNTER or
 * AUTH_DATA_READ): build the request, run the 2-command transport, and
 * classify the response.  Returns 0 with *resp MAC-verified, or a
 * negated errno (-ENOKEY for a keyless device).  Caller holds
 * priv->lock.
 */

static int rpmb_send_frame_and_check(FAR struct rpmbblk_priv_s *priv,
                                     uint16_t req_type, uint16_t addr)
{
  uint8_t nonce[MMC_RPMB_NONCE_LEN];
  FAR struct rpmb_frame *req = &priv->req;
  FAR struct rpmb_frame *resp = &priv->resp;
  int ret;

  rpmb_make_nonce(nonce);
  memset(req, 0, sizeof(*req));
  req->req_resp = htobe16(req_type);
  req->addr     = htobe16(addr);
  memcpy(req->nonce, nonce, MMC_RPMB_NONCE_LEN);

  memset(resp, 0, sizeof(*resp));

  ret = rpmb_send_frame(priv, req_type, false);
  if (ret < 0)
    {
      return ret;
    }

  return rpmb_check_resp(priv, resp, nonce);
}

/****************************************************************************
 * Name: rpmb_sync_counter
 *
 * Description:
 *   Issue GET_WRITE_COUNTER and update the cached value.
 *   Caller holds priv->lock.  A keyless device fails with -ENOKEY
 *   (result 0x0007, the only value it can report).  The verified
 *   response also proves the device holds exactly the injected key.
 ****************************************************************************/

static int rpmb_sync_counter(FAR struct rpmbblk_priv_s *priv)
{
  int ret;

  ret = rpmb_send_frame_and_check(priv, MMC_RPMB_READ_CNT, 0);
  if (ret < 0)
    {
      return ret;
    }

  /* The counter is authentication-critical (write frames embed it into
   * their MAC), and this verified response doubles as the end-to-end
   * proof: the MAC verifies iff the device was keyed with exactly
   * our key.
   */

  priv->counter = be32toh(priv->resp.write_counter);
  return OK;
}

/****************************************************************************
 * Name: rpmb_read
 *
 * Description:
 *   Read one block at addr.  The response is verified (MAC + nonce
 *   echo); rejection is -EACCES.
 *
 * Returned Value:
 *   Number of bytes read on success; a negated errno on failure.
 ****************************************************************************/

static ssize_t rpmb_read(FAR struct rpmbblk_priv_s *priv, uint16_t addr,
                         FAR uint8_t *buf)
{
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* Reads do not carry the write counter, so this path never calls
   * rpmb_sync_counter(); a keyless device surfaces here as -ENOKEY from
   * the probe.
   */

  ret = rpmb_send_frame_and_check(priv, MMC_RPMB_READ, addr);
  if (ret == 0)
    {
      memcpy(buf, priv->resp.data, MMC_RPMB_DATA_LEN);
      ret = MMC_RPMB_DATA_LEN;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: rpmb_write
 *
 * Description:
 *   Write one block at addr with HMAC-SHA256 and the current counter.
 *   The device increments the counter after each accepted write.
 *   A COUNT_FAILURE means the cached counter went stale against an
 *   external writer (this engine is the only writer under
 *   priv->lock), reported as -EAGAIN for the caller to retry.
 *
 * Returned Value:
 *   Number of bytes written on success; a negated errno on failure.
 ****************************************************************************/

static ssize_t rpmb_write(FAR struct rpmbblk_priv_s *priv, uint16_t addr,
                          FAR const uint8_t *buf)
{
  uint8_t nonce[MMC_RPMB_NONCE_LEN];
  uint32_t next;
  uint16_t result;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->counter == 0)
    {
      ret = rpmb_sync_counter(priv);
      if (ret < 0)
        {
          goto out_unlock;
        }
    }

  next = priv->counter;

  rpmb_make_nonce(nonce);
  ret = rpmb_fill_frame(priv, &priv->req, MMC_RPMB_WRITE, addr, next,
                        buf, nonce);
  if (ret < 0)
    {
      goto out_unlock;
    }

  memset(&priv->resp, 0, sizeof(priv->resp));

  ret = rpmb_send_frame(priv, MMC_RPMB_WRITE, true);
  if (ret < 0)
    {
      goto out_unlock;
    }

  ret = rpmb_verify_resp(priv, &priv->resp, priv->req.nonce);
  if (ret < 0)
    {
      goto out_unlock;
    }

  result = be16toh(priv->resp.result);
  if (result == MMC_RPMB_RES_OK)
    {
      priv->counter = next + 1;
      ret = MMC_RPMB_DATA_LEN;
    }
  else if (result == MMC_RPMB_RES_COUNT_FAILURE)
    {
      priv->counter = 0;
      ret = -EAGAIN;
    }
  else
    {
      ret = -EIO;
    }

out_unlock:
  nxmutex_unlock(&priv->lock);
  return ret;
}

/* Load the key pushed through MMC_IOC_RPMB_AUTHKEY straight into the
 * engine.  First injection wins and holds for the whole boot: the eMMC
 * key is programmed once at the factory and cannot rotate, and this
 * also stops a key swap under a remount -- and since first-wins
 * precedes every transaction, the session and counter are still in
 * their init state here.  Takes priv->lock.
 */

static int rpmbblk_inject_key(FAR struct rpmbblk_priv_s *priv,
                              FAR const struct mmc_ioc_rpmb_authkey *key)
{
  int i;
  int ret;

  if (key == NULL)
    {
      return -EINVAL;
    }

  /* An all-zero key is a caller bug, never a derived secret.  */

  for (i = 0; i < MMC_RPMB_KEY_LEN && key->key[i] == 0; i++)
    {
    }

  if (i == MMC_RPMB_KEY_LEN)
    {
      return -EINVAL;
    }

  /* The transaction engine reads priv->key under the same lock, so a racing
   * first transaction cannot observe a torn 32-byte key.
   */

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->key_set)
    {
      nxmutex_unlock(&priv->lock);
      return -EBUSY;
    }

  memcpy(priv->key, key->key, MMC_RPMB_KEY_LEN);
  priv->key_set = true;
  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: rpmbblk_init
 *
 * Description:
 *   Connect to the RPMB device and read the RPMB capacity.  Caller
 *   holds priv->lock.  The auth key is deliberately not touched here:
 *   the injection ioctl arrives through this very block device, so
 *   requiring a key at open would deadlock the injector before it
 *   could send one.
 *
 * Returned Value:
 *   OK on success; -ENOENT when the RPMB device has not appeared yet;
 *   another negated errno on failure.
 *
 ****************************************************************************/

static int rpmbblk_init(FAR struct rpmbblk_priv_s *priv)
{
  FAR uint8_t *ext_csd;
  struct mmc_ioc_cmd ioc;
  uint32_t nsectors;
  unsigned int mult;
  int ret;

  ext_csd = kmm_malloc(MMC_RPMB_EXT_CSD_SIZE);
  if (ext_csd == NULL)
    {
      return -ENOMEM;
    }

  ret = file_open(&priv->file, priv->rpmbdev, O_RDWR | O_CLOEXEC);
  if (ret < 0)
    {
      goto err_buf;
    }

  memset(&ioc, 0, sizeof(ioc));
  memset(ext_csd, 0, MMC_RPMB_EXT_CSD_SIZE);
  ioc.opcode = MMC_RPMB_CMD_SEND_EXT_CSD;
  ioc.blksz  = MMC_RPMB_EXT_CSD_SIZE;
  ioc.blocks = 1;
  mmc_ioc_cmd_set_data(ioc, ext_csd);

  ret = file_ioctl(&priv->file, MMC_IOC_CMD, (unsigned long)&ioc);
  if (ret < 0)
    {
      goto err_file;
    }

  mult = ext_csd[MMCSD_EXTCSD_RPMB_SIZE_MULT];
  if (mult == 0)
    {
      /* RPMB_SIZE_MULT 0: the partition is not supported on this device. */

      ret = -ENODEV;
      goto err_file;
    }

  /* JEDEC JESD84-B51: the RPMB partition size is RPMB_SIZE_MULT * 128 KiB
   * (EXT_CSD[168]).
   */

  nsectors = mult * (128 * 1024) / MMC_RPMB_SECTOR_SIZE;
  if (nsectors > MMC_RPMB_MAX_NSECTORS)
    {
      fwarn("RPMB partition too large (%" PRIu32 " sectors), max is %"
            PRIu32 "\n", nsectors, MMC_RPMB_MAX_NSECTORS);
      ret = -EFBIG;
      goto err_file;
    }

  priv->nsectors = nsectors;
  kmm_free(ext_csd);
  return OK;

err_file:
  file_close(&priv->file);

err_buf:
  kmm_free(ext_csd);
  return ret;
}

/****************************************************************************
 * Name: rpmbblk_open
 *
 * Description:
 *   Open the block device; the first open connects to the RPMB and
 *   fails with -ENOENT while the RPMB device has not appeared yet.
 *   There is no close: the RPMB connection outlives unmount, and
 *   tearing it down would only add a reconnect to the next mount.
 *
 ****************************************************************************/

static int rpmbblk_open(FAR struct inode *inode)
{
  FAR struct rpmbblk_priv_s *priv = inode->i_private;
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  if (priv->nsectors == 0)
    {
      ret = rpmbblk_init(priv);
      if (ret < 0)
        {
          nxmutex_unlock(&priv->lock);
          return ret;
        }
    }

  nxmutex_unlock(&priv->lock);
  return OK;
}

/****************************************************************************
 * Name: rpmbblk_ensure_key
 *
 * Description:
 *   Fail closed with -ENOSYS until a key has been injected; this
 *   surfaces at the first read or write, and the mount retries
 *   absorb the ordering against whoever injects the key.
 *
 ****************************************************************************/

static int rpmbblk_ensure_key(FAR struct rpmbblk_priv_s *priv)
{
  int ret;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = priv->key_set ? OK : -ENOSYS;

  nxmutex_unlock(&priv->lock);
  return ret;
}

/* Shared body of the read and write entries: the EFBIG bounds check, the
 * key gate, one authenticated transaction per 256-byte RPMB block.  write
 * routes each block to rpmb_write(); the const on the write entry's
 * buffer is dropped at its single cast.
 */

static ssize_t rpmbblk_blk_rdwr(FAR struct inode *inode,
                                FAR void *buffer, blkcnt_t startsector,
                                unsigned int nsectors, bool write)
{
  FAR struct rpmbblk_priv_s *priv = inode->i_private;
  FAR uint8_t *buf = buffer;
  uint16_t addr;
  ssize_t ret;
  unsigned int i;
  int j;

  if (startsector >= priv->nsectors ||
      nsectors > priv->nsectors - startsector)
    {
      return -EFBIG;
    }

  ret = rpmbblk_ensure_key(priv);
  if (ret < 0)
    {
      return ret;
    }

  /* The frame buffers live in priv and the lock serializes every
   * transaction -- no per-I/O allocation.
   */

  for (i = 0; i < nsectors; i++)
    {
      addr = (uint16_t)((startsector + i) * MMC_RPMB_BLOCKS_PER_SECTOR);

      for (j = 0; j < MMC_RPMB_BLOCKS_PER_SECTOR; j++)
        {
          if (write)
            {
              ret = rpmb_write(priv, addr + j,
                               buf + i * MMC_RPMB_SECTOR_SIZE +
                               j * MMC_RPMB_DATA_LEN);
            }
          else
            {
              ret = rpmb_read(priv, addr + j,
                              buf + i * MMC_RPMB_SECTOR_SIZE +
                              j * MMC_RPMB_DATA_LEN);
            }

          if (ret < 0)
            {
              return ret;
            }
        }
    }

  return nsectors;
}

/****************************************************************************
 * Name: rpmbblk_read
 *
 * Description:
 *   Read nsectors 512-byte sectors into buffer, one authenticated
 *   single-block transaction per 256-byte RPMB block.  Out-of-range
 *   requests fail with -EFBIG here rather than at the device: the
 *   16-bit frame address would wrap a far-out sector onto a valid
 *   low block, which the device would accept.
 *
 * Returned Value:
 *   The number of sectors read; a negated errno on failure.
 *
 ****************************************************************************/

static ssize_t rpmbblk_read(FAR struct inode *inode,
                            FAR unsigned char *buffer,
                            blkcnt_t startsector, unsigned int nsectors)
{
  return rpmbblk_blk_rdwr(inode, buffer, startsector, nsectors, false);
}

/****************************************************************************
 * Name: rpmbblk_write
 *
 * Description:
 *   Write nsectors 512-byte sectors from buffer.  Out-of-range
 *   requests fail with -EFBIG, as in rpmbblk_read().
 *
 * Returned Value:
 *   The number of sectors written; a negated errno on failure.
 *
 ****************************************************************************/

static ssize_t rpmbblk_write(FAR struct inode *inode,
                             FAR const unsigned char *buffer,
                             blkcnt_t startsector, unsigned int nsectors)
{
  return rpmbblk_blk_rdwr(inode, (FAR void *)buffer,
                          startsector, nsectors, true);
}

/****************************************************************************
 * Name: rpmbblk_geometry
 *
 * Description:
 *   Return the device geometry: 512-byte sectors, sector count from the
 *   RPMB capacity queried at init.
 *
 ****************************************************************************/

static int rpmbblk_geometry(FAR struct inode *inode,
                            FAR struct geometry *geometry)
{
  FAR struct rpmbblk_priv_s *priv = inode->i_private;

  if (geometry == NULL)
    {
      return -EINVAL;
    }

  geometry->geo_available    = true;
  geometry->geo_mediachanged = false;
  geometry->geo_writeenabled = true;
  geometry->geo_sectorsize   = MMC_RPMB_SECTOR_SIZE;
  geometry->geo_nsectors     = priv->nsectors;
  return OK;
}

/****************************************************************************
 * Name: rpmbblk_ioctl
 ****************************************************************************/

static int rpmbblk_ioctl(FAR struct inode *inode, int cmd,
                         unsigned long arg)
{
  switch (cmd)
    {
      case BIOC_GEOMETRY:
        return rpmbblk_geometry(inode, (FAR struct geometry *)arg);

      case MMC_IOC_RPMB_AUTHKEY:
        return rpmbblk_inject_key(
            inode->i_private,
            (FAR const struct mmc_ioc_rpmb_authkey *)arg);

      default:
        return -ENOTTY;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: rpmbblk_initialize
 *
 * Description:
 *   Register an RPMB-backed block device: the eMMC RPMB partition
 *   exposed as a 512-byte-sector block device whose reads and writes
 *   are authenticated RPMB transactions.
 *
 * Input Parameters:
 *   blkdev  - block device node to register (e.g. "/dev/rpmbblk")
 *   rpmbdev - RPMB character device serving the MMC ioctl protocol
 *             (e.g. "/dev/rpmb")
 *
 * Returned Value:
 *   OK on success; a negated errno on failure.
 *
 ****************************************************************************/

int rpmbblk_initialize(FAR const char *blkdev, FAR const char *rpmbdev)
{
  FAR struct rpmbblk_priv_s *priv;
  int ret;

  priv = kmm_zalloc(sizeof(*priv));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  if (strlcpy(priv->rpmbdev, rpmbdev, sizeof(priv->rpmbdev)) >=
      sizeof(priv->rpmbdev))
    {
      kmm_free(priv);
      return -ENAMETOOLONG;
    }

  nxmutex_init(&priv->lock);

  ret = register_blockdriver(blkdev, &g_rpmbblk_bops, 0666, priv);
  if (ret < 0)
    {
      ferr("register_blockdriver %s failed: %d\n", blkdev, ret);
      nxmutex_destroy(&priv->lock);
      kmm_free(priv);
    }

  return ret;
}
