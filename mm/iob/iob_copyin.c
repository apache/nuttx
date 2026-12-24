/****************************************************************************
 * mm/iob/iob_copyin.c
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

#include <stdint.h>
#include <limits.h>
#include <string.h>
#include <errno.h>
#include <assert.h>
#include <sys/uio.h>
#include <nuttx/debug.h>

#include <nuttx/mm/iob.h>

#include "iob.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_copyin_internal
 *
 * Description:
 *  Copy data 'len' bytes from a user buffer into the I/O buffer chain,
 *  starting at 'offset', extending the chain as necessary.
 *
 * Returned Value:
 *  The number of bytes that were copied, which is 'len', OR a negative
 *  error code.
 *
 ****************************************************************************/

static int iob_copyin_internal(FAR struct iob_s *iob, FAR const uint8_t *src,
                               unsigned int len, int offset,
                               bool throttled, bool can_block)
{
  FAR struct iob_s *head = iob;
  FAR struct iob_s *next;
  FAR uint8_t *dest;
  unsigned int ncopy;
  unsigned int avail;
  unsigned int total = len;

  iobinfo("iob=%p len=%u offset=%d\n", iob, len, offset);
  DEBUGASSERT(iob && src);
  IOB_ASSERT_DATA_UNSHARED(iob);

  /* The offset must applied to data that is already in the I/O buffer
   * chain
   */

  if ((int)(offset - iob->io_pktlen) > 0)
    {
      ioberr("ERROR: offset is past the end of data: %d > %u\n",
             offset, iob->io_pktlen);
      return -ESPIPE;
    }

  if ((int)(offset + iob->io_offset) < 0)
    {
      ioberr("ERROR: offset is before the start of data: %d < %d\n",
             offset, -(int)iob->io_offset);
      return -ESPIPE;
    }

  /* Skip to the I/O buffer containing the data offset */

  while ((int)(offset - iob->io_len) > 0)
    {
      offset -= iob->io_len;
      iob     = IOB_LINK_GET(iob);
    }

  /* Then loop until all of the I/O data is copied from the user buffer */

  while (len > 0)
    {
      next = IOB_LINK_GET(iob);

      /* Get the destination I/O buffer address and the amount of data
       * available from that address.
       */

      dest  = &iob->io_data[iob->io_offset + offset];
      avail = iob->io_len - offset;

      iobinfo("iob=%p avail=%u len=%u next=%p\n", iob, avail, len, next);

      /* Will the rest of the copy fit into this buffer, overwriting
       * existing data.
       */

      if (len > avail)
        {
          /* No.. Is this the last buffer in the chain? */

          if (next)
            {
              /* No.. clip to size that will overwrite.  We cannot
               * extend the length of an I/O block in mid-chain.
               */

              ncopy = avail;
            }
          else
            {
              unsigned int maxlen;
              unsigned int newlen;

              /* Yes.. We can extend this buffer to the up to the very end. */

              maxlen = IOB_BUFSIZE(iob) - iob->io_offset;

              /* This is the new buffer length that we need.  Of course,
               * clipped to the maximum possible size in this buffer.
               */

              if (offset >= 0 && len > maxlen - (unsigned int)offset)
                {
                  newlen = maxlen;
                }
              else
                {
                  newlen = len + offset;
                  if (newlen > maxlen)
                    {
                      newlen = maxlen;
                    }
                }

              /* Set the new length and increment the packet length */

              head->io_pktlen += (newlen - iob->io_len);
              iob->io_len      = newlen;

              /* Set the new number of bytes to copy */

              ncopy = newlen - offset;
            }
        }
      else
        {
          /* Yes.. Copy all of the remaining bytes */

          ncopy = len;
        }

      /* Copy from the user buffer to the I/O buffer.  */

      memmove(dest, src, ncopy);
      iobinfo("iob=%p Copy %u bytes new len=%u\n",
              iob, ncopy, iob->io_len);

      /* Adjust the total length of the copy and the destination address in
       * the user buffer.
       */

      len -= ncopy;
      src += ncopy;

      /* Skip to the next I/O buffer in the chain.  First, check if we
       * are at the end of the buffer chain.
       */

      if (len > 0 && !next)
        {
          /* Yes.. allocate a new buffer.
           *
           * Copy as many bytes as possible. Block if we're allowed.  When
           * the chain carries a per-chain allocator (io_alloc), the new
           * buffer comes from that same source; otherwise it comes from the
           * global IOB pool.
           */

          if (can_block)
            {
              next = iob_alloc_next(iob, throttled);
            }
          else
            {
              next = iob_tryalloc_next(iob, throttled);
            }

          if (next == NULL)
            {
              ioberr("ERROR: Failed to allocate I/O buffer\n");
              return -ENOMEM;
            }

          /* Add the new, empty I/O buffer to the end of the buffer chain.
           * io_flink moves to the new tail whole: it carries the chain
           * boundary (IOB_CHAIN_END) and, inside a queue, the link to the
           * chain behind.
           */

          next->io_flink = iob->io_flink;
          iob->io_flink  = next;
          iobinfo("iob=%p added to the chain\n", iob);
        }

      iob = next;
      offset = 0;
    }

  return total;
}

/****************************************************************************
 * Name: iob_copyin_iov_internal
 *
 * Description:
 *  Iterate through an array of 'iov' buffers and copy each into the I/O
 *  buffer chain, updating the offset for each segment.
 *
 ****************************************************************************/

static int iob_copyin_iov_internal(FAR struct iob_s *iob,
                                   FAR const struct iovec *iov,
                                   unsigned int iovlen, int offset,
                                   bool throttled, bool block)
{
  int total = 0;
  int ret;
  unsigned int i;

  if (iob == NULL || iov == NULL || iovlen == 0)
    {
      return 0;
    }

  for (i = 0; i < iovlen; i++)
    {
      if (iov[i].iov_len == 0)
        {
          continue;
        }

      if (iov[i].iov_base == NULL)
        {
          return -EINVAL;
        }

      if (iov[i].iov_len > INT_MAX - total ||
          (offset >= 0 && iov[i].iov_len > INT_MAX - offset))
        {
          return -EINVAL;
        }

      ret = iob_copyin_internal(iob, (FAR const uint8_t *)iov[i].iov_base,
                                iov[i].iov_len, offset, throttled, block);
      if (ret < 0)
        {
          return ret;
        }

      offset += iov[i].iov_len;
      total  += iov[i].iov_len;
    }

  return total;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_copyin
 *
 * Description:
 *  Copy data 'len' bytes from a user buffer into the I/O buffer chain,
 *  starting at 'offset', extending the chain as necessary.
 *
 ****************************************************************************/

int iob_copyin(FAR struct iob_s *iob, FAR const uint8_t *src,
               unsigned int len, int offset, bool throttled)
{
  return iob_copyin_internal(iob, src, len, offset, throttled, true);
}

/****************************************************************************
 * Name: iob_trycopyin
 *
 * Description:
 *  Copy data 'len' bytes from a user buffer into the I/O buffer chain,
 *  starting at 'offset', extending the chain as necessary BUT without
 *  waiting if buffers are not available.
 *
 ****************************************************************************/

int iob_trycopyin(FAR struct iob_s *iob, FAR const uint8_t *src,
                  unsigned int len, int offset, bool throttled)
{
  return iob_copyin_internal(iob, src, len, offset, throttled, false);
}

/****************************************************************************
 * Name: iob_copyin_iov
 *
 * Description:
 *  Copy data from an 'iov' array of user buffers into the I/O buffer chain,
 *  starting at 'offset', extending the chain as necessary.
 *
 ****************************************************************************/

int iob_copyin_iov(FAR struct iob_s *iob,
                   FAR const struct iovec *iov, unsigned int iovlen,
                   int offset, bool throttled)
{
  return iob_copyin_iov_internal(iob, iov, iovlen, offset, throttled, true);
}

/****************************************************************************
 * Name: iob_trycopyin_iov
 *
 * Description:
 *  Copy data from an 'iov' array of user buffers into the I/O buffer chain,
 *  starting at 'offset', extending the chain as necessary BUT without
 *  waiting if buffers are not available.
 *
 ****************************************************************************/

int iob_trycopyin_iov(FAR struct iob_s *iob,
                      FAR const struct iovec *iov, unsigned int iovlen,
                      int offset, bool throttled)
{
  return iob_copyin_iov_internal(iob, iov, iovlen, offset, throttled, false);
}
