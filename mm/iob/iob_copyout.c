/****************************************************************************
 * mm/iob/iob_copyout.c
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
#include <sys/param.h>
#include <sys/uio.h>
#include <string.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/mm/iob.h>

#include "iob.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_copyout
 *
 * Description:
 *  Copy data 'len' bytes of data into the user buffer starting at 'offset'
 *  in the I/O buffer, returning that actual number of bytes copied out.
 *
 ****************************************************************************/

int iob_copyout(FAR uint8_t *dest, FAR const struct iob_s *iob,
                unsigned int len, int offset)
{
  FAR const uint8_t *src;
  unsigned int ncopy;
  unsigned int avail;
  unsigned int remaining;

  /* The offset must applied to data that is in the I/O buffer chain */

  if ((int)(offset + iob->io_offset) < 0)
    {
      ioberr("ERROR: offset is before the start of data: %d < %d\n",
             offset, -(int)iob->io_offset);
      return -ESPIPE;
    }

  /* Skip to the I/O buffer containing the offset */

  while ((int)(offset - iob->io_len) >= 0)
    {
      offset -= iob->io_len;

      /* The last buffer of a queued chain links to the next chain in the
       * queue.  The requested data ends with this chain.
       */

      if (IOB_FLAG_TEST(iob, IOB_CHAIN_END))
        {
          return 0;
        }

      iob = IOB_LINK_GET(iob);
      if (iob == NULL)
        {
          /* We have no requested data in iob chain */

          return 0;
        }
    }

  /* Then loop until all of the I/O data is copied to the user buffer */

  remaining = len;
  while (iob && remaining > 0)
    {
      /* Get the source I/O buffer offset address and the amount of data
       * available from that address.
       */

      src   = &iob->io_data[iob->io_offset + offset];
      avail = iob->io_len - offset;

      /* Copy the from the I/O buffer in to the user buffer */

      ncopy = MIN(avail, remaining);
      memcpy(dest, src, ncopy);

      /* Adjust the total length of the copy and the destination address in
       * the user buffer.
       */

      remaining -= ncopy;
      dest += ncopy;

      /* The last buffer of a queued chain links to the next chain in the
       * queue.  The requested data ends with this chain.
       */

      if (IOB_FLAG_TEST(iob, IOB_CHAIN_END))
        {
          break;
        }

      /* Skip to the next I/O buffer in the chain */

      iob = IOB_LINK_GET(iob);
      offset = 0;
    }

  return len - remaining;
}

/****************************************************************************
 * Name: iob_copyout_iov
 *
 * Description:
 *  Copy data 'len' bytes of data from the I/O buffer chain starting at
 *  'offset' into the user 'iov' array of buffers.
 *
 ****************************************************************************/

int iob_copyout_iov(FAR const struct iovec *iov, unsigned int iovlen,
                    FAR const struct iob_s *iob, unsigned int len,
                    int offset)
{
  int total = 0;
  int copied;
  unsigned int i;

  if (iov == NULL || iovlen == 0 || iob == NULL || len == 0)
    {
      return 0;
    }

  for (i = 0; i < iovlen && total < len; i++)
    {
      size_t chunk = MIN(iov[i].iov_len, len - total);

      if (chunk == 0)
        {
          continue;
        }

      if (iov[i].iov_base == NULL)
        {
          return -EINVAL;
        }

      copied = iob_copyout(iov[i].iov_base, iob, chunk, offset);
      if (copied < 0)
        {
          return copied;
        }

      if (copied == 0)
        {
          break;
        }

      offset += copied;
      total  += copied;

      if ((size_t)copied < chunk)
        {
          break;
        }
    }

  return total;
}
