/****************************************************************************
 * mm/iob/iob_update_pktlen.c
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

#include <assert.h>

#include <nuttx/mm/iob.h>

#include "iob.h"

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_update_pktlen
 *
 * Description:
 *   This function will update packet length of the iob, it will be
 *   trimmed if the current length of the iob chain is greater than the
 *   new length, and will be grown if less than new length.
 *
 * Returned Value:
 *   The new effective iob packet length, or a negated errno value on error.
 *
 ****************************************************************************/

int iob_update_pktlen(FAR struct iob_s *iob, unsigned int pktlen,
                      bool throttled)
{
  FAR struct iob_s *penultimate;
  FAR struct iob_s *behind;
  FAR struct iob_s *oldtail;
  FAR struct iob_s *newnext;
  FAR struct iob_s *next;
  int remain = pktlen;
  int ninqueue = 0;
  int nrequire = 0;
  uint16_t len;

  /* The data offset must be less than CONFIG_IOB_BUFSIZE */

  if (iob == NULL)
    {
      return -EINVAL;
    }

  /* Nothing to adjust, so nothing is written: a shared buffer may be asked
   * for the length it already carries.
   */

  if (iob->io_pktlen == pktlen)
    {
      return pktlen;
    }

  IOB_ASSERT_DATA_UNSHARED(iob);

  /* Calculate the total entries of the data in the I/O buffer chain.  The
   * walk ends at this chain's own end: inside a queue io_flink carries the
   * link to the chain behind it, and counting that one in would make the
   * trim below free a chain the queue still holds.
   */

  next = iob;
  for (; ; )
    {
      ninqueue++;
      penultimate = next;
      if (remain > 0)
        {
          nrequire++;
          remain -= IOB_BUFSIZE(next) - next->io_offset;
        }

      if (IOB_IS_SINGLE(next))
        {
          break;
        }

      next = IOB_LINK_GET(next);
    }

  oldtail = penultimate;
  behind  = oldtail->io_flink;

  if (remain > 0)
    {
      size_t bufsize = CONFIG_IOB_BUFSIZE;

      nrequire += (remain + bufsize - 1) / bufsize;
    }

  if (nrequire == 0)
    {
      nrequire = 1;
    }

  /* Trim inqueue entries if needed */

  if (nrequire < ninqueue)
    {
      /* Loop until complete the trim */

      next = iob;
      penultimate = NULL;

      while (next != NULL)
        {
          if (nrequire-- <= 0)
            {
              /* Detach before freeing, then give the chain boundary and the
               * link to the chain behind to the new tail.
               */

              oldtail->io_flink = NULL;

              if (penultimate != NULL)
                {
                  penultimate->io_flink = behind;
                }

              iob_free_chain(next);
              break;
            }
          else
            {
              penultimate = next;
              next = IOB_LINK_GET(next);
            }
        }
    }
  else if (nrequire > ninqueue)
    {
      /* Start from the last IOB */

      next = penultimate;

      /* Loop to extend the link */

      while (next != NULL && nrequire > ninqueue)
        {
          newnext = iob_tryalloc_with_size(IOB_BUFSIZE(iob),
                                          throttled);

          /* Add the new, empty I/O buffer to the end of the buffer chain.
           * io_flink moves to the new tail whole: it carries the chain
           * boundary (IOB_CHAIN_END) and, inside a queue, the link to the
           * chain behind.  Losing either corrupts the queue's boundaries
           * and later makes iob_add_queue()/iob_remove_queue() walk past
           * the real chain end into freed buffers.
           */

          if (newnext != NULL)
            {
              newnext->io_flink = next->io_flink;
              next->io_flink    = newnext;
              next              = newnext;
              ninqueue++;
            }
          else
            {
              /* No more buffers available; stop extending.  The tail keeps
               * the io_flink it already has.  The pktlen adjustment below
               * accounts for the shortfall.
               */

              break;
            }
        }
    }

  iob->io_pktlen = pktlen;

  /* Update size of each iob */

  next = iob;
  while (next != NULL && pktlen >= 0)
    {
      if (pktlen + next->io_offset > IOB_BUFSIZE(next))
        {
          len = IOB_BUFSIZE(next) - next->io_offset;
        }
      else
        {
          len = pktlen;
        }

      next->io_len = len;
      pktlen      -= len;
      next         = IOB_LINK_GET(next);
    }

  /* Adjust final pktlen if it's not fully increased (e.g. alloc fail) */

  iob->io_pktlen -= pktlen;

  return iob->io_pktlen;
}
