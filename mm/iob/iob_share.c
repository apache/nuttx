/****************************************************************************
 * mm/iob/iob_share.c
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
#include <errno.h>
#include <string.h>

#include <nuttx/mm/iob.h>

#include "iob.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_duplicate
 *
 * Description:
 *   Copy a packet into buffers of the caller's own, for a holder that
 *   cannot be given a reference.
 *
 * Returned Value:
 *   The copy, or NULL if it could not be allocated.
 *
 ****************************************************************************/

static FAR struct iob_s *iob_duplicate(FAR struct iob_s *iob)
{
  FAR struct iob_s *copy;

  copy = iob_tryalloc_with_size(IOB_BUFSIZE(iob), false);
  if (copy == NULL)
    {
      return NULL;
    }

  /* Keep the headroom the original carries: the caller may be about to
   * write an L2 header into it.  Its bytes come along too -- a copy shows
   * the ones the original holds, and an allocation does not clear them, so
   * without this the two paths differ in what the headroom reads back as.
   */

  iob_reserve(copy, iob->io_offset);
  memcpy(copy->io_data, iob->io_data, iob->io_offset);

  if (iob_clone_partial(iob, iob->io_pktlen, 0, copy, 0, false, false) < 0)
    {
      iob_free_chain(copy);
      return NULL;
    }

  return copy;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: iob_ref
 *
 * Description:
 *   Make the caller a holder of a packet.
 *
 ****************************************************************************/

FAR struct iob_s *iob_ref(FAR struct iob_s *iob)
{
  FAR struct iob_s *buf;

  DEBUGASSERT(iob != NULL);

  for (buf = iob; buf != NULL; buf = iob_chain_next(buf))
    {
      uint32_t refs = atomic_add(&buf->io_refs, 1);

      DEBUGASSERT(refs < INT32_MAX);
    }

  return iob;
}

/****************************************************************************
 * Name: iob_unshare
 *
 * Description:
 *   Give the caller buffers of its own over a packet, and a payload of its
 *   own as well when it is going to trim, grow or write the packet.
 *
 ****************************************************************************/

int iob_unshare(FAR struct iob_s **iob, bool data)
{
  FAR struct iob_s *orig;
  FAR struct iob_s *copy;

  DEBUGASSERT(iob != NULL && *iob != NULL);

  orig = *iob;
  if (!IOB_IS_SHARED(orig))
    {
      return OK;
    }

  /* A head over the same payload would do when 'data' is false, but this
   * tree has no spare head to hand out, so both cases take the copy.
   */

  UNUSED(data);

  copy = iob_duplicate(orig);
  if (copy == NULL)
    {
      return -ENOMEM;
    }

  iob_free_chain(orig);
  *iob = copy;

  return OK;
}
