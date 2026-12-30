/****************************************************************************
 * boards/risc-v/esp32p4/esp32p4-tab5/src/pxsdmmc_transfer.c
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

#include "pxsdmmc_transfer.h"
#include <errno.h>
#include <stdint.h>
#include <string.h>

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: valid_ops
 *
 * Description:
 *   Check that mandatory host callbacks are present.
 *
 * Input Parameters:
 *   o - Host callbacks
 *
 * Returned Value:
 *   True if the check succeeds, otherwise false.
 ****************************************************************************/

static bool valid_ops(const struct pxsd_host_ops_s *o)
{
  return o && o->dma_alloc && o->dma_free && o->dma_capable &&
         o->invalidate_after_read && o->read_sectors_dma &&
         o->set_card_bus_width && o->set_host_bus_width &&
         o->set_card_clock_khz && o->lock && o->unlock;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: pxsd_transport_init
 *
 * Description:
 *   Initialize transfer state and reserve aligned DMA storage.
 *
 * Input Parameters:
 *   p - Transport state
 *   op - Transport callbacks
 *   opaque - Host context
 *   capacity_sectors - Card capacity in sectors
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL, -ENOMEM.
 ****************************************************************************/

int pxsd_transport_init(struct pxsd_transport_s *p,
                        const struct pxsd_host_ops_s *op, void *opaque,
                        uint64_t capacity_sectors)
{
  void *dma = NULL;
  size_t chunk;

  if (!p || !valid_ops(op) || !capacity_sectors || p->initialized)
    {
      return -EINVAL;
    }

  memset(p, 0, sizeof(*p));
  p->op = *op;
  p->opaque = opaque;
  p->capacity_sectors = capacity_sectors;
  /* Tab5 R5 internal SRAM is heavily occupied by AMP/PPA. Prefer 8KiB,
   * but fall back down to 512B without shifting the allocation into
   * non-DMA-capable PSRAM. Never allocate a larger hidden bounce buffer.
   */

  for (chunk = PXSD_DMA_CHUNK_BYTES; chunk >= PXSD_SECTOR_SIZE; chunk /= 2)
    {
      dma = p->op.dma_alloc(opaque, PXSD_DMA_ALIGNMENT, chunk);
      if (dma && ((uintptr_t)dma % PXSD_DMA_ALIGNMENT) == 0 &&
          p->op.dma_capable(opaque, dma, chunk))
        {
          p->dma_chunk_sectors = (unsigned int)(chunk / PXSD_SECTOR_SIZE);
          break;
        }

      if (dma)
        {
          p->op.dma_free(opaque, dma);
        }

      dma = NULL;
    }

  if (!dma)
    {
      memset(p, 0, sizeof(*p));
      return -ENOMEM;
    }

  p->dma_buffer = (uint8_t *)dma;
  p->owns_dma = true;
  p->initialized = true;
  p->state = PXSD_ONE_BIT;
  return 0;
}

/****************************************************************************
 * Name: pxsd_transport_deinit
 *
 * Description:
 *   Release transfer storage and clear transport state.
 *
 * Input Parameters:
 *   p - Transport state
 *
 * Returned Value:
 *   None.
 ****************************************************************************/

void pxsd_transport_deinit(struct pxsd_transport_s *p)
{
  if (!p)
    {
      return;
    }

  if (p->initialized && p->owns_dma && p->dma_buffer)
    {
      p->op.dma_free(p->opaque, p->dma_buffer);
    }

  memset(p, 0, sizeof(*p));
}

/****************************************************************************
 * Name: pxsd_transport_switch4
 *
 * Description:
 *   Switch the card and controller to four-bit mode.
 *
 * Input Parameters:
 *   p - Transport state
 *   pins_ok - Board pin readiness
 *   card_supports4 - Four-bit card capability
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EIO, -ENODEV, -ENOTSUP.
 ****************************************************************************/

int pxsd_transport_switch4(struct pxsd_transport_s *p, bool pins_ok,
                           bool card_supports4)
{
  int ret;

  if (!p || !p->initialized)
    {
      return -ENODEV;
    }

  if (p->state == PXSD_POISONED)
    {
      return -EIO;
    }

  if (p->state == PXSD_FOUR_BIT)
    {
      return 0;
    }

  if (!pins_ok || !card_supports4)
    {
      return -ENOTSUP;
    }

  ret = p->op.lock(p->opaque);
  if (ret < 0)
    {
      return ret;
    }

  ret = p->op.set_card_clock_khz(p->opaque, 400u);
  if (ret < 0)
    {
      goto unlock;
    }

  ret = p->op.set_card_bus_width(p->opaque, 4u); /* ACMD6 */
  if (ret < 0)
    {
      goto unlock;
    }

  /* After ACMD6 the card is in 4bit while the host may not be; on ANY
   * subsequent failure no further commands may be sent in this session.
   */

  p->state = PXSD_POISONED;
  ret = p->op.set_host_bus_width(p->opaque, 4u);
  if (ret < 0)
    {
      goto unlock;
    }

  ret = p->op.set_card_clock_khz(p->opaque, 20000u);
  if (ret < 0)
    {
      goto unlock;
    }

  p->state = PXSD_FOUR_BIT;
unlock:
  p->op.unlock(p->opaque);
  return ret;
}

/****************************************************************************
 * Name: pxsd_transport_read
 *
 * Description:
 *   Read sectors in bounded chunks under the transport lock.
 *
 * Input Parameters:
 *   p - Transport state
 *   lba - First logical sector
 *   sectors - Number of sectors
 *   dst - Receive buffer
 *
 * Returned Value:
 *   Zero on success or a negative error code on failure. Local errors
 *   include -EINVAL, -EIO, -ENODEV.
 ****************************************************************************/

int pxsd_transport_read(struct pxsd_transport_s *p, uint64_t lba,
                        unsigned int sectors, void *dst)
{
  unsigned int done = 0;
  int ret;
  uint8_t *out = (uint8_t *)dst;

  if (!p || !p->initialized || p->state == PXSD_POISONED)
    {
      return -ENODEV;
    }

  if (!sectors)
    {
      return 0;
    }

  if (!dst || lba >= p->capacity_sectors ||
      (uint64_t)sectors > p->capacity_sectors - lba || lba > UINT32_MAX ||
      (uint64_t)sectors > (uint64_t)UINT32_MAX + 1 - lba ||
#if SIZE_MAX <= UINT32_MAX
      (uint64_t)sectors > SIZE_MAX / PXSD_SECTOR_SIZE ||
#endif
      false)
    {
      return -EINVAL;
    }

  ret = p->op.lock(p->opaque);
  if (ret < 0)
    {
      return ret;
    }

  if (p->state == PXSD_POISONED)
    {
      p->op.unlock(p->opaque);
      return -EIO;
    }
  while (done < sectors)
    {
      unsigned int n = sectors - done;
      size_t bytes;

      if (n > p->dma_chunk_sectors)
        {
          n = p->dma_chunk_sectors;
        }

      bytes = (size_t)n * PXSD_SECTOR_SIZE;
      ret = p->op.read_sectors_dma(p->opaque, (uint32_t)(lba + done), n,
                                   p->dma_buffer);
      if (ret >= 0)
        {
          ret =
              p->op.invalidate_after_read(p->opaque, p->dma_buffer, bytes);
        }

      if (ret < 0)
        {
          p->state = PXSD_POISONED;
          p->write_enabled = false;
          break;
        }

      memcpy(out + (size_t)done * PXSD_SECTOR_SIZE, p->dma_buffer, bytes);
      done += n;
    }

  p->op.unlock(p->opaque);
  return ret < 0 ? ret : 0;
}
