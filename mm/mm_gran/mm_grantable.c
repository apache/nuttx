/****************************************************************************
 * mm/mm_gran/mm_grantable.c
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
#include <strings.h>
#include <nuttx/debug.h>

#include <nuttx/bits.h>
#include <nuttx/mm/gran.h>

#include "mm_gran/mm_gran.h"
#include "mm_gran/mm_grantable.h"

#ifdef CONFIG_GRAN

/****************************************************************************
 * Preprocessors
 ****************************************************************************/

#define GATCFULL         0xffffffffu    /* a full GAT cell */
#define DEBRUJIN_NUM     0x077CB531UL   /* the de Bruijn Sequence */

/****************************************************************************
 * Private data
 ****************************************************************************/

#if !defined(CONFIG_HAVE_BUILTIN_CLZ) || !defined(CONFIG_HAVE_BUILTIN_CTZ)

/* The de Bruijn lookup table to get n from BIT(n). */

static const uint8_t DEBRUJIN_LUT[32] =
{
  0, 1, 28, 2, 29, 14, 24, 3, 30, 22, 20, 15, 25, 17, 4, 8,
  31, 27, 13, 23, 21, 19, 16, 7, 26, 12, 18, 6, 11, 5, 10, 9
};
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/* return BIT(MSB(n)) */

uint32_t msb_mask(uint32_t n)
{
  /* see https://www.geeksforgeeks.org/find-significant-set-bit-number */

  DEBUGASSERT(n);
  n |= n >> 1;
  n |= n >> 2;
  n |= n >> 4;
  n |= n >> 8;
  n |= n >> 16;

  n = ((n + 1) >> 1) | (n & (1 << ((sizeof(n) << 3)-1)));
  return n;
}

/* return BIT(LSB(n)) */

uint32_t lsb_mask(uint32_t n)
{
  DEBUGASSERT(n);
  return (-n & n) & GATCFULL;
}

/* set or clear a GAT or CBM cell with given bit mask */

static void cell_set(uint32_t *tab, uint32_t cell, uint32_t mask, bool val)
{
  if (val)
    {
      tab[cell] |= mask;
    }
  else
    {
      tab[cell] &= ~mask;
    }
}

/* set or clear a range of GAT or CBM bits */

static void gran_set_(uint32_t *tab, gatr_t *rang, bool val)
{
  uint32_t c;

  cell_set(tab, rang->sidx, rang->smask, val);
  if (rang->sidx != rang->eidx)
    {
      cell_set(tab, rang->eidx, rang->emask, val);
      c = rang->sidx + 1;
      for (; c < rang->eidx; c++)
        {
          cell_set(tab, c, GATCFULL, val);
        }
    }

  return;
}

/* Return the first granule at or above posi and below limit that is in the
 * given state, or limit if there is none.  Look at one GAT cell at a time.
 */

static size_t gran_next(const gran_t *gran, size_t posi, size_t limit,
                        bool used)
{
  size_t width = GATC_BITS(gran);
  size_t c = posi / width;
  uint32_t v;

  if (posi >= limit)
    {
      return limit;
    }

  v = used ? gran->gat[c] : ~gran->gat[c];
  v &= ~(BIT(posi % width) - 1);

  while (v == 0)
    {
      c++;
      if (c * width >= limit)
        {
          return limit;
        }

      v = used ? gran->gat[c] : ~gran->gat[c];
    }

  posi = c * width + ffsl(v) - 1;
  return posi < limit ? posi : limit;
}

static bool gran_test(const uint32_t *tab, size_t posi)
{
  return (tab[posi >> 5] & BIT(posi & 31)) != 0;
}

static void gran_bit_clear(uint32_t *tab, size_t posi)
{
  tab[posi >> 5] &= ~BIT(posi & 31);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* prepare given GAT range instance for later use. */

int gran_range(const gran_t *gran, size_t posi, size_t size,
               gatr_t *rang)
{
  uint8_t soff;        /* offset of bit in starting cell */
  uint8_t eoff;        /* offset of bit in ending cell */

  if (!gran || gran->ngranules < posi + size)
    {
      return -EINVAL;
    }

  if (rang == NULL)
    {
      return -ENOMEM;
    }

  rang->width = GATC_BITS(gran);

  rang->sidx = posi / rang->width;
  soff = posi % rang->width;

  posi += size - 1;
  rang->eidx = posi / rang->width;
  eoff = posi % rang->width;

  rang->smask = ~(BIT(soff) - 1);
  rang->emask = (BIT(eoff) - 1) | BIT(eoff);

  if (rang->sidx == rang->eidx)
    {
      rang->smask &= rang->emask;  /* combine the masks */
      rang->emask = rang->smask;
    }

  return OK;
}

/* checks if a range of granule matches the expected status */

bool gran_match(const gran_t *gran, size_t posi, size_t size, bool used,
                size_t *mpos)
{
  uint32_t c;   /* cell index */
  uint32_t v;   /* masked cell value */
  uint32_t e;   /* expected cell value */
  gatr_t   r;   /* range helper */

  if (gran_range(gran, posi, size, &r) < 0)
    {
      memset(&r, 0, sizeof(r));
    }

  /* check the ending cell */

  c = r.eidx;
  e = used ? r.emask : 0;
  v = gran->gat[c] & r.emask;
  if (v != e)
    {
      goto failure;
    }

  if (r.sidx == r.eidx)
    {
      return true;
    }

  /* check cells in between */

  c = r.eidx - 1;
  e = used ? GATCFULL : 0;
  for (; c > r.sidx; c--)
    {
      v = gran->gat[c];
      if (v != e)
        {
          goto failure;
        }
    }

  /* check the starting cell */

  c = r.sidx;
  e = used ? r.smask : 0;
  v = gran->gat[c] & r.smask;
  if (v != e)
    {
      goto failure;
    }

  return true;

failure:

  if (mpos && !used)
    {
      size_t tmp;

      /* v holds only the used bits inside the range.  A used bit above the
       * range must not move the search past the free bits below it.
       */

      DEBUGASSERT(v);

      if (v == GATCFULL)
        {
          /* Handle full GAT quickly */

          tmp = 31;
        }
      else
        {
          /* offset of last used when matching for free */

#ifdef CONFIG_HAVE_BUILTIN_CLZ
          tmp = 31 - __builtin_clz(v);
#else
          tmp = (uint32_t)((msb_mask(v)) * DEBRUJIN_NUM) >> 27;
          DEBUGASSERT(tmp < sizeof(DEBRUJIN_LUT));
          tmp = DEBRUJIN_LUT[tmp];
#endif
        }

      /* return the last used position to caller */

      *mpos = tmp + c * r.width;
    }

  return false;
}

/* returns granule number of free range or negative error */

int gran_search(const gran_t *gran, size_t size)
{
  size_t posi;
  size_t used;

  if (gran == NULL || gran->ngranules < size)
    {
      return -EINVAL;
    }

  /* No granule below lowfree is free: start there */

  posi = gran->lowfree;
  for (; ; )
    {
      /* The first free granule, then the first used one after it */

      posi = gran_next(gran, posi, gran->ngranules, false);
      if (gran->ngranules - posi < size)
        {
          return -ENOMEM;
        }

      used = gran_next(gran, posi, posi + size, true);
      if (used - posi >= size)
        {
          return posi;
        }

      posi = used;
    }
}

/* set a range of granules */

int gran_set(gran_t *gran, size_t posi, size_t size)
{
  gatr_t rang;
  int ret = gran_range(gran, posi, size, &rang);

  if (ret == OK)
    {
      gran_set_(gran->gat, &rang, true);

      /* The range took the lowest free granule: the next one is above it */

      if (gran->lowfree >= posi && gran->lowfree < posi + size)
        {
          gran->lowfree = posi + size;
        }

      /* The last granule of a block keeps its CBM bit clear. */

      if (gran->cbm != NULL && size > 1)
        {
          gran_range(gran, posi, size - 1, &rang);
          gran_set_(gran->cbm, &rang, true);
        }
    }

  return ret;
}

/* clear a range of granules */

int gran_clear(gran_t *gran, size_t posi, size_t size)
{
  gatr_t rang;
  int ret = gran_range(gran, posi, size, &rang);

  if (ret == OK)
    {
      gran_set_(gran->gat, &rang, false);

      if (posi < gran->lowfree)
        {
          gran->lowfree = posi;
        }

      if (gran->cbm != NULL)
        {
          gran_set_(gran->cbm, &rang, false);

          /* A block cut on its right side now ends at posi - 1. */

          if (posi > 0 && gran_test(gran->gat, posi - 1))
            {
              gran_bit_clear(gran->cbm, posi - 1);
            }
        }
    }

  return ret;
}

/* tell whether posi is the first granule of an allocated block */

bool gran_is_start(const gran_t *gran, size_t posi)
{
  if (posi >= gran->ngranules || !gran_test(gran->gat, posi))
    {
      return false;
    }

  return posi == 0 || !gran_test(gran->gat, posi - 1) ||
         !gran_test(gran->cbm, posi - 1);
}

/* return the number of granules of the block starting at posi */

size_t gran_block_len(const gran_t *gran, size_t posi)
{
  size_t i = posi;
  uint32_t v;

  for (; ; )
    {
      v = ~gran->cbm[i >> 5] & (GATCFULL << (i & 31));
      if (v != 0)
        {
          i = (i & ~31) + ffs(v) - 1;
          break;
        }

      i = (i & ~31) + 32;
    }

  DEBUGASSERT(i < gran->ngranules);
  return i - posi + 1;
}

#endif /* CONFIG_GRAN */
