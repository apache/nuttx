/****************************************************************************
 * mm/mempool/mempool_multiple.c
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

#include <assert.h>
#include <strings.h>
#include <syslog.h>
#include <sys/param.h>

#include <nuttx/mutex.h>
#include <nuttx/nuttx.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mm/mempool.h>
#include <nuttx/mm/kasan.h>

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct mpool_dict_s
{
  FAR struct mempool_s *pool; /* Record pool when expanding */
  FAR void             *addr; /* Record expand memary address */
  size_t                size; /* Record expand memary size */
};

struct mpool_chunk_s
{
  sq_entry_t entry;
  FAR void *start;
  FAR void *next;
  FAR void *end;
  size_t used;
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static inline FAR struct mempool_s *
mempool_multiple_find(FAR struct mempool_multiple_s *mpool, size_t size)
{
  FAR struct mempool_s *ret = NULL;
  size_t right;
  size_t left = 0;
  size_t mid;

  if (mpool != NULL)
    {
      size = size + mpool->headsize;
      right = mpool->npools;
      if (mpool->delta != 0u)
        {
          left = mpool->pools[0].blocksize;
          if (left >= size)
            {
              ret = &mpool->pools[0];
            }
          else
            {
              if (size - left > SIZE_MAX - (mpool->delta - 1u))
                {
                  ret = NULL;
                }
              else
                {
                  mid = (size - left + mpool->delta - 1u) /
                        mpool->delta;
                  ret = mid < right ? &mpool->pools[mid] : NULL;
                }
            }
        }
      else
        {
          while (left < right)
            {
              mid = (left + right) >> 1;
              if (mpool->pools[mid].blocksize >= size)
                {
                  right = mid;
                }
              else
                {
                  left = mid + 1u;
                }
            }

          if (left != mpool->npools)
            {
              ret = &mpool->pools[left];
            }
        }
    }

  return ret;
}

static FAR void *
mempool_multiple_alloc_chunk(FAR struct mempool_multiple_s *mpool,
                             size_t align, size_t size)
{
  FAR char *ret = NULL;

  if (mpool->chunksize <= mpool->expandsize)
    {
      ret = mpool->alloc(mpool->arg, align, size);
      if (ret)
        {
          mpool->alloced += mpool->alloc_size(mpool->arg, ret);
        }
    }
  else
    {
      FAR struct mpool_chunk_s *chunk;

      chunk = (FAR struct mpool_chunk_s *)sq_peek(&mpool->chunk_queue);

      if (chunk != NULL)
        {
          ret = (FAR char *)ALIGN_UP((uintptr_t)(FAR char *)chunk->next,
                                                            align);
        }

      while (chunk == NULL || ret == NULL ||
             (FAR char *)chunk->end < ret ||
             size > (size_t)((FAR char *)chunk->end - ret))
        {
          size_t chunksize;
          FAR char *tmp;

          chunksize = mpool->init_chunksize != mpool->chunksize ?
                       mpool->init_chunksize : mpool->chunksize;
          tmp = mpool->alloc(mpool->arg, mpool->expandsize,
                             chunksize + sizeof(struct mpool_chunk_s));

          if (tmp == NULL)
            {
              ret = NULL;
              break;
            }

          mpool->init_chunksize = mpool->chunksize;
          mpool->alloced += mpool->alloc_size(mpool->arg, tmp);
          chunk = (FAR struct mpool_chunk_s *)(tmp + chunksize);
          chunk->end = tmp + chunksize;
          chunk->start = tmp;
          chunk->next = tmp;
          chunk->used = 0;
          sq_addfirst(&chunk->entry, &mpool->chunk_queue);
          ret = (FAR char *)ALIGN_UP((uintptr_t)(FAR char *)chunk->next,
                                                            align);
        }

      if (ret != NULL)
        {
          chunk->used++;
          chunk->next = (FAR char *)ret + size;
        }
    }

  return ret;
}

static void
mempool_multiple_free_chunk(FAR struct mempool_multiple_s *mpool,
                            FAR void *ptr)
{
  FAR struct mpool_chunk_s *chunk;
  FAR sq_entry_t *entry;

  if (mpool->chunksize <= mpool->expandsize)
    {
      mpool->free(mpool->arg, ptr);
    }
  else
    {
      if (nxrmutex_lock(&mpool->lock) >= 0)
        {
          sq_for_every(&mpool->chunk_queue, entry)
            {
              chunk = (FAR struct mpool_chunk_s *)entry;
              if (ptr >= chunk->start && ptr < chunk->next)
                {
                  if (--chunk->used == 0u)
                    {
                      sq_rem(&chunk->entry, &mpool->chunk_queue);
                      mpool->free(mpool->arg, chunk->start);
                    }

                  break;
                }
            }

          nxrmutex_unlock(&mpool->lock);
        }
    }
}

static FAR void *mempool_multiple_alloc_callback(FAR struct mempool_s *pool,
                                                 size_t size)
{
  FAR struct mempool_multiple_s *mpool = pool->priv;
  FAR void *ret = NULL;
  size_t row;
  size_t col;
  size_t align;

  if (nxrmutex_lock(&mpool->lock) >= 0)
    {
      align = MAX(pool->expandsize + mpool->minpoolsize, MM_ALIGN);
      ret = mempool_multiple_alloc_chunk(mpool, align,
              mpool->minpoolsize + size);
      if (ret != NULL && mpool->dict != NULL)
        {
          row = mpool->dict_used >> mpool->dict_col_num_log2;

          if (row >= mpool->dict_row_num)
            {
              /* No dictionary row is left for another allocation */

              mempool_multiple_free_chunk(mpool, ret);
              ret = NULL;
            }
          else
            {
              col = mpool->dict_used - (row << mpool->dict_col_num_log2);

              if (mpool->dict[row] == NULL)
                {
                  mpool->dict[row] =
                    mempool_multiple_alloc_chunk(
                      mpool, sizeof(uintptr_t),
                      (1u << mpool->dict_col_num_log2) *
                      sizeof(struct mpool_dict_s));
                }

              if (mpool->dict[row] == NULL)
                {
                  /* The dictionary entry cannot be recorded, give the
                   * allocated chunk back instead of dereferencing NULL.
                   */

                  mempool_multiple_free_chunk(mpool, ret);
                  ret = NULL;
                }
              else
                {
                  mpool->dict[row][col].pool = pool;
                  mpool->dict[row][col].addr = ret;
                  mpool->dict[row][col].size = mpool->minpoolsize + size;
                  *(FAR size_t *)ret = mpool->dict_used++;
                }
            }
        }

      if (ret != NULL)
        {
          ret = (FAR char *)ret + mpool->minpoolsize;
        }

      nxrmutex_unlock(&mpool->lock);
    }

  return ret;
}

static void mempool_multiple_free_callback(FAR struct mempool_s *pool,
                                           FAR void *addr)
{
  FAR struct mempool_multiple_s *mpool = pool->priv;

  mempool_multiple_free_chunk(mpool,
                              (FAR char *)addr - mpool->minpoolsize);
}

/****************************************************************************
 * Name: mempool_multiple_get_dict
 *
 * Description:
 *   Obtain the dict through mpool and blk
 *
 * Input Parameters:
 *   mpool - The handle of the multiple memory pool to be used.
 *   blk   - The pointer of memory block.
 *
 * Returned Value:
 *   Address of the dict to be used or NULL is not find.
 *
 ****************************************************************************/

static FAR struct mpool_dict_s *
mempool_multiple_get_dict(FAR struct mempool_multiple_s *mpool,
                          FAR void *blk)
{
  FAR struct mpool_dict_s *ret = NULL;
  FAR char *addr;
  size_t index;
  size_t row;
  size_t col;

  if (mpool != NULL && blk != NULL && mpool->dict != NULL)
    {
      addr = (FAR char *)ALIGN_DOWN((uintptr_t)(FAR char *)blk,
                                     mpool->expandsize);

      /* When blk is addr, It is not a memory block allocated by mempool
       * Because the blk is need not aligned with the expandsize
       * in head memory.
       */

      if (kasan_clear_tag(blk) != kasan_clear_tag(addr))
        {
          index = *(FAR size_t *)addr;
          if (index < mpool->dict_used)
            {
              row = index >> mpool->dict_col_num_log2;
              col = index - (row << mpool->dict_col_num_log2);

              addr = kasan_clear_tag(addr);
              if (kasan_clear_tag(mpool->dict[row]) != NULL &&
                  kasan_clear_tag(mpool->dict[row][col].addr) == addr &&
                  ((size_t)((FAR char *)kasan_clear_tag(blk) -
                   (FAR char *)addr) < mpool->dict[row][col].size))
                {
                  ret = &mpool->dict[row][col];
                }
            }
        }
    }

  return ret;
}

/****************************************************************************
 * Name: mempool_multiple_pool_check
 *
 * Description:
 *   Check the pool is valid in multiple_pool
 *
 * Input Parameters:
 *   mpool - The handle of the multiple memory pool to be used.
 *   pool  - The pointer of pool to be checked.
 *
 * Returned Value:
 *   True if the pool pointer is valid, or false if not.
 *
 ****************************************************************************/

static bool
mempool_multiple_pool_check(FAR struct mempool_multiple_s *mpool,
                            FAR struct mempool_s *pool)
{
  FAR struct mempool_s *start = &mpool->pools[0];
  FAR struct mempool_s *end = &mpool->pools[mpool->npools - 1];
  bool ret = false;

  if (pool >= start && pool <= end &&
      ((uintptr_t)pool - (uintptr_t)start) % sizeof(struct mempool_s) == 0)
    {
      ret = true;
    }

  return ret;
}

/****************************************************************************
 * Name: mempool_multiple_get_pool
 *
 * Description:
 *   Obtain the pool through mpool and blk
 *
 * Input Parameters:
 *   mpool - The handle of the multiple memory pool to be used.
 *   blk   - The pointer of memory block.
 *
 * Returned Value:
 *   Address of the pool to be used or NULL is not find.
 *
 ****************************************************************************/

static FAR struct mempool_s *
mempool_multiple_get_pool(FAR struct mempool_multiple_s *mpool,
                          FAR void *blk)
{
  FAR struct mempool_s *pool = NULL;
  bool   bypass;

  if (mpool != NULL && blk != NULL && mpool->headsize != 0)
    {
      bypass = kasan_bypass(true);
      pool = *(struct mempool_s **)((uintptr_t)(FAR char *)blk -
                                      mpool->headsize);
      if (!mempool_multiple_pool_check(mpool, pool))
        {
          pool = NULL;
        }

      kasan_bypass(bypass);
    }

  return pool;
}

/****************************************************************************
 * Name: mempool_multiple_check
 *
 * Description:
 *   Check the blk is in the pool
 *
 * Input Parameters:
 *   mpool - The handle of the multiple memory pool to be used.
 *   blk   - The pointer of memory block.
 *
 ****************************************************************************/

static void mempool_multiple_check(FAR struct mempool_s *pool,
                                   FAR void *blk)
{
  FAR struct mempool_multiple_s *mpool = pool->priv;

  /* Only dictionary-backed blocks can be resolved; a pool with a static
   * initialbase, or a configuration with a head size and hence no dictionary
   * at all, has nothing to look up here.
   */

  if (mpool->dict != NULL && pool->initialbase == NULL)
    {
      DEBUGASSERT(mempool_multiple_get_dict(mpool, blk));
    }
}

/****************************************************************************
 * Name: mempool_multiple_find_fixed
 *
 * Description:
 *   Find the pool that carved a block out of its static initialbase.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   blk   - The pointer of memory block.
 *
 * Returned Value:
 *   The owning pool, or NULL when the block is not in a static base.
 *
 ****************************************************************************/

static FAR struct mempool_s *
mempool_multiple_find_fixed(FAR struct mempool_multiple_s *mpool,
                            FAR void *blk)
{
  FAR struct mempool_s *pools = mpool->pools;
  FAR char *addr = blk;
  size_t i;

  for (i = 0; i < mpool->npools; i++)
    {
      FAR char *base = pools[i].initialbase;

      if (base != NULL && addr >= base && addr < base + pools[i].initialsize)
        {
          return pools + i;
        }
    }

  return NULL;
}

/****************************************************************************
 * Name: mempool_multiple_block_pool
 *
 * Description:
 *   Find the pool that handed out blk when the dictionary has no entry for
 *   it, which is the case for every block carved from a static initialbase
 *   and for every configuration with a head size.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   blk   - The pointer of memory block.
 *
 * Returned Value:
 *   The owning pool, or NULL when the block is not in a static base.
 *
 ****************************************************************************/

static FAR struct mempool_s *
mempool_multiple_block_pool(FAR struct mempool_multiple_s *mpool,
                            FAR void *blk)
{
  FAR struct mempool_s *pool = mempool_multiple_get_pool(mpool, blk);

  if (pool == NULL)
    {
      pool = mempool_multiple_find_fixed(mpool, blk);
    }

  return pool;
}

/****************************************************************************
 * Name: mempool_multiple_deinit_pool
 *
 * Description:
 *   Deinit one pool and release the block mempool_multiple_init() took from
 *   the alloc callback to back it. mempool_deinit() only frees ibase and the
 *   expansion chunks, since a plain pool's initialbase points at storage the
 *   caller owns.
 *
 * Input Parameters:
 *   pool - The mempool to deinit.
 *
 ****************************************************************************/

static void mempool_multiple_deinit_pool(FAR struct mempool_s *pool)
{
  DEBUGVERIFY(mempool_deinit(pool));

  if (pool->initialbase != NULL)
    {
      mempool_multiple_free_callback(pool, pool->initialbase);
      pool->initialbase = NULL;
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mempool_multiple_init
 *
 * Description:
 *   Initialize multiple memory pool, each element represents a memory pool.
 *   The user needs to specify the initialization information of each mempool
 *   in the array, including blocksize, initialsize, expandsize, wait.
 *   These mempool will be initialized by mempool_init.
 *   The name of all mempool are "name".
 *
 *   This function will initialize the member delta by detecting the
 *   relationship between the each block size of mempool in multiple mempool.
 *
 * Input Parameters:
 *   name            - The name of memory pool.
 *   config          - The mempool config info.
 *   alloc           - The alloc memory function for multiples pool.
 *   alloc_size      - Get the address size of the alloc function.
 *   free            - The free memory function for multiples pool.
 *   arg             - The alloc & free memory functions used arg.
 * Returned Value:
 *   Return an initialized multiple pool pointer on success,
 *   otherwise NULL is returned.
 *
 ****************************************************************************/

FAR struct mempool_multiple_s *
mempool_multiple_init(FAR const char *name,
                      FAR const struct mm_pool_config_s *config,
                      mempool_multiple_alloc_t alloc,
                      mempool_multiple_alloc_size_t allocsize,
                      mempool_multiple_free_t free, FAR void *arg)
{
  FAR struct mempool_multiple_s *mpool = NULL;
  FAR struct mempool_s *pools;
  size_t minpoolsize;
  size_t mempoolsize;
  size_t headsize = 0;
  size_t i;

  if (config == NULL || config->poolsize == NULL || config->npools == 0u)
    {
      return NULL;
    }

  if (!(config->expandsize & (config->expandsize - 1u)))
    {
      if (config->expandsize == 0u ||
          config->dict_expandsize < sizeof(struct mpool_dict_s))
        {
          return NULL;
        }

      minpoolsize = config->poolsize[0];
      for (i = 0; i < config->npools; i++)
        {
          if (i > 0u &&
              config->poolsize[i] < config->poolsize[i - 1u])
            {
              /* The delta calculation below assumes increasing sizes. */

              return NULL;
            }

          if (config->poolcount && config->poolcount[i])
            {
              headsize = sizeof(struct mempool_s *);
            }

          if (minpoolsize > config->poolsize[i])
            {
              minpoolsize = config->poolsize[i];
            }
        }

      /* The dictionary index sits at the start of every chunk and the
       * first block starts minpoolsize bytes later, so the chunk header
       * must be at least one index wide.
       */

      if (minpoolsize < sizeof(size_t))
        {
          minpoolsize = sizeof(size_t);
        }

      if (config->npools >
          (SIZE_MAX - sizeof(struct mempool_multiple_s)) /
          sizeof(struct mempool_s))
        {
          return NULL;
        }

      /* Subtracting minpoolsize from an expandsize smaller than it would
       * underflow pools[i].expandsize.
       */

      if (config->expandsize < minpoolsize)
        {
          return NULL;
        }

      mempoolsize = sizeof(struct mempool_multiple_s) +
                    config->npools * sizeof(struct mempool_s);
      mpool = alloc(arg, sizeof(uintptr_t), mempoolsize);
      if (mpool)
        {
          memset(mpool, 0, mempoolsize);

          pools = (FAR struct mempool_s *)
                  ((uintptr_t)mpool + sizeof(struct mempool_multiple_s));

          mpool->alloc_size = allocsize;
          mpool->expandsize = config->expandsize;
          mpool->chunksize = config->chunksize;
          mpool->init_chunksize = config->init_chunksize;
          mpool->alloc = alloc;
          mpool->free = free;
          mpool->arg = arg;
          mpool->alloced = allocsize(arg, mpool);
          sq_init(&mpool->chunk_queue);
          mpool->pools = pools;
          mpool->npools = config->npools;
          mpool->minpoolsize = minpoolsize;
          mpool->headsize = headsize;
          nxrmutex_init(&mpool->lock);

          for (i = 0; i < config->npools; i++)
            {
              pools[i].blocksize = config->poolsize[i] +
                                   mpool->headsize;
              pools[i].throttle = config->throttle;
              pools[i].priv = mpool;
              if (config->poolcount && config->poolcount[i] != 0)
                {
                  pools[i].expandsize = 0;
                  pools[i].initialsize =
                              MEMPOOL_REALBLOCKSIZE(pools[i].blocksize) *
                              config->poolcount[i] + MEMPOOL_HEADER_SIZE;
                  pools[i].initialbase = mempool_multiple_alloc_callback(
                                          &pools[i],
                                          pools[i].initialsize);
                  if (pools[i].initialbase == NULL)
                    {
                      break;
                    }

                  mpool->alloced += pools[i].initialsize;
                }
              else
                {
                  pools[i].expandsize = config->expandsize -
                                        mpool->minpoolsize;
                }

              pools[i].name = name;
              pools[i].alloc = mempool_multiple_alloc_callback;
              pools[i].free = mempool_multiple_free_callback;
              pools[i].check = mempool_multiple_check;
#ifdef CONFIG_MM_HEAP_MEMPOOL_WAIT_RELEASE
              pools[i].wait = true;
#else
              pools[i].wait = false;
#endif
              if (mempool_init(pools + i) >= 0)
                {
                  if (i + 1u != config->npools)
                    {
                      size_t delta = config->poolsize[i + 1u] -
                                     config->poolsize[i];

                      if (i == 0u)
                        {
                          mpool->delta = delta;
                        }
                      else if (delta != mpool->delta)
                        {
                          mpool->delta = 0;
                        }
                    }
                }
              else
                {
                  break;
                }
            }

          if (i < config->npools)
            {
              if (pools[i].initialbase != NULL)
                {
                  mempool_multiple_free_callback(pools + i,
                                                pools[i].initialbase);
                }

              while (i-- >= 1u)
                {
                  mempool_multiple_deinit_pool(pools + i);
                }

              free(arg, mpool);
              mpool = NULL;
            }
          else if (mpool->headsize == 0)
            {
              mpool->dict_col_num_log2 = fls(config->dict_expandsize /
                                            sizeof(struct mpool_dict_s));

              mpool->dict_row_num = config->dict_expandsize /
                                    sizeof(FAR struct mpool_dict_s *);
              mpool->dict =
                  mempool_multiple_alloc_chunk(
                    mpool, sizeof(FAR struct mpool_dict_s *),
                    sizeof(FAR struct mpool_dict_s *) * mpool->dict_row_num);
              if (mpool->dict)
                {
                  memset(mpool->dict, 0, mpool->dict_row_num *
                                         sizeof(FAR struct mpool_dict_s *));
                }
              else
                {
                  while (i > 0u)
                    {
                      mempool_multiple_deinit_pool(pools + --i);
                    }

                  free(arg, mpool);
                  mpool = NULL;
                }
            }
        }
    }

  return mpool;
}

/****************************************************************************
 * Name: mempool_multiple_alloc_throttled
 *
 * Description:
 *   Allocate an block from specific multiple memory pool.
 *   If the mempool of the corresponding size doesn't have free block,
 *   it will continue to alloc memory for a larger memory pool until last
 *   mempool in multiple mempools.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   size  - The size of alloc blk.
 *   timeout - The maximum time (ms) to wait for a buffer to become
 *             available.
 *   throttled - The flag to indicate whether the allocation is throttled.
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

FAR void *
mempool_multiple_alloc_throttled(FAR struct mempool_multiple_s *mpool,
                                 size_t size, unsigned int timeout,
                                 bool throttled)
{
  FAR struct mempool_s *end;
  FAR struct mempool_s *pool;
  FAR void *blk = NULL;

  pool = mempool_multiple_find(mpool, size);
  if (pool != NULL)
    {
      end = mpool->pools + mpool->npools;
      do
        {
          blk = mempool_allocate_throttled(pool, timeout, throttled);

          if (blk)
            {
              if (mpool->headsize)
                {
                  *(struct mempool_s **)blk = pool;
                  blk = (void *)((uintptr_t)(char *)blk + mpool->headsize);
                }

              break;
            }
        }
      while (++pool < end);
    }

  return blk;
}

/****************************************************************************
 * Name: mempool_multiple_realloc
 *
 * Description:
 *   Change the size of the block memory pointed to by oldblk to size bytes.
 *
 * Input Parameters:
 *   mpool  - The handle of multiple memory pool to be used.
 *   oldblk - The pointer to change the size of the block memory.
 *   size   - The size of alloc blk.
 *
 * Returned Value:
 *   The pointer to the allocated block on success; NULL on any failure.
 *
 ****************************************************************************/

FAR void *mempool_multiple_realloc(FAR struct mempool_multiple_s *mpool,
                                   FAR void *oldblk, size_t size)
{
  FAR struct mpool_dict_s *dict;
  FAR void *blk = NULL;

  if (oldblk == NULL)
    {
      blk = mempool_multiple_alloc(mpool, size);
    }
  else
    {
      dict = mempool_multiple_get_dict(mpool, oldblk);
      if (dict != NULL)
        {
          if (size > 0 && mempool_multiple_find(mpool, size) == dict->pool)
            {
              blk = oldblk;
            }
          else
            {
              blk = mempool_multiple_alloc(mpool, size);
              if (blk != NULL && oldblk != NULL)
                {
                  size_t blocksize = MEMPOOL_REALBLOCKSIZE(
                                       dict->pool->blocksize);
                  size_t offset;

                  /* A block returned by mempool_multiple_memalign() starts
                   * inside its pool block.  Copy only the rest of that
                   * block so the read stays inside the allocation.
                   */

                  offset = (size_t)((FAR char *)kasan_clear_tag(oldblk) -
                           ((FAR char *)kasan_clear_tag(dict->addr) +
                            mpool->minpoolsize)) % blocksize;
#ifdef CONFIG_MM_RECORD
                  offset -= MEMPOOL_RECORD_SIZE;
#endif
                  if (offset < dict->pool->blocksize)
                    {
                      size = MIN(size, dict->pool->blocksize - offset);
                      memcpy(blk, oldblk, size);
                    }

                  mempool_multiple_free(mpool, oldblk);
                }
            }
        }
      else
        {
          FAR struct mempool_s *pool = mempool_multiple_block_pool(mpool,
                                                                   oldblk);

          if (pool != NULL)
            {
              if (size > 0 && mempool_multiple_find(mpool, size) == pool)
                {
                  blk = oldblk;
                }
              else
                {
                  blk = mempool_multiple_alloc(mpool, size);
                  if (blk != NULL)
                    {
                      memcpy(blk, oldblk,
                             MIN(size, pool->blocksize - mpool->headsize));
                      mempool_multiple_free(mpool, oldblk);
                    }
                }
            }
        }
    }

  return blk;
}

/****************************************************************************
 * Name: mempool_multiple_free
 *
 * Description:
 *   Release a memory block to the multiple memory pool. The blk must have
 *   been returned by a previous call to mempool_multiple_alloc.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   blk  - The pointer of memory block.
 *
 * Returned Value:
 *   Zero on success; Negative number on any failure.
 *
 ****************************************************************************/

int mempool_multiple_free(FAR struct mempool_multiple_s *mpool,
                          FAR void *blk)
{
  FAR struct mpool_dict_s *dict;
  FAR struct mempool_s *pool = NULL;
  int ret = -EINVAL;
  FAR char *start;

  dict = mempool_multiple_get_dict(mpool, blk);
  if (dict != NULL)
    {
      start = (char *)dict->addr + mpool->minpoolsize;
      pool = dict->pool;
    }
  else
    {
      pool = mempool_multiple_get_pool(mpool, blk);
      if (pool != NULL)
        {
          start = pool->initialbase;
        }
    }

  if (pool)
    {
      blk = (FAR char *)blk - ((size_t)((FAR char *)kasan_clear_tag(blk) -
                                (FAR char *)kasan_clear_tag(start)) %
                               MEMPOOL_REALBLOCKSIZE(pool->blocksize));

#ifdef CONFIG_MM_RECORD
      blk = mempool_get_block_from_record(blk);
#endif

      mempool_release(pool, blk);
      ret = 0;
    }

  return ret;
}

/****************************************************************************
 * Name: mempool_multiple_alloc_size
 *
 * Description:
 *   Get size of memory block from multiple memory.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   blk  - The pointer of memory block.
 *
 * Returned Value:
 *   The size of memory block on success. Negative number on any failure.
 *
 ****************************************************************************/

ssize_t mempool_multiple_alloc_size(FAR struct mempool_multiple_s *mpool,
                                    FAR void *blk)
{
  FAR struct mpool_dict_s *dict;
  ssize_t ret = -EINVAL;

  DEBUGASSERT(blk != NULL);

  dict = mempool_multiple_get_dict(mpool, blk);
  if (dict != NULL)
    {
      ret = (ssize_t)dict->pool->blocksize;
    }
  else
    {
      FAR struct mempool_s *pool = mempool_multiple_block_pool(mpool, blk);

      if (pool != NULL)
        {
          ret = (ssize_t)(pool->blocksize - mpool->headsize);
        }
    }

  return ret;
}

/****************************************************************************
 * Name: mempool_multiple_memalign
 *
 * Description:
 *   This function requests more than enough space from malloc, finds a
 *   region within that chunk that meets the alignment request.
 *
 *   The alignment argument must be a power of two.
 *
 *   The memalign is special to multiple mempool because multiple mempool
 *   doesn't support split and shrink chunk operate. So When you alloc a
 *   memory block and find an aligned address in this block, you need to
 *   occupy 8 bytes before the address to save the address of the padding
 *   size and pool to ensure correct use in realloc and free operations.
 *   So we will use bit1 in the previous address of the address to represent
 *   that it is applied by memalign.
 *
 * Input Parameters:
 *   mpool     - The handle of multiple memory pool to be used.
 *   alignment - The alignment request of memory block.
 *   size      - The size of alloc blk.
 *
 * Returned Value:
 *   The size of memory block.
 *
 ****************************************************************************/

FAR void *mempool_multiple_memalign(FAR struct mempool_multiple_s *mpool,
                                    size_t alignment, size_t size)
{
  FAR struct mempool_s *end;
  FAR struct mempool_s *pool;
  FAR char *ret = NULL;

  /* Validate the alignment here as well, because this function is public
   * and callers other than the heap backends can reach it directly.
   */

  if (alignment == 0u || alignment >= (SIZE_MAX / 2) ||
      (alignment & (alignment - 1u)) != 0u)
    {
      return NULL;
    }

  /* Guard against size + alignment wrapping around, which would select a
   * pool whose blocks are too small for the caller.
   */

  if (size > SIZE_MAX - alignment)
    {
      return NULL;
    }

  pool = mempool_multiple_find(mpool, size + alignment);
  if (pool != NULL)
    {
      end = mpool->pools + mpool->npools;
      do
        {
          FAR char *blk = mempool_allocate(pool, UINT_MAX);

          if (blk != NULL)
            {
              ret = (FAR char *)ALIGN_UP((uintptr_t)blk + mpool->headsize,
                                          alignment);
              if (mpool->headsize)
                {
                  *(struct mempool_s **)((uintptr_t)ret - mpool->headsize) =
                           pool;
                }

              break;
            }
        }
      while (++pool < end);
    }

  return ret;
}

/****************************************************************************
 * Name: mempool_multiple_foreach
 ****************************************************************************/

void mempool_multiple_foreach(FAR struct mempool_multiple_s *mpool,
                              mempool_multiple_foreach_t handle,
                              FAR void *arg)
{
  size_t i;

  for (i = 0; i < mpool->npools; i++)
    {
      handle(mpool->pools + i, arg);
    }
}

/****************************************************************************
 * Name: mempool_multiple_mallinfo
 ****************************************************************************/

struct mallinfo
mempool_multiple_mallinfo(FAR struct mempool_multiple_s *mpool)
{
  struct mallinfo info;
  size_t i;

  memset(&info, 0, sizeof(struct mallinfo));
  if (mpool != NULL)
    {
      if (nxrmutex_lock(&mpool->lock) >= 0)
        {
          info.arena = mpool->alloced;

          if (mpool->chunksize > mpool->expandsize)
            {
              FAR struct mpool_chunk_s *chunk;

              chunk = (FAR struct mpool_chunk_s *)
                        sq_peek(&mpool->chunk_queue);
              if (chunk != NULL)
                {
                  info.fordblks += (uintptr_t)((FAR char *)chunk->end -
                                               (FAR char *)chunk->next);
                }
            }

          nxrmutex_unlock(&mpool->lock);

          for (i = 0; i < mpool->npools; i++)
            {
              struct mempoolinfo_s poolinfo;

              mempool_info(mpool->pools + i, &poolinfo);
              info.fordblks += poolinfo.ordblks * poolinfo.sizeblks;
              info.ordblks += poolinfo.ordblks;
              info.aordblks += poolinfo.aordblks;
              if (info.mxordblk < poolinfo.sizeblks)
                {
                  info.mxordblk = poolinfo.sizeblks;
                }
            }

          /* An allocator may not report the size of its chunks; alloced
           * then stays zero while fordblks still counts the free blocks,
           * and the subtraction below would wrap.
           */

          if (mpool->alloced > info.fordblks)
            {
              info.uordblks += mpool->alloced - info.fordblks;
            }
        }
    }

  return info;
}

/****************************************************************************
 * Name: mempool_multiple_info_task
 ****************************************************************************/

struct mallinfo_task
mempool_multiple_info_task(FAR struct mempool_multiple_s *mpool,
                           FAR const struct malltask *task)
{
  size_t i;
  struct mallinfo_task info;
  struct mallinfo_task ret =
    {
      0, 0
    };

  if (mpool != NULL)
    {
      for (i = 0; i < mpool->npools; i++)
        {
          info = mempool_info_task(mpool->pools + i, task);
          ret.aordblks += info.aordblks;
          ret.uordblks += info.uordblks;
        }
    }

  return ret;
}

/****************************************************************************
 * Name: mempool_multiple_memdump
 *
 * Description:
 *   mempool_multiple_memdump returns a memory info about specified pid of
 *   task/thread. if pid equals -1, this function will dump all allocated
 *   node and output backtrace for every allocated node for this multiple
 *   mempool, if pid equals -2, this function will dump all free node for
 *   this multiple mempool, and if pid is greater than or equal to 0, will
 *   dump pid allocated node and output backtrace.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *   dump  - The information of what need dump.
 *
 ****************************************************************************/

void mempool_multiple_memdump(FAR struct mempool_multiple_s *mpool,
                              FAR const struct mm_memdump_s *dump)
{
  size_t i;

  if (mpool != NULL)
    {
      for (i = 0; i < mpool->npools; i++)
        {
          mempool_memdump(mpool->pools + i, dump);
        }
    }
}

/****************************************************************************
 * Name: mempool_multiple_deinit
 *
 * Description:
 *   Deallocate multiple memory pool.
 *
 * Input Parameters:
 *   mpool - The handle of multiple memory pool to be used.
 *
 ****************************************************************************/

void mempool_multiple_deinit(FAR struct mempool_multiple_s *mpool)
{
  size_t i;

  if (mpool != NULL)
    {
      for (i = 0; i < mpool->npools; i++)
        {
          mempool_multiple_deinit_pool(mpool->pools + i);
        }

      for (i = 0; i < mpool->dict_row_num; i++)
        {
          if (mpool->dict[i] != NULL)
            {
              mempool_multiple_free_chunk(mpool, mpool->dict[i]);
            }
          else
            {
              break;
            }
        }

      mempool_multiple_free_chunk(mpool, mpool->dict);
      mpool->dict = NULL;
      nxrmutex_destroy(&mpool->lock);
      mpool->free(mpool->arg, mpool);
    }
}

/****************************************************************************
 * Name: mempool_multiple_member
 *
 * Description:
 *   Check if an address lies in the mempool.
 *
 * Input Parameters:
 *   mpool - The handle of the multiple memory pool to be used.
 *   blk   - The pointer of memory block.
 *
 * Returned Value:
 *   true if the address is a member of the mempool.  false if not.
 *
 ****************************************************************************/

bool mempool_multiple_member(FAR struct mempool_multiple_s *mpool,
                             FAR void *blk)
{
  return (mempool_multiple_get_dict(mpool, blk) != NULL ||
          mempool_multiple_get_pool(mpool, blk) != NULL);
}
