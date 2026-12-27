/****************************************************************************
 * mm/heapguard/hg_leak.c
 *
 * hg_leak.c - leak detection by weighted call-site features.
 *
 * Four weighted features (all capped to avoid one huge block drowning out
 * the truly dangerous "leak 40 small blocks in a loop" pattern):
 *
 *   f_age  = min(age_seconds, 60)        age of current live episode at
 * site
 *   f_dup  = min(live_count, 32)         how many live blocks from same
 * site
 *   f_size = min(live_bytes / 256, 64)   total live bytes at site
 *   f_grow = min(alloc - free, 32)       net growth (only-in, never-out)
 *
 *   score  = Wage*f_age + Wdup*f_dup + Wsize*f_size + Wgrow*f_grow
 *   score >= threshold  -> warn, print Top-N suspects by score
 *
 * Sites are hash-indexed (O(1) lookup on the hot path) and capped at
 * HG_MAX_SITES so detector memory stays bounded in long-running programs.
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include "hg_internal.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define HG_SITE_HASH_BITS 8
#define HG_SITE_HASH_SIZE (1u << HG_SITE_HASH_BITS)
#define HG_MAX_SITES      512

static struct hg_site_s *g_sites;
static struct hg_site_s *g_site_hash[HG_SITE_HASH_SIZE];
static int               g_site_count;

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define HG_CAP(v, c)  ((v) > (c) ? (c) : (v))

static unsigned int site_hash(const void *key)
{
  uintptr_t v = (uintptr_t)key >> 2;
  v ^= v >> HG_SITE_HASH_BITS;
  return (unsigned int)(v & (HG_SITE_HASH_SIZE - 1));
}

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static struct hg_site_s *site_find_or_create(struct hg_block_s *b,
                                             int create)
{
  struct hg_site_s *s;
  void *key = b->alloc_depth > 0 ? b->alloc_stack[0] : NULL;
  unsigned int h = site_hash(key);
  int i;

  for (s = g_site_hash[h]; s != NULL; s = s->hash_next)
    {
      if (s->site == key)
        {
          return s;
        }
    }

  if (create == 0 || g_site_count >= HG_MAX_SITES)
    {
      return NULL;
    }

  s = (struct hg_site_s *)hg_port_raw_alloc(sizeof(struct hg_site_s));
  if (s == NULL)
    {
      return NULL;
    }

  hg_port_raw_memset(s, 0, sizeof(struct hg_site_s));
  s->site = key;
  s->first_tick = b->alloc_tick;
  s->first_live_tick = b->alloc_tick;
  s->depth = b->alloc_depth;
  for (i = 0; i < b->alloc_depth && i < HG_MAX_BT; i++)
    {
      s->stack[i] = b->alloc_stack[i];
    }

  s->hash_next = g_site_hash[h];
  g_site_hash[h] = s;
  s->next = g_sites;
  g_sites = s;
  g_site_count++;
  return s;
}

/* NOTE: on_alloc/on_free are called from hg_alloc/hg_free WHILE the caller
 * already holds hg_port_lock().  They must NOT lock again (non-recursive
 * pthread mutex => self-deadlock).  hg_leak_scan() is called externally and
 * takes the lock itself. -------------------------------------------------
 */

void hg_leak_on_alloc(struct hg_block_s *b)
{
  struct hg_site_s *s;

  if (g_hg_cfg.leak_scan == 0)
    {
      return;
    }

  s = site_find_or_create(b, 1);
  if (s != NULL)
    {
      if (s->live == 0)
        {
          s->first_live_tick = b->alloc_tick;  /* new live episode */
        }

      s->live++;
      s->live_bytes += b->size;
      s->alloc_count++;
      s->last_tick = b->alloc_tick;
    }
}

void hg_leak_on_free(struct hg_block_s *b)
{
  struct hg_site_s *s;

  if (g_hg_cfg.leak_scan == 0)
    {
      return;
    }

  s = site_find_or_create(b, 0);
  if (s != NULL)
    {
      if (s->live > 0)
        {
          s->live--;
        }

      s->live_bytes = s->live_bytes > b->size ? s->live_bytes - b->size : 0;
      s->free_count++;
      if (s->live == 0)
        {
          s->first_live_tick = 0;     /* site clean again: reset age clock */
        }
    }
}

/* Compute weighted score for one site. ---------------------------------- */

static int site_score(struct hg_site_s *s, uint64_t now,
                      int *fa, int *fd, int *fs, int *fg)
{
  uint64_t start = s->first_live_tick ? s->first_live_tick : s->first_tick;
  uint64_t age_ms = now > start ? now - start : 0;
  uint64_t age_s  = age_ms / 1000;
  int64_t  grow   = (int64_t)s->alloc_count - (int64_t)s->free_count;

  *fa = (int)HG_CAP(age_s, 60);
  *fd = (int)HG_CAP(s->live, 32);
  *fs = (int)HG_CAP(s->live_bytes / 256, 64);
  *fg = grow > 0 ? (int)HG_CAP((uint64_t)grow, 32) : 0;

  return g_hg_cfg.w_age * (*fa)
       + g_hg_cfg.w_dup * (*fd)
       + g_hg_cfg.w_size * (*fs)
       + g_hg_cfg.w_grow * (*fg);
}

struct suspect_s
{
  struct hg_site_s *site;
  int score;
  int fa;
  int fd;
  int fs;
  int fg;
};

/* insertion-sort suspects by score descending (topn is tiny) ------------- */

static void suspect_insert(struct suspect_s *arr, int n, struct suspect_s v)
{
  int i = n - 1;

  while (i >= 0 && arr[i].score < v.score)
    {
      arr[i + 1] = arr[i];
      i--;
    }

  arr[i + 1] = v;
}

int hg_leak_scan(int verbose)
{
  struct hg_site_s *s;
  struct suspect_s  top[16];
  int ntop = 0;
  int total = 0;
  uint64_t now = hg_port_now_ms();
  char line[256];
  const char *names[4] =
  {
    "age", "dup", "size", "grow"
  };

  struct suspect_s v;
  int limit;
  int i;

  if (g_hg_cfg.leak_scan == 0)
    {
      return 0;
    }

  hg_port_lock();
  for (s = g_sites; s != NULL; s = s->next)
    {
      if (s->live == 0 || s->alloc_count < 2)
        {
          continue;                 /* not enough evidence of a leak       */
        }

      v.site = s;
      v.score = site_score(s, now, &v.fa, &v.fd, &v.fs, &v.fg);
      if (v.score >= g_hg_cfg.leak_threshold)
        {
          total++;
          if (ntop < 16)
            {
              suspect_insert(top, ntop, v);
              ntop++;
            }
        }
    }

  hg_port_unlock();

  if (verbose && total > 0)
    {
      snprintf(line, sizeof(line),
               "========== HEAPGUARD LEAK WARNING: %d suspect site(s) "
               "=========\n",
               total);
      hg_port_print(line);
      limit = ntop < g_hg_cfg.topn ? ntop : g_hg_cfg.topn;

      for (i = 0; i < limit; i++)
        {
          struct suspect_s *vp = &top[i];
          struct hg_site_s *st = vp->site;

          snprintf(line, sizeof(line),
            "[LEAK #%d] score=%d thr=%d  site=%p  live=%llu bytes=%llu "
            "alloc=%llu free=%llu\n",
            i + 1, vp->score, g_hg_cfg.leak_threshold, st->site,
            (unsigned long long)st->live,
            (unsigned long long)st->live_bytes,
            (unsigned long long)st->alloc_count,
            (unsigned long long)st->free_count);
          hg_port_print(line);
          snprintf(line, sizeof(line),
            "    features: %s=%d %s=%d %s=%d %s=%d "
            "(weights %d/%d/%d/%d)\n",
            names[0], vp->fa, names[1], vp->fd,
            names[2], vp->fs, names[3], vp->fg,
            g_hg_cfg.w_age, g_hg_cfg.w_dup,
            g_hg_cfg.w_size, g_hg_cfg.w_grow);
          hg_port_print(line);
        }
    }

  (void)names;
  return total;
}
