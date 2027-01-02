/****************************************************************************
 * mm/heapguard/hg_core.c
 *
 * hg_core.c - heap guard core: allocation hook, metadata, quarantine,
 *             canary checks, double-free / UAF / overflow detection.
 *
 * Layout of a normal (non-guarded) allocation:
 *
 *   [ struct hg_block_s ][ canary (canary_bytes) ][ user data ... ]
 *   ^                    ^                        ^
 *   base                 b->guard_tail            user (16B aligned)
 *
 * Layout of a guarded allocation (MMU path, kfence-style):
 *
 *   [ object page: obj at tail, redzone before ][ guard page PROT_NONE ]
 *   user = obj_page + page_size - size   (so right overflow hits guard
 * page)
 *
 * Memory bound: the quarantine ring is a fixed-size ring of
 * CONFIG/quarantine_slots entries.  When a slot is reused, the raw block
 * (or guard mapping + header) retained by the previous entry is actually
 * released, so detector memory stays bounded even when the target performs
 * millions of allocations (always-on requirement).
 *
 * SPDX-License-Identifier: Apache-2.0
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/hg_internal.h>
#ifdef CONFIG_HEAPGUARD_MM_TRANSPARENT
#  include "hg_mm_hook.h"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* ---------------------------- globals ---------------------------------- */

struct hg_config_s  g_hg_cfg =
{
  .enabled = 1,
  .guard_every = 0,             /* off by default; set via env/config      */
  .canary_bytes = HG_DEFAULT_CANARY,
  .quarantine_slots = HG_DEFAULT_QUARANTINE,
  .leak_scan = 1,
  .leak_threshold = 60,
  .w_age = 2, .w_dup = 3, .w_size = 1, .w_grow = 2,
  .topn = 5
};

struct hg_block_s  *g_hg_live = NULL;

#define HG_LIVE_HASH_BITS 10
#define HG_LIVE_HASH_SIZE (1u << HG_LIVE_HASH_BITS)
static struct hg_block_s *g_hg_live_hash[HG_LIVE_HASH_SIZE];
uint64_t            g_hg_seq = 0;
uint64_t            g_hg_errors = 0;
struct hg_stats_s   g_hg_stats;

/* quarantine ring (fixed slots, no dynamic alloc to stay low-overhead) --- */

static struct hg_quarantine_s *g_quar;
static int                      g_quar_cap;
static int                      g_quar_next;
static uint64_t                 g_quar_bytes;

static hg_report_cb_t g_report_cb = 0;
static int            g_initialized = 0;
static int            g_bt_depth = HG_MAX_BT;

static int hg_bt_max(void)
{
  return (g_bt_depth > 0 && g_bt_depth <= HG_MAX_BT) ?
         g_bt_depth : HG_MAX_BT;
}

#define HG_MIN(a, b)  ((a) < (b) ? (a) : (b))
#define HG_ALIGN_UP(x, a) (((x) + (a) - 1) & ~((size_t)(a) - 1))

/* ---------------------------- helpers ---------------------------------- */

static unsigned int hg_live_hash(const void *p)
{
  uintptr_t v = (uintptr_t)p >> 4;
  v ^= v >> HG_LIVE_HASH_BITS;
  v ^= v >> (HG_LIVE_HASH_BITS * 2);
  return (unsigned int)(v & (HG_LIVE_HASH_SIZE - 1));
}

void hg_insert_live(struct hg_block_s *b)
{
  unsigned int h = hg_live_hash(b->user);
  b->prev = NULL;
  b->next = g_hg_live;
  if (g_hg_live)
    {
      g_hg_live->prev = b;
    }

  g_hg_live = b;
  b->hash_next = g_hg_live_hash[h];
  g_hg_live_hash[h] = b;
}

struct hg_block_s *hg_find_live(void *user)
{
  struct hg_block_s *b;

  if (user == NULL)
    {
      return NULL;
    }

  for (b = g_hg_live_hash[hg_live_hash(user)];
       b != NULL; b = b->hash_next)
    {
      if (b->user == user)
        {
          return b;
        }
    }

  return NULL;
}

void hg_remove_live(struct hg_block_s *b)
{
  struct hg_block_s **pp;
  unsigned int h = hg_live_hash(b->user);

  /* O(1) removal from the doubly-linked live list (leak scan walks it). */

  if (b->prev)
    {
      b->prev->next = b->next;
    }
  else
    {
      g_hg_live = b->next;
    }

  if (b->next)
    {
      b->next->prev = b->prev;
    }

  b->prev = NULL;
  b->next = NULL;

  pp = &g_hg_live_hash[h];
  while (*pp && *pp != b)
    {
      pp = &(*pp)->hash_next;
    }

  if (*pp)
    {
      *pp = b->hash_next;
      b->hash_next = NULL;
    }
}

/* Canary is derived from the block's OWN sequence number, not the global
 * counter: at free time g_hg_seq has advanced, so using it would flag every
 * clean block as overflowed.
 */

static uint64_t canary_value(size_t size, uint64_t seq)
{
  return HG_CANARY_SEED ^ ((uint64_t)size << 32) ^ (seq & 0xffffffffull);
}

static void quarantine_release(struct hg_quarantine_s *q);

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* ---------------------------- lifecycle -------------------------------- */

void hg_init(void)
{
  if (g_initialized != 0)
    {
      return;
    }

  hg_port_lock();
  g_quar_cap = g_hg_cfg.quarantine_slots > 0 ? g_hg_cfg.quarantine_slots
                                              : HG_DEFAULT_QUARANTINE;
  g_quar = (struct hg_quarantine_s *)hg_port_raw_alloc(
             (size_t)g_quar_cap * sizeof(struct hg_quarantine_s));
  if (g_quar != NULL)
    {
      hg_port_raw_memset(g_quar, 0,
          (size_t)g_quar_cap * sizeof(struct hg_quarantine_s));
    }
  else
    {
      g_quar_cap = 0;             /* quarantine disabled if OOM */
    }

  g_initialized = 1;
  hg_port_unlock();

#ifdef CONFIG_HEAPGUARD_MM_TRANSPARENT
  hg_mm_enable();
#endif

  /* Install fault handler after core state is ready (Linux prototype). */

  hg_port_signal_init();
}

void hg_configure(const struct hg_config_s *cfg)
{
  int i;

  if (cfg == NULL)
    {
      return;
    }

  g_hg_cfg = *cfg;
  if (g_initialized && g_quar_cap != g_hg_cfg.quarantine_slots)
    {
      /* Reconfigure quarantine capacity, reclaiming all retained memory. */

      hg_port_lock();
      if (g_quar != NULL)
        {
          for (i = 0; i < g_quar_cap; i++)
            {
              quarantine_release(&g_quar[i]);
            }

          hg_port_raw_free(g_quar);
          g_quar = NULL;
        }

      g_quar_cap = g_hg_cfg.quarantine_slots > 0 ?
                   g_hg_cfg.quarantine_slots : 0;
      g_quar_next = 0;
      if (g_quar_cap > 0)
        {
          g_quar = (struct hg_quarantine_s *)hg_port_raw_alloc(
                     (size_t)g_quar_cap * sizeof(struct hg_quarantine_s));
          if (g_quar != NULL)
            {
              hg_port_raw_memset(g_quar, 0,
                  (size_t)g_quar_cap * sizeof(struct hg_quarantine_s));
            }
          else
            {
              g_quar_cap = 0;
            }
        }

      hg_port_unlock();
    }
}

void hg_set_report_cb(hg_report_cb_t cb)
{
  g_report_cb = cb;
}

void hg_set_stack_depth(int depth)
{
  g_bt_depth = depth;
}

uint64_t hg_error_count(void)
{
  return g_hg_errors;
}

void hg_get_stats(struct hg_stats_s *s)
{
  if (s != NULL)
    {
      *s = g_hg_stats;
    }
}

void hg_shutdown(void)
{
  /* Kept intentionally light: leak scan is the last thing a task does. */

  if (g_hg_cfg.leak_scan != 0)
    {
      hg_leak_scan(1);
    }
}

/* ---------------------------- allocation ------------------------------- */

static void fill_stack(struct hg_block_s *b)
{
  b->alloc_depth = hg_port_backtrace(b->alloc_stack, hg_bt_max());
  b->pid = hg_port_getpid();
  hg_port_getcomm(b->comm, sizeof(b->comm));
}

/* Called with hg_port_lock() held. -------------------------------------- */

static void *hg_alloc_unlocked(size_t size)
{
  struct hg_block_s *b;
  size_t total;
  unsigned char *user;
  uint64_t canary;

  /* kfence-style sampling: every Nth allocation goes to a guard page. ---- */

  if (g_hg_cfg.guard_every > 0 && size > 0 &&
      (g_hg_seq % (uint64_t)g_hg_cfg.guard_every) == 0)
    {
      b = (struct hg_block_s *)hg_port_raw_alloc(sizeof(struct hg_block_s));
      if (b != NULL)
        {
          hg_port_raw_memset(b, 0, sizeof(struct hg_block_s));
          user = (unsigned char *)hg_guard_alloc(size, b);
          if (user != NULL)
            {
              g_hg_seq++;
              b->magic = HG_MAGIC_ALIVE;
              b->size = size;
              b->seq = g_hg_seq;
              b->base = b;
              b->total = sizeof(struct hg_block_s);
              b->alloc_tick = hg_port_now_ms();
              b->user = user;
              b->guarded = 1;
              fill_stack(b);
              hg_insert_live(b);
              g_hg_stats.total_alloc++;
              g_hg_stats.guarded_alloc++;
              g_hg_stats.live_blocks++;
              hg_leak_on_alloc(b);
              return user;
            }

          hg_port_raw_free(b);    /* guard alloc failed -> fall through */
        }
    }

  /* Normal path: header + canary + user data. -------------------------- */

  total = sizeof(struct hg_block_s)
        + (size_t)g_hg_cfg.canary_bytes
        + HG_ALIGN_UP(size > 0 ? size : 1, 16) + 16;
  b = (struct hg_block_s *)hg_port_raw_alloc(total);
  if (b == NULL)
    {
      return NULL;
    }

  hg_port_raw_memset(b, 0, sizeof(struct hg_block_s));
  b->base = b;
  b->total = total;
  user = (unsigned char *)HG_ALIGN_UP((uintptr_t)(b + 1), 16);

  g_hg_seq++;
  b->magic = HG_MAGIC_ALIVE;
  b->size = size;
  b->seq = g_hg_seq;
  b->alloc_tick = hg_port_now_ms();
  b->user = user;
  b->guarded = 0;

  /* tail canary sits right after user bytes, before alignment slack ----- */

  canary = canary_value(size, b->seq);
  hg_port_raw_memcpy(user + size, &canary, sizeof(canary));

  fill_stack(b);
  hg_insert_live(b);

  g_hg_stats.total_alloc++;
  g_hg_stats.live_blocks++;
  hg_leak_on_alloc(b);
  return user;
}

void *hg_alloc(size_t size)
{
  void *user;

  if (g_initialized == 0)
    {
      hg_init();
    }

  if (g_hg_cfg.enabled == 0)
    {
      return hg_port_raw_alloc(size);
    }

  hg_port_lock();
  user = hg_alloc_unlocked(size);
  hg_port_unlock();
  return user;
}

/* ---------------------------- free ------------------------------------- */

static void check_canary(struct hg_block_s *b, int *overflow)
{
  uint64_t expect;
  uint64_t got;

  if (b->guarded || b->size == 0)
    {
      *overflow = 0;
      return;
    }

  expect = canary_value(b->size, b->seq);
  hg_port_raw_memcpy(&got, (unsigned char *)b->user + b->size, sizeof(got));
  *overflow = (got != expect);
}

static int quarantine_find(const void *ptr)
{
  int i;

  for (i = 0; g_quar && i < g_quar_cap; i++)
    {
      if (g_quar[i].user == ptr && g_quar[i].size > 0)
        {
          return i;
        }
    }

  return -1;
}

/* Actually return memory held by a quarantined entry.  Called when the
 * fixed-size ring evicts a slot (and inside hg_quar_reset if needed).
 */

static void quarantine_release(struct hg_quarantine_s *q)
{
  if (q == NULL || q->user == NULL)
    {
      return;
    }

  if (q->snapshot.guarded != 0)
    {
      hg_guard_release(&q->snapshot);  /* unmap guard pages + free header */
    }
  else if (q->snapshot.base != NULL)
    {
      hg_port_raw_free(q->snapshot.base);
    }

  g_quar_bytes -= q->accounted;
  g_hg_stats.quarantine_bytes = g_quar_bytes;
  hg_port_raw_memset(q, 0, sizeof(*q));
}

static void quarantine_push(struct hg_block_s *b)
{
  struct hg_quarantine_s *q;
  size_t accounted;

  if (g_quar == NULL || g_quar_cap <= 0)
    {
      /* No quarantine: release immediately rather than leaking memory. */

      if (b->guarded != 0)
        {
          hg_guard_release(b);
        }
      else
        {
          hg_port_raw_free(b->base);
        }

      return;
    }

  q = &g_quar[g_quar_next];
  quarantine_release(q);        /* evict oldest slot, reclaim its memory */

  accounted = b->guarded ?
              b->total + b->page_size * 2 : b->total;
  q->user = b->user;
  q->size = b->size;
  q->accounted = accounted;
  q->snapshot = *b;             /* keep alloc stack / seq for UAF */
  q->snapshot.next = NULL;
  q->snapshot.prev = NULL;
  q->snapshot.hash_next = NULL;
  g_quar_bytes += accounted;
  g_hg_stats.quarantine_bytes = g_quar_bytes;
  g_quar_next = (g_quar_next + 1) % g_quar_cap;
}

/* Called with hg_port_lock() held. -------------------------------------- */

static void hg_free_unlocked(void *ptr, int check)
{
  struct hg_block_s *b;
  int overflow = 0;
  void *fst[HG_MAX_BT];
  int fdepth;
  int i;
  int is_df;

  if (ptr == NULL)
    {
      return;                        /* free(NULL) is legal                */
    }

  fdepth = hg_port_backtrace(fst, hg_bt_max());
  b = hg_find_live(ptr);

  if (b == NULL)
    {
      /* Not in live list: either invalid pointer or double free. --------
       * We scan the quarantine ring to tell the two apart.
 */

      is_df = (quarantine_find(ptr) >= 0 ? 1 : 0);

      g_hg_errors++;
      g_hg_stats.err_double_free += is_df;
      g_hg_stats.err_invalid_free += (is_df == 0 ? 1 : 0);
      hg_report_raw(is_df ? HG_ERR_DOUBLE_FREE : HG_ERR_INVALID_FREE,
                    NULL, ptr, fst, fdepth);
      return;                        /* do NOT really free on anomaly      */
    }

  /* Overflow check must happen BEFORE we lose the header. -------------- */

  if (check != 0)
    {
      check_canary(b, &overflow);
      if (overflow != 0)
        {
          g_hg_errors++;
          g_hg_stats.err_overflow++;
          hg_report_raw(HG_ERR_HEAP_OVERFLOW, b,
                        (unsigned char *)b->user + b->size, fst, fdepth);
        }
    }

  /* record free stack for later UAF reports ---------------------------- */

  b->free_depth = HG_MIN(fdepth, HG_MAX_BT);
  for (i = 0; i < b->free_depth; i++)
    {
      b->free_stack[i] = fst[i];
    }

  hg_leak_on_free(b);
  quarantine_push(b);

  hg_remove_live(b);
  g_hg_stats.total_free++;
  g_hg_stats.live_blocks--;

  if (b->guarded != 0)
    {
      hg_guard_free(b);              /* protect object page -> UAF fault */
    }
  else
    {
      /* poison user data so a stale pointer that is later reused is more
       * likely to explode; keep the block memory alive in quarantine until
       * its slot is evicted (bounded by quarantine_slots).
 */

      hg_port_raw_memset(b->user, 0xdd, b->size);
      b->magic = HG_MAGIC_FREED;
    }
}

void hg_free(void *ptr)
{
  if (ptr == NULL)
    {
      return;                        /* free(NULL) is legal                */
    }

  if (g_initialized == 0)
    {
      hg_init();
    }

  if (g_hg_cfg.enabled == 0)
    {
      hg_port_raw_free(ptr);
      return;
    }

  hg_port_lock();
  hg_free_unlocked(ptr, 1);
  hg_port_unlock();
}

/* ---------------------------- realloc ---------------------------------- */

void *hg_realloc(void *ptr, size_t size)
{
  void *n;
  struct hg_block_s *b;
  int overflow = 0;
  void *fst[HG_MAX_BT];
  int fdepth;
  int is_df;

  if (ptr == NULL)
    {
      return hg_alloc(size);
    }

  if (size == 0)
    {
      hg_free(ptr);
      return NULL;
    }

  if (g_initialized == 0)
    {
      hg_init();
    }

  if (g_hg_cfg.enabled == 0)
    {
      return hg_port_raw_realloc(ptr, size);
    }

  hg_port_lock();
  b = hg_find_live(ptr);
  if (b == NULL)
    {
      fdepth = hg_port_backtrace(fst, hg_bt_max());
      is_df = (quarantine_find(ptr) >= 0 ? 1 : 0);

      g_hg_errors++;
      g_hg_stats.err_double_free += is_df;
      g_hg_stats.err_invalid_free += (is_df == 0 ? 1 : 0);
      hg_report_raw(is_df ? HG_ERR_DOUBLE_FREE : HG_ERR_INVALID_FREE,
                    NULL, ptr, fst, fdepth);
      hg_port_unlock();
      return NULL;                   /* do not free on anomaly */
    }

  check_canary(b, &overflow);
  if (overflow != 0)
    {
      fdepth = hg_port_backtrace(fst, hg_bt_max());

      g_hg_errors++;
      g_hg_stats.err_overflow++;
      hg_report_raw(HG_ERR_HEAP_OVERFLOW, b,
                    (unsigned char *)b->user + b->size, fst, fdepth);
    }

  n = hg_alloc_unlocked(size);
  if (n != NULL)
    {
      hg_port_raw_memcpy(n, ptr, HG_MIN(b->size, size));
      hg_free_unlocked(ptr, 0);      /* overflow already reported above */
    }

  hg_port_unlock();
  return n;
}

/* ---------------------------- report ----------------------------------- */

void hg_report_raw(enum hg_error_e err, struct hg_block_s *b,
                   void *fault_addr, void **fault_stack, int fault_depth)
{
  struct hg_report_s r;
  int i;

  hg_port_raw_memset(&r, 0, sizeof(r));
  r.err = err;
  r.fault_addr = fault_addr;
  if (b != NULL)
    {
      r.addr = b->user;
      r.size = b->size;
      r.seq = b->seq;
      r.pid = b->pid;
      hg_port_raw_memcpy(r.comm, b->comm,
                        HG_MIN(sizeof(r.comm), sizeof(b->comm)));
      r.alloc_depth = b->alloc_depth;
      for (i = 0; i < b->alloc_depth && i < 16; i++)
        {
          r.alloc_stack[i] = b->alloc_stack[i];
        }

      r.free_depth = b->free_depth;
      for (i = 0; i < b->free_depth && i < 16; i++)
        {
          r.free_stack[i] = b->free_stack[i];
        }
    }
  else
    {
      r.pid = hg_port_getpid();
      hg_port_getcomm(r.comm, sizeof(r.comm));
    }

  if (fault_stack != NULL && fault_depth > 0)
    {
      r.fault_depth = HG_MIN(fault_depth, 16);
      for (i = 0; i < r.fault_depth; i++)
        {
          r.fault_stack[i] = fault_stack[i];
        }
    }

  if (g_report_cb != NULL)
    {
      g_report_cb(&r);
    }

  hg_report_print(&r);
}

/* ---------------------------- UAF software check ----------------------- */

/* On MMU-less targets a freed block cannot be protected with PROT_NONE.
 * Detectors can call this after observing a stale-pointer access: if the
 * pointer still belongs to the quarantine ring (freed, not yet reused),
 * emit an independent Use-After-Free anomaly report. --------------------
 */

int hg_uaf_check(const void *ptr)
{
  int idx;
  struct hg_block_s *b;
  void *fst[HG_MAX_BT];
  int fdepth;

  if (ptr == NULL || g_initialized == 0)
    {
      return 0;
    }

  hg_port_lock();
  idx = quarantine_find(ptr);
  if (idx < 0)
    {
      hg_port_unlock();
      return 0;
    }

  b = &g_quar[idx].snapshot;
  fdepth = hg_port_backtrace(fst, hg_bt_max());
  g_hg_errors++;
  g_hg_stats.err_uaf++;
  hg_report_raw(HG_ERR_USE_AFTER_FREE, b, (void *)ptr, fst, fdepth);
  hg_port_unlock();
  return 1;
}
