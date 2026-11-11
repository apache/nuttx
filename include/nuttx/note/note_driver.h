/****************************************************************************
 * include/nuttx/note/note_driver.h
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

#ifndef __INCLUDE_NUTTX_NOTE_NOTE_DRIVER_H
#define __INCLUDE_NUTTX_NOTE_NOTE_DRIVER_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <limits.h>
#include <stdint.h>
#include <string.h>

#include <nuttx/atomic.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/jump_label.h>
#include <nuttx/percpu.h>
#include <nuttx/streams.h>
#include <nuttx/tag.h>

/* For system call numbers definition */

#ifdef CONFIG_SCHED_INSTRUMENTATION_SYSCALL
  #ifdef CONFIG_LIB_SYSCALL
  #  include <syscall.h>
  #else
  #  define CONFIG_LIB_SYSCALL
  #  include <syscall.h>
  #  undef CONFIG_LIB_SYSCALL
  #endif
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
#  include <nuttx/irq.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Provide defaults for some configuration settings (could be undefined with
 * old configuration files)
 */

#ifndef CONFIG_SCHED_INSTRUMENTATION_CPUSET
#  define CONFIG_SCHED_INSTRUMENTATION_CPUSET ~0
#endif

/* Maximum size of a single note record (bytes).  Used by both the note
 * drivers and by the binary syslog backend to size stack buffers that
 * hold one encoded note_printf_s frame.
 */

#define NOTE_BUFFER_SIZE UINT8_MAX

/* Note filter mode flag definitions — bitmasks grouping note types */

#define NOTE_FILTER_MODE_FLAG_SWITCH                         \
  ((1ULL << NOTE_START)       | (1ULL << NOTE_STOP)        | \
   (1ULL << NOTE_SUSPEND)     | (1ULL << NOTE_RESUME)      | \
   (1ULL << NOTE_READY)       | (1ULL << NOTE_TASKNAME)    | \
   (1ULL << NOTE_CPU_START)   | (1ULL << NOTE_CPU_STARTED))

#define NOTE_FILTER_MODE_FLAG_SYSCALL                         \
  ((1ULL << NOTE_SYSCALL_ENTER) | (1ULL << NOTE_SYSCALL_LEAVE))

#define NOTE_FILTER_MODE_FLAG_IRQ                             \
  ((1ULL << NOTE_IRQ_ENTER) | (1ULL << NOTE_IRQ_LEAVE))

#define NOTE_FILTER_MODE_FLAG_DUMP                            \
  ((1ULL << NOTE_DUMP_PRINTF)  | (1ULL << NOTE_DUMP_BEGIN)  | \
   (1ULL << NOTE_DUMP_END)     | (1ULL << NOTE_DUMP_MARK)   | \
   (1ULL << NOTE_DUMP_BINARY)  | (1ULL << NOTE_DUMP_COUNTER)| \
   (1ULL << NOTE_DUMP_THREADTIME))

#define NOTE_FILTER_MODE_FLAG_PREEMPTION                      \
  ((1ULL << NOTE_PREEMPT_LOCK) | (1ULL << NOTE_PREEMPT_UNLOCK))

#define NOTE_FILTER_MODE_FLAG_CSECTION                        \
  ((1ULL << NOTE_CSECTION_ENTER) | (1ULL << NOTE_CSECTION_LEAVE))

#define NOTE_FILTER_MODE_FLAG_SPINLOCKS                       \
  ((1ULL << NOTE_SPINLOCK_LOCK) | (1ULL << NOTE_SPINLOCK_LOCKED) | \
   (1ULL << NOTE_SPINLOCK_UNLOCK) | (1ULL << NOTE_SPINLOCK_ABORT))

#define NOTE_FILTER_MODE_FLAG_WDOG                            \
  ((1ULL << NOTE_WDOG_START) | (1ULL << NOTE_WDOG_CANCEL) |   \
   (1ULL << NOTE_WDOG_ENTER) | (1ULL << NOTE_WDOG_LEAVE))

#define NOTE_FILTER_MODE_FLAG_WQUEUE                          \
  ((1ULL << NOTE_WQUEUE_START) | (1ULL << NOTE_WQUEUE_CANCEL) | \
   (1ULL << NOTE_WQUEUE_ENTER) | (1ULL << NOTE_WQUEUE_LEAVE))

#define NOTE_FILTER_MODE_FLAG_HEAP                            \
  ((1ULL << NOTE_HEAP_ADD) | (1ULL << NOTE_HEAP_REMOVE) |     \
   (1ULL << NOTE_HEAP_ALLOC) | (1ULL << NOTE_HEAP_FREE))

/* Helper macros for type instrumentation filter */

#define NOTE_BPL (sizeof(unsigned long) * CHAR_BIT)

#define NOTE_FILTER_TYPEMASK_SET(type, s) \
          (((unsigned long *)&(s)->type_mask)[(type) / NOTE_BPL] |= \
           (1ul << ((type) % NOTE_BPL)))
#define NOTE_FILTER_TYPEMASK_CLR(type, s) \
          (((unsigned long *)&(s)->type_mask)[(type) / NOTE_BPL] &= \
           ~(1ul << ((type) % NOTE_BPL)))
#define NOTE_FILTER_TYPEMASK_ISSET(type, s) \
          (((unsigned long *)&(s)->type_mask)[(type) / NOTE_BPL] & \
           (1ul << ((type) % NOTE_BPL)))
#define NOTE_FILTER_TYPEMASK_ZERO(s) \
          memset((s), 0, sizeof(struct note_filter_mode_s))
#define NOTE_FILTER_TYPEMASK_FILL(s) \
          memset((s), 0xff, sizeof(struct note_filter_mode_s))

/* Helper macros for syscall instrumentation filter */

#ifdef CONFIG_SCHED_INSTRUMENTATION_SYSCALL
#  define NOTE_FILTER_SYSCALLMASK_SET(nr, s) \
          ((nr) < SYS_nsyscalls ? \
           ((s)->syscall_mask[(nr) / NOTE_BPL] |= \
            (1ul << ((nr) % NOTE_BPL))) : 0)
#  define NOTE_FILTER_SYSCALLMASK_CLR(nr, s) \
          ((nr) < SYS_nsyscalls ? \
           ((s)->syscall_mask[(nr) / NOTE_BPL] &= \
            ~(1ul << ((nr) % NOTE_BPL))) : 0)
#  define NOTE_FILTER_SYSCALLMASK_ISSET(nr, s) \
          ((nr) < SYS_nsyscalls ? \
           ((s)->syscall_mask[(nr) / NOTE_BPL] & \
            (1ul << ((nr) % NOTE_BPL))) : 0)
#  define NOTE_FILTER_SYSCALLMASK_ZERO(s) \
          memset((s), 0, sizeof(struct note_filter_syscall_s))
#  define NOTE_FILTER_SYSCALLMASK_FILL(s) \
          memset((s), 0xff, sizeof(struct note_filter_syscall_s))
#else
#  define NOTE_FILTER_SYSCALLMASK_SET(nr, s)
#  define NOTE_FILTER_SYSCALLMASK_CLR(nr, s)
#  define NOTE_FILTER_SYSCALLMASK_ISSET(nr, s) (0)
#  define NOTE_FILTER_SYSCALLMASK_ZERO(s)
#  define NOTE_FILTER_SYSCALLMASK_FILL(s)
#endif

/* Helper macros for IRQ instrumentation filter */

#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
#  define NOTE_FILTER_IRQMASK_SET(nr, s) \
          ((nr) < NR_IRQS ? \
           ((s)->irq_mask[(nr) / NOTE_BPL] |= \
            (1ul << ((nr) % NOTE_BPL))) : 0)
#  define NOTE_FILTER_IRQMASK_CLR(nr, s) \
          ((nr) < NR_IRQS ? \
           ((s)->irq_mask[(nr) / NOTE_BPL] &= \
            ~(1ul << ((nr) % NOTE_BPL))) : 0)
#  define NOTE_FILTER_IRQMASK_ISSET(nr, s) \
          ((nr) < NR_IRQS ? \
           ((s)->irq_mask[(nr) / NOTE_BPL] & (1ul << ((nr) % NOTE_BPL))) : 0)
#  define NOTE_FILTER_IRQMASK_ZERO(s) \
          memset((s), 0, sizeof(struct note_filter_irq_s))
#  define NOTE_FILTER_IRQMASK_FILL(s) \
          memset((s), 0xff, sizeof(struct note_filter_irq_s))
#else
#  define NOTE_FILTER_IRQMASK_SET(nr, s)
#  define NOTE_FILTER_IRQMASK_CLR(nr, s)
#  define NOTE_FILTER_IRQMASK_ISSET(nr, s) (0)
#  define NOTE_FILTER_IRQMASK_ZERO(s)
#  define NOTE_FILTER_IRQMASK_FILL(s)
#endif

/* Helper macros for dump instrumentation filter */

#define NOTE_FILTER_TAGMASK_SET(tag, s) \
        NXTAG_MASK_SET((s)->tag_mask, (tag))
#define NOTE_FILTER_TAGMASK_CLR(tag, s) \
        NXTAG_MASK_CLR((s)->tag_mask, (tag))
#define NOTE_FILTER_TAGMASK_ISSET(tag, s) \
        NXTAG_MASK_ISSET((s)->tag_mask, (tag))
#define NOTE_FILTER_TAGMASK_ZERO(s) \
        NXTAG_MASK_ZERO((s)->tag_mask)
#define NOTE_FILTER_TAGMASK_FILL(s) \
        NXTAG_MASK_FILL((s)->tag_mask)
#define NOTE_FILTER_LEVEL_SET(l, s) \
        ((s)->level = (l))

#ifdef CONFIG_SCHED_INSTRUMENTATION_FILTER

/* Global filter macros — single check per event type.
 * NOTE_ALL and type bits are pre-computed into the sub-masks
 * by note_filter_update_global(), so each macro only needs
 * one mask check.
 */

#  ifdef CONFIG_SCHED_INSTRUMENTATION_SYSCALL
#    define note_filter_syscall(nr) \
        NOTE_FILTER_SYSCALLMASK_ISSET((nr) - CONFIG_SYS_RESERVED, \
                                      &g_note_filter.syscall_mask)
#  endif

#  ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
#    define note_filter_irq(irq) \
       NOTE_FILTER_IRQMASK_ISSET(irq, &g_note_filter.irq_mask)
#  endif

#  ifdef CONFIG_SCHED_INSTRUMENTATION_DUMP
#    define note_filter_dump(tag) \
       NOTE_FILTER_TAGMASK_ISSET(tag, &g_note_filter.tag_mask)
#  endif

#else /* CONFIG_SCHED_INSTRUMENTATION_FILTER */
#  define note_filter_syscall(nr) (0)
#  define note_filter_irq(irq) (0)
#  define note_filter_dump(tag) (0)
#endif /* CONFIG_SCHED_INSTRUMENTATION_FILTER */

/* Per-driver convenience API, mirrors sched_note_xxx but targets a single
 * driver instance instead of the global fan-out.
 */

#define note_driver_event(driver, event, tag, level, buf, len) \
        note_driver_event_ip(driver, event, tag, level, up_getpc(), \
                             buf, len)

#define note_driver_vprintf(driver, tag, level, fmt, va) \
        note_driver_vprintf_ip(driver, NOTE_META_PACK(tag, level, 0), \
                               up_getpc(), fmt, va)

#ifdef CONFIG_DRIVERS_NOTE_STRIP_FORMAT
#  define note_driver_printf(driver, tag, level, fmt, ...) \
          do \
            { \
              static_assert(GET_ARG_COUNT(__VA_ARGS__) <= NOTE_META_MAX_ARGS, \
                            "too many printf args for note meta"); \
              locate_data("note_format." STRINGIFY(__COUNTER__)) used_data \
              static const char _fmt[] = fmt; \
              note_driver_printf_ip(driver, NOTE_META_PACK(tag, level, \
                                    PRINTF_TAG(__VA_ARGS__)), up_getpc(), \
                                    _fmt, ##__VA_ARGS__); \
            } \
          while (0)
#else
#  define note_driver_printf(driver, tag, level, fmt, ...) \
          note_driver_printf_ip(driver, NOTE_META_PACK(tag, level, 0), \
                                up_getpc(), fmt, ##__VA_ARGS__)
#endif

#define note_driver_begin(driver, tag, level) \
        note_driver_event(driver, NOTE_DUMP_BEGIN, tag, level, \
                          NULL, 0)
#define note_driver_end(driver, tag, level) \
        note_driver_event(driver, NOTE_DUMP_END, tag, level, \
                          NULL, 0)
#define note_driver_mark(driver, tag, level, str) \
        note_driver_event(driver, NOTE_DUMP_MARK, tag, level, \
                          str, strlen(str))

#define note_driver_binary(driver, tag, level, buf, len) \
        do \
          { \
            FAR const char *_nb_p = (FAR const char *)(buf); \
            size_t _nb_n = (len); \
            while (_nb_n > 0) \
              { \
                ssize_t _nb_w = note_driver_event_ip(driver, \
                                  NOTE_DUMP_BINARY, tag, level, \
                                  up_getpc(), _nb_p, _nb_n); \
                if (_nb_w <= 0) \
                  { \
                    break; \
                  } \
                _nb_p += _nb_w; \
                _nb_n -= _nb_w; \
              } \
          } \
        while (0)

/* IOCTL Commands ***********************************************************/

/* NOTE_CLEAR
 *              - Clear all contents of the circular buffer
 *                Argument: Ignored
 * NOTE_GETOVERWRITE
 *              - Get overwrite mode
 *                Argument: A writable pointer to unsigned int
 * NOTE_SETOVERWRITE
 *              - Set overwrite mode
 *                Argument: A read-only pointer to unsigned int
 * NOTE_GETREADMODE
 *              - Get read mode
 *                Argument: A writable pointer to unsigned int
 * NOTE_SETREADMODE
 *              - Set read mode
 *                Argument: A read-only pointer to unsigned int
 * NOTE_GETFILTER
 *              - Get note filter mode
 *                Argument: A writable pointer to struct note_filter_mode_s
 * NOTE_SETFILTER
 *              - Set note filter mode
 *                Argument: A read-only pointer to struct note_filter_mode_s
 * NOTE_GETSYSCALLFILTER
 *              - Get syscall filter setting
 *                Argument: A writable pointer to struct
 *                          note_filter_syscall_s
 * NOTE_SETSYSCALLFILTER
 *              - Set syscall filter setting
 *                Argument: A read-only pointer to struct
 *                          note_filter_syscall_s
 * NOTE_GETIRQFILTER
 *              - Get IRQ filter setting
 *                Argument: A writable pointer to struct
 *                          note_filter_irq_s
 * NOTE_SETIRQFILTER
 *              - Set IRQ filter setting
 *                Argument: A read-only pointer to struct
 *                          note_filter_irq_s
 */

#define NOTE_CLEAR                       _NOTEIOC(0x01)
#define NOTE_GETOVERWRITE                _NOTEIOC(0x02)
#define NOTE_SETOVERWRITE                _NOTEIOC(0x03)
#define NOTE_GETREADMODE                 _NOTEIOC(0x04)
#define NOTE_SETREADMODE                 _NOTEIOC(0x05)
#define NOTE_GETFILTER                   _NOTEIOC(0x06)
#define NOTE_SETFILTER                   _NOTEIOC(0x07)
#define NOTE_GETSYSCALLFILTER            _NOTEIOC(0x08)
#define NOTE_SETSYSCALLFILTER            _NOTEIOC(0x09)
#define NOTE_GETIRQFILTER                _NOTEIOC(0x0A)
#define NOTE_SETIRQFILTER                _NOTEIOC(0x0B)
#define NOTE_GETTAGFILTER                _NOTEIOC(0x0C)
#define NOTE_SETTAGFILTER                _NOTEIOC(0x0D)
#define NOTE_GETRATELIMIT                _NOTEIOC(0x0F)
#define NOTE_SETRATELIMIT                _NOTEIOC(0x10)
#define NOTE_GETLEVEL                    _NOTEIOC(0x11)
#define NOTE_SETLEVEL                    _NOTEIOC(0x12)

/* NOTE_CREATE
 *              - Dynamically create a new note backend device
 *                Argument: Backend-specific configuration pointer
 * NOTE_DESTROY
 *              - Dynamically destroy a note backend device
 *                Argument: A read-only pointer to the device name string
 * NOTE_SYNCTASKNAME
 *              - Sync all current task names into the note driver
 *                Argument: Ignored
 */

#define NOTE_CREATE                      _NOTEIOC(0x13)
#define NOTE_DESTROY                     _NOTEIOC(0x14)
#define NOTE_SYNCTASKNAME                _NOTEIOC(0x15)
#define NOTE_FLUSH                       _NOTEIOC(0x16)

/* NOTE_GETSTATS
 *              - Get cumulative note statistics (notes, bytes, drop_bytes)
 *                Argument: A writable pointer to struct note_stats_s
 * NOTE_CLEARSTATS
 *              - Clear cumulative note statistics counters
 *                Argument: Ignored (0)
 * NOTE_COMMIT
 *              - Persist the caller's read position across reboot by
 *                advancing the reboot-persistent cons_tail to it
 *                Argument: Ignored (0)
 */

#define NOTE_GETSTATS                    _NOTEIOC(0x17)
#define NOTE_CLEARSTATS                  _NOTEIOC(0x18)
#define NOTE_COMMIT                      _NOTEIOC(0x19)

/* Overwrite mode definitions */

#define NOTE_MODE_OVERWRITE_DISABLE      0
#define NOTE_MODE_OVERWRITE_ENABLE       1
#define NOTE_MODE_OVERWRITE_OVERFLOW     2

#define NOTE_MODE_READ_ASCII             0
#define NOTE_MODE_READ_BINARY            1

/* npt_meta field layout accessors. The argument type slots occupy 48
 * bits (2 bits each, up to 23 args plus a PRINTF_TERM(3) sentinel), in
 * the upper part of the word. The low 16 bits hold the syslog priority
 * (tag << 8 | level) so the packed meta can be passed straight to
 * syslog_is_enabled() without unpacking.
 *
 *   type slots + sentinel [63..16]   tag [15..8]   level [7..0]
 */

#define NOTE_META_TAG_SHIFT   8
#define NOTE_META_TYPE_SHIFT  16
#define NOTE_META_TYPE_MASK   0x0000ffffffffffffull
#define NOTE_META_MAX_ARGS    23

#define NOTE_META_PACK(tag, level, type) \
          (((uint8_t)(level)) | ((uint8_t)(tag) << NOTE_META_TAG_SHIFT) | \
           (((uint64_t)(type) & NOTE_META_TYPE_MASK) << NOTE_META_TYPE_SHIFT))

#define NOTE_META_LEVEL(m) ((uint8_t)(m))
#define NOTE_META_TAG(m)   ((uint8_t)((m) >> NOTE_META_TAG_SHIFT))
#define NOTE_META_TYPE(m)  (((m) >> NOTE_META_TYPE_SHIFT) & NOTE_META_TYPE_MASK)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Cumulative note statistics returned by NOTE_GETSTATS ioctl.
 *
 * This is the user-visible ABI: plain uint32_t fields so the layout is
 * stable and the _Atomic qualifier never crosses the kernel/user
 * boundary.  Counters wrap at 4 GiB; consumers are expected to query
 * frequently enough that wrap is unambiguous.  drop_notes is
 * intentionally not tracked here -- the host pipeline already counts
 * emitted vs received notes from the trace stream itself, and the
 * producer only sees a single drop boundary in bytes (e.g. an
 * overwrite ring may discard mid note), so byte-level drop accounting
 * is the authoritative metric.
 */

struct note_stats_s
{
  uint32_t notes;          /* Total note events accepted */
  uint32_t bytes;          /* Total bytes accepted */
  uint32_t drop_bytes;     /* Total bytes lost (full or partial drop) */
};

/* This type identifies a note structure */

enum note_type_e
{
  NOTE_ALL,
  NOTE_START,
  NOTE_STOP,
  NOTE_SUSPEND,
  NOTE_RESUME,
  NOTE_READY,
  NOTE_TASKNAME,
  NOTE_CPU_START,
  NOTE_CPU_STARTED,
  NOTE_PREEMPT_LOCK,
  NOTE_PREEMPT_UNLOCK,
  NOTE_CSECTION_ENTER,
  NOTE_CSECTION_LEAVE,
  NOTE_SPINLOCK_LOCK,
  NOTE_SPINLOCK_LOCKED,
  NOTE_SPINLOCK_UNLOCK,
  NOTE_SPINLOCK_ABORT,
  NOTE_SYSCALL_ENTER,
  NOTE_SYSCALL_LEAVE,
  NOTE_IRQ_ENTER,
  NOTE_IRQ_LEAVE,
  NOTE_WDOG_START,
  NOTE_WDOG_CANCEL,
  NOTE_WDOG_ENTER,
  NOTE_WDOG_LEAVE,
  NOTE_WQUEUE_START,
  NOTE_WQUEUE_CANCEL,
  NOTE_WQUEUE_ENTER,
  NOTE_WQUEUE_LEAVE,
  NOTE_HEAP_ADD,
  NOTE_HEAP_REMOVE,
  NOTE_HEAP_ALLOC,
  NOTE_HEAP_FREE,
  NOTE_DUMP_PRINTF,
  NOTE_DUMP_BEGIN,
  NOTE_DUMP_END,
  NOTE_DUMP_MARK,
  NOTE_DUMP_BINARY,
  NOTE_DUMP_COUNTER,
  NOTE_DUMP_THREADTIME,
  NOTE_DUMP_ASYNC_BEGIN,
  NOTE_DUMP_ASYNC_END,

  NOTE_PERF_SAMPLE,

  /* Always last */

  NOTE_TYPE_LAST
};

/* This structure provides the common header of each note */

struct tcb_s;
struct note_driver_s;

struct note_driver_ops_s
{
  CODE ssize_t (*add)(FAR struct note_driver_s *drv,
                      FAR const void *note, size_t notelen,
                      bool noswitches);
  CODE void (*start)(FAR struct note_driver_s *drv, FAR struct tcb_s *tcb);
  CODE void (*stop)(FAR struct note_driver_s *drv, FAR struct tcb_s *tcb);
  CODE void (*taskname)(FAR struct note_driver_s *drv,
                        FAR struct tcb_s *tcb);
#ifdef CONFIG_SCHED_INSTRUMENTATION_SWITCH
  CODE void (*suspend)(FAR struct note_driver_s *drv, FAR struct tcb_s *tcb);
  CODE void (*resume)(FAR struct note_driver_s *drv, FAR struct tcb_s *tcb);
  CODE void (*ready)(FAR struct note_driver_s *drv,
                     FAR struct tcb_s *tcb, uint8_t state);
#endif
#ifdef CONFIG_SMP
  CODE void (*cpu_start)(FAR struct note_driver_s *drv,
                         FAR struct tcb_s *tcb, int cpu);
  CODE void (*cpu_started)(FAR struct note_driver_s *drv,
                           FAR struct tcb_s *tcb);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_PREEMPTION
  CODE void (*preemption)(FAR struct note_driver_s *drv,
                          FAR struct tcb_s *tcb, bool locked);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
  CODE void (*csection)(FAR struct note_driver_s *drv,
                        FAR struct tcb_s *tcb, bool enter);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_SPINLOCKS
  CODE void (*spinlock)(FAR struct note_driver_s *drv, FAR struct tcb_s *tcb,
                        FAR volatile void *spinlock, int type);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_SYSCALL
  CODE void (*syscall_enter)(FAR struct note_driver_s *drv,
                             int nr, int argc, va_list *ap);
  CODE void (*syscall_leave)(FAR struct note_driver_s *drv,
                             int nr, uintptr_t result);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
  CODE void (*irqhandler)(FAR struct note_driver_s *drv, int irq,
                          FAR void *handler, bool enter);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_WDOG
  CODE void (*wdog)(FAR struct note_driver_s *drv, uint8_t event,
                    FAR void *handler, FAR const void *arg);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_WQUEUE
  CODE void (*wqueue)(FAR struct note_driver_s *drv, uint8_t event,
                      FAR void *worker, FAR const void *arg);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_HEAP
  CODE void (*heap)(FAR struct note_driver_s *drv, uint8_t event,
                    FAR void *heap, FAR void *mem, size_t size,
                    size_t curused);
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_DUMP
  CODE void (*event)(FAR struct note_driver_s *drv, uint8_t event,
                     uint8_t tag, uint8_t level, uintptr_t ip,
                     FAR const void *buf, size_t len);
  CODE void (*vprintf)(FAR struct note_driver_s *drv, uint64_t meta,
                       uintptr_t ip, FAR const char *fmt,
                       va_list va) printf_like(4, 0);
#endif
  CODE void (*flush)(FAR struct note_driver_s *drv);
  CODE int (*open)(FAR struct file *filep);
  CODE int (*close)(FAR struct file *filep);
  CODE ssize_t (*read)(FAR struct file *filep, FAR char *buffer,
                       size_t buflen);
  CODE ssize_t (*write)(FAR struct file *filep, FAR const char *buffer,
                        size_t buflen);
  CODE int (*ioctl)(FAR struct file *filep, int cmd, unsigned long arg);
  CODE int (*poll)(FAR struct file *filep, FAR struct pollfd *fds,
                   bool setup);
};

/* This is the type of the argument passed to the NOTE_GETRATELIMIT and
 * NOTE_SETRATELIMIT ioctls
 */

struct note_ratelimit_s
{
  unsigned int interval; /* The interval in seconds */
  unsigned int burst;    /* The max allowed note number during interval */
};

/* This is the type of the argument passed to the NOTECTL_GETMODE and
 * NOTECTL_SETMODE ioctls
 */

struct note_filter_mode_s
{
  uint64_t type_mask;         /* The type mask of the note */
#ifndef CONFIG_UP
  cpu_set_t cpuset;           /* The set of monitored CPUs */
#endif
};

/* This is the type of the argument passed to the NOTECTL_GETSYSCALLFILTER
 * and NOTECTL_SETSYSCALLFILTER ioctls
 */

#ifdef CONFIG_SCHED_INSTRUMENTATION_SYSCALL
struct note_filter_syscall_s
{
  unsigned long syscall_mask[(SYS_nsyscalls + NOTE_BPL - 1) / NOTE_BPL];
};
#endif

/* This is the type of the argument passed to the NOTECTL_GETIRQFILTER and
 * NOTECTL_SETIRQFILTER ioctls
 */

#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
struct note_filter_irq_s
{
  unsigned long irq_mask[(NR_IRQS + NOTE_BPL - 1) / NOTE_BPL];
};
#endif

#define note_filter_tag_s nxtag_mask_s

struct note_filter_level_s
{
  uint8_t level;
};

struct note_filter_s
{
  struct note_filter_mode_s mode;
#ifdef CONFIG_SCHED_INSTRUMENTATION_DUMP
  struct note_filter_level_s level;
  struct note_filter_tag_s tag_mask;
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
  struct note_filter_irq_s irq_mask;
#endif
#ifdef CONFIG_SCHED_INSTRUMENTATION_SYSCALL
  struct note_filter_syscall_s syscall_mask;
#endif
};

struct note_driver_s
{
#ifdef CONFIG_SCHED_INSTRUMENTATION_FILTER
  FAR const char *name;
  struct note_filter_s filter;
#endif
  FAR const struct note_driver_ops_s *ops;
#ifdef CONFIG_DRIVERS_NOTE_STATS
  /* Kernel-internal counters mirroring struct note_stats_s.
   *
   * Producers (note_do_add) bump these lock-free with __ATOMIC_RELAXED;
   * the NOTE_GETSTATS / NOTE_CLEARSTATS handlers in note_driver_ioctl
   * snapshot or zero them and project the result into the public
   * struct note_stats_s before crossing the syscall boundary.  Keeping
   * atomic_t confined to kernel storage prevents it from leaking into
   * the user-visible ABI.
   */

  struct
  {
    atomic_t notes;        /* Total note events accepted */
    atomic_t bytes;        /* Total bytes accepted */
    atomic_t drop_bytes;   /* Total bytes lost (full or partial drop) */
  } stats;
#endif
};

struct note_common_s
{
  uint8_t nc_length;           /* Length of the note */
  uint8_t nc_type;             /* See enum note_type_e */
  uint8_t nc_priority;         /* Thread/task priority */
  uint8_t nc_cpu;              /* CPU thread/task running on */
  uint32_t nc_pid;             /* ID of the thread/task */
  uint64_t nc_systime;         /* Time when note was buffered */
};

/* This is the specific form of the NOTE_STOP note */

struct note_stop_s
{
  struct note_common_s nsp_cmn; /* Common note parameters */
};

/* This is the specific form of the NOTE_SUSPEND note */

struct note_suspend_s
{
  struct note_common_s nsu_cmn; /* Common note parameters */
  uint8_t nsu_state;            /* Task state */
#if CONFIG_SCHED_INSTRUMENTATION_SWITCH_BACKTRACE > 0
  uintptr_t nsu_backtrace[CONFIG_SCHED_INSTRUMENTATION_SWITCH_BACKTRACE];
#endif
};

/* This is the specific form of the NOTE_RESUME note */

struct note_resume_s
{
  struct note_common_s nre_cmn; /* Common note parameters */
};

/* This is the specific form of the NOTE_CPU_START note */

struct note_cpu_start_s
{
  struct note_common_s ncs_cmn; /* Common note parameters */
  uint8_t ncs_target;           /* CPU being started */
};

/* This is the specific form of the NOTE_CPU_STARTED note */

struct note_cpu_started_s
{
  struct note_common_s ncs_cmn; /* Common note parameters */
};

/* This is the specific form of the NOTE_PREEMPT_LOCK/UNLOCK note */

struct note_preempt_s
{
  struct note_common_s npr_cmn; /* Common note parameters */
  uint16_t npr_count;           /* Count of nested locks */
};

/* This is the specific form of the NOTE_CSECTION_ENTER/LEAVE note */

struct note_csection_s
{
  struct note_common_s ncs_cmn; /* Common note parameters */
};

/* This is the specific form of the NOTE_SPINLOCK_LOCK/LOCKED/UNLOCK/ABORT
 * note.
 */

struct note_spinlock_s
{
  struct note_common_s nsp_cmn; /* Common note parameters */
  uintptr_t nsp_spinlock;       /* Address of spinlock */
  uint8_t nsp_value;            /* Value of spinlock */
};

/* This is the specific form of the NOTE_SYSCALL_ENTER/LEAVE notes */

#define MAX_SYSCALL_ARGS  6
#define SIZEOF_NOTE_SYSCALL_ENTER(n) (sizeof(struct note_common_s) + \
                                      sizeof(uint8_t) + sizeof(uint8_t) + \
                                      (sizeof(uintptr_t) * (n)))

struct note_syscall_enter_s
{
  struct note_common_s nsc_cmn;         /* Common note parameters */
#ifdef CONFIG_SCHED_INSTRUMENTATION_FILTER_SYSCALL_ARGS
  uintptr_t nsc_args[MAX_SYSCALL_ARGS]; /* System call arguments */
  uint8_t nsc_argc;                     /* Number of system call arguments */
#endif
  uint8_t nsc_nr;                       /* System call number */
};

struct note_syscall_leave_s
{
  struct note_common_s nsc_cmn;         /* Common note parameters */
  uintptr_t nsc_result;                 /* Result of the system call */
  uint8_t nsc_nr;                       /* System call number */
};

/* This is the specific form of the NOTE_IRQ_ENTER/LEAVE notes */

struct note_irqhandler_s
{
  struct note_common_s nih_cmn; /* Common note parameters */
  uintptr_t nih_handler;        /* IRQ handler address */
  uint8_t nih_irq;              /* IRQ number */
};

struct note_wdog_s
{
  struct note_common_s nwd_cmn;      /* Common note parameters */
  uintptr_t handler;
  uintptr_t arg;
};

struct note_wqueue_s
{
  struct note_common_s nwq_cmn;      /* Common note parameters */
  uintptr_t worker;
  uintptr_t arg;
};

struct note_heap_s
{
  struct note_common_s nhp_cmn;      /* Common note parameters */
  uintptr_t heap;
  uintptr_t mem;
  size_t size;
  size_t used;
};

struct note_printf_s
{
  struct note_common_s npt_cmn; /* Common note parameters */
  uintptr_t npt_ip;             /* Instruction pointer called from */
  uintptr_t npt_fmt;            /* Printf format string */
  uint64_t npt_meta;            /* Packed meta word, accessed via NOTE_META_*
                                 * macros. Layout: type slots [0..47],
                                 * level [48..55], tag [56..63].
                                 * Kept as a plain 64-bit word (not bitfields)
                                 * so the frame is identical across compilers
                                 * and arches, and to satisfy the TriCore EABI
                                 * which forbids bitfields wider than 32 bits. */
  char npt_data[0];             /* Print arguments */
};

/* Use offsetof to get the true payload offset. sizeof() would include
 * the struct's trailing padding (npt_meta forces 8-byte alignment, so
 * on some ABIs sizeof exceeds the payload offset), which overcounts the
 * header and corrupts the serialized layout.
 */

#define SIZEOF_NOTE_PRINTF(n) (offsetof(struct note_printf_s, npt_data) + (n))

/* 64-bit npt_meta compiles to LDRD, which faults on any unaligned address on
 * ARMv7-M regardless of CCR.UNALIGN_TRP; records are emitted 8-aligned so an
 * 8-aligned in-record offset keeps in-place dereference safe.
 */

static_assert(offsetof(struct note_printf_s, npt_meta) %
              sizeof(uint64_t) == 0,
              "npt_meta offset must stay 8-byte aligned");

struct note_event_s
{
  struct note_common_s nev_cmn;      /* Common note parameters */
  uintptr_t nev_ip;                  /* Instruction pointer called from */
  uint8_t nev_tag;                   /* Event tag */
  uint8_t nev_level;                 /* Event level */
  uint8_t nev_data[2];               /* Event data */
};

#define SIZEOF_NOTE_EVENT(n) (offsetof(struct note_event_s, nev_data) + (n))

static_assert(NOTE_BUFFER_SIZE >= sizeof(struct note_event_s),
              "Buffer size too small");

struct note_counter_s
{
  int64_t value;
  char name[NAME_MAX];
};

struct note_threadtime_s
{
  clock_t elapsed;
};

struct note_async_s
{
  int32_t cookie;
  char names[];         /* [name\0][track\0] (track optional) */
};

/* A single perf sample redirected into the note stream (NOTE_PERF_SAMPLE).
 * Carries the sampled instruction pointer plus enough identity to attribute
 * the sample to a perf event.  Emitted from perf's overflow path so a perf
 * capture can be visualized on the same Perfetto timeline as note events;
 * both share the perf_gettime() time base so timestamps align directly.
 */

struct note_perf_sample_s
{
  struct note_common_s nps_cmn;      /* Common note parameters */
  uintptr_t nps_ip;                  /* Sampled instruction pointer */
  uint64_t  nps_id;                  /* Perf event id */
  uint64_t  nps_config;              /* Perf event config (attr.config) */
  uint64_t  nps_period;              /* Sample period */
  uint32_t  nps_type;                /* Perf event type (attr.type) */
};

/* Maximum note structure for temporary buffer when copying from byte stream.
 */

struct note_max_s
{
  struct note_common_s cmn;
  uint8_t data[NOTE_BUFFER_SIZE - sizeof(struct note_common_s)];
};

/* Per-CPU context used by the text formatter
 * (CONFIG_LIBC_NOTE_TEXT_DUMP).  Kept in the public header because
 * note_dump_stream_s embeds it.
 */

struct note_dump_context_s
{
  int intr_nest;
  bool pendingswitch;
  int current_state;
  pid_t current_pid;
  pid_t next_pid;
  uint8_t current_priority;
  uint8_t next_priority;
};

/* Non-consuming ring input stream that emits whole note frames.
 * Used by note drivers and by the binary syslog ramlog backend.
 */

struct note_dump_stream_s
{
  struct lib_instream_s      common;
  FAR struct ring_s         *ring;
  uint32_t                   pos;
  bool                       binary;
  struct note_max_s          note;
  struct note_dump_context_s ctx[CPU_SETSIZE];
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION_FILTER
DECLARE_PER_CPU_BMP(struct note_filter_s, g_note_filter);
#  define g_note_filter this_cpu_var_bmp(g_note_filter)

/* Global per-type static keys for zero-cost note filtering.
 * All keys default TRUE (NOP = enabled).  note_update_filter() syncs
 * from the global type_mask: bit SET -> key disabled, bit CLEAR -> key
 * enabled.
 * Callers use static_branch_unlikely(&g_note_keys[TYPE]).
 */

DECLARE_STATIC_KEY_ARRAY_FALSE(g_note_keys, NOTE_TYPE_LAST);
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#undef EXTERN
#if defined(__cplusplus)
#define EXTERN extern "C"
extern "C"
{
#else
#define EXTERN extern
#endif

#ifdef CONFIG_DRIVERS_NOTE

/****************************************************************************
 * Name: note_early_initialize
 *
 * Description:
 *   Early register sched note related drivers that do not rely on system
 *   features like mm.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   Zero on success. A negative errno value is returned on a failure.
 *
 ****************************************************************************/

int note_early_initialize(void);

/****************************************************************************
 * Name: note_initialize
 *
 * Description:
 *   Register sched note related drivers at /dev folder that can be used by
 *   an application to read or filter the note data.
 *
 * Input Parameters:
 *   None.
 *
 * Returned Value:
 *   Zero on success. A negative errno value is returned on a failure.
 *
 ****************************************************************************/

int note_initialize(void);

/****************************************************************************
 * Name: note_driver_register
 ****************************************************************************/

int note_driver_register(FAR struct note_driver_s *driver);

/****************************************************************************
 * Name: note_driver_unregister
 ****************************************************************************/

void note_driver_unregister(FAR struct note_driver_s *driver);

/****************************************************************************
 * Name: note_add
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION
void note_add(FAR const void *note, size_t notelen);
#endif

/****************************************************************************
 * Name: note_start/stop/suspend/resume
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION_SWITCH
void note_start(FAR struct tcb_s *tcb);
void note_stop(FAR struct tcb_s *tcb);
void note_suspend(FAR struct tcb_s *tcb);
void note_resume(FAR struct tcb_s *tcb);
void note_ready(FAR struct tcb_s *tcb, uint8_t state);
void note_taskname(FAR struct tcb_s *tcb);
void note_taskname_foreach(void (FAR *handler)(FAR const void *,
                                               size_t, FAR void *),
                           FAR void *arg);
#  ifdef CONFIG_SMP
void note_cpu_start(FAR struct tcb_s *tcb, int cpu);
void note_cpu_started(FAR struct tcb_s *tcb);
#  endif
#endif

/****************************************************************************
 * Name: note_preemption
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION_PREEMPTION
void note_preemption(FAR struct tcb_s *tcb, bool locked);
#endif

/****************************************************************************
 * Name: note_csection
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION_CSECTION
void note_csection(FAR struct tcb_s *tcb, bool enter);
#endif

/****************************************************************************
 * Name: note_irqhandler
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER
void note_irqhandler(int irq, FAR void *handler, bool enter);
#endif

/****************************************************************************
 * Name: note_wdog
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION_WDOG
void note_wdog(uint8_t event, FAR void *handler, FAR const void *arg);
#endif

/****************************************************************************
 * Name: note_wqueue
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION_WQUEUE
void note_wqueue(uint8_t event, FAR void *worker, FAR const void *arg);
#endif

/****************************************************************************
 * Name: note_heap
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION_HEAP
void note_heap(uint8_t event, FAR void *heap, FAR void *mem,
               size_t size, size_t curused);
#endif

/****************************************************************************
 * Name: note_perf_sample
 *
 * Description:
 *   Record a NOTE_PERF_SAMPLE note carrying a single perf sample (sampled
 *   IP plus the identity of the perf event it belongs to).  Called from the
 *   perf overflow path so a perf capture can be rendered on the same
 *   Perfetto timeline as note events.
 *
 * Input Parameters:
 *   ip     - Sampled instruction pointer.
 *   id     - Perf event id.
 *   type   - Perf event type (attr.type).
 *   config - Perf event config (attr.config).
 *   period - Sample period.
 *
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION_PERF
void note_perf_sample(uintptr_t ip, uint64_t id, uint32_t type,
                      uint64_t config, uint64_t period);
#endif

/****************************************************************************
 * Name: note_driver_event_ip/vprintf_ip/printf_ip (per-driver)
 ****************************************************************************/

#ifdef CONFIG_SCHED_INSTRUMENTATION_DUMP
size_t note_driver_event_ip(FAR struct note_driver_s *driver,
                            uint8_t event, uint8_t tag, uint8_t level,
                            uintptr_t ip,
                            FAR const void *buf, size_t len);
void note_driver_vprintf_ip(FAR struct note_driver_s *driver,
                            uint64_t meta, uintptr_t ip,
                            FAR const char *fmt,
                            va_list *va) printf_like(4, 0);
void note_driver_printf_ip(FAR struct note_driver_s *driver,
                           uint64_t meta, uintptr_t ip,
                           FAR const char *fmt, ...)
                           printf_like(4, 5);

/****************************************************************************
 * Name: note_event_ip/vprintf_ip/printf_ip
 ****************************************************************************/

void note_event_ip(uint8_t event, uint8_t tag, uint8_t level, uintptr_t ip,
                   FAR const void *buf, size_t len);
void note_vprintf_ip(uint64_t meta, uintptr_t ip,
                     FAR const char *fmt,
                     va_list *va) printf_like(3, 0);
void note_printf_ip(uint64_t meta, uintptr_t ip,
                    FAR const char *fmt,
                    ...) printf_like(3, 4);
#endif

#endif /* CONFIG_DRIVERS_NOTE */

/****************************************************************************
 * Name: note_dump_stream
 *
 * Description:
 *   Initialize a trace dump stream and wire its embedded non-consuming
 *   input stream to a byte ring buffer.  Notes are then read from the
 *   embedded stream->common with lib_stream_gets(); the live ring is read
 *   without consuming it, so the caller must freeze the producer while
 *   dumping so the ring contents stay stable.
 *
 * Input Parameters:
 *   stream - The dump stream to initialize
 *   ring   - The byte ring buffer (element size one) to read from
 *   binary - Emit raw binary notes when true, ftrace text when false
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

void note_dump_stream(FAR struct note_dump_stream_s *stream,
                      FAR struct ring_s *ring, bool binary);

#undef EXTERN
#if defined(__cplusplus)
}
#endif

#endif /* __INCLUDE_NUTTX_NOTE_NOTE_DRIVER_H */
