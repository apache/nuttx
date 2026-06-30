/****************************************************************************
 * include/nuttx/sched_note.h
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

#ifndef __INCLUDE_NUTTX_SCHED_NOTE_H
#define __INCLUDE_NUTTX_SCHED_NOTE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/tag.h>

#include <sys/types.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#include <syslog.h>
#include <limits.h>

#ifdef CONFIG_SCHED_INSTRUMENTATION
  #include <nuttx/arch.h>
  #include <nuttx/macro.h>
  #include <nuttx/ratelimit.h>
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define NOTE_ALIGN(a) (((a) + sizeof(uint64_t) - 1) & \
                       ~(sizeof(uint64_t) - 1))

/* Printf argument type */

#define NOTE_PRINTF_UINT32 0
#define NOTE_PRINTF_UINT64 1
#define NOTE_PRINTF_DOUBLE 2
#define NOTE_PRINTF_STRING 3

/* Backward compatibility: map old NOTE_TAG_* to new NXTAG_* */

#define NOTE_TAG_ALWAYS   NXTAG_ALWAYS
#define NOTE_TAG_LOG      NXTAG_LOG
#define NOTE_TAG_APP      NXTAG_APP
#define NOTE_TAG_GRAPHICS NXTAG_GRAPHICS
#define NOTE_TAG_LAST     NXTAG_KERNEL_MAX
#define NOTE_TAG_MAX      NXTAG_MAX

/* Get/set printf tag. each parameter occupies 2 bits. The highest
 * four bits are used to represent the number of parameters, So up to
 * 14 variable arguments can be passed.
 */

#define NOTE_PRINTF_GET_TYPE(tag, index) (((tag) >> (index) * 2) & 0x03)
#define NOTE_PRINTF_GET_COUNT(tag)       (((tag) >> 28) & 0x0f)

/* Promote an argument as "arg + 0" does, but also accept a pointer to an
 * incomplete type, which "arg + 0" rejects.
 */

#define NOTE_PRINTF_PROMOTE(arg) (0 ? 0 : (arg))

/* Check if a variable is 32-bit or 64-bit */

#define NOTE_PRINTF_INT_TYPE(arg) (sizeof(NOTE_PRINTF_PROMOTE(arg)) <= \
                                   sizeof(uint32_t) ? \
                                   NOTE_PRINTF_UINT32 : NOTE_PRINTF_UINT64)

/* Use the object size to mark strings of known size.  This is the builtin:
 * a program can expand this macro, and NUTTX_NO_EXTENSIONS removes
 * object_size().
 */

#define NOTE_PRINTF_OBJECT_SIZE(arg) \
        __builtin_object_size((FAR void *)(uintptr_t)(arg), 2)

/* Use _Generic to determine the type of the parameter */

#define NOTE_PRINTF_ARG_TYPE(__arg__) \
        _Generic(NOTE_PRINTF_PROMOTE(__arg__), \
                 float : NOTE_PRINTF_DOUBLE, \
                 double: NOTE_PRINTF_DOUBLE, \
                 char *: ({NOTE_PRINTF_OBJECT_SIZE(__arg__) > 0 ? \
                         NOTE_PRINTF_STRING : \
                         NOTE_PRINTF_INT_TYPE(__arg__);}), \
                 const char *: ({NOTE_PRINTF_OBJECT_SIZE(__arg__) > 0 ? \
                               NOTE_PRINTF_STRING : \
                               NOTE_PRINTF_INT_TYPE(__arg__);}), \
                 default: NOTE_PRINTF_INT_TYPE(__arg__))

/* Set the type of each parameter */

#define NOTE_PRINTF_TYPE(_, arg, index) + ((NOTE_PRINTF_ARG_TYPE(arg) << (index) * 2))
#define NOTE_PRINTF_TYPES(...)        0 FOREACH_ARG(NOTE_PRINTF_TYPE, _, ##__VA_ARGS__)

/* Using macro expansion to calculate the expression of tag, tag will
 * be a constant at compile time, which will reduce the number of
 * size in the code.
 */

#define NOTE_PRINTF_TAG(...) \
        ((GET_ARG_COUNT(__VA_ARGS__) << 28) + NOTE_PRINTF_TYPES(__VA_ARGS__))

#define sched_note_event(tag, level, event, buf, len) \
        sched_note_event_ip(tag, level, up_getpc(), event, buf, len)
#define sched_note_vprintf(tag, level, fmt, va) \
        sched_note_vprintf_ip(tag, level, up_getpc(), fmt, 0, &(va))

#if defined(CONFIG_DRIVERS_NOTE_STRIP_FORMAT) && !defined(__cplusplus)
/* The type tag describes at most 14 arguments.  A call with more arguments
 * keeps its format string and gives type 0.  C++ has no _Generic, so C++
 * calls keep their format string too.
 */

#  define sched_note_printf(tag, level, fmt, ...) \
          do \
            { \
              if (GET_ARG_COUNT(__VA_ARGS__) > 14) \
                { \
                  sched_note_printf_ip(tag, level, up_getpc(), fmt, 0, \
                                       ##__VA_ARGS__); \
                } \
              else \
                { \
                  static const locate_data(".printf_format") \
                  char __fmt__[] = fmt; \
                  uint32_t __type__ = NOTE_PRINTF_TAG(__VA_ARGS__); \
                  sched_note_printf_ip(tag, level, up_getpc(), __fmt__, \
                                       __type__, ##__VA_ARGS__); \
                } \
            } \
          while (0)
#else
#  define sched_note_printf(tag, level, fmt, ...) \
          sched_note_printf_ip(tag, level, up_getpc(),                      \
                               fmt, 0, ##__VA_ARGS__)
#endif

#define sched_note_begin(tag) \
        sched_note_event(tag, LOG_DEBUG, NOTE_DUMP_BEGIN, NULL, 0)
#define sched_note_end(tag) \
        sched_note_event(tag, LOG_DEBUG, NOTE_DUMP_END, NULL, 0)
#define sched_note_beginex(tag, str) \
        sched_note_event(tag, LOG_DEBUG, NOTE_DUMP_BEGIN, str, strlen(str))
#define sched_note_endex(tag, str) \
        sched_note_event(tag, LOG_DEBUG, NOTE_DUMP_END, str, strlen(str))
#define sched_note_mark(tag, str) \
        sched_note_event(tag, LOG_DEBUG, NOTE_DUMP_MARK, str, strlen(str))
#define sched_note_mark_track(tag, track, name) \
        do \
          { \
            struct note_max_s _tmp; \
            FAR char *_buf = (FAR char *)_tmp.data; \
            size_t _max = sizeof(_tmp.data); \
            size_t _nlen; \
            size_t _tlen = 0; \
            _nlen = strlcpy(_buf, (name), _max) + 1; \
            if (_nlen > _max) \
              { \
                _nlen = _max; \
              } \
            if ((track) != NULL && _nlen < _max) \
              { \
                _tlen = strlcpy(_buf + _nlen, (track), \
                                _max - _nlen) + 1; \
                if (_tlen > _max - _nlen) \
                  { \
                    _tlen = _max - _nlen; \
                  } \
              } \
            sched_note_event((tag), LOG_DEBUG, NOTE_DUMP_MARK, \
                             _buf, _nlen + _tlen); \
          } \
        while (0)

#define sched_note_counter(tag, name_, value_) \
        do \
          { \
            struct note_counter_s counter; \
            counter.value = value_; \
            strlcpy(counter.name, name_, NAME_MAX); \
            sched_note_event(tag, LOG_DEBUG, NOTE_DUMP_COUNTER, \
                             &counter, sizeof(counter)); \
          } \
        while (0)

#define sched_note_threadtime(_elapsed) \
        do \
          { \
            struct note_threadtime_s threadtime; \
            threadtime.elapsed = (_elapsed); \
            sched_note_event(NXTAG_SCHED, LOG_DEBUG, NOTE_DUMP_THREADTIME, \
                             &threadtime, sizeof(threadtime)); \
          } \
        while (0)

#define sched_note_async_begin(tag, name, cookie) \
        sched_note_async(tag, NOTE_DUMP_ASYNC_BEGIN, NULL, name, cookie)
#define sched_note_async_end(tag, name, cookie) \
        sched_note_async(tag, NOTE_DUMP_ASYNC_END, NULL, name, cookie)
#define sched_note_async_begin_track(tag, track, name, cookie) \
        sched_note_async(tag, NOTE_DUMP_ASYNC_BEGIN, track, name, cookie)
#define sched_note_async_end_track(tag, track, name, cookie) \
        sched_note_async(tag, NOTE_DUMP_ASYNC_END, track, name, cookie)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* This type identifies a note structure */

enum note_type_e
{
  NOTE_ALL,
  NOTE_START,
  NOTE_STOP,
  NOTE_SUSPEND,
  NOTE_RESUME,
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

  /* Always last */

  NOTE_TYPE_LAST
};

/* This structure provides the common header of each note */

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
#ifdef CONFIG_SMP
  uint16_t ncs_count;           /* Count of nested csections */
#endif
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
  uint16_t nih_irq;             /* IRQ number */
};

struct note_wdog_s
{
  struct note_common_s nwd_cmn;      /* Common note parameters */
  uintptr_t handler;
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

/* Manually aligned to the
 * 4-byte boundary as some compilers
 * like GHS prefers alignment and it's
 * no harm anyway.
 * Without packing the struct, implicitly
 * alignment will lead to an incorrect result
 * from SIZEOF_NOTE_PRINTF/SIZEOF_NOTE_EVENT
 */

struct note_printf_s
{
  struct note_common_s npt_cmn; /* Common note parameters */
  uintptr_t npt_ip;             /* Instruction pointer called from */
  uintptr_t npt_fmt;            /* Printf format string */
  uint8_t npt_tag;              /* Printf tag */
  uint8_t npt_level;            /* Event level */
  uint32_t npt_type;            /* Printf parameter type */
  char npt_data[2];             /* Print arguments */
};

#define SIZEOF_NOTE_PRINTF(n) (sizeof(struct note_printf_s) + \
                              ((n) - 2) * sizeof(uint8_t))

struct note_event_s
{
  struct note_common_s nev_cmn;      /* Common note parameters */
  uintptr_t nev_ip;                  /* Instruction pointer called from */
  uint8_t nev_tag;                   /* Event tag */
  uint8_t nev_level;                 /* Event level */
  uint8_t nev_data[2];               /* Event data */
};

#define SIZEOF_NOTE_EVENT(n) (sizeof(struct note_event_s) + \
                             ((n - 2)) * sizeof(uint8_t))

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

/* Maximum note structure for temporary buffer when copying from byte stream.
 */

struct note_max_s
{
  struct note_common_s cmn;
  uint8_t data[256 - sizeof(struct note_common_s)];
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#if defined(__cplusplus)
extern "C"
{
#endif

/****************************************************************************
 * Name: sched_note_*
 *
 * Description:
 *   If instrumentation of the scheduler is enabled, then some outboard
 *   logic must provide the following interfaces.  These interfaces are not
 *   available to application code.
 *
 * Input Parameters:
 *   tcb - The TCB of the thread.
 *
 * Returned Value:
 *   None
 *
 ****************************************************************************/

#if defined(CONFIG_SCHED_INSTRUMENTATION) && defined(CONFIG_DRIVERS_NOTE)
void sched_note_add(FAR const void *note, size_t notelen);
#else
#  define sched_note_add(n,l)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_SWITCH) && \
    defined(CONFIG_DRIVERS_NOTE)
void sched_note_start(FAR struct tcb_s *tcb);
void sched_note_stop(FAR struct tcb_s *tcb);
void sched_note_suspend(FAR struct tcb_s *tcb);
void sched_note_resume(FAR struct tcb_s *tcb);
void sched_note_taskname(void (FAR *handler)(FAR const void *,
                                             size_t, FAR void *),
                         FAR void *arg);
#else
#  define sched_note_stop(t)
#  define sched_note_start(t)
#  define sched_note_suspend(t)
#  define sched_note_resume(t)
#  define sched_note_taskname(t,a)
#endif

#if defined(CONFIG_SMP) && \
    defined(CONFIG_SCHED_INSTRUMENTATION_SWITCH) && \
    defined(CONFIG_DRIVERS_NOTE)
void sched_note_cpu_start(FAR struct tcb_s *tcb, int cpu);
void sched_note_cpu_started(FAR struct tcb_s *tcb);
#else
#  define sched_note_cpu_start(t,c)
#  define sched_note_cpu_started(t)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_PREEMPTION) && \
    defined(CONFIG_DRIVERS_NOTE)
void sched_note_preempt_lock(FAR struct tcb_s *tcb);
void sched_note_preempt_unlock(FAR struct tcb_s *tcb);
#else
#  define sched_note_preempt_lock(t)
#  define sched_note_preempt_unlock(t)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION) && \
    defined(CONFIG_DRIVERS_NOTE)
void sched_note_csection_enter(FAR struct tcb_s *tcb);
void sched_note_csection_leave(FAR struct tcb_s *tcb);
#else
#  define sched_note_csection_enter(t)
#  define sched_note_csection_leave(t)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_SPINLOCKS) && \
    defined(CONFIG_DRIVERS_NOTE)
void sched_note_spinlock(FAR volatile spinlock_t *spinlock, int type);
#else
#  define sched_note_spinlock(s,t)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_SYSCALL) && \
    defined(CONFIG_DRIVERS_NOTE)
void sched_note_syscall_enter(int nr, int argc, ...);
void sched_note_syscall_leave(int nr, uintptr_t result);
#else
#  define sched_note_syscall_enter(n,a,...)
#  define sched_note_syscall_leave(n,r)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER) && \
    defined(CONFIG_DRIVERS_NOTE)
void sched_note_irq_enter(int irq, FAR void *handler);
void sched_note_irq_leave(int irq, FAR void *handler);
#else
#  define sched_note_irq_enter(i,h)
#  define sched_note_irq_leave(i,h)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_WDOG) && \
    defined(CONFIG_DRIVERS_NOTE)
void sched_note_wdog_start(FAR void *handler, FAR const void *arg);
void sched_note_wdog_cancel(FAR void *handler, FAR const void *arg);
void sched_note_wdog_enter(FAR void *handler, FAR const void *arg);
void sched_note_wdog_leave(FAR void *handler, FAR const void *arg);
#else
#  define sched_note_wdog_start(h,a)
#  define sched_note_wdog_cancel(h,a) (void)(h); (void)(a)
#  define sched_note_wdog_enter(h,a)
#  define sched_note_wdog_leave(h,a)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_HEAP) && \
    defined(CONFIG_DRIVERS_NOTE)
void sched_note_heap_add(FAR void *heap, FAR void *mem,
                         size_t size, size_t used);
void sched_note_heap_remove(FAR void *heap, FAR void *mem,
                            size_t size, size_t used);
void sched_note_heap_alloc(FAR void *heap, FAR void *mem,
                           size_t size, size_t used);
void sched_note_heap_free(FAR void *heap, FAR void *mem,
                          size_t size, size_t used);
#else
#  define sched_note_heap_add(h,m,s,c)
#  define sched_note_heap_remove(h,m,s,c)
#  define sched_note_heap_alloc(h,m,s,c)
#  define sched_note_heap_free(h,m,s,c)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_DUMP) && \
    defined(CONFIG_DRIVERS_NOTE)
void sched_note_event_ip(uint8_t tag, uint8_t level, uintptr_t ip,
                         uint8_t event, FAR const void *buf,
                         size_t len);
void sched_note_vprintf_ip(uint8_t tag, uint8_t level, uintptr_t ip,
                           FAR const char *fmt, uint32_t type,
                           va_list *va) printf_like(4, 0);
#else
#  define sched_note_event_ip(t,l,i,e,b,n)
#  define sched_note_vprintf_ip(t,l,i,f,p,v)
#endif

#ifdef CONFIG_SCHED_INSTRUMENTATION_DUMP
void sched_note_printf_ip(uint8_t tag, uint8_t level, uintptr_t ip,
                          FAR const char *fmt, uint32_t type, ...)
                          printf_like(4, 6);

void sched_note_event_ip_ratelimit(uint8_t tag, uint8_t level, uintptr_t ip,
                                   uint8_t event, FAR const void *buf,
                                   size_t len);
void sched_note_vprintf_ip_ratelimit(uint8_t tag, uint8_t level,
                                     uintptr_t ip, FAR const char *fmt,
                                     uint64_t type, va_list *va)
                                     printf_like(4, 0);
void sched_note_printf_ip_ratelimit(uint8_t tag, uint8_t level,
                                    uintptr_t ip, FAR const char *fmt,
                                    uint64_t type, ...) printf_like(4, 6);

#define sched_note_event_ip_ratelimited(tag, level, ip, event, buf, len) \
  do                                                                     \
    {                                                                    \
      static DEFINE_RATELIMIT_STATE(_rs,                                 \
        CONFIG_DRIVERS_NOTE_RATELIMIT_INTERVAL,                          \
        CONFIG_DRIVERS_NOTE_RATELIMIT_BURST);                            \
      if (!ratelimit_islimited(&_rs))                                    \
        {                                                                \
          sched_note_event_ip(tag, level, ip, event, buf, len);          \
        }                                                                \
    }                                                                    \
  while (0)

#define sched_note_vprintf_ip_ratelimited(tag, level, ip, fmt, type, va) \
  do                                                                     \
    {                                                                    \
      static DEFINE_RATELIMIT_STATE(_rs,                                 \
        CONFIG_DRIVERS_NOTE_RATELIMIT_INTERVAL,                          \
        CONFIG_DRIVERS_NOTE_RATELIMIT_BURST);                            \
      if (!ratelimit_islimited(&_rs))                                    \
        {                                                                \
          sched_note_vprintf_ip(tag, level, ip, fmt, type, va);          \
        }                                                                \
    }                                                                    \
  while (0)

#define sched_note_printf_ip_ratelimited(tag, level, ip, fmt, type, ...) \
  do                                                                     \
    {                                                                    \
      static DEFINE_RATELIMIT_STATE(_rs,                                 \
        CONFIG_DRIVERS_NOTE_RATELIMIT_INTERVAL,                          \
        CONFIG_DRIVERS_NOTE_RATELIMIT_BURST);                            \
      if (!ratelimit_islimited(&_rs))                                    \
        {                                                                \
          sched_note_printf_ip(tag, level, ip, fmt, type,                \
                               ##__VA_ARGS__);                           \
        }                                                                \
    }                                                                    \
  while (0)

#define sched_note_async(tag, event, track, name, ck) \
        do \
          { \
            struct note_max_s _tmp; \
            FAR struct note_async_s *_d = \
              (FAR struct note_async_s *)_tmp.data; \
            size_t _max = sizeof(_tmp.data) - \
                          sizeof(struct note_async_s); \
            size_t _nlen; \
            size_t _tlen = 0; \
            _d->cookie = (ck); \
            _nlen = strlcpy(_d->names, (name), _max) + 1; \
            if (_nlen > _max) \
              { \
                _nlen = _max; \
              } \
            if ((track) != NULL && _nlen < _max) \
              { \
                _tlen = strlcpy(_d->names + _nlen, (track), \
                                _max - _nlen) + 1; \
                if (_tlen > _max - _nlen) \
                  { \
                    _tlen = _max - _nlen; \
                  } \
              } \
            sched_note_event((tag), LOG_INFO, (event), \
                             _d, sizeof(struct note_async_s) + \
                             _nlen + _tlen); \
          } \
        while (0)

#else
#  define sched_note_printf_ip(t,l,i,f,p,...)
#  define sched_note_event_ip_ratelimit(t,l,i,e,b,n)
#  define sched_note_vprintf_ip_ratelimit(t,l,i,f,p,v)
#  define sched_note_printf_ip_ratelimit(t,l,i,f,p,...)
#  define sched_note_event_ip_ratelimited(t,l,i,e,b,n)
#  define sched_note_vprintf_ip_ratelimited(t,l,i,f,p,va)
#  define sched_note_printf_ip_ratelimited(t,l,i,f,p,...)
#  define sched_note_async(t,e,r,n,c)
#endif /* CONFIG_SCHED_INSTRUMENTATION_DUMP */

#if defined(__cplusplus)
}
#endif
#endif /* __INCLUDE_NUTTX_SCHED_NOTE_H */
