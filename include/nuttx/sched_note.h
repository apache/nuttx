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

#include <nuttx/note/note_driver.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define NOTE_ALIGN(a) (((a) + sizeof(uint64_t) - 1) & \
                       ~(sizeof(uint64_t) - 1))
#ifdef __cplusplus
extern "C"
{
#endif

/* Printf argument type */

#define NOTE_PRINTF_UINT32 0
#define NOTE_PRINTF_UINT64 1
#define NOTE_PRINTF_DOUBLE 2
#define NOTE_PRINTF_STRING 3

/* Get/set printf tag. each parameter occupies 2 bits. The highest
 * bits are used to represent the number of parameters.
 * On 32-bit platforms (uintptr_t = 4 bytes): 4-bit count, up to 14 args.
 * On 64-bit platforms (uintptr_t = 8 bytes): 5-bit count, up to 29 args.
 */

#define NOTE_PRINTF_COUNT_BITS \
    (sizeof(uintptr_t) >= 8 ? 5 : 4)
#define NOTE_PRINTF_COUNT_SHIFT \
    (sizeof(uintptr_t) * 8 - NOTE_PRINTF_COUNT_BITS)

#define NOTE_PRINTF_GET_TYPE(tag, index) (((tag) >> (index) * 2) & 0x03)
#define NOTE_PRINTF_GET_COUNT(tag)       ((tag) >> NOTE_PRINTF_COUNT_SHIFT)

#define sched_note_event(event, tag, level, buf, len) \
        sched_note_event_ip(event, tag, level, up_getpc(), buf, len)
#define sched_note_vprintf(tag, level, fmt, va) \
        sched_note_vprintf_ip(tag, level, up_getpc(), fmt, va)

#define sched_note_printf(tag, level, fmt, ...) \
        sched_note_printf_ip(tag, level, up_getpc(), fmt, ##__VA_ARGS__)

#define sched_note_begin(tag) \
        sched_note_event(NOTE_DUMP_BEGIN, tag, LOG_DEBUG, NULL, 0)
#define sched_note_end(tag) \
        sched_note_event(NOTE_DUMP_END, tag, LOG_DEBUG, NULL, 0)
#define sched_note_beginex(tag, str) \
        sched_note_event(NOTE_DUMP_BEGIN, tag, LOG_DEBUG, str, strlen(str))
#define sched_note_endex(tag, str) \
        sched_note_event(NOTE_DUMP_END, tag, LOG_DEBUG, str, strlen(str))
#define sched_note_mark(tag, str) \
        sched_note_event(NOTE_DUMP_MARK, tag, LOG_DEBUG, str, strlen(str))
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
            sched_note_event(NOTE_DUMP_MARK, (tag), LOG_DEBUG, \
                             _buf, _nlen + _tlen); \
          } \
        while (0)

/* A single NOTE_DUMP_BINARY note is bounded by NOTE_BUFFER_SIZE and the
 * uint8_t nc_length field, so the note framework silently truncates a
 * larger payload.  sched_note_binary splits the buffer into note-sized
 * chunks so the whole payload is recorded through the global note path.
 */

#define SCHED_NOTE_BINARY_MAX (UINT8_MAX - SIZEOF_NOTE_EVENT(0))

#define sched_note_binary(tag, level, buf, len) \
        do \
          { \
            FAR const char *_sb_p = (FAR const char *)(buf); \
            size_t _sb_n = (len); \
            while (_sb_n > 0) \
              { \
                size_t _sb_c = _sb_n > SCHED_NOTE_BINARY_MAX ? \
                               SCHED_NOTE_BINARY_MAX : _sb_n; \
                sched_note_event(NOTE_DUMP_BINARY, tag, level, \
                                 _sb_p, _sb_c); \
                _sb_p += _sb_c; \
                _sb_n -= _sb_c; \
              } \
          } \
        while (0)

#define sched_note_counter(tag, name_, value_) \
        do \
          { \
            struct note_counter_s counter; \
            counter.value = value_; \
            strlcpy(counter.name, name_, NAME_MAX); \
            sched_note_event(NOTE_DUMP_COUNTER, tag, LOG_DEBUG, \
                             &counter, sizeof(counter)); \
          } \
        while (0)

#define sched_note_threadtime(_elapsed) \
        do \
          { \
            struct note_threadtime_s threadtime; \
            threadtime.elapsed = (_elapsed); \
            sched_note_event(NOTE_DUMP_THREADTIME, NXTAG_SCHED, LOG_DEBUG, \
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

#if defined(CONFIG_SCHED_INSTRUMENTATION_SWITCH) && defined(CONFIG_DRIVERS_NOTE)
#  define sched_note_start(t) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_START])) \
             { \
               note_start(t); \
             } \
         } \
       while (0)
#  define sched_note_stop(t) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_STOP])) \
             { \
               note_stop(t); \
             } \
         } \
       while (0)
#  define sched_note_suspend(t) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_SUSPEND])) \
             { \
               note_suspend(t); \
             } \
         } \
       while (0)
#  define sched_note_resume(t) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_RESUME])) \
             { \
               note_resume(t); \
             } \
         } \
       while (0)
#  define sched_note_ready(t,s) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_READY])) \
             { \
               note_ready(t,s); \
             } \
         } \
       while (0)
#  define sched_note_taskname(t) \
       do \
         { \
           if (!note_filter_type(NOTE_TASKNAME)) \
             { \
               note_taskname(t); \
             } \
         } \
       while (0)
#else
#  define sched_note_stop(t)
#  define sched_note_start(t)
#  define sched_note_suspend(t)
#  define sched_note_resume(t)
#  define sched_note_ready(t,s)
#  define sched_note_taskname(t)
#endif

#if defined(CONFIG_SMP) && defined(CONFIG_SCHED_INSTRUMENTATION_SWITCH) && defined(CONFIG_DRIVERS_NOTE)
#  define sched_note_cpu_start(t,c) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_CPU_START])) \
             { \
               note_cpu_start(t,c); \
             } \
         } \
       while (0)
#  define sched_note_cpu_started(t) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_CPU_STARTED])) \
             { \
               note_cpu_started(t); \
             } \
         } \
       while (0)
#else
#  define sched_note_cpu_start(t,c)
#  define sched_note_cpu_started(t)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_PREEMPTION) && defined(CONFIG_DRIVERS_NOTE)
#  define sched_note_preemption(t,l) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_PREEMPT_LOCK])) \
             { \
               note_preemption(t, true); \
             } \
         } \
       while (0)
#  define sched_note_preempt_unlock(t) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_PREEMPT_UNLOCK])) \
             { \
               note_preemption(t, false); \
             } \
         } \
       while (0)
#else
#  define sched_note_preempt_lock(t)
#  define sched_note_preempt_unlock(t)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_CSECTION) && defined(CONFIG_DRIVERS_NOTE)
#  define sched_note_csection(t,e) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_CSECTION_ENTER])) \
             { \
               note_csection(t, true); \
             } \
         } \
       while (0)
#  define sched_note_csection_leave(t) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_CSECTION_LEAVE])) \
             { \
               note_csection(t, false); \
             } \
         } \
       while (0)
#else
#  define sched_note_csection_enter(t)
#  define sched_note_csection_leave(t)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_SPINLOCKS) && defined(CONFIG_DRIVERS_NOTE)
void sched_note_spinlock_lock(FAR volatile void *spinlock);
void sched_note_spinlock_locked(FAR volatile void *spinlock);
void sched_note_spinlock_unlock(FAR volatile void *spinlock);
void sched_note_spinlock_abort(FAR volatile void *spinlock);
#else
#  define sched_note_spinlock(s,t)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_SYSCALL) && defined(CONFIG_DRIVERS_NOTE)
void sched_note_syscall_enter(int nr, int argc, ...);
void sched_note_syscall_leave(int nr, uintptr_t result);
#else
#  define sched_note_syscall_enter(n,a,...)
#  define sched_note_syscall_leave(n,r)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_IRQHANDLER) && defined(CONFIG_DRIVERS_NOTE)
#  define sched_note_irqhandler(i,h,e) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_IRQ_ENTER]) && \
               !note_filter_irq(i)) \
             { \
               note_irqhandler(i, h, true); \
             } \
         } \
       while (0)
#  define sched_note_irq_leave(i,h) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_IRQ_LEAVE]) && \
               !note_filter_irq(i)) \
             { \
               note_irqhandler(i, h, false); \
             } \
         } \
       while (0)
#else
#  define sched_note_irq_enter(i,h)
#  define sched_note_irq_leave(i,h)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_WDOG) && defined(CONFIG_DRIVERS_NOTE)
#  define sched_note_wdog(e,h,a) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_WDOG_START])) \
             { \
               note_wdog(NOTE_WDOG_START, h, a); \
             } \
         } \
       while (0)
#  define sched_note_wdog_cancel(h,a) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_WDOG_CANCEL])) \
             { \
               note_wdog(NOTE_WDOG_CANCEL, h, a); \
             } \
         } \
       while (0)
#  define sched_note_wdog_enter(h,a) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_WDOG_ENTER])) \
             { \
               note_wdog(NOTE_WDOG_ENTER, h, a); \
             } \
         } \
       while (0)
#  define sched_note_wdog_leave(h,a) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_WDOG_LEAVE])) \
             { \
               note_wdog(NOTE_WDOG_LEAVE, h, a); \
             } \
         } \
       while (0)
#else
#  define sched_note_wdog_start(h,a)
#  define sched_note_wdog_cancel(h,a) (void)(h); (void)(a)
#  define sched_note_wdog_enter(h,a)
#  define sched_note_wdog_leave(h,a)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_HEAP) && defined(CONFIG_DRIVERS_NOTE)
#  define sched_note_heap(e,h,m,s,c) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_HEAP_ADD])) \
             { \
               note_heap(NOTE_HEAP_ADD, h, m, s, c); \
             } \
         } \
       while (0)
#  define sched_note_heap_remove(h,m,s,c) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_HEAP_REMOVE])) \
             { \
               note_heap(NOTE_HEAP_REMOVE, h, m, s, c); \
             } \
         } \
       while (0)
#  define sched_note_heap_alloc(h,m,s,c) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_HEAP_ALLOC])) \
             { \
               note_heap(NOTE_HEAP_ALLOC, h, m, s, c); \
             } \
         } \
       while (0)
#  define sched_note_heap_free(h,m,s,c) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_HEAP_FREE])) \
             { \
               note_heap(NOTE_HEAP_FREE, h, m, s, c); \
             } \
         } \
       while (0)
#else
#  define sched_note_heap_add(h,m,s,c)
#  define sched_note_heap_remove(h,m,s,c)
#  define sched_note_heap_alloc(h,m,s,c)
#  define sched_note_heap_free(h,m,s,c)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_WQUEUE) && defined(CONFIG_DRIVERS_NOTE)
#  define sched_note_wqueue(e,w,a) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_WQUEUE_START])) \
             { \
               note_wqueue(NOTE_WQUEUE_START, w, a); \
             } \
         } \
       while (0)
#  define sched_note_wqueue_cancel(w,a) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_WQUEUE_CANCEL])) \
             { \
               note_wqueue(NOTE_WQUEUE_CANCEL, w, a); \
             } \
         } \
       while (0)
#  define sched_note_wqueue_enter(w,a) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_WQUEUE_ENTER])) \
             { \
               note_wqueue(NOTE_WQUEUE_ENTER, w, a); \
             } \
         } \
       while (0)
#  define sched_note_wqueue_leave(w,a) \
       do \
         { \
           if (static_branch_unlikely(&g_note_keys[NOTE_WQUEUE_LEAVE])) \
             { \
               note_wqueue(NOTE_WQUEUE_LEAVE, w, a); \
             } \
         } \
       while (0)
#else
#  define sched_note_wqueue(e,w,a)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_DUMP) && defined(CONFIG_DRIVERS_NOTE)
#  define sched_note_event_ip(e,t,l,i,b,n) note_event_ip(e,t,l,i,b,n)

#  ifdef CONFIG_DRIVERS_NOTE_STRIP_FORMAT
#    define sched_note_vprintf_ip(t,l,i,f,v) \
          do \
            { \
              locate_data("note_format") used_data \
              static const struct { uint8_t sz; char str[sizeof(f)]; } \
              fmt = { sizeof(f) - 1, f }; \
              locate_data("note_type") used_data \
              static const union { FAR const char *fmt; uintptr_t type; } \
              ft = { .fmt = fmt.str }; \
              note_vprintf_ip(t,l,i,fmt.str,ft.type,&(v)); \
            } \
          while (0)
#    define sched_note_printf_ip(t,l,i,f,...) \
          do \
            { \
              locate_data("note_format") used_data \
              static const struct { uint8_t sz; char str[sizeof(f)]; } \
              fmt = { sizeof(f) - 1, f }; \
              locate_data("note_type") used_data \
              static const union { FAR const char *fmt; uintptr_t type; } \
              ft = { .fmt = fmt.str }; \
              note_printf_ip(t,l,i,fmt.str,ft.type,##__VA_ARGS__); \
            } \
          while (0)
#  else
#    define sched_note_vprintf_ip(t,l,i,f,v) \
         do \
           { \
             static const struct { uint8_t sz; char str[sizeof(f)]; } \
             fmt = { sizeof(f) - 1, f }; \
             note_vprintf_ip(t,l,i,fmt.str,0,&(v)); \
           } \
         while (0)
#    define sched_note_printf_ip(t,l,i,f,...) \
         do \
           { \
             static const struct { uint8_t sz; char str[sizeof(f)]; } \
             fmt = { sizeof(f) - 1, f }; \
             note_printf_ip(t,l,i,fmt.str,0,##__VA_ARGS__); \
           } \
         while (0)
#  endif
#else
#  define sched_note_event_ip(t,l,i,e,b,n)
#  define sched_note_vprintf_ip(t,l,i,f,p,v)
#endif

#if defined(CONFIG_SCHED_INSTRUMENTATION_DUMP) && defined(CONFIG_DRIVERS_NOTE)
extern struct ratelimit_state_s g_note_ratelimit;

#  define sched_note_event_ip_ratelimit(e,t,l,i,b,n) \
       do \
         { \
           if (!ratelimit_islimited(&g_note_ratelimit)) \
             { \
               sched_note_event_ip(e,t,l,i,b,n); \
             } \
         } \
       while (0)

#  define sched_note_vprintf_ip_ratelimit(t,l,i,f,v) \
       do \
         { \
           if (!ratelimit_islimited(&g_note_ratelimit)) \
             { \
               sched_note_vprintf_ip(t,l,i,f,v); \
             } \
         } \
       while (0)

#  define sched_note_printf_ip_ratelimit(t,l,i,f,...) \
       do \
         { \
           if (!ratelimit_islimited(&g_note_ratelimit)) \
             { \
               sched_note_printf_ip(t,l,i,f, ##__VA_ARGS__); \
             } \
         } \
       while (0)

#define sched_note_event_ip_ratelimited(event, tag, level, ip, buf, len) \
  do                                                                     \
    {                                                                    \
      static DEFINE_RATELIMIT_STATE(_rs,                                 \
        CONFIG_DRIVERS_NOTE_RATELIMIT_INTERVAL,                          \
        CONFIG_DRIVERS_NOTE_RATELIMIT_BURST);                            \
      if (!ratelimit_islimited(&_rs))                                    \
        {                                                                \
          sched_note_event_ip(event, tag, level, ip, buf, len);          \
        }                                                                \
    }                                                                    \
  while (0)

#define sched_note_vprintf_ip_ratelimited(tag, level, ip, fmt, va) \
  do                                                                     \
    {                                                                    \
      static DEFINE_RATELIMIT_STATE(_rs,                                 \
        CONFIG_DRIVERS_NOTE_RATELIMIT_INTERVAL,                          \
        CONFIG_DRIVERS_NOTE_RATELIMIT_BURST);                            \
      if (!ratelimit_islimited(&_rs))                                    \
        {                                                                \
          sched_note_vprintf_ip(tag, level, ip, fmt, va);                \
        }                                                                \
    }                                                                    \
  while (0)

#define sched_note_printf_ip_ratelimited(tag, level, ip, fmt, ...) \
  do                                                                     \
    {                                                                    \
      static DEFINE_RATELIMIT_STATE(_rs,                                 \
        CONFIG_DRIVERS_NOTE_RATELIMIT_INTERVAL,                          \
        CONFIG_DRIVERS_NOTE_RATELIMIT_BURST);                            \
      if (!ratelimit_islimited(&_rs))                                    \
        {                                                                \
          sched_note_printf_ip(tag, level, ip, fmt,                      \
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
            sched_note_event((event), (tag), LOG_INFO, \
                             _d, sizeof(struct note_async_s) + \
                             _nlen + _tlen); \
          } \
        while (0)

#else
#  define sched_note_event_ip(e,t,l,i,b,n)
#  define sched_note_vprintf_ip(t,l,i,f,v)
#  define sched_note_printf_ip(t,l,i,f,...)
#  define sched_note_event_ip_ratelimit(e,t,l,i,b,n)
#  define sched_note_vprintf_ip_ratelimit(t,l,i,f,v)
#  define sched_note_printf_ip_ratelimit(t,l,i,f,...)
#  define sched_note_event_ip_ratelimited(e,t,l,i,b,n)
#  define sched_note_vprintf_ip_ratelimited(t,l,i,f,va)
#  define sched_note_printf_ip_ratelimited(t,l,i,f,...)
#  define sched_note_async(t,e,r,n,c)
#endif /* CONFIG_SCHED_INSTRUMENTATION_DUMP */

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_SCHED_NOTE_H */
