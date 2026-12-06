==========================
Mutex Held-Lock Tracking
==========================

Overview
--------

``CONFIG_DEBUG_LOCKDEP`` keeps, for every thread, a queue of the mutexes
(``mutex_t`` and ``rmutex_t``) that it holds, and for each mutex the
backtrace of the code that locked it.  It is the first part of a lock
order validator (issue #15446); it does not check lock order yet.

The layout is the one of ``CONFIG_SPINLOCK_DEBUG``.  ``mutex_t`` gets a
``lockdep_debug_t`` with a doubly linked node and the holding thread, and
``tcb_s`` gets the queue ``hold_mutex``.  The node is doubly linked
because a mutex can be unlocked in any order.  The place where a mutex was
locked is ``mutex_t::backtrace``, which ``nxmutex_add_backtrace()`` fills,
so ``CONFIG_LIBC_MUTEX_BACKTRACE`` must be at least 1 (its default is 8
with this option).

The hooks are in ``include/nuttx/mutex.h`` and
``libs/libc/misc/lib_mutex.c``, because an uncontended mutex is taken in
the C library and never enters the kernel.  Only kernel code is tracked:
the flat build, and the kernel side of the protected and kernel builds.
Calls from interrupt context are ignored.  With the option off, the hooks
are empty macros and no field or code is added.

Configuration
-------------

* ``CONFIG_DEBUG_LOCKDEP`` depends on ``DEBUG_FEATURES``, default ``n``.
* ``CONFIG_LIBC_MUTEX_BACKTRACE`` defaults to 8 when ``DEBUG_LOCKDEP`` is
  on.  A smaller value than 1 does not build.  The first frames are the
  lock functions; in an unoptimized build the caller is the fourth or
  fifth, so a depth below 5 may not show it.

Cost with the option on: two pointers in every ``tcb_s``, and three words
(node and holder) plus the backtrace in every ``mutex_t``.  This also makes
``pthread_mutex_t`` larger.

Behavior
--------

* A recursive mutex is one entry, however many times it is locked.
* Mutexes may be unlocked in any order.
* Another thread can change a thread's queue: a mutex destroyed while it
  is held, or unlocked by another thread, or a thread that exits.  All
  changes are made with one spinlock held, which is only ``irq_save()``
  without SMP.

The following are reported to the syslog, the first time with the held
mutexes (each with its backtrace) and a stack backtrace
(``CONFIG_SCHED_BACKTRACE``), and are counted:

1. A thread unlocks a mutex that it does not hold.
2. A mutex is destroyed while a thread holds it, by that thread or by
   another one.  The mutex is then taken out of the holder's queue, so the
   exit of the holder is not reported again.  The holder is the one that
   the semaphore of the mutex names.
3. A thread exits holding mutexes.  This is checked in
   ``nxtask_exithook()``, which every exit passes through: ``exit()``,
   ``pthread_exit()``, ``task_delete()`` and asynchronous cancellation.
   The mutexes are then taken out of the queue.

A mutex whose memory is freed while a thread holds it, without
``nxmutex_destroy()``, leaves a node in the queue that points to freed
memory.  Initializing a mutex clears its node.

``lockdep_dump()`` prints the counters and the mutexes of the calling
thread.  ``apps/testing/sched/lockdep`` tests the tracking.
