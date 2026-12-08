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
``mutex_debug_t`` with a doubly linked node and the holding thread, and
``tcb_s`` gets the queue ``hold_mutex``.  The node is doubly linked
because a mutex can be unlocked in any order.  The place where a mutex was
locked is ``mutex_t::backtrace``, which ``nxmutex_add_backtrace()`` fills,
so ``CONFIG_LIBC_MUTEX_BACKTRACE`` must be at least 1 (its default is 8
with this option).

The hooks are in ``include/nuttx/mutex.h`` and
``libs/libc/misc/lib_mutex.c``, because an uncontended mutex is taken in
the C library and never enters the kernel.  Only kernel code is tracked:
the flat build, and the kernel side of the protected and kernel builds.
Locks in interrupt context are ignored, and an unlock there is reported.
With the option off, the hooks
are empty macros and no field or code is added.

The hooks are one set that every lock debug feature shares, so that a
second feature, such as lock statistics, adds its own calls and fields to
it and not a second set of hooks next to these:
``nxmutex_stat_begin()`` before a lock that can block,
``nxmutex_acquired()`` after every successful lock (including trylock,
ticklock, clocklock, timedlock and restorelock), ``nxmutex_released()``
before every unlock (including breaklock), ``nxmutex_debug_init()`` with
the call site, ``nxmutex_stat_site()`` for a function that initializes a
mutex for its caller, and ``nxmutex_debug_reset()`` and
``nxmutex_debug_destroy()``.  This option's part of them is the
``lockdep_*()`` functions.  The fields of all features are in
``mutex_debug_t``.

Configuration
-------------

* ``CONFIG_DEBUG_LOCKDEP`` depends on ``DEBUG_FEATURES``, default ``n``.
* ``CONFIG_LIBC_MUTEX_BACKTRACE`` defaults to 8 when ``DEBUG_LOCKDEP`` is
  on.  A smaller value than 1 does not build.  The first frames are the
  lock functions, so the caller is not the first one.  In an unoptimized
  build (``sched_backtrace()`` is frame 1) it is frame 4 for
  ``nxmutex_lock()``, 5 for ``nxrmutex_lock()``, and 7 for
  ``pthread_mutex_lock()``, which goes through ``pthread_mutex_timedlock()``
  and ``pthread_mutex_take()``.  The default of 8 is enough for all three;
  a depth below 7 does not show the caller of a pthread mutex.
* ``CONFIG_DEBUG_LOCKDEP_REPORT_LIMIT`` (default 8) is the number of
  reports of each kind that are printed.  Later ones are only counted, so
  that a problem on a common path does not flood the syslog.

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

The following are reported to the syslog, with the held mutexes (each with
its backtrace) and a stack backtrace (``CONFIG_SCHED_BACKTRACE``).  Each
one is counted, and printed up to ``CONFIG_DEBUG_LOCKDEP_REPORT_LIMIT``
times for its kind:

1. A thread unlocks a mutex that is not in its queue, and that the
   semaphore of the mutex does not say it holds.  The second condition
   keeps out a mutex that was locked in early boot, before there was a
   thread to record it in.
2. A mutex is unlocked from an interrupt handler.  A mutex has an owner
   and an interrupt handler is not one (``nxsem_post()`` asserts on it as
   well, after the report).  What is printed is where the mutex was
   locked, since there is no thread.
3. A mutex is destroyed while a thread holds it, by that thread or by
   another one.  The report is printed before the mutex leaves the queue,
   so the queue it shows includes it, and the mutex is then taken out of
   the holder's queue, so the exit of the holder is not reported again.
   The holder is the one that the semaphore of the mutex names.
4. A mutex is initialized again while the calling thread holds it.  It is
   found by comparing the address of the node with the nodes in the
   calling thread's queue, never by following what the node says, because
   a mutex on a stack or in memory that is not cleared holds garbage.  The
   node is then taken out of the queue.
5. A thread exits holding mutexes.  This is checked in
   ``nxtask_recover()``, which every exit passes through (``exit()``,
   ``pthread_exit()``, ``task_delete()``, asynchronous cancellation) and a
   restart as well.  The first mutex is named, the others are in the list
   of held mutexes, and all of them are taken out of the queue.
6. The queue of a thread is not consistent (see below).

Robust pthread mutexes
----------------------

A robust pthread mutex that a thread holds when it exits is not an error:
``pthread_mutex_inconsistent()`` marks it, resets it, and the next locker
gets ``EOWNERDEAD``.  ``nxtask_recover()`` calls it first, and
``nxmutex_reset()`` takes the mutex out of the queue, so the check for
mutexes held at exit, which comes after it, does not see it.  The check is
before ``nxsem_recover()``, which releases the other mutexes and can let
a waiter take one over before it is looked at.  A pthread mutex that is not
robust (``PTHREAD_MUTEX_STALLED``) is reported.

Corrupted queues
----------------

A mutex whose memory is freed or overwritten while a thread holds it,
without ``nxmutex_destroy()``, leaves a node in the queue that points to
memory that is not the mutex any more.  Before a node is followed or
removed, its neighbours are checked: the previous one must point to it
and the next one point back, or it is the head or the tail.  Links that
are not aligned are not followed.  Every walk of a queue stops after 1024
nodes, since no thread holds that many, so a cycle does not keep a CPU in
the lockdep spinlock.  If a queue fails the check, "corrupted held-mutex
queue" is reported, the queue is emptied, and the walk stops.  The mutexes
that were in it keep their holder, so after this report the tracking is
only a hint.  The check is not complete: a link into freed memory that
is aligned is still read, and memory that was reused for something that
looks the same passes it.

``lockdep_dump()`` prints the counters and the mutexes of the calling
thread.  ``apps/testing/sched/lockdep`` tests the tracking.
