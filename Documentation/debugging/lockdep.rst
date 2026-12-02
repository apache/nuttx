==========================
Mutex Held-Lock Tracking
==========================

Overview
--------

``CONFIG_DEBUG_LOCKDEP`` keeps, for every thread, a stack of the mutexes
(``mutex_t`` and ``rmutex_t``) that it holds and of the code that locked
each one.  It is the first part of a lock order validator (issue #15446);
it does not check lock order yet.

The hooks are in ``include/nuttx/mutex.h`` and
``libs/libc/misc/lib_mutex.c``, because an uncontended mutex is taken in
the C library and never enters the kernel.  Only kernel code is tracked:
the flat build, and the kernel side of the protected and kernel builds.
Calls from interrupt context are ignored.  With the option off, the hooks
are empty macros and no field or code is added.

Configuration
-------------

* ``CONFIG_DEBUG_LOCKDEP`` depends on ``DEBUG_FEATURES``, default ``n``.
* ``CONFIG_DEBUG_LOCKDEP_DEPTH`` (default 8) is the number of mutexes
  tracked per thread.  Each entry costs two pointers in every TCB.

Behavior
--------

* A recursive mutex is one entry, however many times it is locked.
* Mutexes may be unlocked in any order.

The following are reported to the syslog, the first time with the held
stack and a backtrace (``CONFIG_SCHED_BACKTRACE``), and are counted:

1. A thread holds more mutexes than ``CONFIG_DEBUG_LOCKDEP_DEPTH``.
2. A thread unlocks a mutex that is not on its stack.
3. A thread destroys a mutex that it holds.  The mutex is then forgotten,
   so its exit is not reported again.
4. A thread exits holding mutexes.  This is checked in
   ``nxtask_exithook()``, which every exit passes through: ``exit()``,
   ``pthread_exit()``, ``task_delete()`` and asynchronous cancellation.

``lockdep_dump()`` prints the counters and the held stack of the calling
thread.  ``apps/testing/sched/lockdep`` tests the tracking.
