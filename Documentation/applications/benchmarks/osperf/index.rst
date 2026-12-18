=======================================
``osperf`` System performance profiling
=======================================

``osperf`` measures how long common operating system operations take:
creating and switching threads, waking a thread through a semaphore,
condition variable or message queue, pipes, ``poll()``, the
high-priority work queue, and a few baselines.  Each test is run many
times and the longest, shortest and average times are printed in
nanoseconds.

Use it to compare boards, configurations or compiler settings, or to
check that a change to the scheduler or a driver did not make these
paths slower.

Configuration
=============

Enable the application:

.. code-block:: kconfig

   CONFIG_BENCHMARK_OSPERF=y

``CONFIG_BENCHMARK_OSPERF`` depends on ``CONFIG_PIPES`` and
``CONFIG_SCHED_HPWORK``.

Other options:

- ``CONFIG_BENCHMARK_OSPERF_PRIORITY``: priority of the ``osperf`` task
  (default 100).  Tests that need a second thread create it with
  ``SCHED_FIFO`` at this priority, or one above or below it.
- ``CONFIG_BENCHMARK_OSPERF_STACKSIZE``: stack size of the ``osperf``
  task (default ``CONFIG_DEFAULT_TASK_STACKSIZE``).

Timing source
-------------

``osperf`` reads the time with ``perf_gettime()``.  For results finer
than one system tick, the board needs a high-resolution counter:

- If the architecture has a hardware performance counter
  (``CONFIG_ARCH_HAVE_PERF_EVENTS``), enable ``CONFIG_ARCH_PERF_EVENTS``.
  On Arm Cortex-M this uses the DWT cycle counter.
- If the architecture has no such counter, the arch alarm or timer
  driver (``CONFIG_ALARM_ARCH`` or ``CONFIG_TIMER_ARCH``) is used when it
  is present.  This is how the simulator gets its time.

In any other case ``perf_gettime()`` falls back to the system tick, and
most results will be 0 or a whole tick (10 ms with the default
``CONFIG_USEC_PER_TICK``).

Usage
=====

.. code-block:: console

   osperf [-c count] [-d] [-h] [-l] [name]

- ``-c count``: number of times to run each test (default 100).
- ``-d``: also print the time of every run.
- ``-h``: show the help text.
- ``-l``: list the tests available in this build.
- ``name``: run only this test.  Without a name, all tests are run.

Examples:

.. code-block:: console

   nsh> osperf
   nsh> osperf -l
   nsh> osperf -c 1000 context-switch
   nsh> osperf -c 20 -d semwait

Tests
=====

The time for each test covers only the part described below.  Setup,
such as creating the second thread or opening the pipe, is not counted.

``pthread-create``
  From ``pthread_create()`` until the new thread, one priority higher,
  starts running.

``pthread-switch``
  From ``sem_post()`` until a higher-priority thread that was waiting on
  the semaphore runs.

``pthread-cond-signal``
  Lock a mutex, ``pthread_cond_signal()`` with no thread waiting, and
  unlock the mutex.

``pthread-cond-signal-switch``
  From locking the mutex and signalling until a higher-priority thread
  waiting on the condition variable wakes up and releases the mutex.

``context-switch``
  From ``sched_yield()`` until the other thread, at the same priority,
  returns from its own ``sched_yield()``.

``smp-same-core-switch``, ``smp-cross-core-switch``
  Only with ``CONFIG_SMP``.  From ``sem_post()`` until a higher-priority
  thread pinned to the same CPU, or to another CPU, runs.  The cross-core
  test needs more than one CPU.

``hpwork``
  Only in flat builds (``CONFIG_BUILD_FLAT``).  From ``work_queue()`` on
  the high-priority work queue, with no delay, until the work function
  runs.

``poll-write``
  A lower-priority thread writes one byte to a pipe while the main
  thread waits in ``poll()``.  The time runs from just before the
  ``write()`` until ``poll()`` returns.

``pipe-rw``
  Write one byte to a pipe and read it back in the same thread.

``mqueue-send``
  Not available with ``CONFIG_DISABLE_MQUEUE``.  From ``mq_send()``
  until a higher-priority thread waiting in ``mq_receive()`` runs.

``semwait``
  ``sem_wait()`` on a semaphore that is available, so it does not block.

``sempost``
  ``sem_post()`` with no thread waiting.

``mutex-lock``, ``mutex-unlock``
  ``nxmutex_lock()`` on a free mutex, and ``nxmutex_unlock()`` with no
  thread waiting.

``null-op``
  Two time reads back to back.  This is the cost of the measurement
  itself, and is a floor for the other results.

``atomic-calculate``
  A sequence of eight atomic operations: set, read, add, subtract, AND,
  OR, XOR and compare-exchange.

``function-call``
  One call to an empty function through a function pointer.

In flat builds, ``osperf`` disables interrupts around each run to
reduce noise from timer ticks and other interrupts.

Reading the output
==================

Example from the simulator (``sim:nsh``, NuttX 13.1.1, on an x86-64
Linux host):

.. code-block:: console

   nsh> osperf
   OS performance args: count:100, detail:false
   ==============================================================
   Describe                                Max        Min        Avg
   pthread-create                         8360       3123       3365
   pthread-switch                         1459        618        671
   pthread-cond-signal                     753         89         99
   pthread-cond-signal-switch             3268       2666       2704
   context-switch                          746        621        663
   hpwork                                 3756       1909       1984
   poll-write                             3408       2330       2428
   pipe-rw                                2906       1846       1903
   mqueue-send                            2709       1635       1760
   semwait                                 147         39         43
   sempost                                 184         37         53
   mutex-lock                              188         42         45
   mutex-unlock                             54         36         39
   null-op                                  47         26         28
   atomic-calculate                         59         54         55
   function-call                          7564         25        102

``Max``, ``Min`` and ``Avg`` are the longest, shortest and average time
of the runs, in nanoseconds.  ``Avg`` is rounded down to a whole number.

A single slow run, such as the first one or, on the simulator, one
delayed by the host, can make ``Max`` much larger than ``Avg``.  Use
``-d`` to see every run, and a larger ``-c`` for a more stable average.

Simulator numbers depend on the host machine and are not a guide to
real hardware.  Compare results from the same board, with the same
configuration and compiler options.
