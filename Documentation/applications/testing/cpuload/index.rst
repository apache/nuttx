========================
``cpuload`` cpuload test
========================

``cpuload`` keeps the CPU busy at a fixed percentage. It is useful for
checking the CPU load measurement (``ps``, ``top``, ``/proc/cpuload``) and
for watching how the rest of the system behaves while one task takes a known
share of the CPU.

The source is in ``apps/system/cpuload``.

How it works
============

The task runs a loop that never returns. Each pass busy-waits with
``up_udelay()`` and then sleeps with ``usleep()``. One pass lasts 100 CPU load
ticks, and the ``-p`` value sets how much of that time is spent busy-waiting.
With the default 10 ms system tick, one pass takes one second, so
``cpuload -p 30`` busy-waits for 300 ms and sleeps for 700 ms.

If ``CONFIG_SCHED_CPULOAD_EXTCLK`` is set, the tick length comes from
``CONFIG_SCHED_CPULOAD_TICKSPERSEC`` instead of the system tick.

The task is started with priority 253, so it runs ahead of most other tasks
while it is busy-waiting.

Configuration
=============

``CONFIG_SYSTEM_CPULOAD``
  Builds the ``cpuload`` command.

The command works without anything else, but these options are needed to see
and control it:

``CONFIG_SCHED_CPULOAD_SYSCLK`` (or another CPU load clock source)
  Enables CPU load measurement, so ``ps`` shows a ``CPU`` column.
  ``CONFIG_SCHED_CPULOAD_NONE`` turns measurement off.

``CONFIG_SIG_DEFAULT``
  Enables the default signal actions. Without it, ``kill`` does not stop the
  task.

Usage
=====

.. code-block:: console

   cpuload [-c cpu] -p percent

Options
=======

``-p percent``
  Share of each pass spent busy-waiting, from 1 to 100. The default is 50.
  A value outside this range prints the usage text and exits.

``-c cpu``
  Bind the task to one CPU. CPUs are numbered from 0. This only has an effect
  when ``CONFIG_SMP`` is enabled. Without ``-c`` the task is not bound to any
  CPU.

Example
=======

This output is from ``sim:nsh`` with ``CONFIG_SYSTEM_CPULOAD``,
``CONFIG_SCHED_CPULOAD_SYSCLK`` and ``CONFIG_SIG_DEFAULT`` enabled.

Start the task in the background, since it never exits:

.. code-block:: console

   nsh> cpuload -p 30 &
   cpuload [6:253]

After a few seconds, ``ps`` shows the load:

.. code-block:: console

   nsh> ps
     TID   PID  PPID PRI POLICY   TYPE    NPX STATE    EVENT     SIGMASK            STACK    CPU COMMAND
       0     0     0   0 FIFO     Kthread   - Ready              0000000000000000 0069584 62.8% Idle_Task
       1     0     0 224 FIFO     Kthread   - Waiting  Semaphore 0000000000000000 0067456  0.0% sim_loop_wq 0x1095743a0 0x109574420
       2     0     0 224 FIFO     Kthread   - Waiting  Semaphore 0000000000000000 0067472  0.0% hpwork 0x1047e1218 0x1047e1298
       4     4     0 100 FIFO     Task      - Waiting  Semaphore 0000000000000000 0067504  0.0% init_main
       5     5     4 100 FIFO     Task      - Running            0000000000000000 0067504  0.8% sh
       6     6     5 253 FIFO     Task      - Waiting  Signal    0000000000000000 0067488 36.8% cpuload -p 30

The measured value is a little above 30% because the load is averaged over
time and includes the loop's own overhead.

Stop the task with ``kill``. The idle task goes back to 100%:

.. code-block:: console

   nsh> kill 6
   nsh> ps
     TID   PID  PPID PRI POLICY   TYPE    NPX STATE    EVENT     SIGMASK            STACK    CPU COMMAND
       0     0     0   0 FIFO     Kthread   - Ready              0000000000000000 0069584 100.0% Idle_Task
       1     0     0 224 FIFO     Kthread   - Waiting  Semaphore 0000000000000000 0067456  0.0% sim_loop_wq 0x1095743a0 0x109574420
       2     0     0 224 FIFO     Kthread   - Waiting  Semaphore 0000000000000000 0067472  0.0% hpwork 0x1047e1218 0x1047e1298
       4     4     0 100 FIFO     Task      - Waiting  Semaphore 0000000000000000 0067504  0.0% init_main
       5     5     4 100 FIFO     Task      - Running            0000000000000000 0067504  0.0% sh

An invalid percentage prints the usage text:

.. code-block:: console

   nsh> cpuload -p 0
   Missing required arguments

   Usage: cpuload [-c cpu] -p percent

   Where:
     -c bind to specific CPU, don't bind CPU if no this option
     -p process percent[1-100], exectime / (exectime + idletime)

See also
========

- :ref:`cmdps`
- :ref:`cmdkill`
