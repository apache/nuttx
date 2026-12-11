==================================================================
Effects of Disabling Interrupts or Pre-Emption on Response Latency
==================================================================

Rate Monotonic Scheduling
=========================

**Assumption**

  No resource sharing (processes do not share resources, e.g. a hardware
  resource, a queue, or any kind of semaphore blocking or non-blocking
  (busy-waits)).

  Wikipedia “Rate Monotonic Scheduling”

**Real world**

We must protect shared resources with locks of some kind. The most aggressive:

#. Disabling interrupts, and
#. Disabling pre-emption.

What are the effects of real-time performance when this assumptions is violated?

Normal Interrupt Processing
---------------------------

.. figure:: normal_interrupt.png
   :align: center

Effect of Disabling Interrupts
------------------------------

.. figure:: disabling_interrupts.png
   :align: center

Effect of Disabling Pre-emption
-------------------------------

.. figure:: disabling_preemption.png
   :align: center

Ready-to-Run List Insertion
---------------------------

When an interrupt handler wakes a task, for example with ``sem_post()``,
``nxsched_add_readytorun()`` inserts the task into the ready-to-run list
with interrupts disabled.  The list is sorted by priority, and
``nxsched_add_prioritized()`` walks it from the head past every ready
task of equal or higher priority.  The time that interrupts stay disabled,
and so the latency of every other interrupt, grows with the number of
those tasks.

``CONFIG_SCHED_READYLIST_INDEX`` makes the insertion into the
ready-to-run list take the same time whatever the number of ready tasks.
Insertion into the pending list, and the merge of the pending list when
the scheduler is unlocked, still walk the lists.  It records the last ready task at
each priority and a bitmap of the priorities that have a ready task, and
links the new task after the last task at the nearest priority at or
above its own.  The order of the list does not change.  It costs one
pointer per priority plus 36 bytes of RAM (40 where a ``long`` has 64
bits), for each CPU in a BMP build, and it is not available with
``CONFIG_SMP``.  With
``CONFIG_DEBUG_ASSERTIONS`` the index is checked against the list after
every change, which walks the list, so use that for testing only.
