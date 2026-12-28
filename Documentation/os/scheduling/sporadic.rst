.. _sporadic_scheduling:

=====================
Sporadic Scheduling
=====================

``SCHED_SPORADIC`` is a POSIX real-time scheduling policy that gives a
thread a **bounded** amount of high-priority CPU time per period.  It is
enabled by ``CONFIG_SCHED_SPORADIC``; no thread uses it until the
application asks for it explicitly, with ``sched_setscheduler()``,
``sched_setparam()``, ``pthread_setschedparam()`` or the attributes of a
new pthread.

This page describes the NuttX implementation of the sporadic server,
which follows the corrected algorithm of Stanovich et al., *Defects of
the POSIX Sporadic Server and How to Correct Them* (RTAS'10).  The high
level introduction and the parameter list are in
:doc:`/os/scheduling/index`; the POSIX interface is in
:doc:`/reference/user/02_task_scheduling`.

Design goal
===========

Many real-time tasks are triggered by external events (user input, a
sensor interrupt, a network packet).  Their arrival times are not known in
advance, so the set cannot be analysed the way a set of periodic tasks is:
the worst-case response time of the other tasks is not bounded.

A sporadic server removes that uncertainty.  The thread is given a
budget ``sched_ss_init_budget`` and a period ``sched_ss_repl_period``,
and the scheduler guarantees that the effect of this thread on every other
thread is the effect of a periodic task with the same execution time and
period.  The set can then be analysed with rate-monotonic (RMS) or
earliest-deadline-first (EDF) analysis.

The policy has three properties:

- **Bounded budget**: within each replenishment period the thread spends at
  most ``sched_ss_init_budget`` CPU time at the high priority.
- **Periodic equivalence**: spent budget returns after one replenishment
  period, so the CPU demand of the thread is periodic.
- **Low priority fallback**: when the budget is spent the thread drops to
  ``sched_ss_low_priority`` and keeps running, instead of being suspended.
  No work is lost, and the schedulability of the higher priority threads
  is unaffected.

Parameters
==========

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - ``struct sched_param`` field
     - Meaning
   * - ``sched_priority``
     - The high priority, the priority of the thread while it has budget.
   * - ``sched_ss_low_priority``
     - The low priority, used once the budget is spent.  May be lower than
       every other priority in the system.
   * - ``sched_ss_init_budget``
     - The CPU time the thread may spend at the high priority within one
       replenishment period.  A ``struct timespec``.
   * - ``sched_ss_repl_period``
     - The length of one replenishment cycle, budget included.  A
       ``struct timespec``.
   * - ``sched_ss_max_repl``
     - The number of replenishment chunks the thread may have pending, from
       1 up to ``SS_REPL_MAX``, which is defined as
       ``CONFIG_SCHED_SPORADIC_MAXREPL`` in ``include/sched.h``.  The
       allocation pool of the implementation is sized from this value.

``nxsched_validate_sporadic()`` rejects a budget larger than the
replenishment period with ``-EINVAL``, so ``sched_setscheduler()``,
``sched_setparam()`` and ``pthread_create()`` all refuse it.  A budget
equal to the period is accepted; the code comment notes that this also
guarantees that the execution of any chunk after an unblock fits within
one replenishment period, which the replenishment rules rely on.

The three quantities
====================

The whole algorithm turns on three quantities, held in
``struct sporadic_s`` (``include/nuttx/sched.h``):

.. list-table::
   :header-rows: 1
   :widths: 24 76

   * - Quantity
     - Meaning
   * - The replenishment queue, ``repls``
     - A list of chunks, sorted by eligibility time.  Each chunk records
       an amount ``amt`` and the time ``time`` at which it becomes
       eligible.  The sum of the amounts is always exactly ``budget``.
   * - ``usage``
     - The execution time charged against the head chunk that has not been
       settled yet.
   * - ``capacity``
     - How much CPU time the thread may still spend now: when the head
       chunk is eligible, ``head->amt - usage``; when it is not, zero.
       ``capacity > 0`` means the thread runs at the high priority,
       otherwise at the low priority.

The invariant
=============

At every point, the replenishment queue is fully allocated:

.. math::

   budget = \sum_{i=0}^{n} amt_i

The assertion ``sporadic_q_sum(sporadic) == sporadic->budget`` checks this
invariant after every settlement, and the implementation guarantees that
the queue is never empty, so a head chunk always exists.

Data structures
===============

The replenishment chunk
-----------------------

.. code-block:: c

   struct sporadic_repl_s
   {
     struct list_node node;   /* Queue node; on the free stack, node.next
                               * chains the free entries.                    */
     clock_t          time;   /* Time when the chunk becomes eligible.      */
     uint32_t         amt;    /* Chunk size, in ticks.                       */
   };

The scheduling state
--------------------

.. code-block:: c

   struct sporadic_s
   {
     uint8_t   hi_priority;   /* Foreground priority.                        */
     uint8_t   low_priority;  /* Background priority.                        */
     uint8_t   max_repl;      /* Maximum number of replenishments.           */
     uint32_t  repl_period;   /* Replenishment period, in ticks.             */
     uint32_t  budget;        /* Execution budget, in ticks.                 */
     uint32_t  usage;         /* Execution charged against the head chunk.   */
     struct list_node repls;  /* Replenishment queue, sorted by time.       */
     FAR struct sporadic_repl_s *free; /* Free chunk stack, LIFO.            */
     FAR struct sporadic_repl_s *pool; /* Dynamically allocated pool.        */
     hrtimer_t replenishment; /* Replenishment timer.                        */
     FAR struct tcb_s *tcb;   /* Back pointer to the owning TCB.             */
   };

The queue and the pool are allocated per thread with
``kmm_zalloc()``, and the free entries are chained into a LIFO stack
through the ``node.next`` field.  Allocation and free are both O(1), and
the number of chunks is limited by ``max_repl`` instead of by a static
array.

State machine
=============

The state of a sporadic thread is held in two places: the value of
``tcb->timeslice``, and the priority the thread currently runs at.  The
replenishment queue holds the budget state.  Together they define the
state machine below.

States
------

.. list-table::
   :header-rows: 1
   :widths: 20 20 60

   * - State
     - ``timeslice``
     - Meaning
   * - **Foreground** (high priority)
     - ``> 0``
     - The thread runs at ``sched_priority`` and has ``timeslice`` ticks of
       budget left.  The replenishment timer is armed to expire when the
       remaining budget is exhausted.
   * - **Background** (low priority)
     - ``0``
     - The budget is spent, the thread runs at ``sched_ss_low_priority``
       and consumes no budget.  The replenishment timer is armed to expire
       when the head chunk becomes eligible.
   * - **Deferred demotion**
     - ``-1``
     - The budget ran out while the thread held the scheduler lock.  The
       queue is settled and the timer is armed, but the priority is left
       alone, because changing it would break the lock.  The demotion is
       performed by ``sched_unlock()``.
   * - **Inactive**
     - not applicable
     - The thread is not sporadic: either it never was, or the policy has
       been reset (``nxsched_stop_sporadic()``, ``nxsched_reset_sporadic()``,
       or the policy is changed to ``SCHED_FIFO``).

.. code-block:: text

   SCHED_SPORADIC — thread state machine
   ======================================

   The state is held in tcb->timeslice and the priority the thread
   runs at.  The replenishment queue holds the budget state.

     ┌────────────────────────────────────────────────────────────────────┐
     │ INACTIVE                                                           │
     ├────────────────────────────────────────────────────────────────────┤
     │ not a sporadic thread                                              │
     └────────────────────────────────────────────────────────────────────┘
                         policy change to SCHED_SPORADIC
                                        │
                                        │ nxsched_start_sporadic()
                                        ▼
     ┌────────────────────────────────────────────────────────────────────┐
     │ FOREGROUND  (high priority)                                        │
     ├────────────────────────────────────────────────────────────────────┤
     │ tcb->timeslice  > 0                                                │
     │ runs at         sched_priority                                     │
     │ hrtimer armed for budget exhaustion (tickless only)                │
     └────────────────────────────────────────────────────────────────────┘

     ╭─ tick: charge 1 tick ───────────────────────────────────────╮
     │  nxsched_process_sporadic()                                   │
     │  stays in Foreground while capacity > 0                       │
     │  drops to Background when the capacity is spent               │
     │  defers the demotion when the scheduler lock is held          │
     ╰───────────────────────────────────────────────────────────────╯
                                budget exhausted
                                        │
                                        │ sporadic_timer_expire()
                                        │ -> BUDGET CHECK
                                        ▼
     ┌────────────────────────────────────────────────────────────────────┐
     │ BACKGROUND  (low priority)                                         │
     ├────────────────────────────────────────────────────────────────────┤
     │ tcb->timeslice  = 0                                                │
     │ runs at         sched_ss_low_priority                              │
     │ hrtimer armed for head chunk eligibility (tickless only)          │
     └────────────────────────────────────────────────────────────────────┘

     ╭─ still not eligible: re-arm the timer ─────────────────────╮
     │  stays in Background                                         │
     ╰──────────────────────────────────────────────────────────────╯
                       replenishment: head chunk eligible
                                        │
                                        │ sporadic_timer_expire()
                                        │ -> sporadic_set_hipriority()
                                        │
                                        ╰────> back to FOREGROUND

     SUSPEND / RESUME between Foreground and Background
       suspend: charge elapsed; SPLIT CHECK if the capacity is left,
                BUDGET CHECK if it is spent (drops to Background)
       resume : merge eligible chunks, UNBLOCK CHECK; Foreground when
                the capacity is positive, Background otherwise

   ────────────────────────────────────────────

     ┌────────────────────────────────────────────────────────────────────┐
     │ DEFERRED DEMOTION                                                  │
     ├────────────────────────────────────────────────────────────────────┤
     │ tcb->timeslice  = -1                                               │
     │ priority        unchanged (lock held)                              │
     │ budget ran out while sched_lock() was held                         │
     └────────────────────────────────────────────────────────────────────┘

     FROM FOREGROUND: budget exhausted while the scheduler lock is
     held.  BUDGET CHECK runs with noswitches = true.

     ON sched_unlock(): sched_unlock() sees timeslice < 0 and calls
     nxsched_sporadic_lowpriority(), which charges the elapsed time to
     usage and repeats BUDGET CHECK with switches allowed.  The capacity
     decides the target: Background when it is spent, Foreground when
     it is still positive.

   ────────────────────────────────────────────

     ANY STATE -> INACTIVE
       policy change away from SCHED_SPORADIC
       nxsched_stop_sporadic() / nxsched_reset_sporadic()

The four states and what moves the thread between them.  The label on each
arrow is the event, and the name below it is the function that performs the
transition.

``timeslice`` cannot use ``0`` to mean "no pending demotion", because a
thread that has exactly used up its budget without overrun also has
``timeslice == 0``.  ``-1`` is reserved for the deferred demotion.

The available capacity is derived, not stored:

.. code-block:: c

   capacity = (head->time is eligible) ? head->amt - usage : 0;

``capacity > 0`` corresponds to the Foreground state, ``capacity == 0``
to the Background state.

Events
------

.. list-table::
   :header-rows: 1
   :widths: 28 72

   * - Event
     - Source
   * - Budget exhaustion
     - The per-task hrtimer expires while the thread is in the Foreground
       state (``sporadic_timer_expire()``, ``timeslice != 0``).
   * - Replenishment
     - The per-task hrtimer expires while the thread is in the Background
       state (``sporadic_timer_expire()``, ``timeslice == 0``).
   * - Tick
     - A tick interrupt in a non-tickless system
       (``nxsched_process_sporadic()``); charges one tick to ``usage``.
   * - Suspend
     - The thread blocks or is preempted (``nxsched_suspend_sporadic()``).
   * - Resume
     - The thread becomes runnable again
       (``nxsched_resume_sporadic()``).
   * - Unlock
     - The scheduler lock is released (``nxsched_sporadic_lowpriority()``,
       called from ``sched_unlock()``).
   * - Policy change
     - The thread becomes sporadic or stops being sporadic
       (``nxsched_start_sporadic()``, ``nxsched_stop_sporadic()``,
       ``nxsched_reset_sporadic()``).

Transitions
-----------

.. list-table::
   :header-rows: 1
   :widths: 17 22 22 39

   * - From
     - Event
     - To
     - Actions
   * - Inactive
     - Policy change to ``SCHED_SPORADIC``
     - Foreground
     - Validate the parameters, allocate the pool, build the first chunk
       with ``amt = budget`` and ``time = now``, set ``usage = 0`` and
       ``timeslice = budget``, publish the policy, boost to the high
       priority.
   * - Foreground
     - Budget exhaustion
     - Foreground or Background
     - Charge ``now - starttime`` to ``usage``, run BUDGET CHECK.  If the
       capacity is still positive, stay in the Foreground state and re-arm
       the timer for the new capacity.  Otherwise, drop to the low
       priority and re-arm the timer for the head chunk eligibility; if
       the scheduler lock is held, go to the Deferred demotion state
       instead.
   * - Foreground
     - Tick (non-tickless)
     - Foreground or Background
     - Charge one tick to ``usage``, run BUDGET CHECK, then either keep the
       Foreground state or drop to the Background state.
   * - Foreground
     - Suspend
     - Background (or Foreground)
     - Cancel the foreground timer, then charge ``now - starttime`` to
       ``usage``.  If the capacity is still positive, run SPLIT CHECK and
       stay in the Foreground state with the reduced capacity.  If it is
       zero or negative, run BUDGET CHECK; when the capacity is then
       non-positive, set ``timeslice = 0``, drop to the Background state
       and arm the replenishment timer.
   * - Background
     - Replenishment
     - Foreground or Background
     - Compute the capacity.  If the head chunk is eligible, set
       ``timeslice = capacity`` and ``starttime = now``, and boost to the
       high priority.  Otherwise stay in the Background state and re-arm
       the timer for the head chunk eligibility.
   * - Background
     - Resume
     - Foreground or Background
     - Merge the chunks that became eligible while the thread was not
       running (``sporadic_merge_capacity()``), set ``timeslice`` to the
       capacity and ``starttime = now``.  If the capacity is positive the
       foreground timer is armed for budget exhaustion and the priority is
       raised by the resume path that calls this hook; if it is zero or
       negative the thread stays at the Background priority.
   * - Deferred demotion
     - Unlock
     - Foreground or Background
     - Charge ``now - starttime`` to ``usage``, then run BUDGET CHECK with
       switches allowed.  The capacity decides the next state: if it is
       positive the thread goes back to the Foreground state and the
       foreground timer is armed, otherwise the drop to the low priority is
       performed and the replenishment timer is armed.
   * - Any
     - Policy change away from ``SCHED_SPORADIC``
     - Inactive
     - Cancel the timer, corrupt its expiration snapshot so an in-flight
       callback rejects itself, clear the policy, free the pool and reset
       the queue.

The timer callback
------------------

One hrtimer serves both events, and the callback distinguishes them by
``timeslice``:

- ``timeslice == 0`` — the **replenishment** event, the Background state.
- ``timeslice != 0`` — the **budget exhaustion** event, the Foreground
  state.

The callback starts by comparing ``expired`` with ``timer->expired`` and
returns zero when they differ.  A cancelled or re-armed timer therefore
cannot act on stale state.

Settlement: BUDGET CHECK
========================

``sporadic_budget_check()`` is called when the budget is exhausted, when
the thread is suspended and when the scheduler lock is released.  It does
three things.

#. **Recycle the consumed chunks.**  While ``usage >= head->amt``, the
   head chunk is fully consumed: ``usage -= head->amt``,
   ``head->time += repl_period``, and the chunk is re-inserted in the
   queue at its new, later time.  The invariant guarantees that at least
   one chunk remains when the loop ends.

#. **Charge the overrun.**  If ``usage`` is still positive, the execution
   exceeded the head chunk and the overrun was borrowed from the next
   chunk.  The eligibility time of the head chunk is postponed by
   ``usage``, and every chunk that becomes eligible by then is merged into
   the head.  This is the RTAS'10 fix for budget amplification: the
   overrun is repaid from the future budget instead of disappearing.

#. **Decide the state.**  Recompute the capacity.  If it is still positive
   the thread stays in the Foreground state; if not, it drops to the
   Background state and the replenishment timer is armed for the time at
   which the head chunk becomes eligible.

Suspension: SPLIT CHECK
=======================

When the thread is suspended while it still has capacity
(``sporadic_split_check()``), the head chunk is only partly consumed.  The
consumed part becomes a chunk of its own with ``amt = usage`` and
``time = head->time + repl_period``; the unconsumed part keeps its
original eligibility time.  The amount of the head chunk is reduced by
``usage`` and the new chunk is inserted in the queue at its new time.

This is the RTAS'10 fix for premature replenishment: without the split the
whole chunk keeps its original eligibility time, so a chunk that was
consumed could become eligible again without waiting a full period.

Resumption: UNBLOCK CHECK
=========================

When the thread becomes runnable again (``nxsched_resume_sporadic()``),
several chunks may have become eligible while it was not running.
``sporadic_merge_capacity()`` sets the eligibility time of the head chunk
to now and merges the following chunks whose eligibility time falls inside
the execution window of the head chunk, that is
``next->time <= now + head->amt - usage``.  Those chunks would have become
eligible before the head chunk was used up, so merging them does not
affect the isolation.  After the merge, ``timeslice`` becomes the capacity
and ``starttime`` becomes now.

Scheduler lock
===============

While a thread holds the scheduler lock, it must not change priority, so
running out of budget cannot be followed immediately by the drop to the
low priority.  The implementation settles the queue and charges the
overrun as usual, but leaves the priority alone:

- BUDGET CHECK runs with ``noswitches = true``.  The consumed chunks are
  recycled, the overrun is charged and the timer is armed, but the drop is
  skipped and ``timeslice`` is set to ``-1``.
- ``sched_unlock()`` sees ``timeslice < 0`` and calls
  ``nxsched_sporadic_lowpriority()``, which repeats the settlement with
  ``noswitches = false`` and performs the deferred drop.

The ``-1`` marker is needed because ``timeslice == 0`` is also the value
of a thread that used up its budget exactly, without overrun.

Why these fixes matter
======================

The three defects RTAS'10 identifies in the POSIX specification, and how
this implementation corrects them:

.. list-table::
   :header-rows: 1
   :widths: 22 39 39

   * - Defect
     - POSIX behaviour
     - Correction in this implementation
   * - Budget amplification
     - The overrun is never charged back, so the queue total grows past
       the budget and the thread can approach 100% of the CPU.
     - The overrun is charged by postponing the eligibility of the head
       chunk and merging (BUDGET CHECK), so it is repaid from future
       budget.
   * - Premature replenishment
     - Chunks with different eligibility times are added to a single
       capacity, so the later budget becomes usable early.
     - The queue is splittable (SPLIT CHECK), so every chunk keeps its own
       eligibility time and no budget becomes usable sooner than one
       period after it was consumed.
   * - Temporal isolation failure
     - The background priority is still above every non-real-time thread,
       so a thread whose budget is spent can still starve them.
     - ``sched_ss_low_priority`` may be set below every system priority.

Invariants checked in the code
==============================

- ``sporadic_q_sum(sporadic) == sporadic->budget`` after every settlement
  (``DEBUGASSERT`` in ``sporadic_budget_check()`` and in
  ``nxsched_resume_sporadic()``).
- The replenishment queue is never empty, so ``sporadic_q_head()`` can
  assert ``!list_is_empty(&sporadic->repls)``.
- ``timeslice >= 0`` in ``nxsched_resume_roundrobin()`` for the round-robin
  case; the sporadic ``timeslice`` is ``> 0`` in the Foreground state,
  ``0`` in the Background state and ``-1`` while a demotion is deferred.

See also
========

- :doc:`/os/scheduling/index` — the scheduling policies and the thread
  states.
- :doc:`/reference/user/02_task_scheduling` — the POSIX interface.
- ``sched/sched/sched_sporadic.c`` — the implementation.
- ``testing/ostest/sporadic.c`` and ``testing/ostest/sporadic2.c`` in the
  ``nuttx-apps`` repository — the tests, including the dual sporadic thread
  test.
