============================
Sampled heap checks (KFENCE)
============================

KFENCE checks selected allocations in the default NuttX heap manager.
It records the allocating task and can capture its call stack.  It
checks memory at allocator boundaries, so the task that triggers a
report may differ from the task that damaged the allocation.

* A 16-byte canary follows the requested payload.  A change detected
  at free or resize raises a heap overflow report.
* Freed blocks of up to 16 KiB with intact canaries enter a FIFO
  quarantine.  Every eviction rechecks the canary.  When a fingerprint
  is available, KFENCE also compares the first 128 bytes of the payload
  (or the entire payload if smaller) and a hash of the rest.  A payload
  change alone raises a write-after-free report.  A damaged canary
  raises one overflow report even if the payload also changed.
* A second free raises a report while the original free record remains
  available and the address has not been reused.

The checks cannot detect reads, writes that leave no observable change,
or writes that miss the canary.  The quarantine delays reuse and can
hold up to 32 blocks, or 512 KiB of payload plus allocator overhead.

Configuration
-------------

KFENCE defaults to off.  It requires the default heap manager,
frame pointers, a flat uniprocessor build and KASAN disabled.
For a simulator, configure
``sim:nsh`` with the matching NuttX Apps tree and select the following
options in ``make menuconfig``.  Keep the unstripped ``nuttx`` executable
for address lookup.

.. code-block:: text

   CONFIG_MM_DEFAULT_MANAGER=y
   CONFIG_FRAME_POINTER=y
   CONFIG_MM_KFENCE=y
   CONFIG_MM_KFENCE_SAMPLE_N=1
   CONFIG_SCHED_BACKTRACE=y
   CONFIG_DEBUG_SYMBOLS=y
   CONFIG_MM_KFENCE_LEAK=y
   CONFIG_TESTING_KFENCE=y

``CONFIG_MM_KFENCE_LEAK`` enables optional manual scans and requires
``CONFIG_SCHED_BACKTRACE``.
``CONFIG_TESTING_KFENCE`` builds the separate ``testing/kfence`` command
from NuttX Apps.  Applications can use the diagnostic interfaces in
``<nuttx/mm/kfence.h>`` without the command.

Set ``CONFIG_MM_KFENCE_SAMPLE_N`` to a positive integer N.  For N
greater than one, each complete block of N sampling decisions selects
one position.  KFENCE hashes the zero-based block index and takes the
remainder modulo N to select a zero-based position.  This varies the
phase for periodic workloads and repeats for the same decision order.
Selection does not guarantee a successful allocation or registration.

The ``KFENCE sample`` line in ``kfence stats`` reports N, the number
of decisions (``tick``), sampling exclusions and ``phase=block-hash``.
The sequence restarts when the 32-bit tick wraps, which can truncate
the final block.  For N equal to one, all eligible attempts are
selected and the tick stays at zero.

An aligned allocation is tracked at its final address.  A resize of an
existing object keeps its sampling decision across address changes.
For tracked blocks, ``mm_malloc_size()`` returns the requested size to
keep the canary outside the reported capacity.

The tracking table has 1024 slots.  A separate pool holds fingerprints
for up to 32 quarantined objects.  A full FIFO returns the oldest
object's slot before taking the new snapshot.  If no slot is available,
the object stays in the FIFO with only its canary checked at eviction.
Changes confined to that object's payload then go undetected.

Increasing N reduces the frequency
of tracking but leaves the static tables in place.  Check the link map
and available heap before enabling KFENCE on a memory-constrained board.

Running the tests
-----------------

Use an isolated debug build with N set to 1.  These tests deliberately
trigger reports and depend on the detector counters.  Run them without
other tasks generating reports at the same time.

.. code-block:: text

   nsh> kfence stats
   nsh> kfence legal
   nsh> kfence cases
   nsh> kfence inject 10
   nsh> kfence evict
   nsh> kfence stats

``legal`` checks allocation, resize, alignment and size queries.  It
includes a positive control, so check the individual outcomes.  A
skipped branch provides no evidence of coverage.  ``cases`` exercises
all three report types and ``inject 10`` repeats the tests.  Compare the
initial and final counters.  ``sampled_out`` counts sampling exclusions
and ``dropped`` counts missed registrations when the table is full.
For a write after free, the counter may change only on a later eviction.

``evict`` first checks that ordinary evictions raise no reports.  The
positive control changes only the canary of a quarantined 32-byte
object.  Expect one overflow at offset 32 when the object leaves the
queue, with no additional write-after-free or double-free reports.

The second statistics line shows the fingerprint pool capacity and
occupancy.  ``fallback`` counts admissions without a fingerprint,
``checked`` counts fingerprint comparisons and ``canary_only`` counts
evictions checked by canary alone.  ``repairs`` counts corrections
to the ownership links.

Quarantine limits and allocation retries
-----------------------------------------

The FIFO has a count limit of 32 and a requested-byte budget of
512 KiB.  The default budget equals 32 times the largest eligible
request (16 KiB).  It excludes allocator headers, padding, canaries
and the separate fingerprint pool.  Lowering the internal
``MM_KFENCE_QUARANTINE_BUDGET_BYTES`` value trades retention time for
heap space.  Old entries leave first.  A block larger than the budget
bypasses the FIFO.

If no chunk fits after processing delayed frees, an allocation can
reclaim quarantined blocks from the **same heap** and retry.  Each
batch processes at most eight entries in FIFO order.  There are at
most eight retries.  Each eviction applies the normal canary and
available fingerprint checks before returning memory to the heap.
The original request size and sampling decision survive the retries.
Recovery depends on the size and placement of the available chunks.

A large request used only to probe available memory can empty the
eligible queue even if it ultimately fails.  A change already present
at eviction can still be reported.  After eviction, subsequent writes
to that block are outside the quarantine's observation window.
Repeated probes can shorten this window for unrelated objects in the
same heap and add verification, release and retry time.  Avoid using
such probes to estimate ordinary retention or allocation latency.

The ``KFENCE oom`` statistics report the current payload (``qbytes``),
the configured budget, cumulative blocks and requested bytes drained
on allocation failure (``oom_drained`` and ``oom_drained_bytes``), and
budget evictions (``budget_evicted``).  The drain count measures blocks
released, regardless of whether the retry succeeds.

Run ``kfence oom`` on an isolated test image with full tracking and
the default budget.  It retains 32 blocks of 16 KiB and needs at
least a 1 MiB free chunk afterwards.  The test reserves most of that
chunk and checks that the largest free chunk is smaller than 384 KiB.
A passing 384 KiB request requires a positive drain count, exactly
one report from the write-after-free control and no other reports.
An unsuitable heap layout or budget yields no coverage.  The large
resize probe in ``kfence legal`` also reports the queue's requested
bytes before and after the call.

Observing allocation growth
---------------------------

Start observation before the workload allocates its objects.  Supply a
PID after ``start`` to restrict the scan to one allocating task.  Run
the first scan to establish a baseline, let the workload continue,
then scan again.

.. code-block:: text

   nsh> kfence leak start
   nsh> kfence leak scan
   nsh> kfence leak scan
   nsh> kfence leak stop

The controller operations share a mutex and require task context.
A new start resets the baseline.  Scans run on demand and copy
records in a critical section before processing
them.  They exclude pre-existing objects, objects being resized,
quarantined or freed objects, and requests above 16 KiB.  Stopping
observation leaves the application's allocations intact.

Each ``GROUP`` line describes live tracked objects grouped by allocating
PID and a hash of allocation stack frames.  The scan compares each
group with its previous scan and adds the following weights.

* **T (20)**. The oldest member is more than 2000 ms old.
* **N (30)**. The object count increased.
* **B (20)**. Total requested bytes increased and either the mean
  size increased or the total exceeded the previous total plus the
  number of additional objects times the previous mean.  The means
  use integer division.
* **E (30)**. The allocating PID was valid and the scheduler can no
  longer find it.  Objects may still belong to another task.
* **S (20)**. The live count increased in at least two consecutive
  scan intervals.  A flat or falling count resets the streak.  A group
  absent from the previous scan needs a new baseline.

The maximum score is 120.  Only scores strictly above 60 qualify for
a warning.  The first scan has no growth comparison.  A growing cache
can score 70 from T, N and B in one interval even if it subsequently
stabilizes.  Repeated growth can also be intentional.  The score helps
prioritize investigation.  Check ownership and expected lifetime
before concluding that a group leaks.

Both ``GROUP`` and ``WARN`` show the oldest member's address and request
size in ``rep_addr`` and ``rep_size``.  The tracking sequence breaks
ties within a millisecond.  Before printing ``rep_alloc_bt`` on a
warning, KFENCE checks the live entry at that address against its PID,
size, observation epoch, tracking sequence and allocation site.  A
failed check or an unavailable trace yields ``-``.  The representative
describes the current snapshot even for a deferred warning.

The scan keeps up to 128 groups.  It admits groups still present
from the previous scan before filling free slots with new groups.
This preserves their growth baselines even if the order of objects
changes.  The summary counts all eligible objects in ``scored_objects``,
including those omitted from scoring.  ``groups_overflow`` counts
distinct omitted keys and ``overflow_objects`` counts their objects.
Counting distinct keys can take quadratic time in the snapshot size
and runs outside the critical section.

Each scan prints at most five ``WARN`` lines, highest score first.
The ``warnings`` count is the sum of three counts.

* ``shown`` counts warnings printed by this scan.
* ``suppressed_repeat`` counts qualifying groups already shown.
* ``deferred`` counts warnings waiting for a later scan.  While a group
  stays present, it retains its highest pending score and the features
  that earned it.  Its ``GROUP`` line always shows the current score.
  A delayed ``WARN`` can show an earlier score alongside the current
  object count and byte total.

Leaving the group table or ending observation clears a group's history.
An omitted group needs a free slot to establish a new baseline.

Checking the allocation site
----------------------------

Run ``kfence leak-demo`` separately from manual observation.  It starts
its own session and takes two scans about 2.2 seconds apart.  With
full tracking and distinct call sites, expect these second-scan results.

======================  =======  =====  =====  =======
Group                   Objects  Bytes  Score  Warning
======================  =======  =====  =====  =======
Stable cache                  8    512     20  No
Growing allocation set       20   7360     70  Yes
======================  =======  =====  =====  =======

The ``site`` field is a return address in the allocation stack.  When
registering an object, the detector looks for the return PC captured
at the heap API boundary.  For a call through ``malloc``, the next
outer frame normally identifies the application caller.  The group
key uses this pair of frames.  The display prefers the outer frame
and falls back to the inner one if the trace ends there.

If the return PC is unavailable or absent from the trace, the
detector uses slots 2 and 3 (numbered from zero) as a best effort
for SIM debug builds.  An empty pair produces a null address.
Direct heap calls and other wrappers may have a different layout.

On x86-64 with 64-bit pointers, allocation tracking walks the saved
RBP chain inside the current task's stack.  Each frame must be aligned
and contain both the previous RBP and the return PC.  The next frame
must advance by at most 64 KiB.  Missing stack bounds or interrupt
context prevent the walk.  Other targets use ``sched_backtrace()``
when configured.

Both ``mm_kfence_capture_bt()`` and ``mm_kfence_track()`` are marked
``noinline``.  The walk skips exactly the return into the tracker and
keeps at most eight PCs.  Without this pairing an optimized build
can inline the capture helper while a debug build keeps an additional
frame.  Fixed indices can then select two common wrappers and merge
distinct allocation sites.  Keeping these two frames stable does not
freeze every caller's layout.  Check the demo addresses and group
counts in both optimized and unoptimized builds after changing the walk.

Check that the two demo ``GROUP`` addresses differ and that the ``WARN``
address matches the growing group.  On the simulator host, set
``cache_pc`` and ``growth_pc`` to the corresponding hexadecimal addresses
and run the following command against the exact executable used for
the test.

.. code-block:: console

   $ addr2line -f -e ./nuttx "$cache_pc" "$growth_pc"

Look for ``leak_demo_cache_alloc`` and ``leak_demo_leak_alloc``,
respectively.  Stack layout depends on the architecture and compiler.
Inlining, missing frames or a hash collision may merge unrelated sites.
Verify the addresses again after changing build options.

Checking task exit
------------------

With pthreads enabled, run ``kfence leak-edemo`` to exercise the E
feature.  A worker allocates ten objects, takes a baseline, allocates
ten more and exits.  The caller joins the worker and waits for the
age threshold before scanning again.  The first scan should show
no warnings.  The second should show one warning for the worker's
20 objects (7360 bytes), with ``score=100`` and ``task_exited=1``.
The caller's stable cache should score 20 without a warning.
The caller releases both groups after stopping observation.

Checking sustained growth
-------------------------

Run ``kfence leak-sdemo`` with full tracking and distinct allocation
sites.  All objects are 64 bytes, so the byte growth feature stays
clear.  Compare the live counts across three scans.

* The stable cache keeps eight objects throughout.
* The warm-up group grows from 4 to 16 objects and falls back to 8.
  Its streak resets and its final score is 20.
* The backlog grows from 10 to 20 to 30 objects.  The second scan
  scores 50 from T and N.  The third adds S, giving 70 and the only
  warning.  Look for ``S=1`` in ``GROUP`` and ``sustained=1`` in ``WARN``.

Checking group and display limits
---------------------------------

Run ``kfence leak-gdemo`` with full tracking on an isolated test image.
The test needs 129 distinguishable call sites, room for 387 tracked
objects and 132096 bytes of payload plus bookkeeping and heap overhead.
Compare the six ``KFENCE LEAK scan`` summaries with the expected counts
below.  The last three columns show ``suppressed_repeat``,
``groups_overflow`` and ``overflow_objects``, respectively.

====  ======  ========  =====  ========  =======  ========  =======
Scan  Groups  Warnings  Shown  Deferred  Repeats  Overflow  Objects
====  ======  ========  =====  ========  =======  ========  =======
1     127     0         0      0         0        0         0
2     128     0         0      0         0        0         0
3     128     0         0      0         0        1         1
4     128     128       5      123       0        1         2
5     128     123       5      118       0        1         2
6     128     128       5      113       10       1         3
====  ======  ========  =====  ========  =======  ========  =======

The fifth scan follows no new allocations.  Its five warnings come
from the fourth scan's backlog.  After further growth the sixth scan
suppresses the ten groups already shown.

Checking concurrent allocations
-------------------------------

With pthreads and full tracking enabled, run ``kfence conc`` on an
isolated test image.  Six workers start together and each performs
3000 iterations.  They check data patterns, resize prefixes and
alignment.  Shared slots allow one worker to release a block allocated
by another.  ``handoffs`` counts these transfers.  The number of
operations can vary with scheduling.

At the midpoint, three workers each run one positive control.  Each
control temporarily excludes competing heap activity from the other
workers.  Expect a nonzero handoff count, no pattern or allocation
failures, and one additional report of each type.  Compare ``dropped``
and ``rebuilt`` before and after the test.  A passing run exercises
task interleaving on one CPU.  It does not test SMP.

Measuring scan time
-------------------

With growth scans and full tracking enabled, run ``kfence leak-bench``.
Use a quiet console and an image with enough free heap for 768 live
blocks (128640 bytes of payload), their pointers and heap overhead.

* Check five empty scans for zero groups and zero scored objects.
  Each scan still visits all 1024 tracking entries.
* Check five populated scans for 128 groups and 768 scored objects.
  Each of the 128 distinct allocation sites contributes six blocks.
  Reject the measurement if the observed counts differ from the labels.
* The last measurement covers 20 consecutive start and stop pairs.

The command reports minimum, median and maximum scan times and the
mean time per pair, in microseconds.  Elapsed time includes logging
inside the calls.  With synchronous console output, an empty scan
prints one summary, a populated scan prints 128 group lines and a
summary, and each start and stop pair prints two lines.  Allocation,
cleanup and the benchmark's own summaries are outside the timers.
Console speed and simulator host load can dominate these times.
They do not measure CPU time or time spent in the critical section.
