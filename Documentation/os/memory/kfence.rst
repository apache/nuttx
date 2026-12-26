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

``CONFIG_MM_KFENCE_LEAK`` enables allocation growth scans and requires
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

The tracking table defaults to 1024 slots.  A separate pool holds fingerprints
for up to 32 quarantined objects.  A full FIFO returns the oldest
object's slot before taking the new snapshot.  If no slot is available,
the object stays in the FIFO with only its canary checked at eviction.
Changes confined to that object's payload then go undetected.

The detector also keeps a circular history of 512 reports.  Each slot
uses one address and one byte for the report class.  Increasing N
reduces tracking frequency but leaves the static tables in place.
Check the link map and available heap before enabling KFENCE on a
memory-constrained board.

Sizing the tables
-----------------

Use the generated ``.config`` to verify the effective settings.  The
following names omit the common ``CONFIG_MM_KFENCE_`` prefix.

========================  ======  ========  =======
Setting                     Lite  Standard     Full
========================  ======  ========  =======
MAX_TRACK                    256      1024     2048
HASH_BUCKETS                 512      2048     4096
BT_DEPTH                       4         8        8
QUARANTINE_MAX                16        32       64
FP_SLOTS                      16        32       32
QUARANTINE_BUDGET_BYTES   131072    524288  1048576
LEAK_SNAP_MAX                128      1024     2048
LEAK_GROUPS_MAX               32       128      256
========================  ======  ========  =======

Select Lite, Standard (default) or Full when configuring a new build.
Explicit values in an existing configuration can override the new
defaults. Kconfig derives at least two hash buckets per record. The
32-bit ownership mask limits fingerprints to 32. A longer FIFO can
therefore hold entries protected only by the tail canary. Check
``dropped`` and ``fallback`` under a representative workload.

Measure profiles with growth tracking on and off. Keep the same
toolchain, optimization, frame pointers and test command.  Compare
``size nuttx`` and ``nm -S --size-sort nuttx`` for each build.  Static
tables are part of BSS.  Delayed reuse and benchmark buffers consume
heap space separately. The Lite profile caps payload at 128 KiB and
reduces both the number of objects scanned and the backtrace depth.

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

The ``KFENCE fp`` line shows the fingerprint pool capacity and
occupancy.  ``fallback`` counts admissions without a fingerprint,
``checked`` counts fingerprint comparisons and ``canary_only`` counts
evictions checked by canary alone.  ``repairs`` counts corrections
to the ownership links.

Running the test suite
----------------------

Use the default capacities, budget, score settings and full sampling.
Enable growth scans and pthreads.  Start with no active scan session.
On a fresh simulator run the following commands.

.. code-block:: text

   nsh> kfence version
   nsh> kfence help
   nsh> kfence all json
   nsh> echo $?
   nsh> kfence all quick repeat json
   nsh> echo $?
   nsh> ostest
   nsh> echo $?

Use the version and help commands to check the build. The Standard
configuration with scans and pthreads lists 55 commands. Expect
``mode=full round=1/1 pass=36/36 verdict=PASS``.  Inspect the separate
``leak-bench`` INFO line and its return code.  It contributes no point
to that total.  Check the OS test independently.  The suite restores
the scan log setting but changes counters and heap history.  Restart
before measuring latency.  For a shorter run use ``kfence all quick``
on a fresh image.  Its six checks cover legal operations, injection,
the growth demo, calibration, allocation retry and report offsets.

``repeat`` defaults to three rounds in the same boot.  Check each
``KFENCE ALL JSON`` line for the correct mode, count, item return
codes and verdict.  For the quick run expect six successes per
round and ``pass_rounds=3/3``.  On failure, follow the ``RERUN`` hints
and keep the original log.  A passing rerun can hide an ordering
dependency.  ``fields`` checks the reported object, size, task and
stack, including cases where detection follows the write.

``leak-holdout`` illustrates limits outside the calibration set.
The capped cache and ownership transfer can both trigger warnings.
A single retained object without growth can go unreported.  The
test passes when it reproduces these two false alarms and one miss.
``leak-trend`` exports scores for inspection.  Objects over the size
limit remain excluded even if ``leak-big`` reports a hint.

``diag`` combines detector counters with a heap summary from
``mallinfo()``.  ``bench`` times two throughput workloads.  Run
``perf median`` on separate, otherwise matched builds for the off,
full and sampled tiers.  Keep the test command enabled in the off
tier.  Check for drops before comparing the three-round medians.
``leak-scanbench`` compares summary and verbose output including
console costs.  These timings depend on the simulator host.
Paired measurements and growth evaluation
-----------------------------------------

Run these commands on an isolated Standard test image outside the
36 counted scenarios, with no active scan or concurrent test command.

.. code-block:: text

   nsh> kfence perf paired
   nsh> kfence perf breakdown
   nsh> kfence leak-eval

The paired test alternates the order of bypass and one-in-1000
sampling across ten pairs, warming each block separately. Bypass
still executes hooks, including stale address cleanup. Its throughput
is not a compile-time disabled baseline. The median uses ten paired
losses. The drift diagnostic compares medians of five bypass blocks
per half. The breakdown probes include call overhead. Timings are
observations and never determine the verdict.

The evaluation exercises five legal and six growing groups, then
removes one feature weight at a time. Use ``leak-eval baseline`` for
the first run alone. The test verifies weight restoration. Report
the independent holdout results alongside the eleven groups. At the
default settings the combined counts are six true positives, two
false positives, one false negative and five true negatives. These
small constructed sets do not estimate rates for a deployed workload.

The test command enables global sampling and weight overrides in the
test image only. Let each experiment finish. Reboot after interrupting
an experiment before drawing conclusions from subsequent results.


Checking pressure and sampling
------------------------------

With full tracking, run ``kfence pressure`` on a dedicated test image.
The test holds 1400 allocations across 1024 slots by default.  Expect
missed registrations, intact data and no unexpected reports.  A second
phase checks 20000 allocation and release pairs for address reuse.
Check the change in ``dropped`` within this test.

For a separate stress build, set ``CONFIG_MM_KFENCE_FP_SLOTS=2`` and
``CONFIG_MM_KFENCE_QUARANTINE_BUDGET_BYTES=65536``.  The defaults are
32 and 524288 respectively.  Watch ``fallback`` and ``canary_only``
as the pool fills.  A payload write that leaves the canary intact
can escape detection when a block has no fingerprint.  The reduced
budget can also prevent the allocation retry test from recovering
enough space.  Restore both defaults for ordinary tests.

``kfence phase`` and ``kfence phase 100`` compare sampling periods of
10 and 100 with a fixed choice at the end of each period.  The test
calls ``mm_kfence_sample_offset()`` for successive blocks and counts
selections at every position.  A fixed phase misses all other
positions.  Rotation preserves one selection per block.  Use the
injection test to check actual heap reports.

``kfence phase [n] [blocks]`` accepts periods from 2 to 1000 and
100 to 1000000 blocks.  The defaults are 10 and 10000.  Some positions
can remain unselected in a short run.

Reading a report
----------------

Run ``kfence report`` with the default pool.  The two payload writes
are at offsets 10 and 300 in separate 512-byte blocks.  A byte
comparison gives ``first_bad_offset=10 offset_kind=exact``.  A hash
mismatch beyond the first 128 bytes gives ``offset_kind=region`` and
``offset_region=128..512``.  Here 128 is the first byte of the region
and 512 is its exclusive end.  A canary mismatch takes precedence
and identifies a byte.

The allocation, first release and detection contexts each have a PID
and task name.  For a live block with no release, ``free_pid=-1``.
An eviction can run in a different task.  ``bt_frames`` gives the
number of captured allocation frames.  Zero means unavailable.
``bt_truncated=1`` means the trace reached the eight-frame limit and
may be a prefix.  The same convention applies to ``rep_bt_frames``
and ``rep_bt_truncated`` in a growth warning.

Check ``KFENCE realloc`` in the statistics and the deltas from
``kfence legal``.  In-place changes, moves, failures and untracked
paths have separate counters.  A null input and early returns that
bypass the resize hooks do not contribute.  Heap layout affects
which paths the allocator takes.

Interpreting injection counts
-----------------------------

``kfence inject [count]`` accepts 1 to 1000 candidates per class and
defaults to 100.  For sparse sampling use a fresh boot for each run
so that reports pending from earlier tests do not affect the counters.
The command holds up to 16 candidates at a time at distinct addresses.
Only tracked candidates receive positive controls.

The command records ``mm_kfence_report_seq()`` before each batch of
controls.  If reports are still pending, ordinary allocation and free
pairs advance the FIFO, up to 200000 pairs per batch.  The command then
checks each tracked address and class with ``mm_kfence_report_match()``.
This function counts matching reports since the snapshot and returns
``-EOVERFLOW`` if more than 512 reports have arrived.  A match identifies
an address within this test window.  Address reuse outside the batch
can make that address ambiguous.

* ``n`` counts candidates and ``tracked`` counts registered test objects.
  Neither includes allocations made to advance the FIFO.
* ``hits_immediate`` is the cumulative count for the class before the
  last batch's flush.  It includes reports from earlier batch flushes.
* ``hits`` is the final class count relative to the start of the class.
  ``rate`` reports ``hits / n`` as a percentage.  ``flush`` counts the
  extra pairs, which also advance the sampling sequence.
* ``attributed`` counts targets with exactly one matching report.
  ``unmatched`` counts the remaining tracked targets.

For each class, require a nonzero ``tracked``, equal ``hits``,
``attributed`` and ``tracked``, and no reports of another class.
Check the command status as well as the summary.

Quarantine limits and allocation retries
----------------------------------------

The FIFO has a default count limit of 32 and a default byte budget of
512 KiB.  The default budget equals 32 times the largest eligible
request (16 KiB).  It excludes allocator headers, padding, canaries
and the separate fingerprint pool.  Lowering
``CONFIG_MM_KFENCE_QUARANTINE_BUDGET_BYTES`` trades retention time for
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

The ``KFENCE quarantine`` line classifies each eviction once.
``count_evicted`` counts space reclaimed at the block limit, even
if the byte limit also applies.  ``bytes_evicted`` counts evictions
due only to the byte limit and matches ``budget_evicted``.
``oom_drained`` counts evictions on allocation failure.  Blocks that
never enter the FIFO are counted separately when their size exceeds
16 KiB (``bypass_large``) or the FIFO cannot admit them within the
budget (``bypass_budget``).

Run ``kfence oom`` on an isolated test image with full tracking and
the default limits.  It retains 32 blocks of 16 KiB and needs at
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
A new start resets the baseline.  Scans copy records in a critical
section before processing them.  They exclude pre-existing objects,
objects being resized, quarantined or freed objects, and requests
above 16 KiB.  Stopping observation leaves the application's
allocations intact.

Use ``kfence leak-auto [count] [interval_ms] [pid]`` to run a bounded
series in the foreground.  The command starts observation, scans
immediately, waits between scans and stops observation on completion.
It defaults to three scans, a 500 ms interval and all tasks.  The
count range is 1 to 100 and the interval range is 0 to 60000 ms.
For example, ``kfence leak-auto 4 1000 9`` requests four scans for PID 9.
Start the target workload after observation begins.  Avoid running
other controller commands during the series.

Applications can use ``mm_kfence_leak_start()`` to replace a baseline.
The automatic command uses ``mm_kfence_leak_try_start()`` instead,
which atomically refuses an active session with ``-EBUSY``.
``mm_kfence_leak_is_active()`` queries the current state.
``mm_kfence_leak_scan()`` returns the number of qualifying groups,
including deferred and repeat warnings, or a negative error such
as ``-ENOENT`` when no session is active.  End the session with
``mm_kfence_leak_stop()``.  Start and stop return zero on success.

Logging and coverage
--------------------

The default ``summary`` level shows warnings and a scan summary.
Use ``kfence leak verbose`` to add a ``GROUP`` line for each group.
``kfence leak summary`` restores the shorter output.  Switching levels
preserves growth baselines, pending warnings and repeat suppression.
The corresponding ``mm_kfence_leak_set_verbose()`` call returns the
previous setting on success (0 for summary, 1 for verbose).

The summary includes ``log`` and ``coverage``.  Coverage is partial
when N exceeds one, the detector skipped or dropped allocations
in this session, or the current scan overflowed the group table.
An extra line gives the sampling interval, session-wide exclusions
and drops, overflow groups, eligible and scored objects.  Counts
and bytes describe the observed subset without extrapolation.
``coverage=full`` still respects the normal scan exclusions and PID
filter.  A scan without warnings cannot rule out a leak.

Scoring allocation growth
-------------------------

The group key includes the allocating PID, the allocation site and a
task token derived from the PID, task control block address and entry
point.  An unknown token falls back to a PID check.  Reuse of all three
values or a hash collision can still hide a task change.  This token
cannot uniquely identify a task generation.

The scan compares each group with its previous scan and adds the
following weights by default.

* **T (20)**. The oldest member is more than 2000 ms old.
* **N (30)**. The object count increased.
* **B (20)**. Both total requested bytes and mean object size grew.
  A 64-bit cross product comparison preserves fractional means.
* **E (30)**. The allocating task has disappeared or its known token
  no longer matches.  Objects may still belong to another task.
* **S (20)**. The live count increased in at least two consecutive
  scan intervals.  A flat or falling count resets the streak.  A group
  absent from the previous scan needs a new baseline.

Age uses unsigned millisecond differences.  Ordering the oldest
allocation across a 32-bit wrap uses a signed difference.  Keep
timestamps being compared less than 2^31 ms apart (about 24.9 days).

Set the five weights in ``make menuconfig`` and rebuild.  The options
share the prefix ``CONFIG_MM_KFENCE_LEAK_W_`` and use the suffixes
``AGE``, ``COUNT``, ``BYTES``, ``EXITED`` and ``STREAK``, respectively.
Each weight ranges from 0 to 100.  Zero removes its contribution.
``CONFIG_MM_KFENCE_LEAK_AGE_MS`` sets the age limit in milliseconds.
``CONFIG_MM_KFENCE_LEAK_THRESHOLD`` sets the warning threshold from
0 to 500.  Only scores strictly above the threshold qualify.
``kfence stats`` prints the active settings on the ``KFENCE leak`` line.

With the defaults, the maximum score is 120 and the threshold is 60.
The first scan has no growth comparison.  A growing cache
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

``CONFIG_MM_KFENCE_LEAK_GROUPS_MAX`` selects the group capacity
from 8 to 256 (default 128).  The scan admits groups still present
from the previous scan before filling free slots with new groups.
This preserves their growth baselines even if the order of objects
changes.  ``eligible_objects`` counts live records in the observation
epoch and ``scored_objects`` counts only those aggregated into groups.
Their difference is the sum of ``big``, ``other_pid``,
``overflow_objects`` and ``snap_overflow``. Snapshot capacity ranges
from 8 to the tracking table size. The scan takes records in table
order. When a snapshot fills, excess records count toward eligibility
and the scan reports partial coverage. Scores are not extrapolated.
``groups_overflow`` counts distinct omitted keys and
``overflow_objects`` counts their objects.
Counting distinct keys can take quadratic time in the snapshot size
and runs outside the critical section.

Each scan prints at most five ``WARN`` lines.  Previously deferred
groups go first, oldest deferral first, with score breaking ties.
New warnings compete by score for any remaining slots.
The ``warnings`` count is the sum of three counts.

* ``shown`` counts warnings printed by this scan.
* ``suppressed_repeat`` counts qualifying groups already shown.
* ``deferred`` counts warnings waiting for a later scan.  While a group
  stays present, it retains its highest pending score and the features
  that earned it.  Its ``GROUP`` line always shows the current score.
  A delayed ``WARN`` can show an earlier score alongside the current
  object count and byte total.

Within an epoch, subtract ``first_over_scan`` from ``shown_scan`` to
find how many scans elapsed between the first threshold crossing
and display.  A retained score does not move the first crossing.
Leaving the group table or ending observation clears a group's history.
An omitted group needs a free slot to establish a new baseline.

A diagnostic consumer can call ``mm_kfence_leak_observe_group()`` to copy
one latest-scan group under the scan mutex.  Its current score and feature
bits describe this scan; retained score and feature bits describe the
warning evidence and may be older.  For example, a deferred warning
may keep a score of 70 from an earlier scan even when its current score
is 20.  The existing ``mm_kfence_leak_last_group()`` retains its original
retained-score semantics.  The new observation also supplies the epoch,
scan sequence, object count, bytes and first crossing.  Separate calls
are not a whole-table snapshot; check the epoch and scan sequence when
comparing them.  Query before stopping the epoch.  Neither view proves
that an object is unreachable.

The ``kfence leak-fdemo`` test verifies the current/retained distinction,
first crossings and legacy query consistency in the deferred-warning
scenario, without changing the warning limit or selection policy.

Checking the allocation site
----------------------------

The examples below assume full tracking, the default score settings
and no other controller activity.  Use ``kfence leak verbose`` before
a demo to inspect the individual groups.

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

For a warning, also resolve each nonzero PC in ``rep_alloc_bt`` with
the same unstripped ELF.  Keep its digest with the log.  For example,
set ``site`` and ``frame`` from one warning and run:

.. code-block:: console

   $ sha256sum ./nuttx
   $ addr2line -f -e ./nuttx "$site" "$frame"

Check both the function and the source line.  A representative object
gives one example from the group.  Changing optimization or linking
another image can move every address.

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

Checking filtering and score boundaries
---------------------------------------

* With pthreads, ``kfence leak-pdemo`` observes a worker and a stable
  cache in two sessions.  The worker filter excludes eight cache
  objects on both scans and reports one growing group at 70.  The
  caller filter excludes 10 and then 20 worker objects.  The cache
  scores 20 without a warning.  Check ``other_pid`` in each summary.
* ``kfence leak-cdemo`` grows two groups of 64-byte allocations from
  10 to 20 objects each.  Both score 50.  One group then releases
  15 objects and scores 20.  The other grows to 30 and scores 70
  with sustained growth.
* With pthreads, ``kfence leak-bdemo`` compares two groups that start
  at two objects totalling 129 bytes.  Four objects totalling 258
  bytes retain the 64.5-byte mean and score 50.  Four totalling 259
  bytes earn B and score 70.  A separate session checks that N and E
  alone give exactly 60 and no warning.  The age feature becomes
  active only after the configured interval.
* ``kfence leak-rdemo`` resizes an initial ten objects totalling 640
  bytes, checks rollback on a failed resize and frees one object.
  Nine objects totalling 2080 bytes score 40 from T and B.  Further
  allocations at the same site bring the total to 20 objects and
  4896 bytes, scoring 70.  This demo enables verbose logging and
  restores summary mode on completion.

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
suppresses the ten groups already shown.  The six ``warnings`` counts
sum to 379, including repeated and deferred groups.  The third through
sixth scans should show partial coverage.

Run ``kfence leak-fdemo`` with the defaults.  Scan two shows five of
twelve warnings.  Five new sites qualify in scan three, but all five
display slots go to the backlog.  Check ``shown_pending=5`` and
``shown_new=0`` in scan three, then watch the backlog drain.  The
sum of 33 warning counts includes groups waiting across scans.

Checking the default threshold
------------------------------

With pthreads enabled, run ``kfence leak-calib``.  Five controlled
workloads share an observation epoch.  The test reads back scores
from ``mm_kfence_leak_last_group()`` using distinct object counts
and byte totals.  Expect the following scores at default settings.

==========================  ======  ======  ======
Workload                    Scan 1  Scan 2  Scan 3
==========================  ======  ======  ======
Stable cache                     0      20      20
Warm-up and release              0      50      20
Same-size backlog                0      50      70
Variable-size backlog            0      70      20
Exited task                      0     100      50
==========================  ======  ======  ======

Compare the peak score of each workload.  The two controls peak at
20 and 50.  Each of the other three crosses 60 once and reaches at
least 70.  This is a regression check for these five workloads.
Other applications may need different weights and thresholds.

Additional checks on an isolated image
--------------------------------------

The following tests are separate from the 36-item suite. Enable the
Standard configuration, full sampling, growth scans and pthreads.
Use default weights and a foreground NSH terminal. Run one command
at a time with an idle scanner. The examples change global counters.
Use a dedicated test image.

.. code-block:: text

   nsh> kfence branch-matrix
   nsh> kfence legal-fail
   nsh> kfence legal-matrix
   nsh> kfence soak-long 2 2
   nsh> kfence leak-attr
   nsh> kfence leak-blind
   nsh> kfence scope
   nsh> kfence leak-follow

* Check all 43 branch assertions, including separate positive
  controls. The resize test checks ownership on success and failure.
  The legal workload matrix runs five scans of twelve patterns.
* The soak arguments are rounds and seconds per round. Each round
  needs worker progress, monotonic counters, no new reports and
  quarantine usage within the configured budget.
* The attribution test starts with two groups of equal size and
  count. Match the representative object and site within the scan.
  The copied addresses are identifiers. Never dereference them.
* The labeled examples print both missed and unexpected warnings.
  A passing accounting check only means the outcomes were recorded.
* Scope tracks allocations made via the test wrappers. It separates
  leftovers, handoffs and incomplete coverage. The follow-up test
  includes a disappearing group. Absence alone cannot prove release.

Reviewing a growth warning
--------------------------

Use short lines to stage one or more allocation patterns in memory.
Each pattern has a distinct name, a size and a list of live counts.
Use the same number of scans for each pattern. The review command
accepts five or six scans. Staged groups do not survive a reboot.

.. code-block:: text

   nsh> kfence blind2 clear
   nsh> kfence blind2 add stable:96:8,8,8,8,8
   nsh> kfence blind2 add grow:96:6,12,18,24,30
   nsh> kfence review run
   nsh> kfence review long
   nsh> kfence review life

Use ``kfence blind2 run`` in place of ``review run`` to collect the
original group results. Stage the inputs again for a second run.
``kfence blind2`` by itself uses a fixed example. Keep external
labels separate when measuring precision and recall.

The reviewer preserves the first warning. It reports the current
score separately from retained evidence for a delayed warning.
Use ``high``, ``pending`` and ``low`` to prioritize follow-up work.
These labels do not change the kernel warning threshold. The long
example follows six groups over twenty scans. The life example uses
nine simulated ownership histories with the same observed counts.

.. code-block:: text

   nsh> kfence enhanced
   nsh> kfence enhanced 4 1,2,5,6
   nsh> kfence enhanced-demo

Without a capacity declaration the command runs the ordinary growth
demo. For a declared capacity of 4, 8 or 12, supply up to seven live
counts in the range 1 through 31. The demo simulates a handoff and a
delayed receipt. The test supplies the application information. A heap
scan alone cannot infer an ownership contract. Check coverage and
cleanup before interpreting any priority or receipt.

Checking concurrent allocations
-------------------------------

With pthreads and full tracking enabled, run ``kfence conc`` on an
isolated test image.  Choose 3 to 16 workers, for example with
``kfence conc 12``.  Six workers start by default and each performs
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

Measuring allocation latency
----------------------------

Run ``kfence latency`` separately on an idle simulator.  After 2000
warmup iterations the command measures 10000 clock pairs, 10000
allocations of 64 bytes and their frees.  It reports the integer mean,
p50, p99 and maximum in nanoseconds.  The percentiles use zero-based
indices 5000 and 9900 in each sorted set.  Clock readings are included
in the timings.  The clock pair is a reference and is never subtracted.

The workload holds all blocks before freeing any.  It can exhaust the
record table even at N equal to one.  Quote ``tracked_delta``,
``dropped_delta`` and ``alloc_fails`` with the timing results.  A
successful allocation can lack a record.  The distribution mixes these
paths and includes host scheduling delays.  A pass checks completion
and allocation success, without a latency limit.

Measuring scan time
-------------------

With growth scans and full tracking enabled, run ``kfence leak-bench``.
Use a quiet console and an image with enough free heap for 768 live
blocks (128640 bytes of payload), their pointers and heap overhead.
This command enables verbose output and restores summary mode when done.

* Check five empty scans for zero groups and zero scored objects.
  Each scan still visits the entire table (1024 entries by default).
* Check five populated scans for 128 groups and 768 scored objects.
  Each of the 128 distinct allocation sites contributes six blocks.
  Reject the measurement if the observed counts differ from the labels.
* The last measurement covers 20 consecutive start and stop pairs.

The command reports minimum, median and maximum scan times and the
mean time per pair, in microseconds.  Elapsed time includes logging
inside the calls.  A full verbose scan prints 128 group lines, a
summary and timing information.  Allocation,
cleanup and the benchmark's own summaries are outside the timers.
Console speed and simulator host load can dominate these times.
The ``timing`` line separates time inside the snapshot critical
section (``snapshot_us``), aggregation and scoring after that
section (``aggregate_us``), and selection and output (``print_us``).
Task lookup and representative stack checks each use a separate
short critical section.
The calculation excludes printing the timing line itself and saving
the next baseline.  Tick resolution can mask short intervals.

``kfence leak-offbench`` alternates three pairs of 100000 allocation
and release loops with 64-byte requests.  Full tracking stays active.
Only observation changes.  Compare median nanoseconds per operation
to estimate the cost of recording allocation time and task identity.
The loop performs no growth scans.  Scheduling noise can dominate
small differences.

Command exit status
-------------------

Use ``echo $?`` in NSH immediately after the command.  A successful
scan can report warnings.  The command status is separate from the
warning count and the exit status of the simulator.

.. list-table::
   :header-rows: 1

   * - Command
     - Status 0
     - Status 1
   * - ``stats``, ``leak start``, ``leak stop``, log level selection
     - Operation completed
     - Invalid arguments or controller error
   * - ``leak scan``
     - Scan completed with any warning count
     - No active session or scan error
   * - ``leak-auto``
     - Requested scans completed
     - Invalid arguments, active session or execution failure
   * - ``inject``
     - All classes pass the attribution checks
     - No tracked target in a class, unmatched reports or test failure
   * - Growth demos and ``leak-calib``
     - Expected warning totals and test conditions met
     - Unexpected result or incomplete run
   * - ``all`` and ``all quick``
     - Counted checks passed and logging restored
     - Unsupported setup, active session or failed check
   * - ``latency``
     - Timings collected and allocations succeeded
     - Invalid clock interval or allocation failure
   * - Other tests, ``leak-bench`` and ``leak-offbench``
     - Test passed or benchmark completed
     - Failure or required coverage unavailable

An unknown subcommand also returns 1.
