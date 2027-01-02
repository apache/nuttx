===============================
HeapGuard Heap Anomaly Detector
===============================

HeapGuard is a low-overhead, always-on heap anomaly detector for the NuttX
kernel heap.  It intercepts ``malloc``/``free``/``realloc`` transparently, so
unmodified applications are monitored without recompilation.  It detects
Use-After-Free, Heap-Buffer-Overflow, Double-Free and Invalid-Free, and emits
weighted, threshold-triggered warnings for probable heap buffer leaks.

Every anomaly report contains the error class, memory address, allocation
size, call stack and the current task/process name.

Two Detection Paths
===================

HeapGuard selects a path according to the target's MMU support:

* **MMU path (guard pages)**: sampled allocations are placed next to a
  ``PROT_NONE`` guard page, following the Linux KFENCE design.  Out-of-bounds
  writes and use-after-free accesses fault at the exact instruction that
  touches the bad address; the fault handler classifies the access and
  resumes execution after reporting.
* **MMU-less path (software)**: a tail canary catches overflows on ``free``,
  freed user bytes are poisoned with ``0xdd``, and a bounded quarantine ring
  delays reuse so stale pointers can be detected.  On MMU-less targets a
  caller may invoke ``hg_uaf_check()`` after observing a stale access to
  emit an independent Use-After-Free report.

Both paths share a side-table metadata store (O(1) live list and hash table)
and a bounded quarantine whose retained byte count is exposed via
``hg_get_stats().quarantine_bytes``.  Quarantine eviction releases the raw
block or unmaps the guard region, keeping memory overhead bounded.

Configuration
=============

Enable ``CONFIG_HEAPGUARD`` in ``mm/heapguard/Kconfig``.  The following
options are available:

.. list-table::
   :header-rows: 1
   :widths: 40 12 48

   * - Option
     - Default
     - Purpose
   * - ``CONFIG_HEAPGUARD_MM_TRANSPARENT``
     - ``y``
     - Intercept ``mm_malloc``/``mm_free`` in the ``mm_heap`` core via a
       side table; preserves the existing allocation layout.
   * - ``CONFIG_HEAPGUARD_MM_SLOTS``
     - ``1024``
     - Side-table slot count (power of two).
   * - ``CONFIG_HEAPGUARD_CANARY_BYTES``
     - ``8``
     - Tail canary size for overflow detection.
   * - ``CONFIG_HEAPGUARD_QUARANTINE``
     - ``32``
     - Delayed-free slot count.  Larger values catch more use-after-free
       at the cost of retained RAM.
   * - ``CONFIG_HEAPGUARD_LEAK_SCAN``
     - ``y``
     - Enable weighted leak detection.
   * - ``CONFIG_HEAPGUARD_LEAK_THRESHOLD``
     - ``60``
     - Score threshold for ``HEAPGUARD LEAK WARNING``.
   * - ``CONFIG_HEAPGUARD_W_AGE``, ``W_DUP``, ``W_SIZE``, ``W_GROW``
     - ``2/3/1/2``
     - Feature weights for the leak score.
   * - ``CONFIG_HEAPGUARD_TOPN``
     - ``5``
     - Maximum suspect sites printed per scan.
   * - ``CONFIG_HEAPGUARD_NSH``
     - ``y``
     - Register the ``heap_test`` NSH command (requires ``CONFIG_NSH``).
   * - ``CONFIG_HEAPGUARD_AUTOSCAN``
     - ``n``
     - Periodic leak scan from the high-priority work queue (requires
       ``CONFIG_SCHED_WORKQUEUE``).
   * - ``CONFIG_HEAPGUARD_AUTOSCAN_PERIOD``
     - ``60``
     - Seconds between automatic leak scans.

Usage
=====

With ``CONFIG_HEAPGUARD_NSH=y``, run ``heap_test`` from the NSH shell to
execute the on-target double-free, overflow, use-after-free, clean-cycle and
leak scenarios.  ``heap_test leak`` runs only the leak scenario.

Applications may call the public API declared in ``<nuttx/heapguard.h>``:

* ``hg_init()`` / ``hg_configure()`` / ``hg_shutdown()`` -- lifecycle.
* ``hg_leak_scan(verbose)`` -- aggregate allocations by call site and warn
  on sites whose weighted score reaches the threshold.  Safe to call from
  an idle loop, a timer or a work queue.
* ``hg_autoscan_init()`` / ``hg_autoscan_stop()`` -- work-queue driven scan.
* ``hg_uaf_check(ptr)`` -- software use-after-free check for MMU-less targets.
* ``hg_get_stats()`` / ``hg_error_count()`` -- counters and bounded
  quarantine usage.

Output
======

Anomalies are printed as a ``HEAPGUARD ANOMALY`` block containing the error
type, object address, fault address, requested size, sequence number, task
ID and name, and separate allocation/free/fault call stacks.  Leak warnings
are printed as ``HEAPGUARD LEAK WARNING`` with the weighted score, threshold,
site address, live bytes, allocation/free counts and the four feature values
(``age``, ``dup``, ``size``, ``grow``).

Overhead and Limitations
========================

Guard pages are sampled (``guard_every`` in ``struct hg_config_s``) rather
than applied to every allocation, so the MMU path adds
only a small constant cost per allocation.  The metadata side table and
quarantine ring are fixed-size; once full, the oldest slot is evicted and
its memory released.  On MMU-less targets, overflows are detected when the
block is freed or reallocated, not at the store instruction, and stale
pointer dereferences require an explicit ``hg_uaf_check()`` call.

References
==========

* KFENCE design: https://docs.kernel.org/dev-tools/kfence.html
* NuttX documentation: https://nuttx.apache.org/docs/latest/
