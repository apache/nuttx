=========================
Perf Event Analysis
=========================

Overview
--------

NuttX provides a Linux-perf-like performance analysis framework.  It
consists of a kernel-side perf event core (``CONFIG_PERF_EVENTS``) and a
user-space ``perf`` command line tool (``CONFIG_PERF_TOOLS`` in the
apps repository).

The kernel exposes the perf event API to user applications through the
``perf_event_open()`` system call and the ``include/nuttx/perf.h``
header, mirroring the Linux ``perf_event_open(2)`` ABI concepts:
events are identified by ``(type, config)`` pairs, each open event has
an associated file descriptor, and samples are consumed from a ring
buffer that is mapped into the reader's address space.

Events
------

The perf event core dispatches events to *PMU backends*, which register
themselves with ``perf_pmu_register()``.  The following built-in PMUs
are always available when ``CONFIG_PERF_EVENTS`` is enabled:

- ``cpu_clock``: a hrtimer-based wall-clock event that works on any
  architecture.  It drives both counting (``perf stat``) and periodic
  sampling (``perf record``).
- ``software``: architecture-independent events maintained by the
  kernel itself, such as ``context-switches``.

Hardware PMU backends (for example the Arm PMUv3 driver) register with
the same ``perf_pmu_register()`` API and add hardware counting and
sampling capabilities on the architectures that provide them.

Samples record the interrupted instruction pointer through
``up_getusrpc()``, falling back to ``up_getpc()`` on architectures
where the former is unavailable.  Callchains are collected with
``sched_backtrace()`` and resolved against the system symbol table,
including the in-firmware ALLSYMS table when enabled
(``CONFIG_ALLSYMS``).

Configuration
-------------

Enable the kernel framework::

    CONFIG_PERF_EVENTS=y

The option selects ``CONFIG_HRTIMER`` automatically.  Event-based
sampling (``perf record``) additionally requires
``CONFIG_SCHED_TICKLESS``: the hrtimer core is driven by the tickless
system timer, so on a periodic-tick configuration the cpu-clock
sampling timer never expires.  Counting (``perf stat``) works without
tickless support.  ``perf record`` maps its ring buffer through
``mmap()``.

Enable the command line tool in the apps configuration::

    CONFIG_PERF_TOOLS=y

Optional tool parameters are ``CONFIG_PERF_TOOLS_PRIORITY`` and
``CONFIG_PERF_TOOLS_STACKSIZE``.  Enable ``CONFIG_ALLSYMS`` to have
``perf report`` resolve samples against the in-firmware symbol table;
without it samples are shown as raw addresses.

Usage
-----

List the events known to the tool::

    nsh> perf list

Count events of a workload (the child command is monitored via
``enable_on_exec`` so the ``perf`` process itself is not counted)::

    nsh> perf stat -e cpu-clock sleep 1

     Performance counter stats

    804912   cpu-clock

    1.002699280 seconds time elapsed

``cpu-clock`` reports the CPU time consumed by the monitored tasks,
not the wall time, so a mostly-sleeping workload shows a small count.

Multiple events are selected as a comma-separated list
(``-e cpu-clock,context-switches``).  ``perf stat`` can also count an
existing process (``-p <pid>``) or run system-wide (``-a``, optionally
restricted to CPUs with ``-C <cpu>``).

Record samples into ``perf.data``::

    nsh> perf record -e cpu-clock -g sleep 1
    nsh> perf record -a -o /tmp/perf.data sleep 5

Besides a file path, ``-o`` also accepts a ``start:len`` memory region
for capture into a pre-allocated buffer.  Render the capture on target
with ``perf report`` (hotspot list or flame graph) or dump raw samples
with ``perf script``::

    nsh> perf report -i /tmp/perf.data
    nsh> perf script -i /tmp/perf.data

Resolving symbols on the host
-----------------------------

NuttX does not emit ``PERF_RECORD_MMAP`` events: there is no exec-time
address space layout to report, and target-side symbol resolution is
limited to the in-firmware symbol table.  To analyze a capture with
the host ``perf`` tools, rewrite the trace with
``tools/perfaddmmap.py`` (in the kernel repository), which prepends
``PERF_RECORD_MMAP`` records derived from the target ELF file for
every PID found in the samples:

1. Copy ``perf.data`` from the target to the host.
2. Run the injector against the ELF(s) that were running on the
   target::

       $ tools/perfaddmmap.py -e nuttx.manifest -f perf.data

   Several ``-e`` options may be given.  The input file is preserved;
   the result is written to ``perf-mmap.data`` by default.
3. Analyze with the host tools::

       $ perf report -i perf-mmap.data --stdio
       $ perf script -i perf-mmap.data

The script requires ``pyelftools`` on the host
(``pip install pyelftools``).

Adding a hardware PMU backend
-----------------------------

A PMU backend fills in ``struct pmu_ops_s`` with ``event_init``,
``event_add``/``event_del``, ``event_start``/``event_stop`` and
``event_read`` callbacks, embeds ``struct hw_perf_event_s`` in its
per-event state, and registers itself once at boot::

    static struct pmu_s g_pmu =
      {
        .ops = &g_pmu_ops,
      };

    perf_pmu_register(&g_pmu, "my-pmu");

The core then routes ``perf_event_open()`` requests whose
``(type, config)`` match the backend to its callbacks and multiplexes
events across counters.  See ``sched/perf/perf.h`` for the full
contract of the callbacks.
