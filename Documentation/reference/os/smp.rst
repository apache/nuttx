===========================================
Symmetric Multiprocessing (SMP) Application
===========================================

According to Wikipedia: "Symmetric multiprocessing (SMP) involves
a symmetric multiprocessor system hardware and software
architecture where two or more identical processors connect to a
single, shared main memory, have full access to all I/O devices,
and are controlled by a single operating system instance that
treats all processors equally, reserving none for special
purposes. Most multiprocessor systems today use an SMP
architecture. In the case of multi-core processors, the SMP
architecture applies to the cores, treating them as separate
processors.

"SMP systems are tightly coupled multiprocessor systems with a
pool of homogeneous processors running independently, each
processor executing different programs and working on different
data and with capability of sharing common resources (memory, I/O
device, interrupt system and so on) and connected using a system
bus or a crossbar."

For a technical description of the NuttX implementation of SMP,
see the NuttX `SMP Wiki
Page <https://cwiki.apache.org/confluence/display/NUTTX/SMP>`__.

CPU counts: CONFIG_NCPUS versus CPU_SETSIZE
-------------------------------------------

NuttX supports three multi-processing models, and they differ in whether a
task may move between cores:

========  =============================  ====================================
Model     Image                          Scheduling
========  =============================  ====================================
UP / AMP  one image per core             one core, one scheduler
BMP       one image shared by all cores  one scheduler per core, no migration
SMP       one image                      one scheduler across all cores
========  =============================  ====================================

Two distinct counts follow from that, and mixing them up is a common source
of bugs:

``CONFIG_NCPUS``
  The number of logical CPUs the image supports.  Used for anything that
  exists once per logical CPU: per-CPU data (``DEFINE_PER_CPU``), idle and
  interrupt stacks, secondary CPU startup, per-core heap partitioning,
  IOB pools and cross-CPU call queues.  Under BMP this is greater than one
  even though each core schedules alone.

``CPU_SETSIZE`` (``sys/types.h``)
  The number of *schedulable* cores, that is how many cores this OS instance
  may place a task on::

    #ifdef CONFIG_SMP
    #  define CPU_SETSIZE CONFIG_NCPUS
    #else
    #  define CPU_SETSIZE 1
    #endif

  Used for ``cpu_set_t`` masks and affinity, ready-to-run and assigned-task
  arrays, idle task pid checks, per-CPU scheduling statistics and any
  ``DEFINE_PER_CPU_SMP`` object.  It is 1 for UP, AMP and BMP, because each
  of those OS instances owns exactly one core.

.. c:function:: int up_cpu_index(void)

  Return the hardware number of the currently executing CPU.
  Use it only for hardware access; use this_cpu() to index
  per-CPU kernel data.

  :return: The hardware number of the currently executing CPU.

.. c:function:: int up_phys_to_cpu(int phys)
                int up_cpu_to_phys(int cpu)

  Convert between the hardware number returned by up_cpu_index() and
  the logical number returned by this_cpu(). The two are equal without
  CONFIG_ARCH_CPUID_MAPPING; with it the architecture supplies them.

.. c:function:: int up_cpu_start(int cpu)

  Start or wake the specified CPU.

  :param cpu: The index of the CPU being started. This will be a
    numeric value in the range of zero through ``(CONFIG_NCPUS-1)``,
    excluding the calling CPU.

  :return: Zero (OK) is returned on success; a negated errno value on failure.

.. c:function:: int up_cpu_pause(int cpu)

  Save the state of the current task at the head of the
  ``g_assignedtasks[cpu]`` task list and then pause task execution on the CPU.

  This function is called by the OS when the logic executing on
  one CPU needs to modify the state of the ``g_assignedtasks[cpu]``
  list for another CPU.

  :param cpu: The index of the CPU to be paused. This will not be
    the index of the currently executing CPU.

  :return: Zero (OK) is returned on success; a negated errno value on failure.

.. c:function:: int up_cpu_resume(int cpu)

  Restart the cpu after it was paused via up_cpu_pause(),
  restoring the state of the task at the head of the
  ``g_assignedtasks[cpu]`` list, and resume normal tasking.

  This function is called after ``up_cpu_pause()`` in order
  resume operation of the CPU after modifying its
  ``g_assignedtasks[cpu]`` list.

  :param cpu: The index of the CPU being resumed. This will not be
    the index of the currently executing CPU.

  :return: Zero (OK) is returned on success; a negated errno value on failure.

