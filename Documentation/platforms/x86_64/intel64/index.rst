=======
Intel64
=======

Architecture-Specific Directories
=================================

Architecture-specific directories hold common source files shared for by
implementations of specific x86_64 architectures.

``intel64``
  This directory holds logic appropriate for any instantiation of the 64-bit
  intel64 architecture.

Chip-Specific directories
=========================

The same x86 architecture may be realized in different chip implementations.
For SoC chips, in particular, on-chip devices and differing interrupt
structures may require special, chip-specific definitions in these chip-
specific directories.

``qemu``
  This is the implementation of NuttX on the QEMU x86_64. It's empty for now.

Features
========

Hardware acceleration
---------------------

Configurable hardware acceleration: SSE, AVX2, AVX512 support.

FMA, AVX and AVX512 support requires ``XSAVE`` instructions support which is
controlled with ``CONFIG_ARCH_X86_64_HAVE_XSAVE`` option.

IRQs
----

IRQs are managed by LAPIC(X2APIC) and IOAPIC.

Clock source
------------

TSC DEADLINE timer, APIC timer or HPET can be used as system clock. The APIC
timer does not support ``CONFIG_SCHED_TICKLESS``.

``CONFIG_RTC_HIRES`` needs the TSC DEADLINE timer or the APIC timer: the
high resolution RTC counts the TSC and needs its frequency, which only these
two timers set.

With ``CONFIG_ARCH_INTEL64_HPET_ALARM_TSC=y`` the kernel chooses at boot.  It
uses the TSC DEADLINE timer if the CPU has it and the TSC is stable, with a
frequency that it measures against the HPET.  Otherwise it uses the HPET.  A
TSC is stable if the CPU shows the invariant TSC, or under KVM if kvmclock shows
a stable TSC.  If the time of a HPET read changes too much during the measure,
the kernel uses the TSC frequency of kvmclock when it agrees with the measure,
else the HPET.  The boot log shows the timer, the frequency and its source.
This option is for a kernel that must run with and without a hypervisor that
accelerates the CPU: under a hypervisor each access to the HPET is a trap, which
costs microseconds, and a system with round-robin tasks accesses it on each
context switch.

SMP
---

SMP is supported up to 4 cores now (BSP + 3 AP), but can be easily extended.

HPET
----

High Precision Event Timer (HPET) is supported as oneshot timer.

RTC
---

The CMOS clock of the PC (MC146818) is supported as RTC. Enable ``CONFIG_RTC``
to use it. The system then takes the date and the time from this clock at
boot, and ``settimeofday()`` changes the clock. QEMU gives the date and the
time of the host in this clock.

With ``CONFIG_RTC_HIRES``, the RTC is a counter of the TSC instead. This
counter starts at 0 at each boot.

RDRAND
------

The ``/dev/random`` device support with ``RDRAND`` instruction is enabled with
``CONFIG_ARCH_INTEL64_HAVE_RDRAND=y``

PCI bus
-------

PCI bus is supported with legacy interrupts, MSI and MSI-X.

Multiboot Framebuffer
---------------------

Multiboot2 framebuffer is supported with ``CONFIG_MULTBOOT2_FB_TERM=y``.

It is very possible that the framebuffer is mapped in a memory region above 4GB,
so you may also need to set ``CONFIG_MM_PGALLOC=y``.

To enable framebuffer support in QEMU, omit the ``-nographic`` argument
and use ``-cdrom boot.iso`` (multiboot2 framebuffer doesn't work with
``-kernel`` option).

Also, your GRUB configuration (``grub.cfg``) should insert the appropriate video
module, in many cases ``insmod all_video`` should be enough.

Kernel build
------------

Kernel build is supported.

.. warning:: 
   IMPORTANT: the current implementation doesn't include any protection against
   speculative execution vulnerabilities (Spectre, Meltdown and others) !

Creating a bootable disk
========================

This build supports multiboot2, which means that usual multiboot2 bootloaders,
e.g. grub can be used. To create a bootable disk with grub2, create a directory
named ``iso`` with grub configuration file and the compiled ``nuttx.elf``.

Directory and file hierarchy::

 - iso/
   - boot/
     - grub/
       - grub.cfg
     - nuttx.elf

The grub.cfg should contain the boot entry of NuttX::

  set timeout=0
  set default=0
  menuentry "kernel" {
    multiboot2 /boot/nuttx.elf
  }

Making the disk
---------------

Use the following command to create the disk.
P.S. In some distros, ``grub-mkrescue`` is called ``grub2-mkrescue``::

  grub-mkrescue -o boot.iso iso

Grub with UEFI
--------------

This flow is very similar except you need to have the BOOTX64.EFI file.
You can find this in most Linux distributions::

  iso/
  └── boot
      ├── efi
      │   └── EFI
      │       └── BOOT
      │           └── BOOTX64.EFI
      ├── grub
      │   └── grub.cfg
      └── nuttx.elf

Supported Boards
================
