========================
``mkgpt`` GPT utility
========================

``mkgpt`` creates or verifies a GUID Partition Table (GPT) on a block
device or disk image.

Configuration
=============

Enable ``CONFIG_FSUTILS_MKGPT`` to build the command.  The command depends
on ``CONFIG_BCH`` and enables the shared ``mkgpt`` library.

``CONFIG_FSUTILS_MKGPT_START_LBA`` selects the first LBA available to a
partition.  Its default value, ``-1``, places the first partition immediately
after the GPT entries.  Set it to a non-negative LBA, such as ``2048`` for a
1 MiB offset on a device with 512-byte sectors, when the target layout
requires a fixed starting point.

Command syntax
==============

Use ``write`` to replace the GPT and ``read`` to verify and display an
existing GPT::

  mkgpt write <disk> <partition> [<partition> ...]
  mkgpt write <disk> @<file-of-partitions>
  mkgpt read <disk>

``<disk>`` is the path of the whole-disk block device or a writable disk
image.  Each partition has this syntax::

  <name>(:|whitespace)<size>[=<type>]

The colon and whitespace forms are equivalent.  A file contains one entry
per line.  Leading and trailing whitespace is ignored, and blank lines and
lines beginning with ``#`` are ignored.

Size
----

An integer without a suffix is in MiB.  The suffixes ``k``, ``M``, and ``G``
(case-insensitive) select KiB, MiB, and GiB.  Every resulting size must be a
multiple of 512 bytes.  The exact values ``0`` and ``-1`` allocate all
remaining usable space, so such an entry must be last.

Type
----

The default type is Linux data.  An explicit type may be one of:

* ``efi`` for an EFI system partition
* ``linux`` for a Linux data partition
* ``swap`` for a Linux swap partition
* ``data`` for a Microsoft basic data partition

An empty name, for example ``:1M``, reserves space without creating a GPT
entry.  Partition names must otherwise be unique.

Examples
========

Create two fixed-size partitions and use the remaining space for ``userdata``::

  mkgpt write /dev/mmcsd0 boot_a:64M=linux "metadata 16=data" "userdata -1"

The same layout can be stored in ``partitions.txt``::

  # name       size       type
  boot_a:64M=linux
  metadata     16=data
  userdata     -1

Then write and verify it::

  mkgpt write /dev/mmcsd0 @partitions.txt
  mkgpt read /dev/mmcsd0

Writing a GPT changes the on-disk layout but does not recreate partition
device nodes that are already registered.  Restart the system before using
partition names from the new layout.
