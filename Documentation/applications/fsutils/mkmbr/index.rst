``mkmbr`` mkmbr utility
=======================

Enable ``CONFIG_FSUTILS_MKMBR``, which selects BCH. Pass a writable
block device and one to four start-sector and sector-count pairs. The
utility uses 512-byte sectors and partition type ``0x83``.

On an unmounted disposable device with sufficient space::

   nsh> mkmbr /dev/ram0 2048 4096 auto auto

The first partition starts at sector 2048 and spans 4096 sectors. The
second starts immediately afterward and consumes the rest of the disk.
The tool replaces the partition table and does not format partitions.
