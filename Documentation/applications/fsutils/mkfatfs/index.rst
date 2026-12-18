``mkfatfs`` mkfatfs utility
===========================

Enable ``CONFIG_FS_FAT`` and ``CONFIG_FSUTILS_MKFATFS`` with
pseudo-filesystem operations available. For NSH, enable mountpoints and
leave ``CONFIG_NSH_DISABLE_MKFATFS`` unset.

On an unmounted disposable block device::

   nsh> mkfatfs /dev/ram0

The command writes filesystem metadata and does not mount the device.
It replaces existing filesystem metadata. Use ``-F`` to request a FAT
size or ``-r`` to request the root directory entry count.
