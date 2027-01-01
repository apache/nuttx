=====
ROMFS
=====

Enable ``CONFIG_FS_ROMFS_CHECKSUM`` to verify the volume checksum at mount
and the file header checksums as entries are read. With
``CONFIG_FS_ROMFS_CACHE_NODE``, entry checks also run at mount.

The volume checksum covers at most the first 512 bytes. Each file checksum
covers its header and padded name. These checks do not verify the entire
contents of a file. The option is off by default to avoid extra reads.
