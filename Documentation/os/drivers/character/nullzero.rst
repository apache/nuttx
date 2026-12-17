=================================
``dev_null.c`` and ``dev_zero.c``
=================================

These files provide the standard ``/dev/null`` and ``/dev/zero`` devices.  See
``include/nuttx/drivers/drivers.h`` for prototypes of functions that should
be called if you want to register these devices (``devnull_register()``
and ``devzero_register()``).

With ``CONFIG_DEV_ZERO_MMAP``, ``mmap()`` of ``/dev/zero`` gives anonymous
memory filled with zeros, as a ``MAP_ANONYMOUS`` mapping does (it needs
``CONFIG_FS_ANONMAP``).  The option is on by default, except with
``CONFIG_DEFAULT_SMALL``: in a flat build without other users of ``mmap()`` it
adds about 2.9 KB of code.  Without it,
``mmap()`` of ``/dev/zero`` fails with ``ENOSYS`` (unless
``CONFIG_FS_RAMMAP`` copies the file).
