============
``bloat.py``
============

Compare the section and symbol sizes of two ELF binaries, for example a
build before and after a patch. It uses only the Python standard library
and the toolchain's ``size`` and ``nm``. Run it as:

.. code:: console

   $ python3 tools/bloat.py -p arm-none-eabi- -A -n old.elf new.elf

``-p`` gives the toolchain prefix, ``-A`` adds a per-section breakdown
and ``-n`` merges compiler clone suffixes such as ``.constprop.0``. Use
``--warn-flash <bytes>`` or ``--warn-ram <bytes>`` to emit a ``WARNING:``
on ``stderr`` when Flash or RAM grows beyond a threshold (add
``--fail-on-warn`` to exit with status 2), and ``--help`` to list the
other options.

The example below compares ``stm32f103-minimum:nsh`` built with
``arm-none-eabi-gcc 14.2.1`` at commits ``10998bb416`` and
``5d150b4109``. The second commit makes ``CONFIG_FS_IOCTL_FILEPATH``
optional, and ``DEFAULT_SMALL`` disables it:

.. code:: console

   Metric                  Old (B)    New (B)  Delta (B)
   ------------------------------------------------------
   text                      53476      53236       -240
   data                        340        340         +0
   bss                        3144       3144         +0
   ------------------------------------------------------
   Flash (text+data)         53816      53576       -240
   RAM   (data+bss)           3484       3484         +0

   Changed Symbols:
     file_vioctl      t     412     316     -96

   Removed Symbols:
     inode_getpath    T     -76
     strlcat          T     -72

For comparable numbers, run ``make distclean`` and
``./tools/configure.sh`` before building each version. Uncommitted
changes add ``-dirty`` to the version string, which changes the size of
``.data``, so build both versions from the same clean tree.

.. note::

   Flash (``text + data``) and RAM (``data + bss``) are approximations.
   In the example the tool reports 3484 bytes of RAM while the linker
   reports 3496 bytes of SRAM used, and the symbol sizes add up to 244
   bytes against a 240 byte section change because symbol sizes exclude
   padding. Targets with separate IRAM/DRAM or XIP regions should be
   checked against the linker script. ``--normalize`` strips trailing
   numeric suffixes and can merge unrelated symbols such as ``foo.1``
   and ``foo.2``. The ``size -A`` table skips debug and comment
   sections.
