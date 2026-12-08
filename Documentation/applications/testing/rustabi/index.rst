=========================
``rustabi`` Rust ABI test
=========================

Rust's ``libc`` crate hardcodes NuttX's constants and struct layouts in
``src/unix/nuttx/mod.rs``. If NuttX changes one of them, Rust code still
builds but breaks at run time. ``rustabi`` checks them on the target:

- every integer constant, against the C macro of the same name
- the size and field offsets of every struct Rust lays out
- that the NuttX type fits in every opaque Rust type (``pthread_mutex_t``,
  ``sem_t``, ...)

It is enabled with ``CONFIG_TESTING_RUSTABI``, and ``sim:rustabi`` is a ready
made configuration.

.. code:: console

   nsh> rustabi
   FAIL SO_REUSEADDR: nuttx=0 rust=11
   FAIL sizeof(struct pollfd): nuttx=8 rust=40
   rustabi: 295 layout and 298 constant checks, 2 failed, 4 constants not in NuttX

Each ``FAIL`` line is one value where NuttX and Rust disagree. Either NuttX
changed it, or Rust's ``libc`` has it wrong, and it needs fixing on one side.
``rustabi -v`` also lists the constants Rust has but NuttX doesn't define.

The test is informational, CI only builds it. Some results depend on the
configuration (``CONFIG_FS_LARGEFILE``, ``CONFIG_NAME_MAX``), so run it on
``sim:rustabi``, which matches what Rust's ``libc`` assumes.

Updating the table
==================

``rustabi_table.h`` is generated from Rust's ``mod.rs``::

   $ python3 gen_table.py path/to/libc/src/unix/nuttx/mod.rs <libc-commit> \
       > rustabi_table.h

The table uses ``offsetof()`` on every field Rust names, so a NuttX change
that renames or removes one of those fields breaks the build of this test
(and of ``sim:rustabi`` in CI). The fix is in nuttx-apps: rerun
``gen_table.py`` and pass the field as ``struct.field`` to skip it, for
example ``pollfd.arg``. The skipped fields are listed at the top of the
table.
