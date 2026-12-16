===========================
``ramspeed`` RAM Speed Test
===========================

Enable ``CONFIG_LIBC_FLOATINGPOINT`` and ``CONFIG_BENCHMARK_RAMSPEED``
to compare memory operations at different transfer sizes.

Running a copy benchmark
========================

Use ``-a`` to allocate the source and destination on the heap.  For
example, to measure only ``memcpy`` with a maximum size of 4096 bytes:

.. code-block:: console

   nsh> ramspeed -a -s 4096 -n 100 -t memcpy

Allow space for two 4096-byte buffers in addition to the application's
stack and other heap users.  The ``-s`` argument is the size of each
buffer in bytes, not the total heap requirement.

For ``memcpy``, the transfer size starts at 32 bytes and doubles while
it fits in the buffer.  The example therefore measures sizes from 32
through 4096 bytes.  The ``-n`` argument sets the repetition count and
must be positive.  Compare the reported rate in KB/s and elapsed time
in milliseconds at the same transfer size across runs.
