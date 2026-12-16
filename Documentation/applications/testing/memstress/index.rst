================================
``memstress`` memory stress test
================================

Enable ``CONFIG_TESTING_MEMORY_STRESS`` to exercise the heap allocator.
The test selects blocks at random, writes a data pattern and checks
the stored data as it exercises allocation, reallocation and release.

Sizing a run
============

The default settings use one worker, 1024 block slots, a maximum
allocation size of 8192 bytes and a delay of 100 microseconds between
iterations.  For a smaller run with a longer delay:

.. code-block:: console

   nsh> memstress -n 16 -m 256 -t 1000

``-n`` controls the number of block slots, not the number of iterations.
``-m`` bounds the random size in bytes.  The reallocation path first
allocates a 1024-byte block even when ``-m`` is smaller.  Allow for
this temporary allocation, bookkeeping and allocator overhead.

The ``-t`` delay is in microseconds.  Increasing it slows the loop
without setting an end time.  Check the system log for read or write
errors, which include the block size and offset of the mismatch.
