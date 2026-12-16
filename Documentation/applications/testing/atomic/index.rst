================================
``atomic`` "Test atomic" testing
================================

Enable ``CONFIG_TESTING_ATOMIC`` and run ``atomic`` from the NuttShell.
The test exercises signed and unsigned forms of ``int``, ``long`` and
``short``, as well as ``char``.

What the test checks
====================

The test checks both the value returned by an operation and the value
stored in the atomic object.  For example, adding one to an object
initialized to one should return the old value of one and leave two
in the object.  The sequence also exercises bitwise operations,
exchange and weak and strong compare-exchange.

Reading the result
==================

Look for ``atomic test fail,line:`` in the output.  A failed comparison
prints a line number and execution continues.  The final
``atomic test complete!`` message and zero exit status alone do not
indicate success.

The operations run sequentially.  This test does not exercise contention
between threads.
