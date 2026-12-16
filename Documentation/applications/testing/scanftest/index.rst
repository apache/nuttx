===========================
``scanftest`` sscanf() test
===========================

Enable ``CONFIG_LIBC_SCANSET`` and ``CONFIG_TESTING_SCANFTEST`` to test
formatted input from strings and files.  The test checks conversion
results and the number of assignments returned by the scanning functions.

Preparing the test file
=======================

Set ``CONFIG_TESTING_SCANFTEST_FNAME`` to a disposable file on a writable
file system.  The default is ``/mnt/fs/test.txt``.  Mount the file system
and make sure the parent directory exists before running the test.

.. warning::

   The file tests open this path in binary write mode.  An existing file
   at that path will be truncated.

Run ``scanftest`` from the NuttShell.  If the test reports an error
opening the file, check the configured path and mount before interpreting
conversion failures.  Inspect the final ``OK`` and ``FAILED`` counts:
the program returns ``OK`` even when the failure count is nonzero.
