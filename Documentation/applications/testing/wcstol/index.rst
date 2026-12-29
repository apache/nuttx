===============================
``wcstol`` - wcstol family test
===============================

``CONFIG_TESTING_WCSTOL=y``

Tests ``wcstol()``, ``wcstoul()``, ``wcstoll()`` and ``wcstoull()``.  Each
case gives a wide string and a base, and the test checks the value, where the
conversion stops and ``errno`` against the values that glibc gives.  The
cases cover several bases, leading white space, signs, characters that are
not digits, an invalid base, and overflow with a 32-bit or 64-bit ``long``.

Usage::

    wcstol

Each case prints ``PASS`` or ``FAIL``.  The test ends with the number of
errors and returns ``EXIT_FAILURE`` if there is any::

    nsh> wcstol
    PASS: wcstol 0: 123
    PASS: wcstol 1: -42
    ...
    wcstol: 0 errors
