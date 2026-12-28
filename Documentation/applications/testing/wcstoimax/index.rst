================================================
``wcstoimax`` - wcstoimax() and wcstoumax() test
================================================

``CONFIG_TESTING_WCSTOIMAX=y``

Tests ``wcstoimax()`` and ``wcstoumax()``.  Each case in a table gives a wide
string and a base, and the test checks the value, where the conversion stops
and ``errno`` against the values that glibc gives.  The cases cover each
base, leading white space, signs, the ``0x`` and ``0`` prefixes, characters
that are not digits (also non-ASCII ones), overflow and an invalid base.

Usage::

    wcstoimax

Each case prints ``PASS`` or ``FAIL``.  The test ends with the number of
errors and returns ``EXIT_FAILURE`` if there is any::

    nsh> wcstoimax
    PASS: wcstoimax 0: 123
    PASS: wcstoimax 1: -42
    ...
    PASS: wcstoumax 5: 0
    wcstoimax: 0 errors
