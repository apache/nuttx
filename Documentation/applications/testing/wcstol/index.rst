===============================================================
``wcstol`` - wcstol(), wcstoul(), wcstoll() and wcstoull() test
===============================================================

``CONFIG_TESTING_WCSTOL=y``

Tests ``wcstol()``, ``wcstoul()``, ``wcstoll()`` and ``wcstoull()``.  Each
case in a table gives an ASCII string and a base.  The test converts the
string to a wide string, calls the wide function and the matching narrow one
(``strtol()``, ``strtoul()``, ``strtoll()`` or ``strtoull()``), and checks
that both give the same value, stop at the same character and set the same
``errno``.  The cases cover each base, leading white space, signs, the ``0x``
and ``0`` prefixes, characters that are not digits, the limits of 32-bit and
64-bit types, overflow and an invalid base.  A few more cases use wide
characters that are not digits and check the value directly.

Usage::

    wcstol

Each failed check prints a ``FAIL`` line.  The test ends with the number of
checks and errors, and returns ``EXIT_FAILURE`` if there is any error::

    nsh> wcstol
    wcstol: 144 checks, 0 errors
