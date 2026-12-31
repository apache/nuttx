============================================
``wcstod`` - wcstof, wcstod and wcstold test
============================================

``CONFIG_TESTING_WCSTOD=y``

Tests ``wcstof()``, ``wcstod()`` and ``wcstold()``.  Each case is the same
text as a wide and as a narrow string.  The test checks that the value and
``errno`` are those of ``strtof()``, ``strtod()`` and ``strtold()``, and that
the conversion stops at the right character.  The cases cover signs, leading
white space, exponents, hexadecimal numbers, infinity, nan, overflow, long
numbers and text that is not a number.

Usage::

    wcstod

Only a failure is printed.  The test ends with the number of errors and
returns ``EXIT_FAILURE`` if there is any::

    nsh> wcstod
    wcstod: 99 checks, 0 errors
