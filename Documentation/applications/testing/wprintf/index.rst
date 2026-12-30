========================================
``wprintf`` - wprintf() and fwide() test
========================================

``CONFIG_TESTING_WPRINTF=y``

Tests the wide printf functions and the orientation of a stream:

- ``swprintf()`` gives the same output as ``snprintf()`` for the numbers, also
  with an option of ``printf()`` off.
- The width and the precision of ``%s``, ``%ls``, ``%c`` and ``%lc`` count wide
  characters.
- The buffer is exact or too small, and a character has no conversion.
- ``fwprintf()`` writes multibyte characters, and returns a write error.
- ``fwide()`` before and after wide and byte input and output, and after
  ``freopen()``.

Usage::

    wprintf

Each group prints ``PASS`` or ``FAIL``, with ``wprintf()``.  The test ends with
the number of errors and returns ``EXIT_FAILURE`` if there is any::

    nsh> wprintf
    PASS: integer conversions
    PASS: floating point conversions
    ...
    PASS: stdout
    wprintf: 0 errors
