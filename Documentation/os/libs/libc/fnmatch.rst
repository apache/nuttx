=======
fnmatch
=======

``fnmatch()`` in ``libs/libc/misc/lib_fnmatch.c`` matches a string against
a shell-style pattern.  It is a small matcher, not a full POSIX
implementation.

Patterns
--------

- ``?`` matches one character.
- ``*`` matches any number of characters.
- ``[...]`` matches one character of a set.  A set can hold characters and
  ranges, for example ``[a-zA-Z_]``.  A leading ``!`` or ``^`` negates the
  set.
- ``|`` separates patterns: the string matches if one of them matches.
- ``\`` escapes the next character unless ``FNM_NOESCAPE`` is set.
- The other characters match themselves.

Flags
-----

- ``FNM_PATHNAME``: ``?``, ``*`` and ``[...]`` do not match ``/``.
- ``FNM_PERIOD``: ``?``, ``*`` and ``[...]`` do not match a leading ``.``
  (at the start of the string, or after ``/`` with ``FNM_PATHNAME``).
- ``FNM_NOESCAPE``: ``\`` is an ordinary character.
- ``FNM_CASEFOLD`` (or ``FNM_IGNORECASE``): upper and lower case letters
  are the same, also in sets and ranges.
- ``FNM_LEADING_DIR``: the pattern can match the string up to a ``/``, so
  ``usr/lib`` matches ``usr/lib/x``.
