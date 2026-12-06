=======
fnmatch
=======

``fnmatch()`` in ``libs/libc/misc/lib_fnmatch.c`` matches a string against
a shell-style pattern.  It is a small matcher, not a full POSIX
implementation.

Patterns
--------

- ``?`` matches one character.
- ``*`` matches any number of characters (stopping at ``/`` when ``FNM_PATHNAME`` is set).
- ``[...]`` matches one character of a set, with optional ``[!...]`` or ``[^...]`` negation and ranges like ``[a-zA-Z_]``.
- ``|`` separates patterns: the string matches if one of them matches.
- ``\`` escapes the next character unless ``FNM_NOESCAPE`` is set.

Flags
-----

- ``FNM_PATHNAME``: a slash ``/`` in the string only matches an explicit ``/``.
- ``FNM_PERIOD``: a leading ``.`` only matches an explicit ``.``.
- ``FNM_NOESCAPE``: treat ``\`` as an ordinary character.
- ``FNM_CASEFOLD`` (or ``FNM_IGNORECASE``): upper and lower case letters
  are the same, also in sets and ranges.
- ``FNM_LEADING_DIR``: the pattern can match the string up to a ``/``, so
  ``usr/lib`` matches ``usr/lib/x``.
