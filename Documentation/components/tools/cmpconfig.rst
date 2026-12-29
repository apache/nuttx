===============
``cmpconfig.c``
===============

This C file can be used to build a utility for comparing two NuttX configuration
files.

``cmpconfig`` exits with status zero if the parsed settings match. It returns
a nonzero status if an option is missing from one file, its value differs,
or either file cannot be opened.
