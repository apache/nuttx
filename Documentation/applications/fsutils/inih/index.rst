``inih`` inih ini file parser
=============================

Enable ``CONFIG_FSUTILS_INIH`` and include ``<fsutils/ini.h>``. Call
``ini_parse("settings.ini", handler, context)``. The handler receives
the section, key, value and line number along with the context.

An example input is::

   [display]
   brightness=40

Multiline entries require ``CONFIG_INIH_MULTI_LINE_ENTRIES``. The parser
uses a stack buffer by default. ``CONFIG_INIH_USE_MALLOC`` enables a
heap buffer. Both modes obey ``CONFIG_INIH_MAX_LINE`` (default 80).
