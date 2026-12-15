===============
``mkfsdata.py``
===============

Use ``tools/mkfsdata.py`` to embed static web content in a C source file
for the NuttX web server.  The script uses the Python 3 standard library.
The web server example's Makefile still invokes :doc:`mkfsdata-pl` and
requires Perl when it regenerates the file.

Example usage
=============

From the NuttX source root, create a directory containing one page:

.. code-block:: console

   $ mkdir -p site
   $ printf 'Hello\n' > site/index.html
   $ python3 tools/mkfsdata.py -d site -o httpd_fsdata.c
   Adding file /index.html

The generated ``httpd_fsdata.c`` contains the null-terminated path
``/index.html`` followed by the six bytes of page content.
``g_httpdfs_root`` holds the single entry and ``g_httpd_numfiles`` is 1.

Command-line options
====================

``-d DIR``, ``--dirname DIR``
  Recursively read files from ``DIR`` (default: ``httpd-fs``).

``-o FILE``, ``--out FILE``
  Write or overwrite ``FILE`` (default: ``httpd_fsdata.c``).  Keep it outside
  the input directory to avoid including it on the next run.

``--add-progmem``
  Add ``PROGMEM`` to the data array declarations for AVR.

``-h``, ``--help``
  Show usage and exit.

Limitations
===========

* An empty or missing input directory produces a file with a count of
  zero and no ``g_httpdfs_root`` definition.
* The generator replaces dots and forward slashes with underscores in
  C identifiers.  Avoid names such as ``a-b.html`` and collisions such as
  ``a.b`` and ``a_b``.
* On Windows, nested paths retain backslashes in both the embedded path
  and the C identifier.  Use a POSIX host for nested directories.
