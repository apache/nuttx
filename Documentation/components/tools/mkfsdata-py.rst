===============
``mkfsdata.py``
===============

Use ``tools/mkfsdata.py`` to embed static web content in the firmware. It has
two modes:

* By default, it writes a C source file with all the files of a directory, for
  the NuttX web server in ``apps/netutils/webserver``.
* With ``--inc``, it writes the bytes of one file, for
  :doc:`/applications/netutils/httpserver/index` or any other array.

The script uses the Python 3 standard library. The web server example's
Makefile still invokes :doc:`mkfsdata-pl` and requires Perl when it regenerates
the file.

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

``--inc FILE``
  Write only the bytes of ``FILE``, and not the files of ``DIR``. See below.

``--gzip``
  With ``--inc``, compress the file.

``-h``, ``--help``
  Show usage and exit.

Output of ``--inc``
===================

The output is a list of bytes, to include in the initializer of an array:

.. code-block:: console

   $ python3 tools/mkfsdata.py --inc site/index.html --gzip -o index.html.gz.inc

.. code-block:: c

   static const unsigned char g_index_html[] =
   {
   #include "index.html.gz.inc"
   };

The output has no date in it, so the same file gives the same output, with the
same version of zlib. An empty file is an error. For the rules of the build, see
:doc:`/applications/netutils/httpserver/index`. The limitations below do not
apply to ``--inc``, and ``--gzip`` needs Python 3.8.

Limitations
===========

* An empty or missing input directory produces a file with a count of
  zero and no ``g_httpdfs_root`` definition.
* The generator replaces dots and forward slashes with underscores in
  C identifiers.  Avoid names such as ``a-b.html`` and collisions such as
  ``a.b`` and ``a_b``.
* On Windows, nested paths retain backslashes in both the embedded path
  and the C identifier.  Use a POSIX host for nested directories.
