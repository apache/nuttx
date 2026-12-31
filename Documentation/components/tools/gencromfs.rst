===============
``gencromfs.c``
===============

This is a C program that is used to generate CROMFS file system images.
Usage is simple:

.. code:: console

   $ gencromfs [-ln target link]... [-f file]... <dir-path> <out-file>

Where:

* ``<dir-path>`` is the path to the directory will be at the root of the new
  CROMFS file system image.

* ``<out-file>`` the name of the generated, output C file. This file must be
  compiled in order to generate the binary CROMFS file system image.

Use ``-ln`` to give a regular file another name without storing a second
copy. Both paths are relative to the image root. The parent directory
must exist and the new name must be unused. Links cannot target other
links or directories. For example, to add ``bin/tool`` as another name for
``lib/tool`` in the image built from ``root``

.. code:: console

   $ gencromfs -ln lib/tool bin/tool root image.c

Use ``-f file`` to read one ``-ln target link`` command per line. Separate
fields with spaces or tabs. Blank lines and lines beginning with ``#`` are
ignored. Use the command line for paths containing whitespace.
