=========================================
``simmatch`` Embedding Similarity Library
=========================================

``simmatch`` is a lightweight, zero-allocation C library in
``apps/mlearning/simmatch`` for comparing float embedding vectors. It provides:

- ``simmatch_cosine()`` — cosine similarity between two float vectors.
- ``simmatch_centroid()`` — average multiple enrollment embeddings into a
  single L2-normalized template vector.
- ``simmatch_match()`` — compare a query embedding against a template using a
  cosine similarity threshold.

Configuration
=============

Enable the library from
:menuselection:`Application Configuration --> Machine Learning Support`:

- ``CONFIG_MLEARNING_SIMMATCH`` — build the ``simmatch`` library.

Enable the NSH unit test from
:menuselection:`Application Configuration --> Testing`:

- ``CONFIG_TESTING_SIMMATCH`` — build the ``simmatch_test`` NSH command.

Testing on ``sim:nsh``
======================

.. code-block:: console

   $ cd nuttx
   $ ./tools/configure.sh sim:nsh
   $ kconfig-tweak --enable CONFIG_MLEARNING_SIMMATCH
   $ kconfig-tweak --enable CONFIG_TESTING_SIMMATCH
   $ make olddefconfig
   $ make -j$(nproc)
   $ ./nuttx
   nsh> simmatch_test
