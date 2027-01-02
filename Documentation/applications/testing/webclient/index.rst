==============================
``webclient`` Web Client Tests
==============================

``cmocka_webclient`` tests the :doc:`web client
</applications/netutils/webclient/index>` ``netutils/webclient_ng``. The source
is in ``apps/testing/net/webclient``.

Most tests use a scripted connection in place of TLS. It gives chosen pieces of
an answer to the client, and keeps the request. The other tests use a small
server in the program, on the loopback device. No network outside of the device
is needed.

Configuration
=============

The program uses the :doc:`cmocka </applications/testing/cmocka/index>`
framework:

- ``CONFIG_ALLOW_MIT_COMPONENTS=y``
- ``CONFIG_LIBC_REGEX=y``
- ``CONFIG_TESTING_CMOCKA=y``

The client and the network:

- ``CONFIG_NET_TCP=y``
- ``CONFIG_NET_IPv4=y`` or ``CONFIG_NET_IPv6=y``, or both
- ``CONFIG_NET_LOOPBACK=y``
- ``CONFIG_NET_TCPBACKLOG=y``
- ``CONFIG_NET_SOCKOPTS=y``
- ``CONFIG_NET_SOLINGER=y``
- ``CONFIG_NETUTILS_WEBCLIENT=y``

The program:

- ``CONFIG_TESTING_WEBCLIENT=y``. It also enables ``CONFIG_WEBCLIENT_TLS``.
- ``CONFIG_TESTING_WEBCLIENT_FULL``: split each answer at each position, and
  change each byte of the answers for the parser. Without it, the same tests use
  only some of the positions. The complete set takes more than a minute on a
  small device.

The loopback device needs the address 127.0.0.1 for IPv4 and ::1 for IPv6. Each
connection stays for ``CONFIG_NET_TCP_WAIT_TIMEOUT``. Set
``CONFIG_NET_TCP_ALLOC_CONNS`` and ``CONFIG_NET_ALLOC_DEVIF_CALLBACKS`` to 1, so
that there are enough connections.

``CONFIG_WEBCLIENT_MAXHTTPLINE`` must be at least 64, and
``CONFIG_WEBCLIENT_MAXHEADERS`` must be 0 or at least 16384.

Run the tests
=============

.. code-block:: console

   nsh> cmocka_webclient

The result is 0 if all tests pass. A test that needs a part of the client that
the configuration leaves out is skipped.

Tests on a computer
===================

``apps/testing/net/webclient/host`` runs the same tests on Linux or macOS, with
the address and undefined behavior sanitizers, in several configurations. It
also has fault injection, fuzzing and the proofs of the parser. It needs no
NuttX configuration:

.. code-block:: console

   $ cd apps/testing/net/webclient/host
   $ make cmocka
   $ make -j4 check

The ``README.md`` in this directory describes all targets.
