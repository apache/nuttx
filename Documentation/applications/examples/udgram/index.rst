``udgram`` Unix domain datagram example
=======================================

Enable ``CONFIG_NET_LOCAL``, ``CONFIG_NET_LOCAL_DGRAM`` and
``CONFIG_EXAMPLES_UDGRAM``. The client and server share the address in
``CONFIG_EXAMPLES_UDGRAM_ADDR``, which defaults to ``/dev/fifo``.

Start the server first and let it bind before starting the client. With
the default program names and NSH background jobs enabled, run:

.. code-block:: console

   nsh> server &
   nsh> client

The client sends 256 numbered datagrams with a rotating ASCII payload.
The server checks packet length, sequence and payload, and logs gaps in
the sequence as packet loss. The server can wait for input until the
client sends data. The example uses local sockets and requires no
remote peer.
