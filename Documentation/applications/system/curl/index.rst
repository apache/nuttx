===============================
``curl`` HTTP client command
===============================

The ``curl`` command is a small command-line HTTP client built on top of the
``netutils`` webclient library. It mimics a subset of the well known
`curl <https://curl.se/docs/manpage.html>`_ tool so the same option syntax can
be used to exercise HTTP servers from the NuttShell (NSH).

It handles ``http://`` URLs and, with ``CONFIG_SYSTEM_CURL_TLS``,
``https://`` URLs (see `HTTPS`_). It supports the following options:

=================  ===========================================================
Option             Description
=================  ===========================================================
``-X``             HTTP method (default ``GET``, or ``POST`` when a body is
                   sent).
``-H``             Add a request header (e.g.
                   ``-H Content-Type:application/json``).
``-d``             Raw request body; ``-d @file`` reads the body from a file.
``--data-binary``  Like ``-d``, but data without ``@`` is never interpreted.
``-F``             multipart/form-data field; ``-F name=@file`` uploads a
                   file.
``-o``,            Write the response body to a file instead of stdout.
``--output``
``-v``             Verbose: print the request line and status.
``--cacert``       CA certificate file for ``https://`` (only with
                   ``CONFIG_SYSTEM_CURL_TLS``).
``-h``             Show the help.
=================  ===========================================================

Configuration
=============

- ``CONFIG_SYSTEM_CURL``: Enable the ``curl`` command.
- ``CONFIG_NETUTILS_WEBCLIENT``: HTTP client library (required dependency).
- ``CONFIG_NET_TCP``: TCP support (required by the webclient).

The following additional options are available:

- ``CONFIG_SYSTEM_CURL_PROGNAME`` - Program name (default: ``curl``).
- ``CONFIG_SYSTEM_CURL_PRIORITY`` - Task priority (default: 100).
- ``CONFIG_SYSTEM_CURL_STACKSIZE`` - Task stack size. A networked HTTP
  client needs a comfortable stack; 8192 is a safe value.
- ``CONFIG_SYSTEM_CURL_BUFFERSIZE`` - Transfer buffer size (default: 512).
  It must be large enough to hold the whole request/response header line.
- ``CONFIG_SYSTEM_CURL_TLS`` - Accept ``https://`` URLs, with mbedTLS
  (``CONFIG_CRYPTO_MBEDTLS`` with ``CONFIG_MBEDTLS_SSL_CLI_C``,
  ``CONFIG_MBEDTLS_NET_C``, ``CONFIG_MBEDTLS_FS_IO``,
  ``CONFIG_MBEDTLS_X509_CRT_PARSE_C`` and ``CONFIG_MBEDTLS_CTR_DRBG_C``).
- ``CONFIG_SYSTEM_CURL_CAFILE`` - CA certificate file used when ``--cacert``
  is not given (default: ``/etc/ssl/certs/ca.pem``).

HTTPS
=====

With ``CONFIG_SYSTEM_CURL_TLS`` the server certificate is always verified,
and there is no option to skip the verification. The certificate must:

- chain to a CA certificate of ``CONFIG_SYSTEM_CURL_CAFILE`` or of the file
  given with ``--cacert`` (PEM or DER, one or more certificates);
- name the host of the URL in its subjectAltName (DNS name or IP address);
- be within its validity dates. The system clock must be set (for example
  with ``date -s``, NTP or an RTC) before the first ``https://`` request.

The CA certificate file is read only from a ROMFS or CROMFS file system:
``curl`` checks it with ``statfs()`` and refuses any other file system before
it opens the connection. These file systems are part of the firmware image,
so the image signature also covers the trusted CAs. A CA file in a file
system that the device can write (LittleFS, FAT, tmpfs, hostfs) would let
anyone who can write that file choose which servers the device trusts.

To put a CA certificate in ``/etc``, enable ``CONFIG_ETC_ROMFS`` and add the
file to the ROMFS of the board, as the ``RCRAWS`` of the board
``src/Makefile`` (for example ``etc/ssl/certs/ca.pem``). Changing the CA then
takes a new firmware image.

mbedTLS needs an entropy source (``/dev/urandom``, for example
``CONFIG_DEV_URANDOM`` or a hardware random number generator). Without it
``curl`` stops with ``curl: psa_crypto_init: <error>``. The TLS handshake
also needs a larger ``CONFIG_SYSTEM_CURL_STACKSIZE`` than plain HTTP; check
the peak use with ``CONFIG_STACK_COLORATION``.

The output below is from two runs of the simulator (``CONFIG_SIM_NETUSRSOCK``) against a
test HTTPS server at 127.0.0.1, whose certificate is signed by the CA of
``/etc/ssl/certs/ca.pem`` and names ``IP:127.0.0.1``.
``/etc/ssl/certs/outra.pem`` is the certificate of another CA:

.. code-block:: text

   nsh> curl -o /tmp/a.bin https://127.0.0.1:9443/arquivo.bin
   curl: TLSv1.3, TLS1-3-AES-256-GCM-SHA384, certificate verified
   curl: HTTP 200
   nsh> curl --cacert /etc/ssl/certs/outra.pem -o /tmp/c2 https://127.0.0.1:9443/a.bin
   curl: TLS handshake: -0x2700 X509 - Certificate verification failed, e.g. CRL, CA or signature check failed
   curl: certificate: The certificate is not correctly signed by the trusted CA
   curl: request failed: -5
   nsh> curl -o /tmp/c5.bin https://127.0.0.2:9443/arquivo.bin
   curl: TLS handshake: -0x2700 X509 - Certificate verification failed, e.g. CRL, CA or signature check failed
   curl: certificate: The certificate Common Name (CN) does not match with the expected CN
   curl: request failed: -5
   nsh> cp /etc/ssl/certs/ca.pem /tmp/ca.pem
   nsh> curl --cacert /tmp/ca.pem -o /tmp/c3.bin https://127.0.0.1:9443/arquivo.bin
   curl: CA certificate '/tmp/ca.pem' is not in a read-only file system of the firmware (ROMFS, CROMFS)

A failed request does not create the ``-o`` file.

Example: a public HTTPS server
------------------------------

This example sends a DNS-over-HTTPS query to ``https://1.1.1.1``. The certificate of
that server names its IP address, so the board needs no DNS client for it.

1. Find the root CA of the server. On a PC, ``openssl s_client`` shows the chain the
   server sends:

   .. code-block:: console

      $ openssl s_client -connect 1.1.1.1:443 -showcerts </dev/null 2>/dev/null | grep -E '^ *[0-9] s:|i:'
       0 s:C = US, ST = California, L = San Francisco, O = "Cloudflare, Inc.", CN = cloudflare-dns.com
         i:C = US, O = SSL Corporation, CN = SSL.com TLS Issuing ECC CA R2
       1 s:C = US, O = SSL Corporation, CN = SSL.com TLS Issuing ECC CA R2
         i:C = US, O = SSL Corporation, CN = SSL.com TLS ECC Root CA 2022
       2 s:C = US, O = SSL Corporation, CN = SSL.com TLS ECC Root CA 2022
         i:C = US, O = SecureTrust Corporation, CN = SecureTrust CA

   Trust the root (``SSL.com TLS ECC Root CA 2022``), not the server or the
   intermediate certificate: those are replaced every few months, the root stays
   valid until 2046. Take the root from a trusted CA store, not from the
   connection, for example the Mozilla store of the ``ca-certificates`` package
   of the Linux distribution:

   .. code-block:: console

      $ cp /usr/share/ca-certificates/mozilla/SSL.com_TLS_ECC_Root_CA_2022.crt \
          boards/<arch>/<chip>/<board>/src/etc/ssl/certs/sslcom-tls-ecc-root-ca-2022.pem

2. Add the file to the ROMFS of the board, in the board ``src/Makefile``:

   .. code-block:: makefile

      ifeq ($(CONFIG_ETC_ROMFS),y)
      RCSRCS = etc/init.d/rc.sysinit etc/init.d/rcS
      RCRAWS = etc/ssl/certs/ca.pem etc/ssl/certs/sslcom-tls-ecc-root-ca-2022.pem
      endif

   As a file of its own, the root is used only when ``--cacert`` names it:
   ``CONFIG_SYSTEM_CURL_CAFILE`` keeps its own CA list.

3. Enable in mbedTLS the algorithms of the chain. This chain uses ECDSA P-384 with
   SHA-384: ``CONFIG_MBEDTLS_ECP_DP_SECP384R1_ENABLED`` and
   ``CONFIG_MBEDTLS_SHA384_C``.

4. Build and flash the firmware, bring up the network, set the clock and send
   the request. ``-H`` asks for the JSON answer, and the quotes keep NSH from
   reading the ``&`` of the URL:

   .. code-block:: text

      nsh> date -s "Dec 22 16:19:36 2026"
      nsh> curl --cacert /etc/ssl/certs/sslcom-tls-ecc-root-ca-2022.pem -H accept:application/dns-json "https://1.1.1.1/dns-query?name=nuttx.apache.org&type=A"
      curl: TLSv1.3, TLS1-3-CHACHA20-POLY1305-SHA256, certificate verified
      {"Status":0,"TC":false,"RD":true,"RA":true,"AD":false,"CD":false,"Question":[{"name":"nuttx.apache.org","type":1}],"Answer":[{"name":"nuttx.apache.org","type":1,"TTL":1679,"data":"151.101.2.132"}]}curl: HTTP 200
      nsh> curl -H accept:application/dns-json "https://1.1.1.1/dns-query?name=nuttx.apache.org&type=A"
      curl: TLS handshake: -0x2700 X509 - Certificate verification failed, e.g. CRL, CA or signature check failed
      curl: certificate: The certificate is not correctly signed by the trusted CA
      curl: request failed: -5

   The second request uses the default ``CONFIG_SYSTEM_CURL_CAFILE``, which does
   not hold the SSL.com root, so ``curl`` refuses the server. The answer has no
   final newline, so the status line follows it on the same line. This output is
   from a GD32H779I-EVAL board with Wi-Fi through the ``esp_hosted`` driver.

Usage
=====

.. code-block:: text

   curl [options] <url> ...

Examples
========

Download a file and save it with ``-o`` (using the public ``httpbin.org``
HTTP test service):

.. code-block:: text

   nsh> curl -o /mnt/dl.json http://httpbin.org/json
   curl: HTTP 200
   nsh> curl -o /mnt/img.png http://httpbin.org/image/png
   curl: HTTP 200
   nsh> ls -l /mnt/img.png
    -rw-rw-rw-        8090 /mnt/img.png

Send a JSON body with POST (``-d`` selects ``POST`` automatically, ``-H`` sets
the content type). ``httpbin.org/post`` echoes back what it received:

.. code-block:: text

   nsh> curl -H Content-Type:application/json -d '{"temp":25.3,"hum":60}' http://httpbin.org/post
   {
     "data": "{\"temp\":25.3,\"hum\":60}",
     "headers": {
       "Content-Type": "application/json",
       "Host": "httpbin.org"
     },
     "json": {
       "hum": 60,
       "temp": 25.3
     },
     "url": "http://httpbin.org/post"
   }
   curl: HTTP 200

Select a different method with ``-X``:

.. code-block:: text

   nsh> curl -X PUT -d '{"x":1}' http://httpbin.org/put
   curl: HTTP 200

Upload a file with multipart/form-data (``-F name=@file``) and download it
back with ``-o``:

.. code-block:: text

   nsh> curl -F file=@/mnt/nuttx_logo.png "http://192.168.1.10:8000/upload?version=logo1"
   {"filename":"nuttx_logo.png","sha256":"ca278dcb...","size_bytes":40343}curl: HTTP 201
   nsh> curl -o /mnt/logo_back.png http://192.168.1.10:8000/download/logo1/nuttx_logo.png
   curl: HTTP 200

.. note::

   The webclient transfer buffer is small and the request has a short timeout,
   so prefer small files (a few KB up to ~100 KB), or raise
   ``CONFIG_SYSTEM_CURL_BUFFERSIZE``.

See Also
========

- `curl manual page <https://curl.se/docs/manpage.html>`_
