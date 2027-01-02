=============================
``webclient`` HTTP Web Client
=============================

Overview
========

``webclient`` is an HTTP/1.0 and HTTP/1.1 client library. It gives the data of
an answer to a callback of the application, so a file of any size needs only a
small buffer.

It has two users:

- The ``wget`` command of the NuttShell (NSH), and other programs such as
  :doc:`curl </applications/system/curl/index>`.
- Your application, with the functions of ``netutils/webclient.h``.

It supports:

- Requests with any method, with headers and with a body.
- Redirections.
- Answers with a length, in chunks, or that end when the server closes the
  connection.
- ``https``, with a TLS implementation that the application gives.
- An HTTP proxy, and tunnels through it.
- Requests that do not block, for ``poll()``.
- IPv4 and IPv6.

Each request uses its own connection.

Implementations
===============

There are two implementations with the same functions, the same structures and
the same header file. The source of an application does not depend on the
choice:

.. list-table::
   :widths: 40 60
   :header-rows: 1

   * - Option
     - Implementation
   * - ``CONFIG_NETUTILS_WEBCLIENT_NG``
     - ``netutils/webclient_ng``, the default. It has several files with small
       functions. One parser reads all of the answer. The parser has no sockets
       and allocates no memory, so that unit tests can run it alone.
   * - ``CONFIG_NETUTILS_WEBCLIENT_UIP``
     - ``netutils/webclient``, the client that began with the one of uIP. It is
       deprecated. It is still here for applications that depend on a difference
       between the two.

This page describes ``webclient_ng``. See `Behavior`_ for what an application
can rely on.

Configuration
=============

The options are in the menu ``Application Configuration -> Network Utilities ->
Web client``. The client needs ``CONFIG_NET_TCP``. It selects
``CONFIG_LIBC_NETDB``, ``CONFIG_NET_SOCKOPTS`` and
``CONFIG_NETUTILS_WEBCOMMON`` (:doc:`/applications/netutils/webcommon/index`).
To use names of servers and not only addresses, enable
``CONFIG_NETDB_DNSCLIENT`` too.

These options are for both implementations:

.. list-table::
   :widths: 35 15 50
   :header-rows: 1

   * - Option
     - Default
     - Description
   * - ``CONFIG_NETUTILS_WEBCLIENT``
     - ``n``
     - Enables the web client.
   * - ``CONFIG_NSH_WGET_USERAGENT``
     - ``NuttX/6.xx.x ...``
     - The ``User-Agent`` header of each request, not only of the ones of NSH.
   * - ``CONFIG_WEBCLIENT_TIMEOUT``
     - ``10``
     - The default of ``timeout_sec``, in seconds. 0 means no timeout.
   * - ``CONFIG_WEBCLIENT_MAXHTTPLINE``
     - ``200``
     - The size of the buffer for one header line of an answer.
   * - ``CONFIG_WEBCLIENT_MAXREDIRECT``
     - ``50``
     - How many redirections a request follows. 0 leaves out the code for them.
   * - ``CONFIG_WEBCLIENT_MAXHOSTNAME``
     - ``40``
     - The size of the buffer for the name of a server.
   * - ``CONFIG_WEBCLIENT_MAXFILENAME``
     - ``100``
     - The size of the buffer for the path of a URL, with the query.
   * - ``CONFIG_WEBCLIENT_MAXMIMESIZE``
     - ``32``
     - ``webclient_ng`` does not use this option.

These options are only for ``webclient_ng``. If one of the last four is off, its
code is left out, and a request that needs it fails with ``ENOTSUP``:

.. list-table::
   :widths: 35 15 50
   :header-rows: 1

   * - Option
     - Default
     - Description
   * - ``CONFIG_WEBCLIENT_MAXHEADERS``
     - ``65536``
     - The most bytes that the header of an answer can have, with all its lines.
       It does not change how much memory a request needs. 0 means no limit.
   * - ``CONFIG_WEBCLIENT_TLS``
     - see right
     - ``https``. It is on by default if ``CONFIG_CRYPTO_MBEDTLS`` or
       ``CONFIG_CRYPTO_WOLFSSL`` is on. Set it if your TLS library is not a part
       of ``nuttx-apps``.
   * - ``CONFIG_WEBCLIENT_PROXY``
     - ``y``
     - Requests and tunnels through an HTTP proxy.
   * - ``CONFIG_WEBCLIENT_NONBLOCKING``
     - ``y``
     - Requests that do not block.
   * - ``CONFIG_WEBCLIENT_UPLOAD``
     - ``y``
     - Requests with a body.

NSH ``wget``
============

NSH has the ``wget`` command if ``CONFIG_NET_TCP`` is on and
``CONFIG_NSH_DISABLE_WGET`` is off. The command needs
``CONFIG_NETUTILS_WEBCLIENT``.

.. code-block:: console

   wget [-o <local-path>] <url>

It writes the file to ``<local-path>``. Without ``-o``, it writes to the current
directory, and the name of the file is the last part of the URL:

.. code-block:: console

   nsh> cd /tmp
   nsh> wget http://192.168.1.50:8080/config.json
   nsh> cat config.json
   nsh> wget -o /tmp/other.json http://192.168.1.50:8080/config.json

The command supports only ``http``. For ``https``, use :doc:`curl
</applications/system/curl/index>`. It does not look at the HTTP status: after
an error such as 404, the file has the error page of the server.

``CONFIG_NSH_WGET_BUFF_SIZE`` is the size of its buffer, 512 bytes by default.

C API
=====

The functions are in ``netutils/webclient.h``. The comments there describe each
parameter.

Simple requests
---------------

.. code-block:: c

   int wget(FAR const char *url, FAR char *buffer, int buflen,
            wget_callback_t callback, FAR void *arg);

   int wget_post(FAR const char *url, FAR const char *posts, FAR char *buffer,
                 int buflen, wget_callback_t callback, FAR void *arg);

``wget()`` gets a file. ``wget_post()`` sends the form data in ``posts``. They
call ``callback`` for each part of the answer. They return 0, or -1 and set
``errno``.

They do not tell the HTTP status, and their callback cannot stop the request.
Use ``webclient_perform()`` if you need this.

Requests with a context
-----------------------

.. code-block:: c

   void webclient_set_defaults(FAR struct webclient_context *ctx);
   int webclient_perform(FAR struct webclient_context *ctx);
   void webclient_abort(FAR struct webclient_context *ctx);

1. Call ``webclient_set_defaults()``.
2. Set the members of the context that you need.
3. Call ``webclient_perform()``. It returns 0, or a negated ``errno`` value.
4. Look at ``http_status``.

An answer with an HTTP error, such as 404 or 500, is a complete answer:
``webclient_perform()`` returns 0, and the sink callback gets the error page.
Only ``http_status`` tells the difference. It is already set when the sink
callback runs.

To use the context again, start with ``webclient_set_defaults()`` again.

.. list-table::
   :widths: 35 65
   :header-rows: 1

   * - Member
     - Description
   * - ``url``
     - The URL.
   * - ``method``
     - The method. The default is ``"GET"``.
   * - ``protocol_version``
     - HTTP/1.0, the default, or HTTP/1.1.
   * - ``headers``, ``nheaders``
     - More headers, such as ``"Accept: text/plain"``, without an end of line.
   * - ``buffer``, ``buflen``
     - The buffer for the request and for the data of the answer. The request
       line and all headers of the request must fit in it.
   * - ``sink_callback``, ``sink_callback_arg``
     - Gets the data of the answer. If it returns a negated ``errno`` value, the
       request ends with this error.
   * - ``header_callback``, ``header_callback_arg``
     - Gets each header line of the answer.
   * - ``flags``
     - ``WEBCLIENT_FLAG_NO_REDIRECT``: do not follow a redirection, give it to
       the application as the answer. ``WEBCLIENT_FLAG_ALL_HEADERS``:
       ``header_callback`` also gets the status line and the empty line after
       the headers. See `Behavior`_. The other flags are below.
   * - ``timeout_sec``
     - The timeout for each operation that waits.
   * - ``http_status``
     - Result: the HTTP status.
   * - ``http_reason``, ``http_reason_len``
     - Result: a buffer for the text after the status, or ``NULL``.

All data of the context must stay until the request is complete, or aborted.
Only the URL is not used any more after the first call of
``webclient_perform()``.

This example writes a file. It is an error if the status is not 200:

.. code-block:: c

   #include <errno.h>
   #include <fcntl.h>
   #include <unistd.h>

   #include <netutils/webclient.h>

   struct download_s
   {
     struct webclient_context ctx;
     int fd;
   };

   static int download_sink(FAR char **buffer, int offset, int datend,
                            FAR int *buflen, FAR void *arg)
   {
     FAR struct download_s *dl = arg;

     if (dl->ctx.http_status != 200)
       {
         return -ENOENT;
       }

     while (offset < datend)
       {
         ssize_t n = write(dl->fd, *buffer + offset, datend - offset);

         if (n < 0)
           {
             if (errno == EINTR)
               {
                 continue;
               }

             return -errno;
           }

         offset += n;
       }

     return 0;
   }

   int download(FAR const char *url, FAR const char *path)
   {
     struct download_s dl;
     char buffer[512];
     int ret;

     dl.fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
     if (dl.fd < 0)
       {
         return -errno;
       }

     webclient_set_defaults(&dl.ctx);
     dl.ctx.url = url;
     dl.ctx.buffer = buffer;
     dl.ctx.buflen = sizeof(buffer);
     dl.ctx.sink_callback = download_sink;
     dl.ctx.sink_callback_arg = &dl;

     ret = webclient_perform(&dl.ctx);
     if (ret == 0 && dl.ctx.http_status != 200)
       {
         /* An error without a body: the callback was not called */

         ret = -ENOENT;
       }

     if (close(dl.fd) < 0 && ret == 0)
       {
         ret = -errno;
       }

     return ret;
   }

Send data
---------

.. code-block:: c

   void webclient_set_static_body(FAR struct webclient_context *ctx,
                                  FAR const void *body,
                                  size_t bodylen);

Use this function if all of the body is in memory. The client writes the
``Content-Length`` header:

.. code-block:: c

   #include <string.h>

   #include <netutils/webclient.h>

   int post_json(FAR const char *url, FAR const char *json)
   {
     static const char * const headers[] =
     {
       "Content-Type: application/json"
     };

     struct webclient_context ctx;
     char buffer[512];
     int ret;

     webclient_set_defaults(&ctx);
     ctx.url = url;
     ctx.method = "POST";
     ctx.headers = headers;
     ctx.nheaders = 1;
     ctx.buffer = buffer;
     ctx.buflen = sizeof(buffer);
     webclient_set_static_body(&ctx, json, strlen(json));

     ret = webclient_perform(&ctx);
     return ret < 0 ? ret : (int)ctx.http_status;
   }

To give the body in parts, set ``bodylen`` and ``body_callback``. The client
calls it until it has ``bodylen`` bytes. After a redirection it begins again:
if the callback cannot give the data again, the request fails.

Requests that do not block
--------------------------

.. code-block:: c

   int webclient_get_poll_info(FAR struct webclient_context *ctx,
                               FAR struct webclient_poll_info *info);

With the flag ``WEBCLIENT_FLAG_NON_BLOCKING``, ``webclient_perform()`` returns
``-EAGAIN`` when it has to wait. ``webclient_get_poll_info()`` tells for what.
Then call ``webclient_perform()`` again, or ``webclient_abort()`` to stop:

.. code-block:: c

   #include <errno.h>
   #include <poll.h>

   #include <netutils/webclient.h>

   int perform_with_poll(FAR struct webclient_context *ctx, int timeout_ms)
   {
     struct webclient_poll_info info;
     struct pollfd pfd;
     int ret;

     ctx->flags |= WEBCLIENT_FLAG_NON_BLOCKING;
     while ((ret = webclient_perform(ctx)) == -EAGAIN)
       {
         ret = webclient_get_poll_info(ctx, &info);
         if (ret == 0)
           {
             pfd.fd = info.fd;
             pfd.events = 0;
             if ((info.flags & WEBCLIENT_POLL_INFO_WANT_READ) != 0)
               {
                 pfd.events |= POLLIN;
               }

             if ((info.flags & WEBCLIENT_POLL_INFO_WANT_WRITE) != 0)
               {
                 pfd.events |= POLLOUT;
               }

             /* An application can wait for its other files here too */

             ret = poll(&pfd, 1, timeout_ms);
             ret = ret < 0 ? -errno : ret == 0 ? -ETIMEDOUT : 0;
           }

         if (ret < 0)
           {
             webclient_abort(ctx);
             return ret;
           }
       }

     return ret;
   }

- The timeout belongs to the application. The client does not use
  ``timeout_sec``.
- The search for the address of a server still blocks.
- A callback can return ``-EAGAIN`` if it needs more time. The next call gives
  it the same data again. The flags of ``webclient_get_poll_info()`` are 0 then:
  there is nothing to wait for at the connection.

HTTPS
-----

The client has no TLS of its own. For ``https``, set ``tls_ops`` to your
implementation of ``struct webclient_tls_ops``, and ``tls_ctx`` to its data. The
implementation makes the connection, and it must check the certificate of the
server. ``system/curl/curl_tls.c`` is an example for Mbed TLS.

Proxies and tunnels
-------------------

Set ``proxy`` to the URL of an HTTP proxy, such as
``"http://192.168.1.1:3128"``.

- ``http``: the proxy gets the request, with ``headers`` and ``proxy_headers``.
- ``https``: the client asks the proxy for a tunnel, and begins TLS in it with
  the ``init_connection`` method of ``tls_ops``. The proxy gets only
  ``proxy_headers``, and the server gets only ``headers``. An implementation
  that needs several calls for this handshake is not supported.

With the flag ``WEBCLIENT_FLAG_TUNNEL`` and the method ``"CONNECT"``, the
application gets the tunnel itself. Set ``tunnel_target_host`` and
``tunnel_target_port`` in place of ``url``. After a success with a status of
2xx, ``webclient_get_tunnel()`` gives the connection. Use it with
``webclient_conn_send()`` and ``webclient_conn_recv()``, and end it with
``webclient_conn_close()`` and ``webclient_conn_free()``.

Behavior
========

This is what an application can rely on with ``webclient_ng``.

End of the answer
  The end of the body ends the request, also if the server leaves the connection
  open. An answer to ``HEAD``, and an answer with the status 204 or 304, has no
  body. If the length of an answer is not clear (RFC 9112), this is an error.

Redirections
  After 303, the request becomes a ``GET`` without a body. The other
  redirections repeat the request. If a redirection leads to another server, the
  client does not send the headers ``Authorization``, ``Cookie`` and
  ``Proxy-Authorization`` of the application. The sink callback does not get the
  body of a redirection.

  With ``WEBCLIENT_FLAG_ALL_HEADERS`` and a ``header_callback``, the application
  decides about the next request: the callback can change ``method``,
  ``nheaders``, ``bodylen`` and ``tls_ctx`` when it gets the status line or the
  empty line. The client does not change the request to ``GET`` after 303 then.

Request
  ``Host`` has the port if it is not the default one of the scheme. ``POST``,
  ``PUT`` and ``PATCH`` without a body send ``Content-Length: 0``, if
  ``CONFIG_WEBCLIENT_UPLOAD`` is on.

URL
  The fragment is not sent. A space in the path is encoded. A user name or a
  control character is an error.

  An IPv6 address is in brackets, for example ``http://[fc00::2]:8080/``. It
  needs ``CONFIG_NET_IPv6``. A zone, such as ``%25eth0``, is an error. The
  methods ``connect`` and ``init_connection`` of a TLS implementation get the
  address without the brackets.

Names with several addresses
  Without TLS, the client uses the first IPv4 address of a name. If there is
  none, or no connection to it, it uses the first IPv6 address. Each of the two
  connections can take ``timeout_sec``. If both fail, the error is the one of
  IPv4. With TLS, the TLS implementation selects the address.

Timeout
  ``timeout_sec`` is for each operation: connect, send and receive. It is not
  for the complete request. Signals do not make it longer.

Buffer
  The sink callback can change the buffer only if the request is HTTP/1.0 and
  the answer has no chunks.

Errors
------

``webclient_perform()`` can return these values. The errors of the socket
functions, of the TLS implementation and of the callbacks come in addition.

.. list-table::
   :widths: 25 75
   :header-rows: 1

   * - Value
     - Reason
   * - ``-E2BIG``
     - The URL, the request or the header of the answer is longer than its
       buffer or its limit. See ``buflen`` and the options above.
   * - ``-EAGAIN``
     - No data in the timeout. With ``WEBCLIENT_FLAG_NON_BLOCKING``: call again.
   * - ``-ECONNABORTED``
     - The answer is not HTTP/1.0 or HTTP/1.1, or the connection ended before
       the end of the header or of the chunks.
   * - ``-EHOSTUNREACH``
     - There is no address for the name of the server.
   * - ``-EINVAL``
     - The URL is not correct, a number in the answer is not a number, or the
       callback changed the buffer when this is not possible.
   * - ``-EIO``
     - ``body_callback`` gave no data before the end of the body, or the proxy
       refused the tunnel for ``https``.
   * - ``-ELOOP``
     - More redirections than ``CONFIG_WEBCLIENT_MAXREDIRECT``.
   * - ``-ENOTSUP``
     - The scheme is not supported, ``tls_ops`` is not set, or the option for a
       part of the client is off.
   * - ``-EPERM``
     - The proxy asks for a password (407) for the tunnel for ``https``.
   * - ``-EPROTO``
     - The answer does not follow RFC 9112, or its body is shorter than its
       length.
   * - ``-ERANGE``
     - A number in the answer is too large.
   * - ``-ETIMEDOUT``
     - No connection in the timeout.

Tests
=====

:doc:`cmocka_webclient </applications/testing/webclient/index>` tests
``webclient_ng``.
