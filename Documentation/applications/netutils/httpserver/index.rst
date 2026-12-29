==========================
``httpserver`` HTTP server
==========================

``httpserver`` is a small HTTP/1.1 server library. The application gives it a
constant table of resources:

- **Static** resources are constant data, such as the files of a web page. The
  server sends them from where they are, usually the flash, with no copy in RAM.
  They can be compressed with gzip when the firmware is built.
- **Dynamic** resources are callbacks. They receive the body of a request in
  parts and give the response in parts, so its size is not limited by the RAM.

One thread serves all the clients, and all the memory is allocated when the
server starts, except the one of TLS.

See :doc:`/applications/examples/httpserver/index` for a complete application.

Configuration
=============

- ``CONFIG_NETUTILS_HTTPSERVER``: Build the library. It needs
  ``CONFIG_NET_IPv4`` and ``CONFIG_NET_SOCKOPTS``. The server does not use IPv6.
- ``CONFIG_NETUTILS_HTTPSERVER_NCONN``: The number of clients served at the same
  time. Others wait.
- ``CONFIG_NETUTILS_HTTPSERVER_BUFSIZE``: The size of the buffer of each
  connection. It limits the length of the URL and the memory that a callback
  gets for its response.
- ``CONFIG_NETUTILS_HTTPSERVER_TIMEOUT``: The time to wait for a client, in
  seconds.
- ``CONFIG_NETUTILS_HTTPSERVER_FS``: ``HTTP_FS()``. See `Files`_.
- ``CONFIG_NETUTILS_HTTPSERVER_MULTIPART``: Read forms with files. See `Forms`_.
- ``CONFIG_NETUTILS_HTTPSERVER_WEBSOCKET``: ``HTTP_WEBSOCKET()``. See
  `WebSocket`_.
- ``CONFIG_NETUTILS_HTTPSERVER_TLS``: See `HTTPS`_.
- ``CONFIG_NETUTILS_HTTPSERVER_TLS_NCONN``: As ``NCONN``, for a server with TLS.

A browser opens up to 6 connections at the same time. Set
``CONFIG_NET_TCP_PREALLOC_CONNS`` to 16 for it. When few connections are free,
the network drops the oldest one that is not established yet, and the browser
sees a reset.

The table of resources
======================

.. code-block:: c

   #include "netutils/http_server.h"

   static const struct http_resource_s g_resources[] =
   {
     HTTP_STATIC("/", g_index_html, "text/html", "gzip"),
     HTTP_DYNAMIC("/api/led", HTTP_GET | HTTP_PUT, led_handler, NULL),
     HTTP_FS("/files/*", "/mnt")
   };

   static const struct http_server_config_s g_config =
   {
     .resources  = g_resources,
     .nresources = nitems(g_resources),
     .port       = 80
   };

The first entry that matches the path is used. A path that ends with ``*``
matches all the paths that start with what is before it, and a handler gets the
rest of the path, decoded, in ``request->name``. ``HEAD`` is answered as
``GET``, without the body.

The files of a web page
=======================

The files of a page stay in the source tree as they are. The build compresses
them and puts them in the firmware, and the table of resources says what the
server does with each path:

.. figure:: web_page.svg
   :align: center
   :width: 100%
   :alt: The build runs tools/mkfsdata.py to compress index.html into
         index.html.gz.inc, which the application includes in an array. The
         table of resources has that array in an HTTP_STATIC() entry and a
         function in an HTTP_DYNAMIC() entry. At run time http_server_poll()
         sends the array with no callback, and calls the function for the
         events of a dynamic resource.

   From a file in ``pages/`` to the browser, and a request that calls the
   application.

#. The build converts each file to a list of bytes, with
   :doc:`/components/tools/mkfsdata-py`.
#. The application includes the list in an array, and gives the array to
   ``HTTP_STATIC()``:

   .. code-block:: c

      static const unsigned char g_index_html[] =
      {
      #include "index.html.gz.inc"
      };

#. The server sends the array. No code of the application runs, and the browser
   decompresses it.

To change a page, edit the file and build again. A new file needs its name in the
build, its array and its entry in the table.

With CMake
----------

.. code-block:: cmake

   nuttx_add_application(NAME hello SRCS hello_main.c
                         INCLUDE_DIRECTORIES ${CMAKE_CURRENT_BINARY_DIR})

   foreach(page index.html app.js)
     nuttx_generate_inc_file(hello pages/${page}
                             ${CMAKE_CURRENT_BINARY_DIR}/${page}.gz.inc --gzip)
   endforeach()

``nuttx_generate_inc_file(<application> <source> <output> [--gzip])`` is in
``apps/cmake``:

- ``application``: The ``NAME`` given to ``nuttx_add_application()``, which must
  be called before.
- ``source``: The file to convert.
- ``output``: The file to generate. Its directory must be in the
  ``INCLUDE_DIRECTORIES`` of the application.
- ``--gzip``: Compress the file.

With Make
---------

.. code-block:: make

   PAGEINCS = index.html.gz.inc app.js.gz.inc

   %.gz.inc: pages/% $(TOPDIR)/tools/mkfsdata.py
	$(Q) python3 $(TOPDIR)/tools/mkfsdata.py --inc $< -o $@ --gzip

   context:: $(PAGEINCS)

   distclean::
	$(call DELFILE, $(PAGEINCS))

.. note::

   The server does not read ``Accept-Encoding``. A resource compressed with gzip
   is always sent compressed. All browsers accept it; use ``curl --compressed``.

Running the server
==================

.. code-block:: c

   struct http_server_s *server;
   int ret;

   ret = http_server_open(&g_config, &server);
   while (ret >= 0)
     {
       ret = http_server_poll(server, -1);
     }

``http_server_poll()`` returns after some work or after the timeout, so the same
thread can do other things. Always call it, and ``http_server_close()``, from the
same thread.

Handlers
========

A handler is the callback of a dynamic resource. This one gives the state of a
LED, and sets it with ``PUT /api/led?on=1``:

.. code-block:: c

   static int led_handler(struct http_request_s *request,
                          enum http_event_e event,
                          struct http_response_s *response)
   {
     if (event == HTTP_EVENT_FINAL)
       {
         if (request->method == HTTP_PUT)
           {
             g_led = strcmp(request->query, "on=1") == 0;
           }

         response->type = "application/json";
         response->body = response->buffer;
         response->len  = snprintf(response->buffer, response->buflen,
                                   "{\"on\":%d}", g_led);
       }

     return 0;
   }

A handler is called with these events:

- ``HTTP_EVENT_MORE``: A part of the body of the request, in ``request->data``.
- ``HTTP_EVENT_FINAL``: The last part of the body, which can be empty. The
  handler fills the response. If it sets ``response->more``, it is called again
  for the next part. If the length of all the parts is known, set it in
  ``response->total``, so that the client gets it too.
- ``HTTP_EVENT_COMPLETE``: The response was sent.
- ``HTTP_EVENT_ABORTED``: The connection was closed, or the handler failed.

After the first call for a request, the last one is always ``COMPLETE`` or
``ABORTED``. This is the place to free what the handler keeps in
``request->priv``. Many requests to the same resource can be in progress: keep
their state there and not in static variables.

A positive return value, 400 or larger, refuses the request with that status at
any time. A negated errno value gives the status 500.

A request with a body needs ``Content-Length``, as browsers and ``curl`` send. A body
with ``Transfer-Encoding: chunked`` is refused with the status 501.

While a handler runs, the other clients wait.

A signal that interrupts a ``send()`` closes the connection. If the application
uses signals, block them with ``sigprocmask()`` and set ``waitmask`` in the
configuration of the server: it is the signal mask while the server waits, as in
``ppoll()``.

Files
=====

With ``CONFIG_NETUTILS_HTTPSERVER_FS``, ``HTTP_FS()`` sends the files of a
directory. A name that has a ``..`` in its path is never found, and neither are
directories and devices. For a path that ends with ``/``, the file is
``index.html``.

A file is read and sent in parts of the size of the memory of a handler, so its
size does not matter for the RAM. Without ``CONFIG_NET_TCP_WRITE_BUFFERS`` the
server waits for the client after each part, so a larger
``CONFIG_NETUTILS_HTTPSERVER_BUFSIZE``, such as 1716, makes the downloads faster.

To receive a file, use a handler with ``HTTP_PUT``: the body is the file. Write
each part when it comes. Some errors, such as no space, only appear in the
``close()``. Do not use ``request->name`` as a path before checking that it has no
``/`` and is not ``..``. The example has such a handler.

Forms
=====

An HTML form with a file, or ``curl -F``, sends a body of the type
``multipart/form-data``. ``CONFIG_NETUTILS_HTTPSERVER_MULTIPART`` adds functions
to read it, also in parts:

.. code-block:: c

   #include "netutils/http_multipart.h"

   const char *data = request->data;
   const char *end = data + request->len;
   enum http_multipart_e type;

   do
     {
       type = http_multipart_read(form, &data, end);
       switch (type)
         {
           case HTTP_MULTIPART_PART:    /* form->name, form->filename */
           case HTTP_MULTIPART_DATA:    /* form->data, form->len */
           case HTTP_MULTIPART_PARTEND:
           case HTTP_MULTIPART_END:
           case HTTP_MULTIPART_ERROR:
             ...
         }
     }
   while (type != HTTP_MULTIPART_NONE && type != HTTP_MULTIPART_ERROR);

Call ``http_multipart_init()`` once before that, with memory for the names, such
as 256 bytes. If the body ends before ``HTTP_MULTIPART_END``, it is not complete.

.. warning::

   A browser sends a form to a device for the page of any other site. It does not
   do that with ``PUT``. If a form changes something, check the user or the
   ``Origin`` header.

WebSocket
=========

With ``CONFIG_NETUTILS_HTTPSERVER_WEBSOCKET``, a page can keep a connection open
and exchange messages with the application at any time (RFC 6455):

.. code-block:: c

   HTTP_WEBSOCKET("/ws", ws_handler, NULL)

The handler has the same type as the one of a request, and gets these events:

- ``HTTP_EVENT_OPEN``: A client wants to connect. A status such as 503 refuses
  it. The handler can set ``request->fd`` to a file, such as a pipe or a
  terminal, for the server to poll.
- ``HTTP_EVENT_MORE`` and ``HTTP_EVENT_FINAL``: A part of a message, and its last
  part. ``request->text`` is its type. The server does not check that a text is
  valid UTF-8.
- ``HTTP_EVENT_READY``: There is something to read in ``request->fd``, or the
  handler set ``response->more`` before.
- ``HTTP_EVENT_COMPLETE``: The client closed the WebSocket.
- ``HTTP_EVENT_ABORTED``: It ended in any other way.

In ``MORE``, ``FINAL`` and ``READY`` the handler can send one message, with
``response->body``, ``len`` and ``text``. To send more, it sets
``response->more`` and gets ``READY`` when the client can receive the next one. A
return value of 1000 or larger closes the WebSocket with that code. At the end of
``request->fd`` the handler must close it in this way, or the event repeats.

Another thread has data for the client? Write it to a pipe, and give the other
end of the pipe in ``request->fd``.

The server answers the pings of the client. It also sends one after
``CONFIG_NETUTILS_HTTPSERVER_TIMEOUT`` seconds without data, and closes the
WebSocket if there is no answer in the same time. Each WebSocket keeps one of the
``CONFIG_NETUTILS_HTTPSERVER_NCONN`` connections while it is open.

A browser lets the pages of any site open a WebSocket to a device. The server
accepts only the ones whose ``Origin`` header has the same host as the request,
and programs that send no ``Origin``.

HTTPS
=====

With ``CONFIG_NETUTILS_HTTPSERVER_TLS``, a server can use TLS, with mbedTLS
(``CONFIG_CRYPTO_MBEDTLS``). Give it a certificate and its private key:

.. code-block:: c

   static const struct http_tls_config_s g_tls =
   {
     .cert    = g_cert,
     .certlen = sizeof(g_cert),
     .key     = g_key,
     .keylen  = sizeof(g_key)
   };

   static const struct http_server_config_s g_config =
   {
     ...
     .port    = 443,
     .tls     = &g_tls
   };

Both are in DER or in PEM. In PEM, the length includes the null character at the
end. They must stay in memory until ``http_server_close()``. ``http_server_open()``
returns ``-EINVAL`` if one of them is not valid, or if the key is not the one of
the certificate.

The resources and the handlers are the same, and so is a WebSocket. Without
``tls`` in its configuration, a server uses HTTP. To have both, open two servers,
each one in its thread.

- **Memory**: The TLS of a client takes about 5 KiB of the heap, plus
  ``CONFIG_MBEDTLS_SSL_IN_CONTENT_LEN`` and ``CONFIG_MBEDTLS_SSL_OUT_CONTENT_LEN``,
  while it is connected. 2048 is enough for the output. A browser sends data in
  records of up to 16 KiB, and a longer one than the input closes the connection,
  so reduce the input only if the clients just read pages. The thread needs more
  stack too: start with 8 KiB.
- **Connections**: ``CONFIG_NETUTILS_HTTPSERVER_TLS_NCONN`` is the number of
  clients, which are fewer because of the memory.
- **Time**: The other clients wait during each step of the start of a connection,
  and the operations with the key are slow without hardware for them. Use a key of
  the type EC P-256, which is much faster than RSA. With
  ``CONFIG_MBEDTLS_SSL_SESSION_TICKETS`` and ``CONFIG_MBEDTLS_SSL_TICKET_C``, a
  client that comes back does not repeat these operations.
- **Random numbers**: TLS is not safe if someone can guess them. Use a hardware
  generator, with ``CONFIG_MBEDTLS_ENTROPY_HARDWARE_ALT``, or a ``/dev/urandom``
  with good entropy. The option is not available with the simple generators
  ``CONFIG_DEV_URANDOM_XORSHIFT128`` and ``CONFIG_DEV_URANDOM_CONGRUENTIAL``.

Security
========

Without TLS the server does not encrypt the connection. TLS does not check who the
client is. For that, set the callback
``header`` of the configuration: it receives each header of a request, and its
return value, such as 401, refuses the request before the resource is used.

API reference
=============

The functions are declared in ``netutils/http_server.h``.

.. c:function:: int http_server_open(const struct http_server_config_s *config, struct http_server_s **server)

   Create a server and start to listen. ``config``, and all that it points to,
   must stay valid until ``http_server_close()``.

   :return: 0 on success or a negated errno value.

.. c:function:: int http_server_port(struct http_server_s *server)

   Get the port of the server. It is useful when the port of the configuration is
   0, which means any free port.

   :return: The port or a negated errno value.

.. c:function:: int http_server_poll(struct http_server_s *server, int timeout)

   Wait for the clients, for up to ``timeout`` milliseconds or, if it is -1, with
   no limit, and serve them.

   :return: 0 on success or a negated errno value.

.. c:function:: void http_server_close(struct http_server_s *server)

   Close the connections and free the server.

.. c:function:: int http_fs_handler(struct http_request_s *request, enum http_event_e event, struct http_response_s *response)

   The handler of ``HTTP_FS()``. A handler of the application can call it, for
   example to change the headers of the response. ``request->arg`` is the
   directory.

Entries of the table of resources:

.. list-table::
   :widths: 50 50
   :header-rows: 1

   * - Macro
     - Resource
   * - ``HTTP_STATIC(path, data, type, encoding)``
     - An array. ``encoding`` is ``"gzip"`` or ``NULL``.
   * - ``HTTP_DYNAMIC(path, methods, handler, arg)``
     - A handler. ``methods`` has ``HTTP_GET``, ``HTTP_POST``, ``HTTP_PUT`` and
       ``HTTP_DELETE``.
   * - ``HTTP_FS(path, directory)``
     - The files of a directory. The path must end with ``*``.
   * - ``HTTP_WEBSOCKET(path, handler, arg)``
     - A WebSocket.

``struct http_server_config_s``:

- ``resources`` and ``nresources``: The table.
- ``port``: The port, in host byte order.
- ``tls``: The certificate and the key, or ``NULL`` for a server without TLS.
- ``header``: A callback for each header of a request, and then for ``NULL``. See
  `Security`_.
- ``waitmask``: The signal mask while the server waits. See `Handlers`_.

``struct http_request_s``, which a handler receives:

- ``path``: The decoded path, without the query.
- ``name``: What the ``*`` of the resource matched, or ``""``.
- ``query``: What is after the ``?``, not decoded, or ``""``.
- ``data`` and ``len``: This part of the body.
- ``total``: The length of the whole body.
- ``method``: ``HTTP_GET``, ``HTTP_POST``, ``HTTP_PUT`` or ``HTTP_DELETE``.
- ``text``: The type of a message of a WebSocket: text or binary.
- ``arg``: The value from the table of resources.
- ``priv`` and ``fd``: For the handler to keep its state. They are ``NULL`` and -1
  in a new request.

``struct http_response_s``, which a handler fills:

- ``status``: The HTTP status. It is 200 by default.
- ``type``: The type of the content, or ``NULL``.
- ``headers``: Other headers, each one with its CR LF, or ``NULL``.
- ``body`` and ``len``: This part of the response. It must stay valid until the
  next event of the same request, so it cannot be a local variable.
- ``more``: There is another part after this one.
- ``total``: With the first of many parts, the length of all of them, or 0 if it
  is not known.
- ``text``: The type of a message of a WebSocket: text or binary.
- ``buffer`` and ``buflen``: Memory that the handler can use for ``body``.

Forms, in ``netutils/http_multipart.h``:

.. c:function:: void http_multipart_init(struct http_multipart_s *form, char *buffer, uint16_t size)

   Prepare to read a form. ``buffer`` keeps the boundary and the names, and is in
   use until the end of the form. With 256 bytes, there are at least 120 for the
   names.

.. c:function:: enum http_multipart_e http_multipart_read(struct http_multipart_s *form, const char **data, const char *end)

   Read up to the next thing in the form. Call it until it returns
   ``HTTP_MULTIPART_NONE``, with each part of the body.

   :param data: The received data. On return, what was not read.
   :param end: The end of the received data.
   :return: What it found:

      - ``HTTP_MULTIPART_NONE``: Nothing else. It needs more data.
      - ``HTTP_MULTIPART_PART``: The start of a part. ``form->name`` is the name of
        the field and ``form->filename`` the one of the file, or ``NULL``. Both
        come from the client: do not use them as a path before checking them.
      - ``HTTP_MULTIPART_DATA``: Data of the part, in ``form->data`` and
        ``form->len``.
      - ``HTTP_MULTIPART_PARTEND``: The end of the part.
      - ``HTTP_MULTIPART_END``: The end of the form.
      - ``HTTP_MULTIPART_ERROR``: The form is not valid, or a name does not fit in
        the buffer. Do not read more of it.

Tests
=====

``cmocka_net_http`` tests the library over the loopback interface. See
:doc:`/applications/testing/nettest/index`.
