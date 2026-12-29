==================================
``webcommon`` Common code for HTTP
==================================

``webcommon`` has the small functions that the HTTP client and the HTTP server
share: :doc:`/applications/netutils/webclient/index`,
:doc:`/applications/netutils/httpserver/index` and the ``curl`` command. It does
not open sockets and does not allocate memory.

Configuration
=============

``CONFIG_NETUTILS_WEBCOMMON`` has no prompt.
``CONFIG_NETUTILS_WEBCLIENT`` and ``CONFIG_NETUTILS_HTTPSERVER`` select it. An
application that uses these functions on its own must select it too.

Functions
=========

They are declared in ``netutils/webcommon.h``.

.. c:function:: void webcommon_line_init(struct webcommon_line_s *line, char *buffer, size_t size)

   Prepare to read lines into ``buffer``. A line can have up to ``size - 1``
   characters.

.. c:function:: enum webcommon_line_e webcommon_getline(struct webcommon_line_s *line, const char **data, const char *end)

   Take characters from the received data up to the end of a line. The data can
   stop anywhere, and the next call goes on from there.

   :param data: The received data. On return, what is after the line.
   :param end: The end of the received data.
   :return: What it found:

      - ``WEBCOMMON_LINE_NONE``: There is no complete line yet.
      - ``WEBCOMMON_LINE_CRLF``: A line that ended with CR LF.
      - ``WEBCOMMON_LINE_LF``: A line that ended with LF only. A server must
        refuse it, and a client can accept it.
      - ``WEBCOMMON_LINE_TRUNC``: A line longer than the buffer. The buffer has
        the start of it, and the rest was discarded.

   The line is in ``line->buffer``, as a string without its end, and its length
   is in ``line->len``. Both are valid until the next call.

.. c:function:: char *webcommon_header(char *line, const char *name)

   Get the value of a header line, if the header has this name, in any case. The
   spaces at the end of the line are removed from it.

   :return: The value, without the spaces around it, or ``NULL`` if the name
      differs.

.. c:function:: int webcommon_parsenum(const char *str, int base, uintmax_t *value)

   Convert the length of a body (base 10) or of a chunk (base 16). Unlike
   ``strtoul()``, it accepts only digits, with no sign, space or prefix, because
   these numbers tell where a message ends.

   :return: 0 on success, ``-EINVAL`` if it is not a number or ``-ERANGE`` if it
      is too large.

.. c:function:: const char *webcommon_mimetype(const char *path)

   Get the type of the content from the extension of a file name, such as
   ``text/html`` for ``.html``. For an unknown extension it is
   ``application/octet-stream``.

Reading the headers
===================

Read the headers of a message, from data that comes in pieces of any size:

.. code-block:: c

   #include "netutils/webcommon.h"

   struct webcommon_line_s line;
   uintmax_t length = 0;
   char buffer[128];

   webcommon_line_init(&line, buffer, sizeof(buffer));

   /* For each piece, with nread bytes in data */

   const char *next = data;
   const char *end = data + nread;
   enum webcommon_line_e type;

   while ((type = webcommon_getline(&line, &next, end)) != WEBCOMMON_LINE_NONE)
     {
       char *value;

       if (type != WEBCOMMON_LINE_CRLF)
         {
           return -EINVAL;
         }

       if (line.len == 0)
         {
           break;    /* The end of the headers.  The body starts in next. */
         }

       value = webcommon_header(line.buffer, "Content-Length");
       if (value != NULL && webcommon_parsenum(value, 10, &length) < 0)
         {
           return -EINVAL;
         }
     }
