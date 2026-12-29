==========================
``httpserver`` HTTP server
==========================

A web page in the firmware that shows the state of the board and controls it,
with the library :doc:`/applications/netutils/httpserver/index`::

  nsh> httpserver &
  HTTP server on port 80

The page has these parts. Each one has its option: without it, there is no code
for it in the firmware, and the page does not show it.

- **Tasks**: The tasks, with their stacks, and the heap.
- **LED and button**: The first LED and the first button of the board. The page
  shows only what the board has.
- **Network**: The addresses of an interface, Ethernet or Wi-Fi, and optionally a
  scan of the Wi-Fi networks and a button to restart the board.
- **Files**: The files of a directory, to download, upload and delete.
- **Shell**: NSH in a terminal, through a WebSocket.

The files of the page are in ``apps/examples/httpserver/pages``. The build
compresses them with gzip and puts them in the firmware, as
:doc:`/applications/netutils/httpserver/index` shows. The page uses this
interface, with JSON:

===================== ========== ===============================================
Path                  Method     Description
===================== ========== ===============================================
``/api/status``       ``GET``    The board, and the options that are in the firmware
``/api/tasks``        ``GET``    The heap and the tasks
``/api/io``           ``GET``    The LED, and the state and the presses of the button
``/api/io``           ``PUT``    Set the LED, with the query ``led=1`` or ``led=0``
``/api/network``      ``GET``    The interface and its addresses
``/api/scan``         ``PUT``    Start a scan of the Wi-Fi networks
``/api/scan``         ``GET``    The networks, or the status 202 during the scan
``/api/files``        ``GET``    The space and the files
``/api/files``        ``POST``   Store the files of a form, with
                                 ``CONFIG_EXAMPLES_HTTPSERVER_FILES_FORM``
``/api/files/<name>`` ``PUT``    Store the body of the request as this file
``/api/files/<name>`` ``DELETE`` Delete the file
``/files/<name>``     ``GET``    The file
``/api/reboot``       ``PUT``    Restart the board
``/api/shell``        ``GET``    The WebSocket of the shell. The bytes are the same as
                                 in a serial console.
===================== ========== ===============================================

For example::

  $ curl -X PUT "http://192.168.1.10/api/io?led=1"
  {"led":true,"button":{"pressed":false,"presses":3}}

  $ curl -T log.txt http://192.168.1.10/api/files/log.txt
  $ curl http://192.168.1.10/files/log.txt

To run it on a PC, use the configuration ``sim:httpserver``. On a board with Wi-Fi, a
LED and a button, see ``gd32vw553k-start:httpserver``.

.. warning::

   There is no password in the page and, without HTTPS, no encryption. Anyone who
   opens it can use the shell, restart the board and change the files, so these are
   disabled by default. Use them only in a test network, and set
   ``CONFIG_NSH_CONSOLE_LOGIN`` for the shell to ask for a user and a password.

HTTPS
=====

With ``CONFIG_EXAMPLES_HTTPSERVER_TLS`` the server uses only HTTPS. It reads a
certificate and its private key from files. To create them on a PC, with the
address of the board::

  $ openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:prime256v1 -nodes \
      -days 365 -subj "/CN=nuttx" -addext "subjectAltName=IP:192.168.1.10" \
      -keyout httpserver.key -out httpserver.crt

Each board needs its own key. Put the files in a file system of the board, and
not in the directory of ``CONFIG_EXAMPLES_HTTPSERVER_FILES_DIR``: the example does
not start if the key is there, because anyone could download it. Then::

  nsh> httpserver &
  HTTPS server on port 443

  $ curl --cacert httpserver.crt https://192.168.1.10/api/status

A browser shows a warning, because it does not know who signed the certificate.

Configuration
=============

- ``CONFIG_EXAMPLES_HTTPSERVER_PORT``: The port, if there is none in the command
  line. Default: 80, or 443 with HTTPS.
- ``CONFIG_EXAMPLES_HTTPSERVER_SECTION``: The prefix of the sections of the files
  of the page. The default, ``.rodata.web_page_assets``, leaves them with the other
  constants, in the internal flash. To use another memory, such as an external
  flash, set a name that does not start with ``.rodata`` and place it in the
  linker script of the board.
- ``CONFIG_EXAMPLES_HTTPSERVER_STACKSIZE`` and
  ``CONFIG_EXAMPLES_HTTPSERVER_PRIORITY``: The stack and the priority of the task.
- ``CONFIG_EXAMPLES_HTTPSERVER_TASKS``: The tasks and the heap. The use of the
  stacks needs ``CONFIG_STACK_COLORATION``, and the use of the CPU needs one of the
  ``CONFIG_SCHED_CPULOAD`` options. Enabled by default.
- ``CONFIG_EXAMPLES_HTTPSERVER_IO``: The LED and the button. It needs
  ``CONFIG_USERLED`` with ``/dev/userleds``, ``CONFIG_INPUT_BUTTONS`` with
  ``/dev/buttons``, or both, and ``CONFIG_ENABLE_ALL_SIGNALS``. Enabled by
  default.
- ``CONFIG_EXAMPLES_HTTPSERVER_NETWORK``: The network. Enabled by default.
- ``CONFIG_EXAMPLES_HTTPSERVER_IFNAME``: The interface. Default: ``wlan0`` with
  Wi-Fi drivers, or ``eth0``.
- ``CONFIG_EXAMPLES_HTTPSERVER_WIFI_SCAN``: The scan. It needs
  ``CONFIG_WIRELESS_WAPI``. With some drivers the server does not answer during the
  scan.
- ``CONFIG_EXAMPLES_HTTPSERVER_FILES``: The files. A new file replaces the one
  with the same name only after all of it is received, so there must be space for
  both.
- ``CONFIG_EXAMPLES_HTTPSERVER_FILES_DIR``: Their directory, in a file system that
  is already mounted. Default: ``/data``.
- ``CONFIG_EXAMPLES_HTTPSERVER_FILES_FORM``: Also receive files in a form, with
  ``POST`` to ``/api/files``. The page does not need it, and it lets the pages of
  other sites store files in the board.
- ``CONFIG_EXAMPLES_HTTPSERVER_REBOOT``: The button to restart the board. It needs
  ``CONFIG_BOARDCTL_RESET``.
- ``CONFIG_EXAMPLES_HTTPSERVER_SHELL``: The shell, one at a time. It needs
  ``CONFIG_PSEUDOTERM_SUSV1`` and ``CONFIG_NSH_CONSOLE``. For Ctrl+C to stop a command, set ``CONFIG_TTY_SIGINT``
  and ``CONFIG_SIG_DEFAULT``.
- ``CONFIG_EXAMPLES_HTTPSERVER_SHELL_STACKSIZE``: The stack of the shell.
- ``CONFIG_EXAMPLES_HTTPSERVER_TLS``: Use HTTPS. It needs
  ``CONFIG_NETUTILS_HTTPSERVER_TLS``.
- ``CONFIG_EXAMPLES_HTTPSERVER_TLS_CERT`` and
  ``CONFIG_EXAMPLES_HTTPSERVER_TLS_KEY``: The files of the certificate and of the
  private key. Default: ``/etc/httpserver.crt`` and ``/etc/httpserver.key``.
