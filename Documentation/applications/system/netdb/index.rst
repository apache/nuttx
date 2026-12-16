=========================
``netdb`` netdb interface
=========================

Enable ``CONFIG_LIBC_NETDB`` and ``CONFIG_SYSTEM_NETDB`` to query the
host database from the NuttShell.  Run ``netdb --help`` to see which
lookups are available in the current build.

Looking up a host
=================

Use ``--host`` with a name known to the configured resolver:

.. code-block:: console

   nsh> netdb --host example.org

The command calls ``gethostbyname()`` and displays the host name,
address family and first address returned.  A public name such as
``example.org`` requires a resolver that can resolve it.

Looking up an address
=====================

With ``CONFIG_NETDB_HOSTFILE`` enabled, the command also supports
``--ipv4`` and ``--ipv6``.  For example, on a system with a loopback
entry in its hosts file:

.. code-block:: console

   nsh> netdb --ipv4 127.0.0.1

Use one lookup option and one argument per invocation.  If the
reverse lookup fails, the command reports the resolver error code
in ``h_errno``.
