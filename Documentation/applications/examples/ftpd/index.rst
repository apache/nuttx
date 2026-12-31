===================
``ftpd`` FTP daemon
===================

This example exercises the FTPD daemon at ``apps/netutils/ftpd``. Below are
configurations specific to the FTPD example (the FTPD daemon itself may require
other configuration options as well).

- ``CONFIG_EXAMPLES_FTPD`` – Enable the FTPD example.
- ``CONFIG_EXAMPLES_FTPD_PORT`` – The TCP port of the FTP daemon. Default:
  ``21``.
- ``CONFIG_EXAMPLES_FTPD_STACKSIZE`` – Stack size allocated for the FTP daemon.
  Default: ``CONFIG_DEFAULT_TASK_STACKSIZE``.

If NSH initializes the network (``CONFIG_NSH_NETINIT``), the example does not
change the network configuration. Otherwise it sets the address ``10.0.0.2``, the
router ``10.0.0.1`` and the network mask ``255.255.255.0`` of ``eth0``. There are
no configuration options for these values.

TCP networking support is required. So are pthreads so this must be set to 'n':

- ``CONFIG_DISABLE_PTHREAD`` – ``pthread`` support is required.

Other FTPD configuration options they may be of interest:

- ``CONFIG_FTPD_VENDORID`` – The vendor name to use in FTP communications.
  Default: ``NuttX``.
- ``CONFIG_FTPD_SERVERID`` – The server name to use in FTP communications.
  Default: ``NuttX FTP Server``.
- ``CONFIG_FTPD_CMDBUFFERSIZE`` – The maximum size of one command. Default: ``128``
  bytes.
- ``CONFIG_FTPD_DATABUFFERSIZE`` – The size of the I/O buffer for data transfers.
  Default: ``512`` bytes.
- ``CONFIG_FTPD_WORKERSTACKSIZE`` – The stacksize to allocate for each FTP daemon
  worker thread. Default: ``CONFIG_DEFAULT_TASK_STACKSIZE``.

The following netutils libraries should be enabled in your ``defconfig`` file: ::

  CONFIG_NETUTILS_NETLIB=y
  CONFIG_NETUTILS_FTPD=y
