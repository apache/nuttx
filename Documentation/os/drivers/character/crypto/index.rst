==============
Crypto Drivers
==============

.. toctree::
  :caption: Supported Drivers

  atecc608.rst
  se05x.rst

.. _secure_element_ioctl:

Secure element IOCTL commands
=============================

The secure element drivers are character drivers with the same IOCTL
commands, defined in ``include/nuttx/crypto/se.h``. A driver returns an error
for a command that its device does not support.

============================ ============================ ===================
Command                      Argument                     Function
============================ ============================ ===================
``SEIOC_GET_INFO``           device specific              Device information
``SEIOC_GET_UID``            ``se_uid_s``                 Unique ID
``SEIOC_GENERATE_KEYPAIR``   ``se_generate_keypair_s``    Generate a key pair
``SEIOC_SET_KEY``            ``se_key_transmission_s``    Store a public key
``SEIOC_GET_KEY``            ``se_key_transmission_s``    Read a public key
``SEIOC_SET_DATA``           ``se_key_transmission_s``    Store data
``SEIOC_GET_DATA``           ``se_key_transmission_s``    Read data
``SEIOC_DELETE_KEY``         ``uint32_t`` key ID          Delete a key
``SEIOC_CREATE_SIGNATURE``   ``se_signature_s``           Sign a digest
``SEIOC_VERIFY_SIGNATURE``   ``se_signature_s``           Verify a signature
``SEIOC_DERIVE_SYMM_KEY``    ``se_derive_key_s``          ECDH key agreement
``SEIOC_GET_CONFIG``         ``se_buffer_s``              Read the config
``SEIOC_SET_CONFIG``         ``se_buffer_s``              Write the config
``SEIOC_LOCK``               ``se_lock_s``                Lock config or data
============================ ============================ ===================

Public keys are uncompressed points (``0x04``, X, Y) and signatures are
ASN.1 DER encoded. The meaning of the key and data IDs depends on the device.

The last three commands provision a new device. The content of the config
depends on the device, and a lock cannot be undone.
