===============
ATECC608 Driver
===============

The ATECC608 driver (``drivers/crypto/atecc608.c``) gives access to the
Microchip ATECC608 secure element, an I2C device. The address is ``0x60``
unless it is changed in the config zone. The driver is enabled with
``CONFIG_DEV_ATECC608``.

``atecc608_register()`` registers a character device (for example
``/dev/atecc608``). ``read()`` returns random bytes from the TRNG of the
chip. The other functions use the :ref:`secure_element_ioctl`. The key and
data IDs are the slot numbers (0 to 15); what a slot can do is set by the
config zone.

============================ ================================================
IOCTL                        Behavior
============================ ================================================
``SEIOC_GET_INFO``           4-byte revision (``struct atecc608_info_s``).
``SEIOC_GET_UID``            9-byte serial number, padded with zeros.
``SEIOC_GENERATE_KEYPAIR``   Generate a P-256 private key in a slot.
``SEIOC_GET_KEY``            Public key of the private key in a slot, or the
                             public key stored in a slot.
``SEIOC_SET_KEY``            Store a public key in a 72-byte data slot, in the
                             layout of the Microchip tools (4 pad bytes, X,
                             4 pad bytes, Y).
``SEIOC_SET_DATA``           Write the first bytes of a data slot. The last
                             32-byte block is padded with zeros.
``SEIOC_GET_DATA``           Read the first bytes of a data slot.
``SEIOC_CREATE_SIGNATURE``   Sign a 32-byte digest with the private key in a
                             slot. The signature buffer must hold 72 bytes.
``SEIOC_VERIFY_SIGNATURE``   Verify the signature of a 32-byte digest with
                             the public key of a slot.
``SEIOC_DERIVE_SYMM_KEY``    ECDH between the private key in a slot and the
                             public key of another slot.
``SEIOC_DELETE_KEY``         Not supported, a key can only be replaced.
``SEIOC_GET_CONFIG``         128-byte content of the config zone.
``SEIOC_SET_CONFIG``         Write a 128-byte config to the unlocked config
                             zone and read it back. The I2C address in the
                             config cannot be changed.
``SEIOC_LOCK``               Lock the config zone, or the data and OTP zones.
                             Needs ``CONFIG_DEV_ATECC608_LOCK``.
============================ ================================================

Public keys are uncompressed points (``0x04``, X, Y) and signatures are
ASN.1 DER encoded. The driver does not hash: the data to sign or to verify is
a SHA-256 digest, and the ``algorithm`` field is ignored.

Provisioning
============

A new device has unlocked config and data zones. The locks need
``CONFIG_DEV_ATECC608_LOCK``, which is disabled by default:

#. Write the config with ``SEIOC_SET_CONFIG``. Bytes 0-15 and 84-87 of the
   config cannot be written and are ignored.
#. Lock the config zone with ``SEIOC_LOCK`` and the same config. The lock is
   refused if the zone does not hold this config, and the device checks the
   CRC of the zone again. Random numbers and key generation work from here.
#. Write the slots that cannot be written after the lock of the data zone.
#. Lock the data and OTP zones with ``SEIOC_LOCK``. The slots can be read
   and the private keys can be used from here.

.. warning::
   The locks cannot be undone.

Security considerations
=======================

- The device node is registered with mode ``0600``. A task that can open it
  can sign with every key, replace a private key with
  ``SEIOC_GENERATE_KEYPAIR``, and overwrite the data slots.
- The commands and the responses are not encrypted or authenticated on the
  I2C bus. The ECDH shared secret, the random bytes and the slot data are
  visible on the bus, and the result of a verification can be forged there.
  The private keys never leave the device.
- A failed verification and a communication error both return ``EIO``.
- The lock of the data zone does not check the content of the slots.
- The wake-up of the device is a write to the I2C general call address,
  which the other devices on the bus also see.
