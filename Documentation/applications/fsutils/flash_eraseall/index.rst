``flash_eraseall`` flash_eraseall() function
============================================

Enable ``CONFIG_FSUTILS_FLASH_ERASEALL``, which depends on
``CONFIG_MTD``. Include ``<fsutils/flash_eraseall.h>`` to call the
function from an application. The configured driver must expose a
device path and implement the ``MTDIOC_BULKERASE`` ioctl.

For example, when ``scratch_driver`` names an unmounted disposable
flash device:

.. code-block:: c

   int ret = flash_eraseall(scratch_driver);
   if (ret < 0)
     {
       fprintf(stderr, "Bulk erase failed: %d\n", -ret);
     }

The function opens the device, requests bulk erase and closes the
descriptor. Open and ioctl failures return a negative errno value.
Bulk erase destroys the device contents. Verify the path and preserve
any data you need before calling it.
