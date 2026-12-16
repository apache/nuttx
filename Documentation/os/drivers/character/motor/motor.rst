====================
Motor Device Drivers
====================

NuttX has support to motor control, like common DC motors,
stepper motors and brushless motors. Everything is exported
like a character driver to the user application and internally
it is divided in two parts:

#. An "upper half", generic driver that provides the common
   motor interface to application level code, and
#. A "lower half", platform-specific driver that implements the
   low-level type and controls to implement the motor control
   functionality.

Files supporting the motor control driver can be found in the
following locations:

-  **Interface Definition**. The header files for NuttX
   motor drivers reside in the
   ``include/nuttx/motor/`` directory. The interface
   between the motor "upper half" and "lower
   half" drivers may vary according with the "specialization" (type)
   of the motor and its controller (foc, a4988, drv8825, etc).
-  **"Upper Half" Driver**. The motor-generic, "upper half"
   driver exists as ``drivers/motor/motor.c``.
-  **"Lower Half" Drivers**. The motor-specific drivers
   exist as specialized drivers at
   ``drivers/motor/<type>.c``.

Supported Motor Controllers
===========================

These are the currently supported motor controllers:

**A4988** - Allegro Microsystems A4988 is a bipolar controller supporting
microsteps up to 1/16 (full, 1/2, 1/4, 1/8, 1/16) and voltage from 8V to 35V
and 2A.

**DRV8301** - Texas Instruments DRV8301 is a triphase controller for brushless
and PMSM supporting voltage from 6 to 60V and 1.7A. This driver is used with
the motor FOC driver.

**DRV8825** - Texas Instruments DRV8825 is a bipolar controller supporting
microsteps up to 1/32 (full, 1/2, ... 1/32) and voltage from 8.2V to 45V
and 2.5A.

**ULN2003** - Darlington transistors array normally used to control unipolar
motors like 28BYJ-48.

