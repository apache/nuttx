.. include:: /substitutions.rst
.. _qemugdb:

=====================================
How to debug NuttX using QEMU and GDB
=====================================

This guide explains the steps needed to use QEMU and GDB to debug
an ARM board (qemu-armv7a), but it could be modified to work with other
board or architecture supported by QEMU.

Start configuring and compiling the qemu-armv7a board with the nsh profile.

Compiling
=========

#. Configure the qemu-armv7a

   There is a sample configuration to use qemu-armv7a on QEMU.

   Just use ``qemu-armv7a:nsh`` board profile for this purpose.

    .. code-block:: console

       $ cd nuttx
       $ ./tools/configure.sh qemu-armv7a:nsh

#. Compile

    .. code-block:: console

       $ make -j

Start QEMU
==========

#. You need to start QEMU using the NuttX ELF file just create above:

    .. code-block:: console

       $ qemu-system-arm -cpu cortex-a7 -nographic \
         -machine virt,virtualization=off,gic-version=2 \
         -net none -chardev stdio,id=con,mux=on -serial chardev:con \
         -mon chardev=con,mode=readline -kernel ./nuttx -s
       nsh>

Start GDB to connect to QEMU
============================

   These steps show how to connect GDB to QEMU running NuttX:

    .. code-block:: console

      $ arm-none-eabi-gdb-py nuttx -ex "source tools/pynuttx/gdbinit.py" -ex "target remote 127.0.0.1:1234"
      Reading symbols from nuttx...
      Registering NuttX GDB commands from ~/nuttx/nuttx/tools/pynuttx/nxgdb
      set pagination off
      set python print-stack full
      "handle SIGUSR1 "nostop" "pass" "noprint"
      ...

      if use thread command, please don't use 'continue', use 'c' instead !!!
      if use thread command, please don't use 'step', use 's' instead !!!
      Build version:  "..."

      Remote debugging using 127.0.0.1:1234
      0x00011234 in up_idle () at chip/qemu_idle.c:89
      89      }
      (gdb)

   The GDB needs Python support, as ``arm-none-eabi-gdb-py`` has.

#. From (gdb) prompt you can run commands to inspect NuttX:

    .. code-block:: console

        (gdb) info threads
        Index Tid  Pid  Thread                Info                                                                             Frame
        *0    0    0    Thread 0x400041d0     (Name: Idle_Task, State: Running, Priority: 0, Stack: 4064)  0x11234 up_idle() at chip/qemu_idle.c:89
         1    1    0    Thread 0x400096a8     (Name: hpwork, State: Waiting,Semaphore, Priority: 192, Stack: 4016) 0x21ffc nxsem_wait_slow() at semaphore/sem_wait.c:342
         3    3    3    Thread 0x4000bb30     (Name: init_main, State: Waiting,Semaphore, Priority: 100, Stack: 4040) 0x21ffc nxsem_wait_slow() at semaphore/sem_wait.c:342
         4    4    4    Thread 0x4000aa58     (Name: sh, State: Waiting,Semaphore, Priority: 100, Stack: 4048) 0x21ffc nxsem_wait_slow() at semaphore/sem_wait.c:342
        (gdb)

As you can see QEMU and GDB are powerful tools to debug NuttX without using external board or expensive debugging hardware.
