===================
QEMU RISC-V RV-Virt
===================

.. tags:: arch:risc-v, chip:qemu-rv

RISC-V Toolchain
================

Any generic RISC-V toolchain can be used. It's recommended to use the same toolchain used by NuttX CI.

Please refer to the `Docker container <https://github.com/apache/nuttx/tree/master/tools/ci/docker/linux/Dockerfile>`_ and
check for the current compiler version being used. For instance:

.. code-block::

    ###############################################################################
    # Build image for tool required by RISCV builds
    ###############################################################################
    FROM nuttx-toolchain-base AS nuttx-toolchain-riscv
    # Download the latest RISCV GCC toolchain prebuilt by xPack
    RUN mkdir riscv-none-elf-gcc && \
    curl -s -L "https://github.com/xpack-dev-tools/riscv-none-elf-gcc-xpack/releases/download/v13.2.0-2/xpack-riscv-none-elf-gcc-13.2.0-2-linux-x64.tar.gz" \
    | tar -C riscv-none-elf-gcc --strip-components 1 -xz

It uses the xPack's prebuilt toolchain based on GCC 13.2.0-2.

RISC-V QEMU
===========

Build and install ``qemu``::

  $ git clone https://github.com/qemu/qemu
  $ cd qemu
  $ ./configure --target-list=riscv32-softmmu,riscv64-softmmu
  $ make
  $ sudo make install

Minimum Requirement
===================

The table below lists all the minimum versions for QEMU and OpenSBI.
For stability, it is also recommended to use the latest QEMU and OpenSBI.

+----------------------------+--------------+-----------------+
| Extension                  | QEMU Version | OpenSBI Version |
+============================+==============+=================+
| No extension               | 6.2.0        | v1.0            |
+----------------------------+--------------+-----------------+
| SSTC                       | 7.2.9        | v1.1            |
+----------------------------+--------------+-----------------+
| AIA                        | 8.2.0        | v1.2            |
+----------------------------+--------------+-----------------+

For users who wish to use their own OpenSBI, please refer to `OpenSBI repository <https://github.com/riscv-software-src/opensbi>`_.

RustSBI
-------

Enable ``CONFIG_RUSTSBI`` in the ``knsh64`` configuration to build RustSBI
firmware. ``CONFIG_RUSTSBI_DIR`` points to the RustSBI source directory,
which defaults to ``../rustsbi``. See RustSBI's ``firmware/README.md`` for
build dependencies.

Run NuttX with the generated firmware using QEMU's default CLINT::

    $ qemu-system-riscv64 -semihosting -M virt -cpu rv64 -smp 1 \
      -bios nuttx-rustsbi.elf -kernel nuttx -nographic

Configurations
==============

All of the configurations presented below can be tested by running the following commands::

   $ ./tools/configure.sh rv-virt:<config_name>

Where <config_name> is the name of the configuration you want to use, i.e.: nsh, knsh, knsh64...

To build it, run the following command::

   $ make -j$(nproc)

or, with more verbosity::

   $ make V=1 -j$(nproc)

.. warning::
    Some configurations require additional steps to be built. Please refer to the specific
    configurations to check it out

Finally, to run it, use the following command:

For 32-bit configurations::

    $ qemu-system-riscv32 -semihosting -M virt,aclint=on -cpu rv32 -smp <cpu number> -bios none -kernel nuttx -nographic

And, for 64-bit configurations::

    $ qemu-system-riscv64 -semihosting -M virt,aclint=on -cpu rv64 -smp <cpu number> -bios none -kernel nuttx -nographic

``-smp`` option can be only used in smp build, and the ``cpu number`` needs
to be set to the same value as ``CONFIG_NCPUS`` in the build config file.

If testing with S-mode build, remove the ``-bios none`` option. S-mode build
requires SBI to function properly.

For BUILD_PROTECTED the user-space binary must also be loaded, which can be
done by adding ``-device loader,file=./nuttx_user`` to the command line
arguments.

citest
------

This configuration is the default configuration intended to be used by the automated
testing on CI of 32-bit RISC-V using QEMU.

To run it with QEMU, use the following command::

    $ qemu-system-riscv32 -semihosting -M virt -cpu rv32 \
      -drive index=0,id=userdata,if=none,format=raw,file=./fatfs.img \
      -device virtio-blk-device,bus=virtio-mmio-bus.0,drive=userdata \
      -bios none -kernel nuttx -nographic

To run the CI tests of this configuration locally, see :doc:`NTFC </testing/ntfc>`.

citest64
--------

Identical to the `citest`_ configuration, but for 64-bit RISC-V.

citest_knsh64
-------------

NTFC configuration for the 64-bit RISC-V kernel build
(``CONFIG_BUILD_KERNEL``).  It is based on `knsh64`_.  This is an S-mode
build, so do not pass ``-bios none``.

To run it with QEMU, use the following command::

    $ qemu-system-riscv64 -semihosting -M virt -cpu rv64 \
      -smp 1 -kernel nuttx -nographic

To run the CI tests of this configuration locally, see
:doc:`NTFC </testing/ntfc>`.

fb
--

Uses the VirtIO GPU driver to run the `fb` demo application on 32-bit RISC-V.

To run it with QEMU, use the following command::

    $ qemu-system-riscv32 -semihosting -M virt -cpu rv32 -smp 8 \
      -chardev stdio,id=con,mux=on \
      -serial chardev:con \
      -device virtio-gpu-device,xres=640,yres=480,bus=virtio-mmio-bus.0 \
      -mon chardev=con,mode=readline \
      -bios none -kernel nuttx

fb64
----

Identical to the `fb`_ configuration, but for 64-bit RISC-V.

To run it with QEMU, use the following command::

    $ qemu-system-riscv64 -semihosting -M virt -cpu rv64 -smp 8 \
      -chardev stdio,id=con,mux=on \
      -serial chardev:con \
      -device virtio-gpu-device,xres=640,yres=480,bus=virtio-mmio-bus.0 \
      -mon chardev=con,mode=readline \
      -bios none -kernel nuttx

elf
---

This configuration uses ``apps/examples/elf`` in order to test the ELF loader
on 32-bit RISC-V. It boots directly into the ELF example and does not provide
the NuttShell (NSH).

gdbstub
-------

Debug configuration that runs a GDB remote stub on the console UART. The
rv-virt machine has a single 16550 UART, so the console and the stub share
``/dev/ttyS0``. ``CONFIG_SERIAL_GDBSTUB_WAIT_CONNECT`` makes the boot wait
for GDB and ``CONFIG_SERIAL_GDBSTUB_AUTO_ATTACH`` lets a character received
on the port stop the running target (Ctrl-C).

The stub is registered by the serial driver and uses the ``uart_dev_s``
operations for TX and RX (``CONFIG_SERIAL_GDBSTUB``). This is required for
hardware breakpoints and watchpoints: their stop is reported from the
breakpoint exception context, where the descriptor based transport of the
``apps/system/gdbstub`` application is not usable (the descriptor is looked
up in the interrupted task's file table, which typically fails with
``-EBADF``).

Build it with::

    $ ./tools/configure.sh rv-virt:gdbstub
    $ make -j$(nproc)

Export the serial line over TCP so that GDB can speak the remote protocol
directly::

    $ qemu-system-riscv64 -M virt -bios none -kernel nuttx \
        -display none -monitor none \
        -serial tcp:127.0.0.1:1234,server=on,wait=off

Then connect from the host::

    $ gdb-multiarch nuttx
    (gdb) target remote 127.0.0.1:1234
    (gdb) break up_idle
    (gdb) continue

Hardware watchpoints work as well; the following stops on the next timer
tick::

    (gdb) watch g_hrtimer_last_expired
    (gdb) continue

``-bios none -kernel nuttx`` is used because this configuration runs in
machine mode and does not need OpenSBI. A local PTY can be used instead of
the TCP socket (``-serial pty``); GDB then connects to the printed
``/dev/pts/N`` path.

libcxx64
--------

This configuration provides the NuttShell (NSH) with the C++ standard library
on 64-bit RISC-V. The C++ test at ``apps/testing/cxxtest`` can be run with::

    nsh> cxxtest

lvgl64_vector
-------------

This configuration uses the LVGL graphics framework with RISC-V 64-bit support
and Vector Extension (V-extension) enabled. It allows developers to create
graphical applications with LVGL on RISC-V QEMU while leveraging the Vector
extension for potential SIMD optimization.

Features:

- 64-bit RISC-V architecture (RV64)
- RISC-V Vector Extension (RVV/V-extension) support
- LVGL graphics framework with 32-bit color depth
- VirtIO GPU device for framebuffer access
- NSH shell with built-in applications

To build it::

    $ ./tools/configure.sh rv-virt:lvgl64_vector
    $ make -j$(nproc)

To run it with QEMU with graphics output::

    $ qemu-system-riscv64 -semihosting -M virt,aclint=on -cpu rv64,v=true -smp 1 \
      -chardev stdio,id=con,mux=on \
      -serial chardev:con \
      -device virtio-gpu-device,xres=640,yres=480,bus=virtio-mmio-bus.0 \
      -device virtio-mouse-device,bus=virtio-mmio-bus.1 \
      -mon chardev=con,mode=readline \
      -bios none -kernel nuttx

After booting into the NSH shell, you can run the LVGL demo with::

    nsh> lvgldemo

This configuration is suitable for developing and testing LVGL applications
on 64-bit RISC-V targets with Vector extension support.

knetnsh64
---------

Similar to the `knsh`_ configuration, but with networking support and 64-bit RISC-V.

To run it with QEMU, use the following command::

    $ dd if=/dev/zero of=./mydisk-1gb.img bs=1M count=1024

    $ qemu-system-riscv64 -semihosting -M virt,aclint=on -cpu rv64 -smp 8 \
      -global virtio-mmio.force-legacy=false \
      -device virtio-serial-device,bus=virtio-mmio-bus.0 \
      -chardev socket,telnet=on,host=127.0.0.1,port=3450,server=on,wait=off,id=foo \
      -device virtconsole,chardev=foo \
      -device virtio-rng-device,bus=virtio-mmio-bus.1 \
      -netdev user,id=u1,hostfwd=tcp:127.0.0.1:10023-10.0.2.15:23,hostfwd=tcp:127.0.0.1:15001-10.0.2.15:5001 \
      -device virtio-net-device,netdev=u1,bus=virtio-mmio-bus.2 \
      -drive file=./mydisk-1gb.img,if=none,format=raw,id=hd \
      -device virtio-blk-device,bus=virtio-mmio-bus.3,drive=hd \
      -kernel ./nuttx/nuttx -nographic

knetnsh64_smp
-------------

Similar to the `knetnsh64`_ configuration, but with SMP support for 64-bit RISC-V.

knsh
------

This is similar to the `nsh`_ configuration except that NuttX
is built as a kernel-mode, monolithic module, and the user applications
are built separately. It uses `hostfs` and QEMU in semi-hosting mode to
load the user-space applications. This is intended to 32-bit RISC-V.

To build it, use the following command::

    $ make V=1 -j$(nproc)
    $ make export V=1 -j$(nproc)
    $ pushd ../apps
    $ ./tools/mkimport.sh -z -x ../nuttx/nuttx-export-*.tar.gz
    $ make import V=1 -j$(nproc)
    $ popd

Run it with QEMU using the default command for 32-bit RISC-V.

In `nsh`, applications can be run from the `/system/bin` directory::

    nsh> /system/bin/hello

.. _knsh_paging:

knsh_paging
-------------

Similar to ``knsh_romfs``, but enabling on-demand paging: this
configuration simulates a 4MiB device (using QEMU), but sets the number of
heap pages equal to ``CONFIG_ARCH_HEAP_NPAGES=2048``. This means that each
process's heap is 8MiB, whereas ``CONFIG_POSIX_SPAWN_DEFAULT_STACKSIZE`` is
``1048576`` (1MiB) represents the stack size of the processes (which is
allocated from the process's heap). This configuration is used for 32-bit
RISC-V which implements the Sv32 MMU specification and enables processes
to have their own address space larger than the available physical memory.
This is particularly useful for implementing a set of programming language
interpreters.

knsh_romfs
------------

Similar to the `knsh`_ configuration, but uses ROMFS instead of `hostfs`.
A ROMFS image is generated and linked to the kernel. This requires re-running ``make``::

    $ make V=1 -j$(nproc)
    $ make export V=1 -j$(nproc)
    $ pushd ../apps
    $ ./tools/mkimport.sh -z -x ../nuttx/nuttx-export-*.tar.gz
    $ make import V=1 -j$(nproc)
    $ ./tools/mkromfsimg.sh ../nuttx/arch/risc-v/src/board/romfs_boot.c
    $ popd
    $ make V=1 -j$(nproc)

To run it, use the following command::

    $ qemu-system-riscv32 -M virt,aclint=on -cpu rv32 -kernel nuttx -nographic

In `nsh`, applications can be run from the `/system/bin` directory::

    nsh> /system/bin/hello

knsh64
------

Similar to the `knsh`_ configuration, but for 64-bit RISC-V.

Run it with QEMU using the default command for 64-bit RISC-V.

In `nsh`, applications can be run from the `/system/bin` directory::

    nsh> /system/bin/hello

ksmp64
------

Identical to the `knsh64`_ configuration but with SMP support.

leds
----

Similar to the `nsh`_ configuration, but with User LEDs support for 32-bit RISC-V.

leds64
------

Similar to the `nsh64`_ configuration, but with User LEDs support for 64-bit RISC-V.

The LEDs are implemented as virtual LEDs and their state is reported through
the system log. The current ``rv-virt`` implementation does not provide
a NuttX GPIO controller for these LEDs.

leds64_rust
-----------

Similar to the `leds64`_ configuration, but with ``leds_rust`` example enabled.

leds64_zig
-----------

Similar to the `leds64`_ configuration, but with ``leds_zig`` example enabled.

netnsh
------

Similar to the `nsh`_ configuration, but with networking support for 32-bit RISC-V.

To run it with QEMU, use the following command::

    $ dd if=/dev/zero of=./mydisk-1gb.img bs=1M count=1024

    $ qemu-system-riscv32 -semihosting -M virt,aclint=on -cpu rv32 -smp 8 \
      -global virtio-mmio.force-legacy=false \
      -device virtio-serial-device,bus=virtio-mmio-bus.0 \
      -chardev socket,telnet=on,host=127.0.0.1,port=3450,server=on,wait=off,id=foo \
      -device virtconsole,chardev=foo \
      -device virtio-rng-device,bus=virtio-mmio-bus.1 \
      -netdev user,id=u1,hostfwd=tcp:127.0.0.1:10023-10.0.2.15:23,hostfwd=tcp:127.0.0.1:15001-10.0.2.15:5001 \
      -device virtio-net-device,netdev=u1,bus=virtio-mmio-bus.2 \
      -drive file=./mydisk-1gb.img,if=none,format=raw,id=hd \
      -device virtio-blk-device,bus=virtio-mmio-bus.3,drive=hd \
      -bios none -kernel ./nuttx/nuttx -nographic

netnsh64
--------

Similar to the `netnsh`_ configuration, but for 64-bit RISC-V.

To run it with QEMU, use the following command::

    $ dd if=/dev/zero of=./mydisk-1gb.img bs=1M count=1024

    $ qemu-system-riscv64 -semihosting -M virt,aclint=on -cpu rv64 -smp 8 \
      -global virtio-mmio.force-legacy=false \
      -device virtio-serial-device,bus=virtio-mmio-bus.0 \
      -chardev socket,telnet=on,host=127.0.0.1,port=3450,server=on,wait=off,id=foo \
      -device virtconsole,chardev=foo \
      -device virtio-rng-device,bus=virtio-mmio-bus.1 \
      -netdev user,id=u1,hostfwd=tcp:127.0.0.1:10023-10.0.2.15:23,hostfwd=tcp:127.0.0.1:15001-10.0.2.15:5001 \
      -device virtio-net-device,netdev=u1,bus=virtio-mmio-bus.2 \
      -drive file=./mydisk-1gb.img,if=none,format=raw,id=hd \
      -device virtio-blk-device,bus=virtio-mmio-bus.3,drive=hd \
      -bios none -kernel ./nuttx/nuttx -nographic

netnsh64_smp
------------

Similar to the `netnsh64`_ configuration, but with SMP support for 64-bit RISC-V.

To run it with QEMU, use the following command::

    $ dd if=/dev/zero of=./mydisk-1gb.img bs=1M count=1024

    $ qemu-system-riscv64 -semihosting -M virt,aclint=on -cpu rv64 -smp 8 \
      -global virtio-mmio.force-legacy=false \
      -device virtio-serial-device,bus=virtio-mmio-bus.0 \
      -chardev socket,telnet=on,host=127.0.0.1,port=3450,server=on,wait=off,id=foo \
      -device virtconsole,chardev=foo \
      -device virtio-rng-device,bus=virtio-mmio-bus.1 \
      -netdev user,id=u1,hostfwd=tcp:127.0.0.1:10023-10.0.2.15:23,hostfwd=tcp:127.0.0.1:15001-10.0.2.15:5001 \
      -device virtio-net-device,netdev=u1,bus=virtio-mmio-bus.2 \
      -drive file=./mydisk-1gb.img,if=none,format=raw,id=hd \
      -device virtio-blk-device,bus=virtio-mmio-bus.3,drive=hd \
      -bios none -kernel ./nuttx/nuttx -nographic

netnsh_smp
----------

Similar to the `netnsh`_ configuration, but with SMP support for 32-bit RISC-V.

To run it with QEMU, use the following command::

    $ dd if=/dev/zero of=./mydisk-1gb.img bs=1M count=1024

    $ qemu-system-riscv32 -semihosting -M virt,aclint=on -cpu rv32 -smp 8 \
      -global virtio-mmio.force-legacy=false \
      -device virtio-serial-device,bus=virtio-mmio-bus.0 \
      -chardev socket,telnet=on,host=127.0.0.1,port=3450,server=on,wait=off,id=foo \
      -device virtconsole,chardev=foo \
      -device virtio-rng-device,bus=virtio-mmio-bus.1 \
      -netdev user,id=u1,hostfwd=tcp:127.0.0.1:10023-10.0.2.15:23,hostfwd=tcp:127.0.0.1:15001-10.0.2.15:5001 \
      -device virtio-net-device,netdev=u1,bus=virtio-mmio-bus.2 \
      -drive file=./mydisk-1gb.img,if=none,format=raw,id=hd \
      -device virtio-blk-device,bus=virtio-mmio-bus.3,drive=hd \
      -bios none -kernel ./nuttx/nuttx -nographic

nsh
---

Configures the NuttShell (nsh) located at examples/nsh.  This NSH
configuration is focused on low-level, command-line driver testing.
This configuration is used for 32-bit RISC-V

python
------

Enables the Python interpreter for NuttX. This configuration is based on `netnsh`_.

For more information on how to build and run Python on NuttX,
please refer to the :doc:`Python Interpreter </applications/interpreters/python/index>` page.

nsh64
-----

Identical to the `nsh`_ configuration, but for 64-bit RISC-V.

nsbi
----

This is similar to the `knsh`, but using NuttX's native (minimalistic)
SBI. It uses `hostfs` and QEMU in semi-hosting mode to load the
user-space applications. This is intended for 32-bit RISC-V.

To build it, use the following command::

    $ make V=1 -j$(nproc)
    $ make export V=1 -j$(nproc)
    $ pushd ../apps
    $ ./tools/mkimport.sh -z -x ../nuttx/nuttx-export-*.tar.gz
    $ make import V=1 -j$(nproc)
    $ popd

Run it with QEMU using the default command for 32-bit RISC-V without
the ``-bios none`` option. Please note that it still runs in S-mode,
but bypasses QEMU's OpenSBI.

In `nsh`, applications can be run directly::

    nsh> hello

nsbi64
------

Identical to the `nsbi`_ configuration, but for 64-bit RISC-V.

Run it with QEMU using the default command for 64-bit RISC-V without
the ``-bios none`` option. Please note that it still runs in S-mode,
but bypasses QEMU's OpenSBI.

smp
---

Similar to the `nsh`_ configuration, but with SMP support.
This configuration is used for 32-bit RISC-V

smp64
-----

Similar to the `nsh`_ configuration, but with SMP support
This configuration is used for 64-bit RISC-V

flats
-------

Similar to the `nsh`_ configuration, but running in S-mode.
This configuration is used for 32-bit RISC-V

flats64
-------

Similar to the `nsh`_ configuration, but running in S-mode.
This configuration is used for 64-bit RISC-V

virt_nsh
--------

Similar to `nsh`_ configuration, but uses virtio serial device as console.
Use it below with QEMU::

    $ qemu-system-riscv32 -M virt,aclint=on -nographic \
    -chardev socket,id=aux,path=/tmp/aux,server=on,wait=on \
    -device virtio-serial-device,bus=virtio-mmio-bus.0 \
    -device virtconsole,chardev=aux \
    -bios nuttx

Then from another terminal, use below command to access the console::

    $ socat UNIX-CLIENT:/tmp/aux -

We can finish the session with ``quit`` command in NSH session.

Note the above command line uses UNIX domain socket so please change the socket parameters on hosts without UNIX domain socket.

RISC-V GDB Debugging
====================

First of all, make sure to select ``CONFIG_DEBUG_SYMBOLS=y`` in `menuconfig`.

After building the kernel (and the applications, in kernel mode), use the toolchain's GDB
to debug RISC-V applications. For instance, if you are using the xPack's prebuilt toolchain,
you can use the following command to start GDB::

    $ riscv-none-elf-gdb-py3 -ix tools/pynuttx/gdbinit.py --tui nuttx

To use QEMU for debugging, one should add the parameters ``-s -S`` to the QEMU command line.

For instance::

    $ qemu-system-riscv32 -semihosting -M virt,aclint=on -cpu rv32 -smp 8 -bios none -kernel nuttx -nographic -s -S

Then, in GDB, use the following command to connect to QEMU::

    $ target extended-remote localhost:1234

Debugging Applications in Kernel Mode
-------------------------------------

In kernel mode, only the kernel symbols are loaded by default.

If needed, one should also load the application symbols using the following command::

    $ add-symbol-file <file> <address>

``address`` refers to the ``.text`` section of the application and can be retrieved from the ELF file using the following command::

    $ riscv-none-elf-readelf -WS <file> | grep .text

For instance, to check the ``.text`` section address of the ``hello`` application, use the following command::

    $ riscv-none-elf-readelf -WS ../apps/bin/hello | grep .text
    [ 1] .text             PROGBITS        c0000000 001000 0009e0 00  AX  0   0  2

.. note:: Pay attention that ``riscv-none-elf-readelf`` refers to your toolchain's readelf utility. Adjust accordingly if you are
    using a different toolchain.

Then, look for the ``.text`` section address and use the ``c0000000`` as the address to load the symbols.

For instance, if you want to load the ``hello`` application, you can use the following command in GDB::

    $ add-symbol-file ../apps/bin/hello 0xc0000000

Then, you can set breakpoints, step through the code, and inspect the memory and registers of the applications too.
