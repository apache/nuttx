============
QEMU Intel64
============

.. tags:: arch:x86_64, chip:qemu

This page file describes the contents of the build configurations available
for the NuttX QEMU x86_64 port.

QEMU/KVM
========

QEMU is a generic and open source machine emulator and virtual machine.  Here are
some links (which will probably be mostly outdated by the time your read this):

* Home Page: http://wiki.qemu.org/Main_Page
* Downloads: http://wiki.qemu.org/Download
* Documentation: http://wiki.qemu.org/Manual

KVM is the Linux kernel hypervisor.
It supports creations of virtual machines in Linux systems.
It is usually coupled with Qemu as its I/O supporting layer.

The qemu can be build from source or downloaded from distro repositories.
However, a modern CPU and KVM support are mandatory because the X2APIC is not
available in pure emulator mode.
This mean using this build with qemu in windows or old x86 machine can be
frustrating. In such case, looks the next section and use bochs emulator instead.

Running QEMU
------------

When you created a bootable disk, use command::

    qemu-system-x86_64 -cpu host -enable-kvm -m 2G -cdrom boot.iso -nographic -serial mon:stdio

or, when option ``CONFIG_ARCH_PVHBOOT`` is set, you can use ``-kernel`` argument instead::

    qemu-system-x86_64 -cpu host -enable-kvm -m 2G -kernel nuttx.elf -nographic -serial mon:stdio

This multiplex the qemu console and COM1 to your console.

Use control-a 1 and 2 to switch between.
Use control-a x to terminate the emulation.

P.S. Make sure that you CPU supports the mandatory features. Look at Real machine
section for more information.

For testing the PCI bus and driver layers.  This QEMU configuration can be used
with the pcitest NuttX configuration::

    qemu-system-x86_64  -cpu host,+pcid,+x2apic,+tsc-deadline,+xsave,+rdrand --enable-kvm -smp 1 -m 2G -cdrom boot.iso --nographic -s -no-reboot -device edu -device pci-testdev
  
This will enable the QEMU pci-test and edu PCI test devices which test PIO, MMIO, IRQ, and DMA
functions.  Additionally it will show detailed information about the enumeration of the PCI bus.

If you want to boot using UEFI and TianoCore you will need to add a flag like this to
point at OVMF ``--bios /usr/share/edk2/ovmf/OVMF_CODE.fd``

Bochs
=====

Bochs is also a generic and open source machine emulator and virtualizer.
It does very comprehensive emulation of x86 platform, even the state-of-art processors.
Here are some links (which will probably be mostly outdated by the time your read this):

* Home Page: http://bochs.sourceforge.net

The bochs can be build from source.
Unlike qemu, it does not rely on KVM to support modern hardware features,
therefore it can also be used under Windows.
When building bochs, remember to enable x86-64 support with ``--enable-x86-64``.
If you also want support for SIMD instructions, enable them with ``--enable-avx --enable-evex``.

Running Bochs
-------------

First edit/check the ``.bochsrc``
You can create one in the top-level NuttX directory or bochs will use the one in your $HOME.
Remember to change the CPU model to one with mandatory features and enable the COM port.

* Find and edit (You might adjust the IPS as you machine perform)::

    cpu: model=broadwell_ult, count=1, ips=50000000, reset_on_triple_fault=0, ignore_bad_msrs=0, msrs="msrs.def"
    ata0-master: type=cdrom, path="<PATH TO boot.iso>", status=inserted

* Add::

    com1: enabled=1, mode=file, dev=com1.out

* In the top-level NuttX directory::

    bochs

The emulator will drop into debugger mode.
Enter ``c`` to start the emulation.
COM port output will be in the com1.out file.

Real machine
============

This port can work on real x86-64 machine with a proper CPU.
The mandatory CPU features are:

* TSC DEADLINE or APIC timer or HPET
* PCID
* X2APIC
* legacy serial port support or PCI serial card (AX99100 only supported now)

WARNING: IF you use TSC DEADLINE, make sure that your CPU's TSC DEADLINE timer
is not buggy!

Toolchains
==========

Currently, only the Linux GCC toolchain is tested.
While building on a modern x86_64 PC, the default system GCC can be used.

The toolchain is selected in "x86_64 Toolchain Selection":

* ``CONFIG_X86_64_TOOLCHAIN_GNU_HOST`` (default): the GCC of the host.
* ``CONFIG_X86_64_TOOLCHAIN_GNU_NONE``: a bare-metal ``x86_64-none-elf-``
  GCC toolchain.
* ``CONFIG_X86_64_TOOLCHAIN_CLANG_HOST``: the Clang/LLVM toolchain of the
  host.

Configurations
==============

Common Configuration Notes
--------------------------

1. Each Qemu-intel64 configuration is maintained in a sub-directory
   and can be selected as follow::

     tools/configure.sh qemu-intel64:<subdir>

   Where ``<subdir>`` is one of the configuration sub-directories described in
   the following paragraph.

2. These configurations use the mconf-based configuration tool.  To
   change a configurations using that tool, you should:

   a. Build and install the kconfig-mconf tool.  See nuttx/README.txt
      see additional README.txt files in the NuttX tools repository.

   b. Execute ``make menuconfig`` in nuttx/ in order to start the
      reconfiguration process.

3. By default, all configurations assume the Linux.  This is easily
   reconfigured::

     CONFIG_HOST_LINUX=y

Configuration Sub-Directories
-----------------------------

nsh
---

This configuration provides a basic NuttShell configuration (NSH) with
the default console on legacy UART0 port (base=0x3f8)

nsh_pci
-------

This configuration provides a basic NuttShell configuration (NSH) with
the default console on PCI serial port (AX99100 based card).

nsh_pci_smp
-----------

This is a configuration to run NuttX in SMP mode on hardware with
a PCI serial port card (AX99100).

ostest
------

The "standard" NuttX examples/ostest configuration with
the default console on legacy UART0 port (base=0x3f8)

python
------

This configuration runs the CPython interpreter (``apps/interpreters/python``)
with SMP and networking (e1000) enabled.  It works only with the Make-based
build system.

Command to run the image with user-mode networking::

  qemu-system-x86_64 -m 2G -smp 4 -cpu host -enable-kvm \
  -kernel nuttx -nographic -serial mon:stdio \
  -device e1000,netdev=u0 -netdev user,id=u0

Then start the interpreter from NSH::

  nsh> python

jumbo
-----

This is a QEMU configuration that enables many NuttX features.

Basic command to run the image without additional PCI devices attached::

  qemu-system-x86_64 -m 2G -cpu host -smp 4 -enable-kvm \
  -kernel nuttx -nographic -serial mon:stdio

Command to run the image with some xHCI devices attached::

  qemu-system-x86_64 -m 4G -smp 4 -cpu host -enable-kvm \
  -kernel nuttx -serial mon:stdio -chardev pty,id=ch1 \
  -device qemu-xhci -device usb-mouse -device usb-kbd

Command to run the image with e1000 NIC device with TAP::

  qemu-system-x86_64 -m 2G -smp 4 -cpu host -enable-kvm \
  -kernel nuttx -nographic -serial mon:stdio \
  -device e1000,netdev=mynet0 \
  -netdev tap,id=mynet0,ifname=tap0,script=no,downscript=no

knsh_romfs
----------

This is similar to the ``nsh`` configuration except that NuttX
is built as a kernel-mode, monolithic module, and the user applications
are built separately. It uses ROMFS to load the user-space applications.
This is intended to run on QEMU with COM serial port support.

Steps to build kernel image with user-space apps in ROMFS::

    ./tools/configure.sh qemu-intel64/knsh_romfs
    make -j
    make export -j
    pushd ../apps
    ./tools/mkimport.sh -z -x ../nuttx/nuttx-export-*.tar.gz
    make import -j
    ./tools/mkromfsimg.sh
    mv boot_romfsimg.h ../nuttx/arch/x86_64/src/board/romfs_boot.c
    popd
    make -j

With CMake the user-space applications and the ROMFS image are built as
part of the normal build (``genromfs`` and ``xxd`` must be available on
the host)::

    cmake -B build -GNinja -DBOARD_CONFIG=qemu-intel64/knsh_romfs .
    cmake --build build

Then run the image with::

    qemu-system-x86_64 -cpu host -enable-kvm -m 2G -kernel build/nuttx \
        -nographic -serial mon:stdio

The applications are installed to ``build/bin`` and mounted from ROMFS
at ``/system/bin``. The configuration does not set ``CONFIG_PATH_INITIAL``,
so start applications with an absolute path (``/system/bin/hello``) or
enable ``CONFIG_LIBC_ENVPATH`` and ``CONFIG_PATH_INITIAL="/system/bin"``
to resolve bare command names.

knsh_romfs_pci
--------------

This is similar to the ``knsh_romfs`` configuration except that it is intended
to run on a bare metal Intel hardware with PCI serial port support.

lvgl
----

LVGL demo example that demonstrates x86_64 framebuffer feature.

fb
---

Configuration that enables NuttX framebuffer examples.

nxterm
------

This configuration starts NSH in a full-screen NXTerm and selects the first
supported PCI 16550 device, allowing the same image to use QEMU's PCI serial
device or a supported PCI serial card on real hardware.  A serial NSH is used
as a fallback if the framebuffer console cannot start.

Create a Multiboot2 ISO and run it with a PCI serial device, xHCI controller,
and USB keyboard::

  qemu-system-x86_64 -cpu host -enable-kvm -m 2G -smp 4 \
      -cdrom boot.iso -vga std -display gtk -no-reboot \
      -chardev stdio,id=pciser,signal=off \
      -device pci-serial,chardev=pciser \
      -device qemu-xhci,id=xhci -device usb-kbd,bus=xhci.0

mw
--

Microwindows demo configuration using framebuffer, USB HID keyboard in event
mode (``/dev/kbda``), and USB HID mouse.

Build the demo with::

   cd nuttx
   tools/configure.sh qemu-intel64:mw
   make -j$(nproc)

The build produces a flat ``nuttx.elf`` image.  To run it on QEMU you need a
bootable ISO with GRUB2:

#. Create the ISO directory structure::

      mkdir -p iso/boot/grub

#. Write ``grub.cfg``::

      echo 'set timeout=0'          > iso/boot/grub/grub.cfg
      echo 'set default=0'         >> iso/boot/grub/grub.cfg
      echo 'menuentry "kernel" {'  >> iso/boot/grub/grub.cfg
      echo '  multiboot2 /boot/nuttx.elf' >> iso/boot/grub/grub.cfg
      echo '}'                     >> iso/boot/grub/grub.cfg

#. Copy ``nuttx.elf`` and create the ISO::

      cp nuttx.elf iso/boot/
      grub-mkrescue -o boot.iso iso

#. Run QEMU (omit ``-nographic`` so the framebuffer window opens)::

      qemu-system-x86_64 -cpu host -enable-kvm -m 2G -cdrom boot.iso

The pre-built config sets ``CONFIG_INIT_ENTRYPOINT="mwdemo_main"`` so the
demo starts immediately.  See
:doc:`/applications/graphics/microwindows/index` for Microwindows details.

nanox
-----

Nano-X configuration that boots directly into the ``nxterm`` terminal
emulator, using framebuffer, USB HID keyboard in event mode (``/dev/kbda``),
and USB HID mouse.  See :doc:`/applications/graphics/microwindows/index` for
details.

eth_note
--------

Configuration demonstrates Note over e1000 network device.

eth_syslog
----------

Configuration demonstrates Syslog over e1000 network device.

eth_gdbstub
-----------

Configuration demonstrates GDBSTUB over e1000 network device.

eth_console
-----------

Configuration demonstrates Console over e1000 network device.

can_console
-----------

Configuration demonstrates Console over CAN ISO-TP on the Kvaser PCI CAN
device. Run QEMU with ``-object can-bus,id=canbus0 -object
can-host-socketcan,id=canhost0,if=can0,canbus=canbus0 -device
kvaser_pci,canbus=canbus0`` and connect to the console from the host with
``tools/isotp_pty.py can0 7d0 7d1``.
