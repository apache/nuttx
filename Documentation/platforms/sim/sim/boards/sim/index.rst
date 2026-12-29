======================
NuttX Simulation (SIM)
======================

.. tags:: arch:sim, chip:sim

This documentation page describes the contents of the build configurations
available for the NuttX "sim" target. The sim target is a NuttX port that runs
as a user-space program under Linux, Cygwin, or macOS. It is a very "low
fidelity" embedded system simulation: This environment does not support any kind
of asynchronous events; there are nothing like interrupts in this context.
Therefore, there can be no preempting events.

The sim target is used primarily as a development and test platform for new RTOS
features. It is also of academic interest. However, it has no known real-world
application.

Fake Interrupts
---------------

In order to get timed behavior, the system timer "interrupt handler" is called
from the sim target's IDLE loop. The IDLE runs whenever there is no other
task running. So, for example, if a task calls ``sleep()``, then that task will
suspend wanting for the time to elapse. If nothing else is available to run,
then the IDLE loop runs and the timer increments, eventually re-awakening the
sleeping task.

Context switching is based on logic similar to ``setjmp()`` and ``longjmp()``.

Timing Fidelity
---------------

.. note::

   The sim target's IDLE loop to delay on each call so that the system "timer
   interrupt" is called at a rate approximately correct for the system timer
   tick rate. This option can be enabled with ``CONFIG_SIM_WALLTIME_SIGNAL``
   which will drive the entire simulation by using a host timer that ticks at
   ``CONFIG_USEC_PER_TICK``. This option will no longer deliver 'tick' events
   from Idle task and it will generate them from the host signal handler.
   Another option is to use ``CONFIG_SIM_WALLTIME_SLEEP`` which will enable the
   tick events to be delayed from the Idle task by using a host sleep call.

.. _sim_babblesim_time:

BabbleSim Discrete Time
-----------------------

The Linux ``sim`` target can optionally use a BabbleSim PHY process as the
monotonic time source.  This is useful for tests where a NuttX host-side stack
and other BabbleSim devices need to advance in the same discrete-time domain.

Enable ``CONFIG_SIM_BSIM_TIME`` together with ``CONFIG_SIM_WALLTIME_SLEEP``.
This mode is available only on Linux hosts and is not supported with SMP or
``CONFIG_SIM_WALLTIME_SIGNAL``.

When ``CONFIG_SIM_BSIM_TIME`` is enabled, the build needs the BabbleSim
component headers and libraries:

.. code:: console

   $ export BSIM_OUT_PATH=/path/to/bsim
   $ export BSIM_COMPONENTS_PATH=${BSIM_OUT_PATH}/components

``BSIM_LIBS_DIR`` may be used instead of ``BSIM_OUT_PATH`` when the BabbleSim
shared libraries are installed in a non-default directory.

When ``CONFIG_SIM_BSIM_TIME`` is enabled, the simulator connects to the
BabbleSim PHY at startup:

.. code:: console

   $ ./nuttx --sim-bsim-sid=default \
       --sim-bsim-pid=2G4 \
       --sim-bsim-dev=0

The BabbleSim PHY process must be started separately by the test runner before
launching the NuttX simulator.

The runtime options override ``CONFIG_SIM_BSIM_SIM_ID``,
``CONFIG_SIM_BSIM_PHY_ID``, and ``CONFIG_SIM_BSIM_DEVICE_NBR``.

For a complete two-device Bluetooth example using virtual Controllers,
see :ref:`simulator_bluetooth_testing`.

Debugging
=========

One of the best reasons to use the simulation is that is supports great Linux-
based debugging. Here are the steps to follow in order to use the Linux ``ddd``
graphical front-end to GDB:

1. Enable debug symbols by ensuring ``CONFIG_DEBUG_SYMBOLS=y``. You can enable
   this via the Kconfig menu (``make menuconfig``).

2. Re-build NuttX:

   .. code:: console

      $ cd <NuttX-Directory>
      $ make clean
      $ make

3. Then start the debugging:

   .. code:: console

      $ ddd nuttx &
      gdb> b user_start
      gdb> r

.. note::

   This above steps work fine on Linux, Cygwin, and macOS. On Cygwin, you will
   need to start the Cygwin-X server before running ``ddd``. On macOS, it's
   probably easier to use ``lldb`` instead of ``gdb``.

S2OPC
=====

The ``sim:s2opc`` configuration provides the S2OPC OPC UA server example.
Build it from the NuttX source directory::

  $ ./tools/configure.sh -l sim:s2opc
  $ make -j

An out-of-tree CMake build is also supported::

  $ cmake -B build -DBOARD_CONFIG=sim:s2opc -GNinja
  $ cmake --build build

The simulator attaches its TAP device to a host bridge named ``s2opc0``.
Create the bridge and assign the host address::

  $ sudo ip link add s2opc0 type bridge
  $ sudo ip address add 10.0.0.1/24 dev s2opc0
  $ sudo ip link set s2opc0 up

Start NuttX with permission to create the TAP device, then start the server::

  $ ./nuttx
  nsh> ping 10.0.0.1
  nsh> s2opc

From another host terminal, read the standard server time node::

  $ uaread -u opc.tcp://10.0.0.2:4841 -n i=2258

Press Ctrl-C at the NSH terminal to stop the server.  After testing, stop
NuttX and remove the bridge::

  $ sudo ip link delete s2opc0

See :doc:`/applications/examples/s2opc/index` for command-line overrides and
:doc:`/applications/netutils/s2opc/index` for toolkit configuration.

Issues
======

64-Bit Issues
-------------

As mentioned above, context switching is based on logic like ``setjmp()`` and
``longjmp()``. This context switching is available for 32-bit and 64-bit
targets.

You must, however, set the correct target in the configuration before you build:
``CONFIG_HOST_X86_64`` or ``CONFIG_HOST_X86`` for 64- and 32-bit targets,
respectively. On a 64-bit machine, you can also force the 32-bit build with
``CONFIG_SIM_M32=y`` (which does not seem to be supported by more contemporary
x86_64 compilers).

There are other 64-bit issues as well. For example, addresses are retained in
32-bit unsigned integer types in a few places. On a 64-bit machine, the 32- bit
address storage may corrupt 64-bit addressing.

.. note::

    This is really a bug; addresses should not be retained in ``uint32_t`` types
    but rather in ``uintptr_t`` types to avoid issues just like this.

Compiler differences
--------------------

Operator new:

* Problem: 'operator new' takes ``size_t ('...')`` as first parameter
* Workaround: Add ``-fpermissive`` to the compilation flags

Stack Size Issues
-----------------

When you run the NuttX simulation, it uses stacks allocated by NuttX from the
NuttX heap. The memory management model is exactly the same in the simulation
as in a real, target system. This is good because this produces a higher
fidelity simulation.

However, when the simulation calls into the host OS libraries, it will still
use these small simulation stacks. This happens, for example, when you call
into the system to get and put characters to the console window or when you
make X11 calls into the system. The programming model within those libraries
will assume the host OS environment where the stack size grows dynamically
and not the small, limited stacks of a deeply embedded system.

As a consequence, those system libraries may allocate large data structures on
the stack and overflow the small NuttX stacks. X11, in particular, requires
large stacks. If you are using X11 in the simulation, make sure that you set
aside a "lot" of stack for the X11 library calls (maybe 8 or 16Kb). The stack
size for the thread that begins with user start is controlled by the
configuration setting ``CONFIG_INIT_STACKSIZE``; you may need to increase this
value to larger number to survive the X11 library calls.

If you are running X11 applications such as NSH add-on programs, then the stack
size of the add-on program is controlled in another way. Here are the steps for
increasing the stack size in that case:

.. code:: console

   $ cd ../apps/builtin    # Go to the builtin apps directory
   $ vi builtin_list.h     # Edit this file and increase the stack size of the add-on
   $ rm .built *.o         # This will force the builtin apps logic to rebuild

Symbol Collisions
-----------------

The simulation build is a two pass build:

1. On the first pass, an intermediate, partially relocatable object is created
   called ``nuttx.rel``. This includes all of the files that are part of the
   NuttX "domain."

2. On the second pass, the files which are in the host OS domain are built and
   then linked with ``nuttx.rel`` to generate the simulation program.

NuttX is a POSIX compliant RTOS and is normally built on a POSIX compliant host
environment (like Linux, Cygwin, or macOS). As a result, the same symbols are
exported by both the NuttX domain and the host domain. How can we keep them
separate?

This is done using the special file ``nuttx-name.dat``. This file just contains
a mapping of original function names to new function names. For example, the
NuttX ``printf()`` will get the new name ``NXprintf()``.

This ``nuttx-names.dat`` file is used by the ``objcopy`` program between pass 1
and pass 2 to rename all of the symbols in the ``nuttx.rel`` object so that they
do not collide with names provided by the host OS in the host PC domain.

Occasionally, as you test new functionality, you will find that you need to add
more names to the ``nuttx-names.dat`` file. If there is a missing name mapping
in ``nuttx-names.dat``, the symptoms may be very obscure and difficult to debug.
What happens in this case is that when logic in ``nuttx.rel`` intended to call
the NuttX domain function, it instead calls into the host OS function of the
same name.

Often you can survive such events. For example, it really should not matter
which version of ``strlen()`` you call. Other times, it can cause subtle,
mysterious errors. Usually, however, callng the wrong function in the wrong OS
results in a fatal crash.

On macOS, instead of ``objcopy``, ``-unexported_symbols_list`` linker option is
used to hide symbols in the NuttX domain, using the same list of symbols from
``nuttx-name.dat``.

Networking Issues
-----------------

Please issue these commands to setup the reliable network on Ubuntu:

.. code:: console

   $ sudo apt-get -y install net-tools
   $ sudo nuttx/tools/simbridge.sh eth0 on

Here are some tips you may need:

1. Must launch the executable with the root permission
2. Have to use virtual machine if host is in corporation network
3. Configure the network adapter in NAT mode if virtual machine is used

X11 Issues
----------

There is an X11-based framebuffer driver that you can use to exercise the
NuttX graphics subsystem on the simulator (see the sim/nx11 configuration
below). This may require a lot of tinkering to get working, depending upon
where your X11 installation stores libraries and header files and how it names
libraries.

For example, on Ubuntu 9.09, I had to do the following to get a clean build:

.. code:: console

   $ cd /usr/lib/
   $ sudo ln -s libXext.so.6.4.0 libXext.so

.. note::

   I also get a segmentation fault at the conclusion of the NX test; that will
   need to get looked into as well.

.. note::

   You may need issue this command with the latest Ubuntu before launch:

   .. code:: console

      $ sudo xhost +

Cygwin64 Issues
---------------

There are some additional issues using the simulator with Cygwin64. Below is
the summary of the changes that I had to make to get the simulator working in
that environment:

1. ``CONFIG_HOST_X86_64=y``, ``CONFIG_SIM_M32=n``

   Need to select X64_64. Cygwin64 tools do not seem to support any option
   to build a 32-bit target.

2. ``CONFIG_SIM_CYGWIN_DECORATED=n``

   Older versions of Cygwin tools decorated C symbol names by adding an
   underscore to the beginning of the symbol name. Newer versions of Cygwin do
   not seem to do this. Deselecting ```CONFIG_SIM_CYGWIN_DECORATED``` will
   select the symbols without the leading underscore as needed by the Cygwin64
   toolchain.

   How do you know if you need this option? You could look at the generated
   symbol tables to see if there are underscore characters at the beginning
   of the symbol names. Or, if you need this option, the simulation will not
   run. It will crash early, probably in some function due to the failure to
   allocate memory.

   In this case, when I tried to run nutt.exe from the command line, it
   exited silently. Running with GDB I get the following (before hitting a
   breakpoint at ``main()``):

   .. code:: console

      (gdb) r
      Starting program: /cygdrive/c/Users/Gregory/Documents/projects/nuttx/master/nuttx/nuttx.exe
      [New Thread 6512.0xda8]
      [New Thread 6512.0x998]
            1 [main] nuttx 6512 C:\Users\Gregory\Documents\projects\nuttx\master\nuttx\nuttx.exe: *** fatal error - Internal error: Out of memory for new path buf.
          736 [main] nuttx 6512 cygwin_exception::open_stackdumpfile: Dumping stack trace to nuttx.exe.stackdump
      [Thread 6512.0x998 exited with code 256]
      [Inferior 1 (process 6512) exited with code 0400]

4. ``CONFIG_SIM_X8664_SYSTEMV=n``, ``CONFIG_SIM_X8664_MICROSOFT=y``

   Select Microsoft x64 calling convention.

   The Microsoft x64 calling convention is followed on Microsoft Windows and
   pre-boot UEFI (for long mode on x86-64). It uses registers ``RCX``, ``RDX``,
   ``R8``, R9 for the first four integer or pointer arguments (in that order),
   and ``XMM0``, ``XMM1``, ``XMM2``, ``XMM3`` are used for floating point
   arguments. Additional arguments are pushed onto the stack (right to left).
   Integer return values (similar to x86) are returned in RAX if 64 bits or
   less. Floating point return values are returned in ``XMM0``. Parameters less
   than 64 bits long are not zero extended; the high bits are not zeroed.

SMP
---

This configuration has basic support for SMP testing. The simulation supports
the emulation of multiple CPUs by creating multiple pthreads, each running a
copy of the simulation in the same process address space.

You can enable SMP for ostest configuration by enabling these config options:

.. code: diff

   +CONFIG_SPINLOCK=y
   +CONFIG_SMP=y
   +CONFIG_NCPUS=2

And you can enable some additional debug output with:

.. code:: diff

   -# CONFIG_DEBUG_SCHED is not set
   +CONFIG_DEBUG_SCHED=y

   -# CONFIG_SCHED_INSTRUMENTATION is not set
   -# CONFIG_SCHED_INSTRUMENTATION_SWITCH is not set
   +CONFIG_SCHED_INSTRUMENTATION=y
   +CONFIG_SCHED_INSTRUMENTATION_SWITCH=y

The SMP configuration will run with ``CONFIG_NCPUS=1``. In this case there
is, of course, no multi-CPU processing, but this does verify the correctness of
some of the basic SMP logic.

BASIC
=====

I have used the ``sim:nsh`` configuration to test Michael Haardt's BASIC
interpreter that you can find at ``apps/interpreters/bas``.

Bas is an interpreter for the classic dialect of the programming language BASIC.
It is pretty compatible to typical BASIC interpreters of the 1980s, unlike some
other UNIX BASIC interpreters, that implement a different syntax, breaking
compatibility to existing programs. Bas offers many ANSI BASIC statements for
structured programming, such as procedures, local variables and various loop
types. Further there are matrix operations, automatic LIST indentation and many
statements and functions found in specific classic dialects. Line numbers are
not required.

There is also a test suite for the interpreter that can be found at
``apps/examples/bastest``.

Usage
-----

This setup will initialize the BASIC test (optional). This will mount a ROMFS
file system at ``/mnt/romfs`` that contains the BASIC test files:

.. code:: console

   nsh> bastest
   Registering romdisk at /dev/ram6
   Mounting ROMFS filesystem at target=/mnt/romfs with source=/dev/ram6
   nsh>

The interactive interpreter is started like:

.. code:: console

   nsh> bas
   bas 2.4
   Copyright 1999-2014 Michael Haardt.
   This is free software with ABSOLUTELY NO WARRANTY.
   >

Ctrl-D exits the interpreter. The test programs can be ran like this:

.. code:: console

   nsh> bastest
   Registering romdisk at /dev/ram0
   Mounting ROMFS filesystem at target=/mnt/romfs with source=/dev/ram0
   nsh> bas /mnt/romfs/test01.bas
    1
   hello
    0.0002
    0.0000020
    0.0000002

   nsh>

Or you can load a test into memory and execute it interactively:

.. code:: console

   nsh> bas
   bas 2.4
   Copyright 1999-2014 Michael Haardt.
   This is free software with ABSOLUTELY NO WARRANTY.
   > load "/mnt/romfs/test01.bas"
   > run
    1
   hello
    0.0002
    0.0000020
    0.0000002
   >

Configurations
==============

Each configuration is maintained in a sub-directory and can be selected as
follows:

.. code:: console

   $ ./tools/configure.sh sim:<config>

Where ``<config>`` is one of the configurations listed below.

Before building, make sure that the configuration is correct for your host
platform.

1. Linux, 32-bit CPU:

   * ``CONFIG_HOST_LINUX=y``
   * ``CONFIG_HOST_WINDOWS=n``
   * ``CONFIG_HOST_X86=y``
   * ``CONFIG_HOST_X86_64=n``
   * ``CONFIG_HOST_ARM64=n``

2. Linux, 64-bit CPU, 32-bit build:

   * ``CONFIG_HOST_LINUX=y``
   * ``CONFIG_HOST_WINDOWS=n``
   * ``CONFIG_HOST_X86=n``
   * ``CONFIG_HOST_X86_64=y``
   * ``CONFIG_HOST_ARM64=n``
   * ``CONFIG_SIM_X8664_MICROSOFT=n``
   * ``CONFIG_SIM_X8664_SYSTEMV=y``
   * ``CONFIG_SIM_M32=y``

3. Linux, 64-bit CPU, 64-bit build:

   * ``CONFIG_HOST_LINUX=y``
   * ``CONFIG_HOST_WINDOWS=n``
   * ``CONFIG_HOST_X86=n``
   * ``CONFIG_HOST_X86_64=y``
   * ``CONFIG_HOST_ARM64=n``
   * ``CONFIG_SIM_X8664_MICROSOFT=n``
   * ``CONFIG_SIM_X8664_SYSTEMV=y``
   * ``CONFIG_SIM_M32=n``

4. Cygwin, 32-bit:

   * ``CONFIG_HOST_LINUX=n``
   * ``CONFIG_HOST_WINDOWS=y``
   * ``CONFIG_WINDOWS_CYGWIN=y``
   * ``CONFIG_HOST_X86=y``
   * ``CONFIG_HOST_X86_64=n``
   * ``CONFIG_HOST_ARM64=n``

5. Cygwin64, 64-bit, 32-bit build

   I don't believe this configuration is supported by Cygwin64.

6. Cygwin64, 64-bit, 64-bit build:

   * ``CONFIG_HOST_LINUX=n``
   * ``CONFIG_HOST_WINDOWS=y``
   * ``CONFIG_WINDOWS_CYGWIN=y``
   * ``CONFIG_HOST_X86=n``
   * ``CONFIG_HOST_X86_64=y``
   * ``CONFIG_HOST_ARM64=n``
   * ``CONFIG_SIM_X8664_MICROSOFT=y``
   * ``CONFIG_SIM_X8664_SYSTEMV=n``
   * ``CONFIG_SIM_M32=n``

7. macOS, 64-bit, 64-bit build:

   * ``CONFIG_HOST_LINUX=n``
   * ``CONFIG_HOST_MACOS=y``
   * ``CONFIG_HOST_WINDOWS=n``
   * ``CONFIG_HOST_X86=n``
   * ``CONFIG_HOST_X86_64=y``
   * ``CONFIG_HOST_ARM64=n``
   * ``CONFIG_SIM_X8664_MICROSOFT=n``
   * ``CONFIG_SIM_X8664_SYSTEMV=y``
   * ``CONFIG_SIM_M32=n``

8. macOS M1, 64-bit, 64-bit build:

   * ``CONFIG_HOST_LINUX=n``
   * ``CONFIG_HOST_MACOS=y``
   * ``CONFIG_HOST_WINDOWS=n``
   * ``CONFIG_HOST_X86=n``
   * ``CONFIG_HOST_X86_64=n``
   * ``CONFIG_HOST_ARM64=y``
   * ``CONFIG_SIM_X8664_MICROSOFT=n``
   * ``CONFIG_SIM_X8664_SYSTEMV=y``
   * ``CONFIG_SIM_M32=n``

9. Linux ARM64, 64-bit, 64-bit build:

   * ``CONFIG_HOST_LINUX=y``
   * ``CONFIG_HOST_MACOS=n``
   * ``CONFIG_HOST_WINDOWS=n``
   * ``CONFIG_HOST_X86=n``
   * ``CONFIG_HOST_X86_64=n``
   * ``CONFIG_HOST_ARM64=y``
   * ``CONFIG_SIM_X8664_MICROSOFT=n``
   * ``CONFIG_SIM_X8664_SYSTEMV=y``
   * ``CONFIG_SIM_M32=n``

.. todo::

   Not all of the available sim configurations are documented below.

adb
---

A simple demo show how to config adb.

.. code:: console

   $ ./nuttx
   NuttShell (NSH) NuttX-10.2.0
   nsh> adbd &
   adbd [2:100]

You can use the normal adb command from host:

.. code:: console

   $ adb kill-server
   $ adb connect localhost:5555
   $ adb shell

alsa
----

This configuration enables testing audio applications on NuttX by
implementing an audio-like driver that uses ALSA to forward the audio to
the host system. It also enables the `hostfs` to enable direct access to
the host system's files mounted on the simulator. The ALSA audio driver
allows uncompressed PCM files - as well as MP3 files - to be played.

To check the audio devices:

.. code:: console

   $ ./nuttx
   NuttShell (NSH) NuttX-10.4.0
   nsh> ls /dev/audio
   /dev/audio:
   pcm0c
   pcm0p
   pcm1c
   pcm1p

* ``pcm0c`` represents the device to capture uncompressed PCM audio
* ``pcm0p`` represents the device to playback uncompressed PCM files
* ``pcm1c`` represents the device to capture MP3-encoded audio
* ``pcm1p`` represents the device to playback MP3-encoded files

**Mounting Files from Host System**

To mount files from the host system and enable them to be played in the sim:

.. code:: console

   nsh> mount -t hostfs -o fs=/path/to/audio/files/ /host
   nsh> ls /host
   /host:
   mother.mp3
   mother.wav
   .
   ..

**Playing uncompressed-PCM files**

To play uncompressed-PCM files, we can use ``nxplayer``'s ``playraw`` command. We
need 1) select the appropriate audio device to playback this file and 2) know in
advance the file's parameters (channels, bits/sample and sampling rate):

.. code:: console

   nsh> nxplayer
   NxPlayer version 1.05
   h for commands, q to exit

   nxplayer> device /dev/audio/pcm0p
   nxplayer> playraw /host/mother.wav 2 16 44100

In this example, the file ``mother.wav`` is a stereo (2-channel), 16 bits/sample
and 44,1KHz PCM-encoded file.

**Playing MP3-encoded files**

To play MP3 files, we can use ``nxplayer``'s ``play`` command directly.
We only need to select the appropriate audio device to playback this file:

.. code:: console

   nsh> nxplayer
   NxPlayer version 1.05
   h for commands, q to exit

   nxplayer> device /dev/audio/pcm1p
   nxplayer> play /host/mother.mp3

baromonitor
-----------

This configuration includes LVGL graphics over the X11 frame buffer interface,
and includes the :doc:`baromonitor </applications/examples/baromonitor/index>`
example. It also includes the ``uorb_generator`` (see
:doc:`/applications/system/uorb/index`) for generation of fake barometer data to
test with.

You may wish to test the example by doing the following (this will only show
static data):

.. code:: console

   nsh> uorb_generator -n 10000 -r 1 -s -t sensor_baro0 timestamp:23191100,pressure:999.12,temperature:26.34 &
   nsh> baromonitor

bluedroid
---------

The Bluedroid host stack of nuttx-apps
(:doc:`/applications/wireless/bluedroid/index`) and its ``bluedroid``
command, on a Bluetooth controller outside the simulator. The simulated
UART ``/dev/ttySIM0`` carries the stack's H4 traffic. It opens a host
pseudoterminal (``CONFIG_SIM_UART_PTY``), a new one each time it is
opened, and prints its name. Join it to the controller, for instance with
``socat`` to a serial port wired to a controller that is ready (firmware
loaded, at the port's speed), or to a TCP relay of one::

  $ ./nuttx
  nsh> bluedroid
  /dev/ttySIM0 connected to pseudotty: /dev/pts/5

and, on the host, while the command waits for the controller::

  $ socat /dev/pts/5,rawer /dev/ttyUSB0,rawer,b115200,crtscts=1

The command then shows what it read::

  HCI version 9 revision 0x017e, LMP version 9 subversion 0x6119, manufacturer 0x0131
  Address: 11:22:33:44:55:66
  Name: ESP32

``bluedroid play <address> [seconds]`` also plays a melody to an A2DP
sink. The stack keeps its settings and bonds in ``/tmp/bluedroid``, which
lasts until the simulator exits.

bluetooth
---------

Supports some very limited, primitive, low-level debug of the Bluetooth stack
using the Bluetooth "Swiss Army Knife" at ``apps/wireless/bluetooth/btsak`` and
the NULL Bluetooth device at ``drivers/wireless/bluetooth/bt_null.c``.

There is also support on a Linux Host for attaching the bluetooth hardware from
the host to the NuttX bluetooth stack via the HCI Socket interface over the User
Channel. This is enabled in the bthcisock configuration. In order to use this
with the configured default HCI device, you must give the ``nuttx`` ELF
additional capabilities:

.. code:: console

   $ sudo setcap 'cap_net_raw,cap_net_admin=eip' ./nuttx

The default HCI device is selected by ``CONFIG_SIM_HCISOCKET_DEVID``. It may be
overridden at runtime with ``--bt-dev=hciN``:

.. code:: console

   $ ./nuttx --bt-dev=hci1

You can then monitor the BlueZ HCI traffic on the host with WireShark or
``btmon``:

.. code:: console

   $ sudo btmon

The sim target can also connect to an HCI H:4 stream exposed through a Unix
domain socket by passing an absolute socket path:

.. code:: console

   $ ./nuttx --bt-dev=/tmp/hci0.sock

This Unix socket mode does not require a BlueZ HCI device. Since ``nuttx`` only
connects to a normal Unix domain socket, the ``nuttx`` process does not need to
run as root and does not need the ``setcap`` command above. This is useful when
the controller is provided by another host process, or when a UART controller is
bridged into a Unix socket with a tool such as ``socat``:

.. code:: console

   $ socat UNIX-LISTEN:/tmp/hci0.sock,fork,reuseaddr \
       /dev/ttyACM0,b1000000,raw,echo=0,crtscts=1

The process listening on the socket must be started before NuttX. If that
process opens a real UART device, it still needs permission to access that UART
device.

For advertising, scanning, and connection tests without Bluetooth hardware,
see :ref:`simulator_bluetooth_testing`.

bridge
------

Ethernet bridge test configuration with two TAP network devices, the bridge
support (``CONFIG_NET_BRIDGE``), ``brctl``, ``ping`` and ``iperf``.  The
network devices stay down at boot.  See :doc:`/os/networking/bridge` for how
to bridge the two TAP devices and test the bridge from the Linux host.

configdata
----------

A unit test for the MTD configuration data driver.

cxxtest
-------

The C++ standard library test at ``apps/testing/cxxtest`` configuration. This
test is used to verify the uClibc++ port to NuttX.

.. note::

  Before you can use this example, you must first install the uClibc++ C++
  library. This is located outside of the NuttX source tree in the NuttX
  uClibc++ GIT repository. See the README.txt file there for instructions on
  how to install uClibc++

.. note::

   At present (2012/11/02), exceptions are disabled in this example
   (``CONFIG_CXX_EXCEPTION=n``). It is probably not necessary to disable
   exceptions.

.. note::

   Unfortunately, this example will not run now.

   The reason that the example will not run on the simulator has to do with when
   static constructors are enabled: In the simulator it will attempt to execute
   the static constructors before ``main()`` starts. BUT... NuttX is not
   initialized and this results in a crash.

   To really use this example, I will have to think of some way to postpone
   running C++ static initializers until NuttX has been initialized.

dropbear
--------

This configuration runs the `Dropbear <https://matt.ucc.asn.au/dropbear/dropbear.html>`__
SSH server (see :doc:`/applications/netutils/dropbear/index`) on the simulator,
so it can be tested without real hardware. NSH starts the daemon automatically
at boot (``CONFIG_NSH_DROPBEAR``).

The simulator reaches the host network through the TAP device
(``CONFIG_SIM_NETDEV``); see :doc:`/platforms/sim/network_linux` for the
details. In short, build and prepare the host with:

.. code:: console

   $ ./tools/configure.sh sim:dropbear
   $ make
   $ # necessary on recent Linux distributions
   $ sudo setcap cap_net_admin+ep ./nuttx
   $ # replace eth0 with your Ethernet or wireless interface
   $ sudo ./tools/simhostroute.sh eth0 on
   $ ./nuttx

The defconfig preconfigures the simulation address ``10.0.1.2`` with default
router ``10.0.1.1``, matching the network that ``simhostroute.sh`` creates on
the host, so no manual ``ifconfig`` is needed. Add a user account (the
password file is created on the first ``useradd``):

.. code:: console

   nsh> useradd admin mypassword

Then open an SSH session from the host — Dropbear listens on port 2222
(``CONFIG_NETUTILS_DROPBEAR_PORT``) — and run NSH commands remotely over a
pseudo-terminal (``CONFIG_PSEUDOTERM``):

.. code:: console

   $ ssh -p 2222 admin@10.0.1.2
   admin@10.0.1.2's password:
   nsh>

.. note::

   The host key (``/tmp/dropbear_ecdsa_host_key``) and the user database
   (``/tmp/passwd``) live on the volatile ``/tmp`` file system, so both are
   recreated on every run: the ``useradd`` step must be repeated after each
   boot, and OpenSSH clients will warn that the host key changed between
   runs. For local testing the check can be relaxed with::

      $ ssh -p 2222 -o UserKnownHostsFile=/dev/null -o StrictHostKeyChecking=no admin@10.0.1.2

fb
--

A simple configuration used for some basic (non-graphic) debug of the
framebuffer character drivers using ``apps/examples/fb``.

httpserver
----------

This configuration has the HTTP server example
(:doc:`/applications/examples/httpserver/index`). It uses the network of the host
through usrsock, so it needs no TAP device and no privileges::

    $ ./nuttx
    nsh> httpserver &
    HTTP server on port 8080

Then open http://localhost:8080 in a browser. The server is also visible to the
other computers of the network.

The page shows the tasks and the heap. The network of the host has no interface in
NuttX, so that part is disabled.

igmpproxy
---------

This is an NSH configuration that runs the IGMP proxy, ``igmpproxy``, between
two TAP devices: ``eth0`` is the upstream and ``eth1`` the downstream. The
simulator needs the ``CAP_NET_ADMIN`` capability to create the TAP devices, or
root.

``eth0`` has the address 10.0.0.2 and comes up at start. Give ``eth1`` an
address in the subnet of the receivers and start the proxy:

.. code:: console

   nsh> ifconfig eth1 10.0.1.2 netmask 255.255.255.0
   nsh> ifup eth1
   nsh> igmpproxy -u eth0 -d eth1 &

ipforward
---------

This is an NSH configuration that includes a simple test of the NuttX IP
forwarding logic using ``apps/examples/ipforward``. That example uses two TUN
network devices to represent two networks. The test then sends packets from one
network destined for the other network. The NuttX IP forwarding logic will
recognize that the received packets are not destined for it and will forward the
logic to the other TUN network. The application logic then both sends the
packets on one network and receives and verifies the forwarded packet received
on the other network. The received packets differ from the sent packets only in
that the hop limit (TTL) has been decremented.

Be default, this test will forward TCP packets. The test can be modified to
support forwarding of ICMPv6 multicast packets with these changes to the
configuration:

.. code:: diff

   -CONFIG_EXAMPLES_IPFORWARD_TCP=y
   +CONFIG_EXAMPLES_IPFORWARD_ICMPv6=y

   +CONFIG_NET_ICMPv6=y
   +CONFIG_NET_ICMPv6_SOCKET=y
   +CONFIG_NET_ETHERNET=y
   +CONFIG_NET_IPFORWARD_BROADCAST=y

Additional required settings will also be selected when you manually select
the above via ``make menuconfig``.

loadable
--------

This configuration provides an example of loadable apps. It cannot be used with
any Windows configuration, however, because Windows does not use the ELF format.

This is the key part of the configuration:

.. code:: diff

   +CONFIG_PATH_INITIAL="/system/bin"
   +CONFIG_INIT_FILEPATH="/system/bin/nsh"

The shell is loaded from the ELF, but you can also run any of the ELFs that are
in ``/system/bin`` as they are on the ``PATH``.

minibasic
---------

This configuration was used to test the Mini Basic port at
``apps/interpreters/minibasic``.

module
------

This is a configuration to test ``CONFIG_LIBC_ELF`` with 64-bit modules. This
has ``apps/examples/module`` enabled. This configuration is intended for 64-bit
host OS.

module32
--------

This is a configuration to test ``CONFIG_LIBC_ELF`` with ``CONFIG_SIM_M32`` and
32-bit modules. This has ``apps/examples/module`` enabled. This configuration is
intended for 64-bit host OS.

mount
-----

Configures to use ``apps/examples/mount``.

mtdpart
-------

This is the ``apps/examples/mtdpart`` test using a MTD RAM driver to simulate
the FLASH part.

mtdrwb
------

This is the ``apps/examples/mtdrwb`` test using a MTD RAM driver to simulate the
FLASH part.

mw
--

Microwindows demo configuration using virtual keyboard (event mode),
touchscreen, and X11-based framebuffer.

Build the demo with::

   cd nuttx
   tools/configure.sh sim:mw
   make -j$(nproc)

This builds a host-native ``./nuttx`` binary that opens an X11 window.
Keyboard input goes to the window that has focus; touch events are generated
by mouse clicks within the window.  See
:doc:`/applications/graphics/microwindows/index` for Microwindows details.

nanox
-----

Nano-X configuration that boots directly into the ``nxterm`` terminal
emulator, using virtual keyboard (event mode), touchscreen, and
framebuffer.  Typing ``nanoxcalc`` inside the terminal starts the
calculator demo.  See :doc:`/applications/graphics/microwindows/index`
for details.

nettest
-------

Configures to use ``apps/examples/nettest``. This configuration enables
networking using the network TAP device.

.. note::

   As of NuttX-5.18, when built on Windows, this test does not try to use the TAP
   device (which is not available on Cygwin anyway), but inside will try to use
   the Cygwin WPCAP library.  Only the most preliminary testing has been
   performed with the Cygwin WPCAP library, however.

.. note::

   The IP address is hard-coded in ``arch/sim/src/up_wpcap.c``. You will either
   need to edit your configuration files to use 10.0.0.1 on the "target"
   (``CONFIG_EXAMPLES_NETTEST_*``) or edit ``up_wpcap.c`` to select the IP
   address that you want to use.

nimble
------

This is similar to bthcisock configuration, which uses the exposes the real
BLE stack to NuttX, but disables NuttX's own BLE stack and uses nimBLE stack
instead (built in userspace).

This configuration can be tested by running nimBLE example application "nimble"
as follows:

.. code:: console

   $ sudo setcap 'cap_net_raw,cap_net_admin=eip' nuttx
   $ ./nuttx
   NuttShell (NSH) NuttX-9.1.0
   nsh> ifup bnep0
   ifup bnep0...OK
   nsh> nimble
   hci init
   port init
   gap init
   gatt init
   ans init
   ias init
   lls init
   tps init
   hci_sock task init
   ble_host task init
   hci sock task
   host task
   advertise

At this point you should be able to detect a "nimble" BLE device when scanning
for BLE devices. You can use nRFConnect Android application from Nordic to
connect and inspect exposed GATT services.

zblue
-----

The Zephyr Bluetooth host (:doc:`/applications/wireless/zblue/index`) in
userspace, on a Bluetooth controller of the host attached with
``CONFIG_SIM_HCISOCKET`` and exposed as ``/dev/ttyHCI0``. The controller is
taken over with the HCI user channel, so it must be down on the host and the
simulator needs ``CAP_NET_ADMIN``:

.. code:: console

   $ sudo hciconfig hci0 down
   $ sudo ./nuttx --bt-dev=hci0
   nsh> zblue_peripheral &
   zblue: Bluetooth ready, identity P:00:1A:7D:DA:71:11
   zblue: advertising as "NuttX zblue"

A central can then scan for "NuttX zblue", connect and read the GAP and GATT
services, for example ``gatttool -i hci1 -b <address> --primary`` from a
second adapter. ``CONFIG_DEV_URANDOM`` provides the entropy for the host
cryptography; it is not suitable for a real device.

nsh
---

Configures to use the NuttShell at ``apps/examples/nsh``. This version has one
builtin function, ``apps/examples/hello``.

.. note::

   This configuration has BINFS enabled so that the builtin applications can be
   made visible in the file system. Because of that, the builtin applications
   do not work as other examples.

   The binfs filesystem will be mounted at ``/bin`` when the system starts up:

   .. code:: console

      nsh> ls /bin
      /bin:
        hello
      nsh> echo $PATH
      /bin
      nsh> hello
      Hello, World!!
      nsh>

   Notice that the executable ``hello`` is found using the value in the ``PATH``
   variable (which was preset to `/`bin``).  If the ``PATH`` variable were not
   set then you would have to use ``/bin/hello`` on the command line.

nsh2
----

This is another example that is configured to use the NuttShell at
``apps/examples/nsh``. Like ``sim:nsh``, this version uses NSH built-in
functions. The ``nx``, ``nxhello``, and ``nxlines`` examples are included as
built-in functions.

.. note::

   X11 Configuration:

   This configuration uses an X11-based framebuffer driver.  Of course, this
   configuration can only be used in environments that support X11!  (And it
   may not even be usable in all of those environments without some
   "tweaking" See discussion below under the nx11 configuration).

   For examples, it expects to be able to include X11/Xlib.h.  That
   currently fails on my Linux box.

nx
--

Configured to use ``apps/examples/nx``.

.. note::

   Special simulated framebuffer configuration options:

   * ``CONFIG_SIM_FBHEIGHT``: Height of the framebuffer in pixels
   * ``CONFIG_SIM_FBWIDTH``: Width of the framebuffer in pixels.
   * ``CONFIG_SIM_FBBPP``: Pixel depth in bits

.. note::

   This version has NO DISPLAY and is only useful for debugging NX internals
   in environments where X11 is not supported. There is an additional
   configuration that may be added to include an X11-based simulated
   framebuffer driver:

   * ``CONFIG_SIM_X11FB``: Use X11 window for framebuffer

   See the "nx11" configuration below for more information.

nx11
----

Configures to use ``apps/examples/nx``. This configuration is similar to the nx
configuration except that it adds support for an X11-based framebuffer driver.
Of course, this configuration can only be used in environments that support X11!
(And it may not even be usable in all of those environments without some
"tweaking").

.. note::

   This configuration uses the same special simulated framebuffer
   configuration options as the nx configuration::

   * ``CONFIG_SIM_X11FB``: Use X11 window for framebuffer
   * ``CONFIG_SIM_FBHEIGHT``: Height of the framebuffer in pixels
   * ``CONFIG_SIM_FBWIDTH``: Width of the framebuffer in pixels.
   * ``CONFIG_SIM_FBBPP``: Pixel depth in bits

.. note::

   But now, since ``CONFIG_SIM_X11FB`` is also selected the following
   definitions are needed:

   * ``CONFIG_SIM_FBBPP`` (must match the resolution of the display)
   * ``CONFIG_FB_CMAP=y``

   My system has 24-bit color, but packed into 32-bit words so the correct
   setting of ``CONFIG_SIM_FBBPP`` is 32.

   For whatever value of ``CONFIG_SIM_FBBPP`` is selected, the corresponding
   ``CONFIG_NX_DISABLE_*BPP`` setting must not be disabled.

.. note::

   A X11 mouse-based touchscreen simulation can also be enabled by setting::

   * ``CONFIG_INPUT=y``
   * ``CONFIG_SIM_TOUCHSCREEN=y``

   1. If you do not have the call to sim_tcinitialize(0), the build will
      mysteriously fail claiming that it can't find up_tcenter() and
      up_tcleave().  That is a consequence of the crazy way that the
      simulation is built and can only be eliminated by calling
      up_simtouchscreen(0) from your application.

   2. You must first call up_fbinitialize(0) before calling
      up_simtouchscreen() or you will get a crash.

   3. Call sim_tcunininitializee() when you are finished with the simulated
      touchscreen.

   4. Enable CONFIG_DEBUG_INPUT=y for touchscreen debug output.

.. note::

   To get the system to compile under various X11 installations you may have
   to modify a few things. For example, in order to find libXext, I had to
   make the following change under Ubuntu 9.09:

   .. code:: console

      $ cd /usr/lib/
      $ sudo ln -s libXext.so.6.4.0 libXext.so

.. note::

   This configuration is also set up to use the ``apps/examples/nxterm`` test
   instead of ``apps/examples/nx``. To enable this configuration, First,
   select Multi-User mode as described above. Then, add the following
   definitions to the defconfig file:

   .. code:: diff

      -CONFIG_NXTERM=n
      +CONFIG_NXTERM=y

      -CONFIG_EXAMPLES_NX=y
      +CONFIG_EXAMPLES_NX=n

      -CONFIG_EXAMPLES_NXTERM=n
      +CONFIG_EXAMPLES_NXTERM=y

nxcamera
--------

This configuration tests the V4L2 drivers. The sim camera driver
(``CONFIG_SIM_CAMERA``) opens the V4L2 capture devices of the host and
registers each one as ``/dev/videoN`` in the simulator, and ``nxcamera``
streams frames from such a device to the framebuffer or to a file.

**Capture**

A host without a camera can use the ``v4l2loopback`` module, fed with a test
pattern by FFmpeg:

.. code:: console

   $ sudo modprobe v4l2loopback
   $ ffmpeg -re -f lavfi -i testsrc=size=640x480:rate=30 \
       -pix_fmt yuv420p -f v4l2 /dev/video0

To write ten frames to a file on the host, enable ``CONFIG_FS_HOSTFS`` and
``CONFIG_SIM_HOSTFS`` and run:

.. code:: console

   nsh> mount -t hostfs -o fs=/tmp /host
   nsh> nxcamera
   nxcamera> input /dev/video0
   nxcamera> output /host/frames.yuv 10
   nxcamera> stream 640 480 30 YU12
   nxcamera> q

``frames.yuv`` then holds ten 640x480 YUV 4:2:0 frames.

**Memory-to-memory decoding**

The sim decoder (``CONFIG_SIM_VIDEO_DECODER``) is a V4L2 memory-to-memory
device, ``/dev/video1`` by default, that decodes H.264 with OpenH264. On top of
this configuration it needs:

* ``CONFIG_VIDEOUTILS_OPENH264`` and ``CONFIG_SIM_VIDEO_DECODER``
* ``CONFIG_HAVE_CXX`` and ``CONFIG_HAVE_CXXINITIALIZE``, for the C++ runtime
  OpenH264 uses (the default minimal C++ library is enough)
* ``CONFIG_SYSTEM_NXCODEC``, ``CONFIG_FS_HOSTFS`` and ``CONFIG_SIM_HOSTFS``
* ``CONFIG_NSH_MAXARGUMENTS=16``, for the ``nxcodec`` command line

Create a stream on the host:

.. code:: console

   $ ffmpeg -f lavfi -i testsrc=size=320x240:rate=30 -t 2 -c:v libx264 \
       -profile:v baseline -pix_fmt yuv420p -f h264 /tmp/t.h264

and decode it in the simulator to YUV 4:2:0 frames:

.. code:: console

   nsh> mount -t hostfs -o fs=/tmp /host
   nsh> cd /host
   nsh> nxcodec -d /dev/video1 -s 320x240 -f H264 -i t.h264 -f YU12 -o o.yuv

**Memory-to-memory JPEG decoding**

The sim JPEG decoder (``CONFIG_SIM_JPEG_DECODER``) is a V4L2
memory-to-memory device, ``/dev/video3`` by default, that decodes JPEG
with the host libjpeg.  It needs ``CONFIG_SIM_JPEG_DECODER`` and the
same ``nxcodec`` setup as above:

.. code:: console

   nsh> mount -t hostfs -o fs=/tmp /host
   nsh> cd /host
   nsh> nxcodec -d /dev/video3 -s 320x240 -f JPEG -i t.jpg -f YU12 -o o.yuv

Besides YUV 4:2:0 (``YU12``) the capture side accepts NV12 (``NV12``),
RGB24 (``RGB3``), BGR24 (``BGR3``), XRGB32 (``BX24``) and XBGR32
(``XR24``).  The packed YUV formats decode 4:2:0 and grayscale JPEG;
the RGB formats accept any input sampling.

nxdoom
------

Play :doc:`NXDoom </applications/games/nxdoom/index>` on the Simulator using X11
keyboard input and graphics. Read the docs for NXDoom to see how to play.

By default this NuttX board config mounts the current directory from the host where it was executed, making the files visible internally at /data directory.
So you can copy the DOOM1.WAD (or other WAD file) to the current directory where
you compiled NuttX and run Doom from there:

.. code:: console

   $ cp ~/Download/DOOM1.WAD .
   $ ./nuttx
   NuttShell (NSH) NuttX-13.0.0
   nsh> ls -l /data/DOOM1.WAD
   -rw-rw-r--     4196020 2026-07-03 12:32 /data/DOOM1.WAD
   nsh> nxdoom -iwad /data/DOOM1.WAD

.. warning::

   X11 keyboard codes are not perfectly translated to the NuttX codec currently,
   so some controls will not work properly.

nxffs
-----

This is a test of the NXFFS file system using the ``apps/testing/nxffs`` test
with an MTD RAM driver to simulate the FLASH part.

nxlines
-------

This is the ``apps/examples/nxlines`` test.

nxwm
----

This is a special configuration setup for the NxWM window manager UnitTest. The
NxWM window manager can be found here at ``apps/graphics/NxWidgets/nxwm``. The
NxWM unit test can be found at ``apps/graphics/NxWidgets/UnitTests/nxwm``.

.. note::

   There is an issue with running this example under the simulation: In the
   default configuration, this example will run the NxTerm example which waits on
   ``readline()`` for console input. When it calls ``readline()``, the whole
   system blocks waiting from input from the host OS. So, in order to get this
   example to run, you must comment out the ``readline()`` call in
   ``apps/nshlib/nsh_consolemain.c`` like:

   .. code:: diff

      Index: nsh_consolemain.c
      ===================================================================
      --- nsh_consolemain.c   (revision 4681)
      +++ nsh_consolemain.c   (working copy)
      @@ -117,7 +117,8 @@
         /* Execute the startup script */

       #ifdef CONFIG_ETC_ROMFS
      -  nsh_script(&pstate->cn_vtbl, "init", NSH_INITPATH);
      +// REMOVE ME
      +//  nsh_script(&pstate->cn_vtbl, "init", NSH_INITPATH);
       #endif

         /* Then enter the command line parsing loop */
      @@ -130,7 +131,8 @@
             fflush(pstate->cn_outstream);

             /* Get the next line of input */
      -
      +sleep(2); // REMOVE ME
      +#if 0 // REMOVE ME
             ret = readline(pstate->cn_line, LINE_MAX,
                            INSTREAM(pstate), OUTSTREAM(pstate));
             if (ret > 0)
      @@ -153,6 +155,7 @@
                         "readline", NSH_ERRNO_OF(-ret));
                 nsh_exit(&pstate->cn_vtbl, 1);
               }
      +#endif // REMOVE ME
           }

         /* Clean up */


   The above workaround should no longer be necessary. However, the above
   is left in place until the solution is verified.


.. warning::

   2019-05-04

   Something has changed. Today this configuration failed to build because is
   requires ``CONFIG_NX_XYINPUT=y`` in the configuration. That indicates mouse
   or touchscreen support. Apparently, the current NxWM will not build without
   this support.

ostest
------

The "standard" NuttX ``apps/examples/ostest`` configuration.

pf_ieee802154
-------------

This is the configuration that used for unit level test of the socket support
for the PF_IEEE802154 address family. It uses the IEEE 802.15.4 loopback network
driver and the test at ``apps/examples/pf_ieee802154``.

Basic usage example:

.. code:: console

   nsh> pfserver ab:cd &
   nsh> pfclient ab:cd

pktradio
--------

This configuration is identical to the ``sixlowpan`` configuration described
below EXCEPT that it uses the generic packet radio loopback network device.

rpproxy and rpserver
--------------------

This is an example implementation for OpenAMP based on the share memory.

rpproxy:

Remote slave(client) proxy process. ``rpproxy`` creates a proxy between client and
server to allow the client to access the hardware resources on different
process.

rpserver:

Remote master (host) server process. ``rpserver`` contains all the real hardware
configuration, such as:

1. Universal Asynchronous Receiver/Transmitter (UART).
2. Specific File System.
3. Network protocol stack and real network card device.

Rpmsg driver used in this example include:

1. Rpmsg Syslog

* Redirect log to master core
  Linux kernel, NuttX, Freertos ...
* Work as early as possible
  Two phase initialization
* Never lost the log
  Hang during boot or runtime
  Full system crash(panic, watchdog ...)

2. Rpmsg TTY(UART)

* Like pseudo terminal but between two CPU
* No different from real tty(open/read/write/close)
* Full duplex communication
* Support multiple channels as need
  * Connect RTOS shell
  * Make integrated GPS like external(NMEA)
  * Make integrated modem like external(ATCMD)

3. RpmsgFS

* Like NFS but between two CPU
* Fully access remote(Linux/NuttX) File system
  * Save the tuning parameter during manufacture
  * Load the tuning parameter file in production
  * Save audio dump to file for tuning/debugging
  * Dynamic loading module from remote

4. Rpmsg Net

* Rpmsg UsrSock client
* Rpmsg UsrSock server
* Rpmsg Net driver
* Rpmsg MAC/PHY adapter

To use this example:

1. Build images

    1. Build rpserver and backup the image:

       .. code:: console

          $ ./tools/configure.sh sim:rpserver
          $ make
          $ cp nuttx ~/rpserver

    2. Distclean the build environment.

    3. Build rpproxy:

       .. code:: console

          $ ./tools/configure.sh sim:rpproxy
          $ make
          $ cp nuttx ~/rpproxy

2. Test the Rpmsg driver

    1. Rpmsg Syslog:

      Start rpserver:

      .. code:: console

         $ sudo ~/rpserver
         [    0.000000] server: SIM: Initializing

         NuttShell (NSH)
         server>

       Start rpproxy:

      .. code:: console

         $ sudo ~/rpproxy

      Check the syslog from rpproxy in rpserver terminal:

      .. code:: console

         server> [    0.000000] proxy: SIM: Initializing

    2. Rpmsg TTY(UART):

      Use cu switch the current CONSOLE to the proxy:

      .. code:: console

         server> ps
           PID GROUP PRI POLICY   TYPE    NPX STATE    EVENT     SIGMASK   STACK COMMAND
             0     0   0 FIFO     Kthread N-- Ready              00000000 000000 Idle Task
             1     1 224 FIFO     Kthread --- Waiting  Signal    00000000 002032 hpwork
             2     1 100 FIFO     Task    --- Running            00000000 004080 init
             3     3 224 FIFO     Kthread --- Waiting  Signal    00000002 002000 rptun proxy 0x56634fa0
         server> cu /dev/ttyproxy
         proxy> ps
           PID GROUP PRI POLICY   TYPE    NPX STATE    EVENT     SIGMASK   STACK COMMAND
             0     0   0 FIFO     Kthread N-- Ready              00000000 000000 Idle Task
             1     1 224 FIFO     Kthread --- Waiting  Signal    00000000 002032 hpwork
             3     3 100 FIFO     Task    --- Running            00000000 004080 init

      To switch back the console, type ``"~."`` in the cu session.

3. RpmsgFS:

   Mount the remote file system via RPMSGFS, cu to proxy first:

   .. code:: console

      server> cu
      proxy> mount -t rpmsgfs -o cpu=server,fs=/proc proc_server
      proxy> ls
      /:
        dev/
        etc/
        proc/
        proc_server/
        tmp/

   Check the uptime:

   .. code:: console

      proxy> cat proc/uptime
        833.21
      proxy> cat proc_server/uptime
        821.72

4. Rpmsg UsrSock:

   "rptun proxy" kernel thread is running:

   .. code:: console

      server> ps
        PID GROUP PRI POLICY   TYPE    NPX STATE    EVENT     SIGMASK   STACK COMMAND
          0     0   0 FIFO     Kthread N-- Ready              00000000 000000 Idle Task
          1     1 224 FIFO     Kthread --- Waiting  Signal    00000000 002032 hpwork
          2     1 100 FIFO     Task    --- Running            00000000 004080 init
          3     3 224 FIFO     Kthread --- Waiting  Signal    00000002 002000 rptun proxy 0x56634fa0

   Send ICMP ping to network server via rpmsg usrsock:

   .. code:: console

      server> cu
      proxy> ping 127.0.0.1
      PING 127.0.0.1 56 bytes of data
      56 bytes from 127.0.0.1: icmp_seq=0 time=20 ms
      56 bytes from 127.0.0.1: icmp_seq=1 time=10 ms
      56 bytes from 127.0.0.1: icmp_seq=2 time=10 ms
      56 bytes from 127.0.0.1: icmp_seq=3 time=10 ms
      56 bytes from 127.0.0.1: icmp_seq=4 time=10 ms
      56 bytes from 127.0.0.1: icmp_seq=5 time=10 ms
      56 bytes from 127.0.0.1: icmp_seq=6 time=20 ms
      56 bytes from 127.0.0.1: icmp_seq=7 time=10 ms
      56 bytes from 127.0.0.1: icmp_seq=8 time=10 ms
      56 bytes from 127.0.0.1: icmp_seq=9 time=10 ms
      10 packets transmitted, 10 received, 0% packet loss, time 10100 ms

Please read NETWORK-LINUX.txt if you want to try the real address.

rustabi
-------

``sim:nsh`` plus the Rust ``libc`` ABI test (see
:doc:`/applications/testing/rustabi/index`). It also sets
``CONFIG_FS_LARGEFILE=y`` and ``CONFIG_NAME_MAX=64``, which Rust's ``libc``
assumes. Run ``rustabi`` in nsh, each ``FAIL`` line is a constant or struct
layout where NuttX and Rust disagree.

If a NuttX change breaks the build of this configuration, a field Rust uses
was renamed or removed. See the test's page for the one line fix.

sixlowpan
---------

This configuration was intended only for unit-level testing of the 6LoWPAN
stack. It enables networking with 6LoWPAN support and uses only a IEEE802.15.4
MAC loopback network device to supported testing.

This configuration includes ``apps/examples/nettest`` and
``apps/examples/udpblaster``. Neither are truly functional. The only intent of
this configuration is to verify that the 6LoWPAN stack correctly encodes
IEEE802.15.4 packets on output to the loopback device and correctly decodes the
returned packet.

See also the ``pktradio`` configuration.

rtptools
--------

**RTP Tools** is a set of small applications that can be used for processing RTP data.

* ``rtpplay``: playback RTP sessions recorded by ``rtpdump``
* ``rtpsend``: generate RTP packets from the textual description, generated by hand or ``rtpdump``
* ``rtpdump``: parse and print RTP packets, generating output files suitable for ``rtpplay`` and ``rtpsend``
* ``rtptrans``: RTP translator between unicast and multicast networks

This configuration is based on the :ref:`sim:tcpblaster <simulator_accessing_the_network>` and
builds the ``rtpdump``. This application is able to receive RTP packets and print the contents.
As a real-world application, one could write the received content to a FIFO and play it with
``nxplayer``.

To build it, follow the instructions for :ref:`Accessing the Network <simulator_accessing_the_network>`.

.. tip::

   One can use ``pulseaudio`` to send RTP packets through the network:

   .. code:: console

      $ pactl load-module module-null-sink sink_name=rtp format=s16le channels=2 rate=44100 sink_properties="device.description='RTP'"
      $ pactl load-module module-rtp-send source=rtp.monitor format=s16le destination_ip=10.0.1.2 port=46998

  The loaded sink ``RTP`` is used to send PC's audio to the ``10.0.1.2:46998`` address (SIM's IP).

After being able to access the network through the simulator, run:

.. code:: console

   nsh> rtpdump -F short /46998 &
   rtpdump [5:100]
   nsh> 42949704.930000 1277462397 15308
   42949704.930000 1277462714 15309

For a real-world application, check :ref:`RTP Tools on ESP32-LyraT board <esp32-lyrat_rtptools>`.

spiffs
------

This is a test of the SPIFFS file system using the ``apps/testing/fstest`` test
with an MTD RAM driver to simulate the FLASH part.

sotest
------

This is a configuration to test ``CONFIG_LIBC_ELF`` with 64-bit modules. This
has ``apps/examples/sotest`` enabled. This configuration is intended for 64-bit
host OS.

sotest32
--------

This is a configuration to test ``CONFIG_LIBC_ELF`` with ```CONFIG_SIM_M32```
and 32-bit modules. This has ``apps/examples/sotest`` enabled. This
configuration is intended for 64-bit host OS.

sqlite
-------

This configuration is used to test sqlite. Since hostfs does not support
``FIOC_FILEPATH``, it cannot currently be used in hostfs.

Basic usage example:

.. code:: console

   nsh> cd tmp
   nsh> sqlite3 test.db
   SQLite version 3.45.1 2024-01-30 16:01:20
   Enter ".help" for usage hints.
   sqlite>
   CREATE TABLE COMPANY(
     ID INT PRIMARY KEY     sqlite> (x1...> NOT NULL,
     NAME           TEXT    NOT NULL,
     AGE            (x1...> (x1...> INT     NOT NULL,
     ADDRESS        CHAR(50),
     SALARY         (x1...> (x1...> REAL
   );(x1...>
   sqlite> .quit
   sqlite>
   nsh>
   nsh> ls -l
   /tmp:
   -rwxrwxrwx       12288 test.db

tcploop
-------

This configuration performs a TCP "performance" test using
``apps/examples/tcpblaster`` and the IPv6 local loopback device. Performance is
in quotes because, while that is the intent of the tcpblaster example, this is
not an appropriate configuration for TCP performance testing. Rather, this
configuration is useful only for verifying TCP transfers over the loopback
device.

To use IPv4, modify these settings in the defconfig file:

.. code:: diff

   -# CONFIG_NET_IPv4 is not set
   -CONFIG_NET_IPv6=y
   -CONFIG_NET_IPv6_NCONF_ENTRIES=4

tflm
----

Builds TensorFlow Lite for Microcontrollers from
``apps/mlearning/tflite-micro``, including the ``tflm`` command-line tool
and the ``tflm_hello`` example.

.. code-block:: console

   $ ./tools/configure.sh sim:tflm
   $ make -j$(nproc)
   $ ./nuttx

With CMake::

   $ cmake -B build -DBOARD_CONFIG=sim:tflm -GNinja
   $ cmake --build build
   $ ./build/nuttx

From NSH, ``tflm -h`` prints the tool usage. ``tflm_hello`` runs the
upstream sine-model test and prints ``~~~ALL TESTS PASSED~~~`` on
success. See :doc:`/applications/mlearning/tflite-micro/index` for the
full test procedure.

touchscreen
-----------

This configuration uses the simple touchscreen test at
``apps/examples/touchscreen``. This test will create an empty X11 window and
will print the touchscreen output as it is received from the simulated
touchscreen driver.

Since this example uses the simulated frame buffer driver, most of the
configuration settings discussed for the ``nx11`` configuration also apply here.
See that discussion above.

See ``apps/examples/README.txt`` for further information about build
requirements and configuration settings.

toywasm
-------

This is a configuration with toywasm.

An example usage:

.. code:: console

   NuttShell (NSH) NuttX-10.4.0
   nsh> mount -t hostfs -o fs=/tmp/wasm /mnt
   nsh> toywasm --wasi /mnt/hello.wasm
   hello
   nsh>

txmorse
-------

This is a configuration with :doc:`the Morse transmitter example
</applications/examples/txmorse/index>` using the :doc:`Morsey library
</applications/audioutils/morsey/index>`.

.. code:: console

   nsh> txmorse "sos sos sos"
    ... --- .../... --- .../... --- ...
   nsh>

udgram
------

This is the same as the nsh configuration except that it includes two additional
built in applications: server and client. These applications are provided by the
test at ``apps/examples/udgram``. This configuration enables local, Unix domain
sockets and supports the test of the datagram sockets.

To use the test:

.. code:: console

   nsh> server &
   nsh> client

unionfs
-------

This is a version of NSH dedicated to performing the simple test of the Union
File System at ``apps/examples/unionfs``. The command ``unionfs`` will mount the
Union File System at ``/mnt/unionfs``. You can than compare what you see at
``/mnt/unionfs`` with the content of the ROMFS file systems at
``apps/examples/unionfs/atestdir`` and ``btestdir``.

Here is some sample output from the test:

.. code:: console

   NuttShell (NSH)
   nsh> unionfs
   Mounting ROMFS file system 1 at target=/mnt/a with source=/dev/ram4
   Mounting ROMFS file system 2 at target=/mnt/b with source=/dev/ram5
   nsh> ls /mnt/unionfs
   /mnt/unionfs:
    .
    afile.txt
    offset/

When unionfs was created, file system was joined with an offset called "offset".
Therefore, all of the file system 2 root contents will appear to reside under a
directory called ``offset/`` (although there is no directory called ``offset/``
on file system 2). File system 1 on the other hand does have an actual directory
called ``offset/``. If we list the contents of the ``offset/`` directory in the
unified file system, we see the merged contents of the file system 1 ``offset/``
directory and the file system 2 root directory:

.. code:: console

   nsh> cat /mnt/unionfs/afile.txt
   This is a file in the root directory on file system 1

   nsh> ls /mnt/unionfs/offset
   /mnt/unionfs/offset:
    afile.txt
    .
    adir/
    bfile.txt
    bdir/
   nsh> cat /mnt/unionfs/offset/afile.txt

This is a file in the ``offset/`` directory on file system 1.

.. code:: console

   nsh> cat /mnt/unionfs/offset/bfile.txt

This is another file in the root directory on file system 2.

The directory ``offset/adir`` exists on file system 1 and the directory
``adir/`` exists on file system 2. You can see that these also overlap:

.. code:: console

   nsh> ls /mnt/unionfs/offset/adir
   /mnt/unionfs/offset/adir:
    ..
    asubdir/
    adirfile.txt
    bsubdir/
    bdirfile.txt
    .

The unified directory listing is showing files from both file systems in their
respective offset ``adir/`` subdirectories. The file ``adirfile.txt`` exists in
both file system 1 and file system 2 but the version in file system 2 is
occluded by the version in file system 1. The only way that you can know which
you are looking at is by ``cat``'ing the file:

.. code:: console

   nsh> cat /mnt/unionfs/offset/adir/adirfile.txt

This is a file in directory ``offset/adir`` on file system 1.

The file on file system 1 has correctly occluded the file with the same name
on file system 2. ``bdirfile.txt``, however, only exists on file system 2, so
it is not occluded:

.. code:: console

   nsh> cat /mnt/unionfs/offset/adir/bdirfile.txt

This is another file in directory ``adir`` on file system 2.

You can see the files in the two file systems before they were unified at
``apps/examples/unionfs/atestdir`` and ``btestdir``.

userfs
------

This is another NSH configuration that includes the built-in application of
``apps/examples/userfs`` to support test of the UserFS on the simulation
platform.

The example daemon mounts a UserFS file system that passes the operations
through to a directory.  Its arguments are the mount point, the directory and
the largest read or write (default ``/mnt/ufstest``, ``/tmp`` and 4096).  It
keeps running to serve the file system, so start it in the background:

.. code:: console

   nsh> userfs &               # Mounts /tmp at /mnt/ufstest
   nsh> echo hello > /mnt/ufstest/a.txt
   nsh> cat /tmp/a.txt
   hello
   nsh> userfs_test            # Tests the VFS APIs through /mnt/ufstest
   nsh> userfs_perf 100        # Compares /mnt/ufstest with /tmp, 100 times

ustream
-------

This is the same as the nsh configuration except that it includes two addition
built in applications: server and client. These applications are provided by the
test at ``apps/examples/ustream``. This configuration enables local, Unix domain
sockets and supports the test of the stream sockets.

To use the test:

.. code:: console

   nsh> server &
   nsh> client


.. note::

   The binfs file system is mounted at ``/bin`` when the system starts up.

vncserver
---------

This a simple vnc server test configuration, Remmina is tested and recommended
since there are some compatibility issues. By default SIM will be blocked at
startup to wait client connection, if a client connected, then the fb example
will launch.

watchdog
--------

This configuration enables ``CONFIG_WATCHDOG_WDOG``, a watchdog timer
registered at ``CONFIG_WATCHDOG_DEVPATH``. The simulator cannot reset itself,
so the watchdog powers it off when it expires, with status 77
(``CONFIG_WATCHDOG_WDOG_STATUS``). It enables the ``wdog`` example: it feeds
the watchdog for a while, stops, and the simulator exits with that status when
the timeout expires::

    nsh> wdog

taskmonitor
-----------

This configuration enables the task supervision of the watchdog auto-monitor
(``CONFIG_WATCHDOG_AUTOMONITOR_TASKS``) on top of ``CONFIG_WATCHDOG_WDOG``, which
powers the simulator off with status 77 when it expires, because the simulator
cannot reset. It enables the ``taskwdt_test`` application; run it without
arguments for the list of test cases. The cases that end in a system reset make
the simulator exit with that status.

vpnkit
------

This is a configuration with VPNKit support. See NETWORK-VPNKIT.txt.

wamr
----

This is a configuration for WebAssembly sample.

1. Compile Toolchain

   1. Download WASI sdk and export the ``WASI_SDK_PATH`` path:

      .. code-block:: console

         $ wget https://github.com/WebAssembly/wasi-sdk/releases/download/wasi-sdk-19/wasi-sdk-19.0-linux.tar.gz
         $ tar xf wasi-sdk-19.0-linux.tar.gz
         # Put wasi-sdk-19.0 to your host WASI_SDK_PATH environment variable, like:
         $ export WASI_SDK_PATH=`pwd`/wasi-sdk-19.0

   2. Download Wamr "wamrc" AOT compiler and export to the ``PATH``:

    .. code-block:: console

       $ mkdir wamrc
       $ wget https://github.com/bytecodealliance/wasm-micro-runtime/releases/download/WAMR-1.1.2/wamrc-1.1.2-x86_64-ubuntu-20.04.tar.gz
       $ tar xf wamrc-1.1.2-x86_64-ubuntu-20.04.tar.gz
       $ export PATH=$PATH:$PWD

2. Configuring and running

   1. Configuring ``sim:wamr`` and compile:

      .. code-block:: console

         $ ./tools/configure.sh sim:wamr
         $ make
         ...
         Wamrc Generate AoT: /home/archer/code/nuttx/n5/apps/wasm/hello.aot
         Wamrc Generate AoT: /home/archer/code/nuttx/n5/apps/wasm/coremark.aot
         LD:  nuttx

   2. Copy the generated wasm file (Interpreter/AoT)

      .. code-block:: console

         $ cp ../apps/wasm/hello.aot .
         $ cp ../apps/wasm/hello.wasm .
         $ cp ../apps/wasm/coremark.wasm .

   3. Run iwasm

      .. code-block:: console

         $ ./nuttx
         NuttShell (NSH) NuttX-10.4.0
         nsh> iwasm /data/hello.wasm
         Hello, World!!
         nsh> iwasm /data/hello.aot
         Hello, World!!
         nsh> iwasm /data/coremark.wasm
         2K performance run parameters for coremark.
         CoreMark Size    : 666
         Total ticks      : 12000
         Total time (secs): 12.000000
         Iterations/Sec   : 5.000000
         Iterations       : 60
         Compiler version : Clang 15.0.7
         Compiler flags   : Using NuttX compilation options
         Memory location  : Defined by the NuttX configuration
         seedcrc          : 0xe9f5
         [0]crclist       : 0xe714
         [0]crcmatrix     : 0x1fd7
         [0]crcstate      : 0x8e3a
         [0]crcfinal      : 0xa14c
         Correct operation validated. See README.md for run and reporting rules.
         CoreMark 1.0 : 5.000000 / Clang 15.0.7 Using NuttX compilation options / Defined by the NuttX configuration

usbdev
------

This is a configuration with sim usbdev support.

1. Raw Gadget setup

  Get Raw Gadget code at https://github.com/xairy/raw-gadget.

  Run ``make`` in the ``raw_gadget`` and ``dummy_hcd`` directory. If
  ``raw_gadget`` build fail, you need to check which register interface meets
  your kernel version, ``usb_gadget_probe_driver`` or
  ``usb_gadget_register_driver``.

  Run ``./insmod.sh`` in the ``raw_gadget`` and ``dummy_hcd`` directory.

2. Configuration

   ``sim:usbdev`` contains two different sets of composite devices:

   * ``conn0``: ``adb`` & ``rndis``
   * ``conn1``: ``cdcacm`` & ``cdcecm``
   * ``conn2``: ``cdcncm``
   * ``conn3``: ``cdcmbim``

  You can use the ``sim:usbdev`` configuration.

3. How to run

   Run nuttx with root mode. Then, run ADB.

   .. code:: console

      $ conn 0
      $ adbd &

   Enter the ADB command on the host machine:

   .. code:: console

      $ adb kill-server
      $ adb devices
      List of devices attached
      * daemon not running; starting now at tcp:5037
      * daemon started successfully
      0101        device

   If the ADB connection fails, make sure the udev rule is added correctly.
   Edit ``/etc/udev/rules.d/51-android.rules`` file and add the following to it:

   .. code:: text

      SUBSYSTEM=="usb", ATTR{idVendor}=="1630", ATTR{idProduct}=="0042", MODE="0666", GROUP="plugdev"

   Then you can use commands such as adb shell, adb push, adb pull as normal.

   Next, run RNDIS:

   On NuttX, enter command:

   .. code:: console

      $ conn 0
      $ ifconfig
      eth0    Link encap:Ethernet HWaddr 00:00:00:00:00:00 at UP
              inet addr:0.0.0.0 DRaddr:0.0.0.0 Mask:0.0.0.0
      $ dhcpd_start eth0
      eth0    Link encap:Ethernet HWaddr 00:00:00:00:00:00 at UP
            inet addr:10.0.0.1 DRaddr:10.0.0.1 Mask:255.255.255.0

   On the host machine, you can see the network device named ``usb0``:

   .. code:: console

      $ ifconfig
      usb0: flags=4163<UP,BROADCAST,RUNNING,MULTICAST>  mtu 602
              inet 10.0.0.4  netmask 255.255.255.0  broadcast 10.0.0.255
              ether 36:50:3d:62:b5:80  txqueuelen 1000  (以太网)
              RX packets 0  bytes 0 (0.0 B)
              RX errors 0  dropped 0  overruns 0  frame 0
              TX packets 43  bytes 8544 (8.5 KB)
              TX errors 0  dropped 0 overruns 0  carrier 0  collisions 0

   Then you can test the network connection using the ping command or telnet.

   Next, run CDCACM:

   On NuttX, enter the command:

   .. code:: console

      $ conn 1

   If the connection is successful, you can see ``/dev/ttyACM`` devices on both
   NuttX and host PC.

   Then you can use ``echo`` and ``cat`` command to test. On NuttX:

   .. code:: console

      nsh> echo hello > /dev/ttyACM0

    On the host machine:

    .. code:: console

       $ cat /dev/ttyACM0
       hello

   Next, run CDCECM:

   On NuttX, run:

   .. code:: console

      $ conn 1
      $ ifconfig
      eth0    Link encap:Ethernet HWaddr 00:e0:de:ad:be:ef at UP
              inet addr:0.0.0.0 DRaddr:0.0.0.0 Mask:0.0.0.0
      $ dhcpd_start eth0
      $ ifconfig
      eth0    Link encap:Ethernet HWaddr 00:e0:de:ad:be:ef at UP
               inet addr:10.0.0.1 DRaddr:10.0.0.1 Mask:255.255.255.0

   On the host, you can see the network device named ```enx020000112233```:

   .. code:: console

      $ ifconfig
      enx020000112233: flags=4163<UP,BROADCAST,RUNNING,MULTICAST>  mtu 576
              inet 10.0.0.4  netmask 255.255.255.0  broadcast 10.0.0.255
              ether 02:00:00:11:22:33  txqueuelen 1000  (以太网)
              RX packets 0  bytes 0 (0.0 B)
              RX errors 0  dropped 0  overruns 0  frame 0
              TX packets 58  bytes 9143 (9.1 KB)
              TX errors 0  dropped 0 overruns 0  carrier 0  collisions 0

   Then you can test the network connection using the ``ping`` command or ``telnet``.

   Next, run CDCNCM:

   On NuttX, run:

   .. code:: console

      $ conn 2
      $ ifconfig
      eth0    Link encap:Ethernet HWaddr 42:67:c6:69:73:51 at UP
              inet addr:10.0.1.2 DRaddr:10.0.1.1 Mask:255.255.255.0
      eth1    Link encap:Ethernet HWaddr 00:e0:de:ad:be:ef at UP
              inet addr:0.0.0.0 DRaddr:0.0.0.0 Mask:0.0.0.0
      $ dhcpd_start eth1
      $ ifconfig
      eth0    Link encap:Ethernet HWaddr 42:67:c6:69:73:51 at UP
              inet addr:10.0.1.2 DRaddr:10.0.1.1 Mask:255.255.255.0
      eth1    Link encap:Ethernet HWaddr 00:e0:de:ad:be:ef at UP
              inet addr:10.0.0.1 DRaddr:10.0.0.1 Mask:255.255.255.0

   On the host, you can see the network device named ``enx020000112233``:

   .. code:: console

      $ ifconfig
      enx020000112233: flags=4163<UP,BROADCAST,RUNNING,MULTICAST>  mtu 576
              inet 10.0.0.2  netmask 255.255.255.0  broadcast 10.0.0.255
              ether 02:00:00:11:22:33  txqueuelen 1000  (以太网)
              RX packets 0  bytes 0 (0.0 B)
              RX errors 0  dropped 0  overruns 0  frame 0
              TX packets 58  bytes 9143 (9.1 KB)
              TX errors 0  dropped 0 overruns 0  carrier 0  collisions 0

   Then you can test the network connection using the ``ping`` command or ``telnet``.

   Next, run CDCMBIM:

   On NuttX, run:

   .. code:: console

      $ conn 3
      $ ifconfig
      eth0    Link encap:Ethernet HWaddr 42:67:c6:69:73:51 at RUNNING mtu 1500
              inet addr:10.0.1.2 DRaddr:10.0.1.1 Mask:255.255.255.0
      wwan0   Link encap:UNSPEC at RUNNING mtu 1200
              inet addr:0.0.0.0 DRaddr:0.0.0.0 Mask:0.0.0.0
      $ ifconfig wwan0 10.0.0.1 netmask 255.255.255.0
      $ ifconfig
      eth0    Link encap:Ethernet HWaddr 42:67:c6:69:73:51 at RUNNING mtu 1500
              inet addr:10.0.1.2 DRaddr:10.0.1.1 Mask:255.255.255.0
      wwan0   Link encap:UNSPEC at RUNNING mtu 1200
              inet addr:10.0.0.1 DRaddr:10.0.0.1 Mask:255.255.255.0

      $ echo -n "hello from nuttx" > /dev/cdc-wdm2
      $ cat /dev/cdc-wdm2
      hello from linux

   On the host, you can see the network device named ``wwx020000112233``:

   .. code:: console

      $ sudo ifconfig wwx020000112233
      $ sudo ifconfig wwx020000112233 10.0.0.2 netmask 255.255.255.0
      $ ifconfig
      wwx020000112233: flags=4226<BROADCAST,NOARP,MULTICAST>  mtu 1500
              inet 10.0.0.2  netmask 255.255.255.0  broadcast 10.0.0.255
              ether 02:00:00:11:22:33  txqueuelen 1000  (以太网)
              RX packets 0  bytes 0 (0.0 B)
              RX errors 0  dropped 0  overruns 0  frame 0
              TX packets 58  bytes 9143 (9.1 KB)
              TX errors 0  dropped 0 overruns 0  carrier 0  collisions 0

      $ sudo cat /dev/cdc-wdm1
      hello from nuttx
      $ sudo bash -c "echo -n hello from linux > /dev/cdc-wdm1"

   Then you can test the network connection using the ``ping`` command or ``telnet``.

usbhost
-------

This is a configuration with sim usbhost support.

1. Libusb1.0 setup:

   .. code:: console

      $ sudo apt-get -y install libusb-1.0-0-dev
      $ sudo apt-get -y install libusb-1.0-0-dev:i386

2. Configuration

   ``sim:usbhost`` supports CDCACM.

   Configure the device you want to connect:

   * ``CONFIG_SIM_USB_PID=0x0042``
   * ``CONFIG_SIM_USB_VID=0x1630``

3. How to run

   Run sim usbhost with root mode, run sim usbdev or plug-in cdcacm usb device.
   Then you can use ``/dev/ttyACM`` to transfer data.

   Here we will demonstrate an example of interaction between sim usbhost and
   sim usbdev. Build two executable files using the configurations ``sim:usbdev``
   and ``sim:usbhost`` respectively.

   Run each executable files as root in different terminals.
   Terminal 1 (run nuttx binary from sim:usbhost):

   .. code:: console

      $ sudo ./nuttx

   Terminal 2  (run nuttx binary from sim:usbdev):

   .. code:: console

      $ sudo ./nuttx

   Then, run CDCACM in usbdev.

   .. code:: console

      nsh> conn 1

   Enter commands to read CDCACM on the usbhost:

   .. code:: console

      nsh> cat /dev/ttyACM0 &

   Enter commands to write CDCACM on the usbdev:

   .. code:: console

      nsh> echo hello > /dev/ttyACM0

   You can see the data on the usbhost: ``hello``.

login
-----

This is a configuration with login password protection for NSH.

.. note::

   This config has password protection enabled.  After configuring from
   defconfig, set the root password in menuconfig (Board Selection →
   Auto-generate /etc/passwd) or export ``NUTTX_ROMFS_PASSWD_PASSWORD``
   before building.  NuttX CI uses the documented test password
   ``NuttXSim1!`` for this configuration.

   * USERNAME: root (default)
   * PASSWORD: set at build time (not stored in defconfig)

   The password must meet complexity rules (8+ chars, upper, lower, digit,
   special).  Only the PBKDF2-HMAC-SHA256 hash is stored in ``/etc/passwd``.

   You can disable the password protection by
   de-selecting ``CONFIG_NSH_CONSOLE_LOGIN=y``.

can
---

This is a configuration with simulated CAN support. Both CAN character driver
and SocketCAN are enabled and use the host ``vcan0`` interface.
The ``vcan0`` host interface must be available when NuttX is started.

For the CAN character device, there is ``examples/can`` application enabled in
read-only mode.

Additionally, SocketCAN ``candump`` and ``cansend`` utils are enabled.

Below is an example of receiving CAN frames from host to NuttX.
Requirement: ``cansequence`` tool from ``linux-can/can-utils``

1. Create virtual CAN on the host:

   .. code:: console

      $ ip link add dev can0 type vcan
      $ ifconfig can0 up

2. Run NuttX:

   .. code:: console

      $ ./nuttx

3. Bring up ``can0`` on NuttX:

   .. code:: console

      nsh> ifup can0
      ifup can0...OK

4. Read CAN messages from SocketCAN on NuttX:

   .. code:: console

      nsh> candump can0

5. Send CAN messages from the host to NuttX:

   .. code:: console

      $ cansequence can0

6. Frames from the host should be received on NuttX:

   .. code:: console

      nsh> candump can0
      can0  002   [1]  00
      can0  002   [1]  01
      can0  002   [1]  02
      can0  002   [1]  03
      can0  002   [1]  04
      can0  002   [1]  05
      can0  002   [1]  06
      can0  002   [1]  07
      can0  002   [1]  08
      can0  002   [1]  09
      can0  002   [1]  0A
      can0  002   [1]  0B
      can0  002   [1]  0C
      can0  002   [1]  0D
      can0  002   [1]  0E
      can0  002   [1]  0F
      can0  002   [1]  10
      can0  002   [1]  11
      can0  002   [1]  12


lely and lely-sock
------------------

These configurations build the Lely CANopen demos over the CAN character
driver. Both the slave (``coslave`` built-in, node ``0x02``) and the master
(``comaster`` built-in, node ``0x01``) are embedded in the single image. See
:doc:`/applications/examples/lely_slave/index` and
:doc:`/applications/examples/lely_master/index`.

The master orchestrates a small CANopen network: it reads the slave's device
type over an SDO transfer, commands the slave to OPERATIONAL with an NMT
start, then produces SYNC while the slave streams a counter back in a
synchronous TPDO which the master receives via an RPDO.

The ``sim:lely`` configuration uses the CAN character driver; ``sim:lely-sock``
is the same demo over SocketCAN (``CONFIG_SIM_CANDEV_SOCK``). Both bridge to a
host ``vcan`` interface named ``can0``, which must exist and be up on the host::

    sudo modprobe vcan
    sudo ip link add dev can0 type vcan
    sudo ip link set up can0

The SocketCAN example brings its own NuttX interface up (via ``netlib_ifup()``),
so ``coslave``/``comaster`` can be started directly without a manual ``ifup``.

.. _testing_lely_canopen_sim:

Testing a CANopen network on the simulator
==========================================

The simulator CAN character driver (``CONFIG_SIM_CANDEV_CHAR``) bridges
``/dev/can0`` to a host SocketCAN interface named ``can0`` (the index is
``CONFIG_SIM_CANDEV_CHAR_IDX``). Each simulator process owns one host socket,
so the two nodes are run as **two separate processes of the same image** on
the shared ``can0`` bus.

1. Create a virtual CAN interface named ``can0`` on the host:

   .. code:: console

      $ sudo modprobe vcan
      $ sudo ip link add dev can0 type vcan
      $ sudo ip link set up can0

2. Build the image:

   .. code:: console

      $ ./tools/configure.sh sim:lely
      $ make

3. Run the slave in one terminal and the master in another (start the slave
   first so it is up when the master boots it):

   .. code:: console

      # terminal 1
      $ ./nuttx
      nsh> coslave &

      # terminal 2
      $ ./nuttx
      nsh> comaster &

   The master prints the exchange it drives::

      SDO: slave device type (0x1000) = 0x00000000
      NMT: master + slave 0x02 OPERATIONAL
      PDO rx: counter = 17
      PDO rx: counter = 18
      PDO rx: counter = 19

4. Observe the bus from the host with ``candump``:

   .. code:: console

      $ candump can0
      can0  702   [1]  7F                         # slave heartbeat (pre-op)
      can0  602   [8]  40 00 10 00 00 00 00 00    # master SDO upload request
      can0  582   [8]  43 00 10 00 00 00 00 00    # slave SDO upload response
      can0  000   [2]  01 02                      # NMT start node 0x02
      can0  080   [0]                             # SYNC (master)
      can0  182   [4]  11 00 00 00                # slave TPDO (counter)


nxscope
-------

Configuration demonstrating NxScope stream over simulated UART interface.

If ``CONFIG_SIM_UART_PTY`` is disabled, the simulated UART peer must be
created on the host before running NuttX::

  socat PTY,link=/dev/ttySIM0 PTY,link=/dev/ttyNX0

In that mode ``CONFIG_SIM_UART0_NAME`` is both the NuttX device name and
the host path that the sim UART backend opens.  This works when the host
path is stable, but it is inconvenient for automated tests and generated
PTYs: the peer device must exist before the UART is opened, and changing
the host path requires changing the NuttX configuration.

If ``CONFIG_SIM_UART_PTY`` is enabled, NuttX creates the host
pseudoterminal when the simulated UART is opened and prints the host
PTY slave path.  The configured ``SIM_UARTx_NAME`` remains the NuttX
device name, while the host PTY path is allocated at runtime and can be
passed to the external simulator or test program.

See :doc:`/applications/examples/nxscope/index` and
:doc:`/applications/logging/nxscope/index` for more details.

ROMFS System-Init
=================

This directory contains logic to support a custom ROMFS system-init script and
start-up script. These scripts are used by by the NSH when it starts ``provided
that CONFIG_ETC_ROMFS=y``. These scripts provide a ROMFS volume that will be
mounted at ``/etc`` and will look like this at run-time:

.. code:: console

   NuttShell (NSH) NuttX-12.10.0
   nsh> ls -Rl /etc
   /etc:
    dr-xr-xr-x       0 .
    -r--r--r--      20 group
    dr-xr-xr-x       0 init.d/
    -r--r--r--      35 passwd
   /etc/init.d:
    dr-xr-xr-x       0 ..
    -r--r--r--     110 rcS
    -r--r--r--     110 rc.sysinit
   nsh>

``/etc/init.d/rc.sysinit`` is system init script; ``/etc/init.d/rcS`` is the
start-up script; ``/etc/passwd`` is the password file.

The ``/etc/passwd`` file is auto-generated at build time when
``CONFIG_BOARD_ETC_ROMFS_PASSWD_ENABLE`` is set.  Enable the option and set
credentials via ``make menuconfig``:

* ``CONFIG_BOARD_ETC_ROMFS_PASSWD_ENABLE=y``
* ``CONFIG_NSH_CONSOLE_LOGIN=y`` (required, otherwise login is not enforced)
* ``CONFIG_BOARD_ETC_ROMFS_PASSWD_USER`` (default: ``root``)
* ``CONFIG_BOARD_ETC_ROMFS_PASSWD_PASSWORD`` (required; minimum 8 characters
  with uppercase, lowercase, digit, and special character.  See
  :ref:`mkpasswd_autogen`)

The password is hashed with PBKDF2-HMAC-SHA256 at build time by the host tool
``tools/mkpasswd``; the plaintext is **not** stored in the firmware.

For the full description of the build-time password generation mechanism,
file format, and verification steps, see
:ref:`mkpasswd_autogen`.

The format of the password file is:

.. code:: text

   user:x:uid:gid:home

Where:

* user: User name
* x: PBKDF2-HMAC-SHA256 hash (modular crypt format)
* uid: User ID (0 for now)
* gid: Group ID (0 for now)
* home: Login directory (/ for now)

For configuration, verification steps, and password complexity rules, see
:ref:`mkpasswd_autogen`.

Login test inside the simulator
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Use the root password you set at build time (menuconfig or
``NUTTX_ROMFS_PASSWD_PASSWORD``).  For ``sim/login``, CI uses the documented
test password ``NuttXSim1!``; see :ref:`mkpasswd_autogen`.

.. code:: console

   $ ./nuttx
   NuttShell (NSH) NuttX-<version>
   nsh login: root
   Password:
   User Logged-in!
   nsh>

``/etc/group`` is a group file. It is not currently used.

.. code:: console

   nsh> cat /etc/group
   root:*:0:root,admin

The format of the group file is:

.. code:: text

   group:x:gid:users

Where:

* group: The group name
* x: Group password
* gid: Group ID
* users: A comma separated list of members of the group

Updating the ROMFS File System
------------------------------

The content on the ``nsh_romfsimg.h`` header file is generated from a sample
directory structure. You can directly modify files under ``etc/`` folder, The
build system will regenerate ``nsh_romfsimg.h`` automatically.

See the ``sim:nsh`` configuration for an example of the use of this file system.

Replacing the Password File
---------------------------

The ``sim:nsh`` configuration can also be used to create a new password file.

First, make these configuration changes:

1. Disable logins

   .. code:: diff

      - CONFIG_NSH_CONSOLE_LOGIN=y
      + # CONFIG_NSH_CONSOLE_LOGIN is not set
        # CONFIG_NSH_TELNET_LOGIN is not set

2. Move the password file to a write-able file system:

   .. code:: diff

      - CONFIG_FSUTILS_PASSWD_PATH="/etc/passwd"
      + CONFIG_FSUTILS_PASSWD_PATH="/tmp/passwd"

3. Make the password file modifiable

   .. code:: diff

      - CONFIG_FSUTILS_PASSWD_READONLY=y
      # CONFIG_FSUTILS_PASSWD_READONLY is not set

Now rebuild the simulation. No login should be required to enter the shell and
you should find the ``useradd``, ``userdel``, and ``passwd`` commands available
in the help summary, provided that they are enabled. Make certain that the
``useradd`` command is not disabled:

.. code:: text

   # CONFIG_NSH_DISABLE_USERADD is not set

Use the NSH ``useradd`` command to add new uses with new user passwords like:

.. code:: console

   nsh> useradd <username> <password>

Do this as many times as you would like. Each time that you do this a new entry
with an encrypted password will be added to the ``passwd`` file at
``/tmp/passwd``. You can see the ``passwd`` file like:

.. code:: console

   nsh> cat /tmp/passwd

When you are finished, you can simply copy the ``/tmp/passwd`` content from the
``cat`` command and paste it into an editor. Make sure to remove any carriage
returns that may have ended up on the file if you are using Windows.

Then recreate the ``nsh_romfsimg.h`` file as described above. In step 2, simply
replace the old ``/etc/passwd`` file with the one in your editor. When you are
finished, the new passwd file will be in the ROMFS file system at the path
``/etc/passwd``. When you restore the original NSH sim configuration, these are
the passwords that will be used.
