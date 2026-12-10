=========================
Jump Labels (Static Keys)
=========================

A static key is a run-time switch for a code path that is rarely taken,
or rarely skipped, such as a trace hook or a monitor.  With
``CONFIG_ARCH_JUMP_LABEL`` the test of a key is a single instruction in
the code that tests it: a ``NOP`` that falls through, or an unconditional
jump.  ``static_key_enable()`` and ``static_key_disable()`` rewrite that
instruction at every place that tests the key, so a key that does not
change costs neither a load nor a conditional branch.  The API follows
the ``static_branch_*()`` API of the Linux kernel.

Without ``CONFIG_ARCH_JUMP_LABEL`` the same API reads the key with an
atomic load and tests it with a branch prediction hint, so code that uses
static keys builds on every architecture.

Configuration
=============

``CONFIG_ARCH_HAVE_JUMP_LABEL``
  Selected by the architectures that can patch their code at run time:
  ARM in Thumb mode (``CONFIG_ARM_THUMB``).

``CONFIG_ARCH_JUMP_LABEL``
  Patch the tests of the static keys in place.  Off by default, and only
  available in a flat build (``CONFIG_BUILD_FLAT``).

``CONFIG_ARCH_JUMP_LABEL_PER_CPU``
  With ``CONFIG_BMP``, every CPU has its own copy of each static key and
  enables and disables its own branch sites.  The branch sites must then
  be in memory private to each CPU.

Using a static key
==================

The API is in ``include/nuttx/jump_label.h``:

.. code-block:: c

   #include <nuttx/jump_label.h>

   static DEFINE_STATIC_KEY_FALSE(g_trace_key);

   void hot_path(void)
   {
     if (static_branch_unlikely(&g_trace_key))
       {
         trace_something();
       }
   }

   void trace_on(void)
   {
     static_key_enable(&g_trace_key.key);
   }

A key starts enabled (``DEFINE_STATIC_KEY_TRUE()``) or disabled
(``DEFINE_STATIC_KEY_FALSE()``), and each test of it with
``static_branch_likely()`` or ``static_branch_unlikely()`` starts as the
instruction below.  Pair a key that starts enabled with
``static_branch_likely()`` and a key that starts disabled with
``static_branch_unlikely()``: the test is then a ``NOP`` as long as the
key keeps its initial state.

==================  ==========================  ============================
Key                 ``static_branch_likely()``  ``static_branch_unlikely()``
==================  ==========================  ============================
starts enabled      ``NOP``                     jump
starts disabled     jump                        ``NOP``
==================  ==========================  ============================

``static_key_enable()`` and ``static_key_disable()`` take the
``struct static_key_s`` member of the key (``&g_trace_key.key`` above)
and count: the branch sites change when the count goes from 0 to 1 and
from 1 back to 0.  ``static_key_enabled()`` tells whether the count is
above 0.

The header also provides:

``DECLARE_STATIC_KEY_TRUE(name)``, ``DECLARE_STATIC_KEY_FALSE(name)``
  Declare a key defined in another file.

``DEFINE_STATIC_KEY_MAYBE(CONFIG_FOO, name)``, ``static_branch_maybe(CONFIG_FOO, &name)``
  A key that starts enabled and is tested with ``static_branch_likely()``
  when the boolean option ``CONFIG_FOO`` is set, and starts disabled and
  is tested with ``static_branch_unlikely()`` when it is not.
  ``NX_IS_ENABLED()`` of ``include/nuttx/kconfig.h`` turns the option into
  1 or 0.

``DEFINE_STATIC_KEY_ARRAY_TRUE(name, count)``, ``DEFINE_STATIC_KEY_ARRAY_FALSE(name, count)``
  An array of ``count`` keys that all start enabled, or all start
  disabled, with the matching ``DECLARE_STATIC_KEY_ARRAY_*()`` and
  ``*_MAYBE()`` forms.

``REFERENCE_STATIC_KEY(name)``
  The key of the current CPU: its own copy with
  ``CONFIG_ARCH_JUMP_LABEL_PER_CPU``, the key itself without it.  Define
  the name of the key through it, so that every use gets the right copy:

  .. code-block:: c

     static DEFINE_STATIC_KEY_TRUE(g_my_key);
     #define g_my_key REFERENCE_STATIC_KEY(g_my_key)

Branch sites and the jump table
===============================

With ``CONFIG_ARCH_JUMP_LABEL`` every test of a key adds an entry to the
``jump_table`` section: the address of the branch site, the address it
jumps to, and the key.
``static_key_enable()`` and ``static_key_disable()`` walk the entries
from ``__start_jump_table`` to ``__stop_jump_table`` and have
``up_static_branch_patch()`` rewrite the branch site of every entry of
the key.

- The table is only read.  When the linker script does not name the
  section, GNU ld places it with the read-only data and defines
  ``__start_jump_table`` and ``__stop_jump_table``.  A linker script that
  collects it with ``KEEP(*(jump_table))`` has to define both symbols and
  to place the table in memory that holds it from boot.
- The branch sites are written at run time, so the code that tests a key
  must be writable.  Where the code runs from read-only memory such as
  XIP flash, mark the functions that test a key with ``__jumpfunc__``.
  It places them in the ``.ramfunc`` section, which the board then has to
  load into RAM (see ``CONFIG_ARCH_RAMFUNCS``).
- On ARMv7-M and ARMv8-M with ``CONFIG_ARM_MPU`` the MPU is disabled while
  a branch site is written.  On the A and R profiles the branch sites have
  to be writable as they are mapped.

Porting
=======

An architecture that selects ``CONFIG_ARCH_HAVE_JUMP_LABEL`` provides:

- ``<arch/jump_label.h>``, included by ``<arch/arch.h>`` when
  ``CONFIG_ARCH_JUMP_LABEL`` is set, with the macros
  ``up_static_branch(key, branch)``, whose branch site starts as a
  ``NOP``, and ``up_static_branch_jump(key, branch)``, whose branch site
  starts as a jump.  Both emit the branch site with ``asm goto`` and its
  ``struct jump_entry_s``: ``code`` and ``target`` are the addresses of
  the branch site and of the jump target, ``key`` is the address of the
  key with ``branch`` in bit 0.  Both evaluate to true when the branch
  site falls through and to false when it jumps.
- ``up_static_branch_patch(entry, enable)``, which writes a jump to
  ``entry->target`` at ``entry->code`` when ``enable`` is true and a
  ``NOP`` when it is false, and makes the new instruction visible to the
  instruction fetch.

Example
=======

``examples/jump_label`` of nuttx-apps (``CONFIG_EXAMPLES_JUMP_LABEL``)
enables and disables a key of each kind, checks how often the guarded
branch is taken, and times the tests against a plain ``volatile bool``.
