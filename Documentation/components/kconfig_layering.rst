=============================
Layered Kconfig Configuration
=============================

NuttX CMake builds support layered ``Kconfig.defaults`` fragments for board,
SoC, and application configurations without editing the base ``Kconfig`` file.

Layered Default Values
======================

A build can generate an aggregate Kconfig root from these layers, in decreasing
priority order:

1. Application defaults registered with ``nuttx_add_kconfig_default()``.
2. ``Kconfig.defaults`` next to the selected board defconfig.
3. ``Kconfig.defaults`` in the board directory.
4. ``Kconfig.defaults`` in the SoC directory.
5. The base NuttX ``Kconfig`` tree.

Earlier defaults take precedence when several layers define the same symbol.
An explicit assignment in a defconfig still takes precedence over all defaults.
The base ``Kconfig`` file is not modified.

A board-config fragment can contain, for example:

.. code-block:: kconfig

   config TASK_NAME_SIZE
     default 64

Layered defaults do not automatically apply the dependencies declared by
another definition of the same symbol. Repeat any dependencies that must
restrict the default. For example, this fragment keeps
``NET_TCP_KEEPALIVE`` disabled when ``NET_TCP`` is disabled:

.. code-block:: kconfig

   if NET_TCP
   config NET_TCP_KEEPALIVE
     default y
   endif

Without the ``if NET_TCP`` guard, the layered ``default y`` can enable the
option even though ``NET_TCP`` is disabled.

Applications can register a fragment with:

.. code-block:: cmake

   nuttx_add_kconfig_default(FILE /path/to/Kconfig.defaults PRIORITY 100)

Registration must happen before the aggregate root is generated. Do not guard
registration with ``if(CONFIG_...)`` because configuration variables are not
available during the early applications pass.

CMake hashes the ordered layer list and fragment contents. When a layer is added,
removed, or edited, the next configure re-expands ``.config`` from the selected
defconfig. Local edits in an existing ``.config`` are discarded during that
re-expansion. Configurations with no fragments keep their existing behavior.

Inspecting Configuration Values
===============================

``checkkconfig.py`` reads the aggregate root from a configured build directory,
so its old and new values include layered defaults:

.. code-block:: console

   ./tools/checkkconfig.py -o build -f build/defconfig -s TASK_NAME_SIZE 96

``traceconfig.py`` explains which assignment, default, select, or imply produced
a value and can also report configuration drift:

.. code-block:: console

   ./tools/traceconfig.py -o build TASK_NAME_SIZE
   ./tools/traceconfig.py -o build --json TASK_NAME_SIZE

Origin reporting requires an upstream kconfiglib build containing commit
``f58717e3ccec4caa8c5c4bb7a1e731d5bbc9728e`` or later. Other tools do not need
that extension.
