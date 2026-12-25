=============
CMake Support
=============

External Custom Modules
=======================

Set ``CUSTOM_MODULE_PATH`` to a directory containing
``nuttx_custom_module.cmake`` to extend the NuttX build without modifying
the NuttX source tree. The directory is appended to ``CMAKE_MODULE_PATH``
and the file is included after the standard NuttX modules, so NuttX CMake
functions are available to the custom module.

For example:

.. code-block:: console

   cmake -S nuttx -B build -DBOARD_CONFIG=sim:nsh \
         -DCUSTOM_MODULE_PATH=/path/to/custom/modules

Function-like Compile Definitions
=================================

Use ``nuttx_target_compile_definitions_with_include()`` for definitions
that cannot be represented safely as compiler command-line options, such
as function-like macros. Pass the name of a variable containing the
definition, not the definition itself:

.. code-block:: cmake

   set(MY_DEF "#define MY_ADD(x,y) ((x)+(y))")
   nuttx_target_compile_definitions_with_include(my_target MY_DEF)

The helper writes the variable contents to a generated header and
force-includes that header when compiling the target. It supports the
GCC-style ``-include`` option and the TASKING ``--include-file`` option.

C++ Standard Detection
======================

Call ``nuttx_check_cpp_version()`` to inspect ``CONFIG_CXX_STANDARD``:

.. code-block:: cmake

   nuttx_check_cpp_version()
   message(STATUS "C++ standard: ${CPP_STANDARD_VERSION}")
   message(STATUS "C++17 or later: ${CPP_STD_17_OR_ABOVE}")

The helper sets ``CPP_STANDARD_VERSION`` and the boolean variables
``CPP_STD_14_OR_ABOVE``, ``CPP_STD_17_OR_ABOVE``,
``CPP_STD_20_OR_ABOVE``, and ``CPP_STD_23_OR_ABOVE``. Draft names
``c++0x``, ``c++1x``, ``c++1y``, ``c++1z``, ``c++2a``, ``c++2b``, and
``c++2c`` are mapped to C++11, C++11, C++14, C++17, C++20, C++23, and
C++26 respectively.

Install Prefix
==============

The NuttX top-level CMake file sets ``CMAKE_INSTALL_PREFIX`` to
``${CMAKE_BINARY_DIR}/staging`` so that install rules use the build
staging directory.

This assignment uses ``FORCE``. Consequently, an install prefix supplied
on the command line or already present in the CMake cache is also
replaced by the build staging directory. When NuttX is embedded with
``add_subdirectory``, the cache entry is shared with the parent project
and ``CMAKE_BINARY_DIR`` is the parent's top-level build directory, so
the parent's install prefix is replaced as well.
