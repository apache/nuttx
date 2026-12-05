# ##############################################################################
# arch/sim/src/sim/CMakeLists.txt
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more contributor
# license agreements.  See the NOTICE file distributed with this work for
# additional information regarding copyright ownership.  The ASF licenses this
# file to you under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License.  You may obtain a copy of
# the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations under
# the License.
#
# ##############################################################################

# Initialize empty variables to hold internal (emulated guest) and external
# (host) source files

set(SRCS)
set(HOSTSRCS)

set(HOST_INCLUDE_DIRS)
set(STDLIBS pthread)

if(CONFIG_COVERAGE_TOOLCHAIN)
  list(APPEND STDLIBS gcov)
endif()

list(APPEND HOST_DEFINITIONS -D__SIM__)
list(APPEND HOST_DEFINITIONS -D_FILE_OFFSET_BITS=64 -D_TIME_BITS=64)

# common guest sources

list(
  APPEND
  SRCS
  sim_initialize.c
  sim_idle.c
  sim_cpuinfo.c
  sim_initialstate.c
  sim_createstack.c
  sim_usestack.c
  sim_releasestack.c
  sim_stackframe.c
  sim_exit.c
  sim_switchcontext.c
  sim_ummheap.c
  sim_uart.c
  sim_copyfullstate.c
  sim_registerdump.c
  sim_saveusercontext.c
  sim_tcbinfo.c
  sim_sectionheap.c
  sim_checkhostfstypes.c)

if(CONFIG_ENABLE_ALL_SIGNALS)
  list(APPEND SRCS sim_schedulesigaction.c sim_sigdeliver.c)
endif()

if(CONFIG_HOST_X86_64)
  if(CONFIG_SIM_M32)
    list(APPEND SRCS sim_fork_x86.S)
  else()
    list(APPEND SRCS sim_fork_x86_64.S)
  endif()
elseif(CONFIG_HOST_X86)
  list(APPEND SRCS sim_fork_x86.S)
elseif(CONFIG_HOST_ARM)
  list(APPEND SRCS sim_fork_arm.S)
elseif(CONFIG_HOST_ARM64)
  list(APPEND SRCS sim_fork_arm64.S)
endif()

if(CONFIG_SCHED_BACKTRACE)
  list(APPEND SRCS sim_backtrace.c)
endif()

if(CONFIG_ARCH_HAVE_VFORK OR CONFIG_ARCH_HAVE_FORK)
  list(APPEND SRCS sim_fork.c)
endif()

if(CONFIG_ONESHOT)
  list(APPEND SRCS sim_oneshot.c)
endif()

if(CONFIG_RTC_DRIVER)
  list(APPEND SRCS sim_rtc.c)
endif()

if(CONFIG_SIM_LCDDRIVER)
  list(APPEND SRCS sim_lcd.c)
elseif(CONFIG_SIM_FRAMEBUFFER)
  list(APPEND SRCS sim_framebuffer.c)
endif()

if(CONFIG_STACK_COLORATION)
  list(APPEND SRCS sim_checkstack.c)
endif()

if(CONFIG_FS_FAT)
  list(APPEND SRCS sim_blockdevice.c sim_deviceimage.c)
  list(APPEND STDLIBS z)
endif()

if(APPLE)
  if(NOT CONFIG_LIBCXX)
    list(APPEND STDLIBS c++abi)
  endif()
else()
  list(APPEND STDLIBS rt)
endif()

if(CONFIG_LIBM_TOOLCHAIN)
  list(APPEND STDLIBS m)
endif()

if(CONFIG_RPMSG_PORT_UART)
  list(APPEND SRCS sim_rpmsg_port_uart.c)
endif()

if(CONFIG_RPTUN)
  list(APPEND SRCS sim_rptun.c)
endif()

if(CONFIG_SIM_SOUND_ALSA)
  list(APPEND SRCS posix/sim_alsa.c)
  list(APPEND SRCS sim_offload.c)
  list(APPEND STDLIBS asound)
  target_include_directories(
    arch PRIVATE ${NUTTX_APPS_DIR}/audioutils/lame/lame/include
                 ${NUTTX_APPS_DIR}/audioutils/libmad/libmad)
endif()

# host sources ###############################################################

list(
  APPEND
  HOSTSRCS
  sim_hostirq.c
  sim_hostmemory.c
  sim_hostmisc.c
  sim_hosttime.c
  sim_hostuart.c
  sim_main.c)

if(CONFIG_HOST_MACOS AND CONFIG_HAVE_CXXINITIALIZE)
  # Keep classic __mod_init_func format so post-link lief patching works
  target_link_options(nuttx PRIVATE -Wl,-ld_classic,-no_fixup_chains)
  add_custom_target(
    sim_patch_macho_initsection ALL
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/../patch_macho_initsection.py
      $<TARGET_FILE:nuttx>
    DEPENDS nuttx
    COMMENT "Patching Mach-O init section type flags")
  add_dependencies(nuttx_post sim_patch_macho_initsection)
endif()

if(CONFIG_SIM_CAMERA_V4L2)
  list(APPEND HOSTSRCS sim_hostv4l2.c)
  list(APPEND SRCS sim_camera.c)
  list(APPEND STDLIBS v4l2)
endif()

if(CONFIG_SIM_VIDEO_DECODER)
  list(APPEND SRCS sim_decoder.c)
  list(APPEND SRCS sim_openh264dec.c)
endif()

if(CONFIG_SIM_JPEG_DECODER)
  list(APPEND SRCS sim_jpeg_decoder.c)
  list(APPEND SRCS sim_jpegdec.c)
  list(APPEND STDLIBS jpeg)
endif()

if(CONFIG_SIM_VIDEO_ENCODER)
  list(APPEND SRCS sim_encoder.c)
  list(APPEND SRCS sim_x264encoder.c)
endif()

if(CONFIG_SMP)
  target_sources(sim_requiredobjs PUBLIC sim_smpsignal.c)
  list(APPEND SRCS sim_cpuidlestack.c)
endif()

if(CONFIG_ARCH_HAVE_MULTICPU AND NOT WIN32)
  list(APPEND HOSTSRCS sim_hostsmp.c)
endif()

if(CONFIG_SIM_X11FB)
  list(APPEND HOSTSRCS sim_x11framebuffer.c)
  if(APPLE)
    find_package(X11)

    if(X11_FOUND)
      target_include_directories(nuttx PRIVATE ${X11_INCLUDE_DIR})
      target_link_libraries(nuttx PRIVATE ${X11_LIBRARIES})
    else()
      foreach(x11_prefix /opt/X11 /usr/X11)
        if(EXISTS ${x11_prefix}/include/X11/Xlib.h)
          target_include_directories(nuttx PRIVATE ${x11_prefix}/include)
          target_link_directories(nuttx PRIVATE ${x11_prefix}/lib)
          target_link_libraries(nuttx PRIVATE X11 Xext)
          break()
        endif()
      endforeach()
    endif()
  else()
    list(APPEND STDLIBS X11 Xext)
  endif()

  if(CONFIG_SIM_TOUCHSCREEN)
    target_sources(sim_requiredobjs PUBLIC sim_touchscreen.c)
    list(APPEND HOSTSRCS sim_x11eventloop.c)
  elseif(CONFIG_SIM_MOUSE)
    target_sources(sim_requiredobjs PUBLIC sim_mouse.c)
    list(APPEND HOSTSRCS sim_x11eventloop.c)
  elseif(CONFIG_SIM_AJOYSTICK)
    target_sources(sim_requiredobjs PUBLIC sim_ajoystick.c)
    list(APPEND HOSTSRCS sim_x11eventloop.c)
  elseif(CONFIG_SIM_BUTTONS)
    list(APPEND HOSTSRCS sim_x11eventloop.c)
  endif()

  if(CONFIG_SIM_KEYBOARD)
    target_sources(sim_requiredobjs PUBLIC sim_keyboard.c)
  endif()
endif()

if(CONFIG_SIM_WIFIDEV_HOST)
  add_compile_options(-DTOPDIR=$(TOPDIR))
  list(APPEND SRCS sim_wifihost.c)
endif()

if(CONFIG_SIM_NETDEV_TAP)
  target_sources(sim_requiredobjs PUBLIC sim_netdriver.c)

  if(NOT CYGWIN)
    list(APPEND HOSTSRCS sim_tapdev.c)

  else() # CYGWIN != y
    list(APPEND HOSTSRCS sim_wpcap.c)
    list(APPEND STDLIBS /lib/w32api/libws2_32.a /lib/w32api/libiphlpapi.a)
  endif() # CONFIG_WINDOWS_CYGWIN != y
elseif(CONFIG_SIM_NETDEV_VPNKIT)
  target_sources(sim_requiredobjs PUBLIC sim_netdriver.c)
  list(APPEND HOST_DEFINITIONS
       CONFIG_SIM_NETDEV_VPNKIT_PATH=\"${CONFIG_SIM_NETDEV_VPNKIT_PATH}\")
  list(APPEND HOSTSRCS sim_vpnkit.c vpnkit/sim_protocol.c
       vpnkit/sim_negotiate.c)
endif()

if(CONFIG_SIM_NETUSRSOCK)
  list(APPEND HOSTSRCS sim_hostusrsock.c)
  target_sources(sim_requiredobjs PUBLIC sim_usrsock.c)
endif()

if(CONFIG_SIM_HCISOCKET)
  list(APPEND HOSTSRCS sim_hosthcisocket.c)
  list(APPEND SRCS sim_hcisocket.c)
endif()

if(CONFIG_SIM_I2CBUS_LINUX)
  list(APPEND HOSTSRCS sim_linuxi2c.c)
  list(APPEND SRCS sim_i2c.c)
endif()

if(CONFIG_SIM_SPI_LINUX)
  list(APPEND HOSTSRCS sim_linuxspi.c)
  list(APPEND SRCS sim_spi.c)
endif()

if(CONFIG_SIM_GPIOCHIP_LINUX)
  list(APPEND SRCS sim_gpiochip.c)
  list(APPEND HOSTSRCS sim_linux_gpiochip.c)
endif()

if(CONFIG_SIM_USB_DEV)
  list(APPEND SRCS sim_usbdev.c)
  if(CONFIG_SIM_USB_RAW_GADGET)
    list(APPEND HOSTSRCS sim_rawgadget.c)
  endif()
endif()

if(CONFIG_SIM_USB_HOST)
  list(APPEND SRCS sim_usbhost.c)
  if(CONFIG_SIM_LIBUSB)
    list(APPEND HOSTSRCS sim_libusb.c)
    list(APPEND STDLIBS usb-1.0)
  endif()
endif()

if(CONFIG_SIM_CANDEV)
  list(APPEND HOSTSRCS sim_hostcan.c)
endif()

if(CONFIG_SIM_CANDEV_CHAR)
  list(APPEND SRCS sim_canchar.c)
endif()

if(CONFIG_SIM_CANDEV_SOCK)
  list(APPEND SRCS sim_cansock.c)
endif()

list(APPEND HOSTSRCS sim_hostfs.c)
list(APPEND HOST_DEFINITIONS CONFIG_NAME_MAX=${CONFIG_NAME_MAX})

list(APPEND HOSTSRCS sim_errno.c)

configure_file(${NUTTX_DIR}/include/nuttx/fs/hostfs.h
               ${CMAKE_CURRENT_BINARY_DIR}/hostfs.h COPYONLY)
configure_file(${NUTTX_DIR}/include/nuttx/errno_lookup.h
               ${CMAKE_CURRENT_BINARY_DIR}/errno_lookup.h COPYONLY)
configure_file(${NUTTX_BINARY_DIR}/include/nuttx/config.h
               ${CMAKE_CURRENT_BINARY_DIR}/config.h COPYONLY)
target_include_directories(nuttx PRIVATE ${CMAKE_CURRENT_BINARY_DIR})

target_include_directories(nuttx PRIVATE ${CMAKE_CURRENT_LIST_DIR})

target_include_directories(sim_requiredobjs PUBLIC ${NUTTX_DIR}/sched)
target_sources(sim_requiredobjs PUBLIC sim_head.c sim_doirq.c)

target_include_directories(arch PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
target_sources(arch PRIVATE ${SRCS})
target_compile_options(arch PRIVATE -fvisibility=default)

nuttx_add_aux_library(STARTUP_OBJS crt0.c)

target_compile_options(
  STARTUP_OBJS
  PRIVATE
    $<GENEX_EVAL:$<TARGET_PROPERTY:nuttx_global,NUTTX_ELF_APP_COMPILE_OPTIONS>>)

if(WIN32)
  set(HOSTDIR win)
else()
  set(HOSTDIR posix)
  target_link_libraries(nuttx PUBLIC ${STDLIBS})
endif()

set(WINHOSTSRCS)
foreach(hostsrc ${HOSTSRCS})
  list(APPEND WINHOSTSRCS ${HOSTDIR}/${hostsrc})
endforeach()

set(HOSTSRCS ${WINHOSTSRCS})

# Build host sources as a separate OBJECT library so that the .o files are
# available for gen-nuttx-names.sh to extract undefined symbols before the final
# nuttx link.

add_library(sim_hostobjs OBJECT ${HOSTSRCS})
target_include_directories(sim_hostobjs PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_include_directories(sim_hostobjs PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
target_include_directories(sim_hostobjs PRIVATE ${NUTTX_DIR}/sched)

get_target_property(HOST_COMPILE_OPTIONS nuttx COMPILE_OPTIONS)
if(HOST_COMPILE_OPTIONS)
  foreach(remove_item IN LISTS SIM_NO_HOST_OPTIONS)
    list(REMOVE_ITEM HOST_COMPILE_OPTIONS ${remove_item})
  endforeach()
  target_compile_options(sim_hostobjs PRIVATE ${HOST_COMPILE_OPTIONS})
endif()

target_compile_definitions(sim_hostobjs PRIVATE ${HOST_DEFINITIONS})

# Link host objects into the final nuttx binary
target_sources(nuttx PRIVATE $<TARGET_OBJECTS:sim_hostobjs>)
