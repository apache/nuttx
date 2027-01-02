/****************************************************************************
 * include/nuttx/fs/ioctl.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

#ifndef __INCLUDE_NUTTX_FS_IOCTL_H
#define __INCLUDE_NUTTX_FS_IOCTL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <fcntl.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <sys/types.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* General ioctl definitions ************************************************/

/* NuttX ioctl commands follow the Linux layout built by _IOC() below: a
 * 2-bit direction, a 14-bit argument size, an 8-bit type identifier and an
 * 8-bit command number.  All command type identifiers are defined below:
 */

#define _TIOCBASE       (0x01) /* Terminal I/O ioctl commands */
#define _WDIOCBASE      (0x02) /* Watchdog driver ioctl commands */
#define _FIOCBASE       (0x03) /* File system ioctl commands */
#define _DIOCBASE       (0x04) /* Character driver ioctl commands */
#define _BIOCBASE       (0x05) /* Block driver ioctl commands */
#define _MTDIOCBASE     (0x06) /* MTD ioctl commands */
#define _SIOCBASE       (0x07) /* Socket ioctl commands */
#define _ARPIOCBASE     (0x08) /* ARP ioctl commands */
#define _TSIOCBASE      (0x09) /* Touchscreen ioctl commands */
#define _SNIOCBASE      (0x0a) /* Sensor ioctl commands */
#define _ANIOCBASE      (0x0b) /* Analog (DAC/ADC) ioctl commands */
#define _PWMIOCBASE     (0x0c) /* PWM ioctl commands */
#define _CAIOCBASE      (0x0d) /* CDC/ACM ioctl commands */
#define _BATIOCBASE     (0x0e) /* Battery driver ioctl commands */
#define _QEIOCBASE      (0x0f) /* Quadrature encoder ioctl commands */
#define _AUDIOIOCBASE   (0x10) /* Audio ioctl commands */
#define _LCDIOCBASE     (0x11) /* LCD character driver ioctl commands */
#define _SLCDIOCBASE    (0x12) /* Segment LCD ioctl commands */
#define _CAPIOCBASE     (0x13) /* Capture ioctl commands */
#define _WLCIOCBASE     (0x14) /* Wireless modules ioctl character driver commands */
#define _CFGDIOCBASE    (0x15) /* Config Data device (app config) ioctl commands */
#define _TCIOCBASE      (0x16) /* Timer ioctl commands */
#define _JOYBASE        (0x17) /* Joystick ioctl commands */
#define _PIPEBASE       (0x18) /* FIFO/pipe ioctl commands */
#define _RTCBASE        (0x19) /* RTC ioctl commands */
#define _RELAYBASE      (0x1a) /* Relay devices ioctl commands */
#define _CANBASE        (0x1b) /* CAN ioctl commands */
#define _BTNBASE        (0x1c) /* Button ioctl commands */
#define _ULEDBASE       (0x1d) /* User LED ioctl commands */
#define _ZCBASE         (0x1e) /* Zero Cross ioctl commands */
#define _LOOPBASE       (0x1f) /* Loop device commands */
#define _MODEMBASE      (0x20) /* Modem ioctl commands */
#define _I2CBASE        (0x21) /* I2C driver commands */
#define _SPIBASE        (0x22) /* SPI driver commands */
#define _GPIOBASE       (0x23) /* GPIO driver commands */
#define _CLIOCBASE      (0x24) /* Contactless modules ioctl commands */
#define _USBCBASE       (0x25) /* USB-C controller ioctl commands */
#define _MAC802154BASE  (0x26) /* 802.15.4 MAC ioctl commands */
#define _PWRBASE        (0x27) /* Power-related ioctl commands */
#define _FBIOCBASE      (0x28) /* Frame buffer character driver ioctl commands */
#define _NXTERMBASE     (0x29) /* NxTerm character driver ioctl commands */
#define _RFIOCBASE      (0x2a) /* RF devices ioctl commands */
#define _RPMSGBASE      (0x2b) /* Remote processor message ioctl commands */
#define _NOTEBASE       (0x2c) /* Note ioctl commands */
#define _RCIOCBASE      (0x2e) /* Remote Control device ioctl commands */
#define _HIMEMBASE      (0x2f) /* Himem device ioctl commands */
#define _EFUSEBASE      (0x30) /* Efuse device ioctl commands */
#define _MTRIOBASE      (0x31) /* Motor device ioctl commands */
#define _MATHIOBASE     (0x32) /* MATH device ioctl commands */
#define _MMCSDIOBASE    (0x33) /* MMCSD device ioctl commands */
#define _BLUETOOTHBASE  (0x34) /* Bluetooth ioctl commands */
#define _PKTRADIOBASE   (0x35) /* Packet radio ioctl commands */
#define _LTEBASE        (0x36) /* LTE device ioctl commands */
#define _VIDIOCBASE     (0x37) /* Video device ioctl commands */
#define _CELLIOCBASE    (0x38) /* Cellular device ioctl commands */
#define _MIPIDSIBASE    (0x39) /* Mipidsi device ioctl commands */
#define _SEIOCBASE      (0x3a) /* Secure element ioctl commands */
#define _SYSLOGBASE     (0x3c) /* Syslog device ioctl commands */
#define _STEPIOBASE     (0x3d) /* Stepper device ioctl commands */
#define _FPGACFGBASE    (0x3e) /* FPGA configuration ioctl commands */
#define _FFIOCBASE      (0x3f) /* Force feedback ioctl commands */
#define _PINCTRLBASE    (0x40) /* Pinctrl driver ioctl commands */
#define _PCIBASE        (0x41) /* Pci ioctl commands */
#define _I3CBASE        (0x42) /* I3C driver ioctl commands */
#define _MSIOCBASE      (0x43) /* Mouse ioctl commands */
#define _I2SOCBASE      (0x44) /* I2S driver ioctl commands */
#define _1WIREBASE      (0x45) /* 1WIRE ioctl commands */
#define _EEPIOCBASE     (0x46) /* EEPROM driver ioctl commands */
#define _PTPBASE        (0x47) /* PTP ioctl commands */
#define _DSHOTIOCBASE   (0x48) /* Dshot device ioctl commands */
#define _PULSECOUNTBASE (0x49) /* Pulse count driver ioctl commands */
#define _NPZEROIOCBASE  (0x4a) /* nPZero power-saving IC ioctl commands */
#define _OCUIOCBASE     (0x4b) /* OCU (Output Compare Unit) ioctl commands */
#define _SENTIOCBASE    (0x4c) /* SENT modules ioctl commands */
#define _PERFBASE       (0x4d) /* Perf ioctl commands */
#define _FUSEIOCBASE    (0x4e) /* FUSE modules ioctl commands */
#define _RPTUNBASE      (0x50) /* Remote processor tunneling ioctl commands */
#define _VIRTIOBASE     (0x51) /* VirtIO ioctl commands */
#define _USBIPBASE      (0x52) /* USB/IP driver ioctl commands */
#define _WLIOCBASE      (0x8b) /* Wireless modules ioctl network commands */
#define _DMABUFBASE     (0x8d) /* DMA-Buf modules ioctl commands */

/* boardctl() commands share the same number space */

#define _BOARDBASE      (0xff) /* boardctl commands */

/* Macros used to manage ioctl commands.  IOCTL commands are divided into
 * groups of 256 commands for major, broad functional areas.  That makes
 * them a limited resource.
 */

#define _IOC_NRSHIFT    0
#define _IOC_TYPESHIFT  8
#define _IOC_SIZESHIFT  16
#define _IOC_DIRSHIFT   30

#define _IOC_NRMASK     0xff
#define _IOC_TYPEMASK   0xff
#define _IOC_SIZEMASK   0x3fff
#define _IOC_DIRMASK    0x3

#define _IOC_NONE       0U
#define _IOC_WRITE      1U
#define _IOC_READ       2U
#define _IOC_RDWR       3U

/* An int of 16 bits cannot hold the direction and size, so those targets
 * keep the plain type and number; they run no ioctl forwarders.
 */

#if INT_MAX > 32767
#  define _IOC(dir,type,nr,size) \
     ((int)(((dir) << _IOC_DIRSHIFT) | ((type) << _IOC_TYPESHIFT) | \
            ((nr) << _IOC_NRSHIFT) | ((size) << _IOC_SIZESHIFT)))
#else
#  define _IOC(dir,type,nr,size) \
     ((int)(((type) << _IOC_TYPESHIFT) | ((nr) << _IOC_NRSHIFT)))
#endif

/* _IO() is for commands without an argument buffer: the argument is
 * ignored or is passed by value.  A command whose argument has a variable
 * length, or a type that its header cannot see, keeps its direction with
 * size 0 through _IOD(), e.g. _IOD(type, nr, _IOC_READ), and the forwarders
 * take the length from ioctl_arglen().
 */

/* An argument type larger than the size field makes the command a
 * division by zero, which is not a constant, instead of spilling into the
 * direction bits.  Linux uses a negative array size; zig translate-c
 * cannot read that.
 */

#define _IOC_TYPECHECK(t) \
  ((unsigned int)sizeof(t) / (unsigned int)(sizeof(t) <= _IOC_SIZEMASK))

#define _IO(type,nr)        _IOC(_IOC_NONE,type,nr,0)
#define _IOR(type,nr,size)  _IOC(_IOC_READ,type,nr,_IOC_TYPECHECK(size))
#define _IOW(type,nr,size)  _IOC(_IOC_WRITE,type,nr,_IOC_TYPECHECK(size))
#define _IOWR(type,nr,size) _IOC(_IOC_RDWR,type,nr,_IOC_TYPECHECK(size))
#define _IOD(type,nr,dir)   _IOC(dir,type,nr,0)

#define _IOC_TYPE(cmd)  (((cmd) >> _IOC_TYPESHIFT) & _IOC_TYPEMASK)
#define _IOC_NR(cmd)    (((cmd) >> _IOC_NRSHIFT) & _IOC_NRMASK)
#if INT_MAX > 32767
#  define _IOC_DIR(cmd)  (((cmd) >> _IOC_DIRSHIFT) & _IOC_DIRMASK)
#  define _IOC_SIZE(cmd) (((cmd) >> _IOC_SIZESHIFT) & _IOC_SIZEMASK)
#else
#  define _IOC_DIR(cmd)  _IOC_NONE
#  define _IOC_SIZE(cmd) 0
#endif

#define _IOC_IS_READ(cmd)  ((_IOC_DIR(cmd) & _IOC_READ) != 0)
#define _IOC_IS_WRITE(cmd) ((_IOC_DIR(cmd) & _IOC_WRITE) != 0)

/* Terminal I/O ioctl commands **********************************************/

#define _TIOCVALID(c)   (_IOC_TYPE(c)==_TIOCBASE)
#define _TIOC(nr)       _IO(_TIOCBASE,nr)
#define _TIOCD(nr,dir)  _IOD(_TIOCBASE,nr,dir)
#define _TIOCR(nr,t)    _IOR(_TIOCBASE,nr,t)
#define _TIOCW(nr,t)    _IOW(_TIOCBASE,nr,t)
#define _TIOCWR(nr,t)   _IOWR(_TIOCBASE,nr,t)

/* Terminal I/O IOCTL definitions are retained in tioctl.h */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/serial/tioctl.h>

/* Watchdog driver ioctl commands *******************************************/

#define _WDIOCVALID(c)  (_IOC_TYPE(c)==_WDIOCBASE)
#define _WDIOC(nr)      _IO(_WDIOCBASE,nr)
#define _WDIOCR(nr,t)   _IOR(_WDIOCBASE,nr,t)
#define _WDIOCW(nr,t)   _IOW(_WDIOCBASE,nr,t)
#define _WDIOCWR(nr,t)  _IOWR(_WDIOCBASE,nr,t)

/* NuttX file system ioctl definitions **************************************/

#define _FIOCVALID(c)   (_IOC_TYPE(c)==_FIOCBASE)
#define _FIOC(nr)       _IO(_FIOCBASE,nr)
#define _FIOCD(nr,dir)  _IOD(_FIOCBASE,nr,dir)
#define _FIOCR(nr,t)    _IOR(_FIOCBASE,nr,t)
#define _FIOCW(nr,t)    _IOW(_FIOCBASE,nr,t)
#define _FIOCWR(nr,t)   _IOWR(_FIOCBASE,nr,t)

#define FIOC_REFORMAT   _FIOC(0x0001)     /* IN:  None
                                           * OUT: None
                                           */
#define FIOC_OPTIMIZE   _FIOC(0x0002)     /* IN:  The number of bytes to recover
                                           *      (ignored on most file systems)
                                           * OUT: None
                                           */

/* IN:  FAR char *(length >= PATH_MAX)
 * OUT: The full file path
 */

#define FIOC_FILEPATH   _FIOCR(0x0003, char[PATH_MAX])

#define FIOC_INTEGRITY  _FIOC(0x0004)     /* Run a consistency check on the
                                           *      file system media.
                                           * IN:  None
                                           * OUT: None
                                           */
#define FIOC_DUMP       _FIOC(0x0005)     /* Dump logical content of media.
                                           * IN:  None
                                           * OUT: None
                                           */

/* IN:  Location to return value (int *)
 * OUT: Bytes readable from this fd
 */

#define FIONREAD        _FIOCR(0x0006, int)

/* IN:  Location to return value (int *)
 * OUT: Number bytes in send queue
 */

#define FIONWRITE       _FIOCR(0x0007, int)

/* IN:  Location to return value (int *)
 * OUT: Free space in send queue.
 */

#define FIONSPACE       _FIOCR(0x0008, int)

/* IN:  Pointer to struct usefs_config_s
 *      holding userfs configuration.
 * OUT: Instance number is returned on
 *      success.
 */

#define FIONUSERFS      _FIOCD(0x0009, _IOC_WRITE)

/* IN:  Boolean option takes an
 *      int value.
 * OUT: Origin option.
 */

#define FIONBIO         _FIOCW(0x000a, int)

#define FIOCLEX         _FIOC(0x000b)     /* IN:  None
                                           * OUT: None
                                           */
#define FIONCLEX        _FIOC(0x000c)     /* IN:  None
                                           * OUT: None
                                           */

/* IN:  Pointer to struct automount_notify_s
 *      holding automount notification
 *      configuration
 * OUT: None
 */

#define FIOC_NOTIFY     _FIOCW(0x000d, struct automount_notify_s)

#ifdef CONFIG_FDSAN

/* IN:  FAR uint64_t *
 * Pointer to file tag
 * OUT: None
 */

#define FIOC_SETTAG_FDSAN _FIOCW(0x000e, uint64_t)

/* IN:  FAR uint64_t *
 * Pointer to file tag
 * OUT: None
 */

#define FIOC_GETTAG_FDSAN _FIOCR(0x000f, uint64_t)

#endif

#ifdef CONFIG_FDCHECK

/* IN:  FAR uint8_t *
 * Pointer to file fdcheck tag
 * OUT: None
 */

#define FIOC_SETTAG_FDCHECK _FIOCW(0x0010, uint8_t)

/* IN:  FAR uint8_t *
 * Pointer to file fdcheck tag
 * OUT: None
 */

#define FIOC_GETTAG_FDCHECK _FIOCR(0x0011, uint8_t)

#endif

/* IN:  Pointer to flock
 * OUT: None
 */

#define FIOC_SETLK          _FIOCW(0x0012, struct flock)

/* IN:  Pointer to flock
 * OUT: None
 */

#define FIOC_GETLK          _FIOCWR(0x0013, struct flock)

/* IN:  Pointer to flock
 * OUT: None
 */

#define FIOC_SETLKW         _FIOCW(0x0014, struct flock)

/* IN:  uinptr_t *
 * OUT: Current file xip base address
 */

#define FIOC_XIPBASE        _FIOCR(0x0015, uintptr_t)

/* IN:  None
 * OUT: None
 */

#define FIOC_GETFLAGS       _FIOCR(0x0016, int)

/* IN:  The flags that need to set to file
 * OUT: None
 */

#define FIOC_SETFLAGS       _FIOCW(0x0017, int)

/* IN:  FAR int *
 * OUT: None
 */

#define FIOGCLEX            _FIOCR(0x0018, int)

/* XIPFS specific commands.  See include/nuttx/fs/xipfs.h for the argument
 * structures.
 */

/* IN:  FAR struct xipfs_defrag_arg_s *
 * OUT: Defragmentation result
 */

#define XIPFSIOC_DEFRAG     _FIOCWR(0x0019, struct xipfs_defrag_arg_s)

/* IN:  FAR struct xipfs_pinned_arg_s *
 * OUT: Extents holding XIP pins
 */

#define XIPFSIOC_LISTPINNED _FIOCWR(0x001a, struct xipfs_pinned_arg_s)

/* IN:  FAR struct xipfs_extent_info_s *
 * OUT: Physical extent placement
 */

#define XIPFSIOC_EXTENTINFO _FIOCR(0x001b, struct xipfs_extent_info_s)

/* IN:  FAR struct xipfs_fault_s * (op countdown and tear mode)
 * OUT: None
 */

#define XIPFSIOC_FAULTINJECT _FIOCW(0x001c, struct xipfs_fault_s)

/* IN:  FAR uintptr_t *
 * OUT: Flash address; pins the extent in place
 */

#define XIPFSIOC_PIN        _FIOCR(0x001d, uintptr_t)

#define XIPFSIOC_UNPIN      _FIOC(0x001e) /* IN:  None
                                           * OUT: Releases one pin
                                           */

/* NuttX character driver ioctl definitions *********************************/

#define _DIOCVALID(c)   (_IOC_TYPE(c)==_DIOCBASE)
#define _DIOC(nr)       _IO(_DIOCBASE,nr)
#define _DIOCD(nr,dir)  _IOD(_DIOCBASE,nr,dir)
#define _DIOCR(nr,t)    _IOR(_DIOCBASE,nr,t)
#define _DIOCW(nr,t)    _IOW(_DIOCBASE,nr,t)
#define _DIOCWR(nr,t)   _IOWR(_DIOCBASE,nr,t)

/* IN:  Location to return handle (void **)
 * OUT: Reference to internal data
 *      structure.  May have a reference
 *      incremented.
 */

#define DIOC_GETPRIV    _DIOCR(0x0001, FAR void *)

#define DIOC_RELPRIV    _DIOC(0x0003)     /* IN:  None
                                           * OUT: None, reference obtained by
                                           *      FIOC_GETPRIV released.
                                           */

/* IN:  Encryption key
 * OUT: None
 */

#define DIOC_SETKEY     _DIOCD(0X0004, _IOC_WRITE)

/* NuttX block driver ioctl definitions *************************************/

#define _BIOCVALID(c)   (_IOC_TYPE(c)==_BIOCBASE)
#define _BIOC(nr)       _IO(_BIOCBASE,nr)
#define _BIOCR(nr,t)    _IOR(_BIOCBASE,nr,t)
#define _BIOCW(nr,t)    _IOW(_BIOCBASE,nr,t)
#define _BIOCWR(nr,t)   _IOWR(_BIOCBASE,nr,t)

/* Perform mapping to random access memory.
 * IN:  Pointer to pointer to void in
 *      which to received the XIP base.
 * OUT: If media is directly accessible,
 *      return (void *) base address
 *      of device memory
 */

#define BIOC_XIPBASE    _BIOCR(0x0001, uintptr_t)

#define BIOC_PROBE      _BIOC(0x0002)     /* Re-probe and interface; check for media
                                           * in the slot
                                           * IN:  None
                                           * OUT: None (ioctl return value provides
                                           *      success/failure indication). */
#define BIOC_EJECT      _BIOC(0x0003)     /* Eject/disable media in the slot
                                           * IN:  None
                                           * OUT: None (ioctl return value provides
                                           *      success/failure indication). */
#define BIOC_LLFORMAT   _BIOC(0x0004)     /* Low-Level Format on SMART flash devices
                                           * IN:  None
                                           * OUT: None (ioctl return value provides
                                           *      success/failure indication). */

/* Returns SMART flash format information
 * such as format status, logical sector
 * size, total sectors, free sectors, etc.
 * IN:  None
 * OUT: Pointer to the format information.
 */

#define BIOC_GETFORMAT  _BIOCR(0x0005, struct smart_format_s)

#define BIOC_ALLOCSECT  _BIOC(0x0006)     /* Allocate a logical sector from the block
                                           * device.
                                           * IN:  None
                                           * OUT: Logical sector number allocated. */
#define BIOC_FREESECT   _BIOC(0x0007)     /* Allocate a logical sector from the block
                                           * device.
                                           * IN:  None
                                           * OUT: Logical sector number allocated. */

/* Read a logical sector from the block
 * device.
 * IN:  Pointer to sector read data (the
 *      logical sector number, count and
 *      read buffer address
 * OUT: Number of bytes read or error
 */

#define BIOC_READSECT   _BIOCW(0x0008, struct smart_read_write_s)

/* Write to data to a logical sector
 * IN:  Pointer to sector write data (the
 *      logical sector number and write
 *      buffer address
 * OUT: None (ioctl return value provides
 *      success/failure indication).
 */

#define BIOC_WRITESECT  _BIOCW(0x0009, struct smart_read_write_s)

/* Get ProcFS data specific to the
 * block device.
 * IN:  Pointer to a struct defined for
 *      the block to load with it's
 *      ProcFS data.
 * OUT: None (ioctl return value provides
 *      success/failure indication).
 */

#define BIOC_GETPROCFSD _BIOCR(0x000a, struct mtd_smart_procfs_data_s)

/* Send driver specific debug command /
 * data to the block device.
 * IN:  Pointer to a struct defined for
 *      the block with specific debug
 *      command and data.
 * OUT: None.
 */

#define BIOC_DEBUGCMD   _BIOCW(0x000b, struct mtd_smart_debug_data_s)

/* Used only by BCH to return the
 * geometry of the contained block
 * driver.
 * IN:  Pointer to writable instance
 *      of struct geometry in which
 *      to return geometry.
 * OUT: Data return in user-provided
 *      buffer.
 */

#define BIOC_GEOMETRY   _BIOCR(0x000c, struct geometry)

#define BIOC_FLUSH      _BIOC(0x000d)     /* Flush the block device write buffer
                                           * IN:  None
                                           * OUT: None (ioctl return value provides
                                           *      success/failure indication). */

/* Retrieve partition information from the
 * block device.
 * IN:  Pointer to writable struct
 *      partition_info_s in which to
 *      receive partition information data
 * OUT: Partition information structure
 *      populated with data from the block
 *      device partition
 */

#define BIOC_PARTINFO   _BIOCR(0x000e, struct partition_info_s)

/* Get block device sector size.
 * IN:  Pointer to writable instance
 *      of sector size in which
 *      to return sector size.
 * OUT: Data return in user-provided
 *      buffer.
 */

#define BIOC_BLKSSZGET  _BIOCR(0x000f, blksize_t)

/* Get block device sector numbers.
 * IN:  Pointer to writable instance
 *      of sector numbers in which
 *      to return sector numbers.
 * OUT: Data return in user-provided
 *      buffer.
 */

#define BIOC_BLKGETSIZE _BIOCR(0x0010, blkcnt_t)
#define BIOC_DISCARD    _BIOC(0x0011)     /* Discards the block device read buffer
                                           * IN:  None
                                           * OUT: None (ioctl return value provides
                                           *      success/failure indication). */

/* NuttX MTD driver ioctl definitions ***************************************/

#define _MTDIOCVALID(c)   (_IOC_TYPE(c)==_MTDIOCBASE)
#define _MTDIOC(nr)       _IO(_MTDIOCBASE,nr)
#define _MTDIOCD(nr,dir)  _IOD(_MTDIOCBASE,nr,dir)
#define _MTDIOCR(nr,t)    _IOR(_MTDIOCBASE,nr,t)
#define _MTDIOCW(nr,t)    _IOW(_MTDIOCBASE,nr,t)
#define _MTDIOCWR(nr,t)   _IOWR(_MTDIOCBASE,nr,t)

/* Socket IOCTLs ************************************************************/

/* See include/nuttx/net/ioctl.h */

#define _SIOCVALID(c)    (_IOC_TYPE(c)==_SIOCBASE)
#define _SIOC(nr)        _IO(_SIOCBASE,nr)
#define _SIOCD(nr,dir)   _IOD(_SIOCBASE,nr,dir)
#define _SIOCR(nr,t)     _IOR(_SIOCBASE,nr,t)
#define _SIOCW(nr,t)     _IOW(_SIOCBASE,nr,t)
#define _SIOCWR(nr,t)    _IOWR(_SIOCBASE,nr,t)

/* NuttX ARP driver ioctl definitions (see netinet/arp.h) *******************/

#define _ARPIOCVALID(c)   (_IOC_TYPE(c)==_ARPIOCBASE)
#define _ARPIOC(nr)       _IO(_ARPIOCBASE,nr)
#define _ARPIOCR(nr,t)    _IOR(_ARPIOCBASE,nr,t)
#define _ARPIOCW(nr,t)    _IOW(_ARPIOCBASE,nr,t)
#define _ARPIOCWR(nr,t)   _IOWR(_ARPIOCBASE,nr,t)

/* NuttX touchscreen ioctl definitions (see nuttx/input/touchscreen.h) ******/

#define _TSIOCVALID(c)    (_IOC_TYPE(c)==_TSIOCBASE)
#define _TSIOC(nr)        _IO(_TSIOCBASE,nr)
#define _TSIOCR(nr,t)     _IOR(_TSIOCBASE,nr,t)
#define _TSIOCW(nr,t)     _IOW(_TSIOCBASE,nr,t)
#define _TSIOCWR(nr,t)    _IOWR(_TSIOCBASE,nr,t)

/* NuttX mouse ioctl definitions (see nuttx/input/mouse.h) ******************/

#define _MSIOCVALID(c)    (_IOC_TYPE(c)==_MSIOCBASE)
#define _MSIOC(nr)        _IO(_MSIOCBASE,nr)
#define _MSIOCD(nr,dir)   _IOD(_MSIOCBASE,nr,dir)
#define _MSIOCR(nr,t)     _IOR(_MSIOCBASE,nr,t)
#define _MSIOCW(nr,t)     _IOW(_MSIOCBASE,nr,t)
#define _MSIOCWR(nr,t)    _IOWR(_MSIOCBASE,nr,t)

/* Perf ioctl definitions (see nuttx/perf.h) ********************************/

#define _PERFIOCVALID(c)    (_IOC_TYPE(c)==_PERFBASE)
#define _PERFIOC(nr)        _IO(_PERFBASE,nr)
#define _PERFIOCD(nr,dir)   _IOD(_PERFBASE,nr,dir)
#define _PERFIOCR(nr,t)     _IOR(_PERFBASE,nr,t)
#define _PERFIOCW(nr,t)     _IOW(_PERFBASE,nr,t)
#define _PERFIOCWR(nr,t)    _IOWR(_PERFBASE,nr,t)

/* NuttX sensor ioctl definitions (see nuttx/sensor/ioctl.h) ****************/

#define _SNIOCVALID(c)    (_IOC_TYPE(c)==_SNIOCBASE)
#define _SNIOC(nr)        _IO(_SNIOCBASE,nr)
#define _SNIOCD(nr,dir)   _IOD(_SNIOCBASE,nr,dir)
#define _SNIOCR(nr,t)     _IOR(_SNIOCBASE,nr,t)
#define _SNIOCW(nr,t)     _IOW(_SNIOCBASE,nr,t)
#define _SNIOCWR(nr,t)    _IOWR(_SNIOCBASE,nr,t)

/* NuttX SENT ioctl definitions (see nuttx/sent/sent.h) *********************/

#define _SENTIOCVALID(c)  (_IOC_TYPE(c)==_SENTIOCBASE)
#define _SENTIOC(nr)      _IO(_SENTIOCBASE,nr)
#define _SENTIOCR(nr,t)   _IOR(_SENTIOCBASE,nr,t)
#define _SENTIOCW(nr,t)   _IOW(_SENTIOCBASE,nr,t)
#define _SENTIOCWR(nr,t)  _IOWR(_SENTIOCBASE,nr,t)

/* NuttX Analog (DAC/ADC) ioctl commands (see nuttx/analog/ioctl.h **********/

#define _ANIOCVALID(c)    (_IOC_TYPE(c)==_ANIOCBASE)
#define _ANIOC(nr)        _IO(_ANIOCBASE,nr)
#define _ANIOCR(nr,t)     _IOR(_ANIOCBASE,nr,t)
#define _ANIOCW(nr,t)     _IOW(_ANIOCBASE,nr,t)
#define _ANIOCWR(nr,t)    _IOWR(_ANIOCBASE,nr,t)

/* NuttX PWM ioctl definitions (see nuttx/timers/pwm.h) *********************/

#define _PWMIOCVALID(c)   (_IOC_TYPE(c)==_PWMIOCBASE)
#define _PWMIOC(nr)       _IO(_PWMIOCBASE,nr)
#define _PWMIOCR(nr,t)    _IOR(_PWMIOCBASE,nr,t)
#define _PWMIOCW(nr,t)    _IOW(_PWMIOCBASE,nr,t)
#define _PWMIOCWR(nr,t)   _IOWR(_PWMIOCBASE,nr,t)

/* NuttX Capture ioctl definitions (see nuttx/timers/capture.h) *************/

#define _CAPIOCVALID(c)   (_IOC_TYPE(c)==_CAPIOCBASE)
#define _CAPIOC(nr)       _IO(_CAPIOCBASE,nr)
#define _CAPIOCD(nr,dir)  _IOD(_CAPIOCBASE,nr,dir)
#define _CAPIOCR(nr,t)    _IOR(_CAPIOCBASE,nr,t)
#define _CAPIOCW(nr,t)    _IOW(_CAPIOCBASE,nr,t)
#define _CAPIOCWR(nr,t)   _IOWR(_CAPIOCBASE,nr,t)

/* NuttX USB CDC/ACM serial driver ioctl definitions ************************/

/* (see nuttx/usb/cdcacm.h) */

#define _CAIOCVALID(c)    (_IOC_TYPE(c)==_CAIOCBASE)
#define _CAIOC(nr)        _IO(_CAIOCBASE,nr)
#define _CAIOCR(nr,t)     _IOR(_CAIOCBASE,nr,t)
#define _CAIOCW(nr,t)     _IOW(_CAIOCBASE,nr,t)
#define _CAIOCWR(nr,t)    _IOWR(_CAIOCBASE,nr,t)

/* NuttX battery driver ioctl definitions ***********************************/

/* (see nuttx/power/battery.h) */

#define _BATIOCVALID(c)   (_IOC_TYPE(c)==_BATIOCBASE)
#define _BATIOC(nr)       _IO(_BATIOCBASE,nr)
#define _BATIOCR(nr,t)    _IOR(_BATIOCBASE,nr,t)
#define _BATIOCW(nr,t)    _IOW(_BATIOCBASE,nr,t)
#define _BATIOCWR(nr,t)   _IOWR(_BATIOCBASE,nr,t)

/* NuttX Quadrature Encoder driver ioctl definitions ************************/

/* (see nuttx/power/battery.h) */

#define _QEIOCVALID(c)    (_IOC_TYPE(c)==_QEIOCBASE)
#define _QEIOC(nr)        _IO(_QEIOCBASE,nr)
#define _QEIOCR(nr,t)     _IOR(_QEIOCBASE,nr,t)
#define _QEIOCW(nr,t)     _IOW(_QEIOCBASE,nr,t)
#define _QEIOCWR(nr,t)    _IOWR(_QEIOCBASE,nr,t)

/* NuttX Audio driver ioctl definitions *************************************/

/* (see nuttx/audio/audio.h) */

#define _AUDIOIOCVALID(c) (_IOC_TYPE(c)==_AUDIOIOCBASE)
#define _AUDIOIOC(nr)     _IO(_AUDIOIOCBASE,nr)
#define _AUDIOIOCD(nr,dir) _IOD(_AUDIOIOCBASE,nr,dir)
#define _AUDIOIOCR(nr,t)  _IOR(_AUDIOIOCBASE,nr,t)
#define _AUDIOIOCW(nr,t)  _IOW(_AUDIOIOCBASE,nr,t)
#define _AUDIOIOCWR(nr,t) _IOWR(_AUDIOIOCBASE,nr,t)

/* LCD character driver ioctl definitions ***********************************/

/* (see nuttx/include/lcd/slcd_codec.h */

#define _LCDIOCVALID(c)   (_IOC_TYPE(c)==_LCDIOCBASE)
#define _LCDIOC(nr)       _IO(_LCDIOCBASE,nr)
#define _LCDIOCR(nr,t)    _IOR(_LCDIOCBASE,nr,t)
#define _LCDIOCW(nr,t)    _IOW(_LCDIOCBASE,nr,t)
#define _LCDIOCWR(nr,t)   _IOWR(_LCDIOCBASE,nr,t)

/* Segment LCD driver ioctl definitions *************************************/

/* (see nuttx/include/lcd/slcd_codec.h */

#define _SLCDIOCVALID(c)  (_IOC_TYPE(c)==_SLCDIOCBASE)
#define _SLCDIOC(nr)      _IO(_SLCDIOCBASE,nr)
#define _SLCDIOCR(nr,t)   _IOR(_SLCDIOCBASE,nr,t)
#define _SLCDIOCW(nr,t)   _IOW(_SLCDIOCBASE,nr,t)
#define _SLCDIOCWR(nr,t)  _IOWR(_SLCDIOCBASE,nr,t)

/* Wireless driver character driver ioctl definitions ***********************/

/* (see nuttx/include/wireless/ioctl.h */

#define _WLCIOCVALID(c)   (_IOC_TYPE(c)==_WLCIOCBASE)
#define _WLCIOC(nr)       _IO(_WLCIOCBASE,nr)
#define _WLCIOCD(nr,dir)  _IOD(_WLCIOCBASE,nr,dir)
#define _WLCIOCR(nr,t)    _IOR(_WLCIOCBASE,nr,t)
#define _WLCIOCW(nr,t)    _IOW(_WLCIOCBASE,nr,t)
#define _WLCIOCWR(nr,t)   _IOWR(_WLCIOCBASE,nr,t)

/* Application Config Data driver ioctl definitions *************************/

/* (see nuttx/include/configdata.h */

#define _CFGDIOCVALID(c)  (_IOC_TYPE(c)==_CFGDIOCBASE)
#define _CFGDIOC(nr)      _IO(_CFGDIOCBASE,nr)
#define _CFGDIOCR(nr,t)   _IOR(_CFGDIOCBASE,nr,t)
#define _CFGDIOCW(nr,t)   _IOW(_CFGDIOCBASE,nr,t)
#define _CFGDIOCWR(nr,t)  _IOWR(_CFGDIOCBASE,nr,t)

/* Timer driver ioctl commands **********************************************/

/* (see nuttx/include/timer.h */

#define _TCIOCVALID(c)    (_IOC_TYPE(c)==_TCIOCBASE)
#define _TCIOC(nr)        _IO(_TCIOCBASE,nr)
#define _TCIOCR(nr,t)     _IOR(_TCIOCBASE,nr,t)
#define _TCIOCW(nr,t)     _IOW(_TCIOCBASE,nr,t)
#define _TCIOCWR(nr,t)    _IOWR(_TCIOCBASE,nr,t)

/* Joystick driver ioctl definitions ****************************************/

/* Discrete Joystick (see nuttx/include/input/djoystick.h */

#define _JOYIOCVALID(c)   (_IOC_TYPE(c)==_JOYBASE)
#define _JOYIOC(nr)       _IO(_JOYBASE,nr)

/* FIFOs and pipe driver ioctl definitions **********************************/

#define _PIPEIOCVALID(c)    (_IOC_TYPE(c)==_PIPEBASE)
#define _PIPEIOC(nr)        _IO(_PIPEBASE,nr)
#define _PIPEIOCR(nr,t)     _IOR(_PIPEBASE,nr,t)
#define _PIPEIOCW(nr,t)     _IOW(_PIPEBASE,nr,t)
#define _PIPEIOCWR(nr,t)    _IOWR(_PIPEBASE,nr,t)

#define PIPEIOC_POLICY      _PIPEIOC(0x0001)  /* Set buffer policy
                                               * IN: unsigned long integer
                                               *     0=free on last close
                                               *       (default)
                                               *     1=fre when empty
                                               * OUT: None */

#define PIPEIOC_POLLINTHRD  _PIPEIOC(0x0002)  /* Set pipe POLLIN
                                               * notifty buffer threshold.
                                               * IN: unsigned long integer.
                                               *     POLLIN only occurs when
                                               *     buffer contains more
                                               *     bytes than the
                                               *     threshold.
                                               * OUT: None */

#define PIPEIOC_POLLOUTTHRD _PIPEIOC(0x0003)  /* Set pipe POLLOUT
                                               * notifty buffer threshold.
                                               * IN: unsigned long integer.
                                               *     POLLOUT only occurs
                                               *     when buffer can accept
                                               *     more bytes than
                                               *     threshold.
                                               * OUT: None */

/* Pipe peek interface
 * IN: pipe_peek_s
 * OUT: Length of data. If the pipe is empty: 0 if there is no writer
 *      anymore, otherwise the error EAGAIN.
 */

#define PIPEIOC_PEEK        _PIPEIOCW(0x0004, struct pipe_peek_s)

#define PIPEIOC_SETSIZE     _PIPEIOC(0x0005)  /* Pipe get size interface
                                               * IN: size_t
                                               * OUT: None */

/* Pipe get size interface
 * IN: None
 * OUT: int
 */

#define PIPEIOC_GETSIZE     _PIPEIOCR(0x0006, unsigned int)

#define PIPEIOC_ATOMICWRITE _PIPEIOC(0x0007)  /* Set atomic writev mode
                                               * IN: unsigned long (0 to
                                               *     disable, non-zero to
                                               *     enable)
                                               * OUT: None */

/* RTC driver ioctl definitions *********************************************/

/* (see nuttx/include/rtc.h */

#define _RTCIOCVALID(c)       (_IOC_TYPE(c)==_RTCBASE)
#define _RTCIOC(nr)           _IO(_RTCBASE,nr)
#define _RTCIOCR(nr,t)        _IOR(_RTCBASE,nr,t)
#define _RTCIOCW(nr,t)        _IOW(_RTCBASE,nr,t)
#define _RTCIOCWR(nr,t)       _IOWR(_RTCBASE,nr,t)

/* Relay driver ioctl definitions *******************************************/

/* (see nuttx/power/relay.h */

#define _RELAYIOCVALID(c)     (_IOC_TYPE(c)==_RELAYBASE)
#define _RELAYIOC(nr)         _IO(_RELAYBASE,nr)
#define _RELAYIOCR(nr,t)      _IOR(_RELAYBASE,nr,t)
#define _RELAYIOCW(nr,t)      _IOW(_RELAYBASE,nr,t)
#define _RELAYIOCWR(nr,t)     _IOWR(_RELAYBASE,nr,t)

/* CAN driver ioctl definitions *********************************************/

/* (see nuttx/can/can.h */

#define _CANIOCVALID(c)       (_IOC_TYPE(c)==_CANBASE)
#define _CANIOC(nr)           _IO(_CANBASE,nr)
#define _CANIOCR(nr,t)        _IOR(_CANBASE,nr,t)
#define _CANIOCW(nr,t)        _IOW(_CANBASE,nr,t)
#define _CANIOCWR(nr,t)       _IOWR(_CANBASE,nr,t)

/* Button driver ioctl definitions ******************************************/

/* (see nuttx/input/buttons.h */

#define _BTNIOCVALID(c)       (_IOC_TYPE(c)==_BTNBASE)
#define _BTNIOC(nr)           _IO(_BTNBASE,nr)
#define _BTNIOCR(nr,t)        _IOR(_BTNBASE,nr,t)
#define _BTNIOCW(nr,t)        _IOW(_BTNBASE,nr,t)
#define _BTNIOCWR(nr,t)       _IOWR(_BTNBASE,nr,t)

/* User LED driver ioctl definitions ****************************************/

/* (see nuttx/leds/usersled.h */

#define _ULEDIOCVALID(c)      (_IOC_TYPE(c)==_ULEDBASE)
#define _ULEDIOC(nr)          _IO(_ULEDBASE,nr)
#define _ULEDIOCR(nr,t)       _IOR(_ULEDBASE,nr,t)
#define _ULEDIOCW(nr,t)       _IOW(_ULEDBASE,nr,t)
#define _ULEDIOCWR(nr,t)      _IOWR(_ULEDBASE,nr,t)

/* Zero Cross driver ioctl definitions **************************************/

/* (see nuttx/include/sensor/zerocross.h */

#define _ZCIOCVALID(c)        (_IOC_TYPE(c)==_ZCBASE)
#define _ZCIOC(nr)            _IO(_ZCBASE,nr)
#define _ZCIOCR(nr,t)         _IOR(_ZCBASE,nr,t)
#define _ZCIOCW(nr,t)         _IOW(_ZCBASE,nr,t)
#define _ZCIOCWR(nr,t)        _IOWR(_ZCBASE,nr,t)

/* Loop driver ioctl definitions ********************************************/

/* (see nuttx/include/fs/loop.h */

#define _LOOPIOCVALID(c)      (_IOC_TYPE(c)==_LOOPBASE)
#define _LOOPIOC(nr)          _IO(_LOOPBASE,nr)
#define _LOOPIOCD(nr,dir)     _IOD(_LOOPBASE,nr,dir)
#define _LOOPIOCR(nr,t)       _IOR(_LOOPBASE,nr,t)
#define _LOOPIOCW(nr,t)       _IOW(_LOOPBASE,nr,t)
#define _LOOPIOCWR(nr,t)      _IOWR(_LOOPBASE,nr,t)

/* Modem driver ioctl definitions *******************************************/

/* see nuttx/include/modem/ioctl.h */

#define _MODEMIOCVALID(c)     (_IOC_TYPE(c)==_MODEMBASE)
#define _MODEMIOC(nr)         _IO(_MODEMBASE,nr)
#define _MODEMIOCR(nr,t)      _IOR(_MODEMBASE,nr,t)
#define _MODEMIOCW(nr,t)      _IOW(_MODEMBASE,nr,t)
#define _MODEMIOCWR(nr,t)     _IOWR(_MODEMBASE,nr,t)

/* I2C driver ioctl definitions *********************************************/

/* see nuttx/include/i2c/i2c_master.h */

#define _I2CIOCVALID(c)       (_IOC_TYPE(c)==_I2CBASE)
#define _I2CIOC(nr)           _IO(_I2CBASE,nr)
#define _I2CIOCR(nr,t)        _IOR(_I2CBASE,nr,t)
#define _I2CIOCW(nr,t)        _IOW(_I2CBASE,nr,t)
#define _I2CIOCWR(nr,t)       _IOWR(_I2CBASE,nr,t)

/* SPI driver ioctl definitions *********************************************/

/* see nuttx/include/spi/spi_transfer.h */

#define _SPIIOCVALID(c)       (_IOC_TYPE(c)==_SPIBASE)
#define _SPIIOC(nr)           _IO(_SPIBASE,nr)
#define _SPIIOCR(nr,t)        _IOR(_SPIBASE,nr,t)
#define _SPIIOCW(nr,t)        _IOW(_SPIBASE,nr,t)
#define _SPIIOCWR(nr,t)       _IOWR(_SPIBASE,nr,t)

/* GPIO driver command definitions ******************************************/

/* see nuttx/include/ioexpander/gpio.h */

#define _GPIOCVALID(c)        (_IOC_TYPE(c)==_GPIOBASE)
#define _GPIOC(nr)            _IO(_GPIOBASE,nr)
#define _GPIOCR(nr,t)         _IOR(_GPIOBASE,nr,t)
#define _GPIOCW(nr,t)         _IOW(_GPIOBASE,nr,t)
#define _GPIOCWR(nr,t)        _IOWR(_GPIOBASE,nr,t)

/* Contactless driver ioctl definitions *************************************/

/* (see nuttx/include/contactless/ioctl.h */

#define _CLIOCVALID(c)        (_IOC_TYPE(c)==_CLIOCBASE)
#define _CLIOC(nr)            _IO(_CLIOCBASE,nr)
#define _CLIOCR(nr,t)         _IOR(_CLIOCBASE,nr,t)
#define _CLIOCW(nr,t)         _IOW(_CLIOCBASE,nr,t)
#define _CLIOCWR(nr,t)        _IOWR(_CLIOCBASE,nr,t)

/* USB-C controller driver ioctl definitions ********************************/

/* (see nuttx/include/usb/xxx.h */

#define _USBCIOCVALID(c)      (_IOC_TYPE(c)==_USBCBASE)
#define _USBCIOC(nr)          _IO(_USBCBASE,nr)
#define _USBCIOCR(nr,t)       _IOR(_USBCBASE,nr,t)
#define _USBCIOCW(nr,t)       _IOW(_USBCBASE,nr,t)
#define _USBCIOCWR(nr,t)      _IOWR(_USBCBASE,nr,t)

/* 802.15.4 MAC driver ioctl definitions ************************************/

/* (see nuttx/include/wireless/ieee802154/ieee802154_mac.h */

#define _MAC802154IOCVALID(c) (_IOC_TYPE(c)==_MAC802154BASE)
#define _MAC802154IOC(nr)     _IO(_MAC802154BASE,nr)
#define _MAC802154IOCD(nr,dir) _IOD(_MAC802154BASE,nr,dir)
#define _MAC802154IOCR(nr,t)  _IOR(_MAC802154BASE,nr,t)
#define _MAC802154IOCW(nr,t)  _IOW(_MAC802154BASE,nr,t)
#define _MAC802154IOCWR(nr,t) _IOWR(_MAC802154BASE,nr,t)

/* Power-Related IOCTLs *****************************************************/

#define _PWRIOCVALID(c)       (_IOC_TYPE(c)==_PWRBASE)
#define _PWRIOC(nr)           _IO(_PWRBASE,nr)
#define _PWRIOCD(nr,dir)      _IOD(_PWRBASE,nr,dir)
#define _PWRIOCR(nr,t)        _IOR(_PWRBASE,nr,t)
#define _PWRIOCW(nr,t)        _IOW(_PWRBASE,nr,t)
#define _PWRIOCWR(nr,t)       _IOWR(_PWRBASE,nr,t)

/* Frame buffer character drivers *******************************************/

#define _FBIOCVALID(c)        (_IOC_TYPE(c)==_FBIOCBASE)
#define _FBIOC(nr)            _IO(_FBIOCBASE,nr)
#define _FBIOCR(nr,t)         _IOR(_FBIOCBASE,nr,t)
#define _FBIOCW(nr,t)         _IOW(_FBIOCBASE,nr,t)
#define _FBIOCWR(nr,t)        _IOWR(_FBIOCBASE,nr,t)

/* NxTerm character drivers *************************************************/

#define _NXTERMVALID(c)       (_IOC_TYPE(c)==_NXTERMBASE)
#define _NXTERMIOC(nr)        _IO(_NXTERMBASE,nr)
#define _NXTERMIOCR(nr,t)     _IOR(_NXTERMBASE,nr,t)
#define _NXTERMIOCW(nr,t)     _IOW(_NXTERMBASE,nr,t)
#define _NXTERMIOCWR(nr,t)    _IOWR(_NXTERMBASE,nr,t)

/* NuttX RF ioctl definitions (see nuttx/rf/ioctl.h) ************************/

#define _RFIOCVALID(c)        (_IOC_TYPE(c)==_RFIOCBASE)
#define _RFIOC(nr)            _IO(_RFIOCBASE,nr)
#define _RFIOCR(nr,t)         _IOR(_RFIOCBASE,nr,t)
#define _RFIOCW(nr,t)         _IOW(_RFIOCBASE,nr,t)
#define _RFIOCWR(nr,t)        _IOWR(_RFIOCBASE,nr,t)

/* Rpmsg drivers ************************************************************/

#define _RPMSGIOCVALID(c)     (_IOC_TYPE(c)==_RPMSGBASE)
#define _RPMSGIOC(nr)         _IO(_RPMSGBASE,nr)
#define _RPMSGIOCD(nr,dir)    _IOD(_RPMSGBASE,nr,dir)
#define _RPMSGIOCR(nr,t)      _IOR(_RPMSGBASE,nr,t)
#define _RPMSGIOCW(nr,t)      _IOW(_RPMSGBASE,nr,t)
#define _RPMSGIOCWR(nr,t)     _IOWR(_RPMSGBASE,nr,t)

/* Note drivers *************************************************************/

#define _NOTEIOCVALID(c)      (_IOC_TYPE(c) == _NOTEBASE)
#define _NOTEIOC(nr)          _IO(_NOTEBASE,nr)
#define _NOTEIOCD(nr,dir)     _IOD(_NOTEBASE,nr,dir)
#define _NOTEIOCR(nr,t)       _IOR(_NOTEBASE,nr,t)
#define _NOTEIOCW(nr,t)       _IOW(_NOTEBASE,nr,t)
#define _NOTEIOCWR(nr,t)      _IOWR(_NOTEBASE,nr,t)

/* Remote Control drivers ***************************************************/

#define _RCIOCVALID(c)        (_IOC_TYPE(c)==_RCIOCBASE)
#define _RCIOC(nr)            _IO(_RCIOCBASE,nr)
#define _RCIOCR(nr,t)         _IOR(_RCIOCBASE,nr,t)
#define _RCIOCW(nr,t)         _IOW(_RCIOCBASE,nr,t)
#define _RCIOCWR(nr,t)        _IOWR(_RCIOCBASE,nr,t)

/* Hime drivers *************************************************************/

#define _HIMEMIOCVALID(c)     (_IOC_TYPE(c) == _HIMEMBASE)
#define _HIMEMIOC(nr)         _IO(_HIMEMBASE,nr)
#define _HIMEMIOCR(nr,t)      _IOR(_HIMEMBASE,nr,t)
#define _HIMEMIOCW(nr,t)      _IOW(_HIMEMBASE,nr,t)
#define _HIMEMIOCWR(nr,t)     _IOWR(_HIMEMBASE,nr,t)

/* Efuse drivers ************************************************************/

#define _EFUSEIOCVALID(c)     (_IOC_TYPE(c) == _EFUSEBASE)
#define _EFUSEIOC(nr)         _IO(_EFUSEBASE,nr)
#define _EFUSEIOCR(nr,t)      _IOR(_EFUSEBASE,nr,t)
#define _EFUSEIOCW(nr,t)      _IOW(_EFUSEBASE,nr,t)
#define _EFUSEIOCWR(nr,t)     _IOWR(_EFUSEBASE,nr,t)

/* Motor drivers ************************************************************/

#define _MTRIOCVALID(c)       (_IOC_TYPE(c) == _MTRIOBASE)
#define _MTRIOC(nr)           _IO(_MTRIOBASE,nr)
#define _MTRIOCD(nr,dir)      _IOD(_MTRIOBASE,nr,dir)
#define _MTRIOCR(nr,t)        _IOR(_MTRIOBASE,nr,t)
#define _MTRIOCW(nr,t)        _IOW(_MTRIOBASE,nr,t)
#define _MTRIOCWR(nr,t)       _IOWR(_MTRIOBASE,nr,t)

/* Stepper drivers **********************************************************/

#define _STEPIOCVALID(c)      (_IOC_TYPE(c) == _STEPIOBASE)
#define _STEPIOC(nr)          _IO(_STEPIOBASE,nr)
#define _STEPIOCR(nr,t)       _IOR(_STEPIOBASE,nr,t)
#define _STEPIOCW(nr,t)       _IOW(_STEPIOBASE,nr,t)
#define _STEPIOCWR(nr,t)      _IOWR(_STEPIOBASE,nr,t)

/* MATH drivers *************************************************************/

#define _MATHIOCVALID(c)      (_IOC_TYPE(c) == _MATHIOBASE)
#define _MATHIOC(nr)          _IO(_MATHIOBASE,nr)
#define _MATHIOCR(nr,t)       _IOR(_MATHIOBASE,nr,t)
#define _MATHIOCW(nr,t)       _IOW(_MATHIOBASE,nr,t)
#define _MATHIOCWR(nr,t)      _IOWR(_MATHIOBASE,nr,t)

/* MMCSD drivers ************************************************************/

#define _MMCSDIOCVALID(c)     (_IOC_TYPE(c) == _MMCSDIOBASE)
#define _MMCSDIOC(nr)         _IO(_MMCSDIOBASE,nr)
#define _MMCSDIOCD(nr,dir)    _IOD(_MMCSDIOBASE,nr,dir)
#define _MMCSDIOCR(nr,t)      _IOR(_MMCSDIOBASE,nr,t)
#define _MMCSDIOCW(nr,t)      _IOW(_MMCSDIOBASE,nr,t)
#define _MMCSDIOCWR(nr,t)     _IOWR(_MMCSDIOBASE,nr,t)

/* Bluetooth ioctl definitions **********************************************/

#define _BLUETOOTHIOCVALID(c) (_IOC_TYPE(c)==_BLUETOOTHBASE)
#define _BLUETOOTHIOC(nr)     _IO(_BLUETOOTHBASE,nr)
#define _BLUETOOTHIOCD(nr,dir) _IOD(_BLUETOOTHBASE,nr,dir)
#define _BLUETOOTHIOCR(nr,t)  _IOR(_BLUETOOTHBASE,nr,t)
#define _BLUETOOTHIOCW(nr,t)  _IOW(_BLUETOOTHBASE,nr,t)
#define _BLUETOOTHIOCWR(nr,t) _IOWR(_BLUETOOTHBASE,nr,t)

/* Packet radio ioctl definitions *******************************************/

#define _PKRADIOIOCVALID(c)   (_IOC_TYPE(c)==_PKTRADIOBASE)
#define _PKRADIOIOC(nr)       _IO(_PKTRADIOBASE,nr)
#define _PKRADIOIOCR(nr,t)    _IOR(_PKTRADIOBASE,nr,t)
#define _PKRADIOIOCW(nr,t)    _IOW(_PKTRADIOBASE,nr,t)
#define _PKRADIOIOCWR(nr,t)   _IOWR(_PKTRADIOBASE,nr,t)

/* LTE device ioctl definitions *********************************************/

#define _LTEIOCVALID(c)       (_IOC_TYPE(c)==_LTEBASE)
#define _LTEIOC(nr)           _IO(_LTEBASE,nr)
#define _LTEIOCR(nr,t)        _IOR(_LTEBASE,nr,t)
#define _LTEIOCW(nr,t)        _IOW(_LTEBASE,nr,t)
#define _LTEIOCWR(nr,t)       _IOWR(_LTEBASE,nr,t)

/* Video device ioctl definitions *******************************************/

#define _VIDIOCVALID(c)       (_IOC_TYPE(c)==_VIDIOCBASE)
#define _VIDIOC(nr)           _IO(_VIDIOCBASE,nr)
#define _VIDIOCD(nr,dir)      _IOD(_VIDIOCBASE,nr,dir)
#define _VIDIOCR(nr,t)        _IOR(_VIDIOCBASE,nr,t)
#define _VIDIOCW(nr,t)        _IOW(_VIDIOCBASE,nr,t)
#define _VIDIOCWR(nr,t)       _IOWR(_VIDIOCBASE,nr,t)

/* cellularctl() command definitions ****************************************/

#define _CELLIOCVALID(c)      (_IOC_TYPE(c)==_CELLIOCBASE)
#define _CELLIOC(nr)          _IO(_CELLIOCBASE,nr)
#define _CELLIOCR(nr,t)       _IOR(_CELLIOCBASE,nr,t)
#define _CELLIOCW(nr,t)       _IOW(_CELLIOCBASE,nr,t)
#define _CELLIOCWR(nr,t)      _IOWR(_CELLIOCBASE,nr,t)

/* mipidsi driver ioctl definitions *****************************************/

#define _MIPIDSIIOCVALID(c)   (_IOC_TYPE(c)==_MIPIDSIBASE)
#define _MIPIDSIIOC(nr)       _IO(_MIPIDSIBASE,nr)
#define _MIPIDSIIOCR(nr,t)    _IOR(_MIPIDSIBASE,nr,t)
#define _MIPIDSIIOCW(nr,t)    _IOW(_MIPIDSIBASE,nr,t)
#define _MIPIDSIIOCWR(nr,t)   _IOWR(_MIPIDSIBASE,nr,t)

/* Secure element ioctl definitions *****************************************/

/* (see nuttx/include/crypto/se05x.h */

#define _SEIOCVALID(c)        (_IOC_TYPE(c)==_SEIOCBASE)
#define _SEIOC(nr)            _IO(_SEIOCBASE,nr)
#define _SEIOCD(nr,dir)       _IOD(_SEIOCBASE,nr,dir)
#define _SEIOCR(nr,t)         _IOR(_SEIOCBASE,nr,t)
#define _SEIOCW(nr,t)         _IOW(_SEIOCBASE,nr,t)
#define _SEIOCWR(nr,t)        _IOWR(_SEIOCBASE,nr,t)

/* syslog driver ioctl definitions ******************************************/

#define _SYSLOGVALID(c)       (_IOC_TYPE(c)==_SYSLOGBASE)
#define _SYSLOGIOC(nr)        _IO(_SYSLOGBASE,nr)
#define _SYSLOGIOCR(nr,t)     _IOR(_SYSLOGBASE,nr,t)
#define _SYSLOGIOCW(nr,t)     _IOW(_SYSLOGBASE,nr,t)
#define _SYSLOGIOCWR(nr,t)    _IOWR(_SYSLOGBASE,nr,t)

/* Wireless driver network ioctl definitions ********************************/

/* (see nuttx/include/wireless/wireless.h */

#define _WLIOCVALID(c)        (_IOC_TYPE(c)==_WLIOCBASE)
#define _WLIOC(nr)            _IO(_WLIOCBASE,nr)

/* boardctl() command definitions *******************************************/

#define _BOARDIOCVALID(c)     (_IOC_TYPE(c)==_BOARDBASE)
#define _BOARDIOC(nr)         _IO(_BOARDBASE,nr)

/* FPAG configuration ioctl definitions *************************************/

#define _FPGACFGVALID(c)      (_IOC_TYPE(c) == _FPGACFGBASE)
#define _FPGACFGIOC(nr)       _IO(_FPGACFGBASE,nr)
#define _FPGACFGIOCD(nr,dir)  _IOD(_FPGACFGBASE,nr,dir)
#define _FPGACFGIOCR(nr,t)    _IOR(_FPGACFGBASE,nr,t)
#define _FPGACFGIOCW(nr,t)    _IOW(_FPGACFGBASE,nr,t)
#define _FPGACFGIOCWR(nr,t)   _IOWR(_FPGACFGBASE,nr,t)

/* Pci controller drivers ***************************************************/

#define _PCIIOCVALID(c)       (_IOC_TYPE(c)==_PCIBASE)
#define _PCIIOC(nr)           _IO(_PCIBASE,nr)
#define _PCIIOCR(nr,t)        _IOR(_PCIBASE,nr,t)
#define _PCIIOCW(nr,t)        _IOW(_PCIBASE,nr,t)
#define _PCIIOCWR(nr,t)       _IOWR(_PCIBASE,nr,t)

/* I3C driver ioctl definitions *********************************************/

/* see nuttx/include/i3c/i3c_driver.h */

#define _I3CIOCVALID(c)       (_IOC_TYPE(c)==_I3CBASE)
#define _I3CIOC(nr)           _IO(_I3CBASE,nr)
#define _I3CIOCR(nr,t)        _IOR(_I3CBASE,nr,t)
#define _I3CIOCW(nr,t)        _IOW(_I3CBASE,nr,t)
#define _I3CIOCWR(nr,t)       _IOWR(_I3CBASE,nr,t)

/* Force Feedback driver command definitions ********************************/

/* see nuttx/include/input/ff.h */

#define _FFIOCVALID(c)        (_IOC_TYPE(c)==_FFIOCBASE)
#define _FFIOC(nr)            _IO(_FFIOCBASE,nr)
#define _FFIOCD(nr,dir)       _IOD(_FFIOCBASE,nr,dir)
#define _FFIOCR(nr,t)         _IOR(_FFIOCBASE,nr,t)
#define _FFIOCW(nr,t)         _IOW(_FFIOCBASE,nr,t)
#define _FFIOCWR(nr,t)        _IOWR(_FFIOCBASE,nr,t)

/* Pinctrl driver command definitions ***************************************/

/* see nuttx/include/pinctrl/pinctrl.h */

#define _PINCTRLIOCVALID(c)   (_IOC_TYPE(c)==_PINCTRLBASE)
#define _PINCTRLIOC(nr)       _IO(_PINCTRLBASE,nr)
#define _PINCTRLIOCR(nr,t)    _IOR(_PINCTRLBASE,nr,t)
#define _PINCTRLIOCW(nr,t)    _IOW(_PINCTRLBASE,nr,t)
#define _PINCTRLIOCWR(nr,t)   _IOWR(_PINCTRLBASE,nr,t)

/* NuttX i2s driver ioctl definitions ***************************************/

/* (see nuttx/audio/i2s.h) */

#define _I2SOCVALID(c) (_IOC_TYPE(c)==_I2SOCBASE)
#define _I2SOC(nr)     _IO(_I2SOCBASE,nr)
#define _I2SOCR(nr,t)  _IOR(_I2SOCBASE,nr,t)
#define _I2SOCW(nr,t)  _IOW(_I2SOCBASE,nr,t)
#define _I2SOCWR(nr,t) _IOWR(_I2SOCBASE,nr,t)

/* 1WIRE driver ioctl definitions *******************************************/

/* see nuttx/1wire/1wire.h */

#define _1WIREIOCVALID(c) (_IOC_TYPE(c)==_1WIREBASE)
#define _1WIREIOC(nr)     _IO(_1WIREBASE,nr)
#define _1WIREIOCD(nr,dir)  _IOD(_1WIREBASE,nr,dir)
#define _1WIREIOCR(nr,t)  _IOR(_1WIREBASE,nr,t)
#define _1WIREIOCW(nr,t)  _IOW(_1WIREBASE,nr,t)
#define _1WIREIOCWR(nr,t) _IOWR(_1WIREBASE,nr,t)

/* EEPROM driver ioctl definitions ******************************************/

/* (see nuttx/include/eeprom/eeprom.h */

#define _EEPIOCVALID(c)    (_IOC_TYPE(c)==_EEPIOCBASE)
#define _EEPIOC(nr)        _IO(_EEPIOCBASE,nr)
#define _EEPIOCR(nr,t)     _IOR(_EEPIOCBASE,nr,t)
#define _EEPIOCW(nr,t)     _IOW(_EEPIOCBASE,nr,t)
#define _EEPIOCWR(nr,t)    _IOWR(_EEPIOCBASE,nr,t)

/* PTP driver ioctl definitions *********************************************/

/* see nuttx/include/ptp_clock.h */

#define _PTPIOCVALID(c)       (_IOC_TYPE(c)==_PTPBASE)
#define _PTPIOC(nr)           _IO(_PTPBASE,nr)
#define _PTPIOCR(nr,t)        _IOR(_PTPBASE,nr,t)
#define _PTPIOCW(nr,t)        _IOW(_PTPBASE,nr,t)
#define _PTPIOCWR(nr,t)       _IOWR(_PTPBASE,nr,t)

/* DSHOT ioctl definitions (see nuttx/timers/dshot.h) ***********************/

/* see nuttx/include/timers/dshot.h */

#define _DSHOTIOCVALID(c)   (_IOC_TYPE(c)==_DSHOTIOCBASE)
#define _DSHOTIOC(nr)       _IO(_DSHOTIOCBASE,nr)
#define _DSHOTIOCR(nr,t)    _IOR(_DSHOTIOCBASE,nr,t)
#define _DSHOTIOCW(nr,t)    _IOW(_DSHOTIOCBASE,nr,t)
#define _DSHOTIOCWR(nr,t)   _IOWR(_DSHOTIOCBASE,nr,t)

/* Pulse count driver ioctl definitions *************************************/

#define _PULSECOUNTIOCVALID(c) (_IOC_TYPE(c)==_PULSECOUNTBASE)
#define _PULSECOUNTIOC(nr)     _IO(_PULSECOUNTBASE,nr)
#define _PULSECOUNTIOCR(nr,t)  _IOR(_PULSECOUNTBASE,nr,t)
#define _PULSECOUNTIOCW(nr,t)  _IOW(_PULSECOUNTBASE,nr,t)
#define _PULSECOUNTIOCWR(nr,t) _IOWR(_PULSECOUNTBASE,nr,t)

/* nPZero power-saving IC driver ioctl definitions **************************/

/* see include/nuttx/power/npzero.h */

#define _NPZEROIOCVALID(c)     (_IOC_TYPE(c)==_NPZEROIOCBASE)
#define _NPZEROIOC(nr)         _IO(_NPZEROIOCBASE,nr)
#define _NPZEROIOCD(nr,dir)    _IOD(_NPZEROIOCBASE,nr,dir)
#define _NPZEROIOCR(nr,t)      _IOR(_NPZEROIOCBASE,nr,t)
#define _NPZEROIOCW(nr,t)      _IOW(_NPZEROIOCBASE,nr,t)
#define _NPZEROIOCWR(nr,t)     _IOWR(_NPZEROIOCBASE,nr,t)

/* OCU (Output Compare Unit) ioctl definitions ******************************/

/* see nuttx/include/nuttx/timers/ocu.h */

#define _OCUIOCVALID(c)       (_IOC_TYPE(c)==_OCUIOCBASE)
#define _OCUIOC(nr)           _IO(_OCUIOCBASE,nr)
#define _OCUIOCR(nr,t)        _IOR(_OCUIOCBASE,nr,t)
#define _OCUIOCW(nr,t)        _IOW(_OCUIOCBASE,nr,t)
#define _OCUIOCWR(nr,t)       _IOWR(_OCUIOCBASE,nr,t)

/* Rptun drivers ************************************************************/

#define _RPTUNIOCVALID(c)     (_IOC_TYPE(c)==_RPTUNBASE)
#define _RPTUNIOC(nr)         _IO(_RPTUNBASE,nr)

/* VirtIO driver ioctl definitions ******************************************/

/* see nuttx/include/nuttx/virtio/virtio.h */

#define _VIRTIOIOCVALID(c)    (_IOC_TYPE(c)==_VIRTIOBASE)
#define _VIRTIOIOC(nr)        _IO(_VIRTIOBASE,nr)
#define _VIRTIOIOCD(nr,dir)   _IOD(_VIRTIOBASE,nr,dir)
#define _VIRTIOIOCR(nr,t)     _IOR(_VIRTIOBASE,nr,t)
#define _VIRTIOIOCW(nr,t)     _IOW(_VIRTIOBASE,nr,t)
#define _VIRTIOIOCWR(nr,t)    _IOWR(_VIRTIOBASE,nr,t)

/* DMA-Buf driver ioctl definitions *****************************************/

/* see nuttx/include/nuttx/dma-buf.h */

#define _DMABUFIOCVALID(c)    (_IOC_TYPE(c)==_DMABUFBASE)
#define _DMABUFIOC(nr)        _IO(_DMABUFBASE,nr)
#define _DMABUFIOCD(nr,dir)   _IOD(_DMABUFBASE,nr,dir)
#define _DMABUFIOCR(nr,t)     _IOR(_DMABUFBASE,nr,t)
#define _DMABUFIOCW(nr,t)     _IOW(_DMABUFBASE,nr,t)
#define _DMABUFIOCWR(nr,t)    _IOWR(_DMABUFBASE,nr,t)

/* USB/IP driver ioctl definitions ******************************************/

/* see nuttx/include/nuttx/usb/usbip.h */

#define _USBIPIOC(nr)          _IO(_USBIPBASE,nr)
#define _USBIPIOCD(nr,dir)      _IOC(dir,_USBIPBASE,nr,0)
#define _USBIPIOCR(nr,t)        _IOR(_USBIPBASE,nr,t)
#define _USBIPIOCW(nr,t)        _IOW(_USBIPBASE,nr,t)
#define _USBIPIOCWR(nr,t)       _IOWR(_USBIPBASE,nr,t)

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

struct geometry
{
  uint8_t   geo_available;    /* true: The device is available */
  uint8_t   geo_mediachanged; /* true: The media has changed since last query */
  uint8_t   geo_writeenabled; /* true: It is okay to write to this device */
  blkcnt_t  geo_nsectors;     /* Number of sectors on the device */
  blksize_t geo_sectorsize;   /* Size of one sector */

  /* NULL-terminated string representing the device model */

  char      geo_model[NAME_MAX + 1];
};

struct partition_info_s
{
  size_t    numsectors;   /* Number of sectors in the partition */
  size_t    sectorsize;   /* Size in bytes of a single sector */
  off_t     startsector;  /* Offset to the first section/block of the
                           * managed sub-region */

  /* NULL-terminated string representing the name of the parent node of the
   * partition.
   */

  char      parent[NAME_MAX + 1];
};

struct pipe_peek_s
{
  FAR void *buf;
  size_t offset;
  size_t size;
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: ioctl_arglen
 *
 * Description:
 *   Get the contiguous argument buffer size at the device ioctl entry point.
 *   Requests requiring nested pointer marshalling are not supported.
 *
 * Input Parameters:
 *   cmd - The ioctl command
 *   arg - The ioctl argument.  For variable-size requests, the caller must
 *         provide an accessible header or a terminated string.
 *
 * Returned Value:
 *   >0: arg points to a buffer of this size.
 *    0: arg is passed by value or ignored, with no buffer to copy.  A NULL
 *       arg short-circuits to this without inspecting cmd.
 *   <0: Negated errno for an unsupported command or an invalid size.
 *   The result excludes transport headers and does not validate memory
 *   accessibility or guarantee that a particular transport supports cmd.
 *
 ****************************************************************************/

ssize_t ioctl_arglen(int cmd, unsigned long arg);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_FS_IOCTL_H */
