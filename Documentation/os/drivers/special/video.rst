====================
Video Device Drivers
====================

-  ``include/nuttx/video/``. All structures and APIs
   needed to work with video drivers are provided in this header
   file.

V4L2 capture
------------

``drivers/video/v4l2_cap.c`` implements ``/dev/videoN`` on top of an
image sensor (``imgsensor_register()``, ``include/nuttx/video/imgsensor.h``)
for the formats and the controls and an image data interface
(``imgdata_register()``, ``include/nuttx/video/imgdata.h``) that writes
the frames to memory.  ``V4L2_CID_GAIN`` is the sensor gain in driver
units, ``V4L2_CID_ANALOGUE_GAIN`` and ``V4L2_CID_DIGITAL_GAIN`` linear
gains in Q16.16 (0x10000 = 1.0), ``V4L2_CID_EXPOSURE_ABSOLUTE`` the
exposure time in 100 us units.  ``V4L2_CID_EXPOSURE_AUTO_PRIORITY`` is a
boolean control: 0 keeps the frame rate constant and 1 allows the device
to vary the frame rate to adjust exposure.
``V4L2_CID_WHITE_BALANCE_TEMPERATURE`` is the white balance color
temperature in Kelvin and requires manual white balance.

MIPI CSI-2 cameras
------------------

A raw MIPI CSI-2 sensor gives Bayer or monochrome frames that a receiver
with an image signal processor (ISP) turns into images, for example the
STM32N6 DCMIPP.  The two are separate drivers:

- The sensor driver implements ``struct imgsensor_ops_s`` and describes
  its modes in ``mipi_csi_modes`` of ``struct imgsensor_s``.  It is not
  registered with ``imgsensor_register()`` itself; its init function
  returns the ``struct imgsensor_s`` to the board.
- The board passes the sensor to the receiver, which reads the modes and
  the CSI-2 link of the sensor, registers ``imgdata`` and its own
  ``imgsensor`` in front of the raw sensor, and forwards the controls that
  it does not handle itself to the sensor.

``CONFIG_VIDEO_MIPI_CSI`` enables the mode tables, the
``get_mipi_csi_config()`` operation and the helpers of
``include/nuttx/video/csi_sensor.h`` (``drivers/video/csi_sensor.c``).
The receiver selects it, and ``CONFIG_VIDEO_MIPI_CSI_SCALING`` if it can
downscale: a frame size smaller than a sensor mode is then served from the
smallest mode that is large enough.  ``CONFIG_VIDEO_MIPI_CSI_REGDEBUG``
logs every sensor register access.

Adding a MIPI CSI-2 sensor driver
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

See ``drivers/video/imx335.c`` for a complete example.

1. Add ``drivers/video/<sensor>.c`` and ``include/nuttx/video/<sensor>.h``,
   with a Kconfig option that ``depends on VIDEO_MIPI_CSI`` and
   ``select I2C``, and add the file to both ``Make.defs`` and
   ``CMakeLists.txt``.
2. List the modes in a ``imgsensor_mipi_csi_mode_t`` table: the V4L2
   fourcc that the receiver delivers to memory (for example
   ``V4L2_PIX_FMT_SRGGB10``; the wire format is given separately), the
   size and the default frame interval.  Set ``mipi_csi_modes`` and
   ``mipi_csi_modes_num``, and ``fmtdescs``, ``frmsizes`` and
   ``frmintervals`` for the V4L2 enumeration.
3. In ``validate_frame_setting()`` and ``start_capture()``, pick the mode
   with ``csi_sensor_find_mode()`` and check the frame interval.  Program
   the sensor with ``csi_sensor_cci_write_list()`` and the other
   ``csi_sensor_cci_*()`` helpers (16-bit register addresses, big-endian
   data unless ``le`` is set in ``struct csi_sensor_cci_s``);
   ``CSI_SENSOR_REG_DELAY`` in a register table waits ``val`` ms.
4. Implement ``get_mipi_csi_config()``: at least the number of data
   lanes, the line rate per lane in Mbit/s and the CSI-2 data type of a
   mode at a frame interval.  Fill the line and frame timing when known.
5. Implement the controls.  ``V4L2_CID_EXPOSURE_ABSOLUTE`` and
   ``V4L2_CID_ANALOGUE_GAIN`` (and ``V4L2_CID_DIGITAL_GAIN`` if the sensor
   has it) let the automatic exposure of the receiver drive any sensor.
6. Check the chip ID in the init function and return NULL if the sensor
   does not respond.  The board powers the sensor, calls the init function
   and passes the result to the receiver.

imx219
------

Sony IMX219 8 MP sensor (``CONFIG_VIDEO_IMX219``, needs
``CONFIG_VIDEO_MIPI_CSI``): I2C address 0x10, RAW10 on two MIPI CSI-2
lanes, input clock given to ``imx219_initialize()`` (24 MHz on Raspberry
Pi modules).  The modes are 3280x2464, 1920x1080, 1640x1232 and 640x480;
the start-up mode is selected with ``CONFIG_VIDEO_IMX219_DEFMODE_*``.  It
supports exposure, analogue gain and test pattern controls.

imx335
------

Sony IMX335 5 MP sensor (``CONFIG_VIDEO_IMX335``, needs
``CONFIG_VIDEO_MIPI_CSI``): I2C address 0x1a, RAW10 RGGB
(``V4L2_PIX_FMT_SRGGB10``) on two MIPI CSI-2 lanes, input clock 6, 18,
24, 27 or 74.25 MHz.  The modes are 2592x1944 at 25 or 30 frames per
second and 2/2 binned 1296x972 at 25, 30, 50 or 60 frames per second.  It
supports ``V4L2_CID_EXPOSURE_ABSOLUTE``, ``V4L2_CID_GAIN`` (0.3 dB steps,
0-240 for 0-72 dB) and ``V4L2_CID_ANALOGUE_GAIN`` and
``V4L2_CID_DIGITAL_GAIN``; the sensor has one gain, of which the part
above 30 dB is digital.  The initial values are
``CONFIG_VIDEO_IMX335_EXPOSURE`` and ``CONFIG_VIDEO_IMX335_GAIN``.  It
needs a capture interface with an image signal processor.

ov2640
------

OmniVision OV2640 2 MP sensor with an 8-bit parallel bus
(``CONFIG_VIDEO_OV2640_SENSOR``, ``drivers/video/ov2640_sensor.c``): I2C
address 0x30, input clock 6 to 24 MHz, RGB565, YUV 4:2:2 or JPEG.  An
RGB565 or YUV frame can have any size from 160x120 to 800x600 with width and
height multiples of four.  A JPEG frame can have any size from 320x240 to
1600x1200 with the width a multiple of 16 and the height a multiple of eight.
The sensor crops the image to the aspect ratio of the frame and scales it
down.  Its array runs in the 800x600 mode, or in the 1600x1200 mode, at half
the frame rate, for larger frames.  A JPEG picture taken during a video
stream keeps the exposure of the video.  The driver supports the horizontal
and vertical flip and the test pattern controls.

``CONFIG_VIDEO_OV2640`` selects an older driver, which only configures the
sensor for a fixed size and has no V4L2 interface.

max7456
-------

23 March 2019
Bill Gatliff <bgat@billgatliff.com>

The code in drivers/video/max7456.[ch] is a preliminary device driver for the MAX7456 analog
on-screen-display generator. This SPI slave chip is a popular feature in many
embedded devices due its low cost and power requirements. In particular, you
see it a lot on drone flight-management units.

I use the term "preliminary" because at present, only the most rudimentary
capabilities of the chip are supported:

 * chip reset and startup
 * read and write low-level chip control registers (DEBUG mode only)
 * write CA (Character Address) data to the chip's framebuffer memory

Some key missing features are, in no particular order:

 * VSYNC and HSYNC synchronization (prevents flicker)
 * ability to update NVM (define custom character sets)

If you have a factory-fresh chip, then the datasheet shows you what the factory
character data set looks like. If you've used the chip in other scenarios,
i.e. with Betaflight or similar, then your chip will almost certainly have had
the factory character data replaced with something application-specific.

Either way, you'll probably want to update your character set before long. I
should probably get that working, unless you want to take a look at it
yoruself...

The max7456_register() function starts things rolling. The omnibusf4 target
device provides an example (there may be others by the time you read this).

In normal use, the driver creates a set of interfaces under /dev, i.e.::

  /dev/osd0/fb
  /dev/osd0/raw   (*)
  /dev/osd0/vsync (*)

* - not yet implemented

By writing character data to the "fb" interface, you'll see data appear on the
display. NOTE that the data you write is NOT, for example, ASCII text: it is
the addresses of the characters in the chip's onboard character map.

For example, if entry 42 in your onboard character map is a bitmap that looks
like "H", then when you write the ASCII "*" (decimal 42, hex 2a), you'll see
that "H" appear on your screen.

If you build the code with the DEBUG macro defined, you will see a bunch more interfaces::

  /dev/osd0/VM0
  /dev/osd0/VM1
  /dev/osd/DMM
  ...
  ...

These are interfaces to the low-level chip registers, which can be read and/or
written to help you figure out what's going on inside the chip. They're
probably more useful for me than you, but there they are in case I'm wrong
about that.

b.g.

Depth (time-of-flight) cameras
------------------------------

Multizone and depth time-of-flight sensors produce an image and are V4L2
capture devices; single-zone sensors report one distance through the
sensor framework (``SENSOR_TYPE_PROXIMITY``).  The frame is
``V4L2_PIX_FMT_Z16``: one little-endian 16-bit distance in millimetres
per pixel, 0 when the pixel has no valid target.  The resolutions and
the frame rates are V4L2 frame sizes and frame intervals; an interval
entry that sets a size or a format only applies to it.

vl53l5cx
--------

ST VL53L5CX multizone time-of-flight sensor (``CONFIG_VIDEO_VL53L5CX``) on
I2C, address 0x29.  The driver provides both the ``imgsensor`` and
``imgdata`` ops; ``vl53l5cx_register()`` checks the device ID and
registers its own capture device with ``capture_register()``.  The one
format is ``V4L2_PIX_FMT_Z16`` in the sensor's zone order:

=====  ==========  ==============
Size   Frame rate  Default
=====  ==========  ==============
8x8    1-15 Hz     yes, at 15 Hz
4x4    1-60 Hz
=====  ==========  ==============

A zone is 0 when its target status is not 5 or 9; in the first frame
after a start all zones have status 6 (no wrap-around check yet).  A
frame that fails the integrity check is returned zeroed with
``V4L2_BUF_FLAG_ERROR``; a frame with no queued buffer is dropped and the
sensor keeps ranging.  Frame intervals are rounded to whole frames per
second.  The first ``VIDIOC_STREAMON`` boots the sensor and writes its
firmware (about 1.1 s at 1 MHz I2C); the last close puts it to sleep.
The sensor INT output starts each frame read on the low priority work
queue; the board passes the INT handling and the I2C address in
``struct vl53l5cx_config_s``.

The sensor keeps its firmware in RAM.  The build downloads the firmware
and default data, ``vl53l5cx_buffers.h`` from ST's VL53L5CX Ultra Lite
Driver (X-CUBE-TOF1 v3.4.3), to ``drivers/video/vl53l5cx``.  It is under
the BSD-3-Clause license, so the driver depends on
``CONFIG_ALLOW_BSD_COMPONENTS``.
