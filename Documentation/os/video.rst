===============
Video Subsystem
===============

NuttX provides a V4L2-compatible video capture interface for cameras and
other video sources. Applications open a capture device such as
``/dev/video0`` and use the V4L2 ioctls defined in
``include/sys/videoio.h`` to enumerate formats, frame sizes, frame
intervals and controls, queue buffers and capture frames.

Capture architecture
====================

The camera upper half in ``drivers/video/v4l2_cap.c`` implements the
``/dev/videoN`` capture nodes. It is built when ``CONFIG_VIDEO_STREAM`` is
enabled and uses two lower-half interfaces:

- ``imgdata`` (``include/nuttx/video/imgdata.h``) configures the image
  data path and writes captured frames to memory. Drivers include
  ``drivers/video/video_fake.c`` for a software test pattern, the
  simulator camera in ``arch/sim/src/sim/sim_camera.c``, and SoC camera
  and sensor drivers.
- ``imgsensor`` (``include/nuttx/video/imgsensor.h``) describes the
  sensor formats and controls. A driver may implement both interfaces.

The capture node supports the usual V4L2 sequence: ``VIDIOC_QUERYCAP``,
``VIDIOC_ENUM_FMT``, ``VIDIOC_ENUM_FRAMESIZES``,
``VIDIOC_ENUM_FRAMEINTERVALS``, ``VIDIOC_S_FMT``/``G_FMT``,
``VIDIOC_REQBUFS``, ``VIDIOC_QBUF``/``VIDIOC_DQBUF``,
``VIDIOC_STREAMON``/``VIDIOC_STREAMOFF``, and the control ioctls.
Buffers may be allocated by the driver (``V4L2_MEMORY_MMAP``), supplied by
the application (``V4L2_MEMORY_USERPTR``), or imported from DMA-BUF when
``CONFIG_DMA_SHARED_BUFFER`` is enabled.

The supported pixel formats and control IDs are defined in
``include/sys/videoio.h`` and ``include/sys/video_controls.h``. Raw,
compressed and depth formats are described by V4L2 fourcc codes. See the
:doc:`Video Device Drivers </os/drivers/special/video>` documentation for
the capture drivers, sensors and controls.

USB cameras
===========

USB Video Class (UVC) cameras are supported by the UVC host driver in
``drivers/usbhost/usbhost_uvc.c``. It enumerates UVC devices on an
isochronous capable USB host controller and registers each camera through
the same V4L2 capture upper half. See the
:doc:`USB Video Class (UVC) Host Driver </os/drivers/special/uvc_host>`
for configuration and limitations.

Applications
============

The :doc:`nxcamera </applications/system/nxcamera/index>` command is an
interactive tool for configuring a capture device and streaming frames.
The :doc:`camera </applications/examples/camera/index>` example captures
still images, and the
:doc:`uvc_cam </applications/examples/uvc_cam/index>` example streams
camera frames to a USB host.
