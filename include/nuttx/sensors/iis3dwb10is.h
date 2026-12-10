/****************************************************************************
 * include/nuttx/sensors/iis3dwb10is.h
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

#ifndef __INCLUDE_NUTTX_SENSORS_IIS3DWB10IS_H
#define __INCLUDE_NUTTX_SENSORS_IIS3DWB10IS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/irq.h>
#include <nuttx/spi/spi.h>

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Interrupt pin that signals the FIFO watermark (INT_CTRL2, INT_CTRL3) */

enum iis3dwb10is_int_e
{
  IIS3DWB10IS_INT1 = 0,           /* INT1 pin (default) */
  IIS3DWB10IS_INT2 = 1            /* INT2 pin */
};

/* Accelerometer full scale (CTRL2 FS_XL).  Also the argument of
 * SNIOC_SETFULLSCALE, given in g: 50, 100 or 200.
 */

enum iis3dwb10is_fs_e
{
  IIS3DWB10IS_FS_50G  = 0,        /* +/-50 g (default) */
  IIS3DWB10IS_FS_100G = 1,        /* +/-100 g */
  IIS3DWB10IS_FS_200G = 2         /* +/-200 g */
};

/* LPF1 bandwidth (ST_CTRL LPF1_CFG, Table 63).  A fixed bandwidth wider
 * than the one the output data rate supports (Table 10) is narrowed to
 * that one.
 */

enum iis3dwb10is_lpf1_e
{
  IIS3DWB10IS_LPF1_AUTO = 0,      /* Follow the output data rate (default) */
  IIS3DWB10IS_LPF1_20000HZ,       /* 20.0 kHz */
  IIS3DWB10IS_LPF1_17200HZ,       /* 17.2 kHz */
  IIS3DWB10IS_LPF1_14700HZ,       /* 14.7 kHz */
  IIS3DWB10IS_LPF1_12000HZ,       /* 12.0 kHz */
  IIS3DWB10IS_LPF1_9320HZ,        /* 9.32 kHz */
  IIS3DWB10IS_LPF1_6890HZ,        /* 6.89 kHz */
  IIS3DWB10IS_LPF1_4550HZ,        /* 4.55 kHz */
  IIS3DWB10IS_LPF1_2560HZ         /* 2.56 kHz */
};

/* Attach the interrupt handler to the GPIO wired to the selected INT pin.
 * The pin is push-pull and the interrupt should fire on its active edge
 * (rising edge unless int_active_low is set).
 */

typedef CODE int (*iis3dwb10is_attach_t)(xcpt_t handler, FAR void *arg);

/* Platform data.  Pass NULL to iis3dwb10is_register() for the defaults:
 * polling, +/-50 g and LPF1 following the output data rate.
 */

struct iis3dwb10is_config_s
{
  iis3dwb10is_attach_t attach;         /* Attach INT handler, NULL to poll */
  uint8_t              int_pin;        /* enum iis3dwb10is_int_e */
  bool                 int_active_low; /* INT pin active low */
  uint8_t              fs;             /* enum iis3dwb10is_fs_e */
  uint8_t              lpf1;           /* enum iis3dwb10is_lpf1_e */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * Name: iis3dwb10is_register
 *
 * Description:
 *   Register the ST IIS3DWB10IS vibration sensor as the uORB topic
 *   sensor_accel<devno>.  The chip select used is
 *   SPIDEV_ACCELEROMETER(devno).
 *
 * Input Parameters:
 *   devno  - Instance number of the uORB topic and of the chip select.
 *   spi    - An instance of the SPI interface to use to communicate with
 *            the IIS3DWB10IS.
 *   config - Platform data, copied by the driver.  NULL selects polling,
 *            +/-50 g and LPF1 following the output data rate.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int iis3dwb10is_register(int devno, FAR struct spi_dev_s *spi,
                         FAR const struct iis3dwb10is_config_s *config);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_SENSORS_IIS3DWB10IS_H */
