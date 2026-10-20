/****************************************************************************
 * include/nuttx/timers/pwm.h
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

#ifndef __INCLUDE_NUTTX_TIMERS_PWM_H
#define __INCLUDE_NUTTX_TIMERS_PWM_H

/* For the purposes of this driver, a PWM device is any device that generates
 * periodic output pulses of controlled frequency and pulse width. Such a
 * device might be used, for example, to perform pulse-width modulated
 * output.
 *
 * The PWM driver is split into two parts:
 *
 * 1) An "upper half", generic driver that provides the common PWM interface
 *    to application level code, and
 * 2) A "lower half", platform-specific driver that implements the low-level
 *    timer controls to implement the PWM functionality.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdbool.h>
#include <nuttx/compiler.h>

#include <fixedmath.h>

#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifndef CONFIG_PWM_NCHANNELS
#  define CONFIG_PWM_NCHANNELS 1
#endif

/* Configuration ************************************************************/

/* CONFIG_PWM - Enables because PWM driver support
 * CONFIG_DEBUG_PWM_INFO - This will generate output that can be use to
 *   debug the PWM driver.
 */

/* Channel Numbers **********************************************************/

/* PWM channels should use numbers from 1 to CONFIG_PWM_NCHANNELS. Channel
 * number 0 indicates the channel not used and therefore is skipped by
 * the driver (its output remains at the value defined by the peripheral),
 * number -1 indicates the channel and all following channels are not used.
 */

/* IOCTL Commands ***********************************************************/

/* The PWM module uses a standard character driver framework.  However, since
 * the PWM driver is a device control interface and not a data transfer
 * interface, the majority of the functionality is implemented in driver
 * ioctl calls.  The PWM ioctl commands are listed below:
 *
 * PWMIOC_SETCHARACTERISTICS - Set the characteristics of the next
 *  pulsed output and start the pulsed output. It will change the
 *  characteristics of the pulsed output on the fly if the timer is
 *  already started.
 *
 *  ioctl argument: A read-only reference to struct pwm_info_s that provides
 *  the characteristics of the pulsed output.
 *
 * PWMIOC_GETCHARACTERISTICS - Get the currently selected characteristics of
 *                             the pulsed output (independent of whether the
 *                             output is start or stopped).
 *
 *  ioctl argument:  A reference to struct pwm_info_s to receive the
 *  characteristics of the pulsed output.
 *
 * PWMIOC_START - Start the pulsed output.  The PWMIOC_SETCHARACTERISTICS
 *  command must have previously been sent.
 *
 *  ioctl argument:  None
 *
 * PWMIOC_STOP - Stop the pulsed output.  This command will stop the PWM
 *  and return immediately.
 *
 *  ioctl argument:  None
 *
 * PWMIOC_FAULTS_FETCH_AND_CLEAR - Fetch current faults and clear them.
 *  This command will clear fault inputs and re-enable PWM output. It also
 *  fetches the faults active before the clear operation.
 *
 *  ioctl argument:  A pointer to an unsigned long bitmask of fault inputs to
 *  be cleared. The previously active faults are also saved into this
 *  bitmask, therefore it ioctl is both input and output. Passing NULL
 *  clears all active faults and does not read them back. Passing a pointer
 *  to a bitmask full of zeros will read the current faults and clear none.
 */

#define PWMIOC_SETCHARACTERISTICS      _PWMIOCW(1, struct pwm_info_s)
#define PWMIOC_GETCHARACTERISTICS      _PWMIOCR(2, struct pwm_info_s)
#define PWMIOC_START                   _PWMIOC(3)
#define PWMIOC_STOP                    _PWMIOC(4)
#define PWMIOC_FAULTS_FETCH_AND_CLEAR  _PWMIOCWR(5, unsigned long)

#define PWMIOC_SETOUTPUTIDLE           _PWMIOC(6)
#define PWMIOC_GETOUTPUTSTATE          _PWMIOCWR(7, struct pwm_output_state_s)
#define PWMIOC_ENABLENOTIFY            _PWMIOCW(8, struct pwm_notify_s)
#define PWMIOC_DISABLENOTIFY           _PWMIOC(9)
#define PWMIOC_GETPOWERSTATE           _PWMIOCR(10, uint8_t)
#define PWMIOC_SETPOWERSTATE           _PWMIOC(11)

/* PWM channel polarity *****************************************************/

/* These are helper definitions for setting PWM channel output polarity to
 * logical low or high level. The pulsed output should start with this
 * logical value.
 * The output polarity of the PWM's disabled channel does not depend on this
 * value, refer to DCPOL instead.
 */

#define PWM_CPOL_NDEF             0   /* Not defined, default value by arch driver should be used */
#define PWM_CPOL_LOW              1   /* Logical zero */
#define PWM_CPOL_HIGH             2   /* Logical one */

/* PWM disabled channel polarity ********************************************/

/* The output of the PWM disabled channel may depend on the platform
 * dependent peripheral. These helper definitions can be used for setting
 * the disabled channel's output state.
 */

#define PWM_DCPOL_NDEF           0   /* Not defined, the default output state is arch dependent */
#define PWM_DCPOL_LOW            1   /* Logical zero */
#define PWM_DCPOL_HIGH           2   /* Logical one  */

/* Edge notification types */

#define PWM_EDGE_RISING          0x00
#define PWM_EDGE_FALLING         0x01
#define PWM_EDGE_BOTH            0x02

/* Power state definitions */

#define PWM_FULL_POWER           0x00

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Output state query parameter */

struct pwm_output_state_s
{
  int8_t channel;
  bool state;                       /* Output: true=HIGH, false=LOW */
};

/* Edge notification parameter */

struct pwm_notify_s
{
  int8_t channel;
  uint8_t edge;                     /* PWM_EDGE_RISING/FALLING/BOTH */
};

/* If the PWM peripheral supports multiple output channels, then this
 * structure describes the output state on one channel.
 */

struct pwm_chan_s
{
  ub16_t duty;
#ifdef CONFIG_PWM_OVERWRITE
  bool ch_outp_ovrwr;
  bool ch_outp_ovrwr_val;
#endif
#ifdef CONFIG_PWM_DEADTIME
  ub16_t dead_time_a;
  ub16_t dead_time_b;
#endif
  uint8_t cpol;
  uint8_t dcpol;
  int8_t channel;                    /* Channel number: 1~N=active, 0=skip, -1=end */
};

#ifdef CONFIG_PWM_FREQUENCY_FIXED
typedef ub32_t pwm_freq_t;
#else
typedef uint32_t pwm_freq_t;
#endif

/* This structure describes the characteristics of the pulsed output */

struct pwm_info_s
{
  pwm_freq_t         frequency; /* Frequency of the pulse train */

  /* Per-channel output state */

  struct pwm_chan_s  channels[CONFIG_PWM_NCHANNELS];

  FAR void           *arg;      /* User provided argument to be used in the
                                 * lower half */
};

/* This structure is a set a callback functions used to call from the upper-
 * half, generic PWM driver into lower-half, platform-specific logic that
 * supports the low-level timer outputs.
 */

struct pwm_lowerhalf_s;
struct pwm_ops_s
{
  /* This method is called when the driver is opened.  The lower half driver
   * should configure and initialize the device so that it is ready for use.
   * It should not, however, output pulses until the start method is called.
   */

  CODE int (*setup)(FAR struct pwm_lowerhalf_s *dev);

  /* This method is called when the driver is closed.  The lower half driver
   * should stop pulsed output, free any resources, disable the timer
   * hardware, and put the system into the lowest possible power usage state
   */

  CODE int (*shutdown)(FAR struct pwm_lowerhalf_s *dev);

  /* (Re-)initialize the timer resources and start the pulsed output. The
   * start method should return an error if it cannot start the timer with
   * the given parameter (frequency or duty)
   */

  CODE int (*start)(FAR struct pwm_lowerhalf_s *dev,
                    FAR const struct pwm_info_s *info);

  /* Stop the pulsed output and reset the timer resources */

  CODE int (*stop)(FAR struct pwm_lowerhalf_s *dev);

  /* Lower-half logic may support platform-specific ioctl commands */

  CODE int (*ioctl)(FAR struct pwm_lowerhalf_s *dev,
                    int cmd, unsigned long arg);

  /* Set channel output to configured idle state immediately. */

  CODE int (*set_output_idle)(FAR struct pwm_lowerhalf_s *dev,
                              int channel);

  /* Read channel output state (HIGH/LOW). */

  CODE int (*get_output_state)(FAR struct pwm_lowerhalf_s *dev,
                               int channel, FAR bool *state);

  /* Enable edge notification, must cancel pending interrupts. */

  CODE int (*enable_notify)(FAR struct pwm_lowerhalf_s *dev,
                            int channel, uint8_t edge);

  /* Disable edge notification. */

  CODE int (*disable_notify)(FAR struct pwm_lowerhalf_s *dev,
                             int channel);

  /* Get current power state. */

  CODE int (*get_power_state)(FAR struct pwm_lowerhalf_s *dev,
                              FAR uint8_t *state);

  /* Execute power state transition. */

  CODE int (*set_power_state)(FAR struct pwm_lowerhalf_s *dev,
                              uint8_t state);
};

/* This structure is the generic form of state structure used by lower half
 * timer driver.  This state structure is passed to the pwm driver when the
 * driver is initialized.  Then, on subsequent callbacks into the lower half
 * timer logic, this structure is provided so that the timer logic can
 * maintain state information.
 *
 * Normally that timer logic will have its own, custom state structure
 * that is simply cast to struct pwm_lowerhalf_s.  In order to perform such
 * casts, the initial fields of the custom state structure match the initial
 * fields of the following generic PWM state structure.
 */

struct pwm_lowerhalf_s
{
  /* The first field of this state structure must be a pointer to the PWM
   * callback structure:
   */

  FAR const struct pwm_ops_s *ops;

  /* The custom timer state structure may include additional fields after
   * the pointer to the PWM callback structure.
   */
};

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/****************************************************************************
 * "Upper-Half" PWM Driver Interfaces
 ****************************************************************************/

/****************************************************************************
 * Name: pwm_register
 *
 * Description:
 *   This function binds an instance of a "lower half" timer driver with the
 *   "upper half" PWM device and registers that device so that can be used
 *   by application code.
 *
 *   When this function is called, the "lower half" driver should be in the
 *   reset state (as if the shutdown() method had already been called).
 *
 * Input Parameters:
 *   path - The full path to the driver to be registers in the NuttX pseudo-
 *     filesystem.  The recommended convention is to name all PWM drivers
 *     as "/dev/pwm0", "/dev/pwm1", etc.  where the driver path differs only
 *     in the "minor" number at the end of the device name.
 *   dev - A pointer to an instance of lower half timer driver. This instance
 *     is bound to the PWM driver and must persists as long as the driver
 *     persists.
 *
 * Returned Value:
 *   Zero on success; a negated errno value on failure.
 *
 ****************************************************************************/

int pwm_register(FAR const char *path, FAR struct pwm_lowerhalf_s *dev);

/****************************************************************************
 * Platform-Independent "Lower-Half" PWM Driver Interfaces
 ****************************************************************************/

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_TIMERS_PWM_H */
