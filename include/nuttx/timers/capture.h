/****************************************************************************
 * include/nuttx/timers/capture.h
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

#ifndef __INCLUDE_NUTTX_TIMERS_CAPTURE_H
#define __INCLUDE_NUTTX_TIMERS_CAPTURE_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/fs/ioctl.h>
#include <nuttx/signal.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* IOCTL Commands ***********************************************************/

/* Command:     CAPIOC_DUTYCYCLE
 * Description: Get the pwm duty from the capture.
 * Arguments:   int8_t pointer to the location to return the duty.
 * Return:      Zero (OK) on success.  Minus one will be returned on failure
 *              with the errno value set appropriately.
 */

#define CAPIOC_DUTYCYCLE _IOC(_IOC_READ, _CAPIOCBASE, 1, 0)

/* Command:     CAPIOC_FREQUENCY
 * Description: Get the pulse frequency from the capture.
 * Arguments:   int32_t pointer to the location to return the frequency.
 * Return:      Zero (OK) on success.  Minus one will be returned on failure
 *              with the errno value set appropriately.
 */

#define CAPIOC_FREQUENCY _IOC(_IOC_READ, _CAPIOCBASE, 2, 0)

/* Command:     CAPIOC_EDGES
 * Description: Get the pwm edges from the capture.
 * Arguments:   int32_t pointer to the location to return the edges.
 * Return:      Zero (OK) on success.  Minus one will be returned on failure
 *              with the errno value set appropriately.
 */

#define CAPIOC_EDGES     _IOC(_IOC_READ, _CAPIOCBASE, 3, 0)

/* Command:     CAPIOC_ALL
 * Description: Get the pwm duty, pulse frequency, pwm edges, from
 *              the capture.
 * Arguments:   A reference to struct cap_all_s.
 * Return:      Zero (OK) on success.  Minus one will be returned on failure
 *              with the errno value set appropriately.
 */

#define CAPIOC_ALL       _IOC(_IOC_READ, _CAPIOCBASE, 4, 0)

/* Command:     CAPIOC_PULSES
 * Description: Read pulse count value.
 * Arguments:   Int pointer to the location to return the count value.
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_PULSES    _CAPIOCR(5, int)

/* Command:     CAPIOC_CLR_CNT
 * Description: Clear pulse count value. Stop counting and then starting
 *              back holds previous count value.
 * Arguments:   None.
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_CLR_CNT   _CAPIOC(6)

/* Command:     CAPIOC_FILTER
 * Description: Configures glitch filter.
 * Arguments:   uint32_t for glitch filter value in ns
 *              or 0 for disable.
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_FILTER    _CAPIOC(7)

/* Command:     CAPIOC_HANDLER
 * Description: Set user function on event callback.
 * Arguments:   xcpt_t type for callback function or NULL
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_HANDLER   _CAPIOC(8)

/* Command:     CAPIOC_ADD_WP
 * Description: Add wacthpoint to unit.
 * Arguments:   Int value to watch.
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_ADD_WP    _CAPIOC(9)

/* Command:     CAPIOC_REGISTER
 * Description: Register capture event notification.
 * Arguments:   A reference to struct cap_notify_s.
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_REGISTER  _IOC(_IOC_WRITE, _CAPIOCBASE, 10, 0)

/* Command:     CAPIOC_UNREGISTER
 * Description: Unregister capture event notification.
 * Arguments:   Int value for capture channel.
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_UNREGISTER _CAPIOC(11)

/* Command:     CAPIOC_SET_EDGE
 * Description: Set the capture edge polarity (handled by the lower half).
 * Arguments:   enum cap_edge_e value.
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_SET_EDGE        _CAPIOC(12)

/* Command:     CAPIOC_START_CAPTURE
 * Description: Start capture on all channels.
 * Arguments:   None.
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_START_CAPTURE   _CAPIOC(13)

/* Command:     CAPIOC_STOP_CAPTURE
 * Description: Stop capture on all channels.
 * Arguments:   None.
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_STOP_CAPTURE    _CAPIOC(14)

/* Command:     CAPIOC_GET_INPUT_STATE
 * Description: Read the input pin state of each channel.
 * Arguments:   uint8_t array (one entry per channel) to return
 *              enum cap_input_state_e values.
 * Return:      OK on success; ERROR on failure.
 */

#define CAPIOC_GET_INPUT_STATE _IOC(_IOC_READ, _CAPIOCBASE, 15, 0)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Activation edge type */

enum cap_edge_e
{
  CAP_EDGE_RISING  = 0,
  CAP_EDGE_FALLING = 1,
  CAP_EDGE_BOTH    = 2,
};

/* Input state */

enum cap_input_state_e
{
  CAP_STATE_IDLE   = 0,
  CAP_STATE_ACTIVE = 1,
};

struct cap_all_s
{
  uint32_t freq;
  uint32_t edges;
  uint8_t  duty;
};

struct cap_lowerhalf_s;
#ifdef CONFIG_CAPTURE_NOTIFY

/* Capture type */

enum cap_type_e
{
  CAP_TYPE_RISING,
  CAP_TYPE_FALLING,
  CAP_TYPE_BOTH,
};

/* Capture notify information, used to cmd:CAPIOC_REGISTER */

struct cap_notify_s
{
  struct sigevent event; /* The signal to be sent */
  int chan;              /* Capture channel */
  enum cap_type_e type;  /* Capture edge type */
  FAR void *ptr;         /* User data pointer */
};

/* Capture edge interrupt notification callback */

typedef CODE void (*capture_notify_t)(FAR struct cap_lowerhalf_s *lower,
                                      FAR void *priv);
#endif

/* This structure provides the "lower-half" driver operations available to
 * the "upper-half" driver.
 */

struct cap_ops_s
{
  /* Required methods *******************************************************/

  /* Start the capture, resetting the configure of timers */

  CODE int (*start)(FAR struct cap_lowerhalf_s *lower);

  /* Stop the capture */

  CODE int (*stop)(FAR struct cap_lowerhalf_s *lower);

  /* Get the result pwm capture duty value */

  CODE int (*getduty)(FAR struct cap_lowerhalf_s *lower,
                      FAR uint8_t *duty);

  /* Get the result pwm capture frequency value */

  CODE int (*getfreq)(FAR struct cap_lowerhalf_s *lower,
                      FAR uint32_t *freq);

  /* Get the result pwm capture edges value (optional) */

  CODE int (*getedges)(FAR struct cap_lowerhalf_s *lower,
                       FAR uint32_t *edges);

  /* Lower-half logic may support platform-specific ioctl commands */

  CODE int (*ioctl)(FAR struct cap_lowerhalf_s *dev,
                    int cmd, unsigned long arg);

#ifdef CONFIG_CAPTURE_NOTIFY
  /* Bind the capture edge interrupt notification callback (optional) */

  CODE int (*bind)(FAR struct cap_lowerhalf_s *lower,
                   enum cap_type_e type, capture_notify_t cb,
                   FAR void *priv);

  /* Un-Bind the capture edge interrupt notification callback (optional) */

  CODE int (*unbind)(FAR struct cap_lowerhalf_s *lower);
#endif

  /* Start capture on a channel */

  CODE int (*start_capture)(FAR struct cap_lowerhalf_s *lower);

  /* Stop capture on a channel */

  CODE int (*stop_capture)(FAR struct cap_lowerhalf_s *lower);

  /* Read current input pin state (ACTIVE/IDLE) */

  CODE int (*get_input_state)(FAR struct cap_lowerhalf_s *lower,
                              FAR uint8_t *state);

  /* Get the current value of the free running counter that time stamps
   * the captured edges (optional).
   */

  CODE int (*getcount)(FAR struct cap_lowerhalf_s *lower,
                       FAR uint32_t *count);

  /* Get the counter value latched by the hardware on the last captured
   * edge (optional).  Called from the notification callback, it gives the
   * time of the edge independently of the interrupt latency.
   */

  CODE int (*getcapture)(FAR struct cap_lowerhalf_s *lower,
                         FAR uint32_t *count);
};

/* This structure provides the publicly visible representation of the
 * "lower-half" driver state structure.  "lower half" drivers will have an
 * internal structure definition that will be cast-compatible with this
 * structure definitions.
 */

struct cap_lowerhalf_s
{
  FAR const struct cap_ops_s *ops;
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
 * Name: cap_register
 *
 * Description:
 *   Register the pulse capture lower half device as 'devpath'
 *
 * Input Parameters:
 *   devpath - The full path to the driver to register. E.g., "/dev/cap0"
 *   lower - An instance of the lower half interface
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.  The following
 *   possible error values may be returned (most are returned by
 *   register_driver()):
 *
 *   EINVAL - 'path' is invalid for this operation
 *   EEXIST - An inode already exists at 'path'
 *   ENOMEM - Failed to allocate in-memory resources for the operation
 *
 ****************************************************************************/

int cap_register(FAR const char *devpath,
                 FAR struct cap_lowerhalf_s *lower);

int cap_register_multiple(FAR const char *devpath,
                          FAR struct cap_lowerhalf_s **lower, int n);

#ifdef CONFIG_FAKE_CAPTURE
/****************************************************************************
 * Name: fake_capture_create
 *
 * Description:
 *   Create a fake capture lower half, without registering it.  It
 *   simulates a square wave whose edges are time stamped by a simulated
 *   free running counter of CONFIG_FAKE_CAPTURE_COUNTER_FREQ Hz.
 *
 * Input Parameters:
 *   freq - The frequency of the simulated signal, in Hz.
 *   duty - The duty cycle of the simulated signal, in percent (1-99).
 *
 * Returned Value:
 *   The new lower half on success; NULL on failure.
 *
 ****************************************************************************/

FAR struct cap_lowerhalf_s *fake_capture_create(uint32_t freq, uint8_t duty);

/****************************************************************************
 * Name: fake_capture_initialize
 *
 * Description:
 *   This function is called by board-specific logic to initialize
 *   fake capture.
 *
 * Input Parameters:
 *   channel - The capture channel number to initialize.
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.  The following
 *   possible error values may be returned (most are returned by
 *   register_driver()):
 *
 ****************************************************************************/

int fake_capture_initialize(int channels);
#endif

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_NUTTX_TIMERS_CAPTURE_H */
