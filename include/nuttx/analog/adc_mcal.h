/****************************************************************************
 * include/nuttx/analog/adc_mcal.h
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
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 ****************************************************************************/

#ifndef __INCLUDE_NUTTX_ANALOG_ADC_MCAL_H
#define __INCLUDE_NUTTX_ANALOG_ADC_MCAL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifdef CONFIG_MCAL_ADC

#include <stddef.h>
#include <stdint.h>

#include <nuttx/analog/ioctl.h>
#include <nuttx/irq.h>

#include "Adc.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Optional group control commands.  A command is only exposed when the EB
 * configuration compiles the corresponding MCAL API (switch names are taken
 * from the vendor's Adc_Cfg.h); the driver guards its cases the same way and
 * reports -ENOTTY for a command whose API is not configured.
 */

#if ADC_ENABLE_START_STOP_GROUP_API == STD_ON
#define ANIOC_STOP                  _ANIOC(AN_MCAL_ADC_FIRST + 0)
#endif

#if ADC_GRP_NOTIF_CAPABILITY == STD_ON
#define ANIOC_ENABLE_NOTIFICATION   _ANIOC(AN_MCAL_ADC_FIRST + 1)
#define ANIOC_DISABLE_NOTIFICATION  _ANIOC(AN_MCAL_ADC_FIRST + 2)
#endif

#if ADC_HW_TRIGGER_API == STD_ON
#define ANIOC_ENABLE_HW_TRIGGER     _ANIOC(AN_MCAL_ADC_FIRST + 3)
#define ANIOC_DISABLE_HW_TRIGGER    _ANIOC(AN_MCAL_ADC_FIRST + 4)
#endif

/* Non-blocking startup calibration query.  The result is the ioctl return
 * value: 1 when the startup calibration has completed, 0 while it is still
 * ongoing, and a negated errno on failure.  ARG is not used, so the command
 * also works in protected builds where user pointers cannot be dereferenced.
 */

#define ANIOC_GET_STARTUP_CALIB_STATUS _ANIOC(AN_MCAL_ADC_FIRST + 5)

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Startup calibration handshake between the board and this adaptation layer.
 *
 * The numeric values below are an implementation detail of this interface.
 * The board MUST translate its vendor status into these identifiers; casting
 * a vendor enum is wrong whenever the vendor numbering differs (for example
 * a vendor whose 1 means "failed" and 2 means "done").  The driver rejects
 * values outside the enum as ADC_E_INVALID_PARAM, so a missing translation
 * fails fast instead of turning into a calibration timeout.
 *
 * There is deliberately no board-reported "failed" state: the board only
 * reports what the hardware says (ongoing / done / not started).  Whether the
 * calibration actually succeeded is judged by the driver: when the configured
 * wait expires without MCAL_ADC_CALIB_DONE, the driver treats it as an ADC
 * self-test failure (DET ADC_E_STATE_TRANSITION_FAILURE, open() -> -EIO).
 *
 *   return Adc_GetStartupCalibStatus() == ADC_STARTUP_CALIB_OVER
 *            ? MCAL_ADC_CALIB_DONE : MCAL_ADC_CALIB_BUSY;
 *
 * Driver handling of the reported status:
 *
 *   BUSY          - sleep CONFIG_MCAL_ADC_CALIB_POLL_MS and poll again
 *   DONE          - calibration finished, open() proceeds
 *   NOT_TRIGGERED - normal transient right after Adc_Init(); polled like
 *                   BUSY, reported once through awarn(), and visible as the
 *                   "last status" if the wait eventually expires
 *   other value   - DET ADC_E_INVALID_PARAM, open() -> -EIO
 *   timeout       - treated as a self-test failure: DET
 *                   ADC_E_STATE_TRANSITION_FAILURE, open() -> -EIO
 *
 * When CONFIG_MCAL_ADC_CALIBRATION is disabled the hooks are ignored and
 * open() never waits.
 */

enum mcal_adc_calib_status_e
{
  MCAL_ADC_CALIB_BUSY = 0,     /* Calibration still ongoing */
  MCAL_ADC_CALIB_DONE,         /* Calibration completed */
  MCAL_ADC_CALIB_NOT_TRIGGERED /* Calibration was never started (transient) */
};

/* Optional hooks supplied by the board.  Both are only used when
 * CONFIG_MCAL_ADC_CALIBRATION is enabled.
 *
 *   start  - invoked together with Adc_Init(), i.e. whenever mcal_config is
 *            not NULL.  The board calls mcal_adc_initialize() exactly once
 *            per core during bring-up.  NULL if the vendor initialization
 *            already starts the calibration (the usual case).  A negative
 *            return is propagated as the initialize() error.
 *   status - polled from the first open(), bounded by
 *            CONFIG_MCAL_ADC_CALIB_TIMEOUT_MS.  MUST map the vendor status
 *            into enum mcal_adc_calib_status_e, never cast it.  NULL means
 *            "no wait".
 */

struct mcal_adc_calib_ops_s
{
  CODE int (*start)(void);
  CODE enum mcal_adc_calib_status_e (*status)(void);
};

/* Board-level configuration for one ADC group.
 *
 * One entry describes one NuttX ADC device bound to one MCAL ADC group.
 * Core affinity is the caller's responsibility; a board passes the array
 * that belongs to the current core.
 *
 * calib is module wide, not per group: the startup calibration belongs to
 * the Adc module and there is a single status for the whole MCU.  Every
 * entry of one core's array should therefore point to the same instance.
 * The driver starts the calibration from the FIRST entry and lets each
 * device poll its own entry's status hook.
 *
 * irq/isr are supplied by the chip/board layer so that this adaptation
 * layer never computes SRC addresses and never depends on a vendor's
 * register headers:
 *
 *   irq >= 0, isr == NULL   : the adapter attaches its own ISR and only
 *                             bridges results to the NuttX ADC FIFO.
 *   irq >= 0, isr != NULL   : the adapter attaches an ISR that first
 *                             invokes the board ISR (vendor dispatch,
 *                             e.g. Adc_ValidResultEventHandler()), then
 *                             bridges results.
 *
 * irq must be >= 0.  Results are delivered from the interrupt handler, so
 * an externally routed completion (e.g. DMA) is not supported yet and a
 * negative IRQ is rejected by mcal_adc_initialize().
 */

struct mcal_adc_config_s
{
  uint32_t      group_id;     /* MCAL ADC group ID */
  uint32_t      num_channels; /* Channels in the group, must match EB */
  const char   *devpath;      /* Device path, e.g. "/dev/adc0" */
  int           irq;          /* IRQ number, must be >= 0 */
  CODE xcpt_t   isr;          /* Vendor ISR hook, or NULL */
  FAR const struct mcal_adc_calib_ops_s *calib; /* Calibration or NULL */
};

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
#define EXTERN extern "C"
extern "C"
{
#else
#define EXTERN extern
#endif

/****************************************************************************
 * Name: mcal_adc_initialize
 *
 * Description:
 *   Initialize the AUTOSAR MCAL ADC module for the CURRENT core, then
 *   register the NuttX ADC devices belonging to THIS core as /dev/adc<N>.
 *
 *   Core affinity is the caller's responsibility: pick the per-core
 *   Adc_ConfigType and the per-core device array before invoking.
 *   Typical pattern at board level:
 *
 *     int cpu = up_cpu_index();
 *     mcal_adc_initialize(g_adc_mcal_config[cpu],
 *                         g_adc_devs[cpu],
 *                         g_adc_devs_count[cpu]);
 *
 *   Adc_Init() only starts the startup calibration; completion is waited
 *   for (bounded, sleeping) on the first open() of each device, using the
 *   board-supplied status hook.  Both hooks are only used when
 *   CONFIG_MCAL_ADC_CALIBRATION is enabled.
 *
 * Input Parameters:
 *   mcal_config  - AUTOSAR Adc_ConfigType for THIS core.  Passed verbatim
 *                  to Adc_Init().  NULL skips Adc_Init() (assumes MCAL is
 *                  already initialized).
 *   devinfos     - Array of ADC group devices that belong to THIS core.
 *                  Must not be NULL.  Each entry carries its calibration
 *                  hooks in .calib (see struct mcal_adc_calib_ops_s); the
 *                  module-wide start hook is taken from devinfos[0].
 *   ndevinfos    - Number of entries in devinfos[].  Must be >= 1 and not
 *                  exceed CONFIG_MCAL_ADC_MAX_DEVICES.
 *
 * Returned Value:
 *   Zero (OK) on success.  When one device cannot be created, only that
 *   device is skipped and the remaining entries are still registered; the
 *   first such error is returned.  Descriptor errors found before any
 *   device is created make the call fail immediately with -EINVAL.
 *
 ****************************************************************************/

int mcal_adc_initialize(FAR const Adc_ConfigType *mcal_config,
                        FAR const struct mcal_adc_config_s *devinfos,
                        size_t ndevinfos);

#undef EXTERN
#ifdef __cplusplus
}
#endif

#endif /* CONFIG_MCAL_ADC */
#endif /* __INCLUDE_NUTTX_ANALOG_ADC_MCAL_H */
