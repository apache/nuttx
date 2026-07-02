/****************************************************************************
 * drivers/analog/adc_mcal.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <debug.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <sys/types.h>

#include <nuttx/analog/adc.h>
#include <nuttx/analog/ioctl.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/signal.h>
#include <nuttx/spinlock.h>

#include <nuttx/analog/adc_mcal.h>

/* Some vendor configurations do not emit the error reporting switches */

#ifndef ADC_DEV_ERR_REPORTING
#  define ADC_DEV_ERR_REPORTING STD_OFF
#endif

#ifndef ADC_RUNTIME_ERR_REPORTING
#  define ADC_RUNTIME_ERR_REPORTING STD_OFF
#endif

#if (ADC_DEV_ERR_REPORTING == STD_ON) || \
    (ADC_RUNTIME_ERR_REPORTING == STD_ON)
#  include "Det.h"
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The startup calibration wait is a sleeping wait: the vendor MCAL has no
 * calibration-complete notification and Adc_Init() returns before the
 * calibration finishes.  Both the total timeout and the poll interval are
 * configurable (CONFIG_MCAL_ADC_CALIB_TIMEOUT_MS /
 * CONFIG_MCAL_ADC_CALIB_POLL_MS).
 */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct mcal_adc_dev_s
{
  struct adc_dev_s                     dev;
  FAR const struct mcal_adc_config_s  *config;
  FAR const struct adc_callback_s     *callback;
  FAR Adc_ValueGroupType              *result_buffer;
  spinlock_t                           lock;
  mutex_t                              ioctl_lock;
  uint32_t                             dropped;
  uint32_t                             read_errors;
  bool                                 irq_active;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int  mcal_adc_bind(FAR struct adc_dev_s *dev,
                          FAR const struct adc_callback_s *callback);
static void mcal_adc_reset(FAR struct adc_dev_s *dev);
static int  mcal_adc_setup(FAR struct adc_dev_s *dev);
static void mcal_adc_shutdown(FAR struct adc_dev_s *dev);
static void mcal_adc_rxint(FAR struct adc_dev_s *dev, bool enable);
static int  mcal_adc_ioctl(FAR struct adc_dev_s *dev, int cmd,
                           unsigned long arg);
static int  mcal_adc_isr(int irq, FAR void *context, FAR void *arg);
static void mcal_adc_group_notify(FAR struct mcal_adc_dev_s *priv);
static void mcal_adc_free_dev(FAR struct mcal_adc_dev_s *priv);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct adc_ops_s g_adc_ops =
{
  .ao_bind     = mcal_adc_bind,
  .ao_reset    = mcal_adc_reset,
  .ao_setup    = mcal_adc_setup,
  .ao_shutdown = mcal_adc_shutdown,
  .ao_rxint    = mcal_adc_rxint,
  .ao_ioctl    = mcal_adc_ioctl,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mcal_adc_bind
 *
 * Description:
 *   Bind the upper-half driver callbacks to the lower-half.
 *
 ****************************************************************************/

static int mcal_adc_bind(FAR struct adc_dev_s *dev,
                         FAR const struct adc_callback_s *callback)
{
  FAR struct mcal_adc_dev_s *priv = (FAR struct mcal_adc_dev_s *)dev;

  if (dev == NULL || callback == NULL)
    {
#if ADC_DEV_ERR_REPORTING == STD_ON
      Det_ReportError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                      ADC_INIT_SID, ADC_E_PARAM_POINTER);
#endif
      aerr("ADC: bind with NULL argument\n");
      return -EINVAL;
    }

  priv->callback = callback;
  return OK;
}

/****************************************************************************
 * Name: mcal_adc_reset
 *
 * Description:
 *   Reset the ADC device.  Hardware reset only, no MCAL initialization.
 *
 ****************************************************************************/

static void mcal_adc_reset(FAR struct adc_dev_s *dev)
{
  UNUSED(dev);
}

/****************************************************************************
 * Name: mcal_adc_setup
 *
 * Description:
 *   Wait (bounded, sleeping) for the startup calibration initiated by
 *   Adc_Init() to complete.  Called on the first open() of the device.
 *
 ****************************************************************************/

/****************************************************************************
 * Name: mcal_adc_calib_wait
 *
 * Description:
 *   Wait (bounded, sleeping) for the startup calibration to complete.  The
 *   board must MAP its vendor status into enum mcal_adc_calib_status_e; a
 *   value outside the enum means a vendor value was cast instead of mapped
 *   and is rejected so that the failure is visible instead of turning into a
 *   silent timeout.
 *
 *   The board never reports a failure: success or failure is judged here.
 *   When the configured wait expires without MCAL_ADC_CALIB_DONE, the ADC
 *   self-test is considered failed.
 *
 *   invalid value -> DET ADC_E_INVALID_PARAM,           -EIO
 *   timeout       -> DET ADC_E_STATE_TRANSITION_FAILURE, -EIO
 *
 ****************************************************************************/

#ifdef CONFIG_MCAL_ADC_CALIBRATION
static int mcal_adc_calib_wait(FAR struct mcal_adc_dev_s *priv)
{
  enum mcal_adc_calib_status_e status = MCAL_ADC_CALIB_BUSY;
  uint32_t elapsed;
  bool not_triggered_warned = false;

  if (priv->config->calib == NULL || priv->config->calib->status == NULL)
    {
      return OK;
    }

  for (elapsed = 0;
       elapsed < CONFIG_MCAL_ADC_CALIB_TIMEOUT_MS;
       elapsed += CONFIG_MCAL_ADC_CALIB_POLL_MS)
    {
      status = priv->config->calib->status();

      switch (status)
        {
          case MCAL_ADC_CALIB_DONE:
            return OK;

          case MCAL_ADC_CALIB_BUSY:
            break;

          case MCAL_ADC_CALIB_NOT_TRIGGERED:
            /* The hardware has not started the calibration yet.  This is a
             * normal transient right after Adc_Init() (the vendor wrapper
             * polls the same way), so keep polling; warn once so that a
             * permanent "never triggered" is visible before the timeout.
             */

            if (!not_triggered_warned)
              {
                awarn("ADC: startup calibration not triggered yet\n");
                not_triggered_warned = true;
              }
            break;

          default:
            /* Outside the enum: almost always a vendor status that was cast
             * instead of mapped by the board hook.
             */

#if ADC_DEV_ERR_REPORTING == STD_ON
            Det_ReportError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                            ADC_INIT_SID, ADC_E_INVALID_PARAM);
#endif
            aerr("ADC: invalid calibration status %d\n", (int)status);
            return -EIO;
        }

      /* Sleep, do not spin: the CPU stays schedulable */

      nxsig_usleep(CONFIG_MCAL_ADC_CALIB_POLL_MS * 1000);
    }

  /* The wait expired without ever seeing MCAL_ADC_CALIB_DONE: judge the
   * ADC self-test as failed instead of only reporting a timeout.
   */

#if ADC_RUNTIME_ERR_REPORTING == STD_ON
  Det_ReportRuntimeError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                         ADC_INIT_SID, ADC_E_STATE_TRANSITION_FAILURE);
#endif
  aerr("ADC: startup calibration failed (%d ms, last status=%d)\n",
       CONFIG_MCAL_ADC_CALIB_TIMEOUT_MS, (int)status);
  return -EIO;
}
#endif /* CONFIG_MCAL_ADC_CALIBRATION */

static int mcal_adc_setup(FAR struct adc_dev_s *dev)
{
  FAR struct mcal_adc_dev_s *priv = (FAR struct mcal_adc_dev_s *)dev;
  Adc_GroupType group = (Adc_GroupType)priv->config->group_id;
  int ret;

  /* Wait for the startup calibration initiated by Adc_Init().  When the
   * feature is disabled, or the board supplies no status hook, open() does
   * not wait at all.
   */

#ifdef CONFIG_MCAL_ADC_CALIBRATION
  ret = mcal_adc_calib_wait(priv);
  if (ret < 0)
    {
      return ret;
    }
#endif

  /* Bind the driver-owned result buffer to the MCAL group.
   *
   * Adc_StartGroupConversion() refuses to start a conversion while the
   * group has no result buffer (DET ADC_E_BUFFER_UNINIT), and
   * Adc_SetupResultBuffer() requires the group to be idle.  Registering the
   * buffer here makes the standard open() -> ioctl(ANIOC_TRIGGER) -> read()
   * sequence work without any vendor specific setup from the application.
   */

  if (Adc_SetupResultBuffer(group, priv->result_buffer) != E_OK)
    {
#if ADC_RUNTIME_ERR_REPORTING == STD_ON
      Det_ReportRuntimeError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                             ADC_SETUPRESULTBUFFER_SID, ADC_E_BUSY);
#endif
      aerr("ADC: Adc_SetupResultBuffer(%lu) failed\n",
           (unsigned long)group);
      return -EIO;
    }

  /* Attach the interrupt here, left disabled, because ao_setup() is the
   * only hook whose error reaches open(): ao_rxint() returns void, so an
   * attach failure there would leave an open device that never delivers
   * results.  ao_rxint() enables the interrupt afterwards.
   */

  ret = irq_attach(priv->config->irq, mcal_adc_isr, priv);
  if (ret < 0)
    {
#if ADC_RUNTIME_ERR_REPORTING == STD_ON
      Det_ReportRuntimeError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                             ADC_INIT_SID, ADC_E_INVALID_ISR);
#endif
      aerr("ADC: irq_attach(%d) failed: %d\n", priv->config->irq, ret);
      return -EIO;
    }

  priv->irq_active = true;
  return OK;
}

/****************************************************************************
 * Name: mcal_adc_shutdown
 *
 * Description:
 *   Release the interrupt and leave the group idle.  The NuttX ADC upper
 *   half calls this on the last close(), it never calls ao_rxint(false), so
 *   the IRQ must be released here.
 *
 *   A conversion may still be running (or its results unread) when the
 *   device is closed.  Stopping the group first keeps Adc_SetupResultBuffer()
 *   on the next open() from failing with ADC_E_BUSY.
 *
 *   Adc_DeInit() is deliberately not called: it is a module wide
 *   operation (all ADC hardware units of the partition) while this hook
 *   only covers one NuttX ADC device.
 *
 ****************************************************************************/

static void mcal_adc_shutdown(FAR struct adc_dev_s *dev)
{
  FAR struct mcal_adc_dev_s *priv = (FAR struct mcal_adc_dev_s *)dev;
#if ADC_ENABLE_START_STOP_GROUP_API == STD_ON
  Adc_GroupType group = (Adc_GroupType)priv->config->group_id;
#endif
  uint32_t read_errors;
  irqstate_t flags;
  uint32_t dropped;
  int ret;

  /* Serialize with a control ioctl that may still be running on another
   * thread.  Releasing the interrupt must not depend on the lock, so the
   * teardown is performed either way.
   */

  ret = nxmutex_lock(&priv->ioctl_lock);

  /* Release the interrupt first so that no new result can arrive while the
   * group is being stopped.
   */

  if (priv->irq_active)
    {
      up_disable_irq(priv->config->irq);
      irq_detach(priv->config->irq);
      priv->irq_active = false;
    }

  /* Adc_StopGroupConversion() reports a DET error when the group is already
   * idle, so ask the MCAL for the current state instead of tracking it in
   * the driver.  The stop API is optional in the EB configuration: when it
   * is not compiled in, the group is left to the board, which must make
   * sure it is idle before the last close (for example by disabling the
   * hardware trigger).  Otherwise the group stays busy and the next open()
   * fails with -EIO because Adc_SetupResultBuffer() reports ADC_E_BUSY.
   */

#if ADC_ENABLE_START_STOP_GROUP_API == STD_ON
  if (Adc_GetGroupStatus(group) != ADC_IDLE)
    {
      Adc_StopGroupConversion(group);
    }
#endif

  /* Report what the interrupt handler had to count instead of logging:
   * samples lost to a full FIFO and failed Adc_ReadGroup() calls.
   */

  flags = spin_lock_irqsave(&priv->lock);
  dropped      = priv->dropped;
  read_errors  = priv->read_errors;
  priv->dropped     = 0;
  priv->read_errors = 0;
  spin_unlock_irqrestore(&priv->lock, flags);

  if (dropped != 0U)
    {
      ainfo("ADC: %s dropped %lu result(s)\n",
            priv->config->devpath, (unsigned long)dropped);
    }

  if (read_errors != 0U)
    {
      aerr("ADC: %s failed to read %lu group result(s)\n",
           priv->config->devpath, (unsigned long)read_errors);
    }

  if (ret >= 0)
    {
      nxmutex_unlock(&priv->ioctl_lock);
    }
}

/****************************************************************************
 * Name: mcal_adc_rxint
 *
 * Description:
 *   Enable or disable the ADC RX interrupt.  mcal_adc_setup() attaches the
 *   interrupt (left disabled) so that an attach failure can be returned to
 *   open(); this hook only enables it.  Attaching here remains as a fallback
 *   for callers that enable the interrupt without a prior setup.
 *
 *   Called from the upper half open() path (task context only), so the
 *   sleeping ioctl mutex is used instead of the spinlock: it serializes this
 *   setup against a control ioctl or a concurrent shutdown without keeping
 *   interrupts disabled.  priv->lock stays reserved for the state shared
 *   with the interrupt handler (the dropped counter).
 *
 ****************************************************************************/

static void mcal_adc_rxint(FAR struct adc_dev_s *dev, bool enable)
{
  FAR struct mcal_adc_dev_s *priv = (FAR struct mcal_adc_dev_s *)dev;
  int irq = priv->config->irq;
  int ret;

  ret = nxmutex_lock(&priv->ioctl_lock);
  if (ret < 0)
    {
      aerr("ADC: rxint lock failed: %d\n", ret);
      return;
    }

  if (enable)
    {
      if (!priv->irq_active)
        {
          ret = irq_attach(irq, mcal_adc_isr, priv);
          if (ret < 0)
            {
              nxmutex_unlock(&priv->ioctl_lock);
#if ADC_RUNTIME_ERR_REPORTING == STD_ON
              Det_ReportRuntimeError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                                     ADC_INIT_SID, ADC_E_INVALID_ISR);
#endif
              aerr("ADC: irq_attach(%d) failed: %d\n", irq, ret);
              return;
            }

          priv->irq_active = true;
        }

      up_enable_irq(irq);
    }
  else if (priv->irq_active)
    {
      up_disable_irq(irq);
      irq_detach(irq);
      priv->irq_active = false;
    }

  nxmutex_unlock(&priv->ioctl_lock);
}

/****************************************************************************
 * Name: mcal_adc_ioctl
 *
 * Description:
 *   Handle IOCTL commands for ADC control.
 *
 ****************************************************************************/

static int mcal_adc_ioctl(FAR struct adc_dev_s *dev, int cmd,
                          unsigned long arg)
{
  FAR struct mcal_adc_dev_s *priv = (FAR struct mcal_adc_dev_s *)dev;
#if (ADC_ENABLE_START_STOP_GROUP_API == STD_ON) || \
    (ADC_GRP_NOTIF_CAPABILITY == STD_ON) || \
    (ADC_HW_TRIGGER_API == STD_ON)
  Adc_GroupType group = (Adc_GroupType)priv->config->group_id;
#endif
  int ret;

  UNUSED(arg);

  /* The MCAL APIs take their own critical sections, so they must not be
   * called with interrupts disabled.  They are however only conditionally
   * reentrant, so calls on this device are serialized with a sleeping
   * mutex (ioctl runs in task context).
   */

  ret = nxmutex_lock(&priv->ioctl_lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = OK;

  switch (cmd)
    {
    /* These commands map onto optional MCAL APIs.  Each case is guarded by
     * the EB switch that compiles the API: when the board's EB configuration
     * turns the API off, the command falls through to the default case and
     * reports -ENOTTY instead of breaking the link.
     */

#if ADC_ENABLE_START_STOP_GROUP_API == STD_ON
    case ANIOC_TRIGGER:
      Adc_StartGroupConversion(group);
      break;

    case ANIOC_STOP:
      Adc_StopGroupConversion(group);
      break;
#endif

#if ADC_GRP_NOTIF_CAPABILITY == STD_ON
    case ANIOC_ENABLE_NOTIFICATION:
      Adc_EnableGroupNotification(group);
      break;

    case ANIOC_DISABLE_NOTIFICATION:
      Adc_DisableGroupNotification(group);
      break;
#endif

#if ADC_HW_TRIGGER_API == STD_ON
    case ANIOC_ENABLE_HW_TRIGGER:
      Adc_EnableHardwareTrigger(group);
      break;

    case ANIOC_DISABLE_HW_TRIGGER:
      Adc_DisableHardwareTrigger(group);
      break;
#endif

    case ANIOC_GET_STARTUP_CALIB_STATUS:
      /* The status travels in the return value instead of a user pointer:
       * ARG cannot be dereferenced safely in protected builds.
       */

#ifdef CONFIG_MCAL_ADC_CALIBRATION
      if (priv->config->calib == NULL || priv->config->calib->status == NULL)
        {
          ret = 1;
        }
      else
        {
          ret = (priv->config->calib->status() == MCAL_ADC_CALIB_DONE);
        }
#else
      ret = 1;
#endif
      break;

    default:
      ret = -ENOTTY;
      break;
    }

  nxmutex_unlock(&priv->ioctl_lock);
  return ret;
}

/****************************************************************************
 * Name: mcal_adc_group_notify
 *
 * Description:
 *   Read the group results from MCAL and push them to the NuttX ADC FIFO.
 *   Runs in interrupt context; priv is the device owning the group and is
 *   never NULL here.  Nothing is logged here: the counters are reported by
 *   mcal_adc_shutdown() from task context.
 *
 ****************************************************************************/

static void mcal_adc_group_notify(FAR struct mcal_adc_dev_s *priv)
{
  Adc_GroupType group = (Adc_GroupType)priv->config->group_id;
  Std_ReturnType ret;
  irqstate_t flags;
  uint32_t ch;

  if (priv->callback == NULL || priv->result_buffer == NULL)
    {
      return;
    }

  ret = Adc_ReadGroup(group, priv->result_buffer);
  if (ret != E_OK)
    {
      flags = spin_lock_irqsave(&priv->lock);
      priv->read_errors++;
      spin_unlock_irqrestore(&priv->lock, flags);
      return;
    }

  for (ch = 0; ch < priv->config->num_channels; ch++)
    {
      if (priv->callback->au_receive(&priv->dev, ch,
                                     priv->result_buffer[ch]) < 0)
        {
          /* The upper half refuses the sample when its FIFO is full. */

          flags = spin_lock_irqsave(&priv->lock);
          priv->dropped++;
          spin_unlock_irqrestore(&priv->lock, flags);
        }
    }
}

/****************************************************************************
 * Name: mcal_adc_isr
 *
 * Description:
 *   Common ADC interrupt entry.  The board-supplied ISR, when present,
 *   performs the vendor-specific dispatch (for example
 *   Adc_ValidResultEventHandler()); this wrapper then bridges the results
 *   to the NuttX ADC FIFO.
 *
 ****************************************************************************/

static int mcal_adc_isr(int irq, FAR void *context, FAR void *arg)
{
  FAR struct mcal_adc_dev_s *priv = (FAR struct mcal_adc_dev_s *)arg;

  if (priv == NULL)
    {
      return OK;
    }

  if (priv->config->isr != NULL)
    {
      priv->config->isr(irq, context, priv);
    }

  mcal_adc_group_notify(priv);
  return OK;
}

/****************************************************************************
 * Name: mcal_adc_free_dev
 *
 * Description:
 *   Release a device built by mcal_adc_initialize() that has not been
 *   handed to a caller.  The result buffer may be NULL.
 *
 ****************************************************************************/

static void mcal_adc_free_dev(FAR struct mcal_adc_dev_s *priv)
{
  /* Only a device that failed before being handed to the ADC upper half is
   * released here.  When adc_register() fails it frees the receive FIFO it
   * allocated itself, so those buffers must not be freed a second time.
   */

  nxmutex_destroy(&priv->ioctl_lock);
  kmm_free(priv->result_buffer);
  kmm_free(priv);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mcal_adc_initialize
 *
 * Description:
 *   Initialize the AUTOSAR MCAL ADC module for the current core and
 *   register the NuttX ADC devices belonging to this core.
 *
 ****************************************************************************/

int mcal_adc_initialize(FAR const Adc_ConfigType *mcal_config,
                        FAR const struct mcal_adc_config_s *devinfos,
                        size_t ndevinfos)
{
#ifdef CONFIG_MCAL_ADC_CALIBRATION
  FAR const struct mcal_adc_calib_ops_s *calib;
#endif
  FAR struct mcal_adc_dev_s *priv;
  int first_err = OK;
  size_t i;
  size_t j;
  int ret;

  if (devinfos == NULL)
    {
#if ADC_DEV_ERR_REPORTING == STD_ON
      Det_ReportError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                      ADC_INIT_SID, ADC_E_PARAM_POINTER);
#endif
      return -EINVAL;
    }

  if (ndevinfos == 0 || ndevinfos > CONFIG_MCAL_ADC_MAX_DEVICES)
    {
#if ADC_DEV_ERR_REPORTING == STD_ON
      Det_ReportError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                      ADC_INIT_SID, ADC_E_INVALID_PARAM);
#endif
      return -EINVAL;
    }

  /* Validate the board descriptors before touching any resource */

  for (i = 0; i < ndevinfos; i++)
    {
      if (devinfos[i].devpath == NULL || devinfos[i].num_channels == 0)
        {
#if ADC_DEV_ERR_REPORTING == STD_ON
          Det_ReportError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                          ADC_INIT_SID,
                          devinfos[i].devpath == NULL ?
                          ADC_E_PARAM_POINTER : ADC_E_PARAM_GROUP);
#endif
          return -EINVAL;
        }

      /* Reject a channel count whose result buffer size would overflow */

      if ((size_t)devinfos[i].num_channels >
          SIZE_MAX / sizeof(Adc_ValueGroupType))
        {
#if ADC_DEV_ERR_REPORTING == STD_ON
          Det_ReportError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                          ADC_INIT_SID, ADC_E_INVALID_PARAM);
#endif
          return -EINVAL;
        }

      /* Result delivery is interrupt driven; externally routed results
       * (DMA) are not supported, so a negative IRQ would silently create a
       * device that never produces a sample.
       */

      if (devinfos[i].irq < 0)
        {
#if ADC_DEV_ERR_REPORTING == STD_ON
          Det_ReportError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                          ADC_INIT_SID, ADC_E_INVALID_ISR);
#endif
          return -EINVAL;
        }

      for (j = 0; j < i; j++)
        {
          if (devinfos[j].group_id == devinfos[i].group_id ||
              devinfos[j].irq == devinfos[i].irq)
            {
#if ADC_DEV_ERR_REPORTING == STD_ON
              Det_ReportError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                              ADC_INIT_SID, ADC_E_PARAM_GROUP);
#endif
              return -EINVAL;
            }
        }
    }

  /* mcal_config is this core's configuration.  Adc_Init() only starts the
   * startup calibration; the bounded wait happens on the first open().
   *
   * Like mcal_pwm_initialize(), this runs unconditionally: the board calls
   * the initializer exactly once per core during bring-up.  Adc_Init() is
   * module wide, so a repeated call would reset running groups - that is a
   * board contract, not something the driver guards against.
   *
   * Calibration is module wide too, so the start hook is taken from the
   * first device entry; every entry of one core's array is expected to
   * reference the same hooks.
   */

#ifdef CONFIG_MCAL_ADC_CALIBRATION
  calib = devinfos[0].calib;
#endif

  if (mcal_config != NULL)
    {
      Adc_Init(mcal_config);

#ifdef CONFIG_MCAL_ADC_CALIBRATION
      /* Boards whose vendor init already starts the calibration leave
       * calib->start NULL.
       */

      if (calib != NULL && calib->start != NULL)
        {
          ret = calib->start();
          if (ret < 0)
            {
              aerr("ADC: calibration start failed: %d\n", ret);
              return ret;
            }
        }
#endif
    }

  /* A failure on one device only removes that device: the groups are
   * independent, so the remaining ones are still registered.  The first
   * error is returned to the board, like mcal_pwm_initialize().
   */

  for (i = 0; i < ndevinfos; i++)
    {
      priv = kmm_zalloc(sizeof(*priv));
      if (priv == NULL)
        {
#if ADC_RUNTIME_ERR_REPORTING == STD_ON
          Det_ReportRuntimeError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                                 ADC_INIT_SID, ADC_E_INVALID_PARAM);
#endif
          aerr("ADC: no memory for device %lu (%s)\n",
               (unsigned long)i, devinfos[i].devpath);
          if (first_err == OK)
            {
              first_err = -ENOMEM;
            }

          continue;
        }

      /* Serialize the control path.  The MCAL APIs are only conditionally
       * reentrant (different groups) and their SchM critical sections do not
       * cover whole API calls, so concurrent ioctls on this device must be
       * prevented by the driver.
       *
       * The mutex is initialized first so that every later failure can use
       * mcal_adc_free_dev() unconditionally.
       */

      ret = nxmutex_init(&priv->ioctl_lock);
      if (ret < 0)
        {
          aerr("ADC: mutex init for %s failed: %d\n",
               devinfos[i].devpath, ret);
          kmm_free(priv);
          if (first_err == OK)
            {
              first_err = ret;
            }

          continue;
        }

      priv->result_buffer =
          kmm_zalloc(devinfos[i].num_channels * sizeof(Adc_ValueGroupType));
      if (priv->result_buffer == NULL)
        {
#if ADC_RUNTIME_ERR_REPORTING == STD_ON
          Det_ReportRuntimeError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                                 ADC_INIT_SID, ADC_E_INVALID_PARAM);
#endif
          aerr("ADC: no memory for %s result buffer\n", devinfos[i].devpath);
          mcal_adc_free_dev(priv);
          if (first_err == OK)
            {
              first_err = -ENOMEM;
            }

          continue;
        }

      priv->dev.ad_ops     = &g_adc_ops;
      priv->config         = &devinfos[i];
      spin_lock_init(&priv->lock);

      ret = adc_register(devinfos[i].devpath, &priv->dev);
      if (ret < 0)
        {
#if ADC_RUNTIME_ERR_REPORTING == STD_ON
          Det_ReportRuntimeError(ADC_MODULE_ID, ADC_MODULE_INSTANCE,
                                 ADC_INIT_SID, ADC_E_INCORRECT_CFG_POINTER);
#endif
          aerr("ADC: register %s failed: %d\n", devinfos[i].devpath, ret);
          mcal_adc_free_dev(priv);
          if (first_err == OK)
            {
              first_err = ret;
            }

          continue;
        }

      ainfo("ADC: registered %s (group=%lu channels=%lu irq=%d)\n",
            devinfos[i].devpath, (unsigned long)devinfos[i].group_id,
            (unsigned long)devinfos[i].num_channels, devinfos[i].irq);
    }

  return first_err;
}
