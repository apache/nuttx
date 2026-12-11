/****************************************************************************
 * drivers/input/ipod_clickwheel.c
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

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/wqueue.h>
#include <nuttx/input/ipod_clickwheel.h>
#include <nuttx/input/keyboard.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Frame of the module: bit 31 and the type in bits 7:0, the finger on the
 * wheel in bit 30, its position in bits 22:16, the buttons in bits 12:8.
 */

#define WHEEL_FRAME_MASK        0x800000ff
#define WHEEL_FRAME_STREAM      0x8000001a
#define WHEEL_FRAME_IDLE        0xffffffff
#define WHEEL_FRAME_TYPE_MASK   0x000000ff
#define WHEEL_FRAME_TYPE_QUERY  0x0000003a
#define WHEEL_FRAME_TOUCH       (1 << 30)
#define WHEEL_FRAME_POS_SHIFT   16
#define WHEEL_FRAME_POS_MASK    0x7f
#define WHEEL_FRAME_BTN_SHIFT   8
#define WHEEL_FRAME_BTN_MASK    0x1f

#define WHEEL_NBUTTONS          5
#define WHEEL_NPOSITIONS        96

/* Command that makes the module send frames */

#define WHEEL_CMD_REPORT        0x8001052a

#define WHEEL_TOUCH_GAP_MSEC    150   /* Finger off for less keeps position */
#define WHEEL_IDLE_MSEC         250   /* No motion drops a partial step */

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct ipod_clickwheel_s
{
  struct keyboard_lowerhalf_s kbd;      /* Must be first */
  FAR struct ipod_clickwheel_lowerhalf_s *lower;
  FAR const struct ipod_clickwheel_hold_s *hold;
  struct work_s holdwork;

  uint8_t crefs;                /* Open count, under the upper half lock */
  volatile bool active;
  volatile bool reset;          /* Opened since the last frame */

  /* State of the decoder and of the hold switch, under lock */

  mutex_t lock;
  bool held;                    /* Hold reported as on */
  uint8_t buttons;              /* Buttons reported as pressed */
  bool touch;
  bool tracking;                /* lastpos is valid */
  uint8_t lastpos;
  int accum;                    /* Positions not yet reported */
  clock_t lastrelease;
  clock_t lastmove;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int ipod_clickwheel_open(FAR struct keyboard_lowerhalf_s *kbd);
static int ipod_clickwheel_close(FAR struct keyboard_lowerhalf_s *kbd);
static void ipod_clickwheel_hold_worker(FAR void *arg);
static int ipod_clickwheel_hold_interrupt(int irq, FAR void *context,
                                          FAR void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

/* Keycode of each button bit of a frame, bit 0 first */

static const uint8_t g_buttonkeys[WHEEL_NBUTTONS] =
{
  KEYCODE_ENTER,
  KEYCODE_RIGHT,
  KEYCODE_LEFT,
  KEYCODE_PAUSE,
  KEYCODE_MENU,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipod_clickwheel_open
 ****************************************************************************/

static int ipod_clickwheel_open(FAR struct keyboard_lowerhalf_s *kbd)
{
  FAR struct ipod_clickwheel_s *priv =
    (FAR struct ipod_clickwheel_s *)kbd;
  FAR struct ipod_clickwheel_lowerhalf_s *lower = priv->lower;
  int ret;

  if (priv->crefs == 0)
    {
      ret = lower->ops->start(lower);
      if (ret < 0)
        {
          return ret;
        }

      priv->reset  = true;
      priv->active = true;

      ret = OK;
      if (lower->ops->send != NULL)
        {
          ret = lower->ops->send(lower, WHEEL_CMD_REPORT);
        }

      if (ret < 0)
        {
          ierr("ERROR: The report command failed: %d\n", ret);
          priv->active = false;
          lower->ops->stop(lower);
          return ret;
        }

      if (priv->hold != NULL)
        {
          ret = priv->hold->attach(priv->hold,
                                   ipod_clickwheel_hold_interrupt, priv);
          if (ret < 0)
            {
              ierr("ERROR: Failed to attach the hold switch: %d\n", ret);
              priv->active = false;
              lower->ops->stop(lower);
              return ret;
            }

          /* The worker reports hold if it is already on */

          priv->held = false;
          work_queue(HPWORK, &priv->holdwork, ipod_clickwheel_hold_worker,
                     priv, 0);
        }
    }

  priv->crefs++;
  return OK;
}

/****************************************************************************
 * Name: ipod_clickwheel_close
 ****************************************************************************/

static int ipod_clickwheel_close(FAR struct keyboard_lowerhalf_s *kbd)
{
  FAR struct ipod_clickwheel_s *priv =
    (FAR struct ipod_clickwheel_s *)kbd;
  FAR struct ipod_clickwheel_lowerhalf_s *lower = priv->lower;

  DEBUGASSERT(priv->crefs > 0);

  if (--priv->crefs == 0)
    {
      priv->active = false;

      if (priv->hold != NULL)
        {
          priv->hold->attach(priv->hold, NULL, NULL);
          work_cancel(HPWORK, &priv->holdwork);
        }

      lower->ops->stop(lower);
    }

  return OK;
}

/****************************************************************************
 * Name: ipod_clickwheel_key
 ****************************************************************************/

static void ipod_clickwheel_key(FAR struct ipod_clickwheel_s *priv,
                                uint32_t keycode, bool press)
{
  keyboard_event(&priv->kbd, keycode,
                 press ? KEYBOARD_SPECPRESS : KEYBOARD_SPECREL);
}

/****************************************************************************
 * Name: ipod_clickwheel_clear
 ****************************************************************************/

static void ipod_clickwheel_clear(FAR struct ipod_clickwheel_s *priv)
{
  priv->buttons  = 0;
  priv->touch    = false;
  priv->tracking = false;
  priv->accum    = 0;
}

/****************************************************************************
 * Name: ipod_clickwheel_hold_worker
 *
 * Description:
 *   Report a change of the hold switch.  At hold on, release the buttons
 *   that are down, because the module sends no frame while hold is on.
 *
 ****************************************************************************/

static void ipod_clickwheel_hold_worker(FAR void *arg)
{
  FAR struct ipod_clickwheel_s *priv = arg;
  bool held;
  int i;

  if (nxmutex_lock(&priv->lock) < 0)
    {
      return;
    }

  held = priv->hold->state(priv->hold);
  if (priv->active && held != priv->held)
    {
      priv->held = held;

      if (held)
        {
          for (i = 0; i < WHEEL_NBUTTONS && !priv->reset; i++)
            {
              if ((priv->buttons & (1 << i)) != 0)
                {
                  ipod_clickwheel_key(priv, g_buttonkeys[i], false);
                }
            }

          ipod_clickwheel_clear(priv);
        }

      ipod_clickwheel_key(priv, KEYCODE_LSCROLLLOCK, held);
    }

  nxmutex_unlock(&priv->lock);
}

/****************************************************************************
 * Name: ipod_clickwheel_hold_interrupt
 ****************************************************************************/

static int ipod_clickwheel_hold_interrupt(int irq, FAR void *context,
                                          FAR void *arg)
{
  FAR struct ipod_clickwheel_s *priv = arg;

  work_queue(HPWORK, &priv->holdwork, ipod_clickwheel_hold_worker,
             priv, 0);
  return OK;
}

/****************************************************************************
 * Name: ipod_clickwheel_rotate
 *
 * Description:
 *   Add a change of position and report the whole steps.  A change of
 *   direction or a pause drops the part of a step that was kept.
 *
 ****************************************************************************/

static void ipod_clickwheel_rotate(FAR struct ipod_clickwheel_s *priv,
                                   int delta, clock_t now)
{
  const int steps = CONFIG_INPUT_IPOD_CLICKWHEEL_STEPS;

  if (delta < -(WHEEL_NPOSITIONS / 2))
    {
      delta += WHEEL_NPOSITIONS;
    }
  else if (delta > WHEEL_NPOSITIONS / 2)
    {
      delta -= WHEEL_NPOSITIONS;
    }

  if (delta == 0)
    {
      return;
    }

  if (priv->accum != 0 &&
      (now - priv->lastmove >= MSEC2TICK(WHEEL_IDLE_MSEC) ||
       (delta > 0) != (priv->accum > 0)))
    {
      priv->accum = 0;
    }

  priv->accum    += delta;
  priv->lastmove  = now;

  while (priv->accum >= steps)
    {
      ipod_clickwheel_key(priv, KEYCODE_DOWN, true);
      ipod_clickwheel_key(priv, KEYCODE_DOWN, false);
      priv->accum -= steps;
    }

  while (priv->accum <= -steps)
    {
      ipod_clickwheel_key(priv, KEYCODE_UP, true);
      ipod_clickwheel_key(priv, KEYCODE_UP, false);
      priv->accum += steps;
    }
}

/****************************************************************************
 * Name: ipod_clickwheel_decode
 ****************************************************************************/

static int ipod_clickwheel_decode(FAR struct ipod_clickwheel_s *priv,
                                  uint32_t frame)
{
  uint8_t buttons;
  uint8_t changed;
  uint8_t pos;
  bool touch;
  clock_t now;
  int i;

  if (!priv->active)
    {
      return OK;
    }

  if (priv->reset)
    {
      priv->reset = false;
      ipod_clickwheel_clear(priv);
    }

  if (frame == WHEEL_FRAME_IDLE ||
      (frame & WHEEL_FRAME_TYPE_MASK) == WHEEL_FRAME_TYPE_QUERY)
    {
      return OK;
    }

  if ((frame & WHEEL_FRAME_MASK) != WHEEL_FRAME_STREAM)
    {
      return -EPROTO;
    }

  now     = clock_systime_ticks();
  buttons = (frame >> WHEEL_FRAME_BTN_SHIFT) & WHEEL_FRAME_BTN_MASK;
  touch   = (frame & WHEEL_FRAME_TOUCH) != 0;
  pos     = (frame >> WHEEL_FRAME_POS_SHIFT) & WHEEL_FRAME_POS_MASK;

  changed = buttons ^ priv->buttons;
  for (i = 0; i < WHEEL_NBUTTONS; i++)
    {
      if ((changed & (1 << i)) != 0)
        {
          ipod_clickwheel_key(priv, g_buttonkeys[i],
                              (buttons & (1 << i)) != 0);
        }
    }

  priv->buttons = buttons;

  if (touch != priv->touch)
    {
      priv->touch = touch;

      if (!touch)
        {
          priv->lastrelease = now;
        }
      else if (now - priv->lastrelease >= MSEC2TICK(WHEEL_TOUCH_GAP_MSEC))
        {
          priv->tracking = false;
          priv->accum    = 0;
        }
    }

  if (touch && pos < WHEEL_NPOSITIONS)
    {
      /* The first frame of a touch only gives the starting position */

      if (priv->tracking)
        {
          ipod_clickwheel_rotate(priv, (int)pos - (int)priv->lastpos, now);
        }

      priv->tracking = true;
      priv->lastpos  = pos;
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: ipod_clickwheel_frame
 ****************************************************************************/

int ipod_clickwheel_frame(FAR struct ipod_clickwheel_lowerhalf_s *lower,
                          uint32_t frame)
{
  FAR struct ipod_clickwheel_s *priv = lower->priv;
  int ret;

  DEBUGASSERT(priv != NULL);

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = ipod_clickwheel_decode(priv, frame);
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: ipod_clickwheel_register
 ****************************************************************************/

int ipod_clickwheel_register(FAR struct ipod_clickwheel_lowerhalf_s *lower,
                             FAR const struct ipod_clickwheel_hold_s *hold,
                             FAR const char *devpath)
{
  FAR struct ipod_clickwheel_s *priv;
  int ret;

  DEBUGASSERT(lower != NULL && lower->ops != NULL && devpath != NULL);
  DEBUGASSERT(hold == NULL || (hold->state != NULL && hold->attach != NULL));

  priv = kmm_zalloc(sizeof(struct ipod_clickwheel_s));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  nxmutex_init(&priv->lock);
  priv->lower     = lower;
  priv->hold      = hold;
  priv->kbd.open  = ipod_clickwheel_open;
  priv->kbd.close = ipod_clickwheel_close;
  lower->priv     = priv;

  ret = keyboard_register(&priv->kbd, devpath,
                          CONFIG_INPUT_IPOD_CLICKWHEEL_BUFSIZE);
  if (ret < 0)
    {
      ierr("ERROR: keyboard_register() failed: %d\n", ret);
      lower->priv = NULL;
      nxmutex_destroy(&priv->lock);
      kmm_free(priv);
    }

  return ret;
}
