/****************************************************************************
 * graphics/nxterm/nxterm_vt100.c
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

#include <stdint.h>
#include <assert.h>

#include <nuttx/ascii.h>

#include "nxterm.h"

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxterm_eraseline
 ****************************************************************************/

static void nxterm_eraseline(FAR struct nxterm_state_s *priv, bool whole)
{
  struct nxgl_rect_s bounds;
  uint16_t dst;
  uint16_t src;

  bounds.pt1.x = whole ? 0 : priv->fpos.x;
  bounds.pt1.y = priv->fpos.y;
  bounds.pt2.x = priv->wndo.wsize.w - 1;
  bounds.pt2.y = priv->fpos.y + priv->fheight - 1;

  priv->ops->fill(priv, &bounds, priv->wndo.wcolor);

  /* Discard every saved glyph covered by the erased portion of this line.
   * Keeping the bitmap list in sync is necessary for later redraw events.
   */

  for (src = 0, dst = 0; src < priv->nchars; src++)
    {
      if (priv->bm[src].pos.y == priv->fpos.y &&
          priv->bm[src].pos.x >= bounds.pt1.x)
        {
          continue;
        }

      if (dst != src)
        {
          priv->bm[dst] = priv->bm[src];
        }

      dst++;
    }

  priv->nchars = dst;
}

/****************************************************************************
 * Name: nxterm_cursorright
 ****************************************************************************/

static void nxterm_cursorright(FAR struct nxterm_state_s *priv)
{
  FAR const struct nxfonts_glyph_s *glyph;
  int width = priv->spwidth;
  int next = priv->fwidth;
  int i;

  /* Use the most recent glyph at this position, or a blank cell. */

  for (i = priv->nchars - 1; i >= 0; i--)
    {
      if (priv->bm[i].pos.y == priv->fpos.y &&
          priv->bm[i].pos.x == priv->fpos.x)
        {
          glyph = nxf_cache_getglyph(priv->fcache, priv->bm[i].code);
          width = glyph == NULL ? priv->spwidth : glyph->width;
          break;
        }

      if (priv->bm[i].pos.y == priv->fpos.y &&
          priv->bm[i].pos.x > priv->fpos.x &&
          priv->bm[i].pos.x <= priv->fpos.x + next)
        {
          width = priv->bm[i].pos.x - priv->fpos.x;
          next = width;
        }
    }

  if (priv->fpos.x + width + priv->fwidth <= priv->wndo.wsize.w)
    {
      priv->fpos.x += width;
    }
}

/****************************************************************************
 * Name: nxterm_movecursor
 ****************************************************************************/

static void nxterm_movecursor(FAR struct nxterm_state_s *priv, char cmd,
                              uint32_t count)
{
  int height = priv->fheight + CONFIG_NXTERM_LINESEPARATION;
  nxgl_coord_t x;

  if (count == 0)
    {
      count = 1;
    }

  while (count-- > 0)
    {
      if (cmd == 'A')
        {
          if (priv->fpos.y < CONFIG_NXTERM_LINESEPARATION + height)
            {
              break;
            }

          priv->fpos.y -= height;
        }
      else if (cmd == 'B')
        {
          /* Leave enough room for nxterm_showcursor() without scrolling. */

          if (priv->fpos.y + 2 * height >= priv->wndo.wsize.h)
            {
              break;
            }

          priv->fpos.y += height;
        }
      else
        {
          x = priv->fpos.x;
          if (cmd == 'C')
            {
              nxterm_cursorright(priv);
            }
          else
            {
              nxterm_cursorleft(priv);
            }

          if (x == priv->fpos.x)
            {
              break;
            }
        }
    }
}

/****************************************************************************
 * Name: nxterm_vt100seq
 *
 * Description:
 *   Parse a possibly incomplete CSI sequence from the line editor.
 *
 ****************************************************************************/

static enum nxterm_vt100state_e
nxterm_vt100seq(FAR struct nxterm_state_s *priv, int seqsize)
{
  uint32_t count = 0;
  bool multiple = false;
  char ch = priv->seq[seqsize - 1];
  int i;

  if (priv->seq[0] != ASCII_ESC || priv->seq[1] != '[')
    {
      return VT100_ABORT;
    }

  if (seqsize == 2 || (seqsize == 3 && ch == '?') ||
      (ch >= '0' && ch <= '9') || ch == ';' || ch == ':')
    {
      return seqsize < VT100_MAX_SEQUENCE ? VT100_CONSUMED : VT100_ABORT;
    }

  for (i = priv->seq[2] == '?' ? 3 : 2; i < seqsize - 1; i++)
    {
      if (priv->seq[i] == ';' || priv->seq[i] == ':')
        {
          multiple = true;
        }
      else if (count < INT16_MAX)
        {
          /* No cursor movement needs more than the window dimensions. */

          count = count * 10 + priv->seq[i] - '0';
        }
    }

  if (priv->seq[2] == '?')
    {
      if (multiple || count != 25 || (ch != 'h' && ch != 'l'))
        {
          return VT100_ABORT;
        }

      priv->cursorhidden = ch == 'l';
    }
  else if (ch == 'm')
    {
      /* Accept SGR without changing the font attributes. */
    }
  else if (multiple)
    {
      return VT100_ABORT;
    }
  else if (ch >= 'A' && ch <= 'D')
    {
      nxterm_movecursor(priv, ch, count);
    }
  else if (ch == 'H' && count == 0)
    {
      nxterm_home(priv);
    }
  else if (ch == 'K' && (count == 0 || count == 2))
    {
      nxterm_eraseline(priv, count == 2);
    }
  else if (ch == 'J' && count == 2)
    {
      nxterm_clear(priv);
      priv->nchars = 0;
    }
  else
    {
      return VT100_ABORT;
    }

  priv->nseq = 0;
  return VT100_PROCESSED;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nxterm_vt100
 *
 * Description:
 *   Test if the newly received byte is part of a VT100 escape sequence
 *
 * Input Parameters:
 *   priv - Driver data structure
 *   ch - The newly received character
 *
 * Returned Value:
 *   state - See enum nxterm_vt100state_e;
 *
 ****************************************************************************/

enum nxterm_vt100state_e nxterm_vt100(FAR struct nxterm_state_s *priv,
                                      char ch)
{
  enum nxterm_vt100state_e ret;
  int seqsize;

  DEBUGASSERT(priv && priv->nseq < VT100_MAX_SEQUENCE);

  /* If we have no buffered characters, then 'ch' must be the first character
   * of an escape sequence.
   */

  if (priv->nseq < 1)
    {
      /* The first character of an escape sequence must be an an escape
       * character (duh).
       */

      if (ch != ASCII_ESC)
        {
          return VT100_NOT_CONSUMED;
        }

      /* Add the escape character to the buffer but don't bother with any
       * further checking.
       */

      priv->seq[0] = ASCII_ESC;
      priv->nseq   = 1;
      return VT100_CONSUMED;
    }

  /* Temporarily add the next character to the buffer */

  seqsize = priv->nseq;
  priv->seq[seqsize] = ch;

  /* Then check if this sequence is part of an a valid escape sequence */

  seqsize++;
  ret = nxterm_vt100seq(priv, seqsize);
  if (ret == VT100_CONSUMED)
    {
      /* The newly added character is indeed part of a VT100 escape sequence
       * (which is still incomplete).  Keep it in the buffer.
       */

      priv->nseq = seqsize;
    }

  return ret;
}
