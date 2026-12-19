/****************************************************************************
 * libs/libc/net/lib_inetpton.c
 *
 * SPDX-License-Identifier: BSD-3-Clause
 * SPDX-FileCopyrightText: 2012 Gregory Nutt.
 * SPDX-FileCopyrightText: HWPORT.COM.
 * SPDX-FileContributor: Gregory Nutt <gnutt@nuttx.org>
 * SPDX-FileContributor: JAEHYUK CHO <mailto:minzkn@minzkn.com>
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name NuttX nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/socket.h>

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <ctype.h>
#include <errno.h>

#include <arpa/inet.h>
#include <netinet/in.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* If netdb support is enabled, then we need to be able to manage IPv4 and
 * IPv6 addresses, regardless of networking support.
 */

#ifdef CONFIG_NETDB_HOSTFILE
#  undef  CONFIG_LIBC_IPv4_ADDRCONV
#  undef  CONFIG_LIBC_IPv6_ADDRCONV
#  define CONFIG_LIBC_IPv4_ADDRCONV 1
#  define CONFIG_LIBC_IPv6_ADDRCONV 1
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: inet_ipv4_pton
 *
 * Description:
 *  The inet_ipv4_pton() function converts an IPv4 address in its standard
 *  text presentation form into its numeric binary form.
 *
 * Input Parameters:
 *   src  - The src argument points to the string being passed in.
 *   dest - The dest argument points to a numstr into which the function
 *          stores the numeric address; this must be large enough to hold the
 *          numeric address (32 bits for AF_INET, 128 bits for AF_INET6).
 *
 * Returned Value:
 *   inet_ipv4_pton() will returns 1 if the conversion succeeds. It will
 *   return 0 if the input is not a valid IPv4 dotted-decimal string string.
 *
 ****************************************************************************/

#if defined(CONFIG_NET_IPv4) || defined(CONFIG_LIBC_IPv4_ADDRCONV) || \
    defined(CONFIG_NET_IPv6) || defined(CONFIG_LIBC_IPv6_ADDRCONV)
static int inet_ipv4_pton(FAR const char *src, FAR void *dest)
{
  size_t srcoffset;
  size_t numoffset;
  int value;
  int ndots;
  uint8_t ch;
  uint8_t ip[4];

  srcoffset = 0;
  numoffset = 0;
  value     = 0;
  ndots     = 0;

  for (; ; )
    {
      ch = (uint8_t)src[srcoffset++];

      if (ch == '.' || ch == '\0')
        {
          if (numoffset < 1)
            {
              /* Empty numeric string */

              return 0;
            }

          if (ch == '.' && ndots >= 3)
            {
              /* Too many dots */

              return 0;
            }

          ip[ndots] = (uint8_t)value;

          if (ch == '\0')
            {
              if (ndots != 3)
                {
                  /* Not enough dots */

                  return 0;
                }

              /* Return 1 if the conversion succeeds */

              memcpy(dest, ip, sizeof(ip));
              return 1;
            }

          ndots++;
          numoffset = 0;
          value = 0;
        }
      else if (ch >= '0' && ch <= '9')
        {
          if (numoffset == 1 && value == 0)
            {
              /* Leading zeros are not permitted in dotted-decimal octets */

              return 0;
            }

          value = value * 10 + (ch - '0');
          if (value > 255)
            {
              /* Out of range value */

              return 0;
            }

          numoffset++;
        }
      else
        {
          /* Illegal character */

          return 0;
        }
    }
}
#endif

/****************************************************************************
 * Name: inet_ipv6_pton
 *
 * Description:
 *  The inet_ipv6_pton() function converts an IPv6 address in its standard
 *  text presentation form into its numeric binary form.
 *
 * Input Parameters:
 *   src  - The src argument points to the string being passed in.
 *   dest - The dest argument points to a numstr into which the function
 *          stores the numeric address; this must be large enough to hold the
 *          numeric address (32 bits for AF_INET, 128 bits for AF_INET6).
 *
 * Returned Value:
 *   inet_ipv6_pton() will returns 1 if the conversion succeeds. It will
 *   return 0 if the input is not a valid IPv6 address string.
 *
 ****************************************************************************/

#if defined(CONFIG_NET_IPv6) || defined(CONFIG_LIBC_IPv6_ADDRCONV)
static int inet_ipv6_pton(FAR const char *src, FAR void *dest)
{
  FAR const char *field;
  uint8_t out[sizeof(struct in6_addr)];
  uint8_t ip[sizeof(struct in6_addr)];
  unsigned int value;
  size_t nbytes;
  int ndigits;
  int gap;
  uint8_t ch;

  /* The address can start with "::", but not with one ':' */

  if (src[0] == ':')
    {
      if (src[1] != ':')
        {
          return 0;
        }

      src++;
    }

  field   = src;
  value   = 0;
  nbytes  = 0;
  ndigits = 0;
  gap     = -1;

  for (; ; )
    {
      ch = *src++;

      if (isxdigit(ch))
        {
          if (++ndigits > 4)
            {
              /* More than four digits in a field */

              return 0;
            }

          value <<= 4;
          value |= isdigit(ch) ? ch - '0' : tolower(ch) - 'a' + 10;
        }
      else if (ch == ':' || ch == '\0')
        {
          if (ndigits > 0)
            {
              if (nbytes + 2 > sizeof(ip) || (ch == ':' && *src == '\0'))
                {
                  /* Too many fields, or a ':' at the end */

                  return 0;
                }

              ip[nbytes++] = value >> 8;
              ip[nbytes++] = value & 0xff;
              value        = 0;
              ndigits      = 0;
            }
          else if (ch == ':')
            {
              if (gap >= 0)
                {
                  /* More than one "::" */

                  return 0;
                }

              gap = nbytes;
            }

          if (ch == '\0')
            {
              break;
            }

          field = src;
        }
      else if (ch == '.')
        {
          /* The last 32 bits in the IPv4 dotted-decimal form: the field is
           * the start of it, and it must end the string.
           */

          if (nbytes + 4 > sizeof(ip) ||
              inet_ipv4_pton(field, &ip[nbytes]) != 1)
            {
              return 0;
            }

          nbytes += 4;
          break;
        }
      else
        {
          /* Illegal character */

          return 0;
        }
    }

  /* Without "::" the address must have eight fields.  The "::" must stand
   * for one zero field at least.
   */

  if (gap < 0)
    {
      if (nbytes != sizeof(ip))
        {
          return 0;
        }

      gap = nbytes;
    }
  else if (nbytes == sizeof(ip))
    {
      return 0;
    }

  /* The fields after "::" go to the end of the address */

  memset(out, 0, sizeof(out));
  memcpy(out, ip, gap);
  memcpy(&out[sizeof(out) - (nbytes - gap)], &ip[gap], nbytes - gap);
  memcpy(dest, out, sizeof(out));
  return 1;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: inet_pton
 *
 * Description:
 *  The inet_pton() function converts an address in its standard text
 *  presentation form into its numeric binary form.
 *
 *  If the af argument of inet_pton() is AF_INET, the src string will be
 *  in the standard IPv4 dotted-decimal form:
 *
 *    ddd.ddd.ddd.ddd
 *
 *  where "ddd" is a one to three digit decimal number between 0 and 255.
 *
 *  If the af argument of inet_pton() is AF_INET6, the src string will be in
 *  one of the following standard IPv6 text forms:
 *
 *  1. The preferred form is "x:x:x:x:x:x:x:x", where the 'x' s are the
 *     hexadecimal values of the eight 16-bit pieces of the address. Leading
 *     zeros in individual fields can be omitted, but there must be at least
 *     one numeral in every field.
 *
 *  2. A string of contiguous zero fields in the preferred form can be shown
 *     as "::". The "::" can only appear once in an address. Unspecified
 *     addresses ( "0:0:0:0:0:0:0:0" ) may be represented simply as "::".
 *
 *  3. A third form that is sometimes more convenient when dealing with a
 *     mixed environment of IPv4 and IPv6 nodes is "x:x:x:x:x:x:d.d.d.d",
 *     where the 'x' s are the hexadecimal values of the six high-order
 *     16-bit pieces of the address, and the 'd' s are the decimal values
 *     of the four low-order 8-bit pieces of the address (standard IPv4
 *     representation).
 *
 * Input Parameters:
 *   af   - The af argument specifies the family of the address. This can be
 *          AF_INET or AF_INET6.
 *   src  - The src argument points to the string being passed in.
 *   dest - The dest argument points to memory into which the function stores
 *          the numeric address; this must be large enough to hold the
 *          numeric address (32 bits for AF_INET, 128 bits for AF_INET6).
 *
 * Returned Value:
 *   The inet_pton() function returns 1 if the conversion succeeds, with the
 *   address pointed to by dest in network byte order. It will return 0 if
 *   the input is not a valid IPv4 dotted-decimal string or a valid IPv6
 *   address string, or -1 with errno set to EAFNOSUPPORT if the af argument
 *   is unknown.
 *
 ****************************************************************************/

int inet_pton(int af, FAR const char *src, FAR void *dest)
{
  /* Do the conversion according to the IP version.  An unknown af fails
   * with EAFNOSUPPORT whatever src and dest are.
   */

  switch (af)
    {
#if defined(CONFIG_NET_IPv4) || defined(CONFIG_LIBC_IPv4_ADDRCONV)
      case AF_INET:
        DEBUGASSERT(src != NULL && dest != NULL);
        if (src == NULL || dest == NULL)
          {
            return 0;
          }

        return inet_ipv4_pton(src, dest);
#endif

#if defined(CONFIG_NET_IPv6) || defined(CONFIG_LIBC_IPv6_ADDRCONV)
      case AF_INET6:
        DEBUGASSERT(src != NULL && dest != NULL);
        if (src == NULL || dest == NULL)
          {
            return 0;
          }

        return inet_ipv6_pton(src, dest);
#endif

      default:
        set_errno(EAFNOSUPPORT);
        return ERROR;
    }
}
