/****************************************************************************
 * include/termios.h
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

#ifndef __INCLUDE_TERMIOS_H
#define __INCLUDE_TERMIOS_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <sys/types.h>
#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Terminal input modes (c_iflag in the termios structure) */

#define IGNBRK    (1U << 0)  /* Bit 0:  Ignore break condition */
#define BRKINT    (1U << 1)  /* Bit 1:  Signal interrupt on break */
#define IGNPAR    (1U << 2)  /* Bit 2:  Ignore characters with parity errors */
#define PARMRK    (1U << 3)  /* Bit 3:  Mark parity errors */
#define INPCK     (1U << 4)  /* Bit 4:  Enable input parity check */
#define ISTRIP    (1U << 5)  /* Bit 5:  Strip character */
#define INLCR     (1U << 6)  /* Bit 6:  Map NL to CR on input */
#define IGNCR     (1U << 7)  /* Bit 7:  Ignore CR */
#define ICRNL     (1U << 8)  /* Bit 8:  Map CR to NL on input */
#define IUCLC     (1U << 9)  /* Bit 9:  Map upper-case to lower-case on input (LEGACY) */
#define IXON      (1U << 10) /* Bit 10: Enable start/stop output control */
#define IXANY     (1U << 11) /* Bit 11: Enable any character to restart output */
#define IXOFF     (1U << 12) /* Bit 12: Enable start/stop input control */
#define IMAXBEL   (1U << 13) /* Bit 13: Ring bell when input queue is full */
#define IUTF8     (1U << 14) /* Bit 14: Input is UTF8 (for canonical erase) */

/* Terminal output modes (c_oflag in the termios structure) */

#define OPOST     (1U << 0)  /* Bit 0:  Post-process output */
#define OLCUC     (1U << 1)  /* Bit 1:  Map lower-case to upper-case on output (LEGACY) */
#define ONLCR     (1U << 2)  /* Bit 2:  Map NL to CR-NL on output */
#define OCRNL     (1U << 3)  /* Bit 3:  Map CR to NL on output */
#define ONOCR     (1U << 4)  /* Bit 4:  No CR output at column 0 */
#define ONLRET    (1U << 5)  /* Bit 5:  NL performs CR function */
#define OFILL     (1U << 6)  /* Bit 6:  Use fill characters for delay */
#define OFDEL     (1U << 7)  /* Bit 7:  Fill is DEL, else NUL */
#define NLDLY     (1U << 8)  /* Bit 8:  Select newline delays: */
#  define NL0     (0U << 8)  /*   Newline character type 0 */
#  define NL1     (1U << 8)  /*   Newline character type 1 */
#define CRDLY     (3U << 9)  /* Bits 9-10: Select carriage-return delays: */
#  define CR0     (0U << 9)  /*   Carriage-return delay type 0 */
#  define CR1     (1U << 9)  /*   Carriage-return delay type 1 */
#  define CR2     (2U << 9)  /*   Carriage-return delay type 2 */
#  define CR3     (3U << 9)  /*   Carriage-return delay type 3 */
#define TABDLY    (3U << 11) /* Bits 11-12: Select horizontal-tab delays: */
#  define TAB0    (0U << 11) /*   Horizontal-tab delay type 0 */
#  define TAB1    (1U << 11) /*   Horizontal-tab delay type 1 */
#  define TAB2    (2U << 11) /*   Horizontal-tab delay type 2 */
#  define TAB3    (3U << 11) /*   Expand tabs to spaces */
#define BSDLY     (1U << 13) /* Bit 13: Select backspace delays: */
#  define BS0     (0U << 13) /*   Backspace-delay type 0 */
#  define BS1     (1U << 13) /*   Backspace-delay type 1 */
#define VTDLY     (1U << 14) /* Bit 14: Select vertical-tab delays: */
#  define VT0     (0U << 14) /*   Vertical-tab delay type 0 */
#  define VT1     (1U << 14) /*   Vertical-tab delay type 1 */
#define FFDLY     (1U << 15) /* Bit 15: Select form-feed delays: */
#  define FF0     (0U << 15) /*   Form-feed delay type 0 */
#  define FF1     (1U << 15) /*   Form-feed delay type 1 */

/* Control Modes (c_cflag in the termios structure) */

#define CSIZE     (3U << 4)    /* Bits 4-5: Character size: */
#  define CS5     (0U << 4)    /*   5 bits */
#  define CS6     (1U << 4)    /*   6 bits */
#  define CS7     (2U << 4)    /*   7 bits */
#  define CS8     (3U << 4)    /*   8 bits */
#define CSTOPB    (1U << 6)    /* Bit 6:  Send two stop bits, else one */
#define CREAD     (1U << 7)    /* Bit 7:  Enable receiver */
#define PARENB    (1U << 8)    /* Bit 8: Parity enable */
#define PARODD    (1U << 9)    /* Bit 9: Odd parity, else even */
#define HUPCL     (1U << 10)   /* Bit 10: Hang up on last close */
#define CLOCAL    (1U << 11)   /* Bit 11: Ignore modem status lines */
#define CCTS_OFLOW (1U << 29)  /* Bit 29: CTS flow control of output */
#define CRTS_IFLOW (1U << 31)  /* Bit 31: RTS flow control of input */
#define CRTSCTS   (CCTS_OFLOW | CRTS_IFLOW)

/* Local Modes (c_lflag in the termios structure) */

#define ISIG      (1U << 0)  /* Bit 0:  Enable signals */
#define ICANON    (1U << 1)  /* Bit 1:  Canonical input (erase and kill processing) */
#define XCASE     (1U << 2)  /* Bit 2:  Canonical upper/lower presentation (LEGACY) */
#define ECHO      (1U << 3)  /* Bit 3:  Enable echo */
#define ECHOE     (1U << 4)  /* Bit 4:  Echo erase character as error correcting backspace */
#define ECHOK     (1U << 5)  /* Bit 5:  Echo KILL */
#define ECHONL    (1U << 6)  /* Bit 6:  Echo NL */
#define NOFLSH    (1U << 7)  /* Bit 7:  Disable flush after interrupt or quit */
#define TOSTOP    (1U << 8)  /* Bit 8:  Send SIGTTOU for background output */
#define ECHOCTL   (1U << 9)  /* Bit 9:  Echo control characters as ^X */
#define ECHOPRT   (1U << 10) /* Bit 10: Echo erased characters (hardcopy) */
#define ECHOKE    (1U << 11) /* Bit 11: Visual erase for KILL */
#define FLUSHO    (1U << 12) /* Bit 12: Flush output to terminal */
#define IEXTEN    (1U << 15) /* Bit 15: Enable extended input character processing */

/* The following are subscript names for the termios c_cc array.
 *
 * Common characters:  VINTR, VQUIT, VSTART, VSTOP, VSUSP
 *
 *   VINTR:  Interrupt character   (Default ETX, Control-C)
 *   VQUIT:  Quit character        (Default FS,  Control-\)
 *   VSTART: Start character       (Default DC1, Control-Q)
 *   VSTOP:  Stop character        (Default DC3, Control-S)
 *   VSUSP:  Suspend character     (Default SUB, Control-Z)
 *
 * Canonical mode:     Adds VEOF, VEOL, VERASE, VKILL
 *
 *   VEOL:   End-of-file character (Default SUB, Control-Z)
 *   VEOF:   End-of-line character (Default NUL)
 *   VERASE: Erase character       (Default DEL or BS, Control-H)
 *   VKILL:  Kill character        (Default NAK or BS, Control-U)
 *
 * Non-canonical mode: Adds VMIN, VTIME
 *
 *   VMIN:   Minimum number of characters for non-canonical read
 *   VTIME:  Timeout in deciseconds for non-canonical read
 *
 * Extensions (not POSIX):  VREPRINT, VDISCARD, VWERASE, VLNEXT, VEOL2.  The
 * indexes are the same as on Linux.  NCCS is one more than the largest
 * index, so that every index is in the array.
 */

#define VINTR     0         /* Bit 0:  INTR character */
#define VQUIT     1         /* Bit 1:  QUIT character */
#define VERASE    2         /* Bit 2:  ERASE character (canonical mode) */
#define VKILL     3         /* Bit 3:  KILL character (canonical mode) */
#define VEOF      4         /* Bit 4:  EOF character (canonical mode) */
#define VTIME     5         /* Bit 5:  TIME value (non-canonical mode) */
#define VMIN      6         /* Bit 6:  MIN value (non-canonical mode) */
#define VSTART    8         /* Bit 8:  START character */
#define VSTOP     9         /* Bit 9:  STOP character */
#define VSUSP     10        /* Bit 10: SUSP character */
#define VEOL      11        /* Bit 11: EOL character (canonical mode) */
#define VREPRINT  12        /* Bit 12: REPRINT character (canonical mode) */
#define VDISCARD  13        /* Bit 13: DISCARD character */
#define VWERASE   14        /* Bit 14: WERASE character (canonical mode) */
#define VLNEXT    15        /* Bit 15: Literal-next character */
#define VEOL2     16        /* Bit 16: Second EOL character */
#define NCCS      17        /* Bit 17: Size of the array c_cc for control characters */

/* Baud Rate Selection.  These are instances of type speed_t.  Values of
 * 38400 and below are specified by POSIX; values above 38400 are sometimes
 * referred to as extended values and most values appear in most termios.h
 * implementations.
 */

#define B0        0000000   /* Hang up */
#define B50       0000001   /* 50 baud */
#define B75       0000002   /* 75 baud */
#define B110      0000003   /* 110 baud */
#define B134      0000004   /* 134.5 baud */
#define B150      0000005   /* 150 baud */
#define B200      0000006   /* 200 baud */
#define B300      0000007   /* 300 baud */
#define B600      0000010   /* 600 baud */
#define B1200     0000011   /* 1,200 baud */
#define B1800     0000012   /* 1,800 baud */
#define B2400     0000013   /* 2,400 baud */
#define B4800     0000014   /* 4,800 baud */
#define B9600     0000015   /* 9,600 baud */
#define B19200    0000016   /* 19,200 baud */
#define B38400    0000017   /* 38,400 baud */

#define B57600    0010001   /* 57,600 baud */
#define B115200   0010002   /* 115,200 baud */
#define B230400   0010003   /* 230,400 baud */
#define B460800   0010004   /* 460,800 baud */
#define B500000   0010005   /* 500,000 baud */
#define B576000   0010006   /* 576,000 baud */
#define B921600   0010007   /* 921,600 baud */
#define B1000000  0010010   /* 1,000,000 baud */
#define B1152000  0010011   /* 1,152,000 baud */
#define B1500000  0010012   /* 1,500,000 baud */
#define B2000000  0010013   /* 2,000,000 baud */
#define B2500000  0010014   /* 2,500,000 baud */
#define B3000000  0010015   /* 3,000,000 baud */
#define B3500000  0010016   /* 3,500,000 baud */
#define B4000000  0010017   /* 4,000,000 baud */

/* Attribute Selection (used with tcsetattr()) */

#define TCSANOW   0         /* Change attributes immediately */
#define TCSADRAIN 1         /* Change attributes when output has drained */
#define TCSAFLUSH 2         /* Change attributes when output has drained;
                             * also flush pending input */

/* Line Control (used with tcflush()) */

#define TCIFLUSH  0         /* Flush pending input */
#define TCOFLUSH  1         /* Flush untransmitted output */
#define TCIOFLUSH 2         /* Flush both pending input and untransmitted
                             * output */

/* Constants for use with tcflow() */

#define TCOOFF    0         /* Suspend output */
#define TCOON     1         /* Restart output */
#define TCIOFF    2         /* Transmit a STOP character, intended to
                             * suspend input data */
#define TCION     3         /* Transmit a START character, intended to
                             * restart input data */

/****************************************************************************
 * Public Type Definitions
 ****************************************************************************/

/* Baud rate selection */

typedef unsigned long speed_t;   /* Used for terminal baud rates */

/* Types used within the termios structure */

typedef unsigned int  tcflag_t;  /* Used for terminal modes */
typedef unsigned char cc_t;      /* Used for terminal special characters */

/* The termios structure */

struct termios
{
  /* Exposed fields defined by POSIX */

  tcflag_t  c_iflag;        /* Input modes */
  tcflag_t  c_oflag;        /* Output modes */
  tcflag_t  c_cflag;        /* Control modes */
  tcflag_t  c_lflag;        /* Local modes */
  cc_t      c_cc[NCCS];     /* Control chars */

  /* Implementation specific fields.  For portability reasons, these fields
   * should not be accessed directly, but rather through only through the
   * cf[set|get][o|i]speed() POSIX interfaces.
   */

  speed_t c_speed;          /* Input/output speed (non-POSIX) */
};

#ifndef __STRUCT_WINSIZE_DEFINED
#define __STRUCT_WINSIZE_DEFINED
struct winsize
{
  uint16_t ws_row;
  uint16_t ws_col;

  uint16_t ws_xpixel; /* unused */
  uint16_t ws_ypixel; /* unused */
};
#endif

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

/* The cfgetspeed() function is a non-POSIX function will extract the baud
 * from the termios structure to which the termiosp argument points. NuttX
 * does not control input/output baud independently.  Both must be the same.
 * The POSIX standard interfaces, cfigetispeed() and cfigetospeed() are
 * supported by simply defining them to be cfgetspeed().
 * The return value is baud value(9600).
 */

speed_t cfgetspeed(FAR const struct termios *termiosp);
#define cfgetispeed(termiosp) cfgetspeed(termiosp)
#define cfgetospeed(termiosp) cfgetspeed(termiosp)

/* The cfsetspeed() function is a non-POSIX function that sets the baud
 * stored in the structure pointed to by termiosp to speed. NuttX does
 * not control input/output baud independently.  Both must be the same.
 * The POSIX standard interfaces, cfigetispeed() and cfigetospeed() are
 * supported by simply defining them to be cfsetspeed().
 * Speed could be baud value(9600) or could be baud mask(B9600).
 */

int cfsetspeed(FAR struct termios *termiosp, speed_t speed);
#define cfsetispeed(termiosp,speed) cfsetspeed(termiosp,speed)
#define cfsetospeed(termiosp,speed) cfsetspeed(termiosp,speed)

/* The cfmakeraw() function is a non-POSIX function that sets the terminal
 * to something like the "raw" mode.
 */

void cfmakeraw(FAR struct termios *termiosp);

/* Wait for transmission of output */

int tcdrain(int fd);

/* Suspend or restart the transmission or reception of data */

int tcflow(int fd, int action);

/* Flush non-transmitted output data, non-read input data or both */

int tcflush(int fd, int cmd);

/* Get the parameters associated with the terminal */

int tcgetattr(int fd, FAR struct termios *termiosp);

/* Get process group ID for session leader for controlling terminal */

pid_t tcgetsid(int fd);

/* Send a "break" for a specific duration */

int tcsendbreak(int fd, int duration);

/* Set the parameters associated with the terminal */

int tcsetattr(int fd, int options, FAR const struct termios *termiosp);

/* Get/set the terminal window size */

int tcgetwinsize(int fd, FAR struct winsize *winsize_p);
int tcsetwinsize(int fd, FAR const struct winsize *winsize_p);

#ifdef __cplusplus
}
#endif

#endif /* __INCLUDE_TERMIOS_H */
