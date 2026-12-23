/****************************************************************************
 * arch/arm/include/gd32h7/rdcm.h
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

#ifndef __ARCH_ARM_INCLUDE_GD32H7_RDCM_H
#define __ARCH_ARM_INCLUDE_GD32H7_RDCM_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <stdint.h>
#include <nuttx/fs/ioctl.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* The resolver to digital converter module (RDCM) of the GD32H77x/78x
 * drives the excitation of a resolver (sine wave through the DAC, or a
 * PWM on RDCM_PWM_P/RDCM_PWM_N), takes the sin (I) and cos (Q) samples of
 * the ADCs, demodulates them and tracks the angle and the velocity.  The
 * ADC channels, the DAC and the trigger timers are configured by their
 * own drivers; this one configures the RDCM chain and reads its results
 * as the signed 16-bit values of its registers.
 */

#define _RDCMIOCBASE      (0xa8)

#define _RDCMIOCVALID(c)  (_IOC_TYPE(c)==_RDCMIOCBASE)
#define _RDCMIOC(nr)      _IO(_RDCMIOCBASE,nr)
#define _RDCMIOCR(nr,t)   _IOR(_RDCMIOCBASE,nr,t)
#define _RDCMIOCW(nr,t)   _IOW(_RDCMIOCBASE,nr,t)
#define _RDCMIOCWR(nr,t)  _IOWR(_RDCMIOCBASE,nr,t)

/* Configure the exciter, its PWM output and the NCO clock
 *
 * struct rdcm_exc_s *
 * return -EINVAL on a field out of range, -EPERM if the TRIGSEL register
 * of the RDCM is locked
 */

#define RDCMIOC_SETEXC     _RDCMIOCW(0x0001, struct rdcm_exc_s)

/* Configure the input of the main chain: the trigger of each calculation,
 * the gate, the source of the samples and of the reference signs
 *
 * struct rdcm_input_s *
 * return -EINVAL on a field out of range, -EPERM if the TRIGSEL register
 * of the RDCM is locked
 */

#define RDCMIOC_SETINPUT   _RDCMIOCW(0x0002, struct rdcm_input_s)

/* Configure the high pass filter, the reference mixer and the demodulator
 * of one channel
 *
 * struct rdcm_chan_s *
 * return -EINVAL on a field out of range
 */

#define RDCMIOC_SETCHAN    _RDCMIOCW(0x0003, struct rdcm_chan_s)

/* Configure the tracking loop
 *
 * struct rdcm_track_s *
 * return -EINVAL on a field out of range
 */

#define RDCMIOC_SETTRACK   _RDCMIOCW(0x0004, struct rdcm_track_s)

/* Configure the fault detection: the envelope, monitor and track error
 * threshold matches
 *
 * struct rdcm_fault_s *
 * return -EINVAL on a field out of range
 */

#define RDCMIOC_SETFAULT   _RDCMIOCW(0x0005, struct rdcm_fault_s)

/* Enable (START) or disable (STOP) the RDCM
 *
 * arg unused
 */

#define RDCMIOC_START      _RDCMIOC(0x0006)
#define RDCMIOC_STOP       _RDCMIOC(0x0007)

/* Read the results and the status flags
 *
 * struct rdcm_data_s *
 */

#define RDCMIOC_READ       _RDCMIOCR(0x0008, struct rdcm_data_s)

/* Clear status flags
 *
 * arg: mask of RDCM_STAT_*
 */

#define RDCMIOC_CLRSTATUS  _RDCMIOC(0x0009)

/* Wait until one of the status flags of a mask is set, by polling
 *
 * struct rdcm_wait_s *: in mask and timeout, out status
 * return -ETIMEDOUT if no flag of the mask was set in time
 */

#define RDCMIOC_WAIT       _RDCMIOCWR(0x000a, struct rdcm_wait_s)

/* Give one I/Q sample to a chain whose input is RDCM_INPUT_SIMULATION
 *
 * struct rdcm_sim_s *
 */

#define RDCMIOC_SIMDATA    _RDCMIOCW(0x000b, struct rdcm_sim_s)

/* Reset parts of the chain
 *
 * arg: mask of RDCM_RESET_*
 */

#define RDCMIOC_RESET      _RDCMIOC(0x000c)

/* Edges of the triggers (struct rdcm_exc_s ncoedge, struct rdcm_input_s
 * caledge and tsedge) and of the zero crossing detection (struct
 * rdcm_chan_s zcmode)
 */

#define RDCM_EDGE_NONE         0  /* NCO: CK_RDCM / (ncodiv + 1) */
#define RDCM_EDGE_RISING       1
#define RDCM_EDGE_FALLING      2
#define RDCM_EDGE_BOTH         3

/* struct rdcm_exc_s flags */

#define RDCM_EXC_ENABLE        (1 << 0)  /* Exciter output */
#define RDCM_EXC_PWM           (1 << 1)  /* PWM on RDCM_PWM_P/N */
#define RDCM_EXC_PWMBITREV     (1 << 2)  /* Bit reversed PWM */

/* struct rdcm_input_s calsel: trigger of each calculation */

#define RDCM_CAL_ADC0          0  /* End of conversion of ADC0 */
#define RDCM_CAL_ADC1          1  /* End of conversion of ADC1 */
#define RDCM_CAL_ADC0_OR_ADC1  2  /* End of conversion of either */
#define RDCM_CAL_EXTERNAL      3  /* TRIGSEL RDCM_MAINCAL, caledge */

/* struct rdcm_input_s gate: level of the gate that validates the result */

#define RDCM_GATE_ALWAYS       0
#define RDCM_GATE_HIGH         1
#define RDCM_GATE_LOW          2

/* struct rdcm_input_s flags */

#define RDCM_INPUT_SIMULATION  (1 << 0)  /* Samples from RDCMIOC_SIMDATA */
#define RDCM_INPUT_ISIGN_PIN   (1 << 1)  /* I reference from RDCM_ISIGN */
#define RDCM_INPUT_QSIGN_PIN   (1 << 2)  /* Q reference from RDCM_QSIGN */
#define RDCM_INPUT_TIMESTAMP   (1 << 3)  /* Timestamp capture on tsedge */

/* Channels */

#define RDCM_CHAN_I            0  /* Sine */
#define RDCM_CHAN_Q            1  /* Cosine */

/* struct rdcm_chan_s flags */

#define RDCM_CHAN_MIXER        (1 << 0)  /* Reference mixer enable */
#define RDCM_CHAN_DEMOD        (1 << 1)  /* Demodulator enable */
#define RDCM_CHAN_FIR0         (1 << 2)  /* FIR0 filter */
#define RDCM_CHAN_FIR1         (1 << 3)  /* FIR1 filter */
#define RDCM_CHAN_FIR1DEC1     (1 << 4)  /* FIR1 decimation 1, not 2 */
#define RDCM_CHAN_CIC3         (1 << 5)  /* CIC3 filter */

/* Threshold match modes (struct rdcm_fault_s) */

#define RDCM_MATCH_OFF         0  /* No detection */
#define RDCM_MATCH_INSIDE      1  /* lower <= value <= upper */
#define RDCM_MATCH_OUTSIDE     2  /* value < lower or value > upper */
#define RDCM_MATCH_ABOVE       3  /* value > upper */
#define RDCM_MATCH_BELOW       4  /* value < lower */

/* Status flags (struct rdcm_data_s status, struct rdcm_wait_s, the
 * argument of RDCMIOC_CLRSTATUS)
 */

#define RDCM_STAT_TRKERR       (1 << 23)  /* Track error threshold match */
#define RDCM_STAT_MONITOR      (1 << 24)  /* Monitor threshold match */
#define RDCM_STAT_QENVELOPE    (1 << 25)  /* Q envelope threshold match */
#define RDCM_STAT_IENVELOPE    (1 << 26)  /* I envelope threshold match */
#define RDCM_STAT_QZEROCROSS   (1 << 27)  /* Q zero crossing */
#define RDCM_STAT_IZEROCROSS   (1 << 28)  /* I zero crossing */
#define RDCM_STAT_TIMESTAMP    (1 << 29)  /* Timestamp captured */
#define RDCM_STAT_OVERFLOW     (1 << 30)  /* Result DMA overflow */
#define RDCM_STAT_RESULT       (1u << 31) /* New result data */
#define RDCM_STAT_ALL          (0xff800000u)

/* RDCMIOC_RESET argument */

#define RDCM_RESET_NCO         (1 << 0)  /* Phase of the NCOs */
#define RDCM_RESET_DEMOD_I     (1 << 1)  /* I demodulator */
#define RDCM_RESET_DEMOD_Q     (1 << 2)  /* Q demodulator */

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Exciter.  The NCO runs at fnco = fsrc / (ncodiv + 1), fsrc being
 * CK_RDCM with ncoedge RDCM_EDGE_NONE, else the edges of the TRIGSEL
 * RDCM_NCO trigger.  The exciter frequency is fnco * freq / 16384.
 */

struct rdcm_exc_s
{
  uint16_t freq;       /* FEXC, 0 to 16383 */
  uint16_t phase;      /* Initial phase, 0 to 16383 for 0 to 2 pi */
  uint16_t amp;        /* Amplitude, 0 to 8191 */
  uint16_t ncodiv;     /* NCO divider, 0 to 16383 */
  uint8_t  ncoedge;    /* RDCM_EDGE_* */
  uint8_t  ncotrig;    /* TRIGSEL source routed to RDCM_NCO, 0 to keep
                        * the current routing */
  uint8_t  flags;      /* RDCM_EXC_* */
  uint8_t  reserved;
  uint16_t pwmgain;    /* PWM gain, 0 to 16383 */
  uint16_t pwmoffset;  /* PWM offset, 0 to 16383 */
};

/* Input of the main chain */

struct rdcm_input_s
{
  uint8_t  calsel;     /* RDCM_CAL_* */
  uint8_t  caledge;    /* RDCM_EDGE_*, with RDCM_CAL_EXTERNAL */
  uint8_t  caltrig;    /* TRIGSEL source routed to RDCM_MAINCAL, 0 to
                        * keep the current routing */
  uint8_t  gate;       /* RDCM_GATE_* */
  uint8_t  flags;      /* RDCM_INPUT_* */
  uint8_t  tsedge;     /* RDCM_EDGE_*, timestamp capture */
  uint8_t  tstrig;     /* TRIGSEL source routed to RDCM_TS, 0 to keep
                        * the current routing */
  uint8_t  tsclkdiv;   /* Timestamp counter clock: CK_RDCM >> tsclkdiv,
                        * 0 to 3 */
};

/* One channel: high pass filter, reference mixer and demodulator.  The
 * reference mixer frequency and phase use the scale of the exciter.
 */

struct rdcm_chan_s
{
  uint8_t  chan;       /* RDCM_CHAN_I or RDCM_CHAN_Q */
  uint8_t  flags;      /* RDCM_CHAN_* */
  uint8_t  hfmode;     /* High pass filter rate 1 to 7, 0 disables it */
  uint8_t  zcmode;     /* RDCM_EDGE_*, zero crossing detection */
  int16_t  offset;     /* Input offset, -16384 to 16383 */
  uint16_t freq;       /* Reference frequency, 0 to 16383 */
  uint16_t phase;      /* Reference phase, 0 to 16383 */
  uint16_t zcth;       /* Mismatch counter threshold, 0 to 16383 */
  uint16_t zcvar;      /* Threshold variation, 0 to 16383 */
  uint8_t  average;    /* Mismatch counter average, 0 to 15 */
  uint8_t  cicshift;   /* CIC3 output shift, 0 to 63 */
  uint16_t cicgain;    /* CIC3 gain, 0 to 8191 */
  uint16_t cicdec;     /* CIC3 decimation, 0 to 511 */
  uint16_t cicstart;   /* CIC3 decimation counter start, 0 to 511 */
};

/* Tracking loop */

struct rdcm_track_s
{
  uint8_t  enable;     /* Non zero to run the loop */
  uint8_t  vintgain;   /* Velocity integrator gain, 0 to 31 */
  uint8_t  pintgain;   /* Position integrator gain, 0 to 31 */
  uint8_t  smooth;     /* Velocity smooth filter mode, 0 to 15 */
  uint16_t npmx;       /* Phase mismatch compensation factor X */
  uint16_t npmy;       /* Phase mismatch compensation factor Y */
  uint32_t gain;       /* Track error gain, 0 to 0x1fffffff */
  uint16_t pole;       /* Compensation filter pole, 0 to 32767 */
  uint16_t zero;       /* Compensation filter zero, 0 to 32767 */
};

/* One threshold match: the thresholds are signed 15-bit values */

struct rdcm_match_s
{
  uint8_t  mode;       /* RDCM_MATCH_* */
  uint8_t  reserved;
  int16_t  lower;      /* -16384 to 16383 */
  int16_t  upper;      /* -16384 to 16383 */
  uint16_t count;      /* Matches before the flag, 0 to 16383; only for
                        * the monitor and the track error */
};

struct rdcm_fault_s
{
  struct rdcm_match_s ienv;    /* I channel envelope */
  struct rdcm_match_s qenv;    /* Q channel envelope */
  struct rdcm_match_s monitor; /* Monitor signal */
  struct rdcm_match_s trkerr;  /* Track error */
};

/* Results */

struct rdcm_data_s
{
  uint32_t status;     /* RDCM_STAT_* */
  int16_t  angle;      /* Angle (POSDATA) */
  int16_t  velocity;   /* Filtered velocity (VELDATA) */
  int16_t  trkangle;   /* Angle of the tracking loop (TRKDATA) */
  int16_t  trkvel;     /* Velocity of the tracking loop (TRKDATA) */
  int16_t  trkerr;     /* Track error */
  int16_t  monitor;    /* Monitor signal */
  int16_t  hf[2];      /* High pass filter output, I and Q */
  int16_t  rfm[2];     /* Reference mixer output, I and Q */
  int16_t  dem[2];     /* Demodulator output, I and Q */
  uint16_t timestamp;  /* Last captured timestamp */
};

struct rdcm_wait_s
{
  uint32_t mask;       /* RDCM_STAT_* to wait for */
  uint32_t timeout;    /* Milliseconds, 0 for CONFIG_GD32H7_RDCM_TIMEOUT */
  uint32_t status;     /* Status flags on return */
};

struct rdcm_sim_s
{
  int16_t  i;          /* I sample, -8192 to 8191 */
  int16_t  q;          /* Q sample, -8192 to 8191 */
};

#endif /* __ARCH_ARM_INCLUDE_GD32H7_RDCM_H */
