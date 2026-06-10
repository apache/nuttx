/****************************************************************************
 * arch/arm64/include/syscall.h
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

/* This file should never be included directly but, rather, only indirectly
 * through include/syscall.h or include/sys/sycall.h
 */

#ifndef __ARCH_ARM64_INCLUDE_SYSCALL_H
#define __ARCH_ARM64_INCLUDE_SYSCALL_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
#  include <stdint.h>
#endif

/****************************************************************************
 * Pre-processor Prototypes
 ****************************************************************************/

#define SYS_syscall 0x00
#define SYS_smhcall 0xf000

/* Configuration ************************************************************/

/* This logic uses three system calls {0,1,2} for context switching and one
 * for the syscall return.
 * So a minimum of four syscall values must be reserved.
 * If CONFIG_BUILD_PROTECTED is defined, then four more syscall values must
 * be reserved.
 */

#ifndef CONFIG_BUILD_FLAT
#  define CONFIG_SYS_RESERVED 6
#else
#  define CONFIG_SYS_RESERVED 4
#endif

/* system calls */

/* SYS call 0:
 *
 * int up_saveusercontext(void *saveregs);
 */

#define SYS_save_context          (0)

/* SYS call 1:
 *
 * void arm64_fullcontextrestore(void *restoreregs) noreturn_function;
 */

#define SYS_restore_context       (1)

/* SYS call 2:
 *
 * void arm64_switchcontext(void **saveregs, void *restoreregs);
 */

#define SYS_switch_context        (2)

#ifndef CONFIG_BUILD_FLAT

/* SYS call 6:
 *
 * void signal_handler(_sa_sigaction_t sighand,
 *                     int signo, siginfo_t *info,
 *                     void *ucontext);
 */

#define SYS_signal_handler        (4)

/* SYS call 7:
 *
 * void signal_handler_return(void);
 */

#define SYS_signal_handler_return (5)
#endif /* !CONFIG_BUILD_FLAT */

#define ARM_SMCC_RES_A0       (0)
#define ARM_SMCC_RES_A1       (1)
#define ARM_SMCC_RES_A2       (2)
#define ARM_SMCC_RES_A3       (3)
#define ARM_SMCC_RES_A4       (4)
#define ARM_SMCC_RES_A5       (5)
#define ARM_SMCC_RES_A6       (6)
#define ARM_SMCC_RES_A7       (7)

#define ARM_SMCCC_STD_CALL    0UL
#define ARM_SMCCC_FAST_CALL   1UL
#define ARM_SMCCC_TYPE_SHIFT  31

#define ARM_SMCCC_SMC_32      0
#define ARM_SMCCC_SMC_64      1
#define ARM_SMCCC_CALL_CONV_SHIFT 30

#define ARM_SMCCC_OWNER_MASK  0x3F
#define ARM_SMCCC_OWNER_SHIFT 24

#define ARM_SMCCC_FUNC_MASK   0xFFFF

#define ARM_SMCCC_IS_FAST_CALL(smc_val) \
  ((smc_val) & (ARM_SMCCC_FAST_CALL << ARM_SMCCC_TYPE_SHIFT))
#define ARM_SMCCC_IS_64(smc_val) \
  ((smc_val) & (ARM_SMCCC_SMC_64 << ARM_SMCCC_CALL_CONV_SHIFT))
#define ARM_SMCCC_FUNC_NUM(smc_val)  ((smc_val) & ARM_SMCCC_FUNC_MASK)
#define ARM_SMCCC_OWNER_NUM(smc_val) \
  (((smc_val) >> ARM_SMCCC_OWNER_SHIFT) & ARM_SMCCC_OWNER_MASK)

#define ARM_SMCCC_CALL_VAL(type, calling_convention, owner, func_num) \
  (((type) << ARM_SMCCC_TYPE_SHIFT) | \
  ((calling_convention) << ARM_SMCCC_CALL_CONV_SHIFT) | \
  (((owner) & ARM_SMCCC_OWNER_MASK) << ARM_SMCCC_OWNER_SHIFT) | \
  ((func_num) & ARM_SMCCC_FUNC_MASK))

#define ARM_SMCCC_OWNER_ARCH            0
#define ARM_SMCCC_OWNER_CPU             1
#define ARM_SMCCC_OWNER_SIP             2
#define ARM_SMCCC_OWNER_OEM             3
#define ARM_SMCCC_OWNER_STANDARD        4
#define ARM_SMCCC_OWNER_TRUSTED_APP     48
#define ARM_SMCCC_OWNER_TRUSTED_APP_END 49
#define ARM_SMCCC_OWNER_TRUSTED_OS      50
#define ARM_SMCCC_OWNER_TRUSTED_OS_END  63

#define ARM_SMCCC_QUIRK_NONE            0
#define ARM_SMCCC_QUIRK_QCOM_A6         1 /* Save/restore register a6 */

#define ARM_SMCCC_ARCH_FEATURES         0x80000001

#define ARM_SMCCC_RET_NOT_SUPPORTED     ((unsigned long)-1)

/* NuttX SPD (Secure Payload Dispatcher) SMC function IDs.
 * Used for BL32 <-> BL31 communication in TrustZone configurations.
 *
 * Yielding SMCs: world-switch / long-running ops, may be preempted.
 * Fast SMCs: short atomic ops, non-preemptible.
 */

#define ARM_SMCCC_NUTTX_SEND_SECURE_SGI \
  ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64, \
                     ARM_SMCCC_OWNER_TRUSTED_OS_END, 0x0000)

#define ARM_SMCCC_NUTTX_TEE_IDLE \
  ARM_SMCCC_CALL_VAL(ARM_SMCCC_STD_CALL, ARM_SMCCC_SMC_64, \
                     ARM_SMCCC_OWNER_TRUSTED_OS_END, 0x0001)

#define ARM_SMCCC_NUTTX_REE_IDLE \
  ARM_SMCCC_CALL_VAL(ARM_SMCCC_STD_CALL, ARM_SMCCC_SMC_64, \
                     ARM_SMCCC_OWNER_TRUSTED_OS_END, 0x0002)

#define ARM_SMCCC_NUTTX_FOREIGN_INTR \
  ARM_SMCCC_CALL_VAL(ARM_SMCCC_STD_CALL, ARM_SMCCC_SMC_64, \
                     ARM_SMCCC_OWNER_TRUSTED_OS_END, 0x0003)

#ifndef __ASSEMBLY__

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Result from SMC/HVC call
 * a0-a7 result values from registers 0 to 7
 */

struct arm_smccc_res
{
  unsigned long a0;
  unsigned long a1;
  unsigned long a2;
  unsigned long a3;
  unsigned long a4;
  unsigned long a5;
  unsigned long a6;
  unsigned long a7;
};

typedef struct arm_smccc_res arm_smccc_res_t;

enum arm_smccc_conduit
{
  SMCCC_CONDUIT_NONE,
  SMCCC_CONDUIT_SMC,
  SMCCC_CONDUIT_HVC,
};

/****************************************************************************
 * Inline functions
 ****************************************************************************/

/* Evaluate arguments before binding x0-x6: a function call in an argument
 * can overwrite any of these caller-saved registers.
 */

/* SVC with SYS_ call number and no parameters */

#define sys_call0(nbr)                                           \
({                                                               \
  uintptr_t __nr = (unsigned int)(nbr);                          \
  register uintptr_t reg0 __asm__("x0") = __nr;                  \
                                                                 \
  __asm__ __volatile__                                           \
  (                                                              \
    "svc %1"                                                     \
    : "=r"(reg0)                                                 \
    : "i"(SYS_syscall), "r"(reg0)                                \
    : "memory", "x30"                                            \
  );                                                             \
                                                                 \
  reg0;                                                          \
})

/* SVC with SYS_ call number and one parameter */

#define sys_call1(nbr, parm1)                                    \
({                                                               \
  uintptr_t __args[] = {(unsigned int)(nbr), (uintptr_t)(parm1)}; \
  register uintptr_t reg0 __asm__("x0") = __args[0];             \
  register uintptr_t reg1 __asm__("x1") = __args[1];             \
                                                                 \
  __asm__ __volatile__                                           \
  (                                                              \
    "svc %1"                                                     \
    : "=r"(reg0)                                                 \
    : "i"(SYS_syscall), "r"(reg0), "r"(reg1)                     \
    : "memory", "x30"                                            \
  );                                                             \
                                                                 \
  reg0;                                                          \
})

/* SVC with SYS_ call number and two parameters */

#define sys_call2(nbr, parm1, parm2)                             \
({                                                               \
  uintptr_t __args[] = {(unsigned int)(nbr), (uintptr_t)(parm1), \
                        (uintptr_t)(parm2)};                     \
  register uintptr_t reg0 __asm__("x0") = __args[0];             \
  register uintptr_t reg1 __asm__("x1") = __args[1];             \
  register uintptr_t reg2 __asm__("x2") = __args[2];             \
                                                                 \
  __asm__ __volatile__                                           \
  (                                                              \
    "svc %1"                                                     \
    : "=r"(reg0)                                                 \
    : "i"(SYS_syscall), "r"(reg0), "r"(reg1), "r"(reg2)          \
    : "memory", "x30"                                            \
  );                                                             \
                                                                 \
  reg0;                                                          \
})

/* SVC with SYS_ call number and three parameters */

#define sys_call3(nbr, parm1, parm2, parm3)                      \
({                                                               \
  uintptr_t __args[] = {(unsigned int)(nbr), (uintptr_t)(parm1), \
                        (uintptr_t)(parm2), (uintptr_t)(parm3)}; \
  register uintptr_t reg0 __asm__("x0") = __args[0];             \
  register uintptr_t reg1 __asm__("x1") = __args[1];             \
  register uintptr_t reg2 __asm__("x2") = __args[2];             \
  register uintptr_t reg3 __asm__("x3") = __args[3];             \
                                                                 \
  __asm__ __volatile__                                           \
  (                                                              \
    "svc %1"                                                     \
    : "=r"(reg0)                                                 \
    : "i"(SYS_syscall), "r"(reg0), "r"(reg1), "r"(reg2),         \
      "r"(reg3)                                                  \
    : "memory", "x30"                                            \
  );                                                             \
                                                                 \
  reg0;                                                          \
})

/* SVC with SYS_ call number and four parameters */

#define sys_call4(nbr, parm1, parm2, parm3, parm4)               \
({                                                               \
  uintptr_t __args[] = {(unsigned int)(nbr), (uintptr_t)(parm1), \
                        (uintptr_t)(parm2), (uintptr_t)(parm3),  \
                        (uintptr_t)(parm4)};                     \
  register uintptr_t reg0 __asm__("x0") = __args[0];             \
  register uintptr_t reg1 __asm__("x1") = __args[1];             \
  register uintptr_t reg2 __asm__("x2") = __args[2];             \
  register uintptr_t reg3 __asm__("x3") = __args[3];             \
  register uintptr_t reg4 __asm__("x4") = __args[4];             \
                                                                 \
  __asm__ __volatile__                                           \
  (                                                              \
    "svc %1"                                                     \
    : "=r"(reg0)                                                 \
    : "i"(SYS_syscall), "r"(reg0), "r"(reg1), "r"(reg2),         \
      "r"(reg3), "r"(reg4)                                       \
    : "memory", "x30"                                            \
  );                                                             \
                                                                 \
  reg0;                                                          \
})

/* SVC with SYS_ call number and five parameters */

#define sys_call5(nbr, parm1, parm2, parm3, parm4, parm5)        \
({                                                               \
  uintptr_t __args[] = {(unsigned int)(nbr), (uintptr_t)(parm1), \
                        (uintptr_t)(parm2), (uintptr_t)(parm3),  \
                        (uintptr_t)(parm4), (uintptr_t)(parm5)}; \
  register uintptr_t reg0 __asm__("x0") = __args[0];             \
  register uintptr_t reg1 __asm__("x1") = __args[1];             \
  register uintptr_t reg2 __asm__("x2") = __args[2];             \
  register uintptr_t reg3 __asm__("x3") = __args[3];             \
  register uintptr_t reg4 __asm__("x4") = __args[4];             \
  register uintptr_t reg5 __asm__("x5") = __args[5];             \
                                                                 \
  __asm__ __volatile__                                           \
  (                                                              \
    "svc %1"                                                     \
    : "=r"(reg0)                                                 \
    : "i"(SYS_syscall), "r"(reg0), "r"(reg1), "r"(reg2),         \
      "r"(reg3), "r"(reg4), "r"(reg5)                            \
    : "memory", "x30"                                            \
  );                                                             \
                                                                 \
  reg0;                                                          \
})

/* SVC with SYS_ call number and six parameters */

#define sys_call6(nbr, parm1, parm2, parm3, parm4, parm5, parm6) \
({                                                               \
  uintptr_t __args[] = {(unsigned int)(nbr), (uintptr_t)(parm1), \
                        (uintptr_t)(parm2), (uintptr_t)(parm3),  \
                        (uintptr_t)(parm4), (uintptr_t)(parm5),  \
                        (uintptr_t)(parm6)};                     \
  register uintptr_t reg0 __asm__("x0") = __args[0];             \
  register uintptr_t reg1 __asm__("x1") = __args[1];             \
  register uintptr_t reg2 __asm__("x2") = __args[2];             \
  register uintptr_t reg3 __asm__("x3") = __args[3];             \
  register uintptr_t reg4 __asm__("x4") = __args[4];             \
  register uintptr_t reg5 __asm__("x5") = __args[5];             \
  register uintptr_t reg6 __asm__("x6") = __args[6];             \
                                                                 \
  __asm__ __volatile__                                           \
  (                                                              \
    "svc %1"                                                     \
    : "=r"(reg0)                                                 \
    : "i"(SYS_syscall), "r"(reg0), "r"(reg1), "r"(reg2),         \
      "r"(reg3), "r"(reg4), "r"(reg5), "r"(reg6)                 \
    : "memory", "x30"                                            \
  );                                                             \
                                                                 \
  reg0;                                                          \
})

/* semihosting(SMH) call with call number and one parameter */

#define smh_call(nbr, parm)                                      \
({                                                               \
  uintptr_t __args[] = {(unsigned int)(nbr), (uintptr_t)(parm)}; \
  register uintptr_t reg0 __asm__("x0") = __args[0];             \
  register uintptr_t reg1 __asm__("x1") = __args[1];             \
                                                                 \
  __asm__ __volatile__                                           \
  (                                                              \
    "hlt %1"                                                     \
    : "=r"(reg0)                                                 \
    : "i"(SYS_smhcall), "r"(reg0), "r"(reg1)                     \
    : "memory", "x30"                                            \
  );                                                             \
                                                                 \
  (long)reg0;                                                    \
})

/****************************************************************************
 * Public Data
 ****************************************************************************/

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/* Make HVC calls
 *
 * param a0 function identifier
 * param a1-a7 parameters registers
 * param res results
 */

void arm_smccc_hvc(unsigned long a0, unsigned long a1,
                   unsigned long a2, unsigned long a3,
                   unsigned long a4, unsigned long a5,
                   unsigned long a6, unsigned long a7,
                   struct arm_smccc_res *res);

/* Make SMC calls
 *
 * param a0 function identifier
 * param a1-a7 parameters registers
 * param res results
 */

void arm_smccc_smc(unsigned long a0, unsigned long a1,
                   unsigned long a2, unsigned long a3,
                   unsigned long a4, unsigned long a5,
                   unsigned long a6, unsigned long a7,
                   struct arm_smccc_res *res);

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef __cplusplus
}
#endif

#endif /* __ASSEMBLY__ */

#endif /* __ARCH_ARM64_INCLUDE_SYSCALL_H */
