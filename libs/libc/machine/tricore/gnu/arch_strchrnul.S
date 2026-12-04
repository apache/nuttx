/****************************************************************************
 * libs/libc/machine/tricore/gnu/arch_strchrnul.S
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

#include "libc.h"

#ifdef LIBC_BUILD_STRCHRNUL

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/* char *strchrnul(const char *s, int c)
 *
 * TriCore EABI:
 *   s -> %a4   c -> %d4   return -> %a2
 *
 * Identical to strchr except that when c is not found the pointer returned
 * points at the terminating NUL rather than NULL.  See arch_strchr.S for the
 * word-at-a-time dual-detection strategy.  All word reads are ld.w (4-byte
 * aligned), so this routine is safe for memory-mapped flash.
 *
 * Scratch only (%d0-%d7, %a2/%a15); no CSA context save required.
 */

	.text
	.global	ARCH_LIBCFUN(strchrnul)
	.type	ARCH_LIBCFUN(strchrnul), %function

ARCH_LIBCFUN(strchrnul):
	mov.aa	%a15, %a4		/* %a15 = working pointer           */

	/* Target byte kept two ways: %d4 = c & 0xff, %d6 = broadcast. */

	and	%d4, %d4, 0xff
	sh	%d6, %d4, 8
	or	%d6, %d6, %d4
	sh	%d0, %d6, 16
	or	%d6, %d6, %d0		/* %d6 = 0xcccccccc                 */

.Lpre:
	mov.d	%d1, %a15
	and	%d1, %d1, 3
	jz	%d1, .Lword_loop	/* 4-aligned -> word loop           */
	ld.bu	%d1, [%a15]
	jeq	%d1, %d4, .Lfound	/* byte == c                        */
	jz	%d1, .Lfound		/* terminator -> return &NUL        */
	add.a	%a15, 1
	j	.Lpre

	.align	3
.Lword_loop:
	ld.w	%d0, [%a15+]4
	eqany.b	%d5, %d0, 0		/* NUL in this word?                */
	eqany.b	%d15, %d0, %d6		/* c in this word?                  */
	or	%d5, %d5, %d15
	jz	%d5, .Lword_loop
	add.a	%a15, -4		/* hit -> back to the word start    */

.Lbyte:
	ld.bu	%d1, [%a15]
	jeq	%d1, %d4, .Lfound	/* byte == c                        */
	jz	%d1, .Lfound		/* terminator -> return &NUL        */
	add.a	%a15, 1
	j	.Lbyte

.Lfound:
	mov.aa	%a2, %a15		/* return pointer (to c or to NUL)  */
	ret

	.size	ARCH_LIBCFUN(strchrnul), . - ARCH_LIBCFUN(strchrnul)

#endif /* LIBC_BUILD_STRCHRNUL */
