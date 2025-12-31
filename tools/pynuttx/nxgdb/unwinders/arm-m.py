############################################################################
# tools/pynuttx/nxgdb/unwinders/arm-m.py
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more
# contributor license agreements.  See the NOTICE file distributed with
# this work for additional information regarding copyright ownership.  The
# ASF licenses this file to you under the Apache License, Version 2.0 (the
# "License"); you may not use this file except in compliance with the
# License.  You may obtain a copy of the License at
#
#   http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations
# under the License.
#
############################################################################

import gdb
import gdb.unwinder
from nxreg import register

from .. import utils

"""
ARM-M Exception Direct Unwinder

This module provides a custom GDB unwinder to handle PSP (Process Stack Pointer)
stack switching in the exception_direct function for ARM Cortex-M processors.

When an exception occurs and the PSP switches to MSP, GDB's default unwinder fails to
continue unwinding. This unwinder detects when we are in exception_direct and
uses get PSP value to continue unwinding correctly.

Technical Details:
------------------
1. ARM Cortex-M Exception Frame Layout:
   When an exception occurs, hardware pushes registers to PSP stack:
   - PSP+0x00: R0
   - PSP+0x04: R1
   - PSP+0x08: R2
   - PSP+0x0C: R3
   - PSP+0x10: R12
   - PSP+0x14: LR (R14)
   - PSP+0x18: PC (R15)
   - PSP+0x1C: xPSR

   If FPU is active (EXC_RETURN bit 4 = 0), additional 72 bytes:
   - PSP+0x20: S0-S15 (64 bytes)
   - PSP+0x60: FPSCR (4 bytes)
   - PSP+0x64: Reserved (4 bytes)

2. Solution Design:
   - Detect if current frame is EXC_RETURN (0xFFFFFFxx pattern).
   - Read PSP value (from g_psps variable if OS has crashed, or via arm_getpsp()).
   - Construct unwind info using PSP stack frame layout.

"""


try:
    FrameId = gdb.unwinder.FrameId
except AttributeError:
    # For older GDB versions without gdb.unwinder.FrameId
    class FrameId(object):
        def __init__(self, sp, pc):
            self.sp = sp
            self.pc = pc


class ExceptionDirectUnwinder(gdb.unwinder.Unwinder):
    """
    Custom unwinder for handling PSP stack switching in exception_direct.

    This unwinder detects when we're in exception_direct function and reads
    the PSP value that was pushed onto the MSP stack at function entry.
    It then uses this PSP to reconstruct the exception frame.
    """

    # ARM Cortex-M register numbers for GDB that in the exception frame(in order)
    REGISTER_NUMBERS = {
        "r0": 0,
        "r1": 1,
        "r2": 2,
        "r3": 3,
        "r12": 12,
        "lr": 14,
        "pc": 15,
        "xpsr": 25,  # xPSR in GDB's ARM register numbering
    }

    FRAME_SIZE_BASIC = 0x20  # 32 bytes for basic frame
    FRAME_SIZE_FPU = 0x68  # 104 bytes if FPU is active

    def __init__(self):
        super().__init__("ExceptionDirectUnwinder")

        self.unwind_info = None  # Unwound frame

        # If OS has already crashed, use g_psps variable to get PSP
        # instead of calling arm_getpsp()

        OSINIT = utils.enum("enum nx_initstate_e", "OSINIT")
        os_state = utils.parse_and_eval("g_nx_initstate")
        self.panic = os_state >= OSINIT.PANIC.value

        if self.panic:
            # Read psp directly from g_psps variable
            # Note, SMP or BMP is not supported yet.
            self.psp = utils.parse_and_eval("g_psps[0]")
        else:
            self.psp = None
            self.arm_getpsp = gdb.lookup_symbol("arm_getpsp")[0].value()
            self.exception_direct = (
                gdb.lookup_symbol("exception_direct")[0].value().address
            )

            # For online debugging, we need a helper function arm_getpsp() to
            # get the PSP register at runtime, this is a workaround because not
            # all debugger can provide PSP value directly, for example, in qemu.

            def get_psp(event):
                if self.psp is not None:
                    return

                try:
                    self.psp = self.arm_getpsp()
                except gdb.error:
                    self.psp = None

            def clear_psp(event):
                if self.psp is None:
                    return

                self.psp = None
                self.unwind_info = None

            gdb.events.stop.connect(get_psp)
            gdb.events.cont.connect(clear_psp)

            # Refresh PSP at initialization
            get_psp(None)

    def unwind_psp(self, psp: gdb.Value, pending: gdb.PendingFrame):
        """
        Unwind using PSP stack frame.

        Args:
            pending: The frame to be unwound

        Returns:
            UnwindInfo: Custom frame information if unwinding is handled
            None: If this unwinder doesn't handle this frame
        """
        if psp == 0:
            return None

        # Check 8-byte alignment
        if (psp & 0x7) != 0:
            return None

        lr = pending.read_register("lr")
        pc = pending.read_register("pc")

        # EXC_RETURN bit definitions (ARM Architecture Reference Manual)
        fpu_active = not (int(lr) & (1 << 4))  # Bit4: 0 = FPU active, 1 = FPU not used

        info = pending.create_unwind_info(FrameId(psp, pc))

        unsigned_long = utils.lookup_type("unsigned long")
        regs = psp.cast(unsigned_long.pointer())

        # Set register values from exception frame
        # Note: regs is already typed as int*, so regs[i] gives us gdb.Value of correct size
        for (_, i), value in zip(
            self.REGISTER_NUMBERS.items(), utils.ArrayIterator(regs, 8)
        ):
            info.add_saved_register(i, value)

        # Calculate new SP (PSP after exception frame was pushed)
        # Basic frame: 32 bytes
        # If FPU was active: additional 72 bytes (S0-S15, FPSCR, Reserved)
        new_sp = psp + (
            self.FRAME_SIZE_BASIC if not fpu_active else self.FRAME_SIZE_FPU
        )
        info.add_saved_register("sp", new_sp.cast(unsigned_long))
        return info

    def __call__(self, pending):
        """
        Main unwinder callback.

        Args:
            pending: The frame to be unwound

        Returns:
            UnwindInfo: Custom frame information if unwinding is handled
            None: If this unwinder doesn't handle this frame
        """
        try:
            # Get current function name
            pc = pending.read_register("pc")

            # Check if PC is an EXC_RETURN value (0xFFFFFFxx pattern)
            # Valid EXC_RETURN values: 0xFFFFFFF1, 0xFFFFFFF9, 0xFFFFFFFD, 0xFFFFFFE1, 0xFFFFFFE9, 0xFFFFFFED
            if (int(pc) & 0xFFFFFF00) != 0xFFFFFF00:
                return None

            if self.psp is None or self.psp == 0:
                return None

            if self.unwind_info:
                return self.unwind_info

            self.unwind_info = self.unwind_psp(self.psp, pending)
            return self.unwind_info

        except (gdb.error, AttributeError) as e:
            gdb.write(f"[ExceptionDirectUnwinder] Error: {e}\n")
            return None


# Module-level flag to prevent multiple registrations
_unwinder_registered = False


def register_arm_unwinders():
    """
    Register ARM-M specific unwinders.

    This function checks if the target architecture is ARM Cortex-M
    and registers the ExceptionDirectUnwinder if applicable.
    """
    global _unwinder_registered

    if _unwinder_registered:
        return

    arch = register.get_arch_name()
    if arch != "arm":
        return

    try:
        # Register the unwinder
        unwinder = ExceptionDirectUnwinder()
        gdb.unwinder.register_unwinder(None, unwinder, replace=True)
        _unwinder_registered = True
        print("✓ Registered exception_direct unwinder for ARM Cortex-M")
    except Exception as e:
        print(f"Warning: Failed to register ARM unwinders: {e}")


# Auto-register when module is imported
register_arm_unwinders()
