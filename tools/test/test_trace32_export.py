#!/usr/bin/env python3
############################################################################
# tools/test/test_trace32_export.py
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

"""Check the TRACE32 exporter through its command-line interface."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class Trace32ExportTest(unittest.TestCase):
    def test_exports_cpu_registers_and_stack(self):
        script = Path(__file__).resolve().parents[1].joinpath("parsecallstack.py")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace = root / "crash.log"
            trace.write_text(
                "R0: 00000001 00000002 00000003 00000004 "
                "00000005 00000006 00000007 00000008\n"
                "up_stackdump: 20001000: 000000ab 000000cd 00000000 "
                "00000000 00000000 00000000 00000000 00000000\n",
                encoding="ascii",
            )
            result = subprocess.run(
                [sys.executable, str(script), "-c", "CortexM4", "-f", str(trace)],
                cwd=root,
                capture_output=True,
                text=True,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            macro = (root / "callstack.cmm").read_text(encoding="ascii")
            self.assertIn("SYStem.CPU CortexM4\n", macro)
            self.assertIn("Register.Set R0 0x00000001\n", macro)
            self.assertIn("Data.Set ZSD:0x20001000 %LE %Long 0x000000ab\n", macro)
            self.assertIn("Data.Set ZSD:0x20001004 %LE %Long 0x000000cd\n", macro)


if __name__ == "__main__":
    unittest.main()
