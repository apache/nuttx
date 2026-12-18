#!/usr/bin/env python3
############################################################################
# tools/test/test_callstack_undefined_symbols.py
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

"""Check symbol maps with unresolved entries."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class StackSymbolMapTest(unittest.TestCase):
    def test_undefined_row_does_not_hide_defined_symbols(self):
        script = Path(__file__).resolve().parents[1] / "callstack.py"
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            symbols = path / "System.map"
            symbols.write_text(
                "                 U unresolved\n"
                "00001000   T first\n"
                "00002000 T next\n",
                encoding="ascii",
            )
            stack = path / "stack.log"
            stack.write_text("stack_dump: 00001004\n", encoding="ascii")
            result = subprocess.run(
                [sys.executable, str(script), str(symbols), str(stack)],
                capture_output=True,
                text=True,
            )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("[00001004] first + 0x4", result.stdout)


if __name__ == "__main__":
    unittest.main()
