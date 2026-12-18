#!/usr/bin/env python3
############################################################################
# tools/test/test_memdump_optional_elf.py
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

"""Check raw reports without an ELF file."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class RawMemoryDumpTest(unittest.TestCase):
    def test_dump_without_elf_shows_raw_address(self):
        script = Path(__file__).resolve().parents[1].joinpath("parsememdump.py")
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "memdump.log"
            log.write_text(" 10 32 8 1  0x2000 0x1000\n", encoding="ascii")
            result = subprocess.run(
                [sys.executable, str(script), "-f", str(log)],
                capture_output=True,
                text=True,
            )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("0x1000", result.stdout)
        self.assertIn("all used memory 32", result.stdout)


if __name__ == "__main__":
    unittest.main()
