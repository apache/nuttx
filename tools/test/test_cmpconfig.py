#!/usr/bin/env python3
############################################################################
# tools/test/test_cmpconfig.py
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

"""Check the exit status of cmpconfig when only a value changes."""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path


class CmpConfigTest(unittest.TestCase):
    def test_value_change(self):
        tools = Path(__file__).resolve().parents[1]
        make = shutil.which("gmake") or "make"
        subprocess.run(
            [make, "-B", "-f", "Makefile.host", "cmpconfig"], cwd=tools, check=True
        )

        with tempfile.TemporaryDirectory() as directory:
            first = Path(directory) / "first"
            second = Path(directory) / "second"
            original = "CONFIG_IDLETHREAD_STACKSIZE=4096\n"
            changed = "CONFIG_IDLETHREAD_STACKSIZE=8192\n"
            first.write_text(original, encoding="ascii")
            second.write_text(changed, encoding="ascii")

            cmpconfig = tools / "cmpconfig"
            subprocess.run([cmpconfig, first, first], check=True)
            result = subprocess.run(
                [cmpconfig, first, second], capture_output=True, text=True
            )
            self.assertGreater(result.returncode, 0)
            self.assertIn(original, result.stdout)
            self.assertIn(changed, result.stdout)


if __name__ == "__main__":
    unittest.main()
