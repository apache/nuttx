#!/usr/bin/env python3
############################################################################
# tools/test/test_merge_config.py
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

"""Regression test for the merge_config.py command-line tool."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class MergeConfigTest(unittest.TestCase):
    def test_missing_kconfiglib_fails_without_creating_output(self):
        script = Path(__file__).resolve().parents[1].joinpath("merge_config.py")
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "defconfig"
            config.write_text("CONFIG_EXAMPLE=y\n", encoding="utf-8")
            output = Path(directory) / "merged"
            result = subprocess.run(
                [
                    sys.executable,
                    "-I",
                    "-S",
                    str(script),
                    "-o",
                    str(output),
                    str(config),
                ],
                check=False,
                capture_output=True,
                text=True,
            )
            self.assertEqual(result.returncode, 1)
            self.assertIn("kconfiglib is required", result.stderr)
            self.assertNotIn("Traceback", result.stderr)
            self.assertFalse(output.exists())


if __name__ == "__main__":
    unittest.main()
