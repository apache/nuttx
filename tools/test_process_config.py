#!/usr/bin/env python3
############################################################################
# tools/test_process_config.py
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

"""Regression tests for defconfig comparison."""

import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from process_config import load_config_file


class LoadConfigFileTest(unittest.TestCase):
    def test_comments_are_not_configuration_entries(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "defconfig"
            config.write_text(
                "# Default speed=fast\n"
                "# Feature is not set\n"
                "# CONFIG_DISABLED is not set\n"
                'CONFIG_VALUE="speed=fast"\n',
                encoding="utf-8",
            )
            self.assertEqual(
                load_config_file(config),
                {"CONFIG_DISABLED": "n", "CONFIG_VALUE": '"speed=fast"'},
            )


@unittest.skipUnless(shutil.which("cmake"), "requires CMake")
class DefconfigTreeTest(unittest.TestCase):
    def test_switch_to_standalone_defconfig(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as directory:
            work = Path(directory)
            (work / "base").write_text("CONFIG_ARCH_SIM=y\n", encoding="utf-8")
            (work / "child").write_text(
                '#include "base"\nCONFIG_PM=y\n', encoding="utf-8"
            )

            for name in ("child", "base", "child"):
                subprocess.run(
                    [
                        "cmake",
                        f"-DNUTTX_DIR={root}",
                        f"-DNUTTX_BINARY_DIR={work}",
                        f"-DNUTTX_DEFCONFIG={work / name}",
                        f"-DPython3_EXECUTABLE={sys.executable}",
                        "-P",
                        root / "cmake/nuttx_process_config.cmake",
                    ],
                    check=True,
                )
                self.assertEqual((work / "config_tree.json").exists(), name == "child")


if __name__ == "__main__":
    unittest.main()
