#!/usr/bin/env python3
############################################################################
# tools/test/test_olddefconfig.py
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

"""Test the Unix Make build's choice of olddefconfig command."""

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path


@unittest.skipUnless(os.name == "posix", "requires the Unix Make build")
class OlddefconfigTest(unittest.TestCase):
    def test_frontend_selection(self):
        make = shutil.which("gmake") or shutil.which("make")
        noop = shutil.which("true")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "tools").symlink_to(Path(__file__).resolve().parents[1])
            (root / "Make.defs").touch()
            (root / ".version").touch()
            path = root / "bin"
            path.mkdir()
            (path / "sed").symlink_to(shutil.which("sed"))

            # Add one executable at a time to a controlled search path.

            for name, expected in (
                ("kconfig-conf", " kconfig-conf --olddefconfig Kconfig"),
                ("menuconfig", " kconfig-conf --olddefconfig Kconfig"),
                ("olddefconfig", " olddefconfig "),
            ):
                with self.subTest(added=name):
                    (path / name).symlink_to(noop)
                    command = subprocess.check_output(
                        [
                            make,
                            "-n",
                            "-f",
                            "tools/Unix.mk",
                            f"MAKE={noop}",
                            "olddefconfig",
                        ],
                        cwd=root,
                        env={"PATH": str(path)},
                        text=True,
                    )
                    self.assertIn(expected, command)


if __name__ == "__main__":
    unittest.main()
