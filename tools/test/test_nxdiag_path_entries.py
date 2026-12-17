#!/usr/bin/env python3
############################################################################
# tools/test/test_nxdiag_path_entries.py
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

"""Check C header generation for Windows search paths."""

import argparse
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import host_info_dump


class HostPathHeaderTest(unittest.TestCase):
    def test_windows_drive_letters_and_backslashes(self):
        args = argparse.Namespace(
            flags=None,
            config=False,
            path=True,
            packages=False,
            modules=False,
            target_info=False,
        )
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / ".config"
            config.write_text("", encoding="ascii")
            with patch("host_info_dump.os.path.abspath", return_value=str(config)):
                with patch("host_info_dump.os.pathsep", ";"):
                    with patch(
                        "host_info_dump.get_system_path",
                        return_value=r"C:\tools;D:\bin",
                    ):
                        with patch("host_info_dump.verbose"):
                            header = host_info_dump.generate_header(args)

        self.assertIn("#define SYSTEM_PATH_ARRAY_SIZE 2", header)
        self.assertIn(r'"C:\\tools",', header)
        self.assertIn(r'"D:\\bin",', header)


if __name__ == "__main__":
    unittest.main()
