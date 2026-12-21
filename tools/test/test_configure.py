#!/usr/bin/env python3
############################################################################
# tools/test/test_configure.py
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

"""Regression tests for tools/configure.sh."""

import shutil
import subprocess
import tarfile
import tempfile
import unittest
from pathlib import Path


class ConfigureTest(unittest.TestCase):
    def test_board_link_survives_move(self):
        path = "boards/sim/sim/sim/configs/nsh"
        for arg in ("sim:nsh", path, "./" + path, "{root}/" + path):
            with self.subTest(boardconfig=arg):
                self._check_board_link(arg)

    def _check_board_link(self, boardconfig):
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory)
            root = workspace / "nuttx"
            tools = root / "tools"
            tools.mkdir(parents=True)
            (workspace / "apps").mkdir()

            for name in (
                "configure.sh",
                "process_config.sh",
                "update_romfs_password.sh",
            ):
                shutil.copy(Path(__file__).resolve().parents[1] / name, tools)

            # Skip the unrelated Kconfig refresh.

            host = tools / "sethost.sh"
            host.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            host.chmod(0o755)

            board = Path("boards/sim/sim/sim")
            config = root / board / "configs/nsh"
            config.mkdir(parents=True)
            (config / "defconfig").write_text("CONFIG_ARCH_SIM=y\n", encoding="utf-8")
            (root / board / "scripts").mkdir()
            (root / board / "scripts/Make.defs").touch()

            subprocess.run(
                [tools / "configure.sh", boardconfig.format(root=root)],
                cwd=workspace,
                check=True,
            )
            moved = root.rename(workspace / "renamed")
            link = moved / "Make.defs"
            self.assertTrue(link.is_symlink())
            self.assertEqual(
                link.resolve(), (moved / board / "scripts/Make.defs").resolve()
            )

    def test_export_with_relative_board_link(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "tools").symlink_to(Path(__file__).resolve().parents[1])
            (root / "include").mkdir()
            (root / ".config").write_text('CONFIG_ARCH="sim"\n', encoding="utf-8")
            (root / ".version").write_text(
                "CONFIG_VERSION_STRING=0.0\n", encoding="utf-8"
            )
            (root / "libtest.a").touch()
            arch = root / "arch/sim/src"
            arch.mkdir(parents=True)
            (arch / "Makefile").write_text("export_startup: ;\n", encoding="utf-8")

            (root / "boards").mkdir()
            (root / "boards/Make.defs").write_text("CC = board-cc\n", encoding="utf-8")
            (root / "Make.defs").symlink_to("boards/Make.defs")

            subprocess.run(
                [
                    root / "tools/mkexport.sh",
                    "-u",
                    "-z",
                    "-t",
                    root,
                    "-l",
                    "libtest.a",
                    "-m",
                    shutil.which("gmake") or shutil.which("make"),
                ],
                cwd=root,
                check=True,
            )
            with tarfile.open(root / "nuttx-export.tar.gz") as archive:
                defs = archive.extractfile("nuttx-export/scripts/Make.defs")
                self.assertRegex(defs.read(), rb"(?m)^CC\s*=\s*board-cc$")


if __name__ == "__main__":
    unittest.main()
