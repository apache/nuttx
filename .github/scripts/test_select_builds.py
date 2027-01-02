#!/usr/bin/env python3
#
# SPDX-License-Identifier: Apache-2.0
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
"""Unit tests for select_builds.  Run: python3 -m unittest test_select_builds -v"""

import io
import json
import os
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from types import SimpleNamespace

from select_builds import (
    CORE_BOARDS,
    load_boards,
    main,
    match_boards,
    reduce_boards,
    select_from_files,
    select_from_labels,
)

BOARDS = [
    "arm-imx",
    "risc-v-01",
    "sim-01",
    "xtensa-01",
    "arm64-01",
    "x86_64-01",
    "tricore-01",
    "rh850-01",
    "other",
    "arm-nrf",
    "risc-v-02",
    "sim-02",
    "xtensa-02",
    "arm-nxp",
    "risc-v-03",
    "sim-03",
    "xtensa-03",
    "arm-rp2xxx",
    "risc-v-04",
    "arm-sam",
    "risc-v-05",
    "arm-ti",
    "risc-v-06",
    "arm-stm32f4-1",
    "arm-stm32f4-2",
    "arm-stm32f0-f3",
    "arm-stm32h7",
    "arm-stm32l-u-g",
    "arm-stm32-other",
    "arm-gd32-rtl",
    "arm-other",
]


def arm_boards():
    return [board for board in BOARDS if board.startswith("arm-")]


def riscv_boards():
    return [board for board in BOARDS if board.startswith("risc-v-")]


class LoadBoardsTest(unittest.TestCase):
    def test_json(self):
        self.assertEqual(load_boards('["a", "b"]'), ["a", "b"])

    def test_comma(self):
        self.assertEqual(load_boards("a, b"), ["a", "b"])

    def test_empty(self):
        self.assertEqual(load_boards(""), [])


class LabelsTest(unittest.TestCase):
    def select(self, labels, files=(), total=-1):
        return select_from_labels(BOARDS, labels, list(files), total)

    def test_no_labels_builds_all(self):
        self.assertEqual(self.select([]), (BOARDS, None))

    def test_arch_and_size(self):
        selected, _ = self.select(["Arch: risc-v", "Size: XS"])
        self.assertEqual(selected, riscv_boards())

    def test_board_and_size(self):
        selected, _ = self.select(["Board: arm", "Size: S"])
        self.assertEqual(selected, arm_boards())

    def test_arm_family_narrows(self):
        files = ["arch/arm/src/stm32f4/stm32_irq.c"]
        selected, family = self.select(
            ["Arch: arm", "Board: arm", "Size: M"], files, len(files)
        )
        self.assertEqual(family, "arm-stm32f4")
        self.assertEqual(selected, ["arm-stm32f4-1", "arm-stm32f4-2"])

    def test_arm_gd32_family_narrows(self):
        files = ["arch/arm/src/gd32f4/gd32_irq.c"]
        selected, family = self.select(
            ["Arch: arm", "Board: arm", "Size: M"], files, len(files)
        )
        self.assertEqual(family, "arm-gd32-rtl")
        self.assertEqual(selected, ["arm-gd32-rtl"])

    def test_arm_family_multiple_families_bails(self):
        files = ["arch/arm/src/stm32f4/stm32_irq.c", "arch/arm/src/sam34/sam_irq.c"]
        selected, family = self.select(
            ["Arch: arm", "Board: arm", "Size: M"], files, len(files)
        )
        self.assertIsNone(family)
        self.assertEqual(selected, arm_boards())

    def test_arm_family_incomplete_file_list_bails(self):
        files = ["arch/arm/src/stm32f4/stm32_irq.c"]
        selected, family = self.select(["Arch: arm", "Size: S"], files, 10)
        self.assertIsNone(family)
        self.assertEqual(selected, arm_boards())

    def test_arch_and_board_mismatch_builds_all(self):
        selected, _ = self.select(["Arch: risc-v", "Board: arm", "Size: S"])
        self.assertEqual(selected, BOARDS)

    def test_extra_area_label_builds_all(self):
        selected, _ = self.select(["Arch: arm", "Size: S", "Area: Drivers"])
        self.assertEqual(selected, BOARDS)

    def test_documentation_area_is_ignored(self):
        selected, _ = self.select(
            ["Arch: simulator", "Size: XS", "Area: Documentation"]
        )
        self.assertEqual(selected, ["sim-01", "sim-02", "sim-03"])

    def test_x86_maps_to_other(self):
        selected, _ = self.select(["Arch: x86", "Size: XS"])
        self.assertEqual(selected, ["other"])

    def test_missing_size_builds_all(self):
        selected, _ = self.select(["Arch: arm"])
        self.assertEqual(selected, BOARDS)


class ReduceTest(unittest.TestCase):
    def args(self, external=True, base="master", reduce_default=False):
        return SimpleNamespace(
            external_pr=external, base_ref=base, reduce_default=reduce_default
        )

    def test_label_and_success(self):
        self.assertEqual(
            reduce_boards(BOARDS, ["CI: fork"], self.args(), "success"),
            list(CORE_BOARDS),
        )

    def test_label_without_success(self):
        self.assertIsNone(reduce_boards(BOARDS, ["CI: fork"], self.args(), "failure"))

    def test_label_without_check(self):
        self.assertIsNone(reduce_boards(BOARDS, ["CI: fork"], self.args(), ""))

    def test_full_label_wins(self):
        self.assertIsNone(
            reduce_boards(BOARDS, ["CI: fork", "CI: full"], self.args(), "success")
        )

    def test_same_repository_is_not_reduced(self):
        self.assertIsNone(
            reduce_boards(BOARDS, ["CI: fork"], self.args(external=False), "success")
        )

    def test_release_branch_is_not_reduced(self):
        self.assertIsNone(
            reduce_boards(
                BOARDS, ["CI: fork"], self.args(base="releases/12.0"), "success"
            )
        )

    def test_default_reduction(self):
        self.assertEqual(
            reduce_boards(BOARDS, [], self.args(reduce_default=True), "success"),
            list(CORE_BOARDS),
        )


class FilesTest(unittest.TestCase):
    def test_docs_only(self):
        self.assertEqual(
            select_from_files(BOARDS, ["Documentation/testing/nuttx-ci.rst"]),
            ([], "only ignored files"),
        )

    def test_core_file_builds_all(self):
        self.assertEqual(
            select_from_files(BOARDS, ["libs/libc/stdio/lib_printf.c"]),
            (BOARDS, "core files changed"),
        )

    def test_riscv_path(self):
        selected, _ = select_from_files(BOARDS, ["arch/risc-v/src/rv32m1/rv32m1_irq.c"])
        self.assertEqual(selected, riscv_boards())

    def test_stm32f4_board_path(self):
        selected, _ = select_from_files(
            BOARDS, ["boards/arm/stm32f4/nucleo-h743zi/src/stm32_boot.c"]
        )
        self.assertEqual(selected, ["arm-stm32f4-1", "arm-stm32f4-2"])

    def test_gd32_board_path(self):
        selected, _ = select_from_files(
            BOARDS, ["boards/arm/gd32f4/gd32f450i-eval/src/gd32_boot.c"]
        )
        self.assertEqual(selected, ["arm-gd32-rtl"])

    def test_arm_common_path(self):
        selected, _ = select_from_files(BOARDS, ["arch/arm/src/common/arm_doirq.c"])
        self.assertEqual(selected, arm_boards())

    def test_testlist_path(self):
        self.assertEqual(
            select_from_files(BOARDS, ["tools/ci/testlist/sim-02.dat"]),
            (["sim-02"], "matched sim-02"),
        )

    def test_workflow_change_builds_all(self):
        self.assertEqual(
            select_from_files(BOARDS, [".github/workflows/fork-build.yml"]),
            (BOARDS, "core files changed"),
        )

    def test_empty_diff_skips(self):
        self.assertEqual(select_from_files(BOARDS, []), ([], "no changed files"))

    def test_union(self):
        selected, _ = select_from_files(
            BOARDS,
            [
                "arch/arm/src/stm32f4/stm32_irq.c",
                "arch/risc-v/src/rv32m1/rv32m1_irq.c",
            ],
        )
        self.assertEqual(
            selected,
            [
                "risc-v-01",
                "risc-v-02",
                "risc-v-03",
                "risc-v-04",
                "risc-v-05",
                "risc-v-06",
                "arm-stm32f4-1",
                "arm-stm32f4-2",
            ],
        )

    def test_unknown_top_level(self):
        self.assertEqual(
            select_from_files(BOARDS, ["LICENSE"]), (BOARDS, "top-level files changed")
        )

    def test_match_boards_prefix(self):
        self.assertEqual(
            match_boards(BOARDS, ["arm-stm32"]),
            [
                "arm-stm32f4-1",
                "arm-stm32f4-2",
                "arm-stm32f0-f3",
                "arm-stm32h7",
                "arm-stm32l-u-g",
                "arm-stm32-other",
            ],
        )


class CommandLineTest(unittest.TestCase):
    def run_main(self, argv):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            self.assertEqual(main(argv), 0)
        return json.loads(out.getvalue()), err.getvalue()

    def test_macos_skips_all(self):
        result, _ = self.run_main(
            ["--mode", "labels", "--os", "macOS", "--boards", json.dumps(BOARDS)]
        )
        self.assertEqual(result["skip_all_builds"], "1")
        self.assertEqual(json.loads(result["selected_builds"]), [])

    def test_force_boards(self):
        result, _ = self.run_main(
            [
                "--mode",
                "files",
                "--boards",
                json.dumps(BOARDS),
                "--force-boards",
                "sim-01,unknown",
            ]
        )
        self.assertEqual(json.loads(result["selected_builds"]), ["sim-01"])

    def test_full(self):
        result, _ = self.run_main(
            ["--mode", "files", "--boards", json.dumps(BOARDS), "--full"]
        )
        self.assertEqual(json.loads(result["selected_builds"]), BOARDS)

    def test_github_output(self):
        with tempfile.NamedTemporaryFile("r+", delete=False) as stream:
            path = stream.name
        try:
            old = os.environ.get("GITHUB_OUTPUT")
            os.environ["GITHUB_OUTPUT"] = path
            self.run_main(
                [
                    "--mode",
                    "files",
                    "--boards",
                    json.dumps(BOARDS),
                    "--changed-files-file",
                    os.devnull,
                    "--github-output",
                ]
            )
            if old is None:
                del os.environ["GITHUB_OUTPUT"]
            else:
                os.environ["GITHUB_OUTPUT"] = old
            with open(path, encoding="utf-8") as stream:
                text = stream.read()
            self.assertIn("skip_all_builds=1", text)
            self.assertIn("selected_builds=[]", text)
        finally:
            os.unlink(path)


if __name__ == "__main__":
    unittest.main()
