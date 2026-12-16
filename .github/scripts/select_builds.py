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
"""Select the NuttX CI build categories for a change.

Upstream CI selects categories from pull request labels (the Arch
workflow). Fork CI selects them from the files changed against the base
branch. Both modes share the category list and the ARM chip family map
so they cannot drift apart.

Run with --help for the inputs. The JSON result goes to stdout; with
--github-output the Arch workflow outputs are appended to GITHUB_OUTPUT.

The nuttx and nuttx-apps copies of this script must stay identical.
"""

import argparse
import json
import os
import re
import sys

# Chip directory -> testlist category family. Keep in sync with the
# categories listed in build.yml.
CHIP_TO_FAMILY = {
    "stm32f4": "arm-stm32f4",
    "stm32f0": "arm-stm32f0-f3",
    "stm32f1": "arm-stm32f0-f3",
    "stm32f2": "arm-stm32f0-f3",
    "stm32f3": "arm-stm32f0-f3",
    "stm32h7": "arm-stm32h7",
    "stm32f7": "arm-stm32-other",
    "stm32h5": "arm-stm32-other",
    "stm32c0": "arm-stm32-other",
    "stm32c5": "arm-stm32-other",
    "stm32n6": "arm-stm32-other",
    "stm32l0": "arm-stm32l-u-g",
    "stm32l1": "arm-stm32l-u-g",
    "stm32l4": "arm-stm32l-u-g",
    "stm32l5": "arm-stm32l-u-g",
    "stm32u0": "arm-stm32l-u-g",
    "stm32u3": "arm-stm32l-u-g",
    "stm32u5": "arm-stm32l-u-g",
    "stm32g0": "arm-stm32l-u-g",
    "stm32g4": "arm-stm32l-u-g",
    "stm32wb": "arm-stm32l-u-g",
    "stm32wl5": "arm-stm32l-u-g",
    "rp2040": "arm-rp2xxx",
    "rp23xx": "arm-rp2xxx",
    "imxrt": "arm-imx",
    "imx6": "arm-imx",
    "imx9": "arm-imx",
    "mx8mp": "arm-imx",
    "lpc17xx_40xx": "arm-nxp",
    "lpc214x": "arm-nxp",
    "lpc2378": "arm-nxp",
    "lpc31xx": "arm-nxp",
    "lpc43xx": "arm-nxp",
    "lpc54xx": "arm-nxp",
    "kinetis": "arm-nxp",
    "kl": "arm-nxp",
    "s32k1xx": "arm-nxp",
    "s32k3xx": "arm-nxp",
    "lc823450": "arm-nxp",
    "nrf52": "arm-nrf",
    "nrf53": "arm-nrf",
    "nrf54l": "arm-nrf",
    "nrf91": "arm-nrf",
    "sam34": "arm-sam",
    "sama5": "arm-sam",
    "samd2l2": "arm-sam",
    "samd5e5": "arm-sam",
    "samv7": "arm-sam",
    "tiva": "arm-ti",
    "cxd56xx": "arm-ti",
    "rm57": "arm-ti",
    "tms570": "arm-ti",
    "gd32f4": "arm-gd32-rtl",
    "gd32h7": "arm-gd32-rtl",
    "rtl8720f": "arm-gd32-rtl",
    "rtl8721dx": "arm-gd32-rtl",
    "rtl8721f": "arm-gd32-rtl",
    "rtl8730e": "arm-gd32-rtl",
}

COMMON_ARM_DIRS = {
    "common",
    "arm",
    "armv6-m",
    "armv7-a",
    "armv7-m",
    "armv7-r",
    "armv8-m",
    "armv8-r",
    "cmake",
}

# Architecture directory -> testlist category prefix.
ARCH_PREFIXES = {
    "arm": "arm-",
    "arm64": "arm64-",
    "risc-v": "risc-v-",
    "sim": "sim-",
    "x86": "other",
    "x86_64": "x86_64-",
    "xtensa": "xtensa-",
    "tricore": "tricore-",
    "rh850": "rh850-",
}

# Changes here affect every configuration.
CORE_PREFIXES = (
    "audio/",
    "binfmt/",
    "cmake/",
    "crypto/",
    "drivers/",
    "fs/",
    "graphics/",
    "include/",
    "libs/",
    "mm/",
    "net/",
    "openamp/",
    "sched/",
    "syscall/",
    "tools/",
    "video/",
    "wireless/",
)

IGNORE_PREFIXES = (
    ".github/ISSUE_TEMPLATE/",
    "Documentation/",
)

IGNORE_SUFFIXES = (".md", ".rst", ".png", ".jpg", ".svg")

# Kept in upstream CI when a maintainer gates a PR on its fork result.
CORE_BOARDS = ("sim-01", "sim-02", "sim-03")

REDUCE_LABEL = "CI: fork"
FULL_LABEL = "CI: full"

# Label values in the order the Arch workflow has always checked them.
LABEL_KEYS = (
    ("arm64", "arm64"),
    ("arm", "arm"),
    ("risc-v", "risc-v"),
    ("simulator", "simulator"),
    ("x86_64", "x86_64"),
    ("x86", "x86"),
    ("xtensa", "xtensa"),
    ("tricore", "tricore"),
    ("rh850", "rh850"),
)


def log(message):
    print(message, file=sys.stderr)


def load_boards(text):
    """Accept a JSON array or a comma separated list."""
    text = (text or "").strip()
    if not text:
        return []
    try:
        value = json.loads(text)
    except json.JSONDecodeError:
        value = [item.strip() for item in text.split(",") if item.strip()]
    if isinstance(value, str):
        value = [value]
    return [str(item) for item in value]


def read_lines(path):
    if not path or not os.path.exists(path):
        return []
    with open(path, encoding="utf-8", errors="replace") as stream:
        return [line.strip() for line in stream if line.strip()]


def label_value(labels, prefix):
    for key, name in LABEL_KEYS:
        needle = prefix + name
        if any(needle in label for label in labels):
            return key
    return None


def arm_family_from_labels(files, total_changed):
    """The historical Arch narrowing. Keep the bail-out behavior."""
    if total_changed <= 0 or len(files) < total_changed or total_changed > 100:
        return None
    code_files = [
        path
        for path in files
        if not (
            path.startswith("Documentation/")
            or path.startswith(".github/")
            or path.endswith(".md")
            or path.endswith(".rst")
        )
    ]
    if not code_files:
        return None
    families = set()
    for path in code_files:
        if path.startswith("arch/arm/src/common/stm32/") or path.startswith(
            "boards/arm/common/stm32/"
        ):
            families.add("arm-stm32")
            continue
        match = re.match(r"^arch/arm/src/([^/]+)/", path) or re.match(
            r"^boards/arm/([^/]+)/", path
        )
        if not match:
            return None
        chip = match.group(1)
        if chip in COMMON_ARM_DIRS or chip not in CHIP_TO_FAMILY:
            return None
        families.add(CHIP_TO_FAMILY[chip])
        if len(families) > 1 and not all(
            family.startswith("arm-stm32") for family in families
        ):
            return None
    if len(families) == 1:
        return next(iter(families))
    if families and all(family.startswith("arm-stm32") for family in families):
        return "arm-stm32"
    return None


def arm_prefixes_from_files(files):
    """Return category prefixes for the ARM files in the change."""
    prefixes = set()
    for path in files:
        parts = path.split("/")
        if parts[0] == "arch" and len(parts) > 2 and parts[1] == "arm":
            if parts[2] != "src":
                return {"arm-"}
            chip = parts[3] if len(parts) > 3 else ""
            if chip == "common" and len(parts) > 4 and parts[4] == "stm32":
                prefixes.add("arm-stm32")
                continue
        elif parts[0] == "boards" and len(parts) > 2 and parts[1] == "arm":
            chip = parts[2]
            if chip == "common" and len(parts) > 3 and parts[3] == "stm32":
                prefixes.add("arm-stm32")
                continue
        else:
            return {"arm-"}
        if not chip or chip in COMMON_ARM_DIRS:
            return {"arm-"}
        family = CHIP_TO_FAMILY.get(chip)
        if family is None:
            return {"arm-"}
        prefixes.add(family)
    return prefixes or {"arm-"}


def match_boards(boards, prefixes):
    return [board for board in boards if any(board.startswith(p) for p in prefixes)]


def select_from_labels(boards, labels, files, total_changed):
    labels = [label for label in labels if label != "Area: Documentation"]
    has_size = any(label.startswith("Size: ") for label in labels)
    has_arch = any(label.startswith("Arch: ") for label in labels)
    has_board = any(label.startswith("Board: ") for label in labels)
    arch = label_value(labels, "Arch: ")
    board = label_value(labels, "Board: ")

    arm_family = None
    if arch == "arm" or board == "arm":
        arm_family = arm_family_from_labels(files, total_changed)

    simple = has_size and (
        (len(labels) == 2 and has_arch)
        or (len(labels) == 2 and has_board)
        or (len(labels) == 3 and has_arch and has_board and arch == board)
    )
    if not simple:
        return list(boards), arm_family

    key = arch or board
    selected = []
    for item in boards:
        keep = True
        if key == "arm":
            keep = arm_family in item if arm_family else "arm-" in item
        elif key == "arm64":
            keep = "arm64-" in item
        elif key == "risc-v":
            keep = "risc-v-" in item
        elif key == "simulator":
            keep = "sim-" in item
        elif key == "x86":
            keep = item == "other"
        elif key == "x86_64":
            keep = "x86_64-" in item
        elif key == "xtensa":
            keep = "xtensa-" in item
        elif key == "tricore":
            keep = "tricore-" in item
        elif key == "rh850":
            keep = "rh850-" in item
        if keep:
            selected.append(item)
    return selected, arm_family


def select_from_files(boards, files):
    """Select categories from changed files. Empty means nothing to build."""
    if not files:
        return [], "no changed files"

    prefixes = set()
    for path in files:
        if path.startswith(IGNORE_PREFIXES) or path.endswith(IGNORE_SUFFIXES):
            continue
        if path.startswith("tools/ci/testlist/") and path.endswith(".dat"):
            prefixes.add(os.path.basename(path)[: -len(".dat")])
            continue
        if path.startswith("arch/") or path.startswith("boards/"):
            parts = path.split("/")
            arch = parts[1] if len(parts) > 1 else ""
            if arch == "arm":
                prefixes.update(arm_prefixes_from_files([path]))
            else:
                prefixes.add(ARCH_PREFIXES.get(arch, "other"))
            continue
        if path.startswith(CORE_PREFIXES) or path.startswith(".github/"):
            return list(boards), "core files changed"
        if "/" not in path:
            # Kconfig, Makefile, CMakeLists.txt and friends.
            return list(boards), "top-level files changed"
        return list(boards), "unknown path %s" % path

    selected = match_boards(boards, prefixes)
    reason = (
        "matched %s" % ", ".join(sorted(prefixes)) if prefixes else "only ignored files"
    )
    return selected, reason


def reduce_boards(boards, labels, args, fork_check):
    if not args.external_pr or args.base_ref != "master":
        return None
    if FULL_LABEL in labels:
        return None
    if REDUCE_LABEL not in labels and not args.reduce_default:
        return None
    if fork_check != "success":
        log("Fork reduction requested but the fork check is not successful.")
        return None
    return [board for board in CORE_BOARDS if board in boards]


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("labels", "files"), required=True)
    parser.add_argument("--boards", required=True, help="JSON array or comma list")
    parser.add_argument("--os", default="Linux")
    parser.add_argument("--labels-file")
    parser.add_argument("--changed-files-file")
    parser.add_argument("--total-changed", type=int, default=-1)
    parser.add_argument("--external-pr", action="store_true")
    parser.add_argument("--base-ref", default="")
    parser.add_argument("--fork-check", default="", help="Conclusion of the fork check")
    parser.add_argument("--reduce-default", action="store_true")
    parser.add_argument("--force-boards", default="")
    parser.add_argument("--full", action="store_true")
    parser.add_argument("--github-output", action="store_true")
    parser.add_argument("--summary-file")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    boards = load_boards(args.boards)
    labels = read_lines(args.labels_file)
    files = read_lines(args.changed_files_file)

    if args.os == "macOS":
        selected, reason, skipped = [], "macOS builds are skipped upstream", True
    elif args.mode == "labels":
        selected, arm_family = select_from_labels(
            boards, labels, files, args.total_changed
        )
        reason = "labels: %s" % ", ".join(labels) if labels else "no PR labels"
        if arm_family:
            reason += " (arm family %s)" % arm_family
        reduced = reduce_boards(boards, labels, args, args.fork_check)
        if reduced is not None:
            selected = reduced
            reason += " (gated fork CI)"
        skipped = not selected
    else:
        if args.force_boards:
            forced = load_boards(args.force_boards)
            selected = [board for board in boards if board in forced]
            reason = "requested boards"
        elif args.full:
            selected = list(boards)
            reason = "full matrix requested"
        else:
            selected, reason = select_from_files(boards, files)
        skipped = not selected

    result = {
        "skip_all_builds": "1" if skipped else "0",
        "selected_builds": json.dumps(selected),
    }
    print(json.dumps(result))
    log("Selected %d/%d categories: %s" % (len(selected), len(boards), reason))

    if args.github_output:
        output = os.environ.get("GITHUB_OUTPUT")
        if output:
            with open(output, "a", encoding="utf-8") as stream:
                stream.write("skip_all_builds=%s\n" % result["skip_all_builds"])
                stream.write("selected_builds=%s\n" % result["selected_builds"])

    if args.summary_file:
        lines = [
            "### Build selection",
            "",
            "- Mode: `%s`" % args.mode,
            "- Categories: %d of %d" % (len(selected), len(boards)),
            "- Reason: %s" % reason,
            "- Selected: %s" % (", ".join("`%s`" % b for b in selected) or "none"),
        ]
        with open(args.summary_file, "a", encoding="utf-8") as stream:
            stream.write("\n".join(lines) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
