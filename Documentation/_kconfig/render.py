#!/usr/bin/env python3
##############################################################################
# Documentation/_kconfig/render.py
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
##############################################################################

"""Generate grouped reStructuredText documentation from NuttX Kconfig files."""

import argparse
import collections
import os
import sys
import tempfile

try:
    import kconfiglib
except ImportError:
    print(
        "ERROR: render.py requires kconfiglib (pip install kconfiglib)",
        file=sys.stderr,
    )
    sys.exit(1)


def group_key_for_node(node):
    """Return (slug, title) for grouping a Kconfig node by directory."""
    filename = node.filename.replace("\\", "/")
    parts = filename.split("/")

    if len(parts) <= 1:
        return ("core", "Core Configuration")

    if parts[0] == "arch" and len(parts) >= 4 and parts[2] == "src":
        group = "/".join(parts[:4])
    elif len(parts) >= 3:
        group = "/".join(parts[:2])
    else:
        group = parts[0]

    slug = group.replace("/", "_").replace("-", "_")
    return (slug, group)


def escape_rst(text):
    """Escape characters that trigger RST inline markup warnings."""
    return (
        text.replace("\\", "\\\\")
        .replace("`", "\\`")
        .replace("*", "\\*")
        .replace("_", "\\_")
        .replace("|", "\\|")
    )


def menu_path_str(node):
    """Return human-readable menu path from Top to node's parent."""
    path = []
    cur = node.parent
    while cur is not None and cur is not node.kconfig.top_node:
        if cur.prompt:
            path.append(escape_rst(cur.prompt[0]))
        cur = cur.parent
    path.reverse()
    return " -> ".join(["(Top)"] + path)


def rst_expr(expr):
    """Format a kconfiglib expression with :option: links for symbols."""

    def fmt_sc(sc):
        if isinstance(sc, kconfiglib.Symbol) and sc.nodes:
            return f":option:`CONFIG_{sc.name}`"
        return escape_rst(kconfiglib.standard_sc_expr_str(sc))

    return kconfiglib.expr_str(expr, fmt_sc)


def render_symbol(sym):
    """Render a single Kconfig Symbol as reStructuredText."""
    lines = []
    lines.append(f".. option:: CONFIG_{sym.name}")
    lines.append("")

    prompts = []
    for node in sym.nodes:
        if node.prompt and node.prompt[0]:
            prompts.append(node.prompt[0])
    if prompts:
        lines.append(f"   **{escape_rst(prompts[0])}**")
    else:
        lines.append("   *Not User Assignable*")
    lines.append("")

    lines.append(f"   :Type: ``{kconfiglib.TYPE_TO_STR[sym.type]}``")

    if sym.direct_dep is not sym.kconfig.y:
        lines.append(f"   :Depends on: {rst_expr(sym.direct_dep)}")

    if sym.orig_defaults:
        defs = []
        for val, cond in sym.orig_defaults:
            s = rst_expr(val)
            if cond is not sym.kconfig.y:
                s += f" if {rst_expr(cond)}"
            defs.append(s)
        lines.append(f"   :Defaults: {'; '.join(defs)}")

    if sym.orig_selects:
        sels = []
        for sel, cond in sym.orig_selects:
            s = f":option:`CONFIG_{sel.name}`" if sel.nodes else escape_rst(sel.name)
            if cond is not sym.kconfig.y:
                s += f" if {rst_expr(cond)}"
            sels.append(s)
        lines.append(f"   :Selects: {', '.join(sels)}")

    if sym.orig_implies:
        imps = []
        for imp, cond in sym.orig_implies:
            s = f":option:`CONFIG_{imp.name}`" if imp.nodes else escape_rst(imp.name)
            if cond is not sym.kconfig.y:
                s += f" if {rst_expr(cond)}"
            imps.append(s)
        lines.append(f"   :Implies: {', '.join(imps)}")

    locs = [f"``{n.filename}:{n.linenr}``" for n in sym.nodes]
    lines.append(f"   :Defined at: {', '.join(locs)}")

    if sym.nodes:
        lines.append(f"   :Menu path: {menu_path_str(sym.nodes[0])}")

    lines.append("")

    for node in sym.nodes:
        if node.help:
            lines.append("   .. code-block:: none")
            lines.append("")
            for hline in node.help.rstrip().splitlines():
                lines.append(f"      {hline}" if hline else "")
            lines.append("")
            break

    return "\n".join(lines)


def write_group_page(out_dir, slug, title, syms):
    """Write a grouped .rst page for a list of symbols."""
    heading = f"Kconfig: {title}"
    out = [
        ":nosearch:",
        "",
        heading,
        "=" * len(heading),
        "",
        (f"Configuration options defined under ``{title}`` " f"({len(syms)} symbols)."),
        "",
    ]

    for sym in sorted(syms, key=lambda s: s.name):
        out.append(render_symbol(sym))

    path = os.path.join(out_dir, f"{slug}.rst")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(out))


def write_index_page(out_dir, groups, total_syms):
    """Write Documentation/kconfig/index.rst."""
    out = [
        ".. _configuration_options:",
        "",
        "Configuration Options",
        "=====================",
        "",
        "NuttX uses ``Kconfig`` files to describe build-time configuration",
        f"options ({total_syms} symbols across {len(groups)} subsystems).",
        "Use the search bar or browse by subsystem below.",
        "",
        ".. toctree::",
        "   :maxdepth: 1",
        "",
    ]

    for slug, title, _ in sorted(groups, key=lambda g: g[1]):
        out.append(f"   {title} <{slug}>")

    out.append("")
    path = os.path.join(out_dir, "index.rst")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(out))


def parse_kconfig(topdir):
    """Parse root Kconfig using temporary dummy dirs so the repo stays clean."""
    with tempfile.TemporaryDirectory() as tmp:
        for sub in ("arch/dummy", "boards/dummy", "drivers/platform"):
            d = os.path.join(tmp, sub)
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, "Kconfig"), "w", encoding="utf-8"):
                pass

        apps = os.path.join(tmp, "apps")
        os.makedirs(apps, exist_ok=True)
        with open(os.path.join(apps, "Kconfig"), "w", encoding="utf-8"):
            pass

        ext = os.path.join(tmp, "ext")
        os.makedirs(ext, exist_ok=True)
        with open(os.path.join(ext, "Kconfig"), "w", encoding="utf-8"):
            pass

        old_cwd = os.getcwd()
        os.chdir(topdir)
        try:
            os.environ["TOPDIR"] = topdir
            os.environ["BINDIR"] = tmp
            os.environ["APPSDIR"] = apps
            os.environ["APPSBINDIR"] = apps
            os.environ["EXTERNALDIR"] = ext
            os.environ["srctree"] = topdir
            return kconfiglib.Kconfig("Kconfig", warn=False)
        finally:
            os.chdir(old_cwd)


def main():
    parser = argparse.ArgumentParser(
        description="Generate Sphinx Kconfig reference documentation."
    )
    parser.add_argument(
        "-o",
        "--outdir",
        default=None,
        help="Output directory for generated .rst files",
    )
    parser.add_argument(
        "--report-missing",
        action="store_true",
        help="Print prompted CONFIG symbols missing help text to stderr",
    )
    args = parser.parse_args()

    topdir = os.path.realpath(os.path.join(os.path.dirname(__file__), "..", ".."))
    out_dir = args.outdir or os.path.join(topdir, "Documentation", "kconfig")
    os.makedirs(out_dir, exist_ok=True)

    # Remove stale generated .rst files before regenerating.
    for entry in os.listdir(out_dir):
        if entry.endswith(".rst"):
            os.remove(os.path.join(out_dir, entry))

    kconf = parse_kconfig(topdir)

    grouped = collections.defaultdict(list)
    titles = {}
    missing_help = []

    for sym in kconf.unique_defined_syms:
        if not sym.nodes:
            continue

        has_prompt = any(n.prompt for n in sym.nodes)
        has_help = any(n.help for n in sym.nodes)
        if args.report_missing and has_prompt and not has_help:
            missing_help.append(sym.name)

        slug, title = group_key_for_node(sym.nodes[0])
        grouped[slug].append(sym)
        titles[slug] = title

    groups = [(slug, titles[slug], syms) for slug, syms in grouped.items()]
    for slug, title, syms in groups:
        write_group_page(out_dir, slug, title, syms)

    write_index_page(out_dir, groups, len(kconf.unique_defined_syms))

    if args.report_missing and missing_help:
        print(
            "Prompted CONFIG symbols without help text " f"({len(missing_help)}):",
            file=sys.stderr,
        )
        for name in sorted(missing_help):
            print(f"  CONFIG_{name}", file=sys.stderr)


if __name__ == "__main__":
    main()
