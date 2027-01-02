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
"""Measure fork CI adoption and agreement with upstream CI.

Reads pull requests updated in the last --days days and compares the
informational fork check with the upstream Build workflow run on the same
head SHA. Needs a GITHUB_TOKEN with actions, checks, contents and
pull-requests read access (gh api reads GH_TOKEN).

The report is a Markdown table on stdout. --json-output also writes the
raw counters.
"""

import argparse
import json
import os
import subprocess
import sys
from datetime import datetime, timedelta, timezone

MISSING = "missing"


def gh(*args):
    result = subprocess.run(["gh", *args], check=True, capture_output=True, text=True)
    return result.stdout


def api(repo, path, params=(), jq=None):
    # -X GET: gh api defaults to POST once -f parameters are given.
    args = ["api", "-X", "GET", "repos/%s/%s" % (repo, path)]
    for name, value in params:
        args += ["-f", "%s=%s" % (name, value)]
    if jq:
        args += ["--jq", jq]
    return gh(*args)


def list_pulls(repo, days, limit):
    cutoff = datetime.now(timezone.utc) - timedelta(days=days)
    rows = api(
        repo,
        "pulls",
        (
            ("state", "all"),
            ("sort", "updated"),
            ("direction", "desc"),
            ("per_page", "100"),
        ),
        jq=".[] | [.number, .head.sha, .base.ref, .updated_at, .state] | @tsv",
    )
    pulls = []
    for line in rows.splitlines():
        number, sha, base, updated, state = line.split("\t")
        when = datetime.fromisoformat(updated.replace("Z", "+00:00"))
        if when < cutoff:
            return pulls
        pulls.append(
            {
                "number": int(number),
                "sha": sha,
                "base": base,
                "updated": updated,
                "state": state,
            }
        )
        if len(pulls) >= limit:
            return pulls
    return pulls


def fork_conclusion(repo, sha, check_name):
    value = api(
        repo,
        "commits/%s/check-runs" % sha,
        (("check_name", check_name), ("filter", "latest"), ("per_page", "1")),
        jq='.check_runs[0].conclusion // ""',
    ).strip()
    return value or MISSING


def upstream_conclusion(repo, sha, workflow):
    value = api(
        repo,
        "actions/runs",
        (("head_sha", sha), ("per_page", "100")),
        jq="[.workflow_runs[] | select(.name == %s)] | "
        'sort_by(.run_started_at) | last | .conclusion // ""' % json.dumps(workflow),
    ).strip()
    return value or MISSING


def measure(repo, days, limit, check_name, workflow):
    counters = {
        "pull_requests": 0,
        "fork_present": 0,
        "fork_success": 0,
        "upstream_success": 0,
        "both_success": 0,
        "both_failed": 0,
        "fork_green_upstream_red": 0,
        "fork_red_upstream_green": 0,
        "no_fork": 0,
        "no_upstream": 0,
    }
    mismatches = []
    for pull in list_pulls(repo, days, limit):
        counters["pull_requests"] += 1
        fork = fork_conclusion(repo, pull["sha"], check_name)
        upstream = upstream_conclusion(repo, pull["sha"], workflow)
        pull["fork"] = fork
        pull["upstream"] = upstream
        if fork == MISSING:
            counters["no_fork"] += 1
        else:
            counters["fork_present"] += 1
        if fork == "success":
            counters["fork_success"] += 1
        if upstream == "success":
            counters["upstream_success"] += 1
        if fork == MISSING or upstream == MISSING:
            if upstream == MISSING:
                counters["no_upstream"] += 1
        elif fork == "success" and upstream == "success":
            counters["both_success"] += 1
        elif fork != "success" and upstream != "success":
            counters["both_failed"] += 1
        elif fork == "success":
            counters["fork_green_upstream_red"] += 1
            mismatches.append((pull["number"], fork, upstream))
        else:
            counters["fork_red_upstream_green"] += 1
            mismatches.append((pull["number"], fork, upstream))
    return counters, mismatches


def report(repo, days, counters, mismatches):
    rows = [
        ("Pull requests considered", counters["pull_requests"]),
        ("With a fork check", counters["fork_present"]),
        ("Fork check success", counters["fork_success"]),
        ("Upstream Build success", counters["upstream_success"]),
        ("Both success", counters["both_success"]),
        ("Both failed", counters["both_failed"]),
        ("Fork green, upstream red", counters["fork_green_upstream_red"]),
        ("Fork red, upstream green", counters["fork_red_upstream_green"]),
        ("No fork check", counters["no_fork"]),
        ("No upstream Build run", counters["no_upstream"]),
    ]
    lines = [
        "### Fork CI metrics: %s (last %d days)" % (repo, days),
        "",
        "| Metric | Count |",
        "| --- | --- |",
    ]
    lines += ["| %s | %d |" % row for row in rows]
    lines += ["", "Mismatches:"]
    if mismatches:
        lines += ["- #%d: fork `%s`, upstream `%s`" % item for item in mismatches]
    else:
        lines.append("- none")
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--repo", default=os.environ.get("GITHUB_REPOSITORY", "apache/nuttx")
    )
    parser.add_argument("--days", type=int, default=30)
    parser.add_argument("--limit", type=int, default=300)
    parser.add_argument("--check-name", default="Build (fork)")
    parser.add_argument("--workflow", default="Build")
    parser.add_argument("--json-output")
    args = parser.parse_args(argv)

    try:
        counters, mismatches = measure(
            args.repo, args.days, args.limit, args.check_name, args.workflow
        )
    except subprocess.CalledProcessError as error:
        print(error.stderr or error, file=sys.stderr)
        return 1

    text = report(args.repo, args.days, counters, mismatches)
    sys.stdout.write(text)
    if args.json_output:
        with open(args.json_output, "w", encoding="utf-8") as stream:
            json.dump(
                {
                    "repo": args.repo,
                    "days": args.days,
                    "counters": counters,
                    "mismatches": mismatches,
                },
                stream,
                indent=2,
            )
    return 0


if __name__ == "__main__":
    sys.exit(main())
