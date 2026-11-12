#!/usr/bin/env python3
"""Claim rows and record status/links in the fs community sync bitable.

Select values are checked against the table's options before writing and
every written field is read back.  Rows claimed by someone else are left
alone unless --force is given.  Notes are appended, never replaced.
"""

import argparse
import datetime
import json
import os
import re
import subprocess
import sys
import tempfile
import time

APP = "AN8pbgMeua2ZMxsZuj4ccc7Tnhf"
TABLES = {
    "up-nuttx": dict(
        id="tblySl1xFFU7Mdno",
        sha="commit",
        title="标题",
        owner="认领人",
        note="判定备注",
        repo="apache/nuttx",
    ),
    "up-apps": dict(
        id="tblzBp6c5a72kKEh",
        sha="commit",
        title="标题",
        owner="认领人",
        note="判定备注",
        repo="apache/nuttx-apps",
    ),
    "down": dict(
        id="tblmcA13uVMdtjWc",
        sha="社区SHA",
        title="提交标题",
        owner="负责人",
        note="备注",
    ),
}
UP = ("up-nuttx", "up-apps")
ALL = UP + ("down",)
VERDICT_PROGRESS = {
    "待 upstream": "未处理",
    "拆分/改写中": "处理中",
    "社区已有实现": "已处理",
    "无需 upstream": "已处理",
}

_records = {}
_me = None


def feishu(*args):
    last = ""
    for attempt in range(4):
        p = subprocess.run(["feishu", *args], capture_output=True, text=True)
        try:
            d = json.loads(p.stdout)
            if not (isinstance(d, dict) and "error" in d):
                return d
            last = str(d["error"])
        except ValueError:
            last = (p.stdout + p.stderr)[-300:]
        time.sleep(3 * (attempt + 1))
    sys.exit("feishu %s failed: %s" % (" ".join(args[:2]), last))


def text(v):
    if v is None:
        return ""
    if isinstance(v, str):
        return v
    if isinstance(v, list):
        return "".join(x.get("text", "") if isinstance(x, dict) else str(x) for x in v)
    if isinstance(v, dict):
        return v.get("link") or v.get("text") or ""
    return str(v)


def me():
    global _me
    if _me is None:
        d = feishu("user", "info")
        name = d.get("user", d).get("name")
        if not name:
            sys.exit("cannot read your name; run: feishu auth login")
        _me = "@" + name
    return _me


def records(t):
    if t not in _records:
        out, tok = [], None
        while True:
            a = ["bitable", "records", APP, TABLES[t]["id"], "--page-size", "500"]
            if tok:
                a += ["--page-token", tok]
            d = feishu(*a)
            out += d.get("items") or d.get("records") or []
            tok = d.get("page_token") if d.get("has_more") else None
            if not tok:
                break
        _records[t] = out
    return _records[t]


def rid(r):
    return r.get("record_id") or r.get("id")


def field(t, r, key):
    return text(r["fields"].get(TABLES[t][key])).strip()


def locate(sha, tables):
    if len(sha) < 7:
        sys.exit("%s: give at least 7 hex digits" % sha)
    hits = [
        (t, r) for t in tables for r in records(t) if field(t, r, "sha").startswith(sha)
    ]
    if len(hits) != 1:
        sys.exit("%s: %d rows match in %s" % (sha, len(hits), ", ".join(tables)))
    return hits[0]


def options(t):
    d = feishu("bitable", "fields", APP, TABLES[t]["id"])
    out = {}
    for f in d.get("items") or d.get("fields") or []:
        opts = (f.get("property") or {}).get("options")
        if opts:
            out[f["field_name"]] = {o["name"] for o in opts}
    return out


def note_line(t, r, note):
    old = field(t, r, "note")
    line = "[%s %s] %s" % (datetime.date.today().strftime("%m-%d"), me(), note)
    return old + ("\n" if old else "") + line


def guard(t, r, sha, force):
    owner = field(t, r, "owner")
    if owner and owner != me() and not force:
        sys.exit("%s is claimed by %s; ask them first or pass --force" % (sha, owner))


def write(t, updates, dry):
    opts = options(t)
    for _, f in updates:
        for k, v in f.items():
            if k in opts and isinstance(v, str) and v and v not in opts[k]:
                sys.exit(
                    "%s: '%s' is not an option (%s)"
                    % (k, v, ", ".join(sorted(opts[k])))
                )
    body = [{"id": i, "fields": f} for i, f in updates]
    if dry:
        print(json.dumps(body, ensure_ascii=False, indent=1))
        return
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as fp:
        json.dump(body, fp, ensure_ascii=False)
        path = fp.name
    try:
        feishu("bitable", "batch-update", APP, TABLES[t]["id"], "-f", path)
    finally:
        os.unlink(path)
    time.sleep(2)
    bad = 0
    for i, f in updates:
        got = feishu("bitable", "record", APP, TABLES[t]["id"], i)
        got = got.get("record", got)["fields"]
        for k, v in f.items():
            want = v["link"] if isinstance(v, dict) else v
            if text(got.get(k)).strip() != want.strip():
                bad += 1
                print(
                    "MISMATCH %s %s: want %r, got %r" % (i, k, want, text(got.get(k)))
                )
    print(
        "%s: %d row(s) written, %s"
        % (t, len(updates), "read back OK" if not bad else "%d field(s) differ" % bad)
    )
    if bad:
        sys.exit(1)


def apply(a, tables, build):
    groups = {}
    for sha in a.sha:
        t, r = locate(sha, [a.table] if a.table else tables)
        if a.table and a.table not in tables:
            sys.exit("%s does not apply to table %s" % (a.cmd, a.table))
        guard(t, r, sha, a.force)
        f = build(t, r)
        if getattr(a, "note", None):
            f[TABLES[t]["note"]] = note_line(t, r, a.note)
        groups.setdefault(t, []).append((rid(r), f))
    for t, u in groups.items():
        write(t, u, a.dry_run)


def cmd_whoami(a):
    print(me())


def cmd_show(a):
    for sha in a.sha:
        t, r = locate(sha, [a.table] if a.table else ALL)
        f = r["fields"]
        keys = (
            ["处理进度", "upstream判定", "PR链接", "社区PR（自动）", "工作项"]
            if t in UP
            else ["甄别结论", "下行分类", "第一目标优先级", "Gerrit链接"]
        )
        print("%s  %s  [%s]" % (field(t, r, "sha")[:12], field(t, r, "title"), t))
        print("  %s: %s" % (TABLES[t]["owner"], field(t, r, "owner") or "-"))
        for k in keys:
            print("  %s: %s" % (k, text(f.get(k)) or "-"))
        print("  %s: %s" % (TABLES[t]["note"], field(t, r, "note") or "-"))


def cmd_claim(a):
    def build(t, r):
        f = {TABLES[t]["owner"]: me()}
        if t in UP and text(r["fields"].get("处理进度")) in ("", "未处理"):
            f["处理进度"] = "处理中"
        return f

    apply(a, ALL, build)


def cmd_release(a):
    def build(t, r):
        f = {TABLES[t]["owner"]: ""}
        if (
            t in UP
            and text(r["fields"].get("处理进度")) == "处理中"
            and not text(r["fields"].get("PR链接"))
        ):
            f["处理进度"] = "未处理"
        return f

    apply(a, ALL, build)


PR_RE = r"https://github\.com/(apache/nuttx(?:-apps)?)/pull/(\d+)/?"


def gh_json(*args):
    p = subprocess.run(["gh", *args], capture_output=True, text=True)
    if p.returncode:
        sys.exit("gh %s failed: %s" % (" ".join(args[:3]), p.stderr.strip()[-300:]))
    return json.loads(p.stdout)


def read_summary(path):
    f = os.path.join(path, "summary.txt") if os.path.isdir(path) else path
    try:
        lines = [x.strip() for x in open(f).read().splitlines() if x.strip()]
    except OSError:
        sys.exit("%s: no test summary; run scripts/test-pr.sh first" % f)
    if not lines or lines[-1] != "RESULT: PASS":
        sys.exit(
            "%s: last line is not 'RESULT: PASS'. Code that has not "
            "passed the local tests must not be uploaded." % f
        )
    kv = {}
    for x in lines:
        k, _, v = x.partition(":")
        kv.setdefault(k.strip(), v.strip())
    return f, kv


def cmd_gate(a):
    f, kv = read_summary(a.test)
    p = subprocess.run(
        ["git", "-C", a.C, "rev-parse", a.rev], capture_output=True, text=True
    )
    if p.returncode:
        sys.exit("cannot resolve %s in %s" % (a.rev, a.C))
    head = p.stdout.strip()
    if kv.get("head") != head:
        sys.exit(
            "%s tested %s, but %s is %s: rerun test-pr.sh on the "
            "commits you are about to push" % (f, kv.get("head"), a.rev, head)
        )
    print("OK: %s passed local tests (%s)" % (head[:12], f))


def cmd_pr(a):
    m = re.fullmatch(PR_RE, a.url)
    if not m:
        sys.exit("--url must be https://github.com/apache/nuttx[-apps]/pull/N")
    if not a.note:
        sys.exit("--note with the before/after test result is required")
    pr = gh_json(
        "pr",
        "view",
        m.group(2),
        "--repo",
        m.group(1),
        "--json",
        "headRefOid,commits,isDraft",
    )
    f, kv = read_summary(a.test)
    target = "apps" if m.group(1).endswith("-apps") else "nuttx"
    if kv.get("target", "nuttx") != target:
        sys.exit(
            "%s tested %s, but the PR is in %s" % (f, kv.get("target"), m.group(1))
        )
    if kv.get("head") != pr["headRefOid"]:
        sys.exit(
            "%s tested %s, but the PR head is %s: rerun test-pr.sh on the "
            "pushed commits" % (f, kv.get("head"), pr["headRefOid"])
        )
    repo_dir = a.C or target
    p = subprocess.run(
        ["git", "-C", repo_dir, "config", "user.email"], capture_output=True, text=True
    )
    email = p.stdout.strip()
    if not email:
        sys.exit("cannot read git user.email in %s (use -C <repo dir>)" % repo_dir)
    mine = re.compile(r"^Signed-off-by: .*<%s>\s*$" % re.escape(email), re.M | re.I)
    for c in pr["commits"]:
        what = c["oid"][:12] + " " + c.get("messageHeadline", "")
        if not mine.search(c.get("messageBody", "")):
            sys.exit(
                "%s: no Signed-off-by of %s; whoever pushes signs every "
                "commit" % (what, email)
            )
    if pr.get("isDraft"):
        print(
            "note: PR is a draft; the team opens PRs ready for review "
            "(gh pr ready %s --repo %s)" % (m.group(2), m.group(1))
        )
    a.note = "%s（本地测试 PASS，head %s，%s）" % (a.note, kv["head"][:12], f)

    def build(t, r):
        if TABLES[t]["repo"] != m.group(1):
            sys.exit(
                "%s row belongs to %s, URL is %s" % (t, TABLES[t]["repo"], m.group(1))
            )
        link = {"link": a.url, "text": "%s#%s" % (m.group(1), m.group(2))}
        f = {
            "upstream判定": "PR review 中",
            "处理进度": "处理中",
            "PR链接": link,
            "社区PR（自动）": link,
        }
        if not field(t, r, "owner"):
            f[TABLES[t]["owner"]] = me()
        return f

    apply(a, UP, build)


def cmd_merged(a):
    def build(t, r):
        m = re.fullmatch(PR_RE, text(r["fields"].get("PR链接")).strip())
        if not m:
            sys.exit(
                "%s has no PR link; record it with 'pr' first" % field(t, r, "sha")[:12]
            )
        st = gh_json("pr", "view", m.group(2), "--repo", m.group(1), "--json", "state")[
            "state"
        ]
        if st != "MERGED":
            sys.exit("%s#%s is %s, not merged" % (m.group(1), m.group(2), st))
        return {"upstream判定": "PR 已合入", "处理进度": "已处理"}

    apply(a, UP, build)


FS_PATH = re.compile(r"^(fs/|include/nuttx/fs/|fsutils/|testing/fs/|nshlib/nsh_fs)")


def cmd_audit(a):
    reg = {}
    for t in UP:
        for r in records(t):
            u = text(r["fields"].get("PR链接")).strip().rstrip("/")
            if u:
                reg.setdefault(u, []).append((t, r))
    want = {"OPEN": "PR review 中", "MERGED": "PR 已合入"}
    total = bad = 0
    for repo in ("apache/nuttx", "apache/nuttx-apps"):
        prs = gh_json(
            "pr",
            "list",
            "--repo",
            repo,
            "--author",
            a.author,
            "--state",
            "all",
            "--limit",
            "300",
            "--json",
            "number,url,state,title,files,createdAt",
        )
        for p in prs:
            if a.since and p["createdAt"][:10] < a.since:
                continue
            if not any(FS_PATH.match(x["path"]) for x in p.get("files") or []):
                continue
            total += 1
            rows = reg.get(p["url"])
            if not rows:
                bad += 1
                print("NOT RECORDED  %s  %s  %s" % (p["url"], p["state"], p["title"]))
                continue
            for t, r in rows:
                v = text(r["fields"].get("upstream判定"))
                stale = (
                    v != want[p["state"]] if p["state"] in want else v in want.values()
                )
                if stale:
                    bad += 1
                    print(
                        "STALE  %s  %s  %s: upstream判定=%s, PR is %s"
                        % (p["url"], t, field(t, r, "sha")[:12], v or "-", p["state"])
                    )
    print("%d fs PR(s) by %s checked, %d problem(s)" % (total, a.author, bad))
    if bad:
        sys.exit(1)


SCREEN_ORDER = ("present", "absent", "applies", "conflict", "empty", "missing")
SCREEN_HINT = {
    "present": "反向可应用，改动多半已在社区：读社区代码确认后 verdict --set 社区已有实现",
    "absent": '只改社区没有的目录：确认后 verdict --set "无需 upstream"',
    "applies": "可直接应用：读社区当前函数确认问题仍存在，再按 upstream.md 上送",
    "conflict": "冲突：参考 added-in-base 比例对照社区代码，判断已有实现还是需要重写",
    "empty": "没有文件改动（合并提交或空提交）",
    "missing": "本地仓库没有这个提交：先 git fetch 进来",
}


def git(repo, *args, **kw):
    return subprocess.run(
        ["git", "-C", repo, *args], capture_output=True, text=True, **kw
    )


def _screen_rows(a, t):
    me_ = me()
    rows = []
    for r in records(t):
        if not a.all:
            if text(r["fields"].get("处理进度")) not in ("", "未处理"):
                continue
            if field(t, r, "note") or field(t, r, "owner") not in ("", me_):
                continue
        if field(t, r, "sha"):
            rows.append(r)
    return rows


def _added_in_base(diff, src):
    """Share of meaningful added lines already present in the base files."""
    cur, hit, tot = None, 0, 0
    for line in diff.splitlines():
        if line.startswith("+++ "):
            cur = line[6:] if line.startswith("+++ b/") else None
            continue
        if cur is None or not line.startswith("+"):
            continue
        s = line[1:].strip()
        if len(s) < 10 or s.startswith(("/*", "*", "//", "#include")):
            continue
        tot += 1
        hit += s in src(cur)
    return "%d/%d" % (hit, tot) if tot else "-"


class _BaseView:
    """Read-only view of the upstream ref; apply checks use a scratch index."""

    def __init__(self, repo, base, env):
        self.repo = repo
        self.base = base
        self.env = env
        self.srcs = {}
        self.dirs = {}

    def src(self, path):
        if path not in self.srcs:
            p = git(self.repo, "show", "%s:%s" % (self.base, path))
            self.srcs[path] = p.stdout if p.returncode == 0 else ""
        return self.srcs[path]

    def has_dir(self, d):
        if d not in self.dirs:
            p = git(self.repo, "cat-file", "-e", "%s:%s" % (self.base, d))
            self.dirs[d] = p.returncode == 0
        return self.dirs[d]

    def applies(self, raw, *flags):
        cmd = ["git", "-C", self.repo, "apply", "--cached", "--check", *flags, "-"]
        p = subprocess.run(cmd, input=raw, capture_output=True, env=self.env)
        return p.returncode == 0

    def classify(self, sha):
        if git(self.repo, "cat-file", "-e", sha + "^{commit}").returncode:
            return "missing", "-"

        # Bytes in, bytes out: a non-UTF-8 source line must not break the
        # patch handed to git apply.

        cmd = ["git", "-C", self.repo, "show", "--format=", "--binary", sha]
        raw = subprocess.run(cmd, capture_output=True).stdout
        files = git(self.repo, "show", "--format=", "--name-only", sha).stdout.split()
        if not files:
            return "empty", "-"
        parents = {os.path.dirname(x) for x in files}
        if all(d and not self.has_dir(d) for d in parents):
            cls = "absent"
        elif self.applies(raw, "-R"):
            cls = "present"
        elif self.applies(raw):
            cls = "applies"
        else:
            cls = "conflict"
        return cls, _added_in_base(raw.decode("utf-8", "replace"), self.src)


def _screen_print(out, header, limit):
    out.sort(key=lambda x: (SCREEN_ORDER.index(x[0]), x[1]))
    print(header)
    for cls in SCREEN_ORDER:
        items = [x for x in out if x[0] == cls]
        if not items:
            continue
        print("== %s (%d): %s" % (cls, len(items), SCREEN_HINT[cls]))
        for _, sha, pct, title in items[: limit or None]:
            print("  %s  added-in-base %-7s %s" % (sha[:12], pct, title[:70]))
        if limit and len(items) > limit:
            print("  ... %d more" % (len(items) - limit))


def cmd_screen(a):
    t = a.table
    if t not in UP:
        sys.exit("screen works on the upstream tables only (up-nuttx, up-apps)")
    repo = a.C or ("apps" if t == "up-apps" else "nuttx")
    base = a.base or ("origin/master" if t == "up-apps" else "upstream/master")
    if git(repo, "rev-parse", "--verify", base + "^{commit}").returncode:
        sys.exit("cannot resolve %s in %s; git fetch it first" % (base, repo))
    rows = _screen_rows(a, t)

    # The base tree goes into a scratch index, so the work tree and the
    # real index are never touched.

    fd, idx = tempfile.mkstemp(suffix=".index")
    os.close(fd)
    os.unlink(idx)
    env = dict(os.environ, GIT_INDEX_FILE=idx)
    out = []
    try:
        if git(repo, "read-tree", base, env=env).returncode:
            sys.exit("git read-tree %s failed in %s" % (base, repo))
        view = _BaseView(repo, base, env)
        for r in rows:
            sha = field(t, r, "sha")
            cls, pct = view.classify(sha)
            out.append((cls, sha, pct, field(t, r, "title")))
    finally:
        if os.path.exists(idx):
            os.unlink(idx)

    short = git(repo, "rev-parse", "--short=10", base).stdout.strip()
    _screen_print(
        out,
        "%d row(s) of %s screened against %s %s (read-only, nothing written)"
        % (len(out), t, base, short),
        a.limit,
    )


def cmd_verdict(a):
    if VERDICT_PROGRESS[a.set] == "已处理" and not a.note:
        sys.exit("--note with the evidence is required for '%s'" % a.set)

    def build(t, r):
        f = {"upstream判定": a.set, "处理进度": VERDICT_PROGRESS[a.set]}
        if not field(t, r, "owner"):
            f[TABLES[t]["owner"]] = me()
        return f

    apply(a, UP, build)


def cmd_down(a):
    if a.conclusion in ("本地已覆盖", "放弃") and not a.note:
        sys.exit("--note with the reason is required for '%s'" % a.conclusion)

    def build(t, r):
        f = {"甄别结论": a.conclusion, TABLES[t]["owner"]: me()}
        cls = a.cls
        if a.gerrit:
            n = re.search(r"/\+/(\d+)", a.gerrit)
            f["Gerrit链接"] = {
                "link": a.gerrit,
                "text": "Gerrit %s" % (n.group(1) if n else ""),
            }
            cls = cls or "已pick(Gerrit)"
        if cls:
            f["下行分类"] = cls
        return f

    apply(a, ("down",), build)


def cmd_progress(a):
    who = me() if a.mine else a.owner
    for t in [a.table] if a.table else ALL:
        rows = [r for r in records(t) if not who or field(t, r, "owner") == who]
        keys = ("处理进度", "upstream判定") if t in UP else ("甄别结论", "下行分类")
        print("== %s: %d rows%s" % (t, len(rows), " of " + who if who else ""))
        for k in keys:
            c = {}
            for r in rows:
                v = text(r["fields"].get(k)) or "(空)"
                c[v] = c.get(v, 0) + 1
            print(
                "  %s: %s"
                % (
                    k,
                    ", ".join(
                        "%s %d" % kv for kv in sorted(c.items(), key=lambda x: -x[1])
                    ),
                )
            )
        if who:
            for r in rows:
                link = text(r["fields"].get("PR链接" if t in UP else "Gerrit链接"))
                st = text(r["fields"].get(keys[1] if t in UP else keys[0]))
                print(
                    "  %s  %-14s %s  %s"
                    % (
                        field(t, r, "sha")[:12],
                        st or "-",
                        field(t, r, "title")[:50],
                        link,
                    )
                )
        else:
            c = {}
            for r in rows:
                o = field(t, r, "owner") or "(未认领)"
                c[o] = c.get(o, 0) + 1
            print(
                "  按%s: %s"
                % (
                    TABLES[t]["owner"],
                    ", ".join(
                        "%s %d" % kv for kv in sorted(c.items(), key=lambda x: -x[1])
                    ),
                )
            )


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)

    def add(name, fn, sha=True, note=True):
        s = sub.add_parser(name)
        s.set_defaults(fn=fn)
        s.add_argument("-t", "--table", choices=ALL)
        if sha:
            s.add_argument("sha", nargs="+")
            s.add_argument("--dry-run", action="store_true")
            s.add_argument("--force", action="store_true")
        if note:
            s.add_argument("--note")
        return s

    add("whoami", cmd_whoami, sha=False, note=False)
    add("show", cmd_show, note=False)
    add("claim", cmd_claim)
    add("release", cmd_release)
    s = add("gate", cmd_gate, sha=False, note=False)
    s.add_argument("test", help="test-pr.sh outdir or its summary.txt")
    s.add_argument("-C", default="nuttx", help="repo dir (default: nuttx)")
    s.add_argument("--rev", default="HEAD")
    s = add("pr", cmd_pr)
    s.add_argument("--url", required=True)
    s.add_argument("--test", required=True, help="test-pr.sh outdir or its summary.txt")
    s.add_argument(
        "-C", help="local repo dir for git user.email " "(default: nuttx or apps)"
    )
    add("merged", cmd_merged)
    s = add("audit", cmd_audit, sha=False, note=False)
    s.add_argument("--author", default="@me")
    s.add_argument("--since", help="only PRs created on or after YYYY-MM-DD")
    s = add("screen", cmd_screen, sha=False, note=False)
    s.set_defaults(table="up-nuttx")
    s.add_argument("-C", help="repo dir with the local commits (default: nuttx/apps)")
    s.add_argument(
        "--base", help="upstream ref (default: upstream/master, origin/master)"
    )
    s.add_argument("--all", action="store_true", help="include handled/claimed rows")
    s.add_argument("--limit", type=int, default=0, help="rows to print per class")
    add("verdict", cmd_verdict).add_argument(
        "--set", required=True, choices=list(VERDICT_PROGRESS)
    )
    s = add("down", cmd_down)
    s.add_argument("--conclusion", required=True)
    s.add_argument("--class", dest="cls")
    s.add_argument("--gerrit")
    s = add("progress", cmd_progress, sha=False, note=False)
    s.add_argument("--mine", action="store_true")
    s.add_argument("--owner", help="e.g. @张三")

    a = p.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
