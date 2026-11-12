---
name: fs-community-sync
description: |
  文件系统 fs/ 社区上下行同步：按 Apache NuttX 规范提 PR、本地测试通过才上传、在「文件系统社区同步工作总表」
  认领候选并登记状态和 PR/Gerrit 链接。提到 fs upstream/downstream、上行/下行明细、提社区 PR、认领候选时使用。
---

# 文件系统社区上下行同步

小组多人同时维护同一个多维表格。所有写表都通过 `${CLAUDE_SKILL_DIR}/scripts/fs_sync.py`，
不要手写 `feishu bitable batch-update`。

## 上行三条硬性规则

每次向 apache/nuttx 或 apache/nuttx-apps 提交，三条都要做到，缺一条就不上传：

1. **遵守 Apache 社区的 commit 和 PR 规范。** 每次上送前对照 `references/apache-rules.md` 逐条检查：
   commit 沿用原始 patch 的提交信息，只删 `Change-Id`、JIRA 号等内部信息，推送人在末尾追加自己的
   `Signed-off-by`，不加 `Assisted-by`；PR 按 Summary / Impact / Testing / Self-Check 模板写全，
   附修改前后的测试日志；一个 PR 只做一件事；PR 直接以 open 状态提交，不用 draft。
2. **本地测试通过才上传。** 对要推送的那几笔提交运行 `scripts/test-pr.sh`，`summary.txt` 最后一行必须是
   `RESULT: PASS`；推送前运行 `fs_sync.py gate <outdir>`，确认测过的就是现在要推的提交。
   改了代码或提交信息、rebase 之后都要重测。本地没测过、测试没通过的，**不能**推送，也不能开 PR。
   修复类改动还要用 `scripts/func-test.sh` 做 master 与分支的前后对比，结果写进 PR 的 Testing。
3. **PR 发出后当天登记。** `fs_sync.py pr <sha...> --url <PR> --test <outdir> --note "<测试结论>"`，
   把 PR 链接和工作状态写进对应明细表（nuttx 的 PR 进 `up-nuttx`，apps 的进 `up-apps`）。
   PR 状态变化（合入、关闭、改方案）也要更新。`fs_sync.py audit` 检查自己的 fs PR 是否都已登记、状态是否过期。

`pr` 命令会拒绝：没有 `RESULT: PASS` 的测试结果、测试的提交与 PR 当前 head 不一致、
PR 中有 commit 缺推送人自己的 `Signed-off-by`（按本机 git `user.email` 核对）。

## 表格

多维表格「文件系统社区同步工作总表」，app_token `AN8pbgMeua2ZMxsZuj4ccc7Tnhf`。

| 别名 | 明细表 | table_id | 定位字段 | 负责人字段 | 状态字段 | 链接字段 |
|---|---|---|---|---|---|---|
| `up-nuttx` | 上行 nuttx 文件系统明细 | `tblySl1xFFU7Mdno` | `commit`（本地 SHA） | 认领人 | 处理进度、upstream判定 | PR链接、社区PR（自动） |
| `up-apps` | 上行 apps 文件系统明细 | `tblzBp6c5a72kKEh` | `commit` | 认领人 | 处理进度、upstream判定 | PR链接、社区PR（自动） |
| `down` | 下行明细 | `tblmcA13uVMdtjWc` | `社区SHA` | 负责人 | 甄别结论、下行分类 | Gerrit链接 |

- 上行总览：https://mi.feishu.cn/wiki/Q0MwwPwPsiQ6rokYFewcgQ9Rndf?table=ldxcHwGhKWJTE7MH
- 下行总览：https://mi.feishu.cn/wiki/Q0MwwPwPsiQ6rokYFewcgQ9Rndf?table=ldxbdatL9ylvWQLf

总览是仪表盘，数据来自明细表，只改明细。字段和选项的含义见 `references/tables.md`。

## 登记工具

脚本依赖 `feishu` CLI（见 `knowledge-ops:feishu`）和 `gh` CLI，用当前登录的飞书账号写入，
`@姓名` 自动取自 `feishu user info`。SHA 至少 7 位；不带 `-t` 时在三张表里找，命中多行会报错。

```bash
S=${CLAUDE_SKILL_DIR}/scripts/fs_sync.py
python3 $S whoami                                   # 当前身份，如 @张三
python3 $S show 4ce74bb8e676                        # 看一行的负责人、状态、链接、备注
python3 $S screen -t up-nuttx --limit 20            # 粗筛未处理候选（只读），结果要读代码确认
python3 $S claim 4ce74bb8e676 b7397558811           # 认领（上行同时把 未处理 改成 处理中）
python3 $S release 4ce74bb8e676                     # 放弃认领
python3 $S gate pr-cmdline/run-1112                 # 推送前：确认测过的就是 nuttx/ 当前 HEAD
python3 $S pr 4ce74bb8e676 --url https://github.com/apache/nuttx/pull/21775 \
        --test pr-cmdline/run-1112 --note "sim 短读越界 57→0 次"
python3 $S merged 4ce74bb8e676                      # PR 合入后（脚本向 GitHub 确认已合入）
python3 $S verdict 0ddd327a863d --set 社区已有实现 --note "社区 file_vopen 已处理 O_NOFOLLOW"
python3 $S audit                                    # 我的 fs PR 是否都已登记、状态是否最新
python3 $S down 610c72ccd0a0 --conclusion 下行pick --gerrit https://gerrit.pt.mioffice.cn/c/vela/nuttx/+/11220499 --note "batch1 VELAPLATFO-99284"
python3 $S down d83ab55e00e6 --conclusion 放弃 --class 不pick-范围外 --note "主体在 sched/"
python3 $S progress --mine                          # 我的行和状态
python3 $S progress -t up-nuttx                     # 小组统计（按认领人）
```

`verdict`、`pr` 写入时，若该行认领人为空，会自动填成当前用户，`progress --mine` 才统计得到。
写入前可以先加 `--dry-run` 看要写什么。脚本会：拒绝不在选项里的单选值；拒绝改别人认领的行（除非 `--force`，
用之前先和对方确认）；把备注追加为 `[月-日 @姓名] 内容`，不覆盖别人的；写完逐字段回读，不一致就报错退出。

## 协作规则

1. **动手前认领。** 选好要处理的行先 `claim`，别人看到认领人就不会重复做。不打算做了就 `release`。
2. **一组提交一起登记。** 合进同一个 PR 或同一批 Gerrit 的几笔，一次 `claim`、一次 `pr`/`down`，全部登记。
3. **结论要有依据。** 判「社区已有实现」「无需 upstream」「本地已覆盖」「放弃」都必须写 `--note`，
   写清对照了社区哪段代码或什么原因，方便别人复核。
4. **只改明细表。** 不改仪表盘，不需要另外写汇总云文档。
5. **不改别人的行。** 发现别人登记有误，在群里说或在备注里追加，不要直接覆盖。

## 状态怎么填

上行（`up-nuttx` / `up-apps`）：

| 场景 | 命令 | 处理进度 | upstream判定 |
|---|---|---|---|
| 认领开始做 | `claim` | 处理中 | 不变 |
| 正在按社区代码重写/拆分 | `verdict --set 拆分/改写中` | 处理中 | 拆分/改写中 |
| 已发 PR | `pr --url --test` | 处理中 | PR review 中 |
| PR 合入 | `merged` | 已处理 | PR 已合入 |
| 社区已有等价实现 | `verdict --set 社区已有实现 --note` | 已处理 | 社区已有实现 |
| 不需要上送（本地特有、依赖缺失、不适用） | `verdict --set 无需 upstream --note` | 已处理 | 无需 upstream |
| PR 被关闭 | `verdict --set 待 upstream` 或 `无需 upstream`，`--note` 写原因 | 按结论 | 按结论 |
| 暂缓（等内部评审、无法验证等） | `claim --note "暂缓：原因"` 或 `release --note` | 不变 | 不变 |

下行（`down`）：`甄别结论` 用 `待甄别 / 下行pick / 本地已覆盖 / 放弃`，`下行分类` 写原因类别，
推上 Gerrit 后带 `--gerrit`（分类默认填 `已pick(Gerrit)`）。

## 工作流程

- 上行（本地提交 → apache/nuttx PR）：读 `references/upstream.md`，规范细节见 `references/apache-rules.md`。
- 下行（社区提交 → vela/nuttx Gerrit）：读 `references/downstream.md`。下行提交走内部 Gerrit 规范
  （JIRA ID、Change-Id）。

## 不适用

- 非文件系统领域的上下行（表里 `领域` 不是 文件系统 的行）。
- 只是读飞书文档或查表格内容、不涉及上下行工作的请求，直接用 `knowledge-ops:feishu`。
