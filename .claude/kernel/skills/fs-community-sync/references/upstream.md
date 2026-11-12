# 上行：本地提交 → apache/nuttx PR

顺序固定：认领 → 判断 → 重写 → 写 commit → 本地测试 PASS → 推送 → 开 PR → 登记。
任何一步回头改了代码或提交信息，都要从「本地测试」重新走。

## 环境

建一个独立的上送工作目录，不要在 vela 工作区里改：

```
<work>/
├── nuttx/   clone 自 apache/nuttx，remote: upstream=apache，另加自己的 GitHub fork
└── apps/    clone 自 apache/nuttx-apps，remote: origin=apache
```

本地 vela 提交从 vela/nuttx 仓 `git fetch` 进 `nuttx/`，这样 `git show <sha>` 能看到原补丁。
`scripts/test-pr.sh`、`scripts/func-test.sh` 在 `<work>` 下运行（或用 `NX=`、`APPS=` 指定路径）。
git 的 `user.email` 用公司邮箱。

## 1. 选候选、认领

从视图 `待上送（WI-01~18）` 挑一组同功能的提交（同一 `工作项` 通常是一组），先 `fs_sync.py claim`。
一个 PR 只放一类改动（CONTRIBUTING 1.7），规模尽量小。

## 2. 判断社区是否已有

先在 `<work>` 下运行 `fs_sync.py screen -t up-nuttx`（apps 表用 `-t up-apps`）批量粗筛未处理、未认领的行。
它只读不写表，用临时 index 对照社区 master，把候选分成：反向可应用（`present`，改动多半已在社区）、
只改社区没有的目录（`absent`）、可直接应用（`applies`）、冲突（`conflict`），并给出新增行在社区代码里出现的比例。
粗筛只是线索，下结论前对每一笔按成本从低到高确认：

1. `git show <sha> -- fs > p.diff; git apply --check -R p.diff`：能反向应用说明改动已在社区，判「社区已有实现」。
2. 能正向应用：前提可能已不同，读社区当前函数的**完整实现**再判断，不要只看函数名。
3. 冲突：在社区代码里找同一逻辑（`git grep`、`git log -S`），看社区是否已用别的写法修过。
4. 只改社区不存在的文件系统或子系统（如 fatfs、yaffs、lrofs、fuse），判「无需 upstream」。

判「社区已有实现」或「无需 upstream」时，`--note` 写清楚对照了社区哪个函数、哪一行。

## 3. 按社区代码重写

- 在 `upstream/master` 上新建分支（如 `fs/<topic>`），`git cherry-pick -x` 或手工改。
- 冲突时以社区代码为准，只保留本笔的意图；社区结构体多了字段（如 `mountpt_operations` 的 `ioctldir`、`permission`）要补位置。
- 删掉本地才有的依赖、日志、调试代码；本地特有宏（如 BMP、vela 专有 Kconfig）不能带上去。
- 用到的函数要有声明：本地靠间接 include 能编过的，社区上可能是隐式声明（例如 `lib_get_tempbuffer` 需要
  `<nuttx/lib/lib.h>`），64 位 sim 上指针会被截断导致段错误。
- 新增混合大小写标识符（如 NFSv3 的 `SYMLINK3args`）要加到 `tools/nxstyle.c` 白名单。
- 多笔提交时，每一笔都要能单独编译（CONTRIBUTING 1.7.5）：用 `git rebase -x 'make -j'` 或逐笔编译确认。
- 改动的文件里原有的 nxstyle 错误也要修（CONTRIBUTING 2.1），单独成一笔 `fs/xxx: Fix nxstyle errors.`。
- 新功能要在同一个 PR 里带 `Documentation/` 文档（CONTRIBUTING 1.8）。

## 4. 整理 commit

按 `apache-rules.md` 的 Commit 一节，要点：

- 沿用原始 patch 的提交信息和原作者，不重写。只删除 `Change-Id`、JIRA 号、内部链接、产品或板子代号。
- 推送人在每笔末尾追加自己的 `Signed-off-by`（取本机 git 的 `user.name`/`user.email`）：
  `git rebase --exec 'git commit --amend --no-edit -s' upstream/master`。谁推送签谁，不替别人签。
- 不加 `Assisted-by`。
- 自己新加的提交（如 nxstyle 修复），作者和签名都是推送人，标题 `fs/xxx: ...`，正文写清改了什么、为什么。

## 5. 本地测试（必须 PASS）

```bash
./test-pr.sh <branch> <outdir> [CONFIG_X ...]               # nuttx 仓的分支
TARGET=apps ./test-pr.sh <branch> <outdir> [CONFIG_X ...]   # apps 仓的分支
```

依次做：checkpatch（代码 + 每个 commit 的提交信息）、检查每笔都有推送人自己的 `Signed-off-by`、
sim:nsh 打开指定 CONFIG 的 make 编译、
改动文件新增告警计数、ostest、CMake 编译。`summary.txt` 记录被测的 head 提交，全部通过时最后一行是 `RESULT: PASS`，
否则是 `RESULT: FAIL` 且脚本返回非 0。CONFIG 选项要打开改动涉及的代码；选项没生效也算失败。

然后做功能对比，给社区看可复现的前后差异：

```bash
./func-test.sh upstream/master <outdir>/master <nsh 脚本> [CONFIG_X ...]
./func-test.sh <branch>        <outdir>/branch <nsh 脚本> [CONFIG_X ...]
```

- 测试程序放在 `apps/examples/` 下自建的测试应用里，NSH 脚本驱动；脚本最后 `poweroff`。
- SMP 竞争用 `BOARD=sim:smp`；需要 TAP 网络（NFS 等）用 `SIM_PREFIX="sudo -n"`。
- 竞争类问题复现不了时如实写「sim 上复现不了，前后结果一致」，不要编造数字。
- 社区要求至少一个**真实硬件**的编译和运行日志（CONTRIBUTING 1.7.2、1.9）。有板子就在板子上跑一遍；
  只在 sim 上验证的，在 PR 的 Testing 里如实写明。

## 6. 推送

1. `git fetch upstream master`，分支落后就 rebase；**rebase 后重跑第 5 步**。
2. `fs_sync.py gate <outdir>`：确认 `summary.txt` 里测过的 head 就是 `nuttx/`（或 `-C apps`）当前 HEAD。
   不一致说明测完之后又改过，回到第 5 步。
3. 推到自己的 fork。

## 7. 开 PR

1. 查重：`gh pr list --repo apache/nuttx --state open --search "<关键词> in:title"`，有人在做同一件事就先沟通。
2. `gh pr create`（直接 open，不用 `--draft`），标题与第一笔 commit 的标题一致；描述按 `apache-rules.md` 的 PR 模板写全
   （Summary、Impact 逐项、Testing 含 host/target/前后日志、Self-Check）。
3. **当天登记**：`fs_sync.py pr <本地 sha...> --url <PR> --test <outdir> --note "<一句话测试结论>"`。
   脚本会核对测试结果是 PASS、测试的 head 与 PR 当前 head 一致、每个 commit 有推送人自己的 `Signed-off-by`，
   都通过才写表。

## 8. 跟进

- CI 失败先看是不是 master 本身的问题（多个无关 PR 同样失败）；是自己改动引起的，修复后重跑第 5 步，
  追加提交推送，不强推覆盖已评审的提交。每次 push 都会触发社区 CI，只推测试通过的代码。
- 评审意见修改后在 PR 里回复；改了提交要重新 `pr --url ... --test <新 outdir>` 登记，方案大改时在备注里说明。
- 合入后 `fs_sync.py merged <sha...>`；被关闭则 `verdict` 改结论并写原因。
- 定期 `fs_sync.py audit`，补登记漏掉的 PR、更新过期状态。
