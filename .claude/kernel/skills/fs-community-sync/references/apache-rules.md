# Apache NuttX 提交与 PR 规范（上送前逐条对照）

依据社区 `CONTRIBUTING.md`（apache/nuttx master，`9748c760be9`，2026-07-11 版）和
`.github/PULL_REQUEST_TEMPLATE.md`。不合规的 commit 或 PR 会被自动拒绝，直到改正。
标注「团队约定」的条目是小组统一的做法。
社区规则会变：上送前用 `git log -1 upstream/master -- CONTRIBUTING.md` 看版本号，变了先读原文再按新规则做。

## Commit（1.5、1.6、2.2）

团队约定：**沿用原始 patch 的提交信息，不重写。**

- 作者保留原作者（`git cherry-pick` 默认保留；手工重做时用 `--author`）。
- 标题、描述、原有的 `Signed-off-by` 原样保留。
- 只删除社区不接受的内部内容：`Change-Id`、`VELAPLATFO-*` 等 JIRA 号、内部 Gerrit 链接、产品或板子代号。
  `checkpatch.sh -m` 会拦 `Change-Id`、`VELAPLATO`、`WIP:`。
- **推送人在末尾追加自己的 `Signed-off-by`**（`git commit -s`），签名取本机 git 的 `user.name` 和 `user.email`，
  用公司邮箱。谁推送就签谁，不替别人签；原作者就是推送人时不重复。
- 不加 `Assisted-by`。
- 原始提交信息达不到 checkpatch 的硬性要求时（标题没有 `区域:` 前缀、标题超过 80 字符、没有描述正文），
  只做让它通过的最小补充。

示例（原作者 xuxingliang，推送人 jingfei）：

```
fs/procfs: fix buffer overflow

Pointer buffer always has size recorded in 'remaining'

Signed-off-by: xuxingliang <xuxingliang@xiaomi.com>
Signed-off-by: jingfei <jingfei@xiaomi.com>
```

破坏性变更（BREAKING CHANGE）标题以 `!` 开头，正文写 `BREAKING CHANGE:` 和迁移方法（1.12~1.14）；文件系统上送原则上避免。

## PR（1.3、1.7、1.8、2.3）

- **一个 PR 只做一件事**，不同功能分开提；可以有多个 commit，但**每个 commit 单独都要能编译、能运行**。
- **描述必须完整**，按模板四段写（缺字段会被拒）：

```markdown
## Summary
  * 为什么要改（修复/更新/新功能），改了哪个功能部分，具体怎么改
  * 相关 nuttx / nuttx-apps 的 issue 或 PR（如有）

## Impact
  * 新增或改变功能？用户需要适配？构建流程变化？硬件/驱动？文档？安全？兼容性？逐项写 NO / YES（并说明）

## Testing
  I confirm that changes are verified on local setup and works as intended:
  * Build Host(s): OS, CPU, 编译器和版本
  * Target(s): arch, board:config
  * 复现和验证步骤
  Testing logs before change:  （master 上的结果）
  Testing logs after change:   （本 PR 的结果）

## PR verification Self-Check
  * [ ] This PR introduces only one functional change.
  * [ ] I have updated all required description fields above.
  * [ ] My PR adheres to Contributing Guidelines and Documentation (git commit title and message, coding standard, etc).
  * [ ] My PR is still work in progress (not ready for review).
  * [ ] My PR is ready for review and can be safely merged into a codebase.
```

- **测试日志是强制的**：代码改动必须提供编译和运行日志，社区要求至少一个**真实硬件**目标（1.7.2、1.9 Zero Trust）。
  只在 sim 上测过的，Testing 里如实写明只在 sim 上验证，评审可能会要求补硬件日志。
  修复类改动给出修改前后的对比（1.3 鼓励）。
- **新功能必须同 PR 带文档**（`Documentation/`），建议代码和文档分成两个 commit；apps 仓的改动，文档要在 nuttx 仓另提 PR（1.8）。
- 团队约定：只提交已完成且本地测试通过的代码，**PR 直接以 open 状态提交，不用 draft**。每次 push 都会触发大量社区 CI（1.7）。
- 代码风格：所有改动的文件都要过 `checkpatch`，文件里原有的风格错误也要一并修（2.1），单独成一个 commit。

## 合入（1.15~1.17）

需要至少 2 个来自**不同组织**的正面评审；同组织的评审不算独立，不能自己评审自己合入。有未解决的讨论或 change request 时不能合入。
