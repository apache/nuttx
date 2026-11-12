# 下行：社区提交 → vela/nuttx Gerrit

## 1. 选候选、认领

按视图从易到难：`P1 可快速处理` → `P2 核对是否已等价` → `P3 需重写` → `P4 跨范围/大提交`。
同一主题的几笔一起 `fs_sync.py claim`，作为一个批次处理。

先看 `本地预演`：

| 本地预演 | 含义 | 通常怎么处理 |
|---|---|---|
| 可直接应用 / 三方合并无改动 | 能干净 pick | 确认有价值后 pick |
| 本地已有内容 | 改动已在本地 | 核对后判 `本地已覆盖` |
| 三方合并有改动 / 冲突需适配 | 需要适配本地代码 | 读本地对应函数完整实现后改 |
| 本地缺路径 | 本地没有对应文件或子系统 | 多数判 `放弃`（`不pick-范围外`） |
| 空提交 | 无实际改动 | `放弃` |

## 2. 甄别

- `下行pick`：bug fix、性能优化、本地需要的功能。分类填 P0-bug fix / P1-性能优化 / P2-一般修复 / 大feature。
- `本地已覆盖`：本地已有同等修复，备注写本地对应的提交或代码位置。
- `放弃`：纯风格/注释清理（`不pick-风格/清理`）、主体不在 fs 或依赖本地未启用的子系统（`不pick-范围外`）、
  随下次基线升级自然带入即可（`不pick-随基线升级`）。备注写原因。

## 3. pick

1. 在 vela/nuttx 仓建命名分支，如 `fs-sync/down-p1-batchN`，基于目标分支（`repo forall . -c 'echo $REPO_REMOTE $REPO_RREV'` 查）。
2. `git cherry-pick -x <社区SHA>`，保留社区原作者和原提交信息。
3. 冲突按本地代码适配，只保留社区提交的意图；适配内容在提交信息里简要说明。
4. 按本地规范补 JIRA ID 和 Change-Id（见 `gerrit-ops:git-commit`），不加 AI 署名。
5. 本地编译通过，相关功能有条件就在 sim 或板子上验证。

## 4. 推 Gerrit

```bash
git push <remote> HEAD:refs/for/<目标分支>
```

- 更新已有 change 要沿用原 Change-Id，不要产生新的 change。
- 推送后 `fs_sync.py down <sha...> --conclusion 下行pick --gerrit <change URL> --note "batchN <JIRA>；本地 <SHA>（<分支>）"`。
  多笔对应多个 change 时逐笔登记各自的链接。

## 5. 跟进

Gerrit 合入或被打回时更新备注；放弃 pick 时改 `甄别结论` 并写原因。
