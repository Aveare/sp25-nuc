# 仓库同步规则

本仓库的运行版本位于 NUC。任何代码修改都必须按以下顺序执行，不得跳过。

## 固定位置

| 项目 | 位置 |
| --- | --- |
| NUC SSH 别名 | `192.168.101.27` |
| NUC 项目 | `/home/rm/sp_vision_25-main/sp_vision_25-main` |
| GitHub | `https://github.com/Aveare/sp25-nuc` |
| 默认分支 | `main` |

密码、令牌和私钥不得写入仓库、提交信息或变更文档。使用机器上已经配置的 SSH 与 GitHub 凭据。

## 每次修改前

1. 通过 SSH 工作流把 NUC 项目同步到本地暂存目录，先保留 NUC 上尚未提交的工作区改动。
2. 检查 NUC 的 `git status`、当前分支和最近提交，确认同步来源。
3. 在本地执行 `git fetch --prune origin`，读取 GitHub 是否有新提交。
4. 工作区干净时执行 `git pull --ff-only origin main`。如果 NUC、本地和 GitHub 同时修改了同一文件，停止自动合并并报告冲突。
5. 在 `docs/changes/` 新建本次修改的 Markdown 文档，再开始修改代码。

## 修改完成后

1. 运行与改动范围相符的构建或测试，并把结果写入本次变更文档。
2. 再次执行 `git fetch --prune origin`，确认修改期间 GitHub 没有出现新提交；如有新提交，先合并或变基并重新验证。
3. 代码与对应的 `docs/changes/*.md` 必须进入同一个提交。
4. 推送到 `origin/main`，随后核对远端提交 ID。
5. 需要部署到 NUC 时，必须先确认远端提交已成功，再把对应版本同步回 NUC。不要覆盖 NUC 上未归档的改动。

## 不进入 Git 的内容

编译目录、运行日志、标定原始图片、自动生成的标定审计目录和备份文件只保留在本地或 NUC，不上传到 GitHub。源码、配置、测试工具和必要模型文件正常版本化。

## 本地提交保护

仓库提供 `.githooks/pre-commit`。运行 `scripts/enable-git-guard.ps1` 后，提交前会重新读取 `origin`，并检查代码改动是否附带 `docs/changes/*.md`。
