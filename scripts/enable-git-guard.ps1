$ErrorActionPreference = 'Stop'

$repositoryRoot = Split-Path -Parent $PSScriptRoot
git -C $repositoryRoot config core.hooksPath .githooks

$configuredPath = git -C $repositoryRoot config --get core.hooksPath
if ($configuredPath -ne '.githooks') {
    throw 'Git 提交保护配置失败。'
}

Write-Host '已启用 Git 提交保护：提交前检查 GitHub 更新和变更文档。'
