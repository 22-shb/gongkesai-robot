# 上传到 GitHub

## 当前仓库

仓库地址：[22-shb/gongkesai-robot](https://github.com/22-shb/gongkesai-robot)，可见性为私有。已有访问权限的账号可克隆：

```powershell
git clone https://github.com/22-shb/gongkesai-robot.git
```

本地目录已经使用 `main` 分支。后续更新可在提交后运行 `git push`。下方首次上传步骤保留为向其他空仓库发布副本时的参考。

交付目录就是仓库根目录。建议仓库名 `gongkesai-robot`，简介可填写：

> STM32F407 + MaixCAM2 工科赛反恐排爆救援机器人：二维码任务调度、底盘导航、视觉抓取、瞄准与救援。

## 首次上传

在 GitHub 新建空仓库，复制自己的仓库 HTTPS 或 SSH 地址。在本目录打开 PowerShell：

```powershell
git init -b main
git status
git add .
git commit -m "chore: organize robot firmware, vision and project documentation"
git remote add origin YOUR_GITHUB_REPOSITORY_URL
git push -u origin main
```

`YOUR_GITHUB_REPOSITORY_URL` 替换为新建空仓库地址。原交付 ZIP 不包含 `.git`，解压后向其他仓库上传时先执行上面的初始化。首次提交如提示身份未配置，可在本仓库设置自己的 `git config user.name` 与 `git config user.email`，再执行提交。

模型已按原目录收录，不使用 LFS 指针。代码、文档、模型及少量原始 HEX 可通过 Git 上传；整体 ZIP 用于下载与传输，无需再把 ZIP 上传到仓库内部。`.gitignore` 已排除编译对象、个人 Keil 状态、测试输出与缓存。

## 提交前查看

```powershell
python .\tools\verify_repository.py
git diff --cached --stat
git status --short
```

查看 [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md) 了解驱动与模型来源。根目录没有擅自添加开源 LICENSE；可在明确自有代码、第三方代码及模型许可后选择相应发布方式。

## 后续维护

日常修改完整比赛版放在 `firmware/integrated`。独立实验版用于复现与调参，改动后在提交说明中写清目标及相机配套版本。发布 HEX 建议连同源码提交标识、相机版本、校验和和实车结果保存，避免只凭文件名选择固件。
