# 工科赛 · 反恐排爆救援机器人

基于 **STM32F407、MaixCAM2、闭环步进电机与机械臂**的工科赛机器人项目。底盘使用 IMU 航向、轮端编码器和分段路线状态机行驶，视觉负责二维码、彩球、靶标与人质形状识别。

本仓库从已有工程和历史对话中整理，保留当前集成主线及三项任务的独立调试版本。比赛主线固件标识为 **T1D27**，抓球跑图变体为 **BALL2**。固件标识代表代码版本；实车状态见[验证记录](docs/VALIDATION.md)。

## 先选择正确版本

| 用途 | 工程目录 | Keil 目标 | 配套视觉 |
| --- | --- | --- | --- |
| 三项任务与完整路线 | [firmware/integrated](firmware/integrated) | `gongkesai` | 同目录 `视觉_任务1/main.py`，名称沿用历史，实际含三项任务 |
| 纯跑图，18 步 | [firmware/route-variants](firmware/route-variants) | `R41_MapOnly` | 无需相机 |
| 抓一颗球、夹持跑完图 | [firmware/route-variants](firmware/route-variants) | `R41_BallOnly`（BALL2） | 同目录 `Vision/main.py` |
| 任务一独立抓放 | [standalone/task1](standalone/task1) | `task1_return_b` | `视觉/main.py` |
| 任务二独立瞄准 | [standalone/task2](standalone/task2) | `task2_m1_m2_v2` | `视觉/单文件版/main.py`，YOLO 入口 |
| 任务三独立救援 | [standalone/task3](standalone/task3) | `Task three` | `视觉/任务三直接识别_等待OK.py` |

**版本区别：** 集成版从开局二维码的第 1、2、3 位分别选球色、靶色和人质形状。任务一独立版固定 `312`；任务二独立版固定蓝靶。BALL2 搜完整段仍未确认目标时停车显示 `TASK1 NO BALL`。任务三独立版搜索上限 500 mm，集成版为 2000 mm。

## 目录

```text
firmware/
  integrated/       三项任务集成主工程、HAL/CMSIS、相机及历史技术说明
  route-variants/   纯跑图与 BALL2 两个编译目标
  arm_ik_3axis/     集成工程机械臂逆解调试目标的相邻依赖
standalone/
  task1/            任务一 YOLO 抓取、回中、定点投放
  task2/            任务二 YOLO 瞄准、串口与标定工具
  task3/            任务三识别、抓取、回收及独立停车区识别实验
releases/
  original/         从原目录保留的 HEX，路径和哈希可追溯
docs/               项目资料、版本选择、部署、验证及上传说明
tools/              仓库检查、编译与测试入口
```

## 编译与部署

Windows 下安装 Keil MDK 与 **ARM Compiler 5**。可直接打开表中目录里的 `.uvprojx`，选择对应目标；或在仓库根目录运行：

```powershell
.\tools\build.ps1 -Target integrated -KeilRoot D:\Keil_v5
# 其他值：map-only、ball-only、task1、task2、task3
```

主机检查使用 Python 3.10+、GCC；部分视觉测试另需 NumPy 与 OpenCV。相机运行需要 MaixCAM2 / MaixPy SDK，普通电脑可运行离线测试。

```powershell
python .\tools\verify_repository.py
.\tools\test.ps1 -Suite integrated
```

MaixVision 部署集成相机时上传整个 `firmware/integrated/视觉_任务1`，保留 `task3_vision` 和 `models`。UART0 为 115200、8N1：STM32 PC12 TX → CAM2 U0R，PD2 RX ← CAM2 U0T，双方共地。详细步骤见[部署指南](docs/DEPLOYMENT.md)，模型及旧单文件入口差异见[模型说明](docs/MODELS.md)。

## 资料入口

- [项目与任务流程](docs/PROJECT.md)
- [官方赛事资料与参考项目](docs/REFERENCES.md)
- [版本判定、历史对话依据与待确认问题](docs/HISTORY.md)
- [相机与小车部署](docs/DEPLOYMENT.md)
- [验证结果与实车边界](docs/VALIDATION.md)
- [GitHub 上传步骤](docs/GITHUB.md)
- [第三方来源与许可记录](THIRD_PARTY_NOTICES.md)

历史技术文件保留原文，其中的“当前”、固件路径和测试结论应结合文件记录时间理解。仓库首页及 `docs/` 下的大写文件是本次整理的使用导航。
