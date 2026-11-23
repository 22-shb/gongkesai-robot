> **2026-10-31 路线更新：** 已去掉转弯后的左移50mm，转弯后直接前进660mm。逐球版前段由12步变为11步，机械臂准备动作改在前进660mm时触发；后续视觉、抓取、回2号及放桶流程保持当前实现。

# 逐球版工程入口

Keil 打开 `D:\HAL_project\gongkesai\MDK-ARM\gongkesai_task1_single_ball.uvprojx`，选择目标 `task1_single_ball`，即可编译。

输出固件：`D:\HAL_project\gongkesai\MDK-ARM\task1_single_ball\task1_single_ball.hex`。

该入口沿用此前独立工程入口的方式，引用旁边 `D:\HAL_project\gongkesai_task1_align` 中的源码；新增独立输出目录，未替换 `gongkesai.uvprojx`。源码目录需要一起保留。

本入口显式启用 `TASK1_SINGLE_BALL_ENABLED=1`：从2号球开始检查，再查1号、3号；同一抓取姿态；抓到1/3号后夹紧回2号位置，再执行放桶。前段路线、人工零位及PA0操作沿用现有流程。

配套视觉仍是桌面 `gkscv_package\maixcam2_app\main.py`。像素参考点在第147行 `REF_BALL`，函数为 `get_ball_reference`。新逐球固件必须配合新版视觉MODE7/8/9协议。

也可在本目录的MDK-ARM下运行 `build_task1_single_ball.ps1`，使用现有ARMCC完成同一工程的命令行构建。只编译，不烧录。

详细流程和协议：`D:\HAL_project\gongkesai_task1_align\docs\single-ball.md`。
