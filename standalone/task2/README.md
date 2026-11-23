# 任务二 YOLO 独立调试版

当前跟踪入口是 `视觉/单文件版/main.py`（MaixVision 临时编辑器推荐），或上传完整 `视觉` 工程后运行模块化 `main.py`。两者均使用 YOLO11，模型为 `model_11175.mud` 及对应 NPU/VNPU 文件。模型可从仓库 `firmware/integrated/视觉_任务1/models` 取用并上传到相机 `/root/models`。

Keil 工程：`小车/MDK-ARM/任务二大靶_M1M2_V2.uvprojx`，选择 `task2_m1_m2_v2`，默认只找蓝靶 3。`uart5_ok_test` 是串口诊断目标。旧文档中的颜色阈值调试段落记录了早期方案，实际运行逻辑以当前入口为准。

两份桌面 V3.3 历史固件在仓库根目录 `releases/original/task2/desktop-v3.3`。本独立目录原有编译固件在 `releases/original/task2/MDK-ARM/build`。配套历史用户未确认成功烧录的是哪份，名称不代表已完成现场认证。

统一入口：仓库根目录执行 `tools/build.ps1 -Target task2` 或 `tools/test.ps1 -Suite task2`。
