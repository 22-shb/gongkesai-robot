# 编译、接线与部署

## 1. 小车工程

推荐路径为仓库内 `firmware/integrated/MDK-ARM/gongkesai.uvprojx`，Keil 选择 `gongkesai` 目标。该工程还包含读反馈、单电机、示教和 IK 等辅助目标，不能当作比赛固件混用。

```powershell
.\tools\build.ps1 -Target integrated -KeilRoot D:\Keil_v5
```

默认输出 `firmware/integrated/MDK-ARM/gongkesai/gongkesai.hex`。原有 T1D27 HEX 在 `releases/original/integrated-T1D27.hex`；BALL2 在 `releases/original/route-ball-only-BALL2.hex`。原有 HEX 与重新编译 HEX 分开保存，避免将不同行为当成同一发布文件。

其他目标可传 `map-only`、`ball-only`、`task1`、`task2`、`task3`。`-KeilRoot` 指向包含 `UV4` 与 `ARM` 的安装目录。重建只生成文件，不执行烧录。

## 2. 集成视觉

用 MaixVision 部署整个 `firmware/integrated/视觉_任务1`，入口为 `main.py`。保留相邻 `task3_vision`、`models`、`app.yaml` 等文件。文件夹名称是历史沿用，入口实际负责二维码和三项任务切换。

相机中应有两组模型的 `.mud`、`_npu.axmodel` 和 `_vnpu.axmodel`，共六个文件。单文件临时运行还需将模型上传至 `/root/models`，并确保任务三模块可导入；完整项目部署更便于保持依赖一致。模型详情见 [MODELS.md](MODELS.md)。

抓球跑图变体使用 `firmware/route-variants/Vision` 内展开的配套包。此目录由原 v2.2.2 ZIP 展开，文件字节与 ZIP 条目核验；无需再嵌套上传 ZIP。

## 3. 串口与目标选择

| 项目 | 配置 |
| --- | --- |
| 通信 | CAM2 UART0 / STM32 UART5，115200，8N1 |
| 小车发送 | STM32 PC12 TX → CAM2 U0R |
| 小车接收 | STM32 PD2 RX ← CAM2 U0T |
| 地线 | 两侧 GND 相连 |
| 二维码 | 三位 1～3；依次选球色、靶色、人质形状 |
| 握手 | 二维码校验帧、ASCII `ok`；任务切换命令由 STM32 下发 |

目标误差通常为 `DX=目标X−参考X`、`DY=目标Y−参考Y`，右正、下正；不同任务的参考点、模式号与有效位以各自协议代码为准。空报告和失效报告不能当作零误差到位。

## 4. 独立任务版本

- **任务一：** 运行 `standalone/task1/视觉/main.py`，搭配 `task1_return_b`。两侧固定任务码应一致，默认 `312`。具体动作见同目录 README。
- **任务二：** 当前模块化 `视觉/main.py` 与 `视觉/单文件版/main.py` 均为 YOLO 入口，要求相机 `/root/Model`、`/root/models`、`/root/model` 或 `/root/Models` 中存在 `model_11175.mud` 及其两个模型文件；可使用集成视觉提供的这一组三文件。在 MaixVision 临时编辑器中推荐完整单文件入口，小车默认蓝色 3。旧交付说明中的 HSV 阈值段落为历史记录。
- **任务三：** 运行 `standalone/task3/视觉/任务三直接识别_等待OK.py`，搭配同目录小车工程。先运行视觉等待 OK，再按小车提示开始。独立版夹爪接 TIM1_CH2（PE11）；集成版夹爪使用 TIM2_CH3（PA2），应按实际版本接线。

## 5. 启动前核对

托住机械臂并恢复该版本要求的物理零位，按 OLED 提示用 PA0 确认。确认固件标签、二维码结果、相机 UART 和观察姿态。新安装、零位改变或调参后，先检查运动方向和行程再进行整车联跑。实际场地参数、轮滑和机构安装误差需要现场标定。

集成版任务三配置在 `firmware/integrated/App/Task3/task3_config.h`；独立版在 `standalone/task3/小车/App/task3_config.h`。不要仅依据文件夹“正式版”名称判断两者参数相同。
