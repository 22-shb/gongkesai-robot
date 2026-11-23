# 2026-10-07：任务1 R5

> 已由 [R6](task1-r6-arm-reading.md) 更新：小车第11步660mm已保存编译，当前板上切换为机械臂松轴读数程序。以下为R5历史记录。

用户要求第4步减速，第10步向左横移50mm。第4步从60RPM降至40RPM，距离830mm不变；第11步仍前进650mm。OLED标题为 `CAR TASK1 650 R5`。

| 步骤 | 动作 | 距离/角度 | 速度 |
| --- | --- | --- | --- |
| 1 | 前进 | 650mm | 60RPM |
| 2 | 左移 | 580mm | 60RPM |
| 3 | 左前斜移 | 合成距离200mm | 60RPM |
| 4 | 前进 | 830mm | **40RPM** |
| 5 | 原地校正至地图0° | 绝对航向0° | 5RPM |
| 6 | 左移 | 845mm | 60RPM |
| 7 | 前进 | 920mm | 60RPM |
| 8 | 右移 | 30mm | 60RPM |
| 9 | 原地右转至地图89° | 绝对航向89° | 17RPM |
| 10 | 左移 | **50mm** | 60RPM |
| 11 | 任务1前进 | 650mm | 50RPM |

第11步完成后停车，不自动重复。IMU有效后按PA0启动，无开头5秒等待。

工程：`MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink。

实现：新增 `PATH_FORWARD2_RPM=40U` 并用于地图第4步；`TASK1_POST_TURN_LEFT_MM=50.0f` 用于当前任务路线第10步。

验证：地图单元回归及真实协议/模拟UART、IMU、轮反馈集成回归通过。已检查第4步40RPM的实际协议帧，第10步50mm对应637个Emm脉冲，以及11步结束停车且不继续后续历史路线。实际地面距离需实车观察。

修改前源码、测试及HEX备份：`tmp/before-task1-r5-20261007/`。

完整重建成功：0错误，24条既有OLED头文件声明/文件结尾警告（同6条在4个编译单元重复）。Code=29820，RO-data=4120，RW-data=100，ZI-data=7532。日志：`MDK-ARM/task1_r5_rebuild_20261007.log`。

DAPLink烧录成功：`Erase Done.Programming Done.Verify OK.`，时间20:57:18。日志：`MDK-ARM/task1_r5_dap_flash_20261007.log`。未代按PA0运行实车。

HEX：`MDK-ARM/gongkesai/gongkesai.hex`。SHA256：`AC95B4D1E39DDD642F8C4FF16D1EF83D068DE14D9390816D7D1D776039601EAA`。
