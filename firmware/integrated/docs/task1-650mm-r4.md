# 2026-10-07：任务1 R4，前进650mm

> 已由 [R5](task1-r5.md) 更新：第4步速度40RPM，第10步左移50mm，已烧录校验。以下为R4历史记录。

最新用户要求：第11步从前进500mm改为前进65cm，即650mm。

当前小车测距路线最后三步：

| 步骤 | 动作 | 参数 |
| --- | --- | --- |
| 9 | 原地右转 | 地图航向+89°，17RPM |
| 10 | 向左横移 | 30mm，60RPM |
| 11 | `Task1_Start()`前进 | **650mm，50RPM** |

第1..8步保持之前已确认的参数。第11步结束停车并进入DONE，不继续原后续长路线、不重复。开头仍没有5秒等待，IMU有效后按PA0直接启动。机械臂旧动作1不运行。

修改 `Core/Inc/chassis_task1.h` 的 `TASK1_FORWARD_MM=650.0f`，任务路线参数和实际直线控制器使用同一常量。OLED标题更新为 **`CAR TASK1 650 R4`**，任务运动时显示 `TASK1 FORWARD 650MM`。

地图单元及真实协议+模拟UART/IMU/轮反馈的集成回归通过，确认11步执行顺序、左移30mm停车确认、固定+89°航向、650mm反馈目标、完成停车及不重复。未声称实物已经精确走完650mm。

原工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，Keil构建0错误、6条旧OLED声明/换行警告。Code=29816、RO-data=4120、RW-data=100、ZI-data=7532字节。

- 构建日志：`MDK-ARM/task1_650mm_r4_build_20261007.log`。
- 烧录日志：`MDK-ARM/task1_650mm_r4_dap_flash_20261007.log`。
- 通过DAPLink下载成功，进程退出0，日志确认 `Erase Done.Programming Done.Verify OK.Flash Load finished`。
- 固件：`MDK-ARM/gongkesai/gongkesai.hex`。
- SHA256：`131AD4BB60CCED901359AAAA091535CF666546EFF3340E646C03D195FC64658E`。
- R3源码、测试及旧HEX备份：`tmp/before-task1-650mm-20261007/`。

下载后若尚未启动，按RESET，确认标题，再等IMU有效后按PA0进行测距。未代用户按PA0实际行驶。
