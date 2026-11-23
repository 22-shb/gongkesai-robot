# 2026-10-07：R7，670mm、停车5秒、继续1800mm

用户要求第11步增加10mm，从660mm改为670mm，然后停车5秒，继续往前1800mm。

## 当前路线

前10步保持R6：第4步前进830mm/40RPM，第9步原地右转到地图89°，第10步左移50mm/60RPM。

| 步骤 | 动作 | 参数 |
| --- | --- | --- |
| 11 | 任务1前进 | 670mm，50RPM，地图航向89° |
| 12 | 停车等待 | 确认停车后计时5000ms |
| 13 | 继续前进 | 1800mm，50RPM，保持地图航向89° |

第13步结束后停车，不重复。无开头5秒，IMU就绪后PA0启动；PA0可停止。程序不执行机械臂动作。

## 实现与验证

新增地图步骤 `MAP_WAIT_MS` 和状态 `MAP_WAITING`。等待步骤先请求停车，收到停止确认且无待处理运动后开始计时；期间继续服务主循环、IMU/电机健康和停车按键，无阻塞延时。确认停车丢失或发生故障则中止，不继续后续运动。

参数在 `Core/Inc/chassis_task1.h`：`TASK1_FORWARD_MM=670.0f`，`TASK1_WAIT_MS=5000U`，`TASK1_CONTINUE_MM=1800.0f`。当前任务路线共13步。OLED `CAR TASK1 670 R7`，等待显示 `STOP WAIT 5S`，续行显示 `FORWARD 1800MM`。

地图单元及真实协议/模拟UART、IMU、轮反馈集成回归通过：670mm目标、停车确认前不计时、4999ms不续行、5000ms后续行、计数器回绕、故障/停止不重启、1800mm终点停止、地图89°航向保持、历史14步地图回归。实物距离待用户测试。

原工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`；下载器DAPLink。

修改前代码、测试和HEX备份：`tmp/before-task1-r7-20261007/`。

构建日志 `MDK-ARM/task1_r7_build_20261007.log`：0错误、12条既有OLED声明/文件结尾警告。Code=30112，RO-data=4120，RW-data=100，ZI-data=7564。

烧录日志 `MDK-ARM/task1_r7_dap_flash_20261007.log`：22:16:51，退出码0，`Erase Done.Programming Done.Verify OK.`。当前板上为R7小车程序，未代按PA0运行实车。

HEX `MDK-ARM/gongkesai/gongkesai.hex`，SHA256 `3CD4BCEC1FE5A82E560F4C45400B4CFA3A382620C67DF08B0B2CC1FEFAAC8311`。
