# 2026-10-07：R9，第9步90°、续行1750mm

用户要求第9步由89°改为90°，最后续行由1770mm改为1750mm。

当前末段：第9步原地右转至地图90°（17RPM）→ 第10步左移50mm（60RPM）→ 第11步前进660mm（50RPM）→ 第12步确认停车后等待5秒 → 第13步沿地图90°继续前进1750mm（50RPM）→ 停车、不重复。

第4步仍为830mm/40RPM。无开头5秒，IMU有效后PA0启动；PA0可停止；不执行机械臂动作。OLED `CAR TASK1 660 R9`。

配置：`PATH_ARC_RIGHT_DEG=90.0f`，`TASK1_CONTINUE_MM=1750.0f`。后续两次直行均跟随新的理论地图90°，不把转弯残差当作新目标。未选择的历史14步地图其第二次绝对航向仍为178.5°。

地图单元及真实协议/模拟UART、IMU、轮反馈集成回归通过：90°转弯目标、660mm、确认停车5秒、1750mm、终点停止、不重复、航向抗漂移与历史14步回归。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink。修改前备份 `tmp/before-task1-r9-20261007/`。

构建日志 `MDK-ARM/task1_r9_build_20261007.log`：0错误，12条既有OLED声明/文件结尾警告。Code=30112，RO-data=4120，RW-data=100，ZI-data=7564。

已通过DAPLink烧录：22:31:22，退出码0，`Erase Done.Programming Done.Verify OK.`。日志 `MDK-ARM/task1_r9_dap_flash_20261007.log`。当前板上为R9小车程序，未代按PA0运行实车。
