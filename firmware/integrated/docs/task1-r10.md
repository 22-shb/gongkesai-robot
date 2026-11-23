# 2026-10-07：R10，第9步89.5°、续行1730mm

用户将第9步由90°改为89.5°，最后一段由1750mm改为1730mm。

末段顺序：第9步原地右转至地图89.5°（17RPM）→ 第10步左移50mm（60RPM）→ 第11步前进660mm（50RPM）→ 第12步确认停车后等待5秒 → 第13步沿地图89.5°继续前进1730mm（50RPM）→ 停车、不自动重复。

第4步保持830mm/40RPM。无开头等待，IMU有效后PA0启动，PA0可停止，不执行机械臂动作。OLED `CAR TASK1 660 R10`。

配置 `PATH_ARC_RIGHT_DEG=89.5f`，`TASK1_CONTINUE_MM=1730.0f`。两段直行保持理论地图89.5°，不使用转弯残差作为新航向。

地图单元、协议/模拟UART、IMU、轮反馈集成回归通过：89.5°目标、660mm、停车确认和5秒门控、1730mm终点、停车不重复、航向抗漂移、历史14步地图。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink。修改前备份 `tmp/before-task1-r10-20261007/`。

构建日志 `MDK-ARM/task1_r10_build_20261007.log`：0错误，12条既有OLED声明/换行警告。Code=30112，RO-data=4120，RW-data=100，ZI-data=7564。

已通过DAPLink烧录：22:38:20，退出码0，`Erase Done.Programming Done.Verify OK.`。日志 `MDK-ARM/task1_r10_dap_flash_20261007.log`。当前板上为R10小车程序，未代按PA0运行实车。
