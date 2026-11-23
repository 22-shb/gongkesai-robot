# 2026-10-07：R13，最后前进950mm

用户要求最后800mm增加150mm，改为950mm。第19步设为950mm/50RPM，保持理论地图178.5°航向。最后顺序：转至178.5° → 左移20mm/60RPM → 前进950mm/50RPM → 停车、不重复。

前18步保持R12：第9步89.5°和第17步178.5°的转速均20RPM；第11步660mm、第12步停车5秒、第13步1730mm、第14步停车1秒、第15步550mm、第16步右移30mm、第18步左移20mm。无开头等待，IMU有效后PA0启动，PA0可停止，不执行机械臂动作。

配置 `TASK1_FINAL_FORWARD_MM=950.0f`，OLED `CAR TASK1 660 R13`，最后显示 `FORWARD 950MM`。

地图单元及真实协议/模拟反馈集成回归通过：950mm目标/实际反馈、178.5°固定航向、左移20mm后确认停车、19步完成停车且不重复。其余既有路线和等待回归通过。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink。修改前备份 `tmp/before-task1-r13-20261007/`。

构建日志 `MDK-ARM/task1_r13_build_20261007.log`：0错误，6条既有OLED声明/换行警告。Code=30376，RO-data=4120，RW-data=100，ZI-data=7660。

已通过DAPLink烧录：退出码0，`Erase Done.Programming Done.Verify OK.`。日志 `MDK-ARM/task1_r13_dap_flash_20261007.log`。当前板上为R13小车程序，未代按PA0运行实车。
