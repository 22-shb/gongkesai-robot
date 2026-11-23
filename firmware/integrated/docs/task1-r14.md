# 2026-10-07：R14，末尾前进920mm、再前进1600mm

用户要求“前进920mm然后前进1600mm”，按紧接R13的末段距离修改实现：第19步950mm改为920mm，并追加第20步前进1600mm。开始工作时已向用户说明此解释。

最后顺序：第17步右转至绝对航向178.5°/20RPM → 第18步左移20mm/60RPM → 第19步前进920mm/50RPM → 第20步前进1600mm/50RPM → 停车、不重复。

两段直行保持地图178.5°，不额外增加定时等待；现有直线控制器仍在段末减速、确认完成，随后启动下一段。

前18步保持R13：第9步89.5°转弯20RPM；第11步660mm、第12步停车5秒、第13步1730mm、第14步停车1秒、第15步550mm、第16步右移30mm。第4步830mm/40RPM。无开头等待，IMU有效后PA0启动，PA0可停止，不执行机械臂动作。

配置 `TASK1_FINAL_FORWARD_MM=920.0f`、`TASK1_LAST_FORWARD_MM=1600.0f`；共20步。OLED `CAR TASK1 660 R14`，末尾依次显示 `FORWARD 920MM`、`FORWARD 1600MM`。

地图单元和真实协议/模拟UART、IMU、轮反馈集成回归通过：920mm完成后才启动1600mm、两段反馈目标与178.5°固定航向、20步结束停车、不重复。此前两次等待、20RPM转弯、横移与历史地图回归通过。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink；修改前备份 `tmp/before-task1-r14-20261007/`。

构建日志 `MDK-ARM/task1_r14_build_20261007.log`：0错误，6条既有OLED声明/换行警告。Code=30436，RO-data=4120，RW-data=100，ZI-data=7676。

已通过DAPLink烧录：退出码0，`Erase Done.Programming Done.Verify OK.`。日志 `MDK-ARM/task1_r14_dap_flash_20261007.log`。当前板上为R14小车程序，未代按PA0运行实车。
