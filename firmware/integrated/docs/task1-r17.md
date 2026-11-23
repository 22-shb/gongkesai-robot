# 2026-10-07：R17，第17步固定航向179°

用户要求第17步固定航向由178.5°改为179°。配置 `PATH_ARC2_TARGET_HEADING_DEG=179.0f`，转速保持20RPM。第9步89.5°不变，因此第17步名义再右转89.5°。

末段：第17步原地右转至绝对地图179° → 第18步左移30mm/60RPM → 第19步前进920mm/50RPM → 第20步确认停车后等1秒 → 第21步前进1600mm/50RPM → 停车、不重复。两段直行均保持理论地图179°。

其余保持R16；无开头等待，IMU有效后PA0启动，PA0可停止，不执行机械臂动作。OLED `CAR TASK1 660 R17`。

地图单元和真实协议/模拟UART、IMU、轮反馈集成回归通过：179°绝对目标、转弯残差不改变后续179°航向、左移30mm、920mm/等待1秒/1600mm反馈与最终停车；既有流程及历史地图回归通过。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink；修改前备份 `tmp/before-task1-r17-20261007/`。

构建日志 `MDK-ARM/task1_r17_build_20261007.log`：0错误、12条既有OLED声明/换行警告。Code=30460，RO-data=4120，RW-data=100，ZI-data=7692。

已通过DAPLink烧录：退出码0，`Erase Done.Programming Done.Verify OK.`。日志 `MDK-ARM/task1_r17_dap_flash_20261007.log`。当前板上为R17小车程序，未代按PA0运行实车。
