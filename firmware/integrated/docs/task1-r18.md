# 2026-10-07：R18，最后一步1610mm

用户要求最后一步向前再加10mm，第21步由1600mm改为1610mm，50RPM。保持理论地图179°航向，其余步骤保持R17。

末段：第17步原地转至179°/20RPM → 第18步左移30mm/60RPM → 第19步前进920mm/50RPM → 第20步确认停车后等1秒 → 第21步前进1610mm/50RPM → 停车、不重复。

配置 `TASK1_LAST_FORWARD_MM=1610.0f`。OLED `CAR TASK1 660 R18`，最后直行显示 `FORWARD 1610MM`。

地图单元和真实协议/模拟UART、IMU、轮反馈集成回归通过：1610mm目标和反馈完成、179°固定航向、1秒等待及最终停车不重复，其他既有路线也通过。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink。IMU有效后PA0启动，无开头等待，不执行机械臂动作。修改前备份 `tmp/before-task1-r18-20261007/`。

构建日志 `MDK-ARM/task1_r18_build_20261007.log`：0错误、6条既有OLED声明/换行警告。Code=30460，RO-data=4120，RW-data=100，ZI-data=7692。

已通过DAPLink烧录：退出码0，`Erase Done.Programming Done.Verify OK.`。日志 `MDK-ARM/task1_r18_dap_flash_20261007.log`。当前板上为R18小车程序，未代按PA0运行实车。
