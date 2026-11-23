# 2026-10-08：R20，第19步前进950mm

用户要求第19步由970mm改为950mm/50RPM，保持地图179°航向，其余保持R19。

末段：第17步固定179°/20RPM → 第18步左移30mm/60RPM → 第19步前进950mm/50RPM → 第20步确认停车后等1秒 → 第21步前进1610mm/50RPM → 停车、不重复。

配置 `TASK1_FINAL_FORWARD_MM=950.0f`；OLED `CAR TASK1 660 R20`，第19步显示 `FORWARD 950MM`。IMU有效后PA0启动，无开头等待、不执行机械臂动作。

地图单元和真实协议/模拟UART、IMU、轮反馈集成回归通过：950mm目标/反馈、179°固定航向、停车等待1秒后1610mm，以及完成停止不重复、其他既有路线。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink。修改前备份 `tmp/before-task1-r20-20261008/`。

构建日志 `MDK-ARM/task1_r20_build_20261008.log`：0错误、6条既有OLED声明/换行警告。Code=30460，RO-data=4120，RW-data=100，ZI-data=7692。

已通过DAPLink烧录：退出码0，`Erase Done.Programming Done.Verify OK.`。日志 `MDK-ARM/task1_r20_dap_flash_20261008.log`。当前板上为R20小车程序，未代按PA0运行实车。
