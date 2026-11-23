# 2026-10-07：R16，第18步左移30mm

用户要求第18步向左横移从20mm改为30mm，其余21步流程保持R15。

末段：第17步转至绝对地图178.5°/20RPM → 第18步左移30mm/60RPM → 第19步前进920mm/50RPM → 第20步确认停车后等待1秒 → 第21步前进1600mm/50RPM → 停车、不重复。

配置 `TASK1_FINAL_LEFT_MM=30.0f`，OLED `CAR TASK1 660 R16`。无开头等待，IMU有效后PA0启动，PA0可停止，不执行机械臂动作。

地图单元和真实协议/模拟UART、IMU、轮反馈集成回归通过：第18步左移30mm及四轮实际协议方向/382个Emm脉冲，后续920mm/1秒等待/1600mm、178.5°航向保持、完成停车不重复。其他既有流程及历史地图回归通过。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink；修改前备份 `tmp/before-task1-r16-20261007/`。

构建日志 `MDK-ARM/task1_r16_build_20261007.log`：0错误、6条既有OLED声明/换行警告。Code=30460，RO-data=4120，RW-data=100，ZI-data=7692。

已通过DAPLink烧录：退出码0，`Erase Done.Programming Done.Verify OK.`。日志 `MDK-ARM/task1_r16_dap_flash_20261007.log`。当前板上为R16小车程序，未代按PA0运行实车。
