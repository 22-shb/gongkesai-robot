# 2026-10-07：R15，920mm与1600mm之间停1秒

用户要求增加定时等待，并明确选择1秒。末段顺序：第17步转至绝对178.5° → 第18步左移20mm → 第19步前进920mm → 新增第20步确认停车后等待1000ms → 第21步前进1600mm → 停车、不重复。

两段直行50RPM，保持地图178.5°。定时等待沿用 `MAP_WAIT_MS`，收到停车确认后计时；等待期间继续服务IMU、电机健康和PA0停车，不使用阻塞延时。

前19步保持R14，第12步5秒等待和第14步1秒等待也保留。两处转弯20RPM。无开头等待，IMU有效后PA0启动，不执行机械臂动作。

新增参数 `TASK1_FINAL_WAIT_MS=1000U`，共21步。OLED `CAR TASK1 660 R15`，新增等待显示 `STOP WAIT 1S`，然后显示 `FORWARD 1600MM`。

地图单元和真实协议/模拟UART、IMU、轮反馈集成回归通过：920mm完成停车后计时、停车未确认不开始计时、999ms不续行、等待至少1秒后启动1600mm、航向保持、21步最终停车且不重复；既有流程和历史地图回归通过。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink；修改前备份 `tmp/before-task1-r15-20261007/`。

构建日志 `MDK-ARM/task1_r15_build_20261007.log`：0错误、6条既有OLED声明/换行警告。Code=30460，RO-data=4120，RW-data=100，ZI-data=7692。

已通过DAPLink烧录：退出码0，`Erase Done.Programming Done.Verify OK.`。日志 `MDK-ARM/task1_r15_dap_flash_20261007.log`。当前板上为R15小车程序，未代按PA0运行实车。
