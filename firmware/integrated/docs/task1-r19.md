# 2026-10-07：R19，第19步前进970mm

用户要求第19步增加50mm：920mm改为970mm/50RPM，保持地图179°航向。第7步原有920mm不变。

末段：第17步固定179°/20RPM → 第18步左移30mm/60RPM → 第19步前进970mm/50RPM → 第20步确认停车后等1秒 → 第21步前进1610mm/50RPM → 停车、不重复。

其余保持R18。配置 `TASK1_FINAL_FORWARD_MM=970.0f`。OLED `CAR TASK1 660 R19`，第19步显示 `FORWARD 970MM`。IMU有效后PA0启动，无开头等待、不执行机械臂动作。

地图单元与真实协议/模拟UART、IMU、轮反馈集成回归通过：第19步970mm目标/反馈、179°航向保持、1秒等待后1610mm、完成停车不重复及其他既有路线。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink。修改前备份 `tmp/before-task1-r19-20261007/`。

构建日志 `MDK-ARM/task1_r19_build_20261007.log`：0错误、6条既有OLED声明/换行警告。Code=30460，RO-data=4120，RW-data=100，ZI-data=7692。

首次烧录日志 `MDK-ARM/task1_r19_dap_flash_20261007.log`：Keil Internal DLL Error，下载失败。随后重试成功：`MDK-ARM/task1_r19_dap_flash_retry_20261007.log`，退出码0，`Erase Done.Programming Done.Verify OK.`。当前板上为R19小车程序，未代按PA0运行实车。
