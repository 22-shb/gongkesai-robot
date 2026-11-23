# 2026-10-07：R12，178.5°转弯后左移20mm、前进800mm

用户在R11基础上追加最后两步：转到178.5°后，向左移动20mm，再前进800mm。两段均为转弯后的小车自身坐标方向。

当前后段：第9步右转至89.5°（20RPM）→ 第10步左移50mm → 第11步前进660mm → 第12步确认停车后等待5秒 → 第13步前进1730mm → 第14步确认停车后等待1秒 → 第15步前进550mm → 第16步右移30mm → 第17步右转至绝对地图178.5°（20RPM）→ **第18步左移20mm（60RPM）→ 第19步前进800mm（50RPM）→ 停车、不重复**。

第4步保持830mm/40RPM。后段所有直行50RPM，两处转弯20RPM，其余横移60RPM。无开头等待，IMU有效后PA0启动，PA0可停止，不执行机械臂动作。最终800mm保持理论地图178.5°；未恢复旧2550mm。

新增参数：`TASK1_FINAL_LEFT_MM=20.0f`、`TASK1_FINAL_FORWARD_MM=800.0f`。当前任务路线共19步。OLED `CAR TASK1 660 R12`，最后直行显示 `FORWARD 800MM`。

地图单元和真实协议/模拟UART、IMU、轮反馈集成回归通过：追加顺序、左移20mm的四轮方向和255个Emm脉冲、横移确认停车后才启动800mm、保持178.5°航向、800mm反馈完成停车、不重复；此前5秒/1秒等待和两次20RPM转弯及历史14步地图也通过。

工程 `MDK-ARM/gongkesai.uvprojx`，目标 `gongkesai`，DAPLink。修改前代码、测试及HEX备份：`tmp/before-task1-r12-20261007/`。

构建日志 `MDK-ARM/task1_r12_build_20261007.log`：0错误，6条既有OLED声明/换行警告。Code=30376，RO-data=4120，RW-data=100，ZI-data=7660。

已通过DAPLink烧录：退出码0，`Erase Done.Programming Done.Verify OK.`。日志 `MDK-ARM/task1_r12_dap_flash_20261007.log`。当前板上为R12小车程序，未代按PA0运行实车。
