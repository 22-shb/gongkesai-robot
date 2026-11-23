# 2026-10-18：R27，提高加速度并细分直行F6诊断

用户要求加速度再大一些，并报告第11步任务1前进660mm出现STRAIGHT FAILED、E2 F6 H0。尚未确认发生在起步、途中或终点，也没有实车内部MotionResult和距离/航向快照，不能断言物理根因已经确定或修复。

加速度调整：

- `ROBOT_MOTION_ACCEL_RPM_PER_S` 从80提高到120 RPM/s。原控制器使用同一个变化率限制直行速度上升/下降，所以软件减速变化率也同步提高；未改变减速区150mm和到位误差8mm。
- `TURN_CONFIG_MAX_RPM_PER_SEC` 从60提高到90 RPM/s。转弯减速变化率180 RPM/s、低速精修及稳定判断保留。
- `CHASSIS_MOTION_EMM_ACCEL_GRADE` 从10提高到100，用于底盘Emm位置命令及速度发送；这是驱动协议档位，不是100 RPM/s。

R26速度和路线保持：当前第18步固定178.75°转弯30 RPM，其余运动步骤100 RPM，等待/PA1步骤停车。22步、各段距离、固定航向、PA1高1秒及故障停车保持。

F6是地图层的直行未达标汇总，H0只是地图最近一次HAL操作OK；H0不表示位置或航向达标。真实直行控制中，越过目标超过容差会生成MotionResult=8（OVERSHOOT）；停稳后距离超差、航向误差过大或修正次数耗尽等生成9（FINAL_ERROR）。两者均可能映射为E2 F6 H0。已有主机故障注入分别重现R8和R9并验证故障快照在停止后保留，但不等同于重现本次实车故障。

R27将冻结的 `straight_fault.result` 加到故障底行，例如 `FAULT E2 F6 H0 R8`，R8第三行显示DIST OVERSHOOT，R9显示END ERROR。没有根据F6直接放宽判定或跳过任务。

验证：完整主机回归通过；地图/模拟UART线帧检查底盘Emm加速度档位100、22步流程、PA1及最终停车；超调、终点误差、IMU/通信/超时保护通过。新增660mm直行测试验证120 RPM/s速度斜坡、每20ms增2.4 RPM及最高100 RPM。未实车测试。

OLED版本 `CAR TASK1 660 R27`。工程 `MDK-ARM/gongkesai.uvprojx`，目标gongkesai；构建日志 `MDK-ARM/task1_r27_build_20261018.log`。本次不烧录，用户自行烧录。修改前备份 `tmp/before-task1-r27-20261018/`。

构建完成：0错误、12条既有OLED声明/换行警告；Code=31988、RO=4120、RW=100、ZI=7708。生成MDK-ARM/gongkesai/gongkesai.hex，未烧录。