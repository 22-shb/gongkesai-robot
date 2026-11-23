> 2026-10-31更新：正式gongkesai/R41第2步左移580→565mm，第8步前进920→950mm，限定CHASSIS_ROUTE_R41宏。独立测试版仅将第11步TIM1_CH1抓球角度100→70度，UART5保持RX-only。分别构建正式和task8_grab_test目标，未烧录。

# 可烧录的独立完整抓球测试工程

打开MDK-ARM/gongkesai_task8_test.uvprojx，目标task8_grab_test。入口为tests/firmware/uart5_task8_main.c，正式Core/Src/main.c和正式gongkesai工程未改。

## 操作

1. 打开新工程，确认目标task8_grab_test，重新编译并由用户用DAPLink下载。
2. 上电扶好机械臂，测试沿用三轴松开、人工摆物理零位的流程；舵机初始CH1=20度、CH2=0度。
3. 屏幕应为TASK8 FULL TEST。IMU准备好后按PA0确认人工零位并开始；运行中再按PA0停止，新一轮需复位。

## 完整动作

- 第1步前进650mm时，同时执行原机械臂动作1（原默认电机轴偏移M1=-140度、M2=-88度、M3=+556度，速度/加速度保持）。
- 第2步左移580mm，机械臂继续原动作。左移结束后停在原检查点，必须等原动作到位；随后机械臂回到最初人工确认的零位，同时开始第3步斜移并继续后续路线。
- 回零完成后，才允许把执行器目标换成新抓球姿态M1=+260、M2=-153、M3=+625度。该设置不会立即运动，不重新采集零位，不折算多圈。
- 第10步右转到地图89.5度后，第11步左移50mm实际开始时，CH1设100度并执行新的机械臂抓球姿态。
- 第12步继续前进660mm，到终点停稳后，UART5保持115200/8N1仅接收，取消发送字符8。没有5秒等待，不执行后续路线，不处理像素误差接收。
- 到终点后机械臂如仍在运动则继续到位保持，不自动收回最终抓球姿态。前面原动作的回零仍执行。

若前段机械臂回零未完成便走到新抓球动作，测试故障停止，不盲目转到新目标。全部阶段沿用故障/停止监控。原第2步检查点等待的是机械臂实际到位，不是固定5秒计时。

UART5 RX=PD2，测试目标关闭TX发送。仅启用硬件接收，尚未增加像素误差接收缓存或解析。终点屏幕显示UART5 RX ONLY。TIM1_CH1=PE9，CH2=PE11。零位基准始终为本次PA0确认时的电机累计反馈，仅存RAM，不写Flash/不自动寻零。

## 构建与验证

- 项目：MDK-ARM/gongkesai_task8_test.uvprojx。
- 目标：task8_grab_test。
- HEX：MDK-ARM/task8_grab_test/task8_grab_test.hex。
- AXF：同目录task8_grab_test.axf。
- 最新日志：MDK-ARM/task8_grab_test_rxonly100_build_20261030.log。
- 调试下载配置：继承原CMSIS-DAP设置；本次没有连接或烧录硬件。

最新构建结果见上述日志。新模块完整12步回归及原有完整主机回归通过。真实UART4协议验证了旧动作→回零→新动作三段顺序，新动作+2311/-1360/+5556脉冲，RAM零位不变。

共享ArmAction1_SetActionOffsetsCdeg接口仅增加DONE且已回零并保持时可设置下一目标，仍拒绝运动中、旧动作姿态处或未确认零位的设置。旧动作默认值和原正式联动流程不变。正式main/app/联动入口、路线、舵机、正式uvprojx/uvoptx未改；共享usart.c仅在UART5_TASK8_STANDALONE_TEST宏下将UART5设为RX模式，正式目标仍为TX_RX，快照见tmp/task8-restore-early-arm-20261030/protected-file-hashes.json。测试输出独立，不覆盖正式HEX。本次未烧录、未实机验证。
