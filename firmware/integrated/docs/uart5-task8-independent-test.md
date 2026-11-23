> 2026-10-30更新：独立测试第11步TIM1_CH1目标由165度改为100度，UART5仍仅接收。构建日志MDK-ARM/task8_grab_test_rxonly100_build_20261030.log。

> 2026-10-30更新：按用户要求取消UART5发送字符8。独立测试目标UART5设为RX-only（115200/8N1、PD2），第12步终点停稳后直接DONE，屏幕UART5 RX ONLY；尚未实现接收缓存或像素误差解析。TIM1_CH1抓球目标改为165度（约1722us/50Hz），启动20度、CH2=0度及前段联动保持。回归改为验证整条路线不产生UART5发送，Keil日志MDK-ARM/task8_grab_test_rxonly165_build_20261030.log。下文原发送行为与150度为旧版记录。
# 独立UART5任务8完整联动测试（2026-10-30）

最新版本恢复用户要求的前段机械臂联动。仍使用独立项目MDK-ARM/gongkesai_task8_test.uvprojx及目标task8_grab_test，正式main与正式工程入口不变。详见[直接烧录操作说明](task8-standalone-project.md)。

## 时序

1. 人工确认零位后，第1步前进650mm实际启动时执行旧动作1，保留ArmAction1_Init的原示教目标（-140/-88/+556度），不会在Start时被新抓球角度覆盖。
2. 第2步左移580mm结束后，MapPath_PauseAfter(2)检查点确认底盘停止并等待旧机械臂动作完成。满足后调用Retract回到原零位，并在同轮Resume/Update开始第3步，恢复原“边走边回零”的行为。
3. 回零实际完成、ArmAction状态DONE且at_action1=false后，校验保持并通过SetActionOffsetsCdeg加载+260/-153/+625度目标；原base[]不改变。M1+260不改成-100，M3+625不取模。
4. 第3–10步沿原路线继续。若未回零/新目标未就绪却来到第11步，立即停止，防止错误姿态叠加。
5. 第11步左移50mm实际开始后，立即设置TIM1_CH1=150度并执行新目标；不使用ArmAction1_Start的5秒倒计时，不等待机械臂完成才前进。
6. 第12步继续660mm，终点确认底盘停止后UART5发送一次0x38，115200/8N1，无NUL/CR/LF。路线长度硬限12，不含原13步等待5秒或更后动作。
7. 发送后仍监控并完成机械臂抓球姿态，然后保持；没有最终自动收回，没有UART5像素误差接收/保存/解析。

舵机初始CH1=20度、CH2=0度；准备抓球时只改CH1=150度（约1611us，50Hz）。机械臂角度是相对人工零位的电机轴角度，新目标参数在tests/firmware/uart5_task8_test.h。

## 代码和边界

- tests/firmware/uart5_task8_test.c/h提供Init、Start、Update、Stop与状态。Init填入批准的新抓球参数；启动前可SetGrabPoseCdeg覆盖，但不会改变原早期动作。
- 模块只复用原动作执行器与真实地图服务，前段动作/回零/换目标均带状态门控。临时调用方需要初始化外设、机械臂与底盘，人工确认零位，持续驱动IMU/转弯/地图，并每轮调用Update。
- 独立main已经提供这个调用方、PA0启动/停止和OLED，不需要接入正式main，也不能与正式ArmChassisApp/ArmChassisSequence并行调用。
- 共享arm_action1.c/h的目标设置接口允许READY或DONE回零保持态设置新目标，继续要求zero_valid、at_action1=false和CheckHold通过，不改变base、不自动归零、不开启新运动、不写Flash；旧运动姿态处和MOVING均拒绝改目标。
- 故障或取消停止底盘与机械臂，保持轴使能承重；UART超时/取消不自动重发。没有重新确认零位、固定5秒保持或倒计时调用。

## 验证

原tests/run-host-tests.ps1和tests/run-uart5-task8-test.ps1均通过。新增/更新测试覆盖：650mm与旧机械臂同时启动；580mm完成但旧动作未完成时不提前回零/开始第3步；回零与第3步并行；回零完成后才加载新目标；未回零时阻止新抓球；第11步并发舵机/新机械臂，第12步到点只发一次0x38；无5秒或后续路线；时钟回绕、姿态复制、早期动作/回零/舵机/机械臂/底盘失败、取消和串口超时。

真实arm_action1.c+UART4协议测试执行原动作→返回原base→更换新目标→抓球动作，核对原动作3条、回零3条、新动作3条位置指令和三次同步触发，新段脉冲+2311/-1360/+5556，证明多圈和原base保持；禁止运动中或仍在旧动作姿态处改目标。

最新日志tmp/task8-restore-early-arm-20261030/full-host-tests.log、task8-tests.log及MDK-ARM/task8_grab_test_servo150_build_20261030.log。Keil完整固件0错误、6条既有OLED警告；Code=33628、RO=2448、RW=104、ZI=7608。独立HEX在MDK-ARM/task8_grab_test/task8_grab_test.hex，屏幕TASK8 FULL TEST。

正式main、app、原联动流程、路线、UART、舵机及正式工程/下载配置未改；共享机械臂目标设置接口的状态扩展为本次明确变更。备份与受保护文件SHA256见tmp/task8-restore-early-arm-20261030/。未烧录或实机运行。
