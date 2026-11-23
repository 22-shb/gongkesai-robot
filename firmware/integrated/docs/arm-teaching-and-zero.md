# 机械臂示教、只读与零点

用户已确认三个轴均能低速运动、返回原位并显示 DONE HOLD。地址 1=底座、2=小臂、3=大臂。下一阶段是示教动作，暂不需要通过杆长或传动比计算末端坐标。

## 先切到只读

推荐打开独立工程 `MDK-ARM/gongkesai_readonly.uvprojx`，只有一个目标，已沿用用户能够成功下载的 ST-Link 配置，输出 `MDK-ARM/arm_readonly_stlink/arm_readonly_stlink.hex`。顶部应显示 `ARM READ PC10/11`。原工程默认 `gongkesai` 目前也已改为只读；1、2、3 号专用运动目标保留原行为。

### 使用现有 Keil 和 ST-Link 烧录

1. 保持此前测试电机时的 ST-Link 下载器连接，给主板供电。
2. 打开 `D:\HAL_project\gongkesai\MDK-ARM\gongkesai_readonly.uvprojx`。它是新建的独立工程，用于避免原已打开工程缓存旧下载器选择；原 `arm_readonly` 曾实际保存为 ULINK，尽管 ST-Link 本身在 `gongkesai` 中可用。独立工程的 Debug 和 Utilities 都配置 ST-Link，沿用已有 STM32F407 Flash 算法。
3. 独立工程只有一个 `gongkesai` 目标，已固定为只读，无需切换目标。它的项目文件名为 `gongkesai_readonly.uvprojx`，不要与原 `gongkesai.uvprojx` 混淆。
4. 按 F7（Project → Build Target），等输出显示 0 Error(s)。原有 OLED 头文件警告不影响本次生成固件。
5. 按 F8（Flash → Download），等待下载完成；无需在 Keil 中单独打开 HEX 文件。
6. 按主板 RESET 键，确认 OLED 显示 `ARM READ PC10/11`，三行 M1/M2/M3 读数更新。

快捷键依据：[Keil 官方快捷键说明](https://www.keil.com/support/man/docs/uv4/uv4_dg_shortkeys.asp)。修改前的调试选项备份为 `MDK-ARM/gongkesai.before-readonly-stlink.uvoptx.bak`。仅核对了配置文件，助手未执行下载或烧录；若下载报错，需要根据实际错误继续排查。

如果旧工程当前界面仍显示 ULINK，使用 Alt+F7 → Debug，将右侧调试器选择为 `ST-Link Debugger`；Utilities 勾选 `Use Debug Driver`，使下载使用同一调试器，再点 OK。[Keil Utilities 官方说明](https://www.keil.com/support/man/docs/uv4cl/uv4cl_dg_flashutil.htm)

软件验证：独立工程 0 错误、18 条原有 OLED 头文件警告；主机只读测试通过。AXF 中只读循环存在，机械臂运动测试入口不存在。新 HEX SHA256 为 `A628D5CD766C21D372A27437A86C9168EEACC6BC5D65BA62E9F2D01B20A91C64`，与此前 PC10/PC11 只读固件一致。Flash 为 Code 14510 + RO-data 3706 字节，静态 RAM 为 RW 88 + ZI 6288 字节；未测量实物栈峰值、功耗，也未执行实物下载。

原工程当前默认 `gongkesai` 也已重建为只读，0 错误、18 条原有 OLED 头文件警告；其 AXF 同样不含机械臂运动测试入口，HEX 与独立工程一致。日志分别为 `MDK-ARM/arm_readonly_stlink_build_20261007.log` 与 `MDK-ARM/arm_default_readonly_stlink_build_20261007.log`。

只读程序不向机械臂发送使能、运动、清零或回零指令；底盘仍逐轮停止并失能。机械臂是否锁轴取决于驱动器自身配置/使能状态，只读不等于松轴。手动调整前需要支撑承重关节并正确失能，不能强掰锁住的轴；现有只读固件没有失能按钮。

用户确认用手无法调整后，新增独立 [三轴松轴示教工程](arm-hand-teach.md)：`MDK-ARM/gongkesai_hand_teach.uvprojx`。这个项目按用户明确要求上电失能三个轴，再读取位置，适合托住机械臂后手动示教；它与只查询的 `gongkesai_readonly.uvprojx` 分开。

OLED 显示的 M1/M2/M3 是累计电机轴角度，不是机械关节角度。

## 记录姿态与决定动作

将初始姿态、抓取前上方姿态、抓取姿态、抬起姿态、放置姿态分别记为独立动作点。路径也要示教：两个端点合适并不代表中间路径不会碰到车身。先选定一段路径，低速逐轴验证，再确定哪些轴可以一起运动。

在 Keil 调试 Watch 中加入：

- `arm_capture_request`
- `arm_capture_status`
- `arm_capture_valid`
- `arm_initial_pose`

机械臂停稳后，将 `arm_capture_request` 设为 1 并运行程序。等待请求变为 0，确认 `arm_capture_status == 0`（HAL_OK）且 `arm_capture_valid == 1`。展开 `arm_initial_pose.axis[0..2].position_units`，依次记录底座、小臂、大臂三个带符号的原始位置值。每次抓取会覆盖上一份 RAM 记录，必须自行将不同动作点分别抄下；复位或断电后 RAM 记录丢失。

动作表至少需要每个点的三个目标位置、各轴速度、到位条件、停留时间及前后顺序。当前只读固件可以抓取一个姿态，但尚未实现多点存储、点动菜单或动作表回放。现有测试固件只执行有限往返，不能直接用于示教任意姿态。

## 标定零点

先选一个能够重复摆出的机械参考姿态，用车身/底座的标线、定位块或夹具确定它。零点是人为定义的参考姿态，不一定要把大臂或小臂拉直，更不需要让电机撞到机械极限。

可以把该姿态的三个读数记录为软件零点，后续使用 `当前位置 - 对应轴零点记录` 表示相对位置。这样不会改变驱动器坐标；现有抓取只保存记录，尚未自动进行该减法或零点显示。

若要直接清零驱动器累计坐标，底层已有 `ZDT_ClearPosition`。在初始化完成、三轴停稳后，由主循环分别调用，检查返回值，并重新读取每轴位置确认接近 0：

```c
ZDT_ClearPosition(ZDT_BUS_ARM, 1);
ZDT_ClearPosition(ZDT_BUS_ARM, 2);
ZDT_ClearPosition(ZDT_BUS_ARM, 3);
```

以上是集成位置和接口示例，不是当前只读固件已提供的用户操作。发送成功只证明主控发送完成，必须核对驱动器反馈。清零会改变累计坐标，之前基于旧坐标记录的动作点需要重算或重新示教。不要在每次开机时不核对实际姿态就清零。

清零命令为 `Addr 0A 6D 6B`，它将当前位置定义为累计坐标零；不能据此保证断电后的同一机械零点。单圈回零零点使用另一个命令 `Addr 93 88 01 6B`，可存入驱动器，但仅保存单圈参考，不能区分减速机构中重复的电机圈数。是否支持掉电多圈记录取决于真实板卡和供电配置，当前未核实这项能力，不能自动采用掉电回姿态。

依据：[张大头 X42S 手册 V1.0.5 公开副本](https://www.scribd.com/document/1077494978)，5.2.3、5.4.1 及 1.2 节。本次只阅读说明，未向实物发送清零、保存零点或回零命令。

目前没有原点传感器，下一步可先在同一次电机上电期间完成参考姿态标定、示教和重复运动；每次电机重新上电后先重新建立机械参考。若要可靠自动恢复，需要确认全工作范围内的电机转数及位置唯一性，并建立可跨断电识别的基准。
