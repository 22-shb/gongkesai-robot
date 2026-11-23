# 三轴松轴手动示教

用户确认只读运行正常但用手无法移动，并明确要求三个轴都松开。本独立工程用于该手动示教需求，纯只读工程保留原先的查询行为。

## 烧录

**在下载、复位或上电之前托住大臂和小臂。程序运行后会失能三个机械臂电机，不再提供保持力矩。**

1. 在 Keil 使用 Project → Open Project 打开 `D:\HAL_project\gongkesai\MDK-ARM\gongkesai_hand_teach.uvprojx`，沿用已成功烧录只读版的 ST-Link 配置。独立工程只有一个明确命名的 `arm_hand_teach` 目标。
2. 原 `gongkesai.uvprojx` 也已加入 `arm_hand_teach` 目标；重新打开工程后可在顶部下拉框选择。其编译定义含 `ARM_READ_ONLY_MODE=1,ARM_SINGLE_MOTOR_TEST_MODE=0,ARM_MANUAL_RELEASE_ON_BOOT=1`。Keil 已打开工程可能保留旧目标列表，推荐直接打开新的独立工程以免旧设置覆盖磁盘更新。
3. F7 编译、F8 下载；程序运行后 OLED 顶部显示 `ARM HAND PC10/11`。
4. 等待三行分别显示 `FREE`，再轻轻手动调整；`HOLD` 表示该轴仍使能，`TIMEOUT/ERROR` 表示无法确认当前状态。

输出 HEX 为 `MDK-ARM/arm_hand_teach/arm_hand_teach.hex`。

## 行为

- 底盘四轮先逐一停止并失能；主控发送异常时不启动机械臂松轴流程。
- 等驱动器启动，先单播读取机械臂地址 1/2/3 的状态。任一预检读取失败，三个机械臂都不发送松轴指令。
- 向三个机械臂地址逐一发送停止。所有停止发送成功后，逐一发送 `Addr F3 AB 00 00 6B`（失能、立即执行）。
- 每轴失能后等 20 ms 并查询状态，最多三次确认使能 bit0 清除。只靠发送 HAL_OK 不认定松轴成功。
- 之后继续读取三个轴的位置及状态，不发送运动、使能、清零、回零或永久配置写入。上电失能仅执行一次，不在主循环持续重复。
- 位置行中的 `FREE/HOLD` 基于当前完整成功样本；底部 `UNLOCK FAIL H… MASK…` 表示松轴失败或仅部分成功。掩码 bit0/1/2 分别表示地址 1/2/3 已验证失能，7 表示全部。
- 若某次失能发送或验证失败，可能部分轴已经松开。程序保留这种状态并显示错误，不自动重新使能、不自动重试。
- 该模式每次复位/上电均重新执行松轴流程，没有自动锁回功能。机械传动自身的摩擦/阻力不会因失能消失；即使显示 FREE 也不要强行扳过机械阻挡。

## 姿态记录

用户提供的动作照片及读数保存在 [机械臂手动示教记录](arm-taught-poses.md)。

手动停稳后使用已有 `arm_capture_request=1`，确认 `arm_capture_status=HAL_OK` 与 `arm_capture_valid=1`，记录 `arm_initial_pose.axis[0..2].position_units`。这仅为 RAM 中的位置抓取，不是 Flash 存储或驱动器零点标定；每次抓取覆盖上一组，复位丢失。详细说明见 [示教与零点](arm-teaching-and-zero.md)。

## 软件验证

`tests/arm_motor_release_smoke.c` 经真实共享驱动组帧验证，只允许 UART4、地址 1/2/3 的查询、停止和失能帧；验证所有停止先于任何失能、失能使能参数必须为 0、预检失败不松轴、停止失败不失能、部分发送失败、驱动拒绝失能、失能后反馈超时及已失能状态。测试不替代实物验收。

2026-10-07：全部 12 组主机测试及地图配置边界检查通过。手动示教工程 Keil 构建 0 错误、18 条原有 OLED 头文件警告；日志 `MDK-ARM/arm_hand_teach_build_20261007.log`。核对 AXF 确认上电调用 `ArmMotorRelease_All`，且不含往返测试入口。Code 15110 + RO-data 3706 字节，静态 RAM 为 RW 88 + ZI 6304 字节。手动示教 HEX SHA256：`952E7847E531BD54E38D8D1427C419DED8AAAD5069ADA972A6A16BFEFD3B402A`。未烧录、未测量实物栈峰值或功耗。

纯只读独立工程也重新编译通过，0 错误、6 条原有 OLED 警告，日志 `MDK-ARM/arm_readonly_after_hand_teach_build_20261007.log`；AXF 不含松轴或往返测试入口，HEX 与此前只读版本完全一致。纯只读工程仍不会主动解除锁轴。

将目标明确命名并加入主工程后，主工程的 `arm_hand_teach` 再次构建通过，0 错误、18 条原有 OLED 警告；日志 `MDK-ARM/arm_hand_teach_named_target_build_20261007.log`。主工程和独立工程中的手动目标设置完全一致，ST-Link 设置均保留，HEX 与上述版本内容一致。
