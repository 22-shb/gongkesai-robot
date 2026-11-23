# 在小车程序中调用动作 1

函数实现位于 `Core/Src/arm_action1.c`，声明位于 `Core/Inc/arm_action1.h`。原 PA0 单臂调试程序继续使用原来的 5 秒倒计时和往返操作。用户要求的 PA0 小车联动现已接入原 `gongkesai.uvprojx` 的 `gongkesai` 目标，一次烧录包含两部分，见 [联动说明](arm-chassis-sequence.md)。

## 调用接口

```c
#include "arm_action1.h"

/* 小车开始移动的事件中调用一次；此前必须已确认固定物理零点。 */
bool accepted = ArmAction1_Execute();

/* 主循环每轮调用，和小车的更新函数一起运行。 */
ArmAction1_Update(HAL_GetTick());
```

`ArmAction1_Execute()` 固定执行动作 1，没有 5 秒倒计时，也不会交替返回初始姿态。调用时验证三轴持位，发送三条 UART4 缓存位置指令，再同步启动。目标偏移仍为 M1 +204.62°、M2 -201.62°、M3 +682.27°（电机轴角度），速度 18/18/60 RPM，加减速档位 180。

- 返回 `true`：已发送运动指令并进入 `ARM_ACTION_MOVING`，或已完成动作 1 且持位复查通过。发送成功不等于实际到位。
- 返回 `false`：尚未确认零点、正在运动/倒计时、已经停止，或发生故障。用 `ArmAction1_GetStatus()` 查看状态和故障。
- 运动中重复调用不发送新指令；到达动作 1 后重复调用只检查持位，不反向、不重新运动。
- 完成以 `ArmAction1_GetStatus()->state == ARM_ACTION_DONE` 且 `at_action1 != 0` 为准。
- UART 查询/发送仍有有限等待；函数不等待整段运动完成。必须在主循环调用，不能在中断里执行，也不能与另一个 UART4 调用者并发。

## 上电准备

每次复位或电机断电后都需要重新对齐同一个物理初始姿态。不要在小车开始移动时才自动把任意姿态当成零点。

1. 初始化 USART2、USART3、UART4（PC10 TX、PC11 RX），调用 `ArmMotor_Init()`，检查 `HAL_OK`。
2. 保持小车静止，托住机械臂，调用 `ArmMotorRelease_All()`；检查结果 `HAL_OK` 且 `released_mask == 7`，然后手动对齐固定初始姿态。
3. 调用一次 `ArmAction1_Init()`。用户确认对齐后，在主循环中调用 `ArmAction1_ConfirmZero()`，检查返回 `true`。这一步记录 RAM 基准并锁住三轴，不执行动作。
4. 确认后移开手。以后在“小车开始移动”的事件中调用 `ArmAction1_Execute()`；运行中不要再次 `Init()` 或重新捕获零点。

初始化及零点确认是单独的准备步骤。启动函数不会代替人确认物理姿态，也不会自动松轴。

## 后续联动接法

下面是单次前进的基础调用示例。当前完整联动工程使用 `ArmChassisSequence_*` 协调 65 cm 后等待 5 秒，再调用 `ArmAction1_Retract()` 并恢复路线。

下面展示使用现有底盘 API 的调用位置，尚未写入当前小车启动流程。`distance_mm`、`rpm`、`accel` 使用所选小车路线的参数。两套指令先后通过不同串口发出，实际启动存在串口事务间隔。

```c
/* 已完成上述准备，主循环处理一次“小车首次出发”的事件。 */
if (ChassisMotion_ForwardDistanceMm(distance_mm, rpm, accel) == HAL_OK) {
    if (!ArmAction1_Execute()) {
        /* 启动失败时先请求两部分停止，马上服务底盘停止。 */
        ChassisMotion_RequestStop();
        ArmAction1_Stop();
        (void)ChassisMotion_Service(HAL_GetTick());
    }
}

/* 每轮主循环：保留原底盘/导航更新，并更新机械臂。 */
ArmAction1_Update(HAL_GetTick());
if (ArmAction1_GetStatus()->state == ARM_ACTION_FAULT ||
    ArmAction1_GetStatus()->state == ARM_ACTION_STOPPED) {
    ChassisMotion_RequestStop();
    (void)ChassisMotion_Service(HAL_GetTick());
}
```

后续联动还需将底盘故障/人工停止转给 `ArmAction1_Stop()`，并停止路线调度，避免后续路段重新启动。机械臂接口本身只控制 UART4，不会启停底盘。

当前 `main.c` 的 arm-only 程序停留在 `Arm_ReadOnly_Run()`，不会进入小车启动代码。正式接入时需要选择底盘构建模式、将 `arm_action1.c` 加入该目标，并在小车主循环更新机械臂。仅在现有 arm-only 工程中新增一行调用，不能让小车运行。

## 验证

严格 GCC 动作测试通过：立即启动、无隐式标零、非零上电基准、多圈目标、忙时拒绝重复、完成后不反向、返回零点后再次执行固定动作、通信/失能/位置/部分缓存发送失败及停止后拒绝启动。原 PA0 倒计时往返和故障测试同时通过。函数封装尚未在实物上调用验证。

2026-10-07 Keil 独立动作工程编译 0 错误、6 条原有 OLED 头文件警告，日志 `MDK-ARM/arm_action1_api_build_20261007.log`。Code 17928 + RO-data 3724 字节，静态 RAM RW 108 + ZI 6548 字节。输出存档 `MDK-ARM/arm_A1_PA0_R4_API.hex`，SHA256 `698E555FF9B768702CF505E2D1A16E44DE30A63D06C2AC1BA44E85C4AE8A77DB`。该工程仍运行 PA0 调试流程；封装函数在后续小车调用时使用。原 `arm_A1_PA0_R4_FAST.hex` 校验保持不变。
