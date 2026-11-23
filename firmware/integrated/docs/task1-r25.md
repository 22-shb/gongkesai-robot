# 2026-10-18：R25，路线运动步骤统一100 RPM

用户在核对R24的速度表后要求全部提高到100。当前启用 `CHASSIS_TASK1_TEST_MODE=1` 的22步路线中，18个运动步骤的设定速度统一100 RPM，包括第4步前进、第5步0°校准、第9/18步转弯，以及所有直行、横移、斜行。第12/14/15/21步仍停车执行等待或PA1脉冲，rpm=0。

配置修改：`PATH_SPEED_RPM`、`PATH_FORWARD2_RPM`、`PATH_FORWARD5_RPM`、`PATH_FORWARD6_RPM`、`PATH_TURN1_RPM`、`PATH_TURN2_RPM`、`TASK1_SPEED_RPM`、`TASK1_POST_TURN_LEFT_RPM` 均为100。新增 `PATH_ZERO_ALIGN_RPM=100` 替换地图第五步原有字面量5。转弯请求校验上限 `TURN_CONFIG_MAX_WHEEL_RPM` 从30提高到100，以允许路线中的100 RPM请求。

100 RPM是运动设定/上限，并非全程固定实测转速。保留原有加减速、角度误差控制、3°以内低速控制及最多5 RPM的精修；零度小角校准可能全程低于设定上限。各段距离、89.5°/178.75°固定航向、PA1高1秒及等待时间、故障停车不变。R24的故障名称及E/F/H码保留；OLED版本 `CAR TASK1 660 R25`。未使用的弧线外轮参数仍45 RPM，不属于当前路线。

验证：完整主机回归通过，包含地图、模拟UART线帧/IMU/轮反馈的22步流程、PA1脉冲及故障保护。地图单元逐步断言全部运动步骤100、停车步骤0；集成期望线帧更新为100，转弯输出不超过100且可超过原30。另新增转弯边界测试：100接受、101拒绝、控制输出可超过30，接近目标时仍低速。上述均为软件测试，未执行实车测试。

编译目标 `gongkesai`，工程 `MDK-ARM/gongkesai.uvprojx`。按用户先前选择，本次仅编译，不烧录。构建日志 `MDK-ARM/task1_r25_build_20261018.log`。

构建完成：0错误、12条既有OLED声明/换行警告；Code=31876、RO-data=4120、RW-data=100、ZI-data=7708。生成MDK-ARM/gongkesai/gongkesai.hex，本次未烧录。