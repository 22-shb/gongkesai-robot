# 三轴逆解，直接使用

把 `arm_ik.c`、`arm_ik.h` 加进工程即可。纯 C99，使用 `<math.h>`，不依赖 HAL 或串口配置。

`gongkesai/MDK-ARM/gongkesai.uvprojx` 现在另有独立的 `arm_ik_probe` 目标，按键采参考后试验 C 点下降 10 mm。操作见 [机械臂逆解小幅试验](../gongkesai/docs/arm-ik-probe.md)；比赛目标 `gongkesai` 仍保留现有示教动作。

默认 AB=BC=120 mm，减速比4.5，按你的连杆机构使用大臂、小臂的绝对俯仰角。M1=底座，M2=小臂，M3=大臂。它是理想平行四边形模型，实物零位和传动误差需要你标定。

## 最短调用

```c
ArmIK_Config cfg;
ArmIK_Result result;

/* 先摆到：底座正前、大臂竖直、小臂水平向外。
 * 读此刻的三个电机角度，作为 m1_ref、m2_ref、m3_ref。 */
ArmIK_Init(&cfg, m1_ref, m2_ref, m3_ref);

/* 输入末端安装轴 C 的 XYZ，单位 mm。 */
if (ArmIK_Solve(&cfg, x_mm, y_mm, z_mm,
                ARM_IK_ELBOW_NEGATIVE, &result) == ARM_IK_OK) {
    /* result.motor_deg[0] -> M1 绝对目标，电机轴度数
     * result.motor_deg[1] -> M2 绝对目标，电机轴度数
     * result.motor_deg[2] -> M3 绝对目标，电机轴度数
     * 你再转换成驱动器要求的位置单位或脉冲数。 */
}
```

输入原点位于底座竖直回转轴上、与 A 同高；X 向车头、Y 向左、Z 向上。A 在回转轴上的径向偏移默认0，如实际存在偏移，修改 `cfg.shoulder_offset_mm`。输入是毫米，不是视觉像素。

如果摆出的参考姿态不严格是 0/90/0 度，可以修改 `base_ref_deg`、`shoulder_ref_deg`、`forearm_ref_deg`，其中小臂角是相对水平线的绝对角，不能填肘关节相对角。

你可以在这一个已知参考姿态上电，使三个参考读数都为0；若在任意姿态上电，则先摆回已知参考姿态，再读取当前值传给 Init。每次电机重新上电或清零后都重新采参考。不要把之前拍照的旧读数永久写进去。

## 核心公式

```text
r = sqrt(x*x+y*y) - shoulder_offset
D = (r*r+z*z-120*120-120*120)/(2*120*120)
gamma = branch * acos(D)
alpha = atan2(z,r) - atan2(120*sin(gamma),120+120*cos(gamma))
beta = alpha + gamma
theta = atan2(y,x)

M1 = M1_ref + 4.5*(theta-theta_ref)
M2 = M2_ref + 4.5*(beta-beta_ref)
M3 = M3_ref - 4.5*(alpha-alpha_ref)
```

三角函数内部用弧度；输出和配置均为度。两种 branch 是两套数学构型，应按实物限位选择，程序不自动决定哪一套能安全运动。

当前示教电机轴偏移 M1 −140°、M2 −88°、M3 +556°，在上述**默认参考姿态与默认尺寸仅作假设**时，正算得到 C 约为 `(182.4, -110.1, -106.5)` mm；用 `ARM_IK_ELBOW_POSITIVE` 逆算能还原这组三轴角度。负分支对同一点得到不同的 M2/M3 角度。此回代只证明公式与分支一致，不能证明实物零位、连杆尺寸、方向或限位正确；未标定前不要将该坐标直接用于驱动机械臂。

基座角取 atan2 的 -180～180 度；跨越这个边界时需要你选择连续的基座解/轨迹，不能把角度跳变当作小步运动。电机目标保留多圈度数，不能简单对360取余。

## 一个能手算验证的例子

在已知参考姿态上电，读数均为0。C 目标 `(120,0,-120)`，负分支得到大臂水平、小臂竖直向下：

```text
M1 =    0 度
M2 = -405 度
M3 = +405 度
```

`example.c` 只打印此结果，不发送电机指令。`ArmIK_Forward()` 可以把同一参考系的三个电机读数换回 C 的 XYZ。

失败时结果保持原值，必须先检查返回值，不能把上次结果当成本次新解。超出几何可达范围返回 `ARM_IK_OUT_OF_REACH`；目标位于底座竖直轴上时底座方向不唯一，返回 `ARM_IK_BASE_AXIS_UNDEFINED`。

夹爪没装前先计算 C；装好后先从球心坐标减去变换后的夹爪偏移，再逆解。你目前球心相对 A 高度 -138.3 mm，并不自动等于 C 的目标高度。

## 编译检查

```text
gcc -std=c99 -Wall -Wextra -Werror -pedantic arm_ik.c test_arm_ik.c -lm -o test_arm_ik.exe
test_arm_ik.exe
gcc -std=c99 -Wall -Wextra -Werror -pedantic arm_ik.c example.c -lm -o example.exe
example.exe
```

该模块只求角度，不包含实际关节限位、碰撞检查、轨迹或电机通讯。主机数值检查与目标芯片编译结果不能替代实物验证。

2026-10-29 验证：主机 GCC 以 C99、`-Wall -Wextra -Werror -pedantic` 编译通过；已知姿态、非零参考、径向安装偏移、非法/不可达输入检查及 3640 组网格分支解回代通过。示例输出 M1=0、M2=-405、M3=405。另用 arm-none-eabi-gcc 对 Cortex-M4/FPv4-SP、hard-float 编译模块通过，未链接或烧录完整 STM32 工程。

2026-10-29 验证：主机 GCC 以 C99、`-Wall -Wextra -Werror -pedantic` 编译通过；已知姿态、非零参考、径向安装偏移、非法/不可达输入检查及 3640 组网格分支解回代通过。示例输出 M1=0、M2=-405、M3=405。另用 arm-none-eabi-gcc 对 Cortex-M4/FPv4-SP、hard-float 编译模块通过，未链接或烧录完整 STM32 工程。
