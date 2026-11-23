# R41 独立跑图固件

在 Keil 打开 `MDK-ARM/gongkesai_route_variants.uvprojx`，按需要选择一个目标。两个目标沿用 T1D27 的底盘路线、距离和航向，各有 18 个步骤，跳过 PA1 脉冲和任务等待。

| Keil 目标 | 烧录文件 | 上车操作 |
| --- | --- | --- |
| `R41_MapOnly` | `MDK-ARM/R41_MapOnly/R41_MapOnly.hex` | OLED 显示 `R41 MAP ONLY`，等待 IMU 就绪后按 PA0。底盘跑完路线并停车，无需 MaixCam。固件不驱动机械臂或舵机，跑图前将机械臂固定在合适位置。 |
| `R41_BallOnly` | `MDK-ARM/R41_BallOnly/R41_BallOnly.hex` | 保持原机械零位，按 OLED 提示按 PA0。视觉扫码并按第一位选颜色，在任务 1 段抓取一颗，抬回观察姿态后保持夹爪闭合。底盘扣除抓球阶段的前进量并补偿横移，走完余程后停车。 |

抓球版使用 `Vision` 内的 MaixCam 2 完整视觉包。沿用原串口接线和 QR 握手。抓到球后跳过投桶、任务 2 和任务 3。`BALL2` 有效搜索走满任务段仍无目标时停车并显示 `TASK1 NO BALL`。视觉失联和电机故障按原保护停车。两个版本运行中均可用 PA0 停车。
