# 机械臂单电机往返测试：PC10 / PC11

## 当前测试版本 R2

用户已确认三个轴的实物往返测试均通过。3 号大臂测试文件为 `MDK-ARM/arm_M3_R2.hex`；上电只测试地址 3，3 RPM、44 脉冲往返一次，仍先检查反馈，故障时停止、结束后保持使能，底盘停止失能。进入示教阶段后，默认 Keil 目标当前已改为只读，三个专用运动目标仍各测自己的轴。后续只读、动作示教与零点流程见 [示教和零点说明](arm-teaching-and-zero.md)。

此前用户反馈测试 2 号时实际底座运动，屏幕显示 `M1 DONE HOLD`，表明运行程序仍选择 1 号。核对当时 2 号 AXF 的机器码，启动调用参数确为 2；随后新增屏幕版本标识，并将默认 Keil 目标同步切到当前测试轴，避免默认目标与专用固件混用。用户烧录 M2 R2 后确认 2 号正常往返。

| Keil 目标 | 上电测试地址 | R2 顶部标识 |
|---|---|---|
| `gongkesai`（默认） | 无运动 | `ARM READ PC10/11` |
| `arm_motor3_test` | 3 | `TEST M3 R2 PC10/11` |
| `arm_motor2_test` | 2 | `TEST M2 R2 PC10/11` |
| `arm_single_motor_test` | 1 | `TEST M1 R2 PC10/11` |
| `arm_readonly` | 无运动 | `ARM READ PC10/11` |

本次明确命名的 2 号烧录文件为 `MDK-ARM/arm_M2_R2.hex`。成功烧录并复位后，应先核对顶部 `TEST M2 R2 PC10/11`，底部阶段应显示 `M2`。若仍是 M1，程序未切到此版本；若为 M2 而底座仍运动，再核对驱动器实际地址与机械关节对应关系，不直接修改电机地址。以下 1 号流程介绍针对 `arm_single_motor_test` 专用目标。

2 号阶段 R2 验证记录：2 号目标构建 0 错误、6 条原有 OLED 头文件警告；当时默认目标构建 0 错误、18 条相同来源警告。检查实际 AXF 机器码确认启动参数为 2，所选轴往返和帧地址主机测试通过。当时默认目标与 2 号目标 HEX 内容一致；`arm_M2_R2.hex` 的 SHA256 为 `32805A689D216A58BFB4AB720075A64F5E3FD9419E5AAD2BBEC458B40DDF5FC7`。Code 15774 + RO-data 3706 字节，静态 RAM 为 RW 104 + ZI 6352 字节。之后用户确认 2 号往返测试通过。

3 号阶段 R2 验证记录：`arm_motor3_test` 构建 0 错误、18 条原有 OLED 头文件警告；日志 `MDK-ARM/arm_motor3_r2_build_20261007.log`。检查实际 AXF 机器码确认启动参数为 3；新增主机测试验证大臂往返全程 UART4 数据帧均为地址 3，原通信/堵转/位移/超时等用例一起通过。Code 15774 + RO-data 3706 字节，静态 RAM 为 RW 104 + ZI 6352 字节。3 号 HEX SHA256 为 `60B2F626E1BBBE0CDEB82FBE57C5FA37F7E6EB21BDEFA46E27CE0510DF2240BB`。新固件尚未烧录，未测量实物运行时栈峰值或功耗。

3 号测试阶段的默认 `gongkesai` 也构建通过，0 错误、18 条原有 OLED 头文件警告，日志 `MDK-ARM/arm_default_m3_r2_build_20261007.log`；当时检查编译后的启动轴为 3，HEX 与上述 3 号专用固件一致。后续默认目标已改为只读。

## 已确认的配置问题

用户确认实际接线为 PC10/PC11；此前工程将 UART4 配在 PA0/PA1。因此发送走了错误的引脚，电机无法收到查询。已修正 `Core/Src/usart.c` 中 GPIO 时钟、初始化、反初始化，并同步 `gongkesai.ioc`。按 [ST STM32F407 数据手册](https://www.st.com/resource/en/datasheet/stm32f407ve.pdf) 的复用表，PC10=UART4_TX、PC11=UART4_RX，均为 AF8。

另一个需求理解问题：此前程序为只读，没有发送机械臂运动指令。用户所说“没有发送指令”指机械臂没有转动；本次增加真正的单电机运动测试。

## 接线

- PC10（主控 TX）→ 电机串口 RX。
- PC11（主控 RX）← 电机串口 TX。
- 主控与电机共地，115200、8N1，固定校验 0x6B。
- 地址 1=底座，2=小臂，3=大臂，共用 UART4。
- USART2/USART3 仍用于底盘，不与机械臂串口混接。

## 1 号专用固件与上电行为

本次运动固件：`MDK-ARM/arm_single_motor_test/arm_single_motor_test.hex`。

用户已确认三个轴实物往返测试通过。小臂专用目标 `arm_motor2_test` 通过 `ARM_TEST_BOOT_AXIS_ID=2` 指定上电只测试 2 号，固件 `MDK-ARM/arm_motor2_test/arm_motor2_test.hex`。大臂专用目标为 `arm_motor3_test`，配置地址 3，`arm_single_motor_test` 仍选择 1 号。运动目标沿用相同的通信检查、3 RPM、44 脉冲往返、故障停止与结束保持逻辑。默认 `gongkesai` 当前只读。

R2 的 1 号专用目标 OLED 顶部显示 `TEST M1 R2 PC10/11`。底盘先收到四轮逐一停止及失能指令，路线模式关闭。主控等待驱动器启动，然后只测试 1 号底座电机一次：

1. 读取电机当前位置与状态，通信失败/堵转不使能、不下发运动。
2. 使能 1 号，等待 20 ms，再验证使能状态及起始位置没有明显漂移。
3. 发送 Emm FD 相对当前位置指令，CW、3 RPM、加速度档位 200、44 脉冲。
4. 先留 3 秒总线静默，再验证反馈位移与到位状态，停顿 500 ms。
5. 以相同参数发送 CCW、44 脉冲，验证返回起点，发送停止并保留使能保持。

44 脉冲约等于 **4.95°电机轴角度**（沿用已验证底盘配置：3200 脉冲/圈）。这是电机轴角度，不是关节角度。2、3 号不会在上电时运动。不要把这个有限往返测试理解为自动回初始姿态或回零。

阶段在 OLED 底部显示 CHECK、ENABLE、OUT、PAUSE、BACK、DONE HOLD；FAULT 表示测试停止，**不会自动重试，也不会在丢失反馈后盲目返回**。状态中的 HAL_OK 仅证明串口发送成功，不能替代电机实物验收。助手未烧录、未驱动物理机械臂。

运动目标每次重新上电会再次执行一次所选轴的往返测试。需要纯读取时请选择 `arm_readonly` 或当前默认 `gongkesai` 目标，其编译定义 `ARM_SINGLE_MOTOR_TEST_MODE=0`；显示 `ARM READ PC10/11`，不发送任何机械臂使能、运动或回零指令。也可直接打开只含只读目标的独立 ST-Link 工程 `MDK-ARM/gongkesai_readonly.uvprojx`。

## 故障显示与调试器

`M1 FAULT E1 H3` 表示 1 号通信故障（E1），HAL_TIMEOUT（H3）。测试故障编号：

| E | 含义 |
|---|---|
| 1 | 通信发送/反馈读取失败 |
| 2 | 堵转或堵转保护 |
| 3 | 未使能 / 中途失能 |
| 4 | 位移异常或返回误差超限 |
| 5 | 单程超过 10 秒 |

H 为 HAL 状态：0=OK、1=ERROR、2=BUSY、3=TIMEOUT。

Keil Watch 中查看 `arm_motion_test_status`：轴号、阶段、故障、HAL 状态、停止发送状态、起点与最新位置。`arm_chassis_inhibit_status` 非 HAL_OK 时不会启动运动测试。测试后电机保持使能，以免之后测试承重关节时突然失能下落。

自动测试结束后，只有在明确选择另一电机并确认机械位置合适时，才可将 `arm_motion_test_request_id` 设为 2 或 3；程序会针对选择的轴执行同样的低速小角度往返。设为 1 可重新测试底座，正在运动时不处理新的请求。每次只测试一个轴。

## 软件验证范围

新增 `tests/arm_motor_test_smoke.c`，通过真实 ZDT 组帧/收发 API 验证：UART4/所选地址、使能前检查、准确 CW/CCW 的 FD 帧、3 RPM/44 脉冲、总线静默、不自动重复、通信失败不动、使能失败/堵转/反馈丢失/异常位移/超时停止、tick 溢出。

模拟测试无法复现实物 GPIO 接线，但用户给出的 PC10/PC11 与此前配置的 PA0/PA1 已直接定位引脚不匹配。新固件编译后仍需要实物验证查询回复与实际往返动作；在验收前不宣称硬件问题完全解决。

2026-10-07 R2 之前的历史验证记录（下列哈希不适用于 R2 文件）：

- 全部 11 组主机测试及地图配置边界检查通过；ARM GCC 对主程序、UART 配置和运动模块的严格语法检查通过。
- Keil `arm_single_motor_test`：0 错误、18 条原有 OLED 头文件警告；`gongkesai`：0 错误、12 条相同来源的警告。日志分别为 `MDK-ARM/arm_pc10_pc11_motion_build_20261007.log`、`MDK-ARM/arm_pc10_pc11_default_build_20261007.log`。
- 两个运动目标 HEX 内容一致，SHA256：`F03DA327DDB5307F4FAF59C77832DC2734B99CF06DBD5BA8DBD75721F39810C2`。
- Code 15762 + RO-data 3706 字节；静态 RAM 为 RW 104 + ZI 6352 字节，含工程保留区。未测量运行时栈峰值。
- 尚未烧录或进行实物验收。

1 号用户实物验收后新增 2 号专用目标：Keil `arm_motor2_test` 构建 0 错误、18 条原有 OLED 头文件警告，日志 `MDK-ARM/arm_motor2_test_build_20261007.log`；运动模块以 2 号配置编译的主机测试通过。资源用量同上述 1 号目标。2 号 HEX SHA256：`03523B15F827FD29D50207C437AB8F9B80BF4785F1E48FF383E5B279F8AF1A9C`。该新固件尚未烧录。
