# 2026-10-07：取消旧动作1，开头等待二维码，烧录松轴读数程序

> 后续已按用户要求准备切回小车，并新增首个右转后直走500mm的任务1测距版本。最新构建与下载状态见 [task1-500mm-commissioning.md](task1-500mm-commissioning.md)。下文记录此前松轴读数阶段。

## 当前开发板固件

用户确认使用 **DAPLink**，并选择 **三轴松开＋读数（便于手动示教）**。

- 工程：`MDK-ARM/gongkesai.uvprojx`，当前选中 `arm_hand_teach`。
- 下载接口：已连接的 `WCH CMSIS-DAP`，Keil `BIN/CMSIS_AGDI.dll`。
- 固件：`MDK-ARM/arm_hand_teach/arm_hand_teach.hex`。
- SHA256：`952E7847E531BD54E38D8D1427C419DED8AAAD5069ADA972A6A16BFEFD3B402A`。
- 构建日志：`MDK-ARM/arm_hand_teach_qr_cleanup_20261007.log`，0错误、12条已有OLED声明/换行警告。
- 烧录日志：`MDK-ARM/arm_hand_teach_dap_flash_20261007.log`，明确记录 `Erase Done.Programming Done.Verify OK.Flash Load finished`，下载进程退出码0。

启动时停止并失能底盘，预读检查通过后停止并松开三轴，随后只查询读数，不执行动作、地图或二维码等待。松轴前要托住机械臂。若下载后尚未运行，托住后按开发板RESET；OLED应显示 `ARM HAND PC10/11`，正常读取并松开后每轴显示 `FREE`。下载校验已确认，OLED及实物姿态需用户观察。

松轴HEX与此前手动示教固件一致是预期结果：删除的动作和新等待函数均未链接进入该读数固件。链接符号包含 `Arm_ReadOnly_Run`、`ArmMotorRelease_All`，不包含旧动作或地图应用入口。

## 原生产目标的修改

`gongkesai` 仍是原工程的路线目标，已完成修改并构建。本次烧录到板上的是上面的 `arm_hand_teach`。

1. 删除旧动作1的 `.c/.h`、对应测试及Keil动作1目标/独立动作1工程；从 `main.c` 移除动作1入口及按键逻辑。
2. 取消第一段后的5秒等待、动作1执行、收臂和原联合到位门槛。原地图14段距离、速度、航向不变，生产流程不再调用 `MapPath_PauseAfter` 或 `MapPath_Resume`。
3. 新流程：等待有效IMU和PA0 → **开头阻塞等待识别成功** → 第1段 → 连续完成原地图 → DONE，不重复。
4. 当前开头5000ms模拟识别成功，旧中途模拟等待已移除。
5. 三个新任务函数暂不编写，等待用户给出具体姿态与要求。

生产启动不再执行旧机械臂松轴/零点确认/持位检查，也不控制机械臂运动。手动采集使用松轴读数目标。

生产OLED标题为 `CAR QR PA0 R1`。日志 `MDK-ARM/qr_start_no_action1_20261007.log`：0错误、24条已有警告（全量构建涉及更多旧OLED文件）。资源：Code=29852、RO-data=4120、RW-data=108、ZI-data=7356字节。静态栈报告720字节加未知项，含未能静态追踪的函数指针，不能当作实物栈峰值。

生产HEX SHA256：`2F078CDA5EE9BAAD4FD0FF63EF286DE4BF308538AD423D9210FA0FDC6264A2BC`。链接包含 `QrWait_Blocking`、`ArmChassisApp_Run`，不包含 `ArmAction1_*`、`MapPath_PauseAfter` 或 `MapPath_Resume`。

## 开头的阻塞函数

源码：`Core/Inc/qr_wait.h`、`Core/Src/qr_wait.c`。

```c
void QrWait_Init(void);
bool QrWait_Blocking(QrWaitService service, void *context);
bool QrWait_OnSignal(uint8_t value);
void QrWait_Cancel(void);
const QrWaitStatus *QrWait_GetStatus(void);
```

`QrWait_Blocking()` 不返回成功就不会启动路线。它阻塞调用者，但每轮服务IMU、PA0停止、底盘停车和OLED并休眠1ms，没有一次性 `HAL_Delay(5000)`。等待中IMU无效、人工停止或底盘错误会取消等待，不启动路线。

现在 `QR_WAIT_SIMULATE_SUCCESS=1`，5000ms后模拟数值1。接入真实二维码通信时，在生产编译定义中设置 **`QR_WAIT_SIMULATE_SUCCESS=0`**，实际接收解析在主循环服务期间调用 `QrWait_OnSignal()`。关闭模拟后，超过5秒也没有超时放行。

预留接口接受已解码成功值1..3，没有对应三个任务分支，不代表未来二维码协议已确定。0、4、ASCII字节0x31、提前输入、重复输入均拒绝。真实UART/引脚/波特率/完整帧及旧缓存清理待接入时确认实现。中断只接收缓冲，不调用阻塞函数；本模块接口均为主循环调用。

## 验证与备份

- 15组主机回归全部通过；QR等待测试替代旧动作1测试。
- 另以 `QR_WAIT_SIMULATE_SUCCESS=0` 编译测试通过：等12000ms后才注入有效输入，证明超过5秒不自动放行；已加入常规脚本。
- 覆盖4999/5000ms、计时回绕、提前/无效/重复输入、取消优先、嵌套等待拒绝、等待期间不启动地图、故障/停止后不重复。
- Keil生产及松轴读数目标均编译成功；DAP下载及校验成功。
- 此次未验证新路线实物行驶，未新增摄像头通信或三个任务动作。

原源码、工程选项、旧动作测试及R3生产HEX保存在 `tmp/before-qr-start-20261007/`。旧交接描述本次修改前的R3状态，当前以本文及源码为准。

下载使用官方命令行 `-f` 和目标参数 `-t`，参见 [Keil命令行文档](https://www.keil.com/support/man/docs/uv4/uv4_commandline.asp)；接口说明见 [Keil CMSIS-DAP文档](https://www.keil.com/support/man/docs/dapdebug/default.htm)。
