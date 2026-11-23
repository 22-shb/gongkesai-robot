# gongkesai R41 · 任务三 V2

用 Keil 打开 `MDK-ARM/gongkesai.uvprojx`，选择 `gongkesai`，输出为 `MDK-ARM/gongkesai/gongkesai.hex`。MaixCAM 运行整个 `视觉_任务1` 工程的 `main.py`，确认启动标识为 `GONGKESAI-R41-TASK1-TASK2-TASK3-YOLO-UART0`。

1. 开局在原物理零位按 PA0。任务三复用这个零位和任务二结束时的观察姿态（M1 260°、M2 110°、M3 90°）。跑完第 19 步左移 30 mm 后自动进入任务三。
2. 二维码第三位选形状：1 圆柱、2 圆锥、3 腰鼓。相机用同一 UART0 接收 CMD9 与 ASCII OK，切换到人质模型。沿用 V2 的 `~/task3_vision/aim.json`，X 用于对准；Y 仅用于显示。场地从左侧进入，人质从左到右编号。
3. 搜索默认 50 RPM，识别目标后降至 22 RPM，再以最多 3 RPM 微调 X。首次联调前核对 `App/Task3/task3_config.h` 中的 `TASK3_SCAN_MAX_MM`（当前 2000 mm），给制动留余量。
4. 对准并确认静止后，执行 V2 动作 2 的七个轨迹点，TIM2_CH3（PA2）合爪，再回收到搬运姿态。回收到位才恢复路线。第 20 步行程为 930 mm 减去四轮编码器测得的任务三净前进量；第 21、22 步沿用原路线。

OLED 的 `T3 S… X… P…` 显示目标编号、X 误差和抓取阶段。识别失联、超程、执行故障或 PA0 停止时，不进入下一步。夹爪使用 PWM，程序没有夹紧力反馈。
