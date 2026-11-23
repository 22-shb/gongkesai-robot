# 2026-10-30：R40，启用TIM1_CH2并保持舵机0度

用户要求再加入TIM1_CH2，让舵机为0度。已核对当前CubeMX和tim.c：TIM1_CH2在PE11，PWM1/高有效，TIM1时钟168MHz、PSC167、ARR19999，对应50Hz、每计数1微秒。引脚和定时器配置已存在，无需重新生成CubeMX。

当前默认gongkesai目标保持ARM_CHASSIS_TEACH_MODE=1。main.c在原有舵机启动处改用ServoPWM_InitAtAngles(20U,0U)，CH1/PE9保持原20度（648us），新增CH2/PE11为0度（500us）。PWM在初始化后持续输出，不启动扫角测试。ARM_ACTION1_MODE原有同一初始化分支也使用这组角度；其他既有模式的启用条件保持。

Core/Inc/servo_pwm.h及Core/Src/servo_pwm.c新增双通道指定初始角度接口，两个角度都验证后才启动。原ServoPWM_Init（两路135度）和InitCh1AtAngle接口保留。TIM1 PWM寄存器启用了预装载，因此设置两个CCR后、开启PWM前新增HAL_TIM_GenerateEvent(UPDATE)，先把目标脉宽转入有效寄存器，避免启动第一周期沿用CubeMX的1500us中位值。第二路启动失败时保持原有第一路停止回滚；更新事件失败则不启动任何输出。此初始化接口用于MX_TIM1_Init之后、通道尚未运行时。

软件测试增加了预装载/有效比较值模拟：启动前必须完成更新事件；CH1首个目标648us、CH2首个目标500us；非法任一角度不启动、更新事件失败不启动、CH2启动失败回滚并拒绝继续写入。保留全部0–270度换算、时钟校验和39.6秒模拟扫角测试。tests/run-host-tests.ps1完整通过，含舵机、机械臂联动及小车23步路线/纠偏/故障保护。日志tmp/task1_r40_host_tests_20261030.log。

R39的航向纠偏增益和速度、23步路线、距离/等待/PA1、机械臂联动配置均保持。OLED实际标题CAR ARM CH1 20 R40，常规小车分支CAR TASK1 660 R40。Keil构建0错误、12条既有OLED警告，Code=36372、RO=4196、RW=140、ZI=7940；日志MDK-ARM/task1_r40_build_20261030.log。工程MDK-ARM/gongkesai.uvprojx，目标gongkesai，生成MDK-ARM/gongkesai/gongkesai.hex。

本次未烧录/未实测PWM波形或舵机轴角度，仍由用户自行烧录。0度沿用现有270度舵机500–2500us映射，表示目标指令，机械安装零位与实际轴角需实物确认。修改前备份tmp/before-task1-r40-20261030/。