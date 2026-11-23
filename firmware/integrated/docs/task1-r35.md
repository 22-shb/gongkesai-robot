# 2026-10-19：R35，第4步840mm，第二次右转提速

用户要求第4步前进880改为840mm，第二个约90度右转再快一点。已向用户说明第二次右转对应当前第19步，由89.5度转至固定航向178.75度（理论增量89.25度），速度由30提高一档至40 RPM。

修改Core/Inc/map_config.h：PATH_FORWARD2_MM=840.0f；PATH_TURN2_RPM=40U。第4步速度仍40 RPM，第一次右转仍110 RPM，两次零度校准仍5 RPM，其余距离、加速度、23步路线、等待、PA1及保护保持R34。

路线单元测试和真实协议/反馈集成回归通过，核对第4步840mm脉冲和40 RPM；核对第二次右转速度上限40 RPM，模拟实际输出超过原30 RPM，目标航向仍178.75度。初次集成测试发现旧30 RPM断言尚未同步，更新预期后完整重跑该套通过。上述为主机模拟，未运行实车。

OLED CAR TASK1 660 R35。Keil构建0错误、12条既有OLED警告；Code=32752、RO=4176、RW=100、ZI=7756；日志MDK-ARM/task1_r35_build_20261019.log。工程MDK-ARM/gongkesai.uvprojx，目标gongkesai，生成MDK-ARM/gongkesai/gongkesai.hex。本次未烧录，用户自行烧录。

修改前备份tmp/before-task1-r35-20261019/。