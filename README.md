# 北极星

RoboMaster 大轮腿底盘项目，用于管理 MuJoCo 仿真、MC02 底盘电控和实机调试记录。

## [MC02 底盘固件 · stability-r1](northstar-fw/README.md)

站立、行驶、转向和变腿长的控制代码位于 [northstar-fw](northstar-fw)。当前候选版已通过离线回归测试和交叉编译，实车效果待验证。

[构建与测试](northstar-fw/README.md#离线复现) · [状态切换与日志](northstar-fw/STABILITY_R1.md) · [控制器](northstar-fw/src/core/ns_balance.c) · [MC02 主循环](northstar-fw/firmware/main_balance_chassis.c)

## [历史交接 · 2026-12-22](docs/hardware/2026-12-22-handoff/README.md)

交接时到**第 07 步机械零偏**。改线后六电机通信、实物编号、手转轮向及双腿前摆原始符号已核对。选定 **A320 后趴、C140 收腿贴地**，尚缺对应姿态的编码器实测。上次板上核对为 v4，只监听已恢复，未完成动力测试。

[实测空表](docs/hardware/2026-12-22-handoff/ac_measurements.csv) · [05:23 动态数据解读](北极星_带气弹簧联调/07_原版采样/现场记录/第07步_六路动态采集_0523.md) · [全部现场记录](北极星_带气弹簧联调) · [仿真与底盘代码](northstar_sim) · [NS14 快照说明](NS14-快照说明.md)

[![A320 与 C140 几何对照](北极星_带气弹簧联调/07_原版采样/现场记录/第07步_320趴下与140收腿对照.png)](docs/hardware/2026-12-22-handoff/README.md#ac)

## 实机调试记录

- [2026-12-20　右后 6 号空载标定与断电复核](docs/hardware/2026-12-20-rr6-calibration/README.md) · [三阶段参数对照](docs/hardware/2026-12-20-rr6-calibration/parameters.csv)　五项辨识值已恢复非零，12 月 22 日补验 CAN，动力动作仍待验。
- [2026-12-18　六电机改址前后参数与右后 6 号异常处理](docs/hardware/2026-12-18-motor-ids/README.md) · [逐字段对照表](docs/hardware/2026-12-18-motor-ids/parameters.csv) · [原始截图与串口记录](docs/hardware/2026-12-18-motor-ids/evidence)
