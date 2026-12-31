# 北极星 · 整车工程

本地工作目录 `E:\轮腿\northstar-vehicle`。原底盘工程保留在同级 `northstar-fw`。本目录独立维护，后续上装代码留在本机。

**底盘**沿用 MC02 的 `stability-r1`，包含站立、行驶、转向和升降。**上装**作为独立静态库编译，仅作离线计算。上装默认关闭，未接入实车通信、遥控映射和电机输出。当前没有整车实测结果。

[底盘工程与构建](docs/chassis.md) · [底盘控制与日志](STABILITY_R1.md) · [上装接口与待补参数](docs/upper.md)

两块 MC02 的 [RS485 诊断协议与离线验收](docs/rs485.md) 独立构建。上板诊断镜像及下板通信库不链接到现有平衡镜像。新协议尚未上车。

## 代码入口

| 部分 | 从哪里开始 | 现有功能 |
| --- | --- | --- |
| 整车状态 | [接口](include/northstar/ns_vehicle.h) · [实现](src/vehicle/ns_vehicle.c) · [默认参数](src/vehicle/ns_vehicle_profile.c) | 读取底盘快照，汇总上装反馈、目标和无效原因 |
| 底盘 | [主循环](firmware/main_balance_chassis.c) · [平衡控制](src/chassis/ns_balance.c) | 四髋、双轮、遥控输入、状态机、日志 |
| 云台 | [接口](include/northstar/ns_gimbal.h) · [计算](src/gimbal/ns_gimbal.c) | 双轴角度检查、初始位置跟随、目标限位和限速 |
| 摩擦轮 | [接口](include/northstar/ns_friction.h) · [计算](src/friction/ns_friction.c) | 双轮转速检查、目标斜坡和稳定时间判断 |
| 拨弹 | [状态](src/feeder/ns_feeder.c) | 只读空闲、运动、故障、未知四种状态 |
| 裁判与功率 | [公共字段](include/northstar/ns_vehicle_status.h) · [许可](src/referee/ns_referee.c) · [余量](src/power/ns_power.c) | 消费已解码数据，分别判断权限和同一供电回路的剩余功率 |
| 基础通信 | [协议](src/core/ns_protocol.c) · [CAN](src/core/ns_can_tx.c) · [诊断](src/core/ns_diag.c) | 沿用底盘的协议、报文和诊断 |
| 板级支持 | [启动](firmware/startup_stm32h723.c) · [IMU](firmware/mc02_bmi088_spi2.c) · [内存布局](firmware/stm32h723vg_sector0.ld) | STM32H723、BMI088、Sector 0 |
| 回归测试 | [整车预览](tests/test_vehicle.c) · [底盘闭环](tests/test_chassis_balance.c) | 合成输入、模拟外设与底盘模型 |

## 一条命令离线检查

在本目录打开 PowerShell。需要 Python 3.10+、CMake 3.20+、Ninja、主机 GCC 和 Arm GNU Toolchain，当前底盘对比基线使用 Arm GNU Toolchain 13.3.Rel1。

```powershell
python -B tools/check_vehicle.py
```

[检查脚本](tools/check_vehicle.py) 在临时目录编译，运行主机测试和底盘的 16 组模型回归，核对 ARM 静态库、底盘符号和参考镜像。结果写入 `build/reports/vehicle_check.json` 及 `build/reports/balance_closed_loop_report.json`。全程不打开串口，不调用烧录器。

## 维护约定

- 上装算法和状态放在各自模块，公共接口放在 `include/northstar/`，跨模块判断集中到 `src/vehicle/`。板级 I/O 留在 `firmware/`。
- [CMake](CMakeLists.txt) 单独生成 `northstar_vehicle_preview`。现有底盘镜像不链接这个库，原底盘参数入口和遥控逻辑保持不变。
- 早期地面模型、静默诊断和历史回放留作复核，入口见[底盘说明](docs/chassis.md)。测试样例里的数值只供离线测试。
