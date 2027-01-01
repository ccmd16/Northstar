# 北极星

RoboMaster 大轮腿机器人项目，管理 MuJoCo 仿真、MC02 上下板电控固件、整车通信协议与实机调试记录。

## [最新进度交接 · 2027-01-01 双 MC02 云台合入与实板标定](docs/hardware/2027-01-01-dual-mc02-gimbal/README.md)

- **下板 MC02（`HOLD-01` + 云台 Yaw + 拨弹 + RS485 主站）**（[northstar-vmc-lqr](northstar-vmc-lqr/README.md)）：在 `HOLD-01` 驻车与高腿优化基础上接入下板 CAN1 Yaw DM-J4310（`0x008/0x018`，实测 0 位 `34071`）、拨弹 M2006（`0x207` / `0x1FF` 槽 3）、ELRS `CH3/4/6/10` 通道与 500 Hz `USART2-485` 主站（`73,836 B <= 128 KiB Sector 0`）。
- **上板 MC02（Pitch + 双摩擦轮 + 内置 BMI088 + 视觉 USB + RS485 从站）**（[northstar-upper-gimbal](northstar-upper-gimbal/README.md)）：移植 `Falcon_sentry` 云台与视觉 MPC（`0x02/0x82`）架构，适配上板 CAN1 Pitch DM-J4310（`0x003/0x013`，实测 0 位 `-1.581025 rad`）、双 3510/820R 摩擦轮（`0x201/0x202`）与上板内置 BMI088（`[-Y, +X, +Z]` 1000 Hz Mahony，保留外置 HI14R3 优先兼容）。双板 500 Hz RS485 实测零错包（`faults=0x00`）。

## [历史进度交接 · 2026-12-31](docs/hardware/2026-12-31-vmc-lqr-and-imu-status/README.md)

- **VMC + 六状态耦合 LQR 底盘**（[northstar-vmc-lqr](northstar-vmc-lqr/README.md)）：Run-13 连续稳定站立 **525.6 s（8 分 45 秒）0 故障**，完成 143–252 mm 变腿长、小陀螺、急停、防劈叉与 `FDCAN1` 撞击 Bus-Off 自动恢复。
- **外置 IMU 切换（HI14R / HI91）**：撞击测试后通过 SWD 确诊下板板载 BMI088 `PC2 (SPI2_MISO)` 硬件对地短路，已写入 `HI91` 解析器与全板串口扫描器，待确认 HI14R 供电与输出配置后切入闭环冻结底盘 V1.0。
- **云台与双板 RS485 台账**（[northstar-vehicle/docs/rs485.md](northstar-vehicle/docs/rs485.md)）：下板 Yaw 4310（`0x008/0x018`）、上板 Pitch 4310（`0x003/0x013`）、双 3510 摩擦轮（`0x201/0x202`）与 `USART2-485`（`921600`）链路已实车核对，待底盘冻结后合入上下板云台控制。

[2026-12-31 进度总览](docs/hardware/2026-12-31-vmc-lqr-and-imu-status/README.md) · [VMC+LQR 底盘固件](northstar-vmc-lqr/README.md) · [整车与 RS485 工程](northstar-vehicle/README.md) · [HI91 双 IMU 工具](northstar-hi91/README.md)

---

## 工程目录导航

| 目录 | 阶段 / 用途 | 说明 |
| --- | --- | --- |
| [northstar-vmc-lqr](northstar-vmc-lqr/README.md) | **主力下板底盘+Yaw+拨弹固件**（2027-01-01） | `HOLD-01` 同轴五连杆 VMC + LQR、TF 148 列日志、Yaw `0x008/0x018`、拨弹 `0x207`、RS485 500 Hz 主站 |
| [northstar-upper-gimbal](northstar-upper-gimbal/README.md) | **主力上板云台+摩擦轮+视觉固件**（2027-01-01） | Pitch `0x003/0x013`、双 3510/820R 摩擦轮、上板 BMI088/HI14R3、视觉 USB `0x02/0x82`、RS485 500 Hz 从站 |
| [northstar-vehicle](northstar-vehicle/README.md) | **整车框架与双板 RS485**（2026-12-30） | 上下板 `USART2-485` 协议、上板诊断镜像、云台/摩擦轮模块与站姿/重心标定报告 |
| [northstar-hi91](northstar-hi91/README.md) | **外置 HI91 标定工具**（2026-12-30） | 双 IMU 同步记录版、`hi91_balance.py` 对齐标定脚本与 `UART10` 现场排查记录 |
| [northstar-fw](northstar-fw/README.md) | 历史基线 `stability-r1`（2026-12-26） | 早期 MC02 平衡底盘固件与离线回归测试 |
| [northstar_sim](northstar_sim) · [NS14](NS14) | 仿真与参考工程 | MuJoCo 仿真模型与队长 NS14 快照（见 [NS14-快照说明.md](NS14-快照说明.md)） |

---

## 实机调试与历史交接记录

- [2026-12-31　VMC+LQR 8分45秒实车验证、撞击 Bus-Off/BMI088 排查与 HI14R 切换进度](docs/hardware/2026-12-31-vmc-lqr-and-imu-status/README.md)
- [2026-12-30　上下板 RS485 协议与 Yaw/Pitch/摩擦轮电机 ID 实车复验](northstar-vehicle/docs/rs485.md) · [外置 HI91 接入排查](northstar-hi91/build/verified_HI91_RX/结果.md)
- [2026-12-22　历史交接（第 07 步机械零偏 · A320/C140）](docs/hardware/2026-12-22-handoff/README.md) · [实测空表](docs/hardware/2026-12-22-handoff/ac_measurements.csv) · [全部现场记录](北极星_带气弹簧联调)
- [2026-12-20　右后 6 号空载标定与断电复核](docs/hardware/2026-12-20-rr6-calibration/README.md) · [三阶段参数对照](docs/hardware/2026-12-20-rr6-calibration/parameters.csv)
- [2026-12-18　六电机改址前后参数与右后 6 号异常处理](docs/hardware/2026-12-18-motor-ids/README.md) · [逐字段对照表](docs/hardware/2026-12-18-motor-ids/parameters.csv)
