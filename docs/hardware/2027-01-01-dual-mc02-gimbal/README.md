# 北极星轮腿 · 双 MC02 云台接入说明（移植自猎隼哨兵）

本目录包含已完成整合与编译验证的双板固件，将 `ZipperWang/Falcon_sentry` 的完整云台/摩擦轮/拨弹盘/视觉 MPC 控制架构，按 `magixx259/Northstar` 的实车总线与电机 ID 台账，整合进最新 `HOLD-01` 轮腿底盘固件。

## 1. 工程目录与构建产物

| 目录 | 对应板卡 | 基线来源 | 已编译产物 |
| --- | --- | --- | --- |
| `northstar-lower-hold01-gimbal/` | **下板 MC02**（底盘 + Yaw + 拨弹 + RS485 主站） | `D:\ARBATOS\outputs\轮腿日志与驻车\northstar-vmc-lqr`（`HOLD-01`） | `build/firmware/northstar_vmc_lqr.bin`（`73,836 B`，<= 128 KiB Sector 0） |
| `northstar-upper-gimbal/` | **上板 MC02**（Pitch + 摩擦轮 + 头部 HI14R3 + 视觉 USB + RS485 从站） | `ZipperWang/Falcon_sentry`（`master` 2027-01-01） | `build/firmware/northstar_upper_gimbal.bin`（`63,764 B`） |

> 原 `D:\ARBATOS\outputs\轮腿日志与驻车\northstar-vmc-lqr`（`HOLD-01`）与 `D:\Projects\轮腿交接\northstar-vmc-lqr` 均未改动，作为备份保留。

---

## 2. 双板硬件拓扑与电机 ID 总表

### 下板 MC02-H7（`northstar-lower-hold01-gimbal`）

| 外设 / 引脚 | 规格 | 挂载对象 | CAN ID / 协议 |
| --- | --- | --- | --- |
| **FDCAN1** (`PD0/PD1`) | 1 Mbps Classic CAN | 左/右轮 M3508+C620 | TX `0x200`（槽 1/2）/ RX `0x201, 0x202` |
| | | 4× 髋关节 DM-J8009P | TX `0x003..0x006` / RX `0x013..0x016` |
| | | **云台 Yaw DM-J4310** | **TX `0x008` / RX `0x018`**（MIT `Kp=0, v_des, Kd=0.60, t_ff`；失能态自动读回 `PMAX/VMAX/TMAX`） |
| | | **拨弹盘 M2006+C610** | **TX `0x1FF` 槽 3（bytes 4..5）/ RX `0x207`**（ID 7，250 Hz 20 Hz 供弹 + 堵转反转解卡） |
| **USART2-485** (`PD4 DE / PD5 TX / PD6 RX`) | **921600 8N1 半双工**（硬件 `AUTO_DE`） | 连通上板 MC02 | 500 Hz 主从二进制协议（下→上 32 B，上→下 36 B，CRC-16/CCITT-FALSE） |
| **UART7** (`PE7`) | 420000 8N1 | ELRS CRSF 接收机 | 底盘原通道不变 + 新增 `CH3/CH4/CH6/CH10` |
| **USART10** (`PE2/PE3`) | 921600 8N1 | 底盘 HI14R | 保留 `HOLD-01` 双 IMU 融合 |
| **SPI2 / SPI3 / USART1** | — | 板载 BMI088 / TF 卡 148 列日志 / 调试串口 | 完整保留 `HOLD-01` 功能；新增 `[GMB]` 串口状态行 |

### 上板 MC02-H7（`northstar-upper-gimbal`）

| 外设 / 引脚 | 规格 | 挂载对象 | CAN ID / 协议 |
| --- | --- | --- | --- |
| **FDCAN1** (`PD0/PD1`) | 1 Mbps Classic CAN | **云台 Pitch DM-J4310** | **TX `0x003` / RX `0x013`**（1000 Hz 世界自稳 + 重力/动力学前馈 + 软限位 `[-30.702°, +17.0°]`） |
| | | **双摩擦轮 RM3510+820R** | **TX `0x200` / RX `0x201, 0x202`**（1000 Hz 5800 RPM 软启 + 迟滞达速联锁） |
| **USART1 / SPI2** | 921600 DMA / 2 MHz SPI2 | **上板内置 BMI088**（已启用，优先兼容未来外置 HI14R3） | 1000 Hz Mahony 六轴解算，实测安装阵 `[-Y, +X, +Z]`（`+X前=-Y_bmi, +Y左=+X_bmi, +Z上=+Z_bmi`）；若后续接外置 HI14R3 至 `PA10` 自动切用 HI14R3 |
| **USB OTG HS** (USB-C CDC) | 虚拟串口 | 视觉上位机 `sp_vision_25` | `0x02`（35 B MPC 下发）/ `0x82`（29 B 500 Hz 反馈），与猎隼哨兵完全一致 |
| **USART2-485** (`PD4 DE / PD5 TX / PD6 RX`) | 921600 8N1 半双工 | 连通下板 MC02 | 收到下板 32 B 指令后立即回传 36 B 状态/头部世界偏航/视觉前馈 |
| **SPI6 / PA15** | WS2812 / 急停键 | 板载状态灯 / 本地急停 | 红=急停或 HI14R3 异常，蓝=等待 RS485，绿=就绪安全，青=云台运行，黄=视觉跟踪 |

---

## 3. ELRS CRSF 遥控器通道映射

原有轮腿底盘通道 100% 保持不变，使用原空闲通道 `CH3 / CH4 / CH6 / CH10` 控制云台与发射：

| 通道 | 功能 | 说明 |
| --- | --- | --- |
| `CH1` / `CH2` | 底盘转向(小陀螺平移) / 前后行驶 | 与 `HOLD-01` 完全一致 |
| `CH5` / `CH7` / `CH8` / `CH9` / `CH11` / `CH12` | 起立 / 腿长 / 滚转 / 水平回中 / 总使能 / 小陀螺 | 与 `HOLD-01` 完全一致 |
| **`CH3`** | **云台 Pitch 摇杆** | 中位 992，死区 ±36，推高抬头 |
| **`CH4`** | **云台 Yaw 摇杆** | 中位 992，死区 ±36，满偏 235°/s |
| **`CH6`**（三段） | **云台/视觉模式** | **低（<700）**：手动云台；**中/高（≥700）**：视觉自瞄（无目标自动巡航） |
| **`CH10`**（三段，**上电必须先置低解锁**） | **摩擦轮与拨弹开关** | **低（<700）**：停；**中（700~1300）**：手动挡仅开摩擦轮（模式 9）；**高（>1300）**：手动挡持续供弹（模式 8），自瞄挡目标锁定且达速时供弹（模式 7） |

### 安全联锁机制
- **底盘独立保护**：若上板未通电或 RS485 断联超过 `100 ms`，下板自动失能 Yaw（`0xFD`）与拨弹盘（`0`），**不影响轮腿底盘平衡与测试**。
- **双向急停**：下板 `PA15`、上板 `PA15`、`CH11` 置低、遥控断联、底盘 `FAULT`、或头部 HI14R3 离线/地磁融合任一触发，双板立即失能云台并停转摩擦轮与拨弹盘。
- **供弹联锁**：拨弹盘需同时满足 RS485 在线 + Yaw 运行 + Pitch 运行 + 双摩擦轮达速（≥88% 满 150 ms）+（手动联调挡或视觉有效跟踪）。

---

## 4. 离线构建命令

```powershell
# 1. 下板 MC02（主控 VMC+LQR + Yaw + 拨弹 + RS485）
powershell -NoProfile -ExecutionPolicy Bypass -File .\northstar-lower-hold01-gimbal\build_and_flash_vmc.ps1

# 2. 上板 MC02（Pitch + 摩擦轮 + 头部 HI14R3 + 视觉 USB + RS485）
powershell -NoProfile -ExecutionPolicy Bypass -File .\northstar-upper-gimbal\build_upper.ps1
```

---

## 5. 上电首测验收清单（务必按顺序）

1. **隔离发射机构、架空轮腿**，遥控器 `CH11` 置低、`CH10` 置低、`CH6` 置低。
2. 分别烧录下板与上板固件后上电，先保持 `CH11` 低位（`PREVIEW` 安全态）：
   - 观察上板 RGB 灯由**蓝（等待 RS485）**变为**绿（RS485 正常 + HI14R3 有效）**。
   - 观察下板 USART1 串口 `[GMB]` 输出：确认 `rs=1`、`yaw=1/<pos_raw>/<deg>`、`fd=1/0`、`up` 含 `IMU_VALID`（bit0=1）。
3. **标定 Yaw 正前方零位**：手动将云台正对底盘正前方，读取 `[GMB]` 中 `yaw=1/<pos_raw>/...` 的 `pos_raw`，将其填入 `northstar-lower-hold01-gimbal/include/northstar/ns_gimbal_yaw.h` 中的 `NS_YAW_FORWARD_RAW` 后重新编译烧录。
4. 拨高 `CH11`（进入 `HIP_HOLD`，轮子 0 A，云台允许使能），先不推 `CH5` 起立：
   - 轻推 `CH3/CH4` 核对 Pitch 抬头方向、软限位与 Yaw 转向/自稳方向（若下板 Yaw 电机安装朝向与猎隼相反，及时回 `CH11` 低位并反馈调整符号）。
   - `CH6` 置低、`CH10` 拨中验证双摩擦轮软启至 5800 RPM 及左右转向是否正确。
   - 接上视觉上位机 USB-C，确认 `0x82` 500 Hz 姿态流与 `0x02` 跟踪正常后再测试 `CH5` 起立联调。
