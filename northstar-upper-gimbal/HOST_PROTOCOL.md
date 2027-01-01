# 哨兵上下位机统一通信协议 v2.0

> 本文档面向 **视觉自瞄上位机** 与 **雷达导航上位机** 开发人员，完整描述 DM-MC02（STM32H723）下位机当前源码实现的 **USB-C CDC 二进制通信协议**、坐标系约定、频率节拍、握手状态机、整车物理参数与联调验证代码。

---

## 1. 链路层与通用帧格式

### 1.1 物理通道与编码
- **物理接口**：MC02 板载 **USB-C（USB Full-Speed 12 Mbps CDC 虚拟串口）**，Linux 通常映射为 `/dev/ttyACM0`，Windows 为 `COMx`。
- **串口参数**：`921600 8N1`，无流控（底层跑 12 Mbps Bulk 传输，不受 921600 波特率瓶颈限制）。
- **字节序与结构体对齐**：**小端序（Little-Endian）**、IEEE 754 单精度 `float`、1 字节紧密打包（`#pragma pack(push, 1)`）。
- **单线复用 & 合包说明**：
  - 云台 MPC（`0x02 / 0x82`）与雷达（`0x03 / 0x83 / 0x84`）**共用同一根 USB-C 线**，上位机串口读取线程需按 `0xA5` 帧头 + `len` + `CRC-16` 做**流式分包**（下位机在同一毫秒到期时会将 `0x82` / `0x84` / `0x83` 连续拼接在一次 USB 发送中，单次最多 `101 B`）。
  - 每种 `cmd_id` 拥有**独立滚动 `seq`**（`0..255` 模 256 递增）。

### 1.2 通用帧结构

```text
+-----------+-----------+----------+----------+----------------------+---------------+
| sof (1B)  | cmd_id(1B)| len (1B) | seq (1B) |   payload (len B)    | crc16 (2B LE) |
+-----------+-----------+----------+----------+----------------------+---------------+
|   0xA5    |  0x82/... |  payload |  0..255  |     业务载荷字节     |  Lo   |  Hi   |
+-----------+-----------+----------+----------+----------------------+---------------+
|<----------------------- CRC-16 计算范围 (4 + len 字节) ------------>|
```

### 1.3 校验算法（CRC-16/CCITT-FALSE）
- **参数**：`Poly = 0x1021`，`Init = 0xFFFF`，`RefIn = false`，`RefOut = false`，`XorOut = 0x0000`。
- **计算范围**：从 `sof (0xA5)` 到 `payload` 末字节，共 `4 + len` 字节，结果小端序附加在帧尾。
- **标准自检向量**：ASCII `"123456789"` → **`0x29B1`**（线序 `0xB1, 0x29`；下位机开机自动自检）。

---

## 2. 通道总览与通信频率

| 方向 | `cmd_id` | 名称 | `len` | 总长 | 当前频率 | 所属模块 |
| :---: | :---: | --- | :---: | :---: | :---: | :---: |
| **MCU → Host** | `0x82` | 云台 MPC 反馈帧 | `23` | **29 B** | **`500 Hz`**（每 2 ms） | 视觉自瞄 |
| **MCU → Host** | `0x84` | 大 Yaw 与双自转高频反馈帧 | `26` | **32 B** | **`250 Hz`**（每 4000 µs） | 雷达导航 |
| **MCU → Host** | `0x83` | 底盘状态与里程计帧 | `34` | **40 B** | **`100 Hz`**（每 10 ms） | 雷达导航 |
| **Host → MCU** | `0x02` | 云台 MPC 控制帧 | `29` | **35 B** | 推荐 **100 Hz** | 视觉跟踪 |
| **Host → MCU** | `0x03` | 雷达控制与停车心跳帧 | `20` | **26 B** | 推荐 **`100 Hz`**（上限 1000 Hz） | 雷达导航 |

> 三路上行总带宽合计约 **`26.5 KB/s`**（仅占 USB Full-Speed 有效带宽的 ~5%）。

---

## 3. 坐标系与机器人物理参数（ROS REP-103）

### 3.1 统一世界系 / 车体系约定
- **线速度 / 位置**：`+X` 前、`+Y` 左、`+Z` 上，单位 `m/s`、`m`。
- **绝对欧拉角 / 角速度**（单位 `rad`、`rad/s`）：
  - 双轴控制、视觉和雷达共用 HI14R3 的六轴姿态，按[安装旋转](docs/hi91-mount.md)将 HI91 帧换算到云台坐标。以启动后的首个有效云台朝向为 `yaw=0`，左转为正，范围 [−π, π]。航向不使用地磁，可能随时间漂移。模块时钟回退被视为重启，此时重新建立偏航零位。
  - `pitch` 相对水平，低头为正，抬头为负。角速度由 HI91 三轴陀螺换算得到。两轴速度内环仍使用电机反馈。
  - `0x82` 不含横滚，转换为旋转矩阵时取 `roll=0`。收到有效姿态后再做图像时刻插值。

### 3.2 当前整车物理参考参数（供弹道解算与控制参考）
- **17 mm 小弹丸标准参数**：直径 `17 mm`、质量 `m ≈ 3.2 g`、空气阻力系数 $k_1 \approx 0.020 \sim 0.024\text{ m}^{-1}$。
- 双 60 mm 摩擦轮的默认目标转速为 **`5800 RPM`**，对应弹速需重新标定。原标定值约 `23.7 m/s` 对应 `7100 RPM`。`0x82` 不上报弹速。
- **Pitch 目标软限位**为编码器坐标 −30.702° 至 +17.0°（抬头为正），当对地角与编码器角相等时对应协议坐标 **`[-0.296706, +0.535845] rad`**（低头为正）。可达的对地角范围随底盘倾角变化，反馈角不受目标限幅约束。
- **整车质量**：`13.0 kg`（下位机已内置 13 kg 质量/惯量前馈与 `0.029 s` 小陀螺相位超前）。

---

## 4. 云台 MPC 帧

完整接入步骤、C++17 结构体、`Plan` 字段对应和含 CRC 的收发样例见 [云台 MPC 通信协议](VISION_PROTOCOL.md)。旧 `0x01` 不再接收，`0x81` 不再发送。MPC 可在 5、6、7 号挡接管云台。协议没有独立发射指令，供弹条件见第 6 节。

### 4.1 回传 `0x82`（29 B，500 Hz）

| 整帧偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 4–7 | `mcu_time_ms` | u32 | `HAL_GetTick()` 毫秒时钟 |
| 8–15 | `yaw / yaw_vel` | 2 × f32 | HI91 云台对地偏航角和角速度，左正，rad 和 rad/s |
| 16–23 | `pitch / pitch_vel` | 2 × f32 | HI91 云台对地俯仰角和角速度，低头正，rad 和 rad/s |
| 24 | `robot_mode` | u8 | 固件实际模式，编号见第 6 节，与 `0x83` 的汇总编号不同 |
| 25 | `status_flags` | u8 | `0x01` 航向反馈有效、`0x02` 俯仰反馈有效、`0x04` 允许接管、`0x08` 通信在线、`0x10` 跟踪请求、`0x20` 接管生效、`0x40` 速度或加速度前馈触发协议限幅 |
| 26 | `echo_seq` | u8 | 最近合法 `0x02` 的序号，初始 0，断流后保留 |

仅缓存 `(status_flags & 0x03) == 0x03` 的姿态。需要四元数时，由 `Rz(yaw) · Ry(pitch)` 构造姿态，按图像时间插值，跨 ±π 选择最短弧。有效位清零时中断插值。恢复时从新样本开始，断流期间的转动无法补算。

### 4.2 下发 `0x02`（35 B，推荐 100 Hz）

| 整帧偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 4–15 | `yaw / yaw_vel / yaw_acc` | 3 × f32 | 左正，绝对角 rad、速度 ±8 rad/s、加速度 ±50 rad/s² |
| 16–27 | `pitch / pitch_vel / pitch_acc` | 3 × f32 | 低头正，绝对角 rad、速度 ±4 rad/s、加速度 ±100 rad/s² |
| 28–31 | `distance` | f32 | m，仅用于遥测，无数据填 0 |
| 32 | `tracking` | u8 | `0` 退出跟踪，`1` 请求双轴跟踪。其他值拒收 |

两轴绝对角均使用 `0x82` 的对地坐标。下位机每个控制周期重新计算对地角差，Pitch 按编码器剩余行程限制角差。上位机无需再补偿 HI91 的安装角或编码器零点差。更换俯仰零位后应核对相机到云台的外参，旧坐标系的外参不能直接沿用。

下位机只在允许接管时收到新的 `tracking=1` 才启用 MPC。合法 `tracking=0` 或距最后合法指令达到 **50 ms** 时撤销跟踪，清零视觉速度和加速度前馈。退出有效跟踪后，模式 5 锁角 1 秒再巡航，模式 7 持续锁角。CRC、长度、跟踪值非法或含非有限数均不刷新计时。上位机负责观测过期和求解异常处理，持续重发相同合法指令仍会保持在线。

---

## 5. 雷达导航与双自转帧定义（`0x03` / `0x83` / `0x84`）

### 5.1 Host → MCU：`cmd_id = 0x03`（26 B，`len = 20`，100 Hz）

| 整帧偏移 | 载荷偏移 | 字段名 | 类型 | 说明 |
| :---: | :---: | --- | :---: | --- |
| `4` | `0` | `version` | `uint8_t` | 固定 **`2`** |
| `5` | `1` | `flags` | `uint8_t` | `bit0 (0x01)` 运动使能；`bit1 (0x02)` 请求底盘独立自转；其余位**必须为 0** |
| `6` | `2` | `mode` | `uint8_t` | `0`=STOP、`1`=HOLD（锁一次世界航向）、`2`=PATROL（云台惯性巡逻）、`3`=TRACKING（**本车不支持，使能即拒收**） |
| `7` | `3` | `ttl_ms` | `uint8_t` | 指令有效期（ms，默认 `150`，MCU 上限 `200`，`0` 立即停机） |
| `8..11` | `4..7` | `vx_gimbal_mps` | `float` | 云台系前向速度（`m/s`，限幅 `±5.0`） |
| `12..15` | `8..11` | `vy_gimbal_mps` | `float` | 云台系**左向**速度（`m/s`，限幅 `±5.0`） |
| `16..19` | `12..15` | `chassis_rate_rads` | `float` | 底盘独立自转目标角速度（`rad/s`，仅 `bit1=1` 生效，支持正负双向与原地自转，限幅 `±15.0`） |
| `20..23` | `16..19` | `patrol_rate_rads` | `float` | 大 Yaw 惯性巡逻角速度（`rad/s`，仅 `mode=2` 生效，不触发底盘 SPINTOP，限幅 `±15.0`） |

### 5.2 MCU → Host：`cmd_id = 0x83`（40 B，`len = 34`，100 Hz）

| 整帧偏移 | 载荷偏移 | 字段名 | 类型 | 说明 |
| :---: | :---: | --- | :---: | --- |
| `4..7` | `0..3` | `mcu_time_ms` | `uint32_t` | 毫秒单调时间戳（严格递增） |
| `8..19` | `4..15` | `vx_mps / vy_mps / wz_rads` | `3×float` | 实测底盘系速度（`+X` 前、`+Y` 左、`+Z` CCW） |
| `20..27` | `16..23` | `odom_x_m / odom_y_m` | `2×float` | 按 HI91 和 Yaw 编码器计算的底盘航向积分的轮式里程计（`m`） |
| `28..35` | `24..31` | `chassis_yaw_rad / gimbal_rel_yaw_rad` | `2×float` | 底盘航向角、Yaw 编码器相对角（`[-π, π]`） |
| `36` | `32` | `robot_mode` | `uint8_t` | `0` 急停、`1` 人工、`2` 人工小陀螺、`3` 待机、`4` 视觉、**`5` 雷达导航档** |
| `37` | `33` | `status_flags` | `uint8_t` | `0x01` 导航档 \| `0x02` 生效 \| `0x04` 底盘自转 \| `0x08` IMU \| `0x10` CAN \| `0x20` RC |

- 同一采样时刻，`chassis_yaw_rad = wrap_pi(0x82.yaw − gimbal_rel_yaw_rad)`。雷达里程计、UART7 本地里程计和调参电子围栏共用同一积分结果。HI91 姿态、Yaw 编码器或四轮反馈失效时暂停积分。
- `0x08` 表示 HI91 在线且安装校正后的姿态有效。上位机就绪条件为 `robot_mode == 5 && (status_flags & 0x39) == 0x39`，同时检查 `0x84.faults`。

### 5.3 MCU → Host：`cmd_id = 0x84`（32 B，`len = 26`，250 Hz）

| 整帧偏移 | 载荷偏移 | 字段名 | 类型 | 说明 |
| :---: | :---: | --- | :---: | --- |
| `4` | `0` | `version` | `uint8_t` | 固定 **`2`** |
| `5` | `1` | `caps` | `uint8_t` | 固定 **`0x0F`**（`bit4 TRACKING_ARB = 0`） |
| `6` | `2` | `mode` | `uint8_t` | 当前实际生效模式 `0..3`（停机/故障报 `0`） |
| `7` | `3` | `echo_seq` | `uint8_t` | 最近接受的合法 `0x03` 帧头 `seq`（含 STOP） |
| `8..11` | `4..7` | `mcu_time_us` | `uint32_t` | **1 MHz 单调微秒时间戳**（`SysTick + HAL_GetTick()`，相邻约差 `4000`） |
| `12..27` | `8..23` | `theta_rel / omega_rel / gimbal_w / chassis_w` | `4×float` | 大 Yaw 相对角/相对角速度、云台惯性角速度、底盘惯性角速度 |
| `28..29` | `24..25` | `faults` | `uint16_t` | `0x0000` 无故障；非零即禁动（见下表） |

同一采样时刻，`theta_rel` 和 `omega_rel` 来自 Yaw 电机，`gimbal_w = 0x82.yaw_vel`，`chassis_w = 0x83.wz_rads` 来自四轮正运动学滤波角速度（避免外置 HI91 相对电机约 20 ms 时延差在云台甩头时产生虚假底盘自转尖峰）。三种反馈帧频率不同，跨帧核对时须对齐时间戳。

**`0x84.faults` 位定义**

| 位 | 触发条件 |
| --- | --- |
| `0x0001` | HI91 离线、报告地磁参与融合或云台姿态无效 |
| `0x0002` | CAN1 总线关闭、处于初始化状态或四轮中有电机离线。单独的错误被动或告警状态不触发此位。 |
| `0x0004` | 遥控离线或控制模式为安全档 |
| `0x0008` | 安全档或急停，包括 PA15 按下 |
| `0x0010` | 导航运动指令超过 TTL |
| `0x0020` | 控制帧长度或字段非法 |
| `0x0040` | Yaw 反馈未就绪或电机状态异常 |
| `0x0080` | 任一轮温度达到 75℃，触发过温的轮子降至 70℃ 或以下后清除。Yaw 瞬时反馈力矩不触发此位。 |

### 5.4 雷达交互与恢复

1. HI91 超过 50 ms 无有效帧、模块时钟回退或校正姿态不可用时，双轴失能、四轮撤流。姿态恢复后先回右上安全挡，再切入导航挡。上电、入挡或故障恢复后都要重新发起 **STOP 握手**（`version=2, flags=0, mode=0`）。确认 `0x84.echo_seq` 回显且故障清除后，首条使能帧须使用不同的 `seq`，才可进入 HOLD 或 PATROL。
2. 合法帧中的有限速度值按分量**限幅**。`vx`、`vy` 各自限制在 ±5 m/s，底盘和巡逻角速度各自限制在 ±15 rad/s。超限只截断对应分量，正常回显序号并刷新 TTL，保留握手。未启用的自转或巡逻分量按零处理。
3. 若长度错误、版本不为 2、使用保留标志位、任一浮点值为 NaN 或 Inf、模式超出 0 至 3，或使能帧使用模式 0 或 3，固件会**拒收**该帧，立即清空运动目标并置 `0x0020`。拒收帧不更新回显序号或 TTL，恢复需重新握手。CRC 错误帧直接丢弃。
4. `ttl_ms=0` 立即清空运动目标。运动过程中超过 `min(ttl_ms, 200 ms)` 未收到新有效指令时判定**超时**，清空目标并置 `0x0010`，恢复需重新握手。

---

## 6. 遥控器挡位与上位机控制权

| 左拨杆 S2 | 右拨杆 S1 | 固件模式 | `0x82.robot_mode` | `0x83.robot_mode` | 底盘控制权 | 云台控制权 |
| --- | --- | --- | ---: | ---: | --- | --- |
| 任意 | GPS（上） | `SAFE` | 0 | 0 | 撤销驱动输出 | 双轴失能 |
| OFF（上） | ATTI（中） | `NORMAL` | 1 | 1 | 手控 | 手动自稳 |
| OFF（上） | ATTI（下） | `SPINTOP` | 2 | 2 | 手控小陀螺 | 手动自稳 |
| CL（中） | ATTI（中） | `NORMAL_TRACK` | 5 | 4 | 手控 | 本地巡航或 MPC `0x02` 跟踪 |
| CL（中） | ATTI（下） | `TRACK_FIRE` | 7 | 4 | 手控 | MPC `0x02` |
| HL（下） | ATTI（中） | `RADAR_DRIVE` | 3 | 5 | 导航 `0x03` | 航向保持或巡逻 `0x03` |
| HL（下） | ATTI（下） | `MANUAL_FEED` | 8 | 1 | 手控 | 手动自稳 |

左中、右中（`0x82.robot_mode=5`）在硬件就绪且没有有效跟踪时自动巡航，即使未连接视觉也会转动。Yaw 逆时针 120°/s，Pitch 在软限位间每 2 秒往返一次。巡航不依赖导航 `0x03`，不启动供弹机构。有效 MPC 指令可立即接管。

左中、右下（`0x82.robot_mode=7`）启动摩擦轮，双轮达速且 MPC 有效接管时才供弹。退出跟踪或视觉超时即停拨弹盘。两挡的 `0x83.robot_mode` 都是 `4`。

左下、右下为手动联调挡（`0x82.robot_mode=8`）。底盘和云台采用普通手动挡的控制方式，摩擦轮软启动至原目标转速，双轮达速且既有联锁满足后拨弹盘持续运转。该挡不接受 MPC 或导航接管。进入时清除原有导航目标，回到导航挡仍需新的 STOP 握手。手动联调和自瞄供弹之间切换时，摩擦轮可保持运转，拨弹盘按新挡位的联锁条件决定是否继续。

旧模式值 `6` 仍表示旧版 `RADAR_TRACK`，当前遥控器不再选取该模式。新增值 `8` 同步用于 V4 `diag.mode_full`。V4 主帧的 `robot_mode` 仍是原有的待机／普通／自转粗分类。

上电、遥控断联恢复或释放 PA15 急停后，先将右拨杆置于 GPS 上档。非安全挡尚未进入遥控运行态时，`0x83.robot_mode` 上报待机 `3`，`0x82` 的 `READY` 位保持为 0。

---

## 7. Python 联调参考

下列代码提供组帧函数和只读监视器。安装 `pyserial` 后调用 `monitor()` 读取三路反馈。组帧函数不写串口，`pack_mpc_02(seq)` 默认生成退出跟踪帧。

```python
import binascii
import struct
import time

FMT_02 = struct.Struct("<4B7fBH")
FMT_82 = struct.Struct("<4BI4f3BH")
FMT_83 = struct.Struct("<4BI7f2BH")
FMT_84 = struct.Struct("<8BI4fHH")
RX = {0x82: FMT_82, 0x83: FMT_83, 0x84: FMT_84}

def crc16_ccitt_false(data):
    return binascii.crc_hqx(data, 0xFFFF)

assert crc16_ccitt_false(b"123456789") == 0x29B1
assert (FMT_02.size, FMT_82.size, FMT_83.size, FMT_84.size) == (35, 29, 40, 32)

def pack_mpc_02(seq, yaw=0., yaw_vel=0., yaw_acc=0., pitch=0., pitch_vel=0.,
                pitch_acc=0., distance=0., tracking=0):
    body = struct.pack("<4B7fB", 0xA5, 0x02, 29, seq & 0xFF, yaw, yaw_vel,
                       yaw_acc, pitch, pitch_vel, pitch_acc, distance, tracking)
    return body + struct.pack("<H", crc16_ccitt_false(body))

def pack_radar_03(seq, flags, mode, ttl_ms=150, vx=0., vy=0., ch_w=0., pat_w=0.):
    body = struct.pack("<8B4f", 0xA5, 0x03, 20, seq & 0xFF, 2, flags, mode,
                       ttl_ms, vx, vy, ch_w, pat_w)
    return body + struct.pack("<H", crc16_ccitt_false(body))

def monitor(port="/dev/ttyACM0"):
    import serial
    buf = bytearray()
    counts = dict.fromkeys(RX, 0)
    start = time.monotonic()
    with serial.Serial(port, 921600, timeout=0.02) as ser:
        while True:
            buf.extend(ser.read(ser.in_waiting or 1))
            while len(buf) >= 6:
                cmd = buf[1]
                size = buf[2] + 6
                if buf[0] != 0xA5 or cmd not in RX or size != RX[cmd].size:
                    del buf[0]
                    continue
                if len(buf) < size:
                    break
                frame = bytes(buf[:size])
                if crc16_ccitt_false(frame[:-2]) != int.from_bytes(frame[-2:], "little"):
                    del buf[0]
                    continue
                del buf[:size]
                counts[cmd] += 1
                if cmd == 0x82 and counts[cmd] % 100 == 1:
                    _, _, _, seq, ms, y, vy, p, vp, mode, flags, echo, _ = FMT_82.unpack(frame)
                    attitude = (f"yaw={y:+.3f} vyaw={vy:+.3f} pitch={p:+.3f} vpitch={vp:+.3f}"
                                if (flags & 3) == 3 else "HI91 attitude invalid")
                    print(f"ms={ms} seq={seq} {attitude} mode={mode} flags=0x{flags:02X} "
                          f"active={bool(flags & 0x20)} echo={echo}")
                elif cmd == 0x83 and counts[cmd] % 50 == 1:
                    _, _, _, _, ms, _, _, wz, x, y, heading, rel, mode, flags, _ = FMT_83.unpack(frame)
                    print(f"ms={ms} imu_ok={bool(flags & 8)} chassis_yaw={heading:+.3f} "
                          f"rel={rel:+.3f} wz={wz:+.3f} odom=({x:+.3f},{y:+.3f})")
                elif cmd == 0x84 and counts[cmd] % 125 == 1:
                    _, _, _, _, ver, caps, mode, echo, us, tr, wr, gw, cw, faults, _ = FMT_84.unpack(frame)
                    print(f"us={us} radar mode={mode} echo={echo} faults=0x{faults:04X} "
                          f"omega_rel={wr:+.3f} gimbal_w={gw:+.3f} chassis_w={cw:+.3f}")
            elapsed = time.monotonic() - start
            if elapsed >= 2.0:
                print("  ".join(f"0x{k:02X}={v / elapsed:.1f} Hz" for k, v in counts.items()))
                counts = dict.fromkeys(RX, 0)
                start = time.monotonic()
```
