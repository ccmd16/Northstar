# 哨兵云台 MPC 通信协议 v2.0

适用于 DM-MC02（STM32H723）整车固件和 `sp_vision_25` 上位机。**上位机每 10 ms 发一帧 `0x02`，下位机每 2 ms 回传一帧 `0x82`。** 双轴在本地闭环运行。**左中、右中不供弹，但在无目标或视觉未连接时会自动巡航。左中、右下会启动摩擦轮，达速且跟踪生效后自动供弹。**

| 方向 | 命令字 | 载荷 | 总长 | Python `struct` 整帧格式 |
| --- | --- | ---: | ---: | --- |
| 上位机 → 下位机 | `0x02` MPC 指令 | 29 B | 35 B | `<4B7fBH` |
| 下位机 → 上位机 | `0x82` 云台反馈 | 23 B | 29 B | `<4BI4f3BH` |

旧版 `0x01` 不再接收，`0x81` 不再发送。`0x82` 现为角度和角速度反馈，原先预留的四元数格式已取消。上位机原来的 `SP` 帧和 `io::CBoard` CAN 帧均不能直接使用。

## 1. 改上位机时先看这里

1. 用一个收发线程或串口管理器独占 USB CDC。按字节流拆包，分别处理 `0x82`、`0x84`、`0x83`。收到有效姿态后再启动插值，不能继续等待 `SP` 帧头。
2. `0x82` 的 `status_flags & 0x03` 等于 `0x03` 时，两轴测量均有效。缓存带时间戳的姿态。需要四元数时使用 `Rz(yaw) · Ry(pitch)`，横滚按零处理。跨 ±π 取最短弧插值。MCU 毫秒时钟和主机 `steady_clock` 的起点不同，按图像时间取姿态前先映射到同一时基。
3. `status_flags & 0x04` 非零表示允许接管。此时用 `Plan.yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc` 填入前六个浮点数。使用规划结果，别把 `target_yaw/target_pitch` 当作规划输出。没有距离数据就填 `0.0f`。
4. **上位机负责判断观测是否过期、求解结果是否可用。** 只有允许接管、目标有效、规划可用并且 `Plan.control` 为真时才发 `tracking=1`。其他情况发 `tracking=0`、七个浮点数全零。相机卡住时，定时发送线程也要根据最后一次有效观测的时间主动退出跟踪。
5. 在回传中查看 `echo_seq` 和 `status_flags & 0x20`。前者确认下位机接受了哪一帧，后者才表示 MPC 正在控制。`robot_mode` 是整车模式，不能沿用 `SP` 协议的 `mode==1` 判断。

## 2. 链路与分帧

板载 USB-C CDC 虚拟串口，Linux 常见为 `/dev/ttyACM0`。配置 `921600 8N1`，无流控。多字节字段为小端，浮点数为 4 字节 IEEE 754，结构体按 1 字节打包。表中偏移从整帧第 0 字节算起。

```text
A5 | cmd_id | len | seq | payload[len] | crc_lo | crc_hi
 0      1      2     3        4…
```

- `len` 只计载荷，整帧长度为 `len + 6`。每个命令字独立维护 8 位 `seq`，按 0 至 255 循环。
- CRC-16/CCITT-FALSE，`poly=0x1021`、`init=0xFFFF`、`refin=false`、`refout=false`、`xorout=0`。覆盖帧头至载荷末尾共 `4 + len` 字节，低字节在前。ASCII `123456789` 的结果为 `0x29B1`，线上为 `B1 29`。不要复用原 `SP` 或 UART7 的 CRC 实现。
- 云台和雷达共线。三帧同时到期时依次为 `0x82`（29 B）、`0x84`（32 B）、`0x83`（40 B），总计 101 B。一次串口读取可能得到半帧、一帧或多帧。按 `0xA5` 找头，等够整帧再验 CRC。长度大于 64 或 CRC 错误时丢一个字节重新找头。CRC 正确的其他命令按整帧跳过或另行分发。
- `0x03` 控制底盘或导航巡逻，`0x83/0x84` 为雷达反馈。雷达握手和超时独立，详见 [统一通信协议](HOST_PROTOCOL.md)。

## 3. 下发 `0x02` · 35 字节

| 偏移 | 字段 | 类型 | 约定 |
| ---: | --- | --- | --- |
| 0–3 | `sof, cmd_id, len, seq` | 4 × u8 | `A5 02 1D seq` |
| 4–7 | `yaw` | f32 | 与 `0x82.yaw` 同一参考系的绝对角，rad，左转为正，建议用 [−π, π] |
| 8–11 | `yaw_vel` | f32 | 偏航角速度前馈，rad/s，限幅 ±8 |
| 12–15 | `yaw_acc` | f32 | 偏航角加速度前馈，rad/s²，限幅 ±50 |
| 16–19 | `pitch` | f32 | 与 `0x82.pitch` 同一参考系的绝对角，rad，低头为正 |
| 20–23 | `pitch_vel` | f32 | 俯仰角速度前馈，rad/s，限幅 ±4 |
| 24–27 | `pitch_acc` | f32 | 俯仰角加速度前馈，rad/s²，限幅 ±100 |
| 28–31 | `distance` | f32 | m，遥测用，限幅 0 至 30，不参与闭环 |
| 32 | `tracking` | u8 | `0` 退出跟踪，`1` 请求跟踪。其他值非法 |
| 33–34 | `crc16` | u16 | 对偏移 0–32 计算 |

**两轴均发绝对角，速度和加速度正方向与各自角度一致。** 上位机按低头为正发送 Pitch 的三个量，下位机统一取反转为抬头正。电机目标软限位以编码器为准，抬头正的范围为 −30.702° 至 +17.0°。对地角与编码器角相等时，对应协议角约 `[−0.296706, +0.535845] rad`。实测角或目标角到达边界时，向外的速度和加速度前馈分别置零，仍允许向内恢复。

**上下行均使用安装校正后的 HI91 对地姿态。** 设 `yaw`、`pitch` 是当前 `0x82` 的测量值，`yaw_cmd`、`pitch_cmd` 为最新有效目标，`pitch_enc_up` 为抬头正的编码器角。固件每个控制周期都按下面的关系重新计算误差，统一使用 rad。

- `yaw_error = wrap_pi(yaw_cmd − yaw)`
- `pitch_error_up = clamp(pitch − pitch_cmd, enc_min − pitch_enc_up, enc_max − pitch_enc_up)`

例如云台对地低头 15°、编码器低头 3° 时，若上位机请求低头 17°，等效编码器目标为低头 5°。若底盘又低头 2° 且编码器读数尚未变，对地角已达到目标，角差随即变为零。无需上位机另加安装角补偿。

每个有效控制周期使用最近一帧的角度、速度、加速度，直到被新指令替换或退出跟踪。角速度经下位机限幅修正后加入角度环输出。角加速度按原始指令参与惯量补偿，仍受协议限幅和俯仰行程约束。退出跟踪后清除偏航前馈滤波状态，保留重力、摩擦、底盘自转补偿和电机限幅。运动前馈力矩仍受各轴软件力矩上限的 25% 约束。协议不含发射位，`Plan.fire` 不发送。

### 跟踪、锁角与巡航

- 左中、右中（模式 5）在硬件就绪且无有效跟踪时开始巡航，允许视觉未连接。Yaw 相对地面逆时针 120°/s，Pitch 在编码器软限位之间每 2 秒往返一次。巡航期间 `ACTIVE=0`，`tracking=0` 无法让云台一直静止。
- 合法 `tracking=0` 或视觉超时会撤销跟踪，清零视觉前馈。从有效跟踪退出时，锁存当前对地偏航和对地俯仰。模式 5 锁角满 1 秒后恢复巡航，模式 7 保持锁角。连续退出帧不重置计时。锁角和巡航期间，新的有效 `tracking=1` 均可立即接管。
- 距最后一次成功解析合法 `0x02` **达到 50 ms** 时，清除在线、跟踪请求、接管和前馈。`tracking=0` 帧可以维持通信在线。错误长度、错误 CRC、非法跟踪值、任一浮点数为 NaN 或 Inf、旧帧和雷达帧都不能刷新计时或回显。
- 只判断通信超时。`seq` 用于回显和统计。重复或回绕的合法序号照常接受，连续重发同一目标会继续保持在线。没有图像时间戳或目标年龄字段。
- 遥控或硬件不允许接管时，合法指令仍可回显。恢复就绪后必须再收到一帧合法 `tracking=1` 才接管。手动档和导航巡逻保持各自控制权，安全档及遥控断联使双轴失能。

## 4. 回传 `0x82` · 29 字节

| 偏移 | 字段 | 类型 | 约定 |
| ---: | --- | --- | --- |
| 0–3 | `sof, cmd_id, len, seq` | 4 × u8 | `A5 82 17 seq`，本帧发送序号 |
| 4–7 | `mcu_time_ms` | u32 | `HAL_GetTick()`，毫秒，按无符号差值处理回绕 |
| 8–11 | `yaw` | f32 | HI91 对地偏航角，左正，rad，范围 [−π, π] |
| 12–15 | `yaw_vel` | f32 | HI91 对地偏航角速度，左正，rad/s |
| 16–19 | `pitch` | f32 | HI91 对地俯仰角，低头正，rad |
| 20–23 | `pitch_vel` | f32 | HI91 对地俯仰角速度，低头正，rad/s |
| 24 | `robot_mode` | u8 | 当前固件模式，见下表 |
| 25 | `status_flags` | u8 | 按位判断，见下表 |
| 26 | `echo_seq` | u8 | 最近接受的 `0x02.seq`。上电初始为 0，断流后保留 |
| 27–28 | `crc16` | u16 | 对偏移 0–26 计算 |

HI14R3 工作在六轴模式，不使用地磁。固件将 HI91 原始四元数和陀螺数据按[安装旋转](docs/hi91-mount.md#结果方向)转换到云台坐标，再求取姿态与欧拉角速度。以启动后的首个有效云台朝向为零偏航，航向可能随时间漂移，俯仰以水平仪实测的机械水平为零。启用视觉前须核对相机外参与这一俯仰基准是否一致。此帧不传横滚、弹速、颜色、发射许可或计数。

HI91 报告地磁参与融合、超过 50 ms 无有效帧、模块时钟回退或前向轴接近竖直导致航向不可用时，两轴有效位、`READY` 和 `ACTIVE` 一起清零，双轴失能、四轮撤流。丢弃无效样本，不跨断流插值。切回六轴或模块时钟回退后重建偏航零位，正常计时回绕不改变零位。姿态恢复后先回右上安全挡，再进入跟踪挡，收到新的有效指令后才能接管。

| 掩码 | 名称 | 置位含义 |
| --- | --- | --- |
| `0x01` | `YAW_VALID` | 校正后的 HI91 姿态有效 |
| `0x02` | `PITCH_VALID` | 与偏航有效位同步 |
| `0x04` | `READY` | 遥控映射为模式码 5 或 7，处于遥控运行态，双轴已运行，对地自稳及俯仰输出开启，HI91 姿态与电机反馈可用 |
| `0x08` | `ONLINE` | 距上次合法 `0x02` 不满 50 ms |
| `0x10` | `TRACKING` | 在线且最近一帧请求跟踪 |
| `0x20` | `ACTIVE` | 双轴已接受 MPC 接管。不能据此推断角度已到位 |
| `0x40` | `FF_LIMITED` | 最近在线跟踪请求的速度或加速度至少一项被协议限幅。不含机械软限位和力矩限幅 |
| `0x80` | 保留 | 当前为 0 |

典型值为 `0x07` 就绪待命、`0x0F` 已收到退出帧且就绪、`0x3F` 跟踪生效、`0x7F` 生效且前馈被限幅。刚上电的回显和序号 0 可能相同，核对回显时也要检查 `ONLINE`。

| `0x82.robot_mode` | 模式 | 云台控制 |
| --- | --- | --- |
| 0 | `SAFE` | 失能 |
| 1 / 2 | `NORMAL / SPINTOP` | 手动 |
| 3 | `RADAR_DRIVE` | 雷达保持或巡逻 |
| 5 | `NORMAL_TRACK` | 左中、右中，手动底盘，无目标巡航，有目标跟踪，不供弹 |
| 6 | `RADAR_TRACK` | 旧版导航跟踪模式码，当前遥控映射不再选择 |
| 7 | `TRACK_FIRE` | 左中、右下，手动底盘，MPC 跟踪并允许供弹 |
| 8 | `MANUAL_FEED` | 左下、右下，手动底盘和云台，达速联锁满足后机构持续运转 |

模式码 7 使用有效跟踪状态控制拨弹盘。`tracking=0`、视觉超时或云台失去接管条件时，立即撤销供弹。保持左中、右下时摩擦轮继续运转，重新接管且联锁满足后会恢复供弹。模式码 8 的机构运行不依赖视觉，`READY` 和 `ACTIVE` 均为 0。合法视觉帧仍可回显，但不接管云台。`ACTIVE` 表示跟踪生效，不能据此判断拨弹盘是否运转。

`0x82` 直接使用 [robot_mode.h](Core/Inc/robot_mode.h) 编号，4 未使用。`0x83.robot_mode` 仍用原雷达协议的汇总编号。两者不能混用。

## 5. 上位机 C++17 数据结构

适用于当前 x86_64 小端主机。每次先生成除 `crc16` 外的整帧，再用 `crc16_ccitt_false(&cmd, sizeof(cmd) - 2)` 填尾部。接收端先通过长度和校验，再用 `std::memcpy` 复制到结构体。

```cpp
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

#pragma pack(push, 1)
struct MpcCommand {
    std::uint8_t sof = 0xA5, cmd_id = 0x02, len = 29, seq = 0;
    float yaw = 0, yaw_vel = 0, yaw_acc = 0;
    float pitch = 0, pitch_vel = 0, pitch_acc = 0;
    float distance = 0;
    std::uint8_t tracking = 0;
    std::uint16_t crc16 = 0;
};

struct MpcFeedback {
    std::uint8_t sof, cmd_id, len, seq;
    std::uint32_t mcu_time_ms;
    float yaw, yaw_vel, pitch, pitch_vel;
    std::uint8_t robot_mode, status_flags, echo_seq;
    std::uint16_t crc16;
};
#pragma pack(pop)

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
static_assert(sizeof(MpcCommand) == 35 && offsetof(MpcCommand, tracking) == 32);
static_assert(sizeof(MpcFeedback) == 29 && offsetof(MpcFeedback, echo_seq) == 26);

inline std::uint16_t crc16_ccitt_false(const void* data, std::size_t size) {
    const auto* bytes = static_cast<const unsigned char*>(data);
    std::uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < size; ++i) {
        crc ^= std::uint16_t(bytes[i]) << 8;
        for (int j = 0; j < 8; ++j) {
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
        }
    }
    return crc;
}
```

发送线程每周期重新构造零初始化的 `cmd`。下例中，`allow_tracking` 由上位机根据最新反馈、观测时效、求解状态及数值合法性判断，`seq` 是上位机独立维护的 `std::uint8_t`。串口写入时需处理短写。

```cpp
MpcCommand cmd{};
cmd.seq = seq++;
if (allow_tracking && plan.control) {
    cmd.yaw = plan.yaw;
    cmd.yaw_vel = plan.yaw_vel;
    cmd.yaw_acc = plan.yaw_acc;
    cmd.pitch = plan.pitch;
    cmd.pitch_vel = plan.pitch_vel;
    cmd.pitch_acc = plan.pitch_acc;
    cmd.tracking = 1;
}
cmd.crc16 = crc16_ccitt_false(&cmd, sizeof(cmd) - 2);
```

`distance` 在此示例中保持 0。上位机现有 `Planner` 调用 `tiny_solve` 后仍可能在未收敛时给出 `control=true`，不能仅据此判定解有效。

## 6. 逐字节核对

下面三帧均含 CRC，可直接用作离线测试向量。先核对退出帧和反馈，再核对跟踪帧。跟踪帧仅用于离线比对，真机上会请求云台运动。

**退出跟踪**，`seq=0`，其余载荷全零，CRC 为 `0x2055`。

```text
A5 02 1D 00  00 00 00 00  00 00 00 00  00 00 00 00
00 00 00 00  00 00 00 00  00 00 00 00  00 00 00 00
00  55 20
```

**跟踪请求**，`seq=255`，Yaw 三项为 `(0.25, 1.5, −12.5)`，Pitch 三项为 `(−0.125, 0.75, −6.25)`，`distance=3`，`tracking=1`，CRC 为 `0x73C5`。

```text
A5 02 1D FF  00 00 80 3E  00 00 C0 3F  00 00 48 C1
00 00 00 BE  00 00 40 3F  00 00 C8 C0  00 00 40 40
01  C5 73
```

**模拟反馈**，`seq=0`，`mcu_time_ms=20`，Yaw 为 `(0.25, 1.5)`，Pitch 为 `(−0.125, 0.75)`，模式 5，`status_flags=0x3F`，`echo_seq=255`，CRC 为 `0x4E64`。

```text
A5 82 17 00  14 00 00 00  00 00 80 3E  00 00 C0 3F
00 00 00 BE  00 00 40 3F  05 3F FF  64 4E
```

固件实现见 [协议常量](Core/Inc/vision_comm.h)、[USB 收发](Core/Src/vision_comm.c)、[Yaw 控制](Core/Src/m3508_chassis.c) 和 [Pitch 控制](Core/Src/gimbal_ctrl.c)。
