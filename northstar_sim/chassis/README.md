# 北极星 C 底盘代码

核心为可移植 C11，无全局单例、堆分配、HAL 和物理设备依赖。平台自己持有状态。主机可编译为动态库和测试程序。M4F、M7F 单精度硬浮点库仅供移植，最终应按实际 MCU、FPU、ABI、工具链重编。可选 H7 监听适配层独立编译。

## 先看数据怎么流动

```text
只读首测
CAN 标准帧、DBUS、AHRS → ns_observe → 原始帧统计 / 只读快照 → 调试器或低优先级日志

在线控制的板级接入边界
CAN RX 队列 → ns_receive → NsFeedback ───────────────────────────┐
DBUS → ns_dbus_read → ns_rc_input ┐                               │
AHRS → ns_attitude_input ─────────┤                               ↓
电压、独立安全输入、接地判据 ──────┴→ NsInput → ns_runtime_step → NsCycle
                                                │                 ├→ tx 虚拟帧批次
                                                ├→ ns_step        └→ ns_log_push → 单消费者 → 文件
                                                └→ ns_pack

仿真
浏览器 → console.py → simulation.py → bridge.py → ns_step → 六轴力矩 → MuJoCo
                         ↑___________________________________________│
虚拟 CAN 试验由 virtual_bus.py 替换掉直接调用，独立编码回报、解码输出并推进 MuJoCo。
```

| 文件 | 职责 |
|---|---|
| [ns_observe.h](include/ns_observe.h) | 只读登记标准帧、总线来源、收包间隔、开关、反馈年龄，不提供发送对象 |
| [ns_sensors.h](include/ns_sensors.h) | 可选 DBUS 和受检的安装旋转矩阵，外部提供 AHRS |
| [ns_can.h](include/ns_can.h) | 两个轮电调与四个关节的映射、解包、组包 |
| [ns_chassis.h](include/ns_chassis.h) | 模式、状态估计、限速、LQR 插值、重力前馈、保护与输出 |
| [ns_vmc.h](include/ns_vmc.h) | 闭链前向状态、虚功映射、伸腿力和摆腿力矩 |
| [ns_runtime.h](include/ns_runtime.h) | 驱动握手、全轴新鲜性、总线状态与故障锁存 |
| [ns_log.h](include/ns_log.h) | 单生产者和单消费者二进制日志队列 |
| [test_chassis.c](tests/test_chassis.c) 和 [virtual_bus.c](tests/virtual_bus.c) | 测试专用虚构地址、量程、方向和回报，禁止当实机样例表使用 |

## 只读接入示意

以下代码由同一任务按时间顺序使用。先在静态区分配实例，禁止把整个日志队列压在控制任务栈上。外设、驱动、接收中断和帧过滤仍需按主控补齐。

```c
#include "ns_observe.h"
static NsObserver rx_state;
static NsObservation watch;

void observation_init(void) {
    ns_observe_init(&rx_state);
}
void on_standard_data(const NsFrame *frame, uint32_t stamp_us) {
    /* NULL keeps raw discovery only. */
    ns_observe_frame(&rx_state, NULL, frame, stamp_us);
}
void on_dbus_packet(const uint8_t *data, size_t len, uint32_t stamp_us) {
    ns_observe_dbus(&rx_state, data, len, stamp_us);
}
void observation_tick(uint32_t now_us) {
    ns_observe_snapshot(&rx_state, NULL, NULL, NULL, NULL, NULL, 0, now_us, &watch);
}
```

先检查 rx_state.id、rx_state.used、watch.switches、watch.raw_channel 和 watch.fresh_radio_frame。未测项默认零值不能解释为已连接。未收帧的年龄为 UINT32_MAX，过期数据仍可能保留最后的原始值，读取时先核对 fresh 标志。启用已知映射时重置会话，并在接收和快照端传入同一张表。首版只读程序不应链接运行发送路径。

## 可选的 H723 首测接口

仅在新车确实选用 STM32H723 与匹配的 CubeH7 FDCAN HAL 时使用。将 [ns_h7_monitor.c](ports/stm32h7/ns_h7_monitor.c) 和 [头文件](ports/stm32h7/ns_h7_monitor.h) 放进只读工程，配合上述观察器。库本身不包含此驱动。工程不能包含 tests/h7_mock。原小车的引脚、过滤器和 CAN FD 配置均没有移植。

1. 板级工程负责时钟、收发器、电源、总线时序、过滤器、消息 RAM 和启动。只读工程要配置经典 CAN、总线监听模式和接收 FIFO。确认总线上另有可正常应答的节点，纯监听节点不回 ACK，缺帧不代表设备故障。使用独立时间源记录 FIFO 取帧时刻，堆积时会引入误差。
2. 由单一任务拥有 HAL 和观察器。例如每次调用 `ns_h7_monitor_one(&obs, NULL, h, logical_bus, FDCAN_RX_FIFO0, now_us)` 最多消费一帧。传入 1 起的逻辑总线号，启动阶段先不传映射。每次读取都重新取时，限制每批处理帧数。FIFO 丢帧、错误计数与总线状态另由平台采集。
3. 空队列返回 EMPTY，标准数据帧返回 OBSERVED，有已核准映射且解码成功才返回 DECODED。配置、HAL 读取、帧格式错误分别返回 CONFIG、READ、REJECTED。兼容两类 DLC 宏。该函数核对 HAL 配置和外设 MON、INIT、FDOE 位，既不启动总线，也不写发送寄存器。
4. 在仓库根目录运行 `python check_h7.py` 验证模拟 HAL。附加 `--cube "已有 H723 工程目录"` 则对照工程头文件生成单个目标文件并检查外部符号。[本次结果](../generated/h7_checks.json) 仅确认 ABI 和收包逻辑，没有验证板上时钟、引脚及真实通信。

监听时的应答行为参见 [Bosch M_CAN 手册 3.1.6](https://www.bosch-semiconductors.com/media/ip_modules/pdf_2/m_can/mcan_users_manual_v331.pdf#page=71)。

## 板级运行契约

- 控制时钟单调递增，使用 32 位微秒计数，差值按无符号计算。允许跨自然回绕。不要按不同的时基合并反馈。接收 ISR 只入队，消费任务顺序更新反馈。主控需要监视队列溢出、阻塞时间和总线错误。
- NsInput 采用 SI，姿态 rad，角速率 rad/s，长度 m，线速度 m/s，电压 V，温度 ℃。正俯仰为车头向下。四髋数组顺序是 L217、L117、R217、R117。六轴在每侧两个髋后插入轮，位序 L217、L117、Lwheel、R217、R117、Rwheel。不要在摇杆、姿态、控制输出重复反向。
- 映射不全、未核验或未独占 C620 组时，运行入口不得构建任何发送帧。只有有效路由才可能发出失能请求。发送失败、链路中断、队列阻塞和空批次均需依靠独立硬件禁止输出，不能认为未发帧便已断能。
- 运行层先调用 ns_runtime_init，再由周期任务给 ns_runtime_step 传递经过时间对齐的测量和上周期总线结果。输入由外部给出实际电压、传感器有效性、独立 safety_ok 和接地 supported，不能硬编码为真。未实现 BMS、继电器、硬件急停、IMU 原始寄存器、姿态滤波器或接地检测。控制侧另有温度、电压、反馈、姿态、周期、关节工作域和跟踪误差检查。
- STOP 下中立状态持续约 150 ms 才进入 READY。允许阶段由测试工况独立决定。目标姿态必须预先准备好，启动时髋角误差须在 0.09 rad 内。架空和接地不得在运行中直接切换。全程禁止用仿真自动初值替代真实历史样本。
- 四髋需在请求后以较新的回报确认开启，六路均需更新，才继续输出。C620 没有达妙式开关应答，等待期间仅刷新零电流。架空有效掩码 0x1B，轮端始终为零，地面为 0x3F。停止时触发四髋失能命令和两轮零电流，等待更新的关节回报。轮指令零值无法证明轮子静止或母线已断电。
- NsCycle.gate 的 0/1/2/3/4 对应空闲、等待确认、活动、锁存、等待停机回报。和 NsOutput.phase 的 0/1/2/3/4 安全、就绪、架空、接地、故障是两个不同字段。只有明确排除原因、STOP、中立、读数合格并给出独立复位信号后才能清故障。禁止每周期自动清错。
- 运行输出先按整批检查，板级还须安排多个邮箱、发送时序、超时、总线仲裁及失败补救。内存批次本身不提供原子上总线的保证。若实际 8009P 控制模式、状态字或反馈 ID 结构与当前纯力矩 MIT 假设不同，需修改驱动并重做字节测试。
- 设置控制步长、轮距、轮径、传动和力矩上限后应重新设计对应的七节点表。导出的 ns_sim_cad_0N.c 含编译保护，仅供离线或隔离测试。使用夹具假表编译出库不构成可控实车。
- 程序应在独立运行栈验证 WCET、栈水位、看门狗、缓存一致性、浮点上下文和中断优先级。build 下的 .su 是单个函数静态栈估计，不能替代任务高水位或完整调用链。保持 C11 与有效的 isfinite 检查，不开 fast-math。

## 停机位速查

先看第一条 fault 非零行及前 1 秒。多个原因可以按位叠加。

| 位值 | 解释 | 位值 | 解释 |
|---:|---|---:|---|
| 0x00001 | 配置错误 | 0x00002 | 控制周期异常 |
| 0x00004 | 遥控失联或无效 | 0x00008 | IMU 失联或无效 |
| 0x00010 | 电机回报异常 | 0x00020 | 欠压 |
| 0x00040 | 倾角过大 | 0x00080 | 角速度超限 |
| 0x00100 | 机构范围或姿态不符 | 0x00200 | 非有限数值 |
| 0x00400 | 连续失去双轮支撑 | 0x00800 | 温度超限 |
| 0x01000 | 模式、未就绪或安全许可 | 0x02000 | 持续限幅 |
| 0x04000 | 关节应答异常 | 0x08000 | 总线或看门狗异常 |
| 0x10000 | 映射未验证或无效 | 0x20000 | 腿长偏离平滑目标 |

## 文件记录

ns_journal_init 后，生产任务用 ns_log_push(queue, now_us, &cycle.sample, &cycle) 复制快照。单独的低优先级消费者调用 ns_log_pop。每帧 192 字节，小端编码，标记 NSL1，含序号、时间戳、丢包、故障、掩码、传感器、参考、测量与输出，前 188 字节计算 CRC32。C620 原始电流和逐轴温度在接收结构内，NSL1 只存峰值温度，若需要原始总线波形请另存原帧旁路日志。

32 条队列在 500 Hz 时只够约 64 ms，满速流量 96 kB/s。需按存储延迟测量配置独立缓冲，批量写入和同步由后台完成。SD 故障不许阻塞控制，必须监控掉帧。当前库提供 RAM 队列和主机文件回环，板上 FatFS、SDMMC/SPI 和掉电末尾处理尚未接入。板级另存会话清单，包含固件、参数哈希、装配和电源信息，以及复位原因。

在项目根目录运行 `python read_log.py 路径.nsl --csv 新文件.csv` 可检查缺帧、CRC 及不完整尾部，输出文件需为新文件。该格式独立于小车历史 BIN。网页的 CSV 是仿真遥测，单位由各列名称注明。
