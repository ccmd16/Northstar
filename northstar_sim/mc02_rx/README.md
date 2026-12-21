# 北极星单底盘 | MC02 预测试

**2026-12-20 · 只观测 · ELRS 尚未实机验证**　[参数与未确认项](plan.json)　[同视角模型图](overview.jpg)

本轮目标是认清六台设备的身份、检查主控传感器与遥控采集链路。没有使能、抱姿、自动收腿、平衡或控制输出。ELRS 通道未分配控制功能，不能依靠遥控断电。固件不接管 TB47S 保护，不给旧固件或独立供电的驱动提供急停。

## ELRS 接收与通道核对

按串口型接收机设计。具体型号、供电、插头朝向和实际输出设置待核对。接收机的 [Serial Protocol](https://www.expresslrs.org/quick-start/webui/) 选普通 CRSF，UART Baud 为 420000，关闭反相，8N1。此版只监听接收机发给主控的单向数据，无回传、配置或对频功能。SBUS 和 PWM 输出不能直接解码。

| 信号 | MC02 端 | 本轮连接原则 |
|---|---|---|
| 接收机 TX | UART7_RX，PE7，P13 的 R | 只接兼容 3.3 V 的非反相串口信号。P6 是带反相器的旧 DBUS 口 |
| 接收机 GND | UART7 同口 GND | 按实物丝印核对地线 |
| 接收机 RX | UART7_TX，PE8 | 这版不使用，留空 |
| 接收机供电 | P13 的 VCC_5V 未开启 | 先核对接收机电压和供电方式。禁止把电池电压直送接收机或把外部电源接回板端 5V |

断电核对接线。板上 UART7 的 [四针原理图第 2 页](D:/文档/DM-MC02-H7-硬件资料/DM-MC02-H7_电路原理图_240124.pdf) 与[手册第 9 页](D:/文档/DM-MC02-H7-硬件资料/DM-MC02-H7_主文档.pdf)的三针表有出入，按实物 UART7 的 R、G 信号核实，不能只数针脚或按线色接。参见[管脚标注图](D:/文档/DM-MC02-H7-硬件资料/DM-MC02-H7_管脚标注图_240127.pdf)。

收包路径为 [UART7 中断和队列](Core/Src/elrs_uart.c) → [CRSF 解码](rx/ns_elrs.c) → [g_ns_elrs.sample 快照](Core/Src/measure.c) → [read_rx.py](tools/read_rx.py)。[开源库及固定版本](third_party/crsf-c/UPSTREAM.md)已随工程保存，离线编译无需再下载。

在驱动动力已隔离、确认主控烧入匹配镜像后，使用下列命令读取 20 次快照。终端只显示遥控，完整数据保存在电脑 records 目录。没有参数时脚本只检查本地 ELF。

```powershell
Set-Location -LiteralPath 'D:\stm32test\northstar_mc02_rx'
& 'D:\ARBATOS\tools\pyocd-h7\Scripts\python.exe' -B tools\read_rx.py --live --elrs --count 20
```

1. 看 `elrs.bytes` 和 `rc_count` 是否持续增长。字节为零先查供电和 TX 路径。有字节但无通道帧，查串口协议、波特率、反相、`crc_bad`、`length_bad`、`uart_errors` 和 `dropped`。
2. 每次只动一个摇杆或开关，保持至少两次快照，记录 CH 编号、两端、中位及方向。`elrs.raw[0..15]` 对应 CH1～16，保留最后一次 11 位原始值，[协议中位为 992](https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md#0x16-rc-channels-packed-payload)。[某些 ELRS 模式](https://github.com/ExpressLRS/ExpressLRS/blob/df291e7cee2605d6af7afb775f8a4af5be651e51/src/src/rx-serial/SerialCRSF.cpp)用 CH15/16 传链路信息。不要预设开关号。
3. 在无动力条件下核对断联与恢复。快照每 500 ms 更新。`fresh` 表示采样当时距离最后有效通道帧不足 100 ms 且未出现接收中断，超时后终端隐藏旧通道。独立的 `link_known` 表示 1 秒内收到有效 0x14 链路统计，`link_ok` 还要求上行 LQ 大于零。无统计显示 RF unknown，LQ 为零显示 RF LOST。两种时间窗只供诊断，连续串口帧不能保证无线链路正常，也不能授权电机使能。

## 现在只做断电核对

1. 保持整车断电，先拍一张从正上方看的全景。用纸箭头标出炮管回中时的车头，同时拍到 MC02 的接口、CAN1 出线、分电板和能切断电机电源的位置。看不清的地方再补局部。已有达妙助手参数截图就附一张左前关节的，缺图先留空，无需为此通电。
2. 从侧面照片看，近侧有线束从链轮边垂向连杆。固定好线束和主控，检查绝缘、连接器锁止及全行程余量。让机械同学检查可靠承托、限位和防翻。带气弹簧的机构断电仍有储能，不要用手掰直腿或靠近夹点。图里凳子的承载和防滑尚未核对。[能量隔离与残余能量原则](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.147)
3. 确认电源拓扑、极性、板卡版本、独立断电点。首次板级验证时，先物理隔离全部驱动动力和可能反送电的路径，确认只给主控和所需传感器供电的办法。现有接线若做不到，就停在断电核对。板上原程序未知，先不要整车通电或试动作。
4. 后续分开做主控验证、单台身份核对、合并总线监听。每次改接先断电。禁止向有重复地址的多台达妙一起下发参数。上电配置和动作试验另行准备，首测不需要转轮试方向。

## 照片和模型的对应关系

![若照片左端为前，近侧是左侧。青色短臂 117，黄色长臂 217。](overview.jpg)

- 以车体为基准，+X 是炮管回中时的正前，+Y 向左，+Z 向上。俯仰正为车头向下，横滚正为左侧抬高，偏航正为左转。未来云台转动不改变底盘坐标系。
- 暂按照片左端为前、靠镜头为左。模型取同侧视角，隐藏上装与部分遮挡件，姿态仅作辨认。原始 URDF 没有 transmission 或 mimic 标记。根据 [OBJ 齿形测量](G:/ChatGPT/rm电控/northstar_sim/generated/transmission.json)，+X 侧链轮约 17 对 17 齿，推定连接青色短臂 117，−X 侧约 21 对 21 齿，推定连接黄色长臂 217。真实传动归属、零位和转动正负仍未测。
- [控制器数组](G:/ChatGPT/rm电控/northstar_sim/chassis/include/ns_chassis.h) 按左 217、左 117、左轮、右 217、右 117、右轮排。若实车与模型一致，按下表应是 **4、3、1、6、5、2**。首测按原始帧号记录，未把这个推断绑定为控制输出。
- 主控临时靠前。先检查固定情况、原始六轴和静态重力方向。只靠静止重力无法确定绕竖直轴的朝向。换位置或转向后需重新确认安装旋转、静态零偏和动态轴向。
- 实称总重约 **14.85 kg**，含 TB47S、无上装。单侧转动部分 3140.5 g，含连接件的单侧总成 3650 g，两个口径有重叠。每侧气弹簧标称 300 N。旧仿真 18 kg 包含上装的合并惯量，隐藏网格不改变动力学。保留旧仿真结果，待重心、惯量和轮速比核准后再做实车版动力学。改装减速箱不能直接套原厂 P19 速比。

## CAN1 地址计划

单路 CAN1 经过分电板接六台驱动，CAN2、CAN3 本轮不用。监听采用经典 CAN 标准数据帧，暂按 1 Mbit/s。**下列编号仍是计划值，未写入、未读回。**

| 车体位置 | 设备 | 设备编号 | 预期反馈帧 ID | 对应模型 |
|---|---|---:|---|---|
| 左轮 | M3508 + C620 | 1 | 0x201 | Lwheel |
| 右轮 | M3508 + C620 | 2 | 0x202 | Rwheel |
| 左前 | J8009-2EC | 3 | 0x13 | L117 |
| 左后 | J8009-2EC | 4 | 0x14 | L217 |
| 右前 | J8009-2EC | 5 | 0x15 | R117 |
| 右后 | J8009-2EC | 6 | 0x16 | R217 |

- C620 的设备号与反馈帧 ID 不同。1～4 号共用控制帧 0x200，本固件不发送。**不要长按 SET，自动校准会带动电机旋转。** [大疆 C620 用户指南](https://cdn-hz.robomaster.com/robomasters/public/document/RoboMaster%20C620%20Brushless%20DC%20Motor%20Speed%20Controller%20V1.01.pdf#page=31)
- 达妙按最新口述采用 [J8009-2EC](https://www.dmbot.cn/index.php?c=show&id=104)。表中关节的反馈帧是建议的 Master ID。若界面为 HEX，左前 CAN_ID 填 03、Master ID 填 13，后者十进制为 19。四个建议 Master ID 十进制依次为 19、20、21、22。先单独核对型号、版本、模式、波特率、CAN_ID、Master ID、反馈策略及 P/V/T 范围，保留原值。未读回前不预设 MIT 或沿用 8009P 参数。[达妙协议 V1.4](D:/文档/dm_wheelleg/02_协议与调试/达妙驱动控制协议_V1.4.pdf)
- 本程序无查询、无应答、无改 ID 命令。若只有一个正常模式的发送节点和一个监听器，总线可能缺少 ACK。某些反馈策略还需要收到请求才会回报。只见两个轮电调、只见一条重复 ID 或无帧，都不足以证明关节损坏或六台已在线。[Bosch M_CAN 第 3.1.6 节](https://www.bosch-semiconductors.com/media/ip_modules/pdf_2/m_can/mcan_users_manual_v331.pdf#page=71)

## 核对数据

| 项目 | 看哪些值 | 能说明什么 |
|---|---|---|
| 板级启动 | stage=3、error=0、uptime_ms 持续递增 | 已进主循环。0x100 为 DBUS 初始化失败，0x800 为 ELRS 初始化失败，0x200/0x400 为监听启动或运行配置异常 |
| CAN1 | monitored=true、tx_pending=0，关注 fifo_lost、overflow、read_errors | 看监听状态及丢包，不能据此确认执行器失能 |
| 帧 | frames 内的 id、count、age_ms、dlc、raw | 最多 32 个不同帧 ID。expected_recent 位 0～5 对应上表六行，100 ms 内的候选匹配。id_mismatch 提示格式或载荷编号冲突。0x3F 也无法证明物理位置和正负 |
| IMU | imu_ids=0x1E0F、imu_setup=1、imu_samples 递增 | ax/ay/az、gx/gy/gz 为原始数，静止时 gravity_mg 应接近 1000。sensor_pitch_mdeg 和 sensor_roll_mdeg 为传感器静态角，单位千分之一度 |
| ELRS | elrs.rc_count、fresh、age_ms、raw、link_known、lq | UART7 收取 CRSF，独立检查串口和无线状态 |
| 旧 DR16 | rc_ok、rc_valid、sw0/sw1、ch0～3 | 保留 UART5 兼容读取，未插时为零，不反映 ELRS 状态 |
| 电源 | adc_raw、nominal_mv、adc_samples、adc_errors | 仅为按标称分压换算的主控输入，未校准，不代表单节电压或驱动端电压 |
| SD 卡 | sd_stage=7 且 block_crc_ok=1 | 仅表示启动时 SPI 读首扇区通过校验。未验证文件系统或写入，卡里不会新增日志 |

MC02 管脚以 [H7 板原理图](D:/文档/DM-MC02-H7-硬件资料/DM-MC02-H7_电路原理图_240124.pdf) 为设计依据，实物版本待核。CAN1 的 PD0 接收，PD1 设为上拉输入，发送缓冲区为零。PC13～15 设低，不启用板控电源输出。分电板可能另行供电，勿把软件设低当成物理断电。

## 构建与离线验证

在本机使用 D 盘英文路径，CMake + Ninja + Arm GNU。以下命令只在电脑上构建和测试。

```powershell
Set-Location -LiteralPath 'D:\stm32test\northstar_mc02_rx'
cmake --preset Debug
cmake --build --preset Debug -j 4
& 'D:\ARBATOS\tools\pyocd-h7\Scripts\python.exe' -B verify.py
```

输出为 build/Debug/NorthstarRx.elf、.hex、.bin。verify.py 运行合成数据测试、核对固件布局和链接符号，不打开调试器。[读取脚本](tools/read_rx.py) 默认只读本地 ELF。仅在独立完成安全检查、确认烧入本固件后才使用 --live。脚本先按 ELF 校验已装载的各段 Flash，校验失败不解码 RAM。快照序号不一致会重试或拒收。电脑端记录保存在 records 下的 JSONL 文件。快照每 0.5 秒发布，无法用于高频抖动分析。

## 后续原声视频怎么拍

- 现在不用拍动作。以后在已经安排的安全试验中，固定机位，侧面同时拍到轮胎、链轮、连杆和车体。先后各保留几秒静止画面。尽量用相机原文件，不加配乐、降噪或慢放。
- 记录试次、机位和出现异响的时间。若安全可见，把同一次试验里本来就会发生的状态变化拍进去，方便和同步日志对齐。不为录音重复危险动作。
- 对照声响、轮速、关节角和电流的发生顺序。没有同步高频日志的片段只能缩小排查范围。出现异常动作或异响先停机和隔离动力，拍摄可以放弃。
