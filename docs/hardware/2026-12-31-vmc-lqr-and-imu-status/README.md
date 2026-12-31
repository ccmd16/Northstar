# 北极星 · 阶段进度与硬件状态交接（2026-12-31）

本记录汇总 **2026-12-26 至 2026-12-31 18:28** 的全部实车调试成果、硬件故障排查证据与下一步云台/整车接入计划。

---

## 1. 已完成里程碑

### 1.1 底盘 VMC + 六状态耦合 LQR（已实车 8 分 45 秒验证）
- 工程目录：[northstar-vmc-lqr](../../../northstar-vmc-lqr/README.md)
- 关键迭代：
  - **Run-10**：修复刹车锁死，标定加装防弹板与云台后的平衡倾角曲线，通过非线性摩擦仿真定位 `0.13 Hz` 慢摆根因为 M3508 齿轮箱静摩擦粘滑极限环。
  - **Run-11 → Run-12/13**：移除引起零速负阻尼发抖的速度符号前馈，切换至 `WBR_SILK_3` 增益组 + 慢泄位置积分 + 速度门控站起接管，基线平衡角 `5.20° / 7.50° / 10.20°`。
  - **Run-13 实车结果**（[live_capture_run13_20261231.log](../../../northstar-vmc-lqr/data/live_capture_run13_20261231.log)）：
    - `[BALANCE]` 连续运行 **525.6 s（8 分 45 秒）**，**0 FAULT**。
    - 143–252 mm 变腿长、21.9 s 小陀螺、前后行驶与急停均通过，无明显抖动。

### 1.2 撞击测试复盘与下板硬件排查（2026-12-31 16:16）
- 原始日志：[live_capture_impact_20261231.log](../../../northstar-vmc-lqr/data/live_capture_impact_20261231.log) · [impact_dump_20261231.log](../../../northstar-vmc-lqr/data/impact_dump_20261231.log)
- 经 SWD 寄存器核查与电路图核对，定位出两个并发硬件事件：
  1. **`FDCAN1` 总线撞击触发硬件 Bus-Off**（`FDCAN1_PSR=0x07E5, BO=1, CCCR.INIT=1, TEC=248`），导致 `0xFD` 失能帧无法发出、4 台 8009P 保持使能。
     - **已修复**：在 [main_vmc_lqr.c](../../../northstar-vmc-lqr/firmware/main_vmc_lqr.c) 加入 `ns_fdcan1_recover_if_busoff()`（约 1.4 ms 硬件自恢复）与 `USART1_ICR` 清错。
  2. **下板板载 `BMI088 (U18)` `PC2 (SPI2_MISO)` 永久对地短路**：
     - 完整断电冷重启后仍为 `acc_id=0x00, gyro_id=0x00`。
     - 通过 SWD 将 `PC2` 配置为纯 GPIO 输入 + 内部 40 kΩ 上拉（`GPIOC_PUPDR=0x10`），`GPIOC_IDR` bit 2 恒读 `0`；核对 MC02 原理图确认 `PC2` 仅连接 MCU 17 脚与 BMI088 10/15 脚，确诊为板载 IMU 硬件损坏。

### 1.3 双板 RS485 与云台/发射电机台账（已实车核对）
- 工程与协议文档：[northstar-vehicle/docs/rs485.md](../../../northstar-vehicle/docs/rs485.md)
- 已断电复验的整车总线 ID 分配：
  - **下板 CAN1**：4×8009P 髋关节（`0x003..0x006`）、2×M3508 轮毂（`0x201/0x202`）、**Yaw DM-J4310**（控制 `0x008`，反馈 `0x018`）、拨弹 M2006（`0x207`，暂缓接入）。
  - **上板 CAN1**：**Pitch DM-J4310**（控制 `0x003`，反馈 `0x013`，MIT 模式，已断电复验）、**2× 3510 + 820R 摩擦轮**（`0x201/0x202`）。
  - **板间通信**：`USART2-485`（`PD4 DE, PD5 TX, PD6 RX`，`921600 8N1`）。

---

## 2. 当前唯一卡点：外置 IMU（HiPNUC HI14R / HI91）

- 已完成 `HI91` 82 字节解析（[ns_hi91.c](../../../northstar-vmc-lqr/src/core/ns_hi91.c)）、`USART10` 自动探测与全板空闲串口/CAN3 引脚扫描（[mc02_hi91_rx.c](../../../northstar-vmc-lqr/firmware/mc02_hi91_rx.c)），历史排查记录见 [northstar-hi91/build/verified_HI91_RX/结果.md](../../../northstar-hi91/build/verified_HI91_RX/结果.md)。
- 现场观测：
  - 2026-12-30 与 2026-12-31 17:01，`UART10`（`PE2/PE3`，`921600`）均持续收到 `"COM1\r\n"`（572 B）。
  - 2026-12-31 17:10 发送配置命令（含 `LOG DISABLE` / `SAVECONFIG`）后，全板所有空闲端口（`UART10` 正反接、`UART8/9/5`、`USART2/3-485`、`CAN3`）扫描均为静默（`tog=0, rx=0`）。
- 下一步排查：确认 HI14R 指示灯与接线口（`UART10`），或将 HI14R 通过 USB/转 TTL 直连电脑配置 `HI91` 200 Hz 连续输出（或 `FRESET` 恢复出厂）。

---

## 3. 后续推进路线（交付算法组前）

1. **底盘 V1.0 冻结**：HI14R 输出有效 `HI91` 帧 -> `[PREVIEW]` 手动前倾/左倾验证轴向符号与零偏 -> 接入 `ns_vmc_lqr_step()` -> 30 秒实车复验起立/升降/急停/小陀螺并冻结底盘。
2. **云台与双板联调**：
   - **下板**（`northstar-vmc-lqr`）：接入 Yaw DM-J4310（`0x008/0x018`）稳像与云台相对角回传 + `USART2-485` 主站实时通信。
   - **上板**：烧录云台固件驱动 Pitch DM-J4310（`0x003/0x013`）+ 双 3510 摩擦轮（`0x201/0x202`）+ 上板 BMI088 稳像 + `USART2-485` 从站 + 自瞄上位机通信接口（暂不含 2006 拨弹盘）。
