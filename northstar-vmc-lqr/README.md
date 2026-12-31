# 北极星 · MC02 VMC + 六状态耦合 LQR 底盘固件（`northstar-vmc-lqr`）

面向 RoboMaster 完整形态考核 / RMUL 的达妙 MC02-H7（`STM32H723VGT6`）大轮腿底盘主控固件。

## 核心架构与已验证里程碑（2026-12-31）

- **控制架构**：同轴五连杆 VMC 运动学与雅可比 $J^T$ + 六状态耦合 LQR（$[\theta, \dot\theta, x, \dot x, \phi, \dot\phi]^T \to [T_w, T_p]^T$，按腿长 $L_0$ 插值，增益组 `WBR_SILK_3`）+ 双腿防劈叉 PD + 横滚调平 + 二态速度卡尔曼滤波 + 8.2 Hz 陷波。
- **安全与遥控**：
  - 硬件独立看门狗 `IWDG1`（~120 ms 超时）+ CRSF `LQ` 链路检查。
  - `CH11` 上电低位锁存、`CH5` 边沿自起/急停、`CH7` 等腿长升降（143–252 mm）、`CH8 (S2)` 左右不等腿长、`SD (CH9)` 中档强制回中、`CH6/CH10` 保持关闭。
  - `FDCAN1` Bus-Off 硬件自动恢复（`ns_fdcan1_recover_if_busoff()`，约 1.4 ms 恢复，修复撞击测试时 CAN1 总线关闭导致 4 髋无法下使能的问题）。
- **Run-13 实车长稳验证**（[live_capture_run13_20261231.log](data/live_capture_run13_20261231.log)）：
  - 连续 `[BALANCE]` 稳定站立 **525.6 s（8 分 45 秒）**，**0 次 FAULT**。
  - 覆盖 143–252 mm 全程升降、21.9 s 小陀螺、前后行驶与急停；静稳中位速度 `|v| = 55 mm/s`（低腿）/ `82 mm/s`（高腿），轮电流 `0.40–0.50 A`，俯仰波动 `0.40–0.50°`，无肉眼可见抖动。
  - 已匹配加装装甲板与云台后的平衡角曲线（`5.20° / 7.50° / 10.20°`）。
- **外置 IMU（HiPNUC HI14R / HI91）接入进度**：
  - 已实现 82 字节 `HI91` CRC-16/XMODEM 解析器（[ns_hi91.c](src/core/ns_hi91.c)）与 `USART10` + 全板空闲串口/引脚扫描器（[mc02_hi91_rx.c](firmware/mc02_hi91_rx.c)）。
  - 当前固件仍保持 `[PREVIEW]` 锁存，待 HI14R 恢复连续 `HI91` 帧并完成手倾验向后切入闭环。

## 目录说明

| 路径 | 说明 |
| --- | --- |
| `include/northstar/` · `src/core/` | VMC 运动学、六状态 LQR 控制器、HI91 协议解析、CAN 编解码与诊断 |
| `firmware/main_vmc_lqr.c` | MC02-H7 500 Hz 实时主循环、FDCAN1 Bus-Off 自恢复、CRSF/串口遥测 |
| `firmware/mc02_hi91_rx.c` | `USART10`（`PE2/PE3`）HI91 接收、自动波特率/正反接探测与全板引脚扫描 |
| `firmware/mc02_bmi088_spi2.c` | 板载 BMI088 SPI2 驱动（含软复位与 ESD 唤醒） |
| `tests/test_vmc_lqr.c` | C11 主机回归测试（运动学、前后倾自起、急停、不等腿、安全互锁） |
| `tools/solve_lqr_6state.py` · `tools/analyze_live_log.py` | 6 状态 LQR 求解与实车日志分析脚本 |
| `data/` | `lqr_6state_fit.json` 与 2026-12-31 实车 Run-2 至 Run-14 及撞击测试原始日志 |
| `build/firmware/` | 最新通过测试的 Sector 0 固件镜像（`northstar_vmc_lqr.bin`, 39000 B） |

## 离线测试与构建

```powershell
# 仅运行主机回归测试 + ARM Cortex-M7 交叉编译（不烧录）
powershell -NoProfile -ExecutionPolicy Bypass -File .\build_and_flash_vmc.ps1

# 测试通过后烧录下板 MC02 Sector 0（Horco CMSIS-DAP be784c3e）
powershell -NoProfile -ExecutionPolicy Bypass -File .\build_and_flash_vmc.ps1 -Flash
```
