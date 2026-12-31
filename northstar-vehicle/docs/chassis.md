# 北极星 MC02 底盘固件

`stability-r1` 面向 DM-MC02-H7（STM32H723VGT6）。控制周期为 2 ms。低姿站立、行驶、转向和变腿长共用一套状态机。当前版本已完成主机回归测试与交叉编译，尚未在车上验证。

[控制行为和日志字段](../STABILITY_R1.md) · [平衡控制](../src/chassis/ns_balance.c) · [硬件入口](../firmware/main_balance_chassis.c) · [回归测试](../tests/test_chassis_balance.c)

## 从哪里读代码

| 想查什么 | 文件 |
| --- | --- |
| CH11 总使能、CH5 轮控、CH1 转向、CH2 速度、CH7 腿长 | [ns_balance_remote](../src/chassis/ns_balance.c) |
| 四髋确认、姿态插值、转向与平衡电流分配 | [ns_balance.c](../src/chassis/ns_balance.c) 中的 `ns_enable_hips`、`ns_pose_step`、`ns_wheel_step` |
| 状态机、等待位和故障位定义 | [ns_balance.h](../include/northstar/ns_balance.h) |
| CRSF、CAN、上电流程、串口和内存日志 | [主循环](../firmware/main_balance_chassis.c)、[BMI088](../firmware/mc02_bmi088_spi2.c) |
| 编解码和反馈时效 | [接收](../src/core/ns_protocol.c)、[发送](../src/core/ns_can_tx.c)、[诊断](../src/core/ns_diag.c) |
| 初始向量和存储布局 | [启动](../firmware/startup_stm32h723.c)、[链接脚本](../firmware/stm32h723vg_sector0.ld) |

当前平衡参数由 `ns_balance_params_init_default` 初始化，硬件入口保留 SWD 参数镜像。[`vehicle_config.json`](../config/vehicle_config.json) 记录第 07 步的静默诊断基线。修改这个 JSON 不会改变平衡固件中的控制参数。

## 离线复现

从整车工程根目录执行。下面的命令只在电脑上运行。主机测试需要 GCC、CMake 3.20+、Ninja，生成 JSON 报告需要 Python 3.10+。Windows 建议用 MinGW-w64，交叉编译需要 Arm GNU Toolchain。工具链放在 PATH 中。

```powershell
cmake -S . -B build/host -G Ninja -DCMAKE_C_COMPILER=gcc
cmake --build build/host
ctest --test-dir build/host --output-on-failure
python -B tools/test_balance_closed_loop.py
```

测试覆盖协议解析、模拟外设、平衡控制、早期地面控制与上装离线计算。最后一条命令编译实际 C 控制器，把 16 组简化模型结果写入 `build/reports/balance_closed_loop_report.json`。

### 编译 MC02 镜像

Windows 可用原 PowerShell 入口。**无参数只编译**，脚本中另有硬件操作选项。历史文件名 `northstar_balance_fixed_height.bin` 已保留，内容包含变腿长控制。

```powershell
.\build_and_flash_balance.ps1
Get-FileHash build/firmware/northstar_balance_fixed_height.bin -Algorithm SHA256
```

也可用 CMake 生成平衡与静默诊断两个独立镜像。

```powershell
cmake -S . -B build/arm -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-toolchain.cmake
cmake --build build/arm
```

Arm GNU Toolchain 13.3.Rel1 离线复核时，两条构建路径的平衡镜像均为 22,656 字节，与原始 stability-r1 镜像逐字节一致。SHA-256 为 `5712fa96870374a39ac10f176f1689fa7a00ce86661f6e46c2e973b7956ee62e`。编译器版本或编译选项变化可能改变摘要。

## 可选的历史回放

本机已有同级目录 `northstar-handoff/`。以下命令先按[清单](../data/replay_sources.csv)只读校验其中 80 项回放输入，再检查历史记录。数据目录和清单都保留原样。当前底盘编译和整车离线测试不依赖这份资料。

```powershell
python -B tools/prepare_handoff.py
python -B tools/audit_northstar_handoff.py
python -B tools/verify_urdf_geometry.py
python -B tools/reconcile_supplementary_data.py
python -B tools/py_protocol_replay_and_test.py
```

- `tools/build_and_test.py` 用于历史诊断固件和 C 回放。它生成的清单与 `flash/flash_tool.py` 对应。回退用的 v4 是只监听程序。
- `tools/ground_balance_model.py` 和 `tools/ground_balance_stationary.py` 仅用于早期地面模型。重新求解需要 NumPy、SciPy 和原实车只读采集目录。用 `NS_REFERENCE_ROOT` 指定含 `northstar_sim/` 和 `docs/hardware/` 的原参考目录，用 `NS_MC02_CAPTURE` 指定包含 `MC02-readback.bin` 与 `readback.json` 的目录。当前主控构建不依赖这些私有采集文件。
- C 代码使用 [clang-format 配置](../.clang-format)，本次采用 19.1.7。保留自动生成的两个参数头文件，重新生成时请同时核对输入数据。
