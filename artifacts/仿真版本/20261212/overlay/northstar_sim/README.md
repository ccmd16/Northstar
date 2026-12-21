# 北极星大轮腿底盘

**当前能在本机做重力接地平衡、架空抱姿、前后行驶、转向、变腿长和扰动仿真。** 底盘使用可移植 C11 控制器，Python 运行 MuJoCo，浏览器负责操控和显示。电脑端不访问实车。真实主控、接线、转角标定、供电、限位和接地判据还未确认，没有可烧录固件。

[打开本地控制台](http://127.0.0.1:8772/)　·　[调试步骤](docs/调试步骤.md)　·　[模型和开源参考](docs/建模与参考.md)　·　[试验结果](docs/试验结果.md)　·　[C 代码说明](chassis/README.md)

## 在这台电脑上使用

1. 双击 [Northstar.cmd](Northstar.cmd)。服务只监听本机。已启动时再次双击会复用服务。电脑重启后需重新启动它。推荐一次只开一个操控页面。
2. 保持“接地平衡、CAD 原始分配、0 N、标称平地、MuJoCo 默认参数”。先选 LQR，在“自动试验”运行 23 秒常规运动。跑完自动暂停，导出 CSV。然后只改轴向 VMC 重跑，观察绿色本轮与黄色上一次同条件的峰值。
3. 比较弯道时，轨迹换成“转弯升降 · 34 s”，分别跑 LQR、轴向 VMC、VMC 加转弯补偿。图表可选两腿误差、左右轮力矩、P19 转速和电流估计。不要把原地转向当成弯道补偿试验。
4. 松开运动键会制动，运行时按 Space 退出自动并停稳。X 撤去所有力矩，模型可能倒下。T 回到 200 mm 初态。每次切换模型或控制都会从准备好的初态重新开始。架空模式双轮指令始终为零。
5. 右上角“导出 CSV”保存本轮。右栏可下载紧邻的上一轮。每轮最多保留 180 秒，重启服务前保存需要的记录。停止后台服务用 `powershell.exe -NoProfile -File .\Stop-Northstar.ps1`。仅关网页会停止持续计算，服务留在后台。

| 操作 | 功能 |
|---|---|
| W / S、A / D | 长按前后、左转和右转，可组合。也可按住页面方向键 |
| Q / E | 收腿、伸腿。目标 170～260 mm，限速 35 mm/s。仅为仿真区间 |
| Space、X、T | 制动保姿、撤力、复位 |
| 扰动按钮、暂停按钮 | 沿机身前向施加 8 N 持续 0.1 秒，或冻结仿真时间 |
| 鼠标拖动、滚轮、双击 | 环绕、缩放、回到当前预设视角。支持全屏和查看连杆 |
| 模型与工况 | 质量分配、假设气弹簧力、控制策略、接触条件、传感误差、噪声、附加驱动延迟 |

手动运动指令超过 280 ms 未刷新将清零。失焦会尝试制动。自动轨迹由本地物理线程按仿真时间运行，和手动按键分开，界面仅为电脑仿真服务。切到其他页面前可先用 Space 主动终止轨迹。

## 这版能回答什么

- 从原始 URDF 恢复六处待实物复核的闭链铰点。接地模型含自由机身、两轮接触、四髋和两轮力矩，另有固定机身的架空模型。原始 59 个文件保留在 [source](source/)。
- 控制器包含轮速与连杆运动补偿、14 状态离散 LQR、七个腿长节点、静态前馈、轴向 VMC、转弯载荷补偿，以及独立的架空四髋控制。计算以真实的北极星几何为基础，未复制小车的标定和增益。
- 常规试验 68/68，独立组合压力试验 11/21。压力中 9 组出现短时轮地接触缺失，1 组超过跟踪误差标准。有关步长与力尖峰的复核、6 个单独失配探查、9 组电机工况详见 [结果](docs/试验结果.md)。
- C 代码在电脑端有 CAN 帧模拟、驱动握手、输入新鲜度、故障锁存、DBUS 与姿态映射、首测观察器、日志队列和解码。接入具体主控仍需板级驱动、时钟、通信调度、AHRS、独立断能、接地判断、批量写卡和实车分阶段验收。可选 H7 监听适配层只接收，未接入发送。

## 先补哪些实物信息

| 优先级 | 要核对的内容 |
|---|---|
| 接线前 | 主控板型号及版本、接收机、供电、两侧 8009P 数量和后缀，M3508 电调和减速箱，链条带动哪根轴以及两链轮齿数 |
| 架空前 | 两侧气弹簧铭牌与孔距、活动件及系统限位、每轴原始零偏和正向。弹簧可能显著增大架空负载 |
| 接地前 | 3140.5 g 是单侧还是双侧、包括哪些部件，3650 g 对应物，含电池及上装的总质量、重心、负载轮径和轮距 |

记录在 [实车资料表](config/bringup_template.json) 的副本、[关节标定表](config/joint_poses.csv) 和 [试验记录表](config/test_record.csv) 中。未知内容保留空值。[用户称重](measurements.json) 各项可能重叠。18 kg 是原 CAD 假设。仿真按两只 M3508 P19 配 C620、四只达妙 J8009P-2EC 直连，轮端额外传动比 1。数值和上车许可独立。不能把“0 N”或旧车的 21.6 V 示例写成新车标定。

## 在另一台电脑复现

交付包内有 SHA256SUMS.txt。刚解压、尚未重跑试验或重编译时，在 northstar_sim 目录运行 `py -3.12 -B -X utf8 package_release.py --check` 可核对文件是否齐全、内容是否一致。此检查只使用 Python 标准库。重新打包时，在所有测试和 ARM 构建完成后运行 `& $py -B -X utf8 package_release.py --out ..\Northstar-local.zip`，该命令不会覆盖已有压缩包。

将压缩包完整解压。建议 64 位 Python 3.12、MinGW-w64 GCC 和可用的 OpenGL 驱动。构建控制器需要电脑端 GCC，ARM 编译器不能替代。首次运行会在 build 生成动态库。源模型使用内存方式加载，支持本机中文路径。下面在项目根目录用 PowerShell 运行。

```powershell
py -3.12 -m venv .venv
$py = '.\.venv\Scripts\python.exe'
& $py -m pip install -r requirements.txt
Get-Command gcc
powershell.exe -NoProfile -File .\Start-Northstar.ps1 -NoBrowser
```

若设备限制了 PowerShell 脚本，直接在终端前台运行 `& $py -B -X utf8 .\console.py --port 8772`，浏览器打开上面的链接。Ctrl+C 停止前台进程。启动脚本依次检查 NORTHSTAR_PYTHON、项目内 .venv、本机旧 v0.1 的 host-venv、PATH 中的 python。旧项目仅提供现成解释器，安装依赖请使用新建的 .venv。启动失败可查看 build/console8772.stderr.log。原始检查器保留在 `review_model.py --serve --port 8774`，其 [审计结果](generated/audit.json) 和 [静态验证](generated/validation.json) 只描述未补闭环的原始模型。

### 试验命令

```powershell
& $py -B -X utf8 build_chassis.py
& $py -B -X utf8 calibrate.py --self-test
& $py -B -X utf8 verify_vmc.py
& $py -B -X utf8 budget.py
& $py -B -X utf8 -c "import plant; plant.export()"
& $py -B -X utf8 validate.py
& $py -B -X utf8 virtual_bus.py
& $py -B -X utf8 sensitivity.py
& $py -B -X utf8 endurance.py
& $py -B -X utf8 contact_sweep.py
& $py -B -X utf8 motor_budget.py
& $py -B -X utf8 report.py
```

- endurance.py 先写全量结果，任何一项未过严格判据就以 1 退出。本版有保留的未过项。其余脚本应正常退出。计算量较大时可设 `$env:NORTHSTAR_WORKERS='1'`。
- 有 Arm GNU 工具链时运行 `& $py -B -X utf8 build_chassis.py --arm` 生成 M4F、M7F 的 C 核心静态库。build/chassis_checks.json 是新运行的主机测试记录，generated 下另存交付时的记录。`check_h7.py` 可测只读 HAL 适配。`export_gains.py` 仅输出带编译限制的仿真参数。
- [控制台回归](check_console.py) 和 [自动试验回归](check_trials.py) 使用独立端口，测试中不要操控该页面。

```powershell
powershell.exe -NoProfile -File .\Start-Northstar.ps1 -NoBrowser -Port 8773
& $py -B -X utf8 check_console.py
& $py -B -X utf8 check_trials.py
& $py -B -X utf8 check_reset.py
& $py -B -X utf8 manual.py
powershell.exe -NoProfile -File .\Stop-Northstar.ps1 -Port 8773
```

## 代码入口

| 位置 | 用途 |
|---|---|
| [mechanism.py](mechanism.py)、[plant.py](plant.py) | 机构几何、闭环约束、气弹簧、质量与接触建模 |
| [design.py](design.py)、[仿真参数](config/northstar.json) | 静态平衡、节点增益、几何与未核实参数 |
| [控制核心](chassis/src/ns_chassis.c)、[VMC](chassis/src/ns_vmc.c)、[运行状态机](chassis/src/ns_runtime.c) | 仿真与后续移植共用的 C 实现 |
| [bridge.py](bridge.py)、[simulation.py](simulation.py)、[trials.py](trials.py) | 调用 C、推进物理和试验轨迹 |
| [console.py](console.py)、[前端](web/index.html) | 本地控制台和只读资料入口。直接双击 HTML 无法运行 |
| [接地 MJCF](generated/northstar_ground.xml)、[架空 MJCF](generated/northstar_bench.xml) | 带网格的可检查物理模型，选 home 关键帧。独立 XML 不含平衡控制器 |
| [日志读取](read_log.py) | NSL1 转 CSV，仅适用北极星格式，不读旧车 BIN |

工程仅包含用户提供的模型、独立实现和测试记录。开源参考保留出处和取舍。调整控制代码、模型、接线或标定后，重跑相关试验并保存对应版本。
