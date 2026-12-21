"""Rebuild the Chinese results from the archived tests. No simulation is run here."""
from pathlib import Path
import hashlib
import json
import design
from plant import ROOT, GENERATED
from validate import digest
from build_chassis import SOURCES


def load(stem):
    return json.loads((GENERATED/(stem+".json")).read_text(encoding="utf-8"))


def verify():
    d,e,s,v,b,c=[load(k) for k in ("dynamic_validation","endurance","sensitivity","virtual_bus","chassis_checks","contact_sweep")]
    current=design.fingerprint()
    if not (current==d["source"]==s["source"]==e["model"]==c["model"]):
        raise ValueError("Model changed. Regenerate reports first.")
    if digest([ROOT/p for p in ("chassis/src/ns_chassis.c","chassis/include/ns_chassis.h","chassis/src/ns_vmc.c",
              "chassis/include/ns_vmc.h","bridge.py","simulation.py")])!=d["controller"]:
        raise ValueError("Controller changed. Run validate.py first.")
    files=[ROOT/"chassis"/p for p in [*SOURCES,"tests/virtual_bus.c"]]+sorted((ROOT/"chassis/include").glob("*.h"))
    if hashlib.sha256(b"".join(p.read_bytes() for p in files)).hexdigest()!=v["fixture_fingerprint"]:
        raise ValueError("Bus fixture changed. Run virtual_bus.py first.")
    if load("motor_budget")["model"]!=current:raise ValueError("Run motor_budget.py first.")
    return d,e,s,v,b,c


def rows(headers, data):
    def line(values):return "| "+" | ".join(map(str,values))+" |"
    return "\n".join([line(headers),line(["---"]*len(headers)),*(line(r) for r in data)])


def render():
    d,e,s,bus,cc,c=verify()
    case={r["name"]:r for r in d["runs"]}
    req=[r for r in d["runs"] if r["required"]]
    ground=[r for r in req if not r["settings"].get("bench")]
    passing=sum(not r["failed_checks"] for r in req)
    assert d["required"]==len(req) and d["passed"]==passing
    gaps=sum(r["longest_contact_gap_ms"]>0 for r in ground)
    g=d["geometry"]["ground_models"]["cad"]
    pressure={r["name"]:r for r in e["runs"]}
    good=sum(r["screen_ok"] for r in e["runs"])
    missing=sum(bool(r["contact_gap_ms"]) for r in e["runs"])
    probe=[r for r in d["runs"] if not r["required"]]
    drops=[r["off_ms"] for r in bus["stream"] if "drop_axis" in r]
    kin=load("vmc_validation")
    a=case["native"];v=case["native_vmc"]
    n=pressure["native_combined"];t=pressure["native_combined_turn"]
    text=f"""# 北极星仿真试验结果

**常规试验 {passing}/{len(req)}，组合压力试验 {good}/{len(e['runs'])}。** 全部来自本机 MuJoCo {d['mujoco']} 与 C 控制器。每组是一个设定和一条确定轨迹。这些比例不表示实车成功概率。

1. 同一接地平地工况下，加入轴向 VMC，最大腿长跟踪误差从 {a['max_tracking_error_mm']:.2f} 降至 {v['max_tracking_error_mm']:.2f} mm，俯仰峰值从 {a['max_pitch_deg']:.2f}° 到 {v['max_pitch_deg']:.2f}°。改善的是动态跟踪，静态精度和俯仰没有同步变好。
2. 组合工况在默认接触下，左右腿长差峰值由 {n['leg_asymmetry_mm']:.2f} mm 降至 {t['leg_asymmetry_mm']:.2f} mm。偏硬接触下仍有短时接触缺失，保留 LQR 作为可复现基线，VMC 和转弯补偿按需选择。
3. 实车首要补齐气弹簧力、整车重心、链条走向与减速比。先做只读采集，再决定能否接入控制器。图中 18 kg、20 N·m、3 N·m 均为建模假设。没有对新车上电、写入固件或验证热、电气和机械极限。

## 1　常规运动与架空对照

从已准备好的 200 mm 初态开始。1 s 前进 0.25 m/s 并升至 260 mm，4.5 s 停，6 s 降至 170 mm，7～10.5 s 后退，12 s 回 200 mm。13～15 s 与 16.5～18.5 s 分别以 ±0.8 rad/s 转向，20 s 加 8 N、持续 0.1 s 的机身前向力。23 s 结束。下表为 CAD 质量、每侧 0 N、默认接触。腿长取髋轴到轮轴的直线距离，误差相对限速后的目标值。

"""
    modes=[("基准 LQR","native"),("加轴向 VMC","native_vmc"),("再加转弯补偿","native_turn")]
    text+=rows(["工况","前 / 后 m/s","左 / 右 rad/s","最大俯仰 °","最大跟踪差 mm","最大两腿差 mm","末段误差 mm","髋 / 轮峰值 N·m"],
        [(label,f"{r['forward_mps']:+.3f} / {r['reverse_mps']:+.3f}",f"{r['left_rps']:+.3f} / {r['right_rps']:+.3f}",
          f"{r['max_pitch_deg']:.2f}",f"{r['max_tracking_error_mm']:.2f}",f"{r['max_left_right_mm']:.2f}",f"{r['settled_final_mm']:.2f}",
          f"{r['peak_hip_nm']:.2f} / {r['peak_wheel_nm']:.3f}") for label,k in modes for r in [case[k]]])
    text+=f"""

- 4 种质量分配、3 档气弹簧、3 种控制共 36 组偏硬接触试验。另含默认/偏软接触、初始俯仰 ±4°、低摩擦、半步长、传感噪声、2 ms 延迟及组合变化。未遍历所有参数的笛卡尔积。
- 接地 {len(ground)} 组中 {gaps} 组曾出现至少一轮没有接触点，按 2 ms 采样折算的最长连续缺失为 {max(r['longest_contact_gap_ms'] for r in ground):g} ms。连续缺失达 20 ms 触发控制停机。常规组不要求全程零缺失。架空 0 和 300 N 两组给出行驶和转向请求，两轮最大输出均为 {max(case[n]['peak_wheel_nm'] for n in ['bench_0','bench_300']):g} N·m。
- 常规判据含不停车、无求解警告、无饱和、闭环铰点误差小于 0.25 mm、俯仰和横滚峰值小于 7° 和 2°、最大跟踪误差小于 12 mm、两腿差小于 3 mm。接地另有速度和转向、制动回摆及静止窗口要求。完整阈值见 [validate.py](../validate.py)。
- 控制周期 2 ms，标称物理步长 1 ms，日志 20 ms。常规试验的接触、姿态、力矩和限幅逐控制周期统计。表中腿长及稳态值按日志采样统计。CSV 的 sample_s 是控制输入时刻，time_s 为积分后时刻。

[常规原始报告](../generated/dynamic_validation.json)　[基准 CSV](../generated/native.csv)　[轴向 VMC CSV](../generated/native_vmc.csv)　[转弯补偿 CSV](../generated/native_turn.csv)

## 2　满指令组合试验

每周期 34 秒，直线前后 ±0.5 m/s、弯道 ±1.48 rad/s、制动、原地转向和 170～260 mm 升降。CAD 组连续 3 圈共 102 秒，另外两类各 1 圈。压力试验独立判据要求全程双轮接触、最大腿长跟踪误差小于 12 mm、俯仰小于 7°、横滚小于 3°、末段速度小于 0.02 m/s、末段俯仰小于 0.4°，同时满足速度和转向方向与幅值要求。没有对两腿差单独设通过线。

"""
    labels={"combined":"CAD · LQR","combined_vmc":"CAD · VMC","combined_turn":"CAD · VMC 加转弯",
            "combined_split":"split · VMC","split_turn":"split · VMC 加转弯",
            "combined_single":"single · VMC","single_turn":"single · VMC 加转弯"}
    matrix=[]
    for prefix,kind in (("native_","默认"),("soft_","偏软"),("","偏硬")):
        for key,label in labels.items():
            r=pressure[prefix+key]
            reason=[]
            if r["contact_gap_ms"]:reason.append("接触")
            if r["max_tracking_mm"]>=12:reason.append("跟踪")
            if r["screen_ok"]:assert not reason
            matrix.append([kind,label,f"{r['max_tracking_mm']:.2f}",f"{r['leg_asymmetry_mm']:.2f}",
                           f"{r['roll_abs_deg']:.2f}",f"{r['peak_hip_nm']:.2f}",r["ticks_not_dual_contact"],
                           f"{r['contact_gap_ms']:g}","通过" if r["screen_ok"] else "未过 · "+("、".join(reason) or "详见 JSON")])
    assert len(matrix)==len(e["runs"])
    text+=rows(["接触","质量与控制","跟踪差 mm","两腿差 mm","横滚 °","髋峰值 N·m","缺失采样数","最长 ms","结论"],matrix)
    text+=f"""

- split 组叠加每侧 150 N、传感噪声与 2 ms 延迟。single 组叠加每侧 300 N 与摩擦系数 0.45。均使用相应的质量和弹簧表。质量口径见 [建模与参考](建模与参考.md)。
- {missing} 组出现过接触缺失。默认接触下纯 LQR 的最大跟踪误差 {n['max_tracking_mm']:.3f} mm，超出 12 mm。该组的两腿差是另一个指标。偏硬 CAD 组加转弯补偿后两腿差下降，但接触缺失采样增至 {pressure['combined_turn']['ticks_not_dual_contact']}。实物要同时观察轮载、腿长与轮速，不能只追求两侧等长。
- 缺失采样数统计的是 2 ms 时刻上不满足双轮接触的点数。相邻采样都缺失，中间仍可能短暂恢复。

[组合代码](../endurance.py)　[压力试验原始记录](../generated/endurance.json)　[默认接触 102 秒 CSV](../generated/native_combined_turn.csv)

## 3　轮地接触步长复核

重复同一条 34 s 组合轨迹，保持 500 Hz 的控制器不变。复核按每个物理步统计，另根据轮胎圆柱的投影计算轮胎最低点距地面高度。正数表示间隙，负数表示求解器允许的压入。力按 MuJoCo 接触法向累加。

"""
    kindmap={"native":"默认","soft":"偏软","stiff":"偏硬"}
    ctrlmap={"lqr":"LQR","vmc":"轴向 VMC","turn":"VMC 加转弯"}
    text+=rows(["接触","控制","物理步 ms","至少一轮缺失累计 ms","最长 ms","最大间隙 mm","峰值单轮法向力 N","平均总支反力 N"],
        [[kindmap[r["contact"]],ctrlmap[r["mode"]],r["step_ms"],r["missing_total_ms"],r["longest_ms"],
          f"{max(r['max_signed_clearance_mm']):+.5f}",f"{max(r['peak_normal_n']):.2f}",f"{sum(r['mean_normal_n']):.2f}"] for r in c["runs"]])
    text+=f"""

控制器采样处的接触缺失对物理步长和接触参数敏感。偏硬档减小步长后最大间隙和力尖峰均降低，默认和偏软的转弯补偿组未出现同样的缺失。可判断数值离散影响明显，不能判定实车是否跳轮。后续需以实测轮载、轮胎压缩量和回弹来辨识接触。保留全部失败数据。[复核脚本](../contact_sweep.py) 和 [逐步统计](../generated/contact_sweep.json)

## 4　哪些实测值最影响第一次站立

CAD 质量、200 mm 腿长下，车身直立时虚腿向后约 {g['equilibrium_leg_deg']:.2f}°。这是髋到轮的连线相对向下方向的角度，不能作为 IMU 俯仰补偿。撤去电机后 100 ms 内机身下落 {g['passive_drop_mm_100ms']:.2f} mm，接地模型没有固定机身。

"""
    text+=rows(["每侧气弹簧假设 N","接地最大静态髋力矩 N·m","架空最大静态髋力矩 N·m"],
               [(force,f"{max(map(abs,x['static_200mm_nm'])):.2f}",f"{max(map(abs,x['static_bench_200mm_nm'])):.2f}")
                for force,x in g['static'].items()])
    text+="""

控制器保持 CAD、0 N 的标定，直接换物理参数或加延迟。以下单独做失配探查，未计入常规通过数。没有触发停机也不代表可按这个延迟配置实车。

"""
    text+=rows(["失配场景","运行 s","饱和周期","首个停机原因"],[[p["name"],f"{p['seconds']:.3f}",p["clip_ticks"],
               (f"{p['first_fault']['time_s']:.3f} s · {p['first_fault']['reason']}" if p["first_fault"] else "完整跑完")] for p in probe])
    text+="""

**零杆漂移**　初态 200 mm，偏硬档，控制器不重新配平，连续观察 6 秒。表中位移以开始时的轮轴中点为零，正值向前。只列无气弹簧、质量不变、无停机样本。传感器偏角和重心偏移分开注入。

"""
    text+=rows(["机身质心偏移 mm","俯仰读取偏差 °","控制","末端位移 mm","末段均速 mm/s"],
        [[f"{r['base_dx_mm']:+g}",f"{r['pitch_sensor_bias_deg']:+g}","加轴向 VMC" if r["vmc"] else "LQR",
          f"{r['final_axle_dx_mm']:+.1f}",f"{1000*r['mean_last_speed_mps']:+.2f}"] for r in s["cases"]
         if not r["gas_n"] and not r["base_dm_kg"] and not r["first_stop"]])
    text+=f"""

现场先核对 IMU 安装、整车重心、轮端正向与传动，再讨论增益。仅改变摇杆正负号不能修正零输入漂移。气弹簧的额定伸力和实际安装力臂需要一并确认。仿真的电流估计和力矩变化无法判断电调开关噪声与温升。

[零杆敏感度原始数据](../generated/sensitivity.json)　[前移 10 mm CSV](../generated/com_10mm_centered.csv)　[漏计 150 N CSV](../generated/gas_150_as_0.csv)

## 5　给电控与机械的电机负载对照

默认轮地接触，接地启用轴向 VMC 和转弯补偿，按 34 秒组合轨迹每 2 ms 取样。架空时机身固定，保留相同腿长目标，两轮零力矩。髋按每侧两台独立直连，轮按 M3508 P19 接 C620、额外传动比和效率取 1。峰值取最重负载轴，均方根先逐轴计算再取最大。各峰值可能不在同一时刻。

"""
    loads=load("motor_budget")["runs"]
    text+=rows(["工况","气弹簧 N/侧","髋峰值 N·m","髋均方根 N·m","髋 rpm","轮峰值 N·m","P19 输出 rpm","单轮估算 A","合计正机械功率峰值 W"],
        [[("架空 " if r["bench"] else "接地 ")+r["profile"], r["gas_n"],
          f"{r['hip_peak_nm']:.2f}",f"{r['hip_rms_nm']:.2f}",f"{r['hip_peak_rpm']:.2f}",
          f"{r['wheel_peak_nm']:.3f}",f"{r['p19_peak_rpm']:.1f}",f"{r['wheel_current_est_a']:.2f}",
          f"{r['power_pos_peak_w']:.2f}"] for r in loads])
    l={r["name"]:r for r in loads}
    text+=f"""

在本次速度范围，CAD 0 N 接地工况的单髋瞬时峰值约占 20 N·m 参考值的 {l['cad']['hip_pct_ref']:.1f}%，P19 输出端约占 3 N·m 参考值的 {l['cad']['wheel_pct_ref']:.1f}%。应先确认髋关节持续负载、温升和弹簧，链条若带动轮端还需重新换算转速与力矩。该组不含台阶和碰撞，不能用于承诺整车性能。

**架空也可能是高负载。** 假设弹簧由 0 变为 300 N，架空升降单髋峰值从 {l['bench0']['hip_peak_nm']:.2f} 增至 {l['bench300']['hip_peak_nm']:.2f} N·m。禁止把无弹簧架空前馈直接给有弹簧实车。表中的机械功率按每轴力矩乘角速度再累加正值，静止支撑时依然有电流和铜耗。不能用该列选电源、保险、线径或推断续航。

[电机试验脚本](../motor_budget.py)　[每轴峰值与均方根](../generated/motor_budget.json)　[厂商数据和额外传动的换算](建模与参考.md)

## 6　C 核心和通信

- 主机断言结果为 {cc['host']['tests']}。日志解码测试含队列溢出、CRC 错误和尾部截断。[C 测试和交叉编译](../generated/chassis_checks.json)
- [运动学与虚功复核](../generated/vmc_validation.json) 覆盖 {kin['valid_poses']} 个姿态。C 与独立运动学差分的最大功率差 {kin['max_error']['fk_power_w']:.6f} W。只说明映射与所建机构一致。
- [虚拟总线](../generated/virtual_bus.json) 完整运行 {len(bus['stream'])-len(drops)} 组，再对六轴逐个断流。从第一帧缺失到命令归零最长 {max(drops)} ms，距最后一个有效反馈 {max(drops)+2} ms。这里的调度、驱动状态和电调均由测试夹具模拟。
- 直接向控制输入注入 {len(d['faults'])} 类异常。除持续失去支撑需 {next(x['ticks'] for x in d['faults'] if x['field']=='supported')} 个周期，其余测试在当次判定停机。具体触发值仅用于仿真。物理断电、驱动实际退出和 SD 落盘需要独立验收。
- 核心仿真调用 ns_step。虚拟 CAN 才走 ns_runtime_step。控制台的轮地接触和姿态真值由仿真提供，实物需独立实现。

模型指纹 `{d['source'][:16]}`，控制指纹 `{d['controller'][:16]}`，常规试验记录时间 `{d['timestamp_utc']}`。复现入口见 [调试步骤](调试步骤.md)。
"""
    return text


if __name__=="__main__":
    target=ROOT/"docs/试验结果.md"
    contents=render()
    target.write_text(contents,encoding="utf-8")
    print(target,len(contents))
