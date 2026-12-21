"""Offline message budget and weighing arithmetic. No hardware access."""
from pathlib import Path
import json

ROOT=Path(__file__).resolve().parent
def load_case(joints,wheels,wheel_groups=1,commands_hz=500,dm_feedback_hz=500,esc_feedback_hz=1000,bps=1000000):
    commands=(joints+(wheel_groups if wheels else 0))*commands_hz
    feedback=joints*dm_feedback_hz+wheels*esc_feedback_hz
    frames=commands+feedback
    return dict(joints=joints,wheels=wheels,commands=commands,feedback=feedback,frames_s=frames,
                min_pct=round(111*frames*100/bps,3),stuffed_max_pct=round(135*frames*100/bps,3))

def main():
    loads={
       "one_bus":load_case(4,2),
       "two_buses_each_side":load_case(2,1),
       "joint_only_bus":load_case(4,0),
       "wheel_only_bus":load_case(0,2),
       "left_or_right_joint_bus":load_case(2,0),
       "one_bus_more_feedback":load_case(4,2,dm_feedback_hz=1000)
    }
    g={m["name"]:m["mass_g"] for m in json.loads((ROOT/"measurements.json").read_text(encoding="utf8"))["records"]}
    mass=g["腿"]; motor=g["8009p"]
    chain=g["链条"]+g["后链轮"]+g["前链轮"]
    ref=json.loads((ROOT/"config/northstar.json").read_text(encoding="utf8"))["reference"]["M3508_P19_C620"]
    wheel=1000*ref["mass_kg"]
    budget=dict(
        hypotheses_only=True,
        four_hips_g=4*motor,
        both_leg_measurement_minus_four_joint_motors_g=mass-4*motor,
        chain_and_sprockets_g=round(chain,1),
        one_leg_after_two_joints_esc_stock_wheel_motor_and_chain_g=round(mass-2*motor-g["电调"]-wheel-chain,1),
        one_leg_after_also_including_hip_g=round(mass-2*motor-g["电调"]-wheel-chain-g["髋关节"],1),
        unidentified_g=g["待确认组件"])
    assert loads["one_bus"]["frames_s"]==6500 and loads["one_bus"]["stuffed_max_pct"]==87.75
    assert budget["both_leg_measurement_minus_four_joint_motors_g"]==-631.5
    data=dict(mass_scope=budget,classic_11bit_8byte=loads)
    (ROOT/"generated/budget.json").write_text(json.dumps(data,indent=2),encoding="utf8")
    print(json.dumps(data))
if __name__=="__main__":main()
