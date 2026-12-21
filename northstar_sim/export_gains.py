"""Generate a C constant for host and HIL work, with an explicit simulation-only guard."""
from pathlib import Path
import argparse
import ctypes as ct
import design
from bridge import fill_config
from plant import GENERATED, MASS_NAMES

def init(v,depth=0):
    pad="    "*(depth+1)
    if isinstance(v,ct.Structure):
        return "{\n"+",\n".join(pad+"."+k+" = "+init(getattr(v,k),depth+1) for k,_ in v._fields_)+"\n"+"    "*depth+"}"
    if isinstance(v,ct.Array):
        delim=", " if not isinstance(v[0],(ct.Array,ct.Structure)) else ",\n"+pad
        return "{"+delim.join(init(x,depth+1) for x in v)+"}"
    return f"{float(v):.9e}f"

def export(profile="cad",gas=0.):
    table=design.schedule(profile,gas)
    cfg=fill_config(table)
    name=f"ns_sim_{profile}_{gas:g}N"
    header=f"""/* Northstar simulation-only configuration. No physical calibration.
 * {table['fingerprint']} */
#ifndef NS_SIM_BENCH_ONLY
#error "Only use this generated fixture for offline simulation or isolated HIL"
#endif
#include "ns_chassis.h"
const NsConfig {name} = {init(cfg)};
"""
    path=GENERATED/(name+".c")
    path.write_text(header,encoding="utf-8")
    print(path.name)
    return path

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--profile",choices=list(MASS_NAMES),default="cad")
    p.add_argument("--gas",type=int,choices=[0,150,300],default=0)
    a=p.parse_args()
    export(a.profile,a.gas)
