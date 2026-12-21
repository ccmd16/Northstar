"""Host regression plus optional ARM static libraries. Never probes or flashes a board."""
from pathlib import Path
import os
import json
import shutil
import subprocess
import argparse
import io
from tempfile import TemporaryDirectory
from read_log import records,HEADER

ROOT=Path(__file__).resolve().parent
SRC=ROOT/"chassis"
BUILD=ROOT/"build"
SOURCES=["src/ns_chassis.c","src/ns_can.c","src/ns_runtime.c","src/ns_log.c","src/ns_sensors.c","src/ns_vmc.c","src/ns_observe.c"]
FLAGS=["-std=c11","-O2","-Wall","-Wextra","-Wpedantic","-Werror","-fno-fast-math","-Iinclude"]
ARCH={"m4f":["-mcpu=cortex-m4","-mfpu=fpv4-sp-d16"],"m7f":["-mcpu=cortex-m7","-mfpu=fpv5-sp-d16"]}

def run(program,*args):
    exe=shutil.which(program)
    if not exe:raise RuntimeError("Missing "+program)
    env=os.environ.copy()
    env["PATH"]=str(Path(exe).parent)+os.pathsep+env["PATH"]
    r=subprocess.run([exe,*args],cwd=SRC,env=env,text=True,encoding="utf-8",errors="replace",
                     stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    if r.returncode:raise RuntimeError(f"{program} {r.returncode} {r.stdout}")
    return r.stdout.strip()

def test():
    host=os.environ.get("CC","gcc")
    name="ns_tests.exe" if os.name=="nt" else "ns_tests"
    program="../build/"+name
    run(host,*FLAGS,*SOURCES,"tests/test_chassis.c","-o",program,"-lm")
    result=run(str(BUILD/name),"../build/journal_test.nsl")
    binary=(BUILD/"journal_test.nsl").read_bytes()
    stats={}
    data=list(records(io.BytesIO(binary),stats))
    assert len(data)==33 and stats["missing"]==1 and stats["crc_errors"]==0
    first=dict(zip(HEADER,data[0]))
    assert first["seq"]==1 and first["voltage_v"]==24.0 and first["tick_us"]==2000
    assert data[-1][2]==1
    damaged=bytearray(binary)
    damaged[225]^=42
    data=list(records(io.BytesIO(b"junk"+damaged[:-17]),stats))
    assert len(data)==31 and stats["crc_errors"]==1 and stats["trailing"]==175
    print(result, "NSL1 round trip + CRC error + truncated tail + drop counter OK")
    return dict(compiler=run(host,"--version").splitlines()[0],tests=result,log_records=33,
                damaged_file_recovery=stats)

def cross(arch):
    target=BUILD/arch
    target.mkdir(exist_ok=True)
    cc="arm-none-eabi-gcc"
    flags=[*FLAGS,*ARCH[arch],"-mthumb","-mfloat-abi=hard","-ffunction-sections","-fdata-sections","-fstack-usage"]
    objs=[]
    for src in SOURCES:
        obj="../build/"+arch+"/"+Path(src).stem+".o"
        run(cc,*flags,"-c",src,"-o",obj)
        objs.append(obj)
    lib="../build/"+arch+"/libnorthstar.a"
    # Always build a fresh, deterministic archive. Updating an old .a in
    # place would preserve removed members and the default ar timestamps.
    with TemporaryDirectory(dir=target, prefix="ar_") as tmp:
        name = Path(tmp).name
        staging = f"../build/{arch}/{name}/libnorthstar.a"
        run("arm-none-eabi-ar","rcsD",staging,*objs)
        (Path(tmp)/"libnorthstar.a").replace(target/"libnorthstar.a")
    size=run("arm-none-eabi-size",lib)
    print(arch,size)
    return dict(compiler=run(cc,"--version").splitlines()[0],flags=flags,archive=lib,sizes=size)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--arm",action="store_true",help="Build hard-float M4F and M7 SP archives as well")
    args=p.parse_args()
    BUILD.mkdir(exist_ok=True)
    report={"host":test()}
    if args.arm:
        report.update({arch:cross(arch) for arch in ARCH})
    (BUILD/"chassis_checks.json").write_text(json.dumps(report,indent=2),encoding="utf-8")
