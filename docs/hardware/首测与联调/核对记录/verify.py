"""Offline only. Reproduce the inventory/status ambiguity without accessing a device."""
import hashlib, importlib.util, os, shutil, subprocess, sys, tempfile
from pathlib import Path
sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
BOARD = Path(r'D:\stm32test\northstar_mc02_rx')
SIM = Path(r'G:\ChatGPT\rm电控\northstar_sim')
GCC = Path(r'D:\msys64\mingw64\bin\gcc.exe')
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    obj = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(obj)
    return obj

if __name__ == '__main__':
    if not __debug__:
        raise SystemExit('Run without -O')
    print("Synthetic PC checks, no SWD/USB/CAN access",flush=True)
    for path in [BOARD/'build/Debug/NorthstarRx.elf', BOARD/'rx/ns_can.c',
                 BOARD/'Core/Src/measure.c', BOARD/'tools/read_rx.py', SIM/'budget.py',
                 SIM/'chassis/src/ns_runtime.c', HERE/'verify_frames.c']:
        print(path.name, sha(path))
    assert sha(BOARD/'rx/ns_can.c')==sha(SIM/'chassis/src/ns_can.c')
    print("ns_can.c matches between RX and chassis sources.")
    env = os.environ.copy()
    env['PATH'] = str(GCC.parent) + os.pathsep + env['PATH']
    with tempfile.TemporaryDirectory() as t:
        tmp=Path(t)
        shutil.copyfile(HERE/'verify_frames.c',tmp/'verify_frames.c')
        for wd, name, args in [
            (BOARD, 'frames', ['-Irx','-ICore/Inc','Core/Src/measure.c',
                'rx/ns_observe.c','rx/ns_sensors.c','rx/ns_can.c',tmp/'verify_frames.c']),
            (SIM/'chassis', 'tests', ['-Iinclude', 'tests/test_chassis.c',
                *['src/ns_'+n+'.c' for n in ('chassis','can','runtime','log','sensors','vmc','observe')]])]:
            exe=tmp/(name+'.exe')
            print('GCC host test',name,flush=True)
            subprocess.run([GCC,'-std=c11','-Wall','-Wextra','-Werror','-O2','-fno-fast-math',
                            *args,'-lm','-o',exe],cwd=wd,env=env,check=True)
            subprocess.run([exe],cwd=tmp,env=env,check=True)
    reader=module("rx_read",BOARD/'tools/read_rx.py')
    w=[0]*52
    w[:6]=[12,reader.TAG,1,208,3000,3]
    w[7],w[14],w[-1]=32,1,12
    rec=[12,reader.TAG,1,0x13,1,0,0,8,0x0e330003,0x34333231,12]
    f=reader.decode(w,rec)['frames'][0]
    print('Fictional 0x0E read reply as displayed by current candidate decoder',f)
    assert (f['candidate'],f['reported_id'],f['state'])==('DM',3,0)
    load=module('budget',SIM/'budget.py').load_case
    print('Theoretical 1 Mbps, classic standard DLC8, 111..135 bits with intermission. No errors/retries.')
    for j,w,hz in [(4,2,500),(4,2,1000),(4,0,500),(0,2,500),(4,0,1000),(2,0,1000),(0,2,1000)]:
        r=load(j,w,commands_hz=hz,dm_feedback_hz=hz,esc_feedback_hz=1000)
        print(f"{j} joints {w} wheels {hz} Hz command/DM reply, C620 feedback 1 kHz: "
              f"{r['frames_s']} frames/s, {r['min_pct']:.2f} to {r['stuffed_max_pct']:.2f} %")
    print('Done. A reproduced ambiguity is NOT hardware validation or clearance to enable.')
