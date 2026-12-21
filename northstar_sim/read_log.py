"""Decode Northstar NSL1 binary telemetry, tolerating corrupt or partial last writes."""
import argparse
import struct
import csv
import zlib
from pathlib import Path

ROW=struct.Struct("<4s4I12B39fI")
HEADER=("seq tick_us drops fault gate phase mode enable_mask fresh dm_enabled clipped motor_fault "
        "imu_ok rc_ok supported safety_ok voltage_v peak_c pitch_rad roll_rad pitch_rad_s yaw_rad_s "
        "request_mps request_yaw_rps request_length_m v_ref yaw_ref length_ref left_m right_m v_est travel_error "
        "q_l217 q_l117 q_r217 q_r117 dq_l217 dq_l117 dq_r217 dq_r117 wheel_l_rad_s wheel_r_rad_s "
        "tau_l217 tau_l117 tau_lw tau_r217 tau_r117 tau_rw raw_l217 raw_l117 raw_lw raw_r217 raw_r117 raw_rw dt_s").split()
assert len(HEADER)==55 and ROW.size==192

def records(stream,stats):
    stats.update(valid=0,skipped_bytes=0,crc_errors=0,missing=0,trailing=0)
    buffer=b""
    previous=None
    while True:
        chunk=stream.read(65536)
        buffer+=chunk
        start=0
        while len(buffer)-start>=ROW.size:
            match=buffer.find(b"NSL1",start)
            if match<0:
                stats['skipped_bytes']+=len(buffer)-start-3
                start=len(buffer)-3
                break
            stats['skipped_bytes']+=match-start
            start=match
            if len(buffer)-start<ROW.size:break
            row=ROW.unpack_from(buffer,start)
            if row[-1]!=zlib.crc32(buffer[start:start+188]):
                stats['crc_errors']+=1
                stats['skipped_bytes']+=1
                start+=1
                continue
            if previous is not None:
                gap=(row[1]-previous-1)&0xffffffff
                if gap<0x80000000:stats["missing"]+=gap
            stats['valid']+=1
            previous=row[1]
            yield row[1:-1]
            start+=ROW.size
        buffer=buffer[start:]
        if not chunk:break
    stats['trailing']=len(buffer)

def decode(src,dst):
    stats={}
    if src.resolve()==dst.resolve():raise ValueError("Output must be a different file")
    with src.open("rb") as f,dst.open("x",encoding="utf-8-sig",newline="") as out:
        writer=csv.writer(out)
        writer.writerow(HEADER)
        writer.writerows(records(f,stats))
    return stats

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("log",type=Path)
    p.add_argument("--csv",type=Path)
    a=p.parse_args()
    result=decode(a.log,a.csv or a.log.with_suffix(".csv"))
    print(result)
    if not result["valid"]:raise SystemExit("No valid Northstar NSL1 records in file")
