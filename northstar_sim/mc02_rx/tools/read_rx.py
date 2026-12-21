"""Read a matching NorthstarRx build. No programming, resets, motor commands or RAM writes.
Run with the pyOCD environment. Without --live this only inspects the local ELF.
"""
import argparse
from datetime import datetime
import hashlib
from io import BytesIO
import json
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
from time import monotonic, sleep
from elftools.elf.elffile import ELFFile

ROOT=Path(__file__).resolve().parents[1]
FIELDS="""seq magic layout bytes uptime_ms stage error can_cccr txbc tx_pending can_psr can_ecr
fifo_lost read_errors used overflow invalid expected_recent id_mismatch rc_ok rc_bad rc_uart_error
rc_age_ms rc_valid sw0 sw1 ch0 ch1 ch2 ch3 imu_ids imu_setup imu_samples imu_errors imu_age_ms
ax ay az gx gy gz sensor_pitch_mdeg sensor_roll_mdeg gravity_mg adc_raw nominal_mv adc_samples
adc_errors adc_age_ms sd_stage block_crc_ok seq_end""".split()
TAG=0x4e535231
ELRS_FIELDS="""uart_ready baud bytes uart_errors dropped crc_bad length_bad rc_count
age_ms fresh link_count link_age_ms link_known link_ok lq rssi1_dbm rssi2_dbm snr_db""".split()
ELRS_WORDS=4+len(ELRS_FIELDS)+16+1

def image(path):
    data=path.read_bytes()
    elf=ELFFile(BytesIO(data))
    symbols=elf.get_section_by_name(".symtab")
    addresses={}
    watches=[("g_ns_rx",208),("g_ns_sources",912)]
    # Pre-ELRS ELFs still use the exact same two original records.
    if symbols.get_symbol_by_name("g_ns_elrs"):
        watches.append(("g_ns_elrs",4*ELRS_WORDS))
    for name,size in watches:
        sym,=symbols.get_symbol_by_name(name)
        a=sym["st_value"]
        if sym["st_size"]!=size or a%4 or not (0x24000000<=a<=0x24050000-size):
            raise ValueError("Unknown watch layout: "+name)
        addresses[name]=a
    flash=[]
    for seg in elf.iter_segments():
        if seg["p_type"]!="PT_LOAD" or not seg["p_filesz"]:continue
        base=seg["p_paddr"]
        if not 0x08000000<=base<=0x080c0000-seg["p_filesz"]:raise ValueError("Image address")
        flash.append((base,seg.data()))
    if not flash or flash[0][0]!=0x08000000:raise ValueError("No vector table")
    return hashlib.sha256(data).hexdigest(),addresses,flash

def verify_flash(target,flash):
    for base,block in flash:
        for j in range(0,len(block),512):
            chunk=block[j:j+512]
            if bytes(target.read_memory_block8(base+j,len(chunk)))!=chunk:
                raise ValueError(f"Firmware differs at block 0x{base+j:08x}. No RAM decoded.")

def decode_elrs(words,seq):
    if (len(words)!=ELRS_WORDS or not seq or seq&1 or words[0]!=seq or words[-1]!=seq or
            words[1:4]!=[TAG,1,ELRS_WORDS*4]):
        raise ValueError("Invalid ELRS watch or mixed epochs")
    data=dict(zip(ELRS_FIELDS,words[4:-17],strict=True))
    for k in ("rssi1_dbm","rssi2_dbm","snr_db"):
        if data[k]>=2**31:data[k]-=2**32
    for k in ("age_ms","link_age_ms"):
        if data[k]==0xffffffff:data[k]=None
    raw=words[-17:-1]
    if any(v>2047 for v in raw) or data["lq"]>100:
        raise ValueError("Invalid CRSF sample")
    data["raw"]=raw if data["age_ms"] is not None else None
    return data

def elrs_line(e):
    if not e["uart_ready"]:
        return "ELRS UART init failed"
    rf=("LQ={}%, RSSI1/2={}/{}dBm, SNR={}dB".format(
        e["lq"],e["rssi1_dbm"],e["rssi2_dbm"],e["snr_db"]) if e["link_known"] else "RF unknown")
    status="no RC" if e["raw"] is None else ("fresh" if e["fresh"] else "stale")
    if e["link_known"] and not e["link_ok"]:rf+=" RF LOST"
    values=" ".join(f"CH{i}={v}" for i,v in enumerate(e["raw"] or [],1))
    age="-" if e["age_ms"] is None else str(e["age_ms"])+"ms"
    return (f"ELRS {status} {age} frames={e['rc_count']} bytes={e['bytes']} "
            f"CRC/len/UART/drop={e['crc_bad']}/{e['length_bad']}/{e['uart_errors']}/{e['dropped']} "
            f"{rf} | {values if e['fresh'] else '--'}")

def decode(w,records,elrs=None):
    if len(w)!=52 or len(records)<4 or w[0]!=w[-1] or w[0]!=records[0] or records[-1]!=records[0] or not w[0] or w[0]&1:
        raise ValueError("Torn watch")
    if w[1:4]!=[TAG,1,208] or records[1:3]!=[TAG,w[14]] or w[14]>32 or len(records)!=4+7*w[14]:
        raise ValueError("Invalid signature, length or layout")
    result=dict(zip(FIELDS,w,strict=True))
    for i in [*range(26,30),*range(35,43)]:
        if w[i]>=2**31:result[FIELDS[i]]-=2**32
    frames=[]
    for i in range(w[14]):
        start=3+7*i
        ident,n,age,gap,dlc,low,high=records[start:start+7]
        if ident>0x7ff or dlc>8:raise ValueError("Malformed identifier or DLC")
        payload=struct.pack("<II",low,high)[:dlc]
        entry=dict(id=f"0x{ident:03X}",count=n,age_ms=age,gap_max_us=gap if n>1 else None,
                   dlc=dlc,raw=payload.hex(" "))
        if dlc==8 and ident in (0x201,0x202):
            angle,rpm,current,temp=struct.unpack(">HhhBx",payload)
            entry.update(candidate="C620",rotor_raw=angle,rpm=rpm,current_raw=current,temp_C=temp)
        elif dlc==8 and 0x13<=ident<=0x16:
            entry.update(candidate="DM",reported_id=payload[0]&15,state=payload[0]>>4,
                         position_raw=int.from_bytes(payload[1:3],"big"),
                         velocity_raw=int.from_bytes(payload[3:5],"big")>>4,
                         torque_raw=int.from_bytes(payload[4:6],"big")&4095,
                         mos_C=payload[6],rotor_C=payload[7])
        frames.append(entry)
    result["frames"]=frames
    if elrs is not None:result["elrs"]=decode_elrs(elrs,w[0])
    result["monitored"]=((w[7]&0x121)==0x20 and (w[8]&0x3f3f0000)==0 and
                         w[9]==0 and w[5]==3 and (w[6]&~(0x900 if elrs is not None else 0x100))==0)
    return result

def snapshot(target,symbols):
    base=symbols["g_ns_sources"]
    for _ in range(8):
        w=list(target.read_memory_block32(symbols["g_ns_rx"],52))
        if len(w)!=52:raise ValueError("Short SWD read")
        if w[1:4]!=[TAG,1,208] or w[14]>32:
            raise ValueError(f"Invalid watch. Boot stage={w[5]} error=0x{w[6]:x}")
        records=list(target.read_memory_block32(base,3+7*w[14]))
        records.append(target.read32(base+908))
        e=None
        if "g_ns_elrs" in symbols:
            e=list(target.read_memory_block32(symbols["g_ns_elrs"],ELRS_WORDS))
            if len(e)!=ELRS_WORDS:raise ValueError("Short ELRS read")
        if (len(records)==4+7*w[14] and records[0]==w[0]==w[-1]==records[-1] and w[0] and
                not w[0]&1 and (e is None or e[0]==e[-1]==w[0])):
            return decode(w,records,e)
        sleep(.015)
    raise ValueError("Could not capture an intact observation. Discarding sample.")

def live(uid,meta,count,show_elrs=False):
    from pyocd.core.helpers import ConnectHelper
    from pyocd.core.session import Session
    from pyocd.core.target import Target
    digest,syms,flash=meta
    if show_elrs and "g_ns_elrs" not in syms:
        raise ValueError("This ELF predates ELRS support")
    probes=ConnectHelper.get_all_connected_probes(blocking=False)
    if uid:probes=[p for p in probes if p.unique_id==uid]
    if len(probes)!=1:raise RuntimeError("Expected one probe. If needed specify --uid explicitly.")
    with TemporaryDirectory() as isolated:
        opts={"connect_mode":"attach","target_override":"stm32h723xx","frequency":100000,
              "no_config":True,"project_dir":isolated,"auto_unlock":False,"resume_on_disconnect":False}
        with Session(probes[0],options=opts) as session:
            target=session.target
            if target.get_state()!=Target.State.RUNNING:raise RuntimeError("Target not running. No resume.")
            verify_flash(target,flash)
            prev=None
            folder=ROOT/"records"
            folder.mkdir(exist_ok=True)
            out=folder/(datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_rx.jsonl")
            with out.open("x",encoding="utf-8") as log:
                for _ in range(count):
                    limit=monotonic()+2.5
                    while True:
                        row=snapshot(target,syms)
                        if row["seq"]!=prev:break
                        if monotonic()>limit:raise RuntimeError("Watch stopped advancing")
                        sleep(.1)
                    prev=row["seq"]
                    entry={"read_time":datetime.now().astimezone().isoformat(timespec="milliseconds"),
                           "elf_sha256":digest,"source":"swd_rx","watch":row}
                    log.write(json.dumps(entry,ensure_ascii=False)+"\n")
                    log.flush()
                    print(elrs_line(row["elrs"]) if show_elrs else json.dumps(row),flush=True)
                    if not row["monitored"]:raise RuntimeError("CAN monitor not confirmed. Stopping capture.")
                    if count>1:sleep(.52)
            print(out)

if __name__=="__main__":
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--live",action="store_true")
    arg.add_argument("--elrs",action="store_true",help="Display only CRSF status and channels while logging full records")
    arg.add_argument("--elf",type=Path,default=ROOT/"build/Debug/NorthstarRx.elf")
    arg.add_argument("--uid")
    arg.add_argument("--count",type=int,default=3,choices=range(1,31))
    a=arg.parse_args()
    meta=image(a.elf)
    print("ELF",meta[0],"checked bytes",sum(len(b) for _,b in meta[2]))
    if a.live:live(a.uid,meta,a.count,a.elrs)
