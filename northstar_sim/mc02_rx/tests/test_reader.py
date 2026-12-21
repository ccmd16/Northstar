"""Offline; no debug interface opened."""
import sys
import struct
from pathlib import Path
import json
from unittest import TestCase
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
import read_rx as rx

class Fake:
    def __init__(self,flash):
        self.regions=dict(flash)
    def read_memory_block8(self,base,length):
        for start,b in self.regions.items():
            if start<=base and base+length<=start+len(b):
                return b[base-start:base-start+length]
        raise ValueError("Unexpected read")

check=TestCase()
sha,sym,data=rx.image(ROOT/"build/Debug/NorthstarRx.elf")
with (ROOT/"build/Debug/NorthstarRx.elf").open("rb") as f:
    elf=rx.ELFFile(f)
    irq,=elf.get_section_by_name(".symtab").get_symbol_by_name("UART7_IRQHandler")
    # UART7 is external IRQ 82 on STM32H723. The Thumb vector must target our ISR.
    assert struct.unpack_from("<I",data[0][1],(16+82)*4)[0]==(irq["st_value"]|1)
fake=Fake(data)
rx.verify_flash(fake,data)
b=fake.regions[0x08000000]
fake.regions[0x08000000]=b[:-1]+bytes([b[-1]^1])
with check.assertRaises(ValueError): rx.verify_flash(fake,data)
w=[0]*52
w[:6]=[12,rx.TAG,1,208,3000,3]
w[7]=0x20;w[14]=2;w[27]=0xffffffff;w[41]=0xfffffffe;w[-1]=12
r=[12,rx.TAG,2,0x201,8,0,2000,8,0xfeff3512,0x0018ffff,0x13,5,1,1000,8,0x00123403,0x21200000,12]
result=rx.decode(w,r)
assert "elrs" not in result and "g_ns_elrs" in sym
e=[12,rx.TAG,1,156,1,420000,998,0,2,1,0,15,6,1,3,170,1,1,88,
   2**32-79,2**32-130,2**32-3,*range(992,1008),12]
elrs=rx.decode(w,r,e)["elrs"]
assert elrs["raw"]==list(range(992,1008)) and elrs["snr_db"]==-3
assert elrs["rssi2_dbm"]==-130 and "CH16=1007" in rx.elrs_line(elrs)
assert "RF LOST" in rx.elrs_line(dict(elrs,lq=0,link_ok=0))
assert "CH1=" not in rx.elrs_line(dict(elrs,fresh=0))
assert "RF unknown" in rx.elrs_line(dict(elrs,link_known=0))
for index,value in [(0,10),(1,1),(2,2),(3,0),(18,101),(22,2048),(-1,14)]:
    corrupt=e.copy()
    corrupt[index]=value
    with check.assertRaises(ValueError):rx.decode(w,r,corrupt)
class FakeSnapshot:
    def read_memory_block32(self,addr,n):
        return {sym["g_ns_rx"]:w,sym["g_ns_elrs"]:e,sym["g_ns_sources"]:r}[addr][:n]
    def read32(self,addr):
        assert addr==sym["g_ns_sources"]+908
        return r[-1]
assert rx.snapshot(FakeSnapshot(),sym)["elrs"]==elrs
e[-1]=10
with check.assertRaises(ValueError):rx.snapshot(FakeSnapshot(),sym)
e[-1]=12
print("PASS SWD CRSF, link states, 16 channels, mixed epoch rejection")
assert result['frames'][0]['rpm']==-2 and result['frames'][1]['reported_id']==3
assert result['ch1']==-1 and result['sensor_pitch_mdeg']==-2 and result['monitored']
w[7]=0
assert not rx.decode(w,r)['monitored']
w[7]=0x20
for slot,mask in [(6,0xf1),(6,0x200),(7,0x100),(8,0x10000),(8,0x1000000),(9,1)]:
    w[slot]|=mask
    assert not rx.decode(w,r)['monitored']
    w[slot]&=~mask
with check.assertRaises(ValueError):rx.decode(w,r[:-2]+r[-1:])
class ShortWatch:
    def read_memory_block32(self,base,length):return w[:-1]
with check.assertRaises(ValueError):rx.snapshot(ShortWatch(),sym)
w[-1]=14
with check.assertRaises(ValueError):rx.decode(w,r)
w[-1]=12
r[0]=11
with check.assertRaises(ValueError):rx.decode(w,r)
cfg=json.loads((ROOT/"plan.json").read_text(encoding="utf8"))
assert cfg["radio_observer"]["uart"]=="UART7_RX" and not cfg["radio_observer"]["tx"]
assert cfg["radio_observer"]["baud"]==elrs["baud"] and cfg["radio_observer"]["channels"]==len(elrs["raw"])
assign={a["axis"]:a["id"] for a in cfg["planned_ids_only"]}
assert [assign[n] for n in ("L217","L117","Lwheel","R217","R117","Rwheel")]==cfg["controller_candidate_id_order"]
assert [int(row['rx_hex'],16) for row in cfg['planned_ids_only']]==[0x201,0x202,0x13,0x14,0x15,0x16]
print("PASS full image mismatch detection, torn snapshot rejection, candidate ID order, raw frame decoding")
