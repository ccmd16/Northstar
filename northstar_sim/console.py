"""Northstar localhost-only physics service. No hardware transport or shell endpoints."""
from __future__ import annotations
import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
import math
from pathlib import Path
import re
import threading
import time
import traceback
from urllib.parse import urlsplit

import mujoco as mj
import plant
from display import Display, VIEWS, camera
from simulation import Simulation
from telemetry import as_csv
from sensitivity import altered
import design
import manual
from trials import Trial, inputs, DURATION

ROOT=plant.ROOT
HEARTBEAT=.28
ACTIVE_VIEW=2.0
SAMPLE=.02
SLOTS=9000
SCENARIOS={"clean":dict(),"noisy":dict(noise=True),"delay":dict(delay_ticks=1),"slip":dict(friction=.45),
           "bias":dict(pitch_bias=math.radians(.5)), "com":{}, "lag8":dict(delay_ticks=4)}
ALLOWED_FILES={"/":("web/index.html","text/html"),"/ui.js":("web/ui.js","text/javascript"),
              "/ui.css":("web/ui.css","text/css"),"/icon.svg":("web/icon.svg","image/svg+xml"),
              "/manual.css":("web/manual.css","text/css"),
              "/report":("generated/dynamic_validation.json","application/json"),
              "/combined":("generated/endurance.json","application/json"),**manual.ASSETS}

def number(x,lo,hi):
    if isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) or not lo<=x<=hi:
        raise ValueError("number outside permitted range")
    return float(x)

def choose(x,options):
    if not isinstance(x,str) or x not in options:raise ValueError("unknown option")
    return x

def encode(o):
    return json.dumps(o,ensure_ascii=False,allow_nan=False,separators=(",",":")).encode("utf-8")

class World:
    def __init__(self,sim2real=False):
        self.transfer_cases=None
        self.lock=threading.Lock()
        self.done=threading.Event()
        self.changed=threading.Event()
        self.settings={"profile":"cad","gas":0,"bench":False,"scenario":"clean","vmc":False,
                       "transfer":False,"compliant":False,"native":True}
        self.reset=None
        self.trial=Trial()
        self.last_trial=None
        self.comparison=None
        self.cancel_on_reset=False
        self.busy=False
        self.error=""
        self.camera=camera("follow")
        self.frame=b""
        self.frame_number=0
        self.frame_time=0
        self.cam_version=0
        self.viewer=0
        self.last_cmd=0
        self.missing_ticks=self.gap_ticks=self.worst_ticks=0
        self.sent={}
        self.generation=1
        self.speed=self.turn=0.
        self.height=.20
        self.push=0
        self.stopped=False
        self.stop_on_reset=False
        self.paused=False
        self.stale=False
        self.realtime=0
        self.fps=0
        if sim2real:
            from reality import CASES,GAS,PROFILE,TransferSim
            self.transfer_cases=CASES
            self.settings.update(profile=PROFILE,gas=GAS,scenario="measured",vmc=True,transfer=True)
            self.s=TransferSim()
        else:
            self.s=Simulation(native=True)
        self.trace=deque(maxlen=SLOTS)
        self.prior=[]
        self.sample_id=0
        self.latest={}
        self.q=None
        self.publish(0.,False)

    def publish(self,push,timeout):
        s=self.s
        row=s.telemetry()
        self.sample_id+=1
        if s.counter and (self.trial.stage=="running" or
                         (self.trial.stage=="done" and s.counter==round(self.trial.duration/s.dt))):
            self.trial.sample(row)
        row.update(self.trial.metrics(self.settings,self.generation))
        row.update(run=self.generation,seq=self.sample_id,scenario=self.settings["scenario"],
                   push_n=push,command_timeout=int(timeout),model=s.table["fingerprint"][:12],
                   missing_contact_ticks=self.missing_ticks,max_contact_gap_ms=round(1000*s.dt*self.worst_ticks,4))
        self.latest=row
        self.trace.append(row)
        self.q=s.d.qpos.copy()
        self.changed.set()

    def status(self):
        with self.lock:
            self.viewer=time.monotonic()
            row=self.latest.copy()
            row.update(self.trial.metrics(self.settings,self.generation))
            row["comparison"]=self.comparison
            row.update(app="Northstar",version=2,frame=self.frame_number,frame_s=self.frame_time,
                      vmc_selected=self.settings["vmc"],transfer_selected=self.settings["transfer"],
                      camera=self.camera.copy(),fps=round(self.fps,1),realtime=round(self.realtime,3),
                      paused=self.paused,stopped=self.stopped,expired=self.stale,
                      busy=self.busy,error=self.error,prior=len(self.prior),rows=len(self.trace),
                      key_timeout_ms=int(HEARTBEAT*1000),physics_ms=round(self.s.m.opt.timestep*1000,3),
                      control_ms=round(self.s.dt*1000,3),mass_kg=round(float(self.s.m.body_mass.sum()),4),
                      model_mj=mj.__version__,set_height_mm=round(self.height*1000,1))
            if self.transfer_cases:
                row["cases"]={k:c.title for k,c in self.transfer_cases.items()}
            return row

    def apply(self,data,view=False):
        if not isinstance(data,dict):raise ValueError("expected JSON object")
        now=time.monotonic()
        with self.lock:
            if view:
                c=self.camera.copy()
                if "view" in data:c=camera(choose(data["view"],VIEWS))
                for k,lo,hi in (("azimuth",-3600,3600),("elevation",-89,-1),("distance",.65,3.5)):
                    if k in data:c[k]=number(data[k],lo,hi)
                if "pins" in data:
                    if type(data["pins"])!=bool:raise ValueError("invalid pins")
                    c["pins"]=data["pins"]
                if "mounts" in data:
                    if type(data["mounts"])!=bool:raise ValueError("invalid mounts")
                    c["mounts"]=data["mounts"]
                self.camera=c
                self.viewer=now
                self.cam_version+=1
                self.changed.set()
                return c
            client=data.get("client","")
            if client:
                if not isinstance(client,str) or not re.fullmatch("[A-Za-z0-9-]{1,64}",client):raise ValueError("client")
                seq=number(data.get("seq"),1,1e15)
                if self.sent.get(client,0)>=seq:return {"ignored":True}
                if len(self.sent)>=64 and client not in self.sent:self.sent.pop(next(iter(self.sent)))
                self.sent[client]=seq
            act=choose(data.get("action","drive"),("drive","brake","reset","push","stop","pause","play","height"))
            if act not in ("stop","brake") and data.get("run",self.generation)!=self.generation:
                return {"ignored":True}
            if self.busy and act not in ("stop","brake"):return {"busy":True}
            if act=="reset":
                p=choose(data.get("profile",self.settings["profile"]),plant.MASS_NAMES)
                gas=number(data.get("gas",self.settings["gas"]),0,300)
                if gas not in (0,150,300):raise ValueError("gas preset")
                mode=choose(data.get("mode","bench" if self.settings["bench"] else "balance"),("bench","balance"))
                scenario=choose(data.get("scenario",self.settings["scenario"]),self.transfer_cases or SCENARIOS)
                if self.transfer_cases and (p!=self.settings["profile"] or gas!=self.settings["gas"]):
                    raise ValueError("The Sim2Real controller uses one reference mass and spring rating.")
                vmc=data.get("vmc",self.settings["vmc"])
                transfer=data.get("transfer",self.settings["transfer"] if vmc else False)
                compliant=data.get("compliant",self.settings["compliant"])
                native=data.get("native",self.settings["native"] if not compliant else False)
                if any(type(k)!=bool for k in (vmc,transfer,compliant,native)) or transfer and not vmc or native and compliant:
                    raise ValueError("invalid VMC/contact setting")
                program=choose(data.get("program","none"),DURATION)
                if program!="none" and mode=="bench":raise ValueError("trials require ground mode")
                self.cancel_on_reset=False
                self.reset=dict(profile=p,gas=gas,bench=mode=="bench",scenario=scenario,vmc=vmc,program=program,
                                transfer=transfer,compliant=compliant,native=native)
                # A tick from the old run can still be in flight. Only the
                # physics thread commits the new stop state at the run boundary.
                self.stop_on_reset=False
                self.busy=True
                self.error=""
                self.speed=self.turn=self.push=0.
                self.height=.2
            elif act=="stop":
                self.stopped=True
                if self.busy:self.stop_on_reset=True
                if self.trial.stage=="running":self.trial.stage="cancelled"
                self.paused=False
                self.speed=self.turn=self.push=0.
            elif act in ("brake","pause","play"):
                self.speed=self.turn=self.push=0.
                if act=="brake":
                    if self.busy:self.cancel_on_reset=True
                    if self.trial.stage=="running":self.trial.stage="cancelled"
                if act!="brake":self.paused=act=="pause"
                self.stale=False
            elif self.trial.stage=="running":
                return {"ignored":True}
            elif not self.stopped and not self.paused and not self.latest.get("fault"):
                if act=="push":
                    if not self.settings["bench"] and not self.push:self.push=round(.1/self.s.dt)
                elif act=="height":
                    self.height=number(data.get("height"),170,260)/1000
                else:
                    v=number(data.get("v",0),-.5,.5)
                    w=number(data.get("w",0),-1.5,1.5)
                    self.speed,self.turn=(0.,0.) if self.settings["bench"] else (v,w)
                    self.last_cmd=now
                    self.stale=False
            self.viewer=now
            self.changed.set()
            return {"ok":True,"run":self.generation}

    def physics(self):
        now=base=time.monotonic()
        prev=self.s.d.time
        next_tick=now
        next_sample=SAMPLE
        while not self.done.is_set():
            now=time.monotonic()
            with self.lock:
                reset=self.reset
                self.reset=None
                idle=now-self.viewer>ACTIVE_VIEW
                if now-self.last_cmd>HEARTBEAT and (self.speed or self.turn):
                    self.speed=self.turn=0.
                    self.stale=True
                stopped=self.stopped
                pause=self.paused
                v,w,h=self.speed,self.turn,self.height
                push=8. if self.push>0 else 0.
                timeout=self.stale
                automated=self.trial.stage=="running"
                if automated and not stopped:
                    v,w,h,push=inputs(self.trial.kind,self.s.counter*self.s.dt)
                    self.height=h
            if reset:
                try:
                    trial=Trial(reset.pop("program"))
                    args=reset.copy()
                    scenario=args.pop("scenario")
                    kw={} if self.transfer_cases else SCENARIOS[scenario].copy()
                    if scenario=="com" and not self.transfer_cases:
                        profile=args["profile"]
                        gas=args["gas"]
                        kw["experiment_model"]=altered(dx=10,gas=gas,profile=profile,bench=args["bench"],
                                                       compliant=args["compliant"],native=args["native"])
                        kw["start_angle"]=design.schedule(profile,gas)["points"][2]["angle_rad"]
                    if self.transfer_cases:
                        from reality import TransferSim
                        new=TransferSim(self.transfer_cases[scenario],**{k:args[k] for k in
                                        ("bench","vmc","transfer","compliant","native")})
                    else:
                        new=Simulation(**args,**kw)
                    with self.lock:
                        self.prior=list(self.trace)
                        self.trace.clear()
                        self.s=new
                        self.settings=reset
                        self.stopped=self.stop_on_reset
                        self.stale=self.paused=False
                        self.speed=self.turn=self.push=0.
                        self.height=.2
                        self.trial=trial
                        if (self.stopped or self.cancel_on_reset) and trial.stage=="running":
                            self.trial.stage="cancelled"
                        self.comparison=None
                        if self.last_trial and self.last_trial[0]==trial.key(reset):
                            self.comparison=self.last_trial[1]
                        if self.stopped:new.advance(stop=True)
                        self.sample_id=0
                        self.generation+=1
                        self.missing_ticks=self.gap_ticks=self.worst_ticks=0
                        self.publish(0.,False)
                        self.busy=False
                    next_tick=base=time.monotonic()
                    next_sample=SAMPLE
                    prev=0.
                except Exception as exc:
                    traceback.print_exc()
                    with self.lock:
                        self.error=str(exc);self.busy=False;self.paused=True
                continue
            if idle or pause or self.error:
                next_tick=base=now;prev=self.s.d.time
                self.realtime=0.
                self.done.wait(.018)
                continue
            if now<next_tick:
                self.done.wait(min(next_tick-now,.002))
                continue
            if now-next_tick>.06:next_tick=now
            try:
                s=self.s
                o=s.advance(v,w,h,push,stopped)
                if not s.bench and not s.first_stop and s.contact_mask!=3:
                    self.missing_ticks+=1
                    self.gap_ticks+=1
                    self.worst_ticks=max(self.worst_ticks,self.gap_ticks)
                else:self.gap_ticks=0
                if push and not automated:
                    with self.lock:self.push=max(0,self.push-1)
                if automated:
                    with self.lock:
                        if self.trial.stage=="running":self.trial.update(s)
                if s.d.time+1.e-8>=next_sample or (s.first_stop and not self.latest.get("first_stop")):
                    with self.lock:
                        if o.fault:
                            if self.trial.stage=="running":self.trial.stage="fault"
                            self.stopped=True;self.speed=self.turn=self.push=0.
                        elif self.trial.stage=="running" and self.trial.elapsed+1.e-8>=self.trial.duration:
                            self.trial.stage="done"
                            self.paused=True
                            self.speed=self.turn=self.push=0.
                        self.publish(push,timeout)
                        if automated and self.trial.stage=="done":
                            self.last_trial=(self.trial.key(self.settings),self.trial.metrics(self.settings,self.generation))
                    next_sample=s.d.time+SAMPLE
                next_tick+=s.dt
                if now-base>=.6:
                    self.realtime=(s.d.time-prev)/(now-base)
                    prev=s.d.time;base=now
            except Exception as exc:
                traceback.print_exc()
                with self.lock:self.error=str(exc);self.paused=self.stopped=True

    def render(self):
        display=Display()
        next_frame=base=time.monotonic()
        count=0
        last=None
        try:
            while not self.done.is_set():
                self.changed.wait(.15)
                self.changed.clear()
                if self.done.is_set():break
                now=time.monotonic()
                if self.frame and now-self.viewer>ACTIVE_VIEW:continue
                if now<next_frame:self.done.wait(next_frame-now)
                with self.lock:
                    stamp=(self.generation,self.sample_id,self.cam_version)
                    if stamp==last:continue
                    q,bench,cam=self.q,self.settings["bench"],self.camera
                    at=self.latest["time_s"]
                frame=display.frame(q,bench,cam)
                now=time.monotonic()
                with self.lock:
                    if stamp[0]!=self.generation:continue
                    self.frame=frame
                    self.frame_number+=1
                    self.frame_time=at
                    last=stamp
                    count+=1
                    if now-base>.75:
                        self.fps=count/(now-base)
                        count=0;base=now
                next_frame=max(now,next_frame+1/25)
        finally:
            display.close()

def handler(world,port):
    local=("127.0.0.1:"+str(port),"localhost:"+str(port))
    class Handler(BaseHTTPRequestHandler):
        protocol_version="HTTP/1.1"
        # A polling client may leave while the server awaits another request.
        def handle(self):
            try:super().handle()
            except (ConnectionResetError,ConnectionAbortedError,BrokenPipeError):pass
        def log_message(self,*args):pass
        def reply(self,body,mime="application/json",status=200,filename=None):
            if not isinstance(body,bytes):body=encode(body)
            try:
                self.send_response(status)
                self.send_header("Cache-Control","no-store")
                self.send_header("X-Content-Type-Options","nosniff")
                self.send_header("Cross-Origin-Resource-Policy","same-origin")
                self.send_header("Content-Security-Policy","default-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' blob:; frame-ancestors 'none'; base-uri 'none'")
                self.send_header("Content-Type",mime+("; charset=utf-8" if mime.startswith("text/") else ""))
                if filename:self.send_header("Content-Disposition",'attachment; filename="'+filename+'"')
                self.send_header("Content-Length",str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError,ConnectionAbortedError):pass
        def allowed(self):
            return self.headers.get("Host") in local and self.headers.get("Origin") in (None,"http://"+self.headers.get("Host",""))
        def do_GET(self):
            if not self.allowed():return self.reply({},status=403)
            path=urlsplit(self.path).path
            if path in manual.PAGES:
                if not (ROOT/manual.PAGES[path][0]).is_file():return self.reply({},status=404)
                return self.reply(manual.render(path),"text/html")
            if path in ALLOWED_FILES:
                name,mime=ALLOWED_FILES[path]
                if (ROOT/name).is_file():return self.reply((ROOT/name).read_bytes(),mime)
            if path=="/state":return self.reply(world.status())
            if path=="/frame.jpg":
                with world.lock:
                    frame=world.frame
                    world.viewer=time.monotonic()
                    world.changed.set()
                if frame:return self.reply(frame,"image/jpeg")
                return self.reply({"loading":True},status=503)
            if path in ("/trace.csv","/prior.csv"):
                with world.lock:
                    rows=list(world.trace if path=="/trace.csv" else world.prior)
                if not rows:return self.reply({"empty":True},status=404)
                return self.reply(as_csv(rows),"text/csv",filename="northstar-run-%d.csv"%rows[0]["run"])
            self.reply({},status=404)
        def do_POST(self):
            try:
                if not self.allowed() or self.headers.get_content_type()!="application/json":
                    self.close_connection=True
                    return self.reply({},status=403)
                n=int(self.headers.get("Content-Length","0"))
                if n<1 or n>2048:
                    self.close_connection=True
                    return self.reply({},status=400)
                path=urlsplit(self.path).path
                data=json.loads(self.rfile.read(n))
                if path not in ("/camera","/command"):return self.reply({},status=404)
                return self.reply(world.apply(data,path=="/camera"))
            except (TypeError,ValueError,KeyError,OverflowError) as exc:
                return self.reply({"error":str(exc)},status=400)
    return Handler

def serve(port,sim2real=False):
    world=World(sim2real)
    server=ThreadingHTTPServer(("127.0.0.1",port),handler(world,port))
    server.daemon_threads=True
    t=threading.Thread(target=world.physics,name="Physics",daemon=True)
    http=threading.Thread(target=server.serve_forever,name="Loopback",daemon=True)
    t.start();http.start()
    print(f"Northstar MuJoCo {mj.__version__} http://127.0.0.1:{port}/  simulation only",flush=True)
    try:world.render()
    except KeyboardInterrupt:pass
    finally:
        world.done.set()
        server.shutdown();server.server_close()
        t.join(2)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--port",type=int,default=8772)
    p.add_argument("--sim2real",action="store_true")
    args=p.parse_args()
    serve(args.port,args.sim2real)
