"""Build the portable C core with the local host compiler. No device access."""
from __future__ import annotations

import ctypes as ct
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

import numpy as np

from mechanism import ROOT, RADIUS, TRACK, CONFIG

F,U = ct.c_float,ct.c_uint32


class Node(ct.Structure):
    _fields_ = [(n,F) for n in ("length","angle","delta","carrier_slope","length_slope","angle_slope","mass_height")] + [
        ("ground_q",F*4),("bench_q",F*4),("ground_ff",F*6),("bench_ff",F*6),("gain",(F*14)*6)]


class Cfg(ct.Structure):
    _fields_ = [(n,F) for n in ("dt","radius","track","joint_limit","wheel_limit","max_velocity",
              "max_yaw","height_rate","stop_v","start_v","max_tilt","max_temp","max_joint_rate",
              "max_wheel_rate","tracking_limit","tracking_timeout","vmc_stiffness","vmc_damping",
              "vmc_force_limit","turn_fraction","turn_limit_n")]+[("nodes",Node*7)]


class Input(ct.Structure):
    _fields_ = [(n,F) for n in ("pitch","roll","pitch_rate","yaw_rate","voltage","peak_temperature")]+[
        ("hip_q",F*4),("hip_rate",F*4),("wheel_rate",F*2)]+[
        (n,F) for n in ("velocity_cmd","yaw_cmd","length_cmd","dt")]+[
        (n,U) for n in ("mode","fresh_rc","fresh_imu","feedback_mask","fault_mask","supported","safety_ok","reset_fault")]


class Output(ct.Structure):
    _fields_ = [("torque",F*6),("raw",F*6),("target_q",F*4),("estimated_length",F*2)]+[
        (n,F) for n in ("velocity","filtered_velocity","yaw_rate","target_velocity","target_yaw","target_length",
            "position_error","yaw_error","turn_transfer_n")]+[(n,U) for n in ("phase","fault","clipped","enable_mask")]


class Ctrl(ct.Structure):
    _fields_ = [(n,F) for n in ("position_error","yaw_error","velocity_cmd","yaw_cmd","length","length_rate",
              "v","yaw_rate","pitch_rate")]+[("hip_rate",F*4)]+[
        (n,F) for n in ("ready_time","overload","contact_loss","tracking_time")]+[
        (n,U) for n in ("phase","fault","mode","seen_safe","initialized","driving","turning")]

class Leg(ct.Structure):
    _fields_=[(n,F) for n in ("length","angle","dlength","dangle","dL_ddelta","da_ddelta")]


def build_core():
    src = ROOT/"chassis"
    targets = [src/"src/ns_chassis.c", src/"include/ns_chassis.h",src/"src/ns_vmc.c",src/"include/ns_vmc.h"]
    digest = hashlib.sha256(b"ns-v1-gcc-c11-O2" + b"".join(p.read_bytes() for p in targets)).hexdigest()[:16]
    folder = ROOT/"build"
    folder.mkdir(exist_ok=True)
    binary = folder/("controller-"+digest+(".dll" if os.name=="nt" else ".so"))
    if not binary.exists():
        cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang")
        if not cc:
            raise RuntimeError("GCC/Clang not found on PATH")
        tmp = binary.with_name(f"tmp-{os.getpid()}-{time.monotonic_ns()}"+binary.suffix)
        args = [cc,"-O2","-std=c11","-Wall","-Wextra","-Werror","-shared","-Iinclude","src/ns_chassis.c","src/ns_vmc.c"]
        if os.name=="nt":
            args += ["-static-libgcc","-Wl,--export-all-symbols"]
        else:
            args += ["-fPIC","-lm"]
        args += ["-o","../build/"+tmp.name]
        env = os.environ.copy()
        # On this PC another toolchain exports DLLs with the same filenames.
        env["PATH"] = str(Path(shutil.which(cc) or cc).parent) + os.pathsep + env.get("PATH","")
        subprocess.run(args,cwd=src,env=env,check=True)
        if binary.exists():
            tmp.unlink()
        else:
            tmp.replace(binary)
    lib = ct.CDLL(str(binary))
    lib.ns_sizeof.argtypes = [U]
    lib.ns_sizeof.restype = U
    for i,kind in enumerate((Cfg,Input,Output,Ctrl,Node)):
        if lib.ns_sizeof(i)!=ct.sizeof(kind):
            raise RuntimeError(f"ABI mismatch {kind}")
    lib.ns_reset.argtypes=[ct.POINTER(Ctrl),F]
    lib.ns_reset.restype=None
    lib.ns_step.argtypes=[ct.POINTER(Ctrl),ct.POINTER(Cfg),ct.POINTER(Input),ct.POINTER(Output)]
    lib.ns_step.restype=None
    lib.ns_check_config.argtypes=[ct.POINTER(Cfg)]
    lib.ns_check_config.restype=ct.c_int
    ptr=ct.POINTER(F)
    lib.ns_vmc_state.argtypes=[ct.POINTER(Cfg),ptr,ptr,ct.POINTER(Leg)]
    lib.ns_vmc_torque.argtypes=[ct.POINTER(Leg),F,F,ptr]
    lib.ns_vmc_force.argtypes=[ct.POINTER(Leg),ptr,ptr,ptr]
    return lib


def fill_config(table,vmc=False,transfer=False):
    s=CONFIG["simulation"]
    limits=s["diagnostic_limits"]
    cfg=Cfg(table["period_s"], RADIUS, TRACK, s["joint_output_limit_nm"],
            s["wheel_output_limit_nm"]*s["wheel_extra_reduction"]*s["wheel_efficiency"],
            s["speed_limit_mps"],s["yaw_limit_rps"],s["height_rate_mps"],
            limits["stop_v"],limits["start_v"],limits["tilt_rad"],limits["temperature_c"],
            limits["joint_rate_radps"],limits["wheel_rate_radps"],
            limits["tracking_error_m"],limits["tracking_timeout_s"])
    if vmc:
        extra=s["axial_vmc"]
        cfg.vmc_stiffness=extra["stiffness_npm"]
        cfg.vmc_damping=extra["damping_ns_per_m"]
        cfg.vmc_force_limit=extra["force_limit_n"]
    if transfer:
        cfg.turn_fraction=s["turn_transfer"]["fraction"]
        cfg.turn_limit_n=s["turn_transfer"]["limit_n"]
    if len(table['points'])!=len(cfg.nodes):
        raise ValueError("C schedule must have seven nodes")
    for p,n in zip(table["points"],cfg.nodes):
        n.length,n.angle,n.delta = p["length_m"],p["angle_rad"],p["hip_delta_rad"]
        n.mass_height=p["mass_height_kgm"]
        n.carrier_slope,n.length_slope,n.angle_slope = p["carrier_per_delta"],p["length_per_delta"],p["angle_per_delta"]
        n.ground_q[:],n.bench_q[:] = p["hip_q_rad"],p["bench_hip_rad"]
        n.ground_ff[:],n.bench_ff[:] = p["support_nm"],p["bench_nm"]
        for row,values in zip(n.gain,p["K"]):
            row[:] = values
    return cfg


class Controller:
    def __init__(self, table, length, vmc=False,transfer=False):
        self.lib=build_core()
        self.cfg=fill_config(table,vmc,transfer)
        if not self.lib.ns_check_config(ct.byref(self.cfg)):
            raise ValueError("C configuration rejected")
        self.state,self.input,self.output=Ctrl(),Input(),Output()
        self.lib.ns_reset(ct.byref(self.state),length)
        self.input.dt=self.cfg.dt
        self.input.length_cmd=length
        self.input.fresh_imu=self.input.fresh_rc=self.input.safety_ok=1
        self.input.feedback_mask=63
        self.input.voltage=24.
        self.input.peak_temperature=25.
        self._args=tuple(ct.byref(o) for o in (self.state,self.cfg,self.input,self.output))

    def step(self):
        self.lib.ns_step(*self._args)
        return self.output

    def virtual_work(self,side,torque):
        pair=F*2
        a=Leg()
        i=side*2
        if not self.lib.ns_vmc_state(ct.byref(self.cfg),pair(*self.input.hip_q[i:i+2]),
                    pair(*self.input.hip_rate[i:i+2]),ct.byref(a)):
            return None,None,None
        f,m=F(),F()
        if not self.lib.ns_vmc_force(ct.byref(a),pair(*torque),ct.byref(f),ct.byref(m)):
            return None,None,None
        return f.value,m.value,a.angle
