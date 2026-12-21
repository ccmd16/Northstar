"""One definition of the manual-free inputs for offline and browser tests."""
import math

DURATION = {"none":0,"regular":23,"combo":34}

def commands(t,bench):
    v=.25 if 1<=t<4.5 else -.25 if 7<=t<10.5 else 0.
    w=.8 if 13<=t<15 else -.8 if 16.5<=t<18.5 else 0.
    h=.200 if t<1 else .260 if t<6 else .170 if t<12 else .200
    push=8. if 20.0<=t<20.1 else 0.
    if bench:return .5,1.5,h,0.
    return v,w,h,push


def combo(t):
    # Segment end time, speed, yaw, length. No instantaneous goal position changes.
    for end,v,w,h in ((2,0,0,.2),(6,.5,0,.26),(10,.5,1.48,.17),(13,0,0,.2),
                      (17,-.5,0,.17),(21,-.5,-1.48,.26),(24,0,0,.2),
                      (27,0,1.48,.26),(30,0,-1.48,.17),(34,0,0,.2)):
        if t%34<end:return v,w,h
    raise RuntimeError("unreachable")


def inputs(trial,t):
    if trial=="regular":return commands(t,False)
    if trial=="combo":return (*combo(t),0.)
    raise ValueError(trial)


class Trial:
    def __init__(self,kind="none"):
        self.kind=kind
        self.duration=DURATION[kind]
        self.stage="idle" if kind=="none" else "running"
        self.peak_hip=self.peak_wheel=self.peak_pitch=0.
        self.tracking=self.difference=0.
        self.clips=0
        self.elapsed=0.

    def update(self,s):
        self.elapsed=s.counter*s.dt
        self.peak_hip=max(self.peak_hip,*(abs(float(s.cmd[k])) for k in (0,1,3,4)))
        self.peak_wheel=max(self.peak_wheel,abs(float(s.cmd[2])),abs(float(s.cmd[5])))
        self.peak_pitch=max(self.peak_pitch,abs(math.degrees(s.c.input.pitch)))
        self.clips+=int(bool(s.c.output.clipped or s.rpm_clip))

    def sample(self,row):
        l,r=row["length_mm"]
        self.tracking=max(self.tracking,abs(l-row["target_mm"]),abs(r-row["target_mm"]))
        self.difference=max(self.difference,abs(l-r))

    def key(self,settings):
        return (self.kind,settings["profile"],settings["gas"],settings["scenario"],
                settings["compliant"],settings["native"],settings["bench"])

    def metrics(self,settings,run):
        return dict(program=self.kind,trial_phase=self.stage,trial_seconds=self.duration,
                    trial_elapsed=round(self.elapsed,3),trial_tracking_mm=self.tracking,
                    trial_delta_mm=self.difference,trial_hip_nm=self.peak_hip,
                    trial_wheel_nm=self.peak_wheel,trial_pitch_deg=self.peak_pitch,
                    trial_clip_ticks=self.clips,trial_run=run,
                    trial_controller="transfer" if settings["transfer"] else "vmc" if settings["vmc"] else "lqr")
