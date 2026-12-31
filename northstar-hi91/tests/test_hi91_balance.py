"""Pure host tests for angle matching and rejecting unqualified windows."""
from pathlib import Path
from math import cos, pi, sin
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from hi91_balance import align, candidates, samples


def trace(phase="PREVIEW", n=110, sway=False, backwards=True):
    for i in range(n):
        t = 1000 + i*100
        active = phase == "BALANCE"
        theta = i*(2*pi/50)
        sign = -1 if backwards else 1
        amp = (0.5 if sway else 0) if active else 5
        angle = 2.6 + amp*sin(theta)
        rate = amp*2*pi/5*cos(theta)
        speed = round(95*sin(theta)) if sway else 0
        e = i*100 + 3000
        yield (f"[{phase}] p=0.0 dp=0.0 H(tgt/meas/age):" + " -104.0/-103.0/1"*4 +
               " W(preA/outA/rpm): 0.0/0.1/0 0.0/0.1/0 RC(ok:1810/1792/1810) lock=0")
        if active:
            yield f"@S,{e},992,992,0,{speed},0,0,0,0"
            yield f"@V,{e},0,0,0"
            yield f"@J,{e},6,0,0" + ",2000,2000,31,31"*4
            yield "@R,15,0,0"
        row = [t,e,1,round(angle*1000),round(rate*100),0,2415,1,10*i,t-7,t-8,0,0,
               round(sign*(angle-1.3)*1000),0,round(sign*rate*100),0,0,0,0,1000,0,0,0,820*i,0]
        yield "@I," + ",".join(map(str,row))


class BalanceTest(unittest.TestCase):
    def setUp(self):
        self.tilt = list(samples(trace()))
        self.match = align(self.tilt)

    def test_axis(self):
        self.assertEqual(self.match["sign"], -1)
        self.assertEqual(self.match["axis"], "pitch")
        self.assertEqual(self.match["gyro"], "gx")
        self.assertEqual(align(list(samples(trace(backwards=False))))["sign"], 1)
        self.assertEqual(align([self.tilt[0]] * 50), None)
        self.assertEqual(list(candidates(self.tilt, self.match)), [])

    def test_stand(self):
        a = list(samples(trace("BALANCE")))
        r, = candidates(a, self.match)
        self.assertEqual(r["candidate_delta_deg"], 0.185)
        self.assertEqual(r["method"], "stationary")
        for x in a:
            x["speed"] = 28
        self.assertEqual(list(candidates(a, self.match)), [])

    def test_motion(self):
        a = list(samples(trace("BALANCE", 195, True)))
        r, = candidates(a, self.match)
        self.assertEqual(r["method"], "cycle")
        self.assertAlmostEqual(r["hi91_in_chassis_deg"], 2.6, places=2)
        self.assertEqual(list(candidates(a[:95], self.match)), [])

    def test_bad(self):
        for old, new in [(",992,992,", ",992,1200,"), ("@V,", "@Z,"),
                         ("@R,15,", "@R,14,"), (",2415,1,", ",2415,0,"),
                         (",6,0,0,2000,", ",6,1,0,2000,")]:
            frames = list(samples(line.replace(old, new) for line in trace("BALANCE")))
            self.assertEqual(list(candidates(frames, self.match)), [])


if __name__ == "__main__":
    unittest.main()
