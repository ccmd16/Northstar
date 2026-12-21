"""Deterministic command/physics interleavings. Does not open a port or display."""
import threading
import time
from console import World


def race(stop_during_reset):
    w=World()
    entered=threading.Event()
    release=threading.Event()
    old=w.s.advance
    def delayed(*args):
        # Mimic a web reset arriving while the old, already faulted physics
        # tick is finishing. The old frame must stay in the previous log.
        w.s.fault_overrides={"fresh_rc":0}
        result=old(*args)
        assert result.fault==4
        entered.set()
        assert release.wait(10)
        return result
    w.s.advance=delayed
    w.status()
    thread=threading.Thread(target=w.physics,daemon=True)
    thread.start()
    try:
        assert entered.wait(10)
        assert w.apply({"action":"reset","vmc":True,"transfer":True})["ok"]
        assert w.apply({"action":"drive","v":.2})["busy"]
        if stop_during_reset: assert w.apply({"action":"stop"})["ok"]
        release.set()
        end=time.monotonic()+10
        while True:
            state=w.status()
            if time.monotonic()>end or state["error"]:raise AssertionError(state)
            if state["run"]==2 and state["time_s"]>.06:break
            time.sleep(.005)
        assert state["stopped"]==stop_during_reset and state["mask"]==(0 if stop_during_reset else 63)
        assert state["transfer"] and state["vmc"] and state["native"]
        with w.lock:
            assert w.prior[-1]["first_stop"]["code"]==4 and w.prior[-1]["run"]==1
            assert all(row["run"]==2 and row["mask"]==state["mask"] for row in w.trace)
            if stop_during_reset:assert w.trace[0]["first_stop"]["reason"]=="用户停止"
            else:assert not w.trace[-1]["first_stop"]
        print("overlapping reset", "stop wins" if stop_during_reset else "old fault isolated")
    finally:
        release.set()
        w.done.set()
        thread.join(3)
        assert not thread.is_alive()


if __name__=="__main__":
    race(False)
    race(True)
