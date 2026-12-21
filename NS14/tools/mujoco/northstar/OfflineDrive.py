"""离线运行驾驶台的完整物理循环，按仿真步长发指令和采样。"""
from unittest.mock import patch


def run_physics(sim, before_step, after_step=None):
    """每轮先调用 before_step(sim)，返回 False 结束。每个实际物理步后可采样。"""
    stop_event = sim.stop_event
    step_physics = sim._step_physics

    class OfflineStop:
        def is_set(self):
            if stop_event.is_set():
                return True
            keep_running = before_step(sim)
            return keep_running is not None and not keep_running

        def wait(self, timeout):
            # 实时驾驶需要等墙钟；离线验收按同样的 1 ms 物理步长连续运行。
            return stop_event.is_set()

    def step_and_observe():
        step_physics()
        if after_step is not None:
            after_step(sim)

    with patch.object(sim, "stop_event", OfflineStop()), patch.object(sim, "_step_physics", step_and_observe):
        try:
            sim.physics()
        finally:
            # physics 在其 finally 中销毁本次控制器；下个独立用例会新建。
            sim.handle = None
