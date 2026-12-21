"""用 ARBATOS 原驾驶程序打开北极星车型。"""
import argparse
import json
import os
from pathlib import Path
import sys
from urllib.error import HTTPError, URLError
from urllib.request import urlopen
import webbrowser


def vehicle_at(url):
    try:
        with urlopen(url + "state", timeout=1) as response:
            state = json.load(response)
            return state if isinstance(state, dict) else {}
    except (HTTPError, ValueError, TimeoutError):
        return {}
    except URLError:
        return None


def stop(output, port):
    # 只撤销本仓库启动器创建的运行标记，外部参考车、预览和其他 Python 进程不受影响。
    markers = list(output.glob(f"drive-{port or '*'}-*.running"))
    for marker in markers:
        marker.unlink(missing_ok=True)
    print(f"已通知 {len(markers)} 个北极星仿真正常退出" if markers else "没有正在运行的北极星驾驶实例")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int)
    parser.add_argument("--open", action="store_true")
    parser.add_argument("--stop", action="store_true", help="关闭本项目的北极星仿真，可用 --port 指定一个实例")
    parser.add_argument("--chassis-only", action="store_true", help="加载未装头的 14 千克底盘")
    args = parser.parse_args()
    folder = Path(__file__).resolve().parent
    repo = Path(os.environ.get("ARBATOS_ROOT", folder.parents[2])).resolve()
    output = repo / "local/diagnostics/northstar"
    if args.port is not None and not 1 <= args.port <= 65535:
        parser.error("端口须在 1 至 65535 之间")
    if args.stop:
        return stop(output, args.port)
    port = args.port or (8777 if args.chassis_only else 8776)
    profile = folder / "arbatos_vehicle.json"
    name = json.loads(profile.read_text(encoding="utf-8-sig"))["name"]
    url = f"http://127.0.0.1:{port}/"
    active = vehicle_at(url)
    if active is not None:
        if active.get("vehicle") != name or bool(active.get("chassis_only")) != args.chassis_only:
            raise SystemExit(f"{port} 端口正由另一套程序使用")
        print(url)
        if args.open:
            webbrowser.open(url)
        return 0

    sys.path.insert(0, str(repo / "tools/mujoco/reference"))
    from ViewOwnWbr import main as run_viewer

    output.mkdir(parents=True, exist_ok=True)
    marker = output / f"drive-{port}-{os.getpid()}.running"
    # 两种质量可以同时开，日志和编译产物分目录保存。
    log = output if port == 8776 else output / str(port)
    options = ["--port", str(port), "--terrain", "course",
               "--vehicle-profile", str(profile), "--output", str(log)]
    if args.chassis_only:
        options.append("--chassis-only")
    marker.touch()
    try:
        run_viewer(options, running=marker, open_browser=args.open)
    finally:
        marker.unlink(missing_ok=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
