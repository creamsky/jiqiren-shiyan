#!/usr/bin/python3
import json
import signal
import socket
import subprocess
import sys
import time
import uuid
from pathlib import Path


def receive(stream, predicate):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        line = stream.readline()
        if not line:
            raise OSError("控制连接已关闭")
        state = json.loads(line)
        if "stage" in state and predicate(state):
            return state
    raise OSError("等待车端反馈超时")


def stopped(state):
    return (state.get("feedback_fresh") and
            all(abs(state[k]) < 0.02 for k in ("feedback_v", "feedback_w", "v", "w")))


def main():
    action = sys.argv[1:]
    if action not in ([], ["status"], ["stop"]):
        sys.exit("用法：maze-local.py [status|stop]")
    if not action:
        print("正在准备迷宫。请保持车辆静止。", flush=True)
        subprocess.run(["bash", "/home/nvidia/lab26/select_experiment.sh", "lab2", "--roam"], check=True)
    with socket.create_connection(("127.0.0.1", 8766), timeout=4) as sock:
        with sock.makefile("rb") as stream:
            if action == ["stop"]:
                sock.sendall(b"stop\n")
                receive(stream, lambda s: s["paused"] and stopped(s))
                print("车端已确认停车。")
                return
            state = receive(stream, lambda s: True)
            print("控制器 {}，底盘模式 {}，反馈速度 {} m/s、{} rad/s".format(
                state["stage"], state["chassis_mode"], state["feedback_v"], state["feedback_w"]))
            if action:
                return
            if input("场地清空，切到网络/CAN 档。输入 y 并回车发车：").strip().lower() != "y":
                return
            # Reconnect for a fresh status after the operator prompt.
    with socket.create_connection(("127.0.0.1", 8766), timeout=4) as sock:
        with sock.makefile("rb") as stream:
            state = receive(stream, lambda s: True)
            if not (state["stage"] in ("WAITING", "DONE", "FAULT") and stopped(state)
                    and state.get("gap_roam") and state.get("sensors_ready")
                    and state.get("manual_ready") and state.get("control_permitted")):
                sys.exit("未达到启动条件。检查遥控档位、定位、雷达和底盘反馈后重试。")
            task = str(uuid.uuid4())
            extension = json.loads(Path(__file__).with_name("calibration.json").read_text())["baseExtensionM"]
            try:
                sock.sendall(("heartbeat\nonboard {} startroam {}\n".format(task, extension)).encode())
                receive(stream, lambda s: s.get("onboard_id") == task and s.get("roaming"))
                print("迷宫任务已接收。到出口按回车停车。", flush=True)
                input()
            finally:
                sock.sendall(b"stop\n")
                # Discard buffered pre-stop telemetry until the stop reason is echoed.
                receive(stream, lambda s: s.get("reason") == "Operator stop" and s["paused"] and stopped(s))
                print("车端已确认停车。", flush=True)


if __name__ == "__main__":
    def interrupt(*_):
        raise KeyboardInterrupt

    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupt)
    try:
        main()
    except (OSError, ValueError, EOFError, KeyboardInterrupt, subprocess.CalledProcessError) as error:
        sys.exit("操作中断。若车辆仍在运动，请用遥控器接管或急停。{}".format(error))
