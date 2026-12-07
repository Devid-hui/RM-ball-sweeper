"""在 ROCK 4D 的 Xfce 桌面点动采球车，供 ToDesk 操作。
默认预演；实车复用已部署的 C26 键盘桥接程序、加速斜坡和通信超时停车。
"""
import argparse
import os
import select
import subprocess
import sys
from contextlib import ExitStack, suppress
from pathlib import Path
from time import monotonic


ROOT = Path(__file__).resolve().parents[1]
STOP = b"0"
JOG_SECONDS = 0.35
PERIOD_MS = 50
# 字节沿用车上的 tools.keyboard_drive，分别对应车体的前、后、左移和右移。
DIRECTIONS = {b"F": ("前进", 0, 1), b"B": ("后退", 2, 1),
              b"L": ("左移", 1, 0), b"R": ("右移", 1, 2)}


def jog_speed(config):
    """点动采用推球速度，并遵守轮速和 C26 已配置的速度上限。"""
    speed = min(config["push_speed_m_s"], config["wheel_radius_m"] * config["max_wheel_rad_s"])
    c26_limit = config.get("c26_drive_speed_m_s")
    return speed if c26_limit is None else min(speed, c26_limit)


class Jog:
    """一次新的鼠标按下只触发一个有截止时间的动作。"""

    def __init__(self):
        self.direction = STOP
        self.deadline = 0.0
        self.held = False

    def press(self, direction, now):
        """返回是否接受一个新的点动，拒绝的事件不向管道写入指令。"""
        if self.held:
            return False
        self.held = True
        if self.command(now) != STOP:
            return False
        self.direction = direction
        self.deadline = now + JOG_SECONDS
        return True

    def release(self):
        """一次点动完成后，还需松开鼠标才能接受下一次按下。"""
        self.held = False

    def command(self, now):
        if now >= self.deadline:
            self.stop()
        return self.direction

    def stop(self):
        self.direction = STOP
        self.deadline = 0.0


def close_bridge(process):
    """先给零速和 EOF，让原桥接程序执行自己的停车与设备关闭。"""
    try:
        if not process.stdin.closed:
            with suppress(OSError):
                os.write(process.stdin.fileno(), STOP)
            process.stdin.close()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
    finally:
        process.stdout.close()


def open_bridge(speed, use_sudo):
    """从已实测的板端部署目录启动桥接，收到串口就绪应答后才接受点动。"""
    deploy = ROOT / "build-keyboard-c26"
    if not (deploy / "tools/keyboard_drive.py").is_file():
        raise RuntimeError(f"找不到已部署的 C26 键盘桥接程序：{deploy}")
    command = [sys.executable, "-u", "-m", "tools.keyboard_drive", "--bridge",
               "--config", str(ROOT / "configs/collector.json"), "--speed", str(speed)]
    if use_sudo:
        # sudo 在操作员自己的终端中验证身份，桥接的输入管道只传方向字节。
        subprocess.run(["sudo", "-v"], check=True)
        command = ["sudo", "-n", "--", *command]
    process = subprocess.Popen(command, cwd=deploy, stdin=subprocess.PIPE,
                               stdout=subprocess.PIPE, bufsize=0)
    try:
        line = bytearray()
        deadline = monotonic() + 5.0
        while b"\n" not in line:
            remaining = deadline - monotonic()
            if remaining <= 0 or not select.select([process.stdout], [], [], remaining)[0]:
                raise TimeoutError("等待底盘零速应答超时")
            chunk = os.read(process.stdout.fileno(), 64)
            if not chunk or len(line) + len(chunk) > 64:
                raise RuntimeError("底盘桥接未就绪，请查看终端里的连接错误")
            line.extend(chunk)
        if line.strip() != b"OPENRF1_READY":
            raise RuntimeError("底盘桥接就绪应答不符")
        os.set_blocking(process.stdin.fileno(), False)
        return process
    except BaseException:
        close_bridge(process)
        raise


def build_panel(root, speed, send=None):
    """显示点动按钮；实车、预演和测试使用相同的输入与截止时间逻辑。"""
    import tkinter as tk
    from tkinter import ttk

    jog = Jog()
    mode = "实车" if send is not None else "预演"
    root.title(f"采球车点动 · {mode}")
    root.resizable(False, False)
    area = ttk.Frame(root, padding=14)
    area.pack()
    ttk.Label(area, text=f"{mode}   ·   {speed:g} m/s   ·   每次 {JOG_SECONDS:g} 秒").pack()
    pad = ttk.Frame(area, padding=(0, 10))
    pad.pack()
    status = tk.StringVar(root, value="停车")
    fault = False
    heartbeat_id = focus_id = None

    def emit():
        nonlocal fault
        if fault:
            return
        direction = jog.command(monotonic())
        try:
            if send is not None:
                send(direction)
        except OSError as error:
            fault = True
            jog.stop()
            for button in pad.winfo_children():
                button.state(["disabled"])
            status.set(f"底盘连接中断：{error}")
            return
        status.set("停车" if direction == STOP else DIRECTIONS[direction][0])

    def heartbeat():
        nonlocal heartbeat_id
        heartbeat_id = None
        emit()
        if not fault:
            heartbeat_id = root.after(PERIOD_MS, heartbeat)

    def press(direction):
        if not fault and jog.press(direction, monotonic()):
            emit()

    def release(_event):
        jog.release()

    def halt(_event=None):
        jog.stop()
        emit()

    def close():
        halt()
        root.destroy()

    def stop_if_unfocused():
        nonlocal focus_id
        focus_id = None
        if root.focus_displayof() is None:
            halt()

    def focus_out(_event):
        nonlocal focus_id
        if focus_id is None:
            focus_id = root.after_idle(stop_if_unfocused)

    def on_destroy(event):
        if event.widget is root:
            for callback in (heartbeat_id, focus_id):
                if callback is not None:
                    root.after_cancel(callback)

    for direction, (label, row, column) in DIRECTIONS.items():
        button = ttk.Button(pad, text=label, width=9, takefocus=False)
        button.grid(row=row, column=column, padx=3, pady=3, ipady=4)
        button.bind("<ButtonPress-1>", lambda _, code=direction: press(code))
    stop = ttk.Button(pad, text="停车", width=9, command=halt)
    stop.grid(row=1, column=1, padx=3, pady=3, ipady=4)
    stop.bind("<ButtonPress-1>", halt)
    root.bind("<ButtonRelease-1>", release)
    root.bind("<space>", halt)
    root.bind("<Escape>", halt)
    root.bind("<FocusOut>", focus_out)
    root.bind("<Unmap>", lambda event: halt() if event.widget is root else None)
    root.bind("<Destroy>", on_destroy)
    root.protocol("WM_DELETE_WINDOW", close)
    ttk.Label(area, textvariable=status).pack()
    ttk.Label(area, text="鼠标单击方向按钮，空格或 Esc 停车。").pack(pady=(4, 0))
    heartbeat()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drive", action="store_true", help="连接真实 C26 底盘，默认预演")
    parser.add_argument("--sudo", action="store_true", help="在终端授权桥接程序访问 CH340")
    args = parser.parse_args()
    if args.sudo and not args.drive:
        parser.error("--sudo 只用于实车桥接")
    if args.drive and sys.platform != "linux":
        parser.error("实车模式请在 ROCK 4D 桌面运行")

    import tkinter as tk
    from tasks.ball_collect.run import load_config

    try:
        config = load_config(ROOT / "configs/collector.json", args.drive, "c26")
        speed = jog_speed(config)
        root = tk.Tk()
        with ExitStack() as stack:
            writer = None
            if args.drive:
                process = open_bridge(speed, args.sudo)
                stack.callback(close_bridge, process)

                def writer(direction):
                    try:
                        os.write(process.stdin.fileno(), direction)
                    except OSError:
                        process.stdin.close()
                        raise

            build_panel(root, speed, writer)
            root.mainloop()
    except (ImportError, OSError, RuntimeError, ValueError, subprocess.SubprocessError, tk.TclError) as error:
        parser.exit(1, f"点动面板启动失败：{error}\n")


if __name__ == "__main__":
    main()
