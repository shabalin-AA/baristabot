#!/usr/bin/env python3
"""Принудительно останавливает процессы предыдущего запуска симуляции.

Чистит по имени исполняемого файла и по строке запуска, поэтому не задевает
оболочку, из которой вызван (в отличие от pkill -f по шаблону).
"""

import os
import signal

TARGETS = {"ros2_control_node", "move_group", "robot_state_publisher"}


def main():
    me = os.getpid()
    killed = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit() or int(entry) == me:
            continue
        try:
            raw = open(f"/proc/{entry}/cmdline", "rb").read()
        except OSError:
            continue
        if not raw:
            continue
        parts = [p.decode(errors="ignore") for p in raw.split(b"\0") if p]
        if not parts:
            continue
        exe = os.path.basename(parts[0])
        cmdline = " ".join(parts)
        is_launch = "launch" in parts and any(
            os.path.basename(p) == "ros2" for p in parts[:3]
        )
        is_spawner = "controller_manager/spawner" in cmdline
        if exe in TARGETS or is_launch or is_spawner:
            try:
                os.kill(int(entry), signal.SIGKILL)
                killed.append(f"{entry}:{exe}")
            except OSError:
                pass
    if killed:
        print("Остановлены процессы:", ", ".join(killed))


if __name__ == "__main__":
    main()
