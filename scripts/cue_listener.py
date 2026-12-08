#!/usr/bin/env python3
"""通过 SSH 监听 Box 的提示，用 Windows 笔记本的扬声器播放。"""

import argparse
import subprocess
import sys
import threading
import time
import winsound


PATTERNS = {"ready": [(880, 200)], "go": [(1320, 250)] * 3, "leave": [(660, 400)] * 2}


def play(event: str) -> None:
    for frequency, duration_ms in PATTERNS.get(event, []):
        winsound.Beep(frequency, duration_ms)
        time.sleep(0.05)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="user@10.255.250.132", help="Box 的 SSH 地址")
    args = parser.parse_args(argv)
    sys.stdout.reconfigure(encoding="utf-8")
    command = ["ssh", "-o", "ServerAliveInterval=5", args.host, "tail -n0 -F ~/ROBOT/cue_events.log"]
    with subprocess.Popen(command, stdout=subprocess.PIPE, text=True, encoding="utf-8", errors="replace") as proc:
        print(f"正在监听 {args.host}（Ctrl+C 退出）。请在 Box 上运行 cue-test 试听。", flush=True)
        try:
            for line in proc.stdout:
                parts = line.rstrip("\n").split(" ", 2)
                if len(parts) != 3:
                    continue
                timestamp, event, message = parts
                if event in PATTERNS:
                    threading.Thread(target=play, args=(event,), daemon=True).start()
                print(f"Box {timestamp}  >>> {message}", flush=True)
        except KeyboardInterrupt:
            proc.terminate()
            return 0
        return proc.wait()


if __name__ == "__main__":
    sys.exit(main())
