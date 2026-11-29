#!/usr/bin/env python3
"""Run a command and keep its output bounded on disk.

Writes combined stdout/stderr to --out.  When the file exceeds --max-mb the
current file is rotated to <out>.1 and a new file is started, so the newest
output is always kept and the disk footprint stays around 2 * max-mb.

Usage:
  cap_log.py --out logs/a1_sim.log --max-mb 128 -- ros2 launch ...
"""
import argparse
import os
import signal
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    parser.add_argument("--max-mb", type=float, default=128.0)
    parser.add_argument("cmd", nargs=argparse.REMAINDER)
    args = parser.parse_args()

    cmd = args.cmd
    if cmd and cmd[0] == "--":
        cmd = cmd[1:]
    if not cmd:
        print("cap_log: no command given", file=sys.stderr)
        return 2

    max_bytes = max(1, int(args.max_mb * 1024 * 1024))
    out_path = os.path.abspath(args.out)
    old_path = out_path + ".1"
    prev_path = out_path + ".prev"
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    if os.path.exists(out_path) and os.path.getsize(out_path) > 0:
        os.replace(out_path, prev_path)
    if os.path.exists(old_path):
        os.remove(old_path)

    out = open(out_path, "wb", buffering=0)
    written = 0

    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        bufsize=0,
    )

    def forward(signum, _frame):
        try:
            proc.send_signal(signum)
        except ProcessLookupError:
            pass

    signal.signal(signal.SIGTERM, forward)
    signal.signal(signal.SIGINT, forward)

    try:
        while True:
            chunk = proc.stdout.read(65536)
            if not chunk:
                break
            if written + len(chunk) > max_bytes:
                out.close()
                os.replace(out_path, old_path)
                out = open(out_path, "ab", buffering=0)
                written = 0
            out.write(chunk)
            written += len(chunk)
    finally:
        out.close()
        try:
            proc.stdout.close()
        except Exception:
            pass
        rc = proc.wait()

    return 0 if rc is None else rc


if __name__ == "__main__":
    raise SystemExit(main())
