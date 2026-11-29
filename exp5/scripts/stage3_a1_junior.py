#!/usr/bin/env python3
"""Run A1 junior_ctrl in a pty and inject the mode keys.

The A1 `KeyBoard` uses termios on stdin, so a plain pipe is unreliable.
This wrapper gives it a pty, sends '2' (fixed stand) and optionally '6'
(RL stair policy), and forwards all controller output to stdout.
"""
import argparse
import os
import pty
import select
import sys
import time

REPO = "/home/spwl/week3/exp5/reference/3D-Nav-ROS2"
EXE = REPO + "/install/unitree_guide/lib/unitree_guide/junior_ctrl"


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--stand-at", type=float, default=8.0,
                        help="seconds after start to send '2' (0 disables)")
    parser.add_argument("--rl-at", type=float, default=30.0,
                        help="seconds after start to send '6' (0 disables)")
    parser.add_argument("--no-rl", action="store_true",
                        help="only send '2', never enter RL")
    return parser.parse_args()


def main():
    args = parse_args()
    if not os.path.isfile(EXE):
        print(f"junior_ctrl not found: {EXE}", file=sys.stderr)
        return 1

    pid, fd = pty.fork()
    if pid == 0:
        os.chdir(REPO)
        os.execv(EXE, [EXE])

    start = time.monotonic()
    last_2 = 0.0
    last_6 = 0.0
    while True:
        now = time.monotonic()
        elapsed = now - start
        if (args.stand_at > 0 and args.stand_at <= elapsed < args.stand_at + 5.0
                and now - last_2 > 1.0):
            try:
                os.write(fd, b"2")
            except OSError:
                break
            last_2 = now
        if (not args.no_rl and args.rl_at > 0 and elapsed >= args.rl_at
                and now - last_6 > 1.0):
            try:
                os.write(fd, b"6")
            except OSError:
                break
            last_6 = now

        r, _, _ = select.select([fd], [], [], 0.1)
        if r:
            try:
                data = os.read(fd, 4096)
            except OSError:
                break
            if not data:
                break
            sys.stdout.buffer.write(data)
            sys.stdout.buffer.flush()

    try:
        os.waitpid(pid, 0)
    except ChildProcessError:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
