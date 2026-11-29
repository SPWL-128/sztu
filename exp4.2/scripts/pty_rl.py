#!/usr/bin/env python3
"""Run a long command under a PTY, tee its output to a log, and send keys
when expected log lines appear.

The Unitree controller only switches modes from stdin ('2' fixed stand,
'6' RL, '4' trot), so an automated run needs a real PTY instead of a pipe.

Example:
  python3 scripts/pty_rl.py --log logs/sim.log \
    --cmd "bash robot_ws/scripts/run_cpu.sh Building true stair hybrid" \
    --send-after "RL policy loaded" 6 --send-after-delay 3
"""
import argparse
import fcntl
import os
import pty
import re
import select
import signal
import struct
import subprocess
import sys
import termios
import time

KEYMAP = {
    "space": b" ",
    "enter": b"\n",
    "ctrl-c": b"\x03",
}


def encode_key(value: str) -> bytes:
    return KEYMAP.get(value.lower(), value.encode())


class PtyRunner:
    def __init__(self, args):
        self.args = args
        self.pending = []
        for pattern, key, matched_at in args.send_after:
            self.pending.append({
                "pattern": re.compile(pattern),
                "key": encode_key(key),
                "at": matched_at,
                "matched_at": None,
                "sent": False,
            })
        self.tail = ""

    def run(self) -> int:
        log = open(self.args.log, "ab", buffering=0)
        log.write(f"\n===== {time.strftime('%F %T')} {self.args.cmd}\n".encode())
        master, slave = pty.openpty()
        try:
            fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 40, 160, 0, 0))
        except OSError:
            pass
        env = os.environ.copy()
        env.setdefault("PYTHONUNBUFFERED", "1")
        env.setdefault("TERM", "xterm-256color")
        proc = subprocess.Popen(
            ["bash", "-lc", self.args.cmd],
            stdin=slave, stdout=slave, stderr=slave,
            cwd=self.args.cwd, env=env, start_new_session=True, close_fds=True,
        )
        os.close(slave)
        if self.args.pidfile:
            with open(self.args.pidfile, "w") as fh:
                fh.write(str(proc.pid))
        print(f"[pty_rl] pid={proc.pid} log={self.args.log}", flush=True)

        stop = {"sig": None}

        def handle(signum, _frame):
            stop["sig"] = signum

        signal.signal(signal.SIGTERM, handle)
        signal.signal(signal.SIGINT, handle)

        started = time.time()
        try:
            while True:
                if stop["sig"] is not None:
                    self.forward(proc, stop["sig"])
                    stop["sig"] = None
                if self.args.timeout and time.time() - started > self.args.timeout:
                    print("[pty_rl] timeout reached, stopping child", flush=True)
                    self.forward(proc, signal.SIGINT)
                    break
                ready, _, _ = select.select([master], [], [], 0.2)
                if ready:
                    try:
                        data = os.read(master, 65536)
                    except OSError:
                        data = b""
                    if not data:
                        if proc.poll() is not None:
                            break
                        continue
                    log.write(data)
                    text = data.decode("utf-8", "replace")
                    sys.stdout.write(text)
                    sys.stdout.flush()
                    self.tail = (self.tail + text)[-131072:]
                elif proc.poll() is not None:
                    break
                self.check_triggers(master)
        finally:
            for trigger in self.pending:
                if trigger["key"] and not trigger["sent"]:
                    pass
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.forward(proc, signal.SIGKILL)
            os.close(master)
            log.write(f"\n===== exit={proc.returncode}\n".encode())
            log.close()
            if self.args.pidfile and os.path.exists(self.args.pidfile):
                os.unlink(self.args.pidfile)
        return proc.returncode or 0

    def check_triggers(self, master):
        now = time.time()
        for trigger in self.pending:
            if trigger["sent"]:
                continue
            if trigger["pattern"].search(self.tail):
                if trigger["matched_at"] is None:
                    trigger["matched_at"] = now
                if now < trigger["matched_at"] + self.args.send_delay:
                    continue
                os.write(master, trigger["key"])
                trigger["sent"] = True
                print(f"\n[pty_rl] sent {trigger['key']!r} after {trigger['pattern'].pattern}", flush=True)

    @staticmethod
    def forward(proc, signum):
        try:
            os.killpg(proc.pid, signum)
            print(f"[pty_rl] forwarded signal {signum} to {proc.pid}", flush=True)
        except ProcessLookupError:
            pass


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cmd", required=True)
    ap.add_argument("--log", required=True)
    ap.add_argument("--cwd", default=None)
    ap.add_argument("--pidfile", default=None)
    ap.add_argument("--timeout", type=float, default=0.0)
    ap.add_argument("--send-after", nargs=2, action="append", default=[],
                    metavar=("PATTERN", "KEY"))
    ap.add_argument("--send-delay", type=float, default=0.0,
                    help="seconds to wait after a pattern matches before sending its key")
    args = ap.parse_args()
    args.send_after = [(pattern, key, 0.0) for pattern, key in args.send_after]
    return PtyRunner(args).run()


if __name__ == "__main__":
    sys.exit(main())
