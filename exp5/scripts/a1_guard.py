#!/usr/bin/env python3
"""Watch an A1 process group and kill it before it can freeze the desktop.

Checks every --interval seconds:
  - total RSS of the process group > --max-rss-gb
  - MemAvailable < --min-avail-gb

On violation sends SIGTERM to the whole process group, then SIGKILL if it is
still alive after a grace period.

Usage:
  a1_guard.py --pgid 12345 --max-rss-gb 10 --min-avail-gb 2
"""
import argparse
import os
import signal
import time


def pgrp_rss_bytes(pgid):
    page = os.sysconf("SC_PAGE_SIZE")
    total = 0
    for name in os.listdir("/proc"):
        if not name.isdigit():
            continue
        try:
            with open(f"/proc/{name}/stat", "r") as f:
                data = f.read()
            rest = data.rsplit(")", 1)[1].split()
            if int(rest[2]) != pgid:
                continue
            total += int(rest[21]) * page
        except (OSError, IndexError, ValueError):
            continue
    return total


def mem_available_bytes():
    with open("/proc/meminfo", "r") as f:
        for line in f:
            if line.startswith("MemAvailable:"):
                return int(line.split()[1]) * 1024
    return 0


def alive(pgid):
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pgid", type=int, required=True)
    parser.add_argument("--max-rss-gb", type=float, default=10.0)
    parser.add_argument("--min-avail-gb", type=float, default=2.0)
    parser.add_argument("--interval", type=float, default=2.0)
    args = parser.parse_args()

    max_rss = int(args.max_rss_gb * 1024 ** 3)
    min_avail = int(args.min_avail_gb * 1024 ** 3)
    pgid = args.pgid

    print(f"[a1_guard] watching pgid={pgid} max_rss={args.max_rss_gb}G "
          f"min_avail={args.min_avail_gb}G", flush=True)

    while alive(pgid):
        rss = pgrp_rss_bytes(pgid)
        avail = mem_available_bytes()
        if rss > max_rss or avail < min_avail:
            print(f"[a1_guard] LIMIT rss={rss / 1024 ** 3:.2f}G "
                  f"avail={avail / 1024 ** 3:.2f}G -> kill -TERM -{pgid}",
                  flush=True)
            try:
                os.killpg(pgid, signal.SIGTERM)
            except ProcessLookupError:
                return 0
            for _ in range(15):
                if not alive(pgid):
                    return 1
                time.sleep(0.2)
            print(f"[a1_guard] still alive -> kill -KILL -{pgid}", flush=True)
            try:
                os.killpg(pgid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            return 1
        time.sleep(args.interval)

    print(f"[a1_guard] pgid={pgid} exited", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
