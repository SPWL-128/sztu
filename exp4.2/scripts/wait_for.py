#!/usr/bin/env python3
"""Wait until a topic condition is met (bool/float/string/path)."""
import argparse
import sys
import time

import rclpy
from nav_msgs.msg import Path
from std_msgs.msg import Bool, Float32, String

TYPES = {
    "bool": (Bool, "data"),
    "float": (Float32, "data"),
    "string": (String, "data"),
    "path": (Path, "poses"),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", required=True)
    ap.add_argument("--type", default="bool", choices=sorted(TYPES))
    ap.add_argument("--bool", dest="bool_value", type=lambda v: v.lower() in ("1", "true", "yes"),
                    default=True)
    ap.add_argument("--min-float", type=float, default=None)
    ap.add_argument("--substring", default=None)
    ap.add_argument("--min-count", type=int, default=1)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--qos", default="default", choices=["default", "transient_local", "sensor"])
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("exp4_wait_for")
    if args.qos == "transient_local":
        qos = rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
    elif args.qos == "sensor":
        qos = rclpy.qos.qos_profile_sensor_data
    else:
        qos = 10
    msg_type, field = TYPES[args.type]
    state = {"ok": False, "last": None}

    def cb(msg):
        value = getattr(msg, field)
        state["last"] = value
        if args.type == "bool":
            state["ok"] = bool(value) == args.bool_value
        elif args.type == "float":
            state["ok"] = args.min_float is None or float(value) >= args.min_float
        elif args.type == "string":
            state["ok"] = args.substring is None or args.substring in str(value)
        else:
            state["ok"] = len(value) >= args.min_count

    node.create_subscription(msg_type, args.topic, cb, qos)
    end = time.time() + args.timeout
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        if state["ok"]:
            print(f"[wait_for] {args.topic} condition met: {state['last']}")
            node.destroy_node()
            rclpy.shutdown()
            return 0
    print(f"[wait_for] timeout on {args.topic}; last={state['last']}", file=sys.stderr)
    node.destroy_node()
    rclpy.shutdown()
    return 1


if __name__ == "__main__":
    sys.exit(main())
