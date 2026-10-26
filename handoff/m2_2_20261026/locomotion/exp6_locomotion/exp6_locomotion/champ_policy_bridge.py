#!/usr/bin/env python3
"""Map CHAMP's JointTrajectory to the exp6 PolicyPdController target order.

The PD controller consumes the first 12 joints of the policy contract, in
contract order (FR, FL, RR, RL).  CHAMP publishes FL, FR, RL, RR; this bridge
maps by joint name so both orders are explicit.
"""

from __future__ import annotations

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory


class ChampPolicyBridge(Node):
    def __init__(self) -> None:
        super().__init__("champ_policy_bridge")
        self.declare_parameter("trajectory_topic", "champ/joint_trajectory")
        self.declare_parameter("target_topic", "policy_targets")
        self.declare_parameter(
            "contract_path",
            get_package_share_directory("go2_piper_wbc")
            + "/config/policy_contract_champ.yaml")
        contract_path = str(self.get_parameter("contract_path").value)
        contract = yaml.safe_load(open(contract_path, encoding="utf-8"))
        self.names = [str(v) for v in contract["policy_joint_names"][:12]]
        if len(self.names) != 12:
            raise RuntimeError(f"expected 12 leg joints, got {len(self.names)}")
        self.pub = self.create_publisher(
            Float64MultiArray,
            str(self.get_parameter("target_topic").value), 10)
        self.create_subscription(
            JointTrajectory,
            str(self.get_parameter("trajectory_topic").value),
            self._trajectory_cb, 10)
        self.get_logger().info(
            "CHAMP->policy bridge; order=" + ", ".join(self.names))

    def _trajectory_cb(self, msg: JointTrajectory) -> None:
        if not msg.points or not msg.joint_names:
            return
        positions = msg.points[0].positions
        if len(positions) < len(msg.joint_names):
            return
        by_name = dict(zip(msg.joint_names, positions))
        try:
            values = [float(by_name[name]) for name in self.names]
        except KeyError:
            return
        out = Float64MultiArray()
        out.data = values
        self.pub.publish(out)


def main() -> int:
    rclpy.init()
    node = ChampPolicyBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
