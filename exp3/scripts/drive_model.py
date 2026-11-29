#!/usr/bin/env python3
"""实验三：用 gz 设置/移动/删除/生成 Gazebo 模型（藏红方块、小车进出视野、相对机器狗放置）。

用法:
  drive_model.py ground_red_cube --x -8 --y 8                    # 绝对坐标放置（teleport）
  drive_model.py simple_cart_target --fwd 1.5 --left 0.5         # 相对机器狗（go2）放置
  drive_model.py simple_cart_target --fwd 1.5 --left0 -1 --left1 1 --speed 0.2 --duration 30
  drive_model.py simple_cart_target --delete                     # 删除模型（彻底离开画面）
  drive_model.py simple_cart_target --spawn --fwd 2.0            # 在狗前方 2m 生成小车
  drive_model.py go2 --print-pose                                # 打印位姿（调试）

注意：带 planar-move 插件的动态模型（小车）teleport 会被插件复原，用 --delete/--spawn。
默认 z：ground_red_cube=0.08，simple_cart_target=0.06，其他模型=0.5。
"""
import argparse
import math
import os
import re
import subprocess
import time

POSE_POS_RE = re.compile(
    r"pose\s*\{\s*position\s*\{\s*x:\s*([-\d.eE+]+)\s*y:\s*([-\d.eE+]+)\s*z:\s*([-\d.eE+]+)"
)
POSE_ORI_RE = re.compile(
    r"orientation\s*\{\s*x:\s*([-\d.eE+]+)\s*y:\s*([-\d.eE+]+)\s*z:\s*([-\d.eE+]+)\s*w:\s*([-\d.eE+]+)"
)
DEFAULT_Z = {"ground_red_cube": 0.08, "simple_cart_target": 0.06}
EXP_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SPAWN_SDF = {
    "simple_cart_target": os.path.join(
        EXP_ROOT,
        "intelligent_robot/ros2_ws/src/go2_vision_perception/models/simple_cart/model.sdf",
    ),
}


def get_pose(model):
    """从 gz model -i（proto 文本）读位姿，返回 (x, y, z, yaw) 或 None。"""
    try:
        out = subprocess.run(
            ["gz", "model", "-m", model, "-i"],
            capture_output=True,
            text=True,
            timeout=3.0,
        ).stdout
    except Exception:
        return None
    pos = POSE_POS_RE.search(out)
    ori = POSE_ORI_RE.search(out)
    if not pos or not ori:
        return None
    x, y, z = (float(v) for v in pos.groups())
    qx, qy, qz, qw = (float(v) for v in ori.groups())
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return x, y, z, yaw


def set_pose(model, x, y, z, yaw=None):
    cmd = ["gz", "model", "-m", model, "-x", f"{x:.4f}", "-y", f"{y:.4f}", "-z", f"{z:.4f}"]
    if yaw is not None:
        cmd += ["-Y", f"{yaw:.4f}"]
    subprocess.run(cmd, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def delete_model(model):
    """通过 /delete_entity 删除模型。"""
    import rclpy
    from gazebo_msgs.srv import DeleteEntity

    rclpy.init()
    node = rclpy.create_node("exp3_drive_model")
    try:
        client = node.create_client(DeleteEntity, "/delete_entity")
        if not client.wait_for_service(timeout_sec=10.0):
            raise SystemExit("/delete_entity 服务不可用")
        request = DeleteEntity.Request()
        request.name = model
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=20.0)
        result = future.result()
        if result is None or not result.success:
            raise SystemExit(f"删除失败: {getattr(result, 'status_message', '超时')}")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def spawn_model(model, x, y, z, yaw=None):
    """通过 /spawn_entity 生成模型（gz 命令行的 -x/-y 对 -f 不生效，必须走服务）。"""
    path = SPAWN_SDF.get(model)
    if path is None:
        raise SystemExit(f"没有 {model} 的 SDF 路径记录，无法 --spawn")
    with open(path) as handle:
        xml = handle.read()

    import rclpy
    from gazebo_msgs.srv import SpawnEntity
    from geometry_msgs.msg import Point, Pose, Quaternion

    yaw = 0.0 if yaw is None else yaw
    rclpy.init()
    node = rclpy.create_node("exp3_drive_model")
    try:
        client = node.create_client(SpawnEntity, "/spawn_entity")
        if not client.wait_for_service(timeout_sec=10.0):
            raise SystemExit("/spawn_entity 服务不可用")
        request = SpawnEntity.Request()
        request.name = model
        request.xml = xml
        request.reference_frame = "world"
        request.initial_pose = Pose()
        request.initial_pose.position = Point(x=float(x), y=float(y), z=float(z))
        request.initial_pose.orientation = Quaternion(
            x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)
        )
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=20.0)
        result = future.result()
        if result is None or not result.success:
            raise SystemExit(f"生成失败: {getattr(result, 'status_message', '超时')}")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model", help="Gazebo 模型名（如 ground_red_cube / simple_cart_target）")
    parser.add_argument("--x", type=float)
    parser.add_argument("--y", type=float)
    parser.add_argument("--z", type=float)
    parser.add_argument("--yaw", type=float)
    parser.add_argument("--fwd", type=float, help="相对机器狗：前方距离（米）")
    parser.add_argument("--left", type=float, help="相对机器狗：左侧偏移（米）")
    parser.add_argument("--left0", type=float, help="相对往返：左侧起点（米）")
    parser.add_argument("--left1", type=float, help="相对往返：左侧终点（米）")
    parser.add_argument("--speed", type=float, default=0.2, help="往返移动速度（m/s）")
    parser.add_argument("--duration", type=float, default=30.0, help="往返移动时长（秒）")
    parser.add_argument("--rate", type=float, default=10.0, help="位姿刷新频率（Hz）")
    parser.add_argument("--dog-model", default="go2", help="机器狗模型名（默认 go2）")
    parser.add_argument("--print-pose", action="store_true", help="打印指定模型位姿后退出")
    parser.add_argument("--spawn", action="store_true", help="生成模型（而非 teleport）")
    parser.add_argument("--delete", action="store_true", help="删除模型（彻底离开画面）")
    args = parser.parse_args()

    if args.print_pose:
        pose = get_pose(args.model)
        if pose is None:
            raise SystemExit(f"读不到模型 {args.model} 的位姿（Gazebo 未运行或名字不对？）")
        print(f"{args.model}: x={pose[0]:.3f} y={pose[1]:.3f} z={pose[2]:.3f} yaw={pose[3]:.3f}")
        return

    if args.delete:
        delete_model(args.model)
        print(f"{args.model} 已删除")
        return

    dog = get_pose(args.dog_model)
    if dog is None:
        raise SystemExit(f"读不到模型 {args.dog_model} 的位姿（Gazebo 未运行或名字不对？）")

    default_z = DEFAULT_Z.get(args.model, 0.5)
    z = args.z if args.z is not None else default_z
    apply_pose = spawn_model if args.spawn else set_pose

    if args.fwd is not None and args.left0 is not None and args.left1 is not None:
        span = abs(args.left1 - args.left0)
        period = 2 * span / args.speed if args.speed > 0 else 1.0
        dt = 1.0 / args.rate
        t0 = time.time()
        while time.time() - t0 < args.duration:
            t = time.time() - t0
            phase = (t % period) / period
            tri = 2 * phase if phase < 0.5 else 2 * (1 - phase)
            left = args.left0 + (args.left1 - args.left0) * tri
            x = dog[0] + args.fwd * math.cos(dog[3]) - left * math.sin(dog[3])
            y = dog[1] + args.fwd * math.sin(dog[3]) + left * math.cos(dog[3])
            apply_pose(args.model, x, y, z)
            time.sleep(dt)
        print(f"{args.model} 相对往返完成: fwd={args.fwd} left {args.left0} <-> {args.left1}")
        return

    if args.fwd is not None:
        left = args.left if args.left is not None else 0.0
        x = dog[0] + args.fwd * math.cos(dog[3]) - left * math.sin(dog[3])
        y = dog[1] + args.fwd * math.sin(dog[3]) + left * math.cos(dog[3])
        apply_pose(args.model, x, y, z, yaw=args.yaw if args.yaw is not None else dog[3])
        print(f"{args.model} -> 相对狗({dog[0]:.2f},{dog[1]:.2f},{dog[3]:.2f}) "
              f"前方{args.fwd:.2f}m 左侧{left:.2f}m = 世界({x:.2f},{y:.2f},{z:.2f})")
        return

    if args.x is None or args.y is None:
        raise SystemExit("请给出 --x/--y（绝对放置）、--fwd（相对放置）或 --print-pose")
    apply_pose(args.model, args.x, args.y, z, yaw=args.yaw)
    print(f"{args.model} -> 世界({args.x:.2f},{args.y:.2f},{z:.2f}) yaw={args.yaw}")


if __name__ == "__main__":
    main()
