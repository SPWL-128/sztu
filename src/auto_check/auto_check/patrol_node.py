#!/usr/bin/env python3
import rclpy
import time
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf2_ros import TransformListener, Buffer
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from rclpy.duration import Duration

class AutoPatrolNode(BasicNavigator):
    def __init__(self, node_name='auto_patrol_node'):
        super().__init__(node_name)

        self.declare_parameter('initial_point', [0.0, 0.0, 0.0])
        self.declare_parameter('target_points', [
            -1.0, -2.0, 0.0,
            1.0, 2.0, 3.14,
            -4.5, 1.5, 1.57,
            -8.0, -4.0, 1.57,
            1.0, -4.0, 3.14,
        ])
        self.declare_parameter('nav_timeout', 60.0)
        self.declare_parameter('nav_goal_timeout', 120.0)

        self.initial_point_ = self.get_parameter('initial_point').value
        self.target_points_ = self.get_parameter('target_points').value
        self.nav_timeout = self.get_parameter('nav_timeout').value
        self.nav_goal_timeout = self.get_parameter('nav_goal_timeout').value

        self.buffer_ = Buffer()
        self.listener_ = TransformListener(self.buffer_, self)

        self.get_logger().info("自动巡逻节点已初始化")

    def get_pose_by_xyyaw(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        rotation_quat = quaternion_from_euler(0, 0, yaw)
        pose.pose.orientation.x = rotation_quat[0]
        pose.pose.orientation.y = rotation_quat[1]
        pose.pose.orientation.z = rotation_quat[2]
        pose.pose.orientation.w = rotation_quat[3]
        return pose

    def _wait_for_action_server(self, action_name, timeout=30.0):
        """等待 action server 可用，替代 waitUntilNav2Active 的阻塞部分"""
        self.get_logger().info(f"等待 action server '{action_name}' ...")
        start = time.time()
        while rclpy.ok() and (time.time() - start) < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.nav_to_pose_client.server_is_ready():
                self.get_logger().info(f"action server '{action_name}' 已就绪")
                return True
            if int(time.time() - start) % 5 == 0:
                self.get_logger().info(f"仍在等待导航系统... ({int(time.time() - start)}s)")
        self.get_logger().warn(f"action server '{action_name}' 等待超时")
        return False

    def init_robot_pose(self):
        self.get_logger().info("等待导航系统就绪 (绕过 waitUntilNav2Active 的阻塞)...")

        if not self._wait_for_action_server('navigate_to_pose', timeout=self.nav_timeout):
            self.get_logger().warn("导航 action server 未就绪，尝试继续...")

        self.get_logger().info("设置机器人初始位姿...")
        self.initial_point_ = self.get_parameter('initial_point').value
        initial_pose = self.get_pose_by_xyyaw(
            self.initial_point_[0],
            self.initial_point_[1],
            self.initial_point_[2]
        )
        self.setInitialPose(initial_pose)

        self.get_logger().info("等待 AMCL 完成初始定位 (TF ready)...")
        tf_start = time.time()
        tf_timeout = self.nav_timeout
        while rclpy.ok() and (time.time() - tf_start) < tf_timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                self.buffer_.lookup_transform(
                    'map', 'base_footprint',
                    rclpy.time.Time(seconds=0),
                    rclpy.time.Duration(seconds=0.5)
                )
                self.get_logger().info("机器人位姿初始化完成，TF已就绪")
                return True
            except Exception:
                pass
            if int(time.time() - tf_start) % 10 == 0 and time.time() - tf_start > 1:
                self.get_logger().info(f"等待 TF (map->base_footprint)... ({int(time.time() - tf_start)}s)")
        self.get_logger().warn("TF 等待超时，尝试继续巡逻...")
        return True

    def get_target_points(self):
        points = []
        self.target_points_ = self.get_parameter('target_points').value
        point_count = len(self.target_points_) // 3
        for index in range(point_count):
            x = self.target_points_[index * 3]
            y = self.target_points_[index * 3 + 1]
            yaw = self.target_points_[index * 3 + 2]
            points.append([x, y, yaw])
            self.get_logger().info(f'获取到目标点 {index + 1}: (x={x:.2f}, y={y:.2f}, yaw={yaw:.2f})')
        return points

    def nav_to_pose(self, target_pose):
        self.get_logger().info(f"开始导航到目标点: "
                               f"x={target_pose.pose.position.x:.2f}, "
                               f"y={target_pose.pose.position.y:.2f}")

        self.goToPose(target_pose)

        start = time.time()
        last_feedback_time = start
        timeout = self.nav_goal_timeout

        while not self.isTaskComplete():
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.time()
            if now - last_feedback_time > 5.0:
                feedback = self.getFeedback()
                if feedback:
                    try:
                        remaining_time = Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9
                        self.get_logger().info(f'预计 {remaining_time:.1f} 秒后到达目标点')
                    except Exception:
                        self.get_logger().info(f'导航中... (已运行 {now - start:.0f}s)')
                last_feedback_time = now

            if now - start > timeout:
                self.get_logger().error(f'导航超时 ({timeout}s)，取消本次导航')
                self.cancelTask()
                return

        result = self.getResult()
        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('✅ 导航成功到达目标点')
        elif result == TaskResult.CANCELED:
            self.get_logger().warn('⚠️ 导航被取消')
        elif result == TaskResult.FAILED:
            self.get_logger().error('❌ 导航失败')
        else:
            self.get_logger().error('❓ 导航返回无效状态')

    def get_current_pose(self):
        try:
            tf = self.buffer_.lookup_transform(
                'map', 'base_footprint',
                rclpy.time.Time(seconds=0),
                rclpy.time.Duration(seconds=1)
            )
            transform = tf.transform
            rotation_euler = euler_from_quaternion([
                transform.rotation.x,
                transform.rotation.y,
                transform.rotation.z,
                transform.rotation.w
            ])
            self.get_logger().info(
                f'当前位姿 - 位置: (x={transform.translation.x:.2f}, y={transform.translation.y:.2f}), '
                f'方向: (yaw={rotation_euler[2]:.2f})'
            )
            return transform
        except Exception as e:
            self.get_logger().warn(f'无法获取坐标变换: {str(e)}')
            return None

def main(args=None):
    import sys
    rclpy.init(args=args)

    patrol = AutoPatrolNode()

    try:
        patrol.get_logger().info("正在初始化机器人位姿...")
        patrol.init_robot_pose()
        patrol.get_logger().info("位置初始化完成")

        patrol.get_logger().info("开始自动巡逻任务...")

        while rclpy.ok():
            target_points = patrol.get_target_points()
            if not target_points:
                patrol.get_logger().error("没有找到目标点，请检查参数配置")
                break

            for i, point in enumerate(target_points):
                if not rclpy.ok():
                    break
                x, y, yaw = point[0], point[1], point[2]
                patrol.get_logger().info(f"准备前往目标点 {i + 1}: (x={x:.2f}, y={y:.2f})")
                target_pose = patrol.get_pose_by_xyyaw(x, y, yaw)
                patrol.nav_to_pose(target_pose)

                patrol.get_logger().info(f"已到达目标点 {i + 1}，暂停3秒...")
                for _ in range(30):
                    if not rclpy.ok():
                        break
                    rclpy.spin_once(patrol, timeout_sec=0.1)

            patrol.get_logger().info("完成一轮巡逻，开始下一轮...")

    except KeyboardInterrupt:
        patrol.get_logger().info("收到中断信号，停止巡逻...")
    except Exception as e:
        patrol.get_logger().error(f"巡逻过程中发生错误: {str(e)}")
        import traceback
        patrol.get_logger().error(traceback.format_exc())
    finally:
        patrol.destroy_node()
        rclpy.shutdown()
        sys.exit(0)

if __name__ == '__main__':
    main()
