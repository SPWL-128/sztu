#!/usr/bin/env python3
"""
巡逻处理模块
负责巡逻过程的启动和管理
"""
import subprocess
import os
import time

from ament_index_python.packages import get_package_share_directory

class PatrolHandler:
    def __init__(self, terminal_manager, map_utils):
        self.terminal_manager = terminal_manager
        self.map_utils = map_utils
        self.patrol_processes = []
        
    def start_patrol_session(self, map_name):
        """启动巡逻会话，加载指定地图（全部使用root）"""
        print("="*60)
        print(f"开始巡逻会话，使用地图: {map_name}")
        print("所有终端将以root权限运行")
        print("="*60)
        
        is_valid, message = self.map_utils.check_map_files(map_name)
        if not is_valid:
            print(f"✗ {message}")
            return False
        
        ws_dir = os.environ.get("ROS_WS", os.path.expanduser("~/final_exam_ws"))
        
        try:
            # 终端1: Gazebo仿真
            print("\n启动Gazebo仿真...")
            gazebo_process = self.terminal_manager.open_terminal_simple(
                title="1-Gazebo仿真",
                command="ros2 launch fishbot_description gazebo_sim.launch.py",
                work_dir=ws_dir
            )
            self.patrol_processes.append(gazebo_process)
            print("等待Gazebo启动 (20s)...")
            time.sleep(20)

            gazebo_ready = self.check_gazebo_ready()
            if not gazebo_ready:
                print("⚠️  Gazebo可能启动失败，尝试继续...")

            # 等待机器人模型完全加载（odom/scan话题就绪）
            if not self.wait_for_robot_topics(timeout=30):
                print("⚠️  机器人话题未全部就绪，尝试继续...")

            # 终端2: 导航系统 (use map without launching separate rviz)
            print("启动导航系统...")
            map_yaml_path = os.path.join(self.map_utils.maps_dir, f"{map_name}.yaml")
            nav_command = (
                f"ros2 launch fishbot_navigation2 navigation2.launch.py "
                f"use_sim_time:=true map:={map_yaml_path}"
            )
            nav_process = self.terminal_manager.open_terminal_simple(
                title="2-导航系统",
                command=nav_command,
                work_dir=ws_dir
            )
            self.patrol_processes.append(nav_process)
            print("等待导航系统初始化 (15s)...")
            time.sleep(15)

            # 检查 Nav2 关键节点
            if not self.wait_for_nav2_nodes(timeout=60):
                print("⚠️  Nav2 节点未全部就绪，尝试继续...")

            # 终端3: RViz巡逻模式
            print("启动RViz...")
            patrol_rviz = os.path.join(
                get_package_share_directory('navigation_manager'),
                'config', 'patrol_rviz.rviz'
            )
            rviz_process = self.terminal_manager.open_terminal_simple(
                title="3-RViz",
                command=f"rviz2 -d {patrol_rviz}",
                work_dir=ws_dir
            )
            self.patrol_processes.append(rviz_process)
            time.sleep(3)

            # 终端4: 巡逻节点
            print("启动自动巡逻节点...")
            patrol_process = self.terminal_manager.open_terminal_simple(
                title="4-自动巡逻节点",
                command="ros2 run auto_check auto_patrol_node --ros-args -p use_sim_time:=true",
                work_dir=ws_dir
            )
            self.patrol_processes.append(patrol_process)
            time.sleep(3)

            print("\n" + "="*60)
            print("✓ 巡逻环境已启动，打开4个终端：")
            print("  1. Gazebo仿真")
            print("  2. 导航系统")
            print("  3. RViz")
            print("  4. 自动巡逻节点")
            print("="*60)
            print(f"\n机器人正在使用地图 '{map_name}' 进行巡逻...")
            print("="*60)
            
            return True
            
        except Exception as e:
            print(f"✗ 启动巡逻会话失败: {e}")
            return False

    def wait_for_robot_topics(self, timeout=30):
        """等待机器人关键话题就绪"""
        required_topics = ['/odom', '/scan', '/tf']
        ws_dir = os.environ.get("ROS_WS", "/ros_ws")
        source_cmd = f"cd {ws_dir} && . /opt/ros/humble/setup.bash && . install/setup.bash && "

        print("等待机器人话题就绪...")
        start = time.time()
        while time.time() - start < timeout:
            all_ready = True
            for topic in required_topics:
                cmd = source_cmd + f"ros2 topic list 2>/dev/null | grep -q '{topic}'"
                result = subprocess.run(cmd, shell=True, capture_output=True)
                if result.returncode != 0:
                    all_ready = False
                    break
            if all_ready:
                print("✓ 机器人话题已全部就绪")
                return True
            time.sleep(2)
        print("⚠️  机器人话题等待超时")
        return False

    def wait_for_nav2_nodes(self, timeout=60):
        """等待 Nav2 关键节点就绪"""
        required_nodes = ['/amcl', '/bt_navigator', '/controller_server', '/planner_server']
        ws_dir = os.environ.get("ROS_WS", "/ros_ws")
        source_cmd = f"cd {ws_dir} && . /opt/ros/humble/setup.bash && . install/setup.bash && "

        print("等待 Nav2 节点就绪...")
        start = time.time()
        ready_nodes = set()
        while time.time() - start < timeout:
            for node in required_nodes:
                if node in ready_nodes:
                    continue
                cmd = source_cmd + f"ros2 node list 2>/dev/null | grep -q '{node}'"
                result = subprocess.run(cmd, shell=True, capture_output=True)
                if result.returncode == 0:
                    ready_nodes.add(node)
            if len(ready_nodes) == len(required_nodes):
                print("✓ Nav2 节点已全部就绪")
                return True
            time.sleep(2)
        missing = set(required_nodes) - ready_nodes
        if missing:
            print(f"⚠️  Nav2 节点等待超时，缺失: {missing}")
        return False

    def check_gazebo_ready(self):
        """检查Gazebo是否成功启动"""
        try:
            result = subprocess.run(
                "pgrep -f gazebo",
                shell=True, capture_output=True, text=True
            )
            if result.returncode == 0:
                pids = result.stdout.strip().split('\n')
                print(f"✓ Gazebo进程已启动 (PID: {', '.join(pids)})")
                return True
            else:
                print("⚠️  未找到Gazebo进程")
                return False
        except Exception as e:
            print(f"✗ 检查Gazebo状态失败: {e}")
            return False
    
    def stop_patrol_session(self):
        """停止巡逻会话"""
        print("\n正在停止巡逻会话...")
        try:
            self.terminal_manager.close_all_terminals()
            self.patrol_processes.clear()
            print("✓ 巡逻会话已停止")
            return True
        except Exception as e:
            print(f"✗ 停止巡逻会话失败: {e}")
            return False
