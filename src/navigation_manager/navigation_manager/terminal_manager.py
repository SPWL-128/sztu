#!/usr/bin/env python3
"""
终端管理模块 — Docker 版
参考 ws2 修复：sudo -i 会丢失 X11 环境。Docker 内已是 root，去掉 sudo，
显式传 DISPLAY，bash -c 直启（不用 -i）。
"""
import subprocess
import os
import time
import shutil
import sys

class TerminalManager:
    def __init__(self):
        self.processes = []

    def open_terminal_simple(self, title, command, work_dir=None):
        """启动终端 — 保留 X11 环境，不切用户"""
        try:
            if work_dir:
                work_dir = os.path.abspath(work_dir)

            # 获取当前 X11 设置（参照 ws2：显式传递，不依赖环境继承）
            display = os.environ.get('DISPLAY', ':0')
            xauthority = os.environ.get('XAUTHORITY', '')

            # 允许 root 连接当前 X Server
            os.system('xhost +local: > /dev/null 2>&1')

            # 创建日志目录
            log_dir = '/tmp/terminal_logs'
            safe_title = title.replace(' ', '_').replace('[', '').replace(']', '')
            log_file = f'{log_dir}/{safe_title}_$(date +%H%M%S).log'

            # 内部命令：不用 sudo -i（会丢 X11），直接 bash -c（Docker 已是 root）
            # 同时输出到终端和日志文件，方便排查问题
            inner_cmd = (
                f'mkdir -p {log_dir}; '
                f'export DISPLAY={display}; '
                f'export XAUTHORITY={xauthority}; '
                f'export LIBGL_ALWAYS_SOFTWARE=1; '
                f'export GALLIUM_DRIVER=llvmpipe; '
                f'cd "{work_dir}" || exit 1; '
                f'source /opt/ros/humble/setup.bash; '
                f'source "{work_dir}/install/setup.bash"; '
                f'echo "=== 日志开始 $(date) === 命令: {command}" >> {log_file}; '
                f'{{ {command} 2>&1 | tee -a {log_file}; }} || '
                f'echo "⚠️ 命令退出码: $?" >> {log_file}; '
                f'echo "=== 日志结束 $(date) ===" >> {log_file}; '
                f'echo "📄 日志已保存到: {log_file}"; '
                f'exec bash'
            )

            if shutil.which('xterm'):
                terminal_cmd = [
                    'xterm', '-T', title,
                    '-e', f"bash -c '{inner_cmd}'"
                ]
            else:
                terminal_cmd = [
                    'gnome-terminal',
                    '--title', title,
                    '--', 'bash', '-c', inner_cmd
                ]

            print(f"📱 启动终端: {title}")
            print(f"   DISPLAY={display}")

            process = subprocess.Popen(terminal_cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self.processes.append(process)
            time.sleep(3)

            if process.poll() is None:
                print(f"✅ 终端 '{title}' 启动成功")
            else:
                print(f"⚠️  终端 '{title}' 可能已退出")

            return process

        except Exception as e:
            print(f"❌ 启动终端失败 '{title}': {e}")
            return None

    def open_terminal(self, title, command, work_dir=None, use_root_terminal=True):
        return self.open_terminal_simple(title, command, work_dir)

    def run_improved_cleanup(self):
        """运行 improved_cleanup.py 清理脚本"""
        cleanup_script = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "..", "improved_cleanup.py")

        if not os.path.exists(cleanup_script):
            print("❌ 清理脚本不存在: ", cleanup_script)
            return False

        try:
            result = subprocess.run(
                [sys.executable, cleanup_script],
                capture_output=True, text=True, timeout=30
            )
            for line in (result.stdout + result.stderr).split('\n'):
                if line.strip():
                    print(line)
            print("✅ 环境清理完成")
            return True
        except subprocess.TimeoutExpired:
            print("❌ 清理脚本执行超时")
            return False
        except Exception as e:
            print(f"❌ 运行清理脚本失败: {e}")
            return False

    def kill_all_related_processes(self):
        """终止所有相关进程"""
        print("\n🧹 清理相关进程...")
        for p in self.processes:
            if p and p.poll() is None:
                try:
                    p.terminate()
                    time.sleep(0.5)
                    if p.poll() is None:
                        p.kill()
                except:
                    pass
        self.processes.clear()
        self.run_improved_cleanup()
        return True

    def close_all_terminals(self):
        """关闭所有终端"""
        print("\n🔧 正在关闭所有终端...")
        self.kill_all_related_processes()
        print("✅ 所有终端已关闭")

    def run_command(self, command, timeout=10, use_sudo=False):
        """运行 shell 命令（Docker 无需 sudo）"""
        try:
            result = subprocess.run(
                command, shell=True, capture_output=True,
                text=True, timeout=timeout
            )
            return result.returncode, result.stdout, result.stderr
        except subprocess.TimeoutExpired:
            return -1, "", f"命令超时: {command}"
        except Exception as e:
            return -1, "", f"命令执行失败: {e}"

    def check_terminal_support(self):
        """检测终端支持"""
        for term in ['xterm', 'gnome-terminal']:
            if shutil.which(term):
                print(f"✅ 检测到 {term} 支持")
                return True
        print("⚠️  未检测到 xterm 或 gnome-terminal")
        return False

    def test_root_terminal(self):
        """测试终端"""
        print("测试终端功能...")
        ws_dir = os.environ.get('ROS_WS', os.path.expanduser('~/final_exam_ws'))
        process = self.open_terminal_simple(
            title="终端测试",
            command="echo 'Terminal test successful'",
            work_dir=ws_dir
        )
        if process:
            print("✅ 终端测试启动成功")
            time.sleep(2)
            return True
        return False
