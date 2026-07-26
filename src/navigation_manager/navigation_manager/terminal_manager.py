#!/usr/bin/env python3
"""
终端管理模块 — tmux 版

用 tmux 窗口取代 xterm 弹窗，完全不需要 X11 来显示终端输出。
Gazebo / RViz 的 GUI 窗口仍然通过 X11 显示，但终端交互全部在 tmux 内完成。

设计：
  - 首次运行 nav_manager 时，自动创建 tmux 会话 'nav' 并 attach
  - 每个组件（Gazebo、SLAM 等）对应一个 tmux 窗口
  - 窗口 0 是主菜单交互区，窗口 1/2/3/4 是各 ROS 组件
  - Ctrl+B n/p 切换窗口，Ctrl+B 0-9 直接跳到对应窗口

日志系统：
  /tmp/terminal_logs/{session_ts}/
    ├── Gazebo仿真.log
    └── ...
  旧日志自动清理：保留最近 10 个会话
"""
import subprocess
import os
import time
import shutil
import sys
import glob
from datetime import datetime

LOG_BASE = '/tmp/terminal_logs'
MAX_SESSIONS = 10
TMUX_SESSION = 'nav'


def _cleanup_old_sessions():
    try:
        dirs = sorted(glob.glob(f'{LOG_BASE}/2*_*/'), reverse=True)
        for old_dir in dirs[MAX_SESSIONS:]:
            shutil.rmtree(old_dir, ignore_errors=True)
    except Exception:
        pass


def ensure_tmux():
    """如果不在 tmux 内，创建 tmux 会话并重新 attach。

    这个函数应该在 MainMenu 初始化之前调用。
    如果在 tmux 外：创建 detached session，用 os.execvp 替换当前进程
    如果在 tmux 内：直接返回
    """
    if os.environ.get('TMUX'):
        return  # 已经在 tmux 内

    # 清理同名旧会话
    os.system(f'tmux kill-session -t {TMUX_SESSION} 2>/dev/null')
    time.sleep(0.3)

    # 找到 nav_manager 的完整路径（console_scripts 入口点）
    nav_path = shutil.which('nav_manager')
    if not nav_path:
        # 回退：用当前 Python 脚本路径
        nav_path = os.path.abspath(sys.argv[0])
    # 附加额外参数（如果有）
    extra_args = ' '.join(sys.argv[1:]) if len(sys.argv) > 1 else ''
    cmd = f'{nav_path} {extra_args}'.strip()

    # 创建 detached 会话，窗口 0 运行 nav_manager
    # 关键：显式 export PATH 确保 nav_manager 在 non-interactive shell 中也能找到
    os.system(
        f'tmux new-session -d -s {TMUX_SESSION} '
        f'"export PATH=/ros_ws/install/navigation_manager/lib/navigation_manager:$PATH && '
        f'cd /ros_ws && source /opt/ros/humble/setup.bash && '
        f'source install/setup.bash && {cmd}"'
    )

    # 替换当前进程为 tmux attach
    os.execvp('tmux', ['tmux', 'attach-session', '-t', TMUX_SESSION])


class TerminalManager:
    def __init__(self):
        self.processes = []           # 保留接口兼容性
        self._window_idx = 1          # 下一个 tmux 窗口编号（0 是主菜单）
        self.session_name = TMUX_SESSION
        self.session_ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.log_dir = f'{LOG_BASE}/{self.session_ts}'
        os.makedirs(self.log_dir, exist_ok=True)
        _cleanup_old_sessions()
        print(f'📁 日志会话: {self.log_dir}')

    # ── 环境诊断（简化，X11 仅用于 GUI，终端走 tmux）───────────────

    def verify_x11(self):
        """检测 X11 连通性 — 仅影响 Gazebo/RViz GUI，不影响终端"""
        display = os.environ.get('DISPLAY', ':0')
        xauthority = os.environ.get('XAUTHORITY', '')

        print(f'🖥️  DISPLAY={display} (用于 Gazebo/RViz GUI)')

        if xauthority and not os.path.exists(xauthority):
            print(f'⚠️  XAUTHORITY 指向的文件不存在: {xauthority}')

        sock_num = display.lstrip(':').split('.')[0]
        x11_sock = f'/tmp/.X11-unix/X{sock_num}'
        if os.path.exists(x11_sock):
            print(f'✅ X11 socket 存在: {x11_sock}')
        else:
            print(f'⚠️  X11 socket 不存在: {x11_sock}（Gazebo/RViz GUI 可能无法启动）')

        # xdpyinfo 连通性测试
        env = os.environ.copy()
        env['DISPLAY'] = display
        if xauthority:
            env['XAUTHORITY'] = xauthority
        try:
            r = subprocess.run(
                ['xdpyinfo', '-display', display],
                capture_output=True, text=True, timeout=5, env=env
            )
            if r.returncode == 0:
                print(f'✅ X11 连接成功 (DISPLAY={display})')
                return True
            else:
                print(f'❌ xdpyinfo 失败: {r.stderr.strip()[:200]}')
                return False
        except FileNotFoundError:
            print('⚠️  xdpyinfo 未安装，跳过 X11 连通性检测')
            return os.path.exists(x11_sock)
        except subprocess.TimeoutExpired:
            print(f'❌ xdpyinfo 超时 (DISPLAY={display})')
            return False
        except Exception as e:
            print(f'❌ X11 检测异常: {e}')
            return False

    def check_terminal_support(self):
        """检测 tmux 是否可用（替代原来的 xterm 检测）"""
        if shutil.which('tmux'):
            print(f'✅ tmux 可用 (会话: {self.session_name})')
            return True
        print('❌ 未找到 tmux，无法创建终端窗口')
        return False

    # ── 僵尸进程清理 ──────────────────────────────────────────────

    def kill_stale_processes(self):
        """清理上次遗留的 Gazebo/ROS 进程，避免端口冲突"""
        patterns = ['gzserver', 'gzclient', 'gazebo', 'ros2', 'rviz2',
                     'slam_toolbox', 'auto_mapping', 'auto_patrol',
                     'nav2', 'bt_navigator', 'controller_server', 'planner_server']
        killed = []
        for pat in patterns:
            try:
                r = subprocess.run(
                    f'pgrep -f {pat} 2>/dev/null || true',
                    shell=True, capture_output=True, text=True
                )
                for pid in r.stdout.strip().split('\n'):
                    pid = pid.strip()
                    if pid and pid != str(os.getpid()):
                        os.kill(int(pid), 9)
                        killed.append(f'{pat}({pid})')
            except Exception:
                pass
        if killed:
            print(f'🧹 清理残留进程: {", ".join(killed)}')

    # ── 终端启动（核心：tmux 窗口代替 xterm）──────────────────────

    def open_terminal_simple(self, title, command, work_dir=None):
        """在 tmux 会话中创建新窗口运行命令。

        返回窗口编号（整数），失败返回 None。
        """
        try:
            if work_dir:
                work_dir = os.path.abspath(work_dir)
            else:
                work_dir = '/ros_ws'

            # 日志文件路径
            safe_title = title.replace(' ', '_').replace('[', '').replace(']', '')
            log_file = f'{self.log_dir}/{safe_title}.log'
            counter = 1
            while os.path.exists(log_file):
                counter += 1
                log_file = f'{self.log_dir}/{safe_title}_{counter}.log'

            # 确保 log 目录在容器内也存在（与宿主机可能不同）
            log_dir_inner = self.log_dir

            # 构建窗口内执行的 shell 脚本
            # 用 Python 生成时间戳，避免 heredoc 内 shell 展开问题
            start_time = datetime.now().strftime('%Y-%m-%d %H:%M:%S')

            script_content = f'''#!/bin/bash
# 设置窗口标题
echo -ne "\\033]0;{title}\\007"

# 环境变量
export DISPLAY={os.environ.get('DISPLAY', ':0')}
export XAUTHORITY={os.environ.get('XAUTHORITY', '')}
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export ROS_WS=/ros_ws

mkdir -p {log_dir_inner}

cd "{work_dir}" || {{
    echo "❌ cd 失败: {work_dir} 不存在" | tee -a {log_file}
    echo "按 Enter 关闭此窗口..."
    read
    exit 1
}}

source /opt/ros/humble/setup.bash
source "{work_dir}/install/setup.bash" 2>/dev/null || true

# 写日志头 — 用 printf 避免 heredoc 展开问题
printf '══════════════════════════════════════════════\\n' >> {log_file}
printf '  开始: {start_time}\\n' >> {log_file}
printf '  命令: %s\\n' '{command}' >> {log_file}
printf '  终端: %s\\n' '{title}' >> {log_file}
printf '══════════════════════════════════════════════\\n' >> {log_file}

echo ""
echo "╔══════════════════════════════════════════════╗"
echo "║  终端: {title}"
echo "║  日志: {log_file}"
echo "║  切换窗口: Ctrl+B 然后按窗口编号 (0-9)"
echo "╚══════════════════════════════════════════════╝"
echo ""

# 执行命令，输出同时写入日志和屏幕
{{ {command} 2>&1 | tee -a {log_file}; }}
EXIT_CODE=$?

echo ""
echo "══════════════════════════════════════════════"
echo "  结束: $(date '+%Y-%m-%d %H:%M:%S')"
echo "  退出码: $EXIT_CODE"
echo "  日志: {log_file}"
echo "══════════════════════════════════════════════"
echo ""
echo "📄 完整日志已保存到: {log_file}"
echo "按 Enter 关闭此窗口..."
read
'''

            # 写入临时脚本文件
            script_path = f'/tmp/tmux_script_{safe_title}_{os.getpid()}.sh'
            with open(script_path, 'w') as f:
                f.write(script_content)
            os.chmod(script_path, 0o755)

            # 获取窗口编号并创建 tmux 窗口
            win_idx = self._window_idx
            self._window_idx += 1

            # tmux 窗口名限制：不能含 . 且长度受限
            tmux_win_name = safe_title.replace('.', '_')[:20]

            # 创建新窗口，执行脚本
            result = os.system(
                f'tmux new-window -t {self.session_name}:{win_idx} '
                f'-n "{tmux_win_name}" '
                f'"bash {script_path}"'
            )

            if result != 0:
                print(f'❌ tmux new-window 失败 (返回码: {result})')
                # 尝试追加到最后一个窗口
                result2 = os.system(
                    f'tmux new-window -t {self.session_name} '
                    f'-n "{tmux_win_name}" '
                    f'"bash {script_path}"'
                )
                if result2 != 0:
                    print(f'❌ tmux 创建窗口彻底失败')
                    return None

            self.processes.append(win_idx)

            print(f'📱 tmux 窗口 {win_idx}: {title}')
            print(f'   切换: Ctrl+B {win_idx}')
            print(f'   日志: {log_file}')

            # 等窗口里的 shell 就绪
            time.sleep(1)

            return win_idx

        except Exception as e:
            print(f'❌ 启动 tmux 窗口失败: {e}')
            return None

    def open_terminal(self, title, command, work_dir=None, use_root_terminal=True):
        """兼容旧接口"""
        return self.open_terminal_simple(title, command, work_dir)

    # ── 清理 ──────────────────────────────────────────────────────

    def run_improved_cleanup(self):
        """额外的进程清理"""
        patterns = ['gzserver', 'gzclient', 'gazebo', 'rviz2',
                     'slam_toolbox', 'auto_mapping', 'auto_patrol']
        cleaned = 0
        for pat in patterns:
            try:
                r = subprocess.run(
                    f'pkill -9 -f {pat} 2>/dev/null || true',
                    shell=True, capture_output=True, text=True
                )
                if r.returncode == 0:
                    cleaned += 1
            except Exception:
                pass
        if cleaned:
            print(f'🧹 清理了 {cleaned} 类残留进程')
        return True

    def kill_all_related_processes(self):
        """杀死所有由本会话启动的 ROS/Gazebo 进程"""
        print('\n🧹 清理相关进程...')
        # 杀死 Gazebo 和 ROS 进程
        patterns = ['gzserver', 'gzclient', 'gazebo', 'rviz2',
                     'slam_toolbox', 'auto_mapping', 'auto_patrol',
                     'bt_navigator', 'controller_server', 'planner_server']
        for pat in patterns:
            os.system(f'pkill -9 -f {pat} 2>/dev/null || true')
        print('✅ 进程清理完成')
        return True

    def close_all_terminals(self):
        """关闭所有 tmux 窗口（保留主窗口 0 的 shell），然后杀死会话外进程"""
        print('\n🔧 正在关闭工作窗口...')

        # 关闭除窗口 0 外的所有 tmux 窗口
        for win_idx in self.processes:
            if isinstance(win_idx, int) and win_idx > 0:
                os.system(
                    f'tmux kill-window -t {self.session_name}:{win_idx} '
                    f'2>/dev/null || true'
                )
        self.processes.clear()

        # 清理 ROS/Gazebo 进程
        self.kill_all_related_processes()

        print('✅ 工作窗口已关闭')

    # ── 辅助 ──────────────────────────────────────────────────────

    def get_log_dir(self):
        return self.log_dir

    def run_command(self, command, timeout=10, use_sudo=False):
        try:
            result = subprocess.run(
                command, shell=True, capture_output=True,
                text=True, timeout=timeout
            )
            return result.returncode, result.stdout, result.stderr
        except subprocess.TimeoutExpired:
            return -1, '', f'命令超时: {command}'
        except Exception as e:
            return -1, '', f'命令执行失败: {e}'

    def test_root_terminal(self):
        """测试 tmux 窗口功能"""
        print('测试 tmux 终端功能...')
        ws_dir = os.environ.get('ROS_WS', '/ros_ws')
        process = self.open_terminal_simple(
            title='终端测试',
            command="echo 'tmux terminal test successful' && sleep 2",
            work_dir=ws_dir
        )
        if process:
            print('✅ tmux 窗口测试启动成功')
            return True
        return False
