import os

import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 获取默认路径
    robot_name_in_model = "fishbot"
    urdf_tutorial_path = get_package_share_directory('fishbot_description')
    default_model_path = urdf_tutorial_path + '/urdf/fishbot/fishbot.urdf.xacro'
    default_world_path = urdf_tutorial_path + '/world/custom_room.world'
    local_models_path = urdf_tutorial_path + '/models'

    # 禁用在线模型库（models.gazebosim.org 已停服，访问会阻塞传感器初始化
    # 超过 30s，导致激光雷达 /scan 话题无法发布），改用包内自带的本地模型
    set_model_db = launch.actions.SetEnvironmentVariable(
        name='GAZEBO_MODEL_DATABASE_URI', value='')
    set_model_path = launch.actions.SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=local_models_path + ':' + os.environ.get('GAZEBO_MODEL_PATH', ''))

    # 声明 launch 参数
    action_declare_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name='model', default_value=str(default_model_path),
        description='URDF 的绝对路径')
    action_declare_arg_headless = launch.actions.DeclareLaunchArgument(
        name='gui', default_value='true',
        description='Set to "false" to run Gazebo headless (server only)')

    # 通过 xacro 生成 robot_description
    robot_description = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.Command(
            ['xacro ', LaunchConfiguration('model')]),
        value_type=str)

    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}]
    )

    # 启动 Gazebo (server + client，可通过 gui:=false 关闭 GUI)
    launch_gazebo = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource([get_package_share_directory(
            'gazebo_ros'), '/launch', '/gazebo.launch.py']),
        launch_arguments=[
            ('world', default_world_path),
            ('verbose', 'true'),
            ('gui', LaunchConfiguration('gui')),
            ('server', 'true'),
        ]
    )

    # 请求 Gazebo 加载机器人（原生 diff_drive 插件已内置在 URDF 中）
    spawn_entity_node = launch_ros.actions.Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', '/robot_description',
                   '-entity', robot_name_in_model,
                   '-timeout', '60.0'],
    )

    return launch.LaunchDescription([
        set_model_db,
        set_model_path,
        action_declare_arg_mode_path,
        action_declare_arg_headless,
        robot_state_publisher_node,
        launch_gazebo,
        spawn_entity_node,
    ])
