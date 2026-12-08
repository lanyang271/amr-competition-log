from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
import launch.launch_description_sources
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    app_pkg_share = FindPackageShare('application_layer').find('application_layer')

    # ===== 速度安全开关 =====
    # use_cmd_vel_watchdog:=true（默认）底盘只听 /cmd_vel_safe，必须经安全层转发
    #   任何外部直接发到 /cmd_vel 的指令都不会被执行，安全层断掉则车立即停。
    # use_cmd_vel_watchdog:=false 恢复原始行为（底盘直接听 /cmd_vel，无超时自停）
    #   —— 仅用于排查问题，真机运行禁止关闭。
    watchdog_arg = DeclareLaunchArgument(
        'use_cmd_vel_watchdog',
        default_value='true',
        description='true=启用 cmd_vel 超时自停安全层(默认)；false=底盘直连 /cmd_vel'
    )
    wd_on = IfCondition(LaunchConfiguration('use_cmd_vel_watchdog'))
    wd_off = IfCondition(
        PythonExpression(["'", LaunchConfiguration('use_cmd_vel_watchdog'), "' == 'false'"])
    )

    cmd_vel_watchdog = Node(
        executable='python3',
        arguments=['${HOME}/lidar_bridge/cmd_vel_watchdog.py'],
        name='cmd_vel_watchdog',
        output='screen',
        parameters=[{
            'timeout': 0.4,
            'publish_rate': 20.0,
            'max_linear': 0.5,
            'max_angular': 1.0,
        }],
        condition=wd_on,
    )

    # ===== 底盘控制节点 =====
    # 两套写法只在 cmd_vel 的重映射上不同：
    #   启用安全层 -> 底盘订阅 /cmd_vel_safe
    #   关闭安全层 -> 底盘订阅 /cmd_vel（原始行为）
    controller_node = Node(
        package="control_layer",
        executable="controller_node",
        output='screen',
        parameters=[app_pkg_share + '/config/params.yaml'],
        remappings=[('cmd_vel', 'cmd_vel_safe')],
        condition=wd_on,
    )

    controller_node_raw = Node(
        package="control_layer",
        executable="controller_node",
        output='screen',
        parameters=[app_pkg_share + '/config/params.yaml'],
        condition=wd_off,
    )

    # ===== 视觉检测节点 =====
    Detection_node = Node(
        package="vision_cpp",
        executable="Detection_node",
        output='screen',
        parameters=[
            app_pkg_share + '/config/vision_params.yaml',
            {'model_path': app_pkg_share + '/config' + '/best.mnn'},
        ],
    )

    # ===== 前雷达驱动选择 =====
    # use_lidar_bridge:=true  用直连桥接（默认，厂商 SDK 与这颗雷达固件不兼容）
    # use_lidar_bridge:=false 用厂商 ydlidar 驱动
    use_bridge_arg = DeclareLaunchArgument(
        'use_lidar_bridge',
        default_value='true',
        description='true=直连桥接驱动前雷达(默认)；false=厂商 ydlidar 驱动'
    )
    bridge_on = IfCondition(LaunchConfiguration('use_lidar_bridge'))
    bridge_off = IfCondition(
        PythonExpression(["'", LaunchConfiguration('use_lidar_bridge'), "' == 'false'"])
    )

    front_lidar_bridge = Node(
        executable='python3',
        arguments=['${HOME}/lidar_bridge/lidar_bridge.py'],
        output='screen',
        parameters=[{
            'port': '/dev/lidar_front',
            'frame_id': 'front_laser',
            'baudrate': 115200,
            'res_deg': 1.0,
            'range_min': 0.03,
            'range_max': 12.0,
        }],
        remappings=[('front_scan', 'front_scan')],
        condition=bridge_on,
    )

    # ===== 厂商双雷达驱动 =====
    front_lidar_params_arg = DeclareLaunchArgument(
        'front_lidar_params_file',
        default_value=PathJoinSubstitution([
            get_package_share_directory('application_layer'),
            'config',
            'TminiPro_front.yaml'
        ]),
        description='自定义 YDLIDAR 参数文件路径'
    )

    rear_lidar_params_arg = DeclareLaunchArgument(
        'rear_lidar_params_file',
        default_value=PathJoinSubstitution([
            get_package_share_directory('application_layer'),
            'config',
            'TminiPro_rear.yaml'
        ]),
        description='自定义 YDLIDAR 参数文件路径'
    )

    lidar_launch_path = [get_package_share_directory('ydlidar_ros2_driver'), '/launch', '/double_ydlidar_launch.py']
    action_lidar_launch = IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            lidar_launch_path
        ),
        launch_arguments={
            'front_params_file': LaunchConfiguration('front_lidar_params_file'),
            'rear_params_file': LaunchConfiguration('rear_lidar_params_file'),
            'enable_front_lidar': 'true',
            'enable_rear_lidar': 'true',
            'front_topic': 'front_scan',
            'rear_topic': 'rear_scan',
        }.items(),
        condition=bridge_off,
    )

    launch_description = LaunchDescription([
        watchdog_arg,
        use_bridge_arg,
        front_lidar_params_arg,
        rear_lidar_params_arg,
        cmd_vel_watchdog,
        controller_node,
        controller_node_raw,
        Detection_node,
        front_lidar_bridge,
        action_lidar_launch,
    ])

    return launch_description


# ros2 launch application_layer actuator.launch.py
#   默认：安全层启用 + 桥接驱动前雷达
# ros2 launch application_layer actuator.launch.py use_lidar_bridge:=false
#   切到厂商 ydlidar 驱动
# ros2 launch application_layer actuator.launch.py use_cmd_vel_watchdog:=false
#   关闭速度安全层（仅排查用，真机禁止）
