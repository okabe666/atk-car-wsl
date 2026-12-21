import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('car_sim')
    world_file = os.path.join(pkg_share, 'worlds', 'arena.sdf')
    urdf_file = os.path.join(pkg_share, 'urdf', 'car.urdf')
    cfg_file = os.path.join(pkg_share, 'config', 'imu_control.yaml')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    default_gz_args = '-r -v 2 ' + world_file

    gz_args = LaunchConfiguration('gz_args')
    use_serial = LaunchConfiguration('use_serial')
    serial_port = LaunchConfiguration('serial_port')
    serial_baud = LaunchConfiguration('serial_baud')
    scene = LaunchConfiguration('scene')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_yaw = LaunchConfiguration('spawn_yaw')
    race_path_file = os.path.join(pkg_share, 'config', 'race_path.txt')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'car',
            '-topic', 'robot_description',
            '-x', spawn_x, '-y', spawn_y, '-z', '0.155', '-Y', spawn_yaw,
        ],
        output='screen')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/drill/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/car/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
        ],
        output='screen')

    # 虚拟 IMU（默认）：没接硬件时用
    imu_sim = Node(
        package='car_sim',
        executable='imu_sim.py',
        condition=UnlessCondition(use_serial),
        output='screen')

    # 真机 IMU：use_serial:=true 时启用
    # 板子端的 imu_stream.py 输出的已经是 SI 单位（m/s²、rad/s）
    imu_serial = Node(
        package='car_sim',
        executable='imu_serial.py',
        parameters=[{
            'port': serial_port,
            'baud': serial_baud,
            'prefix': 'IMU',
            'acc_unit': 'mps2',
            'gyro_unit': 'radps',
            'debug': True,
            'scene': scene,
        }],
        condition=IfCondition(use_serial),
        output='screen')

    imu_control = Node(
        package='car_sim',
        executable='imu_control.py',
        parameters=[cfg_file, {'out_topic': '/cmd_vel_imu'}],
        output='screen')

    auto_lap = Node(
        package='car_sim',
        executable='auto_lap.py',
        parameters=[{
            'out_topic': '/cmd_vel_auto',
            'scene': scene,
            'path_file': race_path_file,
        }],
        output='screen')

    cmd_mux = Node(
        package='car_sim',
        executable='cmd_mux.py',
        parameters=[{'real_board': use_serial}],
        output='screen')

    view_control = Node(
        package='car_sim',
        executable='view_control.py',
        parameters=[{'scene': scene}],
        output='screen')

    controller = Node(
        package='car_sim', executable='fire_sim.py',
        parameters=[{'scene': scene, 'use_serial': use_serial}], output='screen',
        on_exit=Shutdown(reason='Drill controller exited'))
    warehouse_ui = Node(
        package='car_sim', executable='warehouse_ui.py',
        condition=UnlessCondition(LaunchConfiguration('external_console')), output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('external_console', default_value='false'),
        DeclareLaunchArgument('external_serial', default_value='false',
                              description='由常驻控制台会话独占串口；仍使用真机控制逻辑'),
        DeclareLaunchArgument(
            'gz_args',
            default_value=default_gz_args,
            description='Gazebo 启动参数；追加 -s 可无界面运行'),
        DeclareLaunchArgument(
            'use_serial', default_value='false',
            description='true 时使用真机串口 IMU，false 时用虚拟 IMU'),
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='真机 IMU 串口设备'),
        DeclareLaunchArgument(
            'serial_baud', default_value='115200',
            description='真机 IMU 波特率'),
        DeclareLaunchArgument(
            'scene', default_value='oval',
            description='场景：oval 环形跑道 / race 赛车跑道 / warehouse 仓库'),
        DeclareLaunchArgument(
            'spawn_x', default_value='0.0',
            description='小车出生位置 x'),
        DeclareLaunchArgument(
            'spawn_y', default_value='-2.6',
            description='小车出生位置 y'),
        DeclareLaunchArgument(
            'spawn_yaw', default_value='0.0',
            description='小车出生朝向 yaw（rad）'),
        gz_sim,
        robot_state_publisher,
        spawn,
        bridge,
        imu_sim,
        GroupAction(actions=[imu_serial], condition=UnlessCondition(LaunchConfiguration('external_serial'))),
        imu_control,
        auto_lap,
        cmd_mux,
        view_control,
        warehouse_ui,
        controller,
    ])
