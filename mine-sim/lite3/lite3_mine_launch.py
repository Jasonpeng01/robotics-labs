"""绝影 Lite3 矿山地形仿真启动脚本"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('mine_slam_sim')
    world_file = os.path.join(pkg_dir, 'worlds', 'mine_terrain.world')
    urdf_file = os.path.join(pkg_dir, 'urdf', 'Lite3_gazebo.urdf')
    use_sim_time = 'true'

    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    # 1. Gazebo (加载矿山地形)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('gazebo_ros'),
                         'launch', 'gazebo.launch.py')]),
        launch_arguments={'world': world_file, 'verbose': 'false'}.items())

    # 2. Robot State Publisher
    robot_state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='lite3_state_publisher',
        parameters=[{'use_sim_time': True, 'robot_description': robot_desc}])

    # 3. 生成 Lite3 到斜坡区
    spawn_slope = ExecuteProcess(
        cmd=['ros2', 'run', 'gazebo_ros', 'spawn_entity.py',
             '-entity', 'Lite3_slope', '-file', urdf_file,
             '-x', '-3.0', '-y', '2.0', '-z', '0.6', '-Y', '0.175'],
        output='screen')

    # 4. 生成 Lite3 到碎石区
    spawn_gravel = ExecuteProcess(
        cmd=['ros2', 'run', 'gazebo_ros', 'spawn_entity.py',
             '-entity', 'Lite3_gravel', '-file', urdf_file,
             '-x', '3.0', '-y', '2.0', '-z', '0.3'],
        output='screen')

    # 5. 生成 Lite3 到台阶区
    spawn_steps = ExecuteProcess(
        cmd=['ros2', 'run', 'gazebo_ros', 'spawn_entity.py',
             '-entity', 'Lite3_steps', '-file', urdf_file,
             '-x', '0.0', '-y', '-4.0', '-z', '0.3'],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        gazebo,
        TimerAction(period=8.0, actions=[spawn_slope]),
        TimerAction(period=10.0, actions=[spawn_gravel]),
        TimerAction(period=12.0, actions=[spawn_steps]),
        TimerAction(period=14.0, actions=[robot_state_pub]),
    ])
