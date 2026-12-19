"""
RAMPA sunucusu. Robot ve MoveIt ayrı terminalde çalışıyor olmalı.
  ros2 launch ur10_mover mover.launch.py                    # yalnızca mover
  ros2 launch ur10_mover mover.launch.py unity:=true        # mover + Unity köprüsü
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('unity', default_value='false',
                              description='Unity köprüsünü (ros_tcp_endpoint) de başlat'),
        DeclareLaunchArgument('tcp_port', default_value='10000'),
        DeclareLaunchArgument('velocity_scale', default_value='0.1'),
        DeclareLaunchArgument('acceleration_scale', default_value='0.1'),
        Node(package='ur10_mover', executable='mover.py', output='screen', emulate_tty=True,
             parameters=[{
                 'velocity_scale': ParameterValue(
                     LaunchConfiguration('velocity_scale'), value_type=float),
                 'acceleration_scale': ParameterValue(
                     LaunchConfiguration('acceleration_scale'), value_type=float)}]),
        Node(package='ros_tcp_endpoint', executable='default_server_endpoint', output='screen',
             emulate_tty=True, condition=IfCondition(LaunchConfiguration('unity')),
             parameters=[{'ROS_IP': '0.0.0.0',
                          'ROS_TCP_PORT': ParameterValue(
                              LaunchConfiguration('tcp_port'), value_type=int)}]),
    ])
