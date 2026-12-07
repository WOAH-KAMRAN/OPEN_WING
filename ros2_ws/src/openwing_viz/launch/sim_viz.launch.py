"""Bridge + RViz2 for the OpenWing SITL.

    ros2 launch openwing_viz sim_viz.launch.py [port:=14660] [rviz:=true]
    # then, in another shell:
    sim/build/openwing_sim --viz 14660 -r sim/scenarios/02_auto_mission.scn
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('openwing_viz')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='14660', description='UDP port of openwing_sim --viz'),
        DeclareLaunchArgument('aircraft_scale', default_value='4.0', description='drawing scale of the aircraft'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='openwing_viz', executable='sim_bridge', name='openwing_sim_bridge', output='screen',
             parameters=[{'port': LaunchConfiguration('port'),
                          'aircraft_scale': LaunchConfiguration('aircraft_scale')}]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'rviz', 'openwing.rviz')],
             on_exit=Shutdown(reason='RViz closed'),
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
