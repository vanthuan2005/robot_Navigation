"""Laptop RViz and display heartbeat; no Nav2 or motion authority."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler,Shutdown
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

def generate_launch_description():
    rviz=Node(package='rviz2',executable='rviz2',name='rn_rviz',arguments=['-d',str(Path(get_package_share_directory('rn_navigation'))/'config/navigation.rviz')])
    return LaunchDescription([Node(package='rn_bringup',executable='laptop_health.py'),rviz,RegisterEventHandler(OnProcessExit(target_action=rviz,on_exit=[Shutdown(reason='RViz closed')]))])
