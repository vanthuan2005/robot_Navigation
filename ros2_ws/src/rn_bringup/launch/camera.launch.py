"""Depth acquisition only; no RGB, motion stream, mapping or registration."""
from pathlib import Path
import sys
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    sys.path.insert(0,str(Path(get_package_prefix('rn_safety'))/'lib/rn_safety'))
    from runtime_config import RuntimeConfig
    c=RuntimeConfig();d=c.sensors['depth']
    return LaunchDescription([
        Node(package='realsense2_camera',executable='realsense2_camera_node',namespace='camera',name='camera',parameters=[c.camera_parameters()],output='screen'),
        Node(package='rn_sensors',executable='depth_health',name='rn_depth_health',parameters=[{'max_age_s':d['max_age_s'],'image_topic':d['image_topic'],'info_topic':d['camera_info_topic']}])])
