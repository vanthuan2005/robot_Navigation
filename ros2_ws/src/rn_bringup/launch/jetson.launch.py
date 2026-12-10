"""Hardware and map first. RViz pose unlocks Nav2 startup, never AUTO."""
import os,re,sys,uuid
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_prefix,get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler,Shutdown
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

def generate_launch_description():
    sys.path.insert(0,str(Path(get_package_prefix('rn_safety'))/'lib/rn_safety'))
    from runtime_config import RuntimeConfig
    c=RuntimeConfig();os.environ.setdefault('RN_SESSION_ID',uuid.uuid4().hex)
    generated=c.root/'runtime'/os.environ['RN_SESSION_ID'];params=str(c.write_generated(generated))
    cpus=os.environ.get('RN_ENCODER_CPUSET','')
    if cpus and not re.fullmatch(r'[0-9]+(?:-[0-9]+)?(?:,[0-9]+(?:-[0-9]+)?)*',cpus):raise ValueError('Invalid RN_ENCODER_CPUSET')
    prefix='taskset -c '+cpus if cpus else ''
    description=ET.fromstring((Path(get_package_share_directory('rn_description'))/'urdf/robot.urdf').read_text())
    for joint,side in [('left_wheel_link_joint',1),('right_wheel_link_joint',-1)]:
        element=description.find("joint[@name='"+joint+"']/origin");xyz=element.attrib['xyz'].split();xyz[1]=str(side*c.geometry['wheel_track_m']/2);element.set('xyz',' '.join(xyz))
    mount=c.robot['camera_mount'];xyz=list(map(str,mount['camera_body_to_root_xyz']));rpy=list(map(str,mount['camera_body_to_root_rpy']))
    camera_args=['--x',xyz[0],'--y',xyz[1],'--z',xyz[2],'--roll',rpy[0],'--pitch',rpy[1],'--yaw',rpy[2],'--frame-id','camera_body_link','--child-frame-id',mount['camera_root_frame']]
    share=Path(get_package_share_directory('rn_navigation'));scan=c.sensors['scan'];d=c.sensors['depth']
    nodes=[
        Node(package='robot_state_publisher',executable='robot_state_publisher',name='rn_robot_state',parameters=[{'robot_description':ET.tostring(description,encoding='unicode')}]),
        Node(package='tf2_ros',executable='static_transform_publisher',name='rn_camera_mount',arguments=camera_args),
        Node(package='rn_base',executable='base_driver.py',name='rn_base',prefix=prefix,parameters=[c.geometry_params,{'serial_port':c.sensors['serial']['port'],'baud':c.sensors['serial']['baud'],'enable_auto':True,'require_odometry':True}]),
        Node(package='rn_odometry',executable='encoder_odometry',name='rn_encoder_odometry',prefix=prefix,parameters=[c.geometry_params,c.navigation['odometry'],{'use_gyro':False}]),
        Node(package='depthimage_to_laserscan',executable='depthimage_to_laserscan_node',name='rn_depth_scan',parameters=[{'range_min':scan['range_min_m'],'range_max':scan['range_max_m'],'scan_height':scan['height_pixels'],'scan_time':1./d['fps'],'output_frame':'camera_depth_frame'}],remappings=[('depth',d['image_topic']),('depth_camera_info',d['camera_info_topic']),('scan','/scan')]),
        Node(package='rn_safety',executable='tf_authority_monitor',name='rn_tf_authorities',parameters=[{'allow_static_anchor':True}]),
        Node(package='rn_safety',executable='manual_anchor.py',name='rn_manual_anchor',output='screen'),
        Node(package='rn_safety',executable='supervisor.py',name='rn_supervisor',output='screen'),
        Node(package='rn_bringup',executable='navigation_start.py',name='rn_navigation_start',output='screen'),
        Node(package='nav2_map_server',executable='map_server',name='map_server',parameters=[{'yaml_filename':str(c.map_path)}]),
        Node(package='nav2_planner',executable='planner_server',name='planner_server',parameters=[params]),
        Node(package='nav2_bt_navigator',executable='bt_navigator',name='bt_navigator',parameters=[params,{'default_nav_to_pose_bt_xml':str(share/'config/navigate.xml'),'default_nav_through_poses_bt_xml':str(share/'config/navigate_through.xml')}]),
        Node(package='nav2_controller',executable='controller_server',name='controller_server',parameters=[params],remappings=[('cmd_vel','/navigation/raw')]),
        Node(package='nav2_velocity_smoother',executable='velocity_smoother',name='velocity_smoother',parameters=[params],remappings=[('cmd_vel','/navigation/raw'),('cmd_vel_smoothed','/navigation/smoothed')]),
        Node(package='nav2_collision_monitor',executable='collision_monitor',name='collision_monitor',parameters=[params])]
    for name,autostart,managed in [('map',True,['map_server']),('global',False,['planner_server','bt_navigator']),('local',False,['controller_server','velocity_smoother','collision_monitor'])]:
        nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_'+name,parameters=[{'autostart':autostart,'bond_timeout':2.,'node_names':managed}]))
    critical=[RegisterEventHandler(OnProcessExit(target_action=node,on_exit=[Shutdown(reason='Critical RN node exited; restart requires a new pose')])) for node in nodes[:9]]
    return LaunchDescription(nodes+critical)
