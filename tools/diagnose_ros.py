#!/usr/bin/env python3
"""Read-only scalar CSV recorder. No raw-image subscription or command publisher."""
import argparse,csv,json,time
from pathlib import Path
from datetime import datetime,timezone
import rclpy
from std_msgs.msg import String,Bool
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=30);p.add_argument('--output',type=Path);a=p.parse_args()
if not 0<a.seconds<=3600:raise SystemExit('seconds must be between 0 and 3600')
root=Path(__file__).resolve().parents[1];out=a.output or root/'runtime/diagnostics'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ');out.mkdir(parents=True,exist_ok=True)
rclpy.init();node=rclpy.create_node('rn_read_only_diagnostics');latest={};subs=[]
def receive(topic,msg):
    try:latest[topic]=json.loads(msg.data)
    except ValueError:pass
for topic in ['/base/status','/base/wheel_state_latest','/base/odometry/status','/camera/readiness','/navigation/status']:
    subs.append(node.create_subscription(String,topic,lambda m,t=topic:receive(t,m),qos_profile_sensor_data))
def scan(msg):
    import math
    count=sum(math.isfinite(x) and msg.range_min<=x<=msg.range_max for x in msg.ranges)
    latest['scan']={'stamp':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,'coverage':count/len(msg.ranges) if msg.ranges else 0}
subs.append(node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data))
def odometry(msg):latest['odom_pose_stamp']=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
def odom_valid(msg):latest['odom_lease']=(msg.data,time.monotonic())
subs.append(node.create_subscription(Odometry,'/odometry/filtered',odometry,qos_profile_sensor_data))
subs.append(node.create_subscription(Bool,'/base/odom_valid',odom_valid,1))
start=time.monotonic();last=-1;rows=0
with (out/'continuity.csv').open('w',newline='') as f:
    writer=csv.DictWriter(f,fieldnames=['seconds','encoder_age_ms','odom_age_ms','odom_valid','camera_age_ms','camera_ready','scan_age_ms','scan_coverage','clock_rate_ppm','uart_crc_errors','uart_poll_gap_ms','auto_armed','fault']);writer.writeheader()
    while time.monotonic()-start<a.seconds:
        rclpy.spin_once(node,timeout_sec=.01);now=time.monotonic()
        if now-last<.1:continue
        last=now;ros=node.get_clock().now().nanoseconds*1e-9;base=latest.get('/base/status',{});wheel=latest.get('/base/wheel_state_latest',{});odom=latest.get('/base/odometry/status',{});camera=latest.get('/camera/readiness',{});nav=latest.get('/navigation/status',{});s=latest.get('scan',{})
        def age(stamp):return (ros-stamp*1e-9)*1000 if stamp is not None else None
        camera_age=(camera['oldest_age_ns']*1e-9+max(0,ros-camera['stamp_ns']*1e-9))*1000 if camera else None
        writer.writerow({'seconds':now-start,'encoder_age_ms':age(wheel.get('sample_ros_ns')),'odom_age_ms':age(latest.get('odom_pose_stamp')),'odom_valid':bool(latest.get('odom_lease',(False,0))[0] and now-latest.get('odom_lease',(False,0))[1]<.2),'camera_age_ms':camera_age,'camera_ready':camera.get('ready'),'scan_age_ms':(ros-s['stamp'])*1000 if s else None,'scan_coverage':s.get('coverage'),'clock_rate_ppm':base.get('clock',{}).get('base_rate_ppm'),'uart_crc_errors':base.get('crc_errors'),'uart_poll_gap_ms':wheel.get('uart_poll_trace',{}).get('poll_period_ns',0)*1e-6,'auto_armed':nav.get('armed'),'fault':nav.get('fault') or odom.get('fault')});rows+=1
(out/'summary.json').write_text(json.dumps({'rows':rows,'seconds':time.monotonic()-start,'read_only':True,'latest':latest},ensure_ascii=False,indent=2));print(json.dumps({'output':str(out),'rows':rows,'read_only':True}));node.destroy_node();rclpy.try_shutdown()
