#!/usr/bin/env python3
"""Accept one fresh, stationary RViz pose per process session. Never arm AUTO."""
import json,math,time,uuid,os
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped,TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from runtime_config import RuntimeConfig
from anchor_state import AnchorState,validate_pose

class ManualAnchor(Node):
    def __init__(self):
        super().__init__('rn_manual_anchor');self.config=RuntimeConfig();self.state=AnchorState();self.session=os.environ.get('RN_SESSION_ID') or uuid.uuid4().hex
        self.odom=None;self.context_at=self.wheel_at=self.base_at=self.nav_at=-math.inf;self.still_since=None;self.base={};self.nav={};self.last_counts=None;self.rejection='waiting_for_2d_pose_estimate'
        self.broadcaster=StaticTransformBroadcaster(self)
        self.output=self.create_publisher(String,'/navigation/session_status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String,'/base/odometry/status',self.on_context,1)
        self.create_subscription(Odometry,'/odometry/filtered',self.odometry,qos_profile_sensor_data)
        self.create_subscription(String,'/base/wheel_state_latest',self.wheel,qos_profile_sensor_data)
        self.create_subscription(String,'/base/status',self.base_status,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String,'/navigation/status',self.nav_status,qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.select,1)
        self.create_timer(.1,self.tick)
    def on_context(self,msg):
        try:self.state.observe_context(json.loads(msg.data));self.context_at=time.monotonic()
        except (ValueError,TypeError,KeyError):pass
    def base_status(self,msg):
        try:self.base=json.loads(msg.data);self.base_at=time.monotonic()
        except ValueError:pass
    def nav_status(self,msg):
        try:self.nav=json.loads(msg.data);self.nav_at=time.monotonic()
        except ValueError:pass
    def wheel(self,msg):
        try:
            d=json.loads(msg.data);now=time.monotonic();age=self.get_clock().now().nanoseconds*1e-9-d['sample_ros_ns']*1e-9
            valid=(-.02<=age<.15 and len(d['rpm'])==len(d['target_rpm'])==2 and all(math.isfinite(v) and abs(v)<=3 for v in d['rpm']) and all(math.isfinite(v) and abs(v)<.01 for v in d['target_rpm']))
            counts=(d['boot_id'],*d['counts']);quiet=valid and counts==self.last_counts and now-self.wheel_at<.2
            self.still_since=(self.still_since if self.still_since is not None else now) if quiet else None
            self.last_counts=counts;self.wheel_at=now
        except (ValueError,TypeError,KeyError):self.still_since=None
    def odometry(self,msg):
        p=msg.pose.pose.position;q=msg.pose.pose.orientation;stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if (msg.header.frame_id=='odom' and msg.child_frame_id=='base_footprint' and all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) and abs(p.z)<.01 and abs(q.x)+abs(q.y)<1e-4 and abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1)<1e-3):
            self.odom=(stamp,(p.x,p.y,math.atan2(2*q.w*q.z,1-2*q.z*q.z)))
    def source_ready(self):
        now=time.monotonic();d=self.state.context
        return bool(d and d.get('valid') is True and d.get('source')=='wheel_only' and d.get('unknown_motion') is False and not d.get('fault') and now-self.context_at<.35 and self.odom and -.02<=self.get_clock().now().nanoseconds*1e-9-self.odom[0]<.15)
    def select(self,msg):
        try:
            now=time.monotonic()
            if now-self.nav_at>=.4 or self.nav.get('armed') is not False or self.nav.get('permit') is not False:raise ValueError('stop_AUTO_before_pose_selection')
            if now-self.base_at>=.3 or self.base.get('mode') not in ('IDLE','MANUAL'):raise ValueError('base_not_idle')
            if not self.source_ready() or self.still_since is None or now-self.still_since<2. or now-self.wheel_at>=.2:raise ValueError('require_fresh_odometry_and_stationary_wheels_for_2s')
            p=msg.pose.pose.position;q=msg.pose.pose.orientation;stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            pose=validate_pose(msg.header.frame_id,stamp,self.get_clock().now().nanoseconds*1e-9,(p.x,p.y,p.z),(q.x,q.y,q.z,q.w))
            x,y,yaw=self.state.select(pose,self.odom[1]);tf=TransformStamped();tf.header.stamp=self.get_clock().now().to_msg();tf.header.frame_id='map';tf.child_frame_id='odom';tf.transform.translation.x=x;tf.transform.translation.y=y;tf.transform.rotation.z=math.sin(yaw/2);tf.transform.rotation.w=math.cos(yaw/2)
            self.broadcaster.sendTransform(tf);self.rejection='';self.get_logger().info('Manual map anchor selected. AUTO remains off.')
            folder=self.config.root/'runtime'/self.session;folder.mkdir(parents=True,exist_ok=True);(folder/'anchor.json').write_text(json.dumps({'map_base':pose,'odom_base':self.odom[1],'map_odom':self.state.transform,'odometry_identity':self.state.identity,'auto_requested':False},indent=2))
        except (ValueError,TypeError,KeyError,OSError) as exc:self.rejection=str(exc);self.get_logger().warning('Pose rejected: '+str(exc))
    def tick(self):
        ready=bool(self.state.transform and not self.state.failed and self.source_ready())
        self.output.publish(String(data=json.dumps({'session':self.session,'stamp':self.get_clock().now().nanoseconds*1e-9,'ready':ready,'transform':self.state.transform,'reason':self.state.failed or self.rejection or ('' if ready else 'odometry_unavailable'),'config_fingerprint':self.config.fingerprint,'map_pair_id':self.config.map_id,'odometry_identity':self.state.identity})))
def main():
    rclpy.init();n=ManualAnchor()
    try:rclpy.spin(n)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
