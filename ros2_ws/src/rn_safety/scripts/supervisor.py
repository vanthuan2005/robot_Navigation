#!/usr/bin/env python3
"""Only final velocity/AUTO authority; all decisions execute on the robot."""
import json,math,time,os
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from std_msgs.msg import String,Bool
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from action_msgs.srv import CancelGoal
from lifecycle_msgs.srv import GetState
from runtime_config import RuntimeConfig
from policy import NavigationPolicy

NAV_NODES=('map_server','planner_server','bt_navigator','controller_server','velocity_smoother','collision_monitor')
def scan_check(msg,now,config):
    stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9;age=now-stamp;n=len(msg.ranges);s=config.sensors['scan']
    count=sum(math.isfinite(x) and msg.range_min<=x<=msg.range_max for x in msg.ranges)
    ratio=count/n if n else 0
    reason=('scan_empty' if not n else 'scan_wrong_geometry' if n!=config.sensors['depth']['width'] or not math.isfinite(msg.angle_increment) or msg.angle_increment<=0 or abs(msg.range_min-s['range_min_m'])>1e-4 or abs(msg.range_max-s['range_max_m'])>1e-4 else 'scan_future_stamp' if age<-.05 else 'scan_stale' if age>=s['max_age_s'] else 'scan_low_coverage' if ratio<s['min_valid_fraction'] else '')
    return {'valid':not reason,'reason':reason,'age_s':age,'valid_fraction':ratio,'samples':n,'stamp':stamp}
class Supervisor(Node):
    def __init__(self):
        super().__init__('rn_supervisor');self.config=RuntimeConfig();self.expected=self.config.fingerprint
        l=self.config.limits;g=self.config.geometry
        self.policy=NavigationPolicy(max_speed=l['linear_mps'],max_turn=l['angular_rps'],radius=g['wheel_radius_m'],track=g['wheel_track_m'],runtime_required=True,operator_required=False)
        self.permit=self.create_publisher(Bool,'/base/auto_permit',1);self.command=self.create_publisher(Twist,'/cmd_vel_safe',1);self.status=self.create_publisher(String,'/navigation/status',qos_profile_sensor_data)
        self.arm_client=self.create_client(Trigger,'/base/request_auto');self.idle_client=self.create_client(Trigger,'/base/request_idle')
        self.cancel=[self.create_client(CancelGoal,'/'+t+'/_action/cancel_goal') for t in ['navigate_to_pose','navigate_through_poses','follow_path']]
        self.create_service(Trigger,'/navigation/arm_auto',self.arm);self.create_service(Trigger,'/navigation/stop',self.stop);self.create_service(Trigger,'/navigation/reset_fault',self.reset)
        self.odom={};self.odom_at=-math.inf;self.anchor={};self.anchor_at=-math.inf;self.authorities={};self.authorities_at=-math.inf;self.camera={};self.camera_at=-math.inf
        self.scan={'reason':'scan_missing','valid':False};self.scan_stamp=-math.inf;self.base_ready=False;self.pending_arm=None;self.last_fault='';self.first_fault=None;self.last_status=-math.inf;self.runtime_ready=False;self.runtime_reason='runtime_starting'
        self.states={};self.pending_states={};self.lifecycle_clients={n:self.create_client(GetState,'/'+n+'/get_state') for n in NAV_NODES}
        transient=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String,'/base/status',self.base,transient)
        self.create_subscription(String,'/base/wheel_state_latest',self.wheel,qos_profile_sensor_data)
        self.create_subscription(String,'/base/odometry/status',self.odometry,1)
        self.create_subscription(Bool,'/base/odom_valid',self.odom_valid,1)
        self.create_subscription(String,'/camera/readiness',lambda m:self.json_input('camera',m),1)
        self.create_subscription(String,'/navigation/session_status',lambda m:self.json_input('anchor',m),transient)
        self.create_subscription(String,'/navigation/tf_authorities',lambda m:self.json_input('authorities',m),1)
        self.create_subscription(String,'/navigation/laptop_health',lambda m:self.laptop(m),1)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Twist,'/navigation/collision_checked',self.on_command,1)
        self.create_timer(.5,self.poll_states);self.create_timer(1.,self.check_runtime);self.create_timer(.04,self.tick)
    def json_input(self,key,msg):
        try:setattr(self,key,json.loads(msg.data));setattr(self,key+'_at',time.monotonic())
        except ValueError:pass
    def base(self,msg):
        try:
            d=json.loads(msg.data);age=self.get_clock().now().nanoseconds*1e-9-d['sample_ros_ns']*1e-9
            if not -.02<=age<.15 or d['geometry_id']!=self.config.geometry_id:raise ValueError('base_timestamp_or_geometry')
            self.policy.base(d,time.monotonic());self.base_ready=d.get('auto_ready') is True
        except (KeyError,ValueError,TypeError):self.policy.observe('base',False,time.monotonic())
    def wheel(self,msg):
        try:
            d=json.loads(msg.data);age=self.get_clock().now().nanoseconds*1e-9-d['sample_ros_ns']*1e-9
            self.policy.observe('wheel',-.02<=age<.15 and self.policy.wheel(d['rpm'],d['target_rpm']),time.monotonic())
        except (KeyError,ValueError,TypeError):self.policy.observe('wheel',False,time.monotonic())
    def odometry(self,msg):
        try:self.odom=json.loads(msg.data);self.odom_at=time.monotonic()
        except ValueError:pass
    def odom_valid(self,msg):
        good=msg.data and self.odom.get('source')=='wheel_only' and self.odom.get('geometry_id')==self.config.geometry_id and time.monotonic()-self.odom_at<.35
        self.policy.observe('odom',good,time.monotonic())
    def laptop(self,msg):
        try:
            d=json.loads(msg.data)
            if d.get('config_fingerprint')!=self.expected:raise ValueError('laptop_configuration_differs')
            self.policy.operator(d,time.monotonic(),self.get_clock().now().nanoseconds*1e-9)
        except (ValueError,KeyError,TypeError):self.policy.observe('operator',False,time.monotonic())
    def on_scan(self,msg):
        result=scan_check(msg,self.get_clock().now().nanoseconds*1e-9,self.config)
        if result['stamp']<=self.scan_stamp:result.update(valid=False,reason='scan_repeated_or_reversed_stamp')
        self.scan_stamp=max(self.scan_stamp,result['stamp']);self.scan=result
        if not result['valid'] and self.policy.prepared_at is not None:self.policy.fail(result['reason'])
        self.policy.observe('scan',result['valid'],time.monotonic())
    def on_command(self,msg):
        if any(not math.isfinite(v) or v!=0 for v in (msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y)):self.policy.fail('invalid_command_axes')
        else:self.policy.command_input(msg.linear.x,msg.angular.z,time.monotonic())
    def poll_states(self):
        now=time.monotonic()
        for name,client in self.lifecycle_clients.items():
            if name in self.pending_states:
                if now-self.pending_states[name][0]>1.:
                    client.remove_pending_request(self.pending_states[name][1]);del self.pending_states[name]
                else:continue
            if not client.service_is_ready():continue
            future=client.call_async(GetState.Request());self.pending_states[name]=(now,future)
            def done(f,name=name):
                if name not in self.pending_states or self.pending_states[name][1] is not f:return
                self.pending_states.pop(name,None)
                try:self.states[name]=(f.result().current_state.label=='active',time.monotonic())
                except Exception:self.states[name]=(False,time.monotonic())
            future.add_done_callback(done)
    def check_runtime(self):
        try:
            if not self.config.unchanged():raise ValueError('configuration_or_map_changed_start_new_session')
            expected={'/cmd_vel_safe':'rn_supervisor','/odometry/filtered':'rn_encoder_odometry'}
            for topic,node in expected.items():
                pubs=self.get_publishers_info_by_topic(topic)
                if len(pubs)!=1 or pubs[0].node_name!=node:raise ValueError('unexpected_publisher:'+topic)
            for topic in [self.config.sensors['depth']['image_topic'],self.config.sensors['depth']['camera_info_topic'],'/scan','/base/wheel_state_latest']:
                if len(self.get_publishers_info_by_topic(topic))!=1:raise ValueError('multiple_or_missing_publishers:'+topic)
            self.runtime_ready=True;self.runtime_reason=''
        except (ValueError,OSError,KeyError) as exc:self.runtime_ready=False;self.runtime_reason=str(exc)
    def cancel_goals(self):
        for client in self.cancel:
            if client.service_is_ready():client.call_async(CancelGoal.Request())
    def arm(self,request,response):
        if not self.arm_client.service_is_ready():response.success=False;response.message='base_service_unavailable';return response
        response.success,response.message=self.policy.prepare(time.monotonic())
        if response.success:self.cancel_goals();self.permit.publish(Bool(data=True));self.pending_arm=time.monotonic()+.12
        return response
    def stop(self,request,response):
        self.policy.fail('operator_stop');self.tick();response.success=True;response.message='AUTO revoked; goals canceled';return response
    def reset(self,request,response):
        response.success=self.policy.reset(time.monotonic());response.message='Fault cleared; explicitly arm again' if response.success else 'Stop and restore fresh inputs; unknown motion requires a new session'
        if response.success:self.first_fault=None
        return response
    def tick(self):
        now=time.monotonic();ros=self.get_clock().now().nanoseconds*1e-9
        try:
            age=ros-self.camera['stamp_ns']*1e-9
            camera_ok=self.camera['ready'] is True and -.02<=age<.2 and now-self.camera_at<.2 and self.camera['oldest_age_ns']*1e-9+max(0.,age)<self.config.sensors['depth']['max_age_s']
        except (KeyError,TypeError):camera_ok=False
        anchor_ok=bool(self.anchor.get('ready') is True and now-self.anchor_at<.3 and -.05<=ros-self.anchor.get('stamp',0)<.3 and self.anchor.get('config_fingerprint')==self.expected and self.anchor.get('map_pair_id')==self.config.map_id)
        report=self.authorities
        tf_ok=(now-self.authorities_at<.3 and len(report.get('static_sources',[]))==len(report.get('map_to_odom_sources',[]))==1 and not report.get('dynamic_sources') and len(report.get('odom_to_base_sources',[]))==1 and not report.get('static_odom_sources'))
        nav_ok=all(self.states.get(n,(False,0))[0] and now-self.states[n][1]<1.5 for n in NAV_NODES)
        for name,valid in [('camera',camera_ok),('runtime',self.runtime_ready),('tf',tf_ok and anchor_ok),('remote',nav_ok and anchor_ok)]:self.policy.observe(name,valid,now)
        permit,velocity,reason=self.policy.tick(now)
        if permit and self.pending_arm is not None and now>=self.pending_arm and self.base_ready:
            self.pending_arm=None
            if self.arm_client.service_is_ready():
                session=self.policy.prepared_at;future=self.arm_client.call_async(Trigger.Request())
                def done(f):
                    if self.policy.prepared_at!=session:return
                    try:
                        if not f.result().success:self.policy.fail('base_refused_auto')
                    except Exception:self.policy.fail('base_auto_request_failed')
                future.add_done_callback(done)
            else:self.policy.fail('base_service_unavailable')
        if self.policy.fault:permit=False;velocity=(0.,0.)
        self.permit.publish(Bool(data=permit));cmd=Twist();cmd.linear.x,cmd.angular.z=velocity;self.command.publish(cmd)
        if self.policy.fault and self.policy.fault!=self.last_fault:
            self.first_fault={'reason':self.policy.fault,'stamp':ros,'scan':self.scan,'odometry':self.odom,'authorities':self.authorities,'camera':self.camera}
            self.cancel_goals()
            if self.idle_client.service_is_ready():self.idle_client.call_async(Trigger.Request())
        self.last_fault=self.policy.fault
        if now-self.last_status<.2:return
        self.last_status=now
        def fresh(name,timeout):
            good,t=self.policy.inputs.get(name,(False,-math.inf));return good and 0<=now-t<timeout
        rows={}
        for name,good,why in [('camera',camera_ok,'Depth/CameraInfo thiếu hoặc quá hạn'),('base',fresh('base',.3),'Kết nối ESP32, hình học hoặc trạng thái điều khiển chưa sẵn sàng'),('odom',fresh('wheel',.2) and fresh('odom',.2),self.odom.get('fault') or 'Encoder/odom thiếu hoặc quá hạn'),('scan',fresh('scan',.25),self.scan.get('reason') or 'scan_missing_or_stale'),('localization',anchor_ok,self.anchor.get('reason') or 'Chọn vị trí và hướng bằng 2D Pose Estimate'),('navigation',nav_ok,'Nav2 chưa active'),('runtime',self.runtime_ready and tf_ok,self.runtime_reason or 'TF chưa đủ hoặc trùng nguồn')]:rows[name]={'ready':bool(good),'blocking':True,'reason':'Sẵn sàng' if good else why}
        rows['laptop']={'ready':fresh('operator',.3),'blocking':False,'reason':'Laptop chỉ hiển thị; mất kết nối không hủy đích đã nhận'}
        rows['calibration']={'ready':False,'blocking':False,'reason':'Geometry danh định; cần hiệu chuẩn bánh'}
        self.status.publish(String(data=json.dumps({'armed':self.policy.armed,'permit':permit,'still':self.policy.still,'reason':reason,'fault':self.policy.fault,'readiness':rows,'blocked_reasons':[x['reason'] for x in rows.values() if x['blocking'] and not x['ready']],'scan_diagnostic':self.scan,'first_fault':self.first_fault,'config_fingerprint':self.expected,'session':self.anchor.get('session')},ensure_ascii=False)))
def main():
    rclpy.init();n=Supervisor()
    try:rclpy.spin(n)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        if rclpy.ok():n.permit.publish(Bool(data=False));n.command.publish(Twist())
        n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
