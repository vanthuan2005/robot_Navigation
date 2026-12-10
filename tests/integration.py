#!/usr/bin/env python3
"""Real RN/Nav2 processes with PTY MCU and synthetic depth. No hardware/network."""
from array import array
import json,math,os,pty,select,shutil,signal,struct,subprocess,sys,tempfile,threading,time
from pathlib import Path
if set(os.listdir('/sys/class/net'))!={'lo'} or os.environ.get('ROS_DOMAIN_ID')=='42':raise SystemExit('Requires --network none and a non-production ROS_DOMAIN_ID')
import yaml
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped,TransformStamped
from sensor_msgs.msg import Image,CameraInfo
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster
from ament_index_python.packages import get_package_prefix
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'ros2_ws/src/rn_base/scripts'),str(ROOT/'ros2_ws/src/rn_safety/scripts')]
from base_protocol import Decoder,Packet,Type,Mode,CAPABILITIES,VERSION
from base_host import HELLO,STATUS,WHEELS
from runtime_config import RuntimeConfig

class MCU:
 def __init__(self,geometry):
  self.master,self.slave=pty.openpty();os.set_blocking(self.master,False);self.path=os.ttyname(self.slave);assert self.path.startswith('/dev/pts/');self.geometry=geometry;self.mode=Mode.IDLE;self.host=0;self.nonce=0;self.seq=0;self.wheels=True;self.moving=False;self.count=0;self.stop=threading.Event();self.start=time.monotonic();self.error=None;self.thread=threading.Thread(target=self.loop,daemon=True);self.thread.start()
 def send(self,kind,payload):
  self.seq+=1;os.write(self.master,Packet(kind,self.seq,7,int((time.monotonic()-self.start)*1000)&0xffffffff,payload).encode())
 def loop(self):
  decoder=Decoder();last_wheel=last_status=last_hello=0
  try:
   while not self.stop.wait(.002):
    now=time.monotonic()
    if select.select([self.master],[],[],0)[0]:
     data=os.read(self.master,4096)
     for packet in decoder.feed(data):
      self.host=packet.session
      if packet.type==Type.MODE_REQUEST:
       mode,nonce=struct.unpack('<BI',packet.payload);self.mode=Mode(mode);self.nonce=nonce
      elif packet.type==Type.HEARTBEAT and self.mode==Mode.AUTO and not packet.payload[4]:self.mode=Mode.IDLE;self.nonce=0
    if now-last_hello>=.5:self.send(Type.HELLO,HELLO.pack(VERSION,VERSION,CAPABILITIES));last_hello=now
    if self.wheels and now-last_wheel>=.02:
     if self.moving:self.count+=1
     self.send(Type.WHEEL_STATE,WHEELS.pack(self.count,self.count,909 if self.moving else 0,909 if self.moving else 0,0,0,self.mode,65,0));last_wheel=now
    if now-last_status>=.1:self.send(Type.MODE_STATUS,STATUS.pack(self.geometry,self.host,self.nonce,self.mode,65,0));last_status=now
  except Exception as e:self.error=str(e)
 def close(self):self.stop.set();self.thread.join(2);os.close(self.master);os.close(self.slave)

def main():
 out=ROOT/'reports/integration';out.mkdir(parents=True,exist_ok=True);children=[];logs=[];result={'hardware_accessed':False,'network':'none','real_uart':False,'tests':[]};mcu=None
 with tempfile.TemporaryDirectory(prefix='rn-integration-') as folder:
  root=Path(folder)
  for name in ['config','maps']:shutil.copytree(ROOT/name,root/name)
  mcu=MCU(RuntimeConfig(ROOT).geometry_id);p=root/'config/sensors.yaml';s=yaml.safe_load(p.read_text());s['serial']['port']=mcu.path;p.write_text(yaml.safe_dump(s,sort_keys=False));os.environ['RN_ROOT']=str(root);os.environ['RN_SESSION_ID']='integration';os.environ.pop('RN_ENCODER_CPUSET',None);config=RuntimeConfig(root)
  rclpy.init();node=rclpy.create_node('rn_fixture');latest={};subs=[]
  for topic in ['/navigation/status','/navigation/session_status','/base/status','/base/odometry/status']:
   qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL) if topic in ['/base/status','/navigation/session_status'] else qos_profile_sensor_data if topic=='/navigation/status' else 1
   def receive(m,t=topic):latest[t]=json.loads(m.data)
   subs.append(node.create_subscription(String,topic,receive,qos))
  image_pub=node.create_publisher(Image,s['depth']['image_topic'],1);info_pub=node.create_publisher(CameraInfo,s['depth']['camera_info_topic'],1);pose_pub=node.create_publisher(PoseWithCovarianceStamped,'/initialpose',1)
  tf=StaticTransformBroadcaster(node);mount=TransformStamped();mount.header.frame_id='camera_link';mount.child_frame_id='camera_depth_frame';mount.transform.rotation.w=1.;optical=TransformStamped();optical.header.frame_id='camera_depth_frame';optical.child_frame_id='camera_depth_optical_frame';optical.transform.rotation.x=-.5;optical.transform.rotation.y=.5;optical.transform.rotation.z=-.5;optical.transform.rotation.w=.5;tf.sendTransform([mount,optical])
  # ROS accepts array('B') directly; assigning bytes validates every pixel in Python.
  # Precompute both frames so the Nano fixture can sustain its advertised 15 Hz.
  depth_frames={good:array('B',struct.pack('<H',1000 if good else 0)*(424*240)) for good in (True,False)}
  enabled=True;good_depth=True;last_image=0
  def spin(seconds):
   nonlocal last_image
   until=time.monotonic()+seconds
   while time.monotonic()<until:
    now=time.monotonic()
    if mcu.error:raise RuntimeError('MCU simulator: '+mcu.error)
    if enabled and now-last_image>=1/15:
     last_image=now;m=Image();m.header.stamp=node.get_clock().now().to_msg();m.header.frame_id='camera_depth_optical_frame';m.height=240;m.width=424;m.encoding='16UC1';m.step=848;m.data=depth_frames[good_depth]
     info=CameraInfo();info.header=m.header;info.width=424;info.height=240;info.k=[240.,0.,211.5,0.,240.,119.5,0.,0.,1.];info.p=[240.,0.,211.5,0.,0.,240.,119.5,0.,0.,0.,1.,0.];info.r=[1.,0.,0.,0.,1.,0.,0.,0.,1.];info.distortion_model='plumb_bob';info.d=[0.,0.,0.,0.,0.]
     image_pub.publish(m);info_pub.publish(info)
    rclpy.spin_once(node,timeout_sec=.005)
  def wait(predicate,label,seconds=25):
   until=time.monotonic()+seconds
   while time.monotonic()<until:
    spin(.05)
    if predicate():return
    dead=[p.returncode for p in children if p.poll() is not None]
    if dead:raise RuntimeError('Child exited: '+str(dead))
   raise AssertionError(label+' latest='+json.dumps(latest))
  def call(path):
   client=node.create_client(Trigger,path);wait(lambda:client.service_is_ready(),'service unavailable '+path,5);future=client.call_async(Trigger.Request());wait(lambda:future.done(),'service timeout '+path,5);response=future.result();node.destroy_client(client);return response
  def require_service(path):
   response=call(path)
   assert response.success, path+': '+response.message
  def ready():return latest.get('/navigation/status',{}).get('blocked_reasons')==[]
  def armed():return latest.get('/navigation/status',{}).get('armed') is True
  def add_test(label):result['tests'].append(label);print('PASS '+label,flush=True)
  def launch(name,args):
   log=(out/(name+'.log')).open('w');logs.append(log);children.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,env=os.environ.copy()))
  try:
   launch('depth_health',[str(Path(get_package_prefix('rn_sensors'))/'lib/rn_sensors/depth_health')])
   launch('stack',['ros2','launch','rn_bringup','jetson.launch.py'])
   wait(lambda:latest.get('/navigation/status',{}).get('readiness',{}).get('odom',{}).get('ready'),'encoder readiness')
   assert not armed();assert not latest['/navigation/session_status']['ready'];assert not call('/navigation/arm_auto').success
   add_test('No remembered pose; AUTO refused before manual anchor')
   mcu.moving=True;spin(1.);mcu.moving=False;spin(2.3)
   assert latest['/base/odometry/status']['pose']['x']>.02
   pose=PoseWithCovarianceStamped();pose.header.stamp=node.get_clock().now().to_msg();pose.header.frame_id='map';pose.pose.pose.position.x=.7473960518836975;pose.pose.pose.position.y=-.1743919849395752;pose.pose.pose.orientation.w=1.;pose_pub.publish(pose)
   wait(ready,'manual anchor + Nav2 readiness',35);assert not armed();assert not latest['/navigation/status']['permit']
   selected=latest['/navigation/session_status']['transform'];relative=latest['/base/odometry/status']['pose'];assert abs(selected[0]+relative['x']-.7473960518836975)<.001
   assert latest['/base/odometry/status']['executor_model']=='dedicated_input_publication';assert latest['/base/odometry/status']['wheel_clock_model_version']==2
   add_test('Actual binary UART, native encoder, depth scan, static anchor and Nav2 become ready')
   require_service('/navigation/arm_auto');wait(armed,'explicit AUTO handshake');assert mcu.mode==Mode.AUTO, 'Simulator mode at AUTO acknowledgement: '+mcu.mode.name
   add_test('Explicit AUTO request completes fresh permit/nonce/MCU handshake in simulation')
   enabled=False;start=time.monotonic();wait(lambda:not armed(),'depth loss must revoke AUTO',1.5);assert time.monotonic()-start<.8
   wait(lambda:mcu.mode==Mode.IDLE,'MCU idle after data loss',2);assert latest['/base/odometry/status']['valid']
   enabled=True;wait(ready,'depth recovery');assert latest['/navigation/status']['fault'];assert not armed();assert call('/navigation/reset_fault').success;spin(.3);assert not armed()
   add_test('Depth/scan loss stops AUTO; recovery and reset never silently rearm')
   require_service('/navigation/arm_auto');wait(armed,'AUTO second request');good_depth=False
   wait(lambda:latest['/navigation/status'].get('fault')=='scan_low_coverage','NaN scan must report low coverage',2)
   assert latest['/navigation/status']['scan_diagnostic']['age_s']<.25;good_depth=True;wait(ready,'valid scan recovery');wait(lambda:mcu.mode==Mode.IDLE,'MCU idle',2);assert call('/navigation/reset_fault').success
   add_test('Fresh all-NaN scan is rejected as low coverage, not timestamp loss')
   require_service('/navigation/arm_auto');wait(armed,'AUTO third request');duplicate=TransformStamped();duplicate.header.frame_id='map';duplicate.child_frame_id='odom';duplicate.transform.rotation.w=1.;tf.sendTransform([mount,optical,duplicate]);wait(lambda:not armed(),'duplicate TF must stop',2)
   add_test('A second map->odom publisher inhibits AUTO')
   mcu.wheels=False;wait(lambda:latest['/base/odometry/status'].get('unknown_motion') is True,'encoder loss must latch',2);wait(lambda:latest['/navigation/session_status'].get('reason')=='odometry_reference_lost_start_new_session','anchor reference loss',2);mcu.wheels=True;spin(1.);assert not call('/navigation/reset_fault').success;assert not latest['/base/odometry/status']['valid']
   add_test('Encoder gap invalidates manual anchor; restoring samples cannot clear unknown motion')
   launch('diagnostics',['python3',str(ROOT/'tools/diagnose_ros.py'),'--seconds','2','--output',str(out/'diagnostics')]);spin(2.5);assert (out/'diagnostics/continuity.csv').is_file()
   result['status']='PASS';result['latest']=latest
  except Exception as e:
   result.update(status='FAIL',error=repr(e),latest=latest);raise
  finally:
   for child in children:
    if child.poll() is None:
     os.killpg(child.pid,signal.SIGINT)
   for child in children:
    try:child.wait(8)
    except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
   mcu.close()
   for log in logs:log.close()
   (out/'report.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
