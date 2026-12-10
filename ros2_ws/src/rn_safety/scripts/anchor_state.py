"""Planar anchor calculation and per-session odometry reference binding."""
import math

def wrap(x):return math.atan2(math.sin(x),math.cos(x))
def map_from_odom(map_base,odom_base):
    mx,my,ma=map_base;ox,oy,oa=odom_base;a=wrap(ma-oa)
    return (mx-math.cos(a)*ox+math.sin(a)*oy,my-math.sin(a)*ox-math.cos(a)*oy,a)
def validate_pose(frame,stamp,now,position,rotation):
    if frame!='map' or not -.05<=now-stamp<1.:raise ValueError('initial_pose_stale_or_wrong_frame')
    if not all(math.isfinite(x) for x in (*position,*rotation)):raise ValueError('initial_pose_nonfinite')
    x,y,z=position;qx,qy,qz,qw=rotation
    if abs(z)>.01 or abs(qx)+abs(qy)>1e-4 or abs(sum(v*v for v in rotation)-1.)>1e-3:raise ValueError('initial_pose_not_planar')
    return (x,y,math.atan2(2*qw*qz,1-2*qz*qz))
def context_identity(d):
    identity=(d['odometry_session'],d['epoch'],d['pipeline']['wheel_path']['boot_id'])
    if not isinstance(identity[0],str) or not identity[0] or any(type(x) is not int or x<0 for x in identity[1:]):raise ValueError('Invalid odometry identity')
    return identity
class AnchorState:
    def __init__(self):self.identity=None;self.transform=None;self.failed='';self.context=None
    def observe_context(self,d):
        identity=context_identity(d)
        if self.identity is not None and (self.identity!=identity or d.get('unknown_motion') is True):self.failed='odometry_reference_lost_start_new_session'
        self.context=d
    def select(self,map_base,odom_base):
        if self.failed:raise ValueError(self.failed)
        if self.transform is not None:raise ValueError('anchor_already_selected_start_new_session')
        if not self.context or self.context.get('valid') is not True or self.context.get('unknown_motion') is not False or self.context.get('fault'):raise ValueError('odometry_not_ready')
        self.identity=context_identity(self.context);self.transform=map_from_odom(map_base,odom_base);return self.transform
