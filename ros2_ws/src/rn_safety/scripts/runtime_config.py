"""Project-local configuration; no database, ROS imports or remembered pose."""
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import zlib
import yaml

FILES=('robot','sensors','navigation','deployment')
def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def canonical(value):return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False)

class RuntimeConfig:
    def __init__(self,root=None):
        self.root=Path(root or os.environ['RN_ROOT']).resolve(strict=True)
        self.raw={name:yaml.safe_load((self.root/'config'/f'{name}.yaml').read_text()) for name in FILES}
        self.robot=self.raw['robot'];self.sensors=self.raw['sensors'];self.navigation=self.raw['navigation'];self.deployment=self.raw['deployment']
        self.geometry=self.robot['geometry'];self.limits=self.robot['limits']
        self.validate()
        self.map_path=self.path(self.deployment['map'])
        self.map_yaml=yaml.safe_load(self.map_path.read_text())
        self.map_manifest=json.loads((self.map_path.parent/'manifest.json').read_text())
        self.verify_map()
        self.map_id=hashlib.sha256(canonical(self.map_manifest).encode()).hexdigest()
        self.fingerprint=hashlib.sha256(canonical({'configuration':self.raw,'map_id':self.map_id}).encode()).hexdigest()
        self.file_hashes={str(self.root/'config'/f'{n}.yaml'):digest(self.root/'config'/f'{n}.yaml') for n in FILES}
    def path(self,value):
        p=(self.root/value).resolve();p.relative_to(self.root);return p
    def validate(self):
        g=self.geometry;l=self.limits;s=self.sensors;d=self.deployment;o=self.navigation['odometry']
        if set(g)!={'wheel_radius_m','wheel_track_m','counts_per_revolution','calibration_status'}:raise ValueError('Invalid geometry fields')
        if not 0<g['wheel_radius_m']<1 or not 0<g['wheel_track_m']<2 or type(g['counts_per_revolution']) is not int or g['counts_per_revolution']<=0:raise ValueError('Invalid geometry')
        for group in (g,l,s['scan'],o):
            for key,value in group.items():
                if isinstance(value,(int,float)) and (isinstance(value,bool) or not math.isfinite(value)):raise ValueError('Non-finite configuration: '+key)
        if not 0<l['linear_mps']<=.1 or not 0<l['angular_rps']<=.25 or l['wheel_rpm']!=30:raise ValueError('Velocity exceeds initial operating envelope')
        scan=s['scan'];depth=s['depth']
        if not .2<=scan['range_min_m']<scan['range_max_m']<=6 or scan['min_valid_fraction']<.7 or scan['min_valid_fraction']>1 or not 0<scan['max_age_s']<=.25:raise ValueError('Invalid/relaxed scan gate')
        if depth['fps']!=15 or depth['width']!=424 or depth['height']!=240 or not 0<depth['max_age_s']<=.30:raise ValueError('Baseline is depth 424x240@15, deadline <=300ms')
        if type(scan['height_pixels']) is not int or not 1<=scan['height_pixels']<=depth['height']:raise ValueError('Invalid scan height')
        if s['serial']['baud'] not in (460800,921600):raise ValueError('Unsupported binary UART baud')
        if type(d['domain_id']) is not int or not 0<=d['domain_id']<=232 or d['laptop_required_for_auto'] is not False:raise ValueError('Jetson must own navigation; laptop is optional')
        if not 0<o['wheel_timeout']<=.2 or not 0<o['max_input_age']<=.15 or not 0<o['max_interval']<=.15:raise ValueError('Odometry deadlines cannot be relaxed')
        if any(o[k]<=0 or not math.isfinite(o[k]) for k in o):raise ValueError('Invalid odometry parameter')
        if 'start_pose' in canonical(self.raw) or 'pose_confirmed' in canonical(self.raw):raise ValueError('Start pose belongs to a live session, not configuration')
        mount=self.robot['camera_mount']
        if any(len(mount[k])!=3 or not all(math.isfinite(x) for x in mount[k]) for k in ['camera_body_to_root_xyz','camera_body_to_root_rpy']):raise ValueError('Invalid camera mount')
    @property
    def geometry_id(self):return zlib.crc32(canonical(self.geometry).encode())
    @property
    def geometry_params(self):return {**{k:self.geometry[k] for k in ['wheel_radius_m','wheel_track_m','counts_per_revolution']},'geometry_id':self.geometry_id}
    def verify_map(self):
        m=self.map_yaml
        if not 0<m['resolution']<1 or len(m['origin'])!=3 or not all(math.isfinite(v) for v in m['origin']):raise ValueError('Invalid map geometry')
        image=(self.map_path.parent/m['image']).resolve();image.relative_to(self.map_path.parent)
        required={self.map_path.name,image.name}
        if not required.issubset(self.map_manifest['files']):raise ValueError('Unpinned map/image')
        for name,expected in self.map_manifest['files'].items():
            p=(self.map_path.parent/name).resolve();p.relative_to(self.map_path.parent)
            if digest(p)!=expected:raise ValueError('Map content differs from manifest: '+name)
    def unchanged(self):
        try:
            self.verify_map()
            return all(digest(p)==h for p,h in self.file_hashes.items())
        except (OSError,ValueError,KeyError):return False
    def nav2_parameters(self):
        p=copy.deepcopy(self.navigation['nav2']);scan=self.sensors['scan'];limit=self.limits
        for role in ['global','local']:
            layer=p[role+'_costmap'][role+'_costmap']['ros__parameters']['obstacle_layer']['scan']
            for key in ['obstacle','raytrace']:
                layer[key+'_min_range']=scan['range_min_m'];layer[key+'_max_range']=scan['range_max_m']
        p['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel']=limit['linear_mps']
        smooth=p['velocity_smoother']['ros__parameters'];smooth['max_velocity']=[limit['linear_mps'],0.,limit['angular_rps']];smooth['min_velocity']=[0.,0.,-limit['angular_rps']]
        p['collision_monitor']['ros__parameters']['source_timeout']=scan['max_age_s']
        return p
    def camera_parameters(self):
        d=self.sensors['depth']
        return {'depth_module.depth_profile':f"{d['width']},{d['height']},{d['fps']}",'enable_depth':True,'enable_color':False,'enable_gyro':False,'enable_accel':False,'unite_imu_method':0,'align_depth.enable':False,'pointcloud.enable':False,'spatial_filter.enable':True,'disparity_filter.enable':False,'decimation_filter.enable':False,'temporal_filter.enable':False,'hole_filling_filter.enable':False,'depth_module.global_time_enabled':True}
    def write_generated(self,folder):
        folder=Path(folder);folder.mkdir(parents=True,exist_ok=True)
        (folder/'nav2.yaml').write_text(yaml.safe_dump(self.nav2_parameters(),sort_keys=False))
        (folder/'geometry.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':self.geometry_params}}))
        return folder/'nav2.yaml'
