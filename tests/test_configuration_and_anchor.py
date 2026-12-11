import copy,json,math,shutil,sys,tempfile,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'ros2_ws/src/rn_safety/scripts'))
from runtime_config import RuntimeConfig
from anchor_state import AnchorState,map_from_odom,validate_pose
from policy import NavigationPolicy
class ConfigurationTests(unittest.TestCase):
 def test_map_without_database_and_nominal_contract(self):
  c=RuntimeConfig(ROOT);self.assertEqual(c.geometry_id,3136922388);self.assertTrue(c.unchanged());self.assertFalse(list((ROOT/'maps').rglob('*.db')))
 def test_relocation_and_map_tamper(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)
   for name in ['config','maps']:shutil.copytree(ROOT/name,p/name)
   c=RuntimeConfig(p);self.assertEqual(c.fingerprint,RuntimeConfig(ROOT).fingerprint)
   (p/'maps/active/ban_do.pgm').write_bytes((p/'maps/active/ban_do.pgm').read_bytes()+b'x')
   self.assertFalse(c.unchanged())
   with self.assertRaises(ValueError):RuntimeConfig(p)
 def test_scan_and_costmap_have_one_source(self):
  c=RuntimeConfig(ROOT);c.sensors['scan']['range_max_m']=4.;p=c.nav2_parameters()
  for side in ['global','local']:
   source=p[side+'_costmap'][side+'_costmap']['ros__parameters']['obstacle_layer']['scan'];self.assertEqual(source['obstacle_max_range'],4.);self.assertEqual(source['raytrace_max_range'],4.)
 def test_bad_limits_and_pose_persistence_are_rejected(self):
  c=RuntimeConfig(ROOT);c.limits['linear_mps']=.5
  with self.assertRaises(ValueError):c.validate()
  c=RuntimeConfig(ROOT);c.sensors['scan']['min_valid_fraction']=.5
  with self.assertRaises(ValueError):c.validate()
  c=RuntimeConfig(ROOT);c.deployment['start_pose']=[1,2,3]
  with self.assertRaises(ValueError):c.validate()
class AnchorTests(unittest.TestCase):
 def context(self,**kw):return dict(odometry_session='session1',epoch=0,pipeline={'wheel_path':{'boot_id':7}},valid=True,unknown_motion=False,fault='',**kw)
 def test_nonzero_odometry_is_included_in_anchor(self):
  x,y,a=map_from_odom((5,3,math.pi),(2,1,math.pi/2));self.assertAlmostEqual(x,6);self.assertAlmostEqual(y,1);self.assertAlmostEqual(a,math.pi/2)
 def test_new_session_has_no_remembered_pose(self):
  s=AnchorState();self.assertIsNone(s.transform);s.observe_context(self.context());s.select((1,2,.1),(0,0,0))
  with self.assertRaises(ValueError):s.select((1,2,.1),(0,0,0))
  self.assertIsNone(AnchorState().transform)
 def test_reset_reboot_and_unknown_motion_invalidate_anchor(self):
  for change in [{'epoch':1},{'odometry_session':'new'},{'pipeline':{'wheel_path':{'boot_id':8}}},{'unknown_motion':True}]:
   s=AnchorState();d=self.context();s.observe_context(d);s.select((1,2,0),(0,0,0));d.update(change);s.observe_context(d);self.assertTrue(s.failed)
 def test_stale_or_nonplanar_pose_is_rejected(self):
  for args in [('odom',10,10,(1,2,0),(0,0,0,1)),('map',8,10,(1,2,0),(0,0,0,1)),('map',10,10,(1,2,0),(.1,0,0,1))]:
   with self.assertRaises(ValueError):validate_pose(*args)
class SafetyTests(unittest.TestCase):
 def test_auto_exit_releases_consent_without_navigation_fault(self):
  for mode in ['IDLE','MANUAL']:
   p=self.armed();p.command_input(.05,0,1.02)
   p.base({'link':True,'geometry_matches':True,'protocol_compatible':True,'auto_enabled':True,'flags':66,'ps3_optional':True,'mode':mode},1.03)
   self.assertEqual(p.fault,'');self.assertFalse(p.armed);self.assertIsNone(p.prepared_at)
   self.assertEqual(p.tick(1.04)[:2],(False,(0.,0.)))
   # An unsolicited AUTO report cannot restore the old motion consent.
   p.base({'link':True,'geometry_matches':True,'protocol_compatible':True,'auto_enabled':True,'flags':66,'ps3_optional':True,'mode':'AUTO'},1.05)
   self.assertFalse(p.armed);self.assertFalse(p.tick(1.06)[0])
 def test_estop_still_faults_after_auto_exit_change(self):
  p=self.armed()
  p.base({'link':True,'geometry_matches':True,'protocol_compatible':True,'auto_enabled':True,'flags':70,'ps3_optional':True,'mode':'ESTOP'},1.03)
  self.assertEqual(p.fault,'base_invalid');self.assertFalse(p.tick(1.04)[0])
 def test_optional_ps3_uses_advertised_firmware_capability(self):
  p=NavigationPolicy();self.healthy(p,1)
  d={'link':True,'geometry_matches':True,'protocol_compatible':True,'auto_enabled':True,'flags':66,'mode':'IDLE','ps3_optional':True}
  p.base(d,1);self.assertTrue(p.prepare(1)[0])
  for extra in [4,32,128]:
   q=NavigationPolicy();self.healthy(q,1);q.base(dict(d,flags=66|extra),1);self.assertFalse(q.prepare(1)[0])
  q=NavigationPolicy();self.healthy(q,1);q.base(dict(d,ps3_optional=False),1);self.assertFalse(q.prepare(1)[0])
 def healthy(self,p,t):
  for name in ['wheel','odom','scan','tf','remote','camera','runtime']:p.observe(name,True,t)
  p.wheel([0,0],[0,0]);p.base({'link':True,'geometry_matches':True,'protocol_compatible':True,'auto_enabled':True,'flags':65,'mode':'AUTO' if p.armed else 'IDLE'},t)
 def armed(self):
  p=NavigationPolicy(runtime_required=True,operator_required=False,max_turn=.25);self.healthy(p,1);self.assertTrue(p.prepare(1)[0]);p.base({'link':True,'geometry_matches':True,'protocol_compatible':True,'auto_enabled':True,'flags':65,'mode':'AUTO'},1.01);return p
 def test_network_loss_does_not_remove_local_permission(self):
  p=self.armed()
  for i in range(1,50):
   t=1+i*.04;self.healthy(p,t);p.observe('operator',False,t);p.command_input(.05,0,t);self.assertTrue(p.tick(t)[0])
 def test_input_loss_is_latched_until_explicit_reset(self):
  for name in ['wheel','odom','scan','tf','remote','camera','runtime']:
   p=self.armed();p.observe(name,False,1.03);self.assertFalse(p.tick(1.04)[0]);self.healthy(p,1.05);self.assertFalse(p.prepare(1.05)[0])
 def test_reverse_and_blind_spin_never_reach_base(self):
  p=self.armed();p.command_input(0,.2,1.02);self.assertEqual(p.tick(1.03)[1],(0.,0.));p.command_input(-.01,0,1.04);self.assertTrue(p.fault)
