"""Actual existing application IPC tests; synthetic sensor packets only."""
import json,math,time,unittest
from pathlib import Path
from application import launch_app

SETTINGS=dict(track_id=1,lock_generation=1,robot_id='fixture',source_id='pi')
SAFETY=dict(bearing_deadband_deg=5,forward_stop_distance_m=1.,forward_resume_distance_m=1.1,corridor_half_width_m=.20,max_forward_gap_deg=6.,rotate_threshold_deg=10.)
class IntegrationTests(unittest.TestCase):
 def setUp(self):
  self.p,self.c=launch_app(Path(__file__).with_name('integrated_controller.py'),None,300000000)
  self.token=self.call('open',binding=dict(source='pi',epoch=1,target_id=1,generation=1),settings=SETTINGS,safety=SAFETY)['token'];self.seq=0
 def tearDown(self):
  if self.p.is_alive():self.call('shutdown')
  self.p.join(3);self.c.close()
 def call(self,action,**kw):
  self.c.send(dict(action=action,**kw));assert self.c.poll(5);return self.c.recv()
 def sensors(self,blocked=False):
  now=time.time_ns();scan=dict(stamp_ns=now,frame_id='scan',angle_min=-math.pi,angle_increment=2*math.pi/720,range_min=.1,range_max=10.,scan_time=.1,time_increment=.0001,ranges=[.5 if blocked else 3.]*720,receive_ns=now,received=time.monotonic(),base_from_scan=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]])
  self.call('local_sensors',token=self.token,scan=scan,rpm=[0.,0.],watchdog=[5,5])
 def send(self,h=.4,quality=None):
  self.seq+=1;w=h*.4
  o=dict(schema_version=1,source='pi',source_epoch=1,target_id=1,lock_generation=1,sequence=self.seq,frame_sequence=self.seq,status='valid',bbox_xyxy=[.5-w/2,.3,.5+w/2,.3+h],confidence=.9,capture_clock_id='unverified',capture_time_ns=1,publish_time_ns=2,range_m=None,bearing_rad=None)
  return self.call('receive_v1',token=self.token,payload=json.dumps(o),quality=quality)
 def test_missing_w1_quality_stops(self):
  self.sensors()
  for _ in range(6):self.send();time.sleep(.045)
  s=self.call('snapshot');self.assertEqual(s['diagnostics']['policy']['reason'],'quality_unknown_or_ambiguous');self.assertEqual(s['diagnostics']['internal_intent'],(0.,0.));self.assertTrue(all(x==[0.,0.] for x in s['outputs']))
 def test_explicit_fixture_quality_internal_only(self):
  q=dict(fully_visible=True,pose_stable=True,size_certain=True)
  for _ in range(6):self.sensors();self.send(quality=q);time.sleep(.045)
  for h in (.38,.36,.34,.34,.34):self.sensors();self.send(h,q);time.sleep(.01)
  s=self.call('snapshot');self.assertGreater(s['diagnostics']['internal_intent'][0],0);self.assertEqual(s['diagnostics']['published'],(0.,0.))
  self.sensors(True);self.assertEqual(self.call('snapshot')['diagnostics']['internal_intent'],(0.,0.))
  self.call('eof');self.assertIsNone(self.call('snapshot')['latest'])
 def test_existing_assembly_replay(self):
  import tempfile,subprocess,sys,os
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);packets=[]
   for i in range(3):
    packets.append(dict(schema_version=1,source='pi',source_epoch=1,target_id=1,lock_generation=1,sequence=i+1,frame_sequence=i+1,status='valid',bbox_xyxy=[.4,.3,.6,.7],confidence=.9,capture_clock_id='unknown',capture_time_ns=1,publish_time_ns=2,range_m=None,bearing_rad=None))
   (root/'input.jsonl').write_text('\n'.join(json.dumps(x) for x in packets)+'\n')
   (root/'open.json').write_text(json.dumps(dict(settings=SETTINGS,safety=SAFETY)))
   env=dict(os.environ,PFV2_LOCAL_OPEN_CONFIG=str(root/'open.json'))
   result=subprocess.run([sys.executable,str(Path(__file__).with_name('assembly.py')),'--replay',str(root/'input.jsonl'),'--controller-module',str(Path(__file__).with_name('integrated_controller.py')),'--source','pi','--epoch','1','--target-id','1','--generation','1','--session-state',str(root/'state.json'),'--output',str(root/'result'),'--seconds','2'],env=env,capture_output=True,text=True,timeout=10)
   self.assertEqual(result.returncode,0,result.stderr)
   summary=json.loads((root/'result/assembly-summary.json').read_text());self.assertEqual(summary['submitted'],3);self.assertIsNone(summary['final']['latest'])
 def test_independent_expiry(self):
  self.sensors();self.send();time.sleep(.35);s=self.call('snapshot');self.assertIsNone(s['latest']);self.assertIsNone(s['token'])

if __name__=='__main__':unittest.main()
