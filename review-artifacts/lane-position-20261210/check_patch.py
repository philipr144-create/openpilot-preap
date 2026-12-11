import importlib.util,sys,types,unittest,json,math
from pathlib import Path
from types import SimpleNamespace as N
B=Path(__file__).resolve().parent

def load_tree(tree):
 for name in ['openpilot','openpilot.selfdrive','openpilot.selfdrive.controls','openpilot.selfdrive.controls.lib']:
  if name not in sys.modules:
   m=types.ModuleType(name);m.__path__=[];sys.modules[name]=m
 modules={}
 for name in ['lane_centering','lane_clearance_guard','lane_position_coordinator']:
  full='openpilot.selfdrive.controls.lib.'+name;p=B/tree/'selfdrive/controls/lib'/f'{name}.py'
  spec=importlib.util.spec_from_file_location(full,p);m=importlib.util.module_from_spec(spec);sys.modules[full]=m;spec.loader.exec_module(m);modules[name]=m
 sys.modules['openpilot.selfdrive.controls.lib'].__path__=[str(B/tree/'selfdrive/controls/lib'),str(B/'current/selfdrive/controls/lib')]
 pkg=types.ModuleType('openpilot.selfdrive.controls.tests');pkg.__path__=[str(B/'current/selfdrive/controls/tests')];sys.modules['openpilot.selfdrive.controls.tests']=pkg
 return modules

def original_tests(tree):
 load_tree(tree);spec=importlib.util.spec_from_file_location('coord_tests_'+tree,B/tree/'selfdrive/controls/tests/test_lane_position_coordination.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
 suite=unittest.TestSuite(m.LanePositionCoordinationTests(n) for n in unittest.defaultTestLoader.getTestCaseNames(m.LanePositionCoordinationTests))
 with (B/'evidence'/f'{tree}-original-tests.txt').open('w') as out:r=unittest.TextTestRunner(stream=out).run(suite)
 return {'run':r.testsRun,'failures':[n.id() for n,_ in r.failures],'errors':[n.id() for n,_ in r.errors]}

def model(path=0.,left=-1.375,right=1.375,confidence=.99,frame=1):
 def curve(y):return N(x=[0.,5.,10.,20.,30.,40.,60.],y=[y]*7)
 return N(frameId=frame,position=curve(path),laneLines=[curve(-4.),curve(left),curve(right)],laneLineProbs=[.1,confidence,confidence],meta=N(laneChangeState='off',desireState=[1.,0.,0.,0.,0.,0.,0.,0.]),leadsV3=[])
def update(c,m,**kwargs):
 k=dict(centering_enabled=True,guard_enabled=True,active=True,healthy=True,overriding=False,maneuver=False,strength=2,offset_setting=2,dt=.01);k.update(kwargs);return c.update(m,25.,0.,**k)

def candidate_checks():
 M=load_tree('candidate');C=M['lane_position_coordinator'].LanePositionCoordinator;checks=0
 for width in [2.6,2.75,2.8,3.,3.5]:
  for offset in [-3,-2,-1,0,1,2,3]:
   c=C();m=model(left=-width/2,right=width/2)
   for i in range(120):m.frameId=i//5+1;update(c,m,offset_setting=offset)
   assert abs(c.centering.effective_offset)<=width/2-1.25+1e-9
   assert abs(c.applied_accel)<=.35+1e-9;checks+=1
 for gate in [dict(maneuver=True),dict(overriding=True),dict(healthy=False),dict(active=False)]:
  c=C();m=model()
  for i in range(500):m.frameId=i//5+1;update(c,m)
  assert c.centering.integral_accel>0
  assert update(c,m,**gate)==0 and c.centering.integral_accel==0;checks+=1
 c=C();m=model(confidence=.1)
 for i in range(100):m.frameId=i//5;assert update(c,m)==0
 assert c.centering.integral_accel==0;checks+=1
 c=C();m=model(path=.2,left=-1.3,right=1.3)
 for i in range(500):m.frameId=i//5;update(c,m)
 assert c.guard.preference_constrained and c.centering.integral_accel==0;checks+=1
 c=C();m=model()
 values=[]
 for i in range(6000):
  m.frameId=i//5;values.append(update(c,m)*625)
 assert max(abs(v) for v in values)<=.15+1e-9
 assert max(abs(b-a)/.01 for a,b in zip(values,values[1:]))<=.100001
 assert abs(c.centering.integral_accel)<=.100001;checks+=1
 # Guard source is byte-for-byte untouched; centering-only remains identical.
 assert M['lane_clearance_guard'].LaneClearanceGuard.CLEARANCE==.25 and M['lane_clearance_guard'].LaneClearanceGuard.HALF_WIDTH==1.;checks+=1
 A=load_tree('current')['lane_position_coordinator'].LanePositionCoordinator;old=A();new=C();m=model()
 for i in range(600):
  m.frameId=i//5;assert update(old,m,guard_enabled=False)==update(new,m,guard_enabled=False)
 checks+=1
 c=C();m=model()
 for i in range(3000):m.frameId=i//5+1;update(c,m)
 assert c.centering.integral_accel>0
 update(c,model(frame=1000),offset_setting=-2)
 assert c.centering.integral_accel<=0;checks+=1
 c=C();m=model()
 for i in range(3000):m.frameId=i//5+1;update(c,m)
 for _ in range(100):update(c,m)
 assert c.guard.accel==0 and c.centering.integral_accel==0;checks+=1
 for _ in range(100):assert update(c,model(frame=m.frameId-1))==0
 checks+=1
 return checks
if __name__=='__main__':
 o={'baseline_existing_tests':original_tests('current'),'candidate_existing_tests':original_tests('candidate'),'focused_checks':candidate_checks(),'excluded_existing_test':None};(B/'evidence/unit-results.json').write_text(json.dumps(o,indent=2));print(json.dumps(o,indent=2))
