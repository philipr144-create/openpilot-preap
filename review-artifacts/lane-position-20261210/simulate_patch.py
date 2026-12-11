"""Synthetic road-frame point-mass stress test; not a vehicle/model validation."""
from check_patch import load_tree
from types import SimpleNamespace as N
from pathlib import Path
import json,collections
B=Path(__file__).resolve().parent

def trial(tree,width,speed,delay,model_gain):
 C=load_tree(tree)['lane_position_coordinator'].LanePositionCoordinator;c=C();q=-.10;qd=0.;queue=collections.deque([0.]*max(1,round(delay/.01)),maxlen=max(1,round(delay/.01)));max_q=q;min_q=q;peak=0.
 for i in range(12000):
  base=-model_gain*q-1.0*qd
  xs=[0.,5.,10.,15.,20.,25.,30.,35.,40.,50.,60.]
  def curve(ys):return N(x=xs,y=ys)
  m=N(frameId=i//5,position=curve([.5*base*(x/speed)**2 for x in xs]),laneLines=[curve([-4.]*len(xs)),curve([-width/2-q-qd*x/speed for x in xs]),curve([width/2-q-qd*x/speed for x in xs])],laneLineProbs=[.1,.99,.99],meta=N(laneChangeState='off',desireState=[1.,0.,0.,0.,0.,0.,0.,0.]),leadsV3=[])
  extra=c.update(m,speed,base/speed**2,centering_enabled=True,guard_enabled=True,active=True,healthy=True,overriding=False,maneuver=False,strength=2,offset_setting=2,dt=.01)*speed**2
  applied=queue[0];queue.append(extra);qdd=base+applied;qd+=qdd*.01;q+=qd*.01;max_q=max(max_q,q);min_q=min(min_q,q);peak=max(peak,abs(extra))
 return dict(width=width,speed=speed,delay=delay,model_gain=model_gain,final_offset=q,extreme_offsets=[min_q,max_q],peak_accel=peak,feasible_target=min(.23,width/2-1.25))
if __name__=='__main__':
 rows=[]
 for width,speed,delay,gain in [(2.75,25.,0.,.4),(2.75,25.,.3,.4),(3.5,25.,.3,.4),(3.5,30.,.3,.7)]:
  a=trial('current',width,speed,delay,gain);b=trial('candidate',width,speed,delay,gain);rows.append(dict(baseline=a,candidate=b));print(a['final_offset'],b['final_offset'],b['feasible_target'])
  assert b['peak_accel']<=.350001
  assert max(abs(x) for x in b['extreme_offsets'])<width/2-1.
 (B/'evidence/synthetic-loop-results.json').write_text(json.dumps({'cases':rows,'scope':'120-second synthetic second-order path-feedback model with delay. Does not validate openpilot neural feedback, tire/vehicle dynamics or real body clearance.'},indent=2))
