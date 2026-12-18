"""Bounded learned residual and unchanged goal/physical-evaluation checks."""
import numpy as np
from echorescue_nav.room_refuge_hybrid_navigation import HybridRefugeAgent

class AdversePolicy:
 def predict(self,obs,deterministic=True):return np.array([-1.,1.,1.]),None

def test_learned_residual_cannot_reverse_clear_waypoint_tracking():
 a=HybridRefugeAgent(AdversePolicy());obs=np.zeros(129);p=np.array([5.,5.,2.]);target=p+[.6,0.,0.]
 command=a.proposal(obs,p,target)
 assert command[0]>.4 and np.linalg.norm(command[1:])<=.025+1e-8 and np.linalg.norm(command)<=.5+1e-8

def test_requested_action_is_not_overridden_by_mission_goal_centering():
 from echorescue_nav.room_traffic_world import make_env
 from echorescue_nav.room_refuge_hybrid_control import install
 class Capture:
  brakes=escapes=unavoidable=0
  def filter(self,command,velocity,*args,**kwargs):self.command=np.asarray(command);return command,False
 e=make_env();install(e,'cpu')
 try:
  e.reset(seed=31010000000);original=e.estimated_pos+np.array([.8,0.,0.]);e.goal=original.copy();e.navigation_target=e.goal.copy();e.shield=Capture()
  _,_,_,_,info=e.step([0.,-.4,0.])
  assert e.shield.command[1]==-.2 and abs(e.shield.command[0])<1e-8
  assert not info['success'] and np.array_equal(e.goal,original)
 finally:e.close()


def test_alternate_inspection_requires_real_room_entry_and_measured_coverage():
 from types import SimpleNamespace
 from echorescue_nav.room_refuge_hybrid import safe_inspection_arrival
 class Coverage:
  visited={2}
  def fractions(self):return [1.,1.,.90]
 task={'rooms':[[[0,0],[3,10]],[[3.3,0],[7,10]],[[7.3,0],[10,10]]]};p=np.array([8.3,8.5,2.]);c=SimpleNamespace(mode='wait',refuge=p.copy());g={'room':2,'position':[8.4,7.,2.]}
 assert safe_inspection_arrival(p,g,task,Coverage(),c)
 c.mode='cruise';assert not safe_inspection_arrival(p,g,task,Coverage(),c)
 c.mode='wait';g['transit']=True;assert not safe_inspection_arrival(p,g,task,Coverage(),c)
 g.pop('transit');assert not safe_inspection_arrival(np.array([6.,8.5,2.]),g,task,Coverage(),c)


def test_portal_staging_cannot_advance_without_observed_free_approach():
 from echorescue_nav.room_refuge_hybrid import portal_approach_arrival
 from echorescue_nav.room_refuge_navigation import RefugePlanner
 rooms=[[[0,0],[3,10]],[[3.3,0],[7,10]],[[7.3,0],[10,10]]];task={'rooms':rooms};p=RefugePlanner(rooms,[3.,7.]);goal={'room':2,'transit':True,'position':[5.5,7.,2.]}
 point=np.array([6.2,7.,2.]);assert not portal_approach_arrival(point,goal,task,p)
 p.seen[:]=True;assert portal_approach_arrival(point,goal,task,p)
 assert not portal_approach_arrival(np.array([6.2,5.,2.]),goal,task,p)


def test_future_actor_overlay_cannot_block_a_timed_escape_at_the_start_cell():
 from types import SimpleNamespace
 from echorescue_nav.room_refuge_hybrid_navigation import HybridRefugePlanner
 from echorescue_nav.dynamic_sensing import Track
 p=HybridRefugePlanner();p.seen[:]=True;position=np.array([5.,5.,2.]);q=Track(np.array([6.2,5.,2.]),np.array([.3,.3,1.]),np.array([-.4,0.,0.]),0.,10)
 q.history=[(-dt,q.centre-q.velocity*dt) for dt in np.arange(9,-1,-1)*.1];p.tracker.tracks=[q];p.frame=SimpleNamespace(stamp=0.)
 assert p.blocked(position)[tuple(p.cell(position))]
 assert not p.static_blocked(position)[tuple(p.cell(position))]
 assert p.tracker.tracks==[q]


def test_no_parking_fallback_uses_timed_observed_free_escape(monkeypatch):
 from types import SimpleNamespace
 from echorescue_nav.room_refuge_hybrid_navigation import HybridRefugePlanner,HybridTrafficCoordinator
 from echorescue_nav.room_refuge_navigation import TrafficCoordinator,forecast
 from echorescue_nav.dynamic_sensing import Track
 p=HybridRefugePlanner();p.seen[:]=True;position=np.array([5.,5.,2.]);q=Track(np.array([3.,5.,2.]),np.array([.3,.3,1.]),np.array([.4,0.,0.]),0.,10)
 q.history=[(-dt,q.centre-q.velocity*dt) for dt in np.arange(9,-1,-1)*.1];p.tracker.tracks=[q];p.frame=SimpleNamespace(stamp=0.)
 monkeypatch.setattr(TrafficCoordinator,'select_refuge',lambda *args,**kwargs:None)
 c=HybridTrafficCoordinator();target=c.select_refuge(position,np.array([8.,5.,2.]),p,[q],0.,np.zeros(3))
 assert target is not None and c.transit_only and target[0]>position[0]
 command=.5*(target-position)/np.linalg.norm(target-position)
 assert forecast(position,np.zeros(3),command,[q],0.)>=.85
