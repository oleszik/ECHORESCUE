import numpy as np
from echorescue_nav.search_return import MissionPlan,SearchExecutive,DistressBeacon

def test_search_requires_distinct_fresh_signal_and_return_before_complete():
 e=SearchExecutive(MissionPlan(search_steps=5,settle_steps=2));e.update(1,True,None,.1)
 packet=dict(source='synthetic_distress_beacon',beacon_id='distress-1',stamp=.2)
 for step in [2,3,4]:e.update(step,False,packet,.3)
 assert not e.found
 for step in [5,6]:e.update(step,False,dict(packet,stamp=step*.1),step*.1)
 assert e.found and e.phase=='return' and e.searched
 e.update(7,True,None,.7);assert e.phase=='settle'
 for step in [8,9,10]:e.update(step,False,None,step*.1,stable=True)
 assert e.phase=='hold'
 e.update(11,False,None,1.1,stable=True);assert e.phase=='hold'
 e.update(12,False,None,1.2,stable=True);assert e.phase=='complete'

def test_stale_future_and_wrong_source_cannot_confirm():
 e=SearchExecutive(MissionPlan());e.update(1,True,None,.1)
 for p in [dict(source='synthetic_distress_beacon',beacon_id='distress-1',stamp=-1),dict(source='synthetic_distress_beacon',beacon_id='distress-1',stamp=2),dict(source='obstacle_echo',beacon_id='distress-1',stamp=.2)]:e.update(2,False,p,.2)
 assert not e.observations

def test_absent_beacon_search_completes_without_inventing_detection():
 e=SearchExecutive(MissionPlan(search_steps=2));e.update(1,True,None,.1);e.update(3,False,None,.3);assert e.searched and not e.found and e.phase=='return'

def test_outbound_timeout_returns_but_never_counts_as_completed_search():
 e=SearchExecutive(MissionPlan(outbound_steps=2,return_steps=2));e.update(2,False,None,.2);assert e.phase=='return' and e.aborted and not e.searched;e.update(4,False,None,.4);assert e.phase=='failed'

def test_braking_requires_consecutive_stable_samples_and_is_bounded():
 e=SearchExecutive(MissionPlan(search_steps=1,braking_steps=5));e.update(1,True,None,.1);e.update(2,False,None,.2);e.update(3,True,None,.3)
 for step,stable in [(4,True),(5,True),(6,False),(7,True),(8,True)]:e.update(step,False,None,step*.1,stable)
 assert e.phase=='failed' and e.aborted

def test_signal_visibility_range_absence_and_duplicate_clock():
 wall=np.array([[[1,-1,-1],[1.2,1,1]]]);s=DistressBeacon(1,[2,0,0],True)
 assert s.measure(1,[0,0,0],wall) is None
 assert s.measure(1,[2,0,0],np.empty((0,2,3))) is None
 assert s.measure(2,[-3,0,0],np.empty((0,2,3))) is None
 a=DistressBeacon(1,[0,0,0],False);assert all(a.measure(i,[0,0,0],np.empty((0,2,3))) is None for i in range(5))


def test_motion_interrupts_hold_instead_of_reporting_stopped():
 e=SearchExecutive(MissionPlan(search_steps=1,settle_steps=2,braking_steps=10));e.update(1,True,None,.1);e.update(2,False,None,.2);e.update(3,True,None,.3)
 for step in [4,5,6]:e.update(step,True,None,step*.1,stable=True)
 assert e.phase=='hold'
 e.update(7,True,None,.7,stable=False);assert e.phase=='settle'
 e.update(16,True,None,1.6,stable=False);assert e.phase=='failed'
