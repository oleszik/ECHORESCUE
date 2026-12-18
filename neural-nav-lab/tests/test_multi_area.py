from echorescue_nav.multi_area import MultiAreaExecutive
from echorescue_nav.search_return import MissionPlan

def test_every_area_requires_arrival_and_dwell_before_home():
    e=MultiAreaExecutive(MissionPlan(search_steps=2),3)
    for area in range(3):
        step=area*4+1
        e.update(step,True,None,step*.1)
        assert e.phase=='search'
        e.update(step+2,False,None,(step+2)*.1)
        assert len(e.area_results)==area+1
        assert e.phase==('outbound' if area<2 else 'return')
    assert e.searched and not e.found

def test_confirmations_do_not_accumulate_across_areas():
    e=MultiAreaExecutive(MissionPlan(search_steps=2),2)
    e.update(1,True,None,.1)
    p=dict(source='synthetic_distress_beacon',beacon_id='distress-1',stamp=.2)
    e.update(2,False,p,.2);e.update(3,False,dict(p,stamp=.3),.3)
    assert len(e.area_results)==1 and not e.observations
    e.update(4,True,None,.4);e.update(5,False,dict(p,stamp=.5),.5)
    e.update(6,False,None,.6)
    assert not e.found

def test_timeout_aborts_without_fabricating_area_coverage():
    e=MultiAreaExecutive(MissionPlan(outbound_steps=2),3)
    e.update(2,False,None,.2)
    assert e.aborted and e.phase=='return' and not e.area_results


def test_assigned_middle_area_is_outside_the_traffic_axis():
 import numpy as np
 from echorescue_nav.multi_area import assigned_areas
 points=assigned_areas(np.array([1.2,5.,2.]),np.array([8.8,5.,2.]))
 assert np.allclose(points[1],[8.8,6.5,2.])
 assert min(np.linalg.norm(a-b) for a,b in zip(points,points[1:]))>=1.5


def test_confirmed_beacon_is_retained_after_searching_other_areas():
 e=MultiAreaExecutive(MissionPlan(search_steps=4),3)
 e.update(1,True,None,.1)
 for step in range(2,6):
  e.update(step,False,dict(source='synthetic_distress_beacon',beacon_id='distress-1',stamp=step*.1),step*.1)
 assert e.any_found and e.phase=='outbound'
 for step in [6,11]:
  e.update(step,True,None,step*.1);e.update(step+4,False,None,(step+4)*.1)
 assert e.phase=='return' and e.found and len(e.area_results)==3
 assert [r['found'] for r in e.area_results]==[True,False,False]
