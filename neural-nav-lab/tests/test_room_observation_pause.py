from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_observation_pause import ObservationPause
from echorescue_nav.room_pause_navigation import PauseAgent
from echorescue_nav.room_faces_strict_navigation import StrictFaceBackgroundAgent

def test_pause_expires_and_cannot_restart_in_same_region():
    p=ObservationPause();position=np.array([1.5,5.5,2.2])
    assert not p.request(0.,position,False)
    assert p.request(.1,position,True)
    for _ in range(10):assert p.request(.1,position,True)
    assert p.request(1.2,position,True)
    assert not p.request(1.3,position,True)
    assert not p.request(2.,position,True)
    assert p.request(3.,position+[2,0,0],True)

def test_policy_memory_is_bounded():
    p=ObservationPause()
    for i in range(100):p.request(i*2.,np.array([i*2.,0,2.]),True)
    assert len(p.visited)==64

def agent(valid):
    a=PauseAgent.__new__(PauseAgent);a.observation_pause=ObservationPause();a.search_nodes=0
    a.advisory=SimpleNamespace(provisional_hypotheses=[SimpleNamespace(visible=True)],forecast=SimpleNamespace(now=0.),engine=SimpleNamespace(evaluate=lambda *args:SimpleNamespace(positions=np.zeros((1,18,3)))),admission=lambda *args:(np.array([valid]),None,None,None),reserve_mask=lambda valid,*args:valid)
    a.observed=lambda *args:np.ones(18,bool)
    return a

def test_zero_plan_requires_actual_admission_certificate():
    a=agent(True);p,progress=a.search(np.ones(3),np.zeros(3),np.ones(3)*2,np.ones(3)*2,.5)
    assert np.all(p==0) and progress==0 and a.search_nodes==1 and a.observation_pause.status=='admissible'

def test_failed_pause_preserves_normal_planning(monkeypatch):
    a=agent(False);expected=np.ones((18,3))*.1
    def parent(self,*args):self.search_nodes=76;return expected,.1
    monkeypatch.setattr(StrictFaceBackgroundAgent,'search',parent)
    p,progress=a.search(np.ones(3),np.zeros(3),np.ones(3)*2,np.ones(3)*2,.5)
    assert p is expected and progress==.1 and a.search_nodes==77
    assert a.observation_pause.status=='not_admissible'
