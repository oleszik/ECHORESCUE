from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_view_navigation import view_metrics,view_programmes,ViewpointAgent
from echorescue_nav.room_motion_forecast import MotionForecast
from echorescue_nav.room_admission_forecast import AdmissionForecast

def engine():return AdmissionForecast(MotionForecast([5.,5.,2.],0.,np.empty((0,3)),[],[],3.,.8))

def test_target_programmes_are_bounded_and_have_braking_suffix():
    e=engine();p=np.array([5.,5.,2.]);plans=view_programmes(e,p,np.zeros(3),.25,None,lambda pts,*args:np.ones(len(pts),bool))
    assert 0<len(plans)<=10 and plans.shape[1:]==(18,3)
    assert np.max(np.linalg.norm(plans,axis=2))<=.25+1e-10 and np.all(plans[:,-6:]==0)
    assert len(view_programmes(e,p,np.zeros(3),.25,None,lambda pts,*args:np.zeros(len(pts),bool)))==0

def test_parallax_is_measured_geometry_and_zero_without_translation():
    p=np.array([5.,5.,2.]);targets=np.array([[7.,5.,2.]])
    w=view_metrics(np.tile(p,(18,1)),p,targets,None,1.1)
    assert w['parallax_rad']==0 and w['max_excursion_m']==0
    path=np.tile(p,(18,1));path[5]+=[0,.2,0]
    w=view_metrics(path,p,targets,p,1.1)
    assert w['parallax_rad']>.09 and w['return_error_m']==0

def test_return_programmes_target_actual_anchor():
    e=engine();p=np.array([5.,5.,2.]);plans=view_programmes(e,p,np.zeros(3),.5,p,lambda pts,*args:np.ones(len(pts),bool));r=e.evaluate(plans,np.zeros(3))
    assert np.all(np.linalg.norm(r.positions[:,-1]-p,axis=1)<.30)

def test_cached_view_is_not_used_when_revalidation_fails():
    a=ViewpointAgent.__new__(ViewpointAgent);a.view_remaining=np.zeros((18,3));a.view_time=0.;a.view_deadline=1.;a.view_anchor=None
    a.view_witness={};a.view_visited={};a.advisory=SimpleNamespace(forecast=SimpleNamespace(now=.1),provisional_hypotheses=[],anchor=None,candidate_programs=lambda *args:(np.zeros((74,18,3)),[]))
    a.observation_pause=SimpleNamespace(request=lambda *args:False)
    def check(plans,*args):
        n=len(plans);return SimpleNamespace(positions=np.zeros((n,18,3)),minimum=np.ones(n)),np.zeros(n,bool),np.zeros(n),np.zeros(n),np.full(n,'new_refuge')
    a.check=check
    plan,_=a.search(np.zeros(3),np.zeros(3),np.ones(3),np.ones(3),.5)
    assert plan is None and a.view_remaining is None and a.search_nodes==75
