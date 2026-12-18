from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_responsive_probe_sensor import ResponsiveAttention


def risk(point,stamp):return SimpleNamespace(centre=np.array(point,float),stamp=stamp,uncertain=True)


def test_current_distant_risk_preempts_orphaned_source():
    a=ResponsiveAttention();p=np.array([1.,5.,2.]);bottom=risk([.7,1.2,1.35],.3);top=risk([.67,8.56,1.38],.4)
    _,old=a.choose(.5,p,np.eye(3),[bottom],.1)
    _,new=a.choose(.6,p,np.eye(3),[top],.1)
    assert new['target']==top.centre.tolist() and new['preempted_target']==old['target'] and new['phase']==.25


def test_source_is_held_without_new_risks_for_between_beam_reobservation():
    a=ResponsiveAttention();p=np.zeros(3);q=risk([3,0,0],0.)
    _,old=a.choose(.1,p,np.eye(3),[q],.1);_,new=a.choose(.2,p,np.eye(3),[],.1)
    assert old['target']==new['target'] and new['phase']==.5


def test_nearby_centroid_jitter_does_not_preempt_owned_source():
    a=ResponsiveAttention();p=np.zeros(3);q=risk([3,0,0],0.);a.choose(.1,p,np.eye(3),[q],.1)
    _,new=a.choose(.2,p,np.eye(3),[risk([3.1,.1,0],.1)],.1)
    assert new['target']==[3.,0.,0.] and 'preempted_target' not in new
