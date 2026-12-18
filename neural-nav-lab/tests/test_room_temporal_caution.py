import numpy as np
import pytest
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_temporal_caution import TemporalCaution

BOXES=np.array([[[7.,0.,0.],[7.2,10.,4.]]])


def frame(t=0.,n=1):return ScanFrame(t,np.array([4.,5.,2.]),np.tile([1.,0.,0.],(n,1)),np.full(n,2.939),np.zeros(3))
def cue(n=1):return dict(reason='foreground_caution',count=n,indices=list(range(n)),selected_index=0)
def update(filt,t,**kwargs):return filt.update(frame(t,kwargs.get('n',1)),kwargs.get('now',t),BOXES,np.zeros(3),kwargs.get('cue',cue(kwargs.get('n',1))))


def test_many_returns_from_one_frame_do_not_fake_temporal_confirmation():
    f=TemporalCaution(2)
    assert update(f,0.,n=20)['count']==0
    assert update(f,0.,n=20)['reason']=='repeated_frame'
    r=update(f,.1,n=3)
    assert r['count']==3
    assert all(s['frames']==2 for s in r['sources'])
    assert 'admitted' not in r and 'retired' not in r


def test_freshness_future_and_missing_registration_do_not_poison_state():
    f=TemporalCaution()
    assert update(f,.2,now=0.)['reason']=='unavailable_evidence'
    assert update(f,0.,now=.36)['reason']=='unavailable_evidence'
    assert update(f,0.,cue=dict(reason='map_or_frame_unavailable',count=0))['reason']=='unavailable_evidence'
    assert f.last_stamp==-np.inf
    assert update(f,0.)['count']==0
    assert update(f,.1)['count']==1


def test_old_and_spatially_unrelated_sources_do_not_confirm_current_return():
    f=TemporalCaution();update(f,0.)
    assert update(f,.6)['count']==0
    g=TemporalCaution();update(g,0.)
    far=frame(.1);far=ScanFrame(far.stamp,far.position+np.array([0.,2.,0.]),far.rays,far.ranges,far.offset)
    assert not g.update(far,.1,BOXES,np.zeros(3),cue())['count']


def test_decay_threshold_requires_more_recent_or_more_frames():
    f=TemporalCaution(2,.4,1.5)
    assert update(f,0.)['count']==0
    assert update(f,.2)['count']==0
    assert update(f,.3)['count']==1


def test_empty_current_view_cannot_claim_current_object_warning():
    f=TemporalCaution();update(f,0.);assert update(f,.1)['count']==1
    assert update(f,.2,cue=dict(reason='no_foreground_cue',count=0))['count']==0
    with pytest.raises(ValueError):TemporalCaution(0)
