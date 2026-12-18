import copy
from test_room_pause_evaluation import row as pause_row
from echorescue_nav.room_view_evaluation import assess

def row():
    r=pause_row();r['safety_profile']='room_traffic_viewpoint_v19';t=r['control_trace'][0];t['accelerated_tracker']=True
    origin=t['measured_control_position'];w=dict(status='planned',kind='new_refuge',origin=origin,episode_origin=origin,peak=[origin[0]+.1,origin[1],origin[2]],parallax_rad=.03,max_excursion_m=.1,reserve_m=1.1,anchor=None,return_error_m=None,started=-.1,deadline=1.7,visited_regions=1)
    t.update(viewpoint=w,viewpoint_executed=True,viewpoint_recheck=copy.deepcopy(w),clearance_certificate=True,admission_certified=True)
    return r

def test_new_view_requires_independent_certificate_and_reserve():
    r=row();assert assess(r)['gates']['certified_viewpoint_witnesses']
    r['control_trace'][0]['clearance_certificate']=False
    assert not assess(r)['gates']['certified_viewpoint_witnesses']
    r=row();r['control_trace'][0]['viewpoint_recheck']['reserve_m']=.99
    assert not assess(r)['gates']['certified_viewpoint_witnesses']

def test_return_anchor_must_be_a_measured_position():
    r=row();t=r['control_trace'][0]
    for w in [t['viewpoint'],t['viewpoint_recheck']]:w.update(kind='return_to_refuge',anchor=[9.,9.,2.],return_error_m=.1,reserve_m=.7)
    assert not assess(r)['gates']['certified_viewpoint_witnesses']
    for w in [t['viewpoint'],t['viewpoint_recheck']]:w['anchor']=t['measured_control_position']
    assert assess(r)['gates']['certified_viewpoint_witnesses']

def test_unbounded_duration_and_unrechecked_parallax_are_rejected():
    r=row();t=r['control_trace'][0];t['viewpoint']['deadline']=10.
    assert not assess(r)['gates']['certified_viewpoint_witnesses']
    r=row();r['control_trace'][0]['viewpoint_recheck']['parallax_rad']=0.
    assert not assess(r)['gates']['certified_viewpoint_witnesses']
