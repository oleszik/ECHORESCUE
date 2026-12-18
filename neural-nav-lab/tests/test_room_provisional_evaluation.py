"""Provisional risks remain independently audited and timestamped."""
from test_room_reserve_evaluation import row as reserve_row
from echorescue_nav.room_provisional_evaluation import assess


def row():
    r=reserve_row();r['safety_profile']='room_traffic_provisional_v14';r['control_trace'][0].update(provisional_uncertain_tracks=0,provisional_retained_tracks=0,planner_provisional_uncertain_tracks=0,planner_provisional_retained_tracks=0,provisional_hypotheses=[]);return r


def test_empty_provisional_ledger_is_valid():
    assert assess(row())['gates']['provisional_risk_accounting']


def test_planner_cannot_omit_actual_provisional_uncertainty():
    r=row();r['control_trace'][0]['provisional_uncertain_tracks']=1
    assert not assess(r)['gates']['provisional_risk_accounting']


def test_provisional_geometry_and_original_timestamp_are_required():
    r=row();t=r['control_trace'][0];t.update(provisional_uncertain_tracks=1,planner_provisional_uncertain_tracks=1,uncertain_motion_tracks=1,motion_tracks=1)
    t['provisional_hypotheses']=[dict(centre=[5.,5.,2.],half=[.5,.5,.4],stamp=t['control_frame_stamp'],retained=False,observed_span=0.)]
    assert assess(r)['gates']['provisional_risk_accounting']
    t['provisional_hypotheses'][0]['half']=[.2,.2,.4]
    assert not assess(r)['gates']['provisional_risk_accounting']
