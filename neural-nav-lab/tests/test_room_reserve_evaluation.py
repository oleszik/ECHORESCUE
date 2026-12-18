"""Early retreat is checked against the independently measured anchor."""
from test_room_admission_evaluation import row as admission_row
from echorescue_nav.room_reserve_evaluation import assess


def row():
    r=admission_row();r['safety_profile']='room_traffic_reserve_v13';r['control_trace'][0]['reserve_retreat_mode']=False;return r


def test_early_retreat_direction_rejects_an_outward_command():
    r=row();t=r['control_trace'][0];t.update(reserve_retreat_mode=True,admission_anchor=[4.5,5.,2.],safe_command=[.1,0.,0.])
    assert not assess(r)['gates']['early_retreat_direction']
    t['safe_command']=[-.1,0.,0.]
    assert assess(r)['gates']['early_retreat_direction']


def test_declared_reserve_mode_must_be_boolean():
    r=row();assert assess(r)['gates']['early_retreat_direction']
    r['control_trace'][0]['reserve_retreat_mode']='no'
    assert not assess(r)['gates']['early_retreat_direction']
