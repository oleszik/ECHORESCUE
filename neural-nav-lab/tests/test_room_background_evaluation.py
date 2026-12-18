"""Background witnesses cannot hide motion counters or fabricate reference age."""
from test_room_provisional_evaluation import row as provisional_row
from echorescue_nav.room_background_evaluation import assess


def row():
    r=provisional_row();r['safety_profile']='room_traffic_background_v15';r['control_trace'][0].update(background_cells=10,background_suppressed=[],planner_background_suppressed_count=0);return r


def test_empty_background_witness_list_passes_accounting():
    assert assess(row())['gates']['background_witnesses']


def test_unverified_or_future_surface_reference_is_rejected():
    r=row();t=r['control_trace'][0];t['planner_background_suppressed_count']=1;t['background_suppressed']=[dict(centre=[5.,5.,2.],stamp=0.,retained=False,support_fraction=.89,reference_mature_stamp=-.2,reference_cutoff=-.1,kind='preexisting_surface')]
    assert not assess(r)['gates']['background_witnesses']
    t['background_suppressed'][0]['support_fraction']=1.;assert assess(r)['gates']['background_witnesses']
    t['background_suppressed'][0]['reference_mature_stamp']=1.;assert not assess(r)['gates']['background_witnesses']


def test_planner_and_guard_suppression_counts_must_match():
    r=row();r['control_trace'][0]['planner_background_suppressed_count']=1
    assert not assess(r)['gates']['background_witnesses']
