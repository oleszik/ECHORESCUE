import numpy as np
from echorescue_nav.room_temporal_noise import classify
from scripts.benchmark_room_temporal_noise import ray_alias


def window():
    a=np.zeros((4,9));a[0,4]=-.065
    return a


def test_noise_like_source_requires_future_scans_and_retention():
    a=window()
    assert not classify(a[:1],[0.],0.,retained=True).supported
    assert not classify(a,[0,.1,.2,.3],0.,retained=False).supported
    assert classify(a,[0,.1,.2,.3],0.,retained=True).mode=='delayed'


def test_duplicate_stamps_do_not_count_as_independent_evidence():
    assert not classify(window(),[0,.1,.1,.3],0.,retained=True).supported


def test_unobserved_original_surface_is_not_borrowed():
    a=window();a[2,4]=np.nan
    assert not classify(a,[0,.1,.2,.3],0.,retained=True).supported


def test_persistent_foreground_remains_unmatched():
    a=window();a[:,4]=-.08
    assert not classify(a,[0,.1,.2,.3],0.,retained=True).supported


def test_moving_latch_and_invalid_map_prevent_support():
    assert not classify(window(),[0,.1,.2,.3],0.,retained=True,moving=True).supported
    assert not classify(window(),[0,.1,.2,.3],0.,retained=True,map_ready=False).supported


def test_latest_foreground_is_not_averaged_away():
    a=window();a[-1,4]=-.08
    assert not classify(a,[0,.1,.2,.3],0.,retained=True).supported


def test_beam_alias_reproduces_unsafe_retirement_and_blocks_promotion():
    case=ray_alias()
    assert not case['baseline_supported']
    assert case['candidate']['supported']  # Known counterexample, not acceptance.
    assert case['actor_present_in_every_frame']
    assert case['source_foreground_rays']==1 and case['latest_foreground_rays']==0


def test_beam_phase_preserves_count_and_unit_directions():
    from scripts.benchmark_room_lidar_phase import shifted_rays
    rays=shifted_rays(.25)
    assert rays.shape==(1664,3)
    np.testing.assert_allclose(np.linalg.norm(rays,axis=1),1.,atol=1e-12)


def test_phase_sweep_reobserves_specific_alias_without_claiming_universal_coverage():
    from scripts.benchmark_room_lidar_phase import sequence
    fixed=sequence(.4,.02,[0.,0.,0.,0.]);shifted=sequence(.4,.02,[0.,.25,.5,.75])
    assert not any(r['actor_rays'] for r in fixed[1:])
    assert shifted[1]['actor_rays'] and shifted[2]['actor_rays']
