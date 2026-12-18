import copy
import numpy as np
from echorescue_nav.geometry import directions,raycast,room_boxes
from echorescue_nav.room_source_consistency import fit_source,verify_exclusion,propagate_cover


def scene(half=None):
    origin=np.array([4.,5.,2.]);rays=directions(128,13);static=np.concatenate([room_boxes([10,10,4]),np.array([[[7.,0.,0.],[7.2,10.,4.]]])])
    centre=np.array([6.5,5.,2.]);objects=static if half is None else np.concatenate([static,np.array([[centre-half,centre+half]])])
    ranges=raycast(origin,rays,objects);index=int(np.argmax(rays[:,0]))
    return origin,rays,ranges,np.array([index]),static,centre


def test_real_large_body_kept_with_source_witness():
    half=np.array([.25,.25,1.3]);o,r,d,i,b,c=scene(half);result=fit_source(o,r,d,i,b,half,pose_bound=0.,range_bound=0.)
    assert not result['model_excluded'] and result['source_witness'] is not None


def test_large_body_exclusion_is_partition_verified_not_sampled_absence():
    o,r,d,i,b,_=scene();result=fit_source(o,r,d,i,b,[.25,.25,1.3],pose_bound=0.,range_bound=.01,max_nodes=10000,min_cell=.04)
    assert result['model_excluded']
    assert verify_exclusion(result,o,r,d,i,b,[.25,.25,1.3],pose_bound=0.,range_bound=.01)
    bad=copy.deepcopy(result)
    if bad['certificate']:
        bad['certificate'][0]['lo'][0]+=.01
        assert not verify_exclusion(bad,o,r,d,i,b,[.25,.25,1.3],pose_bound=0.,range_bound=.01)


def test_empty_template_never_excludes_unknown_shapes():
    o,r,d,i,b,_=scene();d=d.copy();d[i]-=.065
    thin=fit_source(o,r,d,i,b,[.015,.01,.1])
    assert not thin['model_excluded'] and not thin['unknown_shape_excluded'] and not thin['runtime_retirement_allowed']


def test_budget_exhaustion_is_unresolved_not_exclusion():
    o,r,d,i,b,_=scene();result=fit_source(o,r,d,i,b,[.25,.25,1.3],max_nodes=1)
    assert not result['model_excluded']


def test_motion_cover_preserves_actual_source_body_and_bounded_motion():
    half=np.array([.25,.25,1.3]);o,r,d,i,b,c=scene(half);result=fit_source(o,r,d,i,b,half,pose_bound=0.,range_bound=.02,enumerate_cover=True,max_nodes=100,min_cell=.1)
    cover=np.array(propagate_cover(result,.3));moved=c+np.array([0.,.12,0.])
    assert any(np.all((c>=cell[0])&(c<=cell[1])) for cell in cover)
    assert any(np.all((moved>=cell[0])&(moved<=cell[1])) for cell in cover)


def test_inconsistent_map_scan_cannot_be_called_static():
    o,r,d,i,b,_=scene();d=np.full_like(d,9.)
    result=fit_source(o,r,d,i,b,[.25,.25,1.3],pose_bound=0.,range_bound=.01)
    assert result['status']=='scan_map_compatibility_unresolved' and not result['model_excluded']


def test_owned_source_cannot_borrow_a_nearby_return():
    from scripts.analyze_room_source_consistency import owned_indices
    proof=dict(source_rays=[[1.,0.,0.]],source_ranges=[3.])
    raw=dict(rays=[[1.,0.,0.]],ranges=[3.01])
    assert owned_indices(proof,raw) is None


def test_template_certificate_cannot_change_assumed_noise_bounds():
    o,r,d,i,b,_=scene();result=fit_source(o,r,d,i,b,[.25,.25,1.3],pose_bound=0.,range_bound=.01,max_nodes=10000,min_cell=.04)
    assert not verify_exclusion(result,o,r,d,i,b,[.25,.25,1.3])


def test_free_ray_leaf_rechecked_by_direct_cast_at_translation_corners():
    from itertools import product
    o,r,d,i,b,_=scene();half=np.array([.25,.25,1.3]);result=fit_source(o,r,d,i,b,half,pose_bound=.02,range_bound=.01,max_nodes=10000,min_cell=.04)
    assert result['model_excluded']
    leaves=[n for n in result['certificate'] if n.get('rule',{}).get('kind')=='mandatory_free_ray'][:8]
    assert leaves
    for n in leaves:
        ray=n['rule']['index'];lo=np.array(n['lo']);hi=np.array(n['hi'])
        for mask in product([0,1],repeat=3):
            c=np.where(mask,hi,lo)
            for offset in product([-.02,.02],repeat=3):
                hit=raycast(o+offset,r[ray:ray+1],np.array([[c-half,c+half]]))[0]
                assert hit<d[ray]-.01+1e-8
