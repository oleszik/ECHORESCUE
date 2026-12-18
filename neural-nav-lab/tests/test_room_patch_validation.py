import numpy as np
from echorescue_nav.room_patch_validation import attribute_patch

def patch():return np.array([[4.75,y,z] for y in [4.85,5.,5.15] for z in [1.,1.5,2.]])
def box():return np.array([[[4.75,4.75,.2],[5.25,5.25,2.8]]])

def test_static_and_moving_attributions_are_evaluator_only_geometric_support():
    p=patch();empty=np.empty((0,2,3));b=box()
    assert attribute_patch(p,b,empty)['label']=='static_supported'
    assert attribute_patch(p,empty,b)['label']=='moving_supported'

def test_identical_static_and_moving_geometry_is_ambiguous():
    r=attribute_patch(patch(),box(),box())
    assert r['label']=='ambiguous' and r['static_fraction']==1 and r['moving_fraction']==1

def test_missing_original_patch_is_not_replaced_by_a_nearby_wall():
    assert attribute_patch([],box(),box())['label']=='unavailable'
    assert attribute_patch(patch()+[1.,0,0],box(),np.empty((0,2,3)))['label']=='unresolved'
