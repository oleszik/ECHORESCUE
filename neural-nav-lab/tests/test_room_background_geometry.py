"""Static reference decisions follow measured surfaces rather than cluster centres."""
from types import SimpleNamespace
import json
from pathlib import Path
import numpy as np
from echorescue_nav.room_background_geometry_safety import GeometryBackgroundShield
from echorescue_nav.room_background_surfaces_safety import SurfaceBackgroundShield
from echorescue_nav.robust_sensing import ScanFrame
from test_room_background import points
from test_room_timed import sensed


def test_observed_wall_face_can_be_supported_despite_centroid_bias():
    g=GeometryBackgroundShield(sensed(3.));g.provisional_bank.trusted_segments=[(0,5.,4.,6.,0.)]
    q=SimpleNamespace(centre=np.array([5.15,5.,1.5]));states=[SimpleNamespace(half=np.array([.2,.2,.7]),moving=False)]
    assert g.structural_surface(q,states,0.,points())


def test_startup_with_object_owned_structural_surface_stays_certified():
    root=Path('experiments/room_background_replay_fixture_1');rows=json.loads((root/'observations.json').read_text())['records'];plans=json.loads((root/'selected-plans.json').read_text());outputs=[]
    for cls in [SurfaceBackgroundShield,GeometryBackgroundShield]:
        e=SimpleNamespace(prediction_acceleration=3.,frame=None,sensor_age=0.,estimated_pos=np.zeros(3),proposed_control_plan=None);g=cls(e);bad=[]
        for r,plan in zip(rows,plans):
            e.frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in r['frame'].items()});e.estimated_pos=np.array(r['estimated_position']);e.sensor_age=r['sensor_age'];e.proposed_control_plan=np.array(plan);g.filter(r['requested'],r['velocity'])
            if not g.certified:bad.append(r['step'])
        outputs.append(bad)
    assert outputs[0]==[12] and outputs[1]==[]
