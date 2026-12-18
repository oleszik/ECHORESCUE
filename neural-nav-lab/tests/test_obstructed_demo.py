import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from echorescue_nav.geometry import swept_collision


def test_demo_requires_detour_but_has_a_collision_free_route(tmp_path):
    script=Path(__file__).resolve().parents[1]/'scripts/gazebo_live.py'
    spec=importlib.util.spec_from_file_location('live_demo_test',script)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    world=module.setup(tmp_path)
    meta=json.loads(world.with_suffix('.json').read_text())
    start,goal,boxes=np.array(meta['start']),np.array(meta['goal']),np.array(meta['boxes'])
    assert sum(swept_collision(start,goal,box[None]) for box in boxes[6:])==2
    route=[start,np.array([3.,3.,1.8]),np.array([7.,3.,1.8]),goal]
    assert all(not swept_collision(a,b,boxes) for a,b in zip(route,route[1:]))
    tree=ET.parse(world)
    assert tree.find(".//model[@name='obstacle_1']/link/collision") is not None
    for visual in tree.findall(".//model[@name='obstacle_1']//visual"):
        assert visual.find('transparency') is None
    for model in tree.findall('.//model'):
        if model.attrib['name'].startswith('DIRECT_PATH_'):
            assert model.find('.//collision') is None
            assert model.find('.//visual/visibility_flags').text=='2'
