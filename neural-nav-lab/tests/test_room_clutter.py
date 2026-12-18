import numpy as np
from echorescue_nav.room_clutter_world import layout
from echorescue_nav.geometry import swept_collision

def test_fixed_layouts_have_valid_assigned_sites_and_real_route_conflicts():
 seeds=list(range(29010000000,29010000008))+[29010001000,29010001001]
 variants=set()
 for seed in seeds:
  d=layout(seed);variants.add(d['evaluation']['variant']);boxes=np.array(d['boxes'])
  for g in d['task']['goals']:
   p=np.array(g['position']);assert not swept_collision(p,p,boxes,.65)
  assert d['evaluation']['nominal_collision']
  assert len(d['evaluation']['clutter'])==5 and 'clutter' not in d['task']
  assert d['evaluation']['walls'][0]<3.1 and d['evaluation']['walls'][1]>6.6
 assert variants=={'offset','mirrored'}

def test_scene_generation_is_deterministic_without_rejecting_seeds():
 assert layout(29010000000)==layout(29010000000)
 assert layout(29010000000)!=layout(29010000001)
