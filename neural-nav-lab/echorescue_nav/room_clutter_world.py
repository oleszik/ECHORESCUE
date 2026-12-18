"""Unseen room geometry and hidden clutter for frozen-executive evaluation."""
import numpy as np
from .geometry import room_boxes,swept_collision
from .room_world import layout as baseline_layout

def layout(seed):
    data=baseline_layout(seed);r=np.random.default_rng(seed+1907)
    mirror=bool(seed%2);doors=[float(r.uniform(2.8,3.2)),float(r.uniform(6.8,7.2))]
    if mirror:doors.reverse()
    walls=[float(r.uniform(2.85,3.05)),float(r.uniform(6.95,7.15))];width=float(r.uniform(2.6,3.0));z=data['start'][2]
    rooms=[[[0.,0.],[walls[0],10.]],[[walls[0]+.3,0.],[walls[1],10.]],[[walls[1]+.3,0.],[10.,10.]]]
    blocks=[]
    for x,y in zip(walls,doors):blocks.extend([[[x,0,0],[x+.3,y-width/2,4]],[[x,y+width/2,0],[x+.3,10,4]]])
    # Prior inspection sites/portals follow the supplied floor plan, not clutter.
    goals=[dict(room=0,position=[1.6,5.,z]),dict(room=0,position=[1.6,2.,z]),dict(room=0,position=[1.6,8.,z]),dict(room=1,position=[2.1,doors[0],z],transit=True),dict(room=1,position=[4.7,doors[0],z]),dict(room=1,position=[5.,5.,z]),dict(room=1,position=[5.3,8.,z]),dict(room=2,position=[5.5,doors[1],z],transit=True),dict(room=2,position=[8.4,doors[1],z]),dict(room=2,position=[8.4,5.,z]),dict(room=2,position=[8.4,2.,z])]
    # This box crosses the nominal middle-room leg, with a wide physical detour.
    y=(doors[0]+5.)/2
    x=4.7+(5.5-4.7)*(y-doors[0])/(doors[1]-doors[0])
    centres=[[x,y],[.7,8.8],[.7,1.0],[9.4,2.9],[9.4,8.8]]
    clutter=[]
    for x,y in centres:
        half=float(r.uniform(.20,.24));clutter.append([[x-half,y-half,0.],[x+half,y+half,2.6]])
    boxes=np.concatenate((room_boxes(np.array([10.,10.,4.])),np.array(blocks),np.array(clutter)))
    positions=np.array([data['start']]+[g['position'] for g in goals])
    invalid=[p.tolist() for p in positions if swept_collision(p,p,boxes,.65)]
    if invalid:raise ValueError(('Invalid assigned site: clutter or wall clearance',invalid))
    nominal=swept_collision(np.array(goals[4]['position']),np.array(goals[7]['position']),np.array(clutter),.22)
    if not nominal:raise ValueError('Clutter misses the nominal flight leg')
    # Conservative explicit witness: pass the middle object on its right.
    witness=[goals[4]['position'],[5.9,doors[0],z],[5.9,doors[1],z],goals[7]['position']]
    if any(swept_collision(np.array(a),np.array(b),boxes,.5) for a,b in zip(witness,witness[1:])):raise ValueError('No valid middle-room detour witness')
    data.update(family='cluttered_rooms_mirrored' if mirror else 'cluttered_rooms',goal=[8.4,doors[1],z],boxes=boxes.tolist(),task=dict(rooms=rooms,goals=goals,doors=doors,prior='supplied floor plan; clutter excluded from planning prior'),evaluation=dict(variant='mirrored' if mirror else 'offset',walls=walls,door_width=width,clutter=clutter,nominal_collision=bool(nominal),witness=witness))
    return data
