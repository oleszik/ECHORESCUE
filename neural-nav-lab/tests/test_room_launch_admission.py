import copy,json
import numpy as np
from test_room_timed import sensed
from echorescue_nav.room_launch_admission import pack,evaluate,same_decision

def inputs(distance=3.):
    e=sensed(distance);return pack(e.frame,e.estimated_pos,np.zeros(3),e.sensor_age,e.prediction_acceleration)

def test_protected_launch_hold_is_recomputed_without_input_mutation():
    data=inputs();before=json.dumps(data,sort_keys=True);a=evaluate(data);b=evaluate(copy.deepcopy(data))
    assert a['admitted'] and a['launch_pose_reserve_m']>=1. and a['programmes_checked']==1
    assert same_decision(a,b) and json.dumps(data,sort_keys=True)==before

def test_timed_clearance_alone_is_not_sufficient_for_launch_admission():
    r=evaluate(inputs(.85))
    assert .65<=r['hold_timed_bound_m']<1. and not r['admitted']

def test_missing_stale_nonunit_and_invalid_velocity_are_refused():
    for edit in [lambda d:d.update(frame=None),lambda d:d.update(age=.5),lambda d:d.update(velocity=[float('nan'),0,0]),lambda d:d['frame'].update(rays=[[2.,0,0]]*8),lambda d:d['frame'].update(ranges=[10.]*8)]:
        d=inputs();edit(d);assert not evaluate(d)['admitted']
    assert not evaluate({})['admitted']

def test_refused_real_room_does_not_call_environment_step():
    from echorescue_nav.room_uncertain_world import make_env
    from echorescue_nav.room_refuge_hybrid_control import install
    from echorescue_nav.room_preflight import execute
    env=make_env();install(env,'cpu');calls=[]
    def forbidden(*args,**kwargs):calls.append(1);raise AssertionError('Refused launch attempted a mission step')
    env.step=forbidden
    try:r=execute(env,None,47010000000,False)
    finally:env.close()
    assert r['preflight_refused'] and r['steps']==0 and not calls and not r['passed'] and r['samples'][0]['command_issued'] is False

def test_evaluator_world_labels_cannot_change_launch_decision():
    a=inputs();b=copy.deepcopy(a);b['evaluator_only_world_labels']={'moving_actor_at_launch':True,'object_id':'person'}
    x,y=evaluate(a),evaluate(b)
    for k in ['admitted','reason','hold_timed_bound_m','hold_extension_bound_m','launch_pose_reserve_m']:
        assert x[k]==y[k]
