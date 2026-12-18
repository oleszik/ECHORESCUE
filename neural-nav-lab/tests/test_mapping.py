import numpy as np
import pytest
from echorescue_nav.mapping import VoxelPlanner,PlannedAgent
from echorescue_nav.detour_scenes import make_scene,FAMILIES,LocalWaypointEnv
from echorescue_nav.geometry import directions,raycast,swept_collision
from gymnasium.utils.env_checker import check_env


@pytest.mark.parametrize('family',FAMILIES)
def test_scene_blocking_and_evaluator_witness(family):
    for seed in range(10):
        scene=make_scene(family,seed)
        assert swept_collision(scene.start,scene.goal,scene.boxes)==(family!='open')
        assert all(not swept_collision(a,b,scene.boxes,.5) for a,b in zip(scene.witness,scene.witness[1:]))


def test_map_only_changes_after_sensor_measurements_and_remembers_hits():
    planner=VoxelPlanner();assert not planner.occupied.any()
    p=np.array([2.,5.,2.]);rays=np.array([[1.,0,0]])
    planner.update(p,rays,np.array([2.]))
    assert planner.occupied[tuple(planner.cell([4.,5.,2.]))]
    before=planner.occupied.copy()
    planner.update(p,rays,np.array([10.]))
    np.testing.assert_array_equal(before,planner.occupied)


def test_sensor_map_can_request_backtracking_out_of_u_trap():
    scene=make_scene('u_trap',1000);rays=directions(32,7)
    ranges=raycast(scene.start,rays,scene.boxes)
    planner=VoxelPlanner()
    target=planner.waypoint(scene.start,scene.goal,rays,ranges)
    assert target[0]<scene.start[0]-.3
    assert len(planner.path)>0
    # Planner API has only measurements, pose and target, not the simulator env.
    assert not hasattr(planner,'boxes')


def test_stale_or_missing_sensor_data_stops_agent():
    agent=PlannedAgent(None);obs=np.zeros(129);rays=directions()
    for ranges,age in ((np.full(48,np.nan),0),(np.full(48,10.),.3)):
        cmd=agent.act(obs,np.ones(3),np.array([8,5,2]),rays,ranges,age=age)
        np.testing.assert_array_equal(cmd,np.zeros(3))


def test_local_training_covers_reverse_goals():
    env=LocalWaypointEnv();check_env(env,skip_render_check=True)
    reverse=0
    for seed in range(20):
        env.reset(seed=seed);reverse+=int(env.goal[0]<env.pos[0])
    assert reverse>=5


def test_progressive_detour_training_contract():
    from echorescue_nav.detour_scenes import PlannedDetourTrainingEnv
    env=PlannedDetourTrainingEnv();check_env(env,skip_render_check=True)
    for steps,family in ((0,'blocks'),(4096,'barrier'),(8192,'doorway'),(12288,'u_trap')):
        env.training_steps=steps
        obs,_=env.reset(seed=12)
        assert env.family==family and env.observation_space.contains(obs)
        assert swept_collision(env.pos,env.goal,env.boxes)
    assert obs[0]<0  # escaping this trap requires an initial backward waypoint


def test_frozen_planned_model_reaches_goal_after_u_trap_backtrack():
    from echorescue_nav.planned_model import load_planned
    from echorescue_nav.detour_scenes import DetourEnv
    model,card=load_planned();assert card['policy_steps']==131072
    env=DetourEnv('u_trap');obs,_=env.reset(seed=9000);agent=PlannedAgent(model)
    initial_x=env.pos[0];min_x=initial_x
    for _ in range(env.max_steps):
        action=agent.act(obs,env.pos,env.goal,env.dense_rays,env.dense_ranges)
        obs,_,term,trunc,info=env.step(action);min_x=min(min_x,env.pos[0])
        if term or trunc:break
    assert info['success'] and not info['collision']
    assert min_x<initial_x-2.
