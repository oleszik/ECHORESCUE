import json
import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env
from echorescue_nav import NavigationEnv
from echorescue_nav.geometry import raycast, swept_collision
from echorescue_nav.safety import SafetyController


@pytest.mark.parametrize("sensors", ["lidar", "acoustic", "combined"])
def test_contract(sensors):
    check_env(NavigationEnv(sensors=sensors), skip_render_check=True)


def test_geometry_parallel_inside_and_swept():
    boxes = np.array([[[1, -1, -1], [2, 1, 1]]])
    np.testing.assert_allclose(raycast(np.zeros(3), np.array([[1,0,0],[0,1,0],[-1,0,0]]), boxes), [1,10,10])
    assert swept_collision(np.zeros(3), np.array([3,0,0]), boxes)
    assert not swept_collision(np.array([0,3,0]), np.array([3,3,0]), boxes)
    assert swept_collision(np.array([1.5,0,0]), np.array([1.5,0,0]), boxes)


def test_seed_reproduction_and_modalities():
    a, b = NavigationEnv(sensors="lidar"), NavigationEnv(sensors="acoustic")
    oa, _ = a.reset(seed=32)
    ob, _ = b.reset(seed=32)
    np.testing.assert_array_equal(a.boxes, b.boxes)
    assert np.all(oa[57:] == 0)
    assert np.all(ob[9:57] == 0)
    c = NavigationEnv(sensors="lidar")
    oc, _ = c.reset(seed=32)
    np.testing.assert_array_equal(oa, oc)
    for _ in range(15):
        ra, rc = a.step(np.array([.2,0,0])), c.step(np.array([.2,0,0]))
        np.testing.assert_array_equal(ra[0], rc[0])
        assert ra[1:] == rc[1:]


def test_curriculum_and_reset_terminal():
    env = NavigationEnv(safety=False)
    env.reset(seed=1)
    assert len(env.boxes) == 6
    env.training_steps = 7500
    env.reset(seed=2)
    assert env.level == 3 and len(env.boxes) == 20
    env.goal = env.pos.copy()
    _, _, term, trunc, info = env.step(np.zeros(3))
    assert term and info["success"] and not trunc
    with pytest.raises(RuntimeError):
        env.step(np.zeros(3))
    env.reset()
    assert env.steps == 0 and not env.closed


def test_collision_and_timeout():
    env = NavigationEnv(safety=False, difficulty=0)
    env.reset(seed=0)
    env.pos = np.array([.23,5,2])
    env.velocity = np.array([-1.5,0,0])
    _, reward, term, _, info = env.step(np.array([-1,0,0]))
    assert term and info["collision"] and reward < -10
    env.reset(seed=0)
    env.steps = env.max_steps - 1
    _, _, term, trunc, _ = env.step(np.zeros(3))
    assert trunc and not term


def test_safety_faults_and_braking():
    shield = SafetyController()
    rays = np.array([[1,0,0]])
    safe, intervened = shield.filter([1,0,0], [1,0,0], [.4], rays)
    assert intervened and safe[0] == 0
    for command, ranges, age in (([np.nan,0,0], [1], 0), ([1,0,0], [np.nan], 0), ([1,0,0], [10], .3)):
        safe, intervened = shield.filter(command, [0,0,0], ranges, rays, age)
        assert intervened and np.all(safe == 0)


def test_world(tmp_path):
    from echorescue_nav.gazebo import generate
    import xml.etree.ElementTree as ET
    path = tmp_path / "world.sdf"
    generate(path, 10, 2)
    root = ET.parse(path)
    assert len(root.findall(".//rotorConfiguration/rotor")) == 4
    assert root.find(".//sensor[@type='gpu_lidar']") is not None
    assert len(json.loads(path.with_suffix('.json').read_text())["boxes"]) == 14


def test_acoustic_tof_and_no_lidar_dependency():
    env=NavigationEnv(sensors='acoustic',difficulty=0)
    obs,_=env.reset(seed=42)
    distances=obs[57:81]*6
    tof=obs[81:105]*(12/343)
    np.testing.assert_allclose(tof,2*distances/343,atol=.000026)
    assert np.all(obs[105:]>=0) and np.all(obs[105:]<=1)
    env.lidar=np.full(48,np.nan)
    _,_,_,_,info=env.step(np.zeros(3))
    assert info['interventions']==0


def test_invalid_velocity_stops_command():
    cmd,override=SafetyController().filter([1,0,0],[np.nan,0,0],[10],[[1,0,0]])
    assert override and np.all(cmd==0)
