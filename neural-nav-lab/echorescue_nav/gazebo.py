"""Self-contained Gazebo Jetty world: physical quad + built-in multicopter controller."""
from pathlib import Path
import json
import xml.etree.ElementTree as ET
import numpy as np
from .env import NavigationEnv


def plugin(parent, filename, name, **params):
    p = ET.SubElement(parent, "plugin", filename="gz-sim-" + filename + "-system", name="gz::sim::systems::" + name)
    for key, value in params.items():
        ET.SubElement(p, key).text = str(value)
    return p


def add(parent, tag, text):
    e = ET.SubElement(parent, tag)
    e.text = str(text)
    return e


def solid(link, shape, size, collision=True):
    for tag in (["collision", "visual"] if collision else ["visual"]):
        e = ET.SubElement(link, tag, name=tag)
        geom = ET.SubElement(ET.SubElement(e, "geometry"), shape)
        if shape == "box":
            add(geom, "size", size)
        else:
            add(geom, "radius", size)
        if tag == "visual":
            add(ET.SubElement(e, "material"), "diffuse", ".25 .5 .8 1")


def inertial(link, mass, inertia):
    i = ET.SubElement(link, "inertial")
    add(i, "mass", mass)
    tensor = ET.SubElement(i, "inertia")
    for key in ("ixx", "iyy", "izz"):
        add(tensor, key, inertia)
    for key in ("ixy", "ixz", "iyz"):
        add(tensor, key, 0)


def generate(destination, seed=10000, difficulty=1):
    env = NavigationEnv(difficulty=difficulty)
    env.reset(seed=seed)
    root = ET.Element("sdf", version="1.10")
    world = ET.SubElement(root, "world", name="neural_lab")
    physics = ET.SubElement(world, "physics", name="dart", type="ignored")
    add(physics, "max_step_size", .002)
    add(physics, "real_time_factor", 1)
    for filename, name in (("physics", "Physics"), ("user-commands", "UserCommands"),
                           ("scene-broadcaster", "SceneBroadcaster"), ("imu", "Imu"), ("contact", "Contact")):
        plugin(world, filename, name)
    plugin(world, "sensors", "Sensors", render_engine="ogre2")
    light = ET.SubElement(world, "light", name="sun", type="directional")
    add(light, "pose", "0 0 10 0 0 0")
    add(light, "direction", "-.5 .1 -1")
    add(light, "diffuse", ".9 .9 .9 1")
    for index, (lo, hi) in enumerate(env.boxes):
        model = ET.SubElement(world, "model", name=f"obstacle_{index}")
        add(model, "static", "true")
        add(model, "pose", " ".join(map(str, (lo + hi) / 2)) + " 0 0 0")
        link = ET.SubElement(model, "link", name="body")
        solid(link, "box", " ".join(map(str, hi - lo)))
    model = ET.SubElement(world, "model", name="drone")
    add(model, "pose", " ".join(map(str, env.pos)) + " 0 0 0")
    base = ET.SubElement(model, "link", name="base_link")
    inertial(base, 1, .025)
    solid(base, "box", ".28 .28 .12")
    sensor = ET.SubElement(base, "sensor", name="imu", type="imu")
    add(sensor, "always_on", "true")
    add(sensor, "update_rate", 100)
    add(sensor, "topic", "/neural/imu")
    ET.SubElement(sensor, "imu")
    sensor = ET.SubElement(base, "sensor", name="lidar", type="gpu_lidar")
    add(sensor, "pose", "0 0 .13 0 0 0")
    add(sensor, "update_rate", 10)
    add(sensor, "always_on", "true")
    add(sensor, "topic", "/neural/lidar")
    lidar = ET.SubElement(sensor, "lidar")
    add(lidar, "visibility_mask", 1)
    scan = ET.SubElement(lidar, "scan")
    for name, n, lower, upper in (("horizontal", 48, -np.pi, np.pi), ("vertical", 5, -1.047, 1.047)):
        s = ET.SubElement(scan, name)
        for k, v in (("samples", n), ("resolution", 1), ("min_angle", lower), ("max_angle", upper)):
            add(s, k, v)
    r = ET.SubElement(lidar, "range")
    for k, v in (("min", .12), ("max", 10), ("resolution", .01)):
        add(r, k, v)
    contact = ET.SubElement(base, "sensor", name="contact", type="contact")
    add(contact, "topic", "/neural/contacts")
    add(ET.SubElement(contact, "contact"), "collision", "collision")
    controller = plugin(model, "multicopter-control", "MulticopterVelocityControl",
                        robotNamespace="neural", commandSubTopic="cmd_vel", enableSubTopic="enable",
                        comLinkName="base_link", velocityGain="2.7 2.7 2.7", attitudeGain="2 2 .15",
                        angularRateGain=".4 .4 .18", maximumLinearAcceleration="2 2 2")
    config = ET.SubElement(controller, "rotorConfiguration")
    for i, (x, y, direction) in enumerate(((.2,.2,1),(-.2,-.2,1),(.2,-.2,-1),(-.2,.2,-1))):
        name = f"rotor_{i}"
        link = ET.SubElement(model, "link", name=name)
        add(link, "pose", f"{x} {y} .08 0 0 0")
        inertial(link, .01, .00001)
        solid(link, "box", ".18 .025 .01", collision=False)
        joint = ET.SubElement(model, "joint", name=name + "_joint", type="revolute")
        add(joint, "parent", "base_link")
        add(joint, "child", name)
        axis = ET.SubElement(joint, "axis")
        add(axis, "xyz", "0 0 1")
        rotor = ET.SubElement(config, "rotor")
        for k, v in (("jointName", name + "_joint"), ("forceConstant", 8.54858e-6),
                     ("momentConstant", .016), ("direction", direction)):
            add(rotor, k, v)
        plugin(model, "multicopter-motor-model", "MulticopterMotorModel",
               robotNamespace="neural", jointName=name + "_joint", linkName=name,
               turningDirection="ccw" if direction == 1 else "cw", timeConstantUp=.0125,
               timeConstantDown=.025, maxRotVelocity=900, motorConstant=8.54858e-6, momentConstant=.016,
               commandSubTopic="command/motor_speed", actuator_number=i, rotorDragCoefficient=8.06428e-5,
               rollingMomentCoefficient=1e-6, rotorVelocitySlowdownSim=10, motorType="velocity")
    plugin(model, "odometry-publisher", "OdometryPublisher", dimensions=3,
           odom_publish_frequency=50, odom_topic="/neural/odometry")
    for visual in model.findall(".//visual"):
        add(visual, "visibility_flags", 2)
    ET.indent(root)
    Path(destination).write_text(ET.tostring(root, encoding="unicode"))
    meta = dict(seed=seed, difficulty=difficulty, start=env.pos.tolist(), goal=env.goal.tolist(),
                boxes=env.boxes.tolist(), controller="Gazebo MulticopterVelocityControl")
    Path(destination).with_suffix(".json").write_text(json.dumps(meta, indent=2))
    return dict(world=str(Path(destination).resolve()), **meta)
