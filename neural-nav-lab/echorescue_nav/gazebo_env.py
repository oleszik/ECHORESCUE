"""Optional synchronous Gymnasium backend using actual Gazebo physics.

Launch a paused generated world before constructing this environment. Reset
repositions the same scene; scene randomization is via world generation/relaunch.
"""
import json
import time
import threading
from pathlib import Path
import numpy as np
from .env import NavigationEnv
from .geometry import swept_collision


def control_worker(pipe):
    # Keep blocking service calls out of the process receiving Python callbacks.
    import importlib
    from gz.transport import Node
    from gz.msgs.boolean_pb2 import Boolean
    node = Node()
    pipe.send(True)
    while True:
        item = pipe.recv()
        if item is None:
            return
        service, module, name, serialized = item
        request_type = getattr(importlib.import_module(module), name)
        request = request_type()
        request.ParseFromString(serialized)
        ok, response = node.request(service, request, request_type, Boolean, 15000)
        pipe.send((ok, response.data))


class GazeboNavigationEnv(NavigationEnv):
    def __init__(self, world_metadata, sensors="combined", safety=True):
        super().__init__(sensors=sensors, safety=safety, difficulty=0)
        from gz.transport import Node
        from gz.msgs.twist_pb2 import Twist
        from gz.msgs.odometry_pb2 import Odometry
        from gz.msgs.laserscan_pb2 import LaserScan
        from gz.msgs.imu_pb2 import IMU
        from gz.msgs.contacts_pb2 import Contacts
        self.scene = json.loads(Path(world_metadata).read_text())
        self.node, self.Twist = Node(), Twist
        import multiprocessing as mp
        context = mp.get_context("spawn")
        self.control_pipe, child = context.Pipe()
        self.control_process = context.Process(target=control_worker, args=(child,), daemon=True)
        self.control_process.start()
        if not self.control_pipe.poll(20) or not self.control_pipe.recv():
            raise TimeoutError("Gazebo control worker failed to initialize")
        self.publisher = self.node.advertise("/neural/cmd_vel", Twist)
        self.lock = threading.Lock()
        self.odom, self.scan, self.gazebo_imu, self.contacts = None, None, None, False
        self.node.subscribe(Odometry, "/neural/odometry", self._odom)
        self.node.subscribe(LaserScan, "/neural/lidar", self._scan)
        self.node.subscribe(IMU, "/neural/imu", self._imu)
        self.node.subscribe(Contacts, "/world/neural_lab/model/drone/link/base_link/sensor/contact/contact", self._contacts)
        self.fixed_difficulty = self.scene["difficulty"]

    def _odom(self, msg):
        with self.lock:
            self.odom = msg

    def _scan(self, msg):
        with self.lock:
            self.scan = msg

    def _imu(self, msg):
        with self.lock:
            self.gazebo_imu = msg

    def _contacts(self, msg):
        with self.lock:
            self.contacts = self.contacts or bool(len(msg.contact))

    def _request(self, service, request, response_type):
        self.control_pipe.send((service, type(request).__module__, type(request).__name__, request.SerializeToString()))
        if not self.control_pipe.poll(20):
            raise TimeoutError("Gazebo control worker did not respond")
        ok, response = self.control_pipe.recv()
        if not ok or not response:
            raise RuntimeError(f"Gazebo service failed: {service}, transport_ok={ok}, response={response}, episode_step={self.steps}")

    def _advance(self, iterations=50):
        from gz.msgs.world_control_pb2 import WorldControl
        from gz.msgs.boolean_pb2 import Boolean
        before = self.odom.header.stamp if self.odom is not None else None
        stamp = None if before is None else (before.sec, before.nsec)
        request = WorldControl(pause=True, multi_step=iterations)
        self._request("/world/neural_lab/control", request, Boolean)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            with self.lock:
                if self.odom is not None:
                    now = self.odom.header.stamp
                    if (stamp is None or now.sec + now.nsec * 1e-9 >= stamp[0] + stamp[1] * 1e-9 + iterations * .002 - .021):
                        return
            time.sleep(.005)
        raise TimeoutError("No fresh Gazebo odometry after synchronous step")

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        from gz.msgs.pose_pb2 import Pose
        from gz.msgs.boolean_pb2 import Boolean
        start = self.scene["start"]
        self._request("/world/neural_lab/set_pose",
                      Pose(name="drone", position=dict(x=start[0],y=start[1],z=start[2]),
                           orientation=dict(w=1)), Boolean)
        self.publisher.publish(self.Twist())
        self._advance(500)
        self._request("/world/neural_lab/set_pose",
                      Pose(name="drone", position=dict(x=start[0],y=start[1],z=start[2]),
                           orientation=dict(w=1)), Boolean)
        self._advance(500)
        self.boxes = np.array(self.scene["boxes"])
        self.goal = np.array(self.scene["goal"])
        self.contacts = False
        self._sync()
        deadline = time.monotonic() + 10
        while (self.scan is None or self.gazebo_imu is None) and time.monotonic() < deadline:
            time.sleep(.01)
        self.path = [self.pos.copy()]
        return self._observation(), self._info()

    def _sync(self):
        with self.lock:
            p, v = self.odom.pose.position, self.odom.twist.linear
            self.pos, self.velocity = np.array([p.x,p.y,p.z]), np.array([v.x,v.y,v.z])

    def _observation(self):
        obs = self._observe()  # analytic acoustic cone model at actual Gazebo position
        with self.lock:
            if self.scan is None or self.gazebo_imu is None:
                raise RuntimeError("Gazebo sensors unavailable; refusing synthetic LiDAR/IMU fallback")
            # Select nearest Gazebo beams to training rays, including vertical layers.
            scan = self.scan
            ranges = np.array(scan.ranges).reshape(scan.vertical_count, scan.count)
            az = np.arctan2(self.lidar_rays[:,1],self.lidar_rays[:,0])
            el = np.arcsin(self.lidar_rays[:,2])
            ix = np.clip(np.rint((az-scan.angle_min)/scan.angle_step).astype(int),0,scan.count-1)
            iz = np.clip(np.rint((el-scan.vertical_angle_min)/scan.vertical_angle_step).astype(int),0,scan.vertical_count-1)
            self.lidar = np.nan_to_num(ranges[iz,ix], nan=0, posinf=10, neginf=0)
            a = self.gazebo_imu.linear_acceleration
            self.imu = np.array([a.x,a.y,a.z])
        obs[6:9] = np.clip((self.imu-[0,0,9.81])/12,-1,1)
        if self.sensors != "acoustic":
            obs[9:57] = np.clip(self.lidar/10,0,1)
        return obs

    def step(self, action):
        if self.closed:
            raise RuntimeError("reset required")
        old = self.pos.copy()
        distance = np.linalg.norm(self.goal-old)
        rays, ranges = ((self.acoustic_rays,self.acoustic_ranges) if self.sensors == "acoustic"
                        else (self.lidar_rays,self.lidar))
        command = np.asarray(action,dtype=float)
        intervened = False
        if self.safety:
            command, intervened = self.shield.filter(command,self.velocity,ranges,rays)
        command = np.clip(command,-1,1)*1.5
        msg = self.Twist()
        msg.linear.x,msg.linear.y,msg.linear.z = map(float,command)
        self.publisher.publish(msg)
        self._advance()
        self._sync()
        self.path.append(self.pos.copy())
        self.steps += 1
        self.interventions += int(intervened)
        collision = self.contacts or swept_collision(old,self.pos,self.boxes,self.radius)
        remaining = np.linalg.norm(self.goal-self.pos)
        success = bool(remaining < .45 and not collision)
        terminated = bool(collision or success)
        truncated = bool(self.steps >= self.max_steps and not terminated)
        self.closed = terminated or truncated
        reward = 4*(distance-remaining)-.015 + 15*success-15*collision
        if self.closed:
            self.publisher.publish(self.Twist())
        return self._observation(),float(reward),terminated,truncated,self._info(success,bool(collision))

    def close(self):
        self.publisher.publish(self.Twist())
        if self.control_process.is_alive():
            self.control_pipe.send(None)
            self.control_process.join(3)
            if self.control_process.is_alive():
                self.control_process.terminate()
