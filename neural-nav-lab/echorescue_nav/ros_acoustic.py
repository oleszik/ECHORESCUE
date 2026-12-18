"""Publish analytic echolocation from Gazebo odometry and generated scene geometry.

Data layout on /neural/acoustic: 24 ranges (m), 24 round-trip times (s),
24 relative amplitudes. This sensor does not consume LiDAR.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from .geometry import directions, raycast


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float32MultiArray
    p=argparse.ArgumentParser()
    p.add_argument('--scene',default='results/world.json')
    a=p.parse_args()
    scene=json.loads(Path(a.scene).read_text())
    boxes=np.array(scene['boxes'])
    rng=np.random.default_rng(scene['seed'])
    rays=directions(8,3)
    spread=rays[:,None,:]+np.random.default_rng(451).normal(0,.12,(24,5,3))
    cones=spread/np.linalg.norm(spread,axis=2,keepdims=True)

    class Acoustic(Node):
        def __init__(self):
            super().__init__('echorescue_acoustic_sensor')
            self.pos=None
            self.pub=self.create_publisher(Float32MultiArray,'/neural/acoustic',10)
            self.create_subscription(Odometry,'/neural/odometry',self.odom,qos_profile_sensor_data)
            self.create_timer(.1,self.tick)
        def odom(self,msg):
            p=msg.pose.pose.position
            self.pos=np.array([p.x,p.y,p.z])
            self.pose_at=self.get_clock().now().nanoseconds
        def tick(self):
            if self.pos is None or (self.get_clock().now().nanoseconds-self.pose_at)>250_000_000:
                return
            true=raycast(self.pos,cones.reshape(-1,3),boxes,6.).reshape(24,5).min(axis=1)
            echo=np.clip(true+rng.normal(0,.03,24),0,6)
            tof=np.round(2*echo/343/.00005)*.00005
            amplitude=.7*np.exp(-.08*echo)/(1+echo**2)
            dropout=(rng.random(24)<.02)|(true>=6)
            echo[dropout],tof[dropout],amplitude[dropout]=6,12/343,0
            msg=Float32MultiArray()
            msg.data=np.concatenate((echo,tof,amplitude)).tolist()
            self.pub.publish(msg)
    rclpy.init()
    node=Acoustic()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    main()
