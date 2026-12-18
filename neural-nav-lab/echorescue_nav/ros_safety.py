"""Separate ROS process: raw velocity -> guarded velocity, with stale-data stop."""
import time
import numpy as np
from .safety import SafetyController


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points_numpy

    class Guard(Node):
        def __init__(self):
            super().__init__("echorescue_neural_safety")
            self.command = np.zeros(3)
            self.velocity = np.zeros(3)
            self.ranges = np.array([0.])
            self.rays = np.array([[1., 0, 0]])
            self.sensor_at = self.command_at = self.odom_at = float("-inf")
            self.shield = SafetyController()
            self.pub = self.create_publisher(Twist, "/neural/cmd_vel", 10)
            self.create_subscription(Twist, "/neural/raw_cmd_vel", self.cmd, 10)
            self.create_subscription(PointCloud2, "/neural/lidar/points", self.scan, qos_profile_sensor_data)
            from nav_msgs.msg import Odometry
            self.create_subscription(Odometry, "/neural/odometry", self.odom, qos_profile_sensor_data)
            self.create_timer(.05, self.tick)

        def cmd(self, msg):
            self.command = np.array([msg.linear.x, msg.linear.y, msg.linear.z])
            self.command_at = time.monotonic()

        def odom(self, msg):
            v = msg.twist.twist.linear
            self.velocity = np.array([v.x, v.y, v.z])
            self.odom_at = time.monotonic()

        def scan(self, msg):
            points = read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True).reshape(-1,3)
            valid = np.all(np.isfinite(points), axis=1)
            points = points[valid]
            distances = np.linalg.norm(points, axis=1)
            valid = distances > .01
            self.ranges = distances[valid]
            self.rays = points[valid] / self.ranges[:,None]
            if not len(self.ranges):
                return
            self.sensor_at = time.monotonic()

        def tick(self):
            now = time.monotonic()
            age = max(now - self.sensor_at, now - self.command_at, now - self.odom_at)
            cmd, _ = self.shield.filter(self.command, self.velocity, self.ranges, self.rays, age)
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.linear.z = map(float, cmd)
            self.pub.publish(msg)

    rclpy.init()
    node = Guard()
    try:
        rclpy.spin(node)
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
