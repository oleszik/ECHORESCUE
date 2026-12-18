"""Verify bridged sensors and separate safety watchdog over the live lab domain."""
import json
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2, Imu
from nav_msgs.msg import Odometry
from gz.transport import Node as GzNode
from gz.msgs.world_control_pb2 import WorldControl
from gz.msgs.boolean_pb2 import Boolean

rclpy.init()
node = Node('neural_lab_integration_test')
counts = dict(cloud=0, imu=0, odometry=0, guarded_commands=0)
outputs=[]
def received(key):
    def callback(msg):
        counts[key] += 1
        if key=='guarded_commands':
            outputs.append([time.monotonic(),msg.linear.x,msg.linear.y,msg.linear.z])
    return callback
for cls,topic,key in ((PointCloud2,'/neural/lidar/points','cloud'),(Imu,'/neural/imu','imu'),
                      (Odometry,'/neural/odometry','odometry'),(Twist,'/neural/cmd_vel','guarded_commands')):
    node.create_subscription(cls,topic,received(key),qos_profile_sensor_data)
pub=node.create_publisher(Twist,'/neural/raw_cmd_vel',10)
gz=GzNode()
def spin(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.02)
spin(1)
for _ in range(15):
    msg=Twist(); msg.linear.x=.1
    pub.publish(msg)
    ok,response=gz.request('/world/neural_lab/control',WorldControl(pause=True,multi_step=50),WorldControl,Boolean,3000)
    assert ok and response.data
    spin(.12)
fresh_nonzero=any(abs(v[1])>.01 for v in outputs)
spin(.65)
stale_outputs=outputs[-5:]
stopped=bool(stale_outputs) and all(max(abs(x) for x in v[1:])<1e-8 for v in stale_outputs)
result=dict(counts=counts,fresh_command_forwarded=fresh_nonzero,stale_command_stopped=stopped,
            final_commands=stale_outputs)
Path('results/ros_integration.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
node.destroy_node(); rclpy.shutdown()
assert all(v>0 for v in counts.values()) and fresh_nonzero and stopped
