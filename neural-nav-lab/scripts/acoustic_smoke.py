import json,time,math
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from gz.transport import Node as GzNode
from gz.msgs.world_control_pb2 import WorldControl
from gz.msgs.boolean_pb2 import Boolean
rclpy.init(); node=Node('acoustic_smoke_test'); received=[]
node.create_subscription(Float32MultiArray,'/neural/acoustic',lambda msg:received.append(list(msg.data)),10)
gz=GzNode()
for _ in range(15):
 ok,r=gz.request('/world/neural_lab/control',WorldControl(pause=True,multi_step=50),WorldControl,Boolean,5000)
 assert ok and r.data
 until=time.monotonic()+.15
 while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.02)
result=dict(messages=len(received),channels=len(received[-1]) if received else 0,
            finite=bool(received) and all(math.isfinite(x) for row in received for x in row))
Path('results/acoustic_ros_smoke.json').write_text(json.dumps(result,indent=2));print(result)
node.destroy_node();rclpy.shutdown()
assert result['messages']>0 and result['channels']==72 and result['finite']
