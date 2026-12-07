import rclpy, time
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time
rclpy.init(); n = Node('wall_clock'); p = n.create_publisher(Clock, '/clock', 10)
def tick():
    t = time.time(); m = Clock(); m.clock = Time(sec=int(t), nanosec=int((t % 1) * 1e9)); p.publish(m)
n.create_timer(0.01, tick); rclpy.spin(n)
