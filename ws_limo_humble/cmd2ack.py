import math, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from ackermann_msgs.msg import AckermannDrive
WB = 0.2      # LIMO 축간거리(m)
MAX_STEER = 0.48
class C(Node):
    def __init__(self):
        super().__init__('cmd2ack')
        self.pub = self.create_publisher(AckermannDrive, '/limo/ack_cmd', 10)
        self.create_subscription(Twist, '/cmd_vel', self.cb, 10)
    def cb(self, t):
        a = AckermannDrive(); v = t.linear.x; a.speed = v
        if abs(v) > 0.01:
            s = math.atan(WB * t.angular.z / v)
            a.steering_angle = max(-MAX_STEER, min(MAX_STEER, s))
        self.pub.publish(a)
rclpy.init(); rclpy.spin(C())
