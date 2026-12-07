import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
class Fix(Node):
    def __init__(self):
        super().__init__('scan_fix')
        self.pub = self.create_publisher(LaserScan, '/scan_fixed', 10)
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.n = None
    def cb(self, m):
        if self.n is None:
            self.n = len(m.ranges)
        r = list(m.ranges)[:self.n]
        r += [float('inf')] * (self.n - len(r))
        i = list(m.intensities)[:self.n] if m.intensities else []
        i += [0.0] * (self.n - len(i)) if i else []
        m.ranges = r
        m.intensities = i
        m.angle_increment = (m.angle_max - m.angle_min) / (self.n - 1)
        self.pub.publish(m)
rclpy.init(); rclpy.spin(Fix())
