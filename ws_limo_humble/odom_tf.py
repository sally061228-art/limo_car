# /odom 토픽 → TF(odom → base_link). 드라이버가 TF를 안 보내는 로봇용
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
rclpy.init(); n = Node('odom_tf'); br = TransformBroadcaster(n)
def cb(m):
    t = TransformStamped()
    t.header.stamp = m.header.stamp if m.header.stamp.sec else n.get_clock().now().to_msg()
    t.header.frame_id = 'odom'; t.child_frame_id = 'base_link'
    t.transform.translation.x = m.pose.pose.position.x
    t.transform.translation.y = m.pose.pose.position.y
    t.transform.rotation = m.pose.pose.orientation
    br.sendTransform(t)
n.create_subscription(Odometry, '/odom', cb, qos_profile_sensor_data)
rclpy.spin(n)
