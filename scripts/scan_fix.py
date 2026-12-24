import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan

rclpy.init()
node = Node("scan_fix", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
pub = node.create_publisher(LaserScan, "/scan", 10)


def relay(msg):
    msg.header.frame_id = "lidar_link"
    if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
        msg.header.stamp = node.get_clock().now().to_msg()
    pub.publish(msg)


node.create_subscription(LaserScan, "/scan_raw", relay, 10)
print("relaying /scan_raw to /scan with frame lidar_link", flush=True)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
