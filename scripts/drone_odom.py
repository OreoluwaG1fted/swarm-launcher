import math

import rclpy
from geometry_msgs.msg import TransformStamped
from pymavlink import mavutil
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

PORT = 14850


def quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def make_tf(stamp, parent, child, xyz, q):
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x = float(xyz[0])
    t.transform.translation.y = float(xyz[1])
    t.transform.translation.z = float(xyz[2])
    t.transform.rotation.x = float(q[0])
    t.transform.rotation.y = float(q[1])
    t.transform.rotation.z = float(q[2])
    t.transform.rotation.w = float(q[3])
    return t


conn = mavutil.mavlink_connection("udpin:127.0.0.1:%d" % PORT)
print("waiting for the drone...", flush=True)
while conn.wait_heartbeat(timeout=10) is None:
    pass
for msg_id in (30, 32):  # ATTITUDE and LOCAL_POSITION_NED at 20 Hz
    conn.mav.command_long_send(1, 1, 511, 0, msg_id, 50000, 0, 0, 0, 0, 0)
print("connected to the drone", flush=True)

rclpy.init()
node = Node("drone_odom", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
tfb = TransformBroadcaster(node)
stb = StaticTransformBroadcaster(node)
stb.sendTransform(make_tf(node.get_clock().now().to_msg(), "base_link", "lidar_link",
                          (0.0, 0.0, 0.12), (0.0, 0.0, 0.0, 1.0)))
state = {"pos": None, "att": None}


def tick():
    while True:
        m = conn.recv_match(blocking=False)
        if m is None:
            break
        t = m.get_type()
        if t == "LOCAL_POSITION_NED":
            state["pos"] = (m.x, m.y, m.z)
        elif t == "ATTITUDE":
            state["att"] = (m.roll, m.pitch, m.yaw)
    if state["pos"] is None or state["att"] is None:
        return
    stamp = node.get_clock().now().to_msg()
    if stamp.sec == 0 and stamp.nanosec == 0:
        return  # waiting for the simulation clock
    north, east, down = state["pos"]
    roll, pitch, yaw = state["att"]
    yaw_enu = math.pi / 2.0 - yaw
    tfb.sendTransform([
        make_tf(stamp, "odom", "base_footprint", (east, north, 0.0), quat(0.0, 0.0, yaw_enu)),
        make_tf(stamp, "base_footprint", "base_link", (0.0, 0.0, -down), quat(roll, -pitch, 0.0)),
    ])


node.create_timer(0.05, tick)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
