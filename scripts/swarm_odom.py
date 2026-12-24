import math
import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from pymavlink import mavutil
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

N = int(sys.argv[1])
R_EARTH = 111319.49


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


conns = []
for i in range(N):
    c = mavutil.mavlink_connection("udpin:127.0.0.1:%d" % (14850 + 10 * i))
    print("waiting for drone %d..." % (i + 1), flush=True)
    while c.wait_heartbeat(timeout=10) is None:
        pass
    for msg_id in (30, 33):  # ATTITUDE and GLOBAL_POSITION_INT at 20 Hz
        c.mav.command_long_send(i + 1, 1, 511, 0, msg_id, 50000, 0, 0, 0, 0, 0)
    conns.append(c)
print("connected to %d drones" % N, flush=True)

rclpy.init()
node = Node("swarm_odom", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
tfb = TransformBroadcaster(node)
stb = StaticTransformBroadcaster(node)
t0 = node.get_clock().now().to_msg()
stb.sendTransform([make_tf(t0, "base_link%d" % (i + 1), "lidar_link%d" % (i + 1),
                           (0.0, 0.0, 0.12), (0.0, 0.0, 0.0, 1.0)) for i in range(N)])
state = [{"pos": None, "att": None} for _ in range(N)]
origin = None


def tick():
    global origin
    for i, c in enumerate(conns):
        while True:
            m = c.recv_match(blocking=False)
            if m is None:
                break
            if m.get_srcSystem() != i + 1:
                continue
            t = m.get_type()
            if t == "GLOBAL_POSITION_INT" and not (m.lat == 0 and m.lon == 0):
                lat, lon = m.lat / 1e7, m.lon / 1e7
                if origin is None:
                    if i != 0:
                        continue
                    origin = (lat, lon)
                x = (lon - origin[1]) * R_EARTH * math.cos(math.radians(origin[0]))
                y = (lat - origin[0]) * R_EARTH
                state[i]["pos"] = (x, y, m.relative_alt / 1000.0)
            elif t == "ATTITUDE":
                state[i]["att"] = (m.roll, m.pitch, m.yaw)
    stamp = node.get_clock().now().to_msg()
    if stamp.sec == 0 and stamp.nanosec == 0:
        return  # waiting for the simulation clock
    tfs = []
    for i, s in enumerate(state):
        if s["pos"] is None or s["att"] is None:
            continue
        x, y, z = s["pos"]
        roll, pitch, yaw = s["att"]
        tfs.append(make_tf(stamp, "odom", "base_footprint%d" % (i + 1), (x, y, 0.0),
                           quat(0.0, 0.0, math.pi / 2.0 - yaw)))
        tfs.append(make_tf(stamp, "base_footprint%d" % (i + 1), "base_link%d" % (i + 1),
                           (0.0, 0.0, z), quat(roll, -pitch, 0.0)))
    if tfs:
        tfb.sendTransform(tfs)


node.create_timer(0.05, tick)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
