import json
import os

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

OBS = json.load(open(os.path.expanduser("~/swarm_ws/scenarios/current.json")))["obstacles"]
TOL = 1.0      # metres between a beam hit and an obstacle's outline
MIN_HITS = 3   # beams needed before an obstacle counts as detected
MIN_Z = 2.0    # ignore hits near the ground

cx = np.array([o["x"] for o in OBS], dtype=float)
cy = np.array([o["y"] for o in OBS], dtype=float)
hh = np.array([o["h"] for o in OBS], dtype=float)
is_cyl = np.array([o["type"] == "cylinder" for o in OBS])
rad = np.array([o.get("r", 0.0) for o in OBS], dtype=float)
hx = np.array([o.get("sx", 0.0) / 2.0 for o in OBS], dtype=float)
hy = np.array([o.get("sy", 0.0) / 2.0 for o in OBS], dtype=float)
hits = np.zeros(len(OBS), dtype=int)
revealed = np.zeros(len(OBS), dtype=bool)

rclpy.init()
node = Node("reveal", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
buf = Buffer()
TransformListener(buf, node)
pub = node.create_publisher(MarkerArray, "/swarm/revealed", 10)


def quat_to_rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def publish():
    ma = MarkerArray()
    for i in np.nonzero(revealed)[0]:
        o = OBS[int(i)]
        cyl = o["type"] == "cylinder"
        m = Marker()
        m.header.frame_id = "world"
        m.ns, m.id, m.action = "revealed", int(i), Marker.ADD
        m.type = Marker.CYLINDER if cyl else Marker.CUBE
        m.pose.position.x, m.pose.position.y = float(o["x"]), float(o["y"])
        m.pose.position.z = float(o["h"]) / 2.0
        m.pose.orientation.w = 1.0
        if cyl:
            m.scale.x = m.scale.y = 2.0 * float(o["r"])
        else:
            m.scale.x, m.scale.y = float(o["sx"]), float(o["sy"])
        m.scale.z = float(o["h"])
        m.color = ColorRGBA(r=0.2, g=0.6, b=0.2, a=0.95) if cyl else ColorRGBA(r=0.65, g=0.65, b=0.7, a=0.95)
        ma.markers.append(m)
    t = Marker()
    t.header.frame_id = "world"
    t.ns, t.id, t.type, t.action = "count", 99999, Marker.TEXT_VIEW_FACING, Marker.ADD
    t.pose.position.x, t.pose.position.y, t.pose.position.z = 0.0, -10.0, 30.0
    t.pose.orientation.w = 1.0
    t.scale.z = 3.0
    t.color = ColorRGBA(r=1.0, g=1.0, b=0.4, a=1.0)
    t.text = "obstacles detected: %d / %d" % (int(revealed.sum()), len(OBS))
    ma.markers.append(t)
    pub.publish(ma)


def on_scan(msg):
    try:
        tf = buf.lookup_transform("odom", "lidar_link", Time())
    except Exception:
        return
    ranges = np.array(msg.ranges, dtype=float)
    ang = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
    ok = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max - 0.5)
    if not ok.any():
        return
    r, a = ranges[ok], ang[ok]
    pts = np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)], axis=1)
    q, tr = tf.transform.rotation, tf.transform.translation
    world = pts @ quat_to_rot((q.x, q.y, q.z, q.w)).T + np.array([tr.x, tr.y, tr.z])
    world = world[world[:, 2] > MIN_Z]
    if len(world) == 0:
        return
    px, py, pz = world[:, 0][None, :], world[:, 1][None, :], world[:, 2][None, :]
    d_cyl = np.abs(np.hypot(px - cx[:, None], py - cy[:, None]) - rad[:, None])
    dx = np.abs(px - cx[:, None]) - hx[:, None]
    dy = np.abs(py - cy[:, None]) - hy[:, None]
    d_box = np.abs(np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0))
    dist = np.where(is_cyl[:, None], d_cyl, d_box)
    near = (dist < TOL) & (pz <= hh[:, None])
    hits[:] += near.sum(axis=1)
    new = (hits >= MIN_HITS) & ~revealed
    if new.any():
        revealed[new] = True
        print("detected obstacles:", int(revealed.sum()), flush=True)
        publish()


node.create_subscription(LaserScan, "/scan", on_scan, 10)
node.create_timer(1.0, publish)
print("reveal node running: %d obstacles hidden until the lidar sees them" % len(OBS), flush=True)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
