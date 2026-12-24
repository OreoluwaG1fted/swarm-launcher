import json
import os
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

N = int(sys.argv[1])
OBS = json.load(open(os.path.expanduser("~/swarm_ws/scenarios/current.json")))["obstacles"]
RES, X0, Y0, W, H = 0.5, -150.0, -40.0, 600, 660   # 300 m x 330 m map, 0.5 m cells
L_OCC, L_FREE = 0.9, -0.35
SAMPLES = 64
TOL, MIN_HITS, MIN_Z = 1.0, 3, 2.0

cx = np.array([o["x"] for o in OBS], dtype=float)
cy = np.array([o["y"] for o in OBS], dtype=float)
hh = np.array([o["h"] for o in OBS], dtype=float)
is_cyl = np.array([o["type"] == "cylinder" for o in OBS])
rad = np.array([o.get("r", 0.0) for o in OBS], dtype=float)
hx = np.array([o.get("sx", 0.0) / 2.0 for o in OBS], dtype=float)
hy = np.array([o.get("sy", 0.0) / 2.0 for o in OBS], dtype=float)
hits = np.zeros(len(OBS), dtype=int)
revealed = np.zeros(len(OBS), dtype=bool)
lo = np.zeros((H, W), dtype=np.float32)
seen = np.zeros((H, W), dtype=bool)

rclpy.init()
node = Node("swarm_map", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
buf = Buffer()
TransformListener(buf, node)
map_pub = node.create_publisher(OccupancyGrid, "/map", QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
rev_pub = node.create_publisher(MarkerArray, "/swarm/revealed", 10)
fixed = [node.create_publisher(LaserScan, "/lidar%d" % (i + 1), 10) for i in range(N)]


def quat_to_rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def to_cells(x, y):
    ix = np.floor((x - X0) / RES).astype(int)
    iy = np.floor((y - Y0) / RES).astype(int)
    ok = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
    return ix[ok], iy[ok]


def publish_map():
    data = np.full((H, W), -1, dtype=np.int8)
    data[seen & (lo < -0.5)] = 0
    data[lo > 0.5] = 100
    g = OccupancyGrid()
    g.header.frame_id = "world"
    g.header.stamp = node.get_clock().now().to_msg()
    g.info.resolution = RES
    g.info.width = W
    g.info.height = H
    g.info.origin.position.x = X0
    g.info.origin.position.y = Y0
    g.info.origin.orientation.w = 1.0
    g.data = data.ravel().tolist()
    map_pub.publish(g)


def publish_revealed():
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
    rev_pub.publish(ma)


def on_scan(i, msg):
    msg.header.frame_id = "lidar_link%d" % i
    if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
        msg.header.stamp = node.get_clock().now().to_msg()
    fixed[i - 1].publish(msg)
    try:
        tf = buf.lookup_transform("odom", "lidar_link%d" % i, Time())
    except Exception:
        return
    ranges = np.array(msg.ranges, dtype=float)
    finite = np.isfinite(ranges) & (ranges > msg.range_min)
    rr = np.where(finite, ranges, msg.range_max)
    ang = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
    q, tr = tf.transform.rotation, tf.transform.translation
    origin = np.array([tr.x, tr.y, tr.z])
    pts = np.stack([rr * np.cos(ang), rr * np.sin(ang), np.zeros_like(rr)], axis=1)
    end = pts @ quat_to_rot((q.x, q.y, q.z, q.w)).T + origin
    hit = finite & (ranges < msg.range_max - 0.5) & (end[:, 2] > MIN_Z)

    # free space along every beam, occupied where a beam hit something
    s = (np.arange(SAMPLES) / float(SAMPLES))[None, :, None]
    seg = origin[None, None, :2] + (end[:, None, :2] - origin[None, None, :2]) * s
    fx, fy = to_cells(seg[:, :, 0].ravel(), seg[:, :, 1].ravel())
    np.add.at(lo, (fy, fx), L_FREE)
    seen[fy, fx] = True
    ox, oy = to_cells(end[hit, 0], end[hit, 1])
    np.add.at(lo, (oy, ox), L_OCC)
    seen[oy, ox] = True
    np.clip(lo, -5.0, 5.0, out=lo)

    # which obstacles did these hits land on?
    wp = end[hit]
    if len(wp) == 0:
        return
    px, py, pz = wp[:, 0][None, :], wp[:, 1][None, :], wp[:, 2][None, :]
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
        publish_revealed()


for k in range(N):
    node.create_subscription(LaserScan, "/scan%d" % (k + 1), lambda m, k=k: on_scan(k + 1, m), 10)
node.create_timer(1.0, publish_map)
node.create_timer(1.0, publish_revealed)
print("swarm map running for %d drones" % N, flush=True)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
