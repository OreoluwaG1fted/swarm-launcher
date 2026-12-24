import itertools
import json
import math
import os
import sys
import time
import traceback
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from pymavlink import mavutil
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

mav = mavutil.mavlink
HOME = os.path.expanduser("~")
CTRL = HOME + "/swarm_ws/control/commands"
SCEN = HOME + "/swarm_ws/scenarios/current.json"
BASE = 14750
N = int(sys.argv[1])
DT = 0.1
R_EARTH = 111319.49
GUIDED, LAND = 4, 9
FORMS = ("wedge", "line", "column", "ring", "grid", "stack")
AIRBORNE = ("HOLD", "FLYING", "ARRIVED")

CRUISE_SPEED = 3.0
MAX_SPEED = 4.5
MAX_VZ = 2.0
MAX_ACC = 2.5
FORM_GAIN = 0.8
SAFE_DIST = 4.0
SEP_GAIN = 3.0
INFLUENCE = 14.0
OBST_GAIN = 6.0
SWIRL = 0.8
MIN_ALT = 4.0

# ---------------------------------------------------------------- scenario
scen = json.load(open(SCEN))


class Obstacle:
    def __init__(self, d):
        self.kind = d["type"]
        self.x, self.y, self.h = float(d["x"]), float(d["y"]), float(d["h"])
        if self.kind == "cylinder":
            self.r = float(d["r"])
            self.rad = self.r
        else:
            self.hx, self.hy = float(d["sx"]) / 2.0, float(d["sy"]) / 2.0
            self.rad = math.hypot(self.hx, self.hy)

    def sdf(self, p):
        """signed distance to the obstacle and the outward unit normal"""
        if self.kind == "cylinder":
            dx, dy = p[0] - self.x, p[1] - self.y
            rho = math.hypot(dx, dy)
            ur = np.array([dx / rho, dy / rho, 0.0]) if rho > 1e-6 else np.array([1.0, 0.0, 0.0])
            qx = rho - self.r
            qz = abs(p[2] - self.h / 2.0) - self.h / 2.0
            uz = np.array([0.0, 0.0, 1.0 if p[2] >= self.h / 2.0 else -1.0])
            ox, oz = max(qx, 0.0), max(qz, 0.0)
            out = math.hypot(ox, oz)
            if out > 1e-6:
                return out, (ur * ox + uz * oz) / out
            return (qx, ur) if qx > qz else (qz, uz)
        c = np.array([self.x, self.y, self.h / 2.0])
        half = np.array([self.hx, self.hy, self.h / 2.0])
        d = p - c
        q = np.abs(d) - half
        o = np.maximum(q, 0.0)
        out = float(np.linalg.norm(o))
        s = np.where(d >= 0, 1.0, -1.0)
        if out > 1e-6:
            return out, o * s / out
        k = int(np.argmax(q))
        n = np.zeros(3)
        n[k] = s[k]
        return float(q[k]), n


OBS = [Obstacle(o) for o in scen["obstacles"]]

G = {
    "state": "IDLE", "form": "wedge", "spacing": 6.0, "pgoals": {}, "active": set(), "speed": CRUISE_SPEED,
    "alt": float(scen["cruise_alt"]),
    "goal": np.array([scen["goal"][0], scen["goal"][1], float(scen["cruise_alt"])]),
    "heading": math.atan2(scen["goal"][0], scen["goal"][1]),
    "slots": [], "queue": [], "n": 0, "announced": False,
}

# ---------------------------------------------------------------- drones
conns = []
for i in range(N):
    c = mavutil.mavlink_connection("udpin:127.0.0.1:%d" % (BASE + 10 * i))
    if c.wait_heartbeat(timeout=120) is None:
        print("no heartbeat from drone %d, giving up" % (i + 1), flush=True)
        sys.exit(1)
    conns.append(c)
    print("connected drone %d" % (i + 1), flush=True)

st = [{"armed": False, "mode": None, "pos": None, "vel": np.zeros(3)} for _ in range(N)]
vcmd = [np.zeros(3) for _ in range(N)]
trails = [deque(maxlen=300) for _ in range(N)]
ORIGIN = None
last = {}
try:
    CMD_POS = os.path.getsize(CTRL)
except OSError:
    CMD_POS = 0


def due(key, period):
    now = time.time()
    if now - last.get(key, 0) >= period:
        last[key] = now
        return True
    return False


def cmd(sid, command, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
    conns[sid - 1].mav.command_long_send(sid, 1, command, 0, p1, p2, p3, p4, p5, p6, p7)


for i in range(N):
    cmd(i + 1, 511, 33, 100000)  # GLOBAL_POSITION_INT at 10 Hz


def send_vel(i, v):
    # v is east/north/up; MAVLink wants north/east/down. Velocity-only mask.
    conns[i].mav.set_position_target_local_ned_send(
        0, i + 1, 1, mav.MAV_FRAME_LOCAL_NED, 3527,
        0, 0, 0, float(v[1]), float(v[0]), float(-v[2]), 0, 0, 0, 0, 0)


def poll():
    global ORIGIN
    for i, c in enumerate(conns):
        while True:
            m = c.recv_match(blocking=False)
            if m is None:
                break
            if m.get_srcSystem() != i + 1:
                continue
            t = m.get_type()
            s = st[i]
            if t == "HEARTBEAT" and m.autopilot != mav.MAV_AUTOPILOT_INVALID:
                s["armed"] = bool(m.base_mode & 128)
                s["mode"] = m.custom_mode
            elif t == "GLOBAL_POSITION_INT":
                if m.lat == 0 and m.lon == 0:
                    continue
                lat, lon = m.lat / 1e7, m.lon / 1e7
                if ORIGIN is None:
                    if i != 0:
                        continue
                    ORIGIN = (lat, lon)
                x = (lon - ORIGIN[1]) * R_EARTH * math.cos(math.radians(ORIGIN[0]))
                y = (lat - ORIGIN[0]) * R_EARTH
                s["pos"] = np.array([x, y, m.relative_alt / 1000.0])
                s["vel"] = np.array([m.vy / 100.0, m.vx / 100.0, -m.vz / 100.0])


# ---------------------------------------------------------------- algorithm
def slot_offset(form, k, n, s):
    """(forward, right, up) offset of follower k (1..n-1) from the leader"""
    m = n - 1
    rank = (k + 1) // 2
    side = 1 if k % 2 else -1
    if form == "line":
        return (0.0, side * s * rank, 0.0)
    if form == "column":
        return (-s * k, 0.0, 0.0)
    if form == "ring":
        r = max(s, s / (2 * math.sin(math.pi / m))) if m >= 2 else s
        a = 2 * math.pi * (k - 1) / m
        return (r * math.cos(a), r * math.sin(a), 0.0)
    if form == "grid":
        w = max(1, int(math.ceil(math.sqrt(m))))
        row = (k - 1) // w + 1
        col = (k - 1) % w - (w - 1) / 2.0
        return (-s * row, s * col, 0.0)
    if form == "stack":
        return (-0.5 * s * rank, 0.0, side * 0.6 * s * rank)
    return (-s * rank, side * s * rank, 0.0)  # wedge


def rot(off, psi):
    fwd, right, up = off
    return np.array([fwd * math.sin(psi) + right * math.cos(psi),
                     fwd * math.cos(psi) - right * math.sin(psi), up])


def obstacle_force(p, gdir):
    f = np.zeros(3)
    for ob in OBS:
        if math.hypot(p[0] - ob.x, p[1] - ob.y) > ob.rad + INFLUENCE:
            continue
        d, n = ob.sdf(p)
        if d >= INFLUENCE:
            continue
        s = (INFLUENCE - max(d, 0.0)) / INFLUENCE
        f += n * s * OBST_GAIN
        if abs(n[2]) < 0.7:  # swirl sideways so drones slide around, not stall
            t = np.array([-n[1], n[0], 0.0])
            if np.dot(t, gdir) < 0:
                t = -t
            f += t * s * OBST_GAIN * SWIRL
    if p[2] < MIN_ALT:
        f[2] += MIN_ALT - p[2]
    return f


def separation(i, P):
    f = np.zeros(3)
    safe = max(1.0, min(SAFE_DIST, 0.6 * G["spacing"]))
    for j in range(N):
        if j == i:
            continue
        d = P[i] - P[j]
        dist = float(np.linalg.norm(d))
        if dist < 1e-3:
            f += np.array([1.0, 0.0, 0.0])
        elif dist < safe:
            f += d / dist * (safe - dist) / safe * SEP_GAIN
    return f


CRUMBS = []


def best_assignment(P, S):
    """give each follower the slot that keeps total travel smallest"""
    m = len(S)
    if m > 7:
        return list(range(m))
    best, best_cost = list(range(m)), 1e18
    for perm in itertools.permutations(range(m)):
        cost = sum(float(np.linalg.norm(P[k + 1] - S[perm[k]])) for k in range(m))
        if cost < best_cost:
            best, best_cost = list(perm), cost
    return best


def column_slots(L):
    """slots along the path the leader actually flew"""
    need = [G["spacing"] * k for k in range(1, N)]
    slots = []
    dist, prev, idx, ni = 0.0, L, len(CRUMBS) - 1, 0
    while ni < len(need) and idx >= 0:
        seg = float(np.linalg.norm(prev - CRUMBS[idx]))
        while ni < len(need) and dist + seg >= need[ni]:
            t = (need[ni] - dist) / max(seg, 1e-6)
            slots.append(prev + (CRUMBS[idx] - prev) * t)
            ni += 1
        dist += seg
        prev = CRUMBS[idx]
        idx -= 1
    while ni < len(need):
        slots.append(prev + rot((-(need[ni] - dist), 0.0, 0.0), G["heading"]))
        ni += 1
    return slots


def formation_slots(L):
    if not CRUMBS or np.linalg.norm(L - CRUMBS[-1]) >= 0.5:
        CRUMBS.append(L.copy())
        if len(CRUMBS) > 4000:
            del CRUMBS[:1000]
    if G["form"] == "column":
        return column_slots(L)
    return [L + rot(slot_offset(G["form"], k, N, G["spacing"]), G["heading"]) for k in range(1, N)]


def control():
    P = [s["pos"] for s in st]
    L = P[0]
    gv0 = G["goal"] - L
    if G["state"] == "FLYING" and math.hypot(gv0[0], gv0[1]) > 8.0:
        th = math.atan2(gv0[0], gv0[1])
        dh = (th - G["heading"] + math.pi) % (2 * math.pi) - math.pi
        G["heading"] += dh * 0.04
    raw = formation_slots(L)
    cfg = (G["form"], G["spacing"], N)
    if cfg != G.get("cfg"):
        G["cfg"] = cfg
        G["perm"] = best_assignment(P, raw)
    S = [raw[G["perm"][k]] for k in range(N - 1)]
    G["slots"] = S
    if due("ferr", 3):
        print("formation %s | slot errors (m): %s" % (G["form"], " ".join(
            "%.1f" % np.linalg.norm(P[k] - S[k - 1]) for k in range(1, N))), flush=True)
    gvec = G["goal"] - L
    gh = np.array([gvec[0], gvec[1], 0.0])
    gdir = gh / (np.linalg.norm(gh) + 1e-6)

    vdes = np.zeros(3)
    if G["state"] == "FLYING":
        if math.hypot(gvec[0], gvec[1]) < 3.0 and abs(gvec[2]) < 3.0:
            G["state"] = "ARRIVED"
            print("leader reached the goal", flush=True)
        else:
            dist = float(np.linalg.norm(gvec))
            errs = [float(np.linalg.norm(P[k] - S[k - 1])) for k in range(1, N) if k not in G["pgoals"]]
            lag = max(0.0, (max(errs) if errs else 0.0) - 0.5 * G["spacing"])
            scale = min(1.0, max(0.2, 1.0 - lag / (2.0 * G["spacing"])))
            speed = min(G["speed"] * scale, dist * 0.6)
            vdes = gvec / (dist + 1e-6) * speed

    targets = [vdes + obstacle_force(L, gdir)]
    for k in range(1, N):
        targets.append(FORM_GAIN * (S[k - 1] - P[k]) + vcmd[0]
                       + obstacle_force(P[k], gdir) + separation(k, P))
    for k in list(G["pgoals"]):
        if k < 1 or k >= N:
            continue
        pv = G["pgoals"][k] - P[k]
        pd = float(np.linalg.norm(pv))
        ph = np.array([pv[0], pv[1], 0.0])
        ph = ph / (np.linalg.norm(ph) + 1e-6)
        des = np.zeros(3)
        if k in G["active"]:
            des = pv / (pd + 1e-6) * min(G.get("speed", CRUISE_SPEED), pd * 0.6)
        targets[k] = des + obstacle_force(P[k], ph) + separation(k, P)
    for i, v in enumerate(targets):
        v = v.copy()
        v[2] = max(-MAX_VZ, min(MAX_VZ, v[2]))
        n = float(np.linalg.norm(v))
        if n > MAX_SPEED:
            v *= MAX_SPEED / n
        delta = v - vcmd[i]
        dn = float(np.linalg.norm(delta))
        lim = MAX_ACC * DT
        if dn > lim:
            delta *= lim / dn
        vcmd[i] = vcmd[i] + delta
        if st[i]["armed"] and st[i]["mode"] == GUIDED:
            send_vel(i, vcmd[i])


# ---------------------------------------------------------------- states
def takeoff_step():
    ready = True
    for i in range(N):
        s = st[i]
        sid = i + 1
        if s["pos"][2] >= 0.85 * G["alt"]:
            continue
        ready = False
        if not s["armed"]:
            if s["mode"] != GUIDED:
                if due(("mode", i), 2):
                    cmd(sid, 176, 1, GUIDED)
            elif due(("arm", i), 3):
                cmd(sid, 400, 1)
        elif s["mode"] != GUIDED:
            if due(("mode", i), 2):
                cmd(sid, 176, 1, GUIDED)
        elif due(("tk", i), 4):
            cmd(sid, 22, p7=G["alt"])
    if ready:
        G["state"] = "HOLD"
        G["cfg"] = None
        CRUMBS.clear()
        print("all drones airborne: HOLD (use 'goal X Y' or 'go')", flush=True)


def land_step():
    done = True
    for i in range(N):
        s = st[i]
        if s["pos"][2] > 0.4:
            done = False
        if s["armed"] and s["mode"] != LAND and due(("mode", i), 2):
            cmd(i + 1, 176, 1, LAND)
    if done:
        G["state"] = "IDLE"
        print("landed", flush=True)


def handle(c):
    name = c[0].lower()
    try:
        if name == "formation" and c[1] in FORMS:
            G["form"] = c[1]
        elif name == "spacing":
            G["spacing"] = max(1.5, min(30.0, float(c[1])))
        elif name == "speed":
            G["speed"] = max(0.5, min(5.0, float(c[1])))
        elif name == "altitude":
            G["alt"] = max(6.0, min(60.0, float(c[1])))
            G["goal"][2] = G["alt"]
        elif name == "goal" and len(c) >= 4:
            k = int(c[1]) - 1
            if k < 0 or k >= N:
                print("no such drone:", c[1], flush=True)
                return
            gx, gy = float(c[2]), float(c[3])
            if k == 0:
                G["goal"][0], G["goal"][1], G["goal"][2] = gx, gy, G["alt"]
                if G["state"] in AIRBORNE:
                    G["state"] = "FLYING"
            else:
                G["pgoals"][k] = np.array([gx, gy, G["alt"]])
                if G["state"] in AIRBORNE:
                    G["active"].add(k)
        elif name == "rejoin":
            if c[1] == "all":
                G["pgoals"].clear()
                G["active"].clear()
            else:
                k = int(c[1]) - 1
                G["pgoals"].pop(k, None)
                G["active"].discard(k)
        elif name == "goal":
            G["goal"][0], G["goal"][1], G["goal"][2] = float(c[1]), float(c[2]), G["alt"]
            if G["state"] in AIRBORNE:
                G["state"] = "FLYING"
        elif name == "go":
            G["active"].update(G["pgoals"].keys())
            if G["state"] in AIRBORNE:
                G["state"] = "FLYING"
        elif name == "takeoff":
            if G["state"] == "IDLE":
                G["state"] = "TAKEOFF"
        elif name == "hold":
            G["active"].clear()
            if G["state"] in AIRBORNE:
                G["state"] = "HOLD"
        elif name == "land":
            G["pgoals"].clear()
            G["active"].clear()
            G["state"] = "LANDING"
        else:
            print("unknown command:", c, flush=True)
            return
        print("command ok:", " ".join(c), flush=True)
    except (IndexError, ValueError):
        print("bad command:", c, flush=True)


def read_commands():
    global CMD_POS
    try:
        size = os.path.getsize(CTRL)
    except OSError:
        return []
    if size < CMD_POS:
        CMD_POS = 0
    if size == CMD_POS:
        return []
    with open(CTRL) as f:
        f.seek(CMD_POS)
        data = f.read()
        CMD_POS = f.tell()
    return [ln.split() for ln in data.splitlines() if ln.strip()]


# ---------------------------------------------------------------- RViz markers
def col(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def pt(p):
    return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def new_marker(ns, mid, mtype):
    m = Marker()
    m.header.frame_id = "world"
    m.header.stamp.sec = 0
    m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
    m.pose.orientation.w = 1.0
    return m


def set_pos(m, p):
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(p[0]), float(p[1]), float(p[2])


def publish_obstacles():
    ma = MarkerArray()
    for i, o in enumerate(OBS):
        cyl = o.kind == "cylinder"
        m = new_marker("obs", i, Marker.CYLINDER if cyl else Marker.CUBE)
        set_pos(m, (o.x, o.y, o.h / 2.0))
        if cyl:
            m.scale.x = m.scale.y = 2.0 * o.r
        else:
            m.scale.x, m.scale.y = 2.0 * o.hx, 2.0 * o.hy
        m.scale.z = o.h
        m.color = col(0.2, 0.55, 0.2, 0.95) if cyl else col(0.6, 0.6, 0.65, 0.95)
        ma.markers.append(m)
    pub_obs.publish(ma)


def publish_dynamic():
    ma = MarkerArray()
    for i in range(N):
        p = st[i]["pos"]
        m = new_marker("drone", i, Marker.SPHERE)
        set_pos(m, p)
        m.scale.x = m.scale.y = m.scale.z = 2.0
        m.color = col(1.0, 0.5, 0.0) if i == 0 else col(0.2, 0.8, 1.0)
        ma.markers.append(m)
        t = new_marker("label", i, Marker.TEXT_VIEW_FACING)
        set_pos(t, p + np.array([0.0, 0.0, 3.0]))
        t.scale.z = 2.5
        t.color = col(1.0, 1.0, 1.0)
        t.text = "D%d" % (i + 1)
        ma.markers.append(t)
        if len(trails[i]) >= 2:
            tr = new_marker("trail", i, Marker.LINE_STRIP)
            tr.scale.x = 0.3
            tr.color = col(1.0, 0.5, 0.0, 0.8) if i == 0 else col(0.2, 0.8, 1.0, 0.6)
            tr.points = [pt(q) for q in trails[i]]
            ma.markers.append(tr)
    L = st[0]["pos"]
    if G["slots"] and G["state"] in AIRBORNE:
        sm = new_marker("slots", 0, Marker.SPHERE_LIST)
        sm.scale.x = sm.scale.y = sm.scale.z = 1.0
        sm.color = col(1.0, 1.0, 1.0, 0.35)
        lm = new_marker("links", 0, Marker.LINE_LIST)
        lm.scale.x = 0.1
        lm.color = col(1.0, 1.0, 1.0, 0.4)
        for si, s in enumerate(G["slots"]):
            if (si + 1) in G["pgoals"]:
                continue
            sm.points.append(pt(s))
            lm.points.append(pt(L))
            lm.points.append(pt(s))
        ma.markers.append(sm)
        ma.markers.append(lm)
    g = G["goal"]
    gm = new_marker("goal", 0, Marker.CYLINDER)
    set_pos(gm, (g[0], g[1], 20.0))
    gm.scale.x = gm.scale.y = 8.0
    gm.scale.z = 40.0
    gm.color = col(0.2, 1.0, 0.2, 0.3)
    ma.markers.append(gm)
    gt = new_marker("goal", 1, Marker.TEXT_VIEW_FACING)
    set_pos(gt, (g[0], g[1], 45.0))
    gt.scale.z = 4.0
    gt.color = col(0.2, 1.0, 0.2)
    gt.text = "GOAL"
    ma.markers.append(gt)
    for k in list(G.get("drawn", set()) - set(G["pgoals"])):
        for ns in ("pgoal", "pgoal_label"):
            dm = new_marker(ns, k, Marker.CYLINDER)
            dm.action = Marker.DELETE
            ma.markers.append(dm)
    G["drawn"] = set(G["pgoals"])
    for k, pg in G["pgoals"].items():
        pm = new_marker("pgoal", k, Marker.CYLINDER)
        set_pos(pm, (pg[0], pg[1], 15.0))
        pm.scale.x = pm.scale.y = 4.0
        pm.scale.z = 30.0
        pm.color = col(1.0, 0.8, 0.2, 0.35)
        ma.markers.append(pm)
        lbl = new_marker("pgoal_label", k, Marker.TEXT_VIEW_FACING)
        set_pos(lbl, (pg[0], pg[1], 34.0))
        lbl.scale.z = 3.0
        lbl.color = col(1.0, 0.8, 0.2)
        lbl.text = "G%d" % (k + 1)
        ma.markers.append(lbl)
    stt = new_marker("status", 0, Marker.TEXT_VIEW_FACING)
    set_pos(stt, L + np.array([0.0, 0.0, 10.0]))
    stt.scale.z = 3.0
    stt.color = col(1.0, 1.0, 0.4)
    stt.text = "%s | %s | %.0f m" % (G["state"], G["form"], G["spacing"])
    ma.markers.append(stt)
    pub_dyn.publish(ma)


# ---------------------------------------------------------------- main loop
def tick():
    try:
        G["n"] += 1
        cmds = G["queue"][:]
        G["queue"].clear()
        cmds += read_commands()
        for c in cmds:
            handle(c)
        if G["n"] % 10 == 0:
            publish_obstacles()
        poll()
        if ORIGIN is None or any(s["pos"] is None for s in st):
            return
        if not G["announced"]:
            G["announced"] = True
            print("start positions (east, north): " + "  ".join(
                "D%d (%.1f, %.1f)" % (i + 1, s["pos"][0], s["pos"][1]) for i, s in enumerate(st)),
                flush=True)
        state = G["state"]
        if state == "TAKEOFF":
            takeoff_step()
        elif state == "LANDING":
            land_step()
        elif state in AIRBORNE:
            control()
        else:
            for v in vcmd:
                v[:] = 0.0
        if G["n"] % 5 == 0:
            for i in range(N):
                trails[i].append(st[i]["pos"].copy())
        if G["n"] % 2 == 0:
            publish_dynamic()
    except Exception:
        if due("err", 5):
            traceback.print_exc()
            sys.stdout.flush()


def on_goal(msg):
    G["queue"].append(["goal", "%.2f" % msg.pose.position.x, "%.2f" % msg.pose.position.y])


rclpy.init()
node = Node("swarm_node")
pub_dyn = node.create_publisher(MarkerArray, "/swarm/markers", 10)
pub_obs = node.create_publisher(MarkerArray, "/swarm/obstacles", 10)
tf_static = StaticTransformBroadcaster(node)
tfm = TransformStamped()
tfm.header.stamp = node.get_clock().now().to_msg()
tfm.header.frame_id = "map"
tfm.child_frame_id = "world"
tfm.transform.rotation.w = 1.0
tf_static.sendTransform(tfm)
node.create_subscription(PoseStamped, "/goal_pose", on_goal, 10)
node.create_timer(DT, tick)
print("swarm node running with %d drones and %d obstacles" % (N, len(OBS)), flush=True)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
