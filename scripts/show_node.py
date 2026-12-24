import colorsys
import json
import math
import os
import sys
import time
import traceback

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

HOME = os.path.expanduser("~")
CMD = HOME + "/swarm_ws/control/show_commands"
SHAPES = HOME + "/swarm_ws/shapes"
N = int(sys.argv[1])
DT = 0.05
CENTER = (0.0, 60.0)
AMAX = 4.0
PRESETS = ("circle", "star", "heart", "square", "triangle", "spiral", "wave", "disc", "grid", "line")
NAMED = {"white": (1, 1, 1), "red": (1, 0.15, 0.1), "green": (0.2, 1, 0.3), "blue": (0.25, 0.45, 1),
         "yellow": (1, 0.9, 0.2), "magenta": (1, 0.2, 0.9), "cyan": (0.2, 0.95, 1), "orange": (1, 0.55, 0.1)}


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def seg_len(poly):
    d = np.diff(poly, axis=0)
    return float(np.hypot(d[:, 0], d[:, 1]).sum())


def resample(poly, count, closed):
    poly = np.asarray(poly, dtype=float)
    if closed:
        poly = np.vstack([poly, poly[:1]])
    d = np.diff(poly, axis=0)
    seg = np.hypot(d[:, 0], d[:, 1])
    total = float(seg.sum())
    if total < 1e-9:
        return np.repeat(poly[:1], count, axis=0)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    if closed:
        s = np.arange(count) * total / count
    elif count > 1:
        s = np.linspace(0.0, total, count)
    else:
        s = np.array([total / 2.0])
    return np.stack([np.interp(s, cum, poly[:, 0]), np.interp(s, cum, poly[:, 1])], axis=1)


def normalize(poly):
    poly = np.asarray(poly, dtype=float)
    lo, hi = poly.min(axis=0), poly.max(axis=0)
    half = max(float((hi - lo).max()) / 2.0, 1e-9)
    return (poly - (lo + hi) / 2.0) / half


def preset_points(name, m):
    t = np.linspace(0.0, 2.0 * math.pi, 400, endpoint=False)
    if name == "circle":
        return resample(np.stack([np.cos(t), np.sin(t)], axis=1), m, True)
    if name == "square":
        return resample(normalize([(-1, -1), (1, -1), (1, 1), (-1, 1)]), m, True)
    if name == "triangle":
        return resample(normalize([(0, 1), (1, -0.8), (-1, -0.8)]), m, True)
    if name == "star":
        v = []
        for k in range(10):
            r = 1.0 if k % 2 == 0 else 0.4
            a = math.pi / 2 + k * math.pi / 5
            v.append((r * math.cos(a), r * math.sin(a)))
        return resample(normalize(v), m, True)
    if name == "heart":
        x = 16 * np.sin(t) ** 3
        y = 13 * np.cos(t) - 5 * np.cos(2 * t) - 2 * np.cos(3 * t) - np.cos(4 * t)
        return resample(normalize(np.stack([x, y], axis=1)), m, True)
    if name == "spiral":
        u = np.linspace(0.0, 6.0 * math.pi, 400)
        r = u / (6.0 * math.pi)
        return resample(np.stack([r * np.cos(u), r * np.sin(u)], axis=1), m, False)
    if name == "wave":
        x = np.linspace(-1.0, 1.0, 400)
        return resample(np.stack([x, 0.45 * np.sin(3.0 * math.pi * x)], axis=1), m, False)
    if name == "line":
        return resample([(-1.0, 0.0), (1.0, 0.0)], m, False)
    if name == "disc":
        i = np.arange(m)
        r = np.sqrt((i + 0.5) / m)
        a = i * 2.399963
        return np.stack([r * np.cos(a), r * np.sin(a)], axis=1)
    cols = int(math.ceil(math.sqrt(m)))  # grid
    rows = int(math.ceil(m / float(cols)))
    pts = []
    for k in range(m):
        r, c = divmod(k, cols)
        pts.append((2.0 * c / max(cols - 1, 1) - 1.0, 1.0 - 2.0 * r / max(rows - 1, 1)))
    return np.array(pts)


def drawn_points(strokes, m):
    strokes = [np.asarray(s, dtype=float) for s in strokes if len(s) >= 2]
    strokes.sort(key=seg_len, reverse=True)
    strokes = strokes[:m]
    allp = np.vstack(strokes)
    lo, hi = allp.min(axis=0), allp.max(axis=0)
    c = (lo + hi) / 2.0
    half = max(float((hi - lo).max()) / 2.0, 1e-9)
    strokes = [(s - c) / half for s in strokes]
    lens = [max(seg_len(s), 1e-9) for s in strokes]
    total = sum(lens)
    counts = [max(1, int(round(m * l / total))) for l in lens]
    while sum(counts) > m:
        counts[int(np.argmax(counts))] -= 1
    while sum(counts) < m:
        counts[int(np.argmax(lens))] += 1
    out = []
    for s, k in zip(strokes, counts):
        closed = len(s) > 3 and float(np.hypot(*(s[0] - s[-1]))) < 0.12
        out.append(resample(s, k, closed))
    return np.vstack(out)


def place(p2, plane, size, alt):
    half = size / 2.0
    out = np.zeros((len(p2), 3))
    out[:, 0] = CENTER[0] + p2[:, 0] * half
    if plane == "flat":
        out[:, 1] = CENTER[1] + p2[:, 1] * half
        out[:, 2] = alt
    else:  # upright, facing a viewer standing south of the show
        out[:, 1] = CENTER[1]
        out[:, 2] = np.maximum(3.0, alt + p2[:, 1] * half)
    return out


def hungarian(cost):
    n = len(cost)
    inf = 1e18
    u, v, p, way = [0.0] * (n + 1), [0.0] * (n + 1), [0] * (n + 1), [0] * (n + 1)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [inf] * (n + 1)
        used = [False] * (n + 1)
        while True:
            used[j0] = True
            i0, delta, j1 = p[j0], inf, 0
            for j in range(1, n + 1):
                if not used[j]:
                    cur = cost[i0 - 1][j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j], way[j] = cur, j0
                    if minv[j] < delta:
                        delta, j1 = minv[j], j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    ans = [0] * n
    for j in range(1, n + 1):
        ans[p[j] - 1] = j - 1
    return ans


def assign(P, T):
    n = len(P)
    cost = np.linalg.norm(P[:, None, :] - T[None, :, :], axis=2)
    if n <= 120:
        return hungarian(cost.tolist())
    perm = [-1] * n
    taken = set()
    for i in np.argsort(cost.min(axis=1)):
        for j in np.argsort(cost[i]):
            if int(j) not in taken:
                perm[int(i)] = int(j)
                taken.add(int(j))
                break
    return perm


def ground_grid(n):
    cols = max(1, int(math.ceil(math.sqrt(n))))
    g = np.zeros((n, 3))
    for i in range(n):
        r, c = divmod(i, cols)
        g[i, 0] = (c - (cols - 1) / 2.0) * 3.0
        g[i, 1] = -r * 3.0
    return g


G = {"state": "GROUND", "spec": None, "size": 40.0, "plane": "upright", "alt": 35.0, "speed": 6.0,
     "color": "white", "seq": [], "hold": 8.0, "playing": False, "seq_i": 0, "wait_until": None,
     "n": 0, "sep": 1.3, "label": "ready", "moving": False}
ground = ground_grid(N)
pos, vel, tgt = ground.copy(), np.zeros((N, 3)), ground.copy()
order, vscale = np.arange(N), np.ones(N)
try:
    CMD_POS = os.path.getsize(CMD)
except OSError:
    CMD_POS = 0


def retarget(T):
    perm = assign(pos, T)
    tgt[:] = T[perm]
    order[:] = perm
    dist = np.linalg.norm(tgt - pos, axis=1)
    vscale[:] = np.clip(dist / max(float(dist.max()), 1e-6), 0.25, 1.0)
    if len(T) > 1:
        dd = np.linalg.norm(T[:, None, :] - T[None, :, :], axis=2) + np.eye(len(T)) * 1e9
        G["sep"] = max(0.3, min(1.5, 0.45 * float(dd.min())))


def build_targets(spec):
    if spec["strokes"] is not None:
        p2 = drawn_points(spec["strokes"], N)
    else:
        p2 = preset_points(spec["name"], N)
    return place(p2, G["plane"], G["size"], G["alt"])


def apply_spec(spec):
    G["spec"] = spec
    G["state"] = "SHOW"
    G["label"] = spec["name"]
    retarget(build_targets(spec))
    print("shape '%s': %s, %.0f m, altitude %.0f m" % (spec["name"], G["plane"], G["size"], G["alt"]), flush=True)


def reapply():
    if G["spec"] is not None and G["state"] == "SHOW":
        retarget(build_targets(G["spec"]))


def go_ground():
    G["state"] = "GROUND"
    G["label"] = "landing"
    retarget(ground)


def load_spec(nm):
    if not nm or not all(ch.isalnum() or ch in "-_" for ch in nm):
        return None
    if nm in PRESETS:
        return {"name": nm, "strokes": None}
    path = "%s/%s.json" % (SHAPES, nm)
    if os.path.exists(path):
        return {"name": nm, "strokes": json.load(open(path))["strokes"]}
    return None


def read_commands():
    global CMD_POS
    try:
        size = os.path.getsize(CMD)
    except OSError:
        return []
    if size < CMD_POS:
        CMD_POS = 0
    if size == CMD_POS:
        return []
    with open(CMD) as f:
        f.seek(CMD_POS)
        data = f.read()
        CMD_POS = f.tell()
    return [ln.split() for ln in data.splitlines() if ln.strip()]


def handle(c):
    name = c[0].lower()
    try:
        if name == "shape":
            if len(c) > 2:
                G["size"] = clamp(float(c[2]), 4.0, 400.0)
            if len(c) > 3 and c[3] in ("flat", "upright"):
                G["plane"] = c[3]
            if len(c) > 4:
                G["alt"] = clamp(float(c[4]), 3.0, 300.0)
            spec = load_spec(c[1])
            if spec is None:
                print("unknown shape:", c[1], flush=True)
                return
            G["playing"] = False
            apply_spec(spec)
        elif name == "draw":
            nm = "".join(ch for ch in c[1] if ch.isalnum() or ch in "-_") or "drawing"
            G["plane"] = c[2] if c[2] in ("flat", "upright") else "upright"
            G["size"] = clamp(float(c[3]), 4.0, 400.0)
            G["alt"] = clamp(float(c[4]), 3.0, 300.0)
            strokes, cur = [], []
            for tok in c[5:]:
                if tok == "/":
                    if len(cur) >= 2:
                        strokes.append(cur)
                    cur = []
                else:
                    x, y = tok.split(",")
                    cur.append((float(x), float(y)))
            if len(cur) >= 2:
                strokes.append(cur)
            if not strokes:
                print("empty drawing", flush=True)
                return
            os.makedirs(SHAPES, exist_ok=True)
            json.dump({"strokes": strokes}, open("%s/%s.json" % (SHAPES, nm), "w"))
            G["playing"] = False
            apply_spec({"name": nm, "strokes": strokes})
        elif name == "size":
            G["size"] = clamp(float(c[1]), 4.0, 400.0)
            reapply()
        elif name == "plane":
            if c[1] in ("flat", "upright"):
                G["plane"] = c[1]
                reapply()
        elif name == "altitude":
            G["alt"] = clamp(float(c[1]), 3.0, 300.0)
            reapply()
        elif name == "color":
            if c[1] in NAMED or c[1] in ("rainbow", "twinkle"):
                G["color"] = c[1]
            else:
                print("unknown colour:", c[1], flush=True)
                return
        elif name == "glow":
            G["glow"] = c[1] == "on"
        elif name == "speed":
            G["speed"] = clamp(float(c[1]), 1.0, 15.0)
        elif name == "sequence":
            G["seq"] = [s for s in c[1:] if load_spec(s) is not None]
        elif name == "hold":
            G["hold"] = clamp(float(c[1]), 1.0, 120.0)
        elif name == "play":
            if G["seq"]:
                G["playing"], G["seq_i"], G["wait_until"] = True, -1, 0.0
            else:
                print("set a sequence of known shapes first", flush=True)
                return
        elif name == "stop":
            G["playing"] = False
        elif name == "launch":
            apply_spec(G["spec"] or {"name": "circle", "strokes": None})
        elif name == "land":
            G["playing"] = False
            go_ground()
        else:
            print("unknown command:", " ".join(c)[:60], flush=True)
            return
        print("command ok:", " ".join(c)[:70], flush=True)
    except (IndexError, ValueError):
        print("bad command:", " ".join(c)[:70], flush=True)


def step(dt):
    d = tgt - pos
    dist = np.linalg.norm(d, axis=1)
    dirn = d / np.maximum(dist, 1e-6)[:, None]
    vmag = np.minimum(G["speed"] * vscale, np.sqrt(2.0 * AMAX * dist) * 0.9)
    vdes = dirn * vmag[:, None]
    if N > 1:
        diff = pos[:, None, :] - pos[None, :, :]
        r = np.linalg.norm(diff, axis=2) + np.eye(N) * 1e9
        push = np.where((r < G["sep"])[:, :, None],
                        diff / r[:, :, None] * (G["sep"] - r)[:, :, None], 0.0).sum(axis=1)
        vdes += push * 3.0
    dv = vdes - vel
    dvn = np.linalg.norm(dv, axis=1)
    lim = AMAX * dt
    k = np.where(dvn > lim, lim / np.maximum(dvn, 1e-9), 1.0)
    vel[:] += dv * k[:, None]
    pos[:] += vel * dt
    pos[:, 2] = np.maximum(pos[:, 2], 0.0)
    G["moving"] = float(dist.max()) > 0.4


def playback():
    if not G["playing"] or not G["seq"]:
        return
    now = time.time()
    if G["wait_until"] is None:
        if G["state"] == "SHOW" and not G["moving"]:
            G["wait_until"] = now + G["hold"]
        return
    if now >= G["wait_until"]:
        G["seq_i"] = (G["seq_i"] + 1) % len(G["seq"])
        G["wait_until"] = None
        spec = load_spec(G["seq"][G["seq_i"]])
        if spec is not None:
            apply_spec(spec)


def colors(t):
    mode = G["color"]
    if mode in NAMED:
        return [NAMED[mode]] * N
    out = []
    for i in range(N):
        if mode == "rainbow":
            out.append(colorsys.hsv_to_rgb((order[i] / float(N) + t * 0.08) % 1.0, 0.9, 1.0))
        else:
            b = 0.55 + 0.45 * math.sin(t * 4.0 + i * 1.7)
            out.append((b, b, b))
    return out


def sphere_list(mid, scale, cols, alpha):
    m = Marker()
    m.header.frame_id = "world"
    m.ns, m.id, m.type, m.action = "drones", mid, Marker.SPHERE_LIST, Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x = m.scale.y = m.scale.z = scale
    m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pos]
    m.colors = [ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=alpha) for c in cols]
    return m


def publish():
    cols = colors(time.time())
    ma = MarkerArray()
    ma.markers.append(sphere_list(0, 1.2, cols, 1.0))
    if G.get("glow"):
        ma.markers.append(sphere_list(1, 3.5, cols, 0.18))
    else:
        dm = Marker()
        dm.header.frame_id = "world"
        dm.ns, dm.id, dm.action = "drones", 1, Marker.DELETE
        ma.markers.append(dm)
    lbl = Marker()
    lbl.header.frame_id = "world"
    lbl.ns, lbl.id, lbl.type, lbl.action = "label", 0, Marker.TEXT_VIEW_FACING, Marker.ADD
    lbl.pose.position.x, lbl.pose.position.y = CENTER[0], CENTER[1]
    lbl.pose.position.z = max(12.0, G["alt"] + G["size"] * 0.55 + 6.0)
    lbl.pose.orientation.w = 1.0
    lbl.scale.z = 4.0
    lbl.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.9)
    lbl.text = "%s  |  %d drones" % (str(G["label"]).upper(), N)
    ma.markers.append(lbl)
    pub.publish(ma)


def tick():
    try:
        G["n"] += 1
        for c in read_commands():
            handle(c)
        now = time.time()
        dt = min(0.2, max(0.01, now - G.get("t_last", now - DT)))
        G["t_last"] = now
        step(dt)
        playback()
        if G["n"] % 2 == 0:
            publish()
        if G["n"] % 100 == 0:
            print("state %s | shape %s | %s" % (G["state"], G["label"], "moving" if G["moving"] else "settled"), flush=True)
    except Exception:
        traceback.print_exc()
        sys.stdout.flush()


rclpy.init()
node = Node("show_node")
pub = node.create_publisher(MarkerArray, "/show/markers", 10)
node.create_timer(DT, tick)
print("light show running with %d drones, waiting for commands" % N, flush=True)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
