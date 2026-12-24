import math
import sys
import time
from pymavlink import mavutil

mav = mavutil.mavlink
N = int(sys.argv[1])
FORM = sys.argv[2] if len(sys.argv) > 2 else "v"
SPACING = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0
BASE = 14750
POS_MASK = 3576  # position only
GUIDED, RTL, LAND = 4, 6, 9
MODES = {0: "STAB", 2: "ALT", 3: "AUTO", 4: "GUIDED", 5: "LOITER",
         6: "RTL", 9: "LAND", 16: "POSHOLD", 17: "BRAKE"}

conns, st = [], []
for i in range(N):
    c = mavutil.mavlink_connection("udpin:127.0.0.1:%d" % (BASE + 10 * i))
    if c.wait_heartbeat(timeout=120) is None:
        print("no heartbeat from drone %d, giving up" % (i + 1))
        sys.exit(1)
    conns.append(c)
    st.append({"armed": False, "mode": None, "alt": 0.0, "lat": None,
               "lon": None, "hdg": 0.0, "seen": 0.0})
    print("connected drone %d" % (i + 1), flush=True)

last = {}
airborne = [False] * N


def due(key, period):
    now = time.time()
    if now - last.get(key, 0) >= period:
        last[key] = now
        return True
    return False


def cmd(sid, command, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
    conns[sid - 1].mav.command_long_send(sid, 1, command, 0, p1, p2, p3, p4, p5, p6, p7)


def send_pos(i, lat, lon, alt):
    conns[i].mav.set_position_target_global_int_send(
        0, i + 1, 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, POS_MASK,
        int(lat * 1e7), int(lon * 1e7), alt, 0, 0, 0, 0, 0, 0, 0, 0)


def poll():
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
                s["seen"] = time.time()
            elif t == "GLOBAL_POSITION_INT":
                s["lat"] = m.lat / 1e7
                s["lon"] = m.lon / 1e7
                s["alt"] = m.relative_alt / 1000.0
                if m.hdg != 65535:
                    s["hdg"] = m.hdg / 100.0


def offset(k):
    # k = follower number (1, 2, 3...); returns (forward, right) in metres
    rank = (k + 1) // 2
    side = 1 if k % 2 else -1
    if FORM == "line":
        return 0.0, side * SPACING * rank
    if FORM == "column":
        return -SPACING * k, 0.0
    return -SPACING * rank, side * SPACING * rank


def target(k, L):
    fwd, right = offset(k)
    th = math.radians(L["hdg"])
    dn = fwd * math.cos(th) - right * math.sin(th)
    de = fwd * math.sin(th) + right * math.cos(th)
    lat = L["lat"] + dn / 111320.0
    lon = L["lon"] + de / (111320.0 * math.cos(math.radians(L["lat"])))
    return lat, lon


def control():
    L = st[0]
    if L["lat"] is None or time.time() - L["seen"] > 5:
        return
    for i in range(1, N):
        F = st[i]
        sid = i + 1
        if not L["armed"]:
            if F["armed"] and F["alt"] < 0.5:
                airborne[i] = False
                if due(("disarm", i), 3):
                    cmd(sid, 400, 0)
            continue
        if not F["armed"]:
            airborne[i] = False
            if L["mode"] in (LAND, RTL):
                continue
            if F["mode"] != GUIDED:
                if due(("mode", i), 2):
                    cmd(sid, 176, 1, GUIDED)
            elif due(("arm", i), 3):
                cmd(sid, 400, 1)
            continue
        want = LAND if L["mode"] == LAND else RTL if L["mode"] == RTL else GUIDED
        if F["mode"] != want:
            if due(("mode", i), 2):
                cmd(sid, 176, 1, want)
            continue
        if want != GUIDED:
            continue
        if not airborne[i]:
            if L["alt"] < 1.5:
                continue
            tk = min(max(L["alt"], 2.0), 50.0)
            if F["alt"] >= 0.8 * tk:
                airborne[i] = True
            else:
                if due(("takeoff", i), 4):
                    cmd(sid, 22, p7=tk)
                    print("drone %d: takeoff to %.0f m" % (sid, tk), flush=True)
                continue
        if due(("pos", i), 0.2):
            lat, lon = target(i, L)
            send_pos(i, lat, lon, L["alt"])


print("Formation '%s', spacing %.1f m. Drone 1 leads. Ctrl+C to stop." % (FORM, SPACING), flush=True)
try:
    while True:
        poll()
        control()
        if due("status", 3):
            print(" | ".join("D%d %s %s %.1fm" % (
                i + 1, MODES.get(s["mode"], s["mode"]),
                "ARMED" if s["armed"] else "off", s["alt"])
                for i, s in enumerate(st)), flush=True)
        time.sleep(0.05)
except KeyboardInterrupt:
    print("stopped")
