import sys, time
from pymavlink import mavutil

GUIDED = 4

def pump(m, secs):
    hb = None
    t = time.time()
    while time.time() - t < secs:
        msg = m.recv_match(type=['HEARTBEAT', 'STATUSTEXT'], blocking=True, timeout=0.5)
        if not msg:
            continue
        if msg.get_type() == 'STATUSTEXT':
            print("  [sysid %d] %s" % (m.target_system, msg.text))
        elif msg.type != 6:
            hb = msg
    return hb

def takeoff(m, alt):
    sid = m.target_system
    for attempt in range(8):
        m.set_mode('GUIDED')
        hb = pump(m, 2)
        if hb and hb.custom_mode != GUIDED:
            print("  [sysid %d] waiting for GUIDED..." % sid)
            continue
        m.mav.command_long_send(sid, m.target_component, 400, 0, 1, 0, 0, 0, 0, 0, 0)
        hb = pump(m, 3)
        if hb and (hb.base_mode & 128):
            m.mav.command_long_send(sid, m.target_component, 22, 0, 0, 0, 0, 0, 0, 0, alt)
            print("[sysid %d] armed, takeoff sent (%.0f m)" % (sid, alt))
            return
        print("  [sysid %d] arm attempt %d not confirmed, retrying" % (sid, attempt + 1))
    print("[sysid %d] FAILED to arm" % sid)

def status(m):
    hb = pump(m, 3)
    pos = m.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=3)
    alt = pos.relative_alt / 1000.0 if pos else None
    armed = bool(hb.base_mode & 128) if hb else None
    mode = hb.custom_mode if hb else None
    print("[sysid %d] armed=%s mode=%s alt=%s m" % (m.target_system, armed, mode, alt))

action = sys.argv[1]
N = int(sys.argv[2])
alt = float(sys.argv[3]) if len(sys.argv) > 3 else 5

links = []
for i in range(N):
    m = mavutil.mavlink_connection('udpin:127.0.0.1:%d' % (14550 + 10*i))
    m.wait_heartbeat(timeout=20)
    links.append(m)
    print("connected sysid", m.target_system)

for m in links:
    if action == 'takeoff':
        takeoff(m, alt)
    elif action == 'land':
        m.set_mode('LAND')
        print("[sysid %d] LAND sent" % m.target_system)
    elif action == 'status':
        status(m)
