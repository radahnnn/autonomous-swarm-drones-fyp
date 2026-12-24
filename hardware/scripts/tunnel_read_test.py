"""READ-ONLY tunnel test: laptop -> ESP32 (USB) -> CAN tunnel -> FC.
Sends only PARAM_REQUEST_READ. No arm, mode, command_long, RC override or param set messages."""
import sys, time
from pymavlink import mavutil
port = sys.argv[1]
m = mavutil.mavlink_connection(port, baud=115200, source_system=255, source_component=190)
hb = m.wait_heartbeat(timeout=20)
if not hb: sys.exit("NO HEARTBEAT through ESP32")
print(f"HEARTBEAT via CAN tunnel: sysid {m.target_system} comp {m.target_component} type {hb.type} autopilot {hb.autopilot} armed {bool(hb.base_mode & 128)}")
for name in ("CAN_D1_UC_NODE", "CAN_D1_UC_S1_NOD"):
    ok = False
    for attempt in range(3):
        t_send = time.time()
        m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
        r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=4)
        while r and r.param_id != name:
            r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=4)
        if r:
            print(f"PARAM_REQUEST_READ {name} -> PARAM_VALUE {r.param_value:g}  ({(time.time()-t_send)*1000:.0f} ms round trip)")
            ok = True; break
        print(f"  no reply for {name} (attempt {attempt+1})")
    if not ok: print(f"FAIL: {name} not answered")
