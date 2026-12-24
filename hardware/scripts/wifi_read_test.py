"""READ-ONLY Wi-Fi test: laptop <-UDP- ESP32 -CAN tunnel- FC.  Usage: py wifi_read_test.py [drone_id]
Sends only PARAM_REQUEST_READ. No arm, mode, command_long, RC override or param set messages."""
import sys, time
from pymavlink import mavutil
drone = int(sys.argv[1]) if len(sys.argv) > 1 else 1
port = 14552 + 10 * (drone - 1)
print(f"Listening on UDP {port} for drone {drone} ...")
m = mavutil.mavlink_connection(f"udpin:0.0.0.0:{port}", source_system=255, source_component=190)
hb = m.wait_heartbeat(timeout=30)
if not hb: sys.exit("NO HEARTBEAT over Wi-Fi (check same network, firewall, ESP log)")
print(f"HEARTBEAT over Wi-Fi+CAN from {m.address}: sysid {m.target_system} type {hb.type} autopilot {hb.autopilot} armed {bool(hb.base_mode & 128)}")
for name in ("CAN_D1_UC_NODE", "CAN_D1_UC_S1_NOD"):
    for attempt in range(3):
        t = time.time()
        m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
        r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=4)
        while r and r.param_id != name:
            r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=4)
        if r:
            print(f"PARAM_REQUEST_READ {name} -> PARAM_VALUE {r.param_value:g}  ({(time.time()-t)*1000:.0f} ms round trip)"); break
        print(f"  no reply for {name} (attempt {attempt+1})")
    else:
        print(f"FAIL: {name} not answered")
