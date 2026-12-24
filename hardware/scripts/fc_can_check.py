"""Read-only CAN health check over USB MAVLink: reads @SYS CAN stats via MAVFTP (twice, 5 s apart)
and prints STATUSTEXT. Sends nothing that affects motors, arming or flight."""
import sys, time
from pymavlink import mavutil, mavftp

port = sys.argv[1] if len(sys.argv) > 1 else "COM9"
m = mavutil.mavlink_connection(port, baud=115200)
if m.wait_heartbeat(timeout=10) is None:
    sys.exit("no heartbeat")
print("connected, sysid", m.target_system)

def read_sys(path):
    got = {}
    ftp = mavftp.MAVFTP(m, m.target_system, m.target_component)
    ftp.cmd_get([path], callback=lambda fh: got.setdefault("d", fh.read() if fh else None))
    r = ftp.process_ftp_reply("OpenFileRO", timeout=8)
    d = got.get("d")
    return d.decode(errors="replace") if d else f"(no data: {r.error_code if hasattr(r,'error_code') else r})"

for rnd in (1, 2):
    for path in ("@SYS/can_log.txt", "@SYS/can0_stats.txt"):
        print(f"----- {path} (round {rnd})")
        try:
            print(read_sys(path))
        except Exception as e:
            print("  failed:", repr(e))
    if rnd == 1:
        t0 = time.time()
        while time.time() - t0 < 5:
            s = m.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
            if s: print("STATUSTEXT:", s.text)
