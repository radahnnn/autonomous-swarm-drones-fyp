"""
Read / back up / set ArduPilot parameters over USB.

  py fc_params.py COM7 find CAN_D1_UC          # list params whose name contains text
  py fc_params.py COM7 backup backup.param     # save every parameter to a file
  py fc_params.py COM7 set NAME=VALUE ...      # set and verify, then print result
  py fc_params.py COM7 reboot                  # reboot the flight controller
"""
import sys
import time

from pymavlink import mavutil


def connect(port):
    m = mavutil.mavlink_connection(port, baud=115200)
    hb = m.wait_heartbeat(timeout=10)
    if hb is None:
        sys.exit(f"No heartbeat on {port}. Is the FC plugged in and is QGC/Mission Planner closed?")
    print(f"Connected: sysid {m.target_system}, autopilot {hb.autopilot}, type {hb.type}")
    return m


def fetch_all(m):
    m.mav.param_request_list_send(m.target_system, m.target_component)
    params, total, last = {}, None, time.time()
    while time.time() - last < 3:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if msg is None:
            continue
        last = time.time()
        params[msg.param_id] = msg.param_value
        total = msg.param_count
        if total and len(params) >= total:
            break
    print(f"Got {len(params)}/{total} parameters")
    return params


def set_param(m, name, value):
    for _ in range(3):
        m.mav.param_set_send(m.target_system, m.target_component, name.encode(),
                             float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        t0 = time.time()
        while time.time() - t0 < 2:
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if msg and msg.param_id == name:
                ok = abs(msg.param_value - float(value)) < 1e-3
                print(f"  {name:24s} = {msg.param_value:g}  {'OK' if ok else 'NOT ACCEPTED'}")
                return ok
    print(f"  {name:24s} no reply (name may not exist on this firmware)")
    return False


def main():
    port, cmd, *args = sys.argv[1:]
    m = connect(port)
    if cmd == "find":
        params = fetch_all(m)
        for k in sorted(params):
            if any(a.upper() in k for a in args):
                print(f"  {k:24s} {params[k]:g}")
    elif cmd == "backup":
        params = fetch_all(m)
        with open(args[0], "w") as f:
            for k in sorted(params):
                f.write(f"{k},{params[k]:g}\n")
        print(f"Saved to {args[0]}")
    elif cmd == "set":
        ok = all([set_param(m, *a.split("=", 1)) for a in args])
        print("All set." if ok else "Some parameters failed.")
    elif cmd == "reboot":
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
                                0, 1, 0, 0, 0, 0, 0, 0)
        print("Reboot sent.")


if __name__ == "__main__":
    main()
