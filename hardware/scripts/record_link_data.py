"""
Record real link + telemetry data from the drone for the software side (swarm_core / SITL models).

SAFE / READ-ONLY: sends only TIMESYNC (time ping) and MAV_CMD_SET_MESSAGE_INTERVAL (asks the FC to
stream telemetry; runtime only, not saved). It never arms, changes mode, sends motor/RC/position
commands or writes parameters.

  py record_link_data.py --udp 14552 --usb COM11 --seconds 180 --out hardware/test_results/link_data_YYYYMMDD

Writes into --out:
  telemetry.tlog        raw MAVLink log (open with Mission Planner / pymavlink / MAVExplorer)
  rtt_wifi_can.csv      every TIMESYNC ping over Wi-Fi + ESP32 + CAN: seq, t_send, rtt_ms (blank = lost)
  rtt_usb.csv           same over direct USB (baseline), if --usb given
  telemetry.csv         position / attitude / GPS / battery samples with receive time
  arrivals.csv          receive time of every message (for rate / gap / jitter analysis)
  summary.json          fitted numbers in swarm_core terms (latency_mean, latency_std, packet_loss_rate,
                        Gilbert-Elliott p_g_to_b / p_b_to_g, message rates, gaps, gps_noise_std)
"""
import argparse, csv, json, math, os, statistics, struct, sys, threading, time
from pymavlink import mavutil

M = mavutil.mavlink
STREAMS = {  # message id -> Hz (what a swarm controller would realistically use)
    M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 10,
    M.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 10,
    M.MAVLINK_MSG_ID_ATTITUDE: 10,
    M.MAVLINK_MSG_ID_GPS_RAW_INT: 5,
    M.MAVLINK_MSG_ID_SYS_STATUS: 2,
}
PING_HZ = 5
TIMEOUT_S = 2.0


def connect(dev, **kw):
    m = mavutil.mavlink_connection(dev, source_system=255, source_component=190, **kw)
    hb = m.wait_heartbeat(timeout=20)
    if not hb:
        sys.exit(f"No heartbeat on {dev}")
    if hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED:
        sys.exit("Vehicle is ARMED - refusing to record. Disarm first.")
    return m


class Pinger:
    """TIMESYNC round trips. ArduPilot answers tc1=0 requests with tc1=its time, ts1=our ts1."""

    def __init__(self, m):
        self.m, self.sent, self.rtt = m, {}, {}

    def send(self, seq):
        ts = time.time_ns()
        self.sent[ts] = (seq, time.time())
        self.m.mav.timesync_send(0, ts)

    def on_msg(self, msg, now):
        if msg.get_type() == "TIMESYNC" and msg.tc1 != 0 and msg.ts1 in self.sent:
            seq, t0 = self.sent[msg.ts1]
            if seq not in self.rtt:
                self.rtt[seq] = (now - t0) * 1000.0

    def rows(self):
        return [(seq, round(t0, 4), round(self.rtt[seq], 2) if seq in self.rtt else "")
                for seq, t0 in sorted(self.sent.values())]


def stats(xs):
    xs = sorted(xs)
    if not xs:
        return {}
    q = lambda p: xs[min(len(xs) - 1, int(p * len(xs)))]
    return {"n": len(xs), "mean": round(statistics.fmean(xs), 2), "std": round(statistics.pstdev(xs), 2),
            "min": round(xs[0], 2), "p50": round(q(.5), 2), "p95": round(q(.95), 2), "p99": round(q(.99), 2),
            "max": round(xs[-1], 2)}


def loss_model(rows):
    lost = [r[2] == "" for r in rows]
    n = len(lost)
    if not n:
        return {}
    g2b = sum(1 for a, b in zip(lost, lost[1:]) if not a and b)
    b2g = sum(1 for a, b in zip(lost, lost[1:]) if a and not b)
    ng = sum(1 for a in lost[:-1] if not a)
    nb = sum(1 for a in lost[:-1] if a)
    bursts, cur = [], 0
    for x in lost:
        if x:
            cur += 1
        elif cur:
            bursts.append(cur); cur = 0
    if cur:
        bursts.append(cur)
    return {"pings": n, "lost": sum(lost), "packet_loss_rate": round(sum(lost) / n, 4),
            "loss_bursts": len(bursts), "longest_burst_pings": max(bursts) if bursts else 0,
            "longest_outage_s": round(max(bursts) / PING_HZ, 2) if bursts else 0,
            "gilbert_elliott": {"p_g_to_b": round(g2b / ng, 4) if ng else 0.0,
                                "p_b_to_g": round(b2g / nb, 4) if nb else None,
                                "step_s": 1 / PING_HZ}}


def summarize_rtt(rows):
    r = [x[2] for x in rows if x[2] != ""]
    s = {"rtt_ms": stats(r)}
    if r:
        s["one_way_latency_est_s"] = {"latency_mean": round(statistics.fmean(r) / 2000, 4),
                                      "latency_std": round(statistics.pstdev(r) / 2000, 4),
                                      "note": "RTT/2; assumes symmetric link"}
    s.update(loss_model(rows))
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--udp", type=int, default=14552)
    ap.add_argument("--usb", default=None)
    ap.add_argument("--seconds", type=float, default=180)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    wifi = connect(f"udpin:0.0.0.0:{a.udp}")
    # pymavlink's UDP connection does not write tlogs itself, so write one here (standard tlog format:
    # 8-byte big-endian microsecond timestamp + raw MAVLink packet)
    tlog = open(os.path.join(a.out, "telemetry.tlog"), "wb")
    print(f"Wi-Fi link up (sysid {wifi.target_system}), disarmed. Requesting telemetry streams...")
    for mid, hz in STREAMS.items():
        wifi.mav.command_long_send(wifi.target_system, wifi.target_component,
                                   M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, int(1e6 / hz), 0, 0, 0, 0, 0)
        time.sleep(0.05)

    usb_pinger, usb_thread, stop = None, None, threading.Event()
    if a.usb:
        usb = connect(a.usb, baud=115200)
        usb_pinger = Pinger(usb)

        def usb_loop():
            seq, nxt = 0, time.time()
            while not stop.is_set():
                if time.time() >= nxt:
                    usb_pinger.send(seq); seq += 1; nxt += 1 / PING_HZ
                msg = usb.recv_match(blocking=True, timeout=0.02)
                if msg:
                    usb_pinger.on_msg(msg, time.time())
        usb_thread = threading.Thread(target=usb_loop, daemon=True)
        usb_thread.start()
        print(f"USB baseline on {a.usb} running in parallel.")

    pinger = Pinger(wifi)
    t_start = time.time()
    tele = open(os.path.join(a.out, "telemetry.csv"), "w", newline="")
    tw = csv.writer(tele)
    tw.writerow(["t", "msg", "a", "b", "c", "d", "e", "f", "g"])
    arr = open(os.path.join(a.out, "arrivals.csv"), "w", newline="")
    aw = csv.writer(arr)
    aw.writerow(["t", "msg"])
    seq, nxt, armed_seen, last_print = 0, t_start, False, t_start
    gps = []
    while time.time() - t_start < a.seconds + TIMEOUT_S:
        now = time.time()
        if now - t_start < a.seconds and now >= nxt:
            pinger.send(seq); seq += 1; nxt += 1 / PING_HZ
        msg = wifi.recv_match(blocking=True, timeout=0.02)
        now = time.time()
        if not msg or msg.get_type() == "BAD_DATA":
            continue
        t = round(now - t_start, 4)
        typ = msg.get_type()
        pinger.on_msg(msg, now)
        tlog.write(struct.pack(">Q", int(now * 1e6) & ~3) + msg.get_msgbuf())
        aw.writerow([t, typ])
        if typ == "HEARTBEAT" and msg.get_srcSystem() == wifi.target_system and msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED:
            armed_seen = True
        if typ == "GLOBAL_POSITION_INT":
            tw.writerow([t, typ, msg.lat, msg.lon, msg.alt, msg.relative_alt, msg.vx, msg.vy, msg.vz])
        elif typ == "LOCAL_POSITION_NED":
            tw.writerow([t, typ, msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz, ""])
        elif typ == "ATTITUDE":
            tw.writerow([t, typ, msg.roll, msg.pitch, msg.yaw, msg.rollspeed, msg.pitchspeed, msg.yawspeed, ""])
        elif typ == "GPS_RAW_INT":
            tw.writerow([t, typ, msg.fix_type, msg.satellites_visible, msg.lat, msg.lon, msg.alt, msg.eph, msg.epv])
            if msg.fix_type >= 3:
                gps.append((msg.lat * 1e-7, msg.lon * 1e-7))
        elif typ == "SYS_STATUS":
            tw.writerow([t, typ, msg.voltage_battery, msg.current_battery, msg.battery_remaining, msg.drop_rate_comm, msg.errors_comm, "", ""])
        if now - last_print > 10:
            last_print = now
            got = len(pinger.rtt)
            print(f"  {t:6.0f}s  pings {seq}  answered {got}  last RTT {list(pinger.rtt.values())[-1] if got else '-'} ms")
    tele.close(); arr.close(); tlog.close()
    stop.set()
    if usb_thread:
        usb_thread.join(2)

    def dump(name, rows):
        with open(os.path.join(a.out, name), "w", newline="") as f:
            w = csv.writer(f); w.writerow(["seq", "t_send_unix", "rtt_ms"]); w.writerows(rows)
    wrows = pinger.rows(); dump("rtt_wifi_can.csv", wrows)
    summary = {"recorded_unix": t_start, "duration_s": a.seconds, "ping_hz": PING_HZ, "vehicle_armed_during_test": armed_seen,
               "path": "laptop <-Wi-Fi UDP-> ESP32 <-DroneCAN 250k tunnel 115200-> Matek H743 (ArduCopter 4.6.2)",
               "wifi_can": summarize_rtt(wrows)}
    if usb_pinger:
        urows = usb_pinger.rows(); dump("rtt_usb.csv", urows)
        summary["usb_baseline"] = summarize_rtt(urows)

    # message rates and gaps
    times = {}
    with open(os.path.join(a.out, "arrivals.csv")) as f:
        for r in list(csv.reader(f))[1:]:
            times.setdefault(r[1], []).append(float(r[0]))
    rates = {}
    for typ, ts in sorted(times.items()):
        if len(ts) < 10:  # skip one-off replies (COMMAND_ACK etc.)
            continue
        gaps = [(b - x) * 1000 for x, b in zip(ts, ts[1:])]
        rates[typ] = {"count": len(ts), "rate_hz": round((len(ts) - 1) / (ts[-1] - ts[0]), 2),
                      "gap_ms": stats(gaps)}
    summary["message_rates"] = rates
    summary["requested_rates_hz"] = {mavutil.mavlink.mavlink_map[k].msgname: v for k, v in STREAMS.items()}

    if len(gps) > 20:
        lat0, lon0 = statistics.fmean(p[0] for p in gps), statistics.fmean(p[1] for p in gps)
        n = [(p[0] - lat0) * 111320.0 for p in gps]
        e = [(p[1] - lon0) * 111320.0 * math.cos(math.radians(lat0)) for p in gps]
        summary["gps_stationary"] = {"samples": len(gps), "north_std_m": round(statistics.pstdev(n), 3),
                                     "east_std_m": round(statistics.pstdev(e), 3),
                                     "gps_noise_std": round(math.sqrt((statistics.pvariance(n) + statistics.pvariance(e)) / 2), 3),
                                     "note": "vehicle stationary on the bench; per-axis horizontal std"}
    else:
        summary["gps_stationary"] = {"samples": len(gps), "note": "no 3D GPS fix during the test (indoors?)"}
    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
