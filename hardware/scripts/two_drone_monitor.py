"""
Live READ-ONLY monitor for real drones over Wi-Fi + ESP32 + CAN, shown as a web page.

    python hardware/scripts/two_drone_monitor.py            # drones 1 and 2 (UDP 14552, 14562)
    python hardware/scripts/two_drone_monitor.py --drones 3 # drones 1..3
    then open http://127.0.0.1:8080 in a browser

Sends only TIMESYNC (latency ping) and MAV_CMD_SET_MESSAGE_INTERVAL (asks for telemetry; not saved
on the FC). It never arms, changes mode, or sends motor / RC / position commands.
"""
import argparse, json, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pymavlink import mavutil

M = mavutil.mavlink
STREAMS = {M.MAVLINK_MSG_ID_ATTITUDE: 10, M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 5,
           M.MAVLINK_MSG_ID_GPS_RAW_INT: 2, M.MAVLINK_MSG_ID_SYS_STATUS: 2, M.MAVLINK_MSG_ID_VFR_HUD: 4}


class Drone:
    def __init__(self, n):
        self.n, self.port = n, 14552 + 10 * (n - 1)
        self.lock = threading.Lock()
        self.s = {"drone": n, "port": self.port, "connected": False, "last_rx": None, "sysid": None,
                  "mode": "-", "armed": None, "roll": 0, "pitch": 0, "yaw": 0, "heading": None,
                  "volt": None, "batt_pct": None, "fix": None, "sats": None, "alt": None,
                  "rtt_ms": None, "msgs_per_s": 0, "esp": None, "prearm": ""}
        self.count, self.t_rate = 0, time.time()
        self.pings = {}
        threading.Thread(target=self.run, daemon=True).start()

    def set(self, **kw):
        with self.lock:
            self.s.update(kw)

    def snapshot(self):
        with self.lock:
            d = dict(self.s)
        d["age_s"] = None if d["last_rx"] is None else round(time.time() - d["last_rx"], 1)
        d["connected"] = d["age_s"] is not None and d["age_s"] < 3
        return d

    def run(self):
        m = mavutil.mavlink_connection(f"udpin:0.0.0.0:{self.port}", source_system=255, source_component=191)
        next_ping, next_req, streams_ok = 0, 0, False
        while True:
            now = time.time()
            sysid = self.s["sysid"]
            if sysid and now >= next_ping:
                ts = time.time_ns(); self.pings[ts] = now
                m.mav.timesync_send(0, ts); next_ping = now + 1
                if len(self.pings) > 20: self.pings.pop(next(iter(self.pings)))
            if sysid and not streams_ok and now >= next_req:
                for mid, hz in STREAMS.items():
                    m.mav.command_long_send(sysid, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, int(1e6 / hz), 0, 0, 0, 0, 0)
                next_req = now + 5
            msg = m.recv_match(blocking=True, timeout=0.2)
            if not msg or msg.get_type() == "BAD_DATA":
                continue
            now = time.time()
            self.count += 1
            if now - self.t_rate >= 2:
                self.set(msgs_per_s=round(self.count / (now - self.t_rate), 1)); self.count, self.t_rate = 0, now
            t = msg.get_type()
            if t == "HEARTBEAT" and msg.get_srcComponent() == 1:
                self.set(last_rx=now, sysid=msg.get_srcSystem(), mode=mavutil.mode_string_v10(msg),
                         armed=bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED), esp=str(getattr(m, "last_address", None)))
                continue
            self.set(last_rx=now)
            if t == "ATTITUDE":
                streams_ok = True
                self.set(roll=round(msg.roll * 57.3, 1), pitch=round(msg.pitch * 57.3, 1), yaw=round(msg.yaw * 57.3, 1))
            elif t == "VFR_HUD":
                self.set(heading=msg.heading)
            elif t == "SYS_STATUS":
                self.set(volt=round(msg.voltage_battery / 1000, 2) if msg.voltage_battery != 65535 else None,
                         batt_pct=msg.battery_remaining if msg.battery_remaining >= 0 else None)
            elif t == "GPS_RAW_INT":
                self.set(fix=msg.fix_type, sats=msg.satellites_visible)
            elif t == "GLOBAL_POSITION_INT":
                self.set(alt=round(msg.relative_alt / 1000, 1))
            elif t == "STATUSTEXT" and "PreArm" in msg.text:
                self.set(prearm=msg.text)
            elif t == "TIMESYNC" and msg.tc1 != 0 and msg.ts1 in self.pings:
                self.set(rtt_ms=round((now - self.pings.pop(msg.ts1)) * 1000))


PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>Swarm bench monitor</title>
<style>
body{font-family:system-ui,Segoe UI,sans-serif;background:#0f1419;color:#e6e6e6;margin:0;padding:24px}
h1{font-size:20px;margin:0 0 4px} .sub{color:#9aa4ad;margin-bottom:20px}
.banner{background:#3a2a00;border:1px solid #a87b00;color:#ffd45c;padding:8px 12px;border-radius:6px;margin-bottom:20px;display:inline-block}
.grid{display:flex;gap:20px;flex-wrap:wrap}
.card{background:#182029;border:1px solid #2a3540;border-radius:10px;padding:18px;width:360px}
.card h2{margin:0 0 10px;font-size:18px;display:flex;justify-content:space-between}
.pill{font-size:12px;padding:3px 9px;border-radius:999px}
.on{background:#123d22;color:#5be38a}.off{background:#3d1212;color:#ff7a7a}
.hz{width:140px;height:140px;border-radius:50%;overflow:hidden;position:relative;margin:8px auto 12px;border:2px solid #3a4652}
.hz .sky{position:absolute;left:-50%;top:-50%;width:200%;height:200%;background:linear-gradient(#3b78c4 50%,#7a5230 50%);transition:transform .1s linear}
.hz .mark{position:absolute;left:35%;top:50%;width:30%;border-top:3px solid #ffd45c}
table{width:100%;border-collapse:collapse;font-size:14px} td{padding:3px 0} td:last-child{text-align:right;font-variant-numeric:tabular-nums}
.muted{color:#9aa4ad}.warn{color:#ffd45c;font-size:12px;min-height:16px}
</style></head><body>
<h1>Swarm bench monitor: real drones over Wi-Fi + ESP32 + CAN</h1>
<div class="sub">One laptop, each drone on its own UDP port. Read-only: telemetry and latency pings only.</div>
<div class="banner">Props OFF · monitor only · no arm / mode / motor commands are ever sent</div>
<div class="grid" id="grid"></div>
<script>
function row(k,v){return `<tr><td class="muted">${k}</td><td>${v}</td></tr>`}
function f(v,u){return v===null||v===undefined?'–':v+(u||'')}
async function tick(){
  try{
    const d=await (await fetch('state.json')).json();
    document.getElementById('grid').innerHTML=d.map(x=>`
    <div class="card"><h2>Drone ${x.drone}<span class="pill ${x.connected?'on':'off'}">${x.connected?'LIVE':'NO LINK'}</span></h2>
    <div class="hz"><div class="sky" style="transform:rotate(${-x.roll}deg) translateY(${x.pitch*1.2}px)"></div><div class="mark"></div></div>
    <table>${row('UDP port',x.port)}${row('MAVLink system ID',f(x.sysid))}${row('Mode',x.mode)}
    ${row('Armed',x.armed===null?'–':(x.armed?'<b style="color:#ff7a7a">ARMED</b>':'disarmed'))}
    ${row('Roll / pitch',f(x.roll,'°')+' / '+f(x.pitch,'°'))}${row('Heading',f(x.heading,'°'))}
    ${row('Battery',f(x.volt,' V')+(x.batt_pct!==null?' ('+x.batt_pct+'%)':''))}
    ${row('GPS',x.fix===null?'–':('fix '+x.fix+', '+x.sats+' sats'))}${row('Link round trip',f(x.rtt_ms,' ms'))}
    ${row('Messages / s',x.msgs_per_s)}${row('Last data',x.age_s===null?'never':x.age_s+' s ago')}</table>
    <div class="warn">${x.prearm||''}</div></div>`).join('');
  }catch(e){}
  setTimeout(tick,200);
}
tick();
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drones", type=int, default=2)
    ap.add_argument("--http", type=int, default=8080)
    a = ap.parse_args()
    drones = [Drone(n) for n in range(1, a.drones + 1)]

    class H(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.startswith("/state.json"):
                body, ctype = json.dumps([d.snapshot() for d in drones]).encode(), "application/json"
            else:
                body, ctype = PAGE.encode(), "text/html; charset=utf-8"
            self.send_response(200); self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)

        def log_message(self, *a):
            pass

    print(f"Listening for drones 1..{a.drones} on UDP " + ", ".join(str(d.port) for d in drones))
    print(f"Open http://127.0.0.1:{a.http} (read-only monitor; Ctrl+C to stop)")
    ThreadingHTTPServer(("127.0.0.1", a.http), H).serve_forever()


if __name__ == "__main__":
    main()
