"""Reset the ESP32 via RTS and log its serial output. Usage: py read_serial.py COM6 30 out.txt"""
import sys, time, serial
port, secs, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
p = serial.Serial(port, 115200, timeout=0.2)
p.dtr = False; p.rts = True; time.sleep(0.15); p.rts = False   # EN low -> reset, IO0 stays high
buf = bytearray(); t0 = time.time()
while time.time() - t0 < secs:
    buf += p.read(4096)
p.close()
text = buf.decode(errors="replace")
open(out, "a", encoding="utf-8").write(f"\n===== {time.strftime('%Y-%m-%d %H:%M:%S')} {port} {secs:.0f}s =====\n{text}")
sys.stdout.buffer.write(text.encode("utf-8", "replace"))
