"""Telemetry check without video: prints what the FC reports, once a second."""
import sys, time, threading
sys.path.insert(0, "/home/dima/fpv-osd")
import fpv_osd as f

tm = f.Telemetry()
stop = threading.Event()
th = threading.Thread(target=f.telemetry_thread, args=("/dev/serial0", 0, "auto", tm, stop), daemon=True)
th.start()
for _ in range(int(sys.argv[1]) if len(sys.argv) > 1 else 12):
    time.sleep(1)
    s = tm.snapshot()
    age = round(time.monotonic() - s["last"], 1) if s["last"] else None
    print(age, {k: (round(v, 1) if isinstance(v, float) else v) for k, v in s.items()
                if k in ("proto", "armed", "mode", "roll", "pitch", "yaw", "volt", "curr", "mah", "rssi", "alt", "sats", "fix")}, flush=True)
stop.set()
