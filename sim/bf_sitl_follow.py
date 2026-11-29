#!/usr/bin/env python3
"""Closed-loop test of target lock + auto-follow against Betaflight SITL (MSP override path).

Betaflight SITL runs the real flight controller; the Betaflight SITL test harness
(src/test/sitl/sitl_harness.py: quad motion model on the FDM/motor UDP ports, RC on UDP 9004)
flies it. fpv_osd talks MSP to the FC on UART2 (tcp 5762) exactly as on the drone:
it reads attitude/RC/status, and when the FOLLOW switch turns MSP OVERRIDE on it sends
MSP_SET_RAW_RC for pitch + yaw. This script plays the camera + AI.

Run inside the Linux/WSL box that has the Betaflight tree built for SITL:

    python3 sim/bf_sitl_follow.py --bf ~/bf

Checks: throttle never touched by the override, follows a walking person, HOLD on occlusion /
AI stall, FOLLOW off -> sticks back to the pilot, Pi silent -> FC drops the override (300 ms).
"""
import argparse
import collections
import math
import os
import random
import shutil
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "sim"))
import fpv_osd as F                       # noqa: E402
from sitl_follow import project, target_path   # noqa: E402  (same virtual camera + walking person)

LOCK_CH, FOLLOW_CH = 10, 9                 # AUX6 = lock switch, AUX5 = FOLLOW (+ MSP OVERRIDE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bf", default=os.path.expanduser("~/bf"), help="Betaflight tree with obj/main/betaflight_SITL.elf")
    ap.add_argument("--follow", default="full", choices=["yaw", "full"])
    ap.add_argument("--plot", default=str(ROOT / "docs" / "bf_sitl_follow.png"))
    a = ap.parse_args()
    sys.path.insert(0, os.path.join(a.bf, "src/test/sitl"))
    import sitl_harness as h
    h.TELEMETRY_PORT = 0
    h.HOVER_THRUST = 0.42

    wd = "/tmp/bf_follow"
    shutil.rmtree(wd, ignore_errors=True)
    os.makedirs(wd)
    sitl = h.Sitl(os.path.join(a.bf, "obj/main/betaflight_SITL.elf"), wd)
    sitl.provision(h.base_config([
        "serial 1 1 115200 57600 0 115200",          # UART2 (tcp 5762) = MSP for the Pi
        "set msp_override_channels_mask = 10",       # raw channels 2 + 4 = pitch + yaw (AETR)
        "aux 3 3 3 1700 2100 0 0",                   # ALTHOLD on AUX4 (ch 8)
        "aux 4 50 4 1700 2100 0 0",                  # MSP OVERRIDE on AUX5 (ch 9) = the FOLLOW switch
        "set ap_hover_throttle = 1420",
    ]))
    rc, motors = h.RcFeed(), h.MotorFeed()
    poller = h.StatusPoller(sitl)
    fdm = h.FdmFeed(motors, status=poller)
    sitl.start()
    motors.start()
    poller.start()
    model = fdm.model
    result = {}
    try:
        h.boot_and_arm(sitl, rc, fdm)
        rc.set(2, 1700)
        h.wait_for("climb to 8 m", lambda: model.pos[2] > 8.0, timeout=30)
        rc.set(2, 1500)
        rc.set(7, h.RC_HIGH)
        h.wait_for("ALTHOLD", lambda: h.BOX_ALTHOLD in sitl.modes(), timeout=5)
        print(f"airborne {model.pos[2]:.1f} m, ALTHOLD", flush=True)
        result = fly(h, sitl, rc, fdm, model, a)
    finally:
        for f in (rc, fdm, motors, poller):
            f.shutdown()
        sitl.stop()
    report(result, a.plot)


def fly(h, sitl, rc, fdm, model, a):
    stop = threading.Event()
    tm = F.Telemetry()
    link = threading.Thread(target=F.telemetry_thread, args=("socket://127.0.0.1:5762", 0, "msp", tm, stop),
                            daemon=True)
    link.start()
    tgt = F.Targeter(LOCK_CH, 0)
    fol = F.Follower(a.follow, FOLLOW_CH, 2.0, 30)

    def ned():
        return (model.pos[1], model.pos[0], -model.pos[2])

    def att():                                   # model: nose-down pitch +, compass yaw -> NED euler
        return (model.roll, -model.pitch, model.yaw)

    home, yaw0 = ned(), model.yaw

    def world(px, py):
        return (home[0] + px * math.cos(yaw0) - py * math.sin(yaw0),
                home[1] + px * math.sin(yaw0) + py * math.cos(yaw0))

    queue, dets, seq, next_det = collections.deque(), [], 0, 0.0
    log, events, last = [], [], None
    thr_seen = set()
    silent = False
    t0 = time.monotonic()
    while True:
        t = time.monotonic() - t0
        if t > 100:
            break
        rc.set(LOCK_CH - 1, 1500 if t < 3 else 2000)
        rc.set(FOLLOW_CH - 1, 2000 if 4 <= t < 80 else 1000)
        occluded = 50 <= t < 53
        ai_stall = 62 <= t < 64
        if 70 <= t < 74 and not silent:          # Pi goes silent while FOLLOW is on (crash / hang)
            silent = True
        elif t >= 74:
            silent = False

        px, py = target_path(t)
        pt = world(px, py)
        if t >= next_det and not ai_stall:
            next_det = t + 0.2
            box = None if occluded else project(ned(), att(), pt)
            d = [("person", 0.8, [v + random.gauss(0, 0.004) for v in box])] if box else []
            car = project(ned(), att(), world(25, 10))
            if car:
                d.append(("car", 0.7, car))
            queue.append((t + 0.2, d))
        while queue and queue[0][0] <= t:
            dets = queue.popleft()[1]
            seq += 1
        s = tm.snapshot()
        tgt.update(s["rc"], dets, seq)
        cmd = fol.update(tm, tgt, seq, True)
        if cmd and not silent:
            with tm.lock:
                tm.cmd, tm.cmd_t = cmd, time.monotonic()
        if s["rc"] and len(s["rc"]) >= 4:
            thr_seen.add((round(t, 1), s["rc"][3]))   # logical order: throttle is index 3
        st = f"{fol.state}:{fol.why}" if fol.state == "hold" else fol.state
        if silent:
            st = "PI SILENT"
        if st != last:
            print(f"{t:5.1f}s  follow={st:<22} target={tgt.state}  modes={sorted(sitl.modes())}", flush=True)
            events.append((t, st))
            last = st
        n, e, dd = ned()
        rng = math.hypot(pt[0] - n, pt[1] - e)
        brg = math.atan2(pt[1] - e, pt[0] - n)
        yerr = math.degrees((brg - model.yaw + math.pi) % (2 * math.pi) - math.pi)
        rcp = s["rc"][1] if s["rc"] else 0
        rcy = s["rc"][2] if s["rc"] else 0
        log.append((t, fol.state, fol.why, rng, yerr, fdm.ground_speed(), n, e, pt[0], pt[1], -dd, rcp, rcy,
                    silent, s["rc"][3] if s["rc"] else 0))
        time.sleep(0.04)
    stop.set()
    return {"log": log, "events": events}


def report(res, plot):
    log = res.get("log")
    if not log:
        print("no flight data")
        return

    def win(t1, t2):
        return [r for r in log if t1 <= r[0] < t2]

    fol = [r for r in log if r[1] == "follow" and r[0] > 10]
    print("\n==== report (Betaflight SITL, MSP override) ====")
    if fol:
        ye = sorted(abs(r[4]) for r in fol)
        rng = [r[3] for r in fol]
        print(f"following {len(fol) / 25:.0f} s: heading error median {ye[len(ye) // 2]:.1f} deg, 95% "
              f"{ye[int(len(ye) * .95)]:.1f} deg; range min {min(rng):.1f} / median {sorted(rng)[len(rng) // 2]:.1f}"
              f" / max {max(rng):.1f} m (15 at lock); max speed {max(r[5] for r in fol):.1f} m/s; "
              f"altitude {min(r[10] for r in fol):.1f}..{max(r[10] for r in fol):.1f} m")
    thr = [r[14] for r in log if r[14]]
    occl, stall, sil, off = win(51.0, 53), win(62.8, 64), win(70.5, 74), win(80.5, 100)
    checks = [
        ("throttle never overridden (stays at pilot's 1500)", thr and max(abs(x - 1500) for x in thr) <= 5,
         f"range {min(thr)}..{max(thr)}"),
        ("follows: heading error median < 15 deg", bool(fol) and sorted(abs(r[4]) for r in fol)[len(fol) // 2] < 15, ""),
        ("occlusion -> HOLD, sticks centred", all(r[1] == "hold" and abs(r[11] - 1500) <= 20 and abs(r[12] - 1500) <= 20
                                                  for r in occl), ""),
        ("AI stall -> HOLD", all(r[1] == "hold" for r in stall), ""),
        ("Pi silent -> FC returns pitch/yaw to pilot (1500)",
         all(abs(r[11] - 1500) <= 5 and abs(r[12] - 1500) <= 5 for r in sil), ""),
        ("FOLLOW off -> sticks back to pilot", all(abs(r[11] - 1500) <= 5 and abs(r[12] - 1500) <= 5 for r in off), ""),
    ]
    for name, ok, extra in checks:
        print(f"[{'PASS' if ok else 'FAIL'}] {name}  {extra}")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(12, 5))
        ax[0].plot([r[7] for r in log], [r[6] for r in log], label="drone")
        ax[0].plot([r[9] for r in log], [r[8] for r in log], "--", label="person")
        ax[0].set_aspect("equal")
        ax[0].set_xlabel("east, m")
        ax[0].set_ylabel("north, m")
        ax[0].legend()
        ax[0].set_title("Betaflight SITL: follow via MSP override")
        ts = [r[0] for r in log]
        ax[1].plot(ts, [r[3] for r in log], label="range, m")
        ax[1].plot(ts, [r[4] for r in log], label="heading error, deg")
        ax[1].plot(ts, [(r[11] - 1500) / 10 for r in log], label="pitch stick (us/10)")
        ax[1].plot(ts, [(r[12] - 1500) / 10 for r in log], label="yaw stick (us/10)")
        for t1, t2, lbl in ((50, 53, "occluded"), (62, 64, "AI stall"), (70, 74, "Pi silent"), (80, 100, "FOLLOW off")):
            ax[1].axvspan(t1, t2, alpha=0.15)
            ax[1].text(t1, 40, lbl, fontsize=8)
        ax[1].set_xlabel("time, s")
        ax[1].legend(fontsize=8)
        ax[1].grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(plot, dpi=90)
        print(f"plot: {plot}")
    except ImportError:
        pass


if __name__ == "__main__":
    main()
