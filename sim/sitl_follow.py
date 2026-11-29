#!/usr/bin/env python3
"""Closed-loop test of target lock + auto-follow against ArduPilot SITL.

ArduCopter SITL flies the drone; this script plays the camera and the AI: it projects a walking
person into a virtual camera from the drone's real SITL pose and feeds those "detections" to the same
Targeter + Follower classes the Pi runs. Follower commands go to SITL through fpv_osd's own MAVLink
link (SERIAL1, tcp 5762), exactly as on the drone.

    arducopter -S --model + --defaults copter.parm -I0          # SITL (serial0 tcp:5760, serial1 tcp:5762)
    python sim/sitl_follow.py                                   # runs all scenarios, prints a report

Scenarios on one flight: lock -> follow a walking person (straight, turn, circle),
3 s occlusion (must HOLD), AI stall (must HOLD), FOLLOW switch off (drone must stop by itself).
"""
import argparse
import collections
import math
import random
import sys
import threading
import time
from pathlib import Path



sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fpv_osd as F  # noqa: E402

HFOV, VFOV, TILT = math.radians(90), math.radians(72), math.radians(25)   # camera, tilted down 25 deg


class SimTelemetry(F.Telemetry):
    """RC switches come from the scenario, not from SITL's (idle) RC input."""

    def set(self, **kw):
        kw.pop("rc", None)
        super().set(**kw)


def project(drone, att, tgt):
    """Person (N, E) on the ground -> normalised box in the virtual camera, or None if out of view."""
    dn, de, dd = tgt[0] - drone[0], tgt[1] - drone[1], 0 - drone[2]
    yaw, pitch = att[2], att[1]
    fwd = math.cos(yaw) * dn + math.sin(yaw) * de
    right = -math.sin(yaw) * dn + math.cos(yaw) * de
    tau = TILT - pitch                    # nose down (pitch < 0) looks further down
    zc = fwd * math.cos(tau) + dd * math.sin(tau)       # depth along the optical axis
    yc = -fwd * math.sin(tau) + dd * math.cos(tau)      # down in the image
    if zc < 1.0:
        return None
    u = 0.5 + right / zc / (2 * math.tan(HFOV / 2))
    v = 0.5 + yc / zc / (2 * math.tan(VFOV / 2))
    h = 1.7 / zc / (2 * math.tan(VFOV / 2))
    w = 0.5 / zc / (2 * math.tan(HFOV / 2))
    if not (0.02 < u < 0.98 and 0.02 < v < 0.98):
        return None
    return [u - w / 2, v - h, u + w / 2, v]


def target_path(t):
    """Person walks: east 1.5 m/s for 25 s, north for 15 s, then a slow circle."""
    x0, y0 = 15.0, 0.0
    if t < 25:
        return x0, y0 + 1.5 * t
    if t < 40:
        return x0 + 1.5 * (t - 25), y0 + 37.5
    a = (t - 40) * 0.08
    cx, cy = x0 + 22.5 - 12, y0 + 37.5
    return cx + 12 * math.cos(a), cy + 12 * math.sin(a)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--conn", default="tcp:127.0.0.1:5760", help="SITL control link (setup + ground truth)")
    ap.add_argument("--fc", default="socket://127.0.0.1:5762", help="link fpv_osd uses (as the UART on the Pi)")
    ap.add_argument("--follow", default="full", choices=["yaw", "full"])
    ap.add_argument("--alt", type=float, default=8)
    ap.add_argument("--plot", default=str(Path(__file__).resolve().parents[1] / "docs" / "sitl_follow.png"))
    a = ap.parse_args()
    from pymavlink import mavutil

    m = mavutil.mavlink_connection(a.conn, source_system=250)
    m.wait_heartbeat()
    print("SITL connected", flush=True)
    m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)

    pose = {"pos": (0, 0, 0), "att": (0, 0, 0), "vel": (0, 0, 0)}

    def reader():
        while True:
            msg = m.recv_match(type=["LOCAL_POSITION_NED", "ATTITUDE"], blocking=True, timeout=1)
            if msg is None:
                continue
            if msg.get_type() == "LOCAL_POSITION_NED":
                pose["pos"], pose["vel"] = (msg.x, msg.y, msg.z), (msg.vx, msg.vy, msg.vz)
            else:
                pose["att"] = (msg.roll, msg.pitch, msg.yaw)
    threading.Thread(target=reader, daemon=True).start()

    # take off in GUIDED
    m.mav.param_set_send(m.target_system, m.target_component, b"ARMING_CHECK", 0, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    while True:
        m.set_mode("GUIDED")
        m.arducopter_arm()
        time.sleep(2)
        if m.motors_armed():
            break
        print("waiting for EKF / arming...", flush=True)
        time.sleep(3)
        m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                            0, 0, 0, 0, 0, 0, 0, a.alt)
    while -pose["pos"][2] < a.alt * 0.9:
        time.sleep(0.2)
    print(f"airborne at {-pose['pos'][2]:.1f} m", flush=True)

    # fpv_osd pieces, wired like on the Pi
    stop = threading.Event()
    tm = SimTelemetry()
    threading.Thread(target=F.telemetry_thread, args=(a.fc, 0, "mavlink", tm, stop), daemon=True).start()
    tgt = F.Targeter(7, 0)
    fol = F.Follower(a.follow, 9, 2.0, 30)

    t0 = time.monotonic()
    home = pose["pos"]
    yaw0 = pose["att"][2]                # scenario is laid out relative to where the drone looks at start

    def world(px, py):                   # path (forward, right) metres -> NED
        return (home[0] + px * math.cos(yaw0) - py * math.sin(yaw0),
                home[1] + px * math.sin(yaw0) + py * math.cos(yaw0))
    queue = collections.deque()          # detections in flight (AI latency)
    dets, seq, next_det = [], 0, 0.0
    log = []
    events = []
    last_state = None
    while True:
        t = time.monotonic() - t0
        if t > 95:
            break
        # ---- scenario: radio switches, occlusion, AI stall
        lock_sw = 1500 if t < 3 else 2000
        follow_sw = 2000 if 4 <= t < 80 else 1000
        occluded = 50 <= t < 53
        ai_stall = 62 <= t < 64
        with tm.lock:
            tm.rc = [1500] * 6 + [lock_sw, 1500, follow_sw]

        # ---- virtual camera + AI at 5 Hz with 0.2 s latency
        px, py = target_path(t)
        pt = world(px, py)
        if t >= next_det and not ai_stall:
            next_det = t + 0.2
            box = None if occluded else project(pose["pos"], pose["att"], pt)
            d = []
            if box:
                n = [v + random.gauss(0, 0.004) for v in box]
                d.append(("person", 0.8, n))
            car = project(pose["pos"], pose["att"], world(25, 10))   # parked car distractor
            if car:
                d.append(("car", 0.7, car))
            queue.append((t + 0.2, d))
        while queue and queue[0][0] <= t:
            dets = queue.popleft()[1]
            seq += 1

        tgt.update(tm.snapshot()["rc"], dets, seq)
        cmd = fol.update(tm, tgt, seq, True)
        if cmd:
            with tm.lock:
                tm.cmd, tm.cmd_t = cmd, time.monotonic()

        st = f"{fol.state}:{fol.why}" if fol.state == "hold" else fol.state
        if st != last_state:
            events.append((t, st, tgt.state))
            print(f"{t:5.1f}s  follow={st:<22} target={tgt.state}", flush=True)
            last_state = st
        dn, de = pt[0] - pose["pos"][0], pt[1] - pose["pos"][1]
        rng = math.hypot(dn, de)
        bearing = math.atan2(de, dn)
        yaw_err = math.degrees((bearing - pose["att"][2] + math.pi) % (2 * math.pi) - math.pi)
        spd = math.hypot(pose["vel"][0], pose["vel"][1])
        log.append((t, fol.state, fol.why, rng, yaw_err, spd, pose["pos"][0], pose["pos"][1], pt[0], pt[1],
                    -pose["pos"][2], tgt.state))
        time.sleep(0.04)
    stop.set()
    m.set_mode("LAND")

    report(log, events, a.plot)


def report(log, events, plot):
    def window(t1, t2):
        return [r for r in log if t1 <= r[0] < t2]

    fol = [r for r in log if r[1] == "follow" and r[0] > 10]
    print("\n==== report ====")
    if fol:
        ye = sorted(abs(r[4]) for r in fol)
        rng = [r[3] for r in fol]
        print(f"following: {len(fol) / 25:.0f} s, heading error to target median {ye[len(ye) // 2]:.1f} deg, "
              f"95% {ye[int(len(ye) * .95)]:.1f} deg")
        print(f"range to target: start {log[0][3]:.1f} m, while following min {min(rng):.1f} / "
              f"median {sorted(rng)[len(rng) // 2]:.1f} / max {max(rng):.1f} m")
        print(f"max ground speed {max(r[5] for r in fol):.1f} m/s, altitude {min(r[10] for r in fol):.1f}"
              f"..{max(r[10] for r in fol):.1f} m")
    checks = []
    occl = window(51.0, 53)   # 0.2 s AI latency + 0.45 s hidden threshold
    checks.append(("occlusion 3 s -> HOLD", all(r[1] == "hold" for r in occl),
                   f"max speed {max(r[5] for r in occl):.2f} m/s at end {occl[-1][5]:.2f}"))
    after = window(56, 60)
    checks.append(("re-acquired after occlusion", any(r[1] == "follow" for r in after), ""))
    stall = window(62.8, 64)
    checks.append(("AI stall -> HOLD", all(r[1] == "hold" and r[2] == "AI STALLED" for r in stall), ""))
    off = window(84, 95)
    checks.append(("FOLLOW switch off -> drone stops", all(r[5] < 0.3 for r in off),
                   f"speed 4 s after: {off[0][5]:.2f} m/s"))
    hold_moves = [r for r in log if r[1] == "hold" and r[0] > 10]
    for name, ok, extra in checks:
        print(f"[{'PASS' if ok else 'FAIL'}] {name}  {extra}")
    print(f"events: {len(events)}  " + ", ".join(f"{t:.0f}s {s}" for t, s, _ in events))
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
        ax[0].set_title("SITL: drone follows the locked person")
        ts = [r[0] for r in log]
        ax[1].plot(ts, [r[3] for r in log], label="range, m")
        ax[1].plot(ts, [r[4] for r in log], label="heading error, deg")
        ax[1].plot(ts, [r[5] for r in log], label="speed, m/s")
        for t1, t2, lbl in ((50, 53, "occluded"), (62, 64, "AI stall"), (80, 95, "FOLLOW off")):
            ax[1].axvspan(t1, t2, alpha=0.15)
            ax[1].text(t1, ax[1].get_ylim()[1] * 0.92, lbl, fontsize=8)
        ax[1].set_xlabel("time, s")
        ax[1].legend()
        ax[1].grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(plot, dpi=90)
        print(f"plot: {plot}")
    except ImportError:
        pass
    return hold_moves


if __name__ == "__main__":
    main()
