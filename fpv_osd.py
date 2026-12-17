#!/usr/bin/env python3
"""FPV OSD for Raspberry Pi Zero 2 W.

Video from a USB grabber -> AI detection (YOLO26n ONNX) -> OSD with flight-controller
telemetry (MAVLink or MSP over UART, detected automatically) -> composite TV out (/dev/fb0).

Runs without a desktop. Each part keeps working when another is missing:
no video -> OSD on a dark background, no telemetry -> "NO TELEMETRY", no model -> no boxes.
"""
import argparse
import glob
import math
import os
import struct
import subprocess
import threading
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent


# ----------------------------------------------------------------------------- telemetry

class Telemetry:
    """Shared flight state; every field is None until the FC reports it."""

    def __init__(self):
        self.lock = threading.Lock()
        self.proto = None          # "MAVLink" / "MSP"
        self.last = 0.0            # time of the last valid packet
        self.roll = self.pitch = self.yaw = None   # degrees
        self.volt = self.curr = self.batt_pct = self.mah = None
        self.alt = self.climb = self.gspeed = None  # m, m/s, m/s
        self.heading = None
        self.sats = self.fix = None
        self.lat = self.lon = None
        self.home = None           # (lat, lon) captured at arming
        self.armed = False
        self.armed_at = None
        self.mode = None
        self.rssi = None           # percent
        self.throttle = None
        self.msg, self.msg_t = None, 0.0
        self.rc = None             # RC channels in microseconds, index 0 = channel 1
        self.copter = None         # MAVLink: vehicle is a multicopter (GUIDED velocity works)
        self.cmd, self.cmd_t = None, 0.0   # outgoing follow command frame for the FC link

    def set(self, **kw):
        with self.lock:
            for k, v in kw.items():
                setattr(self, k, v)
            self.last = time.monotonic()
            if "armed" in kw:
                if kw["armed"] and self.armed_at is None:
                    self.armed_at = time.monotonic()
                    if self.lat is not None:
                        self.home = (self.lat, self.lon)
                elif not kw["armed"]:
                    self.armed_at = None
            if self.home is None and self.armed and self.lat is not None and (self.fix or 0) >= 3:
                self.home = (self.lat, self.lon)

    def snapshot(self):
        with self.lock:
            return dict(self.__dict__)


def x25(data, crc=0xFFFF):
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


# msgid: (crc_extra, payload_len)
MAV = {0: (50, 9), 1: (124, 31), 24: (24, 30), 30: (39, 28), 33: (104, 28),
       65: (118, 42), 74: (20, 20), 253: (83, 51)}
COPTER = {0: "STAB", 1: "ACRO", 2: "ALTHOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL",
          7: "CIRCLE", 9: "LAND", 11: "DRIFT", 13: "SPORT", 15: "AUTOTUNE", 16: "POSHOLD",
          17: "BRAKE", 18: "THROW", 21: "SMARTRTL", 22: "FLOWHOLD"}
PLANE = {0: "MANUAL", 1: "CIRCLE", 2: "STAB", 3: "TRAIN", 4: "ACRO", 5: "FBWA", 6: "FBWB",
         7: "CRUISE", 8: "ATUNE", 10: "AUTO", 11: "RTL", 12: "LOITER", 15: "GUIDED", 17: "QSTAB",
         18: "QHOVER", 19: "QLOITER", 20: "QLAND", 21: "QRTL"}


class MavParser:
    def __init__(self, tm):
        self.tm, self.buf, self.ok = tm, bytearray(), 0

    def feed(self, data):
        self.buf += data
        b = self.buf
        while True:
            i = next((k for k, c in enumerate(b) if c in (0xFE, 0xFD)), -1)
            if i < 0:
                b.clear()
                return
            del b[:i]
            if len(b) < 2:
                return
            v2 = b[0] == 0xFD
            hdr = 10 if v2 else 6
            if len(b) < hdr:
                return
            plen = b[1]
            sig = 13 if v2 and (b[2] & 1) else 0
            total = hdr + plen + 2 + sig
            if len(b) < total:
                return
            msgid = (b[7] | b[8] << 8 | b[9] << 16) if v2 else b[5]
            frame = bytes(b[:total])
            if msgid in MAV:
                extra, full = MAV[msgid]
                crc = struct.unpack_from("<H", frame, hdr + plen)[0]
                if x25(frame[1:hdr + plen] + bytes([extra])) == crc:
                    self.ok += 1
                    self.handle(msgid, frame[hdr:hdr + plen].ljust(full, b"\0"))
                    del b[:total]
                    continue
                del b[:1]          # bad CRC: resync on the next magic byte
                continue
            del b[:total]

    def handle(self, mid, p):
        t = self.tm
        if mid == 0:
            custom, typ, _ap, base = struct.unpack_from("<IBBB", p)
            if typ in (6, 27):     # GCS / ADSB: not the vehicle
                return
            modes = PLANE if typ == 1 else COPTER
            t.set(proto="MAVLink", armed=bool(base & 128), mode=modes.get(custom, f"MODE{custom}"),
                  copter=typ in (2, 3, 4, 13, 14, 15))
        elif mid == 1:
            mv, ca = struct.unpack_from("<Hh", p, 14)
            pct = struct.unpack_from("<b", p, 30)[0]
            t.set(volt=mv / 1000 if mv != 0xFFFF else None, curr=ca / 100 if ca >= 0 else None,
                  batt_pct=pct if pct >= 0 else None)
        elif mid == 24:
            _tu, lat, lon = struct.unpack_from("<Qii", p)
            fix, sats = p[28], p[29]
            t.set(fix=fix, sats=sats if sats != 255 else None,
                  lat=lat / 1e7 if fix >= 2 else None, lon=lon / 1e7 if fix >= 2 else None)
        elif mid == 30:
            _tb, r, pi, y = struct.unpack_from("<Ifff", p)
            t.set(roll=math.degrees(r), pitch=math.degrees(pi), yaw=math.degrees(y) % 360)
        elif mid == 33:
            rel = struct.unpack_from("<i", p, 16)[0]
            hdg = struct.unpack_from("<H", p, 26)[0]
            t.set(alt=rel / 1000, heading=hdg / 100 if hdg != 0xFFFF else None)
        elif mid == 65:
            rssi = p[41]
            t.set(rssi=round(rssi * 100 / 254) if rssi != 255 else None,
                  rc=list(struct.unpack_from("<18H", p, 4)[:max(p[40], 8)]))
        elif mid == 74:
            _as, gs, _alt, climb, hdg, thr = struct.unpack_from("<ffffhH", p)
            t.set(gspeed=gs, climb=climb, heading=hdg % 360, throttle=thr)
        elif mid == 253:
            txt = p[1:51].split(b"\0")[0].decode("ascii", "replace")
            t.set(msg=txt, msg_t=time.monotonic())


def mav_frame(seq, msgid, payload):
    extra = {0: 50, 66: 148, 76: 152, 84: 143}[msgid]
    body = bytes([len(payload), seq & 0xFF, 255, 190, msgid]) + payload
    return b"\xFE" + body + struct.pack("<H", x25(body + bytes([extra])))


# messages the OSD needs, at the rate in Hz (asked one by one, so a shared link's other streams
# set by the ground station stay as they are)
MAV_RATES = {0: 1, 1: 2, 24: 2, 30: 20, 33: 5, 65: 10, 74: 5}


def mav_requests(seq, passive=False):
    if passive:
        # shared link (bridge to a ground station): no heartbeat of our own - it would hide a lost GCS
        # from ArduPilot's GCS failsafe - and no REQUEST_DATA_STREAM that would change the GCS's rates
        out = b""
        for i, (mid, hz) in enumerate(MAV_RATES.items()):
            p = struct.pack("<7fHBBB", float(mid), 1e6 / hz, 0, 0, 0, 0, 0, 511, 1, 1, 0)   # SET_MESSAGE_INTERVAL
            out += mav_frame(seq + i, 76, p)
        return out
    return _mav_requests_gcs(seq)


def _mav_requests_gcs(seq):
    hb = mav_frame(seq, 0, struct.pack("<IBBBBB", 0, 6, 8, 0, 0, 3))    # GCS heartbeat
    req = mav_frame(seq + 1, 66, struct.pack("<HBBBB", 10, 1, 1, 0, 1))  # all streams, 10 Hz
    return hb + req


def msp_frame(cmd, payload):
    ck = len(payload) ^ cmd
    for x in payload:
        ck ^= x
    return b"$M<" + bytes([len(payload), cmd]) + payload + bytes([ck])


def msp_req(cmd):
    return b"$M<" + bytes([0, cmd, cmd])  # length 0, checksum = 0 ^ cmd


class MspParser:
    def __init__(self, tm):
        self.tm, self.buf, self.ok = tm, bytearray(), 0

    def feed(self, data):
        self.buf += data
        b = self.buf
        while True:
            i = b.find(b"$M>")
            if i < 0:
                del b[:max(0, len(b) - 2)]
                return
            del b[:i]
            if len(b) < 6:
                return
            n, cmd = b[3], b[4]
            if len(b) < 6 + n:
                return
            p = bytes(b[5:5 + n])
            ck = n ^ cmd
            for x in p:
                ck ^= x
            if ck == b[5 + n]:
                self.ok += 1
                self.handle(cmd, p)
                del b[:6 + n]
            else:
                del b[:1]

    def handle(self, cmd, p):
        t = self.tm
        try:
            if cmd == 101 and len(p) >= 10:
                flags = struct.unpack_from("<I", p, 6)[0]
                t.set(proto="MSP", armed=bool(flags & 1))
            elif cmd == 106 and len(p) >= 16:
                fix, sats, lat, lon, _alt, spd, _crs = struct.unpack_from("<BBiiHHH", p)
                t.set(fix=3 if fix else 0, sats=sats, lat=lat / 1e7 if fix else None,
                      lon=lon / 1e7 if fix else None, gspeed=spd / 100)
            elif cmd == 108 and len(p) >= 6:
                r, pi, y = struct.unpack_from("<hhh", p)
                t.set(proto="MSP", roll=r / 10, pitch=-pi / 10, yaw=y % 360, heading=y % 360)
            elif cmd == 109 and len(p) >= 6:
                alt, vario = struct.unpack_from("<ih", p)
                t.set(alt=alt / 100, climb=vario / 100)
            elif cmd == 105 and len(p) >= 16:
                t.set(rc=list(struct.unpack_from(f"<{len(p) // 2}H", p)))
            elif cmd == 110 and len(p) >= 7:
                vbat, mah, rssi, amp = struct.unpack_from("<BHHh", p)
                # 0 = RSSI not configured on the FC: unknown, not "no signal"
                t.set(volt=vbat / 10 if vbat else None, mah=mah, rssi=round(rssi * 100 / 1023) if rssi else None,
                      curr=amp / 100)
        except struct.error:
            pass


# MSP_RC (105) every other request: the lock switch must react fast (~25 Hz)
MSP_POLL = [108, 105, 110, 105, 109, 105, 101, 105, 106, 105]


class UdpPort:
    """MAVLink over UDP with a serial-like read/write: udp://HOST:PORT listens on HOST:PORT and
    answers to whoever sent the last packet (e.g. a MAVLink bridge / router on the same Pi)."""

    def __init__(self, url, timeout=0.05):
        import socket
        host, port = url.split("://", 1)[1].rsplit(":", 1)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host or "0.0.0.0", int(port)))
        self.sock.settimeout(timeout)
        self.peer = None

    def read(self, n):
        import socket
        try:
            data, self.peer = self.sock.recvfrom(4096)
            return data
        except socket.timeout:
            return b""

    def write(self, data):
        if self.peer:
            self.sock.sendto(data, self.peer)

    def close(self):
        self.sock.close()


def telemetry_thread(port, baud, proto, tm, stop):
    try:
        import serial
    except ImportError:
        print("pyserial missing: telemetry off", flush=True)
        return
    net = "://" in port                       # e.g. socket://127.0.0.1:5762 (SITL, mavlink-router)
    bauds = [baud] if baud or net else [115200, 57600, 921600, 230400, 460800]
    while not stop.is_set():
        if not net and not os.path.exists(port):
            time.sleep(2)
            continue
        for bd in bauds:
            if stop.is_set():
                return
            try:
                ser = UdpPort(port) if port.startswith("udp://") else serial.serial_for_url(port, bd or 115200, timeout=0.05)
            except Exception as e:  # noqa: BLE001
                print(f"uart {port}: {e}", flush=True)
                time.sleep(2)
                break
            try:
                found = detect(ser, proto, tm, net and port.startswith("udp://"))
                if found:
                    print(f"telemetry: {found} @ {bd}", flush=True)
                    run_link(ser, found, tm, stop, port.startswith("udp://"))
            except Exception as e:  # noqa: BLE001  (port busy / unplugged): retry, never kill the thread
                print(f"uart error: {e}", flush=True)
                found = None
                time.sleep(1)
            finally:
                ser.close()
            if found:
                break


def detect(ser, proto, tm, passive=False):
    if proto in ("auto", "mavlink"):
        mp = MavParser(tm)
        ser.write(mav_requests(0, passive))
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            mp.feed(ser.read(256))
            if mp.ok >= 2:
                return "mavlink"
    if proto in ("auto", "msp"):
        sp = MspParser(tm)
        for _ in range(4):
            ser.write(msp_req(108))
            end = time.monotonic() + 0.3
            while time.monotonic() < end:
                sp.feed(ser.read(64))
                if sp.ok:
                    return "msp"
    return None


def run_link(ser, kind, tm, stop, passive=False):
    parser = MavParser(tm) if kind == "mavlink" else MspParser(tm)
    seq, nxt, k = 2, 0.0, 0
    while not stop.is_set():
        now = time.monotonic()
        if now >= nxt:
            if kind == "mavlink":
                ser.write(mav_requests(seq, passive))
                seq += 8
                nxt = now + (10.0 if passive else 1.0)
            else:
                ser.write(msp_req(MSP_POLL[k % len(MSP_POLL)]))
                k += 1
                nxt = now + 0.02
        with tm.lock:
            cmd, cmd_t = tm.cmd, tm.cmd_t
            tm.cmd = None
        if cmd and now - cmd_t < 0.3:      # only fresh commands; a stale one is dropped
            ser.write(cmd)
        try:
            data = ser.read(512)
        except Exception:  # noqa: BLE001  (unplugged)
            return
        if data:
            parser.feed(data)
        if now - tm.last > 5 and tm.last:
            return       # link lost: rescan bauds


# ----------------------------------------------------------------------------- video

def usb_video_devices():
    """V4L2 capture nodes that are not the Pi's own codec/ISP devices."""
    out = []
    for n in sorted(glob.glob("/sys/class/video4linux/video*"), key=lambda s: int(s.rsplit("video", 1)[1])):
        try:
            name = Path(n, "name").read_text().strip()
        except OSError:
            continue
        if name.startswith(("bcm2835", "rpi-", "unicam", "pispbe")):
            continue
        out.append("/dev/" + Path(n).name)
    return out


def csi_camera_present():
    """A Raspberry Pi camera on the CSI ribbon (OV5647, IMX219, IMX708, ...) usable by Picamera2."""
    try:
        from picamera2 import Picamera2
        return bool(Picamera2.global_camera_info())
    except Exception:  # noqa: BLE001  (no picamera2 / no libcamera)
        return False


def is_analog(dev):
    """Analog grabbers (EasyCap, UTV007, MS2106 ...) have TV standards; webcams don't."""
    r = subprocess.run(["v4l2-ctl", "-d", dev, "--get-standard"], capture_output=True, text=True, check=False)
    return r.returncode == 0 and "Video Standard" in r.stdout


class Grabber(threading.Thread):
    """Video from any of: analog USB grabber, USB webcam, Pi CSI camera, IP/RTSP stream, video file.

    source: auto | csi | /dev/videoN | rtsp://... | http://... | udp://... | path/to/file.mp4
    auto = first USB capture device, else the CSI camera. Reconnects forever.
    """

    def __init__(self, source, stop, std="pal"):
        super().__init__(daemon=True)
        self.source, self.stop, self.std = source, stop, std
        self.frame, self.fid, self.ok, self.kind = None, 0, False, None
        self.lock = threading.Lock()

    def _put(self, fr):
        with self.lock:
            self.frame, self.fid, self.ok = fr, self.fid + 1, True

    def _resolve(self):
        if self.source != "auto":
            return self.source
        devs = usb_video_devices()
        if devs:
            return devs[0]
        if csi_camera_present():
            return "csi"
        return None

    def _run_csi(self):
        from picamera2 import Picamera2
        cam = Picamera2()
        size = (720, 576) if self.std != "ntsc" else (720, 480)
        cam.configure(cam.create_video_configuration(main={"size": size, "format": "RGB888"},
                                                     buffer_count=2))
        cam.start()
        print(f"video: CSI camera {Picamera2.global_camera_info()[0].get('Model', '?')} {size[0]}x{size[1]}",
              flush=True)
        self.kind = "CSI"
        try:
            while not self.stop.is_set():
                self._put(cam.capture_array("main"))   # RGB888 in Picamera2 = BGR byte order (OpenCV)
        finally:
            cam.stop()
            cam.close()

    def _run_cv(self, src):
        stream = "://" in src
        is_file = not stream and not src.startswith("/dev/video")
        if stream:
            # low latency: no buffering; RTSP over TCP (works with go2rtc / MediaMTX and through NAT)
            os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay")
            cap = cv2.VideoCapture(src, cv2.CAP_FFMPEG)
        elif is_file:
            cap = cv2.VideoCapture(src)
        else:
            cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
        if not cap.isOpened():
            return
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not stream and not is_file:
            if is_analog(src) and self.std != "auto":
                # analog grabbers often start in NTSC: force the TV standard and its frame size
                subprocess.run(["v4l2-ctl", "-d", src, f"--set-standard={self.std}"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
                w, h, fps = (720, 576, 25) if self.std == "pal" else (720, 480, 30)
                self.kind = f"ANALOG {self.std.upper()}"
            else:
                # USB webcam: MJPEG so 640x480@30 fits through USB 2.0 without CPU-heavy YUYV
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                w, h, fps = 640, 480, 30
                self.kind = "USB CAM"
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            cap.set(cv2.CAP_PROP_FPS, fps)
        else:
            self.kind = "IP" if stream else "FILE"
        period = 1 / (cap.get(cv2.CAP_PROP_FPS) or 25) if is_file else 0
        print(f"video: {src} {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x"
              f"{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))} ({self.kind})", flush=True)
        bad = 0
        while not self.stop.is_set():
            got, fr = cap.read()
            if not got:
                if is_file:                       # loop the file
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                bad += 1
                if bad > 25:
                    break
                time.sleep(0.02)
                continue
            bad = 0
            self._put(fr)
            if period:
                time.sleep(period)
        cap.release()

    def run(self):
        while not self.stop.is_set():
            src = self._resolve()
            try:
                if src == "csi":
                    self._run_csi()
                elif src:
                    self._run_cv(src)
            except Exception as e:  # noqa: BLE001  (camera unplugged / busy): retry
                print(f"video error: {e}", flush=True)
            self.ok = False
            time.sleep(2)

    def latest(self):
        with self.lock:
            return self.frame, self.fid


# ----------------------------------------------------------------------------- detector

class Detector(threading.Thread):
    def __init__(self, model, conf, classes, threads, grabber, stop):
        super().__init__(daemon=True)
        self.model, self.conf, self.grabber, self.stop = Path(model), conf, grabber, stop
        self.threads, self.classes = threads, classes
        self.dets, self.fps, self.enabled, self.seq = [], 0.0, True, 0
        self.lock = threading.Lock()

    def run(self):
        try:
            import onnxruntime as ort
        except ImportError:
            print("onnxruntime missing: AI off", flush=True)
            return
        if not self.model.exists():
            print(f"model not found: {self.model}", flush=True)
            return
        names_f = Path(str(self.model).replace("-int8", "")).with_suffix(".names.txt")
        if not names_f.exists():
            names_f = self.model.with_suffix(".names.txt")
        names = names_f.read_text(encoding="utf-8").split() if names_f.exists() else []
        o = ort.SessionOptions()
        o.intra_op_num_threads = self.threads
        sess = ort.InferenceSession(str(self.model), o, providers=["CPUExecutionProvider"])
        inp, size = sess.get_inputs()[0].name, sess.get_inputs()[0].shape[2]
        canvas = np.full((size, size, 3), 114, np.uint8)
        last = -1
        while not self.stop.is_set():
            frame, fid = self.grabber.latest()
            if frame is None or fid == last or not self.enabled:
                time.sleep(0.01)
                continue
            last = fid
            t0 = time.monotonic()
            h, w = frame.shape[:2]
            sc = size / max(h, w)
            nw, nh = round(w * sc), round(h * sc)
            px, py = (size - nw) // 2, (size - nh) // 2
            canvas[:] = 114
            canvas[py:py + nh, px:px + nw] = cv2.resize(frame, (nw, nh))
            blob = cv2.dnn.blobFromImage(canvas, 1 / 255.0, swapRB=True)
            rows = sess.run(None, {inp: blob})[0][0]
            dets = []
            for x1, y1, x2, y2, p, c in rows[rows[:, 4] >= self.conf]:
                name = names[int(c)] if int(c) < len(names) else str(int(c))
                if self.classes and name not in self.classes:
                    continue
                box = [(x1 - px) / nw, (y1 - py) / nh, (x2 - px) / nw, (y2 - py) / nh]
                dets.append((name, float(p), [min(max(v, 0.0), 1.0) for v in box]))
            dt = max(time.monotonic() - t0, 1e-3)
            with self.lock:
                self.dets = dets
                self.dframe = frame                     # the picture these boxes belong to (for the tracker)
                self.seq += 1
                self.fps = 1 / dt if self.fps == 0 else self.fps * 0.8 + 0.2 / dt

    def get(self):
        with self.lock:
            return list(self.dets), self.fps, self.seq


# ----------------------------------------------------------------------------- demo

class Demo(threading.Thread):
    """Fake video, telemetry, detections and radio switch, to try the OSD on a PC without hardware.

    Plays the part of the Grabber (latest/ok) and the Detector (get); fills Telemetry like a FC would.
    The lock switch cycles off -> select -> lock every few seconds so the target lock can be seen.
    """

    def __init__(self, tm, stop, size=(720, 576)):
        super().__init__(daemon=True)
        self.tm, self.stop, (self.w, self.h) = tm, stop, size
        self.frame, self.fid, self.ok, self.fps, self.seq = None, 0, True, 5.0, 0
        self.dets = []
        self.lock = threading.Lock()
        self.t0 = time.monotonic()

    def _targets(self, t):
        return [("person", 0.86, [0.42 + 0.12 * math.sin(t * 0.4), 0.45, 0.48 + 0.12 * math.sin(t * 0.4), 0.72]),
                ("car", 0.74, [0.08 + 0.05 * math.sin(t * 0.25), 0.58, 0.30 + 0.05 * math.sin(t * 0.25), 0.76]),
                ("truck", 0.61, [0.70, 0.52 + 0.02 * math.sin(t), 0.92, 0.74 + 0.02 * math.sin(t)])]

    def _scene(self, t, roll, pitch):
        w, h = self.w, self.h
        img = np.empty((h, w, 3), np.uint8)
        y = np.arange(h)[:, None]
        x = np.arange(w)[None, :]
        horizon = h / 2 + pitch * 6 + (x - w / 2) * math.tan(math.radians(-roll))
        sky = y < horizon
        img[:] = (60, 110, 60)
        img[np.broadcast_to(sky, (h, w))] = (200, 160, 110)
        img = cv2.GaussianBlur(img, (9, 9), 0)
        noise = np.random.randint(0, 18, (h, w, 1), np.uint8)
        img = cv2.add(img, np.broadcast_to(noise, img.shape).copy())
        for name, _, (x1, y1, x2, y2) in self.dets:
            col = (40, 40, 40) if name == "person" else ((30, 30, 150) if name == "car" else (120, 120, 120))
            cv2.rectangle(img, (int(x1 * w), int(y1 * h)), (int(x2 * w), int(y2 * h)), col, -1)
        return img

    def run(self):
        lat0, lon0 = 50.4501, 30.5234
        while not self.stop.is_set():
            t = time.monotonic() - self.t0
            roll, pitch = 18 * math.sin(t * 0.5), 6 * math.sin(t * 0.3)
            phase = int(t / 4) % 4                     # off, select, lock, lock
            sw = (1000, 1500, 2000, 2000)[phase]
            d = 120 + 60 * t
            self.tm.set(proto="DEMO", roll=roll, pitch=pitch, yaw=(t * 8) % 360, heading=(t * 8) % 360,
                        volt=max(16.8 - t * 0.01, 14.0), curr=18 + 6 * math.sin(t), mah=int(t * 6),
                        alt=42 + 5 * math.sin(t * 0.2), climb=math.cos(t * 0.2), gspeed=12.5,
                        sats=14, fix=3, rssi=92, mode="ANGLE", armed=True,
                        lat=lat0 + d / 111320 * math.cos(t * 0.05), lon=lon0 + d / 71500 * math.sin(t * 0.05),
                        rc=[1500, 1500, 1500, 1200, 1000, 1000, sw, 1500, sw])
            if self.tm.home is None:
                self.tm.home = (lat0, lon0)
            with self.lock:
                self.dets = self._targets(t)
                self.seq += 1
                self.frame, self.fid = self._scene(t, roll, pitch), self.fid + 1
            time.sleep(0.04)

    def latest(self):
        with self.lock:
            return self.frame, self.fid

    def get(self):
        with self.lock:
            return list(self.dets), self.fps, self.seq


# ----------------------------------------------------------------------------- target lock

def _center(box):
    return (box[0] + box[2]) / 2, (box[1] + box[3]) / 2


def _iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


class Targeter:
    """Pick and hold a target from the pilot's radio.

    lock switch (3-pos): low = off, middle = choose, high = locked.
    selector (pot/slider), optional: moves the choice left-right across the detected targets;
    without it the target nearest to the screen centre is chosen.
    A locked target is followed between detections by overlap / distance and the same class;
    if it is not seen for `lost_s` seconds the state becomes LOST and it is re-acquired nearby.
    """

    def __init__(self, lock_ch, sel_ch, lost_s=1.5):
        self.lock_ch, self.sel_ch, self.lost_s = lock_ch, sel_ch, lost_s
        self.state = "off"         # off / select / lock / lost / none
        self.cand = None           # (name, p, box) highlighted in select mode
        self.locked = None         # (name, box) followed in lock mode
        self.seen, self.seen_seq = 0.0, -1
        self.ai_box, self.box_t = None, 0.0      # last AI-confirmed box; when the shown box last moved
        self.seq = -1
        self.prev = "off"
        self.web = False           # locked from the web page (no radio switch needed)
        self.pick_req = None       # (x, y) 0..1 tapped on the web page, handled on the next update
        self.release_req = False
        self.vel = (0.0, 0.0)      # target motion in the picture, screen widths/heights per second
        self.tpl = None            # tracker template: (gray patch, scale, seq it was taken from)
        self.tscore = 0.0

    def predicted(self, now=None):
        """Locked box moved along its recent motion (constant velocity, at most lost_s ahead):
        where the target should be while it is hidden. For search and display only - never steers."""
        if not self.locked:
            return None
        dt = min((now or time.monotonic()) - self.box_t, self.lost_s)
        x1, y1, x2, y2 = self.locked[1]
        dx, dy = self.vel[0] * dt, self.vel[1] * dt
        return [x1 + dx, y1 + dy, x2 + dx, y2 + dy]

    def pick(self, x, y):
        """Web page: lock the detection at / nearest to this point of the picture."""
        self.pick_req = (min(max(float(x), 0.0), 1.0), min(max(float(y), 0.0), 1.0))

    def release(self):
        self.release_req = True

    @staticmethod
    def _ch(rc, n):
        return rc[n - 1] if n and rc and len(rc) >= n and 800 < rc[n - 1] < 2200 else None

    def update(self, rc, dets, seq):
        now = time.monotonic()
        sw = self._ch(rc, self.lock_ch)
        mode = "off" if sw is None or sw < 1300 else ("select" if sw < 1700 else "lock")
        if mode != "off":
            self.web = False                             # the radio switch always wins
        if self.release_req:
            self.release_req, self.web = False, False
            if mode == "lock":
                self.locked = None
        elif mode == "off" and self.web:
            mode = "lock"
        if self.pick_req is not None:
            x, y = self.pick_req
            self.pick_req = None

            def miss(d):                                 # 0 inside the box, else distance to its centre
                x1, y1, x2, y2 = d[2]
                return 0.0 if x1 <= x <= x2 and y1 <= y <= y2 else math.hypot(_center(d[2])[0] - x, _center(d[2])[1] - y)
            hit = min(dets, key=miss) if dets else None
            if hit and miss(hit) < 0.15:
                self.locked, self.seen, self.seen_seq = (hit[0], hit[2]), now, seq
                self.ai_box, self.box_t, self.vel = hit[2], now, (0.0, 0.0)
                self.web = self.web or mode == "off"
                mode, self.prev = "lock", "lock"         # take this one, don't re-pick the candidate
        sel = self._ch(rc, self.sel_ch)
        sel_x = min(max((sel - 1000) / 1000, 0.0), 1.0) if sel is not None else 0.5

        if dets:
            def score(d):
                cx, cy = _center(d[2])
                return abs(cx - sel_x) + (0.3 * abs(cy - 0.5) if sel is not None else abs(cy - 0.5))
            cand = min(dets, key=score)
        else:
            cand = None

        if mode == "off":
            self.state, self.cand, self.locked = "off", None, None
        elif mode == "select":
            self.state, self.cand, self.locked = "select", cand, None
        else:
            if self.prev != "lock":                      # switch just flipped to LOCK
                pick = self.cand or cand
                self.locked = (pick[0], pick[2]) if pick else None
                self.seen, self.vel, self.seen_seq = now, (0.0, 0.0), seq
                self.ai_box, self.box_t = (pick[2] if pick else None), now
                self.cand = None
            elif self.locked and seq != self.seq:        # new detections: follow the target
                name = self.locked[0]
                old = self.ai_box or self.locked[1]
                box = self.predicted(now)                # search where it should be by now
                bcx, bcy = _center(box)
                best, best_s = None, 0.0
                for d in dets:
                    if d[0] != name:
                        continue
                    dcx, dcy = _center(d[2])
                    dist = math.hypot(dcx - bcx, dcy - bcy)
                    limit = 0.12 if self.state == "lock" else 0.25   # wider search when lost
                    s = _iou(box, d[2]) + max(0.0, limit - dist)
                    if (s > best_s) and (_iou(box, d[2]) > 0.1 or dist < limit):
                        best, best_s = d, s
                if best:
                    dt = now - self.seen
                    if 0.02 < dt < 1.0:
                        (ox, oy), (nx, ny) = _center(old), _center(best[2])
                        v = ((nx - ox) / dt, (ny - oy) / dt)
                        self.vel = (0.6 * self.vel[0] + 0.4 * v[0], 0.6 * self.vel[1] + 0.4 * v[1])
                    elif dt >= 1.0:
                        self.vel = (0.0, 0.0)
                    self.locked, self.ai_box, self.box_t = (name, best[2]), best[2], now
                    self.seen, self.seen_seq = now, seq
            if self.locked is None:
                self.state = "none"
            else:
                self.state = "lock" if now - self.seen < self.lost_s else "lost"
        self.prev, self.seq = mode, seq
        return self

    def track(self, img, dframe=None, seq=0):
        """Moves the locked box on every video frame between AI results (the AI runs at ~4 fps, video
        at 15): template matching of the target's patch around where it should be. The template is cut
        from the very frame the AI boxed, so the AI's own delay is caught up too. Only the box position
        is refreshed; `seen` stays AI-only, so TARGET HIDDEN / LOST still work as before."""
        if self.state != "lock" or not self.locked:
            self.tpl = None
            return
        if self.seen_seq == seq and (self.tpl is None or self.tpl[2] != seq):
            src = dframe if dframe is not None else img
            self.tpl = self._cut(src, self.locked[1]) + (seq,) if src is not None else None
        if self.tpl is None:
            return
        patch, sc, _ = self.tpl
        h, w = img.shape[:2]
        x1, y1, x2, y2 = self.predicted()
        bw, bh = x2 - x1, y2 - y1
        X1, Y1 = int(max(0, (x1 - bw) * w)), int(max(0, (y1 - bh * 0.5) * h))
        X2, Y2 = int(min(w, (x2 + bw) * w)), int(min(h, (y2 + bh * 0.5) * h))
        if X2 - X1 < 8 or Y2 - Y1 < 8:
            return
        roi = cv2.cvtColor(img[Y1:Y2, X1:X2], cv2.COLOR_BGR2GRAY)
        roi = cv2.resize(roi, (max(1, round((X2 - X1) * sc * w / max(1, w))), max(1, round((Y2 - Y1) * sc))))
        if roi.shape[0] < patch.shape[0] or roi.shape[1] < patch.shape[1]:
            return
        res = cv2.matchTemplate(roi, patch, cv2.TM_CCOEFF_NORMED)
        _, score, _, (mx, my) = cv2.minMaxLoc(res)
        self.tscore = score
        if score < 0.55:                                  # not sure: leave it to the AI / prediction
            return
        nx1, ny1 = (X1 + mx / sc) / w, (Y1 + my / sc) / h
        self.locked = (self.locked[0], [nx1, ny1, nx1 + bw, ny1 + bh])
        self.box_t = time.monotonic()

    @staticmethod
    def _cut(img, box):
        h, w = img.shape[:2]
        x1, y1, x2, y2 = box
        X1, Y1, X2, Y2 = int(x1 * w), int(y1 * h), int(x2 * w), int(y2 * h)
        if X2 - X1 < 4 or Y2 - Y1 < 4:
            return None, 1.0
        sc = min(1.0, 40 / max(X2 - X1, Y2 - Y1))     # target patch ~40 px: fast, still distinctive
        g = cv2.cvtColor(img[Y1:Y2, X1:X2], cv2.COLOR_BGR2GRAY)
        return cv2.resize(g, (max(4, round((X2 - X1) * sc)), max(4, round((Y2 - Y1) * sc)))), sc

    def offset(self):
        """Target centre relative to screen centre, -1..1 per axis (for steering later)."""
        if self.state != "lock":
            return None
        cx, cy = _center(self.locked[1])
        return (cx - 0.5) * 2, (cy - 0.5) * 2


# ----------------------------------------------------------------------------- follow

class Follower:
    """Turns a locked target into gentle stick / velocity commands for the flight controller.

    Safety model (every layer can stop it on its own):
      1. off unless started with --follow yaw|full;
      2. the pilot's FOLLOW switch (--follow-ch) must be high - the same switch enables
         MSP OVERRIDE (Betaflight) / GUIDED (ArduPilot), so flipping it down gives control back
         in the flight controller itself, even if this program hangs;
      3. only while the target is LOCKED, detections are fresh, telemetry is live and the drone armed;
      4. Betaflight: only pitch + yaw are taken over (throttle and roll stay with the pilot; mask 10),
         the sticks are limited and slew-rate limited; any doubt -> centred sticks (level hover in ANGLE);
         ArduPilot: body-frame velocity + yaw rate in GUIDED, capped speed, zero when in doubt;
         if commands stop, ArduPilot stops by itself after 3 s;
      5. never moves closer when the target already fills the frame, never chases a LOST target.
    """

    YAW_US = 120                                       # Betaflight yaw stick limit around 1500
    SLEW_US = 15                                       # max stick change per frame (25 fps)

    def __init__(self, mode, follow_ch, speed, yaw_rate, pitch_us=150):
        self.mode, self.ch, self.speed, self.yaw_rate = mode, follow_ch, speed, math.radians(yaw_rate)
        # Betaflight pitch stick limits: forward = pitch_us, backward = 2/3 of it (gentler)
        self.PITCH_FWD_US, self.PITCH_BACK_US = pitch_us, pitch_us * 2 // 3
        self.state, self.why = "off", ""
        self.h0 = None                 # target height at lock time = distance to keep
        self.yaw = self.fwd = 0.0      # current command, -1..1
        self.last_seq, self.seq_t = -1, 0.0
        self.us = [1500, 1500]         # Betaflight pitch, yaw sticks (slew-limited)
        self.boot = time.monotonic()
        self.i_fwd, self.t_prev = 0.0, time.monotonic()
        self.web_until = 0.0

    def web_follow(self, on):
        """Web FOLLOW button (only when --follow-ch 0); the page repeats it every second."""
        self.web_until = time.monotonic() + 2.5 if on else 0.0

    def _block(self, why):
        self.state, self.why = "hold", why
        self.yaw = self.fwd = 0.0
        self.i_fwd = 0.0

    def update(self, tm, tgt, seq, video_ok):
        now = time.monotonic()
        if seq != self.last_seq:
            self.last_seq, self.seq_t = seq, now
        s = tm.snapshot()
        if self.ch:
            on = (Targeter._ch(s["rc"], self.ch) or 0) >= 1700
        else:                                            # no switch: the web page's FOLLOW button, which
            on = now < self.web_until                    # must keep re-confirming (closed page -> stop)
        if self.mode == "off" or not on:
            self.state, self.why, self.h0, self.i_fwd = "off", "", None, 0.0
            self.yaw = self.fwd = 0.0
            self.us = [1500, 1500]
            return None
        mav = s["proto"] == "MAVLink"
        if not s["last"] or now - s["last"] > 1.0:
            self._block("NO TELEMETRY")
        elif not s["armed"]:
            self._block("DISARMED")
        elif mav and not s["copter"]:
            self._block("COPTER ONLY")
        elif mav and s["mode"] != "GUIDED":
            self._block("SET GUIDED")
        elif not video_ok:
            self._block("NO VIDEO")
        elif now - self.seq_t > 0.6:
            self._block("AI STALLED")
        elif s["rssi"] is not None and s["rssi"] < 30:
            self._block("LOW RSSI")
        elif tgt is None or tgt.state != "lock":
            self._block({"lost": "TARGET LOST"}.get(tgt.state if tgt else "", "NO LOCK"))
        elif now - tgt.seen > 0.45:                     # not in the last ~2 detections: don't steer on an old box
            self._block("TARGET HIDDEN")
        else:
            x1, y1, x2, y2 = tgt.locked[1]
            ex, h = (x1 + x2) / 2 - 0.5, y2 - y1
            if self.h0 is None:
                self.h0 = h
            self.state, self.why = "follow", ""
            yaw = 0.0 if abs(ex) < 0.03 else max(-1.0, min(1.0, ex * 2.5))
            fwd = 0.0
            dt = min(now - self.t_prev, 0.2)
            if self.mode == "full" and self.h0:
                # range error from the box height (size ~ 1/distance): >0 = target further than at lock
                err = self.h0 / max(h, 1e-3) - 1.0
                err = max(-0.6, min(1.5, err))
                if abs(err) < 0.08:
                    err = 0.0
                # PI: the integral removes the lag behind a target that keeps walking away
                self.i_fwd = max(-0.5, min(0.7, self.i_fwd + err * 0.25 * dt))
                fwd = max(-1.0, min(1.0, err * 2.0 + self.i_fwd))
                if h > 0.5 or abs(ex) > 0.25:           # too close, or not in front of us: no approach
                    fwd = min(fwd, 0.0)
                    self.i_fwd = min(self.i_fwd, 0.0)
            self.yaw, self.fwd = yaw, fwd
        self.t_prev = now
        return self.command(s)

    def command(self, s):
        if s["proto"] == "MAVLink":
            vx = self.fwd * self.speed
            rate = self.yaw * self.yaw_rate
            ms = int((time.monotonic() - self.boot) * 1000) & 0xFFFFFFFF
            p = struct.pack("<I11fHBBB", ms, 0, 0, 0, vx, 0, 0, 0, 0, 0, 0, rate,
                            0b0000010111000111, 1, 1, 8)          # velocity + yaw rate, MAV_FRAME_BODY_NED
            return mav_frame(0, 84, p)
        if s["proto"] == "MSP" and s["rc"] and len(s["rc"]) >= 4:
            # stick up (>1500) = nose down = forward; yaw stick right (>1500) = turn right
            want = [1500 + self.fwd * (self.PITCH_FWD_US if self.fwd > 0 else self.PITCH_BACK_US),
                    1500 + self.yaw * self.YAW_US]
            for i in range(2):
                d = max(-self.SLEW_US, min(self.SLEW_US, want[i] - self.us[i]))
                self.us[i] = int(self.us[i] + d)
            # MSP_RC reports channels as roll, pitch, YAW, THROTTLE, aux...; MSP_SET_RAW_RC takes the raw
            # receiver order (AETR: roll, pitch, THROTTLE, YAW). Mixing them up would put the yaw command
            # on the throttle. With msp_override_channels_mask = 10 only raw channels 2 (pitch) and
            # 4 (yaw) are taken from us; the others are sent for completeness only.
            rc = list(s["rc"][:16])
            raw = [rc[0], self.us[0], rc[3], self.us[1]] + rc[4:]
            payload = struct.pack(f"<{len(raw)}H", *raw)
            return msp_frame(200, payload)                       # MSP_SET_RAW_RC
        return None


# ----------------------------------------------------------------------------- display

class Streamer(threading.Thread):
    """Sends the composed picture (video + OSD + AI boxes) as H.264 over RTP/UDP, e.g. to
    Mission Planner / QGroundControl on port 5600. Uses the Pi's hardware encoder through ffmpeg;
    frames are dropped, never queued, if the encoder falls behind."""

    def __init__(self, url, size, fps, kbps, stop):
        super().__init__(daemon=True)
        self.url, (self.w, self.h), self.fps, self.kbps, self.stop = url, size, fps, kbps, stop
        self.frame, self.new = None, threading.Event()

    def push(self, img):
        self.frame = img
        self.new.set()

    def _ffmpeg(self, codec):
        dest = self.url if self.url.startswith("rtp://") else "rtp://" + self.url.split("://", 1)[-1]
        return subprocess.Popen(
            ["ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
             "-s", f"{self.w}x{self.h}", "-r", str(self.fps), "-i", "-", "-pix_fmt", "yuv420p",
             "-c:v", codec, "-b:v", f"{self.kbps}k", "-g", str(int(self.fps)),
             *(["-preset", "ultrafast", "-tune", "zerolatency"] if codec == "libx264" else []),
             "-f", "rtp", "-payload_type", "96", dest],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)

    @staticmethod
    def mem_free_mb():
        try:
            for ln in open("/proc/meminfo"):
                if ln.startswith("MemAvailable:"):
                    return int(ln.split()[1]) // 1024
        except OSError:
            pass
        return 10 ** 6

    def run(self):
        codecs = ["h264_v4l2m2m", "libx264"]
        # a 512 MB Zero that already streams the camera can run out of RAM and hang (seen on a real
        # drone): never start the encoder short of memory, and stop it if memory runs low
        if self.mem_free_mb() < 150:
            print(f"stream: OFF, only {self.mem_free_mb()} MB RAM free (need 150)", flush=True)
            return
        while not self.stop.is_set():
            proc = self._ffmpeg(codecs[0])
            print(f"stream: {self.url} ({codecs[0]}, {self.kbps} kbit/s)", flush=True)
            t0 = time.monotonic()
            try:
                while not self.stop.is_set() and proc.poll() is None:
                    if not self.new.wait(1.0):
                        continue
                    self.new.clear()
                    img = self.frame
                    if img.shape[1] != self.w or img.shape[0] != self.h:
                        img = cv2.resize(img, (self.w, self.h))
                    proc.stdin.write(img.tobytes())
                    if self.mem_free_mb() < 60:
                        print("stream: stopped, RAM below 60 MB", flush=True)
                        proc.kill()
                        return
            except (BrokenPipeError, OSError):
                pass
            proc.kill()
            if time.monotonic() - t0 < 5 and len(codecs) > 1:   # died at once: no hardware encoder here
                codecs.pop(0)
            time.sleep(2)


class Recorder:
    """DVR: writes the OSD picture to rec/YYYYmmdd-HHMMSS.avi (MJPEG: cheap on the CPU, any player)."""

    def __init__(self, folder, fps, min_free_mb=300):
        self.folder, self.fps, self.min_free_mb = Path(folder), fps, min_free_mb
        self.writer, self.file, self.t0 = None, None, 0.0

    @property
    def on(self):
        return self.writer is not None

    def start(self):
        if self.writer:
            return
        self.folder.mkdir(exist_ok=True)
        import shutil
        if shutil.disk_usage(self.folder).free < self.min_free_mb * 2 ** 20:
            print("rec: disk almost full, not recording", flush=True)
            return
        self.file = self.folder / time.strftime("%Y%m%d-%H%M%S.avi")
        self.want = True
        self.t0 = time.monotonic()

    def stop(self):
        self.want = False
        if self.writer:
            self.writer.release()
            print(f"rec: saved {self.file}", flush=True)
        self.writer = None

    def push(self, img):
        if not getattr(self, "want", False):
            return
        if self.writer is None:
            h, w = img.shape[:2]
            self.writer = cv2.VideoWriter(str(self.file), cv2.VideoWriter_fourcc(*"MJPG"), self.fps, (w, h))
        self.writer.write(img)
        self.n = getattr(self, "n", 0) + 1
        if self.n % 200 == 0:                    # SD card filling up: stop before the system suffers
            import shutil
            if shutil.disk_usage(self.folder).free < self.min_free_mb * 2 ** 20 // 2:
                print("rec: disk almost full, stopped", flush=True)
                self.stop()

    def listing(self):
        if not self.folder.exists():
            return []
        files = sorted(self.folder.glob("*.avi"), reverse=True)[:20]
        return [{"name": p.name, "mb": round(p.stat().st_size / 2 ** 20, 1)} for p in files]


class NullOut:
    """No local display: picture only on the web page (--fb none), paced like a real output."""

    def show(self, img):
        pass


class ShotOut:
    """Saves one composed frame to a PNG after `at` seconds, then stops the program."""

    def __init__(self, path, at):
        self.path, self.t = path, time.monotonic() + at

    def show(self, img):
        if time.monotonic() >= self.t:
            cv2.imwrite(self.path, img)
            print(f"saved {self.path}", flush=True)
            raise KeyboardInterrupt


class Framebuffer:
    def __init__(self, dev):
        name = Path(dev).name
        sysd = Path("/sys/class/graphics", name)
        self.w, self.h = map(int, (sysd / "virtual_size").read_text().strip().split(","))
        self.bpp = int((sysd / "bits_per_pixel").read_text().strip())
        stride_f = sysd / "stride"
        self.stride = int(stride_f.read_text()) if stride_f.exists() else self.w * self.bpp // 8
        self.mm = np.memmap(dev, dtype=np.uint8, mode="r+", shape=(self.h, self.stride))
        print(f"display: {dev} {self.w}x{self.h} {self.bpp}bpp", flush=True)

    def show(self, img):
        if img.shape[1] != self.w or img.shape[0] != self.h:
            img = cv2.resize(img, (self.w, self.h))
        if self.bpp == 16:
            px = cv2.cvtColor(img, cv2.COLOR_BGR2BGR565)
        elif self.bpp == 32:
            px = cv2.cvtColor(img, cv2.COLOR_BGR2BGRA)
        else:
            px = img
        row = px.reshape(self.h, -1)
        self.mm[:, :row.shape[1]] = row


class WindowOut:
    """Desktop/debug output instead of the framebuffer."""

    def show(self, img):
        cv2.imshow("fpv-osd", img)
        cv2.waitKey(1)


# ----------------------------------------------------------------------------- OSD drawing

WHITE, GREEN, RED, YEL, CYAN = (255, 255, 255), (0, 255, 0), (0, 0, 255), (0, 220, 255), (255, 255, 0)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def text(img, s, x, y, scale=0.6, color=WHITE, align="l"):
    (tw, th), _ = cv2.getTextSize(s, FONT, scale, 2)
    if align == "r":
        x -= tw
    elif align == "c":
        x -= tw // 2
    cv2.putText(img, s, (x, y), FONT, scale, (0, 0, 0), 4, cv2.LINE_AA)   # outline for analog video
    cv2.putText(img, s, (x, y), FONT, scale, color, 2, cv2.LINE_AA)


def line(img, p1, p2, color=WHITE, th=2):
    cv2.line(img, p1, p2, (0, 0, 0), th + 2, cv2.LINE_AA)
    cv2.line(img, p1, p2, color, th, cv2.LINE_AA)


def haversine(a, b):
    la1, lo1, la2, lo2 = map(math.radians, (*a, *b))
    h = math.sin((la2 - la1) / 2) ** 2 + math.cos(la1) * math.cos(la2) * math.sin((lo2 - lo1) / 2) ** 2
    return 2 * 6371000 * math.asin(math.sqrt(h))


def bearing(a, b):
    la1, lo1, la2, lo2 = map(math.radians, (*a, *b))
    y = math.sin(lo2 - lo1) * math.cos(la2)
    x = math.cos(la1) * math.sin(la2) - math.sin(la1) * math.cos(la2) * math.cos(lo2 - lo1)
    return math.degrees(math.atan2(y, x)) % 360


def fmt(v, f, unit="", none="--"):
    return none if v is None else f.format(v) + unit


def draw_horizon(img, roll, pitch):
    h, w = img.shape[:2]
    cx, cy = w // 2, h // 2
    ppd = h / 60.0                         # pixels per degree of pitch
    r = math.radians(-roll)                # horizon turns opposite to the aircraft
    dx, dy = math.cos(r), math.sin(r)
    oy = pitch * ppd                       # nose up -> horizon goes down
    for deg in (-20, -10, 0, 10, 20):
        off = oy - deg * ppd
        mx, my = cx - off * dy, cy + off * dx
        half = 110 if deg == 0 else 45
        gap = 40 if deg == 0 else 0
        for sgn in (-1, 1):
            a = (int(mx + sgn * gap * dx), int(my + sgn * gap * dy))
            b = (int(mx + sgn * half * dx), int(my + sgn * half * dy))
            if 0 <= a[1] < h and 0 <= b[1] < h:
                line(img, a, b, WHITE if deg == 0 else (200, 200, 200), 2 if deg == 0 else 1)
        if deg and 20 < my < h - 20:
            text(img, f"{deg}", int(mx + 52 * dx), int(my + 52 * dy + 5), 0.4)
    # aircraft symbol
    line(img, (cx - 30, cy), (cx - 10, cy), YEL, 2)
    line(img, (cx + 10, cy), (cx + 30, cy), YEL, 2)
    line(img, (cx, cy - 6), (cx, cy - 2), YEL, 2)


def draw_heading_tape(img, hdg):
    w = img.shape[1]
    cx, y = w // 2, 40
    text(img, f"{int(hdg) % 360:03d}", cx, y, 0.7, WHITE, "c")
    start = int((hdg - 45) // 5 * 5)
    for a in range(start, start + 95, 5):
        x = int(cx + (a - hdg) * 4)
        if abs(x - cx) < 30:
            continue
        line(img, (x, y + 8), (x, y + (14 if a % 30 == 0 else 11)), WHITE, 1)
        lbl = {0: "N", 90: "E", 180: "S", 270: "W"}.get(a % 360)
        if lbl:
            text(img, lbl, x, y, 0.6, YEL, "c")
        elif a % 30 == 0:
            text(img, str((a % 360) // 10), x, y, 0.45, WHITE, "c")
    line(img, (cx, y + 6), (cx, y + 14), YEL, 2)


def draw_dets(img, dets, tgt=None):
    h, w = img.shape[:2]
    cx, cy = w // 2, h // 2
    px = lambda b: (int(b[0] * w), int(b[1] * h), int(b[2] * w), int(b[3] * h))
    for name, p, box in dets:
        X1, Y1, X2, Y2 = px(box)
        col = RED if name == "person" else CYAN
        # corner brackets: readable on analog video, cheaper than full boxes
        L = max(6, min(X2 - X1, Y2 - Y1) // 4)
        for (qx, qy, sx, sy) in ((X1, Y1, 1, 1), (X2, Y1, -1, 1), (X1, Y2, 1, -1), (X2, Y2, -1, -1)):
            line(img, (qx, qy), (qx + sx * L, qy), col, 2)
            line(img, (qx, qy), (qx, qy + sy * L), col, 2)
        text(img, f"{name} {int(p * 100)}", X1, max(14, Y1 - 6), 0.45, col)
    if tgt is None:
        return
    if tgt.state == "select" and tgt.cand:
        X1, Y1, X2, Y2 = px(tgt.cand[2])
        cv2.rectangle(img, (X1 - 3, Y1 - 3), (X2 + 3, Y2 + 3), YEL, 2, cv2.LINE_AA)
        text(img, "SEL", (X1 + X2) // 2, Y2 + 20, 0.55, YEL, "c")
    elif tgt.state in ("lock", "lost") and tgt.locked:
        name, box = tgt.locked
        now = time.monotonic()
        hidden = now - tgt.seen > 0.45
        if hidden:                                       # dashed box where the motion model expects it
            P1, Q1, P2, Q2 = px(tgt.predicted(now))
            for i in range(P1, P2, 12):
                line(img, (i, Q1), (min(i + 6, P2), Q1), YEL, 1)
                line(img, (i, Q2), (min(i + 6, P2), Q2), YEL, 1)
            for j in range(Q1, Q2, 12):
                line(img, (P1, j), (P1, min(j + 6, Q2)), YEL, 1)
                line(img, (P2, j), (P2, min(j + 6, Q2)), YEL, 1)
            text(img, "PREDICT", (P1 + P2) // 2, Q1 - 6, 0.45, YEL, "c")
        X1, Y1, X2, Y2 = px(box)
        col = RED if tgt.state == "lock" and not hidden else YEL
        # lock reticle: corner brackets that "breathe", centre cross, line from the screen centre
        g = 4 + int(3 * (1 + math.sin(now * 6)))
        L = max(8, min(X2 - X1, Y2 - Y1) // 3)
        for (qx, qy, sx, sy) in ((X1 - g, Y1 - g, 1, 1), (X2 + g, Y1 - g, -1, 1),
                                 (X1 - g, Y2 + g, 1, -1), (X2 + g, Y2 + g, -1, -1)):
            line(img, (qx, qy), (qx + sx * L, qy), col, 3)
            line(img, (qx, qy), (qx, qy + sy * L), col, 3)
        tx, ty = (X1 + X2) // 2, (Y1 + Y2) // 2
        line(img, (tx - 7, ty), (tx + 7, ty), col, 2)
        line(img, (tx, ty - 7), (tx, ty + 7), col, 2)
        line(img, (cx, cy), (tx, ty), col, 1)
        label = f"LOCK {name}" if tgt.state == "lock" else "LOST"
        text(img, label, (X1 + X2) // 2, Y2 + 22, 0.6, col, "c")
    if tgt.state != "off":
        off = tgt.offset()
        st = {"select": "SELECT", "lock": "LOCK", "lost": "LOST", "none": "NO TARGET"}[tgt.state]
        info = f"{st}  dx {off[0]:+.2f} dy {off[1]:+.2f}" if off else st
        text(img, info, w // 2, 90, 0.55, RED if tgt.state == "lock" else YEL, "c")


def compose(base, tm, dets, ai_fps, video_ok, cfg, tgt=None, fol=None):
    img = base
    h, w = img.shape[:2]
    s = tm.snapshot()
    now = time.monotonic()
    live = s["last"] and now - s["last"] < 3

    if dets or (tgt and tgt.state != "off"):
        draw_dets(img, dets, tgt)
    if live and s["roll"] is not None and cfg.horizon:
        draw_horizon(img, s["roll"], s["pitch"] or 0)
    else:
        cx, cy = w // 2, h // 2
        line(img, (cx - 12, cy), (cx + 12, cy), WHITE, 1)
        line(img, (cx, cy - 12), (cx, cy + 12), WHITE, 1)
    hdg = s["heading"] if s["heading"] is not None else s["yaw"]
    if live and hdg is not None:
        draw_heading_tape(img, hdg)

    m = 22   # margin (keeps text inside the TV safe area)
    # top-left: mode / armed / timer
    if live:
        arm = "ARMED" if s["armed"] else "DISARMED"
        text(img, arm, m, 34, 0.6, RED if s["armed"] else GREEN)
        text(img, s["mode"] or "", m, 60, 0.6, WHITE)
        if s["armed_at"]:
            t = int(now - s["armed_at"])
            text(img, f"{t // 60:02d}:{t % 60:02d}", m, 86, 0.6)
    else:
        text(img, "NO TELEMETRY", m, 34, 0.6, YEL)
    # top-right: link + AI
    text(img, f"RSSI {fmt(s['rssi'], '{:.0f}', '%')}", w - m, 34, 0.6, WHITE, "r")
    text(img, f"AI {ai_fps:.1f}fps {len(dets)}", w - m, 60, 0.5, CYAN, "r")
    if s["proto"]:
        text(img, s["proto"], w - m, 84, 0.45, (180, 180, 180), "r")
    # left: speed, right: altitude
    text(img, f"{fmt(s['gspeed'] * 3.6 if s['gspeed'] is not None else None, '{:.0f}')} KMH", m, h // 2 + 6, 0.7)
    text(img, f"{fmt(s['alt'], '{:.1f}')} M", w - m, h // 2 + 6, 0.7, WHITE, "r")
    if s["climb"] is not None:
        text(img, f"{s['climb']:+.1f} M/S", w - m, h // 2 + 32, 0.5, WHITE, "r")
    # bottom-left: battery
    vcol = WHITE
    cells = cfg.cells or (math.ceil(s["volt"] / 4.35) if s["volt"] and s["volt"] > 2.5 else 0)
    if s["volt"] is not None and cells:
        per = s["volt"] / cells
        vcol = RED if per < 3.4 else (YEL if per < 3.6 else WHITE)
    text(img, f"{fmt(s['volt'], '{:.1f}', 'V')}  {fmt(s['curr'], '{:.1f}', 'A')}", m, h - 52, 0.7, vcol)
    extra = []
    if s["batt_pct"] is not None:
        extra.append(f"{s['batt_pct']}%")
    if s["mah"] is not None:
        extra.append(f"{s['mah']}mAh")
    if extra:
        text(img, "  ".join(extra), m, h - 26, 0.55)
    # bottom-right: GPS + home
    sats = fmt(s["sats"], "{}")
    text(img, f"SAT {sats}", w - m, h - 52, 0.6, GREEN if (s["fix"] or 0) >= 3 else YEL, "r")
    if s["home"] and s["lat"] is not None:
        dist = haversine(s["home"], (s["lat"], s["lon"]))
        brg = bearing((s["lat"], s["lon"]), s["home"])
        rel = (brg - (hdg or 0)) % 360
        text(img, f"H {dist:.0f}M", w - m - 40, h - 26, 0.6, WHITE, "r")
        ax, ay = w - m - 18, h - 32
        r = math.radians(rel)
        line(img, (ax, ay), (int(ax + 14 * math.sin(r)), int(ay - 14 * math.cos(r))), YEL, 2)
        cv2.circle(img, (ax, ay), 3, YEL, -1)
    # message from FC
    if s["msg"] and now - s["msg_t"] < 6:
        text(img, s["msg"][:40], w // 2, h - 90, 0.55, YEL, "c")
    if fol and fol.state != "off":
        if fol.state == "follow":
            lbl, col = f"FOLLOW  yaw {fol.yaw:+.2f}  fwd {fol.fwd:+.2f}", GREEN
        else:
            lbl, col = f"FOLLOW HOLD: {fol.why}", YEL
        text(img, lbl, w // 2, 116, 0.6, col, "c")
        if fol.state == "follow":       # arrow = where the drone is being steered
            cx, cy = w // 2, h // 2
            tip = (int(cx + fol.yaw * 60), int(cy - fol.fwd * 60))
            cv2.arrowedLine(img, (cx, cy), tip, GREEN, 3, cv2.LINE_AA, tipLength=0.3)
    if not video_ok:
        text(img, "NO VIDEO", w // 2, h // 2 + 60, 0.9, RED, "c")
    return img


# ----------------------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--video", default="auto",
                    help="auto | csi | /dev/videoN | rtsp://... | file.mp4 (auto: USB device, else CSI camera)")
    ap.add_argument("--model", default=str(HERE / "yolo26n-320-int8.onnx"))
    ap.add_argument("--conf", type=float, default=0.4, help="detection confidence threshold 0..1")
    ap.add_argument("--classes", default="person,car,truck,bus,motorcycle,bicycle",
                    help="comma list of classes to show, empty = all")
    ap.add_argument("--threads", type=int, default=3, help="CPU threads for the AI (Zero 2 W has 4)")
    ap.add_argument("--std", choices=["pal", "ntsc", "auto"], default="pal",
                    help="TV standard of the grabber input (output size is --size)")
    ap.add_argument("--uart", default="/dev/serial0", help="FC serial port, socket://host:port (SITL) or udp://127.0.0.1:14560 (MAVLink bridge)")
    ap.add_argument("--baud", type=int, default=0, help="0 = try common rates")
    ap.add_argument("--proto", choices=["auto", "mavlink", "msp"], default="auto")
    ap.add_argument("--fb", default="/dev/fb0", help="framebuffer, 'window' for a desktop window, or 'none' (web page only)")
    ap.add_argument("--size", default="720x576", help="OSD canvas size (PAL 720x576, NTSC 720x480)")
    ap.add_argument("--fps", type=float, default=25, help="OSD frame rate")
    ap.add_argument("--cells", type=int, default=0, help="battery cells for voltage warning colour (0 = off)")
    ap.add_argument("--no-horizon", dest="horizon", action="store_false", help="show the artificial horizon")
    ap.add_argument("--no-ai", action="store_true", help="turn the AI detection off (OSD only)")
    ap.add_argument("--demo", action="store_true", help="fake video/telemetry/targets, no hardware needed")
    ap.add_argument("--shot", help="save one OSD frame to this PNG after --shot-at seconds and exit")
    ap.add_argument("--shot-at", type=float, default=3.0)
    ap.add_argument("--follow", choices=["off", "yaw", "full"], default="off",
                    help="auto-follow the locked target: yaw = only turn to it, full = turn + keep distance")
    ap.add_argument("--follow-ch", type=int, default=9, help="RC channel of the FOLLOW switch (same switch as "
                    "MSP OVERRIDE / GUIDED mode on the FC); 0 = FOLLOW button on the web page")
    ap.add_argument("--follow-speed", type=float, default=2.0, help="ArduPilot: max forward/back speed, m/s")
    ap.add_argument("--follow-yaw", type=float, default=30, help="ArduPilot: max yaw rate, deg/s")
    ap.add_argument("--follow-pitch", type=int, default=150,
                    help="Betaflight: max forward pitch stick, us from centre (150 = ~30%% stick)")
    ap.add_argument("--lock-ch", type=int, default=7, help="RC channel of the 3-pos target lock switch (0 = none: lock by tapping the web page)")
    ap.add_argument("--sel-ch", type=int, default=8, help="RC channel of the target selector pot (0 = nearest to centre)")
    ap.add_argument("--stream", default="", help="send the OSD picture as H.264 RTP, e.g. udp://192.168.137.1:5600 "
                    "(Mission Planner / QGC video); empty = off")
    ap.add_argument("--stream-kbps", type=int, default=1200, help="stream bitrate, kbit/s")
    ap.add_argument("--web", type=int, default=8080, help="settings web page port (0 = off)")
    from web_ui import WebUI, load_config
    ap.set_defaults(**load_config())          # config.json from the web page; command-line options win
    a = ap.parse_args()

    W, H = map(int, a.size.lower().split("x"))
    stop = threading.Event()
    tm = Telemetry()
    if a.demo:
        grab = det = Demo(tm, stop, (W, H))
        grab.start()
    else:
        threading.Thread(target=telemetry_thread, args=(a.uart, a.baud, a.proto, tm, stop), daemon=True).start()
        grab = Grabber(a.video, stop, a.std)
        grab.start()
        det = None
        if not a.no_ai:
            classes = {c for c in a.classes.split(",") if c}
            det = Detector(a.model, a.conf, classes, a.threads, grab, stop)
            det.start()

    out = None
    while out is None:
        if a.shot:
            out = ShotOut(a.shot, a.shot_at)
        elif a.fb == "none":
            out = NullOut()
        elif a.fb == "window":
            out = WindowOut()
        elif os.path.exists(a.fb):
            out = Framebuffer(a.fb)
        else:
            print(f"waiting for {a.fb}", flush=True)
            time.sleep(2)

    streamer = None
    if a.stream:
        streamer = Streamer(a.stream, (W, H), a.fps, a.stream_kbps, stop)
        streamer.start()
    rec = Recorder(HERE / "rec", a.fps)
    tgt = Targeter(a.lock_ch, a.sel_ch)       # lock_ch 0: no switch, lock from the web page only
    fol = Follower(a.follow, a.follow_ch, a.follow_speed, a.follow_yaw, a.follow_pitch) if tgt and a.follow != "off" else None
    web = None
    if a.web:
        def state():
            s = tm.snapshot()
            live = s["last"] and time.monotonic() - s["last"] < 3
            ch = lambda n: (s["rc"][n - 1] if s["rc"] and n and len(s["rc"]) >= n else None)
            return {
                "video": f"{getattr(grab, 'kind', None) or 'DEMO'} ok" if grab.ok else "no video",
                "ai": f"{det.get()[1]:.1f} fps" if det else "off",
                "link": s["proto"] if live else "no telemetry",
                "armed": "ARMED" if s["armed"] else "disarmed", "mode": s["mode"],
                "batt": f"{s['volt']:.1f} V" if s["volt"] else None,
                "rssi": f"{s['rssi']}%" if s["rssi"] is not None else None,
                "gps": f"{s['sats']} sats" if s["sats"] is not None else None,
                "target": (f"{tgt.state} {tgt.locked[0]}" if tgt.locked and tgt.state in ("lock", "lost")
                           else tgt.state) + (" (web)" if tgt.web else ""),
                "follow_web": bool(fol and not a.follow_ch), "follow_mode": a.follow,
                "follow": (f"{fol.state} {fol.why}" if fol else "off"),
                "lock_sw": ch(a.lock_ch), "follow_sw": ch(a.follow_ch),
                # raw numbers for the cockpit gauges
                "n": {"alt": s["alt"], "spd": s["gspeed"], "hdg": s["heading"] if s["heading"] is not None else s["yaw"],
                      "climb": s["climb"], "volt": s["volt"], "rssi": s["rssi"], "sats": s["sats"],
                      "roll": s["roll"], "pitch": s["pitch"], "armed": bool(s["armed"]), "live": bool(live),
                      "tstate": tgt.state, "fstate": fol.state if fol else "off",
                      "rec": rec.on, "rec_s": int(time.monotonic() - rec.t0) if rec.on else 0}}

        def sources():
            src = ["auto", "csi"] + usb_video_devices()
            return src + ["rtsp://192.168.1.10:554/stream"]
        actions = {"pick": tgt.pick, "release": tgt.release,
                   "rec": lambda on: rec.start() if on else rec.stop(), "recordings": rec.listing,
                   "rec_dir": rec.folder,
                   "follow": (fol.web_follow if fol and not a.follow_ch else None)}
        web = WebUI(a.web, ap, a, state, sources, actions)
        web.start()
        print(f"web: http://<this-address>:{a.web}", flush=True)
    blank = np.full((H, W, 3), 40, np.uint8)
    period = 1 / a.fps
    nxt = time.monotonic()
    try:
        while True:
            frame, _ = grab.latest()
            ok = grab.ok and frame is not None
            base = cv2.resize(frame, (W, H)) if ok else blank.copy()
            dets, afps, seq = det.get() if det else ([], 0.0, 0)
            dets = dets if ok else []
            if tgt:
                tgt.update(tm.snapshot()["rc"], dets, seq)
                if ok:
                    tgt.track(base, getattr(det, "dframe", None), seq)
            if fol:
                cmd = fol.update(tm, tgt, seq, ok)
                if cmd:
                    with tm.lock:
                        tm.cmd, tm.cmd_t = cmd, time.monotonic()
            img = compose(base, tm, dets, afps, ok, a, tgt, fol)
            if web:
                web.set_frame(img)
            if streamer:
                streamer.push(img)
            rec.push(img)
            out.show(img)
            nxt += period
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        rec.stop()
        stop.set()


if __name__ == "__main__":
    main()
