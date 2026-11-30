#!/usr/bin/env python3
"""
E-Cube 3D viewer: a 1U CubeSat that moves exactly like the real board.

Reads the CSV stream from the E-Cube firmware:
    t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,pres,temp,alt,hum,state   (missing sensors = nan)
The field list is taken from the firmware's "# fields ..." line, so older firmware
(13 or 14 columns) keeps working. state = parachute mission state (see MISSION_STATES).
and estimates attitude with the best filter the available sensors allow:
    gyro + accel + magnetometer -> Mahony MARG   (absolute heading from the compass)
    gyro + accel                -> Mahony IMU    (yaw drifts slowly; press z to zero it)
    accel (+ magnetometer)      -> tilt + compass, smoothed (no gyro on the board)

Usage:
    python ecube_viewer.py --demo                       # no hardware, synthetic tumbling cube
    python ecube_viewer.py --port /dev/ttyUSB0          # live
    python ecube_viewer.py --port COM5 --mag-map -y,x,z # if the compass axes differ from the IMU

Keys:  m  start/stop magnetometer calibration (rotate the cube through ALL orientations)
       z  zero the yaw       space  start/stop CSV recording       q  quit
"""
import argparse
import csv
import json
import math
import os
import sys
import textwrap
import threading
import time
from collections import deque
from datetime import datetime

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

FIELDS = "t_ms,ax,ay,az,gx,gy,gz,mx,my,mz,pres,temp,alt,hum,state"
# Layouts recognised by column count before a "# fields" line has been seen.
KNOWN_LAYOUTS = {
    15: FIELDS.split(","),
    14: FIELDS.split(",")[:14],   # firmware 1.1 (no mission state)
    13: FIELDS.split(",")[:13],   # firmware 1.0 (no humidity)
}
MISSION_STATES = ["SAFE", "ARMED", "LIFTED", "DEPLOYED", "LANDED"]


# ------------------------------------------------------------------- math
def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def quat_to_matrix(q):
    """Body -> world rotation. World: X = magnetic north, Y = west, Z = up."""
    q0, q1, q2, q3 = q
    return np.array([
        [1 - 2 * (q2 * q2 + q3 * q3), 2 * (q1 * q2 - q0 * q3), 2 * (q1 * q3 + q0 * q2)],
        [2 * (q1 * q2 + q0 * q3), 1 - 2 * (q1 * q1 + q3 * q3), 2 * (q2 * q3 - q0 * q1)],
        [2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), 1 - 2 * (q1 * q1 + q2 * q2)]])


def matrix_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def euler_deg(q):
    q0, q1, q2, q3 = q
    roll = math.atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q0 * q2 - q3 * q1))))
    yaw = math.atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def axis_map(spec):
    """'-y,x,z' -> 3x3 matrix: new_x = -old_y, new_y = old_x, new_z = old_z"""
    toks = [t.strip().lower() for t in spec.split(",")]
    if len(toks) != 3:
        raise ValueError(f"bad axis map '{spec}'")
    M = np.zeros((3, 3))
    for i, t in enumerate(toks):
        sign = -1.0 if t.startswith("-") else 1.0
        ax = t.lstrip("+-")
        if ax not in ("x", "y", "z"):
            raise ValueError(f"bad axis '{t}' in '{spec}'")
        M[i, "xyz".index(ax)] = sign
    return M


# --------------------------------------------------------------- attitude
class Attitude:
    def __init__(self, kp=2.0, kp_init=20.0, init_s=2.0, use_mag=True):
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.kp, self.kp_init, self.init_s = kp, kp_init, init_s
        self.use_mag = use_mag
        self.t = 0.0
        self.mode = "waiting"
        self.lock = threading.Lock()

    def update(self, a, g_dps, m, dt):
        """a in g, g_dps in deg/s, m in uT (any may be NaN)."""
        has_g = bool(np.all(np.isfinite(g_dps)))
        has_a = bool(np.all(np.isfinite(a))) and 0.7 < np.linalg.norm(a) < 1.3
        has_m = self.use_mag and m is not None and bool(np.all(np.isfinite(m))) and np.linalg.norm(m) > 1e-3
        with self.lock:
            self.t += dt
            if has_g:
                self.mode = "Mahony MARG (gyro+accel+mag)" if has_m else "Mahony IMU (gyro+accel)"
                self._mahony(a if has_a else None, g_dps, m if has_m else None, dt)
            elif bool(np.all(np.isfinite(a))):
                self.mode = "tilt + compass (no gyro)"
                self._static(a, m if has_m else None, dt)

    def _mahony(self, a, g_dps, m, dt):
        q0, q1, q2, q3 = self.q
        gx, gy, gz = np.radians(g_dps)
        ex = ey = ez = 0.0
        if a is not None:
            ax, ay, az = a / np.linalg.norm(a)
            vx = 2 * (q1 * q3 - q0 * q2)
            vy = 2 * (q0 * q1 + q2 * q3)
            vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3
            ex += ay * vz - az * vy
            ey += az * vx - ax * vz
            ez += ax * vy - ay * vx
        if m is not None:
            mx, my, mz = m / np.linalg.norm(m)
            hx = 2 * (mx * (0.5 - q2 * q2 - q3 * q3) + my * (q1 * q2 - q0 * q3) + mz * (q1 * q3 + q0 * q2))
            hy = 2 * (mx * (q1 * q2 + q0 * q3) + my * (0.5 - q1 * q1 - q3 * q3) + mz * (q2 * q3 - q0 * q1))
            bx = math.hypot(hx, hy)
            bz = 2 * (mx * (q1 * q3 - q0 * q2) + my * (q2 * q3 + q0 * q1) + mz * (0.5 - q1 * q1 - q2 * q2))
            wx = 2 * (bx * (0.5 - q2 * q2 - q3 * q3) + bz * (q1 * q3 - q0 * q2))
            wy = 2 * (bx * (q1 * q2 - q0 * q3) + bz * (q0 * q1 + q2 * q3))
            wz = 2 * (bx * (q0 * q2 + q1 * q3) + bz * (0.5 - q1 * q1 - q2 * q2))
            ex += my * wz - mz * wy
            ey += mz * wx - mx * wz
            ez += mx * wy - my * wx
        kp = self.kp_init if self.t < self.init_s else self.kp
        gx += kp * ex
        gy += kp * ey
        gz += kp * ez
        dq = 0.5 * np.array([-q1 * gx - q2 * gy - q3 * gz,
                             q0 * gx + q2 * gz - q3 * gy,
                             q0 * gy - q1 * gz + q3 * gx,
                             q0 * gz + q1 * gy - q2 * gx])
        q = self.q + dq * dt
        self.q = q / np.linalg.norm(q)

    def _static(self, a, m, dt):
        na = np.linalg.norm(a)
        if na < 0.3:
            return
        up = a / na
        north = None
        if m is not None:
            mh = m - np.dot(m, up) * up
            if np.linalg.norm(mh) > 1e-6:
                north = mh / np.linalg.norm(mh)
        if north is None:  # no compass: heading is arbitrary, tie it to the body X axis
            for ref in (np.array([1.0, 0, 0]), np.array([0, 1.0, 0])):
                mh = ref - np.dot(ref, up) * up
                if np.linalg.norm(mh) > 1e-6:
                    north = mh / np.linalg.norm(mh)
                    break
        west = np.cross(up, north)
        qt = matrix_to_quat(np.vstack([north, west, up]))
        if np.dot(qt, self.q) < 0:
            qt = -qt
        alpha = 1.0 - math.exp(-dt / 0.15)
        q = (1 - alpha) * self.q + alpha * qt
        self.q = q / np.linalg.norm(q)

    def snapshot(self):
        with self.lock:
            return self.q.copy()

    def zero_yaw(self):
        with self.lock:
            yaw = euler_deg(self.q)[2]
            h = -math.radians(yaw) / 2
            q = qmul(np.array([math.cos(h), 0, 0, math.sin(h)]), self.q)
            self.q = q / np.linalg.norm(q)


# -------------------------------------------------------- mag calibration
def fit_axis_ellipsoid(pts):
    """Least-squares axis-aligned ellipsoid  A x^2 + B y^2 + C z^2 + D x + E y + F z + G = 0.

    Returns (center, radii) or None if the fit is degenerate. Uses every sample, so it
    does not need the cube to hit the exact field extremes the way a min/max sweep does.
    """
    pts = np.asarray(pts, float)
    if len(pts) < 50:
        return None
    x, y, z = pts.T
    D = np.column_stack([x * x, y * y, z * z, x, y, z, np.ones_like(x)])
    col = np.maximum(np.abs(D).max(axis=0), 1e-12)   # column scaling for conditioning
    _, _, vt = np.linalg.svd(D / col, full_matrices=False)
    v = vt[-1] / col                                 # null-space vector, back in sensor units
    A, B, C, Dx, Ey, Fz, G = v
    if A < 0:
        A, B, C, Dx, Ey, Fz, G = -v
    if min(A, B, C) <= 0:
        return None
    center = np.array([-Dx / (2 * A), -Ey / (2 * B), -Fz / (2 * C)])
    k = A * center[0] ** 2 + B * center[1] ** 2 + C * center[2] ** 2 - G
    r2 = k / np.array([A, B, C])
    if np.any(r2 <= 0) or not np.all(np.isfinite(r2)):
        return None
    return center, np.sqrt(r2)


class MagCal:
    """Hard-iron offset + soft-iron axis scale (axis-aligned ellipsoid fit, min/max fallback).

    Saved to JSON together with the axis map it was made for.
    """

    MAX_SAMPLES = 30000   # 5 min at 100 Hz

    def __init__(self, path, map_spec):
        self.path, self.map_spec = path, map_spec
        self.offset = np.zeros(3)
        self.scale = np.ones(3)
        self.calibrated = False
        self.collecting = False
        self.message = "mag not calibrated (press m)"
        self.mn = np.full(3, np.inf)
        self.mx = np.full(3, -np.inf)
        self.samples = deque(maxlen=self.MAX_SAMPLES)
        self.method = None
        self._load()

    def _load(self):
        try:
            with open(self.path) as f:
                d = json.load(f)
            if d.get("map") == self.map_spec:
                self.offset = np.array(d["offset"])
                self.scale = np.array(d["scale"])
                self.calibrated = True
                self.message = f"mag calibration loaded ({self.path})"
        except (OSError, ValueError, KeyError):
            pass

    def start(self):
        self.collecting = True
        self.mn = np.full(3, np.inf)
        self.mx = np.full(3, -np.inf)
        self.samples.clear()
        self.message = "CALIBRATING: rotate the cube through all orientations, press m again"

    def feed(self, m):
        if np.all(np.isfinite(m)):
            self.mn = np.minimum(self.mn, m)
            self.mx = np.maximum(self.mx, m)
            self.samples.append(np.array(m, float))

    def finish(self):
        self.collecting = False
        span = self.mx - self.mn
        if not np.all(np.isfinite(span)) or np.any(span < 20.0):
            self.message = "calibration failed: rotate through ALL orientations (each axis needs >20 uT range)"
            return False
        fit = fit_axis_ellipsoid(self.samples)
        if fit is not None and np.all(fit[1] < 2 * span) and np.all(fit[1] > span / 4):
            self.offset, r = fit
            self.method = "ellipsoid fit"
        else:  # degenerate fit: fall back to the min/max box
            self.offset, r = (self.mx + self.mn) / 2, span / 2
            self.method = "min/max"
        self.scale = r.mean() / r
        self.calibrated = True
        with open(self.path, "w") as f:
            json.dump({"map": self.map_spec, "offset": self.offset.tolist(),
                       "scale": self.scale.tolist(), "method": self.method}, f, indent=1)
        self.message = f"calibrated ({self.method}), saved to {self.path}"
        return True

    def toggle(self):
        self.finish() if self.collecting else self.start()

    def apply(self, m):
        return (m - self.offset) * self.scale


# ------------------------------------------------------------ processing
class Processor:
    def __init__(self, args):
        self.att = Attitude(kp=args.kp, use_mag=not args.no_mag)
        self.magcal = MagCal(args.mag_cal, args.mag_map)
        self.imu_map = axis_map(args.imu_map)
        self.mag_map = axis_map(args.mag_map)
        self.lock = threading.Lock()
        self.tel = {"pres": np.nan, "temp": np.nan, "alt": np.nan, "hum": np.nan, "state": np.nan,
                    "a": np.nan, "m": np.nan}
        self.info = ""
        self.event = ""
        self.status = "starting"
        self.last_ms = None
        self.arrivals = deque(maxlen=200)
        self.rec = None
        self.rec_writer = None
        self.rec_path = None
        self.rec_n = 0
        self.true_q = None  # filled by demo mode (for testing)

    def rate(self):
        if len(self.arrivals) < 2 or time.perf_counter() - self.arrivals[-1] > 1.0:
            return 0.0
        span = self.arrivals[-1] - self.arrivals[0]
        return (len(self.arrivals) - 1) / span if span > 0 else 0.0

    def feed(self, rec):
        ms = rec["t_ms"]
        if self.last_ms is None or ms < self.last_ms:
            self.last_ms = ms
            return
        dt = (ms - self.last_ms) / 1000.0
        self.last_ms = ms
        if not 0 < dt < 0.5:
            return

        v = lambda *k: np.array([rec.get(x, np.nan) for x in k], float)
        a = self.imu_map @ v("ax", "ay", "az")
        g = self.imu_map @ v("gx", "gy", "gz")
        m = v("mx", "my", "mz")
        if np.all(np.isfinite(m)):
            m = self.mag_map @ m
            if self.magcal.collecting:
                self.magcal.feed(m)
            m = self.magcal.apply(m)
        self.att.update(a, g, m, dt)

        q = self.att.snapshot()
        r, p, y = euler_deg(q)
        with self.lock:
            self.tel.update(pres=rec.get("pres", np.nan), temp=rec.get("temp", np.nan),
                            alt=rec.get("alt", np.nan), hum=rec.get("hum", np.nan),
                            state=rec.get("state", np.nan),
                            a=float(np.linalg.norm(a)),
                            m=float(np.linalg.norm(m)) if np.all(np.isfinite(m)) else np.nan)
        self.arrivals.append(time.perf_counter())
        if self.rec_writer:
            self.rec_writer.writerow([f"{rec.get(k, np.nan):.5g}" for k in FIELDS.split(",")]
                                     + [f"{x:.6f}" for x in q] + [f"{r:.2f}", f"{p:.2f}", f"{y:.2f}"])
            self.rec_n += 1

    def toggle_record(self):
        if self.rec:
            self.rec.close()
            print(f"[REC] saved {self.rec_n} samples to {self.rec_path}")
            self.rec = self.rec_writer = None
        else:
            os.makedirs("recordings", exist_ok=True)
            self.rec_path = os.path.join("recordings", datetime.now().strftime("ecube_%Y%m%d_%H%M%S.csv"))
            self.rec = open(self.rec_path, "w", newline="")
            self.rec_writer = csv.writer(self.rec)
            self.rec_writer.writerow(FIELDS.split(",") + ["q0", "q1", "q2", "q3", "roll", "pitch", "yaw"])
            self.rec_n = 0
            print(f"[REC] recording to {self.rec_path}")


# ----------------------------------------------------------------- sources
class LineParser:
    """Turns firmware lines into records.

    '# fields a b c' sets the column names (unless they were forced with --fields),
    '# found ;X;Y;' updates the sensor list, other '#' lines are ignored. Data lines are
    parsed with the current names; before any '# fields' line, the layout is guessed from
    the column count (KNOWN_LAYOUTS).
    """

    def __init__(self, fields=None):
        self.forced = [f.strip() for f in fields.split(",")] if fields else None
        self.names = self.forced
        self.info = None
        self.event = None    # last "# event ..." line from the recovery system

    def parse(self, text):
        text = text.strip()
        if not text:
            return None
        if text.startswith("!"):     # command replies (black-box dumps): see ecube_ctl.py
            return None
        if text.startswith("#"):
            t = text.lstrip("# ").strip()
            if t.startswith("event "):
                self.event = t[len("event "):]
            elif t.startswith("found"):
                self.info = t.replace("found ;", "").replace("found", "").strip(" ;").replace(";", "  ")
            elif t.startswith("fields") and not self.forced:
                names = t.split()[1:]
                if names and names[0] == "t_ms":
                    self.names = names
            return None
        parts = text.split(",")
        names = self.names if self.names and len(self.names) == len(parts) else None
        if names is None and not self.forced:
            names = KNOWN_LAYOUTS.get(len(parts))
        if names is None:
            return None
        try:
            return dict(zip(names, (float(p) for p in parts)))
        except ValueError:
            return None


def serial_reader(proc, port, baud, fields, stop):
    import serial
    parser = LineParser(fields)
    while not stop.is_set():
        try:
            ser = serial.Serial(port, baud, timeout=0.5)
        except (serial.SerialException, OSError) as e:
            proc.status = f"waiting for {port}: {e}"
            stop.wait(1.0)
            continue
        proc.status = f"connected {port}@{baud}"
        proc.last_ms = None
        try:
            while not stop.is_set():
                raw = ser.readline()
                if not raw:
                    continue
                rec = parser.parse(raw.decode("ascii", errors="ignore"))
                if parser.info:
                    proc.info = parser.info
                if parser.event:
                    proc.event = parser.event
                if rec is not None:
                    proc.feed(rec)
        except (serial.SerialException, OSError):
            proc.status = "disconnected, retrying..."
        finally:
            ser.close()


M_EARTH = np.array([20.0, 0.0, -40.0])   # north 20 uT, down 40 uT (world X north, Z up)
HARD_IRON = np.array([8.0, -5.0, 12.0])


def synth_samples(rate=100.0, seed=3, hard_iron=HARD_IRON):
    """Endless synthetic tumbling cube: yields (record, true_quaternion).

    Gravity, earth field plus a hard-iron offset, gyro noise, pressure, humidity.
    Used by --demo and by the tests (deterministic for a given seed).
    """
    rng = np.random.default_rng(seed)
    q = np.array([1.0, 0, 0, 0])
    period, n = 1.0 / rate, 0
    while True:
        t = n * period
        w_dps = np.array([30 * math.sin(0.5 * t), 20 * math.cos(0.35 * t), 25 * math.sin(0.2 * t + 1)])
        w = np.radians(w_dps)
        q = q + 0.5 * qmul(q, np.array([0, *w])) * period
        q /= np.linalg.norm(q)
        R = quat_to_matrix(q)
        a = R.T @ np.array([0, 0, 1.0]) + rng.normal(0, 0.01, 3)
        m = R.T @ M_EARTH + hard_iron + rng.normal(0, 0.3, 3)
        g = w_dps + rng.normal(0, 0.3, 3)
        yield ({"t_ms": t * 1000, "ax": a[0], "ay": a[1], "az": a[2], "gx": g[0], "gy": g[1],
                "gz": g[2], "mx": m[0], "my": m[1], "mz": m[2],
                "pres": 1013.25 - 0.1 * math.sin(0.1 * t), "temp": 25.0 + 0.2 * math.sin(0.05 * t),
                "alt": 0.8 * math.sin(0.1 * t), "hum": 45.0 + 2 * math.sin(0.02 * t), "state": 0}, q.copy())
        n += 1


def demo_source(proc, stop, rate=100.0):
    """Feeds synth_samples() to the processor in real time."""
    t0 = time.perf_counter()
    proc.status = "demo (synthetic data)"
    proc.info = "DEMO: MPU6050  QMC5883P  BMP180  DHT11 (simulated)"
    for rec, q in synth_samples(rate):
        wait = t0 + rec["t_ms"] / 1000.0 - time.perf_counter()
        if wait > 0 and stop.wait(wait):
            return
        if stop.is_set():
            return
        proc.true_q = q
        proc.feed(rec)


# --------------------------------------------------------------- 3D model
def build_model():
    """1U CubeSat: aluminium frame faces, 2x2 solar cells on the four sides, PCB-green top."""
    h = 0.5
    faces = {
        "+x": [(h, -h, -h), (h, h, -h), (h, h, h), (h, -h, h)],
        "-x": [(-h, -h, -h), (-h, h, -h), (-h, h, h), (-h, -h, h)],
        "+y": [(-h, h, -h), (h, h, -h), (h, h, h), (-h, h, h)],
        "-y": [(-h, -h, -h), (h, -h, -h), (h, -h, h), (-h, -h, h)],
        "+z": [(-h, -h, h), (h, -h, h), (h, h, h), (-h, h, h)],
        "-z": [(-h, -h, -h), (h, -h, -h), (h, h, -h), (-h, h, -h)]}
    body_col = {"+x": "#c9ced6", "-x": "#c9ced6", "+y": "#c9ced6", "-y": "#c9ced6",
                "+z": "#2e8b57", "-z": "#4a4f57"}
    polys, cols, edges = [], [], []
    for k, p in faces.items():
        polys.append(np.array(p, float))
        cols.append(body_col[k])
        edges.append("#333333")
    m, gap, off = 0.07, 0.02, h + 0.004
    cell = (2 * h - 2 * m) / 2
    for axis in (0, 1):                      # panels on +-X and +-Y faces
        for s in (-1, 1):
            for i in range(2):
                for j in range(2):
                    u0 = -h + m + i * cell + gap / 2
                    v0 = -h + m + j * cell + gap / 2
                    u1, v1 = u0 + cell - gap, v0 + cell - gap
                    quad = []
                    for u, v in ((u0, v0), (u1, v0), (u1, v1), (u0, v1)):
                        pt = [0.0, 0.0, v]
                        pt[axis] = s * off
                        pt[1 - axis] = u
                        quad.append(pt)
                    polys.append(np.array(quad, float))
                    cols.append("#1f3a93")
                    edges.append("#8fa6ff")
    return np.array(polys), cols, edges


class Viewer:
    def __init__(self, proc, window_title="E-Cube viewer", demo=False):
        self.proc = proc
        self.demo = demo
        self.P, cols, edges = build_model()
        self.fig = plt.figure(window_title, figsize=(12, 7))
        gs = self.fig.add_gridspec(1, 2, width_ratios=[3, 1.25])
        self.ax = self.fig.add_subplot(gs[0], projection="3d")
        self.ax.set_xlim(-1.3, 1.3)
        self.ax.set_ylim(-1.3, 1.3)
        self.ax.set_zlim(-1.3, 1.3)
        self.ax.set_box_aspect((1, 1, 1))
        self.ax.set_axis_off()
        self.ax.view_init(elev=22, azim=-58)
        self.poly = Poly3DCollection(list(self.P), facecolors=cols, edgecolors=edges, linewidths=0.8)
        self.ax.add_collection3d(self.poly)

        # fixed world reference: north arrow on the "floor"
        self.ax.plot([0, 1.1], [0, 0], [-1.25, -1.25], c="k", lw=2)
        self.ax.text(1.2, 0, -1.25, "N", fontsize=11, weight="bold")
        self.ax.plot([-1.1, 1.1], [0, 0], [-1.25, -1.25], c="0.8", lw=0.8)
        self.ax.plot([0, 0], [-1.1, 1.1], [-1.25, -1.25], c="0.8", lw=0.8)

        self.antenna, = self.ax.plot([0, 0], [0, 0], [0.5, 1.2], c="#222", lw=2, marker="o", markevery=[1])
        self.arrows, self.labels = [], []
        for c, n in (("r", "X"), ("g", "Y"), ("b", "Z")):
            ln, = self.ax.plot([0, 0], [0, 0], [0, 0], c=c, lw=2.5)
            self.arrows.append(ln)
            self.labels.append(self.ax.text(0, 0, 0, n, color=c, fontsize=10, weight="bold"))

        self.panel = self.fig.add_subplot(gs[1])
        self.panel.axis("off")
        self.text = self.panel.text(0.0, 1.0, "", va="top", family="monospace", fontsize=9,
                                    transform=self.panel.transAxes)
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        self.fig.subplots_adjust(left=0.01, right=0.99, top=0.97, bottom=0.03)

    def _on_key(self, e):
        if e.key == "m":
            self.proc.magcal.toggle()
        elif e.key == "z":
            self.proc.att.zero_yaw()
        elif e.key == " ":
            self.proc.toggle_record()

    def update(self, _=None):
        p = self.proc
        q = p.att.snapshot()
        R = quat_to_matrix(q)
        self.poly.set_verts(list(self.P @ R.T))
        top = R @ np.array([0, 0, 0.5])
        tip = R @ np.array([0, 0, 1.2])
        self.antenna.set_data_3d([top[0], tip[0]], [top[1], tip[1]], [top[2], tip[2]])
        for i, (ln, lb) in enumerate(zip(self.arrows, self.labels)):
            e = R[:, i] * 1.0
            ln.set_data_3d([0, e[0]], [0, e[1]], [0, e[2]])
            lb.set_position((e[0] * 1.1, e[1] * 1.1))
            lb.set_3d_properties(e[2] * 1.1)

        r, pi, y = euler_deg(q)
        with p.lock:
            t = dict(p.tel)
        mag_used = "MARG" in p.att.mode
        heading = f"{(-y) % 360:6.1f} deg" if mag_used else "  n/a (no compass)"
        mc = p.magcal
        fmt = lambda x, f: "   n/a" if not np.isfinite(x) else f.format(x)
        wrap = lambda txt, ind="": textwrap.fill(txt, 40, subsequent_indent=ind)
        lines = [
            "E-CUBE" + ("  [DEMO]" if self.demo else ""),
            wrap(f"sensors : {p.info or 'detecting...'}", " " * 10),
            wrap(f"link    : {p.status}", " " * 10),
            f"rate    : {p.rate():5.1f} Hz",
            f"filter  : {p.att.mode}",
            "",
            f"roll    {r:+7.1f} deg",
            f"pitch   {pi:+7.1f} deg",
            f"yaw     {y:+7.1f} deg",
            f"heading {heading}",
            "",
            f"|accel| {fmt(t['a'], '{:6.2f} g')}",
            f"|B|     {fmt(t['m'], '{:6.1f} uT')}",
            f"press   {fmt(t['pres'], '{:7.1f} hPa')}",
            f"temp    {fmt(t['temp'], '{:6.1f} C')}",
            f"rel alt {fmt(t['alt'], '{:+6.1f} m')}",
            f"humid   {fmt(t['hum'], '{:6.1f} %')}",
            "",
            f"chute   {mission_name(t['state'])}",
            wrap(f"event   {p.event}", " " * 8) if p.event else "",
            "",
            wrap(mc.message),
            wrap(f"REC {p.rec_path}") if p.rec else "",
            "",
            "m mag-cal | z zero yaw",
            "space record | q quit",
        ]
        self.text.set_text("\n".join(lines))
        return []

    def run(self):
        self.anim = FuncAnimation(self.fig, self.update, interval=40, blit=False, cache_frame_data=False)
        plt.show()


def mission_name(v):
    try:
        return MISSION_STATES[int(v)]
    except (TypeError, ValueError, IndexError, OverflowError):
        return "n/a"


# -------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description="E-Cube 3D CubeSat viewer")
    ap.add_argument("--port", help="serial port (default: first one found)")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--fields", default=None,
                    help="force the column names (default: taken from the firmware's '# fields' line)")
    ap.add_argument("--demo", action="store_true", help="synthetic data, no hardware")
    ap.add_argument("--no-mag", action="store_true", help="ignore the magnetometer")
    ap.add_argument("--kp", type=float, default=2.0, help="filter correction gain")
    ap.add_argument("--imu-map", default="x,y,z", help="remap accel+gyro axes, e.g. -y,x,z")
    ap.add_argument("--mag-map", default="x,y,z", help="remap magnetometer axes, e.g. -y,x,z")
    ap.add_argument("--mag-cal", default="mag_cal.json", help="magnetometer calibration file")
    ap.add_argument("--record", action="store_true", help="start recording immediately")
    args = ap.parse_args(argv)

    proc = Processor(args)
    stop = threading.Event()
    if args.demo:
        threading.Thread(target=demo_source, args=(proc, stop), daemon=True).start()
    else:
        port = args.port
        if not port:
            from serial.tools import list_ports
            ports = list_ports.comports()
            if not ports:
                sys.exit("No serial port found. Plug in the E-Cube, pass --port, or try --demo.")
            port = ports[0].device
        threading.Thread(target=serial_reader, args=(proc, port, args.baud, args.fields, stop),
                         daemon=True).start()
    if args.record:
        proc.toggle_record()
    viewer = Viewer(proc, demo=args.demo)
    try:
        viewer.run()
    finally:
        stop.set()
        if proc.rec:
            proc.toggle_record()


if __name__ == "__main__":
    main()
