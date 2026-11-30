"""Offline tests for ecube_viewer.py (no hardware, no window).   Run:  python -m pytest tests"""
import argparse
import csv
import itertools
import json
import math

import numpy as np
import pytest

import ecube_viewer as ev


def make_args(tmp_path, **kw):
    a = dict(kp=2.0, no_mag=False, mag_cal=str(tmp_path / "mag_cal.json"),
             imu_map="x,y,z", mag_map="x,y,z")
    a.update(kw)
    return argparse.Namespace(**a)


def angle_deg(q1, q2):
    """Rotation angle between two attitude quaternions (sign-independent)."""
    d = min(1.0, abs(float(np.dot(q1, q2))))
    return math.degrees(2 * math.acos(d))


def run_synth(proc, seconds, rate=100.0, **kw):
    err = []
    for rec, q in itertools.islice(ev.synth_samples(rate, **kw), int(seconds * rate)):
        proc.feed(rec)
        err.append(angle_deg(proc.att.snapshot(), q))
    return np.array(err)


# ------------------------------------------------------------------ math
def test_axis_map():
    M = ev.axis_map("-y,x,z")
    assert np.allclose(M @ np.array([1.0, 2.0, 3.0]), [-2.0, 1.0, 3.0])
    assert np.allclose(ev.axis_map("x,y,z"), np.eye(3))
    with pytest.raises(ValueError):
        ev.axis_map("x,y")
    with pytest.raises(ValueError):
        ev.axis_map("x,y,w")


def test_quaternion_matrix_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(200):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        R = ev.quat_to_matrix(q)
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-12)
        assert angle_deg(ev.matrix_to_quat(R), q) < 1e-4  # acos near 1 limits precision


def test_euler_of_pure_rotations():
    h = math.radians(30) / 2
    r, p, y = ev.euler_deg(np.array([math.cos(h), 0, 0, math.sin(h)]))
    assert (r, p) == pytest.approx((0, 0), abs=1e-9) and y == pytest.approx(30)
    r, p, y = ev.euler_deg(np.array([math.cos(h), math.sin(h), 0, 0]))
    assert r == pytest.approx(30) and (p, y) == pytest.approx((0, 0), abs=1e-9)


# ------------------------------------------------------------------ attitude filter
def test_static_mode_converges_to_true_attitude():
    """Accel + compass only (ADXL345 boards): the tilt/compass solution must be the real attitude."""
    rng = np.random.default_rng(1)
    for _ in range(10):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        R = ev.quat_to_matrix(q)
        a = R.T @ np.array([0, 0, 1.0])
        m = R.T @ ev.M_EARTH
        att = ev.Attitude()
        for _ in range(300):
            att.update(a, np.full(3, np.nan), m, 0.01)
        assert att.mode.startswith("tilt")
        assert angle_deg(att.snapshot(), q) < 0.5


def test_mahony_imu_holds_tilt_when_still():
    att = ev.Attitude(use_mag=False)
    a = np.array([0.0, math.sin(math.radians(20)), math.cos(math.radians(20))])  # 20 deg roll
    for _ in range(500):
        att.update(a, np.zeros(3), None, 0.01)
    r, p, _ = ev.euler_deg(att.snapshot())
    assert "IMU" in att.mode
    assert r == pytest.approx(20, abs=0.5) and p == pytest.approx(0, abs=0.5)


def test_marg_tracks_tumbling_cube_when_calibrated(tmp_path):
    proc = ev.Processor(make_args(tmp_path))
    proc.magcal.offset = ev.HARD_IRON.copy()  # as if calibrated
    err = run_synth(proc, 30)
    assert "MARG" in proc.att.mode
    assert np.median(err[1000:]) < 1.5, np.median(err[1000:])


def test_uncalibrated_compass_is_worse(tmp_path):
    """Why the README says to calibrate: hard iron biases the heading."""
    good = ev.Processor(make_args(tmp_path))
    good.magcal.offset = ev.HARD_IRON.copy()
    bad = ev.Processor(make_args(tmp_path / "x"))
    e_good = np.median(run_synth(good, 30)[1000:])
    e_bad = np.median(run_synth(bad, 30)[1000:])
    assert e_bad > 3 * e_good


def test_zero_yaw_keeps_tilt():
    att = ev.Attitude()
    h1, h2 = math.radians(40) / 2, math.radians(15) / 2
    qz = np.array([math.cos(h1), 0, 0, math.sin(h1)])
    qx = np.array([math.cos(h2), math.sin(h2), 0, 0])
    att.q = ev.qmul(qz, qx)
    att.zero_yaw()
    r, p, y = ev.euler_deg(att.snapshot())
    assert y == pytest.approx(0, abs=1e-6)
    assert r == pytest.approx(15, abs=1e-6)


# ------------------------------------------------------------------ magnetometer calibration
def test_mag_calibration_from_tumbling_recovers_hard_iron(tmp_path):
    proc = ev.Processor(make_args(tmp_path))
    proc.magcal.start()
    run_synth(proc, 60)
    assert proc.magcal.finish(), proc.magcal.message
    assert proc.magcal.method == "ellipsoid fit"
    assert np.allclose(proc.magcal.offset, ev.HARD_IRON, atol=3.0), proc.magcal.offset
    # saved, and reloaded by a new session with the same axis map
    again = ev.MagCal(str(tmp_path / "mag_cal.json"), "x,y,z")
    assert again.calibrated and np.allclose(again.offset, proc.magcal.offset)


def test_ellipsoid_fit_with_soft_iron_and_half_coverage():
    """Only the upper half of the sphere visited: min/max would get Z wrong, the fit does not."""
    rng = np.random.default_rng(2)
    u = rng.normal(size=(3000, 3))
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    u = u[u[:, 2] > -0.2]                                  # mostly one hemisphere
    radii, center = np.array([50.0, 42.0, 46.0]), np.array([8.0, -5.0, 12.0])
    pts = u * radii + center + rng.normal(0, 0.3, u.shape)
    c, r = ev.fit_axis_ellipsoid(pts)
    assert np.allclose(c, center, atol=0.5) and np.allclose(r, radii, atol=0.5)
    minmax_z = (pts[:, 2].max() + pts[:, 2].min()) / 2
    assert abs(minmax_z - center[2]) > 10                  # the old method's error here


def test_ellipsoid_fit_rejects_degenerate_input():
    assert ev.fit_axis_ellipsoid(np.zeros((10, 3))) is None          # too few samples
    line = np.column_stack([np.linspace(-50, 50, 500), np.zeros(500), np.zeros(500)])
    assert ev.fit_axis_ellipsoid(line) is None


def test_mag_calibration_ignored_for_other_axis_map(tmp_path):
    path = tmp_path / "mag_cal.json"
    path.write_text(json.dumps({"map": "x,y,z", "offset": [1, 2, 3], "scale": [1, 1, 1]}))
    assert ev.MagCal(str(path), "x,y,z").calibrated
    assert not ev.MagCal(str(path), "-y,x,z").calibrated


def test_mag_calibration_rejects_too_little_rotation(tmp_path):
    cal = ev.MagCal(str(tmp_path / "c.json"), "x,y,z")
    cal.start()
    for i in range(100):
        cal.feed(np.array([20.0 + i * 0.01, 0.0, -40.0]))
    assert not cal.finish()
    assert "failed" in cal.message
    assert not (tmp_path / "c.json").exists()


# ------------------------------------------------------------------ serial line parsing
# Same line as test_format_sample_golden_line in firmware/test/test_native/test_main.cpp
FIRMWARE_GOLDEN = "123456,0.0123,-0.5000,1.0000,1.500,-2.250,0.000,20.50,-3.00,-40.25,1013.25,24.50,-0.12,55.0,3"


def test_firmware_golden_line():
    rec = ev.LineParser().parse(FIRMWARE_GOLDEN)
    assert rec["t_ms"] == 123456 and rec["ax"] == pytest.approx(0.0123)
    assert rec["mz"] == pytest.approx(-40.25) and rec["hum"] == pytest.approx(55.0)
    assert ev.mission_name(rec["state"]) == "DEPLOYED"


def test_parser_adopts_fields_header_and_found_line():
    p = ev.LineParser()
    assert p.parse("# found ;MPU(id=0x68)@0x68;QMC5883P@0x2C;BMP180@0x77;") is None
    assert p.info == "MPU(id=0x68)@0x68  QMC5883P@0x2C  BMP180@0x77"
    p.parse("# fields t_ms ax ay az")
    rec = p.parse("10,0.1,0.2,0.9")
    assert rec == {"t_ms": 10, "ax": 0.1, "ay": 0.2, "az": 0.9}


def test_parser_handles_old_firmware_and_nan():
    rec = ev.LineParser().parse("5,0,0,1,nan,nan,nan,nan,nan,nan,nan,nan,nan")  # 13 columns
    assert rec["az"] == 1 and math.isnan(rec["gx"]) and "hum" not in rec


def test_parser_handles_firmware_1_1_and_mission_lines():
    p = ev.LineParser()
    rec = p.parse("5,0,0,1,nan,nan,nan,nan,nan,nan,nan,nan,nan,40.0")  # 14 columns, no state
    assert rec["hum"] == 40.0 and "state" not in rec
    assert p.parse("# event DEPLOY state=DEPLOYED freefall h=29.8m max=30.1m") is None
    assert p.event == "DEPLOY state=DEPLOYED freefall h=29.8m max=30.1m"
    assert p.parse("!S,10,0,0,1,nan,nan,nan,nan,nan,nan,nan,nan,nan,nan,0") is None  # dump lines
    assert ev.mission_name(float("nan")) == "n/a" and ev.mission_name(9) == "n/a"


def test_parser_rejects_garbage_and_respects_forced_fields():
    p = ev.LineParser()
    for junk in ("", "MPU_DBG: Checking WHO_AM_I", "1,2,3", "1,2,x,4,5,6,7,8,9,10,11,12,13"):
        assert p.parse(junk) is None
    f = ev.LineParser("t_ms,ax,ay,az")
    f.parse("# fields t_ms gx gy gz")       # ignored: names were forced
    assert f.parse("1,2,3,4") == {"t_ms": 1, "ax": 2, "ay": 3, "az": 4}


# ------------------------------------------------------------------ processor
def test_processor_skips_bad_time_steps(tmp_path):
    proc = ev.Processor(make_args(tmp_path))
    base = {"ax": 0, "ay": 0, "az": 1, "gx": 0, "gy": 0, "gz": 0}
    proc.feed({**base, "t_ms": 1000})   # first sample only sets the clock
    assert proc.att.mode == "waiting"
    proc.feed({**base, "t_ms": 1000})   # dt = 0
    proc.feed({**base, "t_ms": 5000})   # gap > 0.5 s
    assert proc.att.mode == "waiting"
    proc.feed({**base, "t_ms": 5010})
    assert "IMU" in proc.att.mode
    proc.feed({**base, "t_ms": 10})     # board reset: clock restarts
    assert proc.last_ms == 10


def test_recording_writes_all_fields(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    proc = ev.Processor(make_args(tmp_path))
    proc.toggle_record()
    for rec, _ in itertools.islice(ev.synth_samples(), 50):
        proc.feed(rec)
    proc.toggle_record()
    with open(proc.rec_path) as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 49  # the first sample only starts the clock
    assert set(ev.FIELDS.split(",")) <= set(rows[0]) and "yaw" in rows[0]
    assert float(rows[0]["hum"]) == pytest.approx(45.0, abs=0.1)
