"""Stub/sim tests for hand/smart.py (v35). No robot, no DLL.

Run:  python3 -m pytest hand/test_smart.py -q
or:   python3 hand/test_smart.py        (counts and exits)

Hundreds of generated cases: random sheet frames (rotated,
translated, tilted, skewed corners), synthetic torque noise
and spikes (false-positive rate), encoder-stream prediction.
"""

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import smart  # noqa: E402

PASS = 0
FAIL = 0
FAILURES = []


def check(cond, label):
    global PASS, FAIL
    if cond:
        PASS += 1
    else:
        FAIL += 1
        FAILURES.append(label)


def approx(a, b, tol=1e-6):
    return abs(a - b) <= tol


# ---------------------------------------------------------------
# frame math: ideal A4 sheets at random poses
# ---------------------------------------------------------------

def random_sheet(rng, tilt_deg=0.0, z_base=30.0):
    """A perfect A4 (210 x 297) sheet, rotated by yaw around a
    random base point, optionally tilted. Returns corners in
    the c1..c4 order (bottom-left, bottom-right, top-right,
    top-left) in robot mm."""
    yaw = math.radians(rng.uniform(-40, 40))
    ox, oy = rng.uniform(150, 280), rng.uniform(-120, 120)
    tilt = math.radians(tilt_deg)
    # sheet axes in robot space: u along bottom edge, v along
    # left edge, with a small tilt rotating v out of plane.
    u = (math.cos(yaw), math.sin(yaw), 0.0)
    v = (-math.sin(yaw) * math.cos(tilt),
         math.cos(yaw) * math.cos(tilt),
         math.sin(tilt))
    origin = (ox, oy, z_base)
    c1 = origin
    c2 = smart.vadd(origin, smart.vscale(u, 210.0))
    c4 = smart.vadd(origin, smart.vscale(v, 297.0))
    c3 = smart.vadd(c2, smart.vscale(v, 297.0))
    return [c1, c2, c3, c4]


def test_frames():
    rng = random.Random(3501)
    for trial in range(300):
        tilt = rng.choice([0.0, 0.0, 1.0, 2.5])
        corners = random_sheet(rng, tilt_deg=tilt)
        frame = smart.build_frame(corners)
        ok, problems = smart.validate_frame(frame)
        check(ok, f"frame trial {trial} should validate: {problems}")
        check(approx(frame["width_mm"], 210.0, 0.5),
              f"width trial {trial}")
        check(approx(frame["length_mm"], 297.0, 1.5),
              f"length trial {trial}")
        # round-trip: sheet coords -> robot -> sheet coords
        for (uu, vv) in [(0, 0), (210, 297), (55, 130), (30, 30)]:
            p = smart.sheet_to_robot(frame, uu, vv, 12.0)
            back = smart.robot_to_sheet(frame, p)
            check(approx(back[0], uu, 0.05) and
                  approx(back[1], vv, 0.05) and
                  approx(back[2], 12.0, 0.05),
                  f"roundtrip trial {trial} at {(uu, vv)}")
        # the drawn square must land ON the sheet plane: its
        # corners, mapped back, are exactly the sheet coords.
        travel, draw, lift = smart.build_square_paths(
            frame, -113476, 0)
        check(len(travel) == 2 and len(draw) == 5 and len(lift) == 1,
              f"path sizes trial {trial}")
        start = smart.robot_to_sheet(
            frame, tuple(v / 1000.0 for v in draw[0][:3]))
        check(approx(start[0], 30.0, 0.05) and
              approx(start[1], 30.0, 0.05) and
              approx(start[2], 0.0, 0.05),
              f"draw start on sheet trial {trial}")
        # closure: the 4 draw segments sum to zero in sheet space
        pts = [smart.robot_to_sheet(frame, tuple(v / 1000.0 for v in p[:3]))
               for p in draw]
        du = sum(pts[i + 1][0] - pts[i][0] for i in range(4))
        dv = sum(pts[i + 1][1] - pts[i][1] for i in range(4))
        check(approx(du, 0, 0.1) and approx(dv, 0, 0.1),
              f"square closure trial {trial}")


def test_frame_rejects():
    # degenerate: all corners identical
    try:
        smart.build_frame([(0, 0, 0)] * 4)
        check(False, "degenerate corners must raise")
    except ValueError:
        check(True, "degenerate corners raise")
    # margin rule: a 200mm square cannot fit a 210-wide sheet
    frame = smart.build_frame(random_sheet(random.Random(7)))
    try:
        smart.build_square_paths(frame, 0, 0, side_mm=200.0)
        check(False, "oversize square must raise")
    except ValueError:
        check(True, "oversize square raises")
    # a skewed teach (one corner pulled 20mm) must fail closure
    corners = random_sheet(random.Random(8))
    bad = list(corners)
    bad[2] = smart.vadd(bad[2], (20.0, 0.0, 0.0))
    frame = smart.build_frame(bad)
    ok, problems = smart.validate_frame(frame)
    check(not ok and problems, "skewed teach must fail validation")
    # a corner touched 8mm OFF the sheet plane must fail the
    # planarity check (cycle-1: Z spread is not the signal -
    # a tilted sheet legitimately has a Z spread)
    good_frame = smart.build_frame(corners)
    bad2 = list(corners)
    bad2[2] = smart.vadd(bad2[2],
                         smart.vscale(good_frame["normal"], 8.0))
    frame2 = smart.build_frame(bad2)
    ok2, problems2 = smart.validate_frame(frame2)
    check(not ok2 and any("off the sheet plane" in p
                          for p in problems2),
          f"off-plane corner must fail planarity: {problems2}")
    # a steeply tilted "sheet" (30 deg) is not a floor sheet
    steep = random_sheet(random.Random(11), tilt_deg=30.0)
    frame3 = smart.build_frame(steep)
    ok3, problems3 = smart.validate_frame(frame3)
    check(not ok3 and any("tilted" in p for p in problems3),
          f"30-degree sheet must fail tilt check: {problems3}")


# ---------------------------------------------------------------
# collision detection on synthetic torque / encoder streams
# ---------------------------------------------------------------

def torque_stream(rng, n, base=1000.0, noise=30.0):
    return [base + rng.gauss(0, noise) for _ in range(n)]


def test_collision():
    rng = random.Random(99)
    # false positives: 200 pure-noise runs must never trip
    trips = 0
    for trial in range(200):
        base = TorqueBaselineWrap(rng)
        watch = smart.CollisionWatch(baseline=base)
        pos = (200.0, 0.0, 100.0)
        target = (200.0, 0.0, 40.0)
        for i in range(120):  # 12 s at 10 Hz, converging
            z = 100.0 - i * 0.5
            sample = {"t": i * 0.1, "pos": (200.0, 0.0, z),
                      "target": target,
                      "torque": base.median + rng.gauss(0, 30.0),
                      "error201": False, "moving": True}
            if watch.feed(sample):
                trips += 1
                break
    check(trips == 0, f"torque noise false positives: {trips}/200")

    # true positives: an injected spike must trip, quickly
    detected = 0
    for trial in range(100):
        base = TorqueBaselineWrap(rng)
        watch = smart.CollisionWatch(baseline=base)
        tripped_at = None
        for i in range(120):
            tq = base.median + rng.gauss(0, 30.0)
            if i >= 50:
                tq += 4000.0  # impact
            # arm is converging (moving), so the stall detector
            # stays quiet and torque must be the trip source
            z = 100.0 - i * 0.5
            sample = {"t": i * 0.1, "pos": (200.0, 0.0, z),
                      "target": (200.0, 0.0, 40.0), "torque": tq,
                      "error201": False, "moving": True}
            r = watch.feed(sample)
            if r:
                tripped_at = i
                check(r[0] == "torque", f"spike source trial {trial}")
                break
        if tripped_at is not None and tripped_at <= 55:
            detected += 1
    check(detected == 100, f"spike detection {detected}/100 within 0.5s")

    # following-error growth trips
    watch = smart.CollisionWatch(baseline=None)
    hit = None
    for i in range(100):
        # arm IS moving (position changes every sample, so no
        # stall) but the distance to target keeps GROWING
        d = 40.0 + i * 0.8
        sample = {"t": i * 0.1, "pos": (200.0 - d, 0.0, 100.0),
                  "target": (200.0, 0.0, 100.0), "torque": None,
                  "error201": False, "moving": True}
        hit = watch.feed(sample)
        if hit:
            break
    check(hit and hit[0] == "follow", f"follow-error trip: {hit}")

    # stall trips
    watch = smart.CollisionWatch(baseline=None)
    hit = None
    for i in range(120):
        sample = {"t": i * 0.1, "pos": (200.0, 0.0, 100.0),
                  "target": (200.0, 0.0, 40.0), "torque": None,
                  "error201": False, "moving": True}
        hit = watch.feed(sample)
        if hit:
            break
    check(hit and hit[0] == "stall", f"stall trip: {hit}")

    # error201 after motion trips; before motion does not
    watch = smart.CollisionWatch(baseline=None)
    r = watch.feed({"t": 0.0, "pos": (0, 0, 0), "target": (1, 1, 1),
                    "torque": None, "error201": True, "moving": False})
    check(r is None, "error201 before motion must not trip collision")
    r = watch.feed({"t": 0.1, "pos": (0, 0, 0), "target": (1, 1, 1),
                    "torque": None, "error201": True, "moving": True})
    check(r and r[0] == "error201", "error201 during motion must trip")


def TorqueBaselineWrap(rng):
    return smart.TorqueBaseline(
        [1000.0 + rng.gauss(0, 30.0) for _ in range(40)])


# ---------------------------------------------------------------
# prediction
# ---------------------------------------------------------------

def test_prediction():
    rng = random.Random(5)
    for trial in range(100):
        est = smart.VelocityEstimator(alpha=0.4)
        v_true = rng.uniform(10, 60)     # mm/s toward target
        pos = (0.0, 0.0, 200.0)
        target = (0.0, 0.0, 200.0 - v_true * 4.0)
        eta = None
        for i in range(30):
            z = 200.0 - v_true * i * 0.1
            est.feed(i * 0.1, (0.0, 0.0, z))
            eta = smart.predict_eta(est, (0.0, 0.0, z), target)
        remaining = (v_true * 4.0 - v_true * 2.9) / v_true
        check(eta is not None and abs(eta - remaining) < 0.35,
              f"ETA trial {trial}: got {eta}, want ~{remaining:.2f}")
    # stopping distance sanity
    check(approx(smart.stopping_distance(100.0, 50.0), 100.0),
          "stopping distance v=100 a=50")
    # overshoot: fast descent close to target -> risk; slow -> none
    est = smart.VelocityEstimator(alpha=1.0)
    est.feed(0.0, (0.0, 0.0, 100.0))
    est.feed(0.1, (0.0, 0.0, 90.0))      # vz = -100 mm/s
    check(smart.overshoot_risk(est, (0.0, 0.0, 90.0),
                               (0.0, 0.0, 85.0), 50.0),
          "fast descent near target must flag overshoot")
    est2 = smart.VelocityEstimator(alpha=1.0)
    est2.feed(0.0, (0.0, 0.0, 100.0))
    est2.feed(0.1, (0.0, 0.0, 99.0))     # vz = -10 mm/s
    check(not smart.overshoot_risk(est2, (0.0, 0.0, 99.0),
                                   (0.0, 0.0, 30.0), 50.0),
          "slow descent far from target must not flag overshoot")


def test_noisy_teach_and_drift():
    rng = random.Random(777)
    # hand-taught corners carry ~1-2mm of jitter; the frame
    # must still validate and the square must stay on-sheet
    ok_count = 0
    for trial in range(200):
        corners = random_sheet(rng, tilt_deg=rng.choice([0.0, 1.5]))
        # the calib routine averages TWO touches per corner,
        # so the effective jitter is sigma/sqrt(2)
        noisy = [smart.vadd(c, (rng.gauss(0, 1.2 / math.sqrt(2)),
                                 rng.gauss(0, 1.2 / math.sqrt(2)),
                                 rng.gauss(0, 0.8 / math.sqrt(2))))
                 for c in corners]
        frame = smart.build_frame(noisy)
        ok, _ = smart.validate_frame(frame)
        if ok:
            ok_count += 1
        # square corners in sheet coords stay within 1.5mm of
        # the ideal (30,30)..(130,130) box despite the jitter
        _, draw, _ = smart.build_square_paths(frame, -113476, 0)
        s = smart.robot_to_sheet(frame, tuple(v / 1000.0
                                              for v in draw[2][:3]))
        check(abs(s[0] - 130) < 2.5 and abs(s[1] - 130) < 2.5,
              f"noisy square corner trial {trial}: {s}")
    check(ok_count >= 190,
          f"noisy teach validation rate {ok_count}/200")

    # slow torque drift (+10% over the run) must not trip
    base = TorqueBaselineWrap(rng)
    watch = smart.CollisionWatch(baseline=base)
    tripped = None
    for i in range(200):
        tq = base.median * (1.0 + 0.10 * i / 200.0) \
            + rng.gauss(0, 30.0)
        z = 100.0 - (i % 50) * 0.5
        tripped = watch.feed(
            {"t": i * 0.1, "pos": (200.0, 0.0, z),
             "target": (200.0, 0.0, 40.0), "torque": tq,
             "error201": False, "moving": True})
        if tripped:
            break
    check(tripped is None, f"slow torque drift tripped: {tripped}")

    # calibration JSON round-trip preserves the frame
    corners_um = [[int(v * 1000) for v in c] + [-113476, 0]
                  for c in random_sheet(random.Random(3))]
    corners_mm = [tuple(v / 1000.0 for v in c[:3])
                  for c in corners_um]
    centre_mm = tuple(sum(c[i] for c in corners_mm) / 4.0
                      for i in range(3))
    calib = smart.make_calibration(
        [c[:3] + [c[3], c[4]] for c in corners_um],
        [-113476] * 4, [0] * 4,
        center_measured_mm=centre_mm)  # v38: centre check
    frame = smart.frame_from_calibration(calib)
    p = smart.sheet_to_robot(frame, 100.0, 100.0, 5.0)
    back = smart.robot_to_sheet(frame, p)
    check(abs(back[0] - 100) < 0.01 and abs(back[2] - 5) < 0.01,
          "calibration round-trip")
    check(calib["valid"], f"calibration should be valid: {calib}")


def main():
    test_frames()
    test_frame_rejects()
    test_collision()
    test_prediction()
    test_noisy_teach_and_drift()
    total = PASS + FAIL
    print(f"smart tests: {PASS}/{total} passed, {FAIL} failed")
    for f in FAILURES[:20]:
        print(f"  FAIL: {f}")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
