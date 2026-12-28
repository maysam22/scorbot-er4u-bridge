"""Stub tests for v37 uniform-speed drawing (no robot).

Covers:
  * smart.PassMonitor on synthetic distance traces (smooth
    approach, corner-cut rising trigger, overshoot rising,
    stopped within / beyond the 5mm limit, no-approach
    timeout) - the Python mirror of the native StreamWait
    PASS logic;
  * smart uniformity math on synthetic speed profiles
    (constant -> high score, pulsed -> PULSING warning);
  * draw2 integration: exactly ONE pen-down PATH (5 points
    = 4 sides, one MoveLinear per side), no MOVE commands,
    overshoot aborts with NO GOTO fallback, and the SPEED
    UNIFORMITY report printed from fed [live] samples;
  * legacy draw: sides as ONE PATH with correct corner
    deltas, chunked-step fallback on PATH failure,
    overshoot abort (lift only, no chunked steps);
  * JogBridge.send_path returning "overshoot".
Run: python3 hand/test_v37.py
"""

import io
import queue
import sys
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import jog_record  # noqa: E402
import smart  # noqa: E402
import test_v35  # noqa: E402  (synthetic_calibration, Args)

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


# ----------------------------------------------------------------
# PassMonitor traces
# ----------------------------------------------------------------

def test_pass_monitor():
    # smooth approach: passes only when within pass_mm
    mon = smart.PassMonitor()
    result = None
    for d in (100, 80, 60, 40, 20, 10, 5, 3.5):
        result = mon.feed(d)
    check(result is None, "smooth: no pass before 3mm")
    check(mon.feed(2.9) == "pass", "smooth: pass at 2.9mm")
    check(mon.feed(2.0) == "pass", "pass result latches")

    # corner cut: closest 4.0mm, then distance rises -> the
    # next segment starts while the arm is still moving
    mon = smart.PassMonitor()
    result = None
    for d in (50, 30, 10, 4.2, 4.0, 4.15):
        result = mon.feed(d)
    check(result is None, "rising: 1 rising poll not enough")
    check(mon.feed(4.35) == "pass_rising",
          "rising: pass_rising after 2 rising polls")
    check(abs(mon.closest - 4.0) < 1e-9, "rising: closest 4mm")

    # overshoot: closest 6.0mm then rising -> abort
    mon = smart.PassMonitor()
    result = None
    for d in (50, 30, 10, 6.2, 6.0, 6.2):
        result = mon.feed(d)
    check(result is None, "overshoot: not before 2nd rise")
    check(mon.feed(6.45) == "overshoot",
          "overshoot: rising past a 6mm closest aborts")

    # stopped decisions
    mon = smart.PassMonitor()
    for d in (50, 20, 4.4):
        mon.feed(d)
    check(mon.stopped(4.4) == "pass_stopped",
          "stopped at 4.4mm passes")
    mon = smart.PassMonitor()
    for d in (50, 20, 6.6):
        mon.feed(d)
    check(mon.stopped(6.6) == "overshoot",
          "stopped at 6.6mm is an overshoot")

    # no real approach: rising alone must NOT pass; the
    # timeout then reports the miss as an overshoot
    mon = smart.PassMonitor()
    check(mon.feed(20.0) is None, "no-approach: feed 1")
    check(mon.feed(20.3) is None, "no-approach: feed 2")
    check(mon.feed(20.6) is None,
          "no-approach: rising without approach never passes")
    check(mon.timeout() == "overshoot",
          "no-approach: timeout is an overshoot (closest 20)")

    # timeout with a decent closest approach is a plain fail
    mon = smart.PassMonitor()
    mon.feed(4.5)
    mon.feed(4.2)
    check(mon.timeout() == "fail",
          "timeout with closest 4.2mm is a plain fail")


# ----------------------------------------------------------------
# uniformity math
# ----------------------------------------------------------------

def walk_samples(points_mm, speed_mm_s, dt=0.1):
    """Constant-speed samples along a polyline (mm)."""
    samples = []
    t = 0.0
    step = speed_mm_s * dt
    samples.append((t, tuple(points_mm[0])))
    for a, b in zip(points_mm, points_mm[1:]):
        length = smart.dist(a, b)
        n = max(1, int(length / step))
        for i in range(1, n + 1):
            t += dt
            frac = i / n
            p = tuple(a[k] + (b[k] - a[k]) * frac
                      for k in range(3))
            samples.append((t, p))
    return samples


def pulsed_samples(a, b, dt=0.1):
    """Alternate 2mm / 0mm steps: speeds alternate 20 / 0."""
    samples = [(0.0, tuple(a))]
    t = 0.0
    pos = 0.0
    length = smart.dist(a, b)
    direction = tuple((b[k] - a[k]) / length for k in range(3))
    i = 0
    while pos < length:
        t += dt
        if i % 2 == 0:
            pos = min(length, pos + 2.0)
        p = tuple(a[k] + direction[k] * pos for k in range(3))
        samples.append((t, p))
        i += 1
    return samples


def test_uniformity_math():
    a, b = (0.0, 0.0, 0.0), (100.0, 0.0, 0.0)
    samples = walk_samples([a, b], 10.0)
    stats = smart.side_uniformity(samples, a, b)
    check(stats["mean"] is not None and
          abs(stats["mean"] - 10.0) < 0.6,
          f"constant: mean ~10mm/s ({stats['mean']})")
    check(stats["within_pct"] is not None and
          stats["within_pct"] >= 95.0,
          f"constant: within% high ({stats['within_pct']})")
    check(not stats["pulsing"], "constant: no pulsing")

    samples = pulsed_samples(a, b)
    stats = smart.side_uniformity(samples, a, b)
    check(stats["pulsing"], "pulsed: pulsing detected")
    check(stats["within_pct"] is not None and
          stats["within_pct"] < 50.0,
          f"pulsed: within% low ({stats['within_pct']})")
    lines = smart.format_uniformity_report(
        [{"label": "side 1", **stats}])
    check(any("PULSING" in line for line in lines),
          "pulsed: report carries the PULSING warning")

    # no samples on the side -> unmeasured, no crash
    stats = smart.side_uniformity([], a, b)
    check(stats["mean"] is None and not stats["pulsing"],
          "empty: unmeasured stats")


# ----------------------------------------------------------------
# draw2 integration
# ----------------------------------------------------------------

class FakeBridge37:
    """draw2 bridge with per-PATH results and a fake stream."""

    def __init__(self, modes, samples=None):
        self.sent = []
        self.modes = list(modes)
        self.samples = samples or []
        self.positions = queue.Queue()
        self.settle_failures = queue.Queue()
        self.collisions = queue.Queue()
        self.log_file = None
        self._pos = [200000, 0, 100000, -113476, 0, 0, 0, 0]

    @staticmethod
    def _drain(q):
        while not q.empty():
            q.get()

    def alive(self):
        return True

    def send(self, command):
        self.sent.append(command)
        return True

    def wait_position(self, timeout=None):
        return list(self._pos)

    def send_path(self, points5, speed_pct, pass_um,
                  timeout=300, passes_um=None):
        self.sent.append(
            ("PATH", len(points5), speed_pct, pass_um,
             [list(p) for p in points5], passes_um))
        mode = self.modes.pop(0) if self.modes else "done"
        return mode, list(self._pos)

    def live_mark(self):
        return 0

    def live_since(self, mark):
        return list(self.samples)


def draw_sides_robot_mm(calib):
    frame = smart.frame_from_calibration(calib)
    _t, draw, _l = smart.build_square_paths(
        frame, calib["mean_pitch_mdeg"], calib["mean_roll_mdeg"])
    return [tuple(v / 1000.0 for v in pt[:3]) for pt in draw]


def test_draw2():
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        calib_path, calib = test_v35.synthetic_calibration(tmp)
        jog_record.CALIBRATION_FILE = calib_path

        # happy path: ONE pen-down PATH, 5 points = 4 sides
        bridge = FakeBridge37(["done", "done", "done"])
        out = io.StringIO()
        with redirect_stdout(out):
            pos = jog_record.draw2_calibrated(
                bridge, test_v35.Args(), 15)
        check(pos is not None, "draw2 v37 returns position")
        paths = [s for s in bridge.sent
                 if isinstance(s, tuple)]
        check(len(paths) == 3, f"draw2 sends 3 PATHs: "
                                f"{len(paths)}")
        draw_call = paths[1]
        check(draw_call[1] == 5 and draw_call[2] == 15,
              "pen-down: ONE PATH, 5 points, at draw speed "
              "(one MoveLinear per side, speed set once)")
        check(draw_call[3] == 3000,
              "pen-down: pass-through radius 3mm")
        check(not any(isinstance(s, str) and
                      s.startswith("MOVE")
                      for s in bridge.sent),
              "draw2 sends no MOVE commands at all")
        check(paths[0][3] == 3000 and paths[2][3] == 3000,
              "travel/lift PATHs also pass through at 3mm")

        # overshoot on the draw PATH: abort, NO GOTO fallback
        bridge = FakeBridge37(["done", "overshoot"])
        pos = jog_record.draw2_calibrated(
            bridge, test_v35.Args(), 15)
        check(pos is None, "draw2 overshoot aborts")
        check(not any(isinstance(s, str) and
                      s.startswith("GOTO") for s in bridge.sent),
              "draw2 overshoot: no GOTO fallback")

        # overshoot on the travel PATH: abort before drawing
        bridge = FakeBridge37(["overshoot"])
        pos = jog_record.draw2_calibrated(
            bridge, test_v35.Args(), 15)
        check(pos is None, "draw2 travel overshoot aborts")
        paths = [s for s in bridge.sent
                 if isinstance(s, tuple)]
        check(len(paths) == 1,
              "travel overshoot: draw PATH never sent")

        # uniformity report from a constant-speed stream
        corners_mm = draw_sides_robot_mm(calib)
        samples = walk_samples(corners_mm, 8.0)
        bridge = FakeBridge37(["done", "done", "done"],
                              samples=samples)
        out = io.StringIO()
        with redirect_stdout(out):
            pos = jog_record.draw2_calibrated(
                bridge, test_v35.Args(), 15)
        text = out.getvalue()
        check(pos is not None, "draw2 report run returns pos")
        check("SPEED UNIFORMITY" in text,
              "draw2 prints the uniformity report")
        check("100% within" in text,
              "constant stream scores 100% within +-20%")
        check("PULSING" not in text,
              "constant stream: no PULSING warning")


# ----------------------------------------------------------------
# legacy draw (draw_square)
# ----------------------------------------------------------------

class FakeDrawBridge:
    """Bridge for draw_square: fixed position replies."""

    def __init__(self, path_mode="done"):
        self.sent = []
        self.path_mode = path_mode
        self.positions = queue.Queue()
        self.settle_failures = queue.Queue()
        self.path_calls = []
        self.log_file = None
        # replies equal the GOTO target so the v33 settle
        # check passes; side deltas are what matters here
        self._pos = [229219, 0, 45289, -113476, 0, 0, 0, 0]

    @staticmethod
    def _drain(q):
        while not q.empty():
            q.get()

    def alive(self):
        return True

    def send(self, command):
        self.sent.append(command)
        return True

    def wait_position(self, timeout=None):
        return list(self._pos)

    def send_path(self, points5, speed_pct, pass_um,
                  timeout=300, passes_um=None):
        self.path_calls.append(
            (points5, speed_pct, pass_um))
        self.sent.append(f"PATH {len(points5)}")
        return self.path_mode, list(self._pos)


CORNER1 = [229219, 0, 30289, -113476, 0, 0, 0, 0]


def test_draw_square():
    # sides as ONE PATH, exact corner deltas
    bridge = FakeDrawBridge("done")
    pos = jog_record.draw_square(bridge, CORNER1, 10)
    check(pos is not None, "legacy draw returns position")
    check(len(bridge.path_calls) == 1,
          "legacy draw: exactly one PATH for the sides")
    points5, speed_pct, pass_um = bridge.path_calls[0]
    check(len(points5) == 5, "legacy draw PATH has 5 points")
    check(speed_pct == 10 and pass_um == 3000,
          "legacy draw PATH at session speed, pass 3mm")
    deltas = [(points5[i + 1][0] - points5[i][0],
               points5[i + 1][1] - points5[i][1])
              for i in range(4)]
    check(deltas == [(100000, 0), (0, 100000),
                     (-100000, 0), (0, -100000)],
          f"legacy draw side deltas: {deltas}")
    side_moves = [s for s in bridge.sent
                  if s.startswith("MOVE 10 0 0") or
                  s.startswith("MOVE 0 10 0")]
    check(not side_moves,
          "legacy draw: no chunked side steps on PATH done")

    # PATH failure -> chunked fallback still draws
    bridge = FakeDrawBridge("fail")
    pos = jog_record.draw_square(bridge, CORNER1, 10)
    check(pos is not None, "legacy draw fallback returns")
    side_moves = [s for s in bridge.sent
                  if s.startswith("MOVE")]
    check(len(side_moves) >= 40,
          f"legacy draw fallback chunks the sides: "
          f"{len(side_moves)} MOVEs")

    # overshoot -> abort after a lift, NO chunked steps
    bridge = FakeDrawBridge("overshoot")
    pos = jog_record.draw_square(bridge, CORNER1, 10)
    check(pos is None, "legacy draw overshoot aborts")
    side_moves = [s for s in bridge.sent
                  if s.startswith("MOVE 10") or
                  s.startswith("MOVE 0 10")]
    check(not side_moves,
          "legacy draw overshoot: no chunked steps")
    check(any(s == "MOVE 0 0 20" for s in bridge.sent),
          "legacy draw overshoot: pencil lifted")


# ----------------------------------------------------------------
# send_path overshoot result
# ----------------------------------------------------------------

def test_send_path_overshoot():
    bridge = jog_record.JogBridge.__new__(jog_record.JogBridge)
    bridge.positions = queue.Queue()
    bridge.path_results = queue.Queue()
    bridge.collisions = queue.Queue()
    bridge.overshoots = queue.Queue()
    bridge.log_file = None
    sent = []

    def fake_send(command):
        sent.append(command)
        if command.startswith("PT") and \
                sum(1 for s in sent
                    if s.startswith("PT")) == 2:
            bridge.overshoots.put(
                "PATH OVERSHOOT at point 1")
            bridge.path_results.put("PATH FAIL")
            bridge.positions.put([1, 2, 3, 4, 5, 0, 0, 0])
        return True

    bridge.send = fake_send
    bridge.alive = lambda: True
    result, _pos = bridge.send_path(
        [[0, 0, 0, 0, 0], [1000, 0, 0, 0, 0]], 15, 3000)
    check(result == "overshoot",
          f"send_path reports overshoot: {result}")


def test_version_markers():
    check(jog_record.VERSION == "v43", "jog_record is v43")
    cpp = (Path(__file__).resolve().parent.parent /
           "cpp" / "probe.cpp").read_text(encoding="utf-8")
    check("native probe v43" in cpp, "native banner is v43")
    check("PATH OVERSHOOT" in cpp and "kOvershootUm" in cpp,
          "native overshoot logic present")


def main():
    test_pass_monitor()
    test_uniformity_math()
    test_draw2()
    test_draw_square()
    test_send_path_overshoot()
    test_version_markers()
    total = PASS + FAIL
    print(f"v37 tests: {PASS}/{total} passed, {FAIL} failed")
    for f in FAILURES[:20]:
        print(f"  FAIL: {f}")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
