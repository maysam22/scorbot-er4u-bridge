"""Stub tests for the v35 jog_record integration (no robot).

Covers: JogBridge.send_path protocol, draw2_calibrated with
a synthetic calibration (PATH happy path + PATH-failure
fallback), and finish_calibration averaging / saving.
Run: python3 hand/test_v35.py
"""

import json
import math
import queue
import random
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import jog_record  # noqa: E402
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


class FakeBridge:
    """Minimal stand-in for JogBridge used by draw2/calib."""

    def __init__(self, path_mode="done"):
        self.sent = []
        self.path_mode = path_mode
        self.positions = queue.Queue()
        self.settle_failures = queue.Queue()
        self.collisions = queue.Queue()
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

    def current_position(self):
        return list(self._pos)

    def send_path(self, points5, speed_pct, pass_um, timeout=300,
                  passes_um=None):
        self.sent.append(
            f"PATH {len(points5)} {speed_pct} {pass_um}")
        for pt in points5:
            self.sent.append("PT " + " ".join(str(v) for v in pt))
        if self.path_mode == "done":
            return "done", list(self._pos)
        if self.path_mode == "collision":
            return "collision", None
        return "fail", list(self._pos)


def synthetic_calibration(tmp):
    rng = random.Random(42)
    yaw = math.radians(18)
    u = (math.cos(yaw), math.sin(yaw), 0.0)
    v = (-math.sin(yaw), math.cos(yaw), 0.0)
    origin = (230.0, -60.0, 30.0)
    corners = [origin,
               smart.vadd(origin, smart.vscale(u, 210.0)),
               None, None]
    corners[3] = smart.vadd(origin, smart.vscale(v, 297.0))
    corners[2] = smart.vadd(corners[1], smart.vscale(v, 297.0))
    corners_um = [[int(round(c[i] * 1000)) for i in range(3)]
                  + [-113476, 0] for c in corners]
    centre = tuple(sum(c[i] for c in corners) / 4.0
                   for i in range(3))
    calib = smart.make_calibration(corners_um, [-113476] * 4,
                                   [0] * 4,
                                   center_measured_mm=centre)
    path = Path(tmp) / "calibration.json"
    smart.save_calibration(path, calib)
    return path, calib


class Args:
    no_path = False
    travel_speed = 100


def test_draw2():
    with tempfile.TemporaryDirectory() as tmp:
        calib_path, calib = synthetic_calibration(tmp)
        jog_record.CALIBRATION_FILE = calib_path
        check(calib["valid"], "synthetic calibration valid")

        # happy path: 3 PATHs (travel, draw, lift)
        bridge = FakeBridge("done")
        pos = jog_record.draw2_calibrated(bridge, Args(), 15)
        check(pos is not None, "draw2 happy path returns position")
        paths = [s for s in bridge.sent if s.startswith("PATH")]
        check(len(paths) == 3, f"draw2 sends 3 PATHs: {paths}")
        check(paths[0].startswith("PATH 2 100"),
              "travel PATH: 2 points at travel speed")
        check(paths[1].startswith("PATH 5 15"),
              "draw PATH: 5 points at draw speed")
        # draw path geometry: points lie on the sheet plane
        frame = smart.frame_from_calibration(calib)
        pts = [s for s in bridge.sent if s.startswith("PT ")]
        draw_pts = pts[2:7]
        for s in draw_pts:
            vals = [int(v) for v in s.split()[1:4]]
            uv = smart.robot_to_sheet(
                frame, tuple(v / 1000.0 for v in vals))
            check(abs(uv[2]) < 0.2,
                  f"draw point on sheet plane: lift={uv[2]:.2f}")

        # PATH failure -> settled-GOTO fallback still draws
        bridge2 = FakeBridge("fail")
        pos2 = jog_record.draw2_calibrated(bridge2, Args(), 15)
        check(pos2 is not None, "draw2 fallback returns position")
        gotos = [s for s in bridge2.sent if s.startswith("GOTO")]
        check(len(gotos) >= 6,
              f"fallback uses GOTOs: {len(gotos)}")

        # collision -> abort, no fallback
        bridge3 = FakeBridge("collision")
        pos3 = jog_record.draw2_calibrated(bridge3, Args(), 15)
        check(pos3 is None, "draw2 collision aborts")
        check(not any(s.startswith("GOTO") for s in bridge3.sent),
              "no fallback after collision")

        # --no-path -> straight to fallback
        class ArgsNoPath(Args):
            no_path = True
        bridge4 = FakeBridge("done")
        pos4 = jog_record.draw2_calibrated(bridge4, ArgsNoPath(),
                                            15)
        check(pos4 is not None and
              any(s.startswith("GOTO") for s in bridge4.sent),
              "no-path draw2 uses GOTO fallback")


def test_finish_calibration():
    with tempfile.TemporaryDirectory() as tmp:
        lib = Path(tmp) / "points_library.json"
        points = []
        # two touches per corner, 2mm apart; average is midpoint
        base = {
            "corner1": (230000, -60000, 30000),
            "corner2": (430000, 10000, 30500),
            "corner3": (360000, 290000, 31000),
            "corner4": (160000, 220000, 30500),
        }
        touches = {}
        for name, (x, y, z) in base.items():
            pair = []
            for delta in (-1000, 1000):
                xyz = [x + delta, y, z, -113476, 0, 0, 0, 0]
                joints = [0, -7500, 84000, 37000, 0, 0, 0, 0]
                pair.append((xyz, joints))
            touches[name] = pair
        jog_record.CALIBRATION_FILE = Path(tmp) / "calibration.json"
        ok = jog_record.finish_calibration(
            None, touches, points, lib)
        check(ok, "finish_calibration ok")
        names = {p["name"] for p in points}
        check(names == set(base), f"library corners saved: {names}")
        c1 = next(p for p in points if p["name"] == "corner1")
        check(c1["xyz_um"][0] == 230000,
              "averaged corner1 X is the midpoint")
        saved = json.loads(lib.read_text())
        check(len(saved) == 4, "library file has 4 points")
        calib = json.loads(
            jog_record.CALIBRATION_FILE.read_text())
        check("frame" in calib and "valid" in calib,
              "calibration.json written with frame + valid")


def test_send_path_protocol():
    # JogBridge.send_path against a stubbed transport
    bridge = jog_record.JogBridge.__new__(jog_record.JogBridge)
    bridge.positions = queue.Queue()
    bridge.path_results = queue.Queue()
    bridge.collisions = queue.Queue()
    bridge.log_file = None
    sent = []

    def fake_send(command):
        sent.append(command)
        if command.startswith("PT") and \
                sum(1 for s in sent if s.startswith("PT")) == 2:
            bridge.path_results.put("PATH DONE")
            bridge.positions.put(
                [1, 2, 3, 4, 5, 0, 0, 0])
        return True

    bridge.send = fake_send
    bridge.alive = lambda: True
    result, pos = bridge.send_path(
        [[0, 0, 0, 0, 0], [1000, 0, 0, 0, 0]], 50, 3000)
    check(result == "done", f"send_path result: {result}")
    check(sent[0] == "PATH 2 50 3000",
          f"send_path header: {sent[0]}")
    check(pos == [1, 2, 3, 4, 5, 0, 0, 0],
          "send_path returns the position reply")


def main():
    test_draw2()
    test_finish_calibration()
    test_send_path_protocol()
    total = PASS + FAIL
    print(f"v35 integration tests: {PASS}/{total} passed, "
          f"{FAIL} failed")
    for f in FAILURES[:20]:
        print(f"  FAIL: {f}")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
