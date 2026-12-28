"""Tests for v42 (no robot): calib persistence, touch
'u'/'a', runtime speed, gotoxyz, native gate + strict parse.

Covers: version pins; the native v42 markers (StrictLong,
ValidateTarget, the SPEED command, no atol(/atoi( calls
left); calibration progress save/load round-trip with
timestamps (atomic write, corrupt file -> None, clear);
calib_state_from_progress resume semantics with corners
taught out of order; next_incomplete_corner;
average_calib_touches on resumed (timestamped) touches;
guided_touch 'u' (raise 1mm, re-ask, then confirm) and
'a' (safe abort, lift, no MARK) and KeyboardInterrupt
during a descent MOVE (abort, session object survives)
against a fake bridge; do_gotoxyz on the SimBridge
(in-box moves, out-of-box refused with NO GOTO sent, bad
format refused); do_speed on the SimBridge (valid change,
invalid values rejected); and the full unattended
--sim --script rehearsal (speed -> gotoxyz -> session ->
calib -> draw2, stdin CLOSED) asserting SCRIPT DONE.

Run: python3 hand/test_v42.py
"""

import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import jog_record
import sim_bridge

FAILURES = []


def check(cond, label):
    if cond:
        print(f"  ok: {label}")
    else:
        FAILURES.append(label)
        print(f"  FAIL: {label}")


HOME5 = [169030, 0, 504328, -63548, 0]
XYZ8 = [200000, 10000, 30000, -103476, 0, 0, 0, 0]
JOINTS8 = [0, -7500, 84000, 37000, 0, 0, 0, 0]


def test_version_and_native_markers():
    print("test_v42: version + native markers")
    check(jog_record.VERSION == "v43", "jog_record is v43")
    cpp = (Path(__file__).resolve().parent.parent /
           "cpp" / "probe.cpp").read_text(encoding="utf-8",
                                          errors="replace")
    check("native probe v43" in cpp, "native banner is v43")
    check("StrictLong" in cpp, "native strict parser exists")
    check("atol(" not in cpp and "atoi(" not in cpp,
          "no atol(/atoi( calls remain in probe.cpp")
    check("ValidateTarget" in cpp and
          "g_gateHome5" in cpp,
          "native motion gate exists and is home-anchored")
    check(cpp.count("ValidateTarget(") >= 6,
          "gate is called for MOVE/PITCH/GOTO/JGOTO/PATH "
          f"(found {cpp.count('ValidateTarget(')})")
    check("REJECTED PATH: point" in cpp,
          "whole PATH is validated before any teaching")
    check('"SPEED"' in cpp and "SPEED set to" in cpp,
          "native runtime SPEED command exists")
    check("REJECTED GOTO" in cpp and "REJECTED JGOTO" in cpp,
          "GOTO/JGOTO share the strict parse + gate")


def _touch(xyz, when):
    return (list(xyz), list(JOINTS8), when)


def test_progress_persistence():
    print("test_v42: calibration progress persistence")
    with tempfile.TemporaryDirectory() as td:
        path = Path(td) / "calibration_progress.json"
        # Corners taught OUT OF ORDER (corner3 first) -
        # v42 allows any reachable order.
        state = {"index": 2, "stage": "corners",
                 "center_target": None,
                 "touches": {
                     "corner3": [_touch(XYZ8, "2026-12-27T22:00:00+00:00"),
                                 _touch(XYZ8, "2026-12-27T22:01:00+00:00")],
                     "corner1": [_touch(XYZ8, "2026-12-27T22:02:00+00:00")],
                 }}
        jog_record.save_calibration_progress(state, path)
        check(path.is_file(), "progress file written")
        check(not Path(str(path) + ".tmp").exists() and
              not (Path(td) /
                   "calibration_progress.json.tmp").exists(),
              "atomic write leaves no temp file behind")
        data = jog_record.load_calibration_progress(path)
        check(data is not None, "progress loads back")
        check(jog_record.progress_touch_count(data) == 3,
              "3 touches counted")
        check(data["touches"]["corner3"][0]["time"] ==
              "2026-12-27T22:00:00+00:00",
              "touch timestamps are stored")
        resumed = jog_record.calib_state_from_progress(data)
        check(resumed["index"] == 0,
              "resume points at the first incomplete corner "
              "(corner1), not the stored sequence index")
        check(resumed["stage"] == "corners",
              "resume stage is corners")
        check(len(resumed["touches"]["corner3"]) == 2,
              "resumed corner3 keeps both touches")
        # Averaging must accept the timestamped triples.
        full = {"index": 0, "stage": "corners",
                "center_target": None,
                "touches": {
                    name: [_touch(XYZ8, "t1"), _touch(XYZ8, "t2")]
                    for name, _ in jog_record.CALIB_CORNERS}}
        jog_record.save_calibration_progress(full, path)
        data = jog_record.load_calibration_progress(path)
        resumed = jog_record.calib_state_from_progress(data)
        check(resumed["stage"] == "centre",
              "all corners stored -> resume lands on centre")
        averaged = jog_record.average_calib_touches(
            resumed["touches"])
        check(averaged is not None and
              averaged["corner1"][0][:3] == XYZ8[:3],
              "resumed touches average correctly")
        jog_record.clear_calibration_progress(path)
        check(not path.is_file(), "clear removes the file")
        check(jog_record.load_calibration_progress(path)
              is None, "cleared progress loads as None")
        path.write_text("{not json", encoding="utf-8")
        check(jog_record.load_calibration_progress(path)
              is None, "corrupt progress file loads as None")
        path.write_text('{"touches": {"corner9": []}}',
                        encoding="utf-8")
        check(jog_record.load_calibration_progress(path)
              is None, "unknown corner name loads as None")


def test_next_incomplete():
    print("test_v42: next_incomplete_corner")
    check(jog_record.next_incomplete_corner({}) == 0,
          "empty -> corner1")
    one = {"corner1": [1, 2], "corner3": [1, 2]}
    check(jog_record.next_incomplete_corner(one) == 1,
          "corner1+3 done -> corner2 is next")
    full = {name: [1, 2]
            for name, _ in jog_record.CALIB_CORNERS}
    check(jog_record.next_incomplete_corner(full) is None,
          "all done -> None")


class FakeBridge:
    """Minimal bridge double for guided_touch tests."""

    is_sim = False

    def __init__(self, ki_on_move=None):
        self.positions = None   # _drain() ignores its queue
        self.points = None
        self.failures = None
        self._pos = [200000, 0, 40000, -103476, 0, 0, 0, 0]
        self.sent = []
        self._point = None
        self._moves = 0
        self._ki_on_move = ki_on_move

    @staticmethod
    def _drain(q):
        pass

    def current_position(self):
        return list(self._pos)

    def send(self, command):
        self.sent.append(command)
        parts = command.split()
        if parts[0] == "MOVE":
            self._moves += 1
            if self._ki_on_move is not None and \
                    self._moves == self._ki_on_move:
                raise KeyboardInterrupt
            dx, dy, dz = (int(parts[1]), int(parts[2]),
                          int(parts[3]))
            self._pos[0] += dx * 1000
            self._pos[1] += dy * 1000
            self._pos[2] += dz * 1000
        elif parts[0] == "MARK":
            self._point = (list(self._pos), list(JOINTS8))
        return True

    def wait_position(self, timeout=None):
        return list(self._pos)

    def wait_point(self, timeout=None):
        return self._point


def _scripted_answers(answers):
    it = iter(answers)
    return lambda prompt: next(it)


def test_guided_touch_u_and_a():
    print("test_v42: guided_touch 'u' / 'a' / interrupt")
    real_ask = jog_record._ask
    try:
        # 'a': abort after the first 5mm step - lift, no MARK.
        bridge = FakeBridge()
        jog_record._ask = _scripted_answers(["a"])
        result = jog_record.guided_touch(bridge)
        check(result is None, "'a' aborts the touch (None)")
        check("MARK" not in bridge.sent,
              "'a' records nothing (no MARK sent)")
        check(bridge.sent[-1] == "MOVE 0 0 10",
              "'a' lifts 10mm at the end")
        check(bridge._pos[2] == 40000 - 5000 + 10000,
              "'a' ends 5mm above the start height")

        # 'u' then 'y': raise 1mm, re-ask, confirm - the
        # MARK must be at start -5 +1 = -4mm.
        bridge = FakeBridge()
        jog_record._ask = _scripted_answers(["u", "y"])
        result = jog_record.guided_touch(bridge)
        check(result is not None, "'u' then 'y' records")
        check("MOVE 0 0 1" in bridge.sent,
              "'u' sent the +1mm raise")
        check(result[0][2] == 40000 - 4000,
              "touch recorded 1mm higher after the raise")
        check(bridge._pos[2] == 40000 - 4000 + 10000,
              "lift after the recorded touch")

        # KeyboardInterrupt DURING a descent MOVE (the v41
        # program-killer): touch aborts, lift attempted, no
        # exception escapes.
        bridge = FakeBridge(ki_on_move=3)
        jog_record._ask = _scripted_answers(["", ""])
        try:
            result = jog_record.guided_touch(bridge)
            escaped = False
        except KeyboardInterrupt:
            result = "escaped"
            escaped = True
        check(not escaped and result is None,
              "interrupt during MOVE aborts the touch, "
              "nothing escapes")
        check("MARK" not in bridge.sent,
              "interrupted touch records nothing")
    finally:
        jog_record._ask = real_ask


def test_gotoxyz_and_speed():
    print("test_v42: gotoxyz + runtime speed (SimBridge)")
    bridge = sim_bridge.SimBridge(speed=10)
    bridge.wait_ready()
    pos = jog_record.do_gotoxyz(bridge, HOME5,
                                "gotoxyz 229.1 0 64.3")
    check(pos is not None, "gotoxyz in-box returns a position")
    check(bridge._pos[:3] == [229100, 0, 64300],
          "gotoxyz arrived at the absolute target")
    sent_before = len(bridge.sent)
    pos = jog_record.do_gotoxyz(bridge, HOME5,
                                "gotoxyz 900 0 64.3")
    check(pos is None, "gotoxyz out-of-box refused")
    check(not any(s.startswith("GOTO")
                  for s in bridge.sent[sent_before:]),
          "out-of-box gotoxyz sent NO GOTO")
    check(jog_record.do_gotoxyz(bridge, HOME5,
                                "gotoxyz 1 2") is None,
          "gotoxyz bad format refused")
    check(jog_record.do_speed(bridge, "speed 50", 10) == 50,
          "speed 50 accepted")
    check(bridge.speed == 50, "sim bridge speed updated")
    check("SPEED 50" in bridge.sent, "SPEED sent natively")
    check(jog_record.do_speed(bridge, "speed 0", 50) is None,
          "speed 0 rejected")
    check(jog_record.do_speed(bridge, "speed abc", 50)
          is None, "speed garbage rejected")
    check(bridge.speed == 50,
          "rejected speeds leave the speed unchanged")


def test_rehearsal():
    print("test_v42: full unattended sim+script rehearsal")
    hand_dir = Path(__file__).resolve().parent
    script_text = ("# v42 rehearsal\n"
                   "speed 25\n"
                   "gotoxyz 229.1 0 64.3\n"
                   "session\n"
                   "calib\n"
                   "draw2\n")
    with tempfile.TemporaryDirectory() as td:
        script = Path(td) / "rehearsal_v42.txt"
        script.write_text(script_text, encoding="utf-8")
        try:
            proc = subprocess.run(
                [sys.executable, str(hand_dir / "jog_record.py"),
                 "--sim", "--script", str(script)],
                stdin=subprocess.DEVNULL,
                capture_output=True, text=True, timeout=300,
                cwd=str(hand_dir))
        except subprocess.TimeoutExpired:
            check(False, "v42 rehearsal TIMED OUT (blocked "
                         "on a prompt?)")
            return
        out = proc.stdout + proc.stderr
        check(proc.returncode == 0,
              f"rehearsal exit code 0 (got {proc.returncode})")
        check("SCRIPT DONE" in out, "script ran to the end")
        check("Speed set to 25%" in out,
              "runtime speed change ran inside the script")
        check("(gotoxyz)" in out,
              "gotoxyz ran inside the script")
        check("SESSION SUMMARY" in out,
              "session checklist ran inside the script")
        check("DRAW2 DONE" in out, "draw2 completed")


def main():
    test_version_and_native_markers()
    test_progress_persistence()
    test_next_incomplete()
    test_guided_touch_u_and_a()
    test_gotoxyz_and_speed()
    test_rehearsal()
    print()
    if FAILURES:
        print(f"test_v42: {len(FAILURES)} FAILURE(S):")
        for label in FAILURES:
            print(f"  - {label}")
        return 1
    print("test_v42: all checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
