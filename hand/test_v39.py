"""Tests for v39 (no robot): the research-driven upgrade.

Covers: the kinematics module (FK verified against the
three recorded hardware poses, analytic IK round-trips,
reachability pre-flight, planner duration model), the FK
cross-check latch, the [live] line joint parsing (new and
old formats), the native v39 source markers (corrected
ShowTorque signature, JGOTO/GetJaw/JawMetric/ShowPositErr/
GetMotionStatus exports), the SimBridge v39 commands, the
sim guided-touch auto-confirm, the draw2 pre-flight
aborts (unreachable sheet + FK divergence gate), and the
unattended --sim --script regression: calib + draw2 must
run to completion with stdin closed and NO --yes (this is
the run that used to hang forever on the pencil-guard
prompt).
Run: python3 hand/test_v39.py
"""

import io
import math
import random
import subprocess
import sys
import tempfile
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import jog_record  # noqa: E402
import smart  # noqa: E402
import smart_kinematics as kin  # noqa: E402
import test_v35  # noqa: E402
from sim_bridge import SimBridge  # noqa: E402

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


def test_fk_known_poses():
    mm, deg = kin.self_test()
    check(mm <= 0.5,
          f"FK self-test vs recorded poses <= 0.5mm ({mm:.3f})")
    check(deg <= 0.01,
          f"FK pitch vs recorded poses <= 0.01deg ({deg:.4f})")
    for name, pose in kin.KNOWN_POSES.items():
        x, y, z, pitch, roll = kin.fk(pose["joints"])
        err = math.dist((x, y, z), pose["xyz"])
        check(err <= 0.5, f"FK {name} within 0.5mm ({err:.3f})")
        check(abs(pitch - pose["pitch"]) <= 0.01,
              f"FK {name} pitch matches")


def test_fk_planar_agreement():
    rng = random.Random(39)
    worst = 0.0
    for _ in range(500):
        j = [rng.uniform(-155, 155), rng.uniform(-125, 40),
             rng.uniform(-130, 130), rng.uniform(-130, 130),
             rng.uniform(-570, 570)]
        a = kin.fk(j)
        b = kin.fk_planar(j)
        worst = max(worst, math.dist(a[:3], b[:3]),
                    abs(a[3] - b[3]))
    check(worst <= 0.01,
          f"matrix FK == planar FK on a grid ({worst:.4f})")


def test_ik():
    for name, pose in kin.KNOWN_POSES.items():
        sol = kin.ik(pose["xyz"][0], pose["xyz"][1],
                     pose["xyz"][2], pose["pitch"], 0.0)
        check(sol is not None, f"IK solves {name}")
        if sol is None:
            continue
        worst = max(abs(sol[i] - pose["joints"][i])
                    for i in range(5))
        check(worst <= 0.01,
              f"IK {name} reproduces recorded joints "
              f"({worst:.4f}deg)")
    rng = random.Random(7)
    solved = 0
    worst = 0.0
    for _ in range(1000):
        j = [rng.uniform(-150, 150), rng.uniform(-125, 40),
             rng.uniform(-130, 130), rng.uniform(-130, 130),
             rng.uniform(-300, 300)]
        x, y, z, pitch, roll = kin.fk(j)
        sol = kin.ik(x, y, z, pitch, roll, reference=j)
        if sol is None:
            continue
        solved += 1
        b = kin.fk(sol)
        dp = abs((b[3] - pitch + 180.0) % 360.0 - 180.0)
        worst = max(worst, math.dist((x, y, z), b[:3]) + dp)
    check(solved == 1000,
          f"IK round-trip solves every grid pose ({solved})")
    check(worst <= 0.01,
          f"IK round-trip worst error <= 0.01 ({worst:.4f})")


def test_check_pose():
    ok, reason = kin.check_pose(229.219, 0.0, 30.289,
                                -113.476, 0.0)
    check(ok and reason == "reachable",
          "corner1 pose is reachable")
    ok, _ = kin.check_pose(169.030, 0.0, 504.328, -63.548, 0.0)
    check(ok, "home pose is reachable (J2=-120 in range)")
    ok, reason = kin.check_pose(900.0, 0.0, 300.0, -90.0, 0.0)
    check(not ok and "908" in reason,
          "far pose blocked as 908-like")
    bad = kin.within_limits([0.0, 100.0, 0.0, 0.0, 0.0])
    check(len(bad) == 1 and "J2" in bad[0],
          "within_limits flags J2=+100 (inferred range)")


def test_duration_model():
    check(abs(kin.speed_factor(50) - 0.65) < 1e-9,
          "speed factor f(50) = 0.65")
    home = kin.KNOWN_POSES["home"]["joints"]
    near1 = kin.KNOWN_POSES["near1"]["joints"]
    t50 = kin.predict_duration_s(home, near1, 50)
    t100 = kin.predict_duration_s(home, near1, 100)
    t10 = kin.predict_duration_s(home, near1, 10)
    check(0.5 < t50 < 60.0,
          f"duration estimate sane ({t50:.1f}s)")
    check(t100 < t50 < t10,
          "duration decreases as speed percent rises")
    check(kin.predict_duration_s(home, home, 50) == 0.0,
          "zero move takes zero time")


def test_fk_cross_check():
    fc = kin.FkCrossCheck()
    home = kin.KNOWN_POSES["home"]
    for _ in range(10):
        err = fc.feed(home["joints"], home["xyz"])
    check(err is not None and err <= 0.5,
          "consistent samples give ~0 divergence")
    check(not fc.diverged and fc.events == 0,
          "no divergence on consistent samples")
    bad_xyz = (home["xyz"][0] + 50.0, home["xyz"][1],
               home["xyz"][2])
    for _ in range(4):
        fc.feed(home["joints"], bad_xyz)
    check(not fc.diverged, "4 bad samples do not latch yet")
    fc.feed(home["joints"], bad_xyz)
    check(fc.diverged and fc.events == 1,
          "5th bad sample latches the divergence")
    for _ in range(3):
        fc.feed(home["joints"], home["xyz"])
    check(not fc.diverged, "good samples clear the latch")


def test_live_re():
    new = ("[live] X=229.1 Y=0.0 Z=64.3 Pitch=-103.51 "
           "J1=0.00 J2=-19.53 J3=99.44 J4=23.61 J5=0.00 "
           "MS=1 PE=n/a TQ=n/a")
    m = jog_record.LIVE_RE.search(new)
    check(m is not None, "new [live] line parses")
    if m:
        joints = [float(m.group(i)) for i in range(5, 10)]
        check(abs(joints[1] - (-19.53)) < 0.01
              and abs(joints[2] - 99.44) < 0.01,
              "new [live] joints land in the right groups")
    old = "[live] X=1.0 Y=2.0 Z=3.0 Pitch=-63.55"
    m2 = jog_record.LIVE_RE.search(old)
    check(m2 is not None and m2.group(5) is None,
          "old [live] line still parses, joints absent")


def test_native_markers():
    cpp = (Path(__file__).resolve().parent.parent /
           "cpp" / "probe.cpp").read_text(encoding="utf-8")
    check("native probe v43" in cpp, "native banner is v43")
    check('"?ShowTorque@@YAHEP6AXPAX@Z@Z"' in cpp,
          "ShowTorque resolved by its real mangled name")
    check("showTorque((unsigned char)'A'" in cpp,
          "ShowTorque called with the group argument")
    for name in ("?MoveJoint@@YAHPADF0F@Z",
                 "?GetJaw@@YAHPAF0@Z",
                 "?JawMetric@@YAHF@Z",
                 "?ShowPositErr@@YAHP6AXPAX@Z@Z",
                 "?GetMotionStatus@@YAHH@Z"):
        check(name in cpp, f"v39 export resolved: {name}")
    for cmd in ('"JGOTO"', '"JAW"', '"GRIPMM"'):
        check(cmd in cpp, f"native command present: {cmd}")
    check("b[0] / 1000.0, b[1] / 1000.0" in cpp,
          "[live] joints print from array2[0] (off-by-one "
          "fixed)")


def test_sim_bridge_v39_commands():
    sim = SimBridge()
    check(sim.is_sim, "sim bridge flags itself")
    check(sim.synthetic_touch_z_um() == 30000,
          "synthetic touch height is the sheet Z")
    sim.send("GRIPMM 25")
    check(sim.jaw_mm == 25, "GRIPMM sets the sim jaw width")
    sim.send("OPEN")
    check(sim.jaw_mm == 70, "OPEN sets the sim jaw to 70mm")
    sim.send("CLOSE")
    check(sim.jaw_mm == 0, "CLOSE sets the sim jaw to 0mm")
    before = list(sim._pos)
    sim.send("JGOTO 229143 0 64320 -103512 0")
    check(sim._pos[:5] == [229143, 0, 64320, -103512, 0]
          and sim._pos != before,
          "JGOTO moves the sim TCP to the target")


def test_sim_guided_touch_no_prompt():
    sim = SimBridge()
    sim._pos = [230000, 0, 45000, -113476, 0, 0, 0, 0]

    def forbidden(prompt):
        raise AssertionError("prompt asked in sim mode")

    old_ask = jog_record._ask
    jog_record._ask = forbidden
    try:
        out = io.StringIO()
        with redirect_stdout(out):
            result = jog_record.guided_touch(sim)
    finally:
        jog_record._ask = old_ask
    check(result is not None,
          "sim guided touch returns a touch without asking")
    check("auto-confirm" in out.getvalue(),
          "sim touch prints the auto-confirm note")
    if result is not None:
        check(abs(result[0][2] - 30000) <= 1000,
              "sim touch lands within 1mm of the sheet Z")


def _draw2_with_bridge(bridge, tmp, calib_path):
    old_cal = jog_record.CALIBRATION_FILE
    old_prev = jog_record.PATH_PREVIEW_FILE
    jog_record.CALIBRATION_FILE = calib_path
    jog_record.PATH_PREVIEW_FILE = Path(tmp) / "prev.svg"
    try:
        out = io.StringIO()
        with redirect_stdout(out):
            pos = jog_record.draw2_calibrated(
                bridge, test_v35.Args(), 15)
        return pos, out.getvalue()
    finally:
        jog_record.CALIBRATION_FILE = old_cal
        jog_record.PATH_PREVIEW_FILE = old_prev


def test_draw2_preflight_unreachable():
    with tempfile.TemporaryDirectory() as tmp:
        # a sheet the arm cannot reach: origin 900mm out
        import random as _r
        rng = _r.Random(42)
        _ = rng
        corners_um = [[900000, 0, 30000, -113476, 0],
                      [1110000, 0, 30000, -113476, 0],
                      [1110000, 297000, 30000, -113476, 0],
                      [900000, 297000, 30000, -113476, 0]]
        centre = (1005.0, 148.5, 30.0)
        calib = smart.make_calibration(
            corners_um, [-113476] * 4, [0] * 4,
            center_measured_mm=centre)
        calib_path = Path(tmp) / "calibration.json"
        smart.save_calibration(calib_path, calib)
        bridge = test_v35.FakeBridge("done")
        pos, text = _draw2_with_bridge(bridge, tmp, calib_path)
        check(pos is None, "unreachable sheet: draw2 refuses")
        check("pre-flight" in text,
              "unreachable sheet: pre-flight abort printed")
        check(not any(s.startswith("PATH")
                      for s in bridge.sent),
              "unreachable sheet: no PATH was sent")


def test_draw2_preflight_fk_gate():
    with tempfile.TemporaryDirectory() as tmp:
        calib_path, _calib = test_v35.synthetic_calibration(tmp)
        bridge = test_v35.FakeBridge("done")
        fc = kin.FkCrossCheck()
        home = kin.KNOWN_POSES["home"]
        bad = (home["xyz"][0] + 50.0, home["xyz"][1],
               home["xyz"][2])
        for _ in range(6):
            fc.feed(home["joints"], bad)
        assert fc.diverged
        bridge.fk_check = fc
        pos, text = _draw2_with_bridge(bridge, tmp, calib_path)
        check(pos is None, "FK diverged: draw2 refuses")
        check("DIVERGED" in text,
              "FK diverged: pre-flight gate printed")
        check(not any(s.startswith("PATH")
                      for s in bridge.sent),
              "FK diverged: no PATH was sent")


def test_sim_script_unattended():
    """The regression test for the reported hang: calib +
    draw2 in --sim --script mode, stdin CLOSED, no --yes.
    Must finish (SCRIPT DONE + PENCIL GUARD OK + DRAW2
    DONE) well inside the timeout; a hang fails here."""
    hand_dir = Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory() as tmp:
        script = Path(tmp) / "cmds.txt"
        script.write_text("calib\ndraw2\n", encoding="utf-8")
        try:
            proc = subprocess.run(
                [sys.executable, str(hand_dir / "jog_record.py"),
                 "--sim", "--script", str(script)],
                stdin=subprocess.DEVNULL,
                capture_output=True, text=True, timeout=180,
                cwd=str(hand_dir))
        except subprocess.TimeoutExpired:
            check(False, "sim+script run TIMED OUT (blocked "
                         "on a prompt?)")
            return
        out = proc.stdout + proc.stderr
        check(proc.returncode == 0,
              f"sim+script exit code 0 (got "
              f"{proc.returncode})")
        check("SCRIPT DONE" in out, "script ran to the end")
        check("centre check" in out or "ACCEPTED" in out,
              "calib completed incl. centre check")
        check("PENCIL GUARD OK" in out,
              "pencil guard passed synthetically")
        check("DRAW2 DONE" in out, "draw2 completed")
        check("Touching?" not in out,
              "no touch prompt was ever printed-and-waited")


def test_version_markers():
    check(jog_record.VERSION == "v43", "jog_record is v43")


def main():
    test_fk_known_poses()
    test_fk_planar_agreement()
    test_ik()
    test_check_pose()
    test_duration_model()
    test_fk_cross_check()
    test_live_re()
    test_native_markers()
    test_sim_bridge_v39_commands()
    test_sim_guided_touch_no_prompt()
    test_draw2_preflight_unreachable()
    test_draw2_preflight_fk_gate()
    test_sim_script_unattended()
    test_version_markers()
    total = PASS + FAIL
    print(f"v39 tests: {PASS}/{total} passed, {FAIL} failed")
    for f in FAILURES[:20]:
        print(f"  FAIL: {f}")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
