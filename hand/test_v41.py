"""Tests for v41 (no robot): research round 3 + guided
session checklist + planner-model timing.

Covers: version pins; the native TQPROBE pass-2 dwell
markers; kin.path_duration_estimate (segment sums vs
predict_duration_s, start5 approach segment, unreachable
point -> (None, [])); the reader-thread regexes for the
TQPROBE DONE / per-arg / HOMESW lines; the v41 COLLISION
counting fix (one count per trip, source-gated); the
extracted do_jteach() against the SimBridge (ok / error);
run_session_checklist end-to-end in sim (steps 1-3
results + summary, no stdin reads anywhere in the flow);
and the full unattended --sim --script rehearsal:
session -> calib -> draw2 -> jteach -> torqueprobe ->
homesw -> explain, stdin CLOSED, asserting SCRIPT DONE,
the SESSION SUMMARY, DRAW2 PLAN and the PLANNER MODEL
CHECK lines.

Run: python3 hand/test_v41.py
"""

import io
import re
import subprocess
import sys
import tempfile
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import jog_record
import sim_bridge
import smart_kinematics as kin

FAILURES = []


def check(cond, label):
    if cond:
        print(f"  ok: {label}")
    else:
        FAILURES.append(label)
        print(f"  FAIL: {label}")


NEAR1 = {"name": "near1",
         "xyz_um": [229143, 0, 64320, -103512, 0, 0, 0, 0],
         "joints_mdeg": [0, -19531, 99435, 23608, 0, 0, 0, 0],
         "time": "test"}
HOME5 = [169030, 0, 504328, -63548, 0]


def test_version_and_native_markers():
    print("test_v41: version + native markers")
    check(jog_record.VERSION == "v42", "jog_record is v42")
    cpp = (Path(__file__).resolve().parent.parent /
           "cpp" / "probe.cpp").read_text(encoding="utf-8",
                                          errors="replace")
    check("native probe v42" in cpp, "native banner is v42")
    check("TQPROBE pass 2" in cpp and "1500" in cpp,
          "native TQPROBE has the 1500ms second dwell pass")
    check("kDwells" in cpp, "native TQPROBE dwell table")


def test_path_duration_estimate():
    print("test_v41: path_duration_estimate")
    corner = [229219, 0, 30289, -113476, 0]
    total, segs = kin.path_duration_estimate(
        [HOME5, NEAR1["xyz_um"][:5]], 10)
    j_home = kin.ik(169.030, 0.0, 504.328, -63.548, 0.0)
    j_near = kin.ik(229.143, 0.0, 64.320, -103.512, 0.0)
    expect = kin.predict_duration_s(j_home, j_near, 10)
    check(total is not None and len(segs) == 1,
          "one segment for two points")
    check(abs(segs[0] - expect) < 1e-9,
          "segment equals predict_duration_s of the IK pair")
    total2, segs2 = kin.path_duration_estimate(
        [NEAR1["xyz_um"][:5], corner], 15, start5=HOME5)
    check(total2 is not None and len(segs2) == 2,
          "start5 adds the approach segment")
    check(abs(total2 - sum(segs2)) < 1e-9,
          "total is the segment sum")
    bad, bad_segs = kin.path_duration_estimate(
        [[5000 * 1000, 0, 0, -90000, 0]], 10)
    check(bad is None and bad_segs == [],
          "unreachable point -> (None, []), never a fake 0")


def test_reader_regexes():
    print("test_v41: reader regexes")
    m = jog_record.TQPROBE_DONE_RE.search(
        "TQPROBE DONE best_arg=0 restored_arg=0 monitor=ON")
    check(m and int(m.group(1)) == 0 and m.group(3) == "ON",
          "TQPROBE DONE line parses")
    m = jog_record.TQPROBE_DONE_RE.search(
        "TQPROBE DONE best_arg=-1 restored_arg=65 monitor=OFF")
    check(m and int(m.group(1)) == -1,
          "TQPROBE DONE no-callback verdict parses")
    m = jog_record.TQPROBE_ARG_RE.search(
        "TQPROBE arg=65 return=1 callbacks=12 raw=1,2,3")
    check(m and int(m.group(3)) == 12,
          "TQPROBE per-arg line parses")
    m = jog_record.HOMESW_RE.search(
        "HOMESW updates=3 last8=1,1,1,1,1,0,0,0 (raw...)")
    check(m and int(m.group(1)) == 3 and
          m.group(2).split(",") == ["1"] * 5 + ["0"] * 3,
          "HOMESW line parses")


def test_collision_counting_fix():
    print("test_v41: COLLISION counting fix (source)")
    src = Path(jog_record.__file__).read_text(
        encoding="utf-8", errors="replace")
    check('stripped.startswith("COLLISION source=")' in src,
          "collision counter is gated on the trip line")
    check("count each EVENT once" in src,
          "fix is documented at the site")


def test_do_jteach_sim():
    print("test_v41: do_jteach via SimBridge")
    bridge = sim_bridge.SimBridge()
    out = io.StringIO()
    with redirect_stdout(out):
        result = jog_record.do_jteach(bridge, [NEAR1], "near1")
    check(result == "ok", "jteach near1 -> ok in sim")
    check("JTEACH OK" in out.getvalue(),
          "read-back verdict printed")
    out = io.StringIO()
    with redirect_stdout(out):
        result = jog_record.do_jteach(bridge, [NEAR1], "nope")
    check(result == "error", "unknown point -> error")


def test_session_checklist_sim():
    print("test_v41: session checklist in sim")
    bridge = sim_bridge.SimBridge()
    out = io.StringIO()
    with redirect_stdout(out):
        ok = jog_record.run_session_checklist(bridge, [NEAR1])
    text = out.getvalue()
    check(ok is True, "checklist completes")
    check("SESSION STEP 1 RESULT" in text and
          "arg=0" in text, "step 1 reports the working arg")
    check("SESSION STEP 2 RESULT" in text and
          "updates=3" in text, "step 2 reports homesw")
    check("SESSION STEP 3 RESULT: jteach near1 -> ok"
          in text, "step 3 reports jteach ok")
    check("SESSION SUMMARY" in text and
          "torqueprobe=arg=0" in text and
          "homesw=updates=3" in text and
          "jteach=ok" in text, "summary line carries all "
          "three results")
    src = Path(jog_record.__file__).read_text(
        encoding="utf-8", errors="replace")
    body = src[src.index("def run_session_checklist"):
               src.index("def draw2_calibrated")]
    check("input(" not in body and "_ask(" not in body,
          "checklist never reads stdin (script-safe)")
    body = src[src.index("def do_jteach"):
               src.index("def _wait_queue")]
    check("input(" not in body and "_ask(" not in body,
          "do_jteach never reads stdin")


def test_sim_script_rehearsal_v41():
    """The full v41 unattended rehearsal: session first,
    then the v39 sequence, stdin CLOSED, no --yes."""
    print("test_v41: unattended sim+script rehearsal")
    hand_dir = Path(__file__).resolve().parent
    # Fresh sim fixtures: main() only creates the synthetic
    # library/calibration when the files are absent, and a
    # stale points_library_sim.json from an older version
    # lacks near1 (the v41 checklist teaches it). These are
    # sim scratch files by design (never shipped, never the
    # real library), so removing them is safe.
    root = hand_dir.parent
    for name in ("points_library_sim.json",
                 "calibration_sim.json"):
        (root / name).unlink(missing_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        script = Path(tmp) / "cmds.txt"
        script.write_text(
            "session\ncalib\ndraw2\njteach near1\n"
            "torqueprobe\nhomesw\nexplain 561\n",
            encoding="utf-8")
        try:
            proc = subprocess.run(
                [sys.executable, str(hand_dir / "jog_record.py"),
                 "--sim", "--script", str(script)],
                stdin=subprocess.DEVNULL,
                capture_output=True, text=True, timeout=300,
                cwd=str(hand_dir))
        except subprocess.TimeoutExpired:
            check(False, "v41 rehearsal TIMED OUT (blocked "
                         "on a prompt?)")
            return
        out = proc.stdout + proc.stderr
        check(proc.returncode == 0,
              f"rehearsal exit code 0 (got {proc.returncode})")
        check("SCRIPT DONE" in out, "script ran to the end")
        check("SESSION SUMMARY" in out,
              "session checklist ran inside the script")
        check("DRAW2 PLAN (planner model" in out,
              "draw2 printed the planner timing plan")
        check("PLANNER MODEL CHECK (draw)" in out,
              "draw2 printed predicted-vs-measured")
        check("DRAW2 DONE" in out, "draw2 completed")
        check("JTEACH OK" in out, "jteach verified")
        check("TQPROBE DONE" in out, "torqueprobe completed")
        check("HOMESW updates=" in out, "homesw completed")
        check("Time for homing elapsed" in out,
              "explain 561 answered from ERROR.H")


def main():
    test_version_and_native_markers()
    test_path_duration_estimate()
    test_reader_regexes()
    test_collision_counting_fix()
    test_do_jteach_sim()
    test_session_checklist_sim()
    test_sim_script_rehearsal_v41()
    print()
    if FAILURES:
        print(f"test_v41: {len(FAILURES)} FAILURE(S):")
        for f in FAILURES:
            print(f"  - {f}")
        return 1
    print("test_v41: all checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
