"""Tests for v43 (no robot): tip-frame model, session
guards, sheet model, torque regime gating, rehearsals.

Covers: version pins; the native v43 markers
(RefuseZeroLength, settle min-wait, torque regime, stall
6s); the zero/1cm offset solve (observable part exact,
|d| >= 66.52mm bound, the -0.75mm dtip_z consistency,
axial-only hypothesis falsified); tip FK/IK round-trips
over the sheet grid; the 10cm cross (old method ~9.5mm
modelled miss vs tip-IK < 0.15mm); the user's sheet model
(corner, axes, extents, 8mm inset); segmentation bow
(measured, <= ~0.5mm); Python guards (zero-length
refusal, residual print, pitch warning, sgoto/tippos on
SimBridge); CollisionWatch travel-regime gating; a small
Monte-Carlo run; and a full unattended sim+script
rehearsal (sgoto + refusal + calib + draw2).

Run: python3 hand/test_v43.py
"""

import contextlib
import io
import math
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import jog_record          # noqa: E402
import montecarlo_v43      # noqa: E402
import smart               # noqa: E402
import smart_kinematics as kin   # noqa: E402
import tip_frame           # noqa: E402
from sim_bridge import SimBridge  # noqa: E402

FAILURES = []


def check(cond, label):
    print(("  ok  " if cond else "FAIL  ") + label)
    if not cond:
        FAILURES.append(label)


def capture(fn, *args, **kwargs):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        out = fn(*args, **kwargs)
    return out, buf.getvalue()


def main():
    hand_dir = Path(__file__).resolve().parent
    repo = hand_dir.parent

    print("test_v43: version + native markers")
    check(jog_record.VERSION == "v43", "jog_record is v43")
    cpp = (repo / "cpp" / "probe.cpp").read_text(
        encoding="utf-8", errors="replace")
    check("native probe v43" in cpp, "native banner is v43")
    check("RefuseZeroLength" in cpp,
          "native zero-length guard present")
    check("(v43 guard)" in cpp, "native v43 REJECTED lines")
    check("settle min-wait" in cpp,
          "native settle min-wait present")
    check("travelRegime" in cpp,
          "native torque regime gate present")
    check(">= 6000" in cpp, "native stall threshold is 6s")
    check("3.0 * g_torqueThreshold" in cpp,
          "native travel-regime torque bar is 3x")

    print("test_v43: offset solve from the zero/1cm pair")
    d = tip_frame.default_offset()
    check(abs(math.sqrt(sum(v * v for v in d)) - 74.0) < 0.1,
          f"default |d| = 74.0mm (got "
          f"{math.sqrt(sum(v * v for v in d)):.2f})")
    check(abs(d[0] + 64.91) < 0.6 and abs(d[1] + 35.03) < 0.6
          and abs(d[2] - 5.97) < 0.6,
          f"default d = (-64.9, -35.0, +6.0) (got "
          f"{tuple(round(v, 1) for v in d)})")
    d0, o0 = tip_frame.offset_family(0.0)
    check(abs(math.sqrt(sum(v * v for v in o0)) - 66.52)
          < 0.05, "min-norm member |o| = 66.52mm (lower "
                  "bound on |d|)")
    try:
        tip_frame.lambda_for_magnitude(60.0)
        check(False, "|d| = 60mm must be impossible")
    except ValueError:
        check(True, "|d| = 60mm is impossible (< 66.52)")
    # the pair is reproduced exactly by the family: the
    # observable (perpendicular) part of (R2-R1)d must
    # equal dtip - dTCP in XY for every family member.
    tip_zero = tip_frame.tip_fk(tip_frame.ZERO_JOINTS, d)
    tip_cm = tip_frame.tip_fk(tip_frame.CM_JOINTS, d)
    dtip = tuple(tip_cm[i] - tip_zero[i] for i in range(3))
    check(abs(dtip[0] + 1.86) < 0.15 and
          abs(dtip[1] + 9.83) < 0.15,
          f"family reproduces dtip XY = (-1.86, -9.83) "
          f"(got ({dtip[0]:.2f}, {dtip[1]:.2f}))")
    check(abs(dtip[2] - tip_frame.DTIP_Z_CONSISTENT) < 0.1,
          f"dtip_z = -0.75mm consistency (got "
          f"{dtip[2]:.2f})")
    # pure-axial hypothesis: 74mm along the tool axis
    # predicts |dtip_xy| = 6.5mm, NOT 10mm -> falsified.
    # (The tool axis is column 2 of the DH end frame, so a
    # purely axial offset is d = (0, 0, 74) in end-frame
    # coordinates.)
    d_axial = (0.0, 0.0, 74.0)
    tz = tip_frame.tip_fk(tip_frame.ZERO_JOINTS, d_axial)
    tc = tip_frame.tip_fk(tip_frame.CM_JOINTS, d_axial)
    axial_xy = math.hypot(tc[0] - tz[0], tc[1] - tz[1])
    check(abs(axial_xy - 6.52) < 0.3,
          f"axial-only 74mm predicts |dtip_xy| = 6.52mm "
          f"(got {axial_xy:.2f}) - falsified vs 10.0mm")

    print("test_v43: tip FK/IK round-trips on the sheet")
    sheet = tip_frame.SheetModel()
    worst = 0.0
    ref = None
    for (s, w) in [(20, 20), (120, 20), (120, 120),
                   (20, 120), (150, 60), (60, 180)]:
        x, y = sheet.to_controller(float(s), float(w))
        solved = tip_frame.tip_ik((x, y, -5.0), -113.0, 0.0,
                                  d, reference=ref)
        check(solved is not None, f"tip_ik solves ({s},{w})")
        tip = tip_frame.tip_fk(solved[0], d)
        worst = max(worst, math.dist(tip, (x, y, -5.0)))
        ref = solved[0]
    check(worst < 0.05,
          f"tip round-trip worst {worst:.4f}mm < 0.05mm")

    print("test_v43: the 10cm cross, old vs new")
    tip_1cm = tip_frame.tip_fk(tip_frame.CM_JOINTS, d)
    cross = (tip_1cm[0] + 100.0 * tip_frame.SHEET_X_UNIT[0],
             tip_1cm[1] + 100.0 * tip_frame.SHEET_X_UNIT[1],
             tip_1cm[2])
    # OLD: the session's test-2 tool target, pitch -112.80
    j_old = kin.ik(144.1, -20.7, 24.4, -112.80, 0.0)
    miss_old = math.dist(tip_frame.tip_fk(j_old, d), cross)
    check(8.0 < miss_old < 11.0,
          f"old method modelled miss {miss_old:.2f}mm "
          f"(expect ~9.45)")
    solved = tip_frame.tip_ik(cross, -113.0, 0.0, d,
                              reference=tip_frame.CM_JOINTS)
    miss_new = math.dist(tip_frame.tip_fk(solved[0], d),
                         cross)
    check(miss_new < 0.15,
          f"tip-IK miss {miss_new:.3f}mm < 0.15mm")

    print("test_v43: sheet model from the user's data")
    check(sheet.corner1 == (151.2, 68.0), "corner1 (151.2, "
                                          "68.0)")
    cs = sheet.corners_controller()
    check(abs(math.dist(cs[0], cs[1]) - 297.0) < 0.2,
          "long edge = 297mm")
    check(abs(math.dist(cs[0], cs[3]) - 210.0) < 0.2,
          "short edge = 210mm")
    for (x, y) in sheet.inset_corners_controller():
        s, w = sheet.to_sheet(x, y)
        check(7.9 < s < 289.1 and 7.9 < w < 202.1,
              f"inset corner inside ({s:.1f}, {w:.1f})")
    rt = sheet.to_controller(*sheet.to_sheet(300.0, -50.0))
    check(math.dist(rt, (300.0, -50.0)) < 1e-6,
          "sheet transforms round-trip")

    print("test_v43: segmentation bow (measured)")
    sq = [(20.0, 20.0), (120.0, 20.0), (120.0, 120.0),
          (20.0, 120.0), (20.0, 20.0)]
    tip_pts = []
    for (s, w) in sq:
        x, y = sheet.to_controller(s, w)
        tip_pts.append((x, y, -5.0))
    tools = tip_frame.segment_tip_path(tip_pts, -113.0, 0.0,
                                       d)
    check(tools is not None and len(tools) >= 5,
          f"segmented path built ({len(tools or [])} pts)")
    worst_bow = 0.0
    prev = None
    pj = None
    for tool in tools:
        if prev is not None:
            for k in range(1, 10):
                f = k / 10.0
                mid = tuple(prev[a] + (tool[a] - prev[a]) * f
                            for a in range(3))
                j = kin.ik(mid[0], mid[1], mid[2], -113.0,
                           0.0, reference=pj)
                if j is None:
                    continue
                tip = tip_frame.tip_fk(j, d)
                s_m, w_m = sheet.to_sheet(tip[0], tip[1])
                worst_bow = max(
                    worst_bow,
                    montecarlo_v43._square_deviation(s_m, w_m))
                pj = j
        prev = tool
    check(worst_bow < 0.6,
          f"executed tip bow {worst_bow:.3f}mm < 0.6mm")

    print("test_v43: Python session guards (SimBridge)")
    home5 = [169030, 0, 504328, -63548, 0]
    check(jog_record.refuse_zero_length(home5, home5,
                                        "gotoxyz"),
          "zero-length refused at the current pose")
    check(not jog_record.refuse_zero_length(
        home5, [170030, 0, 504328, -63548, 0], "gotoxyz"),
        "1mm move is not refused")
    res = jog_record.print_residual(
        home5, [169500, 300, 504000, -63548, 0], "gotoxyz")
    check(res is not None and abs(res - 0.647) < 0.01,
          f"residual computed ({res})")
    bridge = SimBridge(speed=50, home_speed=50)
    bridge.wait_ready()
    start = bridge.current_position()
    n_sent = len(bridge.sent)
    pos, out = capture(jog_record.do_gotoxyz, bridge,
                       start[:5], "gotoxyz 169.03 0 504.328",
                       pitch_known=True)
    check(pos is None and "REFUSED" in out,
          "do_gotoxyz refuses a zero-length target")
    check(not any(s.startswith("GOTO")
                  for s in bridge.sent[n_sent:]),
          "no GOTO was sent for the refused move")
    pos, out = capture(jog_record.do_gotoxyz, bridge,
                       start[:5], "gotoxyz 229.1 0 64.3",
                       pitch_known=False)
    check(pos is not None and "home pitch" in out,
          "gotoxyz warns about the home pitch")
    check("RESIDUAL gotoxyz" in out,
          "gotoxyz prints its residual")
    pos, out = capture(jog_record.do_gotoxyz, bridge,
                       start[:5], "gotoxyz 230.1 0 64.3",
                       pitch_known=True)
    check("home pitch" not in out,
          "no pitch warning once pitch is set")
    pos, out = capture(jog_record.do_sgoto, bridge,
                       start[:5], "sgoto 100 50 20",
                       tip_frame.default_offset())
    check(pos is not None and "RESIDUAL sgoto TIP" in out,
          "sgoto moves and prints the tip residual")
    tip_line = [ln for ln in out.splitlines()
                if "RESIDUAL sgoto TIP" in ln]
    tip_res = float(tip_line[0].split("|d|=")[1]
                    .split("mm")[0]) if tip_line else 99.0
    check(tip_res < 1.5,
          f"sgoto tip residual {tip_res:.2f}mm < 1.5mm")
    tip, out = capture(jog_record.do_tippos, bridge,
                       tip_frame.default_offset())
    check(tip is not None and "Tip:" in out,
          "tippos prints the tip position")
    # SimBridge native-mirror: a raw zero-length GOTO is
    # refused by the bridge itself too.
    before = list(bridge._pos)
    bridge.send(f"GOTO {before[0]} {before[1]} "
                f"{before[2]} {before[3]} {before[4]}")
    check(list(bridge._pos) == before,
          "SimBridge refuses a raw zero-length GOTO")

    print("test_v43: CollisionWatch torque regime")
    base = smart.TorqueBaseline([1000.0] * 10)
    w_contact = smart.CollisionWatch(baseline=base)
    hit = None
    for i in range(3):
        hit = w_contact.feed({
            "t": i * 0.1, "pos": (0, 0, 0),
            "target": (100, 0, 0), "torque": 1200.0,
            "moving": True})
    check(hit is not None and hit[0] == "torque",
          "contact regime trips at 3 samples over thr")
    w_travel = smart.CollisionWatch(baseline=base)
    hit = None
    for i in range(5):
        hit = w_travel.feed({
            "t": i * 0.1, "pos": (0, 0, 0),
            "target": (100, 0, 0), "torque": 1200.0,
            "moving": True, "travel_regime": True})
    check(hit is None,
          "travel regime ignores 5 samples at 1.14x thr "
          "(the 27 Dec false-trip profile)")
    w_travel2 = smart.CollisionWatch(baseline=base)
    hit = None
    for i in range(5):
        hit = w_travel2.feed({
            "t": i * 0.1, "pos": (0, 0, 0),
            "target": (100, 0, 0), "torque": 4000.0,
            "moving": True, "travel_regime": True})
    check(hit is not None and hit[0] == "torque",
          "travel regime still trips at 5 samples over 3x")

    print("test_v43: Monte-Carlo smoke (small n)")
    mc = montecarlo_v43.run_placement(60, 4300, "method")
    check(mc["new"]["p95"] < 1.5,
          f"MC method p95 {mc['new']['p95']:.2f}mm < 1.5mm")
    check(mc["old"]["mean"] > 5.0,
          f"MC old mean {mc['old']['mean']:.1f}mm > 5mm")
    check(mc["undetected_over_2mm"] == 0,
          "MC: no undetected >2mm outcomes")

    print("test_v43: full unattended sim+script rehearsal")
    script_text = ("# v43 rehearsal\n"
                   "speed 25\n"
                   "gotoxyz 169.03 0 504.328\n"
                   "sgoto 100 50 20\n"
                   "tippos\n"
                   "session\n"
                   "calib\n"
                   "draw2\n")
    with tempfile.TemporaryDirectory() as td:
        script = Path(td) / "rehearsal_v43.txt"
        script.write_text(script_text, encoding="utf-8")
        try:
            proc = subprocess.run(
                [sys.executable,
                 str(hand_dir / "jog_record.py"),
                 "--sim", "--script", str(script)],
                capture_output=True, text=True, timeout=300,
                cwd=str(hand_dir), stdin=subprocess.DEVNULL)
            out = proc.stdout + proc.stderr
            check("REFUSED gotoxyz (v43 guard)" in out,
                  "rehearsal: zero-length gotoxyz refused")
            check("RESIDUAL sgoto TIP" in out,
                  "rehearsal: sgoto ran with tip residual")
            check("SCRIPT DONE" in out,
                  "rehearsal: script completed")
            check("DRAW2 DONE" in out,
                  "rehearsal: draw2 completed")
            check("SESSION SUMMARY" in out,
                  "rehearsal: session summary printed")
        except subprocess.TimeoutExpired:
            check(False, "v43 rehearsal TIMED OUT")

    print()
    if FAILURES:
        print(f"test_v43: {len(FAILURES)} FAILURE(S):")
        for f in FAILURES:
            print(f"  - {f}")
        return 1
    print("test_v43: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
