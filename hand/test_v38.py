"""Tests for v38 (no robot): standards SS6 items 1-7 plus
the preview / sim / self-check refinements (items 8-10).

Covers: per-point pass protocol + 50% segment cap, corner
speed cap math, calibration centre check residual, pencil
guard abort, alpha-beta estimator vs synthetic traces,
ISO 9283 verify statistics + verify_point on the sim
bridge, PATH PREVIEW (SVG + ASCII + margins), draw2
confirmation, sim-mode draw2 end-to-end with uniformity
report, and the startup self-check lines.
Run: python3 hand/test_v38.py
"""

import io
import math
import queue
import sys
import tempfile
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import jog_record  # noqa: E402
import smart  # noqa: E402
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


# ----------------------------------------------------------------
# 1+2: pass cap math
# ----------------------------------------------------------------

def test_pass_cap():
    square = [[0, 0, 0, 0, 0], [100000, 0, 0, 0, 0],
              [100000, 100000, 0, 0, 0], [0, 100000, 0, 0, 0],
              [0, 0, 0, 0, 0]]
    eff, notes = smart.capped_pass_values(
        square, [0, 3000, 3000, 3000, 0])
    check(eff == [0, 3000, 3000, 3000, 0],
          f"100mm sides: no cap needed ({eff})")
    check(not notes, "100mm sides: no clamp notes")
    # 4mm segments: cap = 2000um
    tiny = [[0, 0, 0, 0, 0], [4000, 0, 0, 0, 0],
            [4000, 4000, 0, 0, 0], [0, 0, 0, 0, 0]]
    eff, notes = smart.capped_pass_values(
        tiny, [3000, 3000, 3000, 3000])
    check(eff[1] == 2000 and eff[2] == 2000,
          f"4mm segments capped at 2000um ({eff})")
    check(any("50%" in n for n in notes), "cap is logged")
    check(eff[-1] == 0, "final point always fine (0)")
    # sub-500um cap collapses to fine
    micro = [[0, 0, 0, 0, 0], [800, 0, 0, 0, 0],
             [800, 800, 0, 0, 0], [0, 0, 0, 0, 0]]
    eff, _ = smart.capped_pass_values(micro, [3000] * 4)
    check(eff[1] == 0, f"cap below 500um becomes fine ({eff})")


def test_protocol_per_point():
    bridge = jog_record.JogBridge.__new__(jog_record.JogBridge)
    bridge.positions = queue.Queue()
    bridge.path_results = queue.Queue()
    bridge.collisions = queue.Queue()
    bridge.overshoots = queue.Queue()
    bridge.log_file = None
    sent = []

    def fake_send(command):
        sent.append(command)
        pts = [x for x in sent if x.startswith("PT")]
        if len(pts) == 3:
            bridge.path_results.put("PATH DONE")
            bridge.positions.put([1, 2, 3, 4, 5, 0, 0, 0])
        return True

    bridge.send = fake_send
    bridge.alive = lambda: True
    pts = [[0, 0, 0, 0, 0], [100000, 0, 0, 0, 0],
           [100000, 100000, 0, 0, 0]]
    result, _ = bridge.send_path(pts, 15, 3000,
                                 passes_um=[0, 3000, 0])
    check(result == "done", f"protocol result {result}")
    pt_lines = [x for x in sent if x.startswith("PT")]
    check(pt_lines[0].endswith(" 0"),
          f"PT1 carries fine pass: {pt_lines[0]}")
    check(pt_lines[1].endswith(" 3000"),
          f"PT2 carries via pass: {pt_lines[1]}")
    check(pt_lines[2].endswith(" 0"),
          f"PT3 final fine: {pt_lines[2]}")


# ----------------------------------------------------------------
# 6: corner speed cap
# ----------------------------------------------------------------

def test_corner_speed_cap():
    square = [[0, 0, 0, 0, 0], [100000, 0, 0, 0, 0],
              [100000, 100000, 0, 0, 0], [0, 100000, 0, 0, 0],
              [0, 0, 0, 0, 0]]
    passes = [0, 3000, 3000, 3000, 0]
    speed, caps, limiting = smart.capped_draw_speed(
        square, passes, 15)
    check(speed == 15, f"15% under the cap stays ({speed})")
    check(len(caps) == 3, f"3 corners capped ({len(caps)})")
    expected = math.sqrt(smart.A_LAT_MAX_MM_S2 * 3.0) / \
        smart.EFFECTIVE_FULL_SPEED_MM_S * 100.0
    check(abs(caps[0][1] - expected) < 0.1,
          f"cap = sqrt(a_lat*r) ({caps[0][1]:.1f} vs "
          f"{expected:.1f})")
    speed, caps, limiting = smart.capped_draw_speed(
        square, passes, 30)
    check(speed == int(expected),
          f"30% clamped to the corner cap ({speed})")
    check(limiting is not None, "limiting corner reported")
    # fine corners (pass 0) impose no cap
    speed, caps, _ = smart.capped_draw_speed(
        square, [0, 0, 0, 0, 0], 30)
    check(speed == 30 and not caps, "fine corners: no cap")


# ----------------------------------------------------------------
# 3: centre check
# ----------------------------------------------------------------

def _flat_calib(center_offset=(0.0, 0.0, 0.0)):
    corners = [(230.0, -105.0, 30.0), (440.0, -105.0, 30.0),
               (440.0, 192.0, 30.0), (230.0, 192.0, 30.0)]
    corners_um = [[int(v * 1000) for v in c] + [-113476, 0]
                  for c in corners]
    centre = tuple(sum(c[i] for c in corners) / 4.0 +
                   center_offset[i] for i in range(3))
    return smart.make_calibration(corners_um, [-113476] * 4,
                                  [0] * 4,
                                  center_measured_mm=centre)


def test_centre_check():
    calib = _flat_calib()
    check(calib["valid"], "exact centre: calibration valid")
    cc = calib["center_check"]
    check(cc["accepted"] and cc["residual_mm"] < 0.01,
          f"exact centre residual ~0 ({cc['residual_mm']})")
    check(calib["pencil_touch_z_mm"] == 30.0,
          "pencil touch Z stored from corner1")
    bad = _flat_calib((0.0, 0.0, 3.0))
    check(not bad["valid"], "centre +3mm Z: invalid")
    check(not bad["center_check"]["accepted"],
          "centre +3mm Z: check rejected")
    check(abs(bad["center_check"]["residual_mm"] - 3.0) < 0.01,
          "centre residual reported as 3mm")
    corners_um = [[230000, -105000, 30000, -113476, 0],
                  [440000, -105000, 30000, -113476, 0],
                  [440000, 192000, 30000, -113476, 0],
                  [230000, 192000, 30000, -113476, 0]]
    missing = smart.make_calibration(corners_um, [-113476] * 4,
                                     [0] * 4)
    check(not missing["valid"], "missing centre: invalid")
    check(missing["center_check"]["status"] == "missing",
          "missing centre recorded")


# ----------------------------------------------------------------
# 4: pencil guard (on the sim bridge, scripted touch answers)
# ----------------------------------------------------------------

def test_pencil_guard():
    point = [230000, -105000, 30000, -113476, 0]
    sim = SimBridge()
    answers = {"n": 0}

    def ask(prompt):
        answers["n"] += 1
        return "y" if sim._pos[2] <= 30000 else ""

    old_ask = jog_record._ask
    jog_record._ask = ask
    try:
        ok, measured, delta = jog_record.verify_touch_at_start(
            sim, point)
        check(ok and delta <= 2.0,
              f"guard passes at the true sheet Z (d={delta})")
        # pencil "changed": frame expects Z 5mm higher than
        # the sheet the touch actually finds
        sim2 = SimBridge()
        jog_record._ask = lambda prompt: \
            "y" if sim2._pos[2] <= 30000 else ""
        ok, measured, delta = jog_record.verify_touch_at_start(
            sim2, [230000, -105000, 35000, -113476, 0])
        check(not ok and abs(delta - 5.0) < 0.01,
              f"guard aborts on a 5mm pencil change (d={delta})")
    finally:
        jog_record._ask = old_ask


# ----------------------------------------------------------------
# 5: alpha-beta estimator
# ----------------------------------------------------------------

def test_alpha_beta():
    import random
    # constant velocity: converges and stays accurate
    est = smart.AlphaBetaEstimator()
    for i in range(30):
        est.feed(i * 0.1, (10.0 * i * 0.1 * 10, 0.0, 0.0))
    # position moved 10mm per 0.1s step = 100mm/s in X
    check(abs(est.vel[0] - 100.0) < 5.0,
          f"alpha-beta tracks 100mm/s ({est.vel[0]:.1f})")
    # noisy constant velocity: alpha-beta speed jitter must
    # beat raw finite differences
    rng = random.Random(7)
    est = smart.AlphaBetaEstimator()
    speeds_ab, speeds_raw = [], []
    prev = None
    for i in range(200):
        x = 20.0 * (i * 0.1) + rng.gauss(0, 0.2)
        est.feed(i * 0.1, (x, 0.0, 0.0))
        if i > 20:
            speeds_ab.append(est.vel[0])
        if prev is not None and i > 20:
            speeds_raw.append((x - prev) / 0.1)
        prev = x

    def std(vals):
        m = sum(vals) / len(vals)
        return math.sqrt(sum((v - m) ** 2 for v in vals) /
                         len(vals))
    check(std(speeds_ab) < std(speeds_raw),
          f"alpha-beta jitter {std(speeds_ab):.1f} < raw "
          f"{std(speeds_raw):.1f} mm/s")
    check(abs(sum(speeds_ab) / len(speeds_ab) - 20.0) < 2.0,
          "alpha-beta mean speed unbiased on noise")


# ----------------------------------------------------------------
# 7: verify statistics + verify_point
# ----------------------------------------------------------------

def test_verify():
    stats = smart.verify_stats(
        [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0)],
        (0, 0, 0), directions=[1, -1, 1, -1])
    check(abs(stats["ap_mm"]) < 1e-9, "AP 0 at the centroid")
    check(abs(stats["rp_mm"] - 1.0) < 1e-9,
          f"RP = l-bar + 3S = 1 ({stats['rp_mm']})")
    stats = smart.verify_stats(
        [(10.5, 0, 0), (9.5, 0, 0), (10, 0.5, 0), (10, -0.5, 0)],
        (10, 0, 0))
    check(abs(stats["ap_mm"]) < 1e-9, "AP 0, shifted cluster")
    check(abs(stats["rp_mm"] - 0.5) < 1e-9,
          f"RP 0.5 for a 0.5mm ring ({stats['rp_mm']})")
    sim = SimBridge()
    out = io.StringIO()
    with redirect_stdout(out):
        stats = jog_record.verify_point(
            sim, [230000, -105000, 30000, -113476, 0],
            sim._pos[:5], cycles=4)
    check(stats is not None and stats["n"] == 4,
          "verify_point runs 4 cycles on sim")
    check(stats["rp_mm"] < 0.01,
          f"sim verify RP ~0 (exact model) ({stats['rp_mm']})")
    check("VERIFY RESULT" in out.getvalue(),
          "verify prints the ISO-style result")


# ----------------------------------------------------------------
# 8: preview + draw2 confirmation
# ----------------------------------------------------------------

def test_preview_and_confirm():
    with tempfile.TemporaryDirectory() as tmp:
        calib_path, calib = test_v35.synthetic_calibration(tmp)
        old_cal = jog_record.CALIBRATION_FILE
        old_prev = jog_record.PATH_PREVIEW_FILE
        jog_record.CALIBRATION_FILE = calib_path
        jog_record.PATH_PREVIEW_FILE = Path(tmp) / "prev.svg"
        try:
            frame = smart.frame_from_calibration(calib)
            travel, draw, lift = smart.build_square_paths(
                frame, calib["mean_pitch_mdeg"],
                calib["mean_roll_mdeg"])
            passes, _ = smart.capped_pass_values(
                draw, [0, 3000, 3000, 3000, 0])
            prev = smart.path_preview(frame, travel, draw,
                                      lift, passes)
            check("<svg" in prev["svg"], "preview SVG built")
            check("#" in prev["ascii"], "preview ASCII built")
            m = prev["margins_mm"]
            check(abs(m["left_mm"] - 30.0) < 0.1 and
                  abs(m["bottom_mm"] - 30.0) < 0.1,
                  f"preview margins ({m})")
            check(all(v >= 20.0 for v in m.values()),
                  "all preview margins >= 20mm")
            # confirmation refused -> no motion at all
            sim = SimBridge()
            old_ask = jog_record._ask
            jog_record._ask = lambda prompt: "n"
            try:
                pos = jog_record.draw2_calibrated(
                    sim, test_v35.Args(), 15, confirm=True)
            finally:
                jog_record._ask = old_ask
            check(pos is None, "preview 'n' cancels draw2")
            check(not any(isinstance(x, tuple)
                          for x in sim.sent),
                  "cancelled draw2 sent no PATH")
            # confirmed -> draws, preview file written
            jog_record._ask = lambda prompt: "y"
            try:
                out = io.StringIO()
                with redirect_stdout(out):
                    pos = jog_record.draw2_calibrated(
                        sim, test_v35.Args(), 15, confirm=True)
            finally:
                jog_record._ask = old_ask
            check(pos is not None, "confirmed draw2 draws")
            check(jog_record.PATH_PREVIEW_FILE.is_file(),
                  "preview SVG saved to disk")
            check("SPEED UNIFORMITY" in out.getvalue(),
                  "sim draw2 prints the uniformity report")
        finally:
            jog_record.CALIBRATION_FILE = old_cal
            jog_record.PATH_PREVIEW_FILE = old_prev


# ----------------------------------------------------------------
# 9: sim calibration end-to-end
# ----------------------------------------------------------------

def test_sim_calibration():
    with tempfile.TemporaryDirectory() as tmp:
        old_cal = jog_record.CALIBRATION_FILE
        jog_record.CALIBRATION_FILE = Path(tmp) / "cal.json"
        try:
            sim = SimBridge()
            points = []
            out = io.StringIO()
            with redirect_stdout(out):
                ok = jog_record.finish_calibration(
                    sim, sim.synthetic_touches(), points,
                    Path(tmp) / "lib.json",
                    center_touch=sim.synthetic_center_touch())
            check(ok, "sim finish_calibration ok")
            calib = smart.load_calibration(
                jog_record.CALIBRATION_FILE)
            check(calib["valid"],
                  "sim calibration valid incl. centre check")
            check(calib["center_check"]["accepted"],
                  "sim centre check accepted")
            check(len(points) == 4, "sim corners saved")
        finally:
            jog_record.CALIBRATION_FILE = old_cal


# ----------------------------------------------------------------
# 10: self-check
# ----------------------------------------------------------------

def test_self_check():
    class A:
        speed = 10
        home_speed = 100
        travel_speed = 100
    out = io.StringIO()
    with redirect_stdout(out):
        jog_record.print_self_check(SimBridge(), A(), 15, [],
                                    sim=True)
    text = out.getvalue()
    check("SELF-CHECK" in text, "self-check header printed")
    check("torque" in text, "self-check covers torque")
    check("points saved: 0" in text, "self-check counts points")


def test_version_markers():
    check(jog_record.VERSION == "v43", "jog_record is v43")
    cpp = (Path(__file__).resolve().parent.parent /
           "cpp" / "probe.cpp").read_text(encoding="utf-8")
    check("native probe v43" in cpp, "native banner is v43")
    check("ptsPass" in cpp, "native per-point pass present")
    check("0.15 / dt" in cpp, "native alpha-beta present")


def main():
    test_pass_cap()
    test_protocol_per_point()
    test_corner_speed_cap()
    test_centre_check()
    test_pencil_guard()
    test_alpha_beta()
    test_verify()
    test_preview_and_confirm()
    test_sim_calibration()
    test_self_check()
    test_version_markers()
    total = PASS + FAIL
    print(f"v38 tests: {PASS}/{total} passed, {FAIL} failed")
    for f in FAILURES[:20]:
        print(f"  FAIL: {f}")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
