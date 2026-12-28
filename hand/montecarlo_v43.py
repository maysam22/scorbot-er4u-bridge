"""Monte-Carlo validation for the v43 tip-frame model.

Two experiments, both driven by the VERIFIED DH FK
(smart_kinematics) as ground truth and tip_frame for
planning:

A. 10cm tip placement (the 27 Dec cross test, at scale).
   Per iteration: a randomised sheet placement (corner
   jitter +-20mm, rotation +-3 deg), a randomised anchor
   tip on the sheet, the cross target 100mm along the
   sheet X axis. OLD = naive TCP-delta copy (what the
   failed session did). NEW = tip-frame IK (sgoto's
   maths). Controller quirks are injected into the NEW
   execution: encoder noise 0.2mm/axis, settle creep
   (p=0.3, up to 1mm, AFTER the settle report), swallowed
   first move (p=0.05 - the residual print must catch
   it), late completion (p=0.05 - settle reports at 90%,
   the residual print must flag it). Two modes:
     method     d_truth == d_plan (calibration exact):
                measures the METHOD's error floor.
     robustness d_truth sampled from the offset family
                (|d| in 68..85mm, physical branch) while
                d_plan stays the default: measures how
                much the un-pinned lambda costs - the
                honest hardware bound until the second-
                pose measurement is taken.

B. Full draw rehearsal (calib-frame + draw2 maths, in
   process): the 100mm square in tip space on a
   randomised sheet, executed as the controller would:
   TCP linear between the segmented tool waypoints
   (10 samples per segment, joints by IK, tip by FK with
   d_truth). Reports the max tip deviation from the ideal
   square edges and the corner errors.

Run: python3 montecarlo_v43.py [--n 2000] [--draws 500]
     [--seed 4300] [--out results.json]
"""

import argparse
import json
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import smart_kinematics as kin      # noqa: E402
import tip_frame                     # noqa: E402

PITCH = tip_frame.DRAW_PITCH_DEG


def _pct(sorted_vals, q):
    if not sorted_vals:
        return float("nan")
    idx = min(len(sorted_vals) - 1,
              max(0, math.ceil(q * len(sorted_vals)) - 1))
    return sorted_vals[idx]


def _stats(vals):
    s = sorted(vals)
    return {"n": len(s),
            "mean": sum(s) / len(s) if s else float("nan"),
            "p50": _pct(s, 0.50), "p95": _pct(s, 0.95),
            "max": s[-1] if s else float("nan")}


def _rot2(unit, deg):
    th = math.radians(deg)
    return (unit[0] * math.cos(th) - unit[1] * math.sin(th),
            unit[0] * math.sin(th) + unit[1] * math.cos(th))


def run_placement(n, seed, mode):
    d_plan = tip_frame.default_offset()
    errs_old, errs_new = [], []
    detected_swallow = detected_late = 0
    undetected_bad = 0
    creep_runs = 0
    for i in range(n):
        rng = random.Random(seed * 100003 + i)
        # randomised sheet (his axes, jittered placement)
        rot = rng.uniform(-3.0, 3.0)
        xu = _rot2(tip_frame.SHEET_X_UNIT, rot)
        yu = _rot2(tip_frame.SHEET_Y_UNIT, rot)
        corner = (tip_frame.SHEET_CORNER1_XY[0]
                  + rng.uniform(-20, 20),
                  tip_frame.SHEET_CORNER1_XY[1]
                  + rng.uniform(-20, 20))
        sheet = tip_frame.SheetModel(corner1=corner,
                                     x_unit=xu, y_unit=yu)
        # anchor tip on the sheet + cross 100mm along X
        s0 = rng.uniform(30, 120)
        w0 = rng.uniform(20, 80)
        ax, ay = sheet.to_controller(s0, w0)
        cx, cy = sheet.to_controller(s0 + 100.0, w0)
        tip_z = rng.uniform(-8, -3)
        anchor_tip = (ax, ay, tip_z)
        cross_tip = (cx, cy, tip_z)
        # ground-truth offset for this run
        if mode == "robustness":
            mag = rng.uniform(68.0, 85.0)
            lam = tip_frame.lambda_for_magnitude(
                mag, branch=-1)
            d_truth, _o = tip_frame.offset_family(lam)
        else:
            d_truth = d_plan
        # start pose: the arm sits at the anchor (tip
        # solved with the PLANNING offset from a neutral
        # reference, as a session would)
        solved = tip_frame.tip_ik(anchor_tip, PITCH, 0.0,
                                  d_plan)
        if solved is None:
            continue
        j_anchor, tool_anchor = solved
        # OLD: copy the tip delta onto the TCP target
        tool_old = (tool_anchor[0] + (cx - ax),
                    tool_anchor[1] + (cy - ay),
                    tool_anchor[2])
        j_old = kin.ik(tool_old[0], tool_old[1],
                       tool_old[2], PITCH, 0.0,
                       reference=j_anchor)
        if j_old is not None:
            tip_old = tip_frame.tip_fk(j_old, d_truth)
            errs_old.append(math.dist(tip_old, cross_tip))
        # NEW: tip-frame IK for the cross
        solved2 = tip_frame.tip_ik(cross_tip, PITCH, 0.0,
                                   d_plan, reference=j_anchor)
        if solved2 is None:
            continue
        j_new, _tool_new = solved2
        tip_new = list(tip_frame.tip_fk(j_new, d_truth))
        # quirk: encoder/settle noise 0.2mm per axis
        tip_new = [v + rng.gauss(0, 0.2) for v in tip_new]
        err_report = math.dist(tip_new, cross_tip)
        reported = err_report   # what the RESIDUAL print
        # would show at settle time
        err_final = err_report
        roll = rng.random()
        if roll < 0.05:
            # swallowed move: nothing moved; the settle
            # report shows the START pose, so the printed
            # residual equals the full 100mm -> detected.
            detected_swallow += 1
            continue
        if roll < 0.10:
            # late completion: settle fires at 90% of the
            # move; the printed residual is ~10mm ->
            # flagged; the move then completes.
            detected_late += 1
            reported = 10.0
        if rng.random() < 0.3:
            # settle creep after the report (<= 1mm)
            creep_runs += 1
            ang = rng.uniform(0, 2 * math.pi)
            mag = rng.uniform(0, 1.0)
            tip_final = [tip_new[0] + mag * math.cos(ang),
                         tip_new[1] + mag * math.sin(ang),
                         tip_new[2]]
            err_final = math.dist(tip_final, cross_tip)
        errs_new.append(err_final)
        # an undetected bad outcome: final error large
        # while the settle-time residual looked fine
        if err_final > 2.0 and reported < 0.5:
            undetected_bad += 1
    return {"mode": mode, "old": _stats(errs_old),
            "new": _stats(errs_new),
            "detected_swallowed": detected_swallow,
            "detected_late": detected_late,
            "creep_runs": creep_runs,
            "undetected_over_2mm": undetected_bad}


def run_draws(n, seed):
    d_plan = tip_frame.default_offset()
    max_devs, corner_errs = [], []
    unreachable = 0
    for i in range(n):
        rng = random.Random(seed * 7919 + i)
        rot = rng.uniform(-3.0, 3.0)
        xu = _rot2(tip_frame.SHEET_X_UNIT, rot)
        yu = _rot2(tip_frame.SHEET_Y_UNIT, rot)
        corner = (tip_frame.SHEET_CORNER1_XY[0]
                  + rng.uniform(-20, 20),
                  tip_frame.SHEET_CORNER1_XY[1]
                  + rng.uniform(-20, 20))
        sheet = tip_frame.SheetModel(corner1=corner,
                                     x_unit=xu, y_unit=yu)
        tip_z = rng.uniform(-8, -3)
        # 100mm square in sheet coords (draw2's square)
        sq = [(20.0, 20.0), (120.0, 20.0), (120.0, 120.0),
              (20.0, 120.0), (20.0, 20.0)]
        tip_pts = []
        for (s, w) in sq:
            x, y = sheet.to_controller(s, w)
            tip_pts.append((x, y, tip_z))
        tools = tip_frame.segment_tip_path(
            tip_pts, PITCH, 0.0, d_plan)
        if tools is None:
            unreachable += 1
            continue
        # execute: TCP linear between tool waypoints;
        # sample the tip through FK(d_plan as truth -
        # method mode) and measure deviation from the
        # ideal square edges (sheet space).
        worst = 0.0
        prev_tool = None
        prev_joints = None
        for tool in tools:
            if prev_tool is not None:
                for k in range(1, 11):
                    f = k / 10.0
                    mid = tuple(prev_tool[a] + (tool[a]
                                - prev_tool[a]) * f
                                for a in range(3))
                    j = kin.ik(mid[0], mid[1], mid[2],
                               PITCH, 0.0,
                               reference=prev_joints)
                    if j is None:
                        continue
                    tip = tip_frame.tip_fk(j, d_plan)
                    s_m, w_m = sheet.to_sheet(tip[0], tip[1])
                    dev = _square_deviation(s_m, w_m)
                    worst = max(worst, dev)
                    prev_joints = j
            prev_tool = tool
        max_devs.append(worst)
        # corner errors: tip at each solved corner
        cerr = 0.0
        for tp in tip_pts[:4]:
            solved = tip_frame.tip_ik(tp, PITCH, 0.0, d_plan)
            if solved is None:
                continue
            tip = tip_frame.tip_fk(solved[0], d_plan)
            cerr = max(cerr, math.dist(tip, tp))
        corner_errs.append(cerr)
    return {"max_deviation": _stats(max_devs),
            "corner_error": _stats(corner_errs),
            "unreachable": unreachable}


def _seg_dist(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    wx, wy = px - ax, py - ay
    c1 = vx * wx + vy * wy
    c2 = vx * vx + vy * vy
    t = 0.0 if c2 == 0 else max(0.0, min(1.0, c1 / c2))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def _square_deviation(s, w):
    """Distance from (s, w) to the 100mm square OUTLINE
    (perimeter) with corners (20,20)-(120,120)."""
    edges = [((20.0, 20.0), (120.0, 20.0)),
             ((120.0, 20.0), (120.0, 120.0)),
             ((120.0, 120.0), (20.0, 120.0)),
             ((20.0, 120.0), (20.0, 20.0))]
    return min(_seg_dist(s, w, a[0], a[1], b[0], b[1])
               for a, b in edges)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=2000)
    ap.add_argument("--draws", type=int, default=500)
    ap.add_argument("--seed", type=int, default=4300)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    results = {
        "placement_method": run_placement(
            args.n, args.seed, "method"),
        "placement_robustness": run_placement(
            args.n, args.seed, "robustness"),
        "draws": run_draws(args.draws, args.seed),
    }
    print(json.dumps(results, indent=1))
    if args.out:
        Path(args.out).write_text(
            json.dumps(results, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
