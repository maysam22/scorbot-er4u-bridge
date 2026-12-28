"""Pure logic for the v35 smart bridge: sheet frame math,
collision detection, prediction and draw-path building.

No robot, no DLL, no I/O except calibration JSON helpers.
Everything here is unit-tested by hand/test_smart.py with
synthetic data (tilted/misaligned sheets, torque noise and
spikes, encoder streams). jog_record.py (v35) imports this
module; the native bridge implements the same algorithms in
C++ for the real-time loop (see docs/v35-design.md).

Units: robot XYZ in micrometres (um), angles in thousandths
of a degree (mdeg), sheet coordinates in millimetres (mm).

v38: per-point PATH pass values with the ABB/KUKA 50%-of-
segment cap, curvature-based corner speed caps, alpha-beta
velocity estimation, calibration centre-check / pencil
guard data, PATH preview geometry and ISO 9283-style
verify statistics. See docs/standards-and-methods.md SS6.
"""

import json
import math
from pathlib import Path

# ----------------------------------------------------------------
# small vector helpers (3D, plain floats)
# ----------------------------------------------------------------

def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vadd(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vscale(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def vcross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def vlen(a):
    return math.sqrt(vdot(a, a))


def vunit(a):
    n = vlen(a)
    if n == 0:
        raise ValueError("zero-length vector has no direction")
    return vscale(a, 1.0 / n)


def dist(a, b):
    return vlen(vsub(a, b))


# ----------------------------------------------------------------
# sheet calibration frame
#
# Corners are robot XYZ points (mm) where the pencil tip was
# touching the sheet, in the order:
#   c1 bottom-left, c2 bottom-right, c3 top-right, c4 top-left
# (bottom = edge nearest the robot). The frame maps sheet
# coordinates (U along the bottom edge, V along the left edge,
# lift along the sheet normal) back to robot XYZ. Because the
# corners are taught with the tip touching and drawing reuses
# the same wrist pitch, the pencil-tip offset is inside the
# taught points and cancels - no separate tip-offset term.
# ----------------------------------------------------------------

SIDE_TOL_MM = 8.0        # opposite sides / diagonals agreement
                         # (cycle 3: 6mm rejected 10% of good
                         # hand-taught calibrations under realistic
                         # 1.2mm teach jitter; the calib routine
                         # also averages TWO touches per corner,
                         # which halves the jitter - together the
                         # false-reject rate is <1% while a real
                         # 20mm skew still fails by a wide margin)
TOUCH_Z_TOL_MM = 3.0     # planarity: corner off-plane tolerance
MAX_TILT_DEG = 8.0       # sheet plane vs horizontal (floor sheet)


def build_frame(corners_mm):
    """Return a frame dict from 4 corner points (mm, robot XYZ).

    Raises ValueError on degenerate input (zero-length edge,
    corners not forming a usable quadrilateral).
    """
    if len(corners_mm) != 4:
        raise ValueError("need exactly 4 corners")
    c1, c2, c3, c4 = [tuple(float(v) for v in c) for c in corners_mm]
    bottom = vsub(c2, c1)
    left = vsub(c4, c1)
    if vlen(bottom) < 50 or vlen(left) < 50:
        raise ValueError("sheet edges implausibly short (<50mm)")
    u = vunit(bottom)
    # Orthogonalise the V axis against U (Gram-Schmidt), so a
    # slightly skewed hand-taught corner set still yields a
    # true rectangular frame; the skew is reported, not hidden.
    v_raw = left
    v_orth = vsub(v_raw, vscale(u, vdot(v_raw, u)))
    if vlen(v_orth) < 50:
        raise ValueError("corners nearly collinear; no sheet frame")
    v = vunit(v_orth)
    normal = vunit(vcross(u, v))
    # Sheet "up" should point away from the floor (positive
    # robot Z); flip the normal if the corner order made it
    # point down, and remember the flip for lift direction.
    flipped = False
    if normal[2] < 0:
        normal = vscale(normal, -1.0)
        flipped = True
    skew_deg = math.degrees(math.acos(
        max(-1.0, min(1.0, vdot(vunit(left), v)))))
    return {
        "origin_mm": c1,
        "u": u,
        "v": v,
        "normal": normal,
        "normal_flipped": flipped,
        "width_mm": vlen(bottom),          # c1->c2 (bottom edge)
        "length_mm": vlen(left),           # c1->c4 (left edge)
        "skew_deg": skew_deg,
        "corners_mm": [c1, c2, c3, c4],
    }


def validate_frame(frame):
    """Closure checks on a frame; returns (ok, problems list).

    Opposite sides must agree within SIDE_TOL_MM, diagonals
    within SIDE_TOL_MM, the 4th corner must lie in the plane
    of the other three within TOUCH_Z_TOL_MM (planarity), and
    the sheet plane must be within MAX_TILT_DEG of horizontal
    (it lies on a floor/table).

    Cycle-1 fix: the first version rejected any corner-Z
    spread > 3mm, but a genuinely tilted sheet HAS different
    corner Z values by design (a 2.5-degree tilt over 297mm
    is a 13mm spread). Planarity - not Z spread - is the real
    bad-touch signal. A single corner touched off-plane is
    still only weakly detectable from 4 corners, which is why
    the calib routine re-touches every corner and compares
    (see jog_record.py calib).
    """
    c1, c2, c3, c4 = frame["corners_mm"]
    problems = []
    bottom = dist(c1, c2)
    top = dist(c4, c3)
    left = dist(c1, c4)
    right = dist(c2, c3)
    if abs(bottom - top) > SIDE_TOL_MM:
        problems.append(
            f"bottom/top sides differ by {abs(bottom - top):.1f}mm")
    if abs(left - right) > SIDE_TOL_MM:
        problems.append(
            f"left/right sides differ by {abs(left - right):.1f}mm")
    diag1 = dist(c1, c3)
    diag2 = dist(c2, c4)
    if abs(diag1 - diag2) > SIDE_TOL_MM:
        problems.append(
            f"diagonals differ by {abs(diag1 - diag2):.1f}mm")
    residual = abs(vdot(vsub(c3, c1), frame["normal"]))
    if residual > TOUCH_Z_TOL_MM:
        problems.append(
            f"corner3 is {residual:.1f}mm off the sheet plane "
            f"(bad touch?)")
    tilt_deg = math.degrees(math.acos(
        max(-1.0, min(1.0, frame["normal"][2]))))
    if tilt_deg > MAX_TILT_DEG:
        problems.append(
            f"sheet plane tilted {tilt_deg:.1f} deg from "
            f"horizontal (max {MAX_TILT_DEG})")
    return (not problems), problems


def sheet_to_robot(frame, u_mm, v_mm, lift_mm=0.0):
    """Map sheet coords (U, V, lift above sheet) to robot mm."""
    p = frame["origin_mm"]
    p = vadd(p, vscale(frame["u"], u_mm))
    p = vadd(p, vscale(frame["v"], v_mm))
    p = vadd(p, vscale(frame["normal"], lift_mm))
    return p


def robot_to_sheet(frame, point_mm):
    """Inverse of sheet_to_robot: returns (U, V, lift) in mm."""
    d = vsub(point_mm, frame["origin_mm"])
    return (vdot(d, frame["u"]), vdot(d, frame["v"]),
            vdot(d, frame["normal"]))


CENTER_TOL_MM = 2.0     # independent centre check (SS5.2)


def make_calibration(corners_xyz_um, pitches_mdeg, rolls_mdeg,
                     center_measured_mm=None):
    """Build the calibration.json dict from taught corners.

    corners_xyz_um: 4 points [x,y,z,...] in um (array3 order).
    Returns a JSON-ready dict (mm / degrees based frame).
    """
    corners_mm = [tuple(v / 1000.0 for v in c[:3])
                  for c in corners_xyz_um]
    frame = build_frame(corners_mm)
    ok, problems = validate_frame(frame)
    zs = [c[2] for c in corners_mm]
    warnings = []
    if max(zs) - min(zs) > TOUCH_Z_TOL_MM:
        warnings.append(
            f"corner Z spread {max(zs) - min(zs):.1f}mm: the "
            "sheet appears tilted (fine if it really is)")
    center_check = {"status": "missing", "accepted": False,
                    "predicted_mm": None, "measured_mm": None,
                    "residual_mm": None, "dz_mm": None,
                    "tolerance_mm": CENTER_TOL_MM}
    if center_measured_mm is not None:
        predicted = sheet_to_robot(
            frame, frame["width_mm"] / 2.0,
            frame["length_mm"] / 2.0, 0.0)
        measured = tuple(float(v) for v in center_measured_mm[:3])
        residual = dist(predicted, measured)
        dz = measured[2] - predicted[2]
        accepted = residual <= CENTER_TOL_MM
        center_check = {
            "status": "checked", "accepted": accepted,
            "predicted_mm": [float(v) for v in predicted],
            "measured_mm": [float(v) for v in measured],
            "residual_mm": residual, "dz_mm": dz,
            "tolerance_mm": CENTER_TOL_MM}
        if not accepted:
            problems.append(
                f"centre check residual {residual:.1f}mm exceeds "
                f"{CENTER_TOL_MM:.1f}mm (frame does not predict "
                "an independent point)")
    if center_measured_mm is None:
        problems.append(
            "centre check missing (v38 calib must touch the "
            "sheet centre after the 4 corners)")
    ok = not problems   # v38: centre problems also count
    calib = {
        "version": 38,
        "frame": {
            "origin_mm": list(frame["origin_mm"]),
            "u": list(frame["u"]),
            "v": list(frame["v"]),
            "normal": list(frame["normal"]),
            "normal_flipped": frame["normal_flipped"],
            "width_mm": frame["width_mm"],
            "length_mm": frame["length_mm"],
            "skew_deg": frame["skew_deg"],
            "corners_mm": [list(c) for c in frame["corners_mm"]],
        },
        "mean_touch_z_mm": sum(zs) / len(zs),
        "pencil_touch_z_mm": zs[0],
        "pencil_stickout_proxy_mm": zs[0],
        "center_check": center_check,
        "mean_pitch_mdeg": int(sum(pitches_mdeg) / len(pitches_mdeg)),
        "mean_roll_mdeg": int(sum(rolls_mdeg) / len(rolls_mdeg)),
        "valid": ok,
        "problems": problems,
        "warnings": warnings,
    }
    return calib


def frame_from_calibration(calib):
    """Rebuild the working frame dict from calibration.json."""
    f = calib["frame"]
    return {
        "origin_mm": tuple(f["origin_mm"]),
        "u": tuple(f["u"]),
        "v": tuple(f["v"]),
        "normal": tuple(f["normal"]),
        "normal_flipped": f["normal_flipped"],
        "width_mm": f["width_mm"],
        "length_mm": f["length_mm"],
        "skew_deg": f["skew_deg"],
        "corners_mm": [tuple(c) for c in f["corners_mm"]],
    }


def save_calibration(path, calib):
    Path(path).write_text(
        json.dumps(calib, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")


def load_calibration(path):
    path = Path(path)
    if not path.is_file():
        return None
    return json.loads(path.read_text(encoding="utf-8"))


# ----------------------------------------------------------------
# draw path building (sheet frame)
# ----------------------------------------------------------------

MIN_MARGIN_MM = 20.0     # enforced distance from sheet edges


def build_square_paths(frame, pitch_mdeg, roll_mdeg,
                       side_mm=100.0, start_u=30.0, start_v=30.0,
                       approach_mm=30.0, slow_mm=15.0):
    """Build (travel_points, draw_points) for a square.

    Each point is [x_um, y_um, z_um, pitch_mdeg, roll_mdeg].
    travel: above the square start, then a slow-approach via
    point slow_mm above touch. draw: touch-down at the start
    corner, the other three corners as via points, and the
    start corner again as the final (settled) point.
    Raises ValueError if the square would break the margin
    rule (>= MIN_MARGIN_MM from every sheet edge).
    """
    w = frame["width_mm"]
    length = frame["length_mm"]
    if start_u < MIN_MARGIN_MM or start_v < MIN_MARGIN_MM:
        raise ValueError("square start inside the 20mm margin")
    if start_u + side_mm > w - MIN_MARGIN_MM:
        raise ValueError("square crosses the right sheet margin")
    if start_v + side_mm > length - MIN_MARGIN_MM:
        raise ValueError("square crosses the top sheet margin")

    def pt(u, v, lift):
        p = sheet_to_robot(frame, u, v, lift)
        return [int(round(p[0] * 1000)), int(round(p[1] * 1000)),
                int(round(p[2] * 1000)), int(pitch_mdeg),
                int(roll_mdeg)]

    corners = [(start_u, start_v),
               (start_u + side_mm, start_v),
               (start_u + side_mm, start_v + side_mm),
               (start_u, start_v + side_mm)]
    travel = [pt(start_u, start_v, approach_mm),
              pt(start_u, start_v, slow_mm)]
    draw = [pt(u, v, 0.0) for (u, v) in corners]
    draw.append(pt(start_u, start_v, 0.0))  # close the square
    lift = [pt(start_u, start_v, approach_mm)]
    return travel, draw, lift


# ----------------------------------------------------------------
# v38 PATH pass values, 50% segment cap and corner speed cap
# (standards report SS2.1/SS2.2/SS6 items 1, 2 and 6)
#
# Pass values are per point: 0 means FINE (full settle, the
# ABB/FANUC/KUKA treatment for a process point such as the
# touch point); >0 is a blend/pass-through trigger distance
# for a via/travel point. Professional planners never let a
# blend radius exceed half the shorter adjacent segment
# (ABB zonedata / KUKA $APO rule), so capped_pass_values()
# enforces that here, where the segment lengths are known.
# ----------------------------------------------------------------

PASS_MIN_UM = 500        # native protocol: 0 or >= 500um


def capped_pass_values(points5, requested_um):
    """Apply the 50%-of-shorter-adjacent-segment cap.

    points5: [[x,y,z,pitch,roll], ...] in um/mdeg.
    requested_um: one requested pass per point (um).
    Returns (effective_um, notes): the final point is always
    0 (it is settled by definition); a cap below PASS_MIN_UM
    becomes 0 (fine) because the native protocol only
    accepts 0 or >= 500um. `notes` describes every clamp.
    """
    if len(points5) != len(requested_um):
        raise ValueError("need one pass value per point")
    effective = []
    notes = []
    last = len(points5) - 1
    for i, req in enumerate(requested_um):
        req = int(req)
        if req < 0:
            raise ValueError("pass values must be >= 0")
        if i == last:
            if req != 0:
                notes.append(
                    f"point {i + 1}: pass {req}um -> 0 "
                    "(final point always settles)")
            effective.append(0)
            continue
        adjacent = []
        if i > 0:
            adjacent.append(dist(points5[i - 1][:3], points5[i][:3]))
        if i + 1 < len(points5):
            adjacent.append(dist(points5[i][:3], points5[i + 1][:3]))
        cap_um = int(min(adjacent) / 2) if adjacent else req
        eff = min(req, cap_um)
        if 0 < eff < PASS_MIN_UM:
            eff = 0
        if eff != req:
            notes.append(
                f"point {i + 1}: pass {req}um -> {eff}um "
                f"(50% of shorter adjacent segment = {cap_um}um)")
        effective.append(eff)
    return effective, notes


# Corner speed cap (SS2.1 recommendation / SS6 item 6): a
# real G64-style planner slows at a corner so the lateral
# acceleration v^2/r stays bounded. We do the same at
# bridge level BEFORE the pen-down PATH: for every via
# corner with pass radius r (mm), v_cap = sqrt(a_lat * r).
# A_LAT_MAX_MM_S2 is deliberately conservative for this
# small arm (no published lateral-acceleration limit exists;
# 150 mm/s^2 is well under what the v37 stream showed the
# controller using on straight travel). The speed percent
# conversion uses EFFECTIVE_FULL_SPEED_MM_S, a conservative
# bridge-level model of TCP speed at Speed=100% (the vendor
# 600mm/s figure is a joint-limited maximum, not a TCP
# drawing speed); both constants are documented here so a
# future hardware measurement can replace them in one place.
A_LAT_MAX_MM_S2 = 150.0
EFFECTIVE_FULL_SPEED_MM_S = 120.0


def corner_speed_caps(points5, passes_um):
    """Per-corner speed caps for a path.

    Returns [(point_index, cap_percent, cap_mm_s, angle_deg)]
    for interior points that actually change direction and
    have a positive pass radius. Straight-through points
    and fine (pass 0) points need no cap.
    """
    caps = []
    for i in range(1, len(points5) - 1):
        r_mm = passes_um[i] / 1000.0
        if r_mm <= 0:
            continue
        a = vunit(vsub(points5[i][:3], points5[i - 1][:3]))
        b = vunit(vsub(points5[i + 1][:3], points5[i][:3]))
        cosang = max(-1.0, min(1.0, vdot(a, b)))
        angle = math.degrees(math.acos(cosang))
        if angle < 1.0:
            continue
        v_cap = math.sqrt(A_LAT_MAX_MM_S2 * r_mm)
        pct = 100.0 * v_cap / EFFECTIVE_FULL_SPEED_MM_S
        caps.append((i, pct, v_cap, angle))
    return caps


def capped_draw_speed(points5, passes_um, requested_pct):
    """Clamp a requested PATH speed percent by corner caps.

    Returns (speed_pct:int, caps, limiting) where limiting
    is the (index, pct, mm_s, angle) tuple that set the
    final speed, or None when the request already complies.
    The speed never drops below 1%.
    """
    caps = corner_speed_caps(points5, passes_um)
    limiting = None
    speed = int(requested_pct)
    for item in caps:
        allowed = int(math.floor(item[1]))
        if allowed < speed:
            speed = max(1, allowed)
            limiting = item
    return speed, caps, limiting


# ----------------------------------------------------------------
# v38 PATH preview (SS6-adjacent design refinement): planned
# square inside the A4 outline, margins, travel approach and
# corner pass radii, as SVG + compact ASCII. Pure geometry:
# jog_record renders/prints/saves it before draw2 moves.
# ----------------------------------------------------------------

def _xml_escape(text):
    return (str(text).replace("&", "&amp;").replace("<", "&lt;")
            .replace(">", "&gt;").replace('"', "&quot;"))


def path_preview(frame, travel, draw, lift, passes_um):
    """Preview data for a calibrated draw2 plan.

    Returns dict(margins_mm, sheet_points, svg, ascii).
    Sheet coordinates are (U,V) mm in the fitted frame; the
    outline is the frame's width x length rectangle (the
    touched sheet, nominally A4 210x297mm).
    """
    def uv(points):
        out = []
        for pt in points:
            s = robot_to_sheet(frame, tuple(v / 1000.0 for v in pt[:3]))
            out.append((s[0], s[1], s[2]))
        return out
    travel_uv = uv(travel)
    draw_uv = uv(draw)
    lift_uv = uv(lift)
    us = [p[0] for p in draw_uv]
    vs = [p[1] for p in draw_uv]
    margins = {
        "left_mm": min(us), "right_mm": frame["width_mm"] - max(us),
        "bottom_mm": min(vs), "top_mm": frame["length_mm"] - max(vs)}
    # ---- SVG (2 px per mm) ----
    scale = 2.0
    W = frame["width_mm"] * scale
    H = frame["length_mm"] * scale
    def sx(u): return 30 + u * scale
    def sy(v): return 30 + (frame["length_mm"] - v) * scale
    def poly(points, attrs):
        pts = " ".join(f"{sx(u):.1f},{sy(v):.1f}" for u, v, _ in points)
        return f'<polyline points="{pts}" {attrs}/>'
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" '
        f'width="{W + 60:.0f}" height="{H + 90:.0f}" '
        f'viewBox="0 0 {W + 60:.0f} {H + 90:.0f}">',
        '<rect x="0" y="0" width="100%" height="100%" fill="white"/>',
        f'<rect x="{sx(0):.1f}" y="{sy(frame["length_mm"]):.1f}" '
        f'width="{W:.1f}" height="{H:.1f}" fill="#f7f7f7" '
        'stroke="black" stroke-width="2"/>',
        poly(travel_uv, 'fill="none" stroke="#2878b5" '
             'stroke-width="2" stroke-dasharray="7 5"'),
        poly(lift_uv, 'fill="none" stroke="#777" '
             'stroke-width="1.5" stroke-dasharray="3 4"'),
        poly(draw_uv, 'fill="none" stroke="#c00000" '
             'stroke-width="2.5"'),
    ]
    for i, (u, v, _lift) in enumerate(draw_uv):
        pass_mm = (passes_um[i] / 1000.0
                   if i < len(passes_um) else 0.0)
        if pass_mm > 0:
            parts.append(
                f'<circle cx="{sx(u):.1f}" cy="{sy(v):.1f}" '
                f'r="{pass_mm * scale:.1f}" fill="none" '
                'stroke="#e69f00" stroke-width="1.5"/>')
        parts.append(
            f'<circle cx="{sx(u):.1f}" cy="{sy(v):.1f}" r="3" '
            'fill="#c00000"/>')
        parts.append(
            f'<text x="{sx(u) + 5:.1f}" y="{sy(v) - 5:.1f}" '
            f'font-size="11">P{i + 1} pass {pass_mm:.0f}mm</text>')
    parts.append(
        f'<text x="30" y="{H + 58:.0f}" font-size="13">'
        f'Margins mm: left {margins["left_mm"]:.1f}, '
        f'right {margins["right_mm"]:.1f}, '
        f'bottom {margins["bottom_mm"]:.1f}, '
        f'top {margins["top_mm"]:.1f}. Blue dashed = travel '
        'approach, red = pen-down square, orange = pass radius.'
        '</text>')
    parts.append('</svg>')
    svg = "\n".join(parts) + "\n"
    # ---- compact ASCII (sheet outline, square, approach) ----
    cols, rows = 43, 25
    grid = [[" "] * cols for _ in range(rows)]
    for x in range(cols):
        grid[0][x] = "-"; grid[rows - 1][x] = "-"
    for y in range(rows):
        grid[y][0] = "|"; grid[y][cols - 1] = "|"
    grid[0][0] = grid[0][cols - 1] = "+"
    grid[rows - 1][0] = grid[rows - 1][cols - 1] = "+"
    def cell(u, v):
        cx = 1 + int((u / frame["width_mm"]) * (cols - 3))
        cy = 1 + int((1 - v / frame["length_mm"]) * (rows - 3))
        return cx, cy
    def plot(points, char):
        for (u1, v1, _), (u2, v2, _) in zip(points, points[1:]):
            steps = max(abs(u2 - u1), abs(v2 - v1), 1.0)
            n = max(2, int(steps / 4))
            for k in range(n + 1):
                cx, cy = cell(u1 + (u2 - u1) * k / n,
                              v1 + (v2 - v1) * k / n)
                if grid[cy][cx] == " ":
                    grid[cy][cx] = char
    plot(travel_uv, ".")
    plot(draw_uv, "#")
    for i, (u, v, _) in enumerate(draw_uv):
        cx, cy = cell(u, v)
        grid[cy][cx] = str((i % 9) + 1)
    ascii_plot = "\n".join("".join(row) for row in grid)
    return {"margins_mm": margins, "travel_uv": travel_uv,
            "draw_uv": draw_uv, "lift_uv": lift_uv,
            "svg": svg, "ascii": ascii_plot}


# ----------------------------------------------------------------
# v38 ISO 9283-style verify statistics (SS5.4 / SS6 item 7).
# AP = distance from the commanded pose to the barycentre
# (centroid) of the attained poses. RP = l-bar + 3*S_l,
# where l_i is each attained pose's distance from the
# centroid and S_l is the SAMPLE standard deviation of l.
# ----------------------------------------------------------------

def verify_stats(positions_mm, commanded_mm, directions=None):
    """ISO 9283-style AP/RP from attained positions (mm)."""
    pts = [tuple(float(v) for v in p[:3]) for p in positions_mm]
    if not pts:
        raise ValueError("no positions")
    n = len(pts)
    centroid = tuple(sum(p[i] for p in pts) / n for i in range(3))
    ls = [dist(p, centroid) for p in pts]
    mean_l = sum(ls) / n
    if n > 1:
        var = sum((v - mean_l) ** 2 for v in ls) / (n - 1)
        s_l = math.sqrt(var)
    else:
        s_l = 0.0
    result = {"n": n, "centroid_mm": centroid,
              "ap_mm": dist(centroid, tuple(commanded_mm[:3])),
              "mean_l_mm": mean_l, "s_l_mm": s_l,
              "rp_mm": mean_l + 3.0 * s_l,
              "distances_mm": ls}
    if directions is not None:
        groups = {}
        for direction, p in zip(directions, pts):
            groups.setdefault(direction, []).append(p)
        result["direction_centroids_mm"] = {
            str(k): tuple(sum(p[i] for p in g) / len(g)
                          for i in range(3))
            for k, g in groups.items()}
        cents = list(result["direction_centroids_mm"].values())
        result["direction_spread_mm"] = (
            max(dist(a, b) for a in cents for b in cents)
            if len(cents) > 1 else 0.0)
    return result


# ----------------------------------------------------------------
# collision detection (mirror of the native detector)
#
# Three detectors, any one trips:
#  1. torque spike: scalar S = sum |tq[i]| above an adaptive
#     baseline (median + max(k * 1.4826 * MAD, frac * median,
#     floor)) for `need` consecutive samples.
#  2. following-error growth: distance-to-target grows by
#     more than grow_mm over a window while still far away.
#  3. stall: no position change for stall_s while far from
#     target.
# Error-201 handling lives in the native layer (DLL callback),
# and is represented here only as an injected flag on samples.
# ----------------------------------------------------------------

def _median(values):
    s = sorted(values)
    n = len(s)
    if n == 0:
        return 0.0
    mid = n // 2
    if n % 2:
        return float(s[mid])
    return (s[mid - 1] + s[mid]) / 2.0


def _mad(values, median):
    return _median([abs(v - median) for v in values])


class TorqueBaseline:
    """Adaptive baseline over the torque scalar S."""

    def __init__(self, samples):
        if len(samples) < 5:
            raise ValueError("need >=5 baseline samples")
        self.median = _median(samples)
        self.mad = _mad(samples, self.median)
        self.threshold = self.median + max(
            6.0 * 1.4826 * self.mad, 0.15 * self.median, 50.0)

    def is_spike(self, s_value):
        return s_value > self.threshold


class CollisionWatch:
    """Feed stream samples; .tripped tells if a collision fired.

    sample = dict(t=seconds, pos=(x,y,z) mm, target=(x,y,z) mm,
                  torque=scalar or None, error201=bool,
                  moving=bool)
    """

    def __init__(self, baseline=None, need=3, grow_mm=5.0,
                 grow_window_s=2.0, far_mm=30.0, grace_s=3.0,
                 stall_s=4.0, stall_far_mm=10.0,
                 travel_need=5):
        self.baseline = baseline
        self.need = need
        self.travel_need = travel_need   # v43: travel regime
        self.grow_mm = grow_mm
        self.grow_window_s = grow_window_s
        self.far_mm = far_mm
        self.grace_s = grace_s
        self.stall_s = stall_s
        self.stall_far_mm = stall_far_mm
        self.tripped = None        # (source, detail) once tripped
        self._spike_run = 0
        self._t0 = None
        self._history = []         # (t, dist_to_target)
        self._last_move_t = None
        self._last_pos = None

    def feed(self, sample):
        if self.tripped is not None:
            return self.tripped
        t = sample["t"]
        if self._t0 is None:
            self._t0 = t
        pos = sample["pos"]
        target = sample["target"]
        d = dist(pos, target)

        # detector 3 (callback flag): error 201 after motion seen
        if sample.get("error201") and sample.get("moving"):
            self.tripped = ("error201", f"t={t:.1f}s dist={d:.1f}mm")
            return self.tripped

        # detector 1: torque spike
        # v43 regime gating (mirrors probe.cpp): a sample
        # flagged travel_regime (long move at session speed
        # > 30%) needs `travel_need` consecutive samples
        # over 3x the at-rest threshold - in-motion loads
        # crossed the plain threshold mid-air on 27 Dec
        # (S=65 vs 50 at Z=420). Contact regime (default)
        # keeps the v42 rule.
        tq = sample.get("torque")
        if self.baseline is not None and tq is not None:
            if sample.get("travel_regime"):
                eff_thr = 3.0 * self.baseline.threshold
                need = self.travel_need
                is_spike = tq > eff_thr
            else:
                eff_thr = self.baseline.threshold
                need = self.need
                is_spike = self.baseline.is_spike(tq)
            if is_spike:
                self._spike_run += 1
                if self._spike_run >= need:
                    self.tripped = (
                        "torque",
                        f"S={tq:.0f} > thr={eff_thr:.0f} "
                        f"for {need} samples")
                    return self.tripped
            else:
                self._spike_run = 0

        # detectors 2 & 3 need history
        self._history.append((t, d))
        if self._last_pos is None or dist(pos, self._last_pos) > 0.3:
            self._last_move_t = t
            self._last_pos = pos
        elapsed = t - self._t0
        if elapsed >= self.grace_s:
            # following-error growth over the window
            past = [dd for (tt, dd) in self._history
                    if t - tt >= self.grow_window_s]
            if past and d > self.far_mm and \
                    d - past[0] > self.grow_mm:
                self.tripped = (
                    "follow",
                    f"dist grew {past[0]:.1f} -> {d:.1f}mm "
                    f"over {self.grow_window_s:.0f}s")
                return self.tripped
            # stall
            if self._last_move_t is not None and \
                    t - self._last_move_t >= self.stall_s and \
                    d > self.stall_far_mm:
                self.tripped = (
                    "stall",
                    f"no motion for {t - self._last_move_t:.1f}s "
                    f"at dist={d:.1f}mm")
                return self.tripped
        return None


# ----------------------------------------------------------------
# prediction helpers
# ----------------------------------------------------------------

class AlphaBetaEstimator:
    """Alpha-beta (steady-state Kalman) velocity estimator.

    v38 (SS3 / SS6 item 5): replaces the v35-v37 EMA-on-
    finite-difference estimator. State = estimated position
    + velocity per Cartesian axis. Each sample: predict
    x- = x + v*dt, then correct with the residual
    r = z - x-: x += alpha*r, v += (beta/dt)*r. With
    alpha=0.6 / beta=0.15 at 10Hz this tracks a constant
    velocity with far less lag than the EMA (alpha 0.4,
    ~1.5-sample lag) at comparable noise. alpha=1.0 keeps
    the old raw finite-difference behaviour (used by the
    overshoot unit checks).
    """

    def __init__(self, alpha=0.6, beta=0.15):
        self.alpha = float(alpha)
        self.beta = float(beta)
        self._prev_t = None
        self._prev_raw = None
        self.pos = (0.0, 0.0, 0.0)
        self.vel = (0.0, 0.0, 0.0)

    def feed(self, t, pos):
        pos = tuple(float(v) for v in pos)
        if self._prev_t is None:
            self.pos = pos
            self.vel = (0.0, 0.0, 0.0)
        else:
            dt = t - self._prev_t
            if dt > 1e-6:
                if self.alpha >= 1.0:
                    self.vel = tuple(
                        (pos[i] - self._prev_raw[i]) / dt
                        for i in range(3))
                    self.pos = pos
                else:
                    est = []
                    vel = []
                    for i in range(3):
                        predicted = self.pos[i] + self.vel[i] * dt
                        residual = pos[i] - predicted
                        est.append(predicted + self.alpha * residual)
                        vel.append(self.vel[i] +
                                   (self.beta / dt) * residual)
                    self.pos = tuple(est)
                    self.vel = tuple(vel)
        self._prev_t = t
        self._prev_raw = pos
        return self.vel

    def speed(self):
        return vlen(self.vel)


class VelocityEstimator(AlphaBetaEstimator):
    """Back-compatible name used by prediction / overshoot.

    v35-v37 code constructed VelocityEstimator(alpha=0.4)
    (EMA). v38 maps that onto the alpha-beta filter with
    the tuned gains above; alpha=1.0 still selects raw
    finite differences, exactly as the old class behaved.
    """

    def __init__(self, alpha=0.6, beta=0.15):
        if alpha == 0.4:      # legacy v35-v37 construction
            alpha, beta = 0.6, 0.15
        super().__init__(alpha=alpha, beta=beta)


def predict_eta(estimator, pos, target):
    """Seconds to target at current speed; None if ~stationary."""
    d = dist(pos, target)
    s = estimator.speed()
    if s < 1.0:
        return None
    return d / s


def stopping_distance(speed_mm_s, decel_mm_s2):
    """v^2 / (2a); decel must be positive."""
    if decel_mm_s2 <= 0:
        return float("inf")
    return speed_mm_s * speed_mm_s / (2.0 * decel_mm_s2)


# ----------------------------------------------------------------
# v37: pass-through decision (mirror of the native StreamWait
# PASS logic in cpp/probe.cpp) and draw-speed uniformity.
#
# Uniform speed needs corners that BLEND: the next segment's
# MoveLinear starts while the arm is still moving toward the
# corner, not after a full stop. The native wait passes a via
# point when ANY of these holds:
#   * distance <= pass_mm (3mm for drawing), or
#   * the distance STOPPED DECREASING (2 consecutive rising
#     polls, 0.05mm hysteresis, after a real approach of at
#     least 0.5mm) and the closest approach is <= 5mm
#     ("pass_rising"), or
#   * the arm came to a stop within 5mm ("pass_stopped").
# If the closest approach ends up worse than 5mm the point
# was MISSED: the decision is "overshoot" and the path
# aborts - a line drawn through a missed corner is a wrong
# line, so there is no settle fallback for it.
# ----------------------------------------------------------------

OVERSHOOT_LIMIT_MM = 5.0     # worst acceptable closest approach
PASS_RISE_HYST_MM = 0.05     # distance-rise hysteresis
PASS_RISE_POLLS = 2          # consecutive rising polls needed
PASS_APPROACH_MM = 0.5       # approach needed before rising counts


class PassMonitor:
    """Feed distances (mm) to one via point; .result latches.

    feed(dist_mm) -> None while waiting, else one of
    "pass" / "pass_rising" / "overshoot". stopped(dist_mm)
    is the decision when the arm is observed stable (the
    native settle branch): "pass_stopped" or "overshoot".
    timeout() is the decision when the wait times out:
    "overshoot" if the point was never approached within
    the limit, else "fail" (the native settle fallback may
    still rescue a plain failure, never an overshoot).
    """

    def __init__(self, pass_mm=3.0,
                 overshoot_mm=OVERSHOOT_LIMIT_MM):
        self.pass_mm = pass_mm
        self.overshoot_mm = overshoot_mm
        self.result = None
        self.closest = None
        self._first = None
        self._prev = None
        self._rising = 0

    def feed(self, dist_mm):
        if self.result is not None:
            return self.result
        d = float(dist_mm)
        if self._first is None:
            self._first = d
        if self.closest is None or d < self.closest:
            self.closest = d
        if self._prev is not None:
            if d > self._prev + PASS_RISE_HYST_MM:
                self._rising += 1
            elif d < self._prev - PASS_RISE_HYST_MM:
                self._rising = 0
        self._prev = d
        if d <= self.pass_mm:
            self.result = "pass"
            return self.result
        approached = (self._first - self.closest
                      >= PASS_APPROACH_MM)
        if approached and self._rising >= PASS_RISE_POLLS:
            self.result = ("pass_rising"
                           if self.closest <= self.overshoot_mm
                           else "overshoot")
            return self.result
        return None

    def stopped(self, dist_mm):
        if self.result is not None:
            return self.result
        d = float(dist_mm)
        if self.closest is None or d < self.closest:
            self.closest = d
        self.result = ("pass_stopped"
                       if d <= self.overshoot_mm
                       else "overshoot")
        return self.result

    def timeout(self):
        if self.result is not None:
            return self.result
        self.result = ("overshoot"
                       if self.closest is not None
                       and self.closest > self.overshoot_mm
                       else "fail")
        return self.result


# ----------------------------------------------------------------
# v37: TCP speed uniformity along drawn sides.
#
# Samples are (t_seconds, (x, y, z) mm) from the 10 Hz [live]
# encoder stream. Each consecutive pair is assigned to a
# side when BOTH endpoints project onto the side segment
# within a perpendicular tolerance; the pair speed is the
# plain TCP speed |dp| / dt. Per side, only the MIDDLE of
# the side (15%..85% along it) is judged: corners are where
# the arm legitimately slows to blend. "Pulsing" = the
# mid-side minimum drops below 40% of the mid-side mean -
# the visible step-and-stop signature.
# ----------------------------------------------------------------

SIDE_MID_LO = 0.15
SIDE_MID_HI = 0.85
SIDE_PERP_TOL_MM = 8.0
SIDE_END_SLACK_MM = 5.0
PULSE_MIN_FRAC = 0.40        # min < 40% of mean -> pulsing
UNIFORM_TOL = 0.20           # within +-20% of the mean


def _segment_projection(p, a, b):
    """(along_mm, perp_mm) of point p on segment a->b (mm)."""
    ab = vsub(b, a)
    length = vlen(ab)
    if length < 1e-9:
        return 0.0, dist(p, a), 0.0
    u = vscale(ab, 1.0 / length)
    rel = vsub(p, a)
    along = vdot(rel, u)
    perp = vlen(vsub(rel, vscale(u, along)))
    return along, perp, length


def segment_speed_samples(samples, a_mm, b_mm,
                          perp_tol_mm=SIDE_PERP_TOL_MM,
                          end_slack_mm=SIDE_END_SLACK_MM):
    """[(frac_mid, speed_mm_s)] for pairs assigned to a->b.

    frac_mid is the pair midpoint's position along the side
    as a fraction of the side length (may fall slightly
    outside 0..1 inside the end slack).
    """
    out = []
    length = dist(a_mm, b_mm)
    if length < 1e-9:
        return out
    assigned = []
    for (t, p) in samples:
        along, perp, _ = _segment_projection(p, a_mm, b_mm)
        if perp <= perp_tol_mm and \
                -end_slack_mm <= along <= length + end_slack_mm:
            assigned.append((t, p, along))
        else:
            assigned.append(None)
    for i in range(len(assigned) - 1):
        first, second = assigned[i], assigned[i + 1]
        if first is None or second is None:
            continue
        dt = second[0] - first[0]
        if dt <= 1e-6:
            continue
        # Pair speeds stay RAW: stop-start pulsing lives at
        # the 10Hz Nyquist limit and any smoothing would
        # erase exactly the fault this report exists to
        # detect. The alpha-beta estimator is used for the
        # side mean/trend (see side_uniformity), not to hide
        # per-step stops.
        speed = dist(first[1], second[1]) / dt
        frac = ((first[2] + second[2]) / 2.0) / length
        out.append((frac, speed))
    return out


def side_uniformity(samples, a_mm, b_mm):
    """Uniformity stats for one side; dict with None stats
    when no mid-side samples were measured."""
    pairs = segment_speed_samples(samples, a_mm, b_mm)
    mid = [s for (frac, s) in pairs
           if SIDE_MID_LO <= frac <= SIDE_MID_HI]
    stats = {"samples": len(pairs), "mid_samples": len(mid),
             "mean": None, "min": None, "max": None,
             "within_pct": None, "pulsing": False,
             "ab_mean": None}
    # v38: the alpha-beta estimator (same as prediction)
    # supplies the side's mean/trend speed: feed the whole
    # stream, project the velocity state onto the side
    # direction, average over the mid-side samples.
    if samples:
        estimator = AlphaBetaEstimator()
        direction = vunit(vsub(b_mm, a_mm))
        projected = []
        for (t, pos) in samples:
            estimator.feed(t, pos)
            along, perp, _length = _segment_projection(
                pos, a_mm, b_mm)
            frac = along / _length if _length > 1e-9 else 0.0
            if perp <= SIDE_PERP_TOL_MM and \
                    SIDE_MID_LO <= frac <= SIDE_MID_HI:
                projected.append(
                    abs(vdot(estimator.vel, direction)))
        if projected:
            stats["ab_mean"] = sum(projected) / len(projected)
    if not mid:
        return stats
    mean = sum(mid) / len(mid)
    stats["mean"] = mean
    stats["min"] = min(mid)
    stats["max"] = max(mid)
    if mean > 1e-9:
        within = sum(1 for s in mid
                     if abs(s - mean) <= UNIFORM_TOL * mean)
        stats["within_pct"] = 100.0 * within / len(mid)
        stats["pulsing"] = len(mid) >= 3 and \
            min(mid) < PULSE_MIN_FRAC * mean
    return stats


def uniformity_report(samples, sides):
    """sides: [(label, a_mm, b_mm)] -> per-side stat dicts."""
    report = []
    for (label, a, b) in sides:
        stats = side_uniformity(samples, a, b)
        stats["label"] = label
        report.append(stats)
    return report


def format_uniformity_report(report):
    """Printable lines for a uniformity_report() result."""
    lines = ["SPEED UNIFORMITY (mid-side, corners excluded):"]
    for stats in report:
        label = stats["label"]
        if stats["mean"] is None:
            lines.append(
                f"  {label}: no mid-side speed samples "
                f"({stats['samples']} assigned) - not "
                "measured")
            continue
        ab = stats.get("ab_mean")
        ab_text = (f", alpha-beta mean {ab:.1f} mm/s"
                   if ab is not None else "")
        lines.append(
            f"  {label}: mean {stats['mean']:.1f} mm/s, "
            f"min {stats['min']:.1f}, max {stats['max']:.1f}, "
            f"{stats['within_pct']:.0f}% within +-20% of "
            f"mean ({stats['mid_samples']} samples){ab_text}")
        if stats["pulsing"]:
            lines.append(
                f"  WARNING {label}: speed PULSING - mid-side "
                f"minimum {stats['min']:.1f} mm/s is below "
                f"40% of the mean {stats['mean']:.1f} mm/s; "
                "the controller is stopping/starting along "
                "the side instead of flowing.")
    return lines


def overshoot_risk(estimator, pos, target, decel_est_mm_s2,
                   margin_mm=2.0):
    """True if descending fast enough that the estimated stop
    point passes the target Z by more than margin_mm.

    Uses half the estimated deceleration (conservative).
    """
    vz = estimator.vel[2]
    if vz >= -5.0:                 # not descending meaningfully
        return False
    if pos[2] <= target[2]:        # already at/below target
        return False
    gap = pos[2] - target[2]
    stop = stopping_distance(-vz, decel_est_mm_s2 / 2.0)
    return stop > gap + margin_mm


# ----------------------------------------------------------------
# v40: DLL error-code knowledge base.
#
# Source: Intelitek's own ERROR.H, shipped with USBC.h /
# USBCDEF.h in a 2009 SCORBASE installation folder (publicly
# archived as an NI-forum attachment; see docs/v40-research.md
# finding 2). The English text follows the vendor's own
# wording; the Persian line is our plain-language rendering
# for the operator. Codes not in this table are simply not
# documented there - explain_error returns None for them and
# nothing is invented.
# ----------------------------------------------------------------

ERROR_INFO = {
    201: ("Position error during motion greater than allowed, "
          "or an impact occurred (the controller's own "
          "collision detection).",
          "خطای موقعیت حین حرکت از حد مجاز بیشتر شده یا ضربه/"
          "برخورد رخ داده — تشخیص برخورد خودِ کنترلر."),
    202: ("Thermal overload.",
          "اضافه‌بار حرارتی موتور/درایور؛ صبر کن خنک شود."),
    203: ("The power box is off.",
          "پاور باکس خاموش است؛ برق کنترلر را چک کن."),
    300: ("Emergency ON (emergency stop engaged).",
          "استپ اضطراری فعال است؛ دکمه قرمز را آزاد کن."),
    301: ("Emergency OFF (emergency stop released).",
          "استپ اضطراری آزاد شد."),
    511: ("Power box error.",
          "خطای پاور باکس."),
    529: ("Error while writing parameters.",
          "خطا هنگام نوشتن پارامترها."),
    530: ("Error while reading parameters.",
          "خطا هنگام خواندن پارامترها."),
    531: ("Unknown error option.",
          "گزینه خطای ناشناخته."),
    532: ("Invalid name.",
          "نام نامعتبر (مثلاً نام وکتور/نقطه)."),
    533: ("Invalid parameter.",
          "پارامتر نامعتبر — آرگومان اشتباه به DLL داده شده."),
    550: ("Invalid points of the arc.",
          "نقاط قوس نامعتبرند."),
    551: ("Invalid robot type.",
          "نوع ربات نامعتبر است."),
    560: ("Invalid mode.",
          "حالت (mode) نامعتبر."),
    561: ("Time for homing elapsed - a homing axis did not "
          "finish in time (on this arm, classically the "
          "gripper axis 7).",
          "زمان هومینگ تمام شد — یک محور به‌موقع هوم نشد "
          "(در این ربات معمولاً محور گریپر)."),
    562: ("Invalid or unrecognized command.",
          "دستور نامعتبر یا ناشناخته."),
    563: ("Home switch not found.",
          "سوئیچ هوم پیدا نشد — سوئیچ/کمِ آن محور یا سیم‌کشی "
          "را چک کن (روش اینتلیتک: docs/v40-research.md)."),
    564: ("Plus limit.",
          "به حدّ مثبت محور رسید."),
    565: ("Minus limit.",
          "به حدّ منفی محور رسید."),
    566: ("Stack full.",
          "پشته (stack) کنترلر پر شده."),
    567: ("Immediate mode error.",
          "خطای حالت فوری (immediate)."),
    568: ("Peripheral axis is not connected.",
          "محور جانبی وصل نیست."),
    569: ("Homing aborted by user.",
          "هومینگ توسط کاربر لغو شد."),
    580: ("Axis number too big.",
          "شماره محور بزرگ‌تر از حد است."),
    581: ("Invalid acceleration parameter.",
          "پارامتر شتاب نامعتبر."),
    583: ("Invalid velocity.",
          "سرعت نامعتبر."),
    584: ("Unable to stop motion.",
          "توقف حرکت ممکن نشد."),
    586: ("Invalid motion duration.",
          "مدت حرکت نامعتبر."),
    587: ("Zero velocity.",
          "سرعت صفر — حرکت بی‌معنی است."),
    588: ("Invalid motion type option.",
          "نوع حرکت نامعتبر."),
    589: ("Invalid coordinate type option.",
          "نوع مختصات نامعتبر."),
    600: ("Invalid data.",
          "داده نامعتبر."),
    602: ("Unsupported group.",
          "گروه پشتیبانی نمی‌شود."),
    603: ("Invalid number of axes.",
          "تعداد محور نامعتبر."),
    605: ("Initialization error.",
          "خطای مقداردهی اولیه (INIT)."),
    610: ("Index pulse not found (USBPRO).",
          "پالس ایندکس انکدر پیدا نشد."),
    611: ("Home position change (USBPRO).",
          "موقعیت هوم تغییر کرده — دوباره هوم کن."),
    901: ("Home not done.",
          "هوم انجام نشده؛ اول هوم کن."),
    902: ("Manual motion not allowed (singularity).",
          "حرکت دستی در تکینگی (singularity) مجاز نیست."),
    903: ("Control disabled.",
          "کنترل غیرفعال است (Control Off)."),
    904: ("Invalid coordinate type.",
          "نوع مختصات نامعتبر."),
    905: ("Given point is not in the workspace of the robot.",
          "نقطه در فضای کاری ربات نیست."),
    906: ("Given point is not in the workspace of the "
          "encoders.",
          "نقطه بیرون از محدوده انکدرهاست — آن محور به آنجا "
          "نمی‌رسد."),
    907: ("Given point is not in the workspace of the joints.",
          "نقطه بیرون از محدوده مفصل‌هاست — یک مفصل به آن "
          "زاویه نمی‌رسد."),
    908: ("Given point is not in the workspace of the "
          "Cartesian space.",
          "نقطه در فضای کارتزین قابل رسیدن نیست — دورتر از "
          "دسترس بازوست."),
    909: ("Invalid time duration of the movement.",
          "مدت زمان حرکت نامعتبر (Time رد شد)."),
    910: ("Invalid axis type.",
          "نوع محور نامعتبر."),
    911: ("Motion in progress - a new command arrived while "
          "the previous move is still running.",
          "حرکت قبلی هنوز تمام نشده؛ دستور جدید زود رسیده "
          "— صبر کن حرکت کامل بایستد."),
    912: ("Configuration change - the IK solution needs a "
          "different arm configuration (elbow up/down).",
          "تغییر پیکربندی — راه‌حل سینماتیک به آرایش دیگر "
          "بازو نیاز دارد (آرنج بالا/پایین)."),
    913: ("Speed error (invalid speed parameter).",
          "خطای سرعت."),
    914: ("Acceleration error (invalid acceleration).",
          "خطای شتاب."),
    915: ("Not enough space to store all points.",
          "فضای ذخیره نقاط پر است."),
    918: ("Point already defined.",
          "این نقطه قبلاً تعریف شده."),
    919: ("Invalid point.",
          "نقطه نامعتبر."),
    921: ("Vector broken.",
          "وکتور خراب است."),
    922: ("Vectors of different groups not allowed.",
          "وکتورهای گروه‌های مختلف با هم مجاز نیستند."),
    925: ("Unassigned point.",
          "نقطه مقدار نگرفته (unassigned)."),
    926: ("Not a vector type.",
          "از نوع وکتور نیست."),
    935: ("The motion is out of the robot workspace.",
          "حرکت بیرون از فضای کاری ربات است."),
    937: ("Robot home not done.",
          "هوم ربات انجام نشده."),
    939: ("Undefined robot position.",
          "موقعیت ربات تعریف نشده."),
    943: ("Wrong type of position.",
          "نوع موقعیت اشتباه است (joint/XYZ جابه‌جا)."),
    944: ("Undefined position.",
          "موقعیت تعریف نشده."),
    946: ("Position is not in the Cartesian workspace.",
          "موقعیت در فضای کارتزین نیست."),
}

# The codes printed in the startup SELF-CHECK: the six an
# operator actually meets on this arm.
KEY_ERROR_CODES = (561, 201, 911, 906, 907, 908)


def explain_error(code):
    """(english, persian) for a DLL error code, or None.

    Source: Intelitek ERROR.H (see the note above). Unknown
    codes return None - never guessed.
    """
    try:
        code = int(code)
    except (TypeError, ValueError):
        return None
    return ERROR_INFO.get(code)


def format_error_explanation(code):
    """One/two-line printable explanation, or None."""
    info = explain_error(code)
    if info is None:
        return None
    en, fa = info
    return f"[explain {int(code)}] {en}\n  {fa}"
