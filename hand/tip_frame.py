"""Tip-frame model for the SCORBOT-ER 4u bridge (v43).

THE DEFECT THIS FIXES
---------------------
The controller's MoveLinear interpolates the controller TCP
(the end of the 145mm DH tool link - see smart_kinematics).
The pencil TIP is not the TCP: it is a rigid offset d from
the TCP, fixed in the tool (end-effector) frame:

    tip(joints) = FK_pos(joints) + R(joints) . d

Commanding the TCP along a line therefore does NOT move
the tip along the same line: as J1/pitch rotate, R rotates
and the tip displacement differs from the TCP displacement
by (R2 - R1).d, whose magnitude is 2|d| sin(dtheta/2) -
first-order in the orientation change. Scaling TCP deltas
(the v42-and-earlier approach) cannot fix this in
principle: on 27 Dec 2026 a 100mm tip move commanded that
way landed ~20mm from the user's cross.

CALIBRATION FROM THE zero/1cm PAIR (27 Dec 2026)
------------------------------------------------
Recorded poses (laptop points_library.json):
  zero: joints [20.642, -7.990, 100.069, 20.859, 0] deg,
        TCP (159.387, 60.046, 25.332) mm, pitch -112.939
  1cm:  joints [18.451, -7.743, 100.897, 19.677, 0] deg,
        TCP (158.000, 52.716, 24.473) mm, pitch -112.831
The user measured the two tip positions exactly 10.0mm
apart on the paper, along the sheet X direction
(-0.186, -0.983) in controller XY. The TCP delta is only
(-1.387, -7.330, -0.859) mm (7.46mm in XY).

Solving (R2 - R1) d = dtip - dTCP for d: R2 R1^T is a
single rotation Q (angle 2.194 deg, axis (-0.016, 0.046,
0.999) - almost pure J1), so (Q - I) has rank 2 and the
system determines only the component of the offset
PERPENDICULAR to Q's axis. That observable part is exact:

    o_perp (world, at the zero pose) = (65.58, -11.04, 1.58) mm
    |o_perp| = 66.52 mm  (a hard LOWER bound on |d|)

It is invariant to the assumed dtip_z (the Z row is the
dependent one); the pair is exactly consistent iff
dtip_z = -0.75mm (the 1cm tip 0.75mm lower than the zero
tip - inside the hover/measurement noise of that night).
Sensitivity: dtip = 10.0 +- 0.3mm (ruler) moves |o_perp|
to 58.6..74.3mm; dtip direction +-0.01 rad moves it
+-0.05mm (negligible).

The component of d ALONG Q's axis (lambda below) is
UNOBSERVABLE from this pair. The session estimate
|d| ~= 74mm is adopted as a prior: lambda = -32.4mm
(the negative branch - it puts the tip 30.8mm BELOW the
TCP at the zero pose; the positive branch would put the
pencil tip 34mm above the gripper, physically absurd for
a taped pencil pointing down). This gives, in the DH end
frame (columns: in-plane perp, lateral, tool axis):

    d = (-64.91, -35.03, +5.97) mm,  |d| = 74.0 mm

Note what this says: the offset is dominated by the
in-plane-perpendicular (65mm) and LATERAL (35mm)
components - NOT by the tool-axis component (6mm) the
"74mm along the tool" session guess assumed. The
lateral component is a mathematical requirement of the
pair solve (an in-plane-only solve explodes to
|d| = 689mm); it is NOT corroborated by the session
photos - the 27 Dec photo review found the pencil's
visible lean confined to the pitch plane, with no
roll-plane lean in the front-on views. The lateral
term therefore rests on the encoder/ruler data alone,
and its exact size is sensitive to the assumed dtip
direction - one more reason the pinning measurement
below matters.

ONE HARDWARE MEASUREMENT PINS d EXACTLY: record the tip
on the SAME physical point (a cross) from a second pose
whose inter-pose rotation axis differs strongly - e.g.
the same cross touched with J1 swung >= 30 deg from the
first pose, or at a very different pitch. The two rank-2
solution lines then intersect in a single point. Until
that measurement exists, d carries the lambda uncertainty
quantified in the v43 report (planning with |d| off by
+-6mm costs ~11-12mm at the 10cm cross; the Monte-Carlo
harness reports the full distribution).

PLANNING
--------
tip_ik(target_tip, pitch, roll, d): fixed-point iteration
  tool_target = target_tip - R(joints) d ; joints = IK(...)
which converges in 2-3 iterations (R varies slowly with
the joints; verified to <0.15mm against FK over the sheet
workspace in test_v43 / the Monte-Carlo harness). All
sheet-frame motion in v43 goes through this: endpoints
are exact for the TIP; the residual mid-path bow between
tip-corrected waypoints is second order,
|d| (1 - cos(dtheta/2)), and is bounded by segmenting to
<= SEGMENT_MAX_DEG of tool-frame rotation per segment
(6.5 deg -> <= 0.48mm bow at |d| = 74mm).

SHEET MODEL (from the user's own data, 26-27 Dec 2026)
------------------------------------------------------
True corner1 (bottom-left, edge nearest the robot, left;
purple tape): controller XY (151.2, 68.0) mm. His frame:
sheet X axis = the zero->1cm line, unit (-0.186, -0.983);
sheet +Y (toward him) unit (-0.983, +0.186). The sheet
extends 297mm along -sheetY = (0.983, -0.186) and 210mm
along sheetX. Drawing inset: 8mm from every edge (his
rule). Drawing pitch: -113.0 deg (pencil vertical,
verified by his eyes 27 Dec). See the v43 report for the
cross-check of this model against the 26 Dec ruler data
(78/218/98/115mm from the old interior point) - the two
datasets do NOT fully agree, and the report says so.
"""

import json
import math
from pathlib import Path

import smart_kinematics as kin

# --- recorded calibration pair (27 Dec 2026) ----------------
ZERO_JOINTS = [20.642, -7.990, 100.069, 20.859, 0.0]
ZERO_TCP = (159.387, 60.046, 25.332)
CM_JOINTS = [18.451, -7.743, 100.897, 19.677, 0.0]
CM_TCP = (158.000, 52.716, 24.473)
DTIP_XY = (-1.86, -9.83)      # 10.0mm along sheet X
DTIP_Z_CONSISTENT = -0.75    # dtip_z making the pair exact

# Observable offset part (world frame at the zero pose)
# and the unobservable axis (world), from the pair solve.
O_PERP_WORLD = (65.58, -11.04, 1.58)
Q_AXIS_WORLD = (-0.0163, 0.046, 0.9988)
PRIOR_OFFSET_MM = 74.0       # session estimate of |d|


def _rot(joints_deg):
    T = kin.fk_matrix(joints_deg)
    return [[T[i][k] for k in range(3)] for i in range(3)]


def _mv(M, v):
    return tuple(sum(M[i][k] * v[k] for k in range(3))
                 for i in range(3))


def _rt(M):
    return [[M[k][i] for k in range(3)] for i in range(3)]


def offset_family(lam):
    """(d_frame, o_world) for the family member whose
    world offset at the zero pose is o_perp + lam * axis.
    lam = 0 is the minimum-norm (|d| = 66.52mm) member."""
    o = tuple(O_PERP_WORLD[i] + lam * Q_AXIS_WORLD[i]
              for i in range(3))
    d = _mv(_rt(_rot(ZERO_JOINTS)), o)
    return d, o


def lambda_for_magnitude(mag, branch=-1):
    """lambda giving |d| = mag. branch=-1: tip below the
    TCP (physical); branch=+1: tip above (rejected)."""
    base = sum(v * v for v in O_PERP_WORLD)
    disc = mag * mag - base
    if disc < 0:
        raise ValueError(
            f"|d| = {mag}mm is below the observable "
            f"minimum {math.sqrt(base):.2f}mm")
    return branch * math.sqrt(disc)


def default_offset():
    """The calibrated pencil-tip offset d (mm, DH end
    frame) adopted by v43: the zero/1cm observable part
    plus the |d| = 74mm prior on the physical branch."""
    d, _o = offset_family(lambda_for_magnitude(
        PRIOR_OFFSET_MM, branch=-1))
    return d


# --- persistence --------------------------------------------
OFFSET_FILE = "tool_offset.json"
OFFSET_FILE_SIM = "tool_offset_sim.json"


def offset_path(sim=False, base_dir=None):
    name = OFFSET_FILE_SIM if sim else OFFSET_FILE
    # package root (parent of hand/) - where calibration
    # .json and the points libraries live.
    return (Path(base_dir) if base_dir else
            Path(__file__).resolve().parent.parent) / name


def load_offset(sim=False, base_dir=None):
    """Load a hardware-calibrated offset if one was saved;
    otherwise the analytic default above. Returns
    (d_tuple, source_string)."""
    path = offset_path(sim=sim, base_dir=base_dir)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        d = tuple(float(v) for v in data["offset_mm"])
        if len(d) == 3:
            return d, f"{path.name} (saved " \
                      f"{data.get('time', '?')})"
    except Exception:
        pass
    return default_offset(), "analytic default " \
                             "(zero/1cm pair + |d|=74 prior)"


def save_offset(d, sim=False, base_dir=None, note=""):
    path = offset_path(sim=sim, base_dir=base_dir)
    payload = {"offset_mm": [round(float(v), 3) for v in d],
               "note": note}
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(payload, indent=1),
                   encoding="utf-8")
    tmp.replace(path)
    return path


# --- tip kinematics ------------------------------------------
def tip_fk(joints_deg, d):
    """Pencil-tip position (mm) for a joint pose."""
    p = kin.fk(joints_deg)
    o = _mv(_rot(joints_deg), d)
    return tuple(p[i] + o[i] for i in range(3))


def tip_ik(target_tip, pitch_deg, roll_deg, d, reference=None,
           iterations=40, tol_mm=1e-4):
    """Solve joints so the TIP lands on target_tip at the
    given pitch/roll. Returns (joints, tool_target_mm) or
    None when unreachable. Fixed-point iteration on
    tool = tip - R(joints) d starting from tool = tip.
    The contraction slows near the workspace edge (the
    offset direction swings with J1), so the loop runs to
    tol_mm with a generous cap instead of a fixed count -
    a fixed 6 iterations left up to 1.5mm unconverged at
    the far sheet corners (measured, test_v43)."""
    tool = tuple(float(v) for v in target_tip)
    joints = None
    for _ in range(iterations):
        joints = kin.ik(tool[0], tool[1], tool[2],
                        pitch_deg, roll_deg,
                        reference=reference)
        if joints is None:
            return None
        o = _mv(_rot(joints), d)
        new_tool = tuple(target_tip[i] - o[i]
                         for i in range(3))
        if math.dist(new_tool, tool) < tol_mm:
            tool = new_tool
            break
        tool = new_tool
    joints = kin.ik(tool[0], tool[1], tool[2], pitch_deg,
                    roll_deg, reference=reference)
    if joints is None:
        return None
    return joints, tool


def tool_target_for_tip(target_tip, pitch_deg, roll_deg, d,
                        reference=None):
    """The TCP target (mm) that puts the tip on
    target_tip, or None. This is what the bridge is sent:
    the controller still moves its TCP; the compensation
    lives entirely in the target computation."""
    out = tip_ik(target_tip, pitch_deg, roll_deg, d,
                 reference=reference)
    return None if out is None else out[1]


# --- sheet model (user's data) --------------------------------
SHEET_CORNER1_XY = (151.2, 68.0)     # true corner, mm
SHEET_X_UNIT = (-0.186, -0.983)      # zero->1cm direction
SHEET_Y_UNIT = (-0.983, 0.186)       # +Y = toward the user
SHEET_LONG_MM = 297.0                # along -sheetY
SHEET_SHORT_MM = 210.0               # along sheetX
SHEET_INSET_MM = 8.0                 # his rule, every edge
DRAW_PITCH_DEG = -113.0              # pencil vertical


class SheetModel:
    """The A4 sheet in controller XY, from the user's
    measurements. Sheet coordinates (s, w): s along the
    297mm axis (-sheetY direction), w along the 210mm
    axis (sheetX direction), origin at true corner1."""

    def __init__(self, corner1=SHEET_CORNER1_XY,
                 x_unit=SHEET_X_UNIT, y_unit=SHEET_Y_UNIT,
                 long_mm=SHEET_LONG_MM, short_mm=SHEET_SHORT_MM,
                 inset_mm=SHEET_INSET_MM):
        self.corner1 = tuple(corner1)
        # The user's units are rounded to 3 decimals
        # (|x_unit| = 1.00045) - normalise them, or every
        # sheet distance inherits a 0.05% scale error
        # (0.13mm over the 297mm edge; measured in
        # test_v43). The pair is exactly orthogonal
        # (dot = 0.0), so normalisation is the only fix
        # needed.
        nx = math.hypot(*x_unit)
        ny = math.hypot(*y_unit)
        xu = (x_unit[0] / nx, x_unit[1] / nx)
        yu = (y_unit[0] / ny, y_unit[1] / ny)
        # long axis (297) runs along -y_unit; short (210)
        # along +x_unit.
        self.e_long = (-yu[0], -yu[1])
        self.e_short = (xu[0], xu[1])
        self.long_mm = float(long_mm)
        self.short_mm = float(short_mm)
        self.inset = float(inset_mm)

    def to_controller(self, s_mm, w_mm):
        return (self.corner1[0] + s_mm * self.e_long[0]
                + w_mm * self.e_short[0],
                self.corner1[1] + s_mm * self.e_long[1]
                + w_mm * self.e_short[1])

    def to_sheet(self, x_mm, y_mm):
        dx = x_mm - self.corner1[0]
        dy = y_mm - self.corner1[1]
        # e_long / e_short are orthonormal by construction
        return (dx * self.e_long[0] + dy * self.e_long[1],
                dx * self.e_short[0] + dy * self.e_short[1])

    def corners_controller(self):
        return [self.to_controller(0.0, 0.0),
                self.to_controller(self.long_mm, 0.0),
                self.to_controller(self.long_mm,
                                   self.short_mm),
                self.to_controller(0.0, self.short_mm)]

    def inset_corners_controller(self):
        i = self.inset
        return [self.to_controller(i, i),
                self.to_controller(self.long_mm - i, i),
                self.to_controller(self.long_mm - i,
                                   self.short_mm - i),
                self.to_controller(i, self.short_mm - i)]


# --- segmentation ----------------------------------------------
SEGMENT_MAX_DEG = 6.5    # nominal rotation guide (see below)
BOW_TOL_MM = 0.4         # enforced mid-segment tip bow


def segment_tip_path(tip_points, pitch_deg, roll_deg, d,
                     reference=None, bow_tol_mm=BOW_TOL_MM,
                     max_depth=6):
    """Split a tip-space polyline into tip-corrected TOOL
    waypoints whose EXECUTED tip path (TCP-linear between
    waypoints, tip = FK + R.d along the way) stays within
    bow_tol_mm of the ideal tip polyline.

    Method: recursive bisection on the MEASURED bow. For
    each leg, the controller's mid-leg pose is sampled
    (IK at the TCP midpoint, reference-chained from the
    leg start) and the actual tip there is compared with
    the ideal tip midpoint; if they differ by more than
    bow_tol_mm the leg is split at its tip midpoint and
    both halves are re-checked. Endpoint rotation alone
    is NOT a safe criterion: on 28 Dec's analysis a leg
    whose endpoints differed by only 4.7 deg of frame
    rotation still bowed 1.06mm, because the two endpoint
    IK solutions sat on different elbow branches and the
    continuous path between them swung the offset through
    a much larger excursion (measured in montecarlo_v43).
    Bisection on the measured bow is immune to that: it
    tests the quantity that matters, where it matters.
    Returns the TOOL targets (mm) or None if any waypoint
    is unreachable."""
    out = []
    prev = None            # (tip, joints, tool)
    for tip in tip_points:
        solved = tip_ik(tip, pitch_deg, roll_deg, d,
                        reference=(prev[1] if prev
                                   else reference))
        if solved is None:
            return None
        joints, tool = solved
        if prev is not None:
            mids = _bisect_leg(prev, (tip, joints, tool),
                               pitch_deg, roll_deg, d,
                               bow_tol_mm, max_depth)
            if mids is None:
                return None
            out.extend(mids)
        out.append(tool)
        prev = (tip, joints, tool)
    return out


def _bisect_leg(a, b, pitch_deg, roll_deg, d, tol, depth):
    """Tool targets strictly between leg endpoints a and
    b ((tip, joints, tool) triples) so the executed tip
    bow stays <= tol; [] when the leg already passes."""
    (tip_a, j_a, tool_a), (tip_b, j_b, tool_b) = a, b
    mid_tool = tuple((tool_a[i] + tool_b[i]) / 2.0
                     for i in range(3))
    j_mid = kin.ik(mid_tool[0], mid_tool[1], mid_tool[2],
                   pitch_deg, roll_deg, reference=j_a)
    if j_mid is None:
        return None
    tip_actual = tip_fk(j_mid, d)
    tip_ideal = tuple((tip_a[i] + tip_b[i]) / 2.0
                      for i in range(3))
    if math.dist(tip_actual, tip_ideal) <= tol or depth <= 0:
        return []
    solved = tip_ik(tip_ideal, pitch_deg, roll_deg, d,
                    reference=j_a)
    if solved is None:
        return None
    mid = (tip_ideal, solved[0], solved[1])
    left = _bisect_leg(a, mid, pitch_deg, roll_deg, d,
                       tol, depth - 1)
    if left is None:
        return None
    right = _bisect_leg(mid, b, pitch_deg, roll_deg, d,
                        tol, depth - 1)
    if right is None:
        return None
    return left + [mid[2]] + right


def _frame_rotation_deg(joints_a, joints_b):
    Ra = _rot(joints_a)
    Rb = _rot(joints_b)
    # trace(Ra^T Rb) = sum_ij Ra_ij * Rb_ij
    tr = sum(Ra[i][j] * Rb[i][j]
             for i in range(3) for j in range(3))
    cosang = max(-1.0, min(1.0, (tr - 1.0) / 2.0))
    return math.degrees(math.acos(cosang))
