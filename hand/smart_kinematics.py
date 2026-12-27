"""Kinematics for the SCORBOT-ER 4u (v39).

Sources (see docs/v39-research.md for the full trail):
- DH parameters: "Experimental Verification of Kinematic
  Model of SCORBOT ER-4U", IJMPERD, Feb 2019 - standard DH
  table (a, d, alpha): J1 (16, 349, -90deg), J2 (221, 0, 0),
  J3 (221, 0, 0), J4 (0, 0, +90deg) with a +90deg theta
  offset, J5 (0, 145, 0). Joint ranges from the same paper
  and the Intelitek spec sheet (cat#100586 rev.B).
- The table was VERIFIED numerically against this arm's own
  controller: FK of the three recorded hardware poses (home,
  near1, corner1 - DLL joint array + DLL XYZ array) matches
  the DLL's XYZ to <= 0.01 mm, and the pitch identity
  pitch = -(J2+J3+J4) holds exactly on all three.
- Corroboration: Kutzer ScorBot Toolbox (USNA) DH table
  agrees except alpha1 sign (+90 vs -90); OUR controller's
  data fits -90, so -90 is what is used here. The legacy
  OpenScorbot conf.py values (d1=364, links 220) do NOT fit
  this arm and are not used.

Conventions: joints are the DLL's array2 values in DEGREES
(J1 base, J2 shoulder, J3 elbow, J4 wrist pitch, J5 wrist
roll), XYZ in mm in the DLL's array3 frame, pitch/roll in
degrees (array3 convention).

IMPORTANT CAVEAT for the FK cross-check: the DLL's XYZ and
the DLL's joint angles both come from the same controller,
so FK(joints) vs DLL XYZ divergence detects data/frame
corruption or a model break, NOT an independent sensor
fault. It is a consistency check, not a safety device.
"""

import math

# (theta_offset_deg, a_mm, d_mm, alpha_deg), standard DH.
DH_TABLE = [
    (0.0, 16.0, 349.0, -90.0),
    (0.0, 221.0, 0.0, 0.0),
    (0.0, 221.0, 0.0, 0.0),
    (90.0, 0.0, 0.0, 90.0),
    (0.0, 0.0, 145.0, 0.0),
]

# Joint limits in degrees, IN THE DLL array2 CONVENTION.
# CAUTION - three conventions circulate in the sources and
# they DISAGREE: the paper/Scorbase display ranges (J2
# +130/-35), Kutzer's experimentally measured BSEPR limits
# (J3 negative-only in their DH convention), and the DLL
# array2 values themselves. Only the FK-vs-XYZ relation is
# verified on this arm, so these limits are partly INFERRED:
# J2's range is mapped from the vendor display range via
# display = 90 + J2_array2 (the only mapping under which
# all three recorded hardware poses, including home at
# J2 = -120.28, are in-range). The DLL's own 906/907 errors
# remain the authority; check_pose therefore WARNS on a
# limit violation instead of hard-blocking, and blocks only
# on geometric unreachability.
JOINT_LIMITS = [
    (-155.0, 155.0),   # J1 base (310 deg total travel)
    (-125.0, 40.0),    # J2 shoulder (inferred, see above)
    (-130.0, 130.0),   # J3 elbow
    (-130.0, 130.0),   # J4 wrist pitch
    (-570.0, 570.0),   # J5 wrist roll
]

LINK_A1 = 16.0        # base radial offset (mm)
BASE_HEIGHT = 349.0   # shoulder axis height (mm)
LINK_L = 221.0        # upper arm and forearm (mm)
TOOL_D = 145.0        # wrist-to-TCP along the tool (mm)

# Encoder counts per degree per axis (magnitudes), from the
# controller ER4Ax*.ini NoEnc90 values as decoded by the
# scorbot-er4u-python project (Stack2): base 12770/90,
# shoulder 10216/90, elbow 10216/90, wrist motors 2511/90.
COUNTS_PER_DEG = [12770.0 / 90.0, 10216.0 / 90.0,
                  10216.0 / 90.0, 2511.0 / 90.0, 2511.0 / 90.0]
MAX_SPEED_COUNTS = 6500.0    # counts/s, arm motors (ini)
MAX_ACCEL_COUNTS = 11000.0   # counts/s^2, arm motors (ini)
PROFILE_A = 0.3              # double-S profile constant


def _dh(theta, a, d, alpha):
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [[ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0]]


def _mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4))
             for j in range(4)] for i in range(4)]


def _ident():
    return [[1.0 if i == j else 0.0 for j in range(4)]
            for i in range(4)]


def fk_matrix(joints_deg):
    """Full 4x4 homogeneous transform from the DH table."""
    T = _ident()
    for (off, a, d, al), q in zip(DH_TABLE, joints_deg):
        T = _mm(T, _dh(math.radians(q + off), a, d,
                       math.radians(al)))
    return T


def fk(joints_deg):
    """Forward kinematics: joints (deg, DLL array2 order)
    -> (x, y, z, pitch_deg, roll_deg) in the DLL array3
    convention. Pitch uses the verified identity
    pitch = -(J2+J3+J4); roll = J5."""
    T = fk_matrix(joints_deg)
    x, y, z = T[0][3], T[1][3], T[2][3]
    pitch = -(joints_deg[1] + joints_deg[2] + joints_deg[3])
    return (x, y, z, pitch, joints_deg[4])


def fk_planar(joints_deg):
    """Planar reduction of the same model (fast, exact for
    this arm's structure): with phi2 = -J2, phi3 = phi2 - J3
    and pitch = phi3 - J4, the chain runs in the signed
    radial plane. Kept as an independent implementation so
    tests can cross-check the matrix FK against it."""
    j1, j2, j3, j4, j5 = joints_deg
    phi2 = math.radians(-j2)
    phi3 = phi2 - math.radians(j3)
    pitch = phi3 - math.radians(j4)
    rho = (LINK_A1 + LINK_L * math.cos(phi2)
           + LINK_L * math.cos(phi3) + TOOL_D * math.cos(pitch))
    z = (BASE_HEIGHT + LINK_L * math.sin(phi2)
         + LINK_L * math.sin(phi3) + TOOL_D * math.sin(pitch))
    x = rho * math.cos(math.radians(j1))
    y = rho * math.sin(math.radians(j1))
    return (x, y, z, math.degrees(pitch), j5)


def _wrap_deg(a):
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def _solve_planar(j1, rho, z, pitch_deg, roll_deg, reference):
    """IK in one base frame: radial distance rho >= 0 along
    direction j1, pitch measured from that radial axis.
    Returns the best-scoring joint list, or None when the
    wrist centre is geometrically out of reach."""
    pitch = math.radians(pitch_deg)
    # wrist centre: back the tool length off along pitch
    wr = rho - TOOL_D * math.cos(pitch)
    wz = z - TOOL_D * math.sin(pitch)
    u = wr - LINK_A1
    v = wz - BASE_HEIGHT
    D = math.hypot(u, v)
    if D > 2.0 * LINK_L or D < 1e-9:
        return None
    beta = math.acos(max(-1.0, min(1.0, D / (2.0 * LINK_L))))
    base_ang = math.atan2(v, u)
    sols = []
    for sign in (+1.0, -1.0):
        phi2 = base_ang + sign * beta
        ex = LINK_L * math.cos(phi2)
        ey = LINK_L * math.sin(phi2)
        phi3 = math.atan2(v - ey, u - ex)
        j2 = -math.degrees(phi2)
        j3 = math.degrees(phi2 - phi3)
        j4 = math.degrees(phi3) - pitch_deg
        cand = [j1, j2, _wrap_deg(j3), _wrap_deg(j4), roll_deg]
        sols.append(cand)
    ref = reference if reference is not None else \
        [0.0, -120.28, 95.02, 88.81, 0.0]

    def score(c):
        outside = sum(1 for i, (lo, hi) in
                      enumerate(JOINT_LIMITS)
                      if not (lo <= c[i] <= hi))
        branch = 0.0 if c[2] >= 0.0 else 1000.0
        return (outside, branch
                + sum(abs(c[i] - ref[i]) for i in range(5)))

    sols.sort(key=score)
    return sols[0]


def ik(x, y, z, pitch_deg, roll_deg, reference=None):
    """Analytic inverse kinematics (planar 2-link + pitch
    constraint, the IJMPERD formulation in DLL coordinates).

    Returns a 5-joint list in degrees, or None when the pose
    is geometrically unreachable. Joint limits do NOT reject
    solutions (they are partly inferred - see JOINT_LIMITS);
    they only steer branch selection: in-limits first, then
    the arm's working branch (J3 >= 0, as in every recorded
    hardware pose), then closest to `reference` (or home).
    Use check_pose() for the limit/reachability verdict.

    Poses whose TCP folds back across the base axis (signed
    radial distance < 0 in the arm's own frame) appear in
    the atan2 frame flipped by 180 degrees; they are solved
    in the arm's true frame with a SIGNED radial distance
    when the primary frame has no solution."""
    pitch_deg = _wrap_deg(pitch_deg)
    j1 = math.degrees(math.atan2(y, x))
    rho = math.hypot(x, y)
    sol = _solve_planar(j1, rho, z, pitch_deg, roll_deg,
                        reference)
    if sol is not None:
        return sol
    return _solve_planar(_wrap_deg(j1 + 180.0), -rho, z,
                         pitch_deg, roll_deg, reference)


def within_limits(joints_deg):
    """Names of the joints outside JOINT_LIMITS (possibly
    empty). Advisory only - see the JOINT_LIMITS note."""
    bad = []
    for i, (lo, hi) in enumerate(JOINT_LIMITS):
        if not (lo - 1e-9 <= joints_deg[i] <= hi + 1e-9):
            bad.append("J%d=%.1f not in [%.0f, %.0f]"
                       % (i + 1, joints_deg[i], lo, hi))
    return bad


def check_pose(x, y, z, pitch_deg, roll_deg):
    """Pre-flight reachability check, mirroring the DLL's
    own error families: returns (ok, reason). ok=False only
    for geometric unreachability (the DLL's 908 family -
    certain). A solution outside the inferred joint limits
    is a 907-like WARNING with ok=True: the limits are
    partly inferred (see JOINT_LIMITS) and the DLL's own
    907 remains the authority."""
    rho = math.hypot(x, y)
    pitch = math.radians(_wrap_deg(pitch_deg))
    wr = rho - TOOL_D * math.cos(pitch)
    wz = z - TOOL_D * math.sin(pitch)
    D = math.hypot(wr - LINK_A1, wz - BASE_HEIGHT)
    if D > 2.0 * LINK_L:
        return (False,
                "908-like: wrist centre %.0fmm from the "
                "shoulder axis exceeds the %.0fmm two-link "
                "reach" % (D, 2.0 * LINK_L))
    sol = ik(x, y, z, pitch_deg, roll_deg)
    if sol is None:
        return (False, "908-like: no geometric solution")
    bad = within_limits(sol)
    notes = []
    if bad:
        notes.append("907-like warning (inferred limits): "
                     + "; ".join(bad))
    if D > 2.0 * LINK_L - 2.0 or D < 5.0:
        notes.append("912-like warning: elbow near-singular "
                     "(wrist centre %.0fmm from shoulder "
                     "axis)" % D)
    if notes:
        return (True, "; ".join(notes))
    return (True, "reachable")


def speed_factor(speed_percent):
    """DLL planner speed factor (Stack2 decode of the
    controller firmware): f = 0.3 + 0.007 * percent. Before
    any Speed call the planner defaults to f = 0.5; homing
    planner moves use f = 0.2."""
    return 0.3 + 0.007 * speed_percent


def path_duration_estimate(points5, speed_percent,
                           start5=None):
    """v41: planner-model duration estimate for a whole
    point sequence (e.g. one PATH), in seconds.

    IKs every point (um/mdeg in, as the bridge uses) and
    sums predict_duration_s() over consecutive segments;
    when start5 (the current pose, same format) is given,
    the approach segment start5 -> points5[0] is included
    as the first segment. Returns (total_s, [segment_s...])
    or (None, []) when any point has no IK solution - the
    caller treats that as "estimate unavailable", never as
    zero. Same status as predict_duration_s: the Stack2
    planner decode, UNVERIFIED against hardware timings;
    draw2 prints it beside the measured duration so the
    first hardware sessions calibrate the model."""
    seq = ([start5] if start5 is not None else []) \
        + list(points5)
    joints = []
    for pt in seq:
        sol = ik(pt[0] / 1000.0, pt[1] / 1000.0,
                 pt[2] / 1000.0, pt[3] / 1000.0,
                 pt[4] / 1000.0 if len(pt) > 4 else 0.0)
        if sol is None:
            return (None, [])
        joints.append(sol)
    segments = []
    total = 0.0
    for a, b in zip(joints, joints[1:]):
        t = predict_duration_s(a, b, speed_percent)
        segments.append(t)
        total += t
    return (total, segments)


def predict_duration_s(joints_from, joints_to, speed_percent):
    """Pre-move duration ESTIMATE from the controller's own
    planner model (Stack2's decode): per axis, counts delta
    D = |dJ| * counts-per-degree; the duration routine
    scales D by 1.5 / ((1 - A) * f) against MaxSpeed, and
    the move takes the max over axes (the acceleration check
    can only lengthen it, so this is a lower-bound-style
    estimate). UNVERIFIED against hardware timings - the
    live [predict] line from measured velocity remains the
    authoritative ETA once a move is running."""
    f = speed_factor(speed_percent)
    worst = 0.0
    for i in range(5):
        d_counts = abs(joints_to[i] - joints_from[i]) \
            * COUNTS_PER_DEG[i]
        t = (1.5 / ((1.0 - PROFILE_A) * f)) * d_counts \
            / MAX_SPEED_COUNTS
        if t > worst:
            worst = t
    return worst


# The three poses recorded on Maysam's hardware (DLL array2
# joints + DLL array3 XYZ/pitch), 25-26 Dec 2026.
KNOWN_POSES = {
    "home": {
        "joints": [0.0, -120.280, 95.020, 88.810, 0.0],
        "xyz": (169.030, 0.0, 504.328),
        "pitch": -63.548,
    },
    "near1": {
        "joints": [0.0, -19.531, 99.435, 23.608, 0.0],
        "xyz": (229.143, 0.0, 64.320),
        "pitch": -103.512,
    },
    "corner1": {
        "joints": [0.0, -7.567, 83.982, 37.061, 0.0],
        "xyz": (229.219, 0.0, 30.289),
        "pitch": -113.476,
    },
}


def self_test():
    """(max FK XYZ error in mm, max pitch error in deg)
    across the known hardware poses. ~0.01mm / ~0.001deg
    means the DH table + conventions reproduce this arm's
    controller exactly."""
    worst_mm = 0.0
    worst_deg = 0.0
    for pose in KNOWN_POSES.values():
        x, y, z, pitch, _ = fk(pose["joints"])
        ex, ey, ez = pose["xyz"]
        err = math.sqrt((x - ex) ** 2 + (y - ey) ** 2
                        + (z - ez) ** 2)
        worst_mm = max(worst_mm, err)
        worst_deg = max(worst_deg, abs(pitch - pose["pitch"]))
    return (worst_mm, worst_deg)


class FkCrossCheck:
    """Live consistency check: FK(joints) vs the XYZ the
    same controller reports, sample by sample. Divergence
    beyond `threshold_mm` for `need` consecutive samples is
    latched as an event (the caller prints/logs it). This
    NEVER stops motion: both data paths come from one
    controller, so a divergence means corrupt data or a
    broken model assumption - a decision input for the
    operator, not a safety trip."""

    def __init__(self, threshold_mm=5.0, need=5):
        self.threshold_mm = threshold_mm
        self.need = need
        self.run = 0
        self.events = 0
        self.max_err_mm = 0.0
        self.samples = 0
        self.latched = False

    def feed(self, joints_deg, xyz_mm):
        """Returns the current divergence in mm, or None if
        the sample is unusable."""
        if joints_deg is None or xyz_mm is None:
            return None
        try:
            fx, fy, fz, _, _ = fk(joints_deg)
        except Exception:
            return None
        err = math.sqrt((fx - xyz_mm[0]) ** 2
                        + (fy - xyz_mm[1]) ** 2
                        + (fz - xyz_mm[2]) ** 2)
        self.samples += 1
        if err > self.max_err_mm:
            self.max_err_mm = err
        if err > self.threshold_mm:
            self.run += 1
            if self.run >= self.need and not self.latched:
                self.latched = True
                self.events += 1
        else:
            self.run = 0
            self.latched = False
        return err

    @property
    def diverged(self):
        return self.latched
