# v39 research — SCORBOT-ER 4u: what the world knows, and what v39 adopted

Date: 27 Dec 2026. Commissioned by Maysam: "read ALL the research about
this robot, extract everything, use every existing scientific/open
project, search GitHub and similar sites, then write the best code."

Method: web search + full-text reads of the sources below; two GitHub
repos cloned and read at source level (Kutzer ScorBotToolbox,
Sebastianr8243/scorbot-er4u-python incl. its Ghidra/wire-level DLL
reverse engineering); the Mosebo USBC function reference (already in
this package) re-mined page by page; the DLL export list dumped from
the Kutzer toolbox's own USBC.dll copy with this package's
`pe_exports.py` and demangled. Every claim below is marked
**verified** (checked against our own controller data or by an exact
export-table match) or **unverified** (documented/decoded by others,
not yet exercised on Maysam's arm).

---

## Sources

1. **IJMPERD, Feb 2019** — "Experimental Verification of Kinematic
   Model of SCORBOT ER-4U" (academia.edu/38459941; mirrors on
   archive.org / Scribd). Standard-DH table + analytic IK formulation.
2. **Kutzer ScorBot Toolbox** — github.com/kutzer/ScorBotToolbox
   (US Naval Academy; ASEE 2023 paper, nemo.asee.org). MATLAB toolbox
   wrapping the same USBC.dll; ships its own USBC.dll copy (539,784
   bytes, 120 exports — same family as ours, 548,568 bytes).
3. **Sebastianr8243/scorbot-er4u-python** — github.com/Sebastianr8243/
   scorbot-er4u-python. A wire-protocol reimplementation: they bypass
   the DLL, speak USB directly, and document Ghidra-decoded DLL
   internals in `docs/protocol/` and `docs/requirements/` ("Stack2").
4. **Mosebo USBC function reference** (theoldrobots.com/book45/
   USBC-document.pdf) — the community-compiled DLL function manual
   already mined for v34–v38; re-read for v39.
5. **Intelitek spec sheet** cat#100586 rev.B (theoldrobots.com/book45/
   ER4u.pdf) and the ER 4u User Manual excerpts: axis ranges, 610mm
   reach, ±0.18mm repeatability, gripper 0–65/75mm, gear ratios
   127.1:1 (axes 1–3) / 65.5:1 (axes 4–5), effective axis speeds
   (base 20°/s, shoulder/elbow 26.3°/s, wrist pitch 83°/s, roll
   106°/s), payload 1kg full speed / 2.5kg reduced.
6. **ULPGC thesis** (Miranda Betancor, Univ. de Las Palmas de Gran
   Canaria, 2017, handle 10553/25527) and the OpenScorbot project
   (Univ. de La Laguna) behind it: controller behaviour notes.
7. **IJCA 2012** — "Vision System via USB for Object Recognition and
   Manipulation with Scorbot-ER 4U" (research.ijcaonline.org,
   vol.56 no.18): vision + MED trajectory sorting; surveys earlier
   drawing/laser and tic-tac-toe projects (all used pre-recorded
   poses; none did sheet-frame calibration like our calib/draw2).

---

## The top 10 findings

### 1. The DH table is published — and it reproduces OUR controller exactly (verified)
Standard DH (a, d, α): J1 (16, 349, −π/2), J2 (221, 0, 0),
J3 (221, 0, 0), J4 (0, 0, +π/2) with a +90° θ-offset on J4,
J5 (0, 145, 0). Feeding the DLL joint arrays of our three recorded
hardware poses (home / near1 / corner1) through this FK reproduces
the DLL's own XYZ with **max error 0.012mm**, and the pitch identity
**pitch = −(J2+J3+J4)** holds exactly on all three. Kutzer's table
corroborates every length but uses α1 = +π/2; our controller's data
fits −π/2, so −π/2 is what v39 uses. Legacy OpenScorbot values
(d1=364, links 220) do NOT fit this arm.

### 2. ShowTorque was registered with a non-existent name — torque has been silently OFF since v34 (verified, bug fixed)
The real export is `?ShowTorque@@YAHEP6AXPAX@Z@Z` =
`int ShowTorque(unsigned char group, CallBackFun)`. v34–v38 resolved
`?ShowTorque@@YAHP6AXPAX@Z@Z` (no group argument), which does not
exist in the DLL, so GetProcAddress returned NULL and the monitor
never started — matching the hardware symptom (TQ=n/a in every
session). Mosebo's one-argument documentation is wrong; the export
table governs. v39 registers `ShowTorque('A', cb)`. Whether the
callback now fires, and what its payload means, is **hardware
pending** (payload layout remains the long[8] assumption).

### 3. The native [live] line printed the wrong joints (verified, bug fixed)
StreamWait printed array2[1..4] labelled J1..J4. array2[0] is the
base (proven by the FK fit: the recorded joints_mdeg arrays are
array2[0..3] and they reproduce XYZ exactly). Python never parsed
the printed joints, so only the human-facing labels were wrong —
but Maysam reads those lines. v39 prints array2[0..4] as J1..J5.

### 4. Three different joint-limit conventions circulate — only FK is trustworthy (verified conflict)
The paper/Scorbase display gives J2 as +130/−35; Kutzer's
experimentally measured BSEPR limits (their DH convention) put J3
negative-only; our DLL array2 sits at J2 = −120.28° at home, outside
both published J2 ranges. Mapped through the only consistent
relation (display = 90° + J2_array2), the array2 limits are
J2 ∈ [−125°, +40°] — home is 4.7° from the inferred limit, which
fits the folded-back home stance. v39 therefore treats joint
limits as **advisory warnings** (inferred) and hard-blocks only on
geometric unreachability; the DLL's own 906/907 errors remain the
authority. Anyone reusing published ER 4u limits in DLL coordinates
without this mapping will reject the robot's own home position.

### 5. The DLL planner is fully decoded: double-S profile, speed factor f = 0.3 + 0.007·percent (unverified on our arm, high-quality source)
Stack2's firmware decode: 24ms tick (16 × 1.5ms), setpoints
start + trunc(Δ·s) in integer counts, profile constant A = 0.3,
MaxSpeed 6500 counts/s and MaxAccel 11000 counts/s² per arm motor
(from the controller's ER4Ax*.ini; gripper 15000/50000). Counts per
degree: base ≈141.9, shoulder/elbow ≈113.5, wrist motors ≈27.9.
The duration routine scales Δcounts by 1.5/((1−A)·f) against
MaxSpeed and takes the max over axes. v39 adopts this as the
pre-move duration ESTIMATE (labelled unverified; the live
[predict] line from measured velocity stays authoritative).
Homing planner moves use f = 0.2; the pre-Speed default is f = 0.5.

### 6. The controller's impact threshold is a position error of ~70 counts (decoded)
ImpactDetect trips error 201 when a signed position-error word
exceeds 70 counts on arm axes (300 gripper) — ≈0.5–0.6° at
shoulder/base. That is the physical scale behind our following-
error collision detector, and it means genuine 6–10ms impact
peaks remain invisible at 10Hz polling (as our standards doc
already concluded). No change; documented for calibration of
expectations.

### 7. MoveJoint works on XYZ-taught points — joint-space travel needs no new constants (verified from two sources)
The ABS_JOINT point-type constant is NOT in Mosebo (it lives in
USBCDEF.h, which we don't have), and guessing it was rejected.
But MoveJoint(vector, point, …) moves to a STORED point without
path care (Mosebo p.41; Stack2 coverage agrees), and a point
taught via Teach(ABS_XYZ_A) stores its joint equivalent
(GetPointInfo returns both). So v39's JGOTO = Teach(ABS_XYZ_A) +
MoveJoint — joint-interpolated travel for long pen-up moves,
with zero guessed constants. Hardware pending: first JGOTO
should be a short, watched move.

### 8. The gripper has a metric API we never used (documented + export-verified)
`GetJaw(short* perc, short* mm)` (whole percent truncated, mm
rounded — Stack2 byte-matched) and `JawMetric(short mm)` (move to
any width 0–70mm via the DLL's own planner at speed factor 1.0).
v39 adds JAW (read-back, also auto-reported after OPEN/CLOSE) and
GRIPMM (clamped 0–70). The vendor's 65/75mm figures are with/
without gripper pads; the DLL's own OpenGripper target is 70mm
(Stack2), hence the 70 clamp. Hardware pending.

### 9. GetMotionStatus is a documented synchronous "is it moving" query (export-verified)
`?GetMotionStatus@@YAHH@Z` = int GetMotionStatus(int) (Mosebo:
group char, returns true while in motion). v39 polls it in
StreamWait as an ADDITIONAL settle witness: a full settle also
requires MS=0 — with a hard 3s cap after which encoder evidence
wins and a SETTLE NOTE prints (semantics unverified on our DLL
build; it can delay a settle by at most 3s, never hang it).
ShowPositErr (per-axis following-error callback) is subscribed
display-only as PE= in [live]; its payload layout is undocumented
(Stack2's wire decode puts position error in counts, consistent
with — not proof of — a counts payload here).

### 10. The vendor trajectory features we don't use are real but unsafe to adopt blind (documented, semantics unknown)
MoveSplineJoint / MoveSplineLinear / MoveSplineJointTime (whole
vector ranges in one call) and MoveCircularVect (true circular
arcs) exist with signatures only — every parameter description in
Mosebo is "???", and Stack2 never ran them. Adopting them blind
would replace a hardware-proven bridge PATH with an unknown.
Rejected for v39; the safe experiment path is the DLL's own
simulation mode (Initialization sMode=2 runs "as if homed"):
probe spline return codes there before any hardware call.
Time(group, ms) is documented and decoded (sets the NEXT move's
duration; the DLL refuses a too-short time with error 909 and
calls Stop('&') itself) — rejected for motion paths because a
refused Time would self-stop the session and it conflicts with
the PATH pass-through model; its model is what finding 5 adopts.

---

## What v39 adopted

| Adoption | Where | Status |
|---|---|---|
| DH forward kinematics (verified table) | `hand/smart_kinematics.py` `fk()` | verified vs hardware poses (0.012mm) |
| Analytic IK (paper formulation, DLL coordinates, flipped-frame completion) | `ik()` | verified by 5000-pose FK round-trip, 0.0000 worst error |
| Reachability pre-flight (908 hard block; 907/912 advisory) | `check_pose()`, wired into draw2 before any motion | sim-proven (caught the old sim sheet, below) |
| Live FK cross-check (>5mm sustained → DIVERGENCE; draw2 pre-flight gate) | `FkCrossCheck`, JogBridge reader thread | unit-tested; hardware pending. Caveat: XYZ and joints come from the SAME controller — this detects data/frame corruption, not an independent sensor fault |
| Planner duration model for estimates | `predict_duration_s()`, draw2 approach estimate | unverified model, labelled as such |
| ShowTorque real signature | probe.cpp | code-verified vs export table; callback firing hardware pending |
| [live] J1..J5 fix + MS= + PE= fields | probe.cpp StreamWait | code-verified |
| GetMotionStatus settle witness (3s cap) | probe.cpp StreamWait | hardware pending |
| ShowPositErr subscription, PE= display only | probe.cpp | hardware pending |
| JGOTO (Teach + MoveJoint) + `jgoto` command | probe.cpp, jog_record.py, sim | sim-tested; hardware pending |
| JAW / GRIPMM (GetJaw / JawMetric) + `jaw` / `gripmm` commands | probe.cpp, jog_record.py, sim | sim-tested; hardware pending |
| Sim prompt audit + auto-confirm (below) | jog_record.py, sim_bridge.py | regression-tested unattended |

## What was rejected, and why

- **ABS_JOINT native point store (SetJoints)** — the numeric
  constant is unverifiable from available sources; guessing a
  point-type constant risks teaching a corrupt point. JGOTO
  achieves the goal without it. Unblock: read USBCDEF.h on the
  laptop (C:\Intelitek\SCORBASE) and send the constants.
- **MoveSplineJoint/Linear, MoveCircularVect** — signatures only,
  zero semantics, zero recordings. Future: DLL simulation-mode
  probing first (finding 10).
- **Time() in motion paths** — self-Stop on refusal + model
  conflict (finding 10).
- **SetJoint / Impact()** — Stack2: SetJoint returns 0 online with
  no motion; Impact is offline/sim only. No-ops for us.
- **Kutzer DH α1=+π/2 and BSEPR limits, OpenScorbot link
  lengths** — contradicted by our controller's own data
  (findings 1, 4).
- **Published joint limits as hard blocks** — would reject the
  robot's own home pose (finding 4); advisory only.
- **IJCA-style pre-recorded-pose vision sorting** — our
  sheet-frame calibration is strictly more general for drawing;
  nothing to adopt for this build.

## The sim rehearsal findings (folded into v39)

A local --sim rehearsal of v38 surfaced two things:

1. **draw2's pencil-change guard blocked forever** in
   --sim + --script mode: `verify_touch_at_start` →
   `guided_touch` → a stdin prompt nobody can answer in an
   unattended rehearsal. Prompt audit of the whole program:
   the main jog prompt is unreachable in script mode; the
   draw2 preview confirmation is covered by --yes (and now
   auto-confirms in --sim --script runs only — interactive
   sim keeps it, and the real bridge always keeps it unless
   --yes); there is NO post-collision acknowledgement prompt
   anywhere (script mode aborts on the failure counters; the
   native bridge ends the session itself). Fix: in sim mode
   `guided_touch` auto-confirms synthetically at the fake
   bridge's sheet height, exactly as calib's touches are
   synthetic in sim. Regression test: `test_sim_script_
   unattended` runs calib + draw2 with stdin=/dev/null and
   no --yes and asserts SCRIPT DONE + PENCIL GUARD OK +
   DRAW2 DONE.
2. **The v39 IK pre-flight immediately caught the sim's own
   synthetic sheet**: at (230, −105) with pitch −113.5°, its
   far points need a wrist-centre distance of ~450mm >
   442mm — the DLL would have refused them with 908 on
   hardware; the v38 sim never modelled reachability, so it
   "drew" an undrawable sheet. The fixture was moved to
   (50, −220), where every sheet point is reachable at the
   synthetic pitch (worst ~425mm). Lesson recorded: the sim
   is a rehearsal of the SOFTWARE, not of the workspace —
   sheet placement on the real table must satisfy the same
   reachability at the drawing pitch, and draw2's pre-flight
   now checks it before any motion.

## Hardware-pending list (first v39 session)

1. TQ= values in [live]: does the corrected ShowTorque
   registration fire? Do values move with load? (Then: does
   the torque baseline arm, and does the torque collision
   detector now work for the first time?)
2. PE= values: plausible counts? Do they grow under load /
   shrink at settle?
3. MS= behaviour: 1 while moving, 0 at rest? Any SETTLE
   NOTE lines (would mean MS disagrees with encoders)?
4. JGOTO: first a short watched hop (near1 → home region),
   compare feel/time vs GOTO.
5. JAW after OPEN/CLOSE and GRIPMM 25: do the reported mm
   match a ruler/caliper on the fingers?
6. FK cross-check: max_err over a session should sit at
   ~0.0x mm; any DIVERGENCE line is a finding, save the log.
7. Everything still pending from v35–v38 (PATH blending
   quality on hardware, collision Stop, draw2 squareness,
   first real verify AP/RP).
