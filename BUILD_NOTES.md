# v43 BUILD NOTES (28 Dec 2026)

Built overnight in SIMULATION ONLY after the failed
27-28 Dec live session. Nothing installed on the laptop,
no robot motion. Design + root-cause analysis:
`docs/v43-changes.md` and the v43 report.

Native (cpp/probe.cpp, banner v43, exe 268,800 bytes -
zig 0.15.2 `zig c++ -target x86-windows-gnu -O2`, PE32
i386; v42 was 267,264):
- RefuseZeroLength beside the v42 gate: GOTO / JGOTO /
  MOVE target / every PATH segment within 0.3mm of the
  current read-back is REJECTED (v43 guard), no motion
  called - the error 586 guard.
- StreamWait: settle min-wait 1.5s + distance/150mm/s
  (cap 10s) before any SETTLED / SETTLE FAIL verdict;
  stall watch 4s -> 6s; torque trip regime-gated
  (TRAVEL: S > 3x threshold x5 samples; CONTACT: v42
  rule). Stall / follow / error-201 ungated.

Python (hand/jog_record.py VERSION v43):
- hand/tip_frame.py: pencil-tip offset model solved
  from the zero/1cm pair (observable part exact,
  |d| >= 66.52mm; adopted d = (-64.9, -35.0, +6.0)mm,
  |d| = 74 prior), tip_ik (fixed-point, < 0.002mm),
  segment_tip_path (bisection on measured bow,
  0.4mm tolerance), SheetModel from the user's data.
- `sgoto` (sheet-frame tip move at pitch -113 deg),
  `tippos`, RESIDUAL print after every absolute move,
  zero-length refusal, home-pitch warning on gotoxyz,
  draw2 TIP MODE when a v43 calib + saved tool_offset
  are present (legacy draw otherwise unchanged).
- smart.CollisionWatch: travel_regime gating mirror.
- sim_bridge: zero-length GOTO/JGOTO refusal mirror.

Validation: test_v43 all pass; test_smart + v35..v42
green (pins bumped); tests/test_bridge.py green;
tests/test_api.py fails on `import cv2` (pre-existing
env gap, untouched). Monte Carlo (2000 placements x2
modes, 500 draws): method NEW p95 0.89mm vs OLD p95
16.4mm; zero undetected >2mm; draws max deviation p95
0.39mm. 10/10 unattended sim rehearsals clean.

---

# v42 BUILD NOTES (27 Dec 2026)

Commissioned after the first live calib session (three
process deaths lost recorded touches; speed was
startup-only and cost a re-home; the touch dialogue had
no way back from one step too deep). Design detail in
`docs/v42-changes.md`. **Nothing in v42 has been run on
hardware** — native compile + Python unit/sim tests only,
including the full unattended sim+script rehearsal. All
previous suites stay green (smart 3418, v35 23, v36 30,
v37 51, v38 56, v39 67, v40 all, v41 all, v42 all).

## What changed

Native (cpp/probe.cpp, banner v42, exe 267,264 bytes —
zig 0.15.2 `zig c++ -target x86-windows-gnu -O2`, PE32
i386; v41 was 264,192):
- ONE mandatory motion gate: ValidateTarget() checks
  GOTO / JGOTO / every PATH point (whole path BEFORE
  teaching) / MOVE+PITCH computed targets against the
  Python v34 safety box anchored at the post-homing
  pose (X/Y +-350mm, Z -650/+250mm, pitch +-180deg,
  roll +-60deg). Rejection prints REJECTED (v42 gate),
  no motion is called. This is the converged Copilot /
  ChatGPT review finding, fixed on the native side.
- Strict parsing: StrictLong + exact token counts
  replace every sscanf numeric read in bridge-jog and
  the atoi() argv reads; trailing garbage, non-numbers
  and overflows are rejected, never silently zeroed.
- New SPEED <1-100> command: runtime Speed('A', n)
  (+ SpeedLin when present); updates the session speed.
- DLL call sequences, homing, settle logic and the MARK
  flow are UNCHANGED.

Python (hand/jog_record.py VERSION v42, hand/sim_bridge.py):
- Calib persistence: every confirmed touch is written
  to calibration_progress.json IMMEDIATELY (atomic
  temp + os.replace), with its timestamp; the file is
  also written on stage change and on any clean exit
  mid-calib. `calib resume` rebuilds the state; `calib`
  offers resume when a file exists (EOF defaults to
  resume); only `calib abort` clears it. Corners may be
  taught in any order (`corner <1-4>`); the next corner
  is always the first incomplete one.
- Touch dialogue: 'u' raises 1mm and re-asks (descent
  then continues in 1mm steps), 'a' aborts safely (lift
  10mm, program keeps running). KeyboardInterrupt
  anywhere inside a touch is the same safe abort (v41
  caught it only at the prompt; an interrupt during a
  descent MOVE killed the whole program).
- `speed <1-100>` runtime command (native SPEED; the
  legacy draw uses the live session speed).
- `gotoxyz X Y Z` (mm): one smooth absolute MoveLinear
  through the Python box + native gate, pitch/roll held.
- --check and the startup SELF-CHECK report stored
  calib progress. SimBridge mirrors SPEED.

## Tests

hand/test_v42.py (new, all passing): version/native
markers (gate call sites >= 6, no atol(/atoi( left),
whole-PATH gate line, SPEED), progress save/load
round-trip (atomicity, timestamps, corrupt/unknown
files -> None, clear), resume semantics with
out-of-order corners, averaging of resumed touches,
guided_touch 'u'/'a'/interrupt-during-MOVE against a
fake bridge (raise recorded 1mm higher; abort lifts and
records nothing; no exception escapes), gotoxyz +
speed on SimBridge (out-of-box refused with NO GOTO
sent), and the full unattended --sim --script rehearsal
(speed -> gotoxyz -> session -> calib -> draw2, stdin
closed) asserting SCRIPT DONE + SESSION SUMMARY +
DRAW2 DONE. Also verified interactively in sim: a
seeded progress file (corner3 complete) resumed, two
corner1 touches were saved immediately (3/8, 4/8) with
timestamps, and the next-corner pointer advanced to
corner2.

## Still needs hardware verification (do NOT assume)

The v42 gate's home anchor line vs the real home pose;
a deliberately out-of-box native rejection; runtime
SPEED return values on the real DLL; plus everything
from the v35-v41 lists (PATH blending, ShowTorque,
collision Stop, draw2 squareness, TQPROBE pass 2,
PLANNER MODEL CHECK ratio, session checklist on the
real bridge).

---

# v41 BUILD NOTES (27 Dec 2026)

Research round 3 + the guided session release. Maysam's
order: read all credible articles in the world about this
robot, all existing programs and similar programs, update
the code — "tonight we smash it". Full research in
`docs/v41-research.md`. **Nothing in v41 has been run on
hardware** — native compile + Python unit/sim tests only,
including the full unattended sim+script rehearsal. All
previous suites stay green (smart 3418, v35 23, v36 30,
v37 51, v38 56, v39 67, v40 all, v41 all incl. rehearsal).

## What round 3 found (and did not find)

Third sweep of the ER 4u world: a NEW ESP32 replacement-
controller project (ColumbiaGadgetWorks — the documented
escape route if the driver problem ever becomes permanent;
confirms DB-50/PC510 hardware facts); Sebastianr8243's
project has moved past the DLL to a wire protocol + LeRobot
(his stale-USB-message replay observation may explain a
post-hiccup 201; his "error 576" is wire-protocol only,
NOT adopted). Vendor primaries corroborate the advisory
limits/gear ratios; the two vendor payload figures CONFLICT
(2.1kg spec sheet vs 1kg manual) and no vendor encoder CPR
exists. NOT FOUND, third time: ShowTorque payload, any
circular/spline usage example, any signed driver. The
similar-programs sweep (Dobot/xArm/myCobot/Annin/MoveIt/
GRBL/plotter practice) confirmed the existing zone-cap,
baseline-threshold and persistence designs against their
published sources, and priced the alternatives honestly in
the research doc (junction-deviation law, TOPP, spring
holder — each adopted, reserved or rejected WITH reasons).

## What changed

Native (cpp/probe.cpp, banner v41, exe 264,192 bytes —
built with zig 0.15.2 `zig c++ -target x86-windows-gnu
-O2`, PE32 i386; the v40 exe was built with a different
zig build, so the size differs more than the code delta:
the install check is THIS number, 264192):
- TQPROBE second dwell pass: if no candidate delivers
  callbacks at 400ms, every candidate is retried at
  1500ms before concluding (the callback rate is as
  undocumented as the payload; a slow callback must not
  be misread as a dead one). Line formats unchanged.
- No new exports, no signature changes, no command
  changes.

Python (hand/jog_record.py VERSION v41, hand/smart_
kinematics.py, hand/sim_bridge.py):
- NEW `session` command: the guided pre-session
  checklist for tonight — torqueprobe → homesw →
  jteach near1 run automatically in order, each waited
  on and summarised (SESSION STEP n RESULT + SESSION
  SUMMARY), then calib and draw2 are named as the manual
  steps 4–5. Reads no stdin: valid as a --script command
  and rehearsed unattended in --sim --script.
- Reader queues for TQPROBE DONE / per-arg / HOMESW
  lines (JogBridge + SimBridge parity) power the waits.
- do_jteach() extracted from the main loop (identical
  behaviour); the checklist and the `jteach` command
  share the one path.
- draw2 planner-model timing: kin.path_duration_
  estimate() (IK + Stack2 duration model per segment)
  prints DRAW2 PLAN (travel/draw/lift estimates + per-
  side draw times) before motion, and PLANNER MODEL
  CHECK after the draw compares predicted vs measured
  pen-down time. The draw speed itself is UNCHANGED —
  still the single uniform capped speed (v37); the model
  is measurement, not a retiming.
- Fresh-eyes fix: the reader counted up to THREE lines
  per collision event (trip + Stop + session-ended
  lines); only the "COLLISION source=" trip line counts
  now, so the v36 script-abort counter is truthful.
- Sim synthetic library gains the real near1 pose so the
  rehearsal exercises the full session checklist.

## Tests

hand/test_v41.py (new): version/native markers, path
duration estimate vs predict_duration_s, reader regexes,
the collision-count fix, do_jteach in sim (ok/error),
the session checklist in sim (all three step verdicts +
summary + a no-stdin source audit), and the full
unattended rehearsal (session → calib → draw2 → jteach →
torqueprobe → homesw → explain, stdin closed) asserting
SCRIPT DONE + SESSION SUMMARY + DRAW2 PLAN + PLANNER
MODEL CHECK + DRAW2 DONE. All suites run green twice
(workspace + extracted zip), same protocol as v39/v40.

## Still needs hardware verification (do NOT assume)

Everything from the v35–v40 lists, PLUS the v41-specific
items in the final report: TQPROBE pass-2 behaviour (only
observable if pass 1 finds nothing), the PLANNER MODEL
CHECK ratio on real moves (the model's first calibration
data), and the session checklist end-to-end on the real
bridge. The spring pen holder (research doc B3) is a
hardware recommendation, not code.

---

# v40 BUILD NOTES (27 Dec 2026)

The wider-sweep upgrade. Maysam's order: check again, search
deeply - all the websites, LinkedIn, everywhere, and the
books - then update the code. Full research in
`docs/v40-research.md` (every source graded verified /
snippet / unverified, explicit adopt-reject-park, and an
explicit list of what was searched and NOT found).
**Nothing in v40 has been run on hardware** - native compile
+ Python unit/sim tests only. All v39 safety behaviour is
kept; all previous suites stay green (smart 3418, v35 23,
v36 30, v37 51, v38 56, v39 67, v40 104).

## Headline: the vendor's own headers were found

A 2009 NI-forum attachment (USBC.zip) contains Intelitek's
USBC.h / USBCDEF.h / ERROR.H from a SCORBASE installation
folder. Three consequences:

1. **ABS_JOINT = 0** (USBCDEF.h) - the constant v39 refused
   to guess. Adopted: native JTEACH (SetJoints, export
   `?SetJoints@@YAHPADFPAJFJ@Z` confirmed in a real export
   dump) + GetPointInfo read-back; Python `jteach <name>`
   computes joints with the verified IK and accepts the
   point only if the read-back matches within 2mm / 1deg.
2. **ERROR.H** - the official error table is now
   smart.ERROR_INFO (64 codes, EN + Persian): `explain
   <code>`, one-time in-session annotation of error lines,
   and the SELF-CHECK key-code table (561/201/911/906/907/
   908).
3. **ShowTorque's argument is an axis selector** (USBC.h),
   not a group char - v40 adds TQPROBE, a no-motion
   diagnostic that registers candidates {0..6, 65}, counts
   callbacks, and restores the best (re-capturing the
   torque baseline). Plus HOMESW (ShowHomeSwitches
   snapshot) for 561/563 triage, mirroring Intelitek's own
   homing procedure from their helpdesk KB.

Also new: docs/permanent-driver-options.md (the vendor's
Memory-Integrity article is NOT our blocker; the persistent
routes - one-boot, test-signing + self-signed cert,
dedicated machine - documented with honest caveats; nothing
automated), and a build-variance warning in
docs/dll-exports-decoded.md (the Kutzer DLL copy lacks
GetMotionStatus/splines entirely - three builds, three
surfaces; defensive resolution stays).

Rejected with evidence: MoveTorque (vendor-documented
motor-burning risk). Parked: splines (absent even from the
vendor header), MoveCircularVect (no usage example
anywhere), SetToolOffset (not in the checkable export
dump). NOT found despite the sweep: any other USBCDEF.h
copy, any spline/circular usage, any ShowTorque payload
documentation, any signed ERUSB driver, any ER 4u substance
on robot-forum/Reddit/Stack Overflow, any textbook
treatment of this arm.

## Native (cpp/probe.cpp, banner v40, exe 324,608 bytes)

- New optional exports (exact mangled names, absent = the
  one feature off): SetJoints, GetPointInfo,
  ShowHomeSwitches, CloseHomeSwitches; startup prints a
  "v40 exports (optional)" line.
- New commands in bridge-jog: JTEACH (teach only, no
  motion; vector "VJ"), TQPROBE (no motion; restores the
  best torque registration + baseline afterwards), HOMESW
  (3s display-only snapshot).
- Startup ShowTorque('A') registration unchanged, plus a
  printed v40 hint pointing at TQPROBE if TQ= stays frozen.

## Python

- smart.ERROR_INFO / explain_error /
  format_error_explanation / KEY_ERROR_CODES.
- jog_record v40: `jteach`, `torqueprobe`, `homesw`,
  `explain` commands; reader parses JTEACH READBACK into a
  queue and annotates documented error codes once per
  session; SELF-CHECK prints the key-code table.
- sim_bridge: JTEACH (FK read-back), TQPROBE, HOMESW
  mirrors; wait_jteach.
- Tests: hand/test_v40.py (104 checks). Full unattended
  sim+script rehearsal (calib, draw2, jteach, torqueprobe,
  homesw, explain) completes with SCRIPT DONE.

---

# v39 BUILD NOTES (27 Dec 2026)

The research-driven upgrade. Maysam's order: read ALL the
research on this robot (papers, GitHub, university projects),
extract everything, then write the best code. Full research
in `docs/v39-research.md` (sources, top-10 findings,
adopt/reject with reasons, verified vs unverified).
**Nothing in v39 has been run on hardware** — native compile
+ Python unit/sim tests only. All v38 safety behaviour is
kept; all previous suites stay green (smart 3418, v35 23,
v36 30, v37 51, v38 56, v39 67).

## Headline: two silent bugs fixed

1. **ShowTorque never existed under the name we resolved.**
   The real export is `?ShowTorque@@YAHEP6AXPAX@Z@Z`
   (takes a group char). v34–v38's GetProcAddress failed,
   so torque monitoring was OFF in every session (TQ=n/a
   on hardware was this bug, not a quiet callback). v39
   registers `ShowTorque('A', cb)`. Whether the callback
   fires now is the first hardware check.
2. **[live] printed the wrong joints** (array2[1..4]
   labelled J1..J4). array2[0] is the base — proven by the
   FK fit below. Python never parsed them; only the labels
   Maysam reads were wrong. Now J1..J5 from array2[0..4].

## Native (cpp/probe.cpp, banner v39, exe 322,048 bytes)

- ShowTorque: correct typedef/name/call (above).
- [live] line: J1..J5 fixed; new fields MS= (GetMotionStatus
  `?GetMotionStatus@@YAHH@Z`, advisory settle witness in
  StreamWait: full settle also waits for MS=0, hard cap 3s,
  then encoder evidence wins with a SETTLE NOTE) and PE=
  (ShowPositErr `?ShowPositErr@@YAHP6AXPAX@Z@Z` following
  error, display only, payload layout assumed long[8]).
- New commands (all exports resolved defensively):
  JGOTO (Teach ABS_XYZ_A + MoveJoint
  `?MoveJoint@@YAHPADF0F@Z` — joint-interpolated travel;
  the ABS_JOINT constant was NOT guessed), JAW (GetJaw
  `?GetJaw@@YAHPAF0@Z`, also auto-printed after
  OPEN/CLOSE), GRIPMM (JawMetric `?JawMetric@@YAHF@Z`,
  clamped 0..70mm, gripper-style error handling).
- main() also stops the PositErr monitor on exit.

## Python (hand/jog_record.py v39, hand/smart_kinematics.py NEW,
## hand/sim_bridge.py)

1. **Kinematics module** (smart_kinematics.py): FK from the
   published DH table (IJMPERD 2019), VERIFIED against the
   arm's three recorded hardware poses — max error
   0.012mm, pitch identity pitch = −(J2+J3+J4) exact.
   Analytic IK (5000-pose FK round-trip, worst error
   0.0000), joint limits (partly INFERRED — three published
   conventions disagree; see the module header), counts /
   duration model from the decoded planner (f = 0.3 +
   0.007·pct; estimate only).
2. **FK cross-check**: the reader thread feeds every
   [live] sample's joints+XYZ into FkCrossCheck; >5mm
   sustained (5 samples) prints [fk] DIVERGENCE once per
   latch and increments a counter; draw2's pre-flight
   refuses to start while latched. Advisory by design —
   both data paths come from the same controller.
3. **draw2 pre-flight**: IK reachability of every path
   point before any motion (geometric unreachability =
   abort, mirroring DLL 908; inferred-limit/singularity
   findings = warnings) + a planner-model estimate of the
   travel approach time.
4. **New commands**: `jgoto <name>`, `jaw`, `gripmm <mm>`
   (HELP updated; SimBridge implements all three).
5. **Sim prompt audit + fix** (folded-in finding): the
   draw2 pencil guard blocked forever on a stdin prompt in
   --sim --script runs. guided_touch now auto-confirms
   synthetically at the sim sheet height (all sim runs,
   like calib's synthetic touches); the draw2 preview
   auto-confirms only in --sim --script runs (interactive
   sim and the real bridge keep their prompts; --yes still
   covers the real preview). Audit: the main jog prompt is
   unreachable in script mode; no post-collision
   acknowledgement prompt exists anywhere. Regression
   test runs calib+draw2 unattended (stdin closed, no
   --yes) to SCRIPT DONE + PENCIL GUARD OK + DRAW2 DONE.
6. **Sim sheet moved** (230,−105) → (50,−220): the new
   pre-flight caught the old fixture's far points as
   genuinely unreachable at the drawing pitch (wrist
   centre ~450mm > 442mm reach; the v38 sim never modelled
   reachability). All synthetic sheet points are now
   reachable (worst ~425mm).
7. SELF-CHECK gains kinematics lines (FK self-test result,
   cross-check status, corrected torque note). test_v37 /
   test_v38 version pins updated to v39 (established
   pattern).

## Tests

- test_v39.py NEW: 67 checks — FK/IK/limits/duration/
  cross-check, LIVE_RE formats, native source markers,
  sim commands, sim touch auto-confirm, both draw2
  pre-flight aborts, the unattended sim+script regression.
- All suites: smart 3418/3418, v35 23/23, v36 30/30,
  v37 51/51, v38 56/56, v39 67/67.
- tests/ (API) untouched; its cv2 import failure in this
  VM is pre-existing and unrelated.

## Hardware-pending (first v39 session)

TQ= firing at last? PE= plausibility; MS= settle behaviour
(SETTLE NOTE lines?); JGOTO feel/time vs GOTO (short
watched hop first); JAW/GRIPMM vs a ruler on the fingers;
FK cross-check max error over a session; plus the standing
v35–v38 list (PATH blending, collision Stop, draw2
squareness, first verify AP/RP). See
docs/v39-research.md for the full checklist.

# v38 BUILD NOTES (27 Dec 2026)

The standards-driven upgrade: SS6 items 1-7 of
`docs/standards-and-methods.md`, plus three refinements
the user asked for in the same build ("keep designing it
better and better"): PATH PREVIEW (8), `--sim` simulation
mode (9) and the startup SELF-CHECK (10). **Nothing in
v38 has been run on hardware** - native compile + Python
stub/sim tests only. Per feature, what is sim-proven vs
hardware-pending is stated explicitly.

## Native (cpp/probe.cpp, banner v38, exe 317,440 bytes)

- PATH protocol: PT lines accept an optional 6th value,
  the PER-POINT pass (0 = fine, else 500-50000um). A
  non-final point with pass 0 gets the full settle wait
  (WaitUntilSettled); a pass>0 point keeps the v37
  StreamWait pass-through. The bridge prints
  `PATH PT i pass=<n>um (fine)` lines so the log shows
  exactly what was used. Header-only PT lines (5 values)
  still work with the header pass as the default.
- StreamWait velocity: alpha-beta estimator (alpha 0.6,
  beta 0.15, actual dt clamped 50-300ms) replaces the
  EMA (alpha 0.4) for [predict] and the overshoot-risk
  estimate. Collision watch logic unchanged.

## Python (hand/jog_record.py v38, hand/smart.py,
## hand/sim_bridge.py NEW)

1. **Per-point pass + touch = fine.** send_path takes
   `passes_um` (default first/final 0, via = header
   pass); draw2 sends travel [3000, 0], draw
   [0, 3000, 3000, 3000, 0], lift [3000, 0]; legacy
   draw keeps its default (touch point first = fine).
2. **50% segment cap.** smart.capped_pass_values caps
   every non-final pass at half the shorter adjacent
   segment (ABB zonedata / KUKA $APO rule); a cap below
   500um collapses to fine; every clamp is printed
   (`PATH PASS CAP: ...`) before motion.
3. **Calib centre check + same-direction approach.**
   After the 4 corners (each still touched twice and
   averaged), calib enters a centre stage: `centre`
   GOTOs 10mm above the fitted sheet centre, `touch`
   takes the check touch; make_calibration stores
   center_check {predicted, measured, residual, dz,
   accepted} and the calibration is valid only if the
   residual is <= 2mm. guided_touch now backs off
   -10mm X and re-approaches +10mm X before every
   descent, so all touches share one approach direction
   (backlash consistency). calibration.json also stores
   pencil_touch_z_mm (corner1 touch Z = stick-out proxy).
4. **Pencil-change guard.** draw2 in real sessions
   (guard_touch=True from main) runs
   verify_touch_at_start: settled GOTO 15mm above the
   square start, stepped zero-pressure touch, abort if
   |measured Z - frame Z| > 2mm with a recalibrate
   message. Direct API calls default guard off so unit
   tests stay hardware-free; main always enables it.
5. **Alpha-beta velocity.** smart.AlphaBetaEstimator
   (0.6/0.15); VelocityEstimator maps legacy alpha=0.4
   constructions onto it, alpha=1.0 still raw. The
   uniformity report's side mean/trend comes from the
   estimator; the PULSING detector deliberately keeps
   raw pair speeds (stop-start at the 10Hz Nyquist rate
   would be smoothed away by any filter - documented in
   smart.py).
6. **Corner speed cap.** smart.capped_draw_speed:
   per via corner v_cap = sqrt(A_LAT_MAX * r),
   A_LAT_MAX = 150mm/s^2 (conservative, documented;
   no published limit exists for this arm), percent via
   EFFECTIVE_FULL_SPEED_MM_S = 120mm/s. draw2 prints
   the limiting corner and uses the capped speed for
   the whole pen-down PATH (one speed, set once).
7. **verify.** `verify <point>` (default corner1):
   10 settled GOTO approaches alternating +X/-X staging
   points (30mm out, 20mm up), records positions,
   prints ISO 9283-style AP and RP = l-bar + 3S_l plus
   the approach-direction centroid spread
   (smart.verify_stats). Labelled 10 cycles; ISO 9283
   uses 30.
8. **PATH PREVIEW.** smart.path_preview builds an SVG
   (saved to path_preview.svg in the package root -
   pull it back over SSH) and a compact ASCII plot;
   draw2 prints both plus margins to all four edges
   and the corner pass radii, then asks for `y`
   (confirm=True from main) unless --yes was given.
   A non-y answer (or EOF) cancels before any motion.
9. **--sim.** hand/sim_bridge.SimBridge emulates the
   JogBridge protocol: trapezoidal motion at the
   commanded percent (same 120mm/s effective model),
   ~0.2mm encoder noise, synthetic torque noise, the
   Python CollisionWatch fed on every sample, MARK /
   GOTO / MOVE / PITCH / PATH. Sim calib uses synthetic
   touches (no guided touching); sim state lives in
   calibration_sim.json + points_library_sim.json so a
   rehearsal can never overwrite real data. The full
   main() stack - self-check, script mode, pencil
   guard, draw2, uniformity report - runs end-to-end
   with zero robot connection (proven by a scripted
   subprocess run: SELF-CHECK, PENCIL GUARD OK,
   SPEED UNIFORMITY, DRAW2 DONE, SCRIPT DONE).
10. **SELF-CHECK.** After READY: version, all four
    speeds, calibration validity + age + centre status
    + pencil touch Z, points count, torque availability
    ("pending hardware - TQ=n/a until ShowTorque
    fires"), and the last session result parsed from
    session_log.txt markers.

Also in the zip: docs/standards-and-methods.md (the
research report) and docs/risk-assessment-home.md
(NEW: one-page ISO 12100-style home risk assessment,
bilingual summary, with the honesty lines on stop
categories, the collision-detection envelope and
"no safety function under ISO 13849-1").

## Tests

- `hand/test_v38.py`: **56/56** - pass-cap math (100mm
  sides uncapped; 4mm segments -> 2000um; sub-500um ->
  fine; final always 0; clamps logged); per-point PT
  protocol through the real JogBridge (PT lines carry
  0/3000/0); corner speed cap (sqrt(a_lat*r) exact,
  15% uncapped, 30% clamped to the limiting corner,
  fine corners uncapped); centre check (exact centre
  accepted ~0mm, +3mm Z rejected and invalid, missing
  centre invalid, pencil Z stored); pencil guard on
  SimBridge (passes at the true sheet Z, aborts at a
  5mm pencil change); alpha-beta (tracks 100mm/s,
  jitter beats raw differences on 0.2mm noise, mean
  unbiased); verify stats (AP/RP exact on synthetic
  rings) + verify_point on SimBridge; preview (SVG +
  ASCII + margins 30/80/30/167, all >= 20mm; 'n'
  cancels with zero PATHs sent; 'y' draws and writes
  the SVG; uniformity report printed); sim calib
  end-to-end (valid incl. centre); self-check lines;
  version markers.
- Regressions: test_smart.py **3418/3418**,
  test_v35.py **23/23**, test_v36.py **30/30**,
  test_v37.py **51/51**. Two fixtures were updated for
  the v38 centre requirement (test_v35
  synthetic_calibration and one test_smart round-trip
  now pass a true centre point); test_v37's version
  markers now assert v38.
- Plus the scripted `--sim` subprocess run through
  main() described in item 9.
- Native compiles clean with the v30 flags
  (`zig c++ -target x86-windows-gnu -O2`), PE32 i386,
  317,440 bytes (v37: 316,928).

## Still needs hardware verification (do NOT assume)

1. Per-point fine at the touch point inside a PATH:
   the native pass-0 branch is a WaitUntilSettled in
   the point loop - sequencing on the real controller
   (esp. after a pass-through via) is unproven.
2. Whether the corner speed cap (item 6) matches the
   arm's real percent->TCP-speed behaviour: both
   constants are documented estimates until a measured
   [live]-stream run calibrates them.
3. Centre check + pencil guard on the real sheet:
   touch quality (human confirmation) still dominates;
   the 2mm tolerances are first guesses.
4. Alpha-beta [predict] quality on real traces (the
   sim traces are noise models, not the arm).
5. verify AP/RP on the real arm - the first real
   accuracy number; expect it to be dominated by
   approach direction (backlash), which is exactly
   what the direction-spread line is for.
6. Everything from the v35-v37 hardware-pending lists
   (PATH blending quality, ShowTorque, collision
   Stop) is unchanged by this build.

# v37 BUILD NOTES (27 Dec 2026)

Uniform-speed drawing on top of v36 — Maysam's words:
"سرعت یکنواخت میخوام، درستش کن" (I want uniform speed,
fix it). The step-and-stop feel had three sources: full
settle stops along the sides (legacy `draw` chunked each
side into 10 settled 10mm MOVEs), full stops at PATH via
corners when the arm missed the 3mm pass window, and no
measurement to prove any of it. v37 fixes all three and
MEASURES the result. **Nothing in v37 has been run on
hardware.**

## Native (cpp/probe.cpp, banner v37, exe 316,928 bytes)

- `StreamWait` PASS mode (PATH via points) gained the
  "distance stops decreasing" trigger: 2 consecutive
  polls with the target distance rising (50um hysteresis,
  after a real approach of >=500um) end the wait while
  the arm is still moving, provided the closest approach
  was <= 5mm (`kOvershootUm`). The next segment's
  MoveLinear is therefore issued mid-motion and the
  corner blends instead of stopping.
- Overshoot abort: if the closest approach to a via
  point ends up worse than 5mm — detected on the rising
  trigger, on a stable stop (this replaces the old
  `2 * passUm` stopped-short allowance), or on timeout —
  the wait prints `PATH OVERSHOOT ...` and fails with a
  new `overshootOut` flag; the PATH handler prints
  `PATH OVERSHOOT at point N` and aborts the PATH with
  NO settle fallback (a line through a missed corner is
  a wrong line). The 911 retry and the PATH FALLBACK
  settle-at-point for plain pass failures are unchanged,
  and the collision watch runs before every pass check,
  exactly as in v35.
- Constant feed: unchanged mechanism, now stated as a
  rule — the PATH handler sets Speed (+ SpeedLin when
  resolvable) exactly once, before the point loop, and
  nothing changes it mid-path.

## Python (hand/jog_record.py v37, hand/smart.py)

- `draw2`: travel/lift PATH pass radius 4000 -> 3000um
  (same 3mm trigger as the draw); a send_path result of
  "overshoot" aborts draw2 on ANY of the three PATHs
  with NO GOTO fallback.
- Legacy `draw`: the four pen-down sides now run as ONE
  PATH (5 points from the measured touch position, one
  MoveLinear per side, session speed, pass 3000um). On a
  plain PATH failure it falls back to the proven v32
  chunked 10mm steps; on collision it aborts; on
  overshoot it lifts the pencil and aborts with no
  fallback.
- `JogBridge` reader now parses the `[live]` stream
  into timestamped samples (monotonic clock, XYZ mm,
  capped ring with a base offset so `live_mark()` /
  `live_since()` tokens stay valid) and queues
  `PATH OVERSHOOT` lines; `send_path` returns
  "overshoot" when one arrived during the PATH.
- Uniformity report (smart.py): each drawn side gets
  per-side TCP speed stats from the samples — mean /
  min / max over the MIDDLE of the side (15%..85% along
  it, so corner blending is not judged), % of mid-side
  samples within +-20% of the mean, and a PULSING
  warning when the mid-side minimum is below 40% of the
  mean (the step-and-stop signature). Printed after
  draw/draw2 and written into session_log.txt.
- `smart.PassMonitor` mirrors the native pass-through
  decision (pass / pass_rising / pass_stopped /
  overshoot / fail) for offline tests.
- Everything else from v36 is unchanged: script mode,
  --check, remote wrapper, calib, guards, settle waits
  for interactive single moves. One maintenance fix in
  test_v36.py: its "--check prints the version"
  assertion now checks `jog_record.VERSION` instead of
  the literal "v36", so version bumps stop breaking it.

## Tests

- `hand/test_v37.py`: **51/51** — PassMonitor traces
  (smooth approach passes at 3mm; corner-cut trace with
  4.0mm closest passes on the rising trigger; 6.0mm
  closest rising -> overshoot; stopped at 4.4mm passes,
  at 6.6mm overshoots; rising without a real approach
  never passes and times out as overshoot); uniformity
  math (constant 10mm/s trace -> mean ~10, >=95% within
  +-20%, no pulsing; alternating 20/0mm/s trace ->
  pulsing detected, within% < 50, PULSING line in the
  formatted report); draw2 integration (exactly ONE
  pen-down PATH of 5 points at draw speed, no MOVE
  commands, travel/lift pass 3000; overshoot on the draw
  or travel PATH aborts with no GOTO fallback; a
  constant-speed fed stream prints a report scoring
  100% within +-20% with no PULSING warning); legacy
  draw (one PATH, exact +-100mm side deltas; PATH
  failure -> >=40 chunked MOVEs; overshoot -> abort
  after a lift, no chunks); send_path "overshoot"
  result; v37 version markers in both banners.
- Regressions: test_smart.py **3418/3418**,
  test_v35.py **23/23**, test_v36.py **30/30**.
- Native compiles clean with the v30 flags
  (`zig c++ -target x86-windows-gnu -O2`), PE32 i386,
  316,928 bytes (v35/v36: 315,904).

## Still needs hardware verification (do NOT assume)

1. **Corner blending quality on the real controller.**
   Whether MoveLinear issued mid-motion (on the rising
   trigger) is accepted smoothly, blends, or draws a
   911 is only provable on the arm. The 911 retry +
   settle fallback keep a bad case safe but slow; the
   `PATH VIA ... closest=` and pass lines in
   session_log.txt will show which trigger fired.
2. **Actual corner rounding.** Pass-through at 3mm and
   the rising trigger deliberately round the corners by
   up to ~5mm worst case; whether the drawn square's
   corners look acceptably sharp at draw speed 15 is a
   hardware judgement. Tightening pass_um trades blend
   smoothness for corner sharpness.
3. **The uniformity numbers themselves.** The report
   measures the real [live] stream (100ms polls, EMA-free
   raw pair speeds); on hardware the +-20% score and the
   PULSING threshold (40% of mean) may need tuning
   against what the pencil line actually looks like.
4. Everything on the v35/v36 hardware lists still
   applies (PATH blending basics, ShowTorque, collision
   Stop, draw2 squareness, SSH path).

First hardware session advice: `draw2 --draw-speed 10`,
keep session_log.txt, and compare the SPEED UNIFORMITY
report against the v35 run before raising the draw
speed.

---

# v36 BUILD NOTES (27 Dec 2026)

Remote-operation preparation on top of v35, for the
planned Tailscale + Windows OpenSSH setup (see
`docs/remote-access-setup.md`). **Native code UNCHANGED:
cpp/probe.exe is byte-identical to v35 (315,904 bytes)** —
the bridge already `fflush(stdout)` after every printf,
including the `[live]` lines (verified in probe.cpp), so
it was already pipe-safe. All changes are in Python +
new files. Nothing in v36 has been run on hardware; the
SSH setup itself also still has to be done on the laptop.

## What changed (hand/jog_record.py, VERSION v36)

- **Pipe-safe:** stdout/stderr are switched to line
  buffering at import; no prompt needs a TTY; all commands
  stay line-based.
- **`--check`:** prints versions (jog_record, smart path,
  Python), paths (package root, probe.exe + size, session
  log, library), the points library contents and the
  calibration state (present/valid/problems), then exits.
  It never constructs JogBridge — verified by a test whose
  bridge class raises if constructed. Exit 0 only when
  probe.exe exists and the library parses.
- **`--script <file>`:** the file is loaded and validated
  BEFORE the bridge starts (a missing file never wastes a
  homing cycle). After READY, commands run one at a time,
  echoed `SCRIPT> <cmd>`; blank lines and `#` comments are
  skipped. Before each command the JogBridge error totals
  are snapshotted; if they grew during the previous
  command the script aborts — COLLISION first, then
  SETTLE FAIL, then any bridge error line (the native
  fnErrMessage `error code int32[0] =` lines are now
  counted + queued by the reader thread). The last
  command gets the same check before "SCRIPT DONE", and a
  final status position is always printed. Strict by
  design: even a *tolerated* bridge error (e.g. a retried
  911) aborts a script.
- **Counters:** JogBridge gained never-drained totals
  (`settle_fail_total`, `collision_total`,
  `bridge_error_total`) alongside the existing queues, so
  handlers draining a queue cannot hide a failure from
  the script runner.
- **Sub-prompts:** the calib `touch` confirmation now
  goes through `_ask()` (real stdin — over SSH that is
  the SSH channel, answerable live). EOF/interrupt during
  a touch now ABORTS the touch and lifts 10mm instead of
  silently continuing the descent (v35 treated EOF as
  "keep lowering" up to the 40mm cap — unsafe when the
  input is a pipe that can close).
- Session-log header records `script=<file>` in script
  mode.

## New files

- `hand/remote_run.ps1` — cds to the package root, sets
  PYTHONUNBUFFERED, runs `py -3.11 -u hand\jog_record.py
  --home-speed 100 @args`, exits with Python's exit code.
- `docs/remote-access-setup.md` — bilingual setup guide:
  Tailscale install/sign-in on the laptop, Windows
  OpenSSH Server enablement (Optional features + service
  Automatic), how Muse connects (tailnet + SSH through
  the proxy, `--check` first, then the wrapper), what
  Muse can/cannot do, how to revoke access, and the
  standing safety rule (user physically present, hand on
  the E-stop, for any motion).

## Tests

- `hand/test_v36.py`: **30/30** — --check (no bridge
  constructed, contents listed, missing-probe exit 1),
  load_script parsing, snapshot/failure-reason units,
  full script run through main() on a fake bridge
  (echoes, MOVE sent, final status), aborts on SETTLE
  FAIL / COLLISION / bridge error line (no further
  commands sent), missing script file (exit 1, bridge
  never started), and a subprocess pipe test proving
  stdout is line-buffered after import.
- v35 suites still green: test_v35.py 23/23,
  test_smart.py 3418/3418.

---

# v35 BUILD NOTES (27 Dec 2026)

"Smart" bridge upgrade on top of v34. Research first
(`docs/v35-research.md`), design second (`docs/v35-design.md`),
then implementation with test cycles. **Nothing in v35 has
been run on hardware.** All v34 safety behaviour is kept.

## Research headline verdicts

- **Multi-point vector traversal: NOT a DLL feature.**
  MoveLinear targets ONE point; the second vector/point is a
  secondary position, not a via point. MoveSplineJointTime is
  documented only as "???" - not called. v35 blends at the
  bridge level: teach the whole path into one vector ("VP"),
  MoveLinear per point, pass-through wait (no full stop) for
  via points, full settle only at the final point. 911 on a
  via issue: one retry, then settle-at-point fallback
  (flagged `PATH FALLBACK`).
- **ShowTorque: still the only torque read path**, payload
  undocumented (long[8] assumed), exports resolved
  defensively (mangled names NOT verified). v35 adds a
  stationary baseline + adaptive spike threshold; if the
  callback never fires, that detector is simply OFF and the
  banner/log say so.
- GetCurrentPosition at 10 Hz was already proven on hardware
  in v19 (100 ms polling during moves). A reader THREAD was
  rejected: one DLL connection + message-pump callbacks;
  the cooperative stream inside the motion waits reaches
  the same 10 Hz with one thread and a live pump.

## What was built

Native (`cpp/probe.cpp`, banner v35, exe 315,904 bytes):
- `StreamWait` replaces the v33 settle wait: 100 ms polling,
  ring-buffer following-error history, EMA velocity,
  `[predict]` lines (ETA / speed / follow / trend, <=1 Hz),
  one-shot OVERSHOOT RISK on fast descents, and the
  collision watch (torque spike 3x over median+MAD baseline;
  following-error growth >5mm/2s while >30mm away; stall
  >4s while >10mm away; error 201 after motion observed).
  On a trip: Stop('A') if resolvable, `COLLISION` line,
  session ENDS (acknowledge + restart required).
- `PATH n speed pass_um` + `PT ...` x n: teaches ABS_XYZ_A
  points into vector VP, sets Speed + SpeedLin (defensive),
  pass-through via points, settled final point, restores
  the session speed afterwards. Closest approach per via
  point is logged (`PATH VIA i closest=<um>`).
- Torque baseline capture (2 s stationary) before READY.

Python (`hand/jog_record.py` v35 + `hand/smart.py`):
- `JogBridge.send_path`, COLLISION/PATH result queues.
- `calib` guided routine: per corner, two `touch` runs
  (stepped descent 5/2/1mm, ZERO extra pressure), averaged;
  saves corner1..corner4 to the library and
  `calibration.json` via `smart.make_calibration`
  (frame, closure validation, warnings).
- `draw2`: square in the calibrated sheet frame (fixes the
  v33 trapezoid), margins >=20mm enforced by
  `smart.build_square_paths`; travel PATH at
  `--travel-speed` (100), draw PATH at `--draw-speed`
  (15, hard clamp 30), lift PATH; on any PATH failure it
  falls back to settled GOTOs per corner; on COLLISION it
  aborts with NO fallback. `--no-path` forces the fallback.
- `hand/smart.py`: sheet frame math (Gram-Schmidt
  orthogonalisation, planarity/tilt validation), collision
  detector mirror, velocity/ETA/stopping-distance/
  overshoot helpers, calibration JSON round-trip.

## Test cycles

Cycle 1 - frame validation (3,213 checks): 241 failures,
ALL from one wrong assumption: the validator rejected
corner-Z spread >3mm, but a genuinely tilted sheet has a
13mm spread by design. Fix: planarity (corner off-plane)
+ plane-tilt ceiling replace Z spread as the hard checks;
Z spread is now a warning. -> all frame checks pass.

Cycle 2 - collision detectors (3,214 checks): 101 failures
from test-scenario design, not detector logic: synthetic
streams held the arm stationary, so the STALL detector
correctly tripped before the torque/follow detectors under
test. Scenarios fixed to keep the arm moving where the
detector under test must be the source. Result: torque
noise false positives 0/200 runs; injected spikes detected
100/100 within 0.5s; follow/stall/error201 semantics pass.

Cycle 3 - realistic teach noise + drift (3,418 checks):
with 1.2mm hand-teach jitter, 10% of GOOD calibrations were
rejected at the 6mm closure tolerance. Fixes: calib now
averages TWO touches per corner (jitter / sqrt(2)) and the
closure tolerance is 8mm (a real 20mm skew still fails by
a wide margin). Slow torque drift (+10%) does not trip.
Final: **smart tests 3418/3418, v35 integration tests
23/23** (send_path protocol, draw2 happy path with 3 PATHs
and on-plane geometry, PATH-failure GOTO fallback,
collision abort with no fallback, --no-path, calibration
averaging/saving). Native compiles clean with the v30
flags (`zig c++ -target x86-windows-gnu -O2`), PE32 i386,
same DLL import pattern as v34 (USBC.dll runtime-loaded).

## Still needs hardware verification (do NOT assume)

1. PATH blending quality: does the controller actually
   flow through via points, or cut/stop at them? The
   `PATH VIA closest=` log measures it on the first run.
   If 911s are frequent, the fallback keeps it safe but
   slow - report the log.
2. ShowTorque: whether the exports exist in this DLL
   build, whether the callback fires, its rate, and
   whether the values respond to load. TQ= in [live] and
   the baseline line in the log answer this.
3. Stop('A') from the collision path: first trip will show
   whether it halts motion as documented.
4. SpeedLin: whether the export exists and changes
   Cartesian speed (return value is logged).
5. Torque-baseline false positives during real drawing
   (threshold is conservative: median + max(6*1.4826*MAD,
   15%, 50), 3 consecutive samples).
6. Calibrated draw2 squareness: the frame math is proven
   in simulation against rotated/tilted synthetic sheets;
   the physical result depends on touch quality - the
   two-touch averaging and closure validation guard it.
7. Prediction accuracy (decel estimate is online and
   conservative; [predict] lines are advisory only).

First hardware session advice: run `calib`, check the
validation output, then `draw2 --draw-speed 10` with the
session log kept; send session_log.txt back for review
before raising speeds.
