# v43 changes (28 Dec 2026)

Built overnight in SIMULATION ONLY after the failed
27-28 Dec live session (four session deaths, calib never
finished). No SSH, no laptop install, no hardware motion.
Design + root-cause analysis: the v43 report
(`~/workspace/your_files/scorbot-v43-report.md`).

## 1. Tip-frame compensation (the core defect)

The controller interpolates its TCP (end of the 145mm DH
tool link). The pencil tip is a rigid offset d from the
TCP: tip = FK(joints) + R(joints).d. TCP-space planning
therefore misses the tip by (R2-R1).d - first order in
the orientation change (2|d| sin(dtheta/2)); the 27 Dec
cross tests missed by ~9.5-20mm because of it.

- `hand/tip_frame.py` (new): the offset solve from the
  zero/1cm pair (10.0mm physical vs 7.46mm TCP). The
  pair determines only the offset component PERPENDICULAR
  to the inter-pose rotation axis: o_perp = (65.58,
  -11.04, 1.58)mm at the zero pose, |o_perp| = 66.52mm =
  a hard lower bound on |d|. With the |d| = 74mm prior on
  the physical (tip-below) branch: d = (-64.91, -35.03,
  +5.97)mm in the DH end frame - dominated by the
  in-plane-perpendicular (65mm) and LATERAL (35mm)
  components, NOT the tool axis (6mm); the lateral part
  is required by the solve but is NOT corroborated by
  the session photos (photo review: visible lean is
  pitch-plane only) - see the v43 report S3/S8. The pair
  is exactly consistent iff dtip_z = -0.75mm.
  `lambda` (the unobservable axis component) is pinned
  by ONE future hardware measurement: the same cross
  recorded from a pose with J1 swung >= 30 deg.
- `tip_ik()`: fixed-point iteration tool = tip - R.d
  through the verified analytic IK; converges to
  < 0.002mm over the sheet grid (a fixed 6 iterations
  left 1.5mm at far corners - measured, then fixed).
- `segment_tip_path()`: recursive bisection on the
  MEASURED mid-leg tip bow (tolerance 0.4mm), not on
  endpoint rotation - a leg whose endpoints differed by
  4.7 deg still bowed 1.06mm (elbow-branch flip between
  endpoint IK solutions). After the fix: worst executed
  tip deviation 0.40mm over 500 randomised draw
  rehearsals (was 1.06mm max / 0.69 mean).
- jog_record: `sgoto <s> <w> [tip_z]` moves the TIP in
  sheet coordinates (tip_frame.SheetModel: corner1
  (151.2, 68.0), his axes, 297 x 210mm, 8mm inset) at
  the drawing pitch -113.0 deg; `tippos` prints the tip
  position; finish_calibration also records tip-space
  corners; draw2 uses TIP MODE (tip frame + segmented
  tool targets) when a v43 calibration AND a saved
  tool_offset file are both present, otherwise the
  v35-v42 TCP-frame draw runs unchanged.

## 2. Session-integrity guards

Python (jog_record) + native (probe.cpp) + sim mirror:
- Zero-length refusal: any GOTO/gotoxyz/sgoto (and
  natively JGOTO / MOVE / every PATH segment) whose
  target is within 0.3mm of the current read-back is
  REFUSED before sending - error 586 guard (two session
  deaths). Prints "REFUSED ... (v43 guard)" /
  "REJECTED ... (v43 guard)".
- Settle minimum wait (native StreamWait): no SETTLED
  or SETTLE FAIL verdict before 1.5s + distance/150mm/s
  (cap 10s) - the speed-50 start-lag false SETTLE FAIL
  of 00:03 cannot recur. Stall watch 4s -> 6s for the
  same reason (genuine freeze still caught).
- Pitch context: gotoxyz warns loudly while no pitch
  has been set since homing (home pitch -63.55 deg trap
  behind the 23:59 wrong-pitch descent).
- Torque regime gating: TRAVEL regime (move > 30mm and
  speed > 30%) trips only at S > 3x threshold sustained
  5 samples; CONTACT regime keeps the v42 rule (3
  samples over threshold). The 27 Dec false trip
  (S=65 vs 50 mid-air) is inside the travel envelope.
  Stall / follow-error / error-201 watches ungated.
  Mirrored in smart.CollisionWatch (travel_regime flag).
- Residual print: every absolute move prints
  "RESIDUAL <cmd>: dX/dY/dZ/|d|" (target vs final
  read-back); sgoto also prints the TIP residual. A
  swallowed or late move is now visible in the log, and
  on SETTLE FAIL nothing is ever retried automatically.

## 3. Validation (all simulation)

- test_v43: all checks pass (offset solve, falsified
  axial hypothesis, round-trips, cross old/new, sheet
  model, bow, guards, torque regimes, rehearsal).
- Regression: test_smart, test_v35..test_v42 all green
  (version pins bumped to v43 per repo convention).
  tests/test_bridge.py green. tests/test_api.py fails at
  `import cv2` - pre-existing environment gap (vision
  API deps not installed here), untouched by v43.
- Monte Carlo (hand/montecarlo_v43.py, results in
  montecarlo_v43_results.json): 2,000 tip placements -
  method mode NEW p95 0.89mm / max 1.45mm (OLD p95
  16.4mm / max 23.2mm), zero undetected >2mm outcomes,
  injected swallowed/late moves all detected by the
  residual print; robustness mode (offset sampled from
  the un-pinned family) NEW mean 9.8mm - the honest
  hardware bound until the lambda-pinning measurement.
  500 draw rehearsals: max tip deviation p95 0.39mm.
- 10/10 consecutive unattended sim+script rehearsals
  (speed / refused gotoxyz / sgoto / tippos / session /
  calib / draw2) clean.

## 4. Native build

probe.exe 268,800 bytes (v42: 267,264), zig 0.15.2
`zig c++ -target x86-windows-gnu -O2`, PE32 i386,
banner "native probe v43". NOT installed on the laptop.

## 5. Hardware-pending (needs the user present)

1. The lambda-pinning measurement (same cross, J1 swung
   >= 30 deg) -> save tool_offset.json -> draw2 TIP MODE
   unlocks; until then sgoto uses the analytic default
   and its cross accuracy carries the robustness bound.
2. v42's pending items remain: gate home-anchor check,
   deliberate out-of-box rejection test.
3. Torque PE corroboration thresholds on the real DLL
   (ShowPositErr layout still assumed, display only).
4. First draw2 on hardware with tip mode, watched, hand
   on the E-stop.
