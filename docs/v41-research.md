# v41 research — round 3: the exhaustive sweep, similar programs,
# and transferable techniques

Date: 27 Dec 2026. Commissioned by Maysam after v40: "check the
robot program again; read all the credible articles in the
world, all the articles about my robot, and all the existing
programs and similar programs — tonight we smash it."

Method: two parallel sweeps on top of docs/v39-research.md and
docs/v40-research.md. Sweep A re-hunted the ER 4u / Scorbase /
USBC.dll world (GitHub, SourceForge, CodeProject, MATLAB File
Exchange, ResearchGate, NI forums, Intelitek KB, vendor
manuals/spec sheets). Sweep B mined similar programs and
open-source arm stacks (Dobot, xArm, myCobot, Annin AR3/AR4,
MoveIt/GRBL/Marlin/Saxi, momentum-observer literature,
plotter practice) for TECHNIQUES transferable to a bridge
whose moves are asynchronous, whose blending is unverified,
which has no synchronous torque getter, and which polls
encoders at 10 Hz. Evidence grades: **verified** (vendor
document or our own data), **full** (page read in full),
**snippet** (search-result text only).

---

## Sweep A — the ER 4u world, round 3

### A1. NEW: a replacement-controller project (ColumbiaGadgetWorks)
github.com/ColumbiaGadgetWorks/scorbot (**full**): an ESP32
replacement controller for the ER 4u (created Oct 2026,
untested on hardware by its own README) that bypasses
USBC.dll entirely — DRV8874 motor drivers, encoder + home
switch reading, DB-50 straight into the arm. Two
primary-source notes worth keeping: the DB-50 pinout is
"SCORBOT-ER 4u User Manual, Chapter 8 (identical to the
ER III manual Table D-1)"; the encoders are bare IR
LED/phototransistor pairs, and the ER 4u has "upgraded
PC510 encoders". Not adoptable for this bridge (it replaces
the controller we bridge to), but it is the documented
escape route if the unsigned-driver problem ever becomes
permanent, and it independently confirms the arm-side
hardware facts our homing diagnostics rely on.

### A2. EXTENDED: Sebastianr8243's project has moved past the DLL
github.com/Sebastianr8243/scorbot-er4u-python (**full**):
the repo v39 mined for the Ghidra planner decode is now a
full wire-protocol reimplementation — its own USB protocol
on Intelitek's driver, no vendor DLL, plus a LeRobot
plugin; the DLL path (Stack 1) is archived separately
(scorbot-er4u-stack1). Real-arm status there: vendor Home
passed 2026-12-10 (~2/3 of runs on 12-11; failures traced
to the controller replaying ~45 stale USB messages after a
hiccup, surfacing as error 201), 1-degree jogs 6/6,
streamed base moves passed. Their "error 576 = clean stop"
claim is **unverified** and belongs to the wire protocol,
not the DLL error table (our vendor ERROR.H has no 576 in
the families we use) — noted, NOT adopted. The stale-message
replay observation is worth remembering for tonight: if a
201 appears immediately after a USB hiccup/reconnect, the
cause may be replayed traffic, not a collision.

### A3. Vendor primaries: limits corroborated, payload conflict, no CPR
- Spec sheet cat. 100586 (**snippet**, theoldrobots mirror):
  Axis 1 310° total; Axis 2 +130/−35°; Axis 3 "130" (sign
  unresolved in the extract); Axis 4 "130"; Axis 5 ±570°
  electrical. Gear ratios 127.1:1 (motors 1–3), 65.5:1
  (4–5), 19.5:1 (gripper) — corroborates the v39 sources.
  These remain ADVISORY in our code (v39 finding 4: the
  published display ranges do not map 1:1 onto DLL array2
  coordinates; the DLL's 906/907 stay the authority).
- Payload CONFLICT in vendor sources: the spec sheet says
  2.1 kg; the User Manual (cat. 100343 Rev. B) says 1 kg
  including gripper. Unresolved by the sources; our bridge
  carries a pencil, so the conflict is immaterial here —
  recorded so nobody quotes either figure as settled.
- Encoder counts-per-revolution: **no vendor figure exists**
  in any primary source found (manuals say only
  "incremental optical encoders"). The only numeric figure
  anywhere is a 2026 retrofit paper's ~41.51 counts/degree
  for Joint 3 on THEIR replacement controller after THEIR
  recalibration — explicitly NOT a vendor ER 4u spec, and
  it does not match the Stack2 wire decode for the stock
  controller (≈113.5 counts/degree at shoulder/elbow), so
  the decode stands as our model. Nothing adopted.

### A4. ShowTorque payload — NOT FOUND (third sweep, definitive)
Mosebo (re-read in full) defines ShowTorque with parameter
"???" and a copy-pasted wrong description; every other
Show* function has the identical undocumented pattern. No
forum post, thesis, repo, comment or header anywhere
defines its arguments, layout, units or scaling. The
v40/v41 empirical route (torqueprobe on hardware) remains
the ONLY way this gets answered. Nothing adopted.

### A5. MoveCircularVect / MoveSpline* usage — NOT FOUND
Signatures exist only in Mosebo, parameters mostly "???",
including an apparent typo (MoveSplineJointTime listed
under the MoveSplineJoint name). No call site, worked
example or setup sequence exists in any repo, thesis or
forum found across three sweeps. Scorbase's own "Go
Circular" is a Scorbase feature, not a DLL usage example.
Parked permanently, as in v40. Nothing adopted.

### A6. Signed ERUSB driver — NOT FOUND
No signed driver, no Intelitek announcement, no credible
test-signing report. The vendor KB position is unchanged
(Memory Integrity off — not our blocker). A separate
USB-Pro (different device, PID_0009) KB article adds
workarounds for that controller family only. One new KB
article, "Checking Encoder Feedback on Intelitek Robotic
Arms", matches the v40 finding (Encoder Counts dialog;
axes 4 & 5 counts move together; erratic counts = dust in
the encoder housing). Driver aggregators (Outbyte etc.)
list only the 2009 USB-PRO driver — not evidence. Nothing
adopted; docs/permanent-driver-options.md stands.

### A7. Dead ends, recorded so they are not re-chased
SourceForge and CodeProject: no Scorbot items. MATLAB File
Exchange: only the known Kutzer toolbox and Esposito MTIS.
ResearchGate: a LabVIEW/serial teleoperation paper (server
side runs a permanent Scorbase routine — an architecture
strictly weaker than this bridge) and a 2017 programming-
by-demonstration paper (no DLL detail). ER-3 / ER 4PC /
ER-VII projects (LinuxCNC HAL, talos-rit, ASME, dcagigas)
are different arms — listed in the sweep notes only to
prevent conflation.

---

## Sweep B — similar programs: techniques, verdicts

Bridge constraints applied to every verdict: async linear
moves; blending unverified; no synchronous torque/current;
10 Hz encoder feedback only.

### B1. ADOPTED (already in the design; sweep confirms)
- **Per-point zone/pass semantics** (xArm's tri-state
  radius, Dobot's CP ratio): our v38 per-point passes with
  the 50%-of-shorter-adjacent-segment cap ARE the
  Kunz/TOTG half-segment rule (TOTG: a blend may not
  consume more than half of either neighbouring segment;
  for a 90° corner, deviation e = R(sec45° − 1) ≈ 0.414R).
  Sweep verdict: the existing design is the published
  correct one. No change.
- **Baseline-learned collision thresholds** (xArm C31
  false-positive list; residual-observer benchmarks):
  thresholds must come from a recorded free-run baseline,
  never theory — friction alone leaves a residual floor
  that grows linearly with model error (~60× sensitivity
  loss in the benchmark's worst case). Our torque baseline
  (median + MAD, captured stationary per session) and the
  encoder detectors follow this. The xArm policy corollary
  is adopted as PROCEDURE: re-capture the baseline after
  any pencil/holder/speed change (draw2's pencil guard
  already forces recalibration on a changed pencil).
- **Persistence + hysteresis in detectors** (residual-
  detector reference design): N consecutive samples to
  trip. Our native torque detector already requires 3
  consecutive samples; at 10 Hz that is a ≥300ms detection
  latency — a damage-limiting stop, never a protective
  one (consistent with docs/standards-and-methods.md).
- **Pen-down settle before drawing** (AxiDraw/Saxi: pen
  motion completes before XY motion): satisfied BY
  CONSTRUCTION in draw2 — the draw PATH's first point is
  the touch point with pass 0 (FINE), so the bridge fully
  settles at pen-down before the first side. No change.

### B2. ADOPTED in v41 (code)
- **Planner-model timing, printed and checked** (MoveIt
  IPTP/TOPP lineage, reduced to what an async DLL bridge
  can honestly use): full time-parameterisation cannot be
  imposed inside a DLL segment, and per-segment speeds
  would break the v37 uniform-draw-speed requirement — so
  v41 adopts the model as MEASUREMENT: kin.path_duration_
  estimate() (IK + the Stack2 duration model per segment)
  prints a DRAW2 PLAN before motion, and after the draw a
  PLANNER MODEL CHECK compares predicted vs measured
  pen-down time. Tonight's hardware sessions turn the
  ratio into the first real calibration data for the
  decoded planner model.
- **Guided session flow** (Annin AR4's pre-flight
  checklist pattern: staged checks with pass conditions,
  in a fixed order): v41's `session` command runs
  torqueprobe → homesw → jteach near1 with per-step
  verdicts and a summary, then names calib/draw2 as the
  manual steps. No new motion, no stdin reads (script-
  safe, like the rest of the v36+ design).

### B3. CONSIDERED, NOT adopted (with reasons)
- **GRBL/Marlin junction-deviation corner law**
  (v² = a·jd·sin(θ/2)/(1−sin(θ/2)), jd ≈ 0.05–0.13mm):
  a real, published alternative to our v = sqrt(a_lat·r)
  cap — but it prices a GEOMETRIC fillet's deviation,
  while our native pass is a distance TRIGGER, not a
  fillet radius; the two models are not interchangeable,
  and swapping caps without hardware corner data would be
  guessing. Recorded as the first candidate to revisit
  once draw2 corner measurements exist.
- **TOPP/IPTP per-segment speed planning**: conflicts
  with the user's explicit uniform-draw-speed requirement
  (v37); its offline half (duration prediction) is what
  B2 adopts.
- **Position-triggered dispatch** (Dobot MovLIO pattern):
  the only route to blending if native PATH blending
  fails on hardware — held in reserve until the first
  hardware PATH verdict exists; building it now would
  duplicate an unverified mechanism.
- **Per-joint trim offsets in FK/IK** (Annin CAL_OFFSET):
  our FK already reproduces the controller to 0.012mm on
  three recorded poses; there is no measured systematic
  offset to trim. Revisit only if `verify` AP/RP data
  shows a consistent bias.
- **Spring pen holder** (Tormach ZA6 numbers: ~0.75N
  writing force at ~8mm compression of a ~17mm-travel,
  k ≈ 0.094 N/mm spring, tip lateral deflection ≤0.12mm
  in a 12mm linear bearing): this is HARDWARE, not code —
  and it is the single highest-value physical change for
  the drawing work, because it converts Z error into a
  small force error instead of a snapped pencil (the v33
  breakage). Recommended to Maysam as a purchase/build,
  with the software complement noted for later: command
  Z to plane − overtravel (mid-spring) instead of exact
  touch Z. Not a v41 code change: the current zero-extra-
  pressure stepped touch stays until a holder exists.
- **vpype ordering + Douglas–Peucker (ε 0.05–0.1mm,
  ≥1mm minimum segment)**: the right pipeline for future
  multi-stroke drawing (text/shapes); draw2's single
  square gains nothing from it today. Recorded for the
  first multi-stroke feature.
- **GMO momentum observer**: impossible here — it needs
  measured joint torque, which this DLL does not provide
  synchronously (B/A4). The honest collision channels
  remain following-error growth, stall, error 201 and
  (pending hardware proof) the torque callback.
- **Dobot ServoJ-style setpoint streaming**: rejected —
  re-issuing async moves at 10 Hz manufactures exactly
  the step-and-stop behaviour already observed and fixed
  in v33.
- **myCobot SDK**: a negative result — speed-%-only,
  sleep-sequenced, no blending parameters at all; nothing
  to transfer.

---

## What round 3 did NOT find (explicit)
- ShowTorque payload format (arguments/layout/units/rate)
  — third sweep, still nothing anywhere.
- Any MoveCircularVect / MoveSpline* usage example.
- Any signed ERUSB driver or Intelitek Win11 signing
  guidance beyond Memory Integrity.
- Any vendor encoder counts-per-revolution figure.
- Any SourceForge / CodeProject Scorbot project.
- Any C# USBC.dll wrapper repo.
- Any ER 4u treatment in Craig/Corke/Spong (standing
  v40 result, not re-litigated).

## Net v41 code consequences
1. `session` guided checklist (B2) — Python.
2. draw2 planner-model plan + predicted-vs-measured
   check (B2) — Python (smart_kinematics.path_duration_
   estimate).
3. TQPROBE second dwell pass (1500ms) — native: A4 says
   the callback RATE is as undocumented as the payload,
   so a 400ms window cannot be the sole evidence of
   absence.
4. Reader COLLISION counter fix (fresh-eyes): v35–v40
   counted up to three lines per collision event; only
   the "COLLISION source=" trip line counts now.
5. do_jteach() extraction (fresh-eyes): the session
   checklist and the interactive command share one code
   path, as do their tests.
No new DLL exports resolved, no signatures invented, no
command removed or renamed.
