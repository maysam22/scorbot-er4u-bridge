# v42 design notes (27 Dec 2026)

Commissioned by Maysam after the first live calib session,
in his words: "یه کد دیگه بزن — اون نقطه رو فراموش نکن،
حرکت رو یکنواخت و سریع کن، کالیبره رو درست کن، اشتباه‌های
کدت رو بگیر" (write new code: don't forget that point;
make motion uniform and fast; fix calib; fix the code's
mistakes). The "mistakes" are the converged Copilot +
ChatGPT review findings (see
`~/workspace/your_files/ai-reviews-scorbot-v41.md` in the
workspace, outside this package): safeguards living only
in Python, lax `atol()`-style parsing, no single mandatory
validation path.

## 1. Persistence (requirement 1)

- Every confirmed calib touch is written to
  `calibration_progress.json` IMMEDIATELY (same moment as
  the TOUCH RECORDED print), with its ISO timestamp.
- The write is atomic: temp file in the same folder +
  `os.replace()`. A crash mid-write cannot corrupt the
  previous good file.
- The file is also written when the calib stage changes
  (centre target fitted) and on ANY clean exit mid-calib
  (main's finally block).
- `calib resume` rebuilds the exact state (touches,
  stage, centre target). `calib` with a stored progress
  file offers resume first; EOF on that prompt defaults
  to RESUME (a dead input channel must never discard
  touches). Only an explicit `calib abort` clears the
  file.
- Corners may be taught in ANY order (`corner <1-4>`);
  "next" is always the first corner with <2 stored
  touches, so out-of-order progress resumes correctly.
- Sim mode uses `calibration_progress_sim.json`, same
  rule as the other sim state files.

## 2. Uniform, fast travel (requirement 2)

- New `gotoxyz X Y Z` (mm, absolute DLL frame, pitch/roll
  held): ONE absolute GOTO = one MoveLinear at the
  session speed, through the Python safety box and the
  native gate. It replaces the staircase of ≤30mm jog
  steps for crossing the sheet.
- Draw behaviour is unchanged (v37 uniform draw PATH,
  v41 planner-model timing).

## 3. Calib fixes (requirement 3)

- Touch dialogue: `u` = raise 1mm and re-ask (no record;
  the descent then continues in 1mm steps only), `a` =
  safe abort (lift 10mm, return None, PROGRAM KEEPS
  RUNNING). KeyboardInterrupt anywhere inside a touch —
  not only at the prompt — now does the same safe abort;
  in v41 an interrupt during a descent MOVE propagated
  out of main() and closed the whole program mid-calib.
- Runtime `speed <1-100>` (native SPEED command, below):
  no restart, no re-home.

## 4. The code's mistakes (requirement 4) — native

- ONE mandatory gate: `ValidateTarget()` in probe.cpp
  checks every absolute target — GOTO, JGOTO, every PATH
  point (the WHOLE path before the first point is
  taught), and the computed target of MOVE/PITCH —
  against the Python v34 box, anchored at the pose read
  right after homing: X/Y ±350mm, Z −650/+250mm relative,
  pitch Δ ±180°, roll Δ ±60°. Rejection prints
  `REJECTED ... (v42 gate)` and no motion call is made.
  JGOTO and PATH can no longer bypass the checks GOTO
  passes, and a bad late PATH point can no longer leave
  a half-executed trajectory.
- Strict parsing: `StrictLong()` (optional '-', digits
  only, whole token consumed, strtol range-checked) +
  exact token counts replace every sscanf numeric read
  in bridge-jog and the atoi() argv reads. `GOTO abc ...`
  is rejected instead of silently becoming (0,0,0,0,0).
  Per-command parse ranges: MOVE ±1000mm (the ±30mm jog
  clamp still applies after), PITCH/JTEACH ±360000 mdeg,
  absolute targets ±2000000 (the gate then applies the
  real box), PATH header/PT values as before.
- New native `SPEED <1-100>`: Speed('A', n) (+ SpeedLin
  when present, mirroring the PATH set/restore), updates
  the session speed variable. Error handling mirrors
  GRIPMM (561/911 tolerated, anything else aborts).
- NOT changed: DLL call sequences, homing, settle logic,
  the MARK flow, PATH execution, collision watch. The
  bridge-record loop's sscanf was left as-is: it parses
  no numbers and commands no motion (read-only recorder).

## Hardware-pending (do NOT assume)

- The native gate's home anchor: the pose is read once
  after homing; on the real arm, confirm the
  "v42 motion gate anchored" line matches the printed
  home position, and that a deliberately out-of-box
  GOTO is rejected natively (test with a target that is
  inside the Python box but... both boxes are identical,
  so test instead with a hand-edited library point or a
  direct stdin GOTO to probe.exe in a supervised
  session).
- Runtime SPEED on the real DLL (return values raw).
- Everything still open from the v35–v41 lists.
