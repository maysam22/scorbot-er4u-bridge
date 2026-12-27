# v35 design (27 Dec 2026) — "smart" bridge

Built on v34. ALL v34 safety behaviour is kept: settle waits,
Python cumulative jog guards + GOTO safety box, SETTLE FAIL
abort, session log, gripper 911 retry, homing rules (only 561
tolerated). v35 adds the five systems below. Nothing in v35
removes a v34 check; the PATH engine's pass-through applies
ONLY inside an explicitly requested PATH (draw2), never to
interactive MOVE/PITCH/GOTO, which keep full settle waits.

## 1. Live encoder stream (10 Hz, cooperative)

Native: a `StreamState` ring buffer (capacity 600 samples =
60 s) of {tick_ms, joints[8] (array2), xyz[5] (array3),
torque[8] snapshot, torque_updates}. `StreamSample()` is called
by the motion waits every 100 ms (10 Hz): it calls
GetCurrentPosition once, pushes a sample, updates smoothed
velocities (finite difference, EMA alpha 0.4), and prints the
usual [live] line (now 10 Hz). A separate reader thread was
rejected — see research (e). Between commands the stream is
idle; that is deliberate (no motion = nothing to protect).

## 2. Continuous PATH motion (native `PATH` command)

Protocol (bridge-jog stdin):
```
PATH <n> <speed_pct> <pass_um>     (2 <= n <= 32)
PT <x_um> <y_um> <z_um> <pitch_mdeg> <roll_mdeg>     x n lines
```
Native response: teaches all points as ABS_XYZ_A into vector
"VP" of dimension n, sets Speed (+SpeedLin if present), then
for points 1..n-1: MoveLinear, then pass-through wait — poll
the stream until the arm is within pass_um of the point (or
settled within 3000um of it), then proceed WITHOUT a full
stop. For the last point: the normal WaitUntilSettled.
911 while issuing a via MoveLinear: wait 300 ms, retry (max
3), then fall back to settling at the current point before
continuing (flag line `PATH FALLBACK settle-at-point <i>`).
Every via point logs `PATH VIA <i> closest=<mm>` from the
stream. Ends with `PATH DONE` + position line, or a SETTLE
FAIL / COLLISION line. Python flag `--no-path` (and any PATH
failure) falls back to the v34 chunked draw.

## 3. Torque / collision watch

Detectors (native, evaluated on every stream sample during
MOVE/PITCH/GOTO/PATH waits):
- **Torque spike** (only if ShowTorque resolved AND its
  callback delivered samples): scalar S = sum |tq[i]|.
  Baseline captured over 2 s stationary before READY
  (median + MAD of S). Trip: S > median + max(6*1.4826*MAD,
  15% of median, 50) for 3 consecutive samples (300 ms).
- **Following-error growth**: distance to the current target
  increases by >5 mm over a 2 s window while still >30 mm
  away, after a 3 s grace period.
- **Error 201** from fnErrMessage after motion was observed.
On any trip: call Stop('A') if the export resolves (documented
semantics; defensive), print
`COLLISION source=<torque|follow|error201> ...` with the
axis/values, latch g_collision, and BridgeArmLoop ENDS the
session (CloseUSBC via main). Python sees COLLISION, prints
that the session ended and the user must acknowledge (any
key + restart) before further motion. A stall (no position
change for >4 s while >10 mm from target) trips the same path
with source=stall.

## 4. Prediction

From the stream, at most once per second during waits:
`[predict] target-in <s>s speed <mm/s> follow <mm> trend
<closing|opening|steady>`; plus, when descending (target below,
vz < -5 mm/s), a stopping-distance estimate using the online
deceleration estimate (initialised conservatively at
50 mm/s^2, halved for the risk test): if predicted stop point
passes the target Z by >2 mm → `[predict] OVERSHOOT RISK`.

## 5. Speed profiles

PATH carries its own speed. Python draw2 builds two PATHs:
travel (pen-up, --travel-speed default 100) and drawing
(pen-down, --draw-speed default 15, clamped 5..30 by design:
the program refuses draw speeds above 30 with a warning and
clamps). Final approach (last 15 mm of descent) is its own
slow segment inside the travel PATH (a via point 15 mm above
touch), so speed near the sheet is always the draw speed.

## 6. Paper recalibration (Python `calib`) + calibrated draw

`calib` guides the user through touching the four sheet
corners IN ORDER: corner1 = bottom-left, corner2 =
bottom-right, corner3 = top-right, corner4 = top-left
(bottom = the edge nearest the robot). For each corner the
user jogs the pencil tip ~10 mm above the corner (normal jog
commands stay available between corners), then types
`touch`: the program descends in steps of 5, 2, 1, 1... mm,
asking "touching? y/n" after each step, and on `y` records
the point (MARK) with ZERO extra pressure, lifts 10 mm, and
moves to the next corner. All four points are saved to the
points library as corner1..corner4 AND to calibration.json:
{frame origin, u/v unit axes (v orthogonalised against u),
normal, mean touch Z, mean pitch/roll, side lengths, diagonal
difference, closure errors}. Validation: opposite sides must
agree within 6 mm, diagonals within 6 mm, touch-Z spread
within 3 mm; failures print a loud warning and the calibration
is marked "suspect" (draw2 refuses it without --force-calib).

Frame math lives in `hand/smart.py` (pure Python, unit
tested): sheet point (U,V,lift) -> robot XYZ = origin +
U*u + V*v + lift*normal, with the corners' mean pitch/roll.
Because the corners are taught WITH THE PENCIL TIP TOUCHING
and drawing uses the same pitch, the pencil-tip offset from
the wrist is already inside the taught points and cancels —
the v33 trapezoid came from drawing a robot-axis-aligned
square on a rotated sheet, which the sheet frame fixes.

`draw2` (needs calibration.json): square of side S (default
100) with its corner at sheet (30,30) — margins >= 20 mm are
ENFORCED: the program checks S + 30 <= min(sheetW, sheetL) -
20 and refuses otherwise. Path: PATH(travel speed) to
(U,V,+30) then via (U,V,+15); PATH(draw speed) down to touch
(U,V,0) and through the 4 square corners as via points, final
corner settled; lift via PATH(travel). If PATH replies with
an error, draw2 falls back to v34-style chunked MOVEs in the
sheet frame.

## Files

- `cpp/probe.cpp` — stream, PATH, collision, prediction (v35).
- `hand/smart.py` — frame math, collision-detector mirror,
  prediction helpers, path builder (pure, tested).
- `hand/jog_record.py` — `calib`, `draw2`, `--no-path`,
  COLLISION handling; everything else as v34.
- `hand/test_smart.py` — the stub/sim test suite (cycles in
  BUILD_NOTES.md).
- `docs/v35-research.md`, `docs/v35-design.md`,
  `BUILD_NOTES.md` (package root).
