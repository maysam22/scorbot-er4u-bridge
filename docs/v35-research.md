# v35 research notes (27 Dec 2026)

Sources: `docs/dll-exports-decoded.md` (own demangled export list +
hardware log), the Mosebo USBC function reference
(theoldrobots.com/book45/USBC-document.pdf, read via its web text
mirror), and general robot-controller practice. Everything below
separates DOCUMENTED / MEASURED ON HARDWARE / INFERENCE / UNKNOWN.

## (a) Multi-point vectors and path blending — the big question

- DOCUMENTED: a vector is an array of points (`DefineVector(group,
  name, dimension)`); points are defined with `Teach` or `Here`.
  Homing itself stores a point in a default vector.
- DOCUMENTED: `MoveLinear(szVectorName, sPointNumber,
  szVectorNameB, sPointNumberB)` moves to **one** point. The
  optional second vector/point is a *secondary position* (used for
  combined/peripheral positioning), NOT a via point: "if
  szVectorNameB and sPointNumberB are set to null and 0
  respectively, the robot only moves to the first position."
- DOCUMENTED: `MoveJoint` has the same shape, "moves the robot
  without care for path".
- DOCUMENTED: `MoveCircularVect(vector, throughPoint, targetPoint,
  ...)` — a genuine multi-point primitive, but circular only.
- The reference TOC lists `MoveSplineJointTime` (pages 46-47) with
  description "???" and no usable signature/semantics. It might be
  a joint-space spline over time, but with no parameter meanings it
  is NOT safe to call blind. NOT USED in v35.
- **VERDICT: USBC.dll has no documented "execute this whole vector
  as one blended path" call.** A MoveLinear targets a single point
  and (MEASURED, v33) the controller decelerates to a stop at it.
  v35 therefore implements blending at the bridge level: teach the
  whole path into ONE multi-point vector, then issue MoveLinear
  per point, but for intermediate (via) points do not wait for a
  full settle — wait only until the arm passes within a
  pass-through tolerance of the via point, then issue the next
  MoveLinear. This removes the stop-start at every point. Risk:
  issuing a MoveLinear while a previous one is still executing
  can return error 911 (MEASURED v23/v32); the PATH engine
  retries 911 with a short wait (max 3) and falls back to a full
  settle for that point if 911 persists. Whether the controller
  blends the corner or cuts it is a HARDWARE question — v35
  measures it from the encoder stream (closest approach to each
  via point is logged) instead of assuming it.

## (b) SpeedLin / MoveJoint vs MoveLinear

- DOCUMENTED: `Speed(ucGroup, lSpeed)` and `SpeedLin(ucGroup,
  lSpeedLin)` are both "speed in percent of max". SpeedLin's own
  page says Description "???". INFERENCE: Speed is joint-space
  percent, SpeedLin is the Cartesian (linear-move) percent.
  v35 resolves SpeedLin defensively and sets both before a PATH
  (same percent); if SpeedLin is absent, Speed alone is used,
  exactly as v17-v34 (MEASURED working).
- `MoveJoint` ignores path shape; for pen-up travel it may be
  faster/smoother, but the tip path is then uncontrolled — near a
  sheet that is a liability. v35 keeps MoveLinear everywhere;
  MoveJoint is noted as a future travel-only option.

## (c) ShowTorque / CloseTorque

- DOCUMENTED (v34 research): no synchronous torque/current
  getter exists. The monitoring family (ShowEnco / ShowXYZ /
  ShowJoint / ShowPositErr / ShowHomeSwitches / ShowTorque, each
  with a Close* partner) takes a CallBackFun whose payload the
  reference marks "???" for the whole family.
- v34 MEASURED nothing yet (never run on hardware). v35 keeps the
  defensive GetProcAddress approach (mangled names constructed
  from the CallBackFun pattern, NOT verified against the real
  export list) and the long[8] payload assumption, and adds:
  rate limiting (callback only snapshots; the 10 Hz stream loop
  consumes), a stationary baseline capture, and spike detection.
  If the callback never fires, torque collision detection is
  silently unavailable and the other two detectors still run —
  the session banner says which detectors are armed.

## (d) Error 201 as a collision signal

- MEASURED (v15, 26 Dec 2026): error 201 = "Position error
  during the motion is too great or impact has occu..." fired
  when a move was commanded from an unusable state; the arm did
  not move. So 201 is the controller's own following-error /
  impact detector reporting through fnErrMessage. It is a real
  collision signal but not a specific one (it also fires for
  unreachable targets). v35 treats a 201 that arrives DURING a
  move (after motion was observed) as a collision; a 201 before
  motion starts remains a setup failure, as in v33/v34.

## (e) GetCurrentPosition polling cost

- MEASURED: v19 polled every 100 ms during moves on hardware
  with no errors and no visible slowdown; v33/v34 polled every
  200 ms. Each call fills three long[8] arrays over USB.
  INFERENCE: 10 Hz polling is cheap for this controller; the
  practical limit is the host's message pump, because DLL
  callbacks (errors, torque, homing) are delivered through the
  Windows message queue — any polling loop MUST keep pumping
  (v33's PumpMessagesFor pattern), or error callbacks arrive
  late and collision response lags. A dedicated reader THREAD
  was considered and REJECTED for v35: the DLL allows one
  connection, its callback delivery is message-pump based, and
  concurrent DLL calls from two threads are undocumented.
  v35 instead runs a cooperative 10 Hz stream inside the motion
  waits (the only time the stream is safety-relevant), which
  reaches the same rate with one thread and a live pump.

## General controller patterns copied

- Trapezoidal velocity profile reasoning for prediction: with a
  cruise speed v and (unknown) deceleration a, stopping distance
  ≈ v²/2a. a is not published; v35 estimates it online from the
  stream (largest sustained deceleration seen) and stays
  conservative (uses half the estimate).
- Look-ahead: the PATH engine knows all remaining points, so the
  pass-through tolerance can shrink near the final point and the
  prediction can use total remaining path length, not just the
  current segment.
- Velocity from encoders: finite difference of the 10 Hz stream
  with an exponential smoother (alpha 0.4); single-sample
  differences are too noisy at 100 ms quantisation.
- Collision detection: three independent detectors (torque spike
  vs rolling median + k·MAD baseline; following-error growth;
  controller error 201). Any one trips → Stop + latched abort +
  human acknowledgement. Adaptive (median/MAD) thresholds are
  used because torque units are unknown — absolute thresholds
  would be meaningless.
- Watchdogs: every wait has a timeout; a stream sample that
  stops changing while a move is commanded and far from target
  is a stall, treated like a collision after a grace window.
