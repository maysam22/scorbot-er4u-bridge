// SCORBOT-ER 4u USBC.dll native C++ probe v43 (bridge-jog:
// native probe v43
// v43 (28 Dec 2026, built overnight in simulation after
// the failed 27-28 Dec live session; see
// docs/v43-changes.md): session-integrity guards, each
// mapped to a real session death that night.
// (1) ZERO-LENGTH refusal: RefuseZeroLength() runs beside
// the v42 gate for GOTO / JGOTO / MOVE(computed target) /
// PATH (every consecutive pair incl. current->first): a
// target within 0.3mm of the current read-back is
// REJECTED ... (v43 guard) and NO motion is called - a
// zero-length MoveLinear is what raised DLL error 586
// "Invalid motion duration" and ended the session twice
// (a small move can execute LATE, so a blind re-issue
// lands on an arm that is already at the target).
// (2) SETTLE minimum wait: StreamWait cannot declare
// SETTLED or SETTLE FAIL before minWait = 1.5s +
// distance/150mm/s (cap 10s) has elapsed - at speed 50 a
// long move creeps ~0.3mm for seconds (start lag) and the
// v42 detector false-fired SETTLE FAIL on an arm that had
// barely started. The stall watch threshold rises 4s ->
// 6s for the same reason (the 27 Dec genuine freeze is
// still caught, 2s later; a slow start no longer trips
// it). SETTLE FAIL remains report-only: nothing anywhere
// auto-retries a move.
// (3) TORQUE regime gating: the torque-spike trip is a
// CONTACT detector, but its baseline is captured at rest;
// in-motion gravity/inertia loads on long fast travel
// crossed it mid-air on 27 Dec (S=65 vs threshold 50 at
// Z=420, J2 PE -64, error 201 followed). In TRAVEL
// regime (move > 30mm AND session speed > 30%) the trip
// now needs S > 3x threshold sustained for 5 samples;
// in CONTACT regime (short or slow moves - drawing,
// touches) the v42 rule (3 samples over threshold) is
// unchanged. The stall, follow-error and error-201
// watches are NOT gated in any regime.
// v42 (27 Dec 2026, commissioned after the first live
// calib session): the converged Copilot/ChatGPT review
// findings, fixed natively. (1) ONE mandatory motion-
// validation gate: ValidateTarget() checks EVERY absolute
// target (GOTO / JGOTO / every PATH point, the whole path
// BEFORE any point is taught or moved) against the same
// safety box the Python side enforces (relative to the
// post-homing READY pose: X/Y +-350mm, Z -650/+250mm,
// pitch delta +-180deg, roll delta +-60deg); MOVE targets
// (current + delta) pass the same gate. A rejected target
// prints REJECTED ... (v42 gate) and NO motion is called.
// (2) Strict parsing everywhere in bridge-jog: whitespace
// tokens parsed with StrictLong (digits only, whole token
// consumed, strtol range-checked) - the sscanf/atol-style
// lax reads are gone, so "GOTO abc ..." or a value with
// trailing garbage is rejected instead of silently
// becoming 0. (3) New SPEED <1-100> command: runtime
// Speed('A', n) (+ SpeedLin when present) so the session
// speed no longer costs a restart + re-home to change.
// DLL call sequences, homing, settle logic and the MARK
// flow are UNCHANGED from v41.
// v41 (research round 3, docs/v41-research.md): no new DLL
// surface - the round-3 sweep again found no ShowTorque
// payload documentation, no MoveCircularVect/MoveSpline
// usage example and no signed driver, so nothing new is
// resolved or called. The one native change is TQPROBE
// robustness: the callback RATE is as undocumented as the
// payload, so if no candidate delivers callbacks at the
// 400ms dwell, TQPROBE now runs a second pass at 1500ms
// per candidate before concluding torque is absent (a
// slow-callback build would otherwise be misread as a
// dead one). Everything else in v41 is Python-side: the
// guided 'session' checklist and the draw2 planner-model
// timing plan/check (hand/jog_record.py).
// v34 engine + 10 Hz encoder stream (StreamWait: [live],
// velocity, [predict], collision watch), PATH continuous
// multi-point motion, torque baseline; see
// docs/v35-research.md, docs/v35-design.md, BUILD_NOTES.md;
// below is the v34 banner text)
// v40 (wider-sweep research, docs/v40-research.md): the
// vendor's own USBCDEF.h was found in a publicly archived
// 2009 installation folder - ABS_JOINT is 0 (v39 refused to
// guess it). New commands: JTEACH (SetJoints with
// lPointType=ABS_JOINT stores a point directly from joint
// values; verified by a GetPointInfo read-back printed for
// the Python side to check), TQPROBE (no-motion hunt for the
// ShowTorque first argument that actually delivers
// callbacks - the vendor header says it is an AXIS selector,
// "0 - Robot, 1...8 - axes", not the group char v39 passes),
// HOMESW (ShowHomeSwitches display-only snapshot for
// 561/563 homing triage, the bridge equivalent of the
// Scorbase Movement Information view in Intelitek's own
// homing procedure). SetJoints / GetPointInfo /
// ShowHomeSwitches exports are resolved defensively by
// exact mangled name; absent = the one feature is off.
// v39 (research-driven, docs/v39-research.md): ShowTorque
// resolved by its REAL mangled name - it takes an
// unsigned-char group argument (?ShowTorque@@YAHEP6AXPAX@Z@Z);
// the v34-v38 name omitted the argument, GetProcAddress
// failed, and torque was silently OFF in every session.
// [live] joint print fixed (it showed array2[1..4] labelled
// J1..J4; it now prints array2[0..4] as J1..J5) and carries
// MS= (GetMotionStatus, advisory settle gate) and PE=
// (ShowPositErr following error, display only). New
// commands: JGOTO (MoveJoint joint-interpolated travel to a
// taught point), JAW (GetJaw read-back), GRIPMM (JawMetric
// gripper width in mm).
// v38: per-point PATH pass values (0 = fine/full settle
// for process points), native alpha-beta velocity
// estimation in StreamWait. (Was v37: uniform-speed drawing.) PATH via pass-through now
// also triggers when the distance to the via point stops
// decreasing (closest <= 5mm), so corners blend without
// waiting for a stop; if the arm's closest approach to a
// via point is worse than 5mm the PATH aborts with a
// PATH OVERSHOOT line (no settle fallback - a line drawn
// through a missed corner would be a wrong line). Speed
// for a PATH is still set exactly once, before the first
// point, so the feed is constant along the whole path.
// (bridge-jog:
// bridge-arm engine + MARK point capture + PITCH wrist control
// + GOTO absolute move to a stored point, for the keyboard-jog
// recorder; bridge-record: read-only point
// recorder for pendant teaching; bridge-arm: stdin
// MOVE/OPEN/CLOSE/STATUS/QUIT for the Python hand-to-arm
// program; bridge/live/tour/arm/gripper kept).
//
// v12 proved a native C++ process connects where Python ctypes did
// not: Simulation fnInitEnd in 0.05s (ManualMove Release folder),
// Online fnInitEnd in 5.86s (C:\Intelitek\SCORBASE\BIN) on
// 25 Dec 2026. v13 adds read-only status getters after a
// successful Initialization, using the mangled names decoded in
// docs/dll-exports-decoded.md:
//
//   GetVersion(unsigned long*), GetUSBDeviceNumber(int*),
//   IsOnLineOk(), IsEmergency(), GetMode() -> short,
//   GetCurrentPosition(long[8], long[8], long[8])
//
// Return codes and units are printed raw, not interpreted.
// Run it FROM the folder that contains USBC.dll (BIN for online).
//
//   probe.exe sim      (default, INIT_MODE_SIMULAT = 2, read-only)
//   probe.exe online   (INIT_MODE_ONLINE = 1, real robot, read-only)
//   probe.exe gripper  (online + gripper open/close only, v14)
//   probe.exe arm      (online + Home('&'), then +20mm Z, 10% speed)
//   probe.exe tour     (online + Home('&'), then 4 relative moves:
//                       +20mm Z, +30mm Y, -20mm Z, -30mm Y, 10%)
//   probe.exe live     (tour square + live joint/XYZ polling)
//   probe.exe bridge   (online, stdin gripper commands, v21)
//   probe.exe bridge-arm [speed] (online, Home at 10%, then
//                       Speed('A',speed) 1-100, default 10,
//                       stdin MOVE/gripper, v24)
//   probe.exe bridge-record (online Initialization ONLY, no
//                       Control/Home/motion; stdin MARK/STATUS/
//                       QUIT, prints current position, v25)
//   probe.exe bridge-jog [speed] [homespeed] (online, same
//                       engine as bridge-arm: Speed('A',
//                       homespeed) before Home (v34, clamp
//                       1-100, default 10), then Speed
//                       1-100 default 10, stdin MOVE (clamped
//                       +-30mm) / PITCH (wrist pitch delta in
//                       thousandths of a degree, clamped
//                       +-30000) / GOTO x_um y_um z_um
//                       pitch_mdeg roll_mdeg (absolute, Teach
//                       with ABS_XYZ_A, v30) / OPEN / CLOSE /
//                       STATUS / MARK /
//                       QUIT; MARK prints POINT <array3 csv> |
//                       <array2 csv>, v26; PITCH added v28)
//
// v33: MoveLinear is ASYNCHRONOUS - it returns while the arm
// is still travelling. Up to v32 the bridge pumped a fixed 4s
// after each MoveLinear and read the position right away, so
// after the long draw GOTO the arm was still mid-flight when
// the next MOVE arrived: error 911 (motion in progress) and
// the whole square drawn from a mid-path pose. BridgeArmLoop
// now waits after every MOVE/PITCH/GOTO with
// WaitUntilSettled(): it polls GetCurrentPosition every
// 200ms, prints one [live] line per poll (array3 XYZ/pitch
// and array2 joints 1..4, so every joint can be watched in
// real time), and only reports the move done once the
// position is stable (unchanged within 300um/300mdeg for 3
// consecutive polls) AND within 3000um/2000mdeg of the
// target. Timeout (GOTO 120s, MOVE/PITCH 30s) or settled
// away from the target prints a SETTLE FAIL line; Python
// jog_record.py watches for it and aborts `draw`.
//
// v14 gripper mode: user confirmed area safe, beside robot with
// controller, 25 Dec 2026. Sequence: online Initialization, wait
// fnInitEnd, read-only status/position, 3s countdown, OpenGripper,
// 3s pumping, CloseGripper, 3s pumping, status/position again,
// CloseUSBC. Return codes printed raw; error callback reported if
// it fires during either gripper phase.
//
// v15 arm mode (26 Dec 2026): documented semantics from the USBC
// function reference (docs/dll-exports-decoded.md, 26 Dec update)
// plus point-type constants read by the user from USBCDEF.h on his
// laptop: ABS_XYZ_A=-32766, ABS_XYZ_B=-32765, REL_XYZ_CRNT=-32767,
// REL_JOINT_CRNT=32767. Sequence: online Initialization, read-only
// status, resolve ALL arm exports first (abort, no motion, if any
// missing), 5s countdown, Control('A',1), Speed('A',10),
// DefineVector('A',"V1",1), Teach("V1",1,{0,0,20000,0,0},5,
// REL_XYZ_CRNT) = +20mm Z relative to current (XYZ micrometres),
// abort before MoveLinear if the error callback fired at any
// stage, 3s countdown, MoveLinear("V1",1,NULL,0), pump 10s,
// read-only status again, CloseUSBC. Every return code printed raw.
// Uncertainties: point numbering (1 assumed first point) and
// whether a fresh online session needs Home before MoveLinear
// (reference: homing enables movement; without it moves may only
// work partially). No Home/SetHome/Stop call exists in this
// program; the physical red stop remains the emergency stop.
//
// v15 HARDWARE RESULT (26 Dec 2026): Control/Speed/DefineVector/
// Teach/MoveLinear all returned 1, then fnErrMessage error 201
// 'Position error during the motion is too great or impact has
// occu...', position unchanged (array3 Z=504359), arm physically
// did nothing, controller off after CloseUSBC (normal). Likely a
// fresh session needs Home before MoveLinear (reference: homing
// enables movement).
//
// v16 arm mode: same as v15 but Home('&', callback) after
// Control/Speed and before DefineVector/Teach/MoveLinear. Home
// export ?Home@@YAHEP6AXPAX@Z@Z resolved with the other five
// before any motion. Callback milestones per reference: 0xff
// started, 1-8 axis being homed, 0x40 ended (ended != success).
// Pump up to 240s for the 0x40 milestone (v23: raised from 60s; v22 homing milestones were slow, axis5 at 63s, Python READY timeout fired first); abort before MoveLinear
// on any error callback during homing (Axis 7 gripper homing
// timeout error 561 was seen in Scorbase on 25 Dec) or on
// timeout. Status printed after homing either way. Still no
// SetHome/Stop call; physical red stop is the emergency stop.
//
// v16 HARDWARE RESULT (26 Dec 2026): Home('&') homed the arm axes
// physically (user confirmed), reached milestone 0x7 (axis 7,
// gripper), fnErrMessage error 561 'Time of homing elapsed',
// Home return=0, aborted before MoveLinear by design. Position
// after homing array3 [169030,0,504328,-63548,0,0,0,0] (home).
// Same 561 in Scorbase 25 Dec while other axes homed fine, and
// gripper open/close worked via v14, so 561 is a gripper-axis
// homing-sensor timeout, not an arm fault.
//
// v17 arm mode: same as v16 but tolerates ONLY error 561 during
// homing. OnError records the last error code globally; if
// homing ends with the error count increased and the last code
// is 561, print a warning, reset the error baseline, and
// continue to DefineVector/Teach/MoveLinear (+20mm Z, 10%).
// Any other error code during homing, or any error after homing
// before MoveLinear, aborts. After MoveLinear, the error code
// is reported if the callback fired. Still no SetHome/Stop.
//
// v17 HARDWARE SUCCESS (26 Dec 2026 13:07): homing done (561
// tolerated), DefineVector/Teach/MoveLinear return=1, no error,
// Z 504328 -> 524306 micrometres (+20mm), user saw the move.
// FIRST ARM MOVE PROVEN. Proven recipe: online init,
// Control('A',1), Speed('A',10), Home('&') tolerating only 561,
// DefineVector('A',"V1",1), Teach REL_XYZ_CRNT, MoveLinear.
//
// v18 tour mode: same recipe, then 4 relative moves in one
// session, each DefineVector/Teach/MoveLinear, abort on any new
// error: STEP 1/4 +20mm Z, STEP 2/4 +30mm Y, STEP 3/4 -20mm Z,
// STEP 4/4 -30mm Y (back near home). 8s pump + position print
// after each move, 1s pause between steps, 3s countdown before
// the first move only. User approved; area clear, ES in hand,
// Scorbase closed. Still no SetHome/Stop.
//
// v18 HARDWARE SUCCESS (26 Dec 2026): tour 4/4 steps, no
// errors. Step 3 position array3 [169015,29975,504316,-63548],
// final exactly home [169030,0,504328,-63548].
//
// v19 live mode: identical tour sequence, but polls
// GetCurrentPosition every 100ms during each move's pump and
// every 500ms during homing, printing one compact LIVE line:
// elapsed, joint angles array2[1..4] in degrees (thousandths
// of a degree; home array2 [0,-120278,95021,88805,0,...], so
// joints are likely indices 1-4; array2[0] printed raw), XYZ
// array3 in mm. Read-only polling only; motion sequence and
// abort rules unchanged. Basis for later move/calibrate on
// encoder feedback.
//
// v19 HARDWARE SUCCESS (26 Dec 2026): live joint lines every
// 100ms during the square, no errors, final exactly home,
// joints at home -120.28 / 95.02 / 88.81 / 0.00 deg.
//
// v20 (Python only, exe unchanged): hand/hand_detect.py,
// MediaPipe webcam OPEN (4-5 fingers) vs FIST (0-1) vs
// UNKNOWN. HARDWARE SUCCESS 26 Dec 2026: OPEN fingers:5 and
// FIST fingers:0 on screen; MediaPipe was already installed
// on his Python 3.11 64-bit.
//
// v21 bridge mode: online Initialization, resolve
// OpenGripper/CloseGripper/GetCurrentPosition, print READY,
// then read stdin lines: OPEN -> OpenGripper, CLOSE ->
// CloseGripper, STATUS -> position array3, QUIT -> exit
// (CloseUSBC in main). Pump 1.5s after each gripper command
// and report the error callback if it fires. NO Control,
// Home or arm motion in bridge v21: gripper worked without
// Control in v14. Driven by hand/hand_gripper.py, which
// debounces the hand state (stable 0.5s) and sends only on
// transitions. Physical red stop remains the emergency stop.
//
// v21 HARDWARE SUCCESS (26 Dec 2026): user confirmed the
// gripper opened/closed by his hand (open hand / fist).
//
// v22 bridge-arm mode: online Initialization, resolve ALL of
// Control/Speed/Home/DefineVector/Teach/MoveLinear/
// OpenGripper/CloseGripper/GetCurrentPosition first (abort,
// no motion, if any missing), Control('A',1), Speed('A',10),
// Home('&') tolerating ONLY error 561, then print READY and
// read stdin lines: MOVE dx dy dz (mm integers, each clamped
// to +-20, all-zero rejected; DefineVector/Teach REL_XYZ_CRNT
// mm*1000 / MoveLinear, 4s pump, position reported),
// OPEN/CLOSE gripper, STATUS position, QUIT exit. Any error
// callback with a code other than 561 during a command aborts
// the session (loop exits, CloseUSBC in main). Driven by
// hand/hand_arm.py: open hand in a screen zone steps the arm
// 10mm, fist closes the gripper. Physical red stop remains
// the emergency stop; no SetHome/Stop call.
//
// v23 HARDWARE PARTIAL SUCCESS (26 Dec 2026): hand-arm worked,
// Y reached 39969 micrometres (+40mm in 10mm steps, no error),
// CLOSE gripper ok, then OPEN got error 911 'Motion in
// progress', OPEN return=0, session aborted, controller off.
// Cause: gripper command while previous motion still running;
// the 1.5s gripper pump was too short.
//
// v24 fix (bridge + bridge-arm): gripper OPEN/CLOSE pump 3s;
// if error 911 fires, wait 2s and retry the same gripper
// command once; 911 never aborts the session (warn only).
// Other errors still abort bridge-arm. hand_arm.py also waits
// at least 2s after any sent command before a gripper
// transition. Optional speed argument: probe.exe bridge-arm 100
// clamps to 1-100 (default 10); homing stays at 10% for safety,
// the requested speed is set after homing, before READY.
//
// v25 bridge-record mode: online Initialization ONLY. It does
// NOT call Control, Home, Speed or any motion export. The user
// jogs the robot himself with the teach pendant (outside this
// DLL session); this mode only resolves GetCurrentPosition,
// prints READY, and answers stdin MARK <name> / STATUS by
// polling and printing the current position:
//   POINT <name> <array3 csv> <array2 csv>
//   POINT <array3 csv> <array2 csv>          (STATUS, no name)
// Errors from the DLL callback are printed and the affected
// point is not emitted; the loop never aborts on them. QUIT
// (or EOF) ends the loop and main calls CloseUSBC.
//
// v26 bridge-jog mode: pendant jogging failed on hardware on
// 26 Dec evening (robot homed in Scorbase, control on, JOINTS
// axis 1 + and simultaneous hold produced no motion), so the
// user directs and this program jogs instead. bridge-jog is
// BridgeArmLoop with jogMode=true: identical setup (online
// init, Control('A',1), Home('&') tolerating only 561, speed
// after homing, gripper with the v24 911 retry), MOVE clamp
// raised to +-30mm, plus a MARK command that reads
// GetCurrentPosition and prints one line:
//   POINT <array3 csv> | <array2 csv>
// Driven by hand/jog_record.py, which guards cumulative
// travel in Python and saves MARK points to
// points_library.json. Physical red stop remains the
// emergency stop; no SetHome/Stop call.
//
// v28 bridge-jog: PITCH command added. The XYZ MoveLinear
// path holds the wrist pitch constant (array3[3] stayed at
// -63548 mdeg in every v26/v27 move), so tilting the pencil
// needs a relative point whose only nonzero coordinate is
// the pitch: stdin `PITCH <delta_mdeg>` runs the same
// DefineVector/Teach(REL_XYZ_CRNT)/MoveLinear path as MOVE
// with coords {0,0,0,delta,0}, delta clamped to +-30000
// mdeg (+-30 deg), zero rejected. Error handling mirrors
// MOVE: 561/911 during setup or after the move are tolerated
// with a warning, any other error (e.g. 201) aborts the
// session. Driven by the `pitch` console command in
// hand/jog_record.py.

#include <windows.h>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cstdint>
#include <cmath>
#include <cctype>
#include <cerrno>

typedef void (*CallBackFun)(void *);
typedef int (*Init3)(short, CallBackFun, CallBackFun);
typedef void (*CloseFn)();
typedef int (*GetVersionFn)(unsigned long *);
typedef int (*GetUSBDeviceNumberFn)(int *);
typedef int (*IntNoArgFn)();
typedef short (*GetModeFn)();
typedef int (*GetCurrentPositionFn)(long (*)[8], long (*)[8], long (*)[8]);
typedef int (*GripperFn)(); // OpenGripper(void) / CloseGripper(void)
typedef int (*ControlFn)(unsigned char, int);
typedef int (*SpeedFn)(unsigned char, long);
typedef int (*DefineVectorFn)(unsigned char, char *, short);
typedef int (*TeachFn)(char *, short, long *, short, long);
typedef int (*MoveLinearFn)(char *, short, char *, short);
typedef int (*HomeFn)(unsigned char, CallBackFun);
// v34 LIVE TORQUE: the Mosebo USBC function reference lists a
// monitoring pair ShowTorque(CallBackFun) / CloseTorque() in
// the same family as ShowEnco/ShowXYZ/ShowJoint. There is NO
// synchronous torque/current getter in the DLL (no GetTorque,
// no GetCurrent besides GetCurrentPosition; MoveTorque is an
// output that sets PWM, not a read). ShowTorque is the only
// torque read path, and its callback payload is marked "???"
// in the reference - the values below are RAW and their units
// are unknown. Both exports are resolved defensively: if
// either is absent from this DLL build, torque monitoring is
// skipped entirely and nothing changes.
typedef int (*StopFn)(unsigned char);
typedef int (*SpeedLinFn)(unsigned char, long);
// v39: the REAL ShowTorque signature, from the DLL's own
// export list (demangled): int ShowTorque(unsigned char,
// CallBackFun) - mangled ?ShowTorque@@YAHEP6AXPAX@Z@Z.
// v34-v38 resolved ?ShowTorque@@YAHP6AXPAX@Z@Z (no group
// argument), which does not exist in the DLL, so torque
// monitoring never actually started. The Mosebo reference
// also documents only the callback parameter; the export
// table governs.
typedef int (*ShowTorqueFn)(unsigned char, CallBackFun);
typedef int (*CloseTorqueFn)();
// v39 additions, all resolved defensively like ShowTorque:
// MoveJoint (joint-interpolated move to a taught point,
// same signature as MoveLinear), GetJaw (gripper width
// read-back: whole percent + mm), JawMetric (move gripper
// to a width in mm), ShowPositErr/ClosePositErr (per-axis
// following-error callback, display only), GetMotionStatus
// (documented "is this group moving" query; int argument
// per the export table, group char passed as int).
typedef int (*MoveJointFn)(char *, short, char *, short);
typedef int (*GetJawFn)(short *, short *);
typedef int (*JawMetricFn)(short);
typedef int (*ShowPositErrFn)(CallBackFun);
typedef int (*GetMotionStatusFn)(int);
// v40: SetJoints has Teach's exact signature (confirmed in
// the export table: ?SetJoints@@YAHPADFPAJFJ@Z), so TeachFn
// covers it. GetPointInfo reads a stored point back in all
// three frames (encoders / joints / XYZ, each long[8]) plus
// its point type - the verification half of JTEACH.
typedef int (*GetPointInfoFn)(char *, short, long (*)[8],
                              long (*)[8], long (*)[8],
                              long *);
typedef int (*ShowHomeSwitchesFn)(CallBackFun);
typedef int (*CloseHomeSwitchesFn)();

static volatile LONG g_initEnd = 0;
static volatile LONG g_error = 0;
static volatile LONG g_errorCount = 0;
static volatile LONG g_lastErrorCode = -1;
static volatile LONG g_homeEnded = 0;
static volatile LONG g_homeMilestone = -1;
// v34 torque monitor snapshot: latest raw values delivered
// by the ShowTorque callback. The payload is assumed to be
// a long[8] array, by this DLL's own convention (the
// GetCurrentPosition arrays and the MoveTorque array are
// both 8 longs); the reference does not document it, so the
// values are printed RAW with no unit attached.
static volatile long g_torqueRaw[8] = {0, 0, 0, 0, 0, 0, 0, 0};
static volatile LONG g_torqueUpdates = 0;
static CloseTorqueFn g_closeTorqueFn = NULL;
static void PumpMessagesFor(DWORD milliseconds); // fwd (v35)
static StopFn g_stopFn = NULL;
// v35 collision watch state. g_collision latches to 1 when
// any detector trips; BridgeArmLoop then ends the session
// (the user must acknowledge and restart before any further
// motion). Torque baseline: median/threshold of the torque
// scalar S = sum |tq[i]|, captured stationary before READY.
static volatile LONG g_collision = 0;
static char g_collisionInfo[256] = "";
static bool g_torqueBaselineValid = false;
static double g_torqueMedian = 0.0;
static double g_torqueThreshold = 0.0;
// v43: current session speed percent (launch arg, kept
// current by the SPEED command) - StreamWait's torque
// regime gate reads it.
static int g_speedPct = 100;

static double TorqueScalar() {
    double s = 0.0;
    for (int i = 0; i < 8; i++) {
        long v = g_torqueRaw[i];
        s += (v < 0) ? -(double)v : (double)v;
    }
    return s;
}

// Trip the collision latch: software-stop the robot group,
// print the COLLISION event, remember the detail. Returns
// true (the wait that called it must abort the move).
static bool TripCollision(const char *source,
                          const char *detail) {
    if (g_collision) return true;
    InterlockedExchange(&g_collision, 1);
    snprintf(g_collisionInfo, sizeof(g_collisionInfo),
             "source=%s %s", source, detail);
    printf("COLLISION %s\n", g_collisionInfo);
    fflush(stdout);
    if (g_stopFn) {
        int r = g_stopFn((unsigned char)'A');
        printf("COLLISION: Stop('A') return=%d (raw). "
               "Session will END; acknowledge and restart "
               "before any further motion.\n", r);
    } else {
        printf("COLLISION: Stop export unavailable; session "
               "will END anyway. Use the red stop if the arm "
               "is still moving.\n");
    }
    fflush(stdout);
    return true;
}

// Capture a 2s stationary torque baseline (median + MAD of
// S). Called after the torque monitor starts, before READY.
// No-op (detector stays OFF) if no torque samples arrive.
static void CaptureTorqueBaseline() {
    if (g_torqueUpdates <= 0) {
        printf("Torque baseline: no torque samples yet; "
               "torque collision detector OFF for this "
               "session.\n");
        fflush(stdout);
        return;
    }
    double samples[24];
    int n = 0;
    DWORD start = GetTickCount();
    LONG seen = g_torqueUpdates;
    while (GetTickCount() - start < 2000 && n < 24) {
        PumpMessagesFor(100);
        if (g_torqueUpdates != seen) {
            seen = g_torqueUpdates;
            samples[n++] = TorqueScalar();
        }
    }
    if (n < 5) {
        printf("Torque baseline: only %d samples; torque "
               "collision detector OFF.\n", n);
        fflush(stdout);
        return;
    }
    // median + MAD (insertion sort on a copy each time; n<=24)
    double sorted[24];
    for (int i = 0; i < n; i++) sorted[i] = samples[i];
    for (int i = 1; i < n; i++) {
        double key = sorted[i];
        int j = i - 1;
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            j--;
        }
        sorted[j + 1] = key;
    }
    double median = (n % 2) ? sorted[n / 2]
                            : (sorted[n / 2 - 1] + sorted[n / 2]) / 2.0;
    double dev[24];
    for (int i = 0; i < n; i++) {
        double d = samples[i] - median;
        dev[i] = (d < 0) ? -d : d;
    }
    for (int i = 1; i < n; i++) {
        double key = dev[i];
        int j = i - 1;
        while (j >= 0 && dev[j] > key) {
            dev[j + 1] = dev[j];
            j--;
        }
        dev[j + 1] = key;
    }
    double mad = (n % 2) ? dev[n / 2]
                         : (dev[n / 2 - 1] + dev[n / 2]) / 2.0;
    double thr = median + 6.0 * 1.4826 * mad;
    if (thr < median + 0.15 * median) thr = median + 0.15 * median;
    if (thr < median + 50.0) thr = median + 50.0;
    g_torqueMedian = median;
    g_torqueThreshold = thr;
    g_torqueBaselineValid = true;
    printf("Torque baseline: n=%d median=%.0f MAD=%.0f "
           "threshold=%.0f - torque collision detector "
           "ARMED.\n", n, median, mad, thr);
    fflush(stdout);
}
static bool g_torqueMonitorActive = false;

// Stop the torque monitor if BridgeArmLoop started it.
// Called by main() after BridgeArmLoop returns, so every
// exit path out of the stdin loop is covered.
static void StopTorqueMonitor() {
    if (g_torqueMonitorActive && g_closeTorqueFn) {
        g_closeTorqueFn();
        g_torqueMonitorActive = false;
        printf("CloseTorque: torque monitor stopped.\n");
        fflush(stdout);
    }
}

static void OnTorque(void *p) {
    if (!p) return;
    const long *values = (const long *)p;
    for (int i = 0; i < 8; i++) g_torqueRaw[i] = values[i];
    InterlockedIncrement(&g_torqueUpdates);
}

// v39 position-error monitor (ShowPositErr): per-axis
// following error, DISPLAY ONLY in v39. The payload is
// assumed to be a long[8] array by the same DLL convention
// as ShowTorque/GetCurrentPosition; Stack2's wire-level
// decode puts position error in counts at IN offset
// 22 + 5*axis, which is consistent with a counts payload
// here, but the callback layout itself is undocumented -
// values are printed RAW and no detector uses them until
// hardware confirms what they are.
static volatile long g_positErrRaw[8] = {0, 0, 0, 0, 0, 0, 0, 0};
static volatile LONG g_positErrUpdates = 0;
static CloseTorqueFn g_closePositErrFn = NULL;
static bool g_positErrMonitorActive = false;

static void OnPositErr(void *p) {
    if (!p) return;
    const long *values = (const long *)p;
    for (int i = 0; i < 8; i++) g_positErrRaw[i] = values[i];
    InterlockedIncrement(&g_positErrUpdates);
}

// v40 home-switch monitor (ShowHomeSwitches): DISPLAY ONLY,
// used by the HOMESW diagnostic command. Payload assumed
// long[8] by the same DLL convention as the other monitors;
// Intelitek's own homing procedure checks these switches in
// the Scorbase Movement Information view - HOMESW is the
// bridge-side equivalent for triaging errors 561/563.
static volatile long g_homeSwRaw[8] = {0, 0, 0, 0, 0, 0, 0, 0};
static volatile LONG g_homeSwUpdates = 0;

static void OnHomeSwitches(void *p) {
    if (!p) return;
    const long *values = (const long *)p;
    for (int i = 0; i < 8; i++) g_homeSwRaw[i] = values[i];
    InterlockedIncrement(&g_homeSwUpdates);
}

// Stop the position-error monitor if BridgeArmLoop started
// it. Called by main() after BridgeArmLoop returns.
static void StopPositErrMonitor() {
    if (g_positErrMonitorActive && g_closePositErrFn) {
        g_closePositErrFn();
        g_positErrMonitorActive = false;
        printf("ClosePositErr: position-error monitor "
               "stopped.\n");
        fflush(stdout);
    }
}

// v39: documented motion query (GetMotionStatus). Resolved
// in BridgeArmLoop; -1 = unknown (export missing or the
// call faulted), 0 = not moving, 1 = moving. Advisory only:
// StreamWait uses it as an extra settle witness with a
// hard cap, never as the sole settle evidence.
static GetMotionStatusFn g_motionStatusFn = NULL;
static int MotionReported() {
    if (!g_motionStatusFn) return -1;
    int r = g_motionStatusFn((int)'A');
    return r ? 1 : 0;
}
static DWORD g_startTick = 0;

static void OnInitEnd(void *p) {
    printf("[%.2fs] CALLBACK fnInitEnd fired, pointer=%p\n",
           (GetTickCount() - g_startTick) / 1000.0, p);
    fflush(stdout);
    InterlockedExchange(&g_initEnd, 1);
}

static void OnError(void *p) {
    printf("[%.2fs] CALLBACK fnErrMessage fired, pointer=%p\n",
           (GetTickCount() - g_startTick) / 1000.0, p);
    InterlockedExchange(&g_lastErrorCode, -1);
    if (p) {
        int code = 0;
        memcpy(&code, p, sizeof(code));
        InterlockedExchange(&g_lastErrorCode, (LONG)code);
        printf("  error code int32[0] = %d\n", code);
        const char *msg = (const char *)p + 16;
        // Print up to 64 chars, stop at NUL, printable only.
        char buf[65];
        int n = 0;
        for (; n < 64 && msg[n]; n++)
            buf[n] = (msg[n] >= 32 && msg[n] < 127) ? msg[n] : '.';
        buf[n] = 0;
        printf("  message at offset 16: '%s'\n", buf);
    }
    fflush(stdout);
    InterlockedExchange(&g_error, 1);
    InterlockedIncrement(&g_errorCount);
}

// Home progress callback. Argument semantics unverified: the
// reference gives milestone values (0xff started, 1-8 axis,
// 0x40 ended) but not whether they arrive as the pointer value
// itself or inside a struct. Print both readings safely: a
// small pointer value is treated as the milestone directly;
// otherwise the first 4 bytes are read as int / first byte.
static void OnHome(void *p) {
    unsigned int milestone = 0xFFFFFFFFu;
    int firstInt = 0;
    unsigned int firstByte = 0;
    if ((uintptr_t)p < 0x10000) {
        milestone = (unsigned int)(uintptr_t)p;
        firstInt = (int)milestone;
        firstByte = milestone & 0xFF;
    } else if (p) {
        memcpy(&firstInt, p, sizeof(firstInt));
        firstByte = ((const unsigned char *)p)[0];
        milestone = firstByte;
    }
    printf("[%.2fs] CALLBACK Home fired, pointer=%p "
           "firstInt=%d (0x%X) firstByte=0x%02X milestone=0x%X\n",
           (GetTickCount() - g_startTick) / 1000.0, p,
           firstInt, (unsigned int)firstInt, firstByte, milestone);
    fflush(stdout);
    InterlockedExchange(&g_homeMilestone, (LONG)milestone);
    if (milestone == 0x40 || firstInt == 0x40)
        InterlockedExchange(&g_homeEnded, 1);
}

static void PrintReadOnlyStatus(HMODULE dll) {
    printf("\nRead-only status after Initialization:\n");

    GetVersionFn getVersion = (GetVersionFn)GetProcAddress(
        dll, "?GetVersion@@YAHPAK@Z");
    if (getVersion) {
        unsigned long version = 0;
        int r = getVersion(&version);
        printf("  GetVersion: return=%d value=%lu (0x%08lX)\n",
               r, version, version);
    } else {
        printf("  GetVersion: export NOT FOUND\n");
    }

    GetUSBDeviceNumberFn getUsb = (GetUSBDeviceNumberFn)GetProcAddress(
        dll, "?GetUSBDeviceNumber@@YAHPAH@Z");
    if (getUsb) {
        int deviceNumber = -999;
        int r = getUsb(&deviceNumber);
        printf("  GetUSBDeviceNumber: return=%d value=%d\n",
               r, deviceNumber);
    } else {
        printf("  GetUSBDeviceNumber: export NOT FOUND\n");
    }

    IntNoArgFn isOnLineOk = (IntNoArgFn)GetProcAddress(
        dll, "?IsOnLineOk@@YAHXZ");
    if (isOnLineOk) {
        printf("  IsOnLineOk: return=%d\n", isOnLineOk());
    } else {
        printf("  IsOnLineOk: export NOT FOUND\n");
    }

    IntNoArgFn isEmergency = (IntNoArgFn)GetProcAddress(
        dll, "?IsEmergency@@YAHXZ");
    if (isEmergency) {
        printf("  IsEmergency: return=%d\n", isEmergency());
    } else {
        printf("  IsEmergency: export NOT FOUND\n");
    }

    GetModeFn getMode = (GetModeFn)GetProcAddress(
        dll, "?GetMode@@YAFXZ");
    if (getMode) {
        printf("  GetMode: return=%d\n", (int)getMode());
    } else {
        printf("  GetMode: export NOT FOUND\n");
    }

    GetCurrentPositionFn getPos = (GetCurrentPositionFn)GetProcAddress(
        dll, "?GetCurrentPosition@@YAHPAY07J00@Z");
    if (getPos) {
        long a[8], b[8], c[8];
        for (int i = 0; i < 8; i++) a[i] = b[i] = c[i] = -999999;
        int r = getPos(&a, &b, &c);
        printf("  GetCurrentPosition: return=%d\n", r);
        const char *names[3] = {"array1", "array2", "array3"};
        long *arrays[3] = {a, b, c};
        for (int k = 0; k < 3; k++) {
            printf("    %s = [", names[k]);
            for (int i = 0; i < 8; i++)
                printf("%s%ld", i ? ", " : "", arrays[k][i]);
            printf("]\n");
        }
    } else {
        printf("  GetCurrentPosition: export NOT FOUND\n");
    }
    fflush(stdout);
}

// Position only (array3 = XYZ pitch roll, micrometres /
// thousandths of a degree), for after each tour step.
static void PrintPositionArray3(HMODULE dll) {
    GetCurrentPositionFn getPos = (GetCurrentPositionFn)GetProcAddress(
        dll, "?GetCurrentPosition@@YAHPAY07J00@Z");
    if (!getPos) {
        printf("  position: GetCurrentPosition export NOT FOUND\n");
        fflush(stdout);
        return;
    }
    long a[8], b[8], c[8];
    for (int i = 0; i < 8; i++) a[i] = b[i] = c[i] = -999999;
    int r = getPos(&a, &b, &c);
    printf("  position array3 (return=%d) = [", r);
    for (int i = 0; i < 8; i++)
        printf("%s%ld", i ? ", " : "", c[i]);
    printf("]\n");
    fflush(stdout);
}

// v19 live polling. g_getPos resolved once in ArmMove when
// live mode needs it; PrintLiveLine is read-only.
static GetCurrentPositionFn g_getPos = NULL;

static void PrintLiveLine(const char *label) {
    if (!g_getPos) return;
    long a[8], b[8], c[8];
    for (int i = 0; i < 8; i++) a[i] = b[i] = c[i] = -999999;
    int r = g_getPos(&a, &b, &c);
    printf("[%.1fs] LIVE %-12s r=%d J(deg)=%.2f %.2f %.2f %.2f "
           "a2[0]=%ld XYZ(mm)=%.1f %.1f %.1f\n",
           (GetTickCount() - g_startTick) / 1000.0, label, r,
           b[1] / 1000.0, b[2] / 1000.0, b[3] / 1000.0,
           b[4] / 1000.0, b[0],
           c[0] / 1000.0, c[1] / 1000.0, c[2] / 1000.0);
    fflush(stdout);
}

// Pump messages for `milliseconds`, printing a LIVE line
// every `intervalMs` (first line immediately).
static void LivePumpFor(DWORD milliseconds, DWORD intervalMs,
                        const char *label) {
    DWORD deadline = GetTickCount() + milliseconds;
    DWORD nextLive = GetTickCount();
    while (GetTickCount() < deadline) {
        MSG msg;
        while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
        if (GetTickCount() >= nextLive) {
            PrintLiveLine(label);
            nextLive = GetTickCount() + intervalMs;
        }
        Sleep(10);
    }
    PrintLiveLine(label);
}

static void PumpMessagesFor(DWORD milliseconds) {
    DWORD deadline = GetTickCount() + milliseconds;
    while (GetTickCount() < deadline) {
        MSG msg;
        while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
        Sleep(10);
    }
}

// One gripper call + 3s pumping. Returns false if the export is
// missing or the error callback fired during the phase.
static bool GripperPhase(HMODULE dll, const char *label,
                         const char *mangled) {
    GripperFn fn = (GripperFn)GetProcAddress(dll, mangled);
    if (!fn) {
        printf("%s: export NOT FOUND (%s)\n", label, mangled);
        fflush(stdout);
        return false;
    }
    LONG errorsBefore = g_errorCount;
    printf("Calling %s() ...\n", label);
    fflush(stdout);
    int r = fn();
    printf("%s: return=%d (raw, meaning unverified)\n", label, r);
    fflush(stdout);
    PumpMessagesFor(3000);
    if (g_errorCount != errorsBefore) {
        printf("%s: fnErrMessage fired during this phase "
               "(see above).\n", label);
        fflush(stdout);
        return false;
    }
    printf("%s: 3s wait done, no error callback.\n", label);
    fflush(stdout);
    return true;
}

static void Countdown(int seconds, const char *what) {
    for (int i = seconds; i > 0; i--) {
        printf("%s in %d second(s)... Ctrl+C NOW to abort. "
               "Hand near the red stop.\n", what, i);
        fflush(stdout);
        PumpMessagesFor(1000);
    }
}

// v17 arm move / v18 tour: Home first (tolerating only gripper
// error 561), then +20mm Z (arm) or 4 relative moves ending
// back near home (tour). Returns true only if every MoveLinear
// was called and no error callback fired through the pump
// after each move.
static bool ArmMove(HMODULE dll, bool tour, bool live) {
    // Resolve ALL exports first; abort with no motion if any missing.
    HomeFn home = (HomeFn)GetProcAddress(
        dll, "?Home@@YAHEP6AXPAX@Z@Z");
    ControlFn control = (ControlFn)GetProcAddress(
        dll, "?Control@@YAHEH@Z");
    SpeedFn speed = (SpeedFn)GetProcAddress(dll, "?Speed@@YAHEJ@Z");
    DefineVectorFn defineVector = (DefineVectorFn)GetProcAddress(
        dll, "?DefineVector@@YAHEPADF@Z");
    TeachFn teach = (TeachFn)GetProcAddress(
        dll, "?Teach@@YAHPADFPAJFJ@Z");
    MoveLinearFn moveLinear = (MoveLinearFn)GetProcAddress(
        dll, "?MoveLinear@@YAHPADF0F@Z");
    g_getPos = (GetCurrentPositionFn)GetProcAddress(
        dll, "?GetCurrentPosition@@YAHPAY07J00@Z");
    printf("\nArm exports resolved before any motion:\n");
    printf("  Home:         %s\n", home ? "found" : "NOT FOUND");
    printf("  Control:      %s\n", control ? "found" : "NOT FOUND");
    printf("  Speed:        %s\n", speed ? "found" : "NOT FOUND");
    printf("  DefineVector: %s\n", defineVector ? "found" : "NOT FOUND");
    printf("  Teach:        %s\n", teach ? "found" : "NOT FOUND");
    printf("  MoveLinear:   %s\n", moveLinear ? "found" : "NOT FOUND");
    printf("  GetPosition:  %s\n", g_getPos ? "found" : "NOT FOUND");
    fflush(stdout);
    if (!home || !control || !speed || !defineVector || !teach ||
        !moveLinear || (live && !g_getPos)) {
        printf("ABORT: an arm export is missing. No motion called.\n");
        fflush(stdout);
        return false;
    }

    LONG errorsBefore = g_errorCount;
    Countdown(5, (tour || live) ? "Tour setup (Control/Speed/Home, all axes home)"
                      : "Arm setup (Control/Speed/Home, all axes home)");
    if (g_errorCount != errorsBefore) {
        printf("ABORT: error callback fired during countdown. "
               "No motion called.\n");
        fflush(stdout);
        return false;
    }

    char vectorName[] = "V1";
    int rControl=0, rSpeed=0, rDefine=0, rTeach=0;
    long coords[5] = {0, 0, 20000, 0, 0}; // +20mm Z, micrometres
    // Run setup steps one by one, checking the error callback
    // (with a short pump to let it arrive) after each.
    printf("Calling Control('A', 1) ...\n"); fflush(stdout);
    rControl = control((unsigned char)'A', 1);
    printf("Control('A',1): return=%d (raw)\n", rControl); fflush(stdout);
    PumpMessagesFor(500);
    if (g_errorCount != errorsBefore) goto abortBeforeMove;

    printf("Calling Speed('A', 10) ...\n"); fflush(stdout);
    rSpeed = speed((unsigned char)'A', 10L);
    printf("Speed('A',10): return=%d (raw)\n", rSpeed); fflush(stdout);
    PumpMessagesFor(500);
    if (g_errorCount != errorsBefore) goto abortBeforeMove;

    // Home all axes. Homing is real motion; user approved, area
    // clear, hand on ES. Wait up to 240s for the 0x40 ended
    // milestone. v17: error 561 (Axis 7 gripper homing timeout,
    // seen in Scorbase 25 Dec and v16 26 Dec with arm axes homed
    // fine) is tolerated and homing continues to the small move;
    // any other error code, or a timeout with no error, aborts
    // before MoveLinear. Status printed either way.
    printf("Calling Home('&', callback) ... all axes will home. "
           "Hand near the red stop.\n");
    fflush(stdout);
    InterlockedExchange(&g_homeEnded, 0);
    InterlockedExchange(&g_homeMilestone, -1);
    {
        int rHome = home((unsigned char)'&', &OnHome);
        printf("Home('&'): return=%d (raw)\n", rHome);
        fflush(stdout);
        DWORD homeDeadline = GetTickCount() + 240000;
        DWORD nextLive = GetTickCount();
        while (!g_homeEnded && g_errorCount == errorsBefore &&
               GetTickCount() < homeDeadline) {
            MSG msg;
            while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
                TranslateMessage(&msg);
                DispatchMessageA(&msg);
            }
            if (live && GetTickCount() >= nextLive) {
                PrintLiveLine("HOMING");
                nextLive = GetTickCount() + 500;
            }
            Sleep(10);
        }
        if (live) PrintLiveLine("HOMING-END");
        printf("Home wait done: ended=%ld lastMilestone=0x%lX "
               "errors=%ld (before=%ld)\n",
               (long)g_homeEnded, (unsigned long)g_homeMilestone,
               (long)g_errorCount, (long)errorsBefore);
        fflush(stdout);
    }
    printf("\nStatus after homing:\n");
    PrintReadOnlyStatus(dll);
    if (g_errorCount != errorsBefore && g_lastErrorCode == 561) {
        printf("WARNING: 561 gripper homing timeout tolerated, "
               "proceeding to %s. (Arm axes homed; same "
               "561 in Scorbase, gripper open/close works.)\n",
               (tour || live) ? "tour moves" : "small move");
        fflush(stdout);
        // Reset the baseline so only NEW errors after homing abort.
        errorsBefore = g_errorCount;
    } else if (g_errorCount != errorsBefore) {
        printf("ABORT before MoveLinear: error callback fired "
               "during homing, last error code=%ld (only 561 is "
               "tolerated; see above).\n", (long)g_lastErrorCode);
        fflush(stdout);
        return false;
    } else if (!g_homeEnded) {
        printf("ABORT before MoveLinear: no Home-ended (0x40) "
               "milestone within 240s.\n");
        fflush(stdout);
        return false;
    } else {
        printf("Homing ended cleanly. Continuing to %s.\n",
               (tour || live) ? "tour moves" : "+20mm Z point");
        fflush(stdout);
    }

    if (tour || live) {
        // v18 tour / v19 live: 4 relative moves, back near home at the end.
        struct TourStep { const char *label; long coords[5]; };
        const TourStep steps[4] = {
            {"STEP 1/4 UP +20mm Z",    {0, 0, 20000, 0, 0}},
            {"STEP 2/4 SIDE +30mm Y",  {0, 30000, 0, 0, 0}},
            {"STEP 3/4 DOWN -20mm Z",  {0, 0, -20000, 0, 0}},
            {"STEP 4/4 BACK -30mm Y",  {0, -30000, 0, 0, 0}},
        };
        for (int s = 0; s < 4; s++) {
            long stepCoords[5];
            for (int i = 0; i < 5; i++) stepCoords[i] = steps[s].coords[i];
            printf("\n%s\n", steps[s].label);
            fflush(stdout);

            printf("Calling DefineVector('A', \"V1\", 1) ...\n");
            fflush(stdout);
            rDefine = defineVector((unsigned char)'A', vectorName,
                                   (short)1);
            printf("DefineVector('A',\"V1\",1): return=%d (raw)\n",
                   rDefine);
            fflush(stdout);
            PumpMessagesFor(500);
            if (g_errorCount != errorsBefore) goto abortBeforeMove;

            printf("Calling Teach(\"V1\", 1, {%ld,%ld,%ld,%ld,%ld}, "
                   "5, -32767) [REL_XYZ_CRNT] ...\n",
                   stepCoords[0], stepCoords[1], stepCoords[2],
                   stepCoords[3], stepCoords[4]);
            fflush(stdout);
            rTeach = teach(vectorName, (short)1, stepCoords, (short)5,
                           -32767L);
            printf("Teach(\"V1\",1,coords,5,-32767): return=%d (raw)\n",
                   rTeach);
            fflush(stdout);
            PumpMessagesFor(500);
            if (g_errorCount != errorsBefore) goto abortBeforeMove;

            if (s == 0) {
                Countdown(3, "Tour STEP 1/4 MoveLinear at 10% speed");
                if (g_errorCount != errorsBefore) goto abortBeforeMove;
            }

            printf("Calling MoveLinear(\"V1\", 1, NULL, 0) ...\n");
            fflush(stdout);
            {
                int rMove = moveLinear(vectorName, (short)1, NULL,
                                       (short)0);
                printf("MoveLinear(\"V1\",1,NULL,0): return=%d (raw)\n",
                       rMove);
                fflush(stdout);
            }
            if (live) {
                char liveLabel[16];
                snprintf(liveLabel, sizeof(liveLabel),
                         "STEP%d/4", s + 1);
                LivePumpFor(8000, 100, liveLabel);
            } else {
                PumpMessagesFor(8000);
            }
            if (g_errorCount != errorsBefore) {
                printf("ABORT tour at %s: fnErrMessage fired "
                       "during/after MoveLinear, last error "
                       "code=%ld (see above).\n",
                       steps[s].label, (long)g_lastErrorCode);
                fflush(stdout);
                PrintPositionArray3(dll);
                return false;
            }
            printf("%s done: 8s %s, no error callback.\n",
                   steps[s].label,
                   live ? "live poll" : "pump");
            PrintPositionArray3(dll);
            if (s < 3) PumpMessagesFor(1000); // 1s pause
        }
        printf("\n%s COMPLETE: 4/4 steps, back near home.\n",
               live ? "LIVE TOUR" : "TOUR");
        fflush(stdout);
        return true;
    }

    printf("Calling DefineVector('A', \"V1\", 1) ...\n"); fflush(stdout);
    rDefine = defineVector((unsigned char)'A', vectorName, (short)1);
    printf("DefineVector('A',\"V1\",1): return=%d (raw)\n", rDefine);
    fflush(stdout);
    PumpMessagesFor(500);
    if (g_errorCount != errorsBefore) goto abortBeforeMove;

    printf("Calling Teach(\"V1\", 1, {0,0,20000,0,0}, 5, -32767) "
           "[REL_XYZ_CRNT, +20mm Z] ...\n");
    fflush(stdout);
    rTeach = teach(vectorName, (short)1, coords, (short)5, -32767L);
    printf("Teach(\"V1\",1,coords,5,-32767): return=%d (raw)\n", rTeach);
    fflush(stdout);
    PumpMessagesFor(500);
    if (g_errorCount != errorsBefore) goto abortBeforeMove;

    Countdown(3, "MoveLinear +20mm Z at 10% speed");
    if (g_errorCount != errorsBefore) goto abortBeforeMove;

    printf("Calling MoveLinear(\"V1\", 1, NULL, 0) ...\n");
    fflush(stdout);
    {
        int rMove = moveLinear(vectorName, (short)1, NULL, (short)0);
        printf("MoveLinear(\"V1\",1,NULL,0): return=%d (raw)\n", rMove);
        fflush(stdout);
    }
    PumpMessagesFor(10000);
    if (g_errorCount != errorsBefore) {
        printf("fnErrMessage fired during/after MoveLinear, "
               "last error code=%ld (see above).\n",
               (long)g_lastErrorCode);
        fflush(stdout);
        return false;
    }
    printf("MoveLinear phase done: 10s pump, no error callback.\n");
    fflush(stdout);
    return true;

abortBeforeMove:
    printf("ABORT before MoveLinear: error callback fired during "
           "setup (see above). Arm was NOT asked to move.\n");
    fflush(stdout);
    return false;
}

// v24 gripper command helper (bridge + bridge-arm).
// Pumps 3s after the call. Error 911 'Motion in progress'
// (seen on hardware v23 when OPEN followed CLOSE too soon)
// never aborts: wait 2s, retry the same command once, and
// warn only if 911 fires again. Returns the last error code
// seen during the command (0 = none, 911/561 = tolerated
// warnings, anything else = caller decides; bridge-arm
// aborts on it).
static LONG RunGripperCommand(GripperFn fn, const char *cmd,
                              bool isOpen) {
    for (int attempt = 1; attempt <= 2; attempt++) {
        LONG before = g_errorCount;
        printf("Calling %s()%s ...\n",
               isOpen ? "OpenGripper" : "CloseGripper",
               attempt == 2 ? " (911 retry)" : "");
        fflush(stdout);
        int r = fn();
        printf("%s return=%d (raw)%s\n", cmd, r,
               attempt == 2 ? " (911 retry)" : "");
        fflush(stdout);
        PumpMessagesFor(3000);
        if (g_errorCount == before) {
            printf("%s done, no error callback.\n", cmd);
            fflush(stdout);
            return 0;
        }
        LONG code = g_lastErrorCode;
        if (code == 911 && attempt == 1) {
            printf("WARNING: 911 'Motion in progress' after %s; "
                   "waiting 2s and retrying once. Session "
                   "continues.\n", cmd);
            fflush(stdout);
            PumpMessagesFor(2000);
            continue;
        }
        if (code == 911) {
            printf("WARNING: 911 'Motion in progress' again "
                   "after %s retry; tolerated, session "
                   "continues.\n", cmd);
            fflush(stdout);
            return 911;
        }
        return code;
    }
    return 911; // unreachable, keeps compiler quiet
}

// v39 gripper width read-back (GetJaw). Read-only. Prints
// one JAW line: whole percent + mm as the DLL reports them
// (Stack2's byte-matched decode: percent is the truncated
// whole percent, mm the rounded metric width). Returns
// false if the export is missing or the call failed.
static bool PrintJaw(GetJawFn getJawFn, const char *context) {
    if (!getJawFn) {
        printf("JAW unavailable (GetJaw export not found) "
               "%s.\n", context);
        fflush(stdout);
        return false;
    }
    short perc = -1, mm = -1;
    int r = getJawFn(&perc, &mm);
    printf("JAW perc=%d mm=%d (GetJaw return=%d) %s\n",
           (int)perc, (int)mm, r, context);
    fflush(stdout);
    return r != 0;
}

// v21 bridge: gripper-only stdin command loop. Prints READY
// once exports resolve, then one command per line. Every
// reply is flushed so the Python parent sees it immediately
// through the pipe. Returns false only if an export is
// missing (no READY, no motion); QUIT/EOF return true and
// main calls CloseUSBC.
static bool BridgeLoop(HMODULE dll) {
    GripperFn openGripper = (GripperFn)GetProcAddress(
        dll, "?OpenGripper@@YAHXZ");
    GripperFn closeGripper = (GripperFn)GetProcAddress(
        dll, "?CloseGripper@@YAHXZ");
    GetCurrentPositionFn getPos = (GetCurrentPositionFn)GetProcAddress(
        dll, "?GetCurrentPosition@@YAHPAY07J00@Z");
    printf("Bridge exports: OpenGripper=%s CloseGripper=%s "
           "GetCurrentPosition=%s\n",
           openGripper ? "found" : "NOT FOUND",
           closeGripper ? "found" : "NOT FOUND",
           getPos ? "found" : "NOT FOUND");
    fflush(stdout);
    if (!openGripper || !closeGripper || !getPos) {
        printf("ERROR bridge export missing. No motion called.\n");
        fflush(stdout);
        return false;
    }

    printf("READY\n");
    fflush(stdout);

    char line[256];
    while (fgets(line, sizeof(line), stdin)) {
        // Trim whitespace and upper-case, so "open\r\n" works.
        char cmd[256];
        int n = 0;
        for (int i = 0; line[i] && n < 255; i++) {
            unsigned char ch = (unsigned char)line[i];
            if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n')
                continue;
            cmd[n++] = (char)toupper(ch);
        }
        cmd[n] = 0;
        if (n == 0) continue;

        if (strcmp(cmd, "QUIT") == 0) {
            printf("BYE\n");
            fflush(stdout);
            return true;
        } else if (strcmp(cmd, "STATUS") == 0) {
            PrintPositionArray3(dll);
        } else if (strcmp(cmd, "OPEN") == 0 ||
                   strcmp(cmd, "CLOSE") == 0) {
            bool isOpen = (strcmp(cmd, "OPEN") == 0);
            LONG code = RunGripperCommand(
                isOpen ? openGripper : closeGripper, cmd, isOpen);
            if (code != 0 && code != 911) {
                printf("ERROR code=%ld after %s (see above).\n",
                       (long)code, cmd);
                fflush(stdout);
            }
        } else {
            printf("UNKNOWN COMMAND: %s (use OPEN/CLOSE/STATUS/QUIT)\n",
                   cmd);
            fflush(stdout);
        }
    }
    printf("Bridge stdin closed (EOF). Exiting.\n");
    fflush(stdout);
    return true;
}

// v35 STREAM WAIT. One cooperative 10 Hz encoder stream
// drives everything while a move runs: [live] lines, velocity
// estimation, prediction, the collision watch and the
// settle / pass-through decision. (A reader thread was
// rejected: one DLL connection, message-pump callbacks -
// see docs/v35-research.md (e).)
//
// mode SETTLE (passUm == 0): v33 semantics - done only when
// the position is stable (unchanged within 300um/300mdeg
// for 3 consecutive polls) AND within 3000um/2000mdeg of
// the target. Mode PASS (passUm > 0): done as soon as the
// arm comes within passUm of the target (via point of a
// PATH); *closestOut receives the closest approach in um.
// v37 PASS additions: done also when the distance stops
// decreasing (2 consecutive polls rising, after a real
// approach of >=500um) with closest <= 5000um - the next
// segment starts while the arm is still moving, so the
// corner blends instead of stopping. If the closest
// approach ends up worse than 5000um (rising distance, a
// stable stop, or the timeout), the wait fails with a
// PATH OVERSHOOT line and *overshootOut set (when given):
// the point was missed by too much to draw through.
//
// Collision watch (any trip -> Stop + COLLISION + false):
// torque spike vs the stationary baseline (3 consecutive
// samples), following-error growth (>5mm over 2s while
// >30mm away, after 3s grace), stall (no motion >4s while
// >10mm away, after 3s grace), error 201 after motion was
// observed. Prediction: [predict] at most 1/s (ETA, speed,
// following error, trend) and a one-shot OVERSHOOT RISK
// warning when descending fast toward a lower target.
static bool StreamWait(GetCurrentPositionFn getPos,
                       const long target[5],
                       DWORD timeoutMs,
                       const char *label,
                       long passUm,
                       long *closestOut,
                       bool *overshootOut) {
    const long kStableUm = 300;
    const long kStableMdeg = 300;
    const long kTargetUm = 3000;
    const long kTargetMdeg = 2000;
    // v37: worst acceptable closest approach to a via point
    const long kOvershootUm = 5000;
    if (overshootOut) *overshootOut = false;
    DWORD startTick = GetTickCount();
    LONG errorsAtStart = g_errorCount;
    long first[5] = {0, 0, 0, 0, 0};
    long prev[5] = {0, 0, 0, 0, 0};
    bool havePrev = false;
    bool engaged = false;
    int stablePolls = 0;
    long closest = -1;
    // velocity (mm/s): v38 alpha-beta estimator (steady-state
    // Kalman, alpha 0.6 / beta 0.15 - replaces the v33-v37 EMA
    // alpha 0.4; see hand/smart.py AlphaBetaEstimator) and a
    // decel estimate. estPos is the filtered position state.
    double vel[3] = {0, 0, 0};
    double estPos[3] = {0, 0, 0};
    bool haveEst = false;
    DWORD prevVelTick = 0;
    double prevSpeed = 0.0;
    double decelEst = 50.0;      // mm/s^2, conservative start
    bool overshootWarned = false;
    DWORD lastPredictTick = 0;
    // follow-error history: dist samples (um) at 100ms
    long histDist[64];
    DWORD histTick[64];
    int histN = 0;
    long lastPosForStall[5] = {0, 0, 0, 0, 0};
    DWORD lastMoveTick = startTick;
    bool haveStallPos = false;
    int torqueSpikeRun = 0;
    // v43: settle minimum wait + torque regime. The first
    // poll's distance-to-target sets both: minWaitMs =
    // 1.5s + distance/(150mm/s), capped at 10s (no settle
    // verdict of either kind before it - see the header);
    // travelRegime (long move at session speed > 30%)
    // raises the torque trip bar (see the torque block).
    double startDistUm = -1.0;
    DWORD minWaitMs = 1500;
    bool travelRegime = false;
    bool regimePrinted = false;
    // v39: GetMotionStatus settle witness - how long MS has
    // continuously reported "moving" while the encoders
    // already look settled at the target (0 = not holding).
    DWORD msHoldSince = 0;
    // v37 pass-through: distance trend tracking (um)
    double firstDistUm = -1.0;
    double prevDistUm = -1.0;
    int risingPolls = 0;
    while (true) {
        long a[8], b[8], c[8];
        for (int i = 0; i < 8; i++) a[i] = b[i] = c[i] = -999999;
        getPos(&a, &b, &c);
        DWORD now = GetTickCount();
        double elapsedS = (now - startTick) / 1000.0;
        char tq[192];
        if (g_torqueUpdates > 0) {
            snprintf(tq, sizeof(tq),
                     " TQ=%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld(raw)",
                     (long)g_torqueRaw[0], (long)g_torqueRaw[1],
                     (long)g_torqueRaw[2], (long)g_torqueRaw[3],
                     (long)g_torqueRaw[4], (long)g_torqueRaw[5],
                     (long)g_torqueRaw[6], (long)g_torqueRaw[7]);
        } else {
            snprintf(tq, sizeof(tq), " TQ=n/a");
        }
        // v39: joints are array2[0..4] (the v34-v38 line
        // printed array2[1..4] labelled J1..J4 - off by one;
        // Python never parsed them, so only the human-facing
        // labels were wrong). MS = GetMotionStatus advisory,
        // PE = ShowPositErr raw following error (counts,
        // assumed layout - display only).
        int msNow = MotionReported();
        char msBuf[8];
        if (msNow < 0) snprintf(msBuf, sizeof(msBuf), "n/a");
        else snprintf(msBuf, sizeof(msBuf), "%d", msNow);
        char pe[128];
        if (g_positErrUpdates > 0) {
            snprintf(pe, sizeof(pe),
                     " PE=%ld,%ld,%ld,%ld,%ld(raw)",
                     (long)g_positErrRaw[0],
                     (long)g_positErrRaw[1],
                     (long)g_positErrRaw[2],
                     (long)g_positErrRaw[3],
                     (long)g_positErrRaw[4]);
        } else {
            snprintf(pe, sizeof(pe), " PE=n/a");
        }
        printf("[live] X=%.1f Y=%.1f Z=%.1f Pitch=%.2f "
               "J1=%.2f J2=%.2f J3=%.2f J4=%.2f J5=%.2f "
               "MS=%s%s%s\n",
               c[0] / 1000.0, c[1] / 1000.0, c[2] / 1000.0,
               c[3] / 1000.0,
               b[0] / 1000.0, b[1] / 1000.0, b[2] / 1000.0,
               b[3] / 1000.0, b[4] / 1000.0, msBuf, pe, tq);
        fflush(stdout);

        // distance to target (XYZ, um) and closest approach
        long ddx = c[0] - target[0];
        long ddy = c[1] - target[1];
        long ddz = c[2] - target[2];
        double distUm = sqrt((double)ddx * ddx +
                             (double)ddy * ddy +
                             (double)ddz * ddz);
        if (closest < 0 || (long)distUm < closest)
            closest = (long)distUm;
        if (closestOut) *closestOut = closest;
        // v43: first poll fixes the wait's distance scale.
        if (startDistUm < 0.0) {
            startDistUm = distUm;
            double mw = 1500.0 + distUm / 150.0;
            if (mw > 10000.0) mw = 10000.0;
            minWaitMs = (DWORD)mw;
            travelRegime = (distUm > 30000.0 &&
                            g_speedPct > 30);
        }
        if (!regimePrinted && passUm == 0) {
            regimePrinted = true;
            printf("[guard] %s: settle min-wait %.1fs "
                   "(move %.1fmm); torque watch in %s "
                   "regime.\n",
                   label, minWaitMs / 1000.0,
                   startDistUm / 1000.0,
                   travelRegime ? "TRAVEL (trip needs "
                   "S > 3x threshold x5 samples)"
                                : "CONTACT (v42 rule)");
            fflush(stdout);
        }
        // v37: track the distance trend for the pass-through
        // "stops decreasing" trigger (50um hysteresis so
        // encoder noise does not count as rising).
        if (firstDistUm < 0.0) firstDistUm = distUm;
        if (prevDistUm >= 0.0) {
            if (distUm > prevDistUm + 50.0) risingPolls++;
            else if (distUm < prevDistUm - 50.0) risingPolls = 0;
        }
        prevDistUm = distUm;

        // velocity update: v38 alpha-beta filter per axis.
        // Predict est + vel*dt, correct with the residual:
        // est += 0.6*r, vel += (0.15/dt)*r. Lower lag than
        // the old EMA at comparable noise (standards SS3).
        if (!haveEst) {
            for (int i = 0; i < 3; i++) estPos[i] = c[i] / 1000.0;
            haveEst = true;
            prevVelTick = now;
        } else {
            double dt = (now - prevVelTick) / 1000.0;
            if (dt < 0.05) dt = 0.05;
            if (dt > 0.30) dt = 0.30;
            prevVelTick = now;
            for (int i = 0; i < 3; i++) {
                double meas = c[i] / 1000.0;
                double predicted = estPos[i] + vel[i] * dt;
                double residual = meas - predicted;
                estPos[i] = predicted + 0.6 * residual;
                vel[i] = vel[i] + (0.15 / dt) * residual;
            }
        }
        if (havePrev) {
            double dt = 0.1; // nominal poll period (decel est)
            double speed = sqrt(vel[0] * vel[0] +
                                vel[1] * vel[1] +
                                vel[2] * vel[2]);
            if (prevSpeed > speed + 1.0) {
                double dec = (prevSpeed - speed) / dt;
                if (dec > 5.0 && dec < 2000.0)
                    decelEst = 0.5 * dec + 0.5 * decelEst;
            }
            prevSpeed = speed;
            // prediction, at most once per second
            if (now - lastPredictTick >= 1000) {
                lastPredictTick = now;
                const char *trend = "steady";
                if (histN > 10) {
                    long old = histDist[0];
                    if ((long)distUm < old - 1000) trend = "closing";
                    else if ((long)distUm > old + 1000) trend = "opening";
                }
                if (speed > 1.0) {
                    printf("[predict] %s target-in %.1fs "
                           "speed %.0fmm/s follow %.1fmm "
                           "trend %s\n",
                           label, distUm / 1000.0 / speed,
                           speed, distUm / 1000.0, trend);
                } else {
                    printf("[predict] %s speed %.0fmm/s "
                           "follow %.1fmm trend %s\n",
                           label, speed, distUm / 1000.0, trend);
                }
                fflush(stdout);
            }
            // overshoot risk while descending to a lower target
            if (!overshootWarned && vel[2] < -5.0 &&
                c[2] > target[2]) {
                double gapMm = (c[2] - target[2]) / 1000.0;
                double stopMm = (vel[2] * vel[2]) /
                                (2.0 * (decelEst / 2.0));
                if (stopMm > gapMm + 2.0) {
                    printf("[predict] OVERSHOOT RISK %s: "
                           "descending at %.0fmm/s, estimated "
                           "stop %.1fmm past the %.1fmm gap "
                           "to target Z.\n",
                           label, -vel[2], stopMm, gapMm);
                    fflush(stdout);
                    overshootWarned = true;
                }
            }
        }

        // ---- collision watch ----
        // error 201 after motion was observed
        if (g_errorCount != errorsAtStart &&
            g_lastErrorCode == 201 && engaged) {
            char detail[128];
            snprintf(detail, sizeof(detail),
                     "at X=%ld Y=%ld Z=%ld (um)", c[0], c[1], c[2]);
            TripCollision("error201", detail);
            return false;
        }
        // torque spike (needs the armed baseline)
        if (g_torqueBaselineValid && g_torqueUpdates > 0) {
            double s = TorqueScalar();
            // v43 regime gating (header note 3): the
            // baseline is captured AT REST, so on long
            // fast travel the in-motion load alone crossed
            // it mid-air on 27 Dec (S=65 vs 50 at Z=420).
            // TRAVEL regime: trip needs S > 3x threshold
            // sustained 5 samples. CONTACT regime (short /
            // slow moves: drawing, touches): v42 rule.
            // Stall / follow / error-201 are never gated.
            double effThreshold = travelRegime
                ? 3.0 * g_torqueThreshold
                : g_torqueThreshold;
            int needRun = travelRegime ? 5 : 3;
            if (s > effThreshold) {
                if (++torqueSpikeRun >= needRun) {
                    char detail[160];
                    snprintf(detail, sizeof(detail),
                             "S=%.0f threshold=%.0f "
                             "(%s regime)",
                             s, effThreshold,
                             travelRegime ? "travel"
                                          : "contact");
                    TripCollision("torque", detail);
                    return false;
                }
            } else {
                torqueSpikeRun = 0;
            }
        }
        // history for follow-error / stall
        if (histN < 64) {
            histDist[histN] = (long)distUm;
            histTick[histN] = now;
            histN++;
        } else {
            for (int i = 1; i < 64; i++) {
                histDist[i - 1] = histDist[i];
                histTick[i - 1] = histTick[i];
            }
            histDist[63] = (long)distUm;
            histTick[63] = now;
        }
        if (!haveStallPos) {
            for (int i = 0; i < 5; i++) lastPosForStall[i] = c[i];
            lastMoveTick = now;
            haveStallPos = true;
        } else {
            long mx = c[0] - lastPosForStall[0];
            long my = c[1] - lastPosForStall[1];
            long mz = c[2] - lastPosForStall[2];
            if (mx * mx + my * my + mz * mz > 300L * 300L) {
                for (int i = 0; i < 5; i++) lastPosForStall[i] = c[i];
                lastMoveTick = now;
            }
        }
        if (elapsedS >= 3.0) {
            // following-error growth over ~2s while far away
            int idx = -1;
            for (int i = histN - 1; i >= 0; i--) {
                if (now - histTick[i] >= 2000) { idx = i; break; }
            }
            if (idx >= 0 && distUm > 30000.0 &&
                (long)distUm - histDist[idx] > 5000) {
                char detail[128];
                snprintf(detail, sizeof(detail),
                         "dist grew %ld -> %ld um over 2s",
                         histDist[idx], (long)distUm);
                TripCollision("follow", detail);
                return false;
            }
            // stall (v43: 4s -> 6s; the worst observed
            // start lag is ~3s at speed 50, so 4s could
            // false-trip a slow-starting move - the 27 Dec
            // genuine freeze is still caught, 2s later)
            if (now - lastMoveTick >= 6000 && distUm > 10000.0) {
                char detail[128];
                snprintf(detail, sizeof(detail),
                         "no motion for %lums at dist %.1fmm",
                         (unsigned long)(now - lastMoveTick),
                         distUm / 1000.0);
                TripCollision("stall", detail);
                return false;
            }
        }

        // ---- pass-through (PATH via point) ----
        if (passUm > 0 && (long)distUm <= passUm) {
            printf("PATH VIA passed within %.1fmm of the "
                   "via point (label %s).\n",
                   distUm / 1000.0, label);
            fflush(stdout);
            for (int i = 0; i < 5; i++) prev[i] = c[i];
            return true;
        }
        // v37: the distance stopped decreasing - the arm is
        // at (or just past) its closest approach to the via
        // point. Start the next segment NOW, while it is
        // still moving, if that closest approach was good
        // enough; if it was worse than 5mm the corner was
        // missed - abort instead of drawing a wrong line.
        if (passUm > 0 && risingPolls >= 2 &&
            firstDistUm - (double)closest >= 500.0) {
            if (closest <= kOvershootUm) {
                printf("PATH VIA passed (closest %.1fmm, "
                       "distance rising) of the via point "
                       "(label %s).\n",
                       closest / 1000.0, label);
                fflush(stdout);
                for (int i = 0; i < 5; i++) prev[i] = c[i];
                return true;
            }
            if (overshootOut) *overshootOut = true;
            printf("PATH OVERSHOOT: closest approach %.1fmm "
                   "to the via point is worse than the "
                   "5.0mm limit (label %s); PATH aborted.\n",
                   closest / 1000.0, label);
            fflush(stdout);
            return false;
        }

        // ---- settle bookkeeping (v33 semantics) ----
        if (!havePrev) {
            for (int i = 0; i < 5; i++) first[i] = c[i];
        }
        if (!engaged) {
            bool nearTarget = true;
            for (int i = 0; i < 5; i++) {
                long tol = (i < 3) ? kTargetUm : kTargetMdeg;
                long d = c[i] - target[i];
                if (d < 0) d = -d;
                if (d > tol) nearTarget = false;
            }
            if (nearTarget) {
                engaged = true;
            } else {
                for (int i = 0; i < 5; i++) {
                    long tol = (i < 3) ? kStableUm : kStableMdeg;
                    long d = c[i] - first[i];
                    if (d < 0) d = -d;
                    if (d > tol) engaged = true;
                }
            }
        }
        bool stable = havePrev && engaged;
        for (int i = 0; i < 5 && stable; i++) {
            long tol = (i < 3) ? kStableUm : kStableMdeg;
            long d = c[i] - prev[i];
            if (d < 0) d = -d;
            if (d > tol) stable = false;
        }
        stablePolls = stable ? stablePolls + 1 : 0;
        // v43: no settle verdict (SETTLED or SETTLE FAIL)
        // before the minimum wait - a slow-starting move
        // must not be judged while it has barely begun
        // (the 00:03 speed-50 false SETTLE FAIL on 28 Dec).
        if (now - startTick < minWaitMs) stablePolls = 0;
        for (int i = 0; i < 5; i++) prev[i] = c[i];
        havePrev = true;

        if (stablePolls >= 3) {
            bool atTarget = true;
            for (int i = 0; i < 5; i++) {
                long tol = (i < 3) ? kTargetUm : kTargetMdeg;
                long d = c[i] - target[i];
                if (d < 0) d = -d;
                if (d > tol) atTarget = false;
            }
            bool msHolding = false;
            if (atTarget) {
                // v39: extra settle witness. If the DLL's
                // own GetMotionStatus still reports motion,
                // wait for it - but never hang on it: its
                // semantics are documented yet unverified on
                // this DLL build, so after 3s of encoder-
                // settled-at-target the encoder evidence
                // wins, with a NOTE line.
                int ms = MotionReported();
                if (ms == 1) {
                    if (msHoldSince == 0) msHoldSince = now;
                    if (now - msHoldSince < 3000) {
                        msHolding = true; // keep polling
                    } else {
                        printf("SETTLE NOTE %s: encoders "
                               "settled at target but "
                               "GetMotionStatus still reports "
                               "motion after 3s; accepting "
                               "the encoder evidence.\n",
                               label);
                        fflush(stdout);
                        printf("SETTLED %s after %.1fs.\n",
                               label,
                               (GetTickCount() - startTick)
                                   / 1000.0);
                        fflush(stdout);
                        return true;
                    }
                } else {
                    msHoldSince = 0;
                    printf("SETTLED %s after %.1fs.\n", label,
                           (GetTickCount() - startTick)
                               / 1000.0);
                    fflush(stdout);
                    return true;
                }
            }
            if (!msHolding && passUm > 0) {
                // a via point the arm stopped NEAR but not
                // within passUm: passed-with-stop only when
                // the miss is within the v37 5mm limit; a
                // bigger miss is an overshoot (abort).
                if ((long)distUm <= kOvershootUm) {
                    printf("PATH VIA stopped %.1fmm short of "
                           "the via point (label %s); "
                           "continuing.\n",
                           distUm / 1000.0, label);
                    fflush(stdout);
                    return true;
                }
                if (overshootOut) *overshootOut = true;
                printf("PATH OVERSHOOT: arm stopped %.1fmm "
                       "from the via point, worse than the "
                       "5.0mm limit (label %s); PATH "
                       "aborted.\n",
                       distUm / 1000.0, label);
                fflush(stdout);
                return false;
            }
            if (!msHolding) {
                printf("SETTLE FAIL %s: arm stopped but NOT "
                       "at target. At X=%ld Y=%ld Z=%ld "
                       "P=%ld R=%ld, target X=%ld Y=%ld "
                       "Z=%ld P=%ld R=%ld (um/mdeg).\n",
                       label, c[0], c[1], c[2], c[3], c[4],
                       target[0], target[1], target[2],
                       target[3], target[4]);
                fflush(stdout);
                return false;
            }
        }
        if (GetTickCount() - startTick >= timeoutMs) {
            if (passUm > 0 && closest > kOvershootUm) {
                // v37: a via point that was never approached
                // within 5mm in the whole wait is a miss,
                // not a settle failure.
                if (overshootOut) *overshootOut = true;
                printf("PATH OVERSHOOT: closest approach "
                       "%.1fmm to the via point in %lus is "
                       "worse than the 5.0mm limit (label "
                       "%s); PATH aborted.\n",
                       closest / 1000.0,
                       (unsigned long)(timeoutMs / 1000), label);
                fflush(stdout);
                return false;
            }
            printf("SETTLE FAIL %s: timeout after %lus with "
                   "no stable stop. At X=%ld Y=%ld Z=%ld "
                   "P=%ld R=%ld, target X=%ld Y=%ld Z=%ld "
                   "P=%ld R=%ld (um/mdeg).\n",
                   label, (unsigned long)(timeoutMs / 1000),
                   c[0], c[1], c[2], c[3], c[4],
                   target[0], target[1], target[2], target[3],
                   target[4]);
            fflush(stdout);
            return false;
        }
        PumpMessagesFor(100); // v35: 10 Hz stream
    }
}

static bool WaitUntilSettled(GetCurrentPositionFn getPos,
                             const long target[5],
                             DWORD timeoutMs,
                             const char *label) {
    return StreamWait(getPos, target, timeoutMs, label, 0,
                      NULL, NULL);
}

// Read the current array3 position (first 5 values: XYZ in
// um, pitch/roll in mdeg) into out[5]. Used to compute the
// target of a relative move before it is started.
static void ReadPosition5(GetCurrentPositionFn getPos,
                          long out[5]) {
    long a[8], b[8], c[8];
    for (int i = 0; i < 8; i++) a[i] = b[i] = c[i] = -999999;
    getPos(&a, &b, &c);
    for (int i = 0; i < 5; i++) out[i] = c[i];
}

// ----------------------------------------------------------------
// v42: strict parsing + the ONE mandatory motion gate.
//
// StrictLong: a token is an integer only if it is an optional
// '-' followed by digits, the WHOLE token is consumed by
// strtol, strtol reports no range error, and the value lies
// in [lo, hi]. Anything else ("abc", "12x", "", a value that
// overflows long, a value outside the range) is rejected.
// This replaces the sscanf/atol-style reads the external
// reviews flagged: "GOTO abc 0 0 0 0" used to move to
// (0,0,0,0,0) silently; now it is rejected before any DLL
// motion call.
// ----------------------------------------------------------------
static bool StrictLong(const char *tok, long lo, long hi,
                       long *out) {
    if (!tok || !*tok) return false;
    const char *p = tok;
    if (*p == '-') p++;
    if (!*p) return false;
    for (const char *q = p; *q; q++)
        if (*q < '0' || *q > '9') return false;
    errno = 0;
    char *end = NULL;
    long v = strtol(tok, &end, 10);
    if (errno == ERANGE || end == tok || *end != '\0')
        return false;
    if (v < lo || v > hi) return false;
    *out = v;
    return true;
}

// Split a command line into whitespace-separated tokens, in
// place. Returns the token count, or maxToks+1 when there
// are more tokens than the caller accepts (so an exact-count
// check rejects trailing garbage instead of ignoring it).
static int SplitTokens(char *line, char **toks, int maxToks) {
    int n = 0;
    char *p = line;
    while (*p) {
        while (*p && isspace((unsigned char)*p)) p++;
        if (!*p) break;
        if (n >= maxToks) return maxToks + 1;
        toks[n++] = p;
        while (*p && !isspace((unsigned char)*p)) p++;
        if (*p) *p++ = '\0';
    }
    return n;
}

// v42 motion gate: the native copy of the Python v34 safety
// box (jog_record.goto_target_ok), anchored at the pose
// captured right after homing (g_gateHome5, um/mdeg). EVERY
// absolute motion target - GOTO, JGOTO, every PATH point
// (the whole path is validated BEFORE the first point is
// taught), and the computed target of a relative MOVE -
// must pass this one function before any Teach/MoveLinear
// call. Rejection prints a REJECTED line and no motion is
// issued. Pitch/roll are validated as deltas from the home
// pose, exactly like the Python box.
static long g_gateHome5[5] = {0, 0, 0, 0, 0};
static bool g_gateHomeValid = false;

static bool ValidateTarget(const long target5[5],
                           const char *what) {
    if (!g_gateHomeValid) {
        printf("REJECTED %s (v42 gate): home pose not "
               "captured; motion gate cannot run.\n", what);
        fflush(stdout);
        return false;
    }
    static const long kBoxLo[3] = {-350000, -350000, -650000};
    static const long kBoxHi[3] = {350000, 350000, 250000};
    static const char *kAxis[3] = {"X", "Y", "Z"};
    for (int i = 0; i < 3; i++) {
        long rel = target5[i] - g_gateHome5[i];
        if (rel < kBoxLo[i] || rel > kBoxHi[i]) {
            printf("REJECTED %s (v42 gate): %s target "
                   "%+ldmm from home is outside the safe "
                   "box (%+ld..%+ldmm); NO motion called.\n",
                   what, kAxis[i], rel / 1000,
                   kBoxLo[i] / 1000, kBoxHi[i] / 1000);
            fflush(stdout);
            return false;
        }
    }
    long dPitch = target5[3] - g_gateHome5[3];
    if (dPitch < -180000 || dPitch > 180000) {
        printf("REJECTED %s (v42 gate): pitch delta "
               "%+ld mdeg from home exceeds +-180000; NO "
               "motion called.\n", what, dPitch);
        fflush(stdout);
        return false;
    }
    long dRoll = target5[4] - g_gateHome5[4];
    if (dRoll < -60000 || dRoll > 60000) {
        printf("REJECTED %s (v42 gate): roll delta "
               "%+ld mdeg from home exceeds +-60000; NO "
               "motion called.\n", what, dRoll);
        fflush(stdout);
        return false;
    }
    return true;
}

// ----------------------------------------------------------------
// v43 zero-length guard: refuse a motion whose target is
// within 0.3mm (XYZ) of the CURRENT read-back position.
// A zero-length MoveLinear raised DLL error 586
// ("Invalid motion duration") and ended the live session
// twice on 27-28 Dec 2026: a small move can execute LATE,
// so when the operator (or a script) re-issues it, the arm
// is already at the target and the repeated move has zero
// duration. The Python layer refuses the same case; this
// is the native copy, beside the v42 gate, so no caller
// can bypass it. Returns true when the move may proceed.
// ----------------------------------------------------------------
static bool RefuseZeroLength(GetCurrentPositionFn getPos,
                             const long target5[5],
                             const char *what) {
    long cur[5];
    ReadPosition5(getPos, cur);
    double dx = (double)(target5[0] - cur[0]);
    double dy = (double)(target5[1] - cur[1]);
    double dz = (double)(target5[2] - cur[2]);
    double distUm = sqrt(dx * dx + dy * dy + dz * dz);
    if (distUm < 300.0) {
        printf("REJECTED %s (v43 guard): target is %.2fmm "
               "from the current position - a zero-length "
               "move risks DLL error 586 ('Invalid motion "
               "duration'); NO motion called.\n",
               what, distUm / 1000.0);
        fflush(stdout);
        return false;
    }
    return true;
}

// v22 bridge-arm: Home first (only 561 tolerated), READY,
// then stdin MOVE/OPEN/CLOSE/STATUS/QUIT. Returns false if
// setup fails or a non-561 error aborts the session.
// v26: jogMode=true is bridge-jog: MOVE clamp +-30mm (not
// +-20) and a MARK command that prints the current position
// as POINT <array3 csv> | <array2 csv>. Setup, homing, speed
// and gripper behaviour are identical.
// v28: bridge-jog also accepts PITCH <delta_mdeg> (relative
// wrist pitch, clamped +-30000 mdeg, MOVE's Teach/MoveLinear
// path and error handling).
// v30: bridge-jog also accepts GOTO <x_um> <y_um> <z_um>
// <pitch_mdeg> <roll_mdeg>: absolute move to a stored point,
// Teach with ABS_XYZ_A (-32766) instead of REL_XYZ_CRNT,
// MOVE's error handling.
// v33: after every MoveLinear (MOVE, PITCH and GOTO) the
// loop waits with WaitUntilSettled() above - [live] position
// lines every 200ms until the arm is stable at the target
// (timeouts: GOTO 120s, MOVE/PITCH 30s) - instead of the old
// fixed 4s pump, which let commands collide with a move
// still in progress (error 911).
static bool BridgeArmLoop(HMODULE dll, int speedPercent,
                          bool jogMode, int homeSpeedPercent) {
    g_speedPct = speedPercent;   // v43: torque regime gate
    ControlFn control = (ControlFn)GetProcAddress(
        dll, "?Control@@YAHEH@Z");
    SpeedFn speed = (SpeedFn)GetProcAddress(dll, "?Speed@@YAHEJ@Z");
    HomeFn home = (HomeFn)GetProcAddress(
        dll, "?Home@@YAHEP6AXPAX@Z@Z");
    DefineVectorFn defineVector = (DefineVectorFn)GetProcAddress(
        dll, "?DefineVector@@YAHEPADF@Z");
    TeachFn teach = (TeachFn)GetProcAddress(
        dll, "?Teach@@YAHPADFPAJFJ@Z");
    MoveLinearFn moveLinear = (MoveLinearFn)GetProcAddress(
        dll, "?MoveLinear@@YAHPADF0F@Z");
    GripperFn openGripper = (GripperFn)GetProcAddress(
        dll, "?OpenGripper@@YAHXZ");
    GripperFn closeGripper = (GripperFn)GetProcAddress(
        dll, "?CloseGripper@@YAHXZ");
    GetCurrentPositionFn getPos = (GetCurrentPositionFn)GetProcAddress(
        dll, "?GetCurrentPosition@@YAHPAY07J00@Z");
    // v34: optional torque monitor exports. NOT part of the
    // required set checked below: if either is missing, the
    // session runs exactly as before, just without TQ in
    // the [live] lines.
    // v35: software Stop (documented group semantics) and
    // SpeedLin, both resolved defensively like ShowTorque.
    g_stopFn = (StopFn)GetProcAddress(dll, "?Stop@@YAHE@Z");
    SpeedLinFn speedLinFn = (SpeedLinFn)GetProcAddress(
        dll, "?SpeedLin@@YAHEJ@Z");
    printf("Collision-stop / SpeedLin (optional): Stop=%s "
           "SpeedLin=%s\n",
           g_stopFn ? "found" : "NOT FOUND",
           speedLinFn ? "found" : "NOT FOUND");
    fflush(stdout);
    ShowTorqueFn showTorque = (ShowTorqueFn)GetProcAddress(
        dll, "?ShowTorque@@YAHEP6AXPAX@Z@Z");
    CloseTorqueFn closeTorque = (CloseTorqueFn)GetProcAddress(
        dll, "?CloseTorque@@YAHXZ");
    printf("Torque monitor (optional): ShowTorque=%s "
           "CloseTorque=%s\n",
           showTorque ? "found" : "NOT FOUND",
           closeTorque ? "found" : "NOT FOUND");
    fflush(stdout);
    // v39: joint-space move, gripper metric read/move,
    // position-error monitor, motion status query. All
    // optional: any of them missing degrades one feature,
    // never the session.
    MoveJointFn moveJoint = (MoveJointFn)GetProcAddress(
        dll, "?MoveJoint@@YAHPADF0F@Z");
    GetJawFn getJawFn = (GetJawFn)GetProcAddress(
        dll, "?GetJaw@@YAHPAF0@Z");
    JawMetricFn jawMetricFn = (JawMetricFn)GetProcAddress(
        dll, "?JawMetric@@YAHF@Z");
    ShowPositErrFn showPositErr = (ShowPositErrFn)
        GetProcAddress(dll, "?ShowPositErr@@YAHP6AXPAX@Z@Z");
    CloseTorqueFn closePositErr = (CloseTorqueFn)
        GetProcAddress(dll, "?ClosePositErr@@YAHXZ");
    g_closePositErrFn = closePositErr;
    g_motionStatusFn = (GetMotionStatusFn)GetProcAddress(
        dll, "?GetMotionStatus@@YAHH@Z");
    printf("v39 exports (optional): MoveJoint=%s GetJaw=%s "
           "JawMetric=%s ShowPositErr=%s ClosePositErr=%s "
           "GetMotionStatus=%s\n",
           moveJoint ? "found" : "NOT FOUND",
           getJawFn ? "found" : "NOT FOUND",
           jawMetricFn ? "found" : "NOT FOUND",
           showPositErr ? "found" : "NOT FOUND",
           closePositErr ? "found" : "NOT FOUND",
           g_motionStatusFn ? "found" : "NOT FOUND");
    fflush(stdout);
    // v40: joint teach + read-back + home-switch monitor.
    // All optional, exact mangled names, same rule as v39:
    // missing degrades one diagnostic, never the session.
    TeachFn setJoints = (TeachFn)GetProcAddress(
        dll, "?SetJoints@@YAHPADFPAJFJ@Z");
    GetPointInfoFn getPointInfo = (GetPointInfoFn)
        GetProcAddress(
            dll, "?GetPointInfo@@YAHPADFPAY07J11PAJ@Z");
    ShowHomeSwitchesFn showHomeSwitches =
        (ShowHomeSwitchesFn)GetProcAddress(
            dll, "?ShowHomeSwitches@@YAHP6AXPAX@Z@Z");
    CloseHomeSwitchesFn closeHomeSwitches =
        (CloseHomeSwitchesFn)GetProcAddress(
            dll, "?CloseHomeSwitches@@YAHXZ");
    printf("v41 exports (optional): SetJoints=%s "
           "GetPointInfo=%s ShowHomeSwitches=%s "
           "CloseHomeSwitches=%s\n",
           setJoints ? "found" : "NOT FOUND",
           getPointInfo ? "found" : "NOT FOUND",
           showHomeSwitches ? "found" : "NOT FOUND",
           closeHomeSwitches ? "found" : "NOT FOUND");
    fflush(stdout);
    // The CloseTorque pointer is kept in a file-scope
    // variable: this function has many return points, so
    // main() calls StopTorqueMonitor() after it returns,
    // whichever path was taken.
    g_closeTorqueFn = closeTorque;
    printf("Bridge-arm exports: Control=%s Speed=%s Home=%s "
           "DefineVector=%s Teach=%s MoveLinear=%s "
           "OpenGripper=%s CloseGripper=%s GetCurrentPosition=%s\n",
           control ? "found" : "NOT FOUND",
           speed ? "found" : "NOT FOUND",
           home ? "found" : "NOT FOUND",
           defineVector ? "found" : "NOT FOUND",
           teach ? "found" : "NOT FOUND",
           moveLinear ? "found" : "NOT FOUND",
           openGripper ? "found" : "NOT FOUND",
           closeGripper ? "found" : "NOT FOUND",
           getPos ? "found" : "NOT FOUND");
    fflush(stdout);
    if (!control || !speed || !home || !defineVector || !teach ||
        !moveLinear || !openGripper || !closeGripper || !getPos) {
        printf("ERROR bridge-arm export missing. No motion called.\n");
        fflush(stdout);
        return false;
    }

    LONG errorsBefore = g_errorCount;
    printf("Calling Control('A', 1) ...\n"); fflush(stdout);
    int rControl = control((unsigned char)'A', 1);
    printf("Control('A',1): return=%d (raw)\n", rControl);
    fflush(stdout);
    PumpMessagesFor(500);
    if (g_errorCount != errorsBefore) {
        printf("ERROR code=%ld after Control. Session aborted, "
               "no READY.\n", (long)g_lastErrorCode);
        fflush(stdout);
        return false;
    }

    printf("Calling Speed('A', %d) before homing ...\n",
           homeSpeedPercent);
    fflush(stdout);
    int rSpeed = speed((unsigned char)'A', (long)homeSpeedPercent);
    printf("Speed('A',%d): return=%d (raw)\n",
           homeSpeedPercent, rSpeed);
    fflush(stdout);
    PumpMessagesFor(500);
    if (g_errorCount != errorsBefore) {
        printf("ERROR code=%ld after Speed. Session aborted, "
               "no READY.\n", (long)g_lastErrorCode);
        fflush(stdout);
        return false;
    }

    printf("Calling Home('&', callback) ... all axes will home. "
           "Hand near the red stop.\n");
    fflush(stdout);
    InterlockedExchange(&g_homeEnded, 0);
    InterlockedExchange(&g_homeMilestone, -1);
    {
        int rHome = home((unsigned char)'&', &OnHome);
        printf("Home('&'): return=%d (raw)\n", rHome);
        fflush(stdout);
        DWORD homeDeadline = GetTickCount() + 240000;
        while (!g_homeEnded && g_errorCount == errorsBefore &&
               GetTickCount() < homeDeadline) {
            MSG msg;
            while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
                TranslateMessage(&msg);
                DispatchMessageA(&msg);
            }
            Sleep(10);
        }
        printf("Home wait done: ended=%ld lastMilestone=0x%lX "
               "errors=%ld (before=%ld)\n",
               (long)g_homeEnded, (unsigned long)g_homeMilestone,
               (long)g_errorCount, (long)errorsBefore);
        fflush(stdout);
    }
    PrintPositionArray3(dll);
    // v42: anchor the native motion gate at the post-homing
    // pose (the same READY pose the Python safety box is
    // relative to). Captured once, before READY.
    {
        long gatePos[5];
        ReadPosition5(getPos, gatePos);
        bool sane = true;
        for (int i = 0; i < 5; i++)
            if (gatePos[i] == -999999) sane = false;
        if (sane) {
            for (int i = 0; i < 5; i++)
                g_gateHome5[i] = gatePos[i];
            g_gateHomeValid = true;
            printf("v42 motion gate anchored at home pose "
                   "{%ld,%ld,%ld,%ld,%ld}.\n",
                   g_gateHome5[0], g_gateHome5[1],
                   g_gateHome5[2], g_gateHome5[3],
                   g_gateHome5[4]);
            fflush(stdout);
        } else {
            printf("WARNING: could not read the home pose; "
                   "the v42 motion gate will reject every "
                   "absolute target this session.\n");
            fflush(stdout);
        }
    }
    if (g_errorCount != errorsBefore && g_lastErrorCode == 561) {
        printf("WARNING: 561 gripper homing timeout tolerated, "
               "bridge-arm ready. (Arm axes homed; same 561 in "
               "Scorbase, gripper open/close works.)\n");
        fflush(stdout);
        errorsBefore = g_errorCount;
    } else if (g_errorCount != errorsBefore) {
        printf("ERROR code=%ld during homing (only 561 tolerated). "
               "Session aborted, no READY.\n",
               (long)g_lastErrorCode);
        fflush(stdout);
        return false;
    } else if (!g_homeEnded) {
        printf("ERROR: no Home-ended (0x40) milestone within 240s. "
               "Session aborted, no READY.\n");
        fflush(stdout);
        return false;
    }

    // Homing done at homeSpeedPercent. Now set the speed.
    {
        LONG beforeSpeed = g_errorCount;
        printf("Calling Speed('A', %d) after homing ...\n",
               speedPercent);
        fflush(stdout);
        int rSpeed2 = speed((unsigned char)'A', (long)speedPercent);
        printf("Speed('A',%d): return=%d (raw)\n",
               speedPercent, rSpeed2);
        fflush(stdout);
        PumpMessagesFor(500);
        if (g_errorCount != beforeSpeed &&
            g_lastErrorCode != 911 && g_lastErrorCode != 561) {
            printf("ERROR code=%ld after Speed('A',%d). Session "
                   "aborted, no READY.\n",
                   (long)g_lastErrorCode, speedPercent);
            fflush(stdout);
            return false;
        }
        if (g_errorCount != beforeSpeed)
            printf("WARNING: %ld after Speed tolerated.\n",
                   (long)g_lastErrorCode);
        printf("Arm speed set to %d%% (homing was %d%%).\n",
               speedPercent, homeSpeedPercent);
        fflush(stdout);
    }

    // v34: start the torque monitor (if the exports exist)
    // before READY, so the settle [live] lines can carry
    // TQ= raw values during every move. Read-only monitoring
    // only; a failed registration is a warning, not an abort.
    if (showTorque && closeTorque) {
        int rTorque = showTorque((unsigned char)'A',
                                 &OnTorque);
        printf("ShowTorque('A', callback): return=%d (raw) - "
               "torque monitor %s. Values are RAW, units "
               "unknown.\n",
               rTorque, rTorque ? "ON" : "not started");
        printf("v40 note: the vendor header says the "
               "ShowTorque argument is an AXIS selector, "
               "not a group; if TQ= stays frozen, run "
               "TQPROBE to find the argument that delivers "
               "callbacks.\n");
        fflush(stdout);
        g_torqueMonitorActive = (rTorque != 0);
    } else {
        printf("Torque monitor unavailable in this DLL "
               "build; continuing without TQ values.\n");
        fflush(stdout);
    }

    // v39: position-error monitor (display only; see the
    // OnPositErr note). A failed registration is a warning.
    if (showPositErr && closePositErr) {
        int rPe = showPositErr(&OnPositErr);
        printf("ShowPositErr(callback): return=%d (raw) - "
               "position-error monitor %s (PE= in [live], "
               "display only).\n",
               rPe, rPe ? "ON" : "not started");
        fflush(stdout);
        g_positErrMonitorActive = (rPe != 0);
    } else {
        printf("Position-error monitor unavailable in this "
               "DLL build; continuing without PE values.\n");
        fflush(stdout);
    }

    // v35: stationary torque baseline for the collision
    // watch (only when the monitor actually started).
    if (g_torqueMonitorActive) CaptureTorqueBaseline();

    printf("READY\n");
    fflush(stdout);

    char vectorName[] = "V1";
    char line[256];
    while (fgets(line, sizeof(line), stdin)) {
        // Upper-case in place so "move 0 10 0" works too.
        for (int i = 0; line[i]; i++)
            line[i] = (char)toupper((unsigned char)line[i]);

        char cmd[32] = {0};
        if (sscanf(line, "%31s", cmd) != 1) continue;

        if (strcmp(cmd, "QUIT") == 0) {
            printf("BYE\n");
            fflush(stdout);
            return true;
        } else if (strcmp(cmd, "STATUS") == 0) {
            PrintPositionArray3(dll);
        } else if (jogMode && strcmp(cmd, "MARK") == 0) {
            // Read-only: poll the current position and print
            // it as one POINT line for jog_record.py. A fresh
            // non-561/911 error means the reading is not
            // trusted: report it, print no POINT, keep going.
            LONG before = g_errorCount;
            long a[8], b[8], c[8];
            for (int i = 0; i < 8; i++) a[i] = b[i] = c[i] = -999999;
            int r = getPos(&a, &b, &c);
            PumpMessagesFor(200);
            if (g_errorCount != before &&
                g_lastErrorCode != 561 && g_lastErrorCode != 911) {
                printf("ERROR code=%ld during MARK (see above); "
                       "point NOT printed.\n",
                       (long)g_lastErrorCode);
                fflush(stdout);
                continue;
            }
            printf("POINT ");
            for (int i = 0; i < 8; i++)
                printf("%s%ld", i ? "," : "", c[i]);
            printf(" | ");
            for (int i = 0; i < 8; i++)
                printf("%s%ld", i ? "," : "", b[i]);
            printf(" (GetCurrentPosition return=%d)\n", r);
            fflush(stdout);
        } else if (strcmp(cmd, "OPEN") == 0 ||
                   strcmp(cmd, "CLOSE") == 0) {
            bool isOpen = (strcmp(cmd, "OPEN") == 0);
            LONG code = RunGripperCommand(
                isOpen ? openGripper : closeGripper, cmd, isOpen);
            if (code == 561) {
                printf("WARNING: 561 after %s tolerated.\n", cmd);
                fflush(stdout);
            } else if (code != 0 && code != 911) {
                printf("ERROR code=%ld after %s. Session "
                       "aborted.\n", (long)code, cmd);
                fflush(stdout);
                PrintPositionArray3(dll);
                return false;
            }
            // v39: report the resulting jaw width.
            if (code == 0 || code == 561 || code == 911)
                PrintJaw(getJawFn, isOpen ? "after OPEN"
                                          : "after CLOSE");
        } else if (strcmp(cmd, "JAW") == 0) {
            // v39: read-only gripper width query.
            PrintJaw(getJawFn, "on request");
        } else if (jogMode && strcmp(cmd, "GRIPMM") == 0) {
            // v39: move the gripper to an absolute width in
            // mm via the DLL's own JawMetric planner (its
            // internal speed factor is fixed at 1.0 per the
            // Stack2 decode). Clamped to the physical
            // 0..70mm stroke. Error handling mirrors
            // OPEN/CLOSE: 561/911 tolerated, anything else
            // aborts the session.
            // v42: strict token parse (was sscanf).
            char *toks[4];
            int ntok = SplitTokens(line, toks, 4);
            long mmL = -1;
            if (ntok != 2 ||
                !StrictLong(toks[1], 0, 100000, &mmL)) {
                printf("REJECTED GRIPMM: use GRIPMM <mm> "
                       "(0..70).\n");
                fflush(stdout);
                continue;
            }
            int mm = (int)mmL;
            if (mm > 70) {
                printf("GRIPMM clamped to the 70mm stroke: "
                       "%d -> 70\n", mm);
                fflush(stdout);
                mm = 70;
            }
            if (!jawMetricFn) {
                printf("REJECTED GRIPMM: JawMetric export "
                       "not found in this DLL build.\n");
                fflush(stdout);
                continue;
            }
            LONG before = g_errorCount;
            int rJaw = jawMetricFn((short)mm);
            printf("JawMetric(%d): return=%d (raw)\n",
                   mm, rJaw);
            fflush(stdout);
            PumpMessagesFor(3000);
            if (g_errorCount != before) {
                LONG code = g_lastErrorCode;
                if (code == 561 || code == 911) {
                    printf("WARNING: %ld after GRIPMM "
                           "tolerated.\n", (long)code);
                    fflush(stdout);
                } else {
                    printf("ERROR code=%ld after GRIPMM. "
                           "Session aborted.\n", (long)code);
                    fflush(stdout);
                    PrintPositionArray3(dll);
                    return false;
                }
            } else {
                printf("GRIPMM %d done, no error callback.\n",
                       mm);
                fflush(stdout);
            }
            PrintJaw(getJawFn, "after GRIPMM");
        } else if (jogMode && strcmp(cmd, "JTEACH") == 0) {
            // v40: teach a point DIRECTLY from joint values
            // via SetJoints with lPointType = ABS_JOINT.
            // ABS_JOINT is 0 - from the vendor's own
            // USBCDEF.h (docs/v40-research.md finding 1);
            // v39 refused to guess this constant. The point
            // goes to vector "VJ" point 1 (GOTO/JGOTO keep
            // using "V1"). NO MOTION happens here - teaching
            // only stores the point. Verification: a
            // GetPointInfo read-back is printed as a
            // JTEACH READBACK line; the Python side compares
            // its XYZ against the IK target it computed and
            // refuses the point on mismatch.
            long j[5] = {0, 0, 0, 0, 0};
            // v42: strict token parse (was sscanf); joint
            // values are mdeg, hard range +-360000 (+-360deg).
            char *toks[8];
            int ntok = SplitTokens(line, toks, 8);
            bool jOk = (ntok == 6);
            for (int i = 0; i < 5 && jOk; i++)
                jOk = StrictLong(toks[i + 1], -360000,
                                 360000, &j[i]);
            if (!jOk) {
                printf("REJECTED JTEACH: use JTEACH j1 j2 "
                       "j3 j4 j5 (joint mdeg, integers, "
                       "+-360000).\n");
                fflush(stdout);
                continue;
            }
            if (!setJoints) {
                printf("REJECTED JTEACH: SetJoints export "
                       "not found in this DLL build.\n");
                fflush(stdout);
                continue;
            }
            char jVector[] = "VJ";
            LONG before = g_errorCount;
            int rDefine = defineVector((unsigned char)'A',
                                       jVector, (short)1);
            printf("DefineVector('A',\"VJ\",1): return=%d "
                   "(raw)\n", rDefine);
            fflush(stdout);
            PumpMessagesFor(500);
            int rSet = -999;
            if (g_errorCount == before) {
                rSet = setJoints(jVector, (short)1, j,
                                 (short)5, 0L /* ABS_JOINT */);
                printf("SetJoints(\"VJ\",1,{%ld,%ld,%ld,%ld,"
                       "%ld},5,0 ABS_JOINT): return=%d "
                       "(raw)\n",
                       j[0], j[1], j[2], j[3], j[4], rSet);
                fflush(stdout);
                PumpMessagesFor(500);
            }
            if (g_errorCount != before) {
                if (g_lastErrorCode == 561 ||
                    g_lastErrorCode == 911) {
                    printf("WARNING: %ld during JTEACH "
                           "tolerated; point NOT verified.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                    continue;
                }
                printf("ERROR code=%ld during JTEACH. "
                       "Session aborted.\n",
                       (long)g_lastErrorCode);
                fflush(stdout);
                PrintPositionArray3(dll);
                return false;
            }
            if (getPointInfo) {
                long enc[8] = {0}, jnt[8] = {0}, xyz[8] = {0};
                long ptype = -1;
                int rInfo = getPointInfo(jVector, (short)1,
                                         &enc, &jnt, &xyz,
                                         &ptype);
                printf("GetPointInfo(\"VJ\",1): return=%d "
                       "(raw)\n", rInfo);
                printf("JTEACH READBACK type=%ld joints="
                       "%ld,%ld,%ld,%ld,%ld xyz_um="
                       "%ld,%ld,%ld,%ld,%ld\n",
                       ptype,
                       jnt[0], jnt[1], jnt[2], jnt[3], jnt[4],
                       xyz[0], xyz[1], xyz[2], xyz[3],
                       xyz[4]);
                fflush(stdout);
            } else {
                printf("JTEACH READBACK unavailable: "
                       "GetPointInfo export not found; the "
                       "point is UNVERIFIED.\n");
                fflush(stdout);
            }
            printf("JTEACH done (teach only, no motion).\n");
            fflush(stdout);
        } else if (strcmp(cmd, "TQPROBE") == 0) {
            // v40: no-motion hunt for the ShowTorque first
            // argument that actually delivers callbacks.
            // The vendor header (USBC.h) declares
            // ShowTorque(UCHAR ucAxis, ...) - an AXIS
            // selector, "0 - Robot, 1...8 - axes" by the
            // header's own convention note - while v39
            // registers the session monitor with 'A' (65).
            // Each candidate is registered for 400ms and
            // its callback count and first raw payload are
            // printed; afterwards the best candidate (first
            // with callbacks, else 'A' as before) is
            // re-registered and the torque baseline is
            // re-captured, so the session continues exactly
            // as it would have without the probe.
            if (!showTorque || !closeTorque) {
                printf("TQPROBE unavailable: ShowTorque / "
                       "CloseTorque exports not found in "
                       "this DLL build.\n");
                fflush(stdout);
                continue;
            }
            if (g_torqueMonitorActive) {
                closeTorque();
                g_torqueMonitorActive = false;
                printf("TQPROBE: existing torque monitor "
                       "closed for the probe.\n");
                fflush(stdout);
            }
            static const int kCandidates[8] =
                {0, 1, 2, 3, 4, 5, 6, 65 /* 'A' */};
            int bestArg = -1;
            // v41: two dwell passes. The callback rate is
            // undocumented (docs/v41-research.md: the
            // payload AND the rate are absent from every
            // source), so a 400ms window could miss a slow
            // callback entirely and misreport a working
            // registration as dead. If pass 1 finds no
            // callbacks at all, pass 2 retries every
            // candidate at 1500ms before TQPROBE concludes.
            static const DWORD kDwells[2] = {400, 1500};
            for (int pass = 0; pass < 2 && bestArg < 0;
                 pass++) {
                if (pass == 1) {
                    printf("TQPROBE pass 2: no callbacks at "
                           "400ms dwell; retrying at 1500ms "
                           "per candidate (the callback rate "
                           "is undocumented).\n");
                    fflush(stdout);
                }
                for (int ci = 0; ci < 8; ci++) {
                    int arg = kCandidates[ci];
                    LONG updBefore = g_torqueUpdates;
                    int rT = showTorque((unsigned char)arg,
                                        &OnTorque);
                    PumpMessagesFor(kDwells[pass]);
                    LONG n = g_torqueUpdates - updBefore;
                    printf("TQPROBE arg=%d return=%d callbacks="
                           "%ld raw=%ld,%ld,%ld,%ld,%ld,%ld,"
                           "%ld,%ld\n",
                           arg, rT, (long)n,
                           g_torqueRaw[0], g_torqueRaw[1],
                           g_torqueRaw[2], g_torqueRaw[3],
                           g_torqueRaw[4], g_torqueRaw[5],
                           g_torqueRaw[6], g_torqueRaw[7]);
                    fflush(stdout);
                    closeTorque();
                    if (bestArg < 0 && n > 0) bestArg = arg;
                }
            }
            int restoreArg = (bestArg >= 0) ? bestArg : 65;
            int rRestore = showTorque(
                (unsigned char)restoreArg, &OnTorque);
            g_torqueMonitorActive = (rRestore != 0);
            printf("TQPROBE DONE best_arg=%d restored_arg="
                   "%d monitor=%s\n",
                   bestArg, restoreArg,
                   g_torqueMonitorActive ? "ON" : "OFF");
            fflush(stdout);
            if (g_torqueMonitorActive)
                CaptureTorqueBaseline();
        } else if (strcmp(cmd, "HOMESW") == 0) {
            // v40: home-switch snapshot, DISPLAY ONLY.
            // Subscribes ShowHomeSwitches for 3s at rest
            // and prints the raw payload - the bridge
            // equivalent of the Scorbase Movement
            // Information check in Intelitek's own homing
            // procedure (docs/v40-research.md finding 6),
            // for triaging errors 561/563 with the arm
            // physically at home. No motion, no state kept.
            if (!showHomeSwitches || !closeHomeSwitches) {
                printf("HOMESW unavailable: ShowHomeSwitches"
                       " / CloseHomeSwitches exports not "
                       "found in this DLL build.\n");
                fflush(stdout);
                continue;
            }
            LONG updBefore = g_homeSwUpdates;
            int rHs = showHomeSwitches(&OnHomeSwitches);
            printf("ShowHomeSwitches(callback): return=%d "
                   "(raw) - sampling 3s, display only...\n",
                   rHs);
            fflush(stdout);
            PumpMessagesFor(3000);
            closeHomeSwitches();
            printf("HOMESW updates=%ld last8=%ld,%ld,%ld,"
                   "%ld,%ld,%ld,%ld,%ld (raw, undocumented "
                   "layout)\n",
                   (long)(g_homeSwUpdates - updBefore),
                   g_homeSwRaw[0], g_homeSwRaw[1],
                   g_homeSwRaw[2], g_homeSwRaw[3],
                   g_homeSwRaw[4], g_homeSwRaw[5],
                   g_homeSwRaw[6], g_homeSwRaw[7]);
            fflush(stdout);
        } else if (jogMode && strcmp(cmd, "SPEED") == 0) {
            // v42: runtime session speed. In v41 the speed
            // was a startup argument only, so changing it
            // cost a program restart AND a full re-home.
            // This calls the same Speed('A', n) the startup
            // sequence uses (+ SpeedLin when the build has
            // it, mirroring the PATH speed set/restore) and
            // updates speedPercent so PATH restores and the
            // move banners stay consistent. No motion.
            char *toks[4];
            int ntok = SplitTokens(line, toks, 4);
            long nL = 0;
            if (ntok != 2 ||
                !StrictLong(toks[1], 1, 100, &nL)) {
                printf("REJECTED SPEED: use SPEED <1-100>.\n");
                fflush(stdout);
                continue;
            }
            LONG before = g_errorCount;
            int rSp = speed((unsigned char)'A', nL);
            printf("Speed('A',%ld) runtime (v42): "
                   "return=%d (raw)\n", nL, rSp);
            if (speedLinFn) {
                int rSl = speedLinFn((unsigned char)'A', nL);
                printf("SpeedLin('A',%ld) runtime (v42): "
                       "return=%d (raw)\n", nL, rSl);
            }
            fflush(stdout);
            PumpMessagesFor(300);
            if (g_errorCount != before &&
                g_lastErrorCode != 561 &&
                g_lastErrorCode != 911) {
                printf("ERROR code=%ld after SPEED. Session "
                       "aborted.\n", (long)g_lastErrorCode);
                fflush(stdout);
                PrintPositionArray3(dll);
                return false;
            }
            if (g_errorCount != before)
                printf("WARNING: %ld after SPEED tolerated.\n",
                       (long)g_lastErrorCode);
            speedPercent = (int)nL;
            g_speedPct = speedPercent;   // v43
            printf("SPEED set to %d%% (v42 runtime change; "
                   "no re-home needed).\n", speedPercent);
            fflush(stdout);
        } else if (strcmp(cmd, "MOVE") == 0) {
            // v42: strict token parse (was sscanf).
            char *toks[6];
            int ntok = SplitTokens(line, toks, 6);
            long dxL = 0, dyL = 0, dzL = 0;
            if (ntok != 4 ||
                !StrictLong(toks[1], -1000, 1000, &dxL) ||
                !StrictLong(toks[2], -1000, 1000, &dyL) ||
                !StrictLong(toks[3], -1000, 1000, &dzL)) {
                printf("REJECTED MOVE: use MOVE dx dy dz "
                       "(mm integers).\n");
                fflush(stdout);
                continue;
            }
            int dx = (int)dxL, dy = (int)dyL, dz = (int)dzL;
            int lim = jogMode ? 30 : 20;
            int cx = dx, cy = dy, cz = dz;
            if (cx > lim) cx = lim; if (cx < -lim) cx = -lim;
            if (cy > lim) cy = lim; if (cy < -lim) cy = -lim;
            if (cz > lim) cz = lim; if (cz < -lim) cz = -lim;
            if (cx == 0 && cy == 0 && cz == 0) {
                printf("REJECTED MOVE 0 0 0: zero move.\n");
                fflush(stdout);
                continue;
            }
            if (cx != dx || cy != dy || cz != dz)
                printf("MOVE clamped to +-%dmm per axis: "
                       "%d %d %d -> %d %d %d\n",
                       lim, dx, dy, dz, cx, cy, cz);
            printf("MOVE %d %d %d mm (relative, %d%% speed)\n",
                   cx, cy, cz, speedPercent);
            fflush(stdout);

            LONG before = g_errorCount;
            int rDefine = defineVector((unsigned char)'A',
                                       vectorName, (short)1);
            printf("DefineVector('A',\"V1\",1): return=%d (raw)\n",
                   rDefine);
            fflush(stdout);
            PumpMessagesFor(500);
            long coords[5] = {cx * 1000L, cy * 1000L,
                              cz * 1000L, 0, 0};
            int rTeach = -999;
            if (g_errorCount == before) {
                rTeach = teach(vectorName, (short)1, coords,
                               (short)5, -32767L);
                printf("Teach(\"V1\",1,{%ld,%ld,%ld,0,0},5,"
                       "-32767): return=%d (raw)\n",
                       coords[0], coords[1], coords[2], rTeach);
                fflush(stdout);
                PumpMessagesFor(500);
            }
            if (g_errorCount != before) {
                if (g_lastErrorCode == 561 ||
                    g_lastErrorCode == 911) {
                    printf("WARNING: %ld during MOVE setup "
                           "tolerated; move NOT called.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                    PrintPositionArray3(dll);
                    continue;
                }
                printf("ERROR code=%ld during MOVE setup. Move "
                       "NOT called. Session aborted.\n",
                       (long)g_lastErrorCode);
                fflush(stdout);
                PrintPositionArray3(dll);
                return false;
            }

            // v33: target = position just before the move +
            // the relative delta, then wait for the arm to
            // really settle there (MoveLinear is async).
            long startPos[5], target[5];
            ReadPosition5(getPos, startPos);
            target[0] = startPos[0] + coords[0];
            target[1] = startPos[1] + coords[1];
            target[2] = startPos[2] + coords[2];
            target[3] = startPos[3];
            target[4] = startPos[4];
            // v42 gate: the relative move's absolute target
            // must pass the same box as every absolute move,
            // BEFORE MoveLinear is called.
            if (!ValidateTarget(target, "MOVE")) {
                PrintPositionArray3(dll);
                continue;
            }
            // v43: a sub-0.3mm relative move is the same
            // zero-length case as an absolute one.
            if (!RefuseZeroLength(getPos, target, "MOVE")) {
                PrintPositionArray3(dll);
                continue;
            }
            int rMove = moveLinear(vectorName, (short)1, NULL,
                                   (short)0);
            printf("MoveLinear(\"V1\",1,NULL,0): return=%d (raw)\n",
                   rMove);
            fflush(stdout);
            bool settled = WaitUntilSettled(getPos, target,
                                            30000, "MOVE");
            PrintPositionArray3(dll);
            if (g_collision) {
                printf("Session ended after COLLISION "
                       "during %s. Acknowledge, inspect the "
                       "arm, then restart.\n", "MOVE");
                fflush(stdout);
                return false;
            }
            if (g_errorCount != before) {
                if (g_lastErrorCode == 561 ||
                    g_lastErrorCode == 911) {
                    printf("WARNING: %ld after MOVE tolerated.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                } else {
                    printf("ERROR code=%ld after MOVE. Session "
                           "aborted.\n", (long)g_lastErrorCode);
                    fflush(stdout);
                    return false;
                }
            } else if (!settled) {
                printf("WARNING: MOVE %d %d %d ended without "
                       "an error callback but the settle "
                       "check FAILED (SETTLE FAIL above); the "
                       "position is NOT trusted.\n", cx, cy, cz);
                fflush(stdout);
            } else {
                printf("MOVE %d %d %d done, no error callback.\n",
                       cx, cy, cz);
                fflush(stdout);
            }
        } else if (jogMode && strcmp(cmd, "PITCH") == 0) {
            // v28: relative wrist pitch. Same Teach/MoveLinear
            // path as MOVE, coords {0,0,0,delta,0} with
            // REL_XYZ_CRNT; delta in thousandths of a degree,
            // clamped to +-30000 (+-30 deg), zero rejected.
            // v42: strict token parse (was sscanf).
            char *toks[4];
            int ntok = SplitTokens(line, toks, 4);
            long dpitchL = 0;
            if (ntok != 2 ||
                !StrictLong(toks[1], -360000, 360000,
                            &dpitchL)) {
                printf("REJECTED PITCH: use PITCH delta_mdeg "
                       "(integer, +-30000).\n");
                fflush(stdout);
                continue;
            }
            int dpitch = (int)dpitchL;
            int cp = dpitch;
            if (cp > 30000) cp = 30000;
            if (cp < -30000) cp = -30000;
            if (cp == 0) {
                printf("REJECTED PITCH 0: zero pitch change.\n");
                fflush(stdout);
                continue;
            }
            if (cp != dpitch)
                printf("PITCH clamped to +-30000 mdeg: "
                       "%d -> %d\n", dpitch, cp);
            printf("PITCH %d mdeg (relative, %d%% speed)\n",
                   cp, speedPercent);
            fflush(stdout);

            LONG before = g_errorCount;
            int rDefine = defineVector((unsigned char)'A',
                                       vectorName, (short)1);
            printf("DefineVector('A',\"V1\",1): return=%d (raw)\n",
                   rDefine);
            fflush(stdout);
            PumpMessagesFor(500);
            long coords[5] = {0, 0, 0, (long)cp, 0};
            int rTeach = -999;
            if (g_errorCount == before) {
                rTeach = teach(vectorName, (short)1, coords,
                               (short)5, -32767L);
                printf("Teach(\"V1\",1,{0,0,0,%ld,0},5,"
                       "-32767): return=%d (raw)\n",
                       coords[3], rTeach);
                fflush(stdout);
                PumpMessagesFor(500);
            }
            if (g_errorCount != before) {
                if (g_lastErrorCode == 561 ||
                    g_lastErrorCode == 911) {
                    printf("WARNING: %ld during PITCH setup "
                           "tolerated; move NOT called.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                    PrintPositionArray3(dll);
                    continue;
                }
                printf("ERROR code=%ld during PITCH setup. Move "
                       "NOT called. Session aborted.\n",
                       (long)g_lastErrorCode);
                fflush(stdout);
                PrintPositionArray3(dll);
                return false;
            }

            // v33: same settle wait as MOVE; target = start
            // position + the pitch delta.
            long startPos[5], target[5];
            ReadPosition5(getPos, startPos);
            target[0] = startPos[0];
            target[1] = startPos[1];
            target[2] = startPos[2];
            target[3] = startPos[3] + coords[3];
            target[4] = startPos[4];
            // v42 gate (same single gate as MOVE/GOTO).
            if (!ValidateTarget(target, "PITCH")) {
                PrintPositionArray3(dll);
                continue;
            }
            int rMove = moveLinear(vectorName, (short)1, NULL,
                                   (short)0);
            printf("MoveLinear(\"V1\",1,NULL,0): return=%d (raw)\n",
                   rMove);
            fflush(stdout);
            bool settled = WaitUntilSettled(getPos, target,
                                            30000, "PITCH");
            PrintPositionArray3(dll);
            if (g_collision) {
                printf("Session ended after COLLISION "
                       "during %s. Acknowledge, inspect the "
                       "arm, then restart.\n", "PITCH");
                fflush(stdout);
                return false;
            }
            if (g_errorCount != before) {
                if (g_lastErrorCode == 561 ||
                    g_lastErrorCode == 911) {
                    printf("WARNING: %ld after PITCH tolerated.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                } else {
                    printf("ERROR code=%ld after PITCH. Session "
                           "aborted.\n", (long)g_lastErrorCode);
                    fflush(stdout);
                    return false;
                }
            } else if (!settled) {
                printf("WARNING: PITCH %d ended without an "
                       "error callback but the settle check "
                       "FAILED (SETTLE FAIL above); the "
                       "position is NOT trusted.\n", cp);
                fflush(stdout);
            } else {
                printf("PITCH %d done, no error callback.\n", cp);
                fflush(stdout);
            }
        } else if (jogMode && strcmp(cmd, "GOTO") == 0) {
            // v30: absolute move to a stored point. Python
            // jog_record.py looks the name up in
            // points_library.json and sends the point's
            // xyz_um[0..4]. Same DefineVector/Teach/MoveLinear
            // path and error handling as MOVE, but Teach uses
            // ABS_XYZ_A (-32766) instead of REL_XYZ_CRNT.
            long gx = 0, gy = 0, gz = 0, gpitch = 0, groll = 0;
            // v42: strict token parse (was sscanf) + the
            // mandatory gate BEFORE anything is taught.
            char *toks[8];
            int ntok = SplitTokens(line, toks, 8);
            long gv[5] = {0, 0, 0, 0, 0};
            bool gOk = (ntok == 6);
            for (int i = 0; i < 5 && gOk; i++)
                gOk = StrictLong(toks[i + 1], -2000000,
                                 2000000, &gv[i]);
            if (!gOk) {
                printf("REJECTED GOTO: use GOTO x_um y_um "
                       "z_um pitch_mdeg roll_mdeg "
                       "(integers).\n");
                fflush(stdout);
                continue;
            }
            gx = gv[0]; gy = gv[1]; gz = gv[2];
            gpitch = gv[3]; groll = gv[4];
            {
                long target5[5] = {gx, gy, gz, gpitch, groll};
                if (!ValidateTarget(target5, "GOTO")) {
                    PrintPositionArray3(dll);
                    continue;
                }
                if (!RefuseZeroLength(getPos, target5,
                                      "GOTO")) {
                    PrintPositionArray3(dll);
                    continue;
                }
            }
            printf("GOTO %ld %ld %ld %ld %ld (absolute, "
                   "%d%% speed)\n",
                   gx, gy, gz, gpitch, groll, speedPercent);
            fflush(stdout);

            LONG before = g_errorCount;
            int rDefine = defineVector((unsigned char)'A',
                                       vectorName, (short)1);
            printf("DefineVector('A',\"V1\",1): return=%d (raw)\n",
                   rDefine);
            fflush(stdout);
            PumpMessagesFor(500);
            long coords[5] = {gx, gy, gz, gpitch, groll};
            int rTeach = -999;
            if (g_errorCount == before) {
                rTeach = teach(vectorName, (short)1, coords,
                               (short)5, -32766L);
                printf("Teach(\"V1\",1,{%ld,%ld,%ld,%ld,%ld},"
                       "5,-32766): return=%d (raw)\n",
                       coords[0], coords[1], coords[2],
                       coords[3], coords[4], rTeach);
                fflush(stdout);
                PumpMessagesFor(500);
            }
            if (g_errorCount != before) {
                if (g_lastErrorCode == 561 ||
                    g_lastErrorCode == 911) {
                    printf("WARNING: %ld during GOTO setup "
                           "tolerated; move NOT called.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                    PrintPositionArray3(dll);
                    continue;
                }
                printf("ERROR code=%ld during GOTO setup. Move "
                       "NOT called. Session aborted.\n",
                       (long)g_lastErrorCode);
                fflush(stdout);
                PrintPositionArray3(dll);
                return false;
            }

            // v33: a GOTO can travel a long way (the draw
            // GOTO took ~30s on hardware), so wait up to
            // 120s for the arm to settle at the absolute
            // target. On SETTLE FAIL the SETTLE FAIL line
            // above is the error marker Python jog_record.py
            // watches for; it aborts `draw` before any
            // further motion.
            int rMove = moveLinear(vectorName, (short)1, NULL,
                                   (short)0);
            printf("MoveLinear(\"V1\",1,NULL,0): return=%d (raw)\n",
                   rMove);
            fflush(stdout);
            bool settled = WaitUntilSettled(getPos, coords,
                                            120000, "GOTO");
            PrintPositionArray3(dll);
            if (g_collision) {
                printf("Session ended after COLLISION "
                       "during %s. Acknowledge, inspect the "
                       "arm, then restart.\n", "GOTO");
                fflush(stdout);
                return false;
            }
            if (g_errorCount != before) {
                if (g_lastErrorCode == 561 ||
                    g_lastErrorCode == 911) {
                    printf("WARNING: %ld after GOTO tolerated.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                } else {
                    printf("ERROR code=%ld after GOTO. Session "
                           "aborted.\n", (long)g_lastErrorCode);
                    fflush(stdout);
                    return false;
                }
            } else if (!settled) {
                printf("GOTO %ld %ld %ld %ld %ld FAILED: "
                       "settle check failed (SETTLE FAIL "
                       "above); the position is NOT trusted.\n",
                       gx, gy, gz, gpitch, groll);
                fflush(stdout);
            } else {
                printf("GOTO %ld %ld %ld %ld %ld done, no "
                       "error callback.\n",
                       gx, gy, gz, gpitch, groll);
                fflush(stdout);
            }
        } else if (jogMode && strcmp(cmd, "JGOTO") == 0) {
            // v39: joint-interpolated travel to a stored
            // point. Same DefineVector/Teach(ABS_XYZ_A) setup
            // as GOTO (the controller stores the point's
            // joint equivalent), but the move is MoveJoint:
            // the planner interpolates in JOINT space - each
            // axis takes the direct joint path instead of a
            // Cartesian straight line. For long pen-up travel
            // repositioning this is the smoother, faster
            // profile (the Cartesian constraint is what makes
            // MoveLinear slow down for the slowest projected
            // axis); it must never be used pen-down, where
            // the straight Cartesian line is the point.
            // Full settle wait + collision handling identical
            // to GOTO.
            long gx = 0, gy = 0, gz = 0, gpitch = 0, groll = 0;
            // v42: strict token parse (was sscanf) + the
            // mandatory gate BEFORE anything is taught -
            // JGOTO can no longer bypass the checks that
            // GOTO passes (the external reviews' main
            // finding).
            char *toks[8];
            int ntok = SplitTokens(line, toks, 8);
            long gv[5] = {0, 0, 0, 0, 0};
            bool gOk = (ntok == 6);
            for (int i = 0; i < 5 && gOk; i++)
                gOk = StrictLong(toks[i + 1], -2000000,
                                 2000000, &gv[i]);
            if (!gOk) {
                printf("REJECTED JGOTO: use JGOTO x_um y_um "
                       "z_um pitch_mdeg roll_mdeg "
                       "(integers).\n");
                fflush(stdout);
                continue;
            }
            gx = gv[0]; gy = gv[1]; gz = gv[2];
            gpitch = gv[3]; groll = gv[4];
            {
                long target5[5] = {gx, gy, gz, gpitch, groll};
                if (!ValidateTarget(target5, "JGOTO")) {
                    PrintPositionArray3(dll);
                    continue;
                }
                if (!RefuseZeroLength(getPos, target5,
                                      "JGOTO")) {
                    PrintPositionArray3(dll);
                    continue;
                }
            }
            if (!moveJoint) {
                printf("REJECTED JGOTO: MoveJoint export not "
                       "found in this DLL build; use GOTO.\n");
                fflush(stdout);
                continue;
            }
            printf("JGOTO %ld %ld %ld %ld %ld (joint-space, "
                   "%d%% speed)\n",
                   gx, gy, gz, gpitch, groll, speedPercent);
            fflush(stdout);

            LONG before = g_errorCount;
            int rDefine = defineVector((unsigned char)'A',
                                       vectorName, (short)1);
            printf("DefineVector('A',\"V1\",1): return=%d "
                   "(raw)\n", rDefine);
            fflush(stdout);
            PumpMessagesFor(500);
            long coords[5] = {gx, gy, gz, gpitch, groll};
            int rTeach = -999;
            if (g_errorCount == before) {
                rTeach = teach(vectorName, (short)1, coords,
                               (short)5, -32766L);
                printf("Teach(\"V1\",1,{%ld,%ld,%ld,%ld,%ld},"
                       "5,-32766): return=%d (raw)\n",
                       coords[0], coords[1], coords[2],
                       coords[3], coords[4], rTeach);
                fflush(stdout);
                PumpMessagesFor(500);
            }
            if (g_errorCount != before) {
                if (g_lastErrorCode == 561 ||
                    g_lastErrorCode == 911) {
                    printf("WARNING: %ld during JGOTO setup "
                           "tolerated; move NOT called.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                    PrintPositionArray3(dll);
                    continue;
                }
                printf("ERROR code=%ld during JGOTO setup. "
                       "Move NOT called. Session aborted.\n",
                       (long)g_lastErrorCode);
                fflush(stdout);
                PrintPositionArray3(dll);
                return false;
            }

            int rMove = moveJoint(vectorName, (short)1, NULL,
                                  (short)0);
            printf("MoveJoint(\"V1\",1,NULL,0): return=%d "
                   "(raw)\n", rMove);
            fflush(stdout);
            bool settled = WaitUntilSettled(getPos, coords,
                                            120000, "JGOTO");
            PrintPositionArray3(dll);
            if (g_collision) {
                printf("Session ended after COLLISION "
                       "during %s. Acknowledge, inspect the "
                       "arm, then restart.\n", "JGOTO");
                fflush(stdout);
                return false;
            }
            if (g_errorCount != before) {
                if (g_lastErrorCode == 561 ||
                    g_lastErrorCode == 911) {
                    printf("WARNING: %ld after JGOTO "
                           "tolerated.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                } else {
                    printf("ERROR code=%ld after JGOTO. "
                           "Session aborted.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                    return false;
                }
            } else if (!settled) {
                printf("JGOTO %ld %ld %ld %ld %ld FAILED: "
                       "settle check failed (SETTLE FAIL "
                       "above); the position is NOT "
                       "trusted.\n",
                       gx, gy, gz, gpitch, groll);
                fflush(stdout);
            } else {
                printf("JGOTO %ld %ld %ld %ld %ld done, no "
                       "error callback.\n",
                       gx, gy, gz, gpitch, groll);
                fflush(stdout);
            }
        } else if (jogMode && strcmp(cmd, "PATH") == 0) {
            // v35 PATH: continuous multi-point motion.
            // Header: PATH <n> <speed%> <pass_um>; then n
            // lines "PT x y z pitch roll [pass_um]" (absolute,
            // um / mdeg). v38: the optional 6th PT value is a
            // PER-POINT pass (0 = fine / full settle for
            // process points, >0 = via pass-through); when it
            // is absent the header pass_um applies. All points are taught as ABS_XYZ_A
            // into vector "VP" (dimension n); via points are
            // passed through with StreamWait pass-through
            // (no full stop), the final point gets the full
            // settle wait. Fallback: if a via pass fails,
            // settle at that point and continue (flagged
            // PATH FALLBACK). Any COLLISION ends the
            // session. See docs/v35-design.md.
            // v37: a via pass also triggers when the
            // distance stops decreasing (arm still moving,
            // closest <= 5mm) so corners blend; a closest
            // approach worse than 5mm prints PATH OVERSHOOT
            // and aborts the PATH with NO fallback.
            // v42: strict token parse (was sscanf).
            char *toks[6];
            int ntok = SplitTokens(line, toks, 6);
            long nPtsL = 0, pathSpeedL = 0, passUm = 0;
            if (ntok != 4 ||
                !StrictLong(toks[1], -1000000, 1000000,
                            &nPtsL) ||
                !StrictLong(toks[2], -1000000, 1000000,
                            &pathSpeedL) ||
                !StrictLong(toks[3], -100000000, 100000000,
                            &passUm)) {
                printf("REJECTED PATH: use PATH n(2-32) "
                       "speed(1-100) pass_um(500-50000).\n");
                fflush(stdout);
                continue;
            }
            int nPts = (int)nPtsL, pathSpeed = (int)pathSpeedL;
            if (nPts < 2 || nPts > 32 ||
                pathSpeed < 1 || pathSpeed > 100 ||
                passUm < 500 || passUm > 50000) {
                printf("REJECTED PATH: use PATH n(2-32) "
                       "speed(1-100) pass_um(500-50000).\n");
                fflush(stdout);
                continue;
            }
            long pts[32][5];
            long ptsPass[32];
            bool okPts = true;
            for (int i = 0; i < nPts; i++) {
                char pline[256];
                if (!fgets(pline, sizeof(pline), stdin)) {
                    printf("REJECTED PATH: missing PT line "
                           "%d (EOF).\n", i + 1);
                    fflush(stdout);
                    return false;
                }
                for (int j = 0; pline[j]; j++)
                    pline[j] = (char)toupper(
                        (unsigned char)pline[j]);
                long v[5] = {0, 0, 0, 0, 0};
                long vpass = passUm;
                // v42: strict token parse (was sscanf).
                // pp keeps the old meaning: 5 = five
                // values, no per-point pass; 6 = pass too.
                char pcopy[256];
                strncpy(pcopy, pline, sizeof(pcopy) - 1);
                pcopy[sizeof(pcopy) - 1] = '\0';
                char *ptoks[9];
                int pntok = SplitTokens(pcopy, ptoks, 9);
                int pp = -1;
                if ((pntok == 6 || pntok == 7) &&
                    strcmp(ptoks[0], "PT") == 0) {
                    bool vOk = true;
                    for (int k = 0; k < 5 && vOk; k++)
                        vOk = StrictLong(ptoks[k + 1],
                                         -2000000, 2000000,
                                         &v[k]);
                    if (vOk && pntok == 7)
                        vOk = StrictLong(ptoks[6], 0,
                                         50000, &vpass);
                    if (vOk) pp = (pntok == 7) ? 6 : 5;
                }
                if (pp != 5 && pp != 6) {
                    printf("REJECTED PATH: bad PT line %d: "
                           "%s", i + 1, pline);
                    fflush(stdout);
                    okPts = false;
                    break;
                }
                if (pp == 6 && vpass != 0 &&
                    (vpass < 500 || vpass > 50000)) {
                    printf("REJECTED PATH: bad per-point pass "
                           "on PT line %d (0 or 500-50000).\n",
                           i + 1);
                    fflush(stdout);
                    okPts = false;
                    break;
                }
                for (int k = 0; k < 5; k++) pts[i][k] = v[k];
                ptsPass[i] = (pp == 6) ? vpass : passUm;
            }
            if (!okPts) continue;
            // v42 gate: validate the WHOLE path before the
            // first point is taught or moved - a bad point
            // late in the path can no longer leave a
            // half-executed trajectory behind (external
            // review finding).
            for (int i = 0; i < nPts; i++) {
                if (!ValidateTarget(pts[i], "PATH")) {
                    printf("REJECTED PATH: point %d failed "
                           "the v42 gate; PATH NOT run.\n",
                           i + 1);
                    fflush(stdout);
                    okPts = false;
                    break;
                }
            }
            if (!okPts) continue;
            // v43: no zero-length segment anywhere in the
            // path - current->first or point->point under
            // 0.3mm is the same error-586 case as a
            // zero-length GOTO.
            {
                long prev5[5];
                ReadPosition5(getPos, prev5);
                for (int i = 0; i < nPts && okPts; i++) {
                    double dx = (double)(pts[i][0] - prev5[0]);
                    double dy = (double)(pts[i][1] - prev5[1]);
                    double dz = (double)(pts[i][2] - prev5[2]);
                    double segUm = sqrt(dx * dx + dy * dy +
                                        dz * dz);
                    if (segUm < 300.0) {
                        printf("REJECTED PATH (v43 guard): "
                               "point %d is %.2fmm from the "
                               "previous point - a "
                               "zero-length segment risks "
                               "DLL error 586; PATH NOT "
                               "run.\n",
                               i + 1, segUm / 1000.0);
                        fflush(stdout);
                        okPts = false;
                        break;
                    }
                    for (int k = 0; k < 5; k++)
                        prev5[k] = pts[i][k];
                }
            }
            if (!okPts) continue;
            printf("PATH %d points at %d%% speed, pass "
                   "%ldum (v38: per-point pass on PT lines)\n",
                   nPts, pathSpeed, passUm);
            for (int i = 0; i < nPts; i++) {
                printf("PATH PT %d pass=%ldum%s\n", i + 1,
                       ptsPass[i],
                       ptsPass[i] == 0 ? " (fine)" : "");
            }
            fflush(stdout);

            LONG before = g_errorCount;
            char pathVec[] = "VP";
            int rDefine = defineVector((unsigned char)'A',
                                       pathVec, (short)nPts);
            printf("DefineVector('A',\"VP\",%d): return=%d "
                   "(raw)\n", nPts, rDefine);
            fflush(stdout);
            PumpMessagesFor(500);
            bool setupOk = true;
            for (int i = 0; i < nPts; i++) {
                if (g_errorCount != before) {
                    setupOk = false;
                    break;
                }
                int rTeach = teach(pathVec, (short)(i + 1),
                                   pts[i], (short)5, -32766L);
                printf("Teach(\"VP\",%d,{%ld,%ld,%ld,%ld,"
                       "%ld},5,-32766): return=%d (raw)\n",
                       i + 1, pts[i][0], pts[i][1], pts[i][2],
                       pts[i][3], pts[i][4], rTeach);
                fflush(stdout);
                PumpMessagesFor(300);
            }
            if (!setupOk || g_errorCount != before) {
                if (g_lastErrorCode == 561 ||
                    g_lastErrorCode == 911) {
                    printf("WARNING: %ld during PATH setup "
                           "tolerated; PATH NOT run.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                    PrintPositionArray3(dll);
                    continue;
                }
                printf("ERROR code=%ld during PATH setup. "
                       "PATH NOT run. Session aborted.\n",
                       (long)g_lastErrorCode);
                fflush(stdout);
                PrintPositionArray3(dll);
                return false;
            }
            {
                int rSp = speed((unsigned char)'A',
                                (long)pathSpeed);
                printf("Speed('A',%d) for PATH: return=%d "
                       "(raw)\n", pathSpeed, rSp);
                if (speedLinFn) {
                    int rSl = speedLinFn((unsigned char)'A',
                                         (long)pathSpeed);
                    printf("SpeedLin('A',%d) for PATH: "
                           "return=%d (raw)\n",
                           pathSpeed, rSl);
                }
                fflush(stdout);
                PumpMessagesFor(300);
            }
            bool pathOk = true;
            for (int i = 0; i < nPts; i++) {
                bool last = (i == nPts - 1);
                int rMove = moveLinear(pathVec, (short)(i + 1),
                                       NULL, (short)0);
                printf("MoveLinear(\"VP\",%d,NULL,0): "
                       "return=%d (raw)\n", i + 1, rMove);
                fflush(stdout);
                if (rMove == 0) {
                    // possibly 911 (previous segment still
                    // finishing): wait, retry once.
                    PumpMessagesFor(1000);
                    rMove = moveLinear(pathVec, (short)(i + 1),
                                       NULL, (short)0);
                    printf("MoveLinear(\"VP\",%d,NULL,0) "
                           "retry: return=%d (raw)\n",
                           i + 1, rMove);
                    fflush(stdout);
                }
                if (!last) {
                    long closest = -1;
                    bool viaOvershoot = false;
                    // v38: per-point pass. 0 = FINE: a process
                    // point (e.g. the touch point) gets the
                    // full settle wait, never a pass-through.
                    bool passed;
                    if (ptsPass[i] == 0) {
                        passed = WaitUntilSettled(
                            getPos, pts[i], 120000, "PATH");
                        closest = 0;
                    } else {
                        passed = StreamWait(
                            getPos, pts[i], 60000, "PATH",
                            ptsPass[i], &closest, &viaOvershoot);
                    }
                    printf("PATH VIA %d closest=%ldum\n",
                           i + 1, closest);
                    fflush(stdout);
                    if (g_collision) { pathOk = false; break; }
                    if (viaOvershoot) {
                        // v37: the arm missed this via point
                        // by more than 5mm. Abort the PATH -
                        // NO settle fallback: continuing (or
                        // redrawing through the missed point)
                        // would draw a wrong line.
                        printf("PATH OVERSHOOT at point %d\n",
                               i + 1);
                        fflush(stdout);
                        pathOk = false;
                        break;
                    }
                    if (!passed) {
                        printf("PATH FALLBACK settle-at-point "
                               "%d\n", i + 1);
                        fflush(stdout);
                        bool s2 = WaitUntilSettled(
                            getPos, pts[i], 60000, "PATH");
                        if (g_collision) {
                            pathOk = false;
                            break;
                        }
                        if (!s2) {
                            printf("PATH FAIL at point %d\n",
                                   i + 1);
                            fflush(stdout);
                            pathOk = false;
                            break;
                        }
                    }
                } else {
                    bool settled = WaitUntilSettled(
                        getPos, pts[i], 120000, "PATH");
                    if (g_collision) { pathOk = false; break; }
                    if (!settled) {
                        printf("PATH FAIL at final point\n");
                        fflush(stdout);
                        pathOk = false;
                    }
                }
                if (g_errorCount != before &&
                    g_lastErrorCode != 561 &&
                    g_lastErrorCode != 911) {
                    printf("ERROR code=%ld during PATH. "
                           "Session aborted.\n",
                           (long)g_lastErrorCode);
                    fflush(stdout);
                    PrintPositionArray3(dll);
                    return false;
                }
            }
            // restore the session speed
            speed((unsigned char)'A', (long)speedPercent);
            if (speedLinFn)
                speedLinFn((unsigned char)'A',
                           (long)speedPercent);
            PumpMessagesFor(300);
            if (g_collision) {
                printf("Session ended after COLLISION "
                       "during PATH. Acknowledge, inspect "
                       "the arm, then restart.\n");
                fflush(stdout);
                return false;
            }
            printf(pathOk ? "PATH DONE\n" : "PATH FAIL\n");
            fflush(stdout);
            PrintPositionArray3(dll);
        } else {
            printf("UNKNOWN COMMAND: %s (use MOVE dx dy dz / "
                   "OPEN / CLOSE / STATUS / %sQUIT)\n", cmd,
                   jogMode ? "MARK / PITCH / GOTO / " : "");
            fflush(stdout);
        }
    }
    printf("%s stdin closed (EOF). Exiting.\n",
           jogMode ? "Bridge-jog" : "Bridge-arm");
    fflush(stdout);
    return true;
}

// v25 bridge-record: read-only position recorder. The robot is
// moved by the user with the teach pendant, outside this DLL
// session. This loop only polls GetCurrentPosition when asked.
// It resolves no Control/Home/Speed/motion export, prints
// READY once GetCurrentPosition is available, and never aborts
// on a DLL error callback (the point is simply not emitted).
static bool RecordLoop(HMODULE dll) {
    GetCurrentPositionFn getPos = (GetCurrentPositionFn)GetProcAddress(
        dll, "?GetCurrentPosition@@YAHPAY07J00@Z");
    printf("Bridge-record exports: GetCurrentPosition=%s\n",
           getPos ? "found" : "NOT FOUND");
    fflush(stdout);
    if (!getPos) {
        printf("ERROR bridge-record export missing. "
               "No position can be recorded.\n");
        fflush(stdout);
        return false;
    }

    printf("READY\n");
    fflush(stdout);

    char line[512];
    while (fgets(line, sizeof(line), stdin)) {
        char cmdRaw[64] = {0};
        char nameRaw[128] = {0};
        char extra = 0;
        int parsed = sscanf(line, "%63s %127s %c",
                            cmdRaw, nameRaw, &extra);
        if (parsed < 1) continue;

        char cmd[64];
        int ci = 0;
        for (; cmdRaw[ci] && ci < 63; ci++)
            cmd[ci] = (char)toupper((unsigned char)cmdRaw[ci]);
        cmd[ci] = 0;

        if (strcmp(cmd, "QUIT") == 0) {
            if (parsed != 1) {
                printf("ERROR: use QUIT with no arguments.\n");
                fflush(stdout);
                continue;
            }
            printf("BYE\n");
            fflush(stdout);
            return true;
        }

        bool isMark = (strcmp(cmd, "MARK") == 0);
        bool isStatus = (strcmp(cmd, "STATUS") == 0);
        if (!isMark && !isStatus) {
            printf("ERROR: unknown command '%s' "
                   "(use MARK <name> / STATUS / QUIT).\n", cmdRaw);
            fflush(stdout);
            continue;
        }
        if (isMark && parsed != 2) {
            printf("ERROR: use MARK <name> with exactly one "
                   "point name (no spaces).\n");
            fflush(stdout);
            continue;
        }
        if (isStatus && parsed != 1) {
            printf("ERROR: use STATUS with no arguments.\n");
            fflush(stdout);
            continue;
        }

        LONG errorsBefore = g_errorCount;
        long a[8], b[8], c[8];
        for (int i = 0; i < 8; i++) a[i] = b[i] = c[i] = -999999;
        int r = getPos(&a, &b, &c);
        // Give any error callback a brief chance to arrive.
        PumpMessagesFor(200);
        if (g_errorCount != errorsBefore) {
            printf("ERROR code=%ld during %s (see above); "
                   "point NOT recorded.\n",
                   (long)g_lastErrorCode, cmd);
            fflush(stdout);
            continue;
        }

        // POINT [name] <array3 csv> <array2 csv>; array3 is
        // XYZ/pitch/roll and array2 is the joint array, raw
        // DLL units (micrometres / thousandths of a degree).
        printf("POINT");
        if (isMark) printf(" %s", nameRaw);
        printf(" ");
        for (int i = 0; i < 8; i++)
            printf("%s%ld", i ? "," : "", c[i]);
        printf(" ");
        for (int i = 0; i < 8; i++)
            printf("%s%ld", i ? "," : "", b[i]);
        printf(" (GetCurrentPosition return=%d)\n", r);
        fflush(stdout);
    }
    printf("Bridge-record stdin closed (EOF). Exiting.\n");
    fflush(stdout);
    return true;
}

int main(int argc, char **argv) {
    short mode = 2; // INIT_MODE_SIMULAT
    const char *modeName = "SIMULATION";
    bool gripper = false;
    bool arm = false;
    bool tour = false;
    bool live = false;
    bool bridge = false;
    bool bridgeArm = false;
    bool bridgeRecord = false;
    bool bridgeJog = false;
    int bridgeSpeed = 10; // bridge-arm speed %, clamp 1-100
    int bridgeHomeSpeed = 10; // v34 bridge-jog homing speed %,
                              // clamp 1-100, default 10
    if (argc > 1 && strcmp(argv[1], "online") == 0) {
        mode = 1; // INIT_MODE_ONLINE
        modeName = "ONLINE (real robot)";
    } else if (argc > 1 && strcmp(argv[1], "gripper") == 0) {
        mode = 1; // INIT_MODE_ONLINE
        modeName = "GRIPPER (real robot, gripper motion)";
        gripper = true;
    } else if (argc > 1 && strcmp(argv[1], "arm") == 0) {
        mode = 1; // INIT_MODE_ONLINE
        modeName = "ARM (real robot, first arm move +20mm Z)";
        arm = true;
    } else if (argc > 1 && strcmp(argv[1], "tour") == 0) {
        mode = 1; // INIT_MODE_ONLINE
        modeName = "TOUR (real robot, 4 relative moves and back)";
        arm = true;
        tour = true;
    } else if (argc > 1 && strcmp(argv[1], "live") == 0) {
        mode = 1; // INIT_MODE_ONLINE
        modeName = "LIVE (real robot, tour + live joint/XYZ poll)";
        arm = true;
        tour = true;
        live = true;
    } else if (argc > 1 && strcmp(argv[1], "bridge") == 0) {
        mode = 1; // INIT_MODE_ONLINE
        modeName = "BRIDGE (real robot, gripper stdin commands)";
        bridge = true;
    } else if (argc > 1 && strcmp(argv[1], "bridge-arm") == 0) {
        mode = 1; // INIT_MODE_ONLINE
        modeName = "BRIDGE-ARM (real robot, Home + MOVE/gripper stdin)";
        bridgeArm = true;
        // v42: strict argv parse (was atoi, which silently
        // mapped garbage to 0).
        if (argc > 2) {
            long v = 0;
            if (StrictLong(argv[2], 1, 100, &v))
                bridgeSpeed = (int)v;
        }
    } else if (argc > 1 && strcmp(argv[1], "bridge-record") == 0) {
        mode = 1; // INIT_MODE_ONLINE
        modeName = "BRIDGE-RECORD (real robot, read-only point recorder)";
        bridgeRecord = true;
    } else if (argc > 1 && strcmp(argv[1], "bridge-jog") == 0) {
        mode = 1; // INIT_MODE_ONLINE
        modeName = "BRIDGE-JOG (real robot, Home + jog/MARK stdin)";
        bridgeJog = true;
        // v42: strict argv parse (was atoi).
        if (argc > 2) {
            long v = 0;
            if (StrictLong(argv[2], 1, 100, &v))
                bridgeSpeed = (int)v;
        }
        if (argc > 3) {
            long v = 0;
            if (StrictLong(argv[3], 1, 100, &v))
                bridgeHomeSpeed = (int)v;
        }
    }

    printf("SCORBOT USBC.dll native probe v43, mode=%s (sMode=%d)\n",
           modeName, mode);
    if (bridgeRecord) {
        printf("BRIDGE-RECORD: read-only point recorder. "
               "Initialization ONLY: no Control, no Home, no "
               "Speed and no motion commands in this mode.\n");
        printf("Move the robot yourself with the teach pendant. "
               "Stdin commands MARK <name> / STATUS / QUIT.\n");
        printf("Keep your hand on the pendant emergency stop "
               "and use low pendant speed while jogging.\n");
    } else if (bridgeJog) {
        printf("BRIDGE-JOG: Control('A',1), Home('&') at %d%% "
               "first (only gripper error 561 tolerated), then "
               "Speed %d%%, then READY.\n",
               bridgeHomeSpeed, bridgeSpeed);
        printf("Homing speed: %d%% / Motion speed: %d%% (v37)\n",
               bridgeHomeSpeed, bridgeSpeed);
        printf("Stdin commands MOVE dx dy dz (mm, clamped "
               "+-30) / PITCH delta_mdeg (clamped +-30000) / "
               "GOTO x_um y_um z_um pitch_mdeg roll_mdeg "
               "(absolute) / "
               "OPEN / CLOSE / STATUS / MARK / QUIT. "
               "MARK prints POINT <array3 csv> | <array2 csv>.\n");
        printf("After each MOVE/PITCH/GOTO the bridge waits "
               "until the arm settles at the target, printing "
               "[live] position lines every 100ms (v35 stream). "
               "If the DLL has ShowTorque, the [live] lines "
               "also carry TQ= raw torque values (units "
               "unknown).\n");
        printf("PATH (v37): via points pass through without "
               "a stop (within pass_um, or when the distance "
               "stops decreasing with closest <= 5mm); a "
               "closest approach worse than 5mm aborts the "
               "PATH with PATH OVERSHOOT.\n");
        printf("Area must be clear, hand near the red stop. "
               "Ctrl+C now to abort.\n");
        printf("No SetHome/Stop call in this program.\n");
    } else if (bridgeArm) {
        printf("BRIDGE-ARM: Control('A',1), Home('&') at 10%% "
               "first (only gripper error 561 tolerated), then "
               "Speed %d%%, then READY.\n", bridgeSpeed);
        printf("Stdin commands MOVE dx dy dz (mm, clamped "
               "+-20) / OPEN / CLOSE / STATUS / QUIT.\n");
        printf("After each MOVE the bridge waits until the "
               "arm settles at the target, printing [live] "
               "position lines every 100ms (v37).\n");
        printf("Area must be clear, hand near the red stop. "
               "Ctrl+C now to abort.\n");
        printf("No SetHome/Stop call in this program.\n");
    } else if (bridge) {
        printf("BRIDGE: gripper only. Stdin commands OPEN / "
               "CLOSE / STATUS / QUIT, one per line.\n");
        printf("No Control/Home/arm motion in bridge mode. "
               "Area clear, hand near the red stop.\n");
    } else if (gripper) {
        printf("FIRST MOTION: gripper open, wait, gripper close. "
               "Nothing else moves.\n");
        printf("Area must be clear, hand near the red stop. "
               "Ctrl+C now to abort.\n");
        printf("Control/Speed NOT called in gripper mode.\n");
    } else if (arm && live) {
        printf("LIVE: tour square, joint angles + XYZ polled "
               "every 100ms during moves, 500ms during homing.\n");
        printf("Home('&') first (only gripper error 561 "
               "tolerated), Speed 10%%, Control('A',1).\n");
        printf("Area must be clear, hand near the red stop. "
               "Ctrl+C now to abort.\n");
        printf("No SetHome/Stop call in this program.\n");
    } else if (arm && tour) {
        printf("TOUR: Home('&') all axes first (only gripper "
               "error 561 tolerated), then +20mm Z, +30mm Y, "
               "-20mm Z, -30mm Y relative, Speed 10%%, "
               "Control('A',1). Ends back near home.\n");
        printf("Area must be clear, hand near the red stop. "
               "Ctrl+C now to abort.\n");
        printf("No SetHome/Stop call in this program.\n");
    } else if (arm) {
        printf("ARM MOVE: Home('&') all axes first (only gripper "
               "error 561 tolerated), then +20mm Z relative, "
               "Speed 10%%, Control('A',1).\n");
        printf("Area must be clear, hand near the red stop. "
               "Ctrl+C now to abort.\n");
        printf("No SetHome/Stop call in this program.\n");
    } else {
        printf("Read-only status only. No motion in this mode.\n");
    }
    fflush(stdout);

    HMODULE dll = LoadLibraryA("USBC.dll");
    if (!dll) {
        printf("LoadLibraryA(USBC.dll) FAILED, GetLastError=%lu\n",
               GetLastError());
        printf("Run probe.exe from the folder containing USBC.dll.\n");
        return 2;
    }
    printf("USBC.dll loaded OK.\n");

    Init3 init = (Init3)GetProcAddress(
        dll, "?Initialization@@YAHFP6AXPAX@Z1@Z");
    if (!init) {
        printf("Initialization export NOT FOUND, GetLastError=%lu\n",
               GetLastError());
        return 2;
    }

    g_startTick = GetTickCount();
    printf("Calling Initialization(%d, fnInitEnd, fnErrMessage) ...\n", mode);
    fflush(stdout);
    int ret = init(mode, &OnInitEnd, &OnError);
    printf("Initialization return value = %d\n", ret);
    fflush(stdout);

    // Pump Windows messages up to 20 seconds, like the vendor dialog.
    DWORD deadline = GetTickCount() + 20000;
    while (!g_initEnd && !g_error && GetTickCount() < deadline) {
        MSG msg;
        while (PeekMessageA(&msg, NULL, 0, 0, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
        Sleep(10);
    }

    int exitCode;
    if (g_initEnd) {
        printf("RESULT: fnInitEnd fired. Initialization SUCCEEDED.\n");
        exitCode = 0;
        PrintReadOnlyStatus(dll);
        if (bridgeRecord) {
            bool ok = RecordLoop(dll);
            if (!ok) exitCode = 1;
            printf("\nBRIDGE-RECORD DONE.\n");
        } else if (bridgeArm || bridgeJog) {
            bool ok = BridgeArmLoop(dll, bridgeSpeed, bridgeJog,
                                    bridgeJog ? bridgeHomeSpeed
                                              : 10);
            StopTorqueMonitor();
            StopPositErrMonitor();
            if (!ok) exitCode = 1;
            printf("\n%s DONE.\n", bridgeJog ? "BRIDGE-JOG" : "BRIDGE-ARM");
        } else if (bridge) {
            bool ok = BridgeLoop(dll);
            if (!ok) exitCode = 1;
            printf("\nBRIDGE DONE.\n");
        } else if (arm) {
            bool moved = ArmMove(dll, tour, live);
            PrintReadOnlyStatus(dll);
            if (!moved) exitCode = 1;
            printf("\n%s DONE. Send this output back and "
                   "say what the arm physically did.\n",
                   live ? "LIVE TEST" : (tour ? "TOUR TEST" : "ARM TEST"));
        } else if (gripper) {
            printf("\nGripper opens in 3 seconds...\n");
            fflush(stdout);
            PumpMessagesFor(3000);
            bool opened = GripperPhase(dll, "OpenGripper",
                                       "?OpenGripper@@YAHXZ");
            bool closed = GripperPhase(dll, "CloseGripper",
                                       "?CloseGripper@@YAHXZ");
            PrintReadOnlyStatus(dll);
            if (!opened || !closed) exitCode = 1;
            printf("\nGRIPPER TEST DONE. Send this output back and "
                   "say what the gripper physically did.\n");
        } else {
            printf("\nSTOP HERE. Send this output back before "
                   "anything else.\n");
        }
    } else if (g_error) {
        printf("RESULT: fnErrMessage fired. Initialization FAILED.\n");
        exitCode = 1;
    } else {
        printf("RESULT: NO callback within 20 seconds. UNKNOWN.\n");
        exitCode = 1;
    }
    fflush(stdout);

    CloseFn closeFn = (CloseFn)GetProcAddress(dll, "?CloseUSBC@@YAXXZ");
    if (closeFn) {
        closeFn();
        printf("CloseUSBC done.\n");
    } else {
        printf("CloseUSBC export not found; skipped.\n");
    }
    if (bridgeRecord && g_initEnd)
        printf("Probe finished. Bridge-record mode: positions "
               "were only read; the robot was not asked to move "
               "by this program.\n");
    else if (bridgeJog && g_initEnd)
        printf("Probe finished. Bridge-jog mode: see above "
               "for homing, MOVE and MARK results.\n");
    else if (bridgeArm && g_initEnd)
        printf("Probe finished. Bridge-arm mode: see above "
               "for homing and MOVE results.\n");
    else if (bridge && g_initEnd)
        printf("Probe finished. Bridge mode: only the gripper "
               "was asked to move.\n");
    else if (arm && g_initEnd)
        printf("Probe finished. %s mode: see above for whether "
               "MoveLinear was called.\n", live ? "Live" : (tour ? "Tour" : "Arm"));
    else if (gripper && g_initEnd)
        printf("Probe finished. Only the gripper was asked to move.\n");
    else
        printf("Probe finished. The robot was not asked to move.\n");
    return exitCode;
}
