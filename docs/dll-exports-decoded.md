# USBC.dll exports decoded (SCORBOT-ER 4u)

Source of truth: Maysam's own diagnostic run, 25 Dec 2026, on his Windows 11
laptop. `USBC.dll` at `C:\Intelitek\SCORBASE\BIN\USBC.dll`, x86 (32-bit),
548,568 bytes, **120 exports**, MSVC C++ mangled names. Python 3.12 32-bit
is installed on that laptop (verified: bitness check printed `32`).

Every signature below was demangled with `llvm-undname` (LLVM 23) from the
exact mangled names in that export list — not guessed from the name alone.
So **signature confidence is high** for all rows. **Meaning confidence is a
different thing**: what each parameter *means*, what the return codes mean,
and what call sequence is required were mostly **unknown** until a USBC.dll
function reference was found on 25 Dec 2026 (`USBC-document.pdf`, via
theoldrobots.com). That reference documents `Initialization` semantics (see
the dedicated section below); most other functions' meanings are still
unverified. That distinction is the whole point of this document.

Calling convention: every function below is `__cdecl`. In ctypes that means
`ctypes.CDLL`, **not** `ctypes.WinDLL` (which is `__stdcall`). Using the
wrong one corrupts the stack.

## MSVC type codes used in these names

| Code | Meaning | Code | Meaning |
|---|---|---|---|
| `H` | `int` | `PAD` | `char *` |
| `F` | `short` | `PAH` | `int *` |
| `E` | `unsigned char` | `PAK` | `unsigned long *` |
| `J` | `long` | `PAX` | `void *` |
| `K` | `unsigned long` | `PAY07J` | `long (*)[8]` (pointer to array of 8 longs) |
| `N` | `double` | `P6AXPAX@Z` | `void (__cdecl *)(void *)` (callback) |
| `X` | `void` | digit `0`/`1` | back-reference to an earlier argument type |

Example: `?MoveLinear@@YAHPADF0F@Z` = `YA` (__cdecl function), return `H`
(int), params `PAD` (char*), `F` (short), `0` (same as first param, char*),
`F` (short).

## Decoded key exports

| Mangled name | Decoded C++ signature | Signature confidence | Meaning / safety |
|---|---|---|---|
| `?GetVersion@@YAHPAK@Z` | `int __cdecl GetVersion(unsigned long *)` | High (demangled) | Read-only getter, out-param. Version encoding unknown. **Probe calls this.** |
| `?GetUSBDeviceNumber@@YAHPAH@Z` | `int __cdecl GetUSBDeviceNumber(int *)` | High | Read-only getter, out-param. Meaning of the number unknown. **Probe calls this.** |
| `?IsOnLineOk@@YAHXZ` | `int __cdecl IsOnLineOk(void)` | High | Read-only status. Return-code meaning unknown (1 = ok? 0 = ok?). **Probe calls this.** |
| `?IsEmergency@@YAHXZ` | `int __cdecl IsEmergency(void)` | High | Read-only status. Return-code meaning unknown. **Probe calls this.** |
| `?GetMode@@YAFXZ` | `short __cdecl GetMode(void)` | High | Read-only status. Mode values unknown. **Probe calls this.** |
| `?Initialization@@YAHFP6AXPAX@Z1@Z` | `int __cdecl Initialization(short, void (__cdecl *)(void *), void (__cdecl *)(void *))` | High | 3-arg overload: `Initialization(sMode, fnInitEnd, fnErrMessage)`. Semantics now documented — see Initialization section below. Not used by the probe (4-arg overload preferred, explicit system type). |
| `?Initialization@@YAHFFP6AXPAX@Z1@Z` | `int __cdecl Initialization(short, short, void (__cdecl *)(void *), void (__cdecl *)(void *))` | High | 4-arg overload: `Initialization(sMode, sSystemType, fnInitEnd, fnErrMessage)`. **Init probe calls this in simulation mode (sMode=2, sSystemType=41).** Online mode (sMode=1) only behind an explicit `--online` flag, not to be used until simulation output is reviewed. |
| `?Home@@YAHEP6AXPAX@Z@Z` | `int __cdecl Home(unsigned char, void (__cdecl *)(void *))` | High | **Motion.** Unsigned char unknown (axis mask? all-axes flag?); callback probably progress/completion, unverified. |
| `?OpenGripper@@YAHXZ` | `int __cdecl OpenGripper(void)` | High | **Motion/energise.** No parameters — nothing to limit speed or force with. |
| `?CloseGripper@@YAHXZ` | `int __cdecl CloseGripper(void)` | High | **Motion/energise.** Same. |
| `?Stop@@YAHE@Z` | `int __cdecl Stop(unsigned char)` | High | Unsigned char unknown (axis mask? stop type?). Software stop only; the physical red stop is the real emergency stop. Not called by the probe. |
| `?Speed@@YAHEJ@Z` | `int __cdecl Speed(unsigned char, long)` | High | Unsigned char + long unknown (axis/group? percent? mm/s? encoder units?). A wrong guess could set a dangerous speed. |
| `?MoveLinear@@YAHPADF0F@Z` | `int __cdecl MoveLinear(char *, short, char *, short)` | High | **Motion — and see the warning below.** Two strings + two shorts: this is named-point/vector motion, not raw XYZ. |
| `?GetCurrentPosition@@YAHPAY07J00@Z` | `int __cdecl GetCurrentPosition(long (*)[8], long (*)[8], long (*)[8])` | High | Read-only in shape (three out-arrays of 8 longs). **Init probe calls this after Initialization** and prints raw values only: what the three arrays hold (joint angles? XYZ? encoder counts?) and their units/scaling are still unknown. |
| `?CloseUSBC@@YAXXZ` | `void __cdecl CloseUSBC(void)` | High | Teardown: releases the single allowed connection. **Init probe calls this** at the end (also after timeout/error) so Scorbase can connect again. The read-only probe does not call it — it never opened a session. |
| `?MyPumpMessages@@YAHXZ` | `int __cdecl MyPumpMessages(void)` | High | Documented as `bool`. Strong hint the DLL posts Windows messages and expects the host app to pump them; init callbacks may only be delivered while pumping. **Init probe (v4) calls this every ~50 ms while waiting for the init callback.** |
| `?GetParameterFolder@@YAHPAD@Z` | `int __cdecl GetParameterFolder(char *)` | High | Read-only in shape: writes the PAR parameter-folder path into a caller buffer (probe uses 512 bytes). **Init probe (v4) calls this after Initialization** to verify the ini chain resolved. |
| `?WaitUSBCCommunication@@YAHXZ` | `int __cdecl WaitUSBCCommunication(void)` | High | Unknown blocking behaviour — could hang the calling thread. Not called by the probe. |
| `?Control@@YAHEH@Z` | `int __cdecl Control(unsigned char, int)` | High | **Do not call.** Both parameters' meanings unknown; name suggests enabling/disabling control (possibly servo power). |
| `?SetHome@@YAHE@Z` | `int __cdecl SetHome(unsigned char)` | High | **Do not call.** Probably *defines* the current position as home — calling it casually could corrupt the robot's reference position. |

## Initialization semantics (documented 25 Dec 2026)

Source: USBC.dll function reference `USBC-document.pdf` (theoldrobots.com),
found 25 Dec 2026. This resolves the biggest unknown from the first version
of this document. Documented signature:

```cpp
bool Initialization(short sMode [, short sSystemType],
                    CallBackFun fnInitEnd, CallBackFun fnErrMessage);
```

(The mangled name demangles the return as `int`; the reference says `bool`.
The probe declares `c_int` and prints the raw value without interpreting it.)

- **`sMode`**: `0` = default, `1` = online (real robot), `2` = simulation.
  In simulation mode the DLL can be used **as if the robot is online and
  homed**, without contacting real hardware — this is what makes a safe
  first Initialization test possible.
- **`sSystemType`** (4-arg overload only): `0` = auto-detect, `41` = ER4USB
  (the SCORBOT-ER 4u USB controller). The probe passes `41` explicitly
  rather than relying on auto-detect.
- **`fnInitEnd`**: called with a `ConfigData*` when initialization
  **succeeds**.
- **`fnErrMessage`**: called with an `ErrorInfo*` when initialization
  **fails**.
- **The return value alone does not prove success.** Only the `fnInitEnd`
  callback does. Wrap the call with a timeout (reference suggests ~5 s;
  the probe waits up to 8 s) and treat "no callback" as unknown/failure,
  never as success.
- **Only one connection is allowed.** Scorbase must be closed before the
  bridge/probe initializes, and `CloseUSBC()` releases the connection
  afterwards.

Still unverified: the `ConfigData` and `ErrorInfo` struct layouts (the
probe prints the callback pointer addresses only and does not dereference
them), which thread the callbacks fire on, and whether a Windows message
pump (`MyPumpMessages` export) is needed for callbacks to arrive in a
console Python process. The first simulation run (below) did not answer
the pump question because it waited without pumping; the v4 probe pumps.

### Config files and message pump (added after first simulation run)

Per the reference: **`usbc.ini` must sit with `usbc.dll`**; it tells the
DLL where `er4conf.ini` and the log file are, and **`er4conf.ini`**
points to the **PAR parameter folders**. If the DLL resolves these
relative to the process working directory, a probe run from the package
folder never finds them and Initialization can silently never complete.
The v4 probe therefore `os.chdir()`s into the DLL's folder
(`C:\Intelitek\SCORBASE\BIN`) before loading the DLL, prints the working
directory, and lists `usbc.ini` / `er4conf.ini` presence there (names
only). It also calls `GetParameterFolder(char[512])` after the init
attempt so the resolved PAR path is visible in the output.

**Message pump:** `MyPumpMessages()` (bool, no args) exists precisely
because the DLL posts Windows messages; in a GUI host (Scorbase) the
message loop delivers them, in a console Python process nothing pumps
unless we call it. The v4 wait loop calls it every ~50 ms for up to
10 s and prints the call count.

**`IsOnLineOk` in simulation:** returns false/0 by design — no real
controller is online in simulation mode. Do not read it as an init
failure; `fnInitEnd` remains the success criterion.

### Probe evidence so far

Read-only probe on Maysam's laptop, 25 Dec 2026 (before any
Initialization): DLL loads cleanly in 32-bit Python, no crash, and the
getters return `0` with out-values `0` / `-1` (`GetVersion` → 0/0,
`GetUSBDeviceNumber` → 0/-1, `IsOnLineOk` → 0, `IsEmergency` → 0,
`GetMode` → 0). Interpretation: the getters need an initialised session
first; pre-init zeros are expected, not a fault.

First simulation init run on Maysam's laptop, 25 Dec 2026 (v3 probe,
no pumping, working directory = package folder): `Initialization(2, 41,
...)` returned `0`, **no callback fired within 8 s**, and all getters
still returned `0` / `-1` with `GetCurrentPosition` arrays all zero.
`CloseUSBC()` completed cleanly. Interpretation: init never completed —
consistent with either the ini files not being found from the package
folder, callbacks needing `MyPumpMessages` pumping, or both. Not a
crash and not evidence against the documented semantics.

Next step: re-run `bridge/init_probe.py` **v4** in simulation mode
(still default; `--online` must not be used yet). V4 chdirs into the
DLL folder, lists `usbc.ini`/`er4conf.ini`, pumps `MyPumpMessages`
every ~50 ms for up to 10 s, then re-runs the read-only getters plus
`GetParameterFolder` and `GetCurrentPosition`, then `CloseUSBC()`.
No Home/Move/gripper/Control/Stop call exists in that script.

## Warning: MoveLinear is named-point motion, not raw XYZ

`MoveLinear(char *, short, char *, short)` takes **two strings**, not three
coordinates. Together with other exports in the full list — `Here`,
`Teach`, `AddPoints`, `SavePoints`, `DeletePoint`, `DefineVector`,
`MoveJoint(char *, short, char *, short)`,
`MoveCircularVect(char *, short, short, char *, short)` — the pattern is
clear: Scorbase motion works on **named taught points and vectors** stored
in a points file, e.g. "move linearly to point P1" rather than "move to
x=120, y=-40, z=80".

Consequences for the API design:

- The bridge's current `move_by(dx, dy, dz)` idea does **not** map directly
  onto `MoveLinear`. There is no obvious raw-XYZ move in the export list.
- A real move will probably need: define/teach a point (or edit a points
  file), then call `MoveLinear`/`MoveJoint` with the point name. The two
  `short` parameters (speed index? peripheral id? interpolation mode?) are
  unknown.
- This must be verified — ideally against Scorbase behaviour with a taught
  point — before any motion call. Do not guess string contents: a wrong
  name might move to an existing taught point somewhere unexpected.

## Unknowns that must be verified before ANY motion call

1. **Initialization sequence.** ~~Which overload, what the `short`(s) mean,
   what the callbacks receive~~ — resolved 25 Dec 2026 by the function
   reference (see Initialization section). Remaining: `ConfigData` /
   `ErrorInfo` layouts, callback thread, message-pump requirement
   (first simulation run timed out with no callback and no pumping;
   v4 probe chdirs to the DLL folder for the ini files and pumps
   `MyPumpMessages`), and confirmation on this exact DLL via the
   v4 simulation re-run.
2. **Return-code meanings** for every function (0 = success? 1 = success?
   negative = error?). Pre-init getters all returned 0 (25 Dec 2026);
   post-init simulation values are the next data point.
3. **Exclusive access.** Reference says only one connection is allowed, so
   Scorbase must be closed while the bridge/probe holds the DLL. What
   happens if both try at once is still untested — do not test it casually.
4. **Callback semantics** for `Home` (when it fires, on which thread, what
   the `void *` points to) and whether a Windows message pump is required
   (note the `MyPumpMessages` export — a hint that the DLL expects the
   host app to pump messages). Initialization callbacks are documented;
   the first simulation run (no pump, package-folder cwd) got no
   callback in 8 s, so the v4 probe pumps `MyPumpMessages` and
   chdirs to the DLL folder to test both causes.
5. **Homing requirement.** Whether motion is refused (or unsafe) before
   `Home`, and what `Home`'s `unsigned char` selects.
6. **Point/vector model.** How points are defined and stored (`Here`,
   `Teach`, `AddPoints`, `SavePoints`), what the strings and shorts in
   `MoveLinear`/`MoveJoint` mean, and what units/scaling
   `GetCurrentPosition`'s three `long[8]` arrays use.
7. **Speed units and safe ranges** for `Speed(unsigned char, long)` and
   `SpeedLin`, plus whether speed persists between sessions.
8. **Stop semantics.** What `Stop(unsigned char)` stops, and confirmation
   that it is never a substitute for the physical red stop.
9. **Control / SetHome.** What they actually do. `SetHome` in particular
   must never be called experimentally — it may redefine the home position.
10. **Shutdown sequence.** `CloseUSBC()` after Initialization is now the
    documented teardown and the init probe always calls it. What state the
    controller is left in if the bridge process dies without it is still
    unknown.

## What the probes do and do not prove

`bridge/dll_probe.py` loads the DLL in 32-bit Python and calls only
`GetVersion`, `GetUSBDeviceNumber`, `IsOnLineOk`, `IsEmergency` and
`GetMode` — **without** `Initialization`. Run on Maysam's laptop
25 Dec 2026: DLL loaded, no crash, all getters returned 0 with values
0 / -1. That proves the DLL loads and answers (with pre-init zeros); it
does not prove a session works.

`bridge/init_probe.py` goes one step further, in **simulation mode by
default** (`sMode=2`, `sSystemType=41`): chdir to the DLL folder and
list `usbc.ini`/`er4conf.ini`, `Initialization`, wait up to 10 s for
`fnInitEnd`/`fnErrMessage` while pumping `MyPumpMessages` every
~50 ms, read-only getters plus `GetParameterFolder` and
`GetCurrentPosition`, then `CloseUSBC()`. First run (v3, no pump,
package-folder cwd) timed out with no callback; v4 tests both fixes. Online mode (`sMode=1`) requires
the explicit `--online` flag and must not be used until the simulation
output is reviewed. Neither probe contains a Home/Move/gripper/Control/Stop
call. A successful simulation init proves the session/callback mechanics;
it does not authorise a motion call. Motion stays locked
(`ROBOT_MOTION_ENABLED=false`, real-arm calls still `TODO-VERIFY`) until
the unknowns above are worked through with Maysam at the robot, area clear,
red stop in reach.

## Update 26 Dec 2026: documented semantics (USBC function reference)

Source: "The Scorbot-ER 4U — Function reference and notes for the
usbc.dll" (Jacob Cornelius Mosebo), http://www.theoldrobots.com/book45/USBC-document.pdf
— community reference, not vendor-official; treat values as documented
but verify on hardware in small steps. This supersedes the "unknown /
do not call" notes above for these functions:

- `Control(unsigned char ucGroupAxis, bool bIsOn)` — turns control
  on/off per axis group: `'A'` robot, `'B'` peripherals, `'&'` all.
  Control must be on for almost all movement functions (MoveTorque is
  the exception). Note: v14 OpenGripper/CloseGripper worked WITHOUT
  Control on 25 Dec 2026.
- `Speed(unsigned char ucGroup, long lSpeed)` — speed as percent of
  max; group `'A'` robot, `'B'` peripheral, `'G'` gripper, `'&'` all,
  `'0'`-`'7'` single axis. 0 is invalid; out-of-range clamps.
  `SpeedLin` same shape, percent.
- `Home(unsigned char ucGroupAxis, CallBackFun)` — homes group
  (`'&'` normally used); callback milestones 0xff started, 1-8 axis
  being homed, 0x40 ended (not success/failure). Homing sets axes to
  default position and enables the rest of the movement functions;
  without homing MoveJoint/MoveLinear/MoveManual only work partially.
- `MoveLinear(char* szVectorName, short sPointNumber, char*
  szVectorNameB, short sPointNumberB)` — linear move to a named point
  in a named vector; second vector/point NULL/0 = move only to first.
  `MoveJoint` same parameters, no path care.
- `DefineVector(unsigned char ucGroup, char* szVectorName, short
  sDimension)` — group `'A'` normally; dimension = number of points.
- `Here(char* szVectorName, short sPointNumber, long lPointType)` —
  saves current position as that point.
- `Teach(char* szVectorName, short sPointNumber, long* plCoorArray,
  short sCoorArrayDim, long lPointType)` — defines point from array;
  dim 5 most common.
- Point types named in the reference: `BS_XYZ_AA` (absolute XYZ +
  pitch/roll), `REL_XYZ_CRNT` (relative to current), `ABS_JOINT`,
  `REL_JOINT_CRNT`. XYZ values in micrometres (50000 = 5 cm), pitch/
  roll in thousandths of a degree; home is near (169000, 0, 500000,
  -63000, 0), matching v13's read (169126, 0, 504338, -63512, 35).
- STILL UNKNOWN: the numeric values of the point-type constants
  (in USBCDEF.h on Maysam's laptop — check there, do not guess), and
  whether a fresh online session needs Home before a small MoveLinear
  from the current near-home position.
- `Stop(unsigned char ucGroup)` — `'&'` all axes, `'A'` robot.
  Software stop only; physical red stop remains the emergency stop.

## Update 27 Dec 2026 (v34): torque monitoring

Checked the Mosebo reference's full function list for a
torque/current/force read path:

- There is **no synchronous torque or current getter**: no
  `GetTorque`, no `GetCurrent` (only `GetCurrentPosition`).
  `GetForceStatusDigitalInput` / `GetForceStatusAnalogInput`
  are forced-I/O status bitmaps, not motor force.
  `MoveTorque` is an **output** (sets PWM values), not a read.
- The only torque read path is the monitoring pair
  `ShowTorque(CallBackFun fnViewEnco)` / `CloseTorque()`,
  in the same family as `ShowEnco` / `ShowXYZ` / `ShowJoint`
  / `ShowPositErr` / `ShowHomeSwitches`. The reference marks
  the callback parameter "???" for the whole Show* family -
  payload format undocumented. By this DLL's conventions
  (GetCurrentPosition arrays, MoveTorque array) the payload
  is assumed to be `long[8]`.
- v34's native bridge resolves both exports defensively
  (`?ShowTorque@@YAHP6AXPAX@Z@Z`, `?CloseTorque@@YAHXZ` -
  mangled names constructed from the CallBackFun pattern,
  NOT verified against the real export list; if resolution
  fails the bridge skips torque entirely). When active,
  the settle `[live]` lines carry `TQ=<8 raw values>(raw)`;
  units unknown. First hardware run must confirm whether
  the callback fires at all and whether the values move
  when the arm is loaded.

## Update 27 Dec 2026 (v35): stream, PATH, collision

- Research for v35 is in `docs/v35-research.md`, design in
  `docs/v35-design.md`. Headline verdicts: MoveLinear moves
  to ONE point - there is NO documented multi-point/blended
  vector execution call; `MoveSplineJointTime` exists in the
  reference TOC but is documented only as "???", so v35 does
  NOT call it. v35 PATH teaches all points into one vector
  ("VP", ABS_XYZ_A) and issues MoveLinear per point with a
  pass-through wait for via points (bridge-level blending).
- `Stop(unsigned char)` - v35 resolves it defensively and
  calls Stop('A') ONLY when a collision detector trips
  (documented group semantics from the reference: '&' all,
  'A' robot). Software stop only; the red stop remains the
  emergency stop.
- `SpeedLin(unsigned char, long)` - resolved defensively
  (mangled name constructed by analogy with Speed,
  `?SpeedLin@@YAHEJ@Z`, NOT verified against the real
  export list); PATH sets Speed and SpeedLin to the same
  percent. If absent, Speed alone is used (v17-v34 proven).
- ShowTorque: v35 adds a stationary baseline capture
  (median/MAD of the sum of |tq[i]|) and spike detection in
  the 10 Hz stream. Still unverified on hardware.
- `ShowPositErr` (same monitoring family) is a possible
  future following-error source; v35 instead computes
  following error from GetCurrentPosition vs target, which
  is already proven on hardware.

## Update 27 Dec 2026 (v39): export-table corrections

The full export list was dumped from the Kutzer ScorBot
Toolbox's USBC.dll (same family as ours) with this package's
`pe_exports.py` and demangled. Corrections to earlier
sections of this document:

- **ShowTorque's real mangled name is
  `?ShowTorque@@YAHEP6AXPAX@Z@Z`** =
  `int ShowTorque(unsigned char, CallBackFun)`. The name
  resolved in v34-v38 (`?ShowTorque@@YAHP6AXPAX@Z@Z`, no
  group argument) does NOT exist in the DLL - torque
  monitoring never started. Mosebo's one-argument listing
  is wrong; the export table governs. v39 calls
  `ShowTorque('A', cb)`.
- `?SpeedLin@@YAHEJ@Z` (v35, constructed by analogy) is
  confirmed verbatim in the real export list.
- New in v39 (all demangled from the real list):
  `?MoveJoint@@YAHPADF0F@Z` (same signature as MoveLinear),
  `?GetJaw@@YAHPAF0@Z` = `int GetJaw(short*, short*)`,
  `?JawMetric@@YAHF@Z` = `int JawMetric(short mm)`,
  `?SetJawMetric@@YAHF@Z` (stores a width only - unused),
  `?ShowPositErr@@YAHP6AXPAX@Z@Z` /
  `?ClosePositErr@@YAHXZ` (following-error callback),
  `?GetMotionStatus@@YAHH@Z` = `int GetMotionStatus(int)`.
- The ABS_JOINT point-type constant is NOT in Mosebo and
  NOT derivable from the export list (it lives in
  USBCDEF.h). v39 does not guess it; JGOTO teaches with
  ABS_XYZ_A and moves with MoveJoint instead.
- Full v39 research: `docs/v39-research.md`.

## v40 addendum — the vendor headers, and a build-variance warning

Source: Intelitek's own USBC.h (13-JAN-2009) / USBCDEF.h
(11-JAN-2009) / ERROR.H, recovered from a publicly archived
2009 SCORBASE installation folder (NI forum attachment
USBC.zip, message 462988) — see docs/v40-research.md.

- **ABS_JOINT = 0** (USBCDEF.h, "REFERENCE POINT TYPES").
  ABS_XYZ_A = -32766, ABS_XYZ_B = -32765, REL_XYZ_CRNT =
  -32767, REL_JOINT_CRNT = 32767 — the values we already used
  match the header exactly. ABS_JOINT is adopted in v40
  (native JTEACH via SetJoints, lPointType 0).
- **SetJoints / SetEncoders / Here / ShowHomeSwitches /
  WatchHoming** are in the actual export table (verified by
  re-dumping the Kutzer USBC.dll copy with pe_exports.py:
  `?SetJoints@@YAHPADFPAJFJ@Z`,
  `?ShowHomeSwitches@@YAHP6AXPAX@Z@Z`, ...). SetJoints has
  Teach's exact signature, as the header declares.
- **ShowTorque's first argument is an AXIS selector** per
  USBC.h (`ShowTorque(UCHAR ucAxis, CallBackFun)`; the
  header's convention note reads "ucAxis 0 - Robot, 1...8 -
  axes"). v39 registers it with 'A' (65). v40's TQPROBE
  hunts empirically for the argument that delivers
  callbacks; the payload layout is still undocumented.
- **BUILD VARIANCE (important):** the Kutzer DLL copy
  (539,784 bytes, 120 exports) does NOT export
  GetMotionStatus, MoveSpline*, JawPerc or GetHomingFlag,
  while the laptop DLL (548,568 bytes) evidently exports
  GetMotionStatus (`?GetMotionStatus@@YAHH@Z`, the form v39
  uses). The 2009 header declares yet another GetMotionStatus
  shape (`BOOL (UCHAR, BOOL*)`, USB-Pro generation). Three
  builds, three surfaces: never take a signature from another
  build's header over our own export table; every resolution
  stays defensive by exact mangled name.
- **MoveSpline\* is absent from the vendor's own public
  header** — internal/undocumented; parked permanently for
  motion. MoveCircularVect IS in the header
  (`(char*, short through, short target, char* B, short B)`)
  but has zero published usage examples; also parked.
- **ERROR.H** is the source of smart.ERROR_INFO (v40):
  561 "Time for homing elapsed", 563 "Home switch not
  found", 906/907/908 the encoder/joint/Cartesian workspace
  family, 909 invalid time duration, 911 "Motion in
  progress", 912 "Configuration change", 201 position
  error/impact, 533 invalid parameter.
- **MoveTorque** (both overloads are real exports) is
  rejected with vendor evidence: raw PWM, no impact
  protection, can burn motors, Control must be off.
- **SetToolOffset(int,int,int)** exists in the header but
  NOT in the Kutzer export dump; units undocumented; parked.
