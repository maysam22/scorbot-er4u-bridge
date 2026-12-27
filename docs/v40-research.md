# v40 research — the wider sweep: LinkedIn, books, forums, vendor KB,
# and the vendor's own headers

Date: 27 Dec 2026. Commissioned by Maysam after v39: "check again,
search deeply — all the websites, the LinkedIns, everywhere, and
all the books — and update the code."

Method: a second, wider sweep on top of docs/v39-research.md —
LinkedIn (via search snippets; LinkedIn itself is login-walled),
Intelitek's official helpdesk knowledge base (read in full),
manual sites (manualzilla, manualslib mirrors, Scribd, yumpu),
the NI forums, ResearchGate / Academia.edu / Semantic-Scholar-
indexed theses in English, Spanish, Portuguese and Chinese, the
ASEE ScorBot Toolbox paper, and — decisively — a 2009 NI-forum
attachment that turned out to contain Intelitek's own
**USBC.h / USBCDEF.h / ERROR.H / Extern.h**, downloaded and read
in full, plus a fresh export-table dump of the Kutzer toolbox's
USBC.dll copy with this package's pe_exports.py.

Evidence grades used below: **verified** (vendor document or our
own export table / controller data), **snippet** (search-result
text only, page not fully readable), **unverified** (claimed by a
secondary source, not confirmable).

---

## The headline: the vendor headers were publicly archived all along

In Dec 2009 a user ("Paulo") attached the SCORBOT ER9Pro
installation folder to an NI forum thread (forums.ni.com,
"SCORBOT ER9PRO USB-Pro Controller and LabView", message 462988,
attachment USBC.zip, 246 KB). The zip contains USBC.h
(13-JAN-2009), USBCDEF.h (11-JAN-2009), ERROR.H and Extern.h —
Intelitek's own API headers for the USB-Pro controller
generation. Our ER 4u DLL is the earlier USB generation of the
same API family, so these headers are the vendor's own word for
everything the community reference (Mosebo) had to guess at —
subject to the build-variance warning in finding 4.

### 1. ABS_JOINT = 0 — FOUND, vendor-verified (adopted)
USBCDEF.h, "REFERENCE POINT TYPES":
```
#define  ABS_XYZ_A        -32766
#define  ABS_XYZ_B        -32765
#define  REL_XYZ_CRNT     -32767
#define  ABS_JOINT        0
#define  REL_JOINT_CRNT   32767
```
Our ABS_XYZ_A (-32766) and REL_XYZ_CRNT (-32767) match exactly,
which validates the header against our DLL. ABS_JOINT was the
constant v39 refused to guess; it is now adopted: native
`bridge-jteach` (SetJoints with lPointType=0) + Python `jteach`.
Also from the header: Teach's default lPointType is ABS_XYZ_A,
Here()'s default is ABS_JOINT, ER4USB_SYSTEM_TYPE = 41,
INIT_MODE_SIMULAT = 2 (as Mosebo said), MOTION_STATUS_*
constants 0..3 (context for GetMotionStatus semantics — our
build's own export form governs, see finding 4).

### 2. The official error-code table — FOUND, vendor-verified (adopted)
ERROR.H (Intelitek, ACL lineage, shipped with the USBC package)
names every code the bridge can surface. The ones this project
has met or guards against:
- 201 ERR_TRCK "Position error during the motion is greater
  than allowed or impact has occurred" (also ERR_FATAL 200
  family; 202 thermal overload; 203 power box off;
  300/301 emergency on/off)
- 533 ERR_INVPAR "Invalid parameter" (the code our first
  Python-ctypes attempt died with in Dec 2025 — now explained:
  wrong parameter, not a broken DLL), 532 invalid name,
  531 unknown error option, 529/530 parameter write/read errors
- 550 invalid points of the arc, 551 invalid robot type,
  560 invalid mode, **561 ERR_HT "Time for homing elapsed"**,
  562 invalid/unrecognised command, **563 "Home switch not
  found"**, 564 plus limit, 565 minus limit, 566 stack full,
  567 immediate mode, 568 peripheral axis not connected,
  569 homing aborted by user, 580-591 axis/accel/velocity/
  stop/duration/motion-type/coordinate-type parameter errors
- 600-613 invalid data/group/axes, INIT, sample time, RTC not
  started, empty motion buffer (USBPRO), **610 index pulse not
  found (USBPRO)**, **611 home position change (USBPRO)**
- 900 system errors boundary; 901 home not done; 902 manual
  motion not allowed (singularity); 903 control disabled;
  904 invalid coordinate type; 905 point not in workspace;
  **906 point not in the workspace of the encoders; 907 point
  not in the workspace of the joints; 908 point not in the
  workspace of the Cartesian space; 909 invalid time duration
  of the movement**; 910 invalid axis type; **911 motion in
  progress**; **912 configuration change**; 913 speed;
  914 acceleration; 915 not enough space to store points;
  918 point already defined; 919 invalid point; 921 vector
  broken; 922 vectors of different groups; 925 unassigned
  point; 926 not a vector type; 935 motion out of the robot
  workspace; 937 robot home not done; 939 undefined robot
  position; 943 wrong type of position; 944 undefined position;
  946 position not in the Cartesian workspace.
Adopted as the bilingual (EN + Persian) knowledge base in
smart.ERROR_INFO, the `explain <code>` command, automatic
one-time annotation of error lines in a session, and the
SELF-CHECK key-code table.

### 3. ShowTorque's first argument is an AXIS selector (header) — probe adopted
USBC.h: `BOOL ShowTorque( UCHAR ucAxis, CallBackFun fnTorque )`,
and the same header annotates SetParameter "ucAxis 0 - Robot,
1...8 - axes". v39 registers ShowTorque('A' = 65) following the
export arity alone; 65 is not a plausible axis number, which
may be why registration could return success yet never deliver
callbacks (hardware session will tell). v40 adds `torqueprobe`:
a no-motion diagnostic that registers ShowTorque with each
candidate argument {0,1,2,3,4,5,6,65}, counts callbacks for
400ms each, prints return codes and raw payloads, then restores
the best registration (and re-captures the torque baseline).
Semantics of the payload remain undocumented everywhere —
still RAW display only.

### 4. DLL builds differ — export sets are NOT portable (verified, caution adopted)
A fresh dump of the Kutzer toolbox's USBC.dll (539,784 bytes,
120 exports — the copy v39 cross-checked) shows it does **not**
export GetMotionStatus, MoveSpline*, JawPerc or
GetHomingFlag, while our laptop DLL (548,568 bytes) evidently
does export GetMotionStatus (v39 resolved
`?GetMotionStatus@@YAHH@Z` from our build's table). The 2009
vendor header also declares a *different* GetMotionStatus
(`BOOL GetMotionStatus(UCHAR, BOOL*)`, USB-Pro generation).
Conclusion: three generations/builds, three surfaces. Every
v39/v40 resolution stays defensive (exact mangled name, absent
= feature off), and no signature is ever taken from a different
build's header over our own export table. The header's
prototypes adopted in v40 (SetJoints, ShowHomeSwitches) were
first confirmed present in an actual export table
(SetJoints `?SetJoints@@YAHPADFPAJFJ@Z`, SetEncoders,
Here, ShowHomeSwitches, WatchHoming all appear in the Kutzer
dump; SetJoints' shape matches Teach's, which our build
provably has).

### 5. Splines: absent even from the vendor's public header (parked permanently)
USBC.h (2009) contains MoveCircularVect but **no MoveSpline*
at all** — the spline functions in our build's export table are
internal/undocumented even by the vendor's own header. No usage
example was found anywhere in this sweep (GitHub, forums,
theses, YouTube descriptions). Parked permanently for motion;
the only future route remains the DLL-simulation probe, and
even that is now deprioritised: an API the vendor never
documented publicly is not a foundation to build drawing on.

### 6. Intelitek's official helpdesk — three articles that matter (vendor-verified)
helpdesk.intelitek.com (read in full):
- **"Er-4u or USB ASRS Driver won't go on-line. Windows 10 or
  Windows 11"**: the vendor's only official driver remedy is
  Core Isolation → **Memory Integrity OFF** + reboot. That is
  already off on Maysam's laptop and is NOT his blocker (his is
  CM_PROB_UNSIGNED_DRIVER — signature, not HVCI). Intelitek
  publishes no signed-driver update and no test-signing
  guidance. (Documented in docs/permanent-driver-options.md.)
- **"Proper Start-Up Procedure for ER-4u Robots"**: launch
  Scorbase first, THEN power the USB controller, then On-Line,
  Control On, Home. Vendor-acknowledged fix for random homing
  failures / erratic motion / disconnects. Our bridge starts
  the exe after the controller is already on — worth trying
  the vendor order if homing ever degrades (noted in the
  driver doc; no code change, the bridge cannot power-cycle
  the controller).
- **"ER-4U Robot is Having Trouble Homing"**: homing uses a
  microswitch + machined cam lobe per axis; check switches via
  Scorbase View → Movement Information; stiff grease after
  long storage (exercise the axis by hand with the large
  connector unplugged); then wiring / 50-pin connector; then
  controller service. This is the field procedure behind
  errors 561/563. v40's `homesw` is the bridge-side equivalent
  of the Movement Information view (ShowHomeSwitches,
  export-verified, display-only).
- **"Checking Encoder Feedback on Intelitek Robotic Arms"**:
  View → Dialog Bars → Encoder Counts; axes 4 & 5 counts move
  together (differential wrist — consistent with our pitch
  identity); erratic/jumping counts = dust in the optical
  encoder housing. Context for PE=/FK divergence triage.

### 7. LinkedIn: projects exist, zero transferable technique (snippet-only)
Public posts found: a university team (Ayush Chand / Joseph
Nair et al.) built a web + MATLAB + MediaPipe hand-gesture
teleoperation system on the ER 4u with predefined pick-and-
place points A/B/C via a cloud database (latency noted);
several lab-session posts (INEN 6301) covering joint/XYZ
modes, homing, gripper, Scorbase teaching. Nothing publishes
code, constants, or DLL detail. Recorded honestly: LinkedIn
added enthusiasm, no engineering content. Nothing adopted.

### 8. Books & manuals: the manual set is fully mirrored; no new constants
- Scorbase User Manual cat. 100342 Rev. I (2016, "version 7
  and higher") on Scribd; Rev. C (v4.7, 2002) on yumpu;
  manualzilla hosts the v5.6 manual (100342-H), the ER4U
  Robot User's Manual (cat. 100343) and the Scorpower
  Controller-USB Manual (cat. 100341 Rev. C). theoldrobots.com
  mirrors the same set. Content is operation-level (levels,
  teach/edit, I/O: 5 axes + gripper + 2 peripheral axes,
  8 DI / 8 DO / 4 AI / 2 AO) — no DLL constants beyond the
  headers in finding 1.
- Textbook treatment (Craig / Corke / Spong) of THIS arm: none
  found — the arm appears in course/lab literature, not in the
  canonical texts' examples (their PUMA/Stanford material is
  generic method, already reflected in our DH approach).
  Nothing adopted.
- Vendor spec sheet (cat. 100586) adds one line worth having:
  the controller shuts down automatically on "impact,
  overheating, PC failure or communication error" — vendor
  corroboration for 201/202 semantics.

### 9. Non-English theses corroborate the kinematics; nothing new to adopt
- UNAM (Mexico) 2016 thesis, FPGA real-time controller for
  the ER 4u: physical parameters 34.9cm / 22.2cm / 22.2cm /
  14.5cm / 1.2cm — corroborates d1=349, links ≈221-222,
  d5=145 (their 22.2 vs our fitted 221 is rounding; their
  1.2cm ≈ our a1=16mm is a frame-placement difference, and
  our controller-fit 0.012mm governs). They replaced the
  controller entirely (FPGA + PID) — method not transferable
  to a DLL bridge.
- ESPOL (Ecuador) 2016 thesis: kinematic model of the ER 4u
  validated in MATLAB — same conclusion, no new constants.
- Brazilian Journal of Technology 2025: pseudoinverse-Jacobian
  Bézier path control — on the ER Vplus (different arm) and
  via its own controller path; the idea (Jacobian velocity
  control) is not applicable on top of USBC's planner.
- SciELO (Colombia) 2017: IK of ER Vplus on a sliding base —
  different arm; the coupled-joint note matches the ER family's
  differential wrist behaviour we already model.
- Chinese-language search: surfaced the IJMPERD paper's
  archive.org full text (already our DH source) and lab
  write-ups; no independent constants.

### 10. Forums / Q&A / YouTube: thin, and what exists agrees with us
- robot-forum.com and Reddit: no ER 4u USBC programming
  threads found (searched multiple phrasings). Stack Overflow:
  none. The NI thread (finding 1) is the only forum artefact
  of substance.
- ASEE 2023 ScorBot Toolbox paper (peer.asee.org): their
  drawing exercise uses a paper-fixed frame related to the
  robot base by a measured transform — the same architecture
  as our calib/draw2, independently arrived at; their
  ScorSimDraw does the sheet-frame drawing in simulation.
  Validation of approach; nothing to copy.
- YouTube: project videos exist (vision sorting, gesture
  control, drawing) but descriptions/comments carry no code,
  constants or DLL detail readable via fetch. Nothing adopted.
- IJCA 2012 / IJMMME 2016 vision projects: pre-recorded poses
  + centroid pick — strictly weaker than our sheet-frame
  calibration (v39 verdict stands).

### 11. MoveTorque: documented and dangerous — rejected with vendor evidence
USBC.h confirms both overloads (per-axis PWM, and long[8]
array). Mosebo's caution stands in the vendor ecosystem:
"no impact protection… can potentially burn the motors;
Control must be off". REJECTED for this bridge, permanently.

### 12. SetToolOffset exists in the header — parked, with a reason
USBC.h: `SetToolOffset(int iX, int iY, int iZ)` — a native TCP
offset, tantalising for the pencil-tip offset behind v33's
slightly trapezoidal square. But it is NOT in the Kutzer
export dump (build variance, finding 4), its units/frame are
undocumented, and a wrong offset silently shifts every taught
point. Parked: first check for its export on the laptop DLL
(the v40 startup already prints optional-export status for
the features it uses; SetToolOffset is a --check candidate
for a future version, not v40).

---

## Adopt / reject / park for v40

ADOPTED:
- ABS_JOINT=0 → native JTEACH (SetJoints, export-verified)
  with GetPointInfo read-back verification; Python `jteach`
  computes joints via the verified IK and refuses on
  read-back mismatch (XYZ > 2mm or pitch > 1°).
- ERROR.H knowledge base → smart.ERROR_INFO (EN+FA),
  `explain <code>`, one-time in-session annotation of error
  lines, SELF-CHECK key-code table.
- `torqueprobe` (ShowTorque axis-selector hunt, no motion).
- `homesw` (ShowHomeSwitches display-only diagnostic for
  561/563 triage, mirroring Intelitek's own procedure).
- docs/permanent-driver-options.md (vendor KB + test-signing
  route + honest caveats; documentation only, nothing
  automated, no security setting touched by code).
- dll-exports-decoded.md v40 addendum: build-variance warning
  + the header corrections.

REJECTED:
- MoveTorque (both overloads) — vendor-documented danger.
- GetHomingFlag — in the 2009 header but in NO export table
  we can check; not resolvable defensively by name alone
  (it simply won't resolve — noted, not used).
- Any LinkedIn/YouTube "method" — none contained engineering
  substance (snippet-grade at best).

PARKED:
- MoveSpline* / MoveCircularVect on hardware — vendor header
  omits splines entirely; circular has a prototype but zero
  usage examples; DLL-sim probe remains the only safe route
  and is deprioritised.
- SetToolOffset — not in the checkable export dump; units
  undocumented.
- ShowTorque payload semantics — probe first (torqueprobe),
  interpret only after hardware data exists.

## What the wider sweep did NOT find (explicit)
- No published copy of USBCDEF.h other than the NI attachment
  (no GitHub mirror of the header itself was found).
- No MoveSplineJoint/MoveCircularVect usage example anywhere.
- No ShowTorque payload format documentation anywhere.
- No signed ERUSB driver, and no Intelitek guidance for
  Windows 11 signature enforcement beyond Memory Integrity.
- No ER 4u content of substance on robot-forum.com, Reddit or
  Stack Overflow.
- No textbook (Craig/Corke/Spong) treatment of this specific
  arm.
