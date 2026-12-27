# Standards & Methods Report — SCORBOT-ER 4u drawing/control project

Date: 27 Dec 2026. Scope: research only (no code changed). Baseline
compared against: **v37** as documented in `BUILD_NOTES.md`,
`docs/v35-design.md`, `docs/v35-research.md`. Every section follows
the same pattern: **Standard / practice → What v37 does → Gap →
Recommendation**. Items that could not be verified against a
primary source are marked **[UNVERIFIED]** and collected again in
§7.

---

## خلاصه فارسی (Persian summary)

- **ایمنی:** ربات ما (۱۰٫۸ کیلو، حداکثر سرعت ۶۰۰–۷۰۰ میلی‌متر/ثانیه)
  از نظر طبقه‌بندی جدید ISO 10218-1:2025 لب مرز است: جرمش کمی بالای
  حد «کلاس I» (۱۰ کیلو) است و سرعتش از حد ۲۵۰ میلی‌متر/ثانیه آن کلاس
  بالاتر. دکمه قرمز فیزیکی تنها توقف اضطراری واقعی است؛ دستور `Stop`
  نرم‌افزاری ما طبق IEC 60204-1 در بهترین حالت «توقف عملکردی رده ۲»
  است و هرگز نباید جای استاپ اضطراری حساب شود. برای خانه: ارزیابی
  ریسک مکتوب به روش ISO 12100 (حتی یک صفحه) و سقف سرعت نزدیک ورق،
  مهم‌ترین کارهاست. برای محیط صنعتی (IPN) هیچ‌کدام از این‌ها کافی
  نیست: آنجا ISO 10218-2:2025 و PL طبق ISO 13849-1 لازم است و این
  پل نرم‌افزاری هیچ PLای ندارد.
- **حرکت:** کاری که ما با `pass_um` می‌کنیم دقیقاً همان «zone data»
  در ABB (مثل z10)، ‏CNT در FANUC و C_DIS در KUKA است؛ عدد پیش‌فرض
  ما (۳ میلی‌متر) اتفاقاً برابر پیش‌فرض KUKA است. تفاوت اصلی:
  کنترلرهای حرفه‌ای شعاع blend را خودکار به نصف طول سگمنت محدود
  می‌کنند و سرعت گوشه را از روی انحنا کم می‌کنند (v²/r)؛ ما هنوز
  این دو را نداریم.
- **تخمین سرعت:** فیلتر EMA فعلی ساده‌ترین روش کتابی است؛ قدم بعدی
  ارزان، فیلتر آلفا-بتا (کالمن دوبل‌انتگرال‌گیر) است که هم نویز
  کمتر می‌دهد هم تأخیر کمتر.
- **برخورد:** روش مرجع دنیا «ناظر مومنتوم» حدادین است، ولی به مدل
  دینامیکی و گشتاور واقعی نیاز دارد که DLL ما نمی‌دهد. پیک ضربه
  ۶–۱۰ میلی‌ثانیه است و نمونه‌برداری ۱۰ هرتز ما آن را اصلاً
  نمی‌بیند؛ پس آشکارساز ما فقط برای فشار و گیرکردن (تماس
  شبه‌استاتیک) معتبر است، نه ضربه. این محدودیت باید صریح در کد و
  مستندات بماند.
- **کالیبراسیون:** لمس چهار گوشه ما معادل متد سه‌نقطه‌ای تعریف
  فریم در FANUC/ABB است و درست است؛ اما تلرانس بستن فریم ما
  (۶–۸ میلی‌متر) در برابر تکرارپذیری خود ربات (±۰٫۱۸ میلی‌متر)
  خیلی گشاد است — خطای اصلی ما خطای لمس است، نه ربات. متد ۴ نقطه‌ای
  TCP اگر روزی pitch حین کشیدن عوض شود لازم می‌شود.
- **فهرست اقدام v38** در §6 آمده: اول سقف ۵۰٪ برای pass radius،
  بعد گزارش مینی ISO 9283 از روی لاگ، بعد آلفا-بتا، بعد سقف سرعت
  از روی انحنا.

---

## 0. Reference machine data (used throughout)

Intelitek datasheet / user manual for the SCORBOT-ER 4u
(vendor source, see Sources [S1][S2]):

- 5 axes + servo gripper, vertically articulated, open frame.
- Mass **10.8 kg**; reach 610 mm; payload **1 kg at full speed**
  (2.5 kg at reduced acceleration; datasheet also lists a
  2.1 kg figure — the manual's 1 kg full-speed figure is the
  conservative one used here).
- Maximum path velocity **600 mm/s** (manual) / 700 mm/s
  (datasheet) — sources differ slightly; either way ≫ 250 mm/s.
- Position repeatability **±0.18 mm** at TCP.
- Incremental optical encoders; microswitch homing per axis;
  12 V DC servo motors, PID control in the USB controller.
- Vendor safety features: emergency switch; automatic shut-down
  on impact detection, overheating, PC failure or communication
  error. (Vendor claim; the category/PL of these functions is
  not published — see §1.4.)

---

## 1. Safety standards

### 1.1 ISO 12100:2010 — risk assessment & the three-step method

**Standard / practice.** ISO 12100 is the Type-A parent standard
for machinery safety. Its process is an iterative loop:
(1) determine the limits of the machine (use, space, time, life
phases, foreseeable misuse); (2) identify hazards in **every**
life phase (transport, installation, teaching, operation,
cleaning, fault-finding, maintenance, decommissioning);
(3) estimate risk = severity × probability (probability itself
decomposed into exposure frequency/duration, probability of the
hazardous event, and possibility of avoidance); (4) evaluate;
(5) reduce risk, and loop until residual risk is acceptable.
Risk reduction must follow the **three-step method in order**:
1. inherently safe design, 2. safeguarding / complementary
protective measures, 3. information for use. You may not skip
to a later step because it is cheaper [S3][S4].

**What v37 does.** No written risk assessment exists. In
practice the project already applies step-1 and step-2 measures
informally: pencil instead of a cutting tool (inherently low
energy), draw speed clamped to ≤30 % with a hard refusal above,
slow final approach, physical red E-stop in the user's hand as
a standing rule, collision watch with latched abort requiring
human acknowledgement before any further motion, cumulative
jog guards and a GOTO safety box.

**Gap.** The measures exist but are not derived from, or
checked against, a hazard list. Specific unexamined hazards:
unexpected restart after a PC/USB reconnect (the driver-fix
workflow involves rebooting into disabled signature
enforcement), the gripper closing on a finger during hand
control, homing at 100 % (v34 option) driving an axis into its
microswitch at full speed, and motion commanded from a remote
SSH session (v36) while the operator's attention is on the
screen, not the arm.

**Recommendation — adopt now (home context).** Write a
one-page ISO 12100-style assessment for the home setup: limits,
hazard table per phase (teach / draw / hand-control / homing /
remote), the measures already in place mapped to the three
steps, and residual-risk acceptances signed off by the user.
Cost: an hour, no code. This document is also exactly the
artefact an employer (IPN) would ask to see first if the
approach is ever presented professionally.

### 1.2 ISO 10218-1/-2 — robot and robot-application safety

**Standard / practice.** The series was comprehensively revised:
**ISO 10218-1:2025** (robot, manufacturer) and **ISO
10218-2:2025** (robot applications and cells, integrator/user)
were published in February 2025, replacing the 2011 editions;
the US adopted them as ANSI/A3 R15.06-2025 [S5][S6]. Key 2025
changes relevant here:

- Collaboration is a property of the **application**, not the
  robot ("collaborative robot" is deprecated). Most of
  ISO/TS 15066 was absorbed into Part 2 (collaborative
  applications clause, with SSM formulas and biomechanical
  limits in normative annexes) and **ISO/TS 15066:2016 has been
  withdrawn** [S6][S7].
- Robots are classified: **Class I** = manipulator mass
  ≤ 10 kg, maximum force ≤ 50 N and maximum speed ≤ 250 mm/s;
  everything above is **Class II**. Class I safety functions
  may be PL b / SIL 1; Class II defaults to PL d / SIL 2
  **[UNVERIFIED — figures from secondary reviews of the paid
  text, not read in the standard itself]** [S7].
- The 2011 blanket default (PL d, Category 3 per ISO 13849-1
  unless a risk assessment justified otherwise) is replaced by
  per-safety-function required performance levels [S5].
- Part 2 requires a **task-based risk assessment of the
  complete application** (layout, reaches, trajectories,
  workpiece, changeover, cleaning, fault recovery), with
  safeguarding selected from it and safety distances per
  ISO 13855 [S6].

**What v37 does.** Nothing formally. Informally: the home
setup is a non-collaborative application with the operator
continuously present and an E-stop in hand — closest in spirit
to a supervised, reduced-speed teaching activity.

**Gap — home.** Measured against the Class I envelope, the
ER 4u sits **just outside it on two of three axes**: mass
10.8 kg > 10 kg, and maximum path speed 600–700 mm/s >
250 mm/s (payload/force: the 15 oz·in ≈ 0.11 N·m stall torque
per axis [S2] implies end-point forces far below 50 N in normal
drawing, but no force measurement exists). So even this small
teaching arm would formally be Class II hardware. At home
nothing legally compels ISO 10218 conformance (it is not
"machinery placed on the market"), but the class boundary is a
useful engineering yardstick: our 100 %-speed travel PATH
(≈ up to several hundred mm/s at the tip) runs the arm well
above the 250 mm/s figure the standard associates with the
low-risk class, in the same room as the operator.

**Gap — IPN transfer.** Transferred to a workplace test rig,
the full weight applies: ISO 10218-2:2025 task-based risk
assessment, safety functions with a calculated PL (§1.5),
guarding/separation per ISO 13855, validation records. Our
bridge contributes **zero** safety functions in that sense:
it is a single-channel, non-safety-rated PC program on a
consumer OS. Any IPN presentation must state this plainly —
the bridge is a *functional* prototype of the process logic,
not of the safety architecture. (This matches the route
already explained to the user on 26 Dec 2026: proposal to
manager, H&S risk assessment, guarding/interlocks, technical
file, competent-person validation, operator training.)

**Recommendations.**
- *Adopt now (home):* treat **250 mm/s tip speed** as the
  soft ceiling whenever the operator is inside the reach
  envelope and the gripper/pencil is fitted; travel at 100 %
  only with the pencil raised AND the operator at the E-stop —
  and say so in the §1.1 assessment. (Requires measuring actual
  tip speed at speed-100 from the stream — v37 already logs the
  data needed.)
- *Adopt later:* a one-page "standards map" for the IPN
  version (10218-2:2025 + 13849-1 PLr per function + 13855
  distances) kept with the test-rig proposal, so the prototype
  is never oversold.
- *Not applicable at home:* formal PL calculation, SISTEMA
  files, CE/UKCA technical file.

### 1.3 ISO/TS 15066:2016 — collaborative operation (now inside ISO 10218-2:2025)

**Standard / practice.** TS 15066 defined four collaborative
methods: safety-rated monitored stop (SMS), hand guiding (HG),
speed and separation monitoring (SSM), and power and force
limiting (PFL). Two quantitative tools matter:

- **SSM protective separation distance**
  S_p = S_h + S_r + S_s + C + Z_d + Z_r — human travel during
  reaction+stopping time, robot travel during reaction time,
  robot stopping distance, intrusion allowance (ISO 13855),
  and sensor/robot position uncertainties. Human approach speed
  is taken as 1600 mm/s (2000 mm/s for close approach) [S8].
- **PFL biomechanical limits (Annex A):** per-body-region
  force and pressure limits, split into *transient* (free
  impact, body part recoils) and *quasi-static* (clamping —
  limits are ½ of transient). Examples: skull/forehead
  130 N transient / 65 N quasi-static; palm of hand 140/70 N,
  pressure 280/140 N/cm²; back of hand 60/30 N [S9]. Contact
  force is assessed with the effective-mass/spring model
  F = v · √(k·m_eff)-style energy method — force depends on
  **speed and effective mass at the contact point**, not on a
  nameplate force rating [S8].

**What v37 does.** Hand control (webcam) is a form of
non-contact hand guiding at reduced speed; the collision
watch is a non-safety-rated, partial PFL analogue (it reacts
to contact instead of guaranteeing contact stays below the
biomechanical limits).

**Gap.** (a) No separation monitoring exists — nothing
measures where the operator is, so SSM cannot be claimed.
(b) PFL cannot be claimed either: TS 15066 validation
requires *measuring* contact force/pressure with a calibrated
instrument; we have no force measurement at all (ShowTorque
is undocumented, §4). (c) The most relevant TS 15066 scenario
for us is **quasi-static clamping**: a finger trapped between
the gripper/pencil holder and the table during descent. Our
stepped-touch calib (5/2/1 mm, zero extra pressure) is exactly
the right instinct for that scenario, but it is procedural,
not measured.

**Recommendations.**
- *Adopt now:* keep the vocabulary honest — in README and any
  presentation, call the collision watch "contact detection
  and stop (non-safety-rated)", never "force limiting".
- *Adopt now:* add the TS 15066 hand/finger numbers (140 N
  transient, 70 N clamping) to the §1.1 assessment as the
  design reference for why descent near the sheet is slow and
  stepped — even though we cannot measure newtons, the
  *scenario selection* (design for clamping, not impact) is
  directly transferable.
- *Not applicable:* SSM (no presence sensing) and validated
  PFL (no force measurement) at this scale.

### 1.4 IEC 60204-1 — stop categories; ISO 13850 — emergency stop

**Standard / practice.** IEC 60204-1 (cl. 9.2.2 in the 2016
edition) defines three stop categories for **any** stop
function [S10][S11]:

- **Category 0** — uncontrolled stop: power to the actuators
  removed immediately (coast / brake without power).
- **Category 1** — controlled stop: power kept to brake to a
  stop, then removed (with a hardwired backstop that removes
  power even if the controlled stop fails).
- **Category 2** — controlled stop with power **left on**
  (position held). 

The emergency-stop function (IEC 60204-1 cl. 9.2.5.4; design
principles in ISO 13850) must be **Category 0 or 1 only** —
never 2 — must override all other functions, latch until
deliberately reset, and resetting must not restart motion
[S10][S11].

**What v37 does.** Three different "stops" exist in our
system, and they must not be confused:
1. The **physical red E-stop** (pendant/controller emergency
   switch, a vendor safety feature) — the only true emergency
   stop. Its category is not published by Intelitek
   **[UNVERIFIED]**; on a 12 V DC educational arm it most
   plausibly removes drive power (Category 0 behaviour).
2. The bridge's collision reaction: `Stop('A')` via USBC.dll,
   then session abort (CloseUSBC). Power stays available to
   the controller; the stop depends on the PC, USB link, DLL
   and our process all being alive. In IEC 60204-1 terms this
   is at best a **Category 2-style functional stop** — a
   normal/protective stop, *not* an emergency stop.
3. Scorbase/controller's own automatic shut-down on impact /
   comms loss (vendor claim [S1]) — a useful backstop whose
   behaviour we have partially seen (error 201 path), not
   characterised by us.

**Gap.** The dangerous failure mode is a hang or crash of the
PC-side stack *during* motion: if the bridge process dies
mid-MoveLinear, stops 2 and (partly) 3 are gone and only the
human with the red button remains. v37 has watchdogs on its
waits, but no heartbeat: nothing detects "the supervising
program stopped supervising". Also, `Stop` semantics in
USBC.dll are documented only as "software stop" (own notes,
`docs/dll-exports-decoded.md`) — whether it decelerates or
cuts drive power is **[UNVERIFIED]**.

**Recommendations.**
- *Adopt now:* document the three stops with their categories
  in the README, in these words: software stop = functional
  stop only; the red button is the emergency stop.
- *Adopt later (v38 candidate, cheap):* a **dead-man
  heartbeat on motion** — during PATH, require the stream loop
  to prove liveness each 100 ms cycle (it already runs the
  loop; add: if two consecutive stream samples cannot be read,
  issue Stop and abort). This converts "PC hung" from silent
  to stopped in the cases where the DLL call path still works.
  It does not fix a fully hung PC — only the human E-stop
  does — and the docs should say so.
- *Not applicable:* Category 1 engineered stops, STO/SS1
  drive functions (no safety drive exists on this hardware).

### 1.5 ISO 13849-1:2023 — safety-related control, Performance Levels

**Standard / practice.** ISO 13849-1 grades safety functions
by **Performance Level PL a–e**, each a band of average
probability of dangerous failure per hour (PFH_D): a:
10⁻⁵–10⁻⁴; b: 3×10⁻⁶–10⁻⁵; c: 10⁻⁶–3×10⁻⁶; d: 10⁻⁷–10⁻⁶;
e: 10⁻⁸–10⁻⁷. The required level PLr comes from the Annex A
risk graph (severity S1/S2, frequency F1/F2, possibility of
avoidance P1/P2). The achieved PL is built from architecture
**Category** (B, 1, 2, 3, 4 — single-fault behaviour),
**MTTF_D** per channel (low 3–10 y, medium 10–30 y, high
30–100 y), average diagnostic coverage **DC_avg** (none
<60 %, low 60–90 %, medium 90–99 %, high ≥99 %) and a CCF
score ≥ 65 [S12][S13]. Single-channel architectures (Cat B/1)
cap at PL b/c; PL d needs Cat 2/3 with diagnostics; PL e
needs Cat 3/4-class redundancy.

**What v37 does.** The bridge is a single-channel, untested-
for-safety software chain (Python + C++ + USB + consumer OS).
It has no Category, no MTTF_D data, and its "diagnostics"
(the stream watchdogs) are not diagnostic coverage in the
13849 sense. Formally it does not reach even PL a as a
*safety* function — which is fine, because it must never be
assigned one.

**Gap.** None at home, provided §1.4's rule holds (software
stop is never the safeguard). The gap appears only in
transfer: at IPN, an E-stop/interlock chain for a comparable
rig would typically be engineered to PL d Cat 3 (the
long-standing ISO 10218 default, retained as the Class II
default in the 2025 revision [S5][S7]) using a safety relay /
safety PLC (e.g. the Pilz safety in the user's own Rev B
test-rig design is the right pattern).

**Recommendation.** *Adopt now:* one sentence in the README
and in the IPN proposal material: "No function of this
software is a safety function under ISO 13849-1; all
safeguarding is physical (E-stop, supervision, speed limits
by procedure)." *Adopt later:* if the IPN rig proceeds, PLr
per function from the risk graph, then select Cat 3 safety
hardware — do not attempt to "raise the PL" of the bridge.

---

## 2. Motion methods — path modes, blending, profiles

### 2.1 Exact stop vs continuous path: CNC G61 / G64 (ISO 6983 / RS274)

**Standard / practice.** G-code path control (ISO 6983,
RS274NGC lineage) offers the canonical pair [S14][S15]:
- **G61** exact path / **G61.1** exact stop: the planner
  visits the programmed point exactly, decelerating to a stop
  at segment ends if needed. Sharp corners, zero corner
  deviation, dwell at every block boundary.
- **G64** continuous path (constant velocity): corners are
  blended to keep feed up. **G64 P<tolerance>** is the
  important form: the programmer states the *maximum permitted
  deviation from the programmed path* (e.g. G64 P0.05), and the
  planner slows down at each corner exactly enough to stay
  within that tolerance — deviation is a guaranteed bound, not
  an observed outcome [S14][S15]. Siemens adds corner modes
  (G641–G645, ADIS corner distance); FANUC CNC uses the same
  G61/G64 convention [S16].

**What v37 does.** Our two modes map 1:1 onto this pair:
- Interactive MOVE/PITCH/GOTO with `WaitUntilSettled` =
  G61.1 exact stop (position stable within 300 µm / 300 mdeg
  for 3 polls AND within 3 mm / 2° of target).
- PATH via points with pass-through = G64 with a tolerance:
  `pass_um` (3000 µm) is the distance-to-point at which the
  next segment is triggered, plus v37's rising-distance
  trigger (start next segment once the distance to the via
  point starts increasing, provided closest approach ≤ 5 mm,
  else `PATH OVERSHOOT` abort).

**Gap.** Two differences from G64 P semantics, both material:
1. **Our tolerance is a trigger, theirs is a bound.** G64 P
   promises the *path* never deviates more than P from the
   programmed polyline and slows the feed to keep that
   promise. Our pass-through triggers on distance-to-point;
   the actual path deviation at the corner is whatever the
   controller produces, and we only *measure* it afterwards
   (`PATH VIA closest=`). A 3 mm trigger distance does not
   bound corner deviation to 3 mm.
2. **No corner speed reduction.** A real planner computes
   the corner speed from curvature: lateral acceleration
   ≈ v²/r must stay within axis limits, so a tight blend at
   high feed still slows down [S17]. Our PATH holds one speed
   for the whole path (a deliberate v37 rule: speed set once,
   never changed mid-path), so corner behaviour at draw speed
   100 % travel is entirely up to the controller's internal
   limits.

**Recommendations.**
- *Adopt now (documentation):* rename the concept in docs to
  match industry language: pass_um = "blend trigger distance
  (cf. KUKA C_DIS)"; state explicitly that corner deviation
  is *measured, not guaranteed*, and report the measured
  `closest=` values as the deviation record.
- *Adopt later (v38):* pre-compute a **corner speed cap** in
  Python: for each via point, given the direction change
  angle θ and an assumed blend radius r ≈ pass distance,
  cap segment speed so that v²/r ≤ a_max,est (a_max estimated
  online from the stream, as the prediction module already
  does for deceleration). If the cap is below the path speed,
  split the PATH at that point with its own lower Speed —
  accepting one speed change at a corner in exchange for
  bounded corner behaviour. This is the G64 P planner's core
  trick, done at bridge level.
- *Adopt later:* enforce the universal planner rule **blend
  radius ≤ ½ segment length** (see §2.2) in the PATH builder:
  shrink pass_um automatically for short segments instead of
  letting a 3 mm window swallow a 4 mm segment.

### 2.2 How professional robot controllers specify corner rounding

**Standard / practice.** All three major vendors expose the
same idea with different parameterisations:

- **ABB RAPID `zonedata`**: `fine` = stop point (exact stop).
  `z0…z200` = fly-by zone: the TCP path may cut the corner
  once inside a zone of that radius around the point — z0 =
  0.3 mm, z10 = 10 mm, z50 = 50 mm (predefined values;
  custom zonedata allows separate TCP/orientation/external
  radii). The controller **shrinks a zone larger than half
  the shorter adjacent segment**, and program execution
  continues ~100 ms before the zone is reached [S18][S19][S20].
- **FANUC CNT**: `FINE` = exact stop; `CNT0…CNT100` =
  continuous termination as a **percentage**: CNT100 starts
  the next move at the point where full deceleration would
  have begun (widest, speed-dependent rounding); CNT50 at
  half that distance; CNT0 ≈ nearest path without stopping.
  The newer **CR** option is the distance form: a fixed
  corner radius in mm, speed-independent, whose actual path
  deviation is ≈ 0.25 × CR at a 90° corner [S21][S22].
- **KUKA KRL approximation**: suffixes `C_DIS` (distance,
  `$APO.CDIS` in mm — controller default 3.0 mm), `C_VEL`
  (velocity-based, %), `C_PTP` (%), `C_ORI` (orientation, °).
  Approximation is impossible without look-ahead: the advance
  run pointer `$ADVANCE` (0–5 blocks, default 3) must be > 0.
  The planner **never uses an approximation radius greater
  than 50 % of the distance between the two points** [S23][S24].

**What v37 does.** `PATH <n> <speed> <pass_um>` with per-via
pass-through at 3 mm, full settle at the final point, 911
retry + settle fallback, measured closest approach per via.
Our default (3 mm) coincides with KUKA's factory default
CDIS of 3.0 mm — a reassuring coincidence, not a derivation.

**Gap.**
1. No 50 %-of-segment cap (§2.1) — KUKA and ABB both treat
   this as a hard planner rule; without it, closely spaced
   via points can be skipped entirely by the trigger logic.
2. One global pass value per PATH; ABB/FANUC/KUKA all allow
   **per-point** termination (fine at the touch point, z50 in
   free air). We already emulate this coarsely by splitting
   travel vs draw PATHs, but within the draw PATH the touch
   point and the square's corners all share one pass value —
   the touch point should be `fine`-equivalent (it is a
   process point, like a grip/release point in ABB practice,
   where `fine` is mandatory practice [S19]).
3. Orientation blending: zonedata/CORI also blend
   orientation; we hold pitch/roll constant by construction
   (constant-pitch drawing), so this is genuinely not needed
   for drawing, but would matter for future pick-and-place
   paths.
4. No look-ahead in the interpreter sense: our "planner" is
   a fixed point list; nothing downstream (I/O, gripper) can
   be scheduled against path position the way TRIGGER/
   advance-run I/O can on KUKA/ABB. Not needed for drawing.

**Recommendations.**
- *Adopt now (v38, small):* per-point pass values in the PATH
  protocol (`PT` lines carry an optional pass_um; 0 = settle
  = `fine`), with the touch point always 0. This is the
  single most industry-aligned change available.
- *Adopt now (v38, small):* the 50 % segment cap, applied in
  the Python path builder where segment lengths are known.
- *Adopt later:* express saved profiles in vendor vocabulary
  in the UI (e.g. "travel ≈ z50-style, corners ≈ z3-style,
  touch = fine") — it makes the user's skills legible to any
  ABB/FANUC/KUKA employer, which is half the point of the
  project.

### 2.3 Velocity profiles: trapezoidal, S-curve, polynomials, minimum jerk

**Standard / practice.**
- **Trapezoidal profile (LSPB)**: constant acceleration,
  cruise, constant deceleration. Time-optimal under v/a
  limits, but acceleration steps at the phase boundaries ⇒
  theoretically infinite jerk ⇒ excites structural vibration
  and gearbox shock [S25][S26].
- **S-curve / double-S (7-segment)**: jerk is bounded
  (±j_max): accel builds up, holds, ramps down; cruise; mirror
  for deceleration. Acceleration becomes continuous (C²
  trajectory), residual vibration drops sharply; cost is a
  longer move (≈ +A/J versus the trapezoid when the accel
  limit is reached). This is the production default in modern
  controllers, especially near humans [S25][S26][S27].
- **Cubic / quintic polynomials**: cubic matches position +
  velocity at both ends (acceleration jumps at the ends);
  quintic also matches accelerations (smooth, finite jerk) —
  standard for point-to-point joint interpolation with
  specified end conditions [S25][S27].
- **Minimum jerk (Flash & Hogan, 1985)**: human reaching
  movements minimise ∫‖x⃛‖²dt; the solution for rest-to-rest
  motion is the quintic — the theoretical justification for
  quintic profiles and a good model of "natural-looking"
  motion [S25].
- **Look-ahead / TOPP**: production planners read many blocks
  ahead and time-parameterise the whole path against v/a/j
  limits (TOPP/TOPP-RA, Ruckig being the widely used
  jerk-limited implementation) [S27].

**What v37 does.** Nothing — deliberately. The SCORBOT
controller generates its own internal profile for each
MoveLinear; the DLL exposes only a speed percent. Our
contribution is sequencing (when the next move is issued)
and measurement (the uniformity report). The uniformity
report's PULSING detector (mid-side minimum speed < 40 % of
mean) is, in effect, a jerk/step-and-stop symptom meter.

**Gap.** We cannot choose or even observe the controller's
profile family **[UNVERIFIED — Intelitek does not publish
it]**. Two consequences: (a) any claim about "S-curve
smoothness" for this arm is unprovable from outside; (b) the
only jerk lever we own is *issuing moves so the controller
never fully stops* (pass-through) and *not demanding speed
changes* (v37's set-once rule) — both already done.

**Recommendations.**
- *Not applicable:* implementing our own profile generator
  (no setpoint-streaming interface exists in USBC.dll;
  MoveSplineJointTime is undocumented — see v35 research —
  and stays off-limits).
- *Adopt later (measurement):* extend the uniformity report
  with an estimated **peak jerk figure** per side, computed
  from the 10 Hz stream by double differencing with the
  §3 filter — not for control, but as a comparable quality
  number between runs (label it as a coarse estimate: at
  100 ms sampling, true jerk peaks are invisible; the number
  tracks *relative* roughness only).
- *Adopt now (expectation-setting):* record in the docs that
  profile quality is controller-owned; our quality levers are
  pass distance, speed, and segment layout. This is also true,
  to a degree, on FANUC/ABB — programmers there tune CNT/zone
  and speed, not the servo profile.

---

## 3. State estimation — encoder sampling, velocity, following error

**Standard / practice.**
- Servo drives sample position at the current-loop/velocity-
  loop rate (typically 4–16 kHz internally) and compute
  velocity inside the drive; external observers like us see a
  much slower, quantised stream. The estimation problem —
  velocity from quantised position — is classical: raw finite
  difference amplifies quantisation noise ∝ 1/T; low-pass
  filtering the derivative trades noise for lag; the
  **α-β tracker** (a steady-state Kalman filter for a
  double-integrator model) and full **Kalman filters** give
  the principled version of the same trade; adaptive-windowing
  estimators (Janabi-Sharifi et al., SYROCO 1997) choose the
  differencing window online to minimise error variance
  [S28][S29][S30].
- **Following error** (commanded − actual position) is the
  servo world's core health signal: drives supervise it
  against a window and fault on excess (our controller's own
  error 201 "position error too great" is exactly such a
  monitor firing). Trend matters as well as magnitude: a
  following error that *grows* while the target is still far
  means the axis is being held back — the signature of an
  obstruction rather than a hard move.

**What v37 does.** Cooperative 10 Hz polling of
GetCurrentPosition inside motion waits (a reader thread was
rejected for sound reasons: single DLL connection,
message-pump callback delivery — v35 research (e)). Velocity
= finite difference + EMA (α = 0.4). Following error is
tracked as distance-to-current-target with a 60 s ring
buffer; the collision watch uses its *growth* (> 5 mm over
2 s while > 30 mm away, after a 3 s grace) plus a stall
detector (> 4 s unchanged while > 10 mm away). Prediction
prints ETA/speed/follow/trend at ≤ 1 Hz and estimates
stopping distance with an online deceleration estimate,
halved for the overshoot-risk test.

**Gap.**
1. **Estimator quality.** EMA-on-difference is the weakest
   standard option: at 100 ms sampling with µm-level position
   quantisation it is serviceable at drawing speeds, but its
   lag (~1.5 samples ≈ 150 ms at α = 0.4) biases the
   *prediction* and delays the follow-error trend detector.
   An α-β filter on the same stream gives a velocity estimate
   with lower lag for the same noise, and a one-step position
   prediction we currently fake with trend words
   (closing/opening/steady).
2. **No per-axis following error.** Our follow metric is
   Cartesian distance-to-target, which mixes axes. The
   controller thinks in joints; a single binding joint (the
   classic SCORBOT case: pure-Z descent near the reach limit,
   error 201 on 26 Dec) can hide inside a healthy-looking
   Cartesian distance. array2 (joint angles) is already in
   every stream sample — the per-joint velocity is computed,
   but there is no per-joint *commanded* trajectory to diff
   against, so joint following error cannot be computed
   without modelling the controller's interpolation.
   **[This is a real architectural limit, not an oversight.]**
3. **Sampling is motion-only.** Between commands the stream
   is idle by design ("no motion = nothing to protect").
   That is defensible, but it means a manual disturbance
   (someone bumps the arm while it holds position between
   commands) is invisible until the next command's first
   sample. Servo practice would call this the difference
   between monitoring in-cycle and at all times.

**Recommendations.**
- *Adopt now (v38, small, pure Python/native math):* replace
  EMA velocity with an **α-β filter** per Cartesian axis
  (α ≈ 0.6, β ≈ 0.15 at 10 Hz as a starting point, tuned
  against logged data), keeping the EMA as a fallback flag.
  Mirror it in smart.py's PassMonitor so offline tests stay
  honest. Expected gain: faster, less noisy [predict] and
  follow-trend detection; zero hardware risk.
- *Adopt later:* log raw stream samples to a CSV in the
  session folder for offline estimator comparison (α-β vs
  Kalman vs adaptive window) on *real* traces — the literature
  is clear that estimator choice should be made on the actual
  noise, and we now generate that data every run.
- *Not applicable:* kHz-rate estimation, drive-internal
  observers — inaccessible through USBC.dll.

---

## 4. Collision detection

**Standard / practice.** The reference survey is Haddadin,
De Luca & Albu-Schäffer, "Robot Collisions: A Survey on
Detection, Isolation, and Identification", IEEE Trans.
Robotics 2017 [S31]. Its framework — the **collision event
pipeline** (detection → isolation → identification →
reaction) — and its main detection families:

- **Momentum observer (the reference method).** With
  generalised momentum p = M(q)q̇, the residual
  r = K_r(p̂ − p) is a first-order low-pass-filtered image of
  the external joint torque τ_ext, obtained **without**
  measuring acceleration or inverting M(q). It needs: joint
  positions, velocities, *motor torques*, and a rigid-body
  model M(q), C, g. Its known weakness is friction:
  unmodelled friction torque appears in the residual and must
  be modelled/compensated [S32][S33].
- **Torque/current thresholding.** The industrial shortcut:
  monitor motor current or joint-torque sensor output against
  fixed or speed/pose-dependent thresholds. Simple, and what
  most commercial "collision detection" features reduce to —
  but thresholds must clear the worst-case legitimate load
  (gravity + friction + acceleration), so sensitivity is
  poorest exactly where the arm works hardest.
- **Position-error based detection.** Commanded vs actual
  divergence (our error-201 family). Zero extra sensing, but
  the "threshold" is the servo's own stiffness: a stiff
  controller holds error small while force builds, so
  detection can come late; a soft one faults on hard moves.
- **Reaction strategies** (post-detection): stop (categories
  per §1.4), stop + **retreat** along the estimated contact
  normal / reverse along the incoming path, torque-controlled
  "floating" (gravity compensation so the human can push the
  arm away), and mode switch to hand guiding. The survey is
  explicit that reaction choice is application-specific and
  that detection bandwidth bounds everything: measured impact
  force peaks last **6–10 ms**, while joint-torque peaks
  arrive later through drivetrain elasticity [S31][S34].

**What v37 does.** Three independent detectors (v35 design
§3): (1) torque spike vs adaptive baseline (median + max(6·
1.4826·MAD, 15 % of median, 50) on S = Σ|tqᵢ|, 3 consecutive
samples) — *only if* the undocumented ShowTorque callback
resolves and fires; (2) following-error growth; (3) error
201 after motion observed; plus a stall detector. Reaction:
Stop('A') if resolvable, COLLISION line with source/values,
latched session abort, human acknowledgement required.
Detector design (adaptive median/MAD instead of absolute
thresholds) is the right response to unknown torque units.

**Gap — and it is fundamental, not a bug.**
1. **Bandwidth.** At 10 Hz sampling, our fastest possible
   detection is ~300 ms (3-sample torque rule) — thirty times
   longer than a 6–10 ms impact transient. We therefore
   detect **sustained contact** (pressing, clamping, dragging,
   stalling) and *cannot* detect the impact peak itself. For
   a pencil at ≤30 % draw speed the sustained-contact case is
   the one that matters (it is what broke the pencil on
   26 Dec — over-travel in Z, i.e. quasi-static loading), but
   the docs must not let "collision detection" imply impact
   protection.
2. **No momentum observer is possible.** It needs real joint
   torques and M(q). ShowTorque's payload is undocumented
   (units, scaling, even whether values are torques at all —
   **[UNVERIFIED]**, v35 research (c)); the ER 4u's dynamic
   parameters are not published. Any "observer" built on
   uncalibrated numbers would be theatre.
3. **Isolation/identification are absent.** We report which
   *detector* fired, not which joint/contact point — the
   survey's pipeline stages 2–3. With per-joint torque data
   unavailable, isolation would have to come from per-joint
   velocity anomalies (the joint that stops moving first),
   which the stream could support only crudely.
4. **Reaction is stop-only.** No retreat: after a Z-descent
   contact, the pencil stays pressed until the human acts.
   A small automatic **retreat along the incoming path**
   (e.g. +10 mm Z lift after a descent-collision, once
   stopped) is the standard reflex and is within our motion
   capability — but it is *motion after a fault*, so it must
   be designed carefully (only for the touch/descent case,
   only upward, only after a confirmed stop).

**Recommendations.**
- *Adopt now (docs + banner):* state the detection envelope
  in one line wherever the feature is mentioned: "detects
  sustained contact ≥ ~0.3 s; does not detect impact
  transients; not a safety function."
- *Adopt later (v38 candidate):* descent-only auto-retreat
  (+10 mm Z, draw speed, after stop confirmed by 3 stable
  samples) when the collision source is follow/stall during
  a downward segment; never after torque-spike or 201 (cause
  unknown ⇒ stay stopped). Log it as a distinct event.
- *Adopt later:* if ShowTorque proves real on hardware,
  record a labelled dataset (free motion / pencil touch /
  deliberate block at low speed) and evaluate the detector
  properly (detection delay, false-alarm rate per hour) —
  the survey's evaluation style — before trusting it.
- *Not applicable:* momentum observer, energy-based
  detection (needs the same torque/model data), tactile
  skins.

---

## 5. Calibration

### 5.1 TCP (tool centre point) calibration — the 4-point method

**Standard / practice.** ABB, FANUC and KUKA all ship the
same idea: bring the tool tip to **one fixed reference point
from ≥ 4 clearly different orientations**; the controller
solves for the TCP as the sphere centre through the flange
positions (KUKA "XYZ 4-Point"; FANUC 3-point for position,
6-point adds orientation; ABB "Define", typically 4 points,
reporting **mean and max error** — a good result is a mean
error below ~0.5 mm). Error physics worth knowing [S35][S36]:
- A TCP offset error d shows up as a tip shift of
  2·d·sin(θ/2) when the wrist reorients by θ — worst case 2d
  at 180°. It is *invisible* if orientation never changes.
- An orientation error ε costs L·sin ε at tool length L
  (1° at 150 mm ≈ 2.6 mm).
- Metrology rule of thumb: keep the setting (calibration)
  error ≤ ¼ of the tolerance you intend to hold [S35].

**What v37 does.** No TCP calibration — and, for the current
task, correctly so: `calib` teaches sheet corners **with the
pencil tip itself touching**, and drawing replays the same
points at the same pitch, so the (unknown) tip offset is
inside both the measurement and the execution and cancels
(v35 design §6). This is the teach-programming exemption:
TCP error only bites when orientation changes or coordinates
are computed rather than taught.

**Gap.** The exemption is narrower than it looks:
1. `goto`/jog moves in **Cartesian XYZ with pitch changes**
   (the PITCH command) rotate about the *wrist centre the
   controller believes in*, not about the pencil tip — the
   26 Dec session showed exactly this (pitch −5000 steps
   moved the tip "forward and down"). Any future routine that
   changes pitch mid-task (e.g. drawing on a tilted surface,
   pick-and-place with reorientation) inherits up to 2d error.
2. The pencil is re-taped by hand; its length/offset changes
   between sessions. Taught points survive (they are replayed
   verbatim), but any *computed* point (draw2's frame points
   at the corners' mean pitch) assumes the same pencil as at
   calib time. draw2 mitigates this by construction (frame
   points use the calib pitch), yet a re-taped pencil of
   different length shifts the true touch Z — which is why
   the stepped touch, not the frame Z, is the real protection.

**Recommendations.**
- *Adopt later:* a true 4-point TCP routine is feasible with
  existing primitives (jog the tip to a fixed spike from 4
  orientations, MARK each, solve the sphere centre in
  smart.py — pure least squares, well inside tested code
  patterns). Do it **when** a pitch-changing task appears,
  not before; until then it would calibrate a quantity the
  process cancels anyway.
- *Adopt now (cheap):* a **pencil-change guard**: store the
  calib-time touch Z of corner1 in calibration.json; at the
  start of draw2, do one stepped verification touch at the
  square's start point and refuse if it disagrees with the
  stored Z by > 2 mm ("pencil changed — recalibrate").
  This converts the biggest silent error source into a
  prompt. (Partially present already via calib discipline;
  making it automatic is the upgrade.)

### 5.2 Work-object / sheet frame fitting

**Standard / practice.** Frame definition on real controllers
is the same geometry we use: FANUC user frames and ABB
workobjects are defined by an origin point, a point on the
X axis, and a point on the XY plane (the "3-point method");
the controller orthogonalises (Gram–Schmidt) exactly as
smart.py does [S36][S37]. Professional practice adds:
approach each defining point from a consistent direction
(backlash!), spread points as far apart as the fixture
allows (angular error ≈ point error / baseline), and verify
with an independent check point not used in the fit.

**What v37 does.** Four corners touched in order (each twice
and averaged since v35 cycle 3), Gram–Schmidt frame (u along
bottom edge, v orthogonalised), mean touch Z and pitch/roll,
closure validation: opposite sides and diagonals must agree
within 8 mm, planarity/tilt checked, Z spread is a warning.
Margins ≥ 20 mm enforced in draw2.

**Gap.**
1. **Tolerance scale.** The frame checks pass at 6–8 mm while
   the robot's own repeatability is ±0.18 mm and the drawing
   ambition is ~1 mm line quality. The budget is dominated —
   by two orders of magnitude — by *touch uncertainty*
   (human judging pencil contact, pencil flex, sheet
   movement), not by the robot or the fit. The current
   tolerances therefore validate "not grossly wrong", not
   "good". That is honest, but the report should say so.
2. **No independent check point.** All four corners are used
   in the fit; nothing verifies the frame at a fifth,
   unused point (e.g. sheet centre). Industrial practice
   treats the check point as the actual acceptance test.
3. **Approach direction is uncontrolled.** Corners are
   approached from wherever the previous corner left the arm;
   gear/belt backlash (vAP in ISO 9283 terms) then differs
   per corner. The stepped final descent is consistent
   (always downward), which saves the Z coordinate, but U/V
   approach directions vary.
4. **No re-verification interval.** The sheet is taped to the
   floor; a kicked sheet invalidates everything silently
   until the next calib.

**Recommendations.**
- *Adopt now (v38):* add a **centre check point** to calib:
  after the frame is fitted, compute the sheet centre, move
  there, stepped-touch, and report predicted vs measured Z
  (and that the tip lands visually at the centre). Accept if
  |ΔZ| ≤ 2 mm. This is the cheapest large credibility gain
  in the whole calibration chain.
- *Adopt now:* approach each corner's final XY position from
  the **same direction** (e.g. always arrive moving +U) by
  inserting a small back-off-and-reapproach in the touch
  routine — takes seconds, removes most backlash asymmetry.
- *Adopt later:* report a real **error budget** in the calib
  output: touch σ (from the two touches per corner), frame
  residuals, robot repeatability (±0.18 mm, datasheet), and
  the resulting expected line-placement σ — replacing the
  flat 6/8 mm pass/fail with numbers a user can watch
  improve.

### 5.3 Hand-eye calibration (for completeness)

**Standard / practice.** If a camera is later mounted (the
project's overhead-camera plan), the camera-to-robot transform
is found by hand-eye calibration: solve AX = XB from paired
poses (Tsai & Lenz, IEEE Trans. Robotics & Automation, 1989,
is the classical reference), or, for a fixed overhead camera,
by the simpler plane-based variant: touch N known points,
image them, fit the homography/affine map between image and
sheet frame. Accuracy is then bounded by the touch accuracy
of §5.2, not by the camera.

**What v37 does.** Nothing (no camera in the loop yet;
webcam hand control does not use calibrated coordinates).

**Recommendation.** *Adopt later, plane-based variant only,*
when the camera arrives: reuse the calib corners + centre as
the correspondence set, fit image→sheet affine, report
residuals in mm. Full AX=XB is *not applicable* unless the
camera is mounted on the arm. (Tsai & Lenz cited from
literature knowledge; no full text fetched — see §7.)

### 5.4 Performance verification — ISO 9283 (mini version)

**Standard / practice.** ISO 9283:1998 defines how robot
performance is *measured*: pose accuracy AP (distance from
commanded pose to the barycentre of attained poses), pose
repeatability **RP = l̄ + 3·S_l** over 30 cycles at 5 poses
in a test cube, path accuracy/repeatability (AT/RT),
cornering deviation, overshoot and stabilisation time
[S38][S39].

**What v37 does.** The uniformity report measures speed
consistency; `PATH VIA closest=` measures corner deviation
informally; settle data implicitly measures stabilisation.
None of it uses the standard's statistics, so numbers are
not comparable run-to-run in a disciplined way, and the
vendor's ±0.18 mm claim is never verified on *our* arm (which
has unknown wear and a replaced pencil as its tool).

**Recommendation — adopt later (v38, cheap and high-value):*
a `verify` routine: command the arm to one taught point
(e.g. corner1 approach) 10–30 times from alternating
directions, log the settled positions from the stream, and
print AP/RP in ISO 9283 form (barycentre, l̄ + 3S_l), plus
multi-directional variation (vAP) between approach
directions. Ten cycles is below the standard's 30 — label it
"ISO 9283-style, 10 cycles". This gives the project its
first trustworthy accuracy number and a regression test for
every future version.

---

## 6. Prioritised adoption list for v38

Ordered by (risk reduced or credibility gained) ÷ effort.
Items 1–4 are small; 5–7 are medium; 8–10 are documentation
or deferrable.

| # | Change | Section | Why first / note |
|---|--------|---------|------------------|
| 1 | Per-point pass values in PATH; touch point always `fine` (pass 0) | §2.2 | Matches ABB/FANUC/KUKA practice; the touch point is a process point and should never be blended through |
| 2 | 50 %-of-segment cap on pass radius (path builder) | §2.1/§2.2 | Hard rule on every professional planner; prevents via skipping on short segments |
| 3 | Calib centre check point (predicted vs measured Z, accept ≤ 2 mm) + same-direction XY approach for corners | §5.2 | First independent verification of the frame; kills backlash asymmetry |
| 4 | Pencil-change guard in draw2 (verification touch vs stored corner1 Z, refuse > 2 mm) | §5.1 | Converts the largest silent error into a prompt |
| 5 | α-β velocity filter replacing EMA (mirror in smart.py) | §3 | Better prediction + follow-trend with less lag; pure math, fully testable offline |
| 6 | Corner speed cap from curvature (v²/r ≤ a_est), splitting PATH speed at tight corners | §2.1 | The G64 P planner's core trick; bounds corner behaviour instead of only measuring it |
| 7 | `verify` routine: ISO 9283-style AP/RP (10–30 cycles, alternating approaches) | §5.4 | First trustworthy accuracy figure for our specific arm; regression baseline |
| 8 | Descent-only auto-retreat (+10 mm Z after confirmed stop) for follow/stall collisions during downward segments | §4 | Standard reflex; tightly scoped so it can never fire in an unknown-cause event |
| 9 | One-page ISO 12100 risk assessment + README honesty lines (stop categories §1.4, detection envelope §4, "no safety function" §1.5) | §1 | An hour of writing; the artefact every future audience (incl. IPN) will judge first |
| 10 | Stream CSV logging for offline estimator/detector evaluation | §3/§4 | Turns every run into evaluation data; prerequisite for trusting ShowTorque if it ever fires |

Explicitly **not** for v38: momentum observer (impossible
without torque/model data, §4), TCP 4-point calibration (no
pitch-changing task yet, §5.1), own trajectory-profile
generator (no setpoint interface, §2.3), SSM/PFL claims
(§1.3), any PL-bearing function (§1.5).

---

## 7. Unverified items (explicit list)

1. ISO 10218-1:2025 Class I thresholds (≤10 kg, ≤50 N,
   ≤250 mm/s) and the Class I PL b / Class II PL d defaults —
   from secondary reviews [S7]; the standard's text is
   paywalled and was not read.
2. Clause/annex numbering for collaborative applications in
   ISO 10218-2:2025 (cl. 5.14, Annexes L/M) — secondary
   source only [S7].
3. TS 15066 Annex A values in §1.3 are from secondary
   summaries [S9]; one source gives different hand
   quasi-static pressure figures — force values (140/70 N)
   are consistent across sources, pressure values should be
   re-checked against the standard before any professional
   use.
4. Category of the ER 4u's physical emergency switch and the
   exact semantics of USBC.dll `Stop` (decelerate vs power
   cut) — not published / not documented; §1.4.
5. The SCORBOT controller's internal velocity-profile family
   (trapezoidal vs S-curve) — not published by Intelitek.
6. ShowTorque payload meaning, units and rate — undocumented
   (project's own finding, v35 research (c)); all torque
   statements in §4 are conditional on it.
7. Datasheet vs manual discrepancy: max path velocity
   700 vs 600 mm/s; payload 2.1 kg (datasheet) vs 1 kg
   full-speed (manual). Conservative figures used.
8. Tsai & Lenz (1989) cited from literature knowledge in
   §5.3; full text not fetched during this research.
9. FANUC CNT behaviour is described from practitioner
   sources and an SDK's documentation [S21][S22]; FANUC's
   own manuals are not public. The CR deviation ratios
   (0.12/0.25/0.40 × CR for 45°/90°/135°) come from the SDK
   source specifically.

---

## Sources

Vendor / primary-adjacent:

- [S1] Intelitek, *SCORBOT-ER 4u datasheet* (cat. 100586):
  http://theoldrobots.com/book45/ER4u.pdf
- [S2] Intelitek, *SCORBOT-ER 4u User Manual* (specifications
  ch. 2): https://www.slideshare.net/slideshow/scorebot-manual/246582812
- [S20] ABB, *Operating manual — Introduction to RAPID*
  (RobotWare 5.60, 3HAC029364-001), zonedata definitions:
  http://highouse.synology.me:8001/abb/OpIntroRAPID.pdf
- [S31] Haddadin, De Luca, Albu-Schäffer, *Robot Collisions:
  A Survey on Detection, Isolation, and Identification*,
  IEEE Trans. Robotics 2017 (postprint):
  https://iris.uniroma1.it/bitstream/11573/1071580/5/Haddadin_Postprint_Robot-Collisions_2017.pdf

Standards explainers / professional secondary sources:

- [S3] *Robot risk assessment: the ISO 12100 method, step by
  step*: https://physicalaihandbook.com/blog/robot-risk-assessment-iso-12100/
- [S4] *ISO 12100 Risk Assessment: The Method, Step by Step*:
  https://www.fabrico.io/blog/machinery-risk-assessment-iso-12100/
- [S5] *ISO 10218:2025: what changed for industrial robots*:
  https://physicalaihandbook.com/blog/iso-10218-2025-changes/
- [S6] *Robot safety standards: ISO 10218-2025 and R15.06
  explained*: https://servospace.io/guides/robot-safety-standards-iso-10218-r15-06
- [S7] *ISO 10218-1:2025 and ISO 10218-2:2025: The First Robot
  Safety Revision in Fourteen Years* (incl. Class I figures):
  https://lateststandards.org/iso-10218-12025-and-iso-10218-22025-robot-safety-20261219/
  and https://metaroles.ai/posts/iso-10218-cobot-safety-explained
- [S8] *HRI Fundamentals — ISO 10218 & ISO/TS 15066* (SSM
  formula, PFL model):
  https://www.smartotics.com/2026/11/15-01-hri-fundamentals
- [S9] *ISO/TS 15066 in Practice: Cobot Force and Pressure
  Limits Explained* (Annex A table):
  https://www.robolist.ai/industry-knowledge/cobot/force-limited-safety-iso-ts-15066
- [S10] *Understanding Stop Categories for Machinery Stopping
  Functions* (IEC 60204-1 / NFPA 79 / ISO 13850):
  https://machinerysafety101.com/2010/09/27/emergency-stop-categories/
- [S11] *Stop categories 0, 1 and 2* (IEC 60204-1, STO/SS1/SS2
  mapping): https://plcatlas.com/en/machine-safety/stop-categories
- [S12] Siemens, *Help on the Application of ISO 13849-1*
  (PL/Category/MTTF_D/DC tables):
  https://assets.new.siemens.com/siemens/assets/api/uuid:23ce849b-fca0-4402-b88b-91adef4139e8/hilfetexte-iso-en-211221.pdf
- [S13] *ISO 13849 and Performance Levels (PL) Explained*:
  https://plccode.ai/iso-13849-and-performance-levels-pl-explained
- [S14] LinuxCNC, *Important User Concepts — Trajectory
  Control* (G61/G61.1/G64/G64 P):
  https://linuxcnc.org/docs/2.3/html/common_User_Concepts.html
- [S15] Machinekit, *Important User Concepts* (same):
  https://www.machinekit.io/docs/common/user_concepts/
- [S16] *CNC G61 vs G64: Selecting Exact Stop and Constant
  Velocity* (incl. Siemens G641–G645):
  https://industrialmonitordirect.com/blogs/knowledgebase/cnc-g61-vs-g64-path-control-exact-stop-and-constant-velocity
- [S17] *Virtual robot controllers and RRS* (zone geometry,
  v²/r corner slowing, ABB manual citations):
  https://anilata.com/blog/virtual-robot-controllers-rrs/
- [S18] *6-Axis Industrial Robots: MoveJ vs MoveL, TCP &
  Singularities* (zonedata practice, 4-point TCP):
  https://ctrlcalc.com/articles/robot-6axis-rapid-krl-movej-movel/
- [S19] *ABB Robot Stops in RAPID Brush Routines* (zone table,
  fine before handshakes):
  https://industrialmonitordirect.com/blogs/knowledgebase/resolving-abb-robot-intermittent-stops-in-rapid-brush-cycles
- [S21] *FANUC LR Mate 200iC: Joint vs Linear Motion* (CNT
  table): https://industrialmonitordirect.com/blogs/knowledgebase/fanuc-lr-mate-200ic-motion-types-and-payload-optimization
- [S22] UnderAutomation, *FANUC SDK — Joint & Cartesian
  motions* (CNT/CR semantics and deviation ratios):
  https://underautomation.com/fanuc/documentation/motion-moves
- [S23] *KUKA $APO Parameters: Accuracy and Approximation
  Guide* (CDIS default 3.0 mm, 50 % rule, $ADVANCE):
  https://industrialmonitordirect.com/blogs/knowledgebase/kuka-robot-apo-parameters-positioning-accuracy-and-approximation
- [S24] *KUKA Robot Programming Course — Lesson 5,
  Approximation*: https://mail.cnccode.com/kuka-robot-programming-course/
- [S25] *Trajectory Generation: Quintic Splines, Trapezoidal
  Profiles & Minimum-Jerk Motion*:
  https://shakilmahmud.com/trajectory-generation-quintic-splines-trapezoidal-profiles-minimum-jerk/
- [S26] *The Ultimate Guide to S-Curves* (7-segment timing):
  https://www.numberanalytics.com/blog/ultimate-guide-s-curves
- [S27] *Trajectory Planning — Velocity Profiles, S-Curves,
  Jerk Limits* (TOPP/Ruckig context):
  https://unseel.com/engineering/trajectory-planning
- [S28] Janabi-Sharifi et al., *Adaptive Windowing
  Discrete-Time Velocity Estimation Techniques* (SYROCO 1997;
  review of finite difference, filtered derivative, α-β,
  Kalman): https://www.cim.mcgill.ca/~haptic/devices/pub/VH-FS-JC-SYROCO-97.pdf
- [S29] *Engine Speed Monitoring: The Alpha-Beta Filter*
  (α-β as steady-state Kalman):
  https://www.mstarlabs.net/control/engspeed.html
- [S30] Puglisi et al., *On the Velocity and Acceleration
  Estimation from Discrete Time-Position Sensors*, CEAI 2015:
  https://ceai.srait.ro/index.php/ceai/article/view/2636/1354
- [S32] *Momentum-based collision detection* (observer
  equations, friction weakness):
  https://www.edgepedia.org/momentum-based-collision-detection
- [S33] *Disturbance Recognition and Collision Detection of
  Manipulator Based on Momentum Observer*, Sensors 2020:
  https://pmc.ncbi.nlm.nih.gov/articles/PMC7435754/
- [S34] Haddadin, Albu-Schäffer, Hirzinger, *Requirements for
  Safe Robots*, IJRR 2009 (6–10 ms impact peaks):
  https://elib.dlr.de/62490/1/HaddadinSafeRobots_ijrr2009.pdf
- [S35] *Robot TCP Calibration Guide: 4-Point & 6-Point
  Methods* (error growth 2d·sin(θ/2), ¼-tolerance rule):
  https://roboticsengineering.in/robot-tcp-calibration-guide/
- [S36] *TCP teach-in on KUKA, FANUC and ABB: procedure*
  (XYZ 4-Point / 3- & 6-point / Define):
  https://www.zis-cutting.de/en/ratgeber/tcp-einmessen-kuka-fanuc-abb
- [S37] *ABB TCP and Workobject Definitions* (3-point
  workobject method):
  https://industrialmonitordirect.com/blogs/knowledgebase/abb-tcp-and-workobject-definitions-align-robot-motion
- [S38] *Robot Accuracy vs Repeatability: ISO 9283*
  (AP/RP definitions, RP = l̄ + 3S_l, test cube):
  https://iotdigitaltwinplm.com/robot-accuracy-vs-repeatability-explained-iso-9283-kinematic-calibration-dh-parameters-2026/
- [S39] *ISO 9283 Repeatability and Accuracy Test* (30-cycle
  procedure): https://www.tofupilot.com/templates/iso-9283-repeatability-and-accuracy-test

Project-internal sources: `BUILD_NOTES.md` (v35–v37),
`docs/v35-design.md`, `docs/v35-research.md`,
`docs/dll-exports-decoded.md` in this package.
