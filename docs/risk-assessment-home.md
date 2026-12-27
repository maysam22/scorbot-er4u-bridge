# Risk Assessment — SCORBOT-ER 4u Home Setup (ISO 12100 style)

Date: 27 Dec 2026 · Machine: Intelitek SCORBOT-ER 4u (10.8 kg,
5 axes + servo gripper, USB controller, Scorbase / USBC.dll)
with the v38 bridge (`probe.exe bridge-jog` + `jog_record.py`).
Method: ISO 12100:2010 process in miniature — limits, hazards
by life phase, risk reduction by the three-step method
(1: inherently safe design, 2: safeguarding / complementary
measures, 3: information for use), residual risk accepted by
the operator named below. This is a one-page home assessment,
**not** a conformity assessment and not a substitute for
ISO 10218-2 / ISO 13849-1 engineering in a workplace.

## خلاصه فارسی

- تنها توقف اضطراری واقعی، **دکمه قرمز فیزیکی** است. توقف
  نرم‌افزاری ما در بهترین حالت «توقف عملکردی رده ۲» طبق
  IEC 60204-1 است و هرگز نباید جای استاپ اضطراری حساب شود.
- هیچ عملکرد این نرم‌افزار «عملکرد ایمنی» طبق ISO 13849-1
  نیست؛ PL ندارد. ایمنی از حضور دائم اپراتور، دست روی
  دکمه قرمز، سرعت کم نزدیک ورق و مداد (نه ابزار برنده)
  می‌آید.
- آشکارساز برخورد فقط **تماس پایدار** (فشار، گیرکردن،
  کشیده‌شدن — حدود ۰٫۳ ثانیه به بالا) را می‌گیرد؛ ضربه
  ناگهانی (پیک ۶–۱۰ میلی‌ثانیه) را با نمونه‌برداری ۱۰ هرتز
  نمی‌توان گرفت. برای انتقال به محیط صنعتی (IPN) ارزیابی
  ریسک ISO 10218-2، حفاظ و اینترلاک و PL لازم است — این پل
  نرم‌افزاری هیچ‌کدام را تأمین نمی‌کند.

## Limits of the machine (as used here)

- Use: education / prototyping at home; drawing on paper with
  a pencil taped into the gripper; hand/point teaching;
  no payload beyond a pencil; no unattended operation.
- Space: floor/table work area, operator within arm's reach
  of the red emergency stop at all times during motion.
- People: the operator only; no children or bystanders inside
  the 610 mm reach envelope while the controller is on.
- Foreseeable misuse considered: homing at 100 % speed,
  remote (SSH) commanding while looking at a screen, pencil
  re-taped with a different length, sheet moved after calib.

## Hazard table (by life phase)

| Phase | Hazard | Measures (step) | Residual |
|---|---|---|---|
| Teaching / jogging | Unexpected motion into the operator's hand; gripper closing on a finger | Pencil only, no tool (1); jog clamp ±30 mm/step + cumulative guards + GOTO safety box (2); operator present, hand on E-stop (3) | Low — accepted |
| Drawing (pen down) | Quasi-static clamping: pencil driven into the sheet/floor, pencil snaps (happened 26 Dec 2026) | Stepped touch 5/2/1 mm, zero extra pressure (1); settle waits, collision watch (sustained contact ≳0.3 s), pencil-change guard in draw2 (2); slow draw speed ≤30 %, corner speed cap (2/3) | Low — accepted |
| Homing | Axis drives into its microswitch at speed; 100 % homing option (v34) | Homing speed is an explicit, warned choice (3); area clear before READY (3); gripper 561 timeout tolerated only for axis 7 (2) | Low — accepted |
| Hand control (webcam) | Unintended gripper/arm motion from a misread gesture | 0.5 s debounce, moves only while hand open, cumulative limits (2); E-stop in hand (3) | Low — accepted |
| Remote operation (SSH, v36+) | Motion commanded while the operator watches a screen, not the arm | `--check` before sessions (2); script mode aborts on any bridge error (2); standing rule: operator physically present, hand on E-stop, for ANY motion (3) | Low — accepted |
| Fault finding / PC crash | Bridge process dies mid-motion; software stop unavailable | Controller's own comms-loss behaviour (vendor) (2); only the physical E-stop is relied on (3) | Medium — accepted, see honesty lines |
| Maintenance / driver fix | Reboot into disabled driver-signature enforcement weakens Windows security for that boot | One-boot fix only, documented as temporary (3); permanent route still to be chosen (3) | Medium — accepted |

## Honesty lines (must stay true in every document)

1. Software `Stop` = functional stop only (IEC 60204-1
   Category 2 style at best). The red button is the only
   emergency stop (ISO 13850 function, vendor hardware).
2. No function of this software is a safety function under
   ISO 13849-1; it has no Performance Level and must never
   be assigned one.
3. Collision detection envelope: sustained contact
   ≳ ~0.3 s. It does **not** detect impact transients
   (6–10 ms peaks) and is **not** power/force limiting in
   the ISO 10218-2:2025 (ex-TS 15066) sense — no force is
   measured. Reference numbers for the clamping scenario
   (hand/palm 140 N transient, 70 N quasi-static) guided
   the choice of slow, stepped descent; they are design
   references, not measured values.
4. Speed: keep tip speed at/below ~250 mm/s whenever the
   operator is inside the reach envelope with the pencil
   fitted; 100 % travel only pen-up, operator at the E-stop.
5. Workplace transfer (IPN): this assessment does **not**
   transfer. A workplace rig needs an ISO 10218-2:2025
   task-based risk assessment, safeguarding per ISO 13855,
   and safety functions engineered to a calculated PL
   (typically PL d / Category 3 hardware) — the bridge
   contributes process logic only.

## Sign-off

Operator: Maysam Moradi — measures above in place from
v38 (27 Dec 2026); residual risks accepted for home use.
Review after: any hardware change, any injury/near-miss,
or before any new task type (e.g. pick-and-place).
