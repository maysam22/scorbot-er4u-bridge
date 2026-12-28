"""Keyboard jog + point recorder for the SCORBOT-ER 4u (v42).

v42 (27 Dec 2026, commissioned after the first live calib
session - Maysam: "don't forget that point; uniform and
fast motion; fix calib; fix the code's mistakes"):
  * Calib NEVER loses a touch again: every confirmed
    touch is written to calibration_progress.json the
    moment it is recorded (atomic replace), the file is
    also written on any clean exit mid-calib, `calib`
    offers to resume when a progress file exists, and
    `calib resume` rebuilds the state after a restart or
    crash. Corners may be taught in ANY order ('corner
    <1-4>' picks the next one); every stored touch
    carries its timestamp.
  * Touch dialogue: 'u' raises the pencil 1mm and re-asks
    (no record), 'a' aborts safely (lift 10mm, back to
    the jog prompt - the program keeps running; in v41
    the only escape, Ctrl-C, could kill the whole
    program mid-touch).
  * `speed <1-100>` changes the session speed at runtime
    (native SPEED command) - no restart, no re-home.
  * `gotoxyz X Y Z` (mm, absolute DLL frame): ONE smooth
    MoveLinear at the session speed through the Python
    safety box + the native v42 gate, instead of
    staircases of small jog steps.
  * Native probe v42: one mandatory motion-validation
    gate for GOTO/JGOTO/PATH/MOVE + strict token parsing
    (the converged Copilot/ChatGPT review findings).

Pendant jogging failed on hardware on 26 Dec 2026 (robot homed,
control on, still no motion), so this program jogs the robot
instead: Maysam directs, the program moves. It starts the native
bridge (`probe.exe bridge-jog [speed] [homespeed]`), which
initialises USBC.dll online, homes the robot (only gripper
error 561 tolerated) at the homing speed, sets the arm motion
speed, prints READY, and then
accepts MOVE / PITCH / GOTO / OPEN / CLOSE / STATUS / MARK /
QUIT on stdin.

Run from the scorbot-er4u-api folder on the Desktop:
    py -3.11 hand\\jog_record.py              (motion speed 10%,
                                               homing speed 100%)
    py -3.11 hand\\jog_record.py --speed 100  (full motion speed)
    py -3.11 hand\\jog_record.py --home-speed 10
                                              (homing back at 10%)
    py -3.11 hand\\jog_record.py --check      (v36: verify the
                                              setup, NO robot
                                              connection, exits)
    py -3.11 hand\\jog_record.py --script cmds.txt
                                              (v36: run commands
                                              from a file after
                                              READY; remote/SSH)

v34: the homing speed is now selectable with --home-speed
(1-100, default 100 - Maysam asked for homing at full speed
on 27 Dec 2026; homing used to be fixed at 10% and took
2-4 minutes). The bridge is started as
`probe.exe bridge-jog <speed> <home-speed>`: it calls
Speed('A', home-speed) before Home, then Speed('A', speed)
after homing, exactly as before. The motion speed (--speed,
default 10) is unchanged. WARNING: homing at 100% moves
every axis at full speed - area fully clear, hand on the
red emergency stop.

Console commands:
    y+ 20     move +20mm in Y (axis letter x/y/z, + or -, mm;
              the number is optional, default 10mm)
    y- 10     move -10mm in Y
    z+        move +10mm in Z
    pitch -10000  tilt the wrist (pitch) by -10000 thousandths
              of a degree (-10 degrees); the XYZ moves hold the
              pitch constant, so use this to angle the pencil
              (v28; range +-30000, i.e. +-30 degrees)
    open      open the gripper
    close     close the gripper
    goto near1  move straight to the saved point "near1"
              (v30; absolute move: the bridge is sent GOTO
              with the point's xyz_um[0..4] from
              points_library.json; an unknown name prints
              the saved names)
    draw      draw a 100x100mm square on the sheet from
              the saved point "corner1" (v32 corrected;
              error if corner1 is not saved; v33: if the
              opening GOTO does not settle at corner1 -
              SETTLE FAIL from the bridge or a position
              mismatch - the draw aborts before any line
              is drawn). corner1 is an
              INTERIOR sheet point (78mm from the bottom
              edge, 98mm from the left, 115mm from the
              right), NOT a corner: GOTO corner1 raised
              +15mm, pen-up move to the square start
              (+20mm X, -43mm Y), down 15mm to touch
              (exactly corner1 Z, zero extra pressure -
              the v33 -1mm pressure broke the pencil
              lead), four 100mm sides
              (+X, +Y, -X, -Y), then lift 20mm. v37: the
              sides run as ONE continuous PATH (one
              MoveLinear per side, corners passed through
              without stopping - uniform speed); the old
              10mm MOVE steps remain only as a fallback if
              the PATH fails. On the sheet
              the square spans u 98..198mm, v 55..155mm -
              well inside the edges even if the Y sign is
              flipped.
    save pick save the current position as point "pick"
    list      show the points already saved
    pos       show the current position
    help      show the help again
    quit      save and exit

Safety guards in this program (relative to the position read
at READY): one move is clamped to +-30mm per axis, and the
total travel is limited to X +-250mm, Y +-250mm, Z -560..+150mm
(Z widened in v27 for floor drawing on an A4 sheet, lowered
to -560 in v29).
The position is printed after every move.

v33: MoveLinear in USBC.dll is asynchronous, so the bridge
now waits after every MOVE/PITCH/GOTO until the arm has
really settled at the target before replying. While it
waits it prints [live] lines every 200ms (XYZ, pitch and
joint angles J1..J4), so the motion can be watched live in
the terminal. A SETTLE FAIL line means the arm did not
reach or did not stop at the target; `draw` checks for it
right after its opening GOTO and aborts if it appears.
Every bridge output line is also saved to session_log.txt
in the package root (appended, with a dated session
header), so the full trace can be reviewed afterwards.

Points are saved in points_library.json in the package root,
in the same format as record_points.py. Using the same name
again overwrites that point.

v36: prepared for REMOTE OPERATION over SSH (Tailscale +
Windows OpenSSH; see docs/remote-access-setup.md). Muse
will drive the session from an SSH shell while Maysam only
observes physically, hand on the emergency stop.
  * Pipe-safe: stdout/stderr are switched to line buffering
    at startup and prints flush, so every line reaches the
    SSH client as it happens (no TTY anywhere). The native
    bridge already fflushes after every printf, including
    the [live] lines - verified in cpp/probe.cpp, so the
    native exe is UNCHANGED from v35.
  * --check: prints versions, paths, the points library
    contents and the calibration state, then exits WITHOUT
    starting the bridge or connecting to the robot, so the
    setup can be verified over SSH before any motion.
  * --script <file>: after READY, commands are read from
    the file line by line (blank lines and # comments are
    skipped), echoed as "SCRIPT> <cmd>", and each command
    must finish before the next runs. The script ABORTS on
    a SETTLE FAIL, a COLLISION or any bridge error line
    (the bridge fnErrMessage "error code int32[0]" lines
    are counted by JogBridge), and a final status position
    is printed at the end. Sub-prompts (the calib 'touch'
    confirmation) still read real stdin, so over SSH Muse
    can answer them live on the SSH channel.
  * hand/remote_run.ps1 wraps the run: it cds to the
    package root and starts this script unbuffered with
    --home-speed 100, passing extra args (e.g. --script)
    straight through.

v37: UNIFORM (constant) drawing speed - Maysam: "سرعت
یکنواخت میخوام" (I want uniform speed). The step-and-stop
feel came from full stops along the sides. Now:
  * A straight side is ONE MoveLinear, corner to corner,
    never segmented: draw2's pen-down PATH already had one
    point per corner, and the legacy `draw` now runs its
    four sides as ONE PATH too (it used to chunk each side
    into settled 10mm MOVEs; the chunks remain only as a
    fallback if the PATH itself fails).
  * Corners BLEND: the native pass-through also triggers
    when the distance to the corner stops decreasing
    (closest <= 5mm), so the next side starts while the
    arm is still moving. The final point of a path still
    gets the full settle wait.
  * Constant feed: Speed/SpeedLin are set ONCE by the
    native PATH, before its first point, and never change
    mid-path. Draw speed default stays 15 (clamp 30).
  * Overshoot: if the arm's closest approach to a corner
    is worse than 5mm, the native bridge aborts the PATH
    with PATH OVERSHOOT and draw/draw2 stop with NO
    fallback - a line through a missed corner is wrong.
  * Measured, not guessed: the reader thread now parses
    the [live] encoder stream, and after draw/draw2 a
    SPEED UNIFORMITY report prints per-side mean/min/max
    TCP speed and the % of mid-side samples within +-20%
    of the mean, with a PULSING warning when the mid-side
    minimum drops below 40% of the mean. The report is
    also written into session_log.txt.

v38: the standards-driven upgrade (docs/standards-and-
methods.md SS6 items 1-7) plus three design refinements:
  1. Per-point PATH pass values: process/touch points are
     FINE (pass 0, full settle), travel/via points pass
     through; the PT protocol line carries the pass as a
     6th value, and smart.capped_pass_values enforces the
     ABB/KUKA rule pass <= 50% of the shorter adjacent
     segment (clamps are printed).
  2. Corner speed cap: before a pen-down PATH, each via
     corner's speed is capped by v = sqrt(a_lat * r)
     (a_lat = 150mm/s^2, documented in smart.py); draw2
     prints the cap and uses the capped speed.
  3. Calib adds an independent CENTRE check: after the 4
     corners, 'centre' moves above the fitted sheet centre
     and 'touch' must land within 2mm of the prediction or
     the calibration is SUSPECT. Every touch approaches
     its XY from the same direction (-10mm X, +10mm X)
     for backlash consistency.
  4. Pencil-change guard: draw2 (real sessions) first
     does a stepped verification touch at the square
     start and aborts if its Z differs from the frame by
     > 2mm - the pencil was likely re-taped or changed.
  5. Alpha-beta velocity estimation (alpha 0.6, beta
     0.15) replaces the EMA in smart.py and in the native
     StreamWait; prediction and the uniformity report use
     it (pair speeds for the PULSING detector stay raw -
     smoothing would erase Nyquist-rate stop-start).
  6. 'verify <point>': ISO 9283-style accuracy check -
     10 approaches from alternating directions, prints
     AP / RP (l-bar + 3S). Labelled 10 cycles; the
     standard uses 30.
  7. PATH PREVIEW (item 8): draw2 renders the planned
     square inside the sheet outline (SVG saved to
     path_preview.svg + ASCII in the console, margins in
     mm, corner pass radii) and asks for confirmation
     unless --yes was given.
  8. --sim (item 9): hand/sim_bridge.py fake bridge -
     trapezoidal model, ~0.2mm encoder noise, synthetic
     calib touches; the FULL stack rehearses with zero
     robot connection (calibration_sim.json /
     points_library_sim.json keep sim state separate).
  9. Startup SELF-CHECK (item 10): after READY, one
     screen with version, speeds, calibration age /
     validity / centre status, points count, torque
     availability (pending hardware) and the last
     session result parsed from session_log.txt.

v39: the research-driven upgrade (docs/v39-research.md):
  1. Kinematics module (hand/smart_kinematics.py): FK from
     the published DH table, VERIFIED against this arm's
     own recorded poses (max 0.012mm); analytic IK;
     reachability pre-flight mirroring the DLL's
     906/907/908 families; a live FK cross-check in the
     reader thread (FK(joints) vs reported XYZ in every
     [live] sample - advisory, and draw2 refuses to start
     while it is latched diverged); a DLL-planner duration
     model for move estimates (unverified).
  2. Native: ShowTorque registered with its REAL
     signature (v34-v38 used a mangled name that does not
     exist - torque was silently off); [live] joint labels
     fixed (array2[0..4] = J1..J5) and extended with MS=
     (GetMotionStatus settle witness) and PE=
     (ShowPositErr, display only); new JGOTO (MoveJoint
     joint-space travel), JAW (GetJaw) and GRIPMM
     (JawMetric) commands.
  3. Sim rehearsals can no longer block on a prompt: the
     pencil-guard touch auto-confirms at the synthetic
     sheet height in sim (like calib's synthetic touches),
     and in --sim --script runs the draw2 preview also
     auto-confirms, so rehearsals run fully unattended
     (regression-tested in test_v39.py). Interactive sim
     and the real bridge keep their prompts.
"""

import argparse
import json
import math
import os
import queue
import re
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from record_points import NAME_RE, load_library, save_library  # noqa: E402
import smart  # noqa: E402  (v35: sheet frame / calib / paths)
import smart_kinematics as kin  # noqa: E402  (v39: FK/IK)
import tip_frame  # noqa: E402  (v43: pencil-tip frame model)
from sim_bridge import SimBridge  # noqa: E402  (v38 --sim)

# v36: pipe-safe output. When stdout is a pipe (SSH session,
# redirected file) Python block-buffers it, which would hold
# back the [live] / position lines Muse watches remotely.
# Force line buffering on both streams; the prints in this
# file and the bridge reader also flush explicitly.
for _stream in (sys.stdout, sys.stderr):
    try:
        _stream.reconfigure(line_buffering=True)
    except (AttributeError, ValueError, OSError):
        pass

VERSION = "v43"
DEFAULT_PROBE = r"C:\Intelitek\SCORBASE\BIN\probe.exe"
PACKAGE_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_LIBRARY = PACKAGE_ROOT / "points_library.json"
SESSION_LOG = PACKAGE_ROOT / "session_log.txt"
CALIBRATION_FILE = PACKAGE_ROOT / "calibration.json"  # v35
CALIBRATION_PROGRESS_FILE = PACKAGE_ROOT / \
    "calibration_progress.json"  # v42: crash-safe calib state
SIM_CALIBRATION_PROGRESS_FILE = PACKAGE_ROOT / \
    "calibration_progress_sim.json"  # v42
PATH_PREVIEW_FILE = PACKAGE_ROOT / "path_preview.svg"  # v38
SIM_CALIBRATION_FILE = PACKAGE_ROOT / "calibration_sim.json"
SIM_LIBRARY_FILE = PACKAGE_ROOT / "points_library_sim.json"
READY_TIMEOUT = 300         # seconds; homing takes 2-4 minutes
                            # at 10% homing speed (v34: faster
                            # at --home-speed 100, but the 300s
                            # cap also covers the gripper 561
                            # timeout phase, which is fixed)
REPLY_TIMEOUT = 45          # seconds to wait for a position reply
                            # (v33: the bridge waits for the arm
                            # to settle before replying; its
                            # MOVE/PITCH settle timeout is 30s)
GOTO_REPLY_TIMEOUT = 150    # v33: the bridge GOTO settle timeout
                            # is 120s, so its reply can take longer
MAX_STEP_MM = 30            # per-move clamp, one axis
LIMITS_MM = {               # cumulative, relative to READY position
    "x": (-250, 250),
    "y": (-250, 250),
    "z": (-560, 150),
}
JOG_RE = re.compile(r"^([xyz])([+-])(?:\s*(\d+))?$")
PITCH_RE = re.compile(r"^pitch\s+(-?\d+)$")
MAX_PITCH_MDEG = 30000      # per-command wrist pitch clamp (v28)
POS_RE = re.compile(
    r"position array3 \(return=-?\d+\) = \[([-\d, ]+)\]")
POINT_RE = re.compile(r"^POINT ([-\d,]+) \| ([-\d,]+)")
LIVE_RE = re.compile(
    r"\[live\] X=(-?\d+(?:\.\d+)?) Y=(-?\d+(?:\.\d+)?) "
    r"Z=(-?\d+(?:\.\d+)?)"
    # v39: the native [live] line also carries Pitch + the
    # (corrected) J1..J5 joint values; optional so older
    # line formats still parse.
    r"(?: Pitch=(-?\d+(?:\.\d+)?) "
    r"J1=(-?\d+(?:\.\d+)?) J2=(-?\d+(?:\.\d+)?) "
    r"J3=(-?\d+(?:\.\d+)?) J4=(-?\d+(?:\.\d+)?) "
    r"J5=(-?\d+(?:\.\d+)?))?")

JTEACH_RE = re.compile(
    r"JTEACH READBACK type=(-?\d+) joints=([-\d,]+) "
    r"xyz_um=([-\d,]+)")
# v41: native diagnostic result lines, queued by the reader
# so the guided 'session' checklist can wait for them.
TQPROBE_DONE_RE = re.compile(
    r"TQPROBE DONE best_arg=(-?\d+) restored_arg=(-?\d+) "
    r"monitor=(ON|OFF)")
TQPROBE_ARG_RE = re.compile(
    r"TQPROBE arg=(-?\d+) return=(-?\d+) callbacks=(\d+)")
HOMESW_RE = re.compile(r"HOMESW updates=(\d+) last8=([-\d,]+)")
ERR_CODE_RE = re.compile(
    r"(?:code=|error\s+|ERROR\s+|WARNING:\s+|"
    r"error code int32\[0\] = )(\d{3})\b")

HELP = """
Commands / فرمان‌ها:
  y+ 20    حرکت در محور Y به اندازه +۲۰ میلی‌متر
           (move: axis x/y/z, + or -, mm; number optional, default 10)
  y- 10    حرکت در محور Y به اندازه -۱۰ میلی‌متر
  z+       حرکت +۱۰ میلی‌متر در Z (عدد پیش‌فرض ۱۰ است)
  pitch -10000  کج کردن مچ (پیچ) به اندازه هزارم درجه
           (wrist pitch in thousandths of a degree, +-30000;
           e.g. -10000 = -10 degrees, tilts the pencil down)
  open     باز کردن گیره (open gripper)
  close    بستن گیره (close gripper)
  jaw      خواندن عرض گیره (read gripper width, mm + %)
  gripmm 25  تنظیم عرض گیره به میلی‌متر (gripper to width
           in mm, 0..70, via JawMetric)
  goto near1  رفتن مستقیم به نقطه ذخیره‌شده near1
           (absolute move to a saved point; unknown name
           lists the saved names)
  gotoxyz 229.1 0 64.3  رفتن مستقیم به مختصات (میلی‌متر)
           (v42: ONE smooth absolute MoveLinear to X Y Z
           in mm, pitch/roll held; through the safety box
           and the native gate - no staircase of jog steps)
  sgoto 100 50  رفتن نوک مداد به مختصات ورق (میلی‌متر از
           گوشه ۱) (v43: move the PENCIL TIP to sheet
           coordinates s/w in mm from true corner1, at the
           drawing pitch -113 deg, tip-frame IK; optional
           third number = absolute tip Z in mm, otherwise
           the tip keeps its current height)
  tippos   موقعیت نوک مداد (current PENCIL TIP position
           from the v43 tip-frame model - the TCP print is
           ~74mm away from the tip)
  speed 50  سرعت جلسه (v42: runtime speed 1-100 percent;
           no restart and NO re-home needed)
  jgoto near1  رفتن مفصلی به نقطه (joint-interpolated
           travel to a saved point - smoother for long
           pen-up moves; never pen-down)
  jteach near1  ذخیره نقطه از روی زاویه مفصل‌ها (teach the
           named point into the controller from its XYZ via
           IK + SetJoints/ABS_JOINT; teach only, no motion;
           verified by a controller read-back)
  torqueprobe  یافتن آرگومان درست ShowTorque (no-motion
           diagnostic: tries axis selectors 0..6 and 'A',
           counts which one delivers torque callbacks)
  homesw   نمایش وضعیت سوئیچ‌های هوم (home-switch snapshot,
           display only - for 561/563 triage)
  explain 561  معنی کد خطای DLL (what a DLL error code
           means, EN + فارسی; source: Intelitek ERROR.H)
  draw     کشیدن مربع ۱۰۰×۱۰۰ میلی‌متری روی ورق از نقطه corner1
           (draws a 100x100mm square from saved point corner1,
           which is an interior sheet point, not a corner;
           pen-up to the square start first; error if corner1
           is not saved)
  calib    کالیبراسیون ورق: لمس هدایت‌شده هر ۴ گوشه، هر گوشه ۲ بار
           (guided sheet calibration: jog ~10mm above a
           corner, type 'calib', then 'touch' at each corner;
           every corner is touched TWICE and averaged.
           v42: every touch is saved to
           calibration_progress.json IMMEDIATELY; corners
           may be taught in any order - 'corner <1-4>'
           picks which corner the next 'touch' belongs
           to; if a progress file exists, 'calib' offers
           to resume it)
  calib resume  ادامه کالیبراسیون از فایل پیشرفت (v42:
           rebuild calib state from calibration_progress
           .json after a restart/crash - no touch is lost)
  touch    پایین آمدن پله‌ای تا لمس ورق (فقط حین calib)
           (stepped touch, only during calib; at the
           prompt: y = touching, Enter = lower 1mm,
           u = raise 1mm and ask again, a = abort the
           touch safely - the program keeps running)
  draw2    کشیدن مربع در قاب کالیبره‌شده ورق (سریع بالا، آرام پایین)
           (draw in the calibrated sheet frame; needs calib;
           v38: shows a PATH PREVIEW first and asks for
           confirmation unless started with --yes; a
           verification touch guards against a changed
           pencil)
  centre   رفتن بالای مرکز ورق برای لمس بررسی (فقط حین calib)
           (during calib: move above the fitted sheet
           centre for the independent check touch)
  verify corner1  سنجش دقت ISO 9283: ده بار از جهت‌های یکی‌درمیان
           (ISO 9283-style verify: approach the named point
           10 times from alternating directions, print
           AP / RP)
  session  چک‌لیست هدایت‌شده جلسه (guided pre-session
           checklist: torqueprobe, homesw and jteach near1
           run in order with a summary; then calib and
           draw2 are the manual next steps)
  save pick  ذخیره موقعیت فعلی با اسم pick (save point)
  list     نقطه‌های ذخیره‌شده (saved points)
  pos      موقعیت فعلی (current position)
  quit     ذخیره و خروج (save + exit)

  v33: after every MOVE/PITCH/GOTO the bridge waits until
  the robot really stops at the target and prints [live]
  lines (XYZ, pitch, joints J1..J4) every 200ms while it
  moves. SETTLE FAIL means the robot did NOT reach the
  target - do not trust the position. All bridge output
  is also saved in session_log.txt (package root).

  v36: remote operation - start with --check to verify
  the setup without connecting, or --script <file> to run
  commands from a file after READY (aborts on SETTLE
  FAIL / COLLISION / any bridge error line). See
  docs/remote-access-setup.md.

  v37: uniform drawing speed - each side is ONE move,
  corners are passed through without stopping (within
  3mm, or when the distance stops decreasing within
  5mm); a corner missed by more than 5mm aborts with
  PATH OVERSHOOT. After draw/draw2 a SPEED UNIFORMITY
  report shows the measured TCP speed per side.
"""


class JogBridge:
    """Run probe.exe bridge-jog and collect its reply lines."""

    def __init__(self, probe_path, speed, home_speed=100,
                 log_file=None):
        self.ready = threading.Event()
        self.positions = queue.Queue()   # array3 lists from STATUS/MOVE
        self.points = queue.Queue()      # (xyz, joints) from MARK
        self.failures = queue.Queue()    # MARK failure notices
        self.settle_failures = queue.Queue()  # v33 SETTLE FAIL lines
        self.collisions = queue.Queue()       # v35 COLLISION lines
        self.path_results = queue.Queue()     # v35 PATH DONE/FAIL
        self.bridge_errors = queue.Queue()    # v36 fnErrMessage lines
        self.overshoots = queue.Queue()       # v37 PATH OVERSHOOT
        self.jteach_results = queue.Queue()   # v40 JTEACH READBACK
        self.tqprobe_results = queue.Queue()  # v41 TQPROBE DONE
        self.tqprobe_args = queue.Queue()     # v41 per-arg lines
        self.homesw_results = queue.Queue()   # v41 HOMESW lines
        self._explained_codes = set()         # v40: annotate once
        self.overshoot_total = 0              # v37, never drained
        # v37: parsed [live] encoder stream for the speed
        # uniformity report: (monotonic_t, (x, y, z) mm).
        # Capped; _live_base counts samples dropped from the
        # front so live_mark() tokens stay valid.
        self.live_samples = []
        self._live_lock = threading.Lock()
        self._live_base = 0
        # v39: FK cross-check state (smart_kinematics): the
        # reader thread feeds every [live] sample's joints +
        # XYZ into it; a sustained divergence means the two
        # controller data paths disagree (see the module's
        # same-controller caveat - advisory, never a trip).
        self.fk_check = kin.FkCrossCheck()
        self.fk_divergence_total = 0
        # v36: running totals, never drained, so --script can
        # notice a failure even after a command handler has
        # already drained the matching queue.
        self.settle_fail_total = 0
        self.collision_total = 0
        self.bridge_error_total = 0
        self.log_file = log_file         # v33 session log (tee target)
        self.proc = subprocess.Popen(
            [str(probe_path), "bridge-jog", str(speed),
             str(home_speed)],
            cwd=os.path.dirname(str(probe_path)) or None,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        self.reader = threading.Thread(target=self._read_output,
                                       daemon=True)
        self.reader.start()

    def _read_output(self):
        for line in self.proc.stdout:
            line = line.rstrip("\r\n")
            # v33: tee every bridge line into the session log
            # exactly as the bridge printed it.
            if self.log_file is not None:
                try:
                    self.log_file.write(line + "\n")
                    self.log_file.flush()
                except (OSError, ValueError):
                    pass
            print(f"[bridge] {line}", flush=True)
            stripped = line.strip()
            if stripped == "READY":
                self.ready.set()
                continue
            if "error code int32[0] =" in line:
                # v36: a native fnErrMessage callback fired
                # (911, 201, 561, ...). Counted + queued so
                # --script can abort on ANY bridge error line.
                # Tolerated errors (561, retried 911) are
                # counted too - the script runner only looks
                # at lines from AFTER READY, and homing's 561
                # happens before READY.
                self.bridge_error_total += 1
                self.bridge_errors.put(line)
            tqd = TQPROBE_DONE_RE.search(line)
            if tqd:
                # v41: final torqueprobe verdict, queued for
                # the guided 'session' checklist.
                try:
                    self.tqprobe_results.put({
                        "best_arg": int(tqd.group(1)),
                        "restored_arg": int(tqd.group(2)),
                        "monitor": tqd.group(3),
                    })
                except ValueError:
                    pass
                continue
            tqa = TQPROBE_ARG_RE.search(line)
            if tqa:
                try:
                    self.tqprobe_args.put({
                        "arg": int(tqa.group(1)),
                        "ret": int(tqa.group(2)),
                        "callbacks": int(tqa.group(3)),
                    })
                except ValueError:
                    pass
                continue
            hsw = HOMESW_RE.search(line)
            if hsw:
                try:
                    self.homesw_results.put({
                        "updates": int(hsw.group(1)),
                        "last8": [int(v) for v in
                                  hsw.group(2).split(",")],
                    })
                except ValueError:
                    pass
                continue
            jt = JTEACH_RE.search(line)
            if jt:
                # v40: native JTEACH verification read-back.
                try:
                    self.jteach_results.put({
                        "type": int(jt.group(1)),
                        "joints": [int(v) for v in
                                   jt.group(2).split(",")],
                        "xyz_um": [int(v) for v in
                                   jt.group(3).split(",")],
                    })
                except ValueError:
                    pass
                continue
            em = ERR_CODE_RE.search(line)
            if em:
                # v40: annotate each documented error code
                # ONCE per session, in place, from Intelitek's
                # own ERROR.H table (smart.ERROR_INFO).
                try:
                    code = int(em.group(1))
                except ValueError:
                    code = None
                if code is not None and \
                        code not in self._explained_codes:
                    text = smart.format_error_explanation(code)
                    if text is not None:
                        self._explained_codes.add(code)
                        print(text, flush=True)
            match = POINT_RE.match(stripped)
            if match:
                try:
                    xyz = [int(v) for v in match.group(1).split(",")]
                    joints = [int(v) for v in match.group(2).split(",")]
                    self.points.put((xyz, joints))
                except ValueError:
                    print(f"ERROR: could not parse POINT line: {line}")
                continue
            if "point NOT printed" in line:
                self.failures.put(line)
                continue
            if "SETTLE FAIL" in line:
                # v33: the arm did not settle at its target;
                # draw_square checks this queue after its GOTO.
                self.settle_fail_total += 1  # v36 counter
                self.settle_failures.put(line)
                continue
            if "COLLISION" in line:
                # v35: a collision detector tripped in the
                # bridge; the bridge ends the session itself.
                # v41 fix: count each EVENT once. The native
                # prints up to three lines per trip (the
                # "COLLISION source=..." trip line, the
                # "COLLISION: Stop('A')..." line and a later
                # "Session ended after COLLISION..." line);
                # v35-v40 counted all of them, inflating the
                # v36 script-abort counter and its message.
                # Only the trip line itself counts now.
                if stripped.startswith("COLLISION source="):
                    self.collision_total += 1  # v36 counter
                    self.collisions.put(line)
                continue
            if stripped in ("PATH DONE", "PATH FAIL"):
                self.path_results.put(stripped)
                continue
            if "PATH OVERSHOOT" in line:
                # v37: the arm missed a via point by >5mm and
                # the bridge aborted the PATH (a PATH FAIL
                # line still follows). send_path turns this
                # into an "overshoot" result.
                self.overshoot_total += 1
                self.overshoots.put(line)
                continue
            live = LIVE_RE.search(line)
            if live:
                # v37: keep the encoder stream for the
                # post-draw speed uniformity report.
                try:
                    sample = (time.monotonic(),
                              (float(live.group(1)),
                               float(live.group(2)),
                               float(live.group(3))))
                    with self._live_lock:
                        self.live_samples.append(sample)
                        if len(self.live_samples) > 20000:
                            del self.live_samples[:10000]
                            self._live_base += 10000
                except ValueError:
                    pass
                # v39: FK cross-check - FK(joints) against
                # the XYZ from the same sample. A sustained
                # divergence is printed ONCE per latch; it
                # never stops motion (both values come from
                # the one controller - it flags corrupt data
                # or a broken model assumption, and draw2's
                # pre-flight refuses to start while latched).
                if live.group(5) is not None:
                    try:
                        joints = [float(live.group(i))
                                  for i in range(5, 10)]
                        xyz = (float(live.group(1)),
                               float(live.group(2)),
                               float(live.group(3)))
                        was = self.fk_check.diverged
                        err = self.fk_check.feed(joints, xyz)
                        if err is not None and \
                                self.fk_check.diverged and \
                                not was:
                            self.fk_divergence_total += 1
                            print(f"[fk] DIVERGENCE: FK(joints) "
                                  f"disagrees with the "
                                  f"reported XYZ by "
                                  f"{err:.1f}mm (sustained) - "
                                  f"controller data paths "
                                  f"inconsistent; treat "
                                  f"positions with suspicion.",
                                  flush=True)
                    except ValueError:
                        pass
                continue
            match = POS_RE.search(line)
            if match:
                try:
                    values = [int(v) for v in match.group(1).split(",")]
                    self.positions.put(values)
                except ValueError:
                    pass

    def wait_ready(self, timeout=READY_TIMEOUT):
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.ready.wait(0.2):
                return True
            if self.proc.poll() is not None:
                return False
        return False

    def alive(self):
        return self.proc.poll() is None

    def send(self, command):
        if not self.alive():
            print(f"ERROR: bridge already exited, cannot send {command}.")
            return False
        try:
            self.proc.stdin.write(command + "\n")
            self.proc.stdin.flush()
        except (BrokenPipeError, OSError) as exc:
            print(f"ERROR: sending {command} failed: {exc}")
            return False
        print(f"SENT {command}", flush=True)
        return True

    @staticmethod
    def _drain(q):
        while True:
            try:
                q.get_nowait()
            except queue.Empty:
                return

    def wait_position(self, timeout=REPLY_TIMEOUT):
        """Wait for the next array3 reply; return it or None."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            if not self.alive() and self.positions.empty():
                return None
            try:
                return self.positions.get(timeout=0.2)
            except queue.Empty:
                continue
        return None

    def current_position(self, timeout=REPLY_TIMEOUT):
        """Send STATUS and wait for the position reply."""
        self._drain(self.positions)
        if not self.send("STATUS"):
            return None
        return self.wait_position(timeout)

    def send_path(self, points5, speed_pct, pass_um=3000,
                  timeout=300, passes_um=None):
        """Run one native PATH (continuous multi-point).

        v38 protocol: the header keeps the default pass_um;
        every PT line also carries its PER-POINT pass as a
        6th value (0 = fine / full settle for process points
        such as the touch point; >0 = via pass-through).
        passes_um defaults to [0, pass_um..., 0] (first and
        final points fine). smart.capped_pass_values applies
        the ABB/KUKA 50%-of-shorter-adjacent-segment cap and
        any clamp is printed before motion starts.
        Returns ("done"|"fail"|"collision"|"overshoot"|None,
        position) as before.
        """
        if passes_um is None:
            passes_um = [0] + [int(pass_um)] * max(0, len(points5) - 2) + ([0] if points5 else [])
        effective, notes = smart.capped_pass_values(points5, passes_um)
        for note in notes:
            print(f"PATH PASS CAP: {note}", flush=True)
        self.last_path_passes = effective
        self._drain(self.positions)
        self._drain(self.path_results)
        self._drain(self.collisions)
        overshoots = getattr(self, "overshoots", None)
        if overshoots is not None:
            self._drain(overshoots)
        if not self.send(f"PATH {len(points5)} {speed_pct} "
                         f"{pass_um}"):
            return None, None
        for pt, pv in zip(points5, effective):
            if not self.send(
                    "PT " + " ".join(str(int(v)) for v in pt[:5])
                    + f" {int(pv)}"):
                return None, None
        deadline = time.time() + timeout
        result = None
        while time.time() < deadline:
            if not self.collisions.empty():
                self.collisions.get()
                return "collision", None
            try:
                result = self.path_results.get(timeout=0.2)
                break
            except queue.Empty:
                if not self.alive():
                    return None, None
        if result is None:
            return None, None
        position = self.wait_position(REPLY_TIMEOUT)
        overshoots = getattr(self, "overshoots", None)
        if overshoots is not None and not overshoots.empty():
            self._drain(overshoots)
            return "overshoot", position
        return ("done" if result == "PATH DONE" else "fail"), \
            position

    def live_mark(self):
        """Token for the [live] stream position (v37)."""
        with self._live_lock:
            return self._live_base + len(self.live_samples)

    def live_since(self, mark):
        """[live] samples recorded since live_mark() (v37).

        Each sample is (monotonic_seconds, (x, y, z) mm).
        """
        with self._live_lock:
            start = max(0, mark - self._live_base)
            return list(self.live_samples[start:])

    def wait_jteach(self, timeout=15):
        """v40: wait for a JTEACH READBACK dict or None."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            if not self.alive() and self.jteach_results.empty():
                return None
            try:
                return self.jteach_results.get(timeout=0.2)
            except queue.Empty:
                continue
        return None

    def wait_point(self, timeout=REPLY_TIMEOUT):
        """Wait for a MARK reply: (xyz, joints) or None."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            if not self.alive() and self.points.empty() \
                    and self.failures.empty():
                return None
            try:
                return self.points.get(timeout=0.2)
            except queue.Empty:
                pass
            if not self.failures.empty():
                self.failures.get()
                return None
        return None

    def close(self):
        if self.alive():
            self.send("QUIT")
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                print("Bridge did not exit on QUIT; terminating it.")
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
        # Let the reader thread flush the last lines into the
        # session log before closing it (v33).
        self.reader.join(timeout=2)
        if self.log_file is not None:
            try:
                self.log_file.close()
            except OSError:
                pass
            self.log_file = None
        print("Bridge closed.")


def fmt_mm(array3):
    return (f"X={array3[0] / 1000:.1f} Y={array3[1] / 1000:.1f} "
            f"Z={array3[2] / 1000:.1f} mm")


def print_points(points):
    if not points:
        print("No points saved yet. / هنوز نقطه‌ای ذخیره نشده.")
        return
    print(f"{len(points)} point(s):")
    for point in points:
        print(f"  {point['name']}: xyz_um={point.get('xyz_um')} "
              f"joints_mdeg={point.get('joints_mdeg')}")


# v34 safety (review pass 2): a saved point used by `goto`
# or `draw` must lie inside a generous box around the READY
# (home) position. The native GOTO has NO clamp, so this
# Python check is the only guard against a corrupted or
# hand-edited points_library.json sending the arm to an
# extreme absolute position (e.g. metres into the floor).
# The box is deliberately wider than the jog limits - the
# floor touch point corner1 sits at Z -474mm from home -
# but still far inside the arm's physical reach.
GOTO_BOX_MM = {"x": (-350, 350), "y": (-350, 350),
               "z": (-650, 250)}
GOTO_PITCH_DELTA_MDEG = 180000   # +-180 deg vs the start pitch
GOTO_ROLL_DELTA_MDEG = 60000     # +-60 deg vs the start roll


def goto_target_ok(start5, xyz_um):
    """True if an absolute GOTO target is inside the v34 box.

    start5 and xyz_um are [x, y, z, pitch, roll] in um/mdeg.
    """
    if len(xyz_um) < 5 or len(start5) < 5:
        return False
    for i, axis in enumerate(("x", "y", "z")):
        low, high = GOTO_BOX_MM[axis]
        rel_mm = (xyz_um[i] - start5[i]) / 1000
        if rel_mm < low or rel_mm > high:
            return False
    if abs(xyz_um[3] - start5[3]) > GOTO_PITCH_DELTA_MDEG:
        return False
    if abs(xyz_um[4] - start5[4]) > GOTO_ROLL_DELTA_MDEG:
        return False
    return True


# ----------------------------------------------------------------
# v43 session-integrity guards (each maps to a real session
# death on 27-28 Dec 2026; see docs/v43-changes.md):
#  * ZERO-LENGTH refusal: a GOTO/gotoxyz whose target is
#    within 0.3mm of the CURRENT read-back is refused BEFORE
#    sending - a zero-length MoveLinear is what produced
#    error 586 "Invalid motion duration" and killed the
#    session twice (the first issue of a small move can
#    execute LATE, so a blind re-issue lands on an arm that
#    is already there). The native probe v43 gate enforces
#    the same rule below this layer.
#  * RESIDUAL print: after every settled absolute move the
#    target-vs-final-read-back residual is printed in mm,
#    so a swallowed or late move is VISIBLE, never silent.
#    On SETTLE FAIL nothing is retried automatically -
#    the residual is reported and the operator decides.
#  * PITCH CONTEXT: after homing the arm sits at the home
#    pitch (-63.55 deg) and gotoxyz holds whatever pitch is
#    current; until a pitch-setting command (goto a saved
#    point, pitch, sgoto) runs, gotoxyz prints an explicit
#    warning instead of silently travelling at home pitch
#    (the 23:59 wrong-pitch descent on 27 Dec).
# ----------------------------------------------------------------
ZERO_LENGTH_MIN_MM = 0.3
DRAW_PITCH_MDEG = -113000   # v43: pencil-vertical pitch


def pose_distance_mm(a5, b5):
    """3D XYZ distance (mm) between two um/mdeg poses."""
    return math.sqrt(sum(((a5[i] - b5[i]) / 1000.0) ** 2
                         for i in range(3)))


def refuse_zero_length(current5, target5, what):
    """True (and a printed refusal) when target5 is within
    ZERO_LENGTH_MIN_MM of the current read-back pose."""
    if current5 is None or target5 is None:
        return False
    d = pose_distance_mm(current5, target5)
    if d < ZERO_LENGTH_MIN_MM:
        print(f"REFUSED {what} (v43 guard): target is "
              f"{d:.2f}mm from the current position - a "
              f"zero-length move risks DLL error 586 "
              f"('Invalid motion duration') and would end "
              f"the session. NOT sent. (The arm may already "
              f"be there - a previous small move can execute "
              f"late; check 'pos' first.)")
        print("رد شد: هدف تقریباً همان جای فعلی است؛ "
              "حرکت نفرستادم.")
        return True
    return False


def print_residual(target5, final5, what):
    """Print the explicit target-vs-read-back residual
    (mm) after a settled move; returns |residual| in mm."""
    if target5 is None or final5 is None:
        return None
    d = [((final5[i] - target5[i]) / 1000.0)
         for i in range(3)]
    mag = math.sqrt(sum(v * v for v in d))
    print(f"RESIDUAL {what}: dX={d[0]:+.2f} dY={d[1]:+.2f} "
          f"dZ={d[2]:+.2f} |d|={mag:.2f}mm "
          f"(final read-back vs target)")
    return mag


def settle_failed(bridge):
    """Drain the bridge SETTLE FAIL queue; True if any arrived.

    The bridge prints a SETTLE FAIL line BEFORE the position
    reply of the same command, so by the time a position
    reply has been read, the failure for that command is
    already queued here (v34 review pass 2: interactive
    goto/move/pitch now surface it, not just `draw`).
    """
    failed = False
    while not bridge.settle_failures.empty():
        bridge.settle_failures.get()
        failed = True
    return failed


# ----------------------------------------------------------------
# v37: measured speed uniformity report
# ----------------------------------------------------------------

def bridge_live_mark(bridge):
    """live_mark() token, or None for bridges without the
    [live] sample capture (test doubles)."""
    fn = getattr(bridge, "live_mark", None)
    return fn() if fn is not None else None


def print_uniformity_report(bridge, mark, sides_mm, label):
    """Print + log the v37 TCP speed uniformity report.

    sides_mm: [(label, a_xyz_mm, b_xyz_mm)] - the drawn
    sides. Samples come from the bridge [live] stream since
    `mark`. The same lines are appended to session_log.txt
    through the bridge's log file, so the report survives
    with the rest of the trace.
    """
    if mark is None or not hasattr(bridge, "live_since"):
        return
    samples = bridge.live_since(mark)
    lines = [f"{label} SPEED REPORT: {len(samples)} encoder "
             "samples from the [live] stream"]
    if samples:
        lines += smart.format_uniformity_report(
            smart.uniformity_report(samples, sides_mm))
    else:
        lines.append("  no [live] samples captured - speed "
                     "not measured")
    log_file = getattr(bridge, "log_file", None)
    for line in lines:
        print(line, flush=True)
        if log_file is not None:
            try:
                log_file.write(line + "\n")
                log_file.flush()
            except (OSError, ValueError):
                pass


# ----------------------------------------------------------------
# v36: remote operation helpers (--check / --script)
# ----------------------------------------------------------------

def bridge_error_snapshot(bridge):
    """(settle_fails, collisions, bridge_errors) totals.

    Uses the JogBridge running counters when present (they
    are never drained, unlike the queues); falls back to the
    live queue sizes so simple test doubles also work.
    """
    def total(counter, queue_name):
        value = getattr(bridge, counter, None)
        if value is not None:
            return value
        q = getattr(bridge, queue_name, None)
        return q.qsize() if q is not None else 0

    return (total("settle_fail_total", "settle_failures"),
            total("collision_total", "collisions"),
            total("bridge_error_total", "bridge_errors"))


def script_failure_reason(before, after):
    """Compare two bridge_error_snapshot() tuples.

    Returns "COLLISION" / "SETTLE FAIL" / "bridge error
    line" if the matching total grew, else None. COLLISION
    is reported first: it is the most serious and the
    bridge ends the session itself when it trips.
    """
    if after[1] > before[1]:
        return "COLLISION"
    if after[0] > before[0]:
        return "SETTLE FAIL"
    if after[2] > before[2]:
        return "bridge error line"
    return None


def load_script(path):
    """Read a --script file into a list of commands (v36).

    Blank lines and lines whose first non-space character
    is '#' are skipped; commands are stripped and lowered,
    exactly as if typed at the interactive prompt.
    """
    commands = []
    for raw in Path(path).read_text(
            encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        commands.append(line.lower())
    return commands


def _ask(prompt):
    """input() routed through one place (v36).

    Interactive prompts and the calib 'touch' confirmation
    read real stdin. In --script mode the script file drives
    the main commands, but sub-prompts still read stdin -
    over SSH that is the SSH channel, so they can be
    answered live. EOF raises EOFError for the caller.
    """
    return input(prompt)


def run_check(probe_path, library_path):
    """v36 --check: verify the setup WITHOUT the robot.

    Prints versions, paths, the points library contents and
    the calibration state, then exits. The bridge is NEVER
    constructed here, so nothing connects to the robot and
    this is safe to run over SSH before any motion session.
    Returns 0 when probe.exe exists and the library parses,
    else 1.
    """
    print(f"CHECK ({VERSION}): setup verification only - "
          "NO robot connection is made.")
    print(f"  jog_record version : {VERSION}")
    print(f"  smart module       : {smart.__file__}")
    print(f"  Python             : {sys.version.split()[0]} "
          f"({sys.executable})")
    print(f"  package root       : {PACKAGE_ROOT}")
    ok = True
    if probe_path.is_file():
        print(f"  probe.exe          : {probe_path} "
              f"({probe_path.stat().st_size} bytes)")
    else:
        print(f"  probe.exe          : NOT FOUND at {probe_path} "
              "- copy the package cpp\\probe.exe to "
              "C:\\Intelitek\\SCORBASE\\BIN first.")
        ok = False
    print(f"  session log        : {SESSION_LOG}")
    print(f"  points library     : {library_path}")
    try:
        points = load_library(library_path)
    except ValueError as exc:
        print(f"  points             : ERROR: {exc}")
        return 1
    if points:
        print(f"  points ({len(points)} saved):")
        for point in points:
            print(f"    {point.get('name')}: "
                  f"xyz_um={point.get('xyz_um')} "
                  f"joints_mdeg={point.get('joints_mdeg')}")
    else:
        print("  points             : (none saved yet)")
    calib = smart.load_calibration(CALIBRATION_FILE)
    if calib is None:
        print(f"  calibration        : not present "
              f"({CALIBRATION_FILE}); run 'calib' in a "
              "session before 'draw2'.")
    else:
        print(f"  calibration        : present, "
              f"valid={calib.get('valid')}, mean touch Z "
              f"{calib.get('mean_touch_z_mm')}mm, "
              f"{len(calib.get('problems', []))} problem(s), "
              f"{len(calib.get('warnings', []))} warning(s)")
        for problem in calib.get("problems", []):
            print(f"    problem: {problem}")
    # v42: report any resumable calibration progress.
    progress = load_calibration_progress()
    if progress is not None and \
            progress_touch_count(progress) > 0:
        print(f"  calib progress     : "
              f"{progress_touch_count(progress)}/8 touches "
              f"stored ({progress.get('saved_at', '?')}), "
              f"stage {progress.get('stage', 'corners')} - "
              "'calib resume' in a session continues it")
    else:
        print("  calib progress     : none stored")
    print("CHECK DONE: " + ("setup looks ready."
                             if ok else
                             "problems found, see above."))
    return 0 if ok else 1


def refresh_position(bridge, what):
    """Re-read the position after a timed-out motion reply.

    v34 review pass 3: if a MOVE/PITCH/GOTO reply times
    out, the tracked position would otherwise go stale and
    the cumulative jog guards would be computed from where
    the arm USED to be. Returns the fresh position list,
    or None if it cannot be read (caller ends the session).
    """
    print(f"ERROR: no position reply after {what}; "
          "re-reading the position before anything else "
          "moves...")
    return bridge.current_position()


DRAW_SIDE_MM = 100          # square side drawn by `draw` (v32)
DRAW_STEP_MM = 10           # per-step chunk while drawing (smooth)
DRAW_TRAVEL_STEP_MM = 30    # per-step chunk for pen-up travel
DRAW_START_DX_MM = 20       # square start S, relative to corner1
DRAW_START_DY_MM = -43      # (corner1 is an interior sheet point)
DRAW_RAISE_UM = 15000       # GOTO this far above corner1
DRAW_TOUCH_DOWN_MM = 15     # exactly back down to touch Z
                            # (v41 audit: the v33 +1mm of
                            # pressure broke the pencil lead
                            # on 26 Dec; zero extra pressure)
DRAW_LIFT_MM = 20           # lift after the last side


def _chunks(total_mm, step_mm):
    """Split a signed mm move into steps of at most step_mm."""
    steps = []
    remaining = total_mm
    while remaining != 0:
        step = max(-step_mm, min(step_mm, remaining))
        steps.append(step)
        remaining -= step
    return steps


def draw_square(bridge, xyz_um, path_speed=10):
    """Draw a 100x100mm square on the sheet (v32, corrected).

    v33: after the opening GOTO, the bridge reply is checked
    for SETTLE FAIL and for a position mismatch against the
    GOTO target; if either appears, the draw aborts before
    any further motion (the v32 run drew the whole square in
    the air because the GOTO was still moving when the next
    MOVE was sent).

    xyz_um is the saved corner1 point [x, y, z, pitch, roll]
    in micrometres / thousandths of a degree. Despite its
    name, corner1 is an INTERIOR point of the A4 sheet
    (210x297mm): measured on the sheet it sits 78mm from the
    bottom edge (radial/X direction), 98mm from the left edge
    and 115mm from the right edge (Y direction). The v31
    routine wrongly treated it as a sheet corner and ran a
    150mm square off the top edge; this version first moves
    to a start point S offset from corner1 so the whole
    square stays on the sheet with wide margins.

    Sequence, using the existing bridge commands (GOTO takes
    um, MOVE takes mm integers):
      1. GOTO corner1 with Z raised +15000 um (pen up).
      2. Pen-up MOVE to S, relative to corner1: +20mm in X
         (one step), then -43mm in Y (steps of -30, -13).
      3. MOVE 0 0 -15 (mm): down to exactly corner1 Z,
         so the pencil touches with ZERO extra pressure
         (v41 audit: the v33 -1mm pressure over the touch
         Z broke the pencil lead on 26 Dec 2026).
      4. Four sides of 100mm (+X, +Y, -X, -Y) as ONE PATH
         (v37: one MoveLinear per side, corners passed
         through, constant feed at path_speed; the v32
         chunked 10mm MOVE steps are only the fallback if
         the PATH fails; a PATH OVERSHOOT aborts with no
         fallback).
      5. MOVE 0 0 +20 (mm): lift the pencil 20000 um.
    A measured speed uniformity report follows (v37).

    Sheet footprint (u = mm from the bottom edge along the
    length, v = mm from the left edge along the width):
    S is at u = 78+20 = 98, v = 98-43 = 55, and the square
    spans u 98..198, v 55..155. Margins: 98mm to the bottom
    edge, 99mm to the top, 55mm to each side edge - far
    beyond the 10mm minimum. If the Y sign turns out flipped
    on hardware, the square instead spans v 41..141, still
    inside the sheet with >=41mm margins.
    Progress is printed per side. Returns the last position
    (array3 list), or None if any step fails.
    """
    x, y, z, pitch, roll = xyz_um[:5]

    def step(command, label, timeout=REPLY_TIMEOUT):
        bridge._drain(bridge.positions)
        if not bridge.send(command):
            return None
        position = bridge.wait_position(timeout)
        if position is None:
            print(f"ERROR: no position reply during draw "
                  f"({label}).")
        return position

    print("DRAW: going to corner1, 15mm above it...")
    bridge._drain(bridge.positions)
    bridge._drain(bridge.settle_failures)
    if not bridge.send(
            f"GOTO {x} {y} {z + DRAW_RAISE_UM} {pitch} {roll}"):
        return None
    position = bridge.wait_position(GOTO_REPLY_TIMEOUT)
    if position is None:
        print("ERROR: no position reply during draw "
              "(GOTO corner1).")
        return None
    # v33 settle check: the GOTO must have ended stable at
    # the target (same tolerances as the bridge: 3000um for
    # XYZ, 2000mdeg for pitch/roll). A SETTLE FAIL line or a
    # mismatched position aborts the draw here, before the
    # pencil moves anywhere else.
    settle_failed = False
    while not bridge.settle_failures.empty():
        bridge.settle_failures.get()
        settle_failed = True
    target = (x, y, z + DRAW_RAISE_UM, pitch, roll)
    mismatch = len(position) < 5 or any(
        abs(position[i] - target[i]) > (3000 if i < 3 else 2000)
        for i in range(5))
    if settle_failed or mismatch:
        print("DRAW ABORTED: the robot did NOT settle at "
              "corner1 (SETTLE FAIL or position mismatch), "
              "so the square was NOT drawn. Check the "
              "[bridge] lines above and session_log.txt.")
        print("نقاشی لغو شد: ربات در نقطه شروع ثابت نشد؛ "
              "هیچ خطی کشیده نشد.")
        return None
    print(f"DRAW: pen-up move to the square start "
          f"({DRAW_START_DX_MM:+d}mm X, {DRAW_START_DY_MM:+d}mm Y "
          f"from corner1)...")
    for dx in _chunks(DRAW_START_DX_MM, DRAW_TRAVEL_STEP_MM):
        position = step(f"MOVE {dx} 0 0", "travel to start")
        if position is None:
            return None
    for dy in _chunks(DRAW_START_DY_MM, DRAW_TRAVEL_STEP_MM):
        position = step(f"MOVE 0 {dy} 0", "travel to start")
        if position is None:
            return None
    print("DRAW: pencil down to the sheet "
          "(touch, zero extra pressure)...")
    position = step(f"MOVE 0 0 {-DRAW_TOUCH_DOWN_MM}",
                    "touch down")
    if position is None:
        return None
    # v37: the four sides as ONE continuous PATH - one
    # MoveLinear per side, corners passed through without
    # stopping, speed set once - instead of 40 settled 10mm
    # MOVEs (the step-and-stop feel Maysam asked to fix).
    # The PATH starts at the measured touch position.
    side_um = DRAW_SIDE_MM * 1000
    corners = [[position[0], position[1], position[2],
                pitch, roll]]
    for dx_um, dy_um in ((side_um, 0), (0, side_um),
                         (-side_um, 0), (0, -side_um)):
        prev = corners[-1]
        corners.append([prev[0] + dx_um, prev[1] + dy_um,
                        prev[2], pitch, roll])
    sides_mm = [(f"side {i + 1}",
                 tuple(v / 1000.0 for v in corners[i][:3]),
                 tuple(v / 1000.0 for v in corners[i + 1][:3]))
                for i in range(4)]
    mark = bridge_live_mark(bridge)
    print(f"DRAW: drawing the 4 sides as ONE PATH at "
          f"{path_speed}% (uniform speed, corners blend)...")
    result, path_pos = bridge.send_path(corners, path_speed,
                                        3000)
    if result == "collision":
        print("DRAW ABORTED: COLLISION during the sides "
              "(see above).")
        return None
    if result == "overshoot":
        print("DRAW ABORTED: PATH OVERSHOOT - a corner was "
              "missed by more than 5mm, so the square would "
              "be wrong. Lifting the pencil; nothing more "
              "is drawn.")
        print("نقاشی لغو شد: ربات از گوشه بیش از حد رد شد؛ "
              "خط اشتباه کشیده نمی‌شود.")
        step(f"MOVE 0 0 {DRAW_LIFT_MM}", "lift after overshoot")
        return None
    if result == "done":
        position = path_pos
        if position is None:
            position = step("STATUS", "final position")
            if position is None:
                return None
    else:
        # PATH itself failed (not collision/overshoot):
        # fall back to the v32 chunked steps, which settle
        # at every 10mm step - slower and step-and-stop,
        # but proven on hardware.
        print("DRAW: PATH failed; falling back to the "
              "chunked 10mm steps.")
        sides = ((DRAW_STEP_MM, 0, "+X"),
                 (0, DRAW_STEP_MM, "+Y"),
                 (-DRAW_STEP_MM, 0, "-X"),
                 (0, -DRAW_STEP_MM, "-Y"))
        steps_per_side = DRAW_SIDE_MM // DRAW_STEP_MM
        for index, (dx, dy, label) in enumerate(sides,
                                                 start=1):
            print(f"DRAW: side {index}/4: {label} "
                  f"{DRAW_SIDE_MM}mm ({steps_per_side} steps "
                  f"of {DRAW_STEP_MM}mm)...")
            for _ in range(steps_per_side):
                position = step(f"MOVE {dx} {dy} 0",
                                f"side {index}")
                if position is None:
                    return None
    print("DRAW: square done, lifting the pencil 20mm...")
    position = step(f"MOVE 0 0 {DRAW_LIFT_MM}", "lift")
    if position is None:
        return None
    print_uniformity_report(bridge, mark, sides_mm, "DRAW")
    print("DRAW DONE. / نقاشی تمام شد.")
    return position


# ----------------------------------------------------------------
# v35: calibration (calib / touch) and calibrated draw (draw2)
# ----------------------------------------------------------------

CALIB_CORNERS = [
    ("corner1", "bottom-left (edge nearest the robot, left)"),
    ("corner2", "bottom-right (edge nearest the robot, right)"),
    ("corner3", "top-right (far edge, right)"),
    ("corner4", "top-left (far edge, left)"),
]
TOUCH_STEPS_MM = (5, 2, 1)   # then 1mm repeats
TOUCH_MAX_DESCENT_MM = 40


def _bridge_move(bridge, dx, dy, dz):
    """Send one MOVE and return the position reply (or None)."""
    bridge._drain(bridge.positions)
    if not bridge.send(f"MOVE {dx} {dy} {dz}"):
        return None
    return bridge.wait_position()


def guided_touch(bridge):
    """Stepped descent until the user confirms the touch.

    Descends 5, 2, 1, 1... mm, asking after every step.
    ZERO extra pressure: the first confirmed step IS the
    touch point. Returns the MARK (xyz, joints) at the
    touch, or None. The pencil is lifted 10mm afterwards.

    v42 answers at the prompt: 'y' confirms, Enter lowers,
    'u' raises 1mm and re-asks (no record), 'a' aborts the
    touch safely (lift 10mm, return None, program keeps
    running). KeyboardInterrupt anywhere in the touch does
    the same safe abort.
    """
    print("TOUCH: descending in steps; after each step tell "
          "me if the pencil touches the sheet.")
    print("پایین می‌آیم؛ هر قدم بگو رسید یا نه.")
    # v38 (standards SS5.2): approach the touch XY from the
    # SAME direction every time (backlash consistency): back
    # off 10mm in -X, then re-approach in +X, ending at the
    # same XY the operator jogged to, at the same height.
    start = None
    try:
        start = bridge.current_position()
    except Exception:
        start = None
    if start is not None:
        print("TOUCH: same-direction approach (-10mm X, "
              "then +10mm X) for backlash consistency...")
        if _bridge_move(bridge, -10, 0, 0) is None or \
                _bridge_move(bridge, 10, 0, 0) is None:
            print("ERROR: same-direction approach failed.")
            return None
    descended = 0
    step_index = 0
    # v39: in --sim mode there is no operator and no real
    # pencil: auto-confirm the touch synthetically once the
    # descent reaches the fake bridge's sheet height, the
    # same way calib's touches are synthetic in sim. Without
    # this, the draw2 pencil-change guard (which calls this
    # function) blocked forever on a stdin prompt in
    # sim + script rehearsals.
    sim_touch_z = None
    if getattr(bridge, "is_sim", False):
        sim_touch_z = bridge.synthetic_touch_z_um()
        print("TOUCH (sim): auto-confirm is ON at the "
              "synthetic sheet height; no prompt will be "
              "asked.")
    # v42: the whole descent runs under ONE KeyboardInterrupt
    # guard. In v41 the interrupt was only caught around the
    # prompt; a Ctrl-C that landed during a descent MOVE
    # propagated out of main() and closed the whole program
    # (it did exactly that in the first live calib session).
    # Now any interrupt inside a touch aborts the TOUCH,
    # lifts 10mm and returns None - the session keeps
    # running.
    try:
        while descended < TOUCH_MAX_DESCENT_MM:
            step = TOUCH_STEPS_MM[min(step_index,
                                      len(TOUCH_STEPS_MM) - 1)]
            step_index += 1
            position = _bridge_move(bridge, 0, 0, -step)
            if position is None:
                print("ERROR: no position reply during touch.")
                return None
            descended += step
            if sim_touch_z is not None:
                if position[2] <= sim_touch_z + 300:
                    print(f"TOUCH (sim): synthetic touch "
                          f"confirmed at Z={position[2] / 1000:.1f}"
                          f"mm after {descended}mm of descent.")
                    bridge._drain(bridge.points)
                    bridge._drain(bridge.failures)
                    if not bridge.send("MARK"):
                        return None
                    result = bridge.wait_point()
                    _bridge_move(bridge, 0, 0, 10)   # lift clear
                    if result is None:
                        print("ERROR: touch point was NOT "
                              "recorded.")
                    return result
                continue
            # v42 ask loop: 'u' raises 1mm and re-asks at the
            # new height (no record, no further descent);
            # 'a' aborts the touch safely. In v41 neither
            # existed: one step too deep could not be undone
            # inside the dialogue at all.
            while True:
                try:
                    answer = _ask(
                        f"  down {descended}mm total. "
                        "Touching? y = yes, Enter = lower, "
                        "u = up 1mm, a = abort: "
                        ).strip().lower()
                except EOFError:
                    # v36: stdin closed (e.g. the SSH channel
                    # ended) must never keep descending.
                    print("\nTOUCH ABORTED: end of input; "
                          "lifting 10mm.")
                    _bridge_move(bridge, 0, 0, 10)
                    return None
                if answer == "u":
                    if descended <= 0:
                        print("  already at the touch start "
                              "height; cannot raise further.")
                        continue
                    if _bridge_move(bridge, 0, 0, 1) is None:
                        print("ERROR: no position reply "
                              "during touch raise.")
                        return None
                    descended -= 1
                    # Re-approach gently: from here the
                    # descent continues in 1mm steps only.
                    step_index = len(TOUCH_STEPS_MM)
                    print(f"  raised 1mm (down {descended}mm "
                          "total).")
                    continue
                if answer == "a":
                    print("TOUCH ABORTED by operator ('a'); "
                          "lifting 10mm. Nothing recorded - "
                          "the program keeps running.")
                    print("لمس لغو شد؛ برنامه ادامه دارد.")
                    _bridge_move(bridge, 0, 0, 10)
                    return None
                break
            if answer == "y":
                bridge._drain(bridge.points)
                bridge._drain(bridge.failures)
                if not bridge.send("MARK"):
                    return None
                result = bridge.wait_point()
                _bridge_move(bridge, 0, 0, 10)   # lift clear
                if result is None:
                    print("ERROR: touch point was NOT recorded.")
                return result
    except KeyboardInterrupt:
        print("\nTOUCH ABORTED (interrupted); lifting 10mm. "
              "The program keeps running.")
        _bridge_move(bridge, 0, 0, 10)
        return None
    print("ERROR: descended 40mm without a confirmed touch; "
          "stopping the touch here (lifted nothing).")
    _bridge_move(bridge, 0, 0, 10)
    return None


# ----------------------------------------------------------------
# v42: calibration progress persistence, gotoxyz, runtime speed
# ----------------------------------------------------------------

def _now_iso():
    return datetime.now().astimezone().isoformat(
        timespec="seconds")


def save_calibration_progress(calib_state, path=None):
    """Write the in-progress calibration to disk ATOMICALLY.

    v42 requirement 1 ("don't forget that point"): called
    the moment every touch is recorded, whenever the calib
    stage changes, and again on any clean exit mid-calib -
    so a crash, a dropped SSH session or a closed program
    can never lose a confirmed touch again (in v41 the
    touches lived only in memory and died with the
    process, twice in one evening). The write goes to a
    temp file in the same folder and is os.replace()d over
    the target, so even a power cut mid-write cannot leave
    a half-written progress file.
    """
    path = Path(path) if path is not None else \
        CALIBRATION_PROGRESS_FILE
    touches = {}
    for name, pair in calib_state.get("touches", {}).items():
        touches[name] = [
            {"xyz_um": list(t[0]),
             "joints_mdeg": list(t[1]),
             "time": t[2] if len(t) > 2 else None}
            for t in pair]
    data = {
        "version": VERSION,
        "saved_at": _now_iso(),
        "stage": calib_state.get("stage", "corners"),
        "index": calib_state.get("index", 0),
        "center_target": calib_state.get("center_target"),
        "touches": touches,
    }
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data, indent=1),
                   encoding="utf-8")
    os.replace(tmp, path)
    return data


def load_calibration_progress(path=None):
    """Read calibration_progress.json; None if absent/bad.

    Structural validation only: every corner entry must be
    a list of touch dicts with an 8-value xyz_um and an
    8-value joints_mdeg. Anything else is treated as no
    progress (the file may be hand-edited or truncated).
    """
    path = Path(path) if path is not None else \
        CALIBRATION_PROGRESS_FILE
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    touches = data.get("touches")
    if not isinstance(touches, dict):
        return None
    for name, pair in touches.items():
        if name not in dict(CALIB_CORNERS):
            return None
        if not isinstance(pair, list) or len(pair) > 2:
            return None
        for touch in pair:
            if not isinstance(touch, dict):
                return None
            if len(touch.get("xyz_um") or []) != 8:
                return None
            if len(touch.get("joints_mdeg") or []) != 8:
                return None
    if data.get("stage") not in ("corners", "centre"):
        data["stage"] = "corners"
    return data


def clear_calibration_progress(path=None):
    """Remove the progress file (calib finished/aborted)."""
    path = Path(path) if path is not None else \
        CALIBRATION_PROGRESS_FILE
    try:
        path.unlink()
    except OSError:
        pass


def progress_touch_count(data):
    """Total confirmed touches stored in a progress dict."""
    return sum(len(pair)
               for pair in data.get("touches", {}).values())


def calib_state_from_progress(data):
    """Rebuild the main loop's calib_state from progress.

    Touches come back as (xyz, joints, time) triples - the
    third element is the v42 timestamp; averaging ignores
    it. The index points at the first corner with fewer
    than two touches (corners may have been taught in any
    order); when all four are complete the stage is
    'centre', exactly where the interrupted run left off.
    """
    touches = {}
    for name, pair in data.get("touches", {}).items():
        touches[name] = [
            (list(t["xyz_um"]), list(t["joints_mdeg"]),
             t.get("time")) for t in pair]
    state = {"index": 0, "touches": touches,
             "stage": data.get("stage", "corners"),
             "center_target": data.get("center_target")}
    nxt = next_incomplete_corner(touches)
    if nxt is None:
        state["stage"] = "centre"
    else:
        state["index"] = nxt
        if state["stage"] == "centre":
            state["stage"] = "corners"
    return state


def next_incomplete_corner(touches):
    """Index of the first corner with <2 touches, or None.

    v42: corners may be taught in any reachable order, so
    'next' is always derived from what is actually stored,
    never from a fixed sequence assumption.
    """
    for i, (name, _desc) in enumerate(CALIB_CORNERS):
        if len(touches.get(name, [])) < 2:
            return i
    return None


def print_progress_summary(data):
    """One-screen summary of a stored calibration progress."""
    print(f"CALIB PROGRESS ({data.get('version', '?')}, "
          f"saved {data.get('saved_at', '?')}): "
          f"{progress_touch_count(data)}/8 corner touches, "
          f"stage {data.get('stage', 'corners')}")
    for name, desc in CALIB_CORNERS:
        pair = data.get("touches", {}).get(name, [])
        stamps = ", ".join(t.get("time") or "?"
                           for t in pair) or "-"
        print(f"  {name} ({desc}): {len(pair)}/2 "
              f"touches [{stamps}]")


GOTOXYZ_RE = re.compile(
    r"^gotoxyz\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)"
    r"\s+(-?\d+(?:\.\d+)?)$")


def do_gotoxyz(bridge, start5, text, pitch_known=True):
    """v42 `gotoxyz X Y Z` (mm, absolute DLL frame).

    ONE absolute GOTO - a single smooth MoveLinear at the
    session speed - instead of a staircase of small jog
    steps (the v41 way of crossing the sheet: six 30mm
    MOVE steps, each with its own accel/decel). Pitch and
    roll are held at the current pose. The target passes
    the Python safety box here and the native gate in
    probe.exe before any motion. Returns the settled
    position (array3 list) or None on any failure; the
    caller keeps the session alive on None except when the
    bridge itself died.

    v43: zero-length refusal (error 586 guard), an explicit
    RESIDUAL print after the move, and - when pitch_known
    is False (no pitch-setting command since homing) - a
    loud warning that the arm will travel at the HOME pitch
    (-63.55 deg), because gotoxyz holds the current pitch.
    """
    match = GOTOXYZ_RE.match(text)
    if not match:
        print("ERROR: use 'gotoxyz <x_mm> <y_mm> <z_mm>', "
              "e.g. gotoxyz 229.1 0 64.3 (absolute mm, the "
              "same frame as the printed positions).")
        return None
    current = bridge.current_position()
    if current is None:
        print("ERROR: gotoxyz could not read the current "
              "position; not sent.")
        return None
    target = [int(round(float(match.group(i)) * 1000))
              for i in (1, 2, 3)]
    target += [current[3], current[4]]
    if not goto_target_ok(start5, target):
        print("ERROR: gotoxyz target is outside the safe "
              "GOTO box around the start position; NOT sent.")
        print("هدف بیرون جعبه امن است؛ حرکت نفرستادم.")
        return None
    if refuse_zero_length(current, target, "gotoxyz"):
        return None
    if not pitch_known:
        print("WARNING (v43): no pitch has been set since "
              "homing - gotoxyz holds the CURRENT pitch, "
              f"which is the home pitch "
              f"({current[3] / 1000:.2f} deg), NOT the "
              f"drawing pitch (-113.00 deg). The pencil "
              f"will travel at that pitch. Use 'goto "
              f"<point>' or 'sgoto' first if that is wrong.")
        print("هشدار: پیچ هنوز روی پیچ خانه است.")
    bridge._drain(bridge.positions)
    settle_failed(bridge)  # clear stale failures
    if not bridge.send(
            f"GOTO {target[0]} {target[1]} {target[2]} "
            f"{target[3]} {target[4]}"):
        return None
    position = bridge.wait_position(GOTO_REPLY_TIMEOUT)
    if position is None:
        print("ERROR: no position reply after gotoxyz.")
        return None
    if settle_failed(bridge):
        print("WARNING: SETTLE FAIL - the robot did NOT "
              "reach the gotoxyz target; the position below "
              "is where it actually stopped. Nothing was "
              "retried automatically (v43).")
        print("هشدار: ربات به هدف نرسید.")
    print(f"Position: {fmt_mm(position)} (gotoxyz)")
    print_residual(target, position, "gotoxyz")
    return position


SGOTO_RE = re.compile(
    r"^sgoto\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)"
    r"(?:\s+(-?\d+(?:\.\d+)?))?\s*$")


def current_tip(bridge, offset_d):
    """Current pencil-tip position (mm) + the IK joints
    behind it, from the bridge's current TCP read-back.
    Returns (tip_xyz, joints) or (None, None)."""
    current = bridge.current_position()
    if current is None:
        return None, None
    joints = kin.ik(current[0] / 1000.0, current[1] / 1000.0,
                    current[2] / 1000.0, current[3] / 1000.0,
                    current[4] / 1000.0)
    if joints is None:
        return None, None
    return tip_frame.tip_fk(joints, offset_d), joints


def do_tippos(bridge, offset_d):
    """v43 `tippos`: print the current PENCIL TIP position
    (the point that draws), computed from the read-back TCP
    through the tip-frame model - the TCP print alone is
    ~74mm away from the tip, which is exactly the confusion
    that cost the 27 Dec evening."""
    tip, _joints = current_tip(bridge, offset_d)
    if tip is None:
        print("ERROR: tippos could not read/solve the "
              "current position.")
        return None
    print(f"Tip: X={tip[0]:.1f} Y={tip[1]:.1f} "
          f"Z={tip[2]:.1f} mm (pencil tip, v43 model)")
    return tip


def do_sgoto(bridge, start5, text, offset_d, sheet=None):
    """v43 `sgoto <s_mm> <w_mm> [tip_z_mm]`: move the
    PENCIL TIP to sheet coordinates (s along the 297mm
    axis, w along the 210mm axis, origin at true corner1 -
    tip_frame.SheetModel). The bridge is sent the TCP
    target that puts the TIP on the sheet point, solved by
    tip-frame IK at the drawing pitch (-113.0 deg, pencil
    vertical) - the compensation the 27 Dec cross tests
    proved necessary. Without tip_z the tip keeps its
    current height (a planar move, like the cross tests).
    Returns the settled TCP position or None."""
    match = SGOTO_RE.match(text)
    if not match:
        print("ERROR: use 'sgoto <s_mm> <w_mm> "
              "[tip_z_mm]', e.g. sgoto 100 50 (sheet mm "
              "from corner1; tip height kept).")
        return None
    if sheet is None:
        sheet = tip_frame.SheetModel()
    s_mm = float(match.group(1))
    w_mm = float(match.group(2))
    tip_now, joints_ref = current_tip(bridge, offset_d)
    if tip_now is None:
        print("ERROR: sgoto could not read the current "
              "position; not sent.")
        return None
    cx, cy = sheet.to_controller(s_mm, w_mm)
    tip_target = (cx, cy, float(match.group(3))
                  if match.group(3) is not None
                  else tip_now[2])
    solved = tip_frame.tip_ik(
        tip_target, tip_frame.DRAW_PITCH_DEG, 0.0, offset_d,
        reference=joints_ref)
    if solved is None:
        print("ERROR: sgoto target is unreachable for the "
              "tip (IK has no solution); NOT sent.")
        return None
    _joints, tool_mm = solved
    current = bridge.current_position()
    target = [int(round(v * 1000)) for v in tool_mm]
    target += [DRAW_PITCH_MDEG, 0]
    if not goto_target_ok(start5, target):
        print("ERROR: sgoto TCP target is outside the safe "
              "GOTO box; NOT sent.")
        return None
    if refuse_zero_length(current, target, "sgoto"):
        return None
    bridge._drain(bridge.positions)
    settle_failed(bridge)  # clear stale failures
    if not bridge.send(
            f"GOTO {target[0]} {target[1]} {target[2]} "
            f"{target[3]} {target[4]}"):
        return None
    position = bridge.wait_position(GOTO_REPLY_TIMEOUT)
    if position is None:
        print("ERROR: no position reply after sgoto.")
        return None
    if settle_failed(bridge):
        print("WARNING: SETTLE FAIL - the robot did NOT "
              "reach the sgoto target. Nothing was retried "
              "automatically (v43).")
    print(f"Position: {fmt_mm(position)} (sgoto TCP)")
    print_residual(target, position, "sgoto TCP")
    tip_final, _j = current_tip(bridge, offset_d)
    if tip_final is not None:
        d = math.dist(tip_final, tip_target)
        print(f"RESIDUAL sgoto TIP: |d|={d:.2f}mm "
              f"(tip read-back vs sheet target "
              f"s={s_mm:.1f} w={w_mm:.1f})")
    return position


def do_speed(bridge, text, current_speed):
    """v42 `speed <1-100>`: runtime session-speed change.

    Sends the native SPEED command (probe v42 calls
    Speed('A', n) itself) - no program restart, NO re-home
    (in v41 the speed was a startup argument, and changing
    it mid-evening cost a full homing cycle). Returns the
    new speed, or None when the command was rejected
    (current_speed then stays in force).
    """
    parts = text.split()
    value = None
    if len(parts) == 2:
        try:
            value = int(parts[1])
        except ValueError:
            value = None
    if value is None or not 1 <= value <= 100:
        print("ERROR: use 'speed <1-100>', e.g. speed 50. "
              f"Current speed stays {current_speed}%.")
        return None
    if not bridge.send(f"SPEED {value}"):
        return None
    print(f"Speed set to {value}% (v42 runtime; no re-home "
          "needed). / سرعت جلسه شد "
          f"{value}٪")
    return value


def average_calib_touches(touches):
    """Average the two touches per corner (v35); returns
    {name: (xyz8, joints8)} or None if any corner is short."""
    averaged = {}
    for name, _desc in CALIB_CORNERS:
        pair = touches.get(name, [])
        if len(pair) != 2:
            return None
        xyz = [int(round(sum(p[0][i] for p in pair) / 2))
               for i in range(8)]
        joints = [int(round(sum(p[1][i] for p in pair) / 2))
                  for i in range(8)]
        averaged[name] = (xyz, joints)
    return averaged


def finish_calibration(bridge, touches, points, library_path,
                       center_touch=None):
    """Average the two touches per corner, save corner1..4
    to the library and calibration.json, print validation.

    v38: center_touch is the independent CENTRE check touch
    (xyz, joints) taken after the 4 corners (standards
    SS5.2): the fitted frame must predict it within
    smart.CENTER_TOL_MM or the calibration is SUSPECT.
    """
    averaged = average_calib_touches(touches)
    if averaged is None:
        for name, _desc in CALIB_CORNERS:
            pair = touches.get(name, [])
            if len(pair) != 2:
                print(f"ERROR: {name} has {len(pair)} touches, "
                      "needs 2; calibration NOT saved.")
        return False
    for name, (xyz, joints) in averaged.items():
        record = {
            "name": name,
            "xyz_um": xyz,
            "joints_mdeg": joints,
            "time": datetime.now().astimezone().isoformat(
                timespec="seconds"),
        }
        for index, old in enumerate(points):
            if old.get("name") == name:
                points[index] = record
                break
        else:
            points.append(record)
    save_library(library_path, points)
    corners_um = [averaged[name][0]
                  for name, _ in CALIB_CORNERS]
    center_mm = None
    if center_touch is not None:
        center_mm = [v / 1000.0 for v in center_touch[0][:3]]
    calib = smart.make_calibration(
        corners_um,
        [c[3] for c in corners_um],
        [c[4] for c in corners_um],
        center_measured_mm=center_mm)
    # v43: also fit the frame in TIP space. Each touch
    # stored the joints behind it, so the tip position of
    # every corner follows from the tip-frame model; draw2
    # uses these corners (plus a hardware-saved offset) to
    # draw where the TIP was taught, not where the TCP was.
    # Skipped in sim: the fake bridge's MARK joints are
    # synthetic and do not describe a real tip.
    if not getattr(bridge, "is_sim", False):
        try:
            d_off, _src = tip_frame.load_offset(sim=False)
            tip_corners = []
            for name, _desc in CALIB_CORNERS:
                _xyz, joints = averaged[name]
                j5 = [v / 1000.0 for v in joints[:5]]
                j5 += [0.0] * (5 - len(j5))
                tip_corners.append(
                    list(tip_frame.tip_fk(j5, d_off)))
            calib["tip_corners_mm"] = tip_corners
            print("Tip-frame corners (v43) recorded with "
                  "the calibration.")
        except Exception as exc:
            print(f"WARNING: tip corners not recorded "
                  f"({exc}); draw2 will use the TCP frame.")
    smart.save_calibration(CALIBRATION_FILE, calib)
    frame = smart.frame_from_calibration(calib)
    print(f"CALIBRATION SAVED: sheet {frame['width_mm']:.0f} x "
          f"{frame['length_mm']:.0f}mm, skew "
          f"{frame['skew_deg']:.2f} deg, mean touch Z "
          f"{calib['mean_touch_z_mm']:.1f}mm, pencil touch Z "
          f"(corner1) {calib['pencil_touch_z_mm']:.1f}mm")
    cc = calib.get("center_check", {})
    if cc.get("status") == "checked":
        print(f"CENTRE CHECK: residual {cc['residual_mm']:.2f}mm "
              f"(dz {cc['dz_mm']:+.2f}mm), tolerance "
              f"{cc['tolerance_mm']:.1f}mm -> "
              f"{'ACCEPTED' if cc['accepted'] else 'REJECTED'}")
    else:
        print("CENTRE CHECK: missing - v38 calibration is "
              "not complete without it.")
    for warning in calib.get("warnings", []):
        print(f"  note: {warning}")
    if calib["valid"]:
        print("Calibration VALID. draw2 is ready.")
    else:
        print("Calibration SUSPECT (draw2 will refuse it):")
        for problem in calib["problems"]:
            print(f"  - {problem}")
        print("Re-run calib and touch the corners again.")
    return True

def verify_touch_at_start(bridge, expected5):
    """v38 pencil-change guard touch (standards SS5.1).

    GOTO 15mm above the expected point (settled), then a
    stepped guided touch (zero extra pressure). Returns
    (ok, measured_xyz8, delta_z_mm). ok means the measured
    touch Z is within 2mm of the frame's expected Z.
    """
    target = [expected5[0], expected5[1], expected5[2] + 15000,
              expected5[3], expected5[4]]
    bridge._drain(bridge.positions)
    settle_failed(bridge)
    if not bridge.send(
            f"GOTO {target[0]} {target[1]} {target[2]} "
            f"{target[3]} {target[4]}"):
        return False, None, float("inf")
    position = bridge.wait_position(GOTO_REPLY_TIMEOUT)
    if position is None or settle_failed(bridge):
        print("PENCIL GUARD: could not settle above the "
              "square start.")
        return False, None, float("inf")
    result = guided_touch(bridge)
    if result is None:
        return False, None, float("inf")
    measured = result[0]
    delta = abs(measured[2] - expected5[2]) / 1000.0
    return delta <= 2.0, measured, delta


def verify_point(bridge, xyz_um, start5, cycles=10):
    """v38 ISO 9283-style verify (SS5.4): approach a taught
    point `cycles` times from alternating directions
    (+X / -X staging points 30mm out, 20mm up), record the
    settled positions, print AP / RP. Returns stats or None.
    """
    target = list(xyz_um[:5])
    if not goto_target_ok(start5, target):
        print("VERIFY: target outside the safe GOTO box.")
        return None
    positions = []
    directions = []
    for i in range(cycles):
        direction = 1 if i % 2 == 0 else -1
        staging = [target[0] + direction * 30000, target[1],
                   target[2] + 20000, target[3], target[4]]
        if not goto_target_ok(start5, staging):
            print("VERIFY: staging point outside the safe "
                  "GOTO box; aborting.")
            return None
        for label, dest in (("staging", staging),
                            ("target", target)):
            bridge._drain(bridge.positions)
            settle_failed(bridge)
            if not bridge.send(
                    f"GOTO {dest[0]} {dest[1]} {dest[2]} "
                    f"{dest[3]} {dest[4]}"):
                return None
            position = bridge.wait_position(GOTO_REPLY_TIMEOUT)
            if position is None or settle_failed(bridge):
                print(f"VERIFY ABORTED: no settle at the "
                      f"{label} point on cycle {i + 1}.")
                return None
        positions.append([v / 1000.0 for v in position[:3]])
        directions.append(direction)
        print(f"VERIFY cycle {i + 1}/{cycles} "
              f"({'from +X' if direction > 0 else 'from -X'}): "
              f"X={position[0] / 1000:.2f} "
              f"Y={position[1] / 1000:.2f} "
              f"Z={position[2] / 1000:.2f} mm")
    stats = smart.verify_stats(
        positions, [v / 1000.0 for v in target[:3]],
        directions=directions)
    print(f"VERIFY RESULT (ISO 9283-style, {cycles} cycles - "
          "the standard uses 30):")
    print(f"  AP (accuracy, centroid to commanded): "
          f"{stats['ap_mm']:.3f} mm")
    print(f"  RP (repeatability, l-bar + 3S): "
          f"{stats['rp_mm']:.3f} mm "
          f"(l-bar {stats['mean_l_mm']:.3f}, "
          f"S {stats['s_l_mm']:.3f})")
    print(f"  approach-direction centroid spread: "
          f"{stats['direction_spread_mm']:.3f} mm")
    return stats


def do_jteach(bridge, points, name):
    """Teach a saved point into the controller as a JOINT
    point (v40; extracted unchanged in v41 so the 'session'
    checklist and the interactive command share one path).

    SetJoints with ABS_JOINT=0 (the vendor constant v39
    would not guess); the joints come from the verified IK
    of the point's XYZ; the native side stores them and
    reads the point back with GetPointInfo. Accepted only
    if the read-back XYZ matches within 2mm and the pitch
    within 1 degree. Teach only - NO MOTION.

    Returns "ok" / "mismatch" / "unverified" / "error" /
    "sendfail" (the caller ends the session on sendfail).
    """
    point = None
    for saved in points:
        if saved.get("name") == name:
            point = saved
            break
    if point is None:
        print(f"ERROR: no point named '{name}'. "
              "Saved points:")
        print_points(points)
        return "error"
    xyz = point.get("xyz_um") or []
    if len(xyz) < 5:
        print(f"ERROR: point '{name}' has no full "
              "xyz_um (5 values needed); JTEACH "
              "not sent.")
        return "error"
    tx = [v / 1000.0 for v in xyz[:3]]
    tpitch = xyz[3] / 1000.0
    troll = xyz[4] / 1000.0 if len(xyz) > 4 else 0.0
    ok_pose, reason = kin.check_pose(
        tx[0], tx[1], tx[2], tpitch, troll)
    if not ok_pose:
        print(f"ERROR: IK says '{name}' is not "
              f"reachable ({reason}); JTEACH "
              "NOT sent.")
        return "error"
    if "warning" in reason:
        print(f"JTEACH pre-check: {reason}")
    sol = kin.ik(tx[0], tx[1], tx[2], tpitch, troll)
    if sol is None:
        print(f"ERROR: IK found no solution for "
              f"'{name}'; JTEACH NOT sent.")
        return "error"
    joints_mdeg = [int(round(a * 1000.0))
                   for a in sol[:5]]
    bridge._drain(bridge.jteach_results)
    if not bridge.send(
            "JTEACH " + " ".join(
                str(v) for v in joints_mdeg)):
        return "sendfail"
    readback = bridge.wait_jteach()
    if readback is None:
        print("JTEACH: no read-back from the "
              "bridge; the point is UNVERIFIED - "
              "do not trust it.")
        return "unverified"
    rb = readback["xyz_um"]
    dx = max(abs(rb[i] - xyz[i]) for i in range(3))
    dp = abs(rb[3] - xyz[3])
    if dx <= 2000 and dp <= 1000:
        print(f"JTEACH OK: '{name}' stored in "
              f"the controller as a joint point "
              f"(read-back within {dx / 1000.0:.2f}"
              f"mm / {dp / 1000.0:.2f} deg). "
              "Teach only - the arm did not move.")
        return "ok"
    print(f"JTEACH MISMATCH: read-back XYZ "
          f"differs from '{name}' by "
          f"{dx / 1000.0:.2f}mm / "
          f"{dp / 1000.0:.2f} deg pitch - the "
          "stored point is NOT trusted.")
    return "mismatch"


def _wait_queue(q, timeout_s):
    """Poll a queue for one item; None on timeout.

    Used by the v41 'session' checklist to wait for the
    native diagnostic result lines the reader thread queues
    (TQPROBE DONE / HOMESW). Never blocks on stdin, so it is
    safe in --script and --sim --script runs."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            return q.get_nowait()
        except queue.Empty:
            time.sleep(0.1)
    return None


# The guided pre-session checklist (v41, backlog item c):
# the exact order of tonight's first v40/v41 hardware
# session, run as ONE command so nothing is skipped and the
# log shows the whole diagnostic picture before any drawing.
SESSION_STEPS = (
    ("torqueprobe",
     "find the ShowTorque axis selector that actually "
     "delivers callbacks (no motion)"),
    ("homesw",
     "home-switch snapshot at home, for 561/563 triage "
     "(display only, no motion)"),
    ("jteach near1",
     "first SetJoints/ABS_JOINT teach, verified by the "
     "controller read-back (teach only, no motion)"),
    ("calib",
     "guided sheet calibration - interactive, run it "
     "next and follow its prompts"),
    ("draw2",
     "the calibrated square - run it after calib; it "
     "shows the PATH PREVIEW and asks before drawing"),
)


def run_session_checklist(bridge, points):
    """v41 guided 'session' command: steps 1-3 run now.

    torqueprobe -> homesw -> jteach near1, each waited on
    and summarised; steps 4-5 (calib, draw2) are inherently
    interactive/operator steps, so the checklist prints
    them as the explicit next actions instead of pretending
    to run them. No stdin is read anywhere in this flow, so
    'session' is safe as a --script command and in
    --sim --script rehearsals. Returns False only when a
    bridge send fails (the session must end)."""
    print("=" * 60)
    print("SESSION CHECKLIST (v41): tonight's hardware "
          "session, in order")
    for i, (cmd, what) in enumerate(SESSION_STEPS, 1):
        print(f"  step {i}/5: {cmd} - {what}")
    print("Steps 1-3 run now (no arm motion in any of "
          "them). Steps 4-5 are yours to start after.")
    print("چک‌لیست جلسه: سه قدم اول خودکار اجرا می‌شود "
          "(بدون حرکت بازو)؛ قدم ۴ و ۵ را بعدش خودت شروع کن.")
    results = {}

    # -- step 1: torqueprobe --------------------------------
    print("\nSESSION STEP 1/5: torqueprobe")
    bridge._drain(bridge.tqprobe_results)
    bridge._drain(bridge.tqprobe_args)
    if not bridge.send("TQPROBE"):
        return False
    tq = _wait_queue(bridge.tqprobe_results, 30)
    if tq is None:
        print("SESSION STEP 1 RESULT: no TQPROBE DONE line "
              "within 30s - the probe did not complete; "
              "torque stays UNVERIFIED this session.")
        results["torqueprobe"] = "no-result"
    elif tq["best_arg"] >= 0:
        print(f"SESSION STEP 1 RESULT: ShowTorque delivers "
              f"callbacks with arg={tq['best_arg']} "
              f"(restored arg={tq['restored_arg']}, monitor "
              f"{tq['monitor']}) - torque data EXISTS; its "
              "payload meaning is still unproven until it "
              "is seen moving with load.")
        results["torqueprobe"] = f"arg={tq['best_arg']}"
    else:
        print("SESSION STEP 1 RESULT: NO candidate arg "
              "delivered callbacks (best_arg=-1, monitor "
              f"{tq['monitor']}) - torque is OFF on this "
              "DLL build; the encoder-based collision "
              "detectors remain the working protection.")
        results["torqueprobe"] = "no-callbacks"

    # -- step 2: homesw --------------------------------------
    print("\nSESSION STEP 2/5: homesw")
    bridge._drain(bridge.homesw_results)
    if not bridge.send("HOMESW"):
        return False
    hs = _wait_queue(bridge.homesw_results, 20)
    if hs is None:
        print("SESSION STEP 2 RESULT: no HOMESW line "
              "within 20s - home-switch state unknown.")
        results["homesw"] = "no-result"
    else:
        print(f"SESSION STEP 2 RESULT: {hs['updates']} "
              f"home-switch update(s) in 3s, last payload "
              f"{hs['last8']} (raw, undocumented layout - "
              "compare against a later snapshot taken away "
              "from home to learn which entries are the "
              "switches).")
        results["homesw"] = f"updates={hs['updates']}"

    # -- step 3: jteach near1 --------------------------------
    print("\nSESSION STEP 3/5: jteach near1")
    jt = do_jteach(bridge, points, "near1")
    if jt == "sendfail":
        return False
    print(f"SESSION STEP 3 RESULT: jteach near1 -> {jt} "
          "(see the JTEACH lines above; 'ok' means the "
          "controller read-back matched within 2mm / 1deg).")
    results["jteach"] = jt

    print("\nSESSION SUMMARY: " + "; ".join(
        f"{k}={v}" for k, v in results.items()))
    print("NEXT (manual steps): 'calib' for step 4, then "
          "'draw2' for step 5. Send session_log.txt back "
          "for review after the session.")
    print("قدم بعدی: اول calib، بعد draw2. بعد از جلسه "
          "فایل session_log.txt را بفرست.")
    print("=" * 60)
    return True


def draw2_calibrated(bridge, args, draw_speed,
                     confirm=False, guard_touch=False):
    """Draw the square in the calibrated sheet frame (v35).

    Travel PATH (fast, pen up) -> draw PATH (slow, pen down,
    via corners, final settled) -> lift PATH. Falls back to
    settled GOTOs per corner if PATH is disabled or fails.
    Returns the last position or None.

    v37: uniform speed - the draw PATH is 5 points = 4
    sides, ONE MoveLinear per side, speed set once; via
    corners pass through (3mm, or when the distance stops
    decreasing within 5mm). A PATH OVERSHOOT (corner
    missed by >5mm) aborts with NO fallback on any PATH.
    After the draw, a measured SPEED UNIFORMITY report is
    printed from the [live] encoder stream.
    """
    calib = smart.load_calibration(CALIBRATION_FILE)
    if calib is None:
        print("ERROR: no calibration.json. Run 'calib' first "
              "(touch the 4 sheet corners).")
        return None
    if not calib.get("valid"):
        print("ERROR: calibration is SUSPECT; draw2 refused:")
        for problem in calib.get("problems", []):
            print(f"  - {problem}")
        print("Re-run 'calib' first.")
        return None
    # v38: an accepted independent centre check is required
    # (older calibrations predate it - recalibrate once).
    cc = calib.get("center_check") or {}
    if cc.get("accepted") is not True:
        print("ERROR: calibration has no ACCEPTED centre "
              "check (v38); draw2 refused. Re-run 'calib' "
              "including the centre touch.")
        return None
    frame = smart.frame_from_calibration(calib)
    try:
        travel, draw, lift = smart.build_square_paths(
            frame, calib["mean_pitch_mdeg"],
            calib["mean_roll_mdeg"])
    except ValueError as exc:
        print(f"ERROR: cannot build the square: {exc}")
        return None
    # v39 pre-flight (kinematics; still NO motion):
    # (a) a latched FK divergence means the controller's
    # data paths disagree - refuse to draw on untrusted
    # positions; (b) IK reachability of every path point,
    # mirroring the DLL's 906/907/908 families - a
    # geometrically unreachable point aborts HERE instead
    # of failing mid-sequence at the DLL (inferred-limit
    # violations are warnings only; the DLL's own 907 is
    # the authority); (c) a planner-model duration estimate
    # for the travel approach (advisory - the live
    # [predict] line stays authoritative once moving).
    fk = getattr(bridge, "fk_check", None)
    if fk is not None and fk.diverged:
        print("DRAW2 ABORTED (pre-flight): FK cross-check "
              "is DIVERGED - FK(joints) and the reported "
              "XYZ disagree, so positions are not trusted. "
              "Restart the session and investigate before "
              "drawing.")
        return None
    for pt in travel + draw + lift:
        ok, reason = kin.check_pose(
            pt[0] / 1000.0, pt[1] / 1000.0, pt[2] / 1000.0,
            pt[3] / 1000.0, pt[4] / 1000.0)
        if not ok:
            print(f"DRAW2 ABORTED (pre-flight): path point "
                  f"({pt[0] / 1000:.0f}, {pt[1] / 1000:.0f}, "
                  f"{pt[2] / 1000:.0f}) is unreachable: "
                  f"{reason}")
            return None
        if "warning" in reason:
            print(f"DRAW2 PRE-FLIGHT WARNING for point "
                  f"({pt[0] / 1000:.0f}, {pt[1] / 1000:.0f}, "
                  f"{pt[2] / 1000:.0f}): {reason}")
    try:
        now = bridge.current_position()
        if now is not None:
            j_now = kin.ik(now[0] / 1000.0, now[1] / 1000.0,
                           now[2] / 1000.0, now[3] / 1000.0,
                           now[4] / 1000.0)
            t0 = travel[0]
            j_tgt = kin.ik(t0[0] / 1000.0, t0[1] / 1000.0,
                           t0[2] / 1000.0, t0[3] / 1000.0,
                           t0[4] / 1000.0)
            if j_now is not None and j_tgt is not None:
                est = kin.predict_duration_s(
                    j_now, j_tgt, args.travel_speed)
                print(f"DRAW2 ESTIMATE: travel approach "
                      f"~{est:.0f}s at "
                      f"{args.travel_speed}% (DLL planner "
                      f"model, unverified).")
    except Exception:
        pass
    # v38: per-point passes (touch/final = fine 0, via
    # corners pass through), the 50% segment cap, and the
    # curvature corner speed cap - all computed BEFORE any
    # motion, then shown in the PATH PREVIEW (item 8).
    travel_passes, _n1 = smart.capped_pass_values(
        travel, [3000, 0])
    draw_passes_raw = [0, 3000, 3000, 3000, 0]
    draw_passes, _n2 = smart.capped_pass_values(
        draw, draw_passes_raw)
    lift_points = lift + [travel[0]]
    lift_passes, _n3 = smart.capped_pass_values(
        lift_points, [3000, 0])
    capped_speed, caps, limiting = smart.capped_draw_speed(
        draw, draw_passes, draw_speed)
    if limiting is not None:
        print(f"DRAW2 SPEED CAP: corner {limiting[0] + 1} "
              f"({limiting[3]:.0f} deg, pass "
              f"{draw_passes[limiting[0]] / 1000:.0f}mm) caps "
              f"the draw speed at {limiting[1]:.0f}% "
              f"({limiting[2]:.1f}mm/s, v=sqrt(a_lat*r), "
              f"a_lat={smart.A_LAT_MAX_MM_S2:.0f}mm/s^2); "
              f"using {capped_speed}% instead of "
              f"{draw_speed}%.")
        draw_speed = capped_speed
    # v43 TIP MODE: when the calibration carries tip-frame
    # corners (recorded by a v43 calib) AND a hardware-
    # saved tool offset exists, rebuild the whole draw in
    # TIP space: the square is defined by where the TIP
    # was taught, and every executed point is the TCP
    # target that puts the TIP there (tip-frame IK), with
    # the draw sides segmented to <= 6.5 deg of tool-frame
    # rotation so the mid-side tip bow stays < 0.5mm.
    # Without both artefacts the v35-v42 TCP-frame draw
    # runs unchanged (teach-with-tip replay is still exact
    # for the taught corners themselves).
    draw_square_tool5 = None     # 5-point tool square
    preview_lists = None         # tip-space preview inputs
    tip_d, tip_src = tip_frame.load_offset(
        sim=getattr(bridge, "is_sim", False))
    if calib.get("tip_corners_mm") and \
            "tool_offset" in tip_src:
        try:
            frame_tip = smart.build_frame(
                calib["tip_corners_mm"])
            travel_t, draw_t, lift_t = \
                smart.build_square_paths(
                    frame_tip, calib["mean_pitch_mdeg"],
                    calib["mean_roll_mdeg"])
            pitch_deg = calib["mean_pitch_mdeg"] / 1000.0
            roll_deg = calib["mean_roll_mdeg"] / 1000.0

            def _tool_of(pt_um, ref=None):
                tip_mm = tuple(v / 1000.0 for v in pt_um[:3])
                solved = tip_frame.tip_ik(
                    tip_mm, pitch_deg, roll_deg, tip_d,
                    reference=ref)
                return None if solved is None else solved[1]

            draw_tool5_mm = []
            ref = None
            for pt in draw_t:
                tool = _tool_of(pt, ref)
                if tool is None:
                    raise ValueError("tip IK failed on a "
                                     "draw corner")
                draw_tool5_mm.append(tool)
                ref = tip_frame.tip_ik(
                    tuple(v / 1000.0 for v in pt[:3]),
                    pitch_deg, roll_deg, tip_d)[0]
            draw_exec_mm = tip_frame.segment_tip_path(
                [tuple(v / 1000.0 for v in pt[:3])
                 for pt in draw_t],
                pitch_deg, roll_deg, tip_d)
            travel_tool_mm = []
            for pt in travel_t:
                tool = _tool_of(pt)
                if tool is None:
                    raise ValueError("tip IK failed on "
                                     "travel")
                travel_tool_mm.append(tool)
            lift_tool_mm = []
            for pt in lift_t:
                tool = _tool_of(pt)
                if tool is None:
                    raise ValueError("tip IK failed on "
                                     "lift")
                lift_tool_mm.append(tool)

            def _to_um(tool_mm_list, template):
                return [[int(round(tool_mm_list[i][0] * 1000)),
                         int(round(tool_mm_list[i][1] * 1000)),
                         int(round(tool_mm_list[i][2] * 1000)),
                         template[i][3], template[i][4]]
                        for i in range(len(tool_mm_list))]

            passes5, _np = smart.capped_pass_values(
                draw_t, [0, 3000, 3000, 3000, 0])
            preview_lists = (frame_tip, travel_t, draw_t,
                             lift_t, passes5)
            frame = frame_tip
            travel = _to_um(travel_tool_mm, travel_t)
            draw_square_tool5 = _to_um(draw_tool5_mm, draw_t)
            draw = _to_um(draw_exec_mm, [draw_t[0]] *
                          len(draw_exec_mm))
            # pitch/roll of segmented vias: keep the draw
            # pitch/roll on every generated point.
            for pt in draw:
                pt[3] = draw_t[0][3]
                pt[4] = draw_t[0][4]
            lift = _to_um(lift_tool_mm, lift_t)
            lift_points = lift + [travel[0]]
            travel_passes, _n1 = smart.capped_pass_values(
                travel, [3000, 0])
            draw_passes, _n2 = smart.capped_pass_values(
                draw, [0] + [3000] * (len(draw) - 2) + [0])
            lift_passes, _n3 = smart.capped_pass_values(
                lift_points, [3000, 0])
            capped_speed, caps, limiting = \
                smart.capped_draw_speed(draw, draw_passes,
                                        draw_speed)
            if limiting is not None:
                draw_speed = capped_speed
            # pre-flight the tip-mode points too (the
            # earlier loop checked the TCP-frame paths).
            for pt in travel + draw_square_tool5 + \
                    lift_points:
                ok, reason = kin.check_pose(
                    pt[0] / 1000.0, pt[1] / 1000.0,
                    pt[2] / 1000.0, pt[3] / 1000.0,
                    pt[4] / 1000.0)
                if not ok:
                    raise ValueError(
                        f"tip-mode point unreachable: "
                        f"{reason}")
            print(f"DRAW2 TIP MODE (v43): square defined "
                  f"in TIP space; draw path segmented to "
                  f"{len(draw)} tool targets (<= "
                  f"{tip_frame.SEGMENT_MAX_DEG} deg tool "
                  f"rotation each); offset [{tip_src}].")
        except (ValueError, TypeError) as exc:
            print(f"DRAW2 TIP MODE unavailable ({exc}); "
                  f"using the TCP-frame draw.")
            draw_square_tool5 = None
            preview_lists = None
    # v41: full planner-model timing plan (Stack2 decode;
    # UNVERIFIED model - printed so the first hardware
    # sessions can calibrate it against the measured draw
    # time reported after the draw PATH below). The draw
    # speed stays the single uniform capped speed (v37);
    # the model informs expectations, it does not retime
    # segments the DLL planner owns.
    plan_draw_s = None
    try:
        now5 = bridge.current_position()
        plan_travel_s, _seg_t = kin.path_duration_estimate(
            travel, args.travel_speed, start5=now5)
        plan_draw_s, draw_segs = kin.path_duration_estimate(
            draw, draw_speed)
        plan_lift_s, _seg_l = kin.path_duration_estimate(
            lift_points, args.travel_speed, start5=draw[-1])
        if plan_draw_s is not None and \
                plan_travel_s is not None and \
                plan_lift_s is not None:
            sides = " / ".join(f"{s:.1f}" for s in draw_segs)
            print(f"DRAW2 PLAN (planner model, unverified): "
                  f"travel ~{plan_travel_s:.0f}s, draw "
                  f"~{plan_draw_s:.0f}s (sides {sides} s), "
                  f"lift ~{plan_lift_s:.0f}s at the "
                  "planned speeds.")
        else:
            plan_draw_s = None
    except Exception:
        plan_draw_s = None
    if preview_lists is not None:
        _pf, _pt, _pd, _pl, _pp = preview_lists
        preview = smart.path_preview(_pf, _pt, _pd, _pl,
                                     _pp)
    else:
        preview = smart.path_preview(frame, travel, draw,
                                     lift, draw_passes)
    try:
        PATH_PREVIEW_FILE.write_text(preview["svg"],
                                     encoding="utf-8")
        print(f"PATH PREVIEW saved: {PATH_PREVIEW_FILE} "
              "(SVG; pull it back over SSH to inspect it)")
    except OSError as exc:
        print(f"WARNING: could not save the PATH PREVIEW "
              f"SVG: {exc}")
    print("PATH PREVIEW (sheet outline, # = pen-down square, "
          ". = travel approach, digits = draw points):")
    print(preview["ascii"])
    m = preview["margins_mm"]
    print(f"Margins to sheet edges: left {m['left_mm']:.1f}mm, "
          f"right {m['right_mm']:.1f}mm, bottom "
          f"{m['bottom_mm']:.1f}mm, top {m['top_mm']:.1f}mm "
          f"(minimum allowed {smart.MIN_MARGIN_MM:.0f}mm).")
    print("Corner pass radii (mm): " + ", ".join(
        f"P{i + 1}={v / 1000:.0f}" for i, v in
        enumerate(draw_passes)))
    if confirm and getattr(bridge, "_sim_auto_confirm",
                           False):
        # v39: an unattended sim + script rehearsal has no
        # operator to answer prompts; the preview above is
        # still printed in full for the log, then
        # auto-confirmed. The flag is set by the main loop
        # ONLY for --sim --script runs - interactive sim
        # keeps the prompt (test_v38 covers answering 'n'),
        # and the real bridge always keeps it unless --yes.
        print("SIM+SCRIPT: preview auto-confirmed "
              "(unattended rehearsal, no robot connected).")
        confirm = False
    if confirm:
        try:
            answer = _ask("Draw this square? y = yes, "
                          "Enter = cancel: ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print("DRAW2 CANCELLED at the preview.")
            return None
        if answer != "y":
            print("DRAW2 CANCELLED at the preview.")
            return None
    if guard_touch:
        # v38 pencil-change guard (SS5.1): one stepped,
        # zero-pressure verification touch at the square
        # start; abort if its Z disagrees with the frame by
        # > 2mm (the pencil was likely re-taped/changed).
        ok, measured, delta = verify_touch_at_start(
            bridge, draw[0])
        if not ok:
            print("DRAW2 ABORTED: pencil-change guard - "
                  f"verification touch Z differs by "
                  f"{delta:.1f}mm from the calibrated frame "
                  "(limit 2mm). The pencil has probably "
                  "moved or been changed: re-run 'calib'.")
            print("نقاشی لغو شد: مداد احتمالاً عوض یا جابه‌جا "
                  "شده؛ دوباره کالیبره کن.")
            return None
        print(f"PENCIL GUARD OK: verification touch Z within "
              f"{delta:.2f}mm of the calibrated frame.")
    use_path = not args.no_path
    position = None
    if use_path:
        print(f"DRAW2: travel PATH at {args.travel_speed}% "
              "(pen up)...")
        result, position = bridge.send_path(
            travel, args.travel_speed, 3000,
            passes_um=travel_passes)
        if result == "collision":
            print("DRAW2 ABORTED: COLLISION (see above).")
            return None
        if result == "overshoot":
            print("DRAW2 ABORTED: PATH OVERSHOOT on the way "
                  "to the sheet (a point was missed by more "
                  "than 5mm); NOT drawing on a bad approach.")
            return None
        if result != "done":
            print("DRAW2: travel PATH failed; falling back "
                  "to settled GOTOs.")
            use_path = False
    # v37: mark the encoder stream here; everything from
    # now to the report is the pen-down drawing window.
    # v43: in tip mode the sides are the 5-point tool
    # square (the segmented exec path has extra vias).
    _sides_src = draw_square_tool5 if \
        draw_square_tool5 is not None else draw
    sides_mm = [(f"side {i + 1}",
                 tuple(v / 1000.0 for v in _sides_src[i][:3]),
                 tuple(v / 1000.0
                       for v in _sides_src[i + 1][:3]))
                for i in range(4)]
    mark = bridge_live_mark(bridge)
    draw_t0 = time.monotonic()   # v41: measured draw time
    if use_path:
        print(f"DRAW2: drawing PATH at {draw_speed}% "
              "(pen down, continuous, one move per side)...")
        result, position = bridge.send_path(
            draw, draw_speed, 3000, passes_um=draw_passes)
        if result == "collision":
            print("DRAW2 ABORTED: COLLISION (see above).")
            return None
        if result == "overshoot":
            print("DRAW2 ABORTED: PATH OVERSHOOT - a corner "
                  "was missed by more than 5mm, so the "
                  "square would be wrong. No fallback: the "
                  "shape is NOT redrawn through the missed "
                  "corner.")
            print("نقاشی لغو شد: ربات از گوشه بیش از حد رد "
                  "شد؛ خط اشتباه کشیده نمی‌شود.")
            return None
        if result != "done":
            print("DRAW2: draw PATH failed; falling back to "
                  "settled GOTOs for the remaining shape.")
            use_path = False
    if not use_path:
        # Fallback: v34-style settled absolute moves, in the
        # sheet frame: above start, down, corner by corner.
        # v43: tip mode falls back through the 5-point tool
        # square, not the segmented exec list.
        if draw_square_tool5 is not None:
            sequence = [travel[0]] + list(draw_square_tool5)
        else:
            sequence = [travel[0], draw[0], draw[1], draw[2],
                        draw[3], draw[4]]
        for pt in sequence:
            bridge._drain(bridge.positions)
            settle_failed(bridge)
            if not bridge.send(
                    f"GOTO {pt[0]} {pt[1]} {pt[2]} {pt[3]} "
                    f"{pt[4]}"):
                return None
            position = bridge.wait_position(GOTO_REPLY_TIMEOUT)
            if position is None or settle_failed(bridge):
                print("DRAW2 ABORTED: a fallback GOTO did "
                      "not settle.")
                return None
    # v41: planner-model check - predicted vs measured
    # pen-down time. In sim both come from models, so the
    # ratio only becomes evidence on hardware; the line is
    # printed either way so the session log always carries
    # the pair.
    draw_measured_s = time.monotonic() - draw_t0
    if plan_draw_s is not None and plan_draw_s > 0:
        print(f"PLANNER MODEL CHECK (draw): predicted "
              f"{plan_draw_s:.1f}s vs measured "
              f"{draw_measured_s:.1f}s (ratio "
              f"{draw_measured_s / plan_draw_s:.2f}) - "
              "Stack2 planner decode, unverified; ratios "
              "near 1.0 across real sessions would "
              "validate it.")
    if use_path:
        print(f"DRAW2: lift PATH at {args.travel_speed}%...")
        result, position = bridge.send_path(
            lift_points, args.travel_speed, 3000,
            passes_um=lift_passes)
        if result == "collision":
            print("DRAW2: COLLISION during lift (see above).")
            return None
        if result == "overshoot":
            print("DRAW2: PATH OVERSHOOT during lift (see "
                  "above); the square itself was drawn.")
            return None
    else:
        bridge._drain(bridge.positions)
        if bridge.send(f"GOTO {travel[0][0]} {travel[0][1]} "
                       f"{travel[0][2]} {travel[0][3]} "
                       f"{travel[0][4]}"):
            position = bridge.wait_position(GOTO_REPLY_TIMEOUT)
    print_uniformity_report(bridge, mark, sides_mm, "DRAW2")
    print("DRAW2 DONE. / نقاشی تمام شد.")
    return position



def print_self_check(bridge, args, draw_speed, points,
                     sim=False):
    """v38 one-screen startup self-check (after READY)."""
    print("=" * 60)
    print(f"SELF-CHECK ({VERSION})"
          + ("  [SIMULATION - no robot connected]" if sim
             else ""))
    print(f"  speeds: motion {args.speed}%, homing "
          f"{args.home_speed}%, travel {args.travel_speed}%, "
          f"draw {draw_speed}%")
    calib = smart.load_calibration(CALIBRATION_FILE)
    if calib is None:
        print("  calibration: none (run 'calib' before "
              "'draw2')")
    else:
        age = "unknown age"
        try:
            mtime = datetime.fromtimestamp(
                CALIBRATION_FILE.stat().st_mtime).astimezone()
            delta = datetime.now().astimezone() - mtime
            hours = delta.total_seconds() / 3600.0
            age = (f"{hours:.1f}h old" if hours < 48
                   else f"{hours / 24:.1f}d old")
        except OSError:
            pass
        cc = calib.get("center_check") or {}
        print(f"  calibration: valid={calib.get('valid')}, "
              f"{age}, centre check="
              f"{'accepted' if cc.get('accepted') else 'missing/rejected'}, "
              f"pencil touch Z "
              f"{calib.get('pencil_touch_z_mm')}mm")
    print(f"  points saved: {len(points)}")
    # v42: an interrupted calibration is resumable - say so
    # at startup instead of letting the touches be forgotten.
    progress = load_calibration_progress()
    if progress is not None and \
            progress_touch_count(progress) > 0:
        print(f"  calib progress (v42): "
              f"{progress_touch_count(progress)}/8 touches "
              f"stored ({progress.get('saved_at', '?')}) - "
              "type 'calib resume' to continue it")
    # v39: kinematics module status. The FK self-test runs
    # the verified DH model against the three poses recorded
    # on this arm (home/near1/corner1) - pure Python, no
    # motion. The live FK cross-check only exists on the
    # real bridge (the sim stream carries no joint values).
    fk_mm, fk_deg = kin.self_test()
    print(f"  kinematics (v39): FK self-test vs recorded "
          f"poses: max {fk_mm:.2f}mm / {fk_deg:.3f}deg; "
          f"IK + reachability pre-flight active in draw2")
    if sim:
        print("  fk cross-check: n/a in sim (no joint "
              "stream); runs on the real bridge")
    else:
        print("  fk cross-check: FK(joints) vs reported XYZ "
              "in every [live] sample; >5mm sustained = "
              "DIVERGENCE warning + draw2 pre-flight refusal")
    if sim:
        print("  torque: simulated noise only (no DLL)")
    else:
        print("  torque: v39 registers ShowTorque with its "
              "real signature (the v34-v38 registration "
              "silently failed); TQ= values should now "
              "appear in [live] - still RAW/unverified "
              "until the first hardware session confirms")
    # v40: error knowledge base + the new diagnostics.
    print(f"  error codes (v40): {len(smart.ERROR_INFO)} "
          "documented from Intelitek ERROR.H - 'explain "
          "<code>' explains any of them; key codes:")
    for code in smart.KEY_ERROR_CODES:
        en, _fa = smart.ERROR_INFO[code]
        short = en.split(" - ")[0].split(" (")[0]
        print(f"    {code}: {short}")
    print("  v40 commands: jteach (SetJoints/ABS_JOINT "
          "teach + read-back), torqueprobe (ShowTorque "
          "axis-selector hunt), homesw (home-switch "
          "snapshot)")
    print("  v41: 'session' runs the guided checklist "
          "(torqueprobe -> homesw -> jteach near1, then "
          "calib/draw2 as manual steps); draw2 prints a "
          "planner-model timing plan and a predicted-vs-"
          "measured check after the draw")
    print("  v42: calib saves progress after EVERY touch "
          "('calib resume' after any restart); touch "
          "answers y / Enter / u (up 1mm) / a (abort); "
          "runtime 'speed <1-100>'; 'gotoxyz X Y Z' single "
          "smooth move; native motion gate + strict "
          "parsing in probe.exe")
    print("  v43: tip-frame model (pencil tip != TCP): "
          "'sgoto <s> <w>' moves the TIP in sheet "
          "coordinates via tip IK, 'tippos' prints the "
          "tip; zero-length moves are REFUSED (error 586 "
          "guard, Python + native); every absolute move "
          "prints its RESIDUAL; gotoxyz warns while no "
          "pitch is set (home-pitch trap); native settle "
          "waits out the start lag and the torque trip is "
          "regime-gated (travel vs contact)")
    last = "none found"
    try:
        lines = SESSION_LOG.read_text(
            encoding="utf-8", errors="replace").splitlines()
        markers = ("DRAW2 DONE", "DRAW DONE", "COLLISION",
                   "SCRIPT DONE", "SCRIPT ABORTED",
                   "DRAW2 ABORTED", "DRAW ABORTED")
        for line in reversed(lines):
            hit = next((m for m in markers if m in line), None)
            if hit:
                last = hit
                break
    except OSError:
        pass
    print(f"  last session result (from session_log): {last}")
    print("=" * 60)


def main():
    parser = argparse.ArgumentParser(
        description="Keyboard jog + point recorder (bridge-jog).")
    parser.add_argument("--speed", type=int, default=10,
                        help="arm motion speed percent 1-100 "
                             "(default 10)")
    parser.add_argument("--home-speed", type=int, default=100,
                        help="homing speed percent 1-100 "
                             "(default 100, v34; the bridge calls "
                             "Speed('A', home-speed) before Home)")
    parser.add_argument("--probe", default=DEFAULT_PROBE,
                        help="path to probe.exe "
                             f"(default {DEFAULT_PROBE})")
    parser.add_argument("--travel-speed", type=int, default=100,
                        help="v35: pen-up PATH speed percent "
                             "(default 100)")
    parser.add_argument("--draw-speed", type=int, default=15,
                        help="v35: pen-down PATH speed percent "
                             "(default 15, clamped to 30 max)")
    parser.add_argument("--no-path", action="store_true",
                        help="v35: disable native PATH in draw2; "
                             "use settled GOTO per corner instead")
    parser.add_argument("--library", default=str(DEFAULT_LIBRARY),
                        help="points JSON file "
                             f"(default {DEFAULT_LIBRARY})")
    parser.add_argument("--check", action="store_true",
                        help="v36: print versions, paths, the "
                             "points library and calibration "
                             "state, then exit WITHOUT "
                             "connecting to the robot")
    parser.add_argument("--yes", action="store_true",
                        help="v38: skip the draw2 PATH "
                             "PREVIEW confirmation prompt")
    parser.add_argument("--sim", action="store_true",
                        help="v38: SIMULATION mode - run the "
                             "full stack against the built-in "
                             "fake bridge (no robot, no DLL); "
                             "uses calibration_sim.json and "
                             "points_library_sim.json")
    parser.add_argument("--script", default=None,
                        metavar="FILE",
                        help="v36: after READY, run commands "
                             "from FILE line by line (blank "
                             "lines and # comments skipped); "
                             "aborts on SETTLE FAIL / "
                             "COLLISION / any bridge error line")
    args = parser.parse_args()

    if not 1 <= args.speed <= 100:
        print("ERROR: --speed must be 1-100.")
        return 1
    if not 1 <= args.home_speed <= 100:
        print("ERROR: --home-speed must be 1-100.")
        return 1
    if not 1 <= args.travel_speed <= 100:
        print("ERROR: --travel-speed must be 1-100.")
        return 1
    draw_speed = args.draw_speed
    if draw_speed > 30:
        print(f"WARNING: --draw-speed {draw_speed} is too fast "
              "for pen-down drawing; clamped to 30 (v35: the "
              "pencil never draws fast, and never travels fast "
              "near the sheet).")
        draw_speed = 30
    if draw_speed < 1:
        print("ERROR: --draw-speed must be >= 1.")
        return 1

    probe_path = Path(args.probe)
    library_path = Path(args.library)
    if args.check:
        # v36: setup verification only; run_check never
        # constructs the bridge, so the robot is untouched.
        return run_check(probe_path, library_path)
    if args.sim:
        # v38: simulation files live beside the real ones so
        # a rehearsal can never overwrite real calibration
        # or real saved points.
        global CALIBRATION_FILE
        global CALIBRATION_PROGRESS_FILE
        CALIBRATION_FILE = SIM_CALIBRATION_FILE
        CALIBRATION_PROGRESS_FILE = \
            SIM_CALIBRATION_PROGRESS_FILE
        if Path(args.library) == DEFAULT_LIBRARY:
            library_path = SIM_LIBRARY_FILE
        if not CALIBRATION_FILE.is_file():
            corners = [(230.0, -105.0, 30.0), (440.0, -105.0, 30.0),
                       (440.0, 192.0, 30.0), (230.0, 192.0, 30.0)]
            corners_um = [[int(v * 1000) for v in c] +
                          [-113476, 0] for c in corners]
            centre = [335.0, 43.5, 30.0]
            sim_calib = smart.make_calibration(
                corners_um, [-113476] * 4, [0] * 4,
                center_measured_mm=centre)
            smart.save_calibration(CALIBRATION_FILE, sim_calib)
            print("SIM: synthetic calibration created "
                  f"({CALIBRATION_FILE}).")
        if not library_path.is_file():
            from record_points import save_library as _sl
            _sim_points = [
                {"name": n, "xyz_um": [int(v * 1000) for v in c] +
                 [-113476, 0, 0, 0, 0],
                 "joints_mdeg": [0, -7500, 84000, 37000, 0, 0, 0, 0],
                 "time": "sim"}
                for n, c in zip(
                    ("corner1", "corner2", "corner3", "corner4"),
                    [(230.0, -105.0, 30.0), (440.0, -105.0, 30.0),
                     (440.0, 192.0, 30.0), (230.0, 192.0, 30.0)])]
            # v41: the guided 'session' checklist teaches
            # near1 (step 3); give the sim the real recorded
            # near1 pose so the rehearsal exercises the full
            # IK -> JTEACH -> FK read-back path.
            _sim_points.append({
                "name": "near1",
                "xyz_um": [229143, 0, 64320, -103512, 0, 0, 0, 0],
                "joints_mdeg": [0, -19531, 99435, 23608,
                                0, 0, 0, 0],
                "time": "sim"})
            _sl(library_path, _sim_points)
            print(f"SIM: synthetic points library created "
                  f"({library_path}).")
    elif not probe_path.is_file():
        print(f"ERROR: probe.exe not found: {probe_path}")
        print("Copy the new probe.exe to C:\\Intelitek\\SCORBASE\\BIN first.")
        return 1

    try:
        points = load_library(library_path)
    except ValueError as exc:
        print(f"ERROR: {exc}")
        print("Fix or rename that file first; nothing was changed.")
        return 1

    # v36 script mode: load + validate the command file NOW,
    # before the bridge starts and the robot homes, so a bad
    # path never wastes a homing cycle.
    script_commands = None
    if args.script is not None:
        script_path = Path(args.script)
        if not script_path.is_file():
            print(f"ERROR: script file not found: {script_path}")
            return 1
        try:
            script_commands = load_script(script_path)
        except OSError as exc:
            print(f"ERROR: could not read the script file: {exc}")
            return 1
        print(f"Script mode (v36): {len(script_commands)} "
              f"command(s) from {script_path}; they run after "
              "READY, one at a time, and the script aborts on "
              "SETTLE FAIL / COLLISION / any bridge error "
              "line.")

    print(f"KEYBOARD JOG + POINT RECORDER ({VERSION})")
    print("این برنامه ربات را حرکت می‌دهد: اول هوم می‌کند "
          "(با سرعت هومینگ ۱۰٪، ۲ تا ۴ دقیقه؛ با سرعت بالاتر سریع‌تر)،")
    print("بعد با فرمان‌های تو قدم‌به‌قدم حرکت می‌کند.")
    print("This program MOVES the robot: homing first "
          "(2-4 min at 10%, faster at higher homing speed),")
    print("then it jogs step by step on your commands.")
    print("Scorbase must be CLOSED. Controller must be ON.")
    print("Area clear, hand on the red emergency stop.")
    print(f"Homing speed: {args.home_speed}% / "
          f"Motion speed: {args.speed}%")
    print(f"سرعت هومینگ: {args.home_speed}٪ / "
          f"سرعت حرکت: {args.speed}٪")
    if args.speed > 10 or args.home_speed > 10:
        print("WARNING: speed above 10% - area fully clear, "
              "hand on the emergency stop.")
    print(f"Library file: {library_path}")
    print(f"Points already saved: {len(points)}")

    # v33 session log: every bridge output line is appended
    # to session_log.txt in the package root, under a dated
    # header, so the full live trace can be sent to Muse
    # after the run for review.
    log_file = None
    try:
        log_file = open(SESSION_LOG, "a", encoding="utf-8")
        log_file.write(
            f"\n===== SESSION "
            f"{datetime.now().astimezone().isoformat(timespec='seconds')} "
            f"jog_record {VERSION} speed={args.speed}% "
            f"home-speed={args.home_speed}%"
            f"{' script=' + str(args.script) if args.script else ''}"
            f" =====\n")
        log_file.flush()
    except OSError as exc:
        print(f"WARNING: could not open the session log "
              f"{SESSION_LOG}: {exc}")
        log_file = None
    print(f"Session log: {SESSION_LOG} "
          f"(all bridge output is saved there)")
    print(f"لاگ جلسه در این فایل ذخیره می‌شود: {SESSION_LOG}")
    print(f"Starting bridge: {probe_path} bridge-jog "
          f"{args.speed} {args.home_speed}")

    if args.sim:
        print("SIM MODE (v38): no robot will be connected; "
              "the built-in fake bridge answers every command.")
        bridge = SimBridge(speed=args.speed,
                           home_speed=args.home_speed,
                           log_file=log_file)
        if script_commands is not None:
            # v39: unattended rehearsal - draw2's preview
            # confirmation auto-confirms (the pencil-guard
            # touch already auto-confirms in all sim runs,
            # like calib's synthetic touches).
            bridge._sim_auto_confirm = True
    else:
        bridge = JogBridge(probe_path, args.speed,
                           home_speed=args.home_speed,
                           log_file=log_file)
    exit_code = 0
    calib_state = None  # v42: hoisted so the finally block
    # can persist an in-progress calibration on ANY exit.
    session_speed = args.speed  # v42: runtime 'speed' target
    # v43: pitch context - False until a pitch-setting
    # command runs (goto a saved point / pitch / sgoto);
    # gotoxyz warns while it is False (home-pitch trap).
    pitch_known = False
    # v43: pencil-tip offset (tip_frame model); a saved
    # tool_offset file wins over the analytic default.
    tip_offset_d, tip_offset_src = tip_frame.load_offset(
        sim=args.sim)
    try:
        if not bridge.wait_ready():
            print(f"ERROR: bridge did not print READY within "
                  f"{READY_TIMEOUT}s.")
            print("Check: controller ON? Scorbase CLOSED? "
                  "See the [bridge] lines above.")
            return 1

        start = bridge.current_position()
        if start is None:
            print("ERROR: no position reply after READY.")
            return 1
        start_xyz = start[:3]
        start5 = start[:5]  # v34: for the GOTO safety box
        current_xyz = list(start_xyz)
        # calib_state: {"index", "touches", "stage",
        # "center_target"} - declared before the try (v42).
        print(f"\nREADY. Start position: {fmt_mm(start)}")
        print(f"Tip offset (v43): d = "
              f"({tip_offset_d[0]:.1f}, {tip_offset_d[1]:.1f}, "
              f"{tip_offset_d[2]:.1f})mm, |d| = "
              f"{math.sqrt(sum(v * v for v in tip_offset_d)):.1f}mm "
              f"[{tip_offset_src}]")
        print_self_check(bridge, args, draw_speed, points,
                         sim=args.sim)
        print("موقعیت شروع ذخیره شد؛ حد حرکت نسبت به همین نقطه است.")
        print(HELP)

        # v36 script mode state: an iterator over the script
        # commands plus the bridge error totals as they were
        # just before the current script command started.
        script_iter = iter(script_commands) \
            if script_commands is not None else None
        script_mark = None
        while True:
            if script_iter is not None:
                # Check the PREVIOUS script command for a
                # bridge-side failure before running the next
                # one. The bridge prints SETTLE FAIL /
                # COLLISION / error lines BEFORE the position
                # reply of the same command, and every command
                # handler waits for that reply, so by now the
                # counters are final for that command.
                if script_mark is not None:
                    reason = script_failure_reason(
                        script_mark,
                        bridge_error_snapshot(bridge))
                    if reason is not None:
                        print(f"SCRIPT ABORTED: {reason} "
                              "during the previous command; "
                              "the remaining script commands "
                              "were NOT run.")
                        print("اسکریپت متوقف شد: خطا در فرمان "
                              "قبلی؛ بقیه فرمان‌ها اجرا نشدند.")
                        break
                try:
                    raw = next(script_iter)
                except StopIteration:
                    # The last command still gets its failure
                    # check before declaring the script done.
                    reason = script_failure_reason(
                        script_mark,
                        bridge_error_snapshot(bridge)) \
                        if script_mark is not None else None
                    if reason is not None:
                        print(f"SCRIPT ABORTED: {reason} "
                              "during the last command.")
                        print("اسکریپت با خطا تمام شد.")
                        break
                    print("SCRIPT DONE: all script commands "
                          "ran. / اسکریپت تمام شد.")
                    position = bridge.current_position()
                    if position is not None:
                        current_xyz = position[:3]
                        print(f"Final position: "
                              f"{fmt_mm(position)}")
                    else:
                        print("WARNING: no position reply "
                              "for the final script status.")
                    break
                script_mark = bridge_error_snapshot(bridge)
                print(f"\nSCRIPT> {raw}", flush=True)
            else:
                try:
                    raw = input("\nJog (help / quit): ")
                except (EOFError, KeyboardInterrupt):
                    print("\nStopping...")
                    break
            text = raw.strip().lower()
            if not text:
                continue
            if text in ("quit", "q", "exit"):
                break
            if text == "help":
                print(HELP)
                continue
            if text == "list":
                print_points(points)
                continue
            if text == "session":
                # v41: guided pre-session checklist
                # (torqueprobe -> homesw -> jteach near1
                # run automatically; calib/draw2 are then
                # the operator's explicit next steps). No
                # stdin is read, so this is also a valid
                # --script command.
                if not run_session_checklist(bridge, points):
                    break
                position = bridge.current_position()
                if position is not None:
                    current_xyz = position[:3]
                continue
            if text == "pos":
                position = bridge.current_position()
                if position is None:
                    print("ERROR: no position reply.")
                    if not bridge.alive():
                        break
                    continue
                current_xyz = position[:3]
                print(f"Position: {fmt_mm(position)}")
                continue
            if text in ("open", "close", "jaw"):
                # v39: 'jaw' is the read-only GetJaw width
                # query (the native side prints a JAW line;
                # OPEN/CLOSE now also report the jaw after
                # moving).
                if not bridge.send(text.upper()):
                    break
                continue
            if text.startswith("gripmm"):
                # v39: gripper to an absolute width in mm
                # (native JawMetric). Clamp mirrors the
                # native 0..70mm clamp.
                parts = text.split()
                mm = None
                if len(parts) == 2:
                    try:
                        mm = int(parts[1])
                    except ValueError:
                        mm = None
                if mm is None or mm < 0 or mm > 70:
                    print("ERROR: use 'gripmm <mm>' with mm "
                          "in 0..70, e.g. gripmm 25")
                    continue
                if not bridge.send(f"GRIPMM {mm}"):
                    break
                continue
            if text.startswith("speed"):
                # v42: runtime session speed (native SPEED;
                # no restart, no re-home).
                new_speed = do_speed(bridge, text,
                                     session_speed)
                if new_speed is None:
                    if not bridge.alive():
                        break
                    continue
                session_speed = new_speed
                continue
            if text.startswith("sgoto"):
                # v43: sheet-frame TIP move (tip-frame IK
                # at the drawing pitch; sets pitch context).
                position = do_sgoto(bridge, start5, text,
                                    tip_offset_d)
                if position is None:
                    if not bridge.alive():
                        break
                    continue
                pitch_known = True
                current_xyz = position[:3]
                continue
            if text == "tippos":
                # v43: where the pencil TIP is (model),
                # not where the TCP is.
                do_tippos(bridge, tip_offset_d)
                continue
            if text.startswith("gotoxyz"):
                # v42: one smooth absolute MoveLinear to
                # X Y Z in mm (checked BEFORE 'goto', which
                # would also prefix-match this command).
                position = do_gotoxyz(bridge, start5, text,
                                      pitch_known=pitch_known)
                if position is None:
                    if not bridge.alive():
                        break
                    continue
                current_xyz = position[:3]
                continue
            if text.startswith("goto"):
                parts = text.split()
                if len(parts) != 2:
                    print("ERROR: use 'goto <name>', e.g. goto near1")
                    continue
                name = parts[1]
                point = None
                for saved in points:
                    if saved.get("name") == name:
                        point = saved
                        break
                if point is None:
                    print(f"ERROR: no point named '{name}'. "
                          "Saved points:")
                    print_points(points)
                    continue
                xyz = point.get("xyz_um") or []
                if len(xyz) < 5:
                    print(f"ERROR: point '{name}' has no full "
                          "xyz_um (5 values needed); GOTO not "
                          "sent.")
                    continue
                if not goto_target_ok(start5, xyz):
                    print(f"ERROR: point '{name}' is outside "
                          "the safe GOTO box around the start "
                          "position (v34); GOTO NOT sent. The "
                          "library file may be corrupted - "
                          "check points_library.json.")
                    continue
                # v43: zero-length refusal (error 586
                # guard) against a FRESH read-back - a
                # previous small move may have executed
                # late and already put the arm there.
                if refuse_zero_length(
                        bridge.current_position(), xyz,
                        f"goto {name}"):
                    continue
                bridge._drain(bridge.positions)
                settle_failed(bridge)  # clear stale failures
                if not bridge.send(
                        f"GOTO {xyz[0]} {xyz[1]} {xyz[2]} "
                        f"{xyz[3]} {xyz[4]}"):
                    break
                # v33: the bridge replies only after the arm
                # settles (up to 120s for a long GOTO).
                position = bridge.wait_position(GOTO_REPLY_TIMEOUT)
                if position is None:
                    position = refresh_position(bridge, "GOTO")
                    if position is None:
                        print("ERROR: position unknown after "
                              "GOTO; ending the session for "
                              "safety.")
                        break
                    current_xyz = position[:3]
                    print(f"Position (refreshed): "
                          f"{fmt_mm(position)} - the GOTO "
                          "outcome is UNKNOWN.")
                    continue
                current_xyz = position[:3]
                pitch_known = True   # v43: pitch was set
                if settle_failed(bridge):
                    print(f"WARNING: SETTLE FAIL - the robot "
                          f"did NOT reach '{name}'; the "
                          "position below is where it "
                          "actually stopped.")
                    print("هشدار: ربات به نقطه نرسید؛ موقعیت "
                          "زیر جای واقعی توقف است.")
                    print(f"Position: {fmt_mm(position)} "
                          f"(NOT at '{name}')")
                else:
                    print(f"Position: {fmt_mm(position)} "
                          f"(at point '{name}')")
                print_residual(xyz, position, f"goto {name}")
                continue
            if text.startswith("jgoto"):
                # v39: joint-interpolated travel to a saved
                # point (native MoveJoint). Same library /
                # safety-box / settle handling as goto; use
                # it for long pen-up repositioning, never
                # pen-down (the path is a joint arc, not a
                # straight Cartesian line).
                parts = text.split()
                if len(parts) != 2:
                    print("ERROR: use 'jgoto <name>', e.g. "
                          "jgoto near1")
                    continue
                name = parts[1]
                point = None
                for saved in points:
                    if saved.get("name") == name:
                        point = saved
                        break
                if point is None:
                    print(f"ERROR: no point named '{name}'. "
                          "Saved points:")
                    print_points(points)
                    continue
                xyz = point.get("xyz_um") or []
                if len(xyz) < 5:
                    print(f"ERROR: point '{name}' has no full "
                          "xyz_um (5 values needed); JGOTO "
                          "not sent.")
                    continue
                if not goto_target_ok(start5, xyz):
                    print(f"ERROR: point '{name}' is outside "
                          "the safe GOTO box around the start "
                          "position (v34); JGOTO NOT sent.")
                    continue
                bridge._drain(bridge.positions)
                settle_failed(bridge)  # clear stale failures
                if not bridge.send(
                        f"JGOTO {xyz[0]} {xyz[1]} {xyz[2]} "
                        f"{xyz[3]} {xyz[4]}"):
                    break
                position = bridge.wait_position(
                    GOTO_REPLY_TIMEOUT)
                if position is None:
                    position = refresh_position(bridge,
                                                "JGOTO")
                    if position is None:
                        print("ERROR: position unknown after "
                              "JGOTO; ending the session for "
                              "safety.")
                        break
                    current_xyz = position[:3]
                    print(f"Position (refreshed): "
                          f"{fmt_mm(position)} - the JGOTO "
                          "outcome is UNKNOWN.")
                    continue
                current_xyz = position[:3]
                if settle_failed(bridge):
                    print(f"WARNING: SETTLE FAIL - the robot "
                          f"did NOT reach '{name}' (JGOTO).")
                    print(f"Position: {fmt_mm(position)} "
                          f"(NOT at '{name}')")
                else:
                    print(f"Position: {fmt_mm(position)} "
                          f"(at point '{name}', joint-space)")
                continue
            if text.startswith("jteach"):
                # v40 command; v41: the work lives in
                # do_jteach() so the guided 'session'
                # checklist runs the identical code path.
                parts = text.split()
                if len(parts) != 2:
                    print("ERROR: use 'jteach <name>', e.g. "
                          "jteach near1")
                    continue
                if do_jteach(bridge, points, parts[1]) \
                        == "sendfail":
                    break
                continue
            if text == "torqueprobe":
                # v40: native no-motion diagnostic; its
                # TQPROBE lines print as they arrive.
                if not bridge.send("TQPROBE"):
                    break
                continue
            if text == "homesw":
                # v40: native home-switch snapshot (display
                # only); HOMESW lines print as they arrive.
                if not bridge.send("HOMESW"):
                    break
                continue
            if text.startswith("explain"):
                # v40: DLL error-code knowledge base
                # (Intelitek ERROR.H). Pure Python, no
                # bridge traffic.
                parts = text.split()
                info = None
                if len(parts) == 2:
                    info = smart.explain_error(parts[1])
                if info is None:
                    print("ERROR: use 'explain <code>' with "
                          "a documented code, e.g. explain "
                          "561. Undocumented codes are not "
                          "guessed.")
                    continue
                print(smart.format_error_explanation(
                    int(parts[1])))
                continue
            if text.startswith("verify"):
                parts = text.split()
                name = parts[1] if len(parts) > 1 else "corner1"
                point = None
                for saved in points:
                    if saved.get("name") == name:
                        point = saved
                        break
                if point is None:
                    print(f"ERROR: no point named '{name}'. "
                          "Saved points:")
                    print_points(points)
                    continue
                xyz = point.get("xyz_um") or []
                if len(xyz) < 5:
                    print(f"ERROR: point '{name}' has no full "
                          "xyz_um; verify NOT started.")
                    continue
                stats = verify_point(bridge, xyz, start5)
                if stats is None:
                    print("ERROR: verify stopped early.")
                    if not bridge.alive():
                        break
                    position = bridge.current_position()
                    if position is None:
                        print("ERROR: position unknown after "
                              "verify; ending the session.")
                        break
                    current_xyz = position[:3]
                    continue
                position = bridge.current_position()
                if position is not None:
                    current_xyz = position[:3]
                continue
            if text == "draw2":
                position = draw2_calibrated(
                    bridge, args, draw_speed,
                    confirm=not args.yes,
                    guard_touch=True)
                if position is None:
                    print("ERROR: draw2 stopped early.")
                    if not bridge.alive():
                        break
                    position = bridge.current_position()
                    if position is None:
                        print("ERROR: position unknown after "
                              "draw2; ending the session for "
                              "safety.")
                        break
                    current_xyz = position[:3]
                    print(f"Position (refreshed): "
                          f"{fmt_mm(position)}")
                    continue
                current_xyz = position[:3]
                print(f"Position: {fmt_mm(position)} "
                      "(after draw2)")
                continue
            if text == "calib" and args.sim:
                # v38 sim: synthetic touches are provided by
                # the fake bridge - no guided touching.
                print("SIM CALIB: using synthetic corner "
                      "touches (+-0.2mm noise) and a "
                      "synthetic centre touch.")
                finish_calibration(
                    bridge, bridge.synthetic_touches(),
                    points, library_path,
                    center_touch=bridge.synthetic_center_touch())
                continue
            if text == "calib resume":
                # v42: rebuild the calib state from the
                # progress file after a restart/crash.
                if calib_state is not None:
                    print("Calibration already in progress "
                          f"(corner {calib_state['index'] + 1}/4).")
                    continue
                progress = load_calibration_progress()
                if progress is None or \
                        progress_touch_count(progress) == 0:
                    print("No stored calib progress to resume "
                          f"({CALIBRATION_PROGRESS_FILE.name} "
                          "missing or empty). Type 'calib' to "
                          "start a fresh one.")
                    continue
                calib_state = calib_state_from_progress(
                    progress)
                print_progress_summary(progress)
                print("CALIB RESUMED (v42): every stored "
                      "touch was kept - nothing to re-touch "
                      "except the missing ones.")
                if calib_state["stage"] == "centre":
                    print("All 4 corners are stored. Type "
                          "'centre' for the centre check.")
                else:
                    name, desc = CALIB_CORNERS[
                        calib_state["index"]]
                    have = len(calib_state["touches"].get(
                        name, []))
                    print(f"Next: corner "
                          f"{calib_state['index'] + 1}/4: "
                          f"{name} = {desc} ({have}/2 touches "
                          "stored). Jog above it, then "
                          "'touch' - or 'corner <1-4>' to "
                          "pick a different corner.")
                continue
            if text == "calib":
                if calib_state is not None:
                    print("Calibration already in progress "
                          f"(corner {calib_state['index'] + 1}/4). "
                          "Type 'calib abort' to cancel it.")
                    continue
                # v42: a stored progress file is offered for
                # resume BEFORE anything new starts. EOF on
                # the prompt (dead input channel) defaults
                # to RESUME - stored touches are never
                # discarded by silence.
                progress = load_calibration_progress()
                if progress is not None and \
                        progress_touch_count(progress) > 0:
                    print_progress_summary(progress)
                    try:
                        answer = _ask(
                            "Resume this calibration? "
                            "y = resume, Enter = start fresh "
                            "(stored touches DISCARDED): "
                            ).strip().lower()
                    except EOFError:
                        answer = "y"
                    if answer == "y":
                        calib_state = calib_state_from_progress(
                            progress)
                        print("CALIB RESUMED (v42).")
                        if calib_state["stage"] == "centre":
                            print("All 4 corners are stored. "
                                  "Type 'centre' for the "
                                  "centre check.")
                        else:
                            name, desc = CALIB_CORNERS[
                                calib_state["index"]]
                            have = len(
                                calib_state["touches"].get(
                                    name, []))
                            print(f"Next: corner "
                                  f"{calib_state['index'] + 1}/4: "
                                  f"{name} = {desc} ({have}/2 "
                                  "touches stored). Jog above "
                                  "it, then 'touch'.")
                        continue
                    clear_calibration_progress()
                    print("Stored progress discarded; "
                          "starting a fresh calibration.")
                calib_state = {"index": 0, "touches": {},
                               "stage": "corners",
                               "center_target": None}
                name, desc = CALIB_CORNERS[0]
                print("CALIBRATION STARTED. For each corner: "
                      "jog the pencil ~10mm above the corner, "
                      "then type 'touch'. Every corner is "
                      "touched TWICE (the two touches are "
                      "averaged - this halves teach noise). "
                      "v42: corners may be taught in ANY "
                      "order ('corner <1-4>' picks the next "
                      "one) and every touch is saved to disk "
                      "the moment it is recorded.")
                print(f"Corner 1/4: {name} = {desc}. "
                      "Jog above it, then 'touch'.")
                continue
            if text == "calib abort":
                calib_state = None
                # v42: an explicit abort discards the stored
                # progress too - contrast with any
                # UNINTENTIONAL exit (crash, EOF, quit),
                # which keeps it for 'calib resume'.
                clear_calibration_progress()
                print("Calibration cancelled; stored progress "
                      "cleared. (An unintentional exit would "
                      "have kept it - v42.)")
                continue
            if text.startswith("corner"):
                # v42: teach the corners in any reachable
                # order - pick which corner the next 'touch'
                # belongs to.
                if calib_state is None or \
                        calib_state.get("stage") != "corners":
                    print("ERROR: 'corner' only works during "
                          "calib (corner stage).")
                    continue
                parts = text.split()
                idx = None
                if len(parts) == 2:
                    token = parts[1]
                    if token.isdigit() and \
                            1 <= int(token) <= 4:
                        idx = int(token) - 1
                    else:
                        for i, (n, _d) in enumerate(
                                CALIB_CORNERS):
                            if n == token:
                                idx = i
                                break
                if idx is None:
                    print("ERROR: use 'corner <1-4>' or "
                          "'corner corner2'.")
                    continue
                calib_state["index"] = idx
                name, desc = CALIB_CORNERS[idx]
                have = len(calib_state["touches"].get(
                    name, []))
                print(f"Corner {idx + 1}/4 selected: {name} "
                      f"= {desc} ({have}/2 touches stored). "
                      "Jog above it, then 'touch'.")
                continue
            if text == "centre":
                if calib_state is None or \
                        calib_state.get("stage") != "centre":
                    print("ERROR: 'centre' only works in "
                          "calib after the 4 corners.")
                    continue
                averaged = average_calib_touches(
                    calib_state["touches"])
                if averaged is None:
                    print("ERROR: corner touches incomplete.")
                    continue
                corners_um = [averaged[n][0]
                              for n, _ in CALIB_CORNERS]
                tmp_calib = smart.make_calibration(
                    corners_um, [c[3] for c in corners_um],
                    [c[4] for c in corners_um],
                    center_measured_mm=[0.0, 0.0, 0.0])
                # NOTE: the dummy centre above is only to
                # build the frame here; finish_calibration
                # recomputes with the real centre touch.
                frame = smart.frame_from_calibration(tmp_calib)
                centre_mm = smart.sheet_to_robot(
                    frame, frame["width_mm"] / 2.0,
                    frame["length_mm"] / 2.0, 10.0)
                target = [int(round(centre_mm[0] * 1000)),
                          int(round(centre_mm[1] * 1000)),
                          int(round(centre_mm[2] * 1000)),
                          tmp_calib["mean_pitch_mdeg"],
                          tmp_calib["mean_roll_mdeg"]]
                if not goto_target_ok(start5, target):
                    print("ERROR: fitted centre is outside "
                          "the safe GOTO box; calib aborted.")
                    calib_state = None
                    continue
                bridge._drain(bridge.positions)
                settle_failed(bridge)
                if not bridge.send(
                        f"GOTO {target[0]} {target[1]} "
                        f"{target[2]} {target[3]} {target[4]}"):
                    break
                position = bridge.wait_position(
                    GOTO_REPLY_TIMEOUT)
                if position is None or settle_failed(bridge):
                    print("ERROR: did not settle above the "
                          "sheet centre; try 'centre' again.")
                    continue
                current_xyz = position[:3]
                calib_state["center_target"] = target
                try:
                    save_calibration_progress(calib_state)
                except OSError:
                    pass
                print("Above the fitted sheet centre. Now "
                      "type 'touch' for the centre check.")
                continue
            if text == "touch":
                if calib_state is None:
                    print("ERROR: 'touch' only works during "
                          "'calib'. Jog commands still work.")
                    continue
                if calib_state.get("stage") == "centre":
                    print("Centre check touch...")
                    try:
                        result = guided_touch(bridge)
                    except KeyboardInterrupt:
                        print("\nCentre touch interrupted; "
                              "nothing recorded, session "
                              "continues.")
                        result = None
                    if result is None:
                        print("Centre touch NOT recorded; "
                              "type 'centre' then 'touch' "
                              "again.")
                        if not bridge.alive():
                            break
                        continue
                    finished = finish_calibration(
                        bridge, calib_state["touches"],
                        points, library_path,
                        center_touch=result)
                    if finished:
                        # v42: the calibration is complete
                        # and saved as calibration.json - the
                        # progress file has done its job.
                        clear_calibration_progress()
                    calib_state = None
                    position = bridge.current_position()
                    if position is not None:
                        current_xyz = position[:3]
                    continue
                name, desc = CALIB_CORNERS[calib_state["index"]]
                done = calib_state["touches"].get(name, [])
                if len(done) >= 2:
                    print(f"{name} already has its 2 touches. "
                          "Use 'corner <1-4>' to pick another "
                          "corner.")
                    continue
                print(f"Touch {len(done) + 1}/2 for {name} "
                      f"({desc})...")
                # v42: an interrupt at the dispatch level is
                # also just an aborted touch now (guided_
                # touch catches its own too) - the session
                # must survive it.
                try:
                    result = guided_touch(bridge)
                except KeyboardInterrupt:
                    print("\nTouch interrupted; nothing "
                          "recorded, session continues.")
                    result = None
                if result is None:
                    print("Touch NOT recorded; try again "
                          "(stay at this corner).")
                    if not bridge.alive():
                        break
                    continue
                # v42: timestamp the touch and PERSIST IT
                # IMMEDIATELY - this is the exact moment
                # v41 lost touches to a dead process.
                done.append((result[0], result[1], _now_iso()))
                calib_state["touches"][name] = done
                try:
                    save_calibration_progress(calib_state)
                    total = sum(len(p) for p in
                                calib_state["touches"].values())
                    saved_note = (f" Progress saved ({total}/8 "
                                  "touches on disk).")
                except OSError as exc:
                    saved_note = (f" WARNING: progress save "
                                  f"failed: {exc}")
                xyz = result[0]
                print(f"TOUCH RECORDED {name} #{len(done)}: "
                      f"X={xyz[0] / 1000:.1f} "
                      f"Y={xyz[1] / 1000:.1f} "
                      f"Z={xyz[2] / 1000:.1f} mm.{saved_note}")
                if len(done) < 2:
                    print("Jog back above the SAME corner "
                          "and 'touch' again (2/2).")
                    continue
                # v42: corners may complete in ANY order -
                # the next corner is whichever is incomplete.
                nxt = next_incomplete_corner(
                    calib_state["touches"])
                if nxt is not None:
                    calib_state["index"] = nxt
                    name2, desc2 = CALIB_CORNERS[nxt]
                    have2 = len(calib_state["touches"].get(
                        name2, []))
                    print(f"Corner {nxt + 1}/4: {name2} = "
                          f"{desc2} ({have2}/2 touches). Jog "
                          "above it, then 'touch' - or "
                          "'corner <1-4>' to pick another.")
                    continue
                # v38: independent CENTRE check before the
                # calibration can finish (standards SS5.2).
                calib_state["stage"] = "centre"
                try:
                    save_calibration_progress(calib_state)
                except OSError:
                    pass
                print("All 4 corners done. CENTRE CHECK: "
                      "type 'centre' - the robot moves above "
                      "the fitted sheet centre - then 'touch'. "
                      "The frame must predict that touch "
                      "within 2mm.")
                continue
            if text == "draw":
                point = None
                for saved in points:
                    if saved.get("name") == "corner1":
                        point = saved
                        break
                if point is None:
                    print("ERROR: no point named 'corner1'. "
                          "Jog the pencil onto the sheet "
                          "touch point and 'save corner1' first. "
                          "Saved points:")
                    print_points(points)
                    continue
                xyz = point.get("xyz_um") or []
                if len(xyz) < 5:
                    print("ERROR: point 'corner1' has no full "
                          "xyz_um (5 values needed); draw NOT "
                          "started.")
                    continue
                if not goto_target_ok(start5, xyz):
                    print("ERROR: point 'corner1' is outside "
                          "the safe GOTO box around the start "
                          "position (v34); draw NOT started. "
                          "The library file may be corrupted "
                          "- check points_library.json.")
                    continue
                position = draw_square(bridge, xyz,
                                       session_speed)
                if position is None:
                    print("ERROR: draw stopped early.")
                    if not bridge.alive():
                        break
                    # v34 review pass 3: re-sync the tracked
                    # position before any further jog, so the
                    # cumulative guards never run on a stale
                    # position after a half-finished draw.
                    position = bridge.current_position()
                    if position is None:
                        print("ERROR: position unknown after "
                              "draw; ending the session for "
                              "safety.")
                        break
                    current_xyz = position[:3]
                    print(f"Position (refreshed): "
                          f"{fmt_mm(position)}")
                    continue
                current_xyz = position[:3]
                print(f"Position: {fmt_mm(position)} "
                      "(after draw)")
                continue
            if text.startswith("save"):
                parts = text.split()
                if len(parts) != 2:
                    print("ERROR: use 'save <name>', e.g. save pick")
                    continue
                name = parts[1]
                if len(name) > 127 or not NAME_RE.match(name):
                    print("ERROR: use one name with letters, numbers, "
                          "'-' or '_' only (no spaces).")
                    continue
                bridge._drain(bridge.points)
                bridge._drain(bridge.failures)
                if not bridge.send("MARK"):
                    break
                result = bridge.wait_point()
                if result is None:
                    print(f"ERROR: point '{name}' was NOT saved.")
                    if not bridge.alive():
                        break
                    continue
                xyz, joints = result
                record = {
                    "name": name,
                    "xyz_um": xyz,
                    "joints_mdeg": joints,
                    "time": datetime.now().astimezone().isoformat(
                        timespec="seconds"),
                }
                overwritten = False
                for index, old in enumerate(points):
                    if old.get("name") == name:
                        points[index] = record
                        overwritten = True
                        break
                if not overwritten:
                    points.append(record)
                save_library(library_path, points)
                note = " (overwrote the old point with this name)" \
                    if overwritten else ""
                print(f"SAVED {name}: xyz_um={xyz} "
                      f"joints_mdeg={joints}{note}")
                continue

            pitch_match = PITCH_RE.match(text)
            if pitch_match:
                mdeg = int(pitch_match.group(1))
                if mdeg == 0:
                    print("REJECTED: 0 pitch change.")
                    continue
                if abs(mdeg) > MAX_PITCH_MDEG:
                    print(f"Clamped to {MAX_PITCH_MDEG} mdeg "
                          f"(+-30 degrees) per command.")
                    mdeg = max(-MAX_PITCH_MDEG,
                               min(MAX_PITCH_MDEG, mdeg))
                bridge._drain(bridge.positions)
                settle_failed(bridge)  # clear stale failures
                if not bridge.send(f"PITCH {mdeg}"):
                    break
                position = bridge.wait_position()
                if position is None:
                    position = refresh_position(bridge, "PITCH")
                    if position is None:
                        print("ERROR: position unknown after "
                              "PITCH; ending the session for "
                              "safety.")
                        break
                    current_xyz = position[:3]
                    print(f"Position (refreshed): "
                          f"{fmt_mm(position)} - the PITCH "
                          "outcome is UNKNOWN.")
                    continue
                current_xyz = position[:3]
                if settle_failed(bridge):
                    print("WARNING: SETTLE FAIL - the wrist "
                          "did NOT reach the target pitch; "
                          "the position below is where it "
                          "actually stopped.")
                    print("هشدار: مچ به زاویه هدف نرسید؛ "
                          "موقعیت زیر جای واقعی توقف است.")
                pitch_deg = position[3] / 1000 \
                    if len(position) > 3 else float("nan")
                print(f"Position: {fmt_mm(position)} "
                      f"Pitch={pitch_deg:.1f} deg")
                pitch_known = True   # v43: pitch was set
                continue

            match = JOG_RE.match(text.replace(" ", ""))
            if match:
                axis = match.group(1)
                sign = 1 if match.group(2) == "+" else -1
                mm = int(match.group(3)) if match.group(3) else 10
                if mm == 0:
                    print("REJECTED: 0mm move.")
                    continue
                if mm > MAX_STEP_MM:
                    print(f"Clamped to {MAX_STEP_MM}mm per move.")
                    mm = MAX_STEP_MM
                delta = {"x": 0, "y": 0, "z": 0}
                delta[axis] = sign * mm
                # Cumulative guard, relative to the READY position.
                target = {
                    axis_name: current_xyz[i] + delta[axis_name] * 1000
                    for i, axis_name in enumerate(("x", "y", "z"))
                }
                blocked = False
                for i, axis_name in enumerate(("x", "y", "z")):
                    low, high = LIMITS_MM[axis_name]
                    rel_mm = (target[axis_name] - start_xyz[i]) / 1000
                    if rel_mm < low or rel_mm > high:
                        print(f"LIMIT: {axis_name.upper()} would reach "
                              f"{rel_mm:+.0f}mm from start "
                              f"(allowed {low:+d}..{high:+d}mm). "
                              "Move NOT sent.")
                        blocked = True
                        break
                if blocked:
                    continue
                bridge._drain(bridge.positions)
                settle_failed(bridge)  # clear stale failures
                if not bridge.send(
                        f"MOVE {delta['x']} {delta['y']} {delta['z']}"):
                    break
                position = bridge.wait_position()
                if position is None:
                    position = refresh_position(bridge, "MOVE")
                    if position is None:
                        print("ERROR: position unknown after "
                              "MOVE; ending the session for "
                              "safety.")
                        break
                    current_xyz = position[:3]
                    print(f"Position (refreshed): "
                          f"{fmt_mm(position)} - the MOVE "
                          "outcome is UNKNOWN.")
                    continue
                current_xyz = position[:3]
                if settle_failed(bridge):
                    print("WARNING: SETTLE FAIL - the robot "
                          "did NOT reach the move target; "
                          "the position below is where it "
                          "actually stopped.")
                    print("هشدار: ربات به هدف حرکت نرسید؛ "
                          "موقعیت زیر جای واقعی توقف است.")
                rel = [(current_xyz[i] - start_xyz[i]) / 1000
                       for i in range(3)]
                print(f"Position: {fmt_mm(position)} "
                      f"(from start: X{rel[0]:+.1f} "
                      f"Y{rel[1]:+.1f} Z{rel[2]:+.1f} mm)")
                continue

            print("Unknown command. Type 'help'. / فرمان نامشخص؛ "
                  "help را بزن.")
    finally:
        # v42: persist an in-progress calibration on ANY
        # clean exit (quit, EOF, script end, error break) -
        # combined with the per-touch saves, a confirmed
        # touch can no longer be lost with the process.
        if calib_state is not None:
            try:
                save_calibration_progress(calib_state)
                print("Calib progress saved "
                      f"({CALIBRATION_PROGRESS_FILE.name}) - "
                      "next run: 'calib resume' continues "
                      "where this stopped.")
            except OSError as exc:
                print(f"WARNING: could not save calib "
                      f"progress: {exc}")
        bridge.close()
        try:
            save_library(library_path, points)
        except OSError as exc:
            print(f"ERROR: final save failed: {exc}")
            exit_code = 1
        print(f"Saved {len(points)} point(s) to: {library_path}")

    print("Stopped.")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
