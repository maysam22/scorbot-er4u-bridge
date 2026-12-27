"""کنترل بازو و گیره ربات با دست — مرحله ۳.
Hand control of the robot ARM + gripper — step 3 (v24).

دست باز را به چپ/راست/بالا/پایین تصویر ببر تا بازو قدم‌به‌قدم
حرکت کند؛ مشت = گیره بسته، دست باز = گیره باز.
Move an OPEN hand to the left/right/top/bottom of the picture
to step the arm; fist = gripper closes, open hand = gripper opens.

ناحیه‌ها / Zones (hand centre = landmark 9, mirrored selfie view,
left/right as seen ON SCREEN):
    چپ تصویر  / screen left   -> MOVE 0 -10 0   (Y -10mm)
    راست تصویر / screen right -> MOVE 0 +10 0   (Y +10mm)
    بالای تصویر / screen up    -> MOVE 0 0 +10   (Z +10mm)
    پایین تصویر / screen down  -> MOVE 0 0 -10   (Z -10mm)
    وسط تصویر (۴۰ تا ۶۰٪ هر دو محور) = ناحیه مرده، حرکتی نیست.
    Centre (40-60% on both axes) = dead zone, no move.
    گوشه‌ها: محوری که انحرافش از وسط بیشتر است برنده است.
    Corners: the axis furthest from centre wins.
    نکته: اگر بازو برعکس دستت حرکت کرد، علامت Y را برعکس می‌کنیم.
    NOTE: if the arm moves opposite to your hand, we flip the
    Y sign in the next version — tell Muse what you saw.

ایمنی / Safety:
- فقط دست باز بازو را حرکت می‌دهد؛ با مشت هیچ حرکت بازویی نیست.
  Only an OPEN hand moves the arm; no arm move while fist.
- هر قدم ۱۰ میلی‌متر، حداکثر یک قدم در هر ۱.۲ ثانیه، سرعت ۱۰٪.
  Each step is 10mm, at most one step per 1.2s. Speed is
  --speed percent (default 10); homing always stays at 10%.
- حد مجموع از نقطه هوم: Y بین ‎-60 تا ‎+60 میلی‌متر،
  Z بین ۰ تا ‎+60 میلی‌متر (هرگز پایین‌تر از هوم نمی‌رود).
  Cumulative limits from home: Y -60..+60mm, Z 0..+60mm
  (never below home). Beyond that: LIMIT on screen, no move.
- مشت/دست باز باید نیم ثانیه ثابت بماند تا گیره فرمان بگیرد،
  و فرمان فقط هنگام تغییر وضعیت فرستاده می‌شود. بعد از هر فرمان
  حداقل ۲ ثانیه صبر می‌شود تا خطای 911 (حرکت در حال انجام) نگیریم.
  Fist/open must be stable 0.5s for a gripper command, sent
  only on transitions, and at least 2s after any previous
  command (v24 fix for error 911 'Motion in progress').
- اول برنامه بازو را هوم می‌کند (همه محورها حرکت می‌کنند)؛
  منطقه خالی باشد و دست نزدیک دکمه قرمز (ES) باشد.
  The program homes the arm first (all axes move); keep the
  area clear and a hand near the red stop (ES).

قبل از اجرا / Before running:
- کنترلر روشن (اگر خاموش بود، خاموش/روشنش کن)، Scorbase بسته.
  Controller on (power-cycle if it was off), Scorbase closed.
- probe.exe نسخه v24 در C:\\Intelitek\\SCORBASE\\BIN باشد.
  The v24 probe.exe must be in C:\\Intelitek\\SCORBASE\\BIN.

اجرا / Run (from the scorbot-er4u-api folder on the Desktop):
    py -3.11 hand\\hand_arm.py
    py -3.11 hand\\hand_arm.py --camera 1

خروج: کلید q یا Esc (به پل QUIT می‌فرستد و می‌بندد)
Quit: q or Esc (sends QUIT to the bridge and closes)
"""

import argparse
import os
import sys
import time

import cv2
import mediapipe as mp

# همان منطق تشخیص مرحله ۱ و پل مرحله ۲
# Same classification as step 1, same bridge class as step 2.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hand_detect import classify, count_fingers_up  # noqa: E402
from hand_gripper import Bridge, DEFAULT_PROBE  # noqa: E402

STABLE_SECONDS = 0.5      # پایداری مشت/باز برای گیره / gripper debounce
GRIPPER_GAP = 2.0         # حداقل فاصله از آخرین فرمان / min gap after any command (v24, error 911)
READY_TIMEOUT = 300        # هومینگ کند است / homing is slow
STEP_MM = 10              # هر قدم / each arm step
STEP_INTERVAL = 1.2       # حداقل فاصله دو قدم / min seconds per step
DEAD_LOW = 0.40           # ناحیه مرده وسط / centre dead zone
DEAD_HIGH = 0.60
Y_LIMIT = 60              # حد مجموع Y از هوم / cumulative Y limit
Z_MIN = 0                 # هرگز پایین‌تر از هوم / never below home
Z_MAX = 60                # حد مجموع Z از هوم / cumulative Z limit

# ناحیه -> (برچسب, dy, dz)  /  zone -> (label, dy, dz)
ZONES = {
    "LEFT": (0, -STEP_MM, 0),
    "RIGHT": (0, STEP_MM, 0),
    "UP": (0, 0, STEP_MM),
    "DOWN": (0, 0, -STEP_MM),
}


def zone_of(x, y):
    """مرکز دست (۰ تا ۱) -> ناحیه / Hand centre (0..1) -> zone.

    وسط (۴۰ تا ۶۰٪ هر دو محور) = CENTRE، حرکتی نیست.
    در گوشه‌ها محوری که از وسط دورتر است برنده است.
    Centre (40-60% both axes) = CENTRE, no move. In corners
    the axis furthest from centre wins.
    """
    if DEAD_LOW <= x <= DEAD_HIGH and DEAD_LOW <= y <= DEAD_HIGH:
        return "CENTRE"
    dx = x - 0.5
    dy = y - 0.5
    if abs(dx) >= abs(dy):
        return "LEFT" if dx < 0 else "RIGHT"
    return "UP" if dy < 0 else "DOWN"


def main():
    parser = argparse.ArgumentParser(
        description="Hand control of arm + gripper (v24).")
    parser.add_argument("--camera", type=int, default=0,
                        help="شماره وب‌کم / webcam index (default 0)")
    parser.add_argument("--speed", type=int, default=10,
                        help="سرعت بازو درصد ۱ تا ۱۰۰ / arm speed "
                             "percent 1-100 (default 10; homing "
                             "always 10)")
    parser.add_argument("--probe", default=DEFAULT_PROBE,
                        help="مسیر probe.exe / path to probe.exe "
                             f"(default {DEFAULT_PROBE})")
    args = parser.parse_args()
    if not 1 <= args.speed <= 100:
        parser.error("--speed must be 1-100")

    if not os.path.isfile(args.probe):
        print(f"ERROR: probe.exe not found: {args.probe}")
        print("probe.exe نسخه v24 را در پوشه BIN کپی کن.")
        return 1

    print("HAND ARM — open hand steps the arm 10mm, fist closes "
          "the gripper.")
    print("بازو با دست باز قدم می‌زند، مشت گیره را می‌بندد.")
    print("منطقه خالی، دست نزدیک ES. اول هومینگ انجام می‌شود.")
    print(f"Starting bridge: {args.probe} bridge-arm {args.speed} "
          f"(homing at 10% first, then speed {args.speed}%, "
          f"wait up to {READY_TIMEOUT}s)")
    if args.speed > 10:
        print(f"WARNING: arm speed {args.speed}% — fast. "
              "Area clear, hand on ES.")
        print("هشدار: سرعت بازو بالاست؛ منطقه خالی و دست روی ES باشد.")
    bridge = Bridge(args.probe, mode="bridge-arm",
                    ready_timeout=READY_TIMEOUT,
                    extra_args=[str(args.speed)])
    if not bridge.wait_ready():
        print("ERROR: bridge-arm did not print READY "
              f"within {READY_TIMEOUT}s.")
        print("کنترلر روشن است؟ Scorbase بسته است؟ خروجی [bridge] "
              "بالا را ببین.")
        bridge.close()
        return 1
    print("Bridge READY (homed). Opening camera...")

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print(f"ERROR: camera {args.camera} did not open.")
        print("وب‌کم باز نشد. شاتر/کلید حریم خصوصی دوربین را چک کن،")
        print("یا با --camera 1 امتحان کن.")
        bridge.close()
        return 1

    mp_hands = mp.solutions.hands
    mp_draw = mp.solutions.drawing_utils

    last_state = None        # آخرین وضعیت چاپ‌شده / last printed
    candidate = None         # وضعیت در حال ثابت‌شدن / stabilising
    candidate_since = 0.0
    last_sent = None         # آخرین فرمان گیره / last gripper command
    offset_y = 0             # مجموع حرکت از هوم / cumulative from home
    offset_z = 0
    last_step_at = 0.0       # زمان آخرین قدم / last arm step time
    last_command_at = 0.0    # زمان آخرین فرمان ارسالی / last sent command (any)
    limit_zone = None        # ناحیه‌ای که LIMIT چاپ شد / LIMIT shown for
    print("OPEN hand: move it left/right/up/down to step the arm. "
          "FIST closes gripper. q/Esc to quit.")
    print("دست باز را چپ/راست/بالا/پایین ببر؛ مشت = گیره بسته. "
          "خروج: q یا Esc")

    try:
        with mp_hands.Hands(
            max_num_hands=1,
            min_detection_confidence=0.6,
            min_tracking_confidence=0.6,
        ) as hands:
            while True:
                if bridge.proc.poll() is not None:
                    print("ERROR: bridge-arm exited (see [bridge] "
                          "lines above). Stopping.")
                    break

                ok, frame = cap.read()
                if not ok:
                    print("ERROR: no frame from camera.")
                    break

                # تصویر آینه‌ای، مثل سلفی / Mirror view, like a selfie.
                # چپ/راست همان است که روی صفحه می‌بینی.
                # Left/right are as seen on screen.
                frame = cv2.flip(frame, 1)
                height, width = frame.shape[:2]
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                result = hands.process(rgb)

                state = "NO HAND"
                fingers_up = 0
                zone = "-"
                centre = None
                if result.multi_hand_landmarks:
                    hand_landmarks = result.multi_hand_landmarks[0]
                    label = result.multi_handedness[0] \
                        .classification[0].label
                    mp_draw.draw_landmarks(
                        frame, hand_landmarks, mp_hands.HAND_CONNECTIONS)
                    fingers_up = count_fingers_up(
                        hand_landmarks.landmark, label)
                    state = classify(fingers_up)
                    # مرکز دست: نقطه ۹ (مفصل انگشت وسط)
                    # Hand centre: landmark 9 (middle-finger knuckle).
                    palm = hand_landmarks.landmark[9]
                    centre = (palm.x, palm.y)
                    zone = zone_of(palm.x, palm.y)

                if state != last_state:
                    stamp = time.strftime("%H:%M:%S")
                    print(f"[{stamp}] {state}  "
                          f"(fingers up: {fingers_up})", flush=True)
                    last_state = state

                now = time.time()

                # گیره: فقط OPEN/FIST پایدار، فقط هنگام تغییر.
                # Gripper: stable OPEN/FIST only, transitions only.
                if state in ("OPEN", "FIST"):
                    if state != candidate:
                        candidate = state
                        candidate_since = now
                    elif (now - candidate_since >= STABLE_SECONDS
                          and now - last_command_at >= GRIPPER_GAP
                          and last_sent != state):
                        command = "OPEN" if state == "OPEN" else "CLOSE"
                        if bridge.send(command):
                            last_sent = state
                            last_command_at = now
                            # بعد از همگام شدن گیره، قدم اول بازو
                            # را کمی عقب بینداز تا ناگهانی نباشد.
                            # Delay the first arm step after a
                            # gripper sync so nothing jumps.
                            last_step_at = now
                else:
                    candidate = None

                # بازو: فقط با دست باز، بیرون ناحیه مرده،
                # حداکثر یک قدم در هر ۱.۲ ثانیه، داخل حدها.
                # Arm: OPEN hand only, outside dead zone, at most
                # one step per 1.2s, inside cumulative limits.
                at_limit = False
                if state == "OPEN" and zone in ZONES:
                    _, dy, dz = ZONES[zone]
                    new_y = offset_y + dy
                    new_z = offset_z + dz
                    if not (-Y_LIMIT <= new_y <= Y_LIMIT
                            and Z_MIN <= new_z <= Z_MAX):
                        at_limit = True
                        if limit_zone != zone:
                            print(f"LIMIT {zone}: offset Y={offset_y} "
                                  f"Z={offset_z}mm, step refused.",
                                  flush=True)
                            limit_zone = zone
                    elif now - last_step_at >= STEP_INTERVAL:
                        command = f"MOVE 0 {dy} {dz}"
                        if bridge.send(command):
                            last_command_at = now
                            offset_y = new_y
                            offset_z = new_z
                            last_step_at = now
                            print(f"offset from home: Y={offset_y} "
                                  f"Z={offset_z}mm", flush=True)
                if zone != limit_zone:
                    limit_zone = None

                # شبکه ناحیه‌ها / Zone grid (40% and 60% lines).
                for frac in (DEAD_LOW, DEAD_HIGH):
                    cv2.line(frame, (int(width * frac), 0),
                             (int(width * frac), height),
                             (200, 200, 0), 1)
                    cv2.line(frame, (0, int(height * frac)),
                             (width, int(height * frac)),
                             (200, 200, 0), 1)
                cv2.putText(frame, "LEFT", (10, height // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 0), 2)
                cv2.putText(frame, "RIGHT", (width - 110, height // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 0), 2)
                cv2.putText(frame, "UP", (width // 2 - 25, 110),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 0), 2)
                cv2.putText(frame, "DOWN", (width // 2 - 45, height - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 0), 2)
                if centre is not None:
                    cv2.circle(
                        frame,
                        (int(centre[0] * width), int(centre[1] * height)),
                        10, (0, 255, 255), -1)

                colour = (0, 200, 0) if state == "OPEN" else (
                    (0, 0, 220) if state == "FIST" else (0, 180, 220))
                cv2.putText(frame, "HAND ARM", (10, 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.1,
                            (0, 180, 220), 3)
                cv2.putText(
                    frame,
                    f"{state} fingers:{fingers_up} zone:{zone}",
                    (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.9, colour, 2)
                offset_text = (f"offset Y:{offset_y:+d} "
                               f"Z:{offset_z:+d}mm "
                               f"gripper:{last_sent or '-'}")
                if at_limit:
                    offset_text += "  LIMIT"
                cv2.putText(
                    frame, offset_text, (10, 115),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                    (0, 0, 220) if at_limit else (255, 255, 255), 2)
                cv2.imshow("Hand Arm (HAND ARM)", frame)

                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):   # q یا Esc / q or Esc
                    break
    finally:
        cap.release()
        cv2.destroyAllWindows()
        bridge.close()

    print("Stopped. / تمام شد.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
