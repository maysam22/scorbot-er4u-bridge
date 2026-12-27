"""کنترل گیره ربات با دست — مرحله ۲: فقط گیره، بازو حرکت نمی‌کند.
Hand control of the robot gripper — step 2: GRIPPER ONLY.

دست باز = گیره باز، مشت = گیره بسته.
Open hand = gripper opens, fist = gripper closes.

ایمنی / Safety:
- وضعیت دست باید ۰.۵ ثانیه ثابت بماند تا فرمان فرستاده شود
  (debounce)، و فرمان فقط هنگام تغییر وضعیت فرستاده می‌شود.
  The hand state must stay stable for 0.5s before a command is
  sent, and commands are sent only on transitions.
- UNKNOWN و NO HAND هیچ فرمانی نمی‌فرستند.
  UNKNOWN / NO HAND send nothing.
- بازو حرکت نمی‌کند؛ فقط گیره. دست نزدیک دکمه قرمز (ES) باشد.
  The arm does not move; gripper only. Keep a hand near the ES.

قبل از اجرا / Before running:
- کنترلر روشن (اگر خاموش بود، خاموش/روشنش کن)، Scorbase بسته.
  Controller on (power-cycle if it was off), Scorbase closed.
- probe.exe جدید در C:\\Intelitek\\SCORBASE\\BIN باشد.
  The current probe.exe must be in C:\\Intelitek\\SCORBASE\\BIN.

اجرا / Run (from the scorbot-er4u-api folder on the Desktop):
    py -3.11 hand\\hand_gripper.py
    py -3.11 hand\\hand_gripper.py --camera 1

خروج: کلید q یا Esc (به پل QUIT می‌فرستد و می‌بندد)
Quit: q or Esc (sends QUIT to the bridge and closes)
"""

import argparse
import os
import subprocess
import sys
import threading
import time

import cv2
import mediapipe as mp

# همان منطق تشخیص مرحله ۱ / Same classification as step 1.
# When run as hand\\hand_gripper.py, Python puts the hand folder
# on sys.path, so this import finds hand_detect.py beside us.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hand_detect import classify, count_fingers_up  # noqa: E402

DEFAULT_PROBE = r"C:\Intelitek\SCORBASE\BIN\probe.exe"
STABLE_SECONDS = 0.5     # وضعیت باید این‌قدر ثابت بماند / debounce
READY_TIMEOUT = 30       # ثانیه انتظار برای READY پل / bridge wait


class Bridge:
    """پل بومی (probe.exe bridge) را اجرا و فرمان می‌فرستد.
    Runs the native bridge (probe.exe bridge) and sends commands.

    خروجی پل در یک نخ جدا خوانده و چاپ می‌شود تا لوله پر نشود
    و منتظر READY بمانیم.
    Bridge output is read on a separate thread and printed, so
    the pipe never fills up and we can wait for READY.
    """

    def __init__(self, probe_path, mode="bridge",
                 ready_timeout=READY_TIMEOUT, extra_args=None):
        self.mode = mode
        self.ready_timeout = ready_timeout
        self.ready = threading.Event()
        self.proc = subprocess.Popen(
            [probe_path, mode] + list(extra_args or []),
            cwd=os.path.dirname(probe_path) or None,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,          # خط‌به‌خط / line buffered
        )
        self.reader = threading.Thread(target=self._read_output,
                                       daemon=True)
        self.reader.start()

    def _read_output(self):
        for line in self.proc.stdout:
            line = line.rstrip("\r\n")
            print(f"[bridge] {line}", flush=True)
            if line.strip() == "READY":
                self.ready.set()

    def wait_ready(self, timeout=None):
        if timeout is None:
            timeout = self.ready_timeout
        """منتظر READY بمان؛ اگر پل زودتر بست، False.
        Wait for READY; False if the bridge exits first."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.ready.wait(0.2):
                return True
            if self.proc.poll() is not None:
                return False
        return False

    def send(self, command):
        """یک فرمان بفرست / Send one command (OPEN/CLOSE/QUIT)."""
        if self.proc.poll() is not None:
            print(f"ERROR: bridge already exited, cannot send {command}.")
            return False
        try:
            self.proc.stdin.write(command + "\n")
            self.proc.stdin.flush()
        except (BrokenPipeError, OSError) as exc:
            print(f"ERROR: sending {command} failed: {exc}")
            return False
        stamp = time.strftime("%H:%M:%S")
        print(f"[{stamp}] SENT {command}", flush=True)
        return True

    def close(self):
        """QUIT بفرست و تمیز ببند / Send QUIT and close cleanly."""
        if self.proc.poll() is None:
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
        print("Bridge closed. / پل بسته شد.")


def main():
    parser = argparse.ArgumentParser(
        description="Hand control of the gripper only (no arm motion).")
    parser.add_argument("--camera", type=int, default=0,
                        help="شماره وب‌کم / webcam index (default 0)")
    parser.add_argument("--probe", default=DEFAULT_PROBE,
                        help="مسیر probe.exe / path to probe.exe "
                             f"(default {DEFAULT_PROBE})")
    args = parser.parse_args()

    if not os.path.isfile(args.probe):
        print(f"ERROR: probe.exe not found: {args.probe}")
        print("probe.exe جدید را در پوشه BIN کپی کن.")
        return 1

    print("GRIPPER ONLY — the arm will not move.")
    print("فقط گیره — بازو حرکت نمی‌کند. منطقه خالی، دست نزدیک ES.")
    print(f"Starting bridge: {args.probe} bridge")
    bridge = Bridge(args.probe)
    if not bridge.wait_ready():
        print("ERROR: bridge did not print READY "
              f"within {READY_TIMEOUT}s.")
        print("کنترلر روشن است؟ Scorbase بسته است؟ خروجی [bridge] "
              "بالا را ببین.")
        bridge.close()
        return 1
    print("Bridge READY. Opening camera...")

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
    last_sent = None         # آخرین فرمان فرستاده‌شده / last sent
    print("Show OPEN hand (gripper opens), then FIST (gripper "
          "closes). q/Esc to quit.")
    print("دست باز = گیره باز، مشت = گیره بسته. خروج: q یا Esc")

    try:
        with mp_hands.Hands(
            max_num_hands=1,
            min_detection_confidence=0.6,
            min_tracking_confidence=0.6,
        ) as hands:
            while True:
                ok, frame = cap.read()
                if not ok:
                    print("ERROR: no frame from camera.")
                    break

                # تصویر آینه‌ای، مثل سلفی / Mirror view, like a selfie.
                frame = cv2.flip(frame, 1)
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                result = hands.process(rgb)

                state = "NO HAND"
                fingers_up = 0
                if result.multi_hand_landmarks:
                    hand_landmarks = result.multi_hand_landmarks[0]
                    label = result.multi_handedness[0] \
                        .classification[0].label
                    mp_draw.draw_landmarks(
                        frame, hand_landmarks, mp_hands.HAND_CONNECTIONS)
                    fingers_up = count_fingers_up(
                        hand_landmarks.landmark, label)
                    state = classify(fingers_up)

                if state != last_state:
                    stamp = time.strftime("%H:%M:%S")
                    print(f"[{stamp}] {state}  "
                          f"(fingers up: {fingers_up})", flush=True)
                    last_state = state

                # debounce: فقط OPEN/FIST پایدار فرمان می‌فرستد،
                # آن هم فقط هنگام تغییر نسبت به فرمان قبلی.
                # Debounce: only a stable OPEN/FIST sends, and
                # only when it differs from the last command sent.
                now = time.time()
                if state in ("OPEN", "FIST"):
                    if state != candidate:
                        candidate = state
                        candidate_since = now
                    elif (now - candidate_since >= STABLE_SECONDS
                          and last_sent != state):
                        command = "OPEN" if state == "OPEN" else "CLOSE"
                        if bridge.send(command):
                            last_sent = state
                else:
                    # UNKNOWN / NO HAND: تایمر را صفر کن، فرمان نده.
                    candidate = None

                colour = (0, 200, 0) if state == "OPEN" else (
                    (0, 0, 220) if state == "FIST" else (0, 180, 220))
                cv2.putText(frame, "GRIPPER ONLY", (10, 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.1,
                            (0, 180, 220), 3)
                cv2.putText(
                    frame,
                    f"{state}  fingers:{fingers_up}  "
                    f"sent:{last_sent or '-'}",
                    (10, 85), cv2.FONT_HERSHEY_SIMPLEX, 1.0, colour, 3)
                cv2.imshow("Hand Gripper (GRIPPER ONLY)", frame)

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
