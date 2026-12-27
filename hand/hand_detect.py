"""تشخیص دست با وب‌کم — فقط تشخیص، بدون حرکت ربات.
Hand detection with webcam — DETECTION ONLY, no robot motion.

مرحله ۱ کنترل با دست: اول مطمئن می‌شویم برنامه دست باز و مشت را
درست و پایدار تشخیص می‌دهد. بعداً (با تأیید) به گیره وصلش می‌کنیم.
Step 1 of hand control: first prove OPEN hand vs FIST detection is
correct and stable. Later (with approval) we connect it to the gripper.

اجرا / Run:
    py -3.11 hand\\hand_detect.py
    py -3.11 hand\\hand_detect.py --camera 1

خروج: کلید q یا Esc / Quit: q or Esc
"""

import argparse
import time

import cv2
import mediapipe as mp

# شماره نقطه‌های نوک انگشت‌ها در مدل MediaPipe
# MediaPipe landmark indices for the fingertips.
FINGERTIPS = [4, 8, 12, 16, 20]          # شست، اشاره، وسط، حلقه، کوچک
# مفصل وسط هر انگشت (برای مقایسه با نوک)
# The middle joint (PIP) of each finger, compared against the tip.
FINGER_JOINTS = [3, 6, 10, 14, 18]


def count_fingers_up(landmarks, handedness_label):
    """چند انگشت بالاست؟ / How many fingers are up?

    منطق ساده: در تصویر، y کوچک‌تر یعنی بالاتر.
    اگر نوک انگشت از مفصل وسطش بالاتر باشد، انگشت باز است.
    شست افقی حرکت می‌کند، پس با فاصله x از مفصلش سنجیده می‌شود.

    Simple logic: in image coordinates, smaller y means higher up.
    A finger is up when its tip is above its middle joint.
    The thumb moves sideways, so it is judged by x distance instead.
    """
    fingers = []

    # چهار انگشت (اشاره تا کوچک) / Four fingers (index to pinky)
    for tip, joint in zip(FINGERTIPS[1:], FINGER_JOINTS[1:]):
        fingers.append(landmarks[tip].y < landmarks[joint].y)

    # شست / Thumb: direction depends on which hand it is.
    # برای دست راست، نوک شست باید از مفصلش به چپ باشد (در تصویر آینه‌ای).
    # For a right hand the thumb tip sits left of its joint in the
    # mirrored selfie view; for a left hand, right of it.
    thumb_tip = landmarks[FINGERTIPS[0]]
    thumb_joint = landmarks[FINGER_JOINTS[0]]
    if handedness_label == "Right":
        thumb_up = thumb_tip.x < thumb_joint.x
    else:
        thumb_up = thumb_tip.x > thumb_joint.x
    fingers.append(thumb_up)

    return sum(fingers)


def classify(fingers_up):
    """تعداد انگشت باز → وضعیت / Fingers up -> state."""
    if fingers_up >= 4:
        return "OPEN"       # دست باز / open hand
    if fingers_up <= 1:
        return "FIST"       # مشت / fist
    return "UNKNOWN"        # نامشخص / unclear


def main():
    parser = argparse.ArgumentParser(description="Hand detection only (no robot).")
    parser.add_argument("--camera", type=int, default=0,
                        help="شماره وب‌کم / webcam index (default 0)")
    args = parser.parse_args()

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        print(f"ERROR: camera {args.camera} did not open.")
        print("وب‌کم باز نشد. شاتر/کلید حریم خصوصی دوربین را چک کن،")
        print("یا با --camera 1 امتحان کن.")
        return 1

    mp_hands = mp.solutions.hands
    mp_draw = mp.solutions.drawing_utils

    last_state = None
    print("Hand detection started. Show OPEN hand, then FIST. q/Esc to quit.")
    print("تشخیص دست شروع شد. دست باز، بعد مشت نشان بده. خروج: q یا Esc")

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
                label = result.multi_handedness[0].classification[0].label
                mp_draw.draw_landmarks(
                    frame, hand_landmarks, mp_hands.HAND_CONNECTIONS)
                fingers_up = count_fingers_up(hand_landmarks.landmark, label)
                state = classify(fingers_up)

            # فقط وقتی وضعیت عوض شد چاپ کن / Print only on change.
            if state != last_state:
                stamp = time.strftime("%H:%M:%S")
                print(f"[{stamp}] {state}  (fingers up: {fingers_up})",
                      flush=True)
                last_state = state

            # متن وضعیت روی تصویر / State text on the video window.
            colour = (0, 200, 0) if state == "OPEN" else (
                (0, 0, 220) if state == "FIST" else (0, 180, 220))
            cv2.putText(frame, f"{state}  fingers:{fingers_up}", (10, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.1, colour, 3)
            cv2.imshow("Hand Detect (no robot)", frame)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):   # q یا Esc / q or Esc
                break

    cap.release()
    cv2.destroyAllWindows()
    print("Stopped. / تمام شد.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
