"""
Finger curl estimator using the MediaPipe *Tasks* API (HandLandmarker).

Output: curl percentage per finger
    0%   = fully extended
    100% = fully clenched

Install:  pip install mediapipe opencv-python numpy

Usage:
    python finger_curl_tasks.py                 # normal mode
    python finger_curl_tasks.py --debug         # live sliders for max flexion + smoothing
    python finger_curl_tasks.py --smoothing 0.3 # set initial smoothing (0-0.95)
    python finger_curl_tasks.py --camera 1      # choose camera index

Keys:  q / ESC = quit
       p       = (debug) print the current tuned values, ready to paste in code
"""

import argparse
import os
import time
import urllib.request

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision

MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
             "hand_landmarker/float16/1/hand_landmarker.task")
MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "hand_landmarker.task")

# Landmark chains: wrist -> base -> ... -> tip
FINGERS = {
    "Thumb":  [0, 1, 2, 3, 4],
    "Index":  [0, 5, 6, 7, 8],
    "Middle": [0, 9, 10, 11, 12],
    "Ring":   [0, 13, 14, 15, 16],
    "Pinky":  [0, 17, 18, 19, 20],
}

# Default max flexion (degrees) for the 3 joints of each finger.
# Thumb: CMC, MCP, IP  |  Others: MCP, PIP, DIP
DEFAULT_MAX_FLEXION = {
    "Thumb":  [40, 60, 80],
    "Index":  [90, 105, 80],
    "Middle": [90, 105, 80],
    "Ring":   [90, 105, 80],
    "Pinky":  [90, 105, 80],
}

# Default min flexion (degrees) = the angle your joint reads when the finger is
# fully extended. Raise it if an open hand doesn't reach 0%.
DEFAULT_MIN_FLEXION = {
    "Thumb":  [0, 0, 0],
    "Index":  [0, 0, 0],
    "Middle": [0, 0, 0],
    "Ring":   [0, 0, 0],
    "Pinky":  [0, 0, 0],
}

DEFAULT_SMOOTHING = 0.5  # 0 = none, closer to 1 = heavier smoothing

DEBUG_WIN = "Debug sliders"
MAX_ANGLE_SLIDER = 180
MAX_SMOOTH_SLIDER = 95  # -> 0.95

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
]


def ensure_model():
    if not os.path.exists(MODEL_PATH):
        print("Downloading hand_landmarker.task ...")
        urllib.request.urlretrieve(MODEL_URL, MODEL_PATH)
        print("Done.")


def bend_angle(a, b, c):
    """Flexion angle (deg) at joint b: 0 = straight, 90 = right angle."""
    v1, v2 = b - a, c - b
    n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
    if n1 < 1e-9 or n2 < 1e-9:
        return 0.0
    cos = np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0)
    return float(np.degrees(np.arccos(cos)))


def finger_curl_percentages(landmarks, max_flexion, min_flexion=None):
    """Returns (curls, angles): curl % per finger and the 3 raw joint angles.
    Each joint is mapped linearly: min angle -> 0%, max angle -> 100%."""
    if min_flexion is None:
        min_flexion = {k: [0, 0, 0] for k in FINGERS}
    pts = np.array([[lm.x, lm.y, lm.z] for lm in landmarks], dtype=np.float64)
    curls, all_angles = {}, {}
    for name, idx in FINGERS.items():
        p = [pts[i] for i in idx]
        angles = [bend_angle(p[0], p[1], p[2]),
                  bend_angle(p[1], p[2], p[3]),
                  bend_angle(p[2], p[3], p[4])]
        ratios = [float(np.clip((a - lo) / max(hi - lo, 1), 0.0, 1.0))
                  for a, lo, hi in zip(angles, min_flexion[name],
                                       max_flexion[name])]
        curls[name] = 100.0 * float(np.mean(ratios))
        all_angles[name] = angles
    return curls, all_angles


def draw_hand(frame, landmarks):
    h, w = frame.shape[:2]
    pts = [(int(lm.x * w), int(lm.y * h)) for lm in landmarks]
    for a, b in HAND_CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], (255, 255, 255), 2)
    for p in pts:
        cv2.circle(frame, p, 4, (0, 0, 255), -1)


# ----------------------------- debug sliders -----------------------------
def _noop(_):
    pass


MAX_MIN_SLIDER = 90  # min (extended) angle slider range


def create_debug_window(max_flexion, min_flexion, smoothing):
    cv2.namedWindow(DEBUG_WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(DEBUG_WIN, 500, 900)
    cv2.createTrackbar("Smoothing x100", DEBUG_WIN,
                       int(round(smoothing * 100)), MAX_SMOOTH_SLIDER, _noop)
    for name in max_flexion:
        for j in range(3):
            cv2.createTrackbar(f"{name} J{j + 1} min", DEBUG_WIN,
                               int(min_flexion[name][j]), MAX_MIN_SLIDER, _noop)
            cv2.createTrackbar(f"{name} J{j + 1} max", DEBUG_WIN,
                               int(max_flexion[name][j]), MAX_ANGLE_SLIDER, _noop)


def read_debug_window(max_flexion, min_flexion):
    """Reads the sliders, updates both tables in place, returns smoothing."""
    smoothing = cv2.getTrackbarPos("Smoothing x100", DEBUG_WIN) / 100.0
    for name in max_flexion:
        for j in range(3):
            min_flexion[name][j] = cv2.getTrackbarPos(f"{name} J{j + 1} min", DEBUG_WIN)
            pos = cv2.getTrackbarPos(f"{name} J{j + 1} max", DEBUG_WIN)
            # max must stay above min (also avoids division by zero)
            max_flexion[name][j] = max(pos, min_flexion[name][j] + 1)
    return smoothing


def print_tuned_values(max_flexion, min_flexion, smoothing):
    print("\n# ---- tuned values ----")
    print("MIN_FLEXION = {")
    for name, vals in min_flexion.items():
        print(f'    "{name}": {list(vals)},')
    print("}")
    print("MAX_FLEXION = {")
    for name, vals in max_flexion.items():
        print(f'    "{name}": {list(vals)},')
    print("}")
    print(f"SMOOTHING = {smoothing:.2f}\n")


# --------------------------------- main ----------------------------------
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--debug", action="store_true",
                        help="show sliders to tune max flexion and smoothing live")
    parser.add_argument("--smoothing", type=float, default=DEFAULT_SMOOTHING,
                        help="initial smoothing factor (0 - 0.95)")
    parser.add_argument("--camera", type=int, default=0, help="camera index")
    args = parser.parse_args()

    ensure_model()

    max_flexion = {k: list(v) for k, v in DEFAULT_MAX_FLEXION.items()}
    min_flexion = {k: list(v) for k, v in DEFAULT_MIN_FLEXION.items()}
    smoothing = float(np.clip(args.smoothing, 0.0, 0.95))
    if args.debug:
        create_debug_window(max_flexion, min_flexion, smoothing)

    options = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=MODEL_PATH),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=2,
        min_hand_detection_confidence=0.6,
        min_hand_presence_confidence=0.6,
        min_tracking_confidence=0.6,
    )

    cap = cv2.VideoCapture(args.camera)
    smoothed = {}
    t0 = time.time()

    with vision.HandLandmarker.create_from_options(options) as landmarker:
        while cap.isOpened():
            ok, frame = cap.read()
            if not ok:
                break

            if args.debug:
                smoothing = read_debug_window(max_flexion, min_flexion)

            frame = cv2.flip(frame, 1)
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            ts_ms = int((time.time() - t0) * 1000)
            result = landmarker.detect_for_video(mp_image, ts_ms)

            for i, world_lms in enumerate(result.hand_world_landmarks):
                label = result.handedness[i][0].category_name
                curls, angles = finger_curl_percentages(world_lms, max_flexion,
                                                        min_flexion)

                prev = smoothed.get(label)
                if prev:
                    curls = {k: smoothing * prev[k] + (1 - smoothing) * v
                             for k, v in curls.items()}
                smoothed[label] = curls

                draw_hand(frame, result.hand_landmarks[i])

                print(label + " | " + "  ".join(
                    f"{k}: {v:5.1f}%" for k, v in curls.items()))

                x0 = 10 if label == "Left" else frame.shape[1] - 330
                cv2.putText(frame, f"{label} hand", (x0, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
                for j, (k, v) in enumerate(curls.items()):
                    text = f"{k}: {v:5.1f}%"
                    if args.debug:  # also show raw joint angles
                        a = angles[k]
                        text += f"  [{a[0]:3.0f} {a[1]:3.0f} {a[2]:3.0f}]"
                    cv2.putText(frame, text, (x0, 60 + 28 * j),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            if args.debug:
                cv2.putText(frame, f"smoothing={smoothing:.2f}  (p = print values)",
                            (10, frame.shape[0] - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)

            cv2.imshow("Finger curl %", frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("p") and args.debug:
                print_tuned_values(max_flexion, min_flexion, smoothing)

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()