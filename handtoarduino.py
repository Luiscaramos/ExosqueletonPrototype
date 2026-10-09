"""
Finger curl estimator using the MediaPipe *Tasks* API (HandLandmarker).
Works with new mediapipe versions that no longer have `mp.solutions`.

Output: curl percentage per finger
    0%   = fully extended
    100% = fully clenched

Install:  pip install mediapipe opencv-python numpy
Run:      python finger_curl_tasks.py        (press 'q' or ESC to quit)
"""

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

# Approximate max flexion (degrees) at each of 3 joints per finger.
# Lower these if a clenched finger doesn't reach 100%.
MAX_FLEXION = {
    "Thumb":  (40, 60, 80),
    "Index":  (90, 105, 80),
    "Middle": (90, 105, 80),
    "Ring":   (90, 105, 80),
    "Pinky":  (90, 105, 80),
}

SMOOTHING = 0.5  # 0 = none, closer to 1 = heavier smoothing

# Hand skeleton for drawing (the old drawing_utils is gone too)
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


def finger_curl_percentages(landmarks):
    """landmarks: list of 21 landmarks (world coords). Returns {finger: %}."""
    pts = np.array([[lm.x, lm.y, lm.z] for lm in landmarks], dtype=np.float64)
    out = {}
    for name, idx in FINGERS.items():
        p = [pts[i] for i in idx]
        angles = [bend_angle(p[0], p[1], p[2]),
                  bend_angle(p[1], p[2], p[3]),
                  bend_angle(p[2], p[3], p[4])]
        ratios = [min(a / m, 1.0) for a, m in zip(angles, MAX_FLEXION[name])]
        out[name] = 100.0 * float(np.mean(ratios))
    return out


def draw_hand(frame, landmarks):
    h, w = frame.shape[:2]
    pts = [(int(lm.x * w), int(lm.y * h)) for lm in landmarks]
    for a, b in HAND_CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], (255, 255, 255), 2)
    for p in pts:
        cv2.circle(frame, p, 4, (0, 0, 255), -1)


def main():
    ensure_model()

    options = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=MODEL_PATH),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=2,
        min_hand_detection_confidence=0.6,
        min_hand_presence_confidence=0.6,
        min_tracking_confidence=0.6,
    )

    cap = cv2.VideoCapture(0)
    smoothed = {}
    t0 = time.time()

    with vision.HandLandmarker.create_from_options(options) as landmarker:
        while cap.isOpened():
            ok, frame = cap.read()
            if not ok:
                break

            frame = cv2.flip(frame, 1)  # mirror view
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            ts_ms = int((time.time() - t0) * 1000)
            result = landmarker.detect_for_video(mp_image, ts_ms)

            for i, world_lms in enumerate(result.hand_world_landmarks):
                label = result.handedness[i][0].category_name
                curls = finger_curl_percentages(world_lms)

                prev = smoothed.get(label)
                if prev:
                    curls = {k: SMOOTHING * prev[k] + (1 - SMOOTHING) * v
                             for k, v in curls.items()}
                smoothed[label] = curls

                draw_hand(frame, result.hand_landmarks[i])

                print(label + " | " + "  ".join(
                    f"{k}: {v:5.1f}%" for k, v in curls.items()))

                x0 = 10 if label == "Left" else frame.shape[1] - 230
                cv2.putText(frame, f"{label} hand", (x0, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
                for j, (k, v) in enumerate(curls.items()):
                    cv2.putText(frame, f"{k}: {v:5.1f}%", (x0, 60 + 28 * j),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)

            cv2.imshow("Finger curl %", frame)
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()