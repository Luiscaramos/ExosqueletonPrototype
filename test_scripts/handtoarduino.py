"""
Finger curl estimator using the MediaPipe *Tasks* API (HandLandmarker).

Output: curl percentage per finger
    0%   = fully extended
    100% = fully clenched

Install:  pip install mediapipe opencv-python numpy pyserial

Usage:
    python finger_curl_tasks.py                 # normal mode
    python finger_curl_tasks.py --debug         # sliders show the live angle of every joint
    python finger_curl_tasks.py --smoothing 0.3 # set initial smoothing (0-0.95)
    python finger_curl_tasks.py --camera 1      # choose camera index
    python finger_curl_tasks.py --list-ports    # list serial ports and exit
    python finger_curl_tasks.py --port COM3     # send curl values to the Arduino/ESP32
    python finger_curl_tasks.py --port COM3 --hand Left --rate 30 --baud 115200

Serial protocol (PC -> board), one line per update, values are curl % (0-100):
    Thumb,Index,Middle,Ring,Pinky\n      e.g.  "10,85,90,100,95\n"

Keys:  q / ESC = quit
       p       = (debug) print a snapshot of the current joint angles
                 (open hand -> copy as MIN_FLEXION, fist -> copy as MAX_FLEXION)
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

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None  # only needed when --port is used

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

JOINT_NAMES = {
    "Thumb":  ["CMC", "MCP", "IP"],
    "Index":  ["MCP", "PIP", "DIP"],
    "Middle": ["MCP", "PIP", "DIP"],
    "Ring":   ["MCP", "PIP", "DIP"],
    "Pinky":  ["MCP", "PIP", "DIP"],
}

# Max flexion (degrees) for the 3 joints of each finger -> 100% curl.
# Thumb: CMC, MCP, IP  |  Others: MCP, PIP, DIP
DEFAULT_MAX_FLEXION = {
    "Thumb":  [40, 60, 80],
    "Index":  [90, 105, 80],
    "Middle": [90, 105, 80],
    "Ring":   [90, 105, 80],
    "Pinky":  [90, 105, 80],
}

# Min flexion (degrees) = the angle your joint reads when the finger is
# fully extended -> 0% curl. Raise it if an open hand doesn't reach 0%.
DEFAULT_MIN_FLEXION = {
    "Thumb":  [0, 0, 0],
    "Index":  [0, 0, 0],
    "Middle": [0, 0, 0],
    "Ring":   [0, 0, 0],
    "Pinky":  [0, 0, 0],
}

DEFAULT_SMOOTHING = 0.5  # 0 = none, closer to 1 = heavier smoothing

DEBUG_WIN = "Debug - joint angles"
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


def slider_name(finger, j):
    return f"{finger} {JOINT_NAMES[finger][j]}"


def create_debug_window(smoothing):
    """Sliders here are INDICATORS: they display the live angle of each joint
    (0-180 deg) and are overwritten every frame. Only 'Smoothing x100' is an
    adjustable control. Thresholds are edited in the tables at the top."""
    cv2.namedWindow(DEBUG_WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(DEBUG_WIN, 500, 700)
    cv2.createTrackbar("Smoothing x100", DEBUG_WIN,
                       int(round(smoothing * 100)), MAX_SMOOTH_SLIDER, _noop)
    for finger in FINGERS:
        for j in range(3):
            cv2.createTrackbar(slider_name(finger, j), DEBUG_WIN,
                               0, MAX_ANGLE_SLIDER, _noop)


def read_smoothing():
    return cv2.getTrackbarPos("Smoothing x100", DEBUG_WIN) / 100.0


def update_angle_sliders(angles):
    """angles: {finger: [a1, a2, a3]} of the first detected hand, or None
    (no hand -> sliders go to 0)."""
    for finger in FINGERS:
        for j in range(3):
            val = 0 if angles is None else int(round(
                min(max(angles[finger][j], 0), MAX_ANGLE_SLIDER)))
            cv2.setTrackbarPos(slider_name(finger, j), DEBUG_WIN, val)


def print_angle_snapshot(angles):
    if angles is None:
        print("\n# No hand detected - nothing to print.\n")
        return
    print("\n# ---- joint angle snapshot (degrees) ----")
    print("{")
    for finger, vals in angles.items():
        print(f'    "{finger}": [{", ".join(str(int(round(a))) for a in vals)}],')
    print("}\n")


# ------------------------------- serial link -----------------------------
FINGER_ORDER = ["Thumb", "Index", "Middle", "Ring", "Pinky"]


class SerialLink:
    """Sends curl values to the Arduino/ESP32 and collects its feedback line."""

    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0)  # non-blocking reads
        time.sleep(2.0)  # many boards reset when the port is opened
        self.ser.reset_input_buffer()
        self.buf = b""
        self.last_line = ""

    def send(self, curls):
        """curls: {finger: percent}. Sends 'T,I,M,R,P\\n' as integers 0-100."""
        vals = [int(round(min(max(curls[n], 0.0), 100.0))) for n in FINGER_ORDER]
        self.ser.write((",".join(map(str, vals)) + "\n").encode("ascii"))

    def poll(self):
        """Drains incoming bytes (so the buffer never fills) and returns the
        most recent complete line sent by the board."""
        waiting = self.ser.in_waiting
        if waiting:
            self.buf += self.ser.read(waiting)
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                self.last_line = line.decode("ascii", errors="ignore").strip()
            if len(self.buf) > 2048:  # no newline for a long time: discard
                self.buf = b""
        return self.last_line

    def close(self):
        if self.ser.is_open:
            self.ser.close()


# --------------------------------- main ----------------------------------
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--debug", action="store_true",
                        help="sliders display the live angle of every joint")
    parser.add_argument("--smoothing", type=float, default=DEFAULT_SMOOTHING,
                        help="initial smoothing factor (0 - 0.95)")
    parser.add_argument("--camera", type=int, default=0, help="camera index")
    parser.add_argument("--port", type=str, default=None,
                        help="serial port of the Arduino/ESP32 (e.g. COM3, /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="serial baud rate")
    parser.add_argument("--hand", choices=["Left", "Right"], default="Right",
                        help="which hand is sent to the board")
    parser.add_argument("--rate", type=float, default=20.0,
                        help="max serial updates per second")
    parser.add_argument("--list-ports", action="store_true",
                        help="list available serial ports and exit")
    args = parser.parse_args()

    if args.list_ports or args.port:
        if serial is None:
            raise SystemExit("pyserial is not installed:  pip install pyserial")
    if args.list_ports:
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            print("No serial ports found.")
        for p in ports:
            print(f"{p.device}  -  {p.description}")
        return

    link = None
    if args.port:
        try:
            link = SerialLink(args.port, args.baud)
            print(f"Serial connected on {args.port} @ {args.baud} baud, "
                  f"sending the {args.hand} hand.")
        except serial.SerialException as e:
            print(f"Could not open {args.port}: {e}")
            print("Available ports (close the Arduino Serial Monitor if it is open):")
            for p in serial.tools.list_ports.comports():
                print(f"  {p.device}  -  {p.description}")
            raise SystemExit(1)

    ensure_model()

    max_flexion = {k: list(v) for k, v in DEFAULT_MAX_FLEXION.items()}
    min_flexion = {k: list(v) for k, v in DEFAULT_MIN_FLEXION.items()}
    smoothing = float(np.clip(args.smoothing, 0.0, 0.95))
    if args.debug:
        create_debug_window(smoothing)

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
    current_angles = None  # angles of the first detected hand (debug)
    last_send = 0.0
    send_period = 1.0 / max(args.rate, 1.0)

    with vision.HandLandmarker.create_from_options(options) as landmarker:
        while cap.isOpened():
            ok, frame = cap.read()
            if not ok:
                break

            if args.debug:
                smoothing = read_smoothing()

            frame = cv2.flip(frame, 1)
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            ts_ms = int((time.time() - t0) * 1000)
            result = landmarker.detect_for_video(mp_image, ts_ms)

            current_angles = None
            to_send = None  # smoothed curls of the hand selected with --hand

            for i, world_lms in enumerate(result.hand_world_landmarks):
                label = result.handedness[i][0].category_name
                curls, angles = finger_curl_percentages(world_lms, max_flexion,
                                                        min_flexion)
                if current_angles is None:
                    current_angles = angles

                prev = smoothed.get(label)
                if prev:
                    curls = {k: smoothing * prev[k] + (1 - smoothing) * v
                             for k, v in curls.items()}
                smoothed[label] = curls
                if label == args.hand:
                    to_send = curls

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

            if link:
                try:
                    now = time.time()
                    # Only send while the chosen hand is visible; the board
                    # stops its motors by itself if updates stop arriving.
                    if to_send is not None and now - last_send >= send_period:
                        link.send(to_send)
                        last_send = now
                    feedback = link.poll()
                    cv2.putText(frame, f"{args.port}: {feedback}",
                                (10, frame.shape[0] - 45),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 200, 0), 2)
                except serial.SerialException as e:
                    print(f"Serial error: {e}. Serial output disabled.")
                    link.close()
                    link = None

            if args.debug:
                update_angle_sliders(current_angles)
                cv2.putText(frame, f"smoothing={smoothing:.2f}  (p = print angles)",
                            (10, frame.shape[0] - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)

            cv2.imshow("Finger curl %", frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("p") and args.debug:
                print_angle_snapshot(current_angles)

    cap.release()
    cv2.destroyAllWindows()
    if link:
        link.close()


if __name__ == "__main__":
    main()