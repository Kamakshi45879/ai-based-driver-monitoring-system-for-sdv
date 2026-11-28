"""
detector_v2.py
--------------
Module 1 (Sensing) + Module 2 (AI Inference) + Module 3 (Event Publisher)

Upgrades over detector.py
  * Per-driver calibration (open-eye EAR baseline + neutral head pose), averaged
    over many frames instead of a single frame
  * PERCLOS (percentage of eye closure over a 60 s window)
  * Blink tracking (blink rate, long blinks) and yawn counting
  * Smoothing (moving average) and hysteresis (no status flicker)
  * "driver_absent" status when the face disappears / camera is blocked
  * Vehicle context: subscribes to sdv/vehicle/speed, suppresses alerts when
    stationary and raises severity at highway speed
  * Escalation levels 0-4 (0 normal ... 4 unresponsive) for the alert subscriber
  * MQTT: QoS 1 + retained status, heartbeat, Last Will ("offline"), schema version
  * Works with both paho-mqtt 1.x and 2.x
  * Better distraction detection: wrap-safe head-pose angles, up/down pitch, lower
    thresholds, repeated glances counted over a 6 s window, a missing face counts as
    "turned away", and iris gaze (eyes sideways / eyes down toward a phone)

Keys in the video window:
  q = quit      c = recalibrate
  w / s = raise / lower SIMULATED vehicle speed by 10 km/h
          (only used when no real speed message arrives on the speed topic)

SETUP: place "face_landmarker.task" next to this file:
  https://storage.googleapis.com/mediapipe-models/face_landmarker/face_landmarker/float16/latest/face_landmarker.task
"""

import cv2
import os
import sys
import time
import json
import math
import statistics
from collections import deque

import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision
import paho.mqtt.client as mqtt

# ---------------------------------------------------------------------------
# CONFIG
# ---------------------------------------------------------------------------
SCHEMA_VERSION = 2

MQTT_BROKER = "localhost"        # or "test.mosquitto.org"
MQTT_PORT = 1883
MQTT_TOPIC = "sdv/driver_status"                 # retained, QoS 1
MQTT_HEARTBEAT_TOPIC = "sdv/driver_status/heartbeat"
MQTT_HEALTH_TOPIC = "sdv/driver_status/health"   # retained: "online" / "offline" (Last Will)
MQTT_SPEED_TOPIC = "sdv/vehicle/speed"           # payload: {"speed_kmh": 62} or just 62
HEARTBEAT_SECONDS = 2.0

# --- Calibration ---
CALIBRATION_FRAMES = 40          # good frames averaged to learn the driver's normal
EAR_THRESHOLD_FALLBACK = 0.21    # used until calibration finishes
EAR_THRESHOLD_RATIO = 0.75       # closed threshold = 75 % of the driver's open-eye EAR
EAR_THRESHOLD_MIN, EAR_THRESHOLD_MAX = 0.15, 0.26
EAR_EXIT_FACTOR = 1.10           # hysteresis: eyes count as open again above thr * 1.10

# --- Smoothing ---
SMOOTH_FRAMES = 5                # moving-average window for EAR / MAR

# --- Eyes / drowsiness ---
DROWSY_CONSEC_SECONDS = 1.5      # eyes closed this long  -> level 2
MICROSLEEP_SECONDS = 3.0         # eyes closed this long  -> level 3
UNRESPONSIVE_SECONDS = 6.0       # eyes closed this long  -> level 4

PERCLOS_WINDOW_SECONDS = 60.0
PERCLOS_MIN_SECONDS = 10.0       # don't trust PERCLOS before this much data
PERCLOS_CLOSED_RATIO = 0.50      # frame counts as "closed" if EAR < 50 % of baseline
PERCLOS_WARN = 0.15              # level 1
PERCLOS_DROWSY = 0.25            # level 2

BLINK_MIN_SECONDS = 0.05
BLINK_MAX_SECONDS = 1.0
LONG_BLINK_SECONDS = 0.60        # raised from 0.40 - less sensitive to natural
                                  # eye-narrowing during yawns/talking/expressions
LONG_BLINKS_WARN = 5             # raised from 3 - needs more repeats before warning

# --- Yawning ---
MAR_THRESHOLD = 0.6
MAR_EXIT_FACTOR = 0.85
YAWN_CONSEC_SECONDS = 1.2        # mouth open this long = one yawn
YAWN_WINDOW_SECONDS = 300.0
YAWNS_WARN = 3                   # yawns within the window -> level 2

# --- Head pose / gaze / distraction ---
PITCH_THRESHOLD = 12.0           # degrees from neutral, up OR down (sign differs per setup)
YAW_THRESHOLD = 15.0
ROLL_THRESHOLD = 20.0
GAZE_H_THRESHOLD = 0.12          # iris sideways offset (fraction of eye width)
GAZE_V_THRESHOLD = 0.08          # iris downward offset (e.g. glancing at a phone)
DISTRACTED_CONSEC_SECONDS = 1.5  # continuous off-road -> level 1
DISTRACTED_LONG_SECONDS = 4.0    # continuous off-road -> level 2
DISTRACT_WINDOW_SECONDS = 6.0    # also count repeated glances away inside this window
DISTRACT_WINDOW_L1 = 2.5         # this much off-road time inside the window -> level 1
DISTRACT_WINDOW_L2 = 4.5         # -> level 2
FACE_LOST_DISTRACTED_SECONDS = 1.5  # face not visible this long = probably turned away

# --- Driver absent ---
NO_FACE_SECONDS = 3.0

# --- Vehicle context ---
MIN_SPEED_KMH = 5.0              # below this, alerts are suppressed
HIGHWAY_SPEED_KMH = 80.0         # at/above this, severity goes up by one level
SPEED_STALE_SECONDS = 5.0        # ignore MQTT speed older than this
SIM_SPEED_STEP = 10.0

MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "face_landmarker.task")

LEFT_EYE = [362, 385, 387, 263, 373, 380]
RIGHT_EYE = [33, 160, 158, 133, 153, 144]
MOUTH = [61, 291, 13, 14]  # left corner, right corner, upper inner lip, lower inner lip
IRIS_RIGHT, IRIS_LEFT = 468, 473        # iris centres (FaceLandmarker returns 478 points)
EYE_CORNERS_RIGHT = (33, 133)
EYE_CORNERS_LEFT = (263, 362)

STATUS_PRIORITY = {"drowsy": 3, "driver_absent": 3, "fatigue_warning": 2, "distracted": 1}


# ---------------------------------------------------------------------------
# Feature math
# ---------------------------------------------------------------------------
def euclidean(p1, p2):
    return math.dist(p1, p2)


def eye_aspect_ratio(landmarks, eye_points, w, h):
    coords = [(landmarks[i].x * w, landmarks[i].y * h) for i in eye_points]
    p1, p2, p3, p4, p5, p6 = coords
    horizontal = euclidean(p1, p4)
    if horizontal == 0:
        return 0.3
    return (euclidean(p2, p6) + euclidean(p3, p5)) / (2.0 * horizontal)


def mouth_aspect_ratio(landmarks, w, h):
    pts = [(landmarks[i].x * w, landmarks[i].y * h) for i in MOUTH]
    left_corner, right_corner, top, bottom = pts
    horizontal = euclidean(left_corner, right_corner)
    if horizontal == 0:
        return 0.0
    return euclidean(top, bottom) / horizontal


def get_head_pose(result):
    """(pitch, yaw, roll) in degrees, or (None, None, None)."""
    if not result.facial_transformation_matrixes:
        return None, None, None
    matrix = result.facial_transformation_matrixes[0]
    euler_angles, _, _, _, _, _ = cv2.RQDecomp3x3(matrix[:3, :3])
    pitch, yaw, roll = euler_angles
    return pitch, yaw, roll


def wrap_deg(a):
    """Wrap an angle difference into [-180, 180) so +179 vs -179 is a 2 degree gap."""
    return (a + 180.0) % 360.0 - 180.0


def gaze_offsets(landmarks, w, h):
    """Iris position inside the eye, as a fraction of eye width, measured against the
    line between the two eye corners (so head roll doesn't matter).
      gaze_h > 0: iris toward image-right     gaze_v > 0: iris pointing down
    Returns (None, None) if iris landmarks are not available."""
    if len(landmarks) < 478:
        return None, None
    hs, vs = [], []
    for iris, corners in ((IRIS_RIGHT, EYE_CORNERS_RIGHT), (IRIS_LEFT, EYE_CORNERS_LEFT)):
        (ax, ay), (bx, by) = [(landmarks[i].x * w, landmarks[i].y * h) for i in corners]
        if ax > bx:                              # make the axis point toward image-right
            ax, ay, bx, by = bx, by, ax, ay
        dx, dy = bx - ax, by - ay
        width2 = dx * dx + dy * dy
        if width2 == 0:
            continue
        ox = landmarks[iris].x * w - (ax + bx) / 2
        oy = landmarks[iris].y * h - (ay + by) / 2
        hs.append((ox * dx + oy * dy) / width2)
        vs.append((-ox * dy + oy * dx) / width2)
    if not hs:
        return None, None
    return sum(hs) / len(hs), sum(vs) / len(vs)


# ---------------------------------------------------------------------------
# Vehicle context (simulated SDV signals)
# ---------------------------------------------------------------------------
class VehicleContext:
    def __init__(self):
        self.mqtt_speed = None
        self.mqtt_updated = 0.0
        self.sim_speed = None  # set with the w / s keys

    def on_speed_message(self, raw):
        try:
            try:
                data = json.loads(raw)
            except (ValueError, TypeError):
                data = float(raw)
            if isinstance(data, dict):
                data = data.get("speed_kmh", data.get("speed"))
            self.mqtt_speed = float(data)
            self.mqtt_updated = time.monotonic()
        except (ValueError, TypeError):
            print(f"[VEHICLE] Ignoring unreadable speed message: {raw!r}")

    def bump_sim(self, delta):
        self.sim_speed = max(0.0, (self.sim_speed or 0.0) + delta)

    def current_speed(self):
        """km/h, or None if unknown (unknown = keep monitoring, fail-safe)."""
        if self.mqtt_speed is not None and time.monotonic() - self.mqtt_updated <= SPEED_STALE_SECONDS:
            return self.mqtt_speed
        return self.sim_speed


# ---------------------------------------------------------------------------
# Driver state machine
# ---------------------------------------------------------------------------
class DriverMonitor:
    def __init__(self):
        self.recalibrate()

    # -- (re)start -----------------------------------------------------------
    def recalibrate(self):
        self.calibrating = True
        self.cal_ear = []
        self.cal_pose = []
        self.baseline_ear = None
        self.ear_thr = EAR_THRESHOLD_FALLBACK
        self.pose0 = None  # (pitch, yaw, roll) neutral
        self.gaze0 = None  # (gaze_h, gaze_v) neutral
        self.cal_gaze = []
        self.off_samples = deque()       # (t, dt, off_road_bool) for the glance window
        self.last_t = None
        self.last_off_reason = ""

        self.ear_hist = deque(maxlen=SMOOTH_FRAMES)
        self.mar_hist = deque(maxlen=SMOOTH_FRAMES)

        self.eyes_closed = False
        self.eyes_closed_since = None
        self.mouth_open = False
        self.mouth_open_since = None
        self.off_pose_since = None
        self.no_face_since = None

        self.perclos_samples = deque()   # (t, closed_bool)
        self.blinks = deque()            # (t, duration)
        self.yawns = deque()             # t
        self.metrics = dict(ear=0.0, mar=0.0, perclos=0.0, blinks_per_min=0.0,
                            long_blinks=0, yawns=0, pitch=None, yaw=None, roll=None,
                            dpitch=None, dyaw=None, droll=None,
                            gaze_dh=None, gaze_dv=None, off_time=0.0)

    # -- helpers -------------------------------------------------------------
    @staticmethod
    def _prune(dq, now, window, key=lambda x: x):
        while dq and now - key(dq[0]) > window:
            dq.popleft()

    def _finish_calibration(self):
        self.baseline_ear = statistics.median(self.cal_ear)
        self.ear_thr = min(max(self.baseline_ear * EAR_THRESHOLD_RATIO, EAR_THRESHOLD_MIN),
                           EAR_THRESHOLD_MAX)
        if self.cal_pose:
            ref = self.cal_pose[0]
            n = len(self.cal_pose)
            # average of wrapped differences, so angles near +/-180 don't break the mean
            self.pose0 = tuple(ref[i] + sum(wrap_deg(p[i] - ref[i]) for p in self.cal_pose) / n
                               for i in range(3))
        if self.cal_gaze:
            n = len(self.cal_gaze)
            self.gaze0 = (sum(g[0] for g in self.cal_gaze) / n,
                          sum(g[1] for g in self.cal_gaze) / n)
        self.calibrating = False
        print(f"[CALIBRATION] Done. Open-eye EAR={self.baseline_ear:.3f} -> "
              f"closed threshold={self.ear_thr:.3f}; neutral pose={self.pose0}")

    def _decision(self, status, level, reason, suppressed=False):
        return {"status": status, "level": level, "reason": reason,
                "suppressed": suppressed, "metrics": dict(self.metrics)}

    def _track_off(self, now, off):
        """Accumulate time spent looking away inside a sliding window."""
        dt = 0.0 if self.last_t is None else min(now - self.last_t, 0.2)
        self.last_t = now
        self.off_samples.append((now, dt, off))
        self._prune(self.off_samples, now, DISTRACT_WINDOW_SECONDS, key=lambda s: s[0])
        self.metrics["off_time"] = sum(d for _, d, o in self.off_samples if o)
        return self.metrics["off_time"]

    def _with_context(self, status, level, reason, speed, moving):
        """Apply vehicle context: suppress when stationary, raise severity at highway speed."""
        if not moving:
            return self._decision("alert", 0, f"{reason} (vehicle stationary)", True)
        if speed is not None and speed >= HIGHWAY_SPEED_KMH:
            level = min(4, level + 1)
        return self._decision(status, level, reason)

    # -- main update ---------------------------------------------------------
    def update(self, now, face, speed):
        """face: None or dict(ear, mar, pitch, yaw, roll). Returns a decision dict."""
        moving = speed is None or speed >= MIN_SPEED_KMH   # unknown speed -> assume moving

        # ----- No face: turned away, driver absent or camera blocked -----
        if face is None:
            if self.no_face_since is None:
                self.no_face_since = now
            self.eyes_closed_since = self.mouth_open_since = self.off_pose_since = None
            self.eyes_closed = self.mouth_open = False
            absent_for = now - self.no_face_since
            if not self.calibrating:
                self._track_off(now, True)       # a missing face = eyes off the road
            if absent_for >= NO_FACE_SECONDS:
                if not moving:
                    return self._decision("alert", 0, "driver absent (vehicle stationary)", True)
                level = 3 if absent_for < 10 else 4
                if speed is not None and speed >= HIGHWAY_SPEED_KMH:
                    level = min(4, level + 1)
                return self._decision("driver_absent", level, "no face / camera blocked")
            if absent_for >= FACE_LOST_DISTRACTED_SECONDS and not self.calibrating:
                return self._with_context("distracted", 1, "face not visible (turned away?)",
                                          speed, moving)
            return self._decision("no_face", 0, "")
        self.no_face_since = None

        # ----- Smooth the raw signals -----
        self.ear_hist.append(face["ear"])
        self.mar_hist.append(face["mar"])
        ear = sum(self.ear_hist) / len(self.ear_hist)
        mar = sum(self.mar_hist) / len(self.mar_hist)
        pitch, yaw, roll = face["pitch"], face["yaw"], face["roll"]
        self.metrics.update(ear=ear, mar=mar, pitch=pitch, yaw=yaw, roll=roll)

        # ----- Calibration phase -----
        if self.calibrating:
            if ear > 0.18:                       # only learn from open eyes
                self.cal_ear.append(ear)
                if pitch is not None:
                    self.cal_pose.append((pitch, yaw, roll))
                if face.get("gaze_h") is not None:
                    self.cal_gaze.append((face["gaze_h"], face["gaze_v"]))
            if len(self.cal_ear) >= CALIBRATION_FRAMES:
                self._finish_calibration()
            return self._decision("calibrating", 0,
                                  f"{len(self.cal_ear)}/{CALIBRATION_FRAMES}")

        # ----- Eyes: hysteresis + blink tracking -----
        closed = ear < (self.ear_thr * EAR_EXIT_FACTOR if self.eyes_closed else self.ear_thr)
        if closed and not self.eyes_closed:
            self.eyes_closed_since = now
        elif not closed and self.eyes_closed:
            dur = now - self.eyes_closed_since
            if BLINK_MIN_SECONDS <= dur <= BLINK_MAX_SECONDS:
                self.blinks.append((now, dur))
            self.eyes_closed_since = None
        self.eyes_closed = closed
        closed_for = (now - self.eyes_closed_since) if closed else 0.0

        # ----- PERCLOS -----
        self.perclos_samples.append((now, ear < self.baseline_ear * PERCLOS_CLOSED_RATIO))
        self._prune(self.perclos_samples, now, PERCLOS_WINDOW_SECONDS, key=lambda s: s[0])
        perclos = 0.0
        if now - self.perclos_samples[0][0] >= PERCLOS_MIN_SECONDS:
            perclos = sum(1 for _, c in self.perclos_samples if c) / len(self.perclos_samples)

        # ----- Blink stats -----
        self._prune(self.blinks, now, PERCLOS_WINDOW_SECONDS, key=lambda b: b[0])
        long_blinks = sum(1 for _, d in self.blinks if d >= LONG_BLINK_SECONDS)
        blinks_per_min = float(len(self.blinks))   # window is 60 s

        # ----- Mouth: hysteresis + yawn counting -----
        opened = mar > (MAR_THRESHOLD * MAR_EXIT_FACTOR if self.mouth_open else MAR_THRESHOLD)
        if opened and not self.mouth_open:
            self.mouth_open_since = now
        elif not opened and self.mouth_open:
            if now - self.mouth_open_since >= YAWN_CONSEC_SECONDS:
                self.yawns.append(now)
                print("[YAWN] counted")
            self.mouth_open_since = None
        self.mouth_open = opened
        yawning_now = opened and (now - self.mouth_open_since) >= YAWN_CONSEC_SECONDS
        self._prune(self.yawns, now, YAWN_WINDOW_SECONDS)

        # ----- Head pose + gaze (is the driver looking off the road?) -----
        off_pose, pose_reason = False, ""
        dp = dy = dr = gdh = gdv = None
        if pitch is not None and self.pose0 is not None:
            dp = wrap_deg(pitch - self.pose0[0])
            dy = wrap_deg(yaw - self.pose0[1])
            dr = wrap_deg(roll - self.pose0[2])
            if abs(dy) > YAW_THRESHOLD:
                off_pose, pose_reason = True, "looking sideways"
            elif abs(dp) > PITCH_THRESHOLD:
                off_pose, pose_reason = True, "head down/up (phone?)"
            elif abs(dr) > ROLL_THRESHOLD:
                off_pose, pose_reason = True, "head tilted/leaning"
        if not off_pose and self.gaze0 is not None and face.get("gaze_h") is not None:
            gdh = face["gaze_h"] - self.gaze0[0]
            gdv = face["gaze_v"] - self.gaze0[1]
            if gdv > GAZE_V_THRESHOLD:
                off_pose, pose_reason = True, "eyes looking down (phone?)"
            elif abs(gdh) > GAZE_H_THRESHOLD:
                off_pose, pose_reason = True, "eyes looking sideways"
        if off_pose:
            self.last_off_reason = pose_reason
            if self.off_pose_since is None:
                self.off_pose_since = now
        else:
            self.off_pose_since = None
        off_pose_for = (now - self.off_pose_since) if off_pose else 0.0
        off_time = self._track_off(now, off_pose)

        self.metrics.update(perclos=perclos, blinks_per_min=blinks_per_min,
                            long_blinks=long_blinks, yawns=len(self.yawns),
                            dpitch=dp, dyaw=dy, droll=dr, gaze_dh=gdh, gaze_dv=gdv)

        # ----- Collect candidate findings: (level, status, reason) -----
        found = []
        if closed_for >= UNRESPONSIVE_SECONDS:
            found.append((4, "drowsy", "unresponsive (eyes closed)"))
        elif closed_for >= MICROSLEEP_SECONDS:
            found.append((3, "drowsy", "microsleep"))
        elif closed_for >= DROWSY_CONSEC_SECONDS:
            found.append((2, "drowsy", "eyes closed"))

        if perclos >= PERCLOS_DROWSY:
            found.append((2, "drowsy", f"high PERCLOS {perclos:.0%}"))
        elif perclos >= PERCLOS_WARN:
            found.append((1, "fatigue_warning", f"rising PERCLOS {perclos:.0%}"))

        if len(self.yawns) >= YAWNS_WARN:
            found.append((2, "drowsy", f"repeated yawning ({len(self.yawns)})"))
        elif yawning_now:
            found.append((1, "fatigue_warning", "yawning"))

        if long_blinks >= LONG_BLINKS_WARN:
            found.append((1, "fatigue_warning", "slow blinks"))

        reason_off = pose_reason or self.last_off_reason or "looking away"
        if off_pose_for >= DISTRACTED_LONG_SECONDS or off_time >= DISTRACT_WINDOW_L2:
            found.append((2, "distracted", reason_off))
        elif off_pose_for >= DISTRACTED_CONSEC_SECONDS or off_time >= DISTRACT_WINDOW_L1:
            found.append((1, "distracted", reason_off))

        if not found:
            return self._decision("alert", 0, "")

        level, status, reason = max(found, key=lambda f: (f[0], STATUS_PRIORITY[f[1]]))

        return self._with_context(status, level, reason, speed, moving)


# ---------------------------------------------------------------------------
# MQTT
# ---------------------------------------------------------------------------
def make_mqtt_client(vehicle):
    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)   # paho-mqtt 2.x
    except AttributeError:
        client = mqtt.Client()                                   # paho-mqtt 1.x

    def on_connect(c, userdata, flags, rc, *extra):
        print(f"[MQTT] Connected to {MQTT_BROKER}:{MQTT_PORT}")
        c.subscribe(MQTT_SPEED_TOPIC, qos=0)
        c.publish(MQTT_HEALTH_TOPIC, "online", qos=1, retain=True)

    def on_message(c, userdata, msg):
        if msg.topic == MQTT_SPEED_TOPIC:
            vehicle.on_speed_message(msg.payload.decode("utf-8", errors="ignore"))

    client.on_connect = on_connect
    client.on_message = on_message
    client.will_set(MQTT_HEALTH_TOPIC, "offline", qos=1, retain=True)  # sent if we crash
    try:
        client.connect(MQTT_BROKER, MQTT_PORT, keepalive=10)
        client.loop_start()
    except Exception as e:
        print(f"[MQTT] Could not connect ({e}). OFFLINE mode - detection still prints "
              f"to console but nothing is published.")
        return None
    return client


def publish_status(client, decision, speed):
    m = decision["metrics"]

    def r(v, n=3):
        return None if v is None else round(float(v), n)

    payload = json.dumps({
        "schema_version": SCHEMA_VERSION,
        "driver_status": decision["status"],
        "level": decision["level"],
        "reason": decision["reason"],
        "suppressed": decision["suppressed"],
        "ear": r(m["ear"]), "mar": r(m["mar"]),
        "perclos": r(m["perclos"]),
        "blinks_per_min": r(m["blinks_per_min"], 1),
        "long_blinks": m["long_blinks"],
        "yawns_5min": m["yawns"],
        "pitch": r(m["pitch"], 1), "yaw": r(m["yaw"], 1), "roll": r(m["roll"], 1),
        "speed_kmh": r(speed, 1),
        "timestamp": time.time(),
    })
    if client is not None:
        client.publish(MQTT_TOPIC, payload, qos=1, retain=True)
    print(f"[EVENT] {payload}")


def publish_heartbeat(client, decision, fps):
    if client is None:
        return
    client.publish(MQTT_HEARTBEAT_TOPIC, json.dumps({
        "alive": True,
        "driver_status": decision["status"],
        "level": decision["level"],
        "fps": round(fps, 1),
        "timestamp": time.time(),
    }), qos=0)


# ---------------------------------------------------------------------------
# MediaPipe
# ---------------------------------------------------------------------------
def make_face_landmarker():
    if not os.path.exists(MODEL_PATH):
        print(f"ERROR: Model file not found at '{MODEL_PATH}'.")
        print("Download it from:")
        print("  https://storage.googleapis.com/mediapipe-models/face_landmarker/"
              "face_landmarker/float16/latest/face_landmarker.task")
        print("and save it next to this file as 'face_landmarker.task', then re-run.")
        sys.exit(1)
    options = vision.FaceLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=MODEL_PATH),
        running_mode=vision.RunningMode.VIDEO,
        num_faces=1,
        output_facial_transformation_matrixes=True,
    )
    return vision.FaceLandmarker.create_from_options(options)


# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
LEVEL_COLORS = {0: (0, 200, 0), 1: (0, 220, 255), 2: (0, 165, 255), 3: (0, 0, 255), 4: (0, 0, 200)}


def main():
    landmarker = make_face_landmarker()
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("ERROR: Could not open webcam. Check your camera connection/permissions.")
        return

    vehicle = VehicleContext()
    client = make_mqtt_client(vehicle)
    monitor = DriverMonitor()

    last_key = None            # (status, level) last published
    last_heartbeat = 0.0
    fps = 0.0
    prev_t = time.monotonic()
    start_time = time.time()
    decision = {"status": "calibrating", "level": 0, "reason": "", "suppressed": False,
                "metrics": monitor.metrics}

    print("Starting driver monitoring. Look at the road for a moment to calibrate. "
          "Keys: q quit, c recalibrate, w/s simulated speed +/-10.")

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        frame = cv2.flip(frame, 1)
        h, w = frame.shape[:2]
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        result = landmarker.detect_for_video(mp_image, int((time.time() - start_time) * 1000))

        now = time.monotonic()
        fps = 0.9 * fps + 0.1 * (1.0 / max(now - prev_t, 1e-6)) if fps else 30.0
        prev_t = now
        speed = vehicle.current_speed()

        face = None
        if result.face_landmarks:
            lm = result.face_landmarks[0]
            pitch, yaw, roll = get_head_pose(result)
            g_h, g_v = gaze_offsets(lm, w, h)
            face = {
                "ear": (eye_aspect_ratio(lm, LEFT_EYE, w, h) +
                        eye_aspect_ratio(lm, RIGHT_EYE, w, h)) / 2.0,
                "mar": mouth_aspect_ratio(lm, w, h),
                "pitch": pitch, "yaw": yaw, "roll": roll,
                "gaze_h": g_h, "gaze_v": g_v,
            }
            for idx in LEFT_EYE + RIGHT_EYE + MOUTH:
                cv2.circle(frame, (int(lm[idx].x * w), int(lm[idx].y * h)), 2, (0, 255, 0), -1)

        decision = monitor.update(now, face, speed)
        status, level = decision["status"], decision["level"]

        # Publish only on change of (status, level); heartbeat covers the rest
        if status not in ("no_face", "calibrating") and (status, level) != last_key:
            publish_status(client, decision, speed)
            last_key = (status, level)
        if now - last_heartbeat >= HEARTBEAT_SECONDS:
            publish_heartbeat(client, decision, fps)
            last_heartbeat = now

        # ----- Overlay -----
        m = decision["metrics"]
        color = LEVEL_COLORS.get(level, (0, 200, 0))
        label = status.upper() + (f" ({decision['reason']})" if decision["reason"] else "")
        cv2.putText(frame, f"{label}  L{level}", (20, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.75, color, 2)
        cv2.putText(frame, f"EAR {m['ear']:.2f} (thr {monitor.ear_thr:.2f})  MAR {m['mar']:.2f}  "
                           f"PERCLOS {m['perclos']:.0%}", (20, 65),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1)
        pose_text = (f"P:{m['pitch']:.0f} Y:{m['yaw']:.0f} R:{m['roll']:.0f}"
                     if m["pitch"] is not None else "P:-- Y:-- R:--")
        speed_text = "unknown" if speed is None else f"{speed:.0f} km/h"
        cv2.putText(frame, f"{pose_text}  blinks/min {m['blinks_per_min']:.0f}  "
                           f"yawns {m['yawns']}  speed {speed_text}  fps {fps:.0f}", (20, 92),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        def fmt(v, spec):
            return "--" if v is None else format(v, spec)
        cv2.putText(frame, f"dP {fmt(m['dpitch'], '+.0f')} dY {fmt(m['dyaw'], '+.0f')} "
                           f"dR {fmt(m['droll'], '+.0f')}  gaze dH {fmt(m['gaze_dh'], '+.2f')} "
                           f"dV {fmt(m['gaze_dv'], '+.2f')}  off {m['off_time']:.1f}s", (20, 118),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        if decision["suppressed"]:
            cv2.putText(frame, "Alerts suppressed: vehicle stationary", (20, 144),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        if monitor.calibrating:
            cv2.putText(frame, "CALIBRATING - look at the road, eyes open", (20, h // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
        cv2.putText(frame, "q quit | c recalibrate | w/s sim speed", (20, h - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        cv2.imshow("Driver Monitoring v2", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('c'):
            monitor.recalibrate()
            last_key = None
            print("[CALIBRATION] Restarted.")
        elif key == ord('w'):
            vehicle.bump_sim(SIM_SPEED_STEP)
            print(f"[VEHICLE] simulated speed = {vehicle.sim_speed:.0f} km/h")
        elif key == ord('s'):
            vehicle.bump_sim(-SIM_SPEED_STEP)
            print(f"[VEHICLE] simulated speed = {vehicle.sim_speed:.0f} km/h")

    cap.release()
    cv2.destroyAllWindows()
    if client is not None:
        client.publish(MQTT_HEALTH_TOPIC, "offline", qos=1, retain=True).wait_for_publish(timeout=2)
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()
