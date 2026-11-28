# Code Walkthrough (v2 system)

A plain-English explanation of every file. For setup and run commands see `README.md`.

## Big picture

```
                         +--> alert_subscriber_v2.py   (dashboard, simulated vehicle actions)
detector_v2.py --MQTT--> +--> real_actions_subscriber.py (voice, beeps, popup, media pause)
(camera + AI)    broker  +--> adas_hook_subscriber.py  (simulated ADAS reaction)
```

The detector knows nothing about the subscribers, and the subscribers know
nothing about the camera or the AI. They share information **only** through MQTT
messages on the broker. That separation is the "service" idea of a
Software-Defined Vehicle (SDV): independent services reacting to one event, and
new services can be added without touching the detector.

---

## 1. `detector_v2.py`: camera, AI and publisher

### Config section
All tunable numbers live at the top of the file, grouped by topic:

| Group | Examples | Meaning |
|---|---|---|
| MQTT | `MQTT_BROKER`, `MQTT_TOPIC` | Where and on which "channel" messages are sent |
| Calibration | `CALIBRATION_FRAMES = 40` | Frames used to learn the driver's normal open-eye value |
| Eyes | `EAR_THRESHOLD_RATIO = 0.75` | Eyes count as closed below 75 % of the driver's own open-eye EAR |
| Timing | `DROWSY_CONSEC_SECONDS = 1.5`, `MICROSLEEP_SECONDS = 3.0`, `UNRESPONSIVE_SECONDS = 6.0` | How long closed eyes lead to levels 2, 3 and 4 |
| PERCLOS | `PERCLOS_WARN = 0.15`, `PERCLOS_DROWSY = 0.25` | Fraction of the last 60 s with eyes mostly closed |
| Yawn | `MAR_THRESHOLD`, `YAWNS_WARN` | Mouth opening and yawn count within 5 minutes |
| Head / gaze | `PITCH_THRESHOLD`, `YAW_THRESHOLD`, `ROLL_THRESHOLD`, `GAZE_H_THRESHOLD`, `GAZE_V_THRESHOLD` | Limits for head tilt, turning and looking sideways or down |
| Vehicle | `MIN_SPEED_KMH = 5`, `HIGHWAY_SPEED_KMH = 80` | Alerts suppressed when stopped, raised one level at highway speed |

### Measurement functions
- **`eye_aspect_ratio()`**: Eye Aspect Ratio (EAR). It takes 6 landmark points around one eye and computes `(vertical1 + vertical2) / (2 x horizontal)`. An open eye gives a high value (about 0.3) and a closed eye gives a value near 0. This is geometry on points MediaPipe already found, not a trained classifier.
- **`mouth_aspect_ratio()`**: Mouth Aspect Ratio (MAR). The mouth opening divided by its width. A high value for a sustained time means a yawn.
- **`get_head_pose()`**: pitch (up/down), yaw (left/right) and roll (tilt) in degrees, taken from MediaPipe's face transformation matrix.
- **`wrap_deg()`**: avoids false jumps when an angle wraps around (+179 degrees and -179 degrees are only 2 degrees apart).
- **`gaze_offsets()`**: where the iris sits inside the eye. This detects eyes moving sideways or down (for example looking at a phone) even when the head is still. It is measured along the line between the eye corners, so head roll doesn't affect it.

### `VehicleContext` class
Holds the vehicle speed. It listens on the topic `sdv/vehicle/speed`. If no real speed arrives, the `w` and `s` keys set a simulated speed. Speed changes behaviour: below 5 km/h alerts are suppressed (a parked car isn't a danger), and at 80 km/h and above the severity goes up by one level.

### `DriverMonitor` class: the decision logic
- **Calibration:** at the start, the first 40 good frames are averaged to learn this driver's normal open-eye EAR and neutral head pose, so thresholds fit each person. Press `c` to redo it.
- **Smoothing and hysteresis:** a moving average over 5 frames and separate "enter" and "exit" thresholds stop the status from flickering.
- **`update()`** looks at the latest face data and decides a status and level:
  - `drowsy`: eyes closed for 1.5 s (level 2), 3 s (level 3), 6 s (level 4)
  - `fatigue_warning` (level 1 or 2): high PERCLOS, many long blinks, or repeated yawns
  - `distracted`: head off-axis, eyes off the road, or face turned away, for 1.5 s (level 1) or 4 s (level 2)
  - `driver_absent`: no face for 3 s or more, such as a blocked camera
  - `alert`: everything normal
- Every decision carries a **reason** string (for example "head tilted/leaning") so the system can say what is wrong.

### MQTT section
- **`make_mqtt_client()`** works with both paho-mqtt 1.x and 2.x and registers a **Last Will**: if the detector crashes, the broker automatically announces `offline`.
- **`publish_status()`** sends a JSON message on `sdv/driver_status` when the decision changes (QoS 1, retained). It carries status, level, reason, EAR, MAR, PERCLOS, blinks per minute, yawns, head angles, speed and a timestamp.
- **`publish_heartbeat()`** sends a small message every 2 seconds on `sdv/driver_status/heartbeat`, so subscribers know the detector is alive.

### `main()`
Reads the webcam, flips the frame, runs MediaPipe Face Landmarker, builds the face data, calls `monitor.update()`, publishes changes, and draws the overlay. Keys: `q` quit, `c` recalibrate, `w` / `s` simulated speed.

---

## 2. `alert_subscriber_v2.py`: monitoring dashboard

A `tkinter` window (built into Python). It contains no camera or AI code.

- **`on_message()`** stores the latest messages in a shared, lock-protected state.
- **`evaluate()`** turns that state into what to display. It checks **fail-safe conditions first**:
  - no broker connection: "NO CONNECTION TO VEHICLE BUS"
  - detector reported offline (Last Will): "SENSOR FAULT: DRIVER MONITOR OFFLINE"
  - no heartbeat for 6 seconds: "SENSOR FAULT: NO HEARTBEAT"
  - Only after these does it show the driver status. Showing "all OK" when the sensor is dead would be dangerous, so a silent monitor is treated as a fault.
- **`_headline()`** gives the big text, for example "DROWSY! TAKE A BREAK" or "EYES ON THE ROAD!".
- **`ACTIONS_BY_LEVEL`** lists simulated vehicle reactions: level 1 visual warning, level 2 audible alarm and cooler cabin air, level 3 larger following distance and hazard lights, level 4 controlled stop and eCall.
- The window changes colour with the level, flashes at level 3 and above, and beeps faster as the level rises.

---

## 3. `real_actions_subscriber.py`: driver-facing alerts

The dashboard is for monitoring, but a driver cannot watch a screen. This subscriber alerts through channels that work while driving.

- **`voice_message()`** chooses what to say, specific to the problem and firmer at higher levels. For example "Please put the phone down and look at the road" or "Danger! Wake up! Pull over safely".
- **`speak()`** creates the speech as a WAV file with Windows' built-in voice (via PowerShell) and plays it with `winsound`. Files are cached and pre-built at startup so alerts play instantly.
- **`beep_for_level()`**: more and higher beeps at higher levels.
- **`show_notification()`**: an on-screen popup that closes by itself and never stacks.
- **Media control (`pause_media_if_playing()` / `resume_media_if_paused()`)** uses the Windows media session (the `winrt` packages) to check whether something is actually playing. It then sends an explicit pause or play command, never a blind Play/Pause key press. The script resumes only what it paused.
- **`on_message()`** ties it together. Popup, beep and voice fire for any non-alert state with level 1 or higher. Music pauses only for drowsy level 2 and above, or an absent driver (or distracted level 2 if `PAUSE_ON_DISTRACTED = True`). Cooldowns stop it repeating too often. Old retained messages from a previous run are ignored.
- Run `py real_actions_subscriber.py --test-voice` to test sound without the detector.

---

## 4. `adas_hook_subscriber.py`: simulated ADAS

A second independent subscriber. It reacts to every status and level with a simulated ADAS change (for example tighter following distance, or a controlled stop at level 4), and writes each change to `adas_hook_log.txt`. It ignores messages marked `suppressed` (vehicle stationary) and logs only when the status or level changes. Running it next to the dashboard and the real actions shows several independent services reacting to one event.

---

## 5. `train_and_convert_tflite.py` (optional extension)

Trains a small CNN that classifies a cropped eye image as open or closed, then converts and quantizes it with TensorFlow Lite and prints the before and after model sizes. It supports the "edge optimization" objective. The main pipeline does not need it, because the detector uses geometric measurements, not a trained model. You need to download an eye-state dataset yourself (see the comments in the file).

---

## MQTT topics

| Topic | Published by | Content |
|---|---|---|
| `sdv/driver_status` | detector | Full status message (retained, QoS 1) |
| `sdv/driver_status/heartbeat` | detector | Live status every 2 s |
| `sdv/driver_status/health` | detector / broker | `online` / `offline` (Last Will) |
| `sdv/vehicle/speed` | any vehicle service | Speed in km/h (optional input) |
