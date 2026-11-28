"""
alert_subscriber_v2.py
----------------------
Module 4 (Subscriber / Downstream Consumer) - works with detector_v2.py

Same idea as before: this program knows nothing about cameras or AI. It only
listens to MQTT messages and reacts. New in this version:

  * Escalation levels 0-4 with matching colors, messages and (simulated) actions
      L1 early fatigue / distraction  -> visual warning
      L2 drowsy                       -> + audible alarm, cooler cabin air
      L3 persistent / microsleep      -> + ADAS following distance up, hazard lights
      L4 unresponsive                 -> + controlled stop and eCall
  * Fail-safe: shows a SENSOR FAULT if the detector goes offline (MQTT Last Will)
    or stops sending heartbeats, or if the broker connection is lost
  * Handles the new statuses: fatigue_warning, driver_absent, calibrating
  * Shows PERCLOS, blinks/min, yawns, head pose and vehicle speed
  * Event log of every state change
  * Works with paho-mqtt 1.x and 2.x

Run detector_v2.py in one terminal and this file in a second terminal.
Optional: simulate vehicle speed from a third terminal, e.g.
  mosquitto_pub -t sdv/vehicle/speed -m 90
"""

import json
import threading
import time
import tkinter as tk

import paho.mqtt.client as mqtt

MQTT_BROKER = "localhost"
MQTT_PORT = 1883
MQTT_TOPIC = "sdv/driver_status"
MQTT_HEARTBEAT_TOPIC = "sdv/driver_status/heartbeat"
MQTT_HEALTH_TOPIC = "sdv/driver_status/health"

HEARTBEAT_TIMEOUT = 6.0     # seconds without a heartbeat = sensor fault
REFRESH_MS = 300

# Shared state written by the MQTT thread, read by the UI loop
_lock = threading.Lock()
_state = {
    "broker_connected": False,
    "health": None,            # "online" / "offline" / None (unknown)
    "status": None,            # last full payload from MQTT_TOPIC
    "heartbeat": None,         # last heartbeat payload
    "heartbeat_at": None,      # time.monotonic() when it arrived
}

LEVEL_STYLE = {            # level: (background, foreground)
    0: ("#2e8b57", "white"),
    1: ("#e6b800", "black"),
    2: ("#ff8c00", "black"),
    3: ("#d62828", "white"),
    4: ("#7a0000", "white"),
}
GREY = ("#555555", "white")
FAULT = ("#6a1b9a", "white")

ACTIONS_BY_LEVEL = {
    1: ["Visual warning on dashboard"],
    2: ["Audible alarm", "Cooler cabin air (simulated)"],
    3: ["Increase ADAS following distance (simulated)",
        "Hazard lights ON (simulated)"],
    4: ["Controlled stop (simulated)",
        "eCall to emergency services (simulated)"],
}
BEEP_INTERVAL = {2: 2.0, 3: 1.0, 4: 0.5}


# ---------------------------------------------------------------------------
# Pure display logic (no GUI, no MQTT) - easy to test
# ---------------------------------------------------------------------------
def snapshot():
    with _lock:
        return dict(_state)


def _headline(status, level):
    if status == "driver_absent":
        return "DRIVER ABSENT / CAMERA BLOCKED"
    if level >= 4:
        return "DRIVER UNRESPONSIVE!"
    if level == 3:
        return "DANGER! WAKE UP / SLOW DOWN"
    if status == "drowsy":
        return "DROWSY! TAKE A BREAK"
    if status == "distracted":
        return "EYES ON THE ROAD!"
    if status == "fatigue_warning":
        return "EARLY FATIGUE - CONSIDER A BREAK"
    return "ALERT / OK"


def _actions(level):
    out = []
    for lv in range(1, level + 1):
        out.extend(ACTIONS_BY_LEVEL.get(lv, []))
    return out


def _fmt(v, spec):
    return "--" if v is None else format(v, spec)


def evaluate(snap, now):
    """Turn the shared state into what the dashboard should show."""
    def result(text, style, sub="", level=0, flash=False, actions=None, fault=False):
        return {"text": text, "bg": style[0], "fg": style[1], "sub": sub,
                "level": level, "flash": flash, "actions": actions or [],
                "fault": fault}

    # ---- fail-safe checks come first ----
    if not snap["broker_connected"]:
        return result("NO CONNECTION TO VEHICLE BUS", GREY,
                      f"Trying to reach {MQTT_BROKER}:{MQTT_PORT} ...", fault=True)
    if snap["health"] == "offline":
        return result("SENSOR FAULT: DRIVER MONITOR OFFLINE", FAULT,
                      "Detector reported offline (or crashed). Driver is NOT being monitored.",
                      fault=True)
    hb, hb_at = snap["heartbeat"], snap["heartbeat_at"]
    if hb_at is not None and now - hb_at > HEARTBEAT_TIMEOUT:
        return result("SENSOR FAULT: NO HEARTBEAT", FAULT,
                      f"No heartbeat for {now - hb_at:.0f}s. Driver is NOT being monitored.",
                      fault=True)
    if hb is None:
        return result("WAITING FOR DETECTOR ...", GREY, "No heartbeat received yet.")

    # ---- heartbeat is the live truth; full payload adds the details ----
    hb_status = hb.get("driver_status", "alert")
    hb_level = int(hb.get("level", 0))
    if hb_status == "calibrating":
        return result("CALIBRATING ...", GREY,
                      "Driver: look at the road with eyes open.")
    if hb_status == "no_face":
        return result("FACE NOT FOUND", LEVEL_STYLE[0], "Searching for driver's face ...")

    full = snap["status"]
    if full and full.get("driver_status") == hb_status and int(full.get("level", 0)) == hb_level:
        data = full
    else:
        data = {"driver_status": hb_status, "level": hb_level}

    status = data["driver_status"]
    level = max(0, min(4, int(data.get("level", 0))))
    text = _headline(status, level)

    lines = []
    if data.get("reason"):
        lines.append(f"Reason: {data['reason']}")
    if data.get("suppressed"):
        lines.append("Vehicle stationary - alerts suppressed")
    if "ear" in data:
        lines.append(f"EAR {_fmt(data.get('ear'), '.2f')}  MAR {_fmt(data.get('mar'), '.2f')}  "
                     f"PERCLOS {_fmt(None if data.get('perclos') is None else data['perclos'] * 100, '.0f')}%")
        lines.append(f"Blinks/min {_fmt(data.get('blinks_per_min'), '.0f')}  "
                     f"Yawns(5min) {data.get('yawns_5min', '--')}  "
                     f"Pitch/Yaw/Roll {_fmt(data.get('pitch'), '.0f')}/"
                     f"{_fmt(data.get('yaw'), '.0f')}/{_fmt(data.get('roll'), '.0f')}")
        spd = data.get("speed_kmh")
        lines.append("Speed: " + ("unknown" if spd is None else f"{spd:.0f} km/h"))
    return result(text, LEVEL_STYLE[level], "\n".join(lines), level=level,
                  flash=level >= 3, actions=_actions(level))


# ---------------------------------------------------------------------------
# MQTT
# ---------------------------------------------------------------------------
def on_connect(client, userdata, flags, rc, *extra):
    if rc == 0:
        print(f"[Subscriber] Connected. Listening on '{MQTT_TOPIC}'")
        client.subscribe([(MQTT_TOPIC, 1), (MQTT_HEARTBEAT_TOPIC, 0), (MQTT_HEALTH_TOPIC, 1)])
        with _lock:
            _state["broker_connected"] = True
    else:
        print(f"[Subscriber] Connection failed with code {rc}")


def on_disconnect(client, userdata, *args):
    print("[Subscriber] Disconnected from broker (will keep retrying).")
    with _lock:
        _state["broker_connected"] = False


def on_message(client, userdata, msg):
    try:
        text = msg.payload.decode()
        with _lock:
            if msg.topic == MQTT_TOPIC:
                _state["status"] = json.loads(text)
                print(f"[Subscriber] Status: {_state['status']}")
            elif msg.topic == MQTT_HEARTBEAT_TOPIC:
                _state["heartbeat"] = json.loads(text)
                _state["heartbeat_at"] = time.monotonic()
            elif msg.topic == MQTT_HEALTH_TOPIC:
                _state["health"] = text.strip()
                print(f"[Subscriber] Detector health: {_state['health']}")
    except Exception as e:
        print(f"[Subscriber] Bad message on {msg.topic}: {e}")


def make_client():
    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)   # paho-mqtt 2.x
    except AttributeError:
        client = mqtt.Client()                                   # paho-mqtt 1.x
    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message
    return client


# ---------------------------------------------------------------------------
# UI
# ---------------------------------------------------------------------------
def build_ui():
    root = tk.Tk()
    root.title("Dashboard Alert - Subscriber Module v2")
    root.geometry("560x560")

    tk.Label(root, text="Driver Status Dashboard", font=("Arial", 16, "bold")).pack(pady=8)

    status_label = tk.Label(root, text="WAITING FOR DETECTOR ...", font=("Arial", 22, "bold"),
                            fg="white", bg=GREY[0], wraplength=500, height=3)
    status_label.pack(fill="x", padx=20, pady=6)

    level_label = tk.Label(root, text="Level 0", font=("Arial", 12, "bold"))
    level_label.pack()

    detail_label = tk.Label(root, text="", font=("Arial", 10), justify="left")
    detail_label.pack(pady=4)

    tk.Label(root, text="Vehicle response (simulated)", font=("Arial", 10, "bold")).pack()
    actions_label = tk.Label(root, text="-", font=("Arial", 10), justify="left", fg="#8b0000")
    actions_label.pack(pady=2)

    tk.Label(root, text="Event log", font=("Arial", 10, "bold")).pack(pady=(8, 0))
    log_box = tk.Listbox(root, height=7, font=("Consolas", 9))
    log_box.pack(fill="both", expand=True, padx=20, pady=(0, 10))

    ui = {"flash_on": True, "last_key": None, "last_beep": 0.0}

    def beep(level):
        try:
            import winsound
            threading.Thread(target=winsound.Beep, args=(700 + 150 * level, 250),
                             daemon=True).start()
        except ImportError:
            root.bell()

    def refresh():
        now = time.monotonic()
        r = evaluate(snapshot(), now)

        bg = r["bg"]
        if r["flash"]:
            ui["flash_on"] = not ui["flash_on"]
            if not ui["flash_on"]:
                bg = "#222222"
        status_label.config(text=r["text"], bg=bg, fg=r["fg"])
        level_label.config(text="SENSOR FAULT" if r["fault"] else f"Level {r['level']}")
        detail_label.config(text=r["sub"])
        actions_label.config(text="\n".join(r["actions"]) if r["actions"] else "-")

        key = (r["text"], r["level"])
        if key != ui["last_key"]:
            ui["last_key"] = key
            log_box.insert(0, f"{time.strftime('%H:%M:%S')}  L{r['level']}  {r['text']}")
            if log_box.size() > 50:
                log_box.delete(50, tk.END)

        interval = BEEP_INTERVAL.get(r["level"]) if not r["fault"] else None
        if interval and now - ui["last_beep"] >= interval:
            ui["last_beep"] = now
            beep(r["level"])

        root.after(REFRESH_MS, refresh)

    refresh()
    root.mainloop()


def main():
    client = make_client()
    # connect_async + loop_start = automatic retry if the broker isn't up yet
    client.connect_async(MQTT_BROKER, MQTT_PORT, keepalive=10)
    client.loop_start()
    try:
        build_ui()
    finally:
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()
