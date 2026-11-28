"""
adas_hook_subscriber.py
------------------------
Module 5 (Second Subscriber - Simulated ADAS Hook)

A second, completely independent subscriber. It proves the driver-status
message is useful to MORE THAN ONE vehicle service at once: the dashboard and
the real-actions subscriber react to the same message, and so does this ADAS
hook. It imports no code from the other files; they only share MQTT messages.

In a real car this would adjust adaptive cruise control, following distance and
lane-keeping. Here the reaction is simulated with a print + a log file.

Works with paho-mqtt 1.x and 2.x.
Run alongside detector_v2.py and the other subscribers.
"""

import json
import time
import paho.mqtt.client as mqtt

MQTT_BROKER = "localhost"
MQTT_PORT = 1883
MQTT_TOPIC = "sdv/driver_status"
LOG_FILE = "adas_hook_log.txt"
MAX_STALE_SECONDS = 15   # ignore old retained messages from a previous run

# What the ADAS would do at each level (simulated)
ADAS_BY_LEVEL = {
    1: "Early warning: increase lane-keep assist sensitivity.",
    2: "Drowsy/distracted: tighten adaptive cruise following-distance tolerance, "
       "raise lane-keep assist sensitivity.",
    3: "Danger: increase following distance, prepare hazard lights, "
       "limit acceleration.",
    4: "Driver unresponsive: begin controlled deceleration and stop in lane "
       "(simulated).",
}

_last = {"key": None}


def log_action(message):
    line = f"[{time.strftime('%Y-%m-%d %H:%M:%S')}] {message}"
    print(line)
    with open(LOG_FILE, "a", encoding="utf-8") as f:
        f.write(line + "\n")


def on_connect(client, userdata, flags, rc, *extra):
    failed = getattr(rc, "is_failure", None)
    failed = failed if failed is not None else (rc != 0)
    if not failed:
        print(f"[ADAS Hook] Connected. Listening on '{MQTT_TOPIC}'")
        client.subscribe(MQTT_TOPIC, qos=1)
    else:
        print(f"[ADAS Hook] Connection failed: {rc}")


def on_message(client, userdata, msg):
    try:
        data = json.loads(msg.payload.decode())
        status = data.get("driver_status")
        level = int(data.get("level", 0))
        ts = data.get("timestamp")
        if msg.retain and ts and time.time() - float(ts) > MAX_STALE_SECONDS:
            return   # stale retained message
        if data.get("suppressed"):
            return   # vehicle stationary: nothing to adjust

        key = (status, level)
        if key == _last["key"]:
            return   # log only changes
        _last["key"] = key

        if status == "alert" or level == 0:
            log_action("ALERT -> Simulated action: ADAS settings restored to normal.")
        else:
            action = ADAS_BY_LEVEL.get(min(level, 4), ADAS_BY_LEVEL[2])
            log_action(f"{status.upper()} L{level} ({data.get('reason', '')}) "
                       f"-> Simulated action: {action}")
    except Exception as e:
        print(f"[ADAS Hook] Bad message: {e}")


def make_client():
    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)   # paho-mqtt 2.x
    except AttributeError:
        client = mqtt.Client()                                   # paho-mqtt 1.x
    client.on_connect = on_connect
    client.on_message = on_message
    return client


def main():
    client = make_client()
    try:
        client.connect(MQTT_BROKER, MQTT_PORT, keepalive=60)
    except Exception as e:
        print(f"[ADAS Hook] Could not connect to broker ({e}). Is Mosquitto running?")
        return
    client.loop_forever()


if __name__ == "__main__":
    main()
