"""
real_actions_subscriber.py
----------------------------
Module 6 (Subscriber) - works with detector_v2.py

WHY THIS FILE EXISTS:
Your other subscriber (alert_subscriber_v2.py) shows vehicle actions like
"Cooler cabin air" or "Hazard lights ON" as SIMULATED text, because your
laptop can't actually control a car's AC or lights. But your laptop CAN
actually control a few real things - and this file demonstrates that,
making your project stand out with a genuinely working (not simulated)
automated response.

WHAT THIS ACTUALLY DOES (for real, not simulated):
  1. Pauses whatever music/video is playing (Spotify, YouTube, VLC, etc.)
     the moment drowsiness (level >= 2) is detected, by sending the same
     "media play/pause" signal your keyboard's media key sends.
  2. Shows a real Windows desktop notification popup.
  3. Automatically resumes the music when you're alert again (only if THIS
     script was the one that paused it, so it won't mess with you if you
     paused it yourself on purpose).

This only works on Windows (it uses the Windows API directly). If you're
on Mac/Linux, the "what would happen" message still prints to the console
so you can demonstrate the logic without the actual OS action.

Run this as a THIRD subscriber alongside detector_v2.py and
alert_subscriber_v2.py to show multiple real, independent services all
reacting to the same single drowsiness event - this is strong evidence for
your "SDV service" architecture, going beyond simulation into a real action.
"""

import json
import platform
import time
import paho.mqtt.client as mqtt

MQTT_BROKER = "localhost"
MQTT_PORT = 1883
MQTT_TOPIC = "sdv/driver_status"

IS_WINDOWS = platform.system() == "Windows"

# --- What triggers what ---
POPUP_SECONDS = 6              # popup auto-closes after this long
POPUP_COOLDOWN = 8             # don't repeat the same popup within this many seconds
PAUSE_ON_DISTRACTED = False    # True = also pause music when distracted at level 2+
VOICE_ENABLED = True           # speak the alert out loud (driver can't read screens!)
VOICE_COOLDOWN = 10            # repeat spoken alert every N sec while still unsafe (level 1-2)
VOICE_COOLDOWN_URGENT = 5      # ... and every N sec at level 3-4
VOICE_RATE = 1                 # -10 (slow) .. 10 (fast)
BEEP_ENABLED = True
MAX_STALE_SECONDS = 15         # ignore old retained messages from before we started

POPUP_TEXT = {
    "fatigue_warning": ("Fatigue Warning", "Signs of tiredness detected.\nConsider taking a break."),
    "distracted":      ("Eyes on the road!", "You appear distracted.\nPlease focus on driving."),
    "drowsy":          ("Drowsiness Detected!", "You seem drowsy.\nPlease take a break."),
    "driver_absent":   ("Driver Not Detected!", "No driver visible in the camera."),
}

if IS_WINDOWS:
    import ctypes
    VK_MEDIA_PLAY_PAUSE = 0xB3
    KEYEVENTF_EXTENDEDKEY = 0x1
    KEYEVENTF_KEYUP = 0x2

    def send_media_play_pause():
        """Sends the same signal your keyboard's Play/Pause media key sends.
        Whatever app currently has 'media focus' (Spotify, YouTube in your
        browser, VLC, etc.) will toggle between playing and paused."""
        ctypes.windll.user32.keybd_event(VK_MEDIA_PLAY_PAUSE, 0, KEYEVENTF_EXTENDEDKEY, 0)
        ctypes.windll.user32.keybd_event(VK_MEDIA_PLAY_PAUSE, 0,
                                          KEYEVENTF_EXTENDEDKEY | KEYEVENTF_KEYUP, 0)

    # --- Real playback control via Windows media sessions (winrt packages) ---
    # Sends an EXPLICIT pause / play command to the active media session, so it
    # can never accidentally start something that wasn't playing.
    try:
        import asyncio
        from winrt.windows.media.control import (
            GlobalSystemMediaTransportControlsSessionManager as MediaManager,
            GlobalSystemMediaTransportControlsSessionPlaybackStatus as PlaybackStatus,
        )
        HAVE_WINRT = True
    except ImportError as e:
        HAVE_WINRT = False
        print(f"[RealActions] NOTE: winrt media packages missing ({e}). Falling back "
              "to the blind Play/Pause key. Install with:\n"
              "  py -m pip install winrt-runtime winrt-Windows.Media.Control "
              "winrt-Windows.Foundation winrt-Windows.Foundation.Collections")

    async def _pause_if_playing_async():
        mgr = await MediaManager.request_async()
        session = mgr.get_current_session()
        if session is None:
            return "no_session"
        if session.get_playback_info().playback_status != PlaybackStatus.PLAYING:
            return "not_playing"
        ok = await session.try_pause_async()
        return "paused" if ok else "failed"

    async def _play_if_paused_async():
        mgr = await MediaManager.request_async()
        session = mgr.get_current_session()
        if session is None:
            return "no_session"
        status = session.get_playback_info().playback_status
        if status == PlaybackStatus.PLAYING:
            return "already_playing"
        ok = await session.try_play_async()
        return "resumed" if ok else "failed"

    def pause_media_if_playing():
        """Returns 'paused', 'not_playing', 'no_session', 'failed', or
        'unknown' (winrt missing / error - caller decides what to do)."""
        if not HAVE_WINRT:
            return "unknown"
        try:
            return asyncio.run(_pause_if_playing_async())
        except Exception as e:
            print(f"[RealActions] Pause check failed: {e}")
            return "unknown"

    def resume_media_if_paused():
        if not HAVE_WINRT:
            return "unknown"
        try:
            return asyncio.run(_play_if_paused_async())
        except Exception as e:
            print(f"[RealActions] Resume failed: {e}")
            return "unknown"

    import threading
    import subprocess
    import winsound
    import tempfile, os, hashlib
    _CACHE_DIR = os.path.join(tempfile.gettempdir(), "sdv_voice_cache")
    os.makedirs(_CACHE_DIR, exist_ok=True)

    def _wav_for(text):
        """Make (or reuse) a WAV file of the spoken text. PowerShell only
        GENERATES the file; Python's winsound PLAYS it (same path as the beeps)."""
        safe = text.replace("'", "").replace('"', "")
        key = hashlib.md5(f"{safe}|{VOICE_RATE}".encode()).hexdigest()[:12]
        wav = os.path.join(_CACHE_DIR, f"{key}.wav")
        if os.path.exists(wav) and os.path.getsize(wav) > 1000:
            return wav
        ps = ("Add-Type -AssemblyName System.Speech; "
              "$s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
              f"$s.Rate = {int(VOICE_RATE)}; "
              f"$s.SetOutputToWaveFile('{wav}'); $s.Speak('{safe}'); $s.Dispose()")
        r = subprocess.run(
            ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-Command", ps],
            capture_output=True, text=True, timeout=40, creationflags=0x08000000)
        if r.returncode != 0 or not os.path.exists(wav) or os.path.getsize(wav) < 1000:
            raise RuntimeError(f"could not create speech file. PowerShell said: "
                               f"{(r.stderr or r.stdout).strip()[:400] or 'nothing'}")
        return wav

    def _speak_worker(text, wait_for):
        try:
            wav = _wav_for(text)
            if wait_for is not None:
                wait_for.join(timeout=3)   # let the beeps finish first
            # ASYNC: a newer message automatically replaces an older one
            winsound.PlaySound(wav, winsound.SND_FILENAME | winsound.SND_ASYNC)
        except Exception as e:
            print(f"[RealActions] VOICE FAILED: {e}")

    def speak(text, wait_for=None):
        """Speak out loud. Returns the worker thread."""
        if not VOICE_ENABLED or not text:
            return None
        print(f"[RealActions] Speaking: {text}")
        t = threading.Thread(target=_speak_worker, args=(text, wait_for), daemon=True)
        t.start()
        return t

    def prepare_voices(texts):
        """Pre-build speech files at startup so alerts play instantly."""
        def _w():
            for t in texts:
                try:
                    _wav_for(t)
                except Exception as e:
                    print(f"[RealActions] Voice prep failed: {e}")
                    return
        threading.Thread(target=_w, daemon=True).start()

    def beep_for_level(level):
        """Short beeps: higher level = more beeps, higher pitch. Returns thread."""
        if not BEEP_ENABLED:
            return None
        def _b():
            for _ in range(max(1, min(level, 4))):
                winsound.Beep(700 + 150 * level, 200)
        t = threading.Thread(target=_b, daemon=True)
        t.start()
        return t

    _popup_open = threading.Event()

    def show_notification(title, message):
        """Real Windows popup. Auto-closes after POPUP_SECONDS and never stacks:
        if one is still showing, a new one is skipped."""
        if _popup_open.is_set():
            return
        MB_ICONWARNING = 0x30
        MB_SYSTEMMODAL = 0x1000
        MB_SETFOREGROUND = 0x10000
        flags = MB_ICONWARNING | MB_SYSTEMMODAL | MB_SETFOREGROUND

        def _popup():
            _popup_open.set()
            try:
                try:  # undocumented but long-standing: closes itself after timeout
                    ctypes.windll.user32.MessageBoxTimeoutW(
                        0, message, title, flags, 0, int(POPUP_SECONDS * 1000))
                except Exception:
                    ctypes.windll.user32.MessageBoxW(0, message, title, flags)
            finally:
                _popup_open.clear()
        threading.Thread(target=_popup, daemon=True).start()
else:
    def send_media_play_pause():
        print("[REAL ACTION] (Not on Windows - would send media Play/Pause key here)")

    def show_notification(title, message):
        print(f"[REAL ACTION] (Not on Windows - would show popup: {title} - {message})")

    def speak(text, wait_for=None):
        print(f"[REAL ACTION] (Not on Windows - would say aloud: {text})")

    def beep_for_level(level):
        return None

    def prepare_voices(texts):
        pass

    def pause_media_if_playing():
        print("[REAL ACTION] (Not on Windows - would pause media if playing)")
        return "unknown"

    def resume_media_if_paused():
        print("[REAL ACTION] (Not on Windows - would resume media)")
        return "unknown"


# Tracks whether WE paused the music, so we only auto-resume music that we
# ourselves paused - never touch it if the driver paused it manually.
state = {
    "we_paused_music": False,
    "last_status": "alert",
    "last_popup_key": None,
    "last_popup_time": 0.0,
    "last_voice_key": None,
    "last_voice_time": 0.0,
}


def voice_message(status, level, reason):
    """What to SAY out loud. Specific about the problem, firmer as level rises."""
    r = (reason or "").lower()
    if status == "drowsy":
        if level >= 4:
            return "Emergency! You are not responding. Pull over now!"
        if level == 3:
            return "Danger! Wake up! Pull over safely as soon as you can."
        return "Warning. You look drowsy. Please take a break soon."
    if status == "driver_absent":
        return "Driver not detected. Please look at the road."
    if status == "fatigue_warning":
        return "You seem tired. Consider taking a break."
    if status == "distracted":
        if "phone" in r or "down" in r:
            msg = "Please put the phone down and look at the road."
        elif "tilt" in r or "lean" in r:
            msg = "Please sit up straight and look ahead."
        elif "sideways" in r or "away" in r:
            msg = "Please look at the road ahead."
        else:
            msg = "Please keep your eyes on the road."
        return ("Warning. " + msg) if level >= 2 else msg
    return ""


def on_connect(client, userdata, flags, rc, *extra):
    if rc == 0:
        print(f"[RealActions] Connected. Listening on '{MQTT_TOPIC}'")
        client.subscribe(MQTT_TOPIC)
    else:
        print(f"[RealActions] Connection failed with code {rc}")


def on_message(client, userdata, msg):
    try:
        data = json.loads(msg.payload.decode())
    except Exception as e:
        print(f"[RealActions] Bad message: {e}")
        return

    status = data.get("driver_status", "alert")
    level = int(data.get("level", 0))
    reason = data.get("reason", "")

    # Ignore stale retained messages (e.g. from a previous run)
    ts = data.get("timestamp")
    if msg.retain and ts and time.time() - float(ts) > MAX_STALE_SECONDS:
        return

    # ---- 1. Popup for ANY non-alert state (distracted, fatigue, drowsy, absent) ----
    key = (status, level)
    now = time.time()
    announce = False
    if status in POPUP_TEXT and level >= 1:
        changed = key != state["last_popup_key"]
        cooled = now - state["last_popup_time"] >= POPUP_COOLDOWN
        if changed or cooled:
            announce = True
            title, text = POPUP_TEXT[status]
            if reason:
                text += f"\n({reason})"
            print(f"[RealActions] {status.upper()} L{level} ({reason}) -> popup")
            show_notification(title, text)
            state["last_popup_key"] = key
            state["last_popup_time"] = now
    elif status == "alert":
        state["last_popup_key"] = None

    # ---- 2. Media pause (drowsy L2+, driver absent, optionally distracted L2+) ----
    should_pause = (
        (status == "drowsy" and level >= 2)
        or status == "driver_absent"
        or (PAUSE_ON_DISTRACTED and status == "distracted" and level >= 2)
    )
    if should_pause and not state["we_paused_music"]:
        result = pause_media_if_playing()
        if result == "paused":
            print("[RealActions] Media paused.")
            state["we_paused_music"] = True
        elif result in ("not_playing", "no_session"):
            print("[RealActions] Nothing is playing - leaving media alone.")
        elif result == "unknown":
            print("[RealActions] Playback state unknown -> using Play/Pause key.")
            send_media_play_pause()
            state["we_paused_music"] = True
        else:
            print("[RealActions] Pause command failed.")

    # ---- 2b. Spoken + beep alert (AFTER pausing music so it can be heard) ----
    if status in POPUP_TEXT and level >= 1:
        gap = VOICE_COOLDOWN_URGENT if level >= 3 else VOICE_COOLDOWN
        if key != state["last_voice_key"] or now - state["last_voice_time"] >= gap:
            bt = beep_for_level(level)
            speak(voice_message(status, level, reason), wait_for=bt)
            state["last_voice_key"] = key
            state["last_voice_time"] = now
    elif status == "alert":
        state["last_voice_key"] = None

    # ---- 3. Resume when alert again, only if WE paused ----
    if status == "alert" and state["we_paused_music"]:
        result = resume_media_if_paused()
        if result == "unknown":
            send_media_play_pause()
            print("[RealActions] Alert again -> resumed via Play/Pause key.")
        else:
            print(f"[RealActions] Alert again -> resume result: {result}")
        state["we_paused_music"] = False

    state["last_status"] = status


def main():
    import sys
    if "--test-voice" in sys.argv:
        print("Voice test: you should hear two sentences...")
        for line in ("Voice test. Driver monitoring is working.",
                     "Warning. You look drowsy. Please take a break soon."):
            bt = beep_for_level(2)
            t = speak(line, wait_for=bt)
            if t:
                t.join()
            time.sleep(3.5)   # let the sentence finish playing
        print("Voice test finished. If you heard beeps but no voice, copy the "
              "'VOICE FAILED' line above and send it to me.")
        return
    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:
        client = mqtt.Client()
    client.on_connect = on_connect
    client.on_message = on_message

    try:
        client.connect(MQTT_BROKER, MQTT_PORT, keepalive=60)
    except Exception as e:
        print(f"[RealActions] Could not connect to broker ({e}).")
        return

    print("Real Actions subscriber running. Play some music/video now, "
          "then trigger drowsiness in detector_v2.py to see it actually pause.")
    prepare_voices([voice_message(st, lv, rs) for st, lv, rs in [
        ("distracted", 1, "head tilted"), ("distracted", 2, "head tilted"),
        ("distracted", 1, "head down/up (phone?)"), ("distracted", 2, "head down/up (phone?)"),
        ("distracted", 1, "looking sideways"), ("distracted", 2, "looking sideways"),
        ("distracted", 1, ""), ("distracted", 2, ""),
        ("fatigue_warning", 1, ""), ("drowsy", 2, ""), ("drowsy", 3, ""),
        ("drowsy", 4, ""), ("driver_absent", 2, "")]] + ["Driver monitoring active."])
    speak("Driver monitoring active.")
    client.loop_forever()


if __name__ == "__main__":
    main()
