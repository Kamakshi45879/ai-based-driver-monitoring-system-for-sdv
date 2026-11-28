# Testing & Experimental Results Template (v2 system)

Fill this in while you test. Keep your own raw notes; the summary at the end is for the report.

## Test setup

| Item | Value |
|---|---|
| Date | |
| Camera (laptop / USB, resolution) | |
| Lighting (daylight / room / dim) | |
| Camera position and distance | |
| Glasses worn? | |
| Python / paho-mqtt version | |
| `EAR_THRESHOLD_RATIO` | |
| `DROWSY_CONSEC_SECONDS` | |
| `DISTRACTED_CONSEC_SECONDS` | |
| Simulated speed during test (press `w` to raise) | |

Note: alerts are suppressed below 5 km/h. Raise the simulated speed with `w` before testing.

## Test 1: Detection accuracy (per scenario)

Use at least 3 trials per scenario, ideally with 2 or more testers.

| # | Tester | Action | Expected status / level | Actual status / level | Pass / Fail |
|---|---|---|---|---|---|
| 1 | | Look straight ahead, normal blinking | alert | | |
| 2 | | Eyes closed 2 s | drowsy, level 2 | | |
| 3 | | Eyes closed 4 s | drowsy, level 3 | | |
| 4 | | Eyes closed 7 s | drowsy, level 4 | | |
| 5 | | Head tilted sideways 2 s | distracted, level 1 | | |
| 6 | | Head tilted sideways 5 s | distracted, level 2 | | |
| 7 | | Looking down at phone 2 s | distracted | | |
| 8 | | Looking sideways (eyes only) 2 s | distracted | | |
| 9 | | Turn away from camera 2 s | distracted | | |
| 10 | | Cover camera / leave seat 4 s | driver_absent | | |
| 11 | | Yawn 3 times within 5 min | fatigue_warning | | |
| 12 | | Speed below 5 km/h, eyes closed 2 s | alert, suppressed | | |

**Accuracy = (number of Pass) / (total trials) x 100% = ________ %**

Compare with the 80-93%+ range from your literature survey.

## Test 2: Latency

Measure from the moment the action starts to the moment the alert is heard or shown.

| # | Action | Dashboard changes (s) | Beep + voice starts (s) | Expected (≈ threshold) |
|---|---|---|---|---|
| 1 | Eyes closed | | | ≈ 1.5 s |
| 2 | Eyes closed | | | ≈ 1.5 s |
| 3 | Head tilted | | | ≈ 1.5 s |
| 4 | Looking down | | | ≈ 1.5 s |

**Average latency = ________ s**

## Test 3: False alarms

| # | Normal activity | Duration | False alerts (count) | Which status |
|---|---|---|---|---|
| 1 | Normal conversation, blinking | 2 min | | |
| 2 | Reading / looking at a mirror briefly | 2 min | | |
| 3 | Glancing at the side mirror | 2 min | | |
| 4 | Different lighting | 2 min | | |

**False-alarm rate = false alerts / total minutes = ________ per minute**

## Test 4: Driver-facing alerts (voice, beep, popup, media)

| # | Condition | Expected | Actual | Pass / Fail |
|---|---|---|---|---|
| 1 | Head tilt, nothing playing | Beep, spoken warning, popup; no media starts | | |
| 2 | Drowsy L2, music playing | Music pauses, spoken warning | | |
| 3 | Return to alert after test 2 | Music resumes | | |
| 4 | Music paused manually, then drowsy, then alert | Music is NOT started | | |
| 5 | Drowsy L3 | More beeps, "Danger" message, repeats every ~5 s | | |
| 6 | Alert not cleared for 30 s | Popup does not stack | | |
| 7 | Voice test (`--test-voice`) | Hear beeps and sentences | | |

## Test 5: Fail-safe and multi-subscriber behaviour

| # | Action | Expected | Actual | Pass / Fail |
|---|---|---|---|---|
| 1 | Close the detector (`q`) | Dashboard shows "SENSOR FAULT: DRIVER MONITOR OFFLINE" | | |
| 2 | Kill the detector (Ctrl+C or close terminal) | Dashboard shows sensor fault (offline or no heartbeat) | | |
| 3 | Stop Mosquitto | Dashboard shows "NO CONNECTION TO VEHICLE BUS" | | |
| 4 | Trigger an alert with all 3 subscribers running | Dashboard, real actions and ADAS hook all react | | |
| 5 | Check `adas_hook_log.txt` | One line per status/level change | | |

## Test 6: Resource usage (optional)

Check in Task Manager while the detector and subscribers run.

| Measure | Value |
|---|---|
| CPU % (detector) | |
| RAM (detector, MB) | |
| Frames per second (shown in the detector window / heartbeat) | |

## Summary paragraph (write after filling in the tables)

_Example: "Our prototype was tested with __ testers over __ trials under __ lighting.
It reached an accuracy of __ %, an average alert latency of __ s, and a false-alarm
rate of __ per minute. Driver-facing alerts (voice, beeps, popup) and safe media
control worked in __ of __ tests. When the detector or broker stopped, the dashboard
reported a sensor fault instead of showing a false 'all OK'. These results are
[comparable to / lower than] the 80-93 % range in our Phase I literature survey,
which is expected because we use lightweight geometric measurements with
per-driver calibration instead of a large trained model."_

## Observations and limitations

- Cases that caused errors (glasses, low light, camera angle):
- Thresholds changed and why:
- Ideas for improvement:
