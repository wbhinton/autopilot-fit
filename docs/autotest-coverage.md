# What ArduPilot's autotest already covers

Answers Q3 of the [requirements](requirements.md). Read from the source on 29 Dec 2026 at ArduPilot `7a25fcb`: `Tools/autotest/arduplane.py`, with searches of `quadplane.py`, `arducopter.py` and `vehicle_test_suite.py`. Nothing was run. "None found" means a search for the simulation parameter and the test names, so check again before proposing a test.

| Our fault | Plane test in autotest | What it judges | Left open |
| --- | --- | --- | --- |
| GPS loss (TC-201) | `Deadreckoning`, `DeadreckoningNoAirSpeed` | 20 s orbit without GPS, RTL to within 100-200 m of home, estimate within 150 m (300 m without airspeed) of truth, GPS not taken back too early; then jamming | Little. Bank and altitude limits during the loss |
| RC link loss (TC-101) | `ThrottleFailsafe`, `GlideFailsafeThrottle`, `NoShortFailsafe` (GCS link) | Mode sequence CIRCLE then RTL, receiver health flags, recovery messages. The RTL part is not preceded by a takeoff | The flight home after RC loss, time to failsafe, outages near the time limits, a flapping link |
| Pitot | `PitotBlockage`, `EKF3AirspeedAffinity` and others | Sensor rejected and taken back | Little |
| Gyro, accelerometer, barometer, compass, GPS velocity | `EKFlaneswitch` | The estimator changes to the healthy sensor | Slow drift, and an error common to all sensors |
| Battery | `JumpBestLandSequence` | Lands by the short way after a low battery | Not a priority |
| GPS position jump | None found for fixed wing. Copter has `GPSGlitchLoiter`, `GPSGlitchAuto` | - | **All of it** |
| Too few satellites | None found in `arduplane.py` | - | All of it |
| Jammed control surface | None found | - | **All of it**, if the simulator can do it: not checked |

## What this means

- Autotest is broad, it already checks against simulator truth in places, and it runs on GitHub for each change. Repeating TC-101 and TC-201 as planned would add little.
- Most of its tests ask "did the right thing happen?". Few ask "did the aircraft stay inside limits all the way through?". That second question, with traceability and the same grader on two autopilots, is where this project differs.
- Best first contribution upstream: **a GPS position jump for Plane**, modelled on the Copter tests. `SIM_GPS1_GLTCH_X` and `_Y` already exist, and INAV-FIT found a bank overshoot when a drifting GPS position snapped back to the true one (its TC-203), which is a jump too. It is now this project's first graded fault (TC-202, D-007).
- Second: RC loss in cruise, followed until the aircraft is home, with short and repeated outages.
