# autopilot-fit: requirements (draft)

Draft as of 1 Jan 2027. Numbers marked (guess) are placeholders until nominal flights replace them.

## Purpose and scope

Fly an unmodified fixed-wing autopilot in simulation, inject scripted faults, grade the response, and trace each result to a requirement. Anyone with a Linux shell should be able to repeat it.

**In scope:** fixed wing; ArduPilot Plane SITL, then PX4 SITL, then INAV SITL (D-032); MAVLink, and MSP for INAV; JSBSim as an optional flight model (D-031); a ROS 2 node for viewing and recording.

**Not in scope:** real flight, flight controller hardware, multicopters, changes to autopilot firmware, ROS 2 in the control or grading path (D-004).

## Architecture

```mermaid
flowchart LR
  C["core: scenario, faults, grading"] <--> A["adapter"]
  A <-->|MAVLink| F["ArduPilot or PX4 SITL"]
  A <-.->|"MSP, planned"| I["INAV SITL"]
  F <-->|"JSON over UDP, optional"| J["physics: JSBSim"]
  I <-.-> J
  C -->|"read-only copy"| R["ROS 2 node"]
  R --> V["RViz or Foxglove, bag files"]
```

The core knows only what an adapter offers: arm, set mode, upload mission, start and stop a fault, read state, read truth.

## Stakeholder needs

| ID | Who | Need |
| --- | --- | --- |
| STK-001 | Developer | Run a whole suite unattended from one command |
| STK-002 | Developer | Inject faults at a scripted time, size and duration |
| STK-003 | Developer | Get a pass or fail for each test, judged against written limits |
| STK-004 | Reviewer | Trace every result to a requirement and back |
| STK-005 | Replicator | Reproduce a run with free software and no special hardware |
| STK-006 | Developer | Use the same scenario and grader on more than one autopilot |
| STK-007 | ROS user | Watch a run live and replay it with ordinary ROS 2 tools |

## System requirements

Verification: T test, D demonstration, I inspection.

| ID | Requirement | From | By | Where |
| --- | --- | --- | --- | --- |
| SYS-LNK-001 | Arm, change mode, upload a mission and read it back over MAVLink | STK-001 | T | TC-001 |
| SYS-LNK-002 | End a run as INVALID when the link is silent for 2 s (guess) on the monotonic host clock | STK-003 | T | TC-000 |
| SYS-LNK-003 | Keep autopilot-specific code inside its adapter; `core/` imports neither MAVLink nor ROS | STK-006 | T | Unit test on imports; TC-000 and TC-202 on both autopilots |
| SYS-LNK-004 | Put truth, the autopilot's view and fault times on one simulation clock, and grade on that clock only (D-014) | STK-003 | T | TC-202 at two simulator speeds |
| SYS-LNK-005 | Fly INAV SITL through an adapter of its own, without changes to `core/` (planned, D-032) | STK-006 | T | TC-000 on INAV |
| SYS-FDM-001 | Fly the same scenarios and grader with JSBSim as the flight model, chosen when starting a run | STK-006 | T | TC-000, TC-201 and TC-202 with `ardupilot-jsbsim` |
| SYS-FDM-002 | Give the same flight for the same commands, and refuse to grade when the flight model stops or cannot fly the wind asked for | STK-003, STK-005 | T | Unit tests; adapter tests |
| SYS-FLT-001 | Start and end a fault at a scripted time after the aircraft is established, within 0.2 s (guess) of simulation time | STK-002 | T | TC-202 |
| SYS-FLT-002 | Inject faults through the simulator's own interfaces, and leave truth untouched | STK-002 | T | TC-202 |
| SYS-SCN-001 | Start every run from the same position, weather and autopilot parameters | STK-005 | T | TC-000 |
| SYS-SCN-003 | Fly in a scripted wind, and measure from truth that it blew as asked | STK-002 | T | TC-001, TC-101, TC-201, TC-202, unit tests |
| SYS-SCN-002 | Run a suite unattended, and go on after a failed run | STK-001 | D | Suite run |
| SYS-GRD-001 | Grade from simulator truth, not from the autopilot's own estimate | STK-003 | T | TC-202 |
| SYS-GRD-002 | Record the autopilot's view (mode, failsafe messages, estimator health) beside truth | STK-003 | T | TC-101, TC-201, TC-202 |
| SYS-GRD-003 | Tell FAIL (the autopilot) from INVALID and ERROR (the rig) | STK-003 | T | Unit tests with known-bad runs |
| SYS-LOG-001 | Store per run: scenario, seed, autopilot version and commit, parameters, our commit, logs, verdict | STK-004, STK-005 | I | Any run folder |
| SYS-TRC-001 | Generate a matrix that flags requirements without a test and tests without a requirement | STK-004 | T | Unit test |
| SYS-CFG-001 | Fly only the pinned simulator and aircraft parameters: refuse a download whose SHA-256 differs | STK-005 | T | Unit test |
| SYS-CI-001 | Run a smoke suite in GitHub Actions on every push that changes more than documents (D-019) | STK-005 | D | Actions run |
| SYS-ROS-001 | Publish truth, autopilot state, faults and verdict as ROS 2 topics, and record them to a bag file | STK-007 | D | TC-202 with ROS on; unit tests of the conversion |
| SYS-ROS-002 | Give the same verdict with the ROS 2 node running, stopped or not installed | STK-003 | T | TC-202 unwatched, with a stuck listener and with none; unit test on imports |

## Test cases

| ID | Flight | Passes when |
| --- | --- | --- |
| TC-000 | Rig check: 60 s of level cruise | No gap in the link over 0.5 s (guess); bank under 10 deg; the autopilot's position agrees with truth within 10 m (guess) |
| TC-001 | Four-waypoint mission with a climb: (a) in calm air, (b) in 8 m/s of wind with gusts (D-026) | Mission read back unchanged (0.1 m); every waypoint passed within 30 m (guess), in order, within 15 m (guess) of its height and by 150 s (guess) after the start; bank within the configured roll limit plus 10 deg, above 30 m and above the configured minimum airspeed |
| TC-101 | RC link lost for good in cruise, flying away from home: (a) the receiver stops sending, (b) it sends its low-throttle preset (D-020); (c) and (d) are the same in 8 m/s of wind with gusts (D-026) | Failsafe reported within the configured RC timeout plus 0.5 s (guess); return home begun within the configured time plus 0.5 s (guess); within 150 m of home, or 220 m (guess) for (c) and (d), by 60 s (guess) after the loss, and from then to 90 s; bank within the configured roll limit plus 10 deg, above 30 m and above the configured minimum airspeed throughout |
| TC-201 | GPS lost for 30 s in a loiter: the receiver has no fix (D-021). (a) Calm air, (b) 8 m/s of wind with gusts, (c) 5 m/s of wind that turns by 90 deg at the loss (D-025) | The estimator stops claiming GPS within 5 s (guess) of the loss and uses it again within 5 s (guess) of the return; never more than 30 m for (a), 40 m for (b) and 245 m for (c) (guesses) from the circle; within 10 m of it for good by 30 s (guess) after the return; bank within the configured roll limit plus 10 deg, above 30 m and above the configured minimum airspeed, to 60 s after the return. INVALID if the receiver kept a fix, or the wind was another than asked for |
| TC-202 | GPS position jumps 50 m east in a loiter, then jumps back: (a) after 5 s, (b) after 15 s; (c) and (d) are the same in 8 m/s of wind with gusts (D-026). Each is flown from four starting points, 90 deg apart on the circle (D-012). **The first graded fault (D-007)** | From the jump to 30 s after it ends: bank within the configured roll limit plus 10 deg (55 deg, D-013), true distance from the loiter circle under 25 m for (a) and (c) and 60 m for (b) and (d), above 30 m and above the configured minimum airspeed (10 m/s, D-016). INVALID unless the autopilot's raw GPS message shows the jump |

ArduPlane flies all of these. PX4 flies TC-000, TC-201 and TC-202 (a) and (b). Its configured minimum airspeed is 7 m/s, and it circles for longer before a fault, because it is slower (D-029). Its limits are the same, except in TC-201: it must notice the loss within 8 s, and stay within 115 m (guess) of the circle in (c). Its winds there are lighter, 3 m/s without gusts for (b) and 2 m/s for (c) (D-030).

IDs follow INAV-FIT: TC-0xx rig checks, 1xx RC, 2xx GPS, 3xx airspeed, 4xx IMU, 5xx actuators, 6xx power.

## Roadmap

| Phase | Scope | Done when |
| --- | --- | --- |
| 1 | ArduPilot SITL, MAVLink adapter, one graded flight | TC-000 and TC-202 graded from one command. **Met 30 Dec 2026** |
| 2 | Suite and CI | TC-000, TC-001, TC-101, TC-201 and TC-202 run 5 times each unattended, every FAIL is explained, and a smoke suite runs in GitHub Actions. **Met 30 Dec 2026:** 65 of 65 PASS (D-024) |
| 3 | ROS 2 node | A run is watched live and replayed from a bag, with SYS-ROS-002 shown. **Met 30 Dec 2026** (D-027) |
| 4 | PX4 adapter | TC-000 and TC-202 run on PX4 without changes to `core/` (Q5). **Met 30 Dec 2026:** 45 of 45 PASS (D-029) |
| 5 | JSBSim flight model (D-031) | TC-000, TC-201a and TC-202a pass 5 times each on the pinned ArduPlane on Linux, then a jammed elevon (TC-501). The first flights were on Windows with ArduPlane 4.7.4-beta1 ([trial](spikes/2027-01-01-jsbsim.md)) |
| 6 | INAV adapter (D-032) | Q8 answered, then TC-000 and TC-202 run on INAV without changes to `core/` |

## Open questions

- Q1. Answered 30 Dec 2026: ArduPilot's built-in `plane` model (D-008).
- Q2. Answered 30 Dec 2026: ArduPlane 4.7.3 (D-008) and ROS 2 Lyrical (D-027).
- Q3. Answered 29 Dec 2026: autotest already covers GPS loss well and RC loss partly ([coverage](autotest-coverage.md)). The first graded fault is therefore a GPS position jump (TC-202, D-007).
- Q4. Answered 30 Dec 2026: pymavlink (D-009).
- Q5. Answered 30 Dec 2026: yes, through the offset of PX4's second simulated receiver (D-028).
- Q6. Answered 30 Dec 2026: 45 deg (D-013).
- Q7. Answered 30 Dec 2026: yes, in the onboard log (SYS-LNK-004, D-028).
- Q8. How fast does the loop of INAV SITL run on Linux? On Windows it was 64 Hz, too slow to judge attitude control. This comes before any other work on the INAV adapter.

## Risks

| Risk | What we do |
| --- | --- |
| It repeats what autotest already does | Start with a fault it does not test on fixed wing (D-007). The difference should be written limits, traceability and one grader for two autopilots |
| It takes time from INAV-FIT | One phase at a time; each ends with something that can be shown |
| The FPV31 model is partly estimated: pitch and yaw damping, mass distribution, propeller | Every estimate is marked in `make_model.py`. Results on it do not count until it is compared with a real flight |
| Simulated firmware is not the real board | Say so in every report. INAV-FIT is the project with hardware in the loop |
| ROS 2 creeps into the core | SYS-LNK-003 and SYS-ROS-002 are tested |
