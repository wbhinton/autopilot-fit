# Decision log

One entry per design decision, newest first.

| Date | ID | Decision | Why | Rules out |
| --- | --- | --- | --- | --- |
| 2026-12-30 | D-011 | Develop and run on the owner's Fedora workstation, directly on the host. Confirms D-005's "probably" | The pinned simulator is a static binary and ran there: GPS fix, truth and raw GPS over MAVLink. No flight or fault was tried | An Ubuntu container for phases 1 and 2. A source build of ArduPilot may still need one |
| 2026-12-30 | D-010 | pixi manages the environment: Python 3.13 and the test tools, with `pixi.lock` committed | Same tool as INAV-FIT. pymavlink has no prebuilt package for Fedora's Python 3.15 | The system Python |
| 2026-12-30 | D-009 | pymavlink, pinned at 2.4.50, inside the adapters only | Fault injection and grading need direct access to parameters and raw messages. Answers Q4 | MAVSDK |
| 2026-12-30 | D-008 | ArduPlane 4.7.3 (`d9c5097`), the prebuilt SITL binary, with ArduPilot's built-in `plane` model and its `plane.parm`. Both files are checked against a SHA-256 | Newest stable release, no build needed, one small file for CI. Answers Q1 and the ArduPilot half of Q2. It lacks the newer GPS velocity drift parameter (`SIM_GPS1_GLTV_X`) | JSBSim, Gazebo and X-Plane, for now |
| 2026-12-29 | D-007 | The first graded fault is a GPS position jump in a loiter (TC-202), not GPS loss (TC-201), which moves to phase 2. A run counts only if the autopilot's raw GPS message shows the jump | ArduPilot's autotest already covers GPS loss on fixed wing; no position jump test was found there ([coverage](autotest-coverage.md)). The simulator has the parameters for it, a loiter needs no mission, and it could become a test for autotest itself. An estimator that rejects the jump should pass, but a jump that never arrived must not | Repeating GPS loss first |
| 2026-12-29 | D-006 | Copy useful INAV-FIT code when it is needed, with its origin noted in the file | It is too early to know what is really common to both | A shared package, for now |
| 2026-12-29 | D-005 | Linux only: probably the owner's Linux machine, with WSL2 as a fallback, and GitHub Actions | The smoothest route for ArduPilot SITL and ROS 2 together. X-Plane 12 also runs on Linux, if we want it | Native Windows support |
| 2026-12-29 | D-004 | ROS 2 is an optional, read-only layer on top. Control and grading are plain Python | A ROS problem must not change a verdict, and the core stays testable offline | ROS 2 topics or services in the control path |
| 2026-12-29 | D-003 | MAVLink is the link to the autopilot, behind one adapter per autopilot | ArduPilot and PX4 both speak it | MSP |
| 2026-12-29 | D-002 | ArduPilot Plane SITL first, PX4 second, no hardware | Nothing to buy, and it can run in CI. A second autopilot tests whether the design is general | Buying a flight controller before phase 4 is done |
| 2026-12-29 | D-001 | A new repository, not a fork of INAV-FIT | INAV-FIT's configs, problem reports and Windows-only rule do not apply here | Shared history |
