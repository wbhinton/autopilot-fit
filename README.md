# autopilot-fit

[![smoke](https://github.com/wbhinton/autopilot-fit/actions/workflows/smoke.yml/badge.svg)](https://github.com/wbhinton/autopilot-fit/actions/workflows/smoke.yml)

Automated fault injection tests for fixed-wing autopilots. It flies ArduPilot and PX4 in simulation over MAVLink (INAV is planned), injects a fault such as GPS loss, and grades the failsafe response against written limits. A ROS 2 node makes the runs visible and recordable.

**Status (30 Dec 2026):** the environment and the pinned simulator are set up. There are draft requirements and decisions; trial flights have calibrated the first fault test (TC-202), the ArduPilot adapter flies and records, the grader judges, and one command runs TC-000, TC-001, TC-101, TC-201 and TC-202. A smoke set runs in GitHub Actions. Phase 2 is done: every test passed five times out of five. Phase 3 is done: a ROS 2 node shows and records flights. Phase 4 is done: PX4 flies TC-000, TC-201 and TC-202, judged by the same grader. Phase 5 has begun: ArduPlane can fly a model of a real flying wing in JSBSim. INAV SITL is next (phase 6, not started).

It is the sister project of [INAV-FIT](https://github.com/wbhinton/INAV-FIT), which does this for INAV with a real flight controller in the loop. This one needs no hardware.

| | INAV-FIT | autopilot-fit |
| --- | --- | --- |
| Autopilot | INAV 10 on a real board | ArduPilot SITL and PX4 SITL; INAV SITL planned |
| Link | MSP | MAVLink; MSP for INAV |
| Runs on | Windows, with X-Plane | Linux: a PC, WSL2 or a GitHub Actions runner |

## Getting set up

You need 64-bit (x86-64) Linux and [pixi](https://pixi.sh). From the repository root:

```bash
pixi install          # Python, pymavlink and the test tools
pixi run fetch-sitl   # ArduPlane 4.7.3 simulator, checked against its SHA-256
pixi run fetch-px4    # PX4 1.18.0 with its simulator, checked the same way
pixi run check        # format check, lint, type check and offline tests
pixi run test-sitl    # tests both adapters on their simulators, under 2 min
pixi run fly          # flies and grades every ArduPlane scenario
pixi run fly --autopilot px4    # the same for PX4
```

`pixi run fly` flies TC-000, TC-001 (a four-waypoint mission), TC-101 (RC link loss) in two ways, TC-201 (30 s without GPS), and TC-202 with a 5 s and a 15 s jump from four points of the circle each. All but TC-000 fly in calm air and in gusty wind, and TC-201 also in a wind that turns: twenty-six flights, up to eight at a time. Results go to `runs/<time>-<autopilot>/`, starting with `summary.md`. Name scenario files to fly only those: `pixi run fly scenarios/tc-000.toml`. `--repeat 5` flies everything five times (130 flights, about 3 minutes with `--jobs 24` on 24 threads) and shows the spread of each value. The simulator's logs are kept only for flights that do not pass, or with `--keep-logs`. The exit code is 0 when all pass, 1 for a FAIL, and 2 for an INVALID or ERROR.

PX4 flies TC-000, TC-201 in calm air and two winds, and the two calm-air cases of TC-202: twenty-one flights, from `scenarios/px4/`. PX4 opens its MAVLink ports on all network interfaces while it runs, so use a firewall on a network you do not trust.

`pixi run fly --autopilot ardupilot-jsbsim` flies ArduPlane on the FPV31, a 749 g flying wing, in [JSBSim](https://github.com/JSBSim-Team/jsbsim) instead of ArduPilot's built-in model: TC-000, TC-201 and TC-202 in calm air. Its results are experimental ([D-031](docs/decisions.md)).

GitHub Actions runs the checks, the adapter tests and a smoke set (`pixi run fly --smoke`, one flight per scenario) of both autopilots on every push that changes more than documents. The results are attached to each run for 14 days.

## Watching in ROS 2

Optional, and without effect on a verdict. The first command installs ROS 2 Lyrical into an environment of its own (about 700 MB).

```bash
pixi run -e ros ros-node                                    # one terminal
pixi run fly --live --speedup 1 scenarios/tc-202a.toml      # another; 1 is real time
pixi run -e ros ros2 topic echo /autopilot/mode             # look at it
pixi run -e ros ros2 bag play runs/<time>-<autopilot>/<flight>/bag      # play it again
```

| Topic | What |
| --- | --- |
| `/truth/pose`, `/autopilot/pose` | Where the aircraft is, and where the autopilot believes it is: metres east, north and up from the start |
| `/truth/fix`, `/autopilot/fix`, `/autopilot/raw_gps` | The same as latitude and longitude, and what the GPS receiver says |
| `/autopilot/mode`, `/fault`, `/flight`, `/verdict` | Text, sent when it changes |
| `/clock` | Simulation time |

The node listens on this machine only.

## Layout

| Path | Contents |
| --- | --- |
| `core/` | Scenario format, flying, grading. No MAVLink or ROS code |
| `scenarios/` | One file per test: what to fly, the limits, the requirements. PX4's are in `px4/`, JSBSim's in `jsbsim/` |
| `runner/` | `pixi run fly`: many flights at once, results and summary |
| `adapters/` | One per autopilot: `ardupilot/` and `px4/`, and the MAVLink link they share |
| `physics/`, `aircraft/` | The JSBSim flight model for ArduPilot, and the aircraft it flies. Optional |
| `ros2/` | ROS 2 node that publishes and records flights. Optional |
| `tools/` | Setup scripts: `fetch_sitl.py`, `fetch_px4.py` |
| `tests/` | Unit tests, and known-bad runs the grader must fail |

## Documents

- [Requirements, test cases and roadmap](docs/requirements.md) (draft)
- [What ArduPilot's autotest already covers](docs/autotest-coverage.md)
- [Trial flights: a GPS jump in a loiter](docs/spikes/2026-12-30-gps-jump.md)
- [Trial flights: PX4](docs/spikes/2026-12-30-px4.md)
- [Trial flights: JSBSim](docs/spikes/2027-01-01-jsbsim.md)
- [Decision log](docs/decisions.md)

## License

Apache-2.0. See [LICENSE](LICENSE).
