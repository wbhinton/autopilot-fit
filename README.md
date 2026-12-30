# autopilot-fit

Automated fault injection tests for fixed-wing autopilots over MAVLink. It flies ArduPilot (PX4 later) in simulation, injects a fault such as GPS loss, and grades the failsafe response against written limits. A ROS 2 node will make the runs visible and recordable.

**Status (30 Dec 2026):** the environment and the pinned simulator are set up. There are draft requirements and decisions; trial flights have calibrated the first fault test (TC-202), the ArduPilot adapter flies and records, and the grader judges TC-000 and TC-202. There is no command yet that runs them in one go.

It is the sister project of [INAV-FIT](https://github.com/wbhinton/INAV-FIT), which does this for INAV with a real flight controller in the loop. This one needs no hardware.

| | INAV-FIT | autopilot-fit |
| --- | --- | --- |
| Autopilot | INAV 10 on a real board | ArduPilot SITL first, PX4 SITL later |
| Link | MSP | MAVLink |
| Runs on | Windows, with X-Plane | Linux: a PC, WSL2 or a GitHub Actions runner |

## Getting set up

You need 64-bit (x86-64) Linux and [pixi](https://pixi.sh). From the repository root:

```bash
pixi install          # Python, pymavlink and the test tools
pixi run fetch-sitl   # ArduPlane 4.7.3 simulator, checked against its SHA-256
pixi run check        # format check, lint, type check and offline tests
pixi run test-sitl    # flies the simulator, about 35 s
```

## Planned layout

| Path | Contents |
| --- | --- |
| `core/` | Scenarios, fault schedule, grading, reports. No MAVLink or ROS code |
| `adapters/` | One per autopilot: `ardupilot/`, later `px4/` |
| `ros2/` | ROS 2 node, messages and launch files. Optional at run time |
| `tools/` | Setup scripts: `fetch_sitl.py` |
| `tests/` | Unit tests, and known-bad runs the grader must fail |

## Documents

- [Requirements, test cases and roadmap](docs/requirements.md) (draft)
- [What ArduPilot's autotest already covers](docs/autotest-coverage.md)
- [Trial flights: a GPS jump in a loiter](docs/spikes/2026-12-30-gps-jump.md)
- [Decision log](docs/decisions.md)

## License

Apache-2.0. See [LICENSE](LICENSE).
