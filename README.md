# autopilot-fit

Automated fault injection tests for fixed-wing autopilots over MAVLink. It flies ArduPilot (PX4 later) in simulation, injects a fault such as GPS loss, and grades the failsafe response against written limits. A ROS 2 node will make the runs visible and recordable.

**Status (29 Dec 2026):** planning. There are draft requirements and first decisions, and no code yet.

It is the sister project of [INAV-FIT](https://github.com/wbhinton/INAV-FIT), which does this for INAV with a real flight controller in the loop. This one needs no hardware.

| | INAV-FIT | autopilot-fit |
| --- | --- | --- |
| Autopilot | INAV 10 on a real board | ArduPilot SITL first, PX4 SITL later |
| Link | MSP | MAVLink |
| Runs on | Windows, with X-Plane | Linux: a PC, WSL2 or a GitHub Actions runner |

## Planned layout

| Path | Contents |
| --- | --- |
| `core/` | Scenarios, fault schedule, grading, reports. No MAVLink or ROS code |
| `adapters/` | One per autopilot: `ardupilot/`, later `px4/` |
| `ros2/` | ROS 2 node, messages and launch files. Optional at run time |
| `tests/` | Unit tests, and known-bad runs the grader must fail |

## Documents

- [Requirements, test cases and roadmap](docs/requirements.md) (draft)
- [What ArduPilot's autotest already covers](docs/autotest-coverage.md)
- [Decision log](docs/decisions.md)

## License

Apache-2.0. See [LICENSE](LICENSE).
