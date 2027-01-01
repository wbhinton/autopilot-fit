# CLAUDE.md

Fault injection tests for fixed-wing autopilots (ArduPilot SITL and PX4 SITL over MAVLink; INAV SITL over MSP is in scope and not started, D-032), with an optional ROS 2 layer. Read `docs/requirements.md` and `docs/decisions.md` first. Sister project: INAV-FIT.

**State:** the ArduPilot adapter flies and records; `pixi run fly` flies and grades TC-000, TC-001, TC-101, TC-201 and TC-202; `--autopilot px4` flies TC-000, TC-201 and TC-202 on PX4 from `scenarios/px4/` (D-029, D-030); `--autopilot ardupilot-jsbsim` flies ArduPlane on the FPV31 in JSBSim, calm air only (`physics/`, `aircraft/fpv31/`, D-031), not yet flown on the pinned version; `--repeat 5` is the full suite, `--keep-logs` keeps the logs of passing flights. `--live` copies a flight to the optional ROS 2 node (`pixi run -e ros ros-node`, D-027). Limits live in `scenarios/` only. GitHub Actions runs `check`, `test-sitl` and `fly --smoke` for both autopilots on every push (`.github/workflows/smoke.yml`). Runs on the owner's Fedora workstation (D-011).

**Commands:** `pixi run fetch-sitl` and `pixi run fetch-px4` download the simulators to `sitl/`; `pixi run check` runs format check, lint, types and offline tests, before every commit; `pixi run test-sitl` flies both simulators (under 2 min; `-k ardupilot` or `-k px4` for one), after every adapter change. Always go through `pixi run`; there is no support for the system Python (D-010).

## Rules

- Do not reopen a decision in `docs/decisions.md` without asking. Add an entry for every new one.
- `core/` imports neither MAVLink, MSP, JSBSim nor ROS (SYS-LNK-003). ROS 2 never affects a verdict (D-004).
- Faults go through the simulator's interfaces; never change truth to fake one.
- No test without a requirement, and no requirement without a planned test.
- Keep documents in step with code, in the same commit.
- Python: type hints, `mypy --strict`, `ruff`, `pytest`.
- Nothing is posted to ArduPilot, PX4 or INAV without the owner's go-ahead.
- `aircraft/fpv31/fpv31.xml` is generated: change `make_model.py` and run `python -m aircraft.fpv31.make_model`.
- Code copied from INAV-FIT names its source file and commit (D-006).
