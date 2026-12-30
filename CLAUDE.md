# CLAUDE.md

Fault injection tests for fixed-wing autopilots (ArduPilot SITL first, PX4 later) over MAVLink, with an optional ROS 2 layer. Read `docs/requirements.md` and `docs/decisions.md` first. Sister project: INAV-FIT.

**State:** planning; no code yet. The owner will probably run it on their Linux machine (D-005); this Windows PC has no WSL.

## Rules

- Do not reopen a decision in `docs/decisions.md` without asking. Add an entry for every new one.
- `core/` imports neither MAVLink nor ROS (SYS-LNK-003). ROS 2 never affects a verdict (D-004).
- Faults go through the simulator's interfaces; never change truth to fake one.
- No test without a requirement, and no requirement without a planned test.
- Keep documents in step with code, in the same commit.
- Python: type hints, `mypy --strict`, `ruff`, `pytest`.
- Nothing is posted to ArduPilot or PX4 without the owner's go-ahead.
- Code copied from INAV-FIT names its source file and commit (D-006).
