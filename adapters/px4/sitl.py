"""Start and stop one PX4 with its built-in simulator (D-028, SYS-SCN-001)."""

from __future__ import annotations

import os
import socket
import subprocess
import time
from pathlib import Path

from core.autopilot import RigError
from tools.fetch_px4 import PX4_DIR, is_pinned

OWN_PARAMETERS = Path(__file__).with_name("autopilot-fit.params")
MAX_INSTANCE = 250  # the MAVLink system ID is one more, and ours is 255
STARTED = "Startup script returned successfully"
START_TIMEOUT_S = 30.0
STOP_TIMEOUT_S = 10.0


def own_parameters(path: Path = OWN_PARAMETERS) -> dict[str, str]:
    lines = (line.partition("#")[0].split() for line in path.read_text().splitlines())
    return {name: value for name, value in filter(None, lines)}


class Sitl:
    """The simulator process. ``run_dir`` must be new or empty: old state would leak in."""

    def __init__(self, run_dir: Path, instance: int = 0, speedup: int = 4) -> None:
        if not 0 <= instance <= MAX_INSTANCE:
            raise RigError(f"instance {instance} is not in 0 to {MAX_INSTANCE}")
        self.run_dir = run_dir.resolve()
        self.port = 18570 + instance
        if not is_pinned():
            raise RigError("PX4 is not the pinned one: pixi run fetch-px4")
        self.run_dir.mkdir(parents=True, exist_ok=True)
        if any(self.run_dir.iterdir()):
            raise RigError(f"{self.run_dir} is not empty")
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            try:
                probe.bind(("127.0.0.1", self.port))
            except OSError as error:
                raise RigError(f"port {self.port} is in use: choose another instance") from error
        # PX4 takes settings from variables like these: none may come from the user's shell.
        env = {k: v for k, v in os.environ.items() if not k.startswith(("PX4_", "ROS_"))}
        env |= {"PX4_SIM_MODEL": "sihsim_airplane", "PX4_SIM_SPEED_FACTOR": str(speedup)}
        env |= {f"PX4_PARAM_{name}": value for name, value in own_parameters().items()}
        command = [
            str(PX4_DIR / "bin" / "px4"),
            "-d",  # no shell on stdin
            *("-i", str(instance)),
            *("-w", str(self.run_dir)),
            str(PX4_DIR / "etc"),
        ]
        self._output = self.run_dir / "sitl.log"
        with self._output.open("w") as log:
            self.process = subprocess.Popen(
                command,
                cwd=self.run_dir,
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
            )

    def wait_until_started(self) -> None:
        end = time.monotonic() + START_TIMEOUT_S
        while STARTED not in self._output.read_text(errors="replace"):
            if not self.running():
                raise RigError("PX4 stopped while starting")
            if time.monotonic() > end:
                raise RigError(f"PX4 did not start within {START_TIMEOUT_S:.0f} s")
            time.sleep(0.05)

    def running(self) -> bool:
        return self.process.poll() is None

    def stop(self) -> None:
        if self.running():
            self.process.terminate()
            try:
                self.process.wait(STOP_TIMEOUT_S)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()

    def log_path(self) -> Path:
        logs = sorted((self.run_dir / "log").glob("*/*.ulg"))
        if len(logs) != 1:
            raise RigError(f"expected one onboard log in {self.run_dir}, found {len(logs)}")
        return logs[0]
