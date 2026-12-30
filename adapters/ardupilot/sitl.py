"""Start and stop one ArduPlane simulator (D-008, SYS-SCN-001)."""

from __future__ import annotations

import socket
import subprocess
from pathlib import Path
from types import TracebackType
from typing import Self

from core.autopilot import RigError
from tools.fetch_sitl import ARTIFACTS, SITL_DIR, is_pinned

HOME_LAT_DEG, HOME_LON_DEG = -35.363261, 149.165230
HOME_ALT_M, HOME_HEADING_DEG = 584, 353
OWN_PARAMETERS = Path(__file__).with_name("autopilot-fit.parm")
STOP_TIMEOUT_S = 10.0
MAX_INSTANCE = 255  # the simulator keeps 8 bits: 256 would be 0 again, on its ports


class Sitl:
    """The simulator process. ``run_dir`` must be new or empty: old state would leak in."""

    def __init__(self, run_dir: Path, instance: int = 0, speedup: int = 4) -> None:
        if not 0 <= instance <= MAX_INSTANCE:
            raise RigError(f"instance {instance} is not in 0 to {MAX_INSTANCE}")
        self.run_dir = run_dir.resolve()
        self.port = 5760 + 10 * instance
        for artifact in ARTIFACTS:
            if not is_pinned(artifact, SITL_DIR):
                raise RigError(f"{artifact.name} is not the pinned file: pixi run fetch-sitl")
        self.run_dir.mkdir(parents=True, exist_ok=True)
        if any(self.run_dir.iterdir()):
            raise RigError(f"{self.run_dir} is not empty")
        with socket.socket() as probe:
            if probe.connect_ex(("127.0.0.1", self.port)) == 0:
                # Without this check we would fly somebody else's simulator.
                raise RigError(f"port {self.port} is in use: choose another instance")
        home = f"{HOME_LAT_DEG},{HOME_LON_DEG},{HOME_ALT_M},{HOME_HEADING_DEG}"
        command = [
            str(SITL_DIR / "arduplane"),
            *("--model", "plane"),
            *("--speedup", str(speedup)),
            *("--instance", str(instance)),
            *("--defaults", f"{SITL_DIR / 'plane.parm'},{OWN_PARAMETERS}"),
            *("--home", home),
        ]
        with (self.run_dir / "sitl.log").open("w") as log:
            self.process = subprocess.Popen(
                command, cwd=self.run_dir, stdout=log, stderr=subprocess.STDOUT
            )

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
        logs = sorted((self.run_dir / "logs").glob("*.BIN"))
        if len(logs) != 1:
            raise RigError(f"expected one onboard log in {self.run_dir}, found {len(logs)}")
        return logs[0]

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        trace: TracebackType | None,
    ) -> None:
        self.stop()
