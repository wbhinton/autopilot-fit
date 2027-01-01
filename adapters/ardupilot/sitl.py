"""Start and stop one ArduPlane simulator (D-008, SYS-SCN-001)."""

from __future__ import annotations

import socket
import subprocess
import sys
from pathlib import Path
from types import TracebackType
from typing import Self

from core.autopilot import RigError
from tools.fetch_sitl import ARTIFACTS, SITL_DIR, is_pinned

HOME_LAT_DEG, HOME_LON_DEG = -35.363261, 149.165230
HOME_ALT_M, HOME_HEADING_DEG = 584, 353
OWN_PARAMETERS = Path(__file__).with_name("autopilot-fit.parm")
FPV31_PARAMETERS = Path(__file__).with_name("fpv31.parm")
ROOT = Path(__file__).resolve().parents[2]
STOP_TIMEOUT_S = 10.0
MAX_INSTANCE = 255  # the simulator keeps 8 bits: 256 would be 0 again, on its ports


class Sitl:
    """The simulator process. ``run_dir`` must be new or empty: old state would leak in.

    With ``jsbsim`` a second process flies the aircraft instead of ArduPilot's own model (D-031).
    """

    def __init__(
        self, run_dir: Path, instance: int = 0, speedup: int = 4, jsbsim: bool = False
    ) -> None:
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
        defaults = [SITL_DIR / "plane.parm", OWN_PARAMETERS]
        self.physics: subprocess.Popen[bytes] | None = None
        if jsbsim:
            defaults.append(FPV31_PARAMETERS)
            port = 9002 + 10 * instance
            with (self.run_dir / "physics.log").open("w") as log:
                self.physics = subprocess.Popen(
                    [
                        *(sys.executable, "-m", "physics.ardupilot_json"),
                        *("--port", str(port), f"--home={home}"),
                    ],
                    cwd=ROOT,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                )
        command = [
            str(SITL_DIR / "arduplane"),
            *("--model", "JSON:127.0.0.1" if jsbsim else "plane"),
            *("--speedup", str(speedup)),
            *("--instance", str(instance)),
            *("--defaults", ",".join(map(str, defaults))),
            *("--home", home),
        ]
        try:
            with (self.run_dir / "sitl.log").open("w") as log:
                self.process = subprocess.Popen(
                    command, cwd=self.run_dir, stdout=log, stderr=subprocess.STDOUT
                )
        except OSError:
            if self.physics is not None:
                _stop(self.physics)
            raise

    def running(self) -> bool:
        flying = self.physics is None or self.physics.poll() is None
        return flying and self.process.poll() is None

    def stop(self) -> None:
        # ArduPlane first: without physics it would only wait.
        _stop(self.process)
        if self.physics is not None:
            _stop(self.physics)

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


def _stop(process: subprocess.Popen[bytes]) -> None:
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(STOP_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
