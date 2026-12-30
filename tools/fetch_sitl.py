"""Download the pinned ArduPlane simulator and check it (SYS-CFG-001, D-008).

A file that does not match its SHA-256 is never installed. To move to another
release, change ``VERSION``, ``COMMIT`` and both hashes together, with a new
entry in ``docs/decisions.md``.

Run: ``pixi run fetch-sitl``
"""

from __future__ import annotations

import hashlib
import sys
import urllib.request
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

VERSION = "4.7.3"
COMMIT = "d9c5097c3d8333435712ffed86bca8ce00c4bb46"  # tag Plane-4.7.3
SITL_DIR = Path(__file__).resolve().parent.parent / "sitl" / f"ardupilot-{VERSION}"
TIMEOUT_S = 60.0


@dataclass(frozen=True, slots=True)
class Artifact:
    name: str
    url: str
    sha256: str
    executable: bool = False


ARTIFACTS = (
    Artifact(
        "arduplane",
        f"https://firmware.ardupilot.org/Plane/stable-{VERSION}/SITL_x86_64_linux_gnu/arduplane",
        "aac82da9b48daab10e72f46cd5d963f03ae8f488dd77a9fdc2efa41a18623785",
        executable=True,
    ),
    Artifact(
        "plane.parm",
        f"https://raw.githubusercontent.com/ArduPilot/ardupilot/{COMMIT}"
        "/Tools/autotest/models/plane.parm",
        "93ba9a70c771609a90b81249d6a1d5a9df8d48bef7d149b42b2d9c7fbd06494a",
    ),
)


class HashMismatchError(Exception):
    """A download is not the pinned file."""


def download(url: str) -> bytes:
    with urllib.request.urlopen(url, timeout=TIMEOUT_S) as response:
        data: bytes = response.read()
    return data


def is_pinned(artifact: Artifact, directory: Path) -> bool:
    path = directory / artifact.name
    return path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == artifact.sha256


def install(artifact: Artifact, directory: Path, fetch: Callable[[str], bytes] = download) -> bool:
    """Put the artifact in ``directory``. Returns False if the pinned file was already there."""
    path = directory / artifact.name
    mode = 0o755 if artifact.executable else 0o644
    if is_pinned(artifact, directory):
        path.chmod(mode)
        return False
    data = fetch(artifact.url)
    actual = hashlib.sha256(data).hexdigest()
    if actual != artifact.sha256:
        raise HashMismatchError(f"{artifact.url}: expected {artifact.sha256}, got {actual}")
    directory.mkdir(parents=True, exist_ok=True)
    partial = path.with_name(path.name + ".part")
    partial.write_bytes(data)
    partial.chmod(mode)
    partial.replace(path)
    return True


def main() -> int:
    for artifact in ARTIFACTS:
        try:
            new = install(artifact, SITL_DIR)
        except (OSError, HashMismatchError) as error:
            print(f"{artifact.name}: {error}", file=sys.stderr)
            return 1
        print(f"{artifact.name}: {'downloaded' if new else 'already there'}, hash OK")
    print(f"ArduPlane {VERSION} is in {SITL_DIR}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
