"""SYS-CFG-001: only the pinned simulator files are installed."""

import hashlib
import os
from pathlib import Path

import pytest

from tools.fetch_sitl import Artifact, HashMismatchError, install

GOOD = b"pinned"
ARTIFACT = Artifact("sim", "https://example.invalid/sim", hashlib.sha256(GOOD).hexdigest(), True)


def test_installs_an_executable_that_matches(tmp_path: Path) -> None:
    assert install(ARTIFACT, tmp_path / "new", lambda _: GOOD)
    path = tmp_path / "new" / "sim"
    assert path.read_bytes() == GOOD
    assert os.access(path, os.X_OK)


def test_refuses_a_wrong_download_and_leaves_nothing(tmp_path: Path) -> None:
    with pytest.raises(HashMismatchError):
        install(ARTIFACT, tmp_path, lambda _: b"other")
    assert list(tmp_path.iterdir()) == []


def test_does_not_download_again(tmp_path: Path) -> None:
    def no_network(_: str) -> bytes:
        raise AssertionError("downloaded")

    install(ARTIFACT, tmp_path, lambda _: GOOD)
    assert not install(ARTIFACT, tmp_path, no_network)


def test_replaces_a_changed_file(tmp_path: Path) -> None:
    (tmp_path / "sim").write_bytes(b"tampered")
    assert install(ARTIFACT, tmp_path, lambda _: GOOD)
    assert (tmp_path / "sim").read_bytes() == GOOD
