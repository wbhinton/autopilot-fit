"""SYS-CFG-001: only the pinned PX4 is installed."""

import hashlib
import io
import tarfile
from pathlib import Path

import pytest

from tools.fetch_px4 import install, is_pinned, tree_hash
from tools.fetch_sitl import HashMismatchError


def layer(program: bytes = b"px4") -> bytes:
    data = io.BytesIO()
    with tarfile.open(fileobj=data, mode="w:gz") as archive:
        for name, content in {"etc/passwd": b"not ours", "opt/px4/bin/px4": program}.items():
            member = tarfile.TarInfo(name)
            member.size, member.mode = len(content), 0o755
            archive.addfile(member, io.BytesIO(content))
        link = tarfile.TarInfo("opt/px4/bin/px4-commander")
        link.type, link.linkname = tarfile.SYMTYPE, "px4"
        archive.addfile(link)
    return data.getvalue()


LAYER = layer()
SHA = hashlib.sha256(LAYER).hexdigest()


@pytest.fixture
def tree(tmp_path: Path) -> str:
    made = tmp_path / "made"
    (made / "bin").mkdir(parents=True)
    (made / "bin" / "px4").write_bytes(b"px4")
    (made / "bin" / "px4-commander").symlink_to("px4")
    return tree_hash(made)


def test_installs_only_px4s_own_folder(tmp_path: Path, tree: str) -> None:
    target = tmp_path / "px4"
    assert install(target, SHA, tree, lambda: LAYER)
    assert sorted(p.name for p in target.rglob("*")) == ["bin", "px4", "px4-commander"]
    assert not install(target, SHA, tree, lambda: pytest.fail("downloaded again"))


def test_refuses_a_wrong_layer_and_wrong_files(tmp_path: Path, tree: str) -> None:
    target, other = tmp_path / "px4", layer(b"other")
    with pytest.raises(HashMismatchError, match="layer"):
        install(target, SHA, tree, lambda: other)
    with pytest.raises(HashMismatchError, match="files"):
        install(target, hashlib.sha256(other).hexdigest(), tree, lambda: other)
    assert not target.exists()


@pytest.mark.parametrize("change", ["content", "link", "extra"])
def test_a_changed_installation_is_noticed_and_replaced(
    tmp_path: Path, tree: str, change: str
) -> None:
    target = tmp_path / "px4"
    install(target, SHA, tree, lambda: LAYER)
    if change == "content":
        (target / "bin" / "px4").write_bytes(b"tampered")
    elif change == "link":
        (target / "bin" / "px4-commander").unlink()
        (target / "bin" / "px4-commander").symlink_to("/bin/true")
    else:
        (target / "bin" / "more").write_bytes(b"")
    assert not is_pinned(target, tree)
    assert install(target, SHA, tree, lambda: LAYER)
    assert is_pinned(target, tree)
