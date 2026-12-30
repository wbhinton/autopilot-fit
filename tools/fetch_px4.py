"""Download the pinned PX4 simulator and check it (SYS-CFG-001, D-028).

PX4 publishes its simulator as a container image. The program is in one layer,
which the registry names by its SHA-256, so no container tool is needed. To move
to another release, change ``VERSION``, ``LAYER`` and ``TREE`` together, with a
new entry in ``docs/decisions.md``.

Run: ``pixi run fetch-px4``
"""

from __future__ import annotations

import hashlib
import io
import json
import shutil
import sys
import tarfile
import urllib.request
from collections.abc import Callable
from pathlib import Path

from tools.fetch_sitl import TIMEOUT_S, HashMismatchError

VERSION = "1.18.0"  # 935addf1d6
IMAGE = "px4io/px4-sitl"
LAYER = "ac7c45f93f2e2ab584473921070abcd003715769616a15d5cada63779343dcff"
TREE = "593bc2eceab20eeefd47fff53bc62b0750acfacbd9ae10da9192fd5378ec04ca"  # see tree_hash
INSIDE = "opt/px4/"
PX4_DIR = Path(__file__).resolve().parent.parent / "sitl" / f"px4-{VERSION}"


def download() -> bytes:
    scope = f"service=registry.docker.io&scope=repository:{IMAGE}:pull"
    with urllib.request.urlopen(f"https://auth.docker.io/token?{scope}", timeout=TIMEOUT_S) as r:
        token = json.load(r)["token"]
    request = urllib.request.Request(
        f"https://registry-1.docker.io/v2/{IMAGE}/blobs/sha256:{LAYER}",
        headers={"Authorization": f"Bearer {token}"},
    )
    with urllib.request.urlopen(request, timeout=TIMEOUT_S) as response:
        data: bytes = response.read()
    return data


def tree_hash(directory: Path) -> str:
    """One hash over every path below, with its content or where it links to."""
    total = hashlib.sha256()
    for path in sorted(directory.rglob("*")):
        if path.is_symlink():
            content = b"link " + str(path.readlink()).encode()
        elif path.is_file():
            content = path.read_bytes()
        else:
            continue
        name = path.relative_to(directory).as_posix()
        total.update(f"{name}\0{hashlib.sha256(content).hexdigest()}\n".encode())
    return total.hexdigest()


def is_pinned(directory: Path = PX4_DIR, tree: str = TREE) -> bool:
    return directory.is_dir() and tree_hash(directory) == tree


def install(
    directory: Path = PX4_DIR,
    layer: str = LAYER,
    tree: str = TREE,
    fetch: Callable[[], bytes] = download,
) -> bool:
    """Put PX4 in ``directory``. Returns False if the pinned files were already there."""
    if is_pinned(directory, tree):
        return False
    data = fetch()
    actual = hashlib.sha256(data).hexdigest()
    if actual != layer:
        raise HashMismatchError(f"{IMAGE}: expected layer {layer}, got {actual}")
    partial = directory.with_name(directory.name + ".part")
    shutil.rmtree(partial, ignore_errors=True)
    with tarfile.open(fileobj=io.BytesIO(data)) as archive:
        for member in archive:
            if member.name.startswith(INSIDE):
                member.name = member.name.removeprefix(INSIDE)
                archive.extract(member, partial, filter="data")
    if (actual := tree_hash(partial)) != tree:
        raise HashMismatchError(f"{IMAGE}: expected files {tree}, got {actual}")
    shutil.rmtree(directory, ignore_errors=True)
    partial.rename(directory)
    return True


def main() -> int:
    try:
        new = install()
    except (OSError, HashMismatchError) as error:
        print(f"PX4: {error}", file=sys.stderr)
        return 1
    print(f"PX4 {VERSION}: {'downloaded' if new else 'already there'}, hash OK, in {PX4_DIR}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
