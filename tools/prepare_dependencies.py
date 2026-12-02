"""Materialize the exact Collide 0.2.1 shared build inputs."""

import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
OVERLAY = ROOT / "third_party/shared-overlay"
SOURCE = ROOT / "SOURCE.json"


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def input_path(name):
    parts = name.split("/")
    if any(part in ("", ".", "..") for part in parts) or "\\" in name:
        raise ValueError(f"Invalid dependency path: {name}")
    return PurePosixPath(*parts)


def checked_bytes(data, expected, name):
    if sha256(data) != expected:
        raise ValueError(f"Dependency digest mismatch: {name}")
    return data


def read_tree(root, files):
    actual = set()
    for path in root.rglob("*"):
        if path.is_symlink() or not (path.is_dir() or path.is_file()):
            raise ValueError(f"Unexpected dependency entry: {path}")
        if path.is_file():
            actual.add(path.relative_to(root).as_posix())
    if actual != files.keys():
        raise ValueError(f"Unexpected dependency file set in {root}")
    return {
        name: checked_bytes((root / input_path(name)).read_bytes(), digest, name)
        for name, digest in files.items()
    }


def read_archive(path, binding):
    selected = {
        f"{binding['archive_root']}/{binding['file_prefix']}{name}": (name, digest)
        for name, digest in binding["files"].items()
    }
    files = {}
    with tarfile.open(path, "r|gz") as archive:
        for member in archive:
            if member.name not in selected:
                continue
            name, digest = selected[member.name]
            input_path(name)
            if name in files or not member.isfile():
                raise ValueError(f"Unexpected archive entry: {member.name}")
            with archive.extractfile(member) as stream:
                files[name] = checked_bytes(stream.read(), digest, name)
    if files.keys() != binding["files"].keys():
        missing = sorted(binding["files"].keys() - files.keys())
        raise ValueError(f"Missing pinned archive entries: {', '.join(missing[:5])}")
    return files


def prepare(output, fabric, struct):
    source = json.loads(SOURCE.read_bytes())
    manifest_digest = source["shared_overlay_manifest_sha256"]
    manifest_bytes = checked_bytes((OVERLAY / "MANIFEST.json").read_bytes(), manifest_digest, "MANIFEST.json")
    overlay = json.loads(manifest_bytes)
    overlay_files = read_tree(
        OVERLAY, {**overlay["files"], **overlay["legal_files"], "MANIFEST.json": manifest_digest}
    )
    selected = {}
    for group in (
        {name: overlay_files[name] for name in overlay["files"]},
        read_archive(fabric, source["dependencies"]["fabric"]),
        read_archive(struct, source["dependencies"]["struct"]),
    ):
        if selected.keys() & group.keys():
            raise ValueError("Dependency sets overlap")
        selected.update(group)

    owner_manifest = json.loads((ROOT / "tools/shared-inputs.json").read_bytes())
    hashes = {name: sha256(data) for name, data in selected.items()}
    if hashes != owner_manifest["files"] or sha256(json.dumps(hashes, sort_keys=True).encode()) != source["shared_input_snapshot_sha256"]:
        raise ValueError("Assembled inputs differ from the Collide release manifest")

    output = output.absolute()
    if output.exists() or output != output.resolve():
        raise ValueError("Choose a new physical dependency directory")
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".collide-deps-", dir=output.parent) as temporary:
        staging = Path(temporary) / "dependencies"
        for name, data in selected.items():
            destination = staging / "shared" / input_path(name)
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(data)
        staging.rename(output)
    print(f"Verified and prepared {len(selected)} shared build inputs in {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fabric", required=True, type=Path)
    parser.add_argument("--struct", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    try:
        prepare(args.output, args.fabric, args.struct)
    except (KeyError, OSError, ValueError, tarfile.TarError) as error:
        parser.exit(1, f"Collide dependency verification failed: {error}\n")


if __name__ == "__main__":
    main()
