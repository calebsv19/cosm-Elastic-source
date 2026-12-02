"""Install and verify Elastic's pinned public source dependencies."""

import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
DESTINATION = ROOT / "third_party"


def sha(data):
    return hashlib.sha256(data).hexdigest()


def safe_relative(name):
    p = PurePosixPath(name)
    if p.is_absolute() or ".." in p.parts or p.as_posix() != name or not p.parts:
        raise ValueError(f"Invalid dependency file path {name}")
    return p


def unpack(path, prefix, expected, output):
    seen = set()
    with tarfile.open(path, "r|gz") as archive:
        for member in archive:
            root, _, name = member.name.partition("/")
            if name not in expected:
                continue
            if root != prefix or name in seen or not member.isfile():
                raise ValueError(f"Unexpected pinned archive entry {member.name}")
            data = archive.extractfile(member).read()
            digest, executable = expected[name]
            if sha(data) != digest or (executable is not None and bool(member.mode & 0o111) != executable):
                raise ValueError(f"Dependency differs from pin {name}")
            dest = output / safe_relative(name)
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(data)
            dest.chmod(0o755 if member.mode & 0o111 else 0o644)
            seen.add(name)
    if seen != expected.keys():
        raise ValueError(f"Missing pinned paths: {', '.join(sorted(expected.keys() - seen)[:5])}")


def verify(root, expected):
    found = set()
    for path in root.rglob("*"):
        if path.is_symlink() or not (path.is_file() or path.is_dir()):
            raise ValueError(f"Invalid materialized input {path}")
        if not path.is_file():
            continue
        name = path.relative_to(root).as_posix()
        if name not in expected:
            raise ValueError(f"Unexpected input {name}")
        digest, executable = expected[name]
        if sha(path.read_bytes()) != digest or (executable is not None and bool(path.stat().st_mode & 0o111) != executable):
            raise ValueError(f"Changed pinned input {name}")
        found.add(name)
    if found != expected.keys():
        raise ValueError("Materialized dependency tree is incomplete")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fabric-base", type=Path)
    parser.add_argument("--fabric-supplement", type=Path)
    parser.add_argument("--collide", type=Path)
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()

    metadata = json.loads((ROOT / "SOURCE.json").read_bytes())["public_dependencies"]
    fabric = metadata["fabric"]
    collide = metadata["collide"]
    fabric_files = {
        name: (item["sha256"], item["executable"])
        for name, item in fabric["paths"].items()
    }
    collide_files = {name: (digest, None) for name, digest in collide["files"].items()}
    expected = {
        **{"codework_shared/" + name: value for name, value in fabric_files.items()},
        **{"collide/" + name: value for name, value in collide_files.items()},
    }
    try:
        if args.verify:
            verify(DESTINATION, expected)
            print(f"Elastic source dependencies verified ({len(expected)} files)")
            return
        if not (args.fabric_base and args.fabric_supplement and args.collide):
            parser.error("Provide --fabric-base, --fabric-supplement, and --collide")
        if DESTINATION.exists() or DESTINATION.is_symlink():
            raise ValueError("third_party already exists; use a fresh source directory or --verify")
        if sha(args.collide.read_bytes()) != collide["archive_sha256"]:
            raise ValueError("Collide archive SHA-256 differs from SOURCE.json")
        with tempfile.TemporaryDirectory(prefix=".elastic-inputs-", dir=ROOT) as temporary:
            stage = Path(temporary) / "third_party"
            for pin, archive in (
                (fabric["base_pin"], args.fabric_base),
                (fabric["supplement_pin"], args.fabric_supplement),
            ):
                files = {name: fabric_files[name] for name, spec in fabric["paths"].items() if spec["pin"] == pin}
                unpack(archive, "cosm-fabriC-" + pin, files, stage / "codework_shared")
            unpack(args.collide, "collide-" + collide["version"], collide_files, stage / "collide")
            verify(stage, expected)
            stage.rename(DESTINATION)
        print(f"Prepared {len(fabric_files)} fabriC and {len(collide_files)} Collide source inputs")
    except (KeyError, OSError, tarfile.TarError, ValueError) as error:
        parser.exit(1, f"Elastic dependency verification failed: {error}\n")


if __name__ == "__main__":
    main()
