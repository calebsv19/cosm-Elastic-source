"""Build the Elastic Live 3D library from the verified desktop source inputs."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="clang")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if not args.output.is_absolute():
        parser.error("--output must be absolute")

    metadata = json.loads((ROOT / "SOURCE.json").read_bytes())
    shared = ROOT / "third_party/codework_shared/core"
    collide = ROOT / "third_party/collide"
    cloth = ROOT / "src/cloth3d"
    sources = (
        sorted((ROOT / "src/contact3d").glob("*.c"))
        + sorted((ROOT / "src/scheduled3d").glob("*.c"))
        + [cloth / ("cloth3d_" + name + ".c") for name in
           ("energy", "source", "world", "solver", "tick", "checkpoint", "external")]
        + [collide / name for name in metadata["public_dependencies"]["collide"]["c_sources"]]
        + sorted((shared / "core_sim/src").glob("*.c"))
    )
    include = [ROOT / "include", collide / "src"] + [
        shared / name / "include"
        for name in ("core_base", "core_mesh_asset", "core_object", "core_units", "core_sim")
    ]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".live3d-", dir=args.output.parent) as temporary:
        output = Path(temporary) / args.output.name
        subprocess.run(
            [
                args.compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", "-fPIC",
                "-dynamiclib", "-Wl,-install_name,@rpath/" + args.output.name,
                *["-I" + str(path) for path in include], *map(str, sources),
                "-lm", "-o", str(output),
            ],
            check=True,
        )
        if output.stat().st_size > 4194304:
            raise ValueError("Source-built Live 3D library exceeds the runtime admission size")
        seal = output.with_suffix(".sha256")
        seal.write_text(f"{hashlib.sha256(output.read_bytes()).hexdigest()}  {output.name}\n")
        output.replace(args.output)
        seal.replace(args.output.with_suffix(".sha256"))


if __name__ == "__main__":
    main()
