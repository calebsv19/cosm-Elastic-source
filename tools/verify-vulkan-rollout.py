#!/usr/bin/env python3
import argparse
import re
import struct
from pathlib import Path


def version(path: Path) -> tuple[int, int, int]:
    text = path.read_text(encoding="utf-8").strip()
    match = re.fullmatch(r"(\d+)\.(\d+)\.(\d+)", text)
    if not match:
        raise SystemExit(f"invalid version: {path}: {text!r}")
    return tuple(int(part) for part in match.groups())


def bmp_size(path: Path) -> tuple[int, int]:
    data = path.read_bytes()
    if len(data) < 26 or data[:2] != b"BM":
        raise SystemExit(f"invalid BMP capture: {path}")
    width, height = struct.unpack_from("<ii", data, 18)
    if width <= 0 or height == 0:
        raise SystemExit(f"invalid BMP dimensions: {path}: {width}x{height}")
    return width, abs(height)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--shared-root", type=Path, required=True)
    parser.add_argument("--initial-capture", type=Path)
    parser.add_argument("--resized-capture", type=Path)
    args = parser.parse_args()

    root = args.shared_root.resolve()
    runtime = version(root / "vk_runtime/VERSION")
    renderer = version(root / "vk_renderer/VERSION")
    if runtime < (0, 6, 0):
        raise SystemExit(f"vk_runtime >= 0.6.0 required, found {runtime}")
    if renderer < (1, 3, 1):
        raise SystemExit(f"vk_renderer >= 1.3.1 required, found {renderer}")

    if args.initial_capture or args.resized_capture:
        if not args.initial_capture or not args.resized_capture:
            raise SystemExit("both capture paths are required")
        initial = bmp_size(args.initial_capture)
        resized = bmp_size(args.resized_capture)
        if initial == resized:
            raise SystemExit(f"capture dimensions did not change: {initial}")
        print(
            "connected mechanics Vulkan captures: "
            f"initial={initial[0]}x{initial[1]} resized={resized[0]}x{resized[1]}"
        )

    print(
        "connected mechanics Vulkan rollout contract: "
        f"shared_root={root} vk_runtime={'.'.join(map(str, runtime))} "
        f"vk_renderer={'.'.join(map(str, renderer))}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
