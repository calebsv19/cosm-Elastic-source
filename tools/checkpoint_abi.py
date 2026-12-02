"""Conservative source/ABI compatibility identity for trusted-local exact checkpoints."""
from pathlib import Path
import hashlib
import platform
root = Path(__file__).resolve().parents[1]
h = hashlib.sha256()
h.update((platform.system()+"/"+platform.machine()).encode())
for base in ("include", "src", "third_party/codework_shared/core"):
    for path in sorted((root / base).rglob("*")):
        if path.is_file() and path.suffix in (".h", ".c"):
            h.update(str(path.relative_to(root)).encode() + b"\0" + path.read_bytes())
print(h.hexdigest())
