"""Fetch just WispyFire from NVIDIA's versioned Extensions Samples ZIP."""

import hashlib
import urllib.request
import zlib
from pathlib import Path

URL = "https://d4i3qtqj3r0z5.cloudfront.net/Extensions_Samples_NVD%4010010.zip"
# Assets/Extensions/Samples/Flow/105.1/presets/Fire/WispyFire.usda
# Raw DEFLATE member after the local ZIP header, filename and extra fields.
OFFSET = 202482168 + 30 + 64 + 32
SIZE = 1822
DIGEST = "64b111df348d2c235414777c55eeef1d137c754b730fc008b3123c8676aac487"
PRESET = Path(__file__).resolve().parents[1] / "runs/level3/assets/WispyFire.usda"


def ensure_preset():
    if PRESET.is_file() and hashlib.sha256(PRESET.read_bytes()).hexdigest() == DIGEST:
        return PRESET
    request = urllib.request.Request(
        URL, headers={"Range": f"bytes={OFFSET}-{OFFSET + SIZE - 1}"}
    )
    with urllib.request.urlopen(request, timeout=30) as response:
        if response.status != 206:
            raise RuntimeError("NVIDIA archive server did not support range requests")
        data = zlib.decompress(response.read(SIZE), -15)
    if hashlib.sha256(data).hexdigest() != DIGEST:
        raise RuntimeError("Unexpected NVIDIA WispyFire preset checksum")
    PRESET.parent.mkdir(parents=True, exist_ok=True)
    PRESET.write_bytes(data)
    return PRESET


if __name__ == "__main__":
    print(ensure_preset())
