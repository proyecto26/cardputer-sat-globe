# /// script
# requires-python = ">=3.10"
# dependencies = ["mpy-cross==1.27.0.post2"]
# ///
"""Compile src/ into flash/, the files that go on the Cardputer.

    uv run tools/build.py            # write flash/
    uv run tools/build.py --check    # fail if flash/ is out of date

The .mpy format has to match the firmware: this mpy-cross makes v6.3 files,
for the MicroPython 1.27 in UIFlow 2.0.
"""

import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def build(out: Path) -> None:
    (out / "apps").mkdir(parents=True, exist_ok=True)
    for src in sorted((ROOT / "src").glob("*.py")):
        # -s keeps local paths out of the file, so builds are reproducible.
        subprocess.run(["mpy-cross", "-march=xtensawin", "-s", src.name, "-o", str(out / (src.stem + ".mpy")), str(src)],
                       check=True)
    (out / "apps" / "sat_globe.py").write_bytes((ROOT / "src" / "apps" / "sat_globe.py").read_bytes())


def tree(d: Path) -> dict:
    return {str(f.relative_to(d)): f.read_bytes() for f in d.rglob("*") if f.is_file()}


if "--check" in sys.argv:
    with tempfile.TemporaryDirectory() as tmp:
        build(Path(tmp))
        if tree(Path(tmp)) != tree(ROOT / "flash"):
            sys.exit("flash/ is out of date: run  uv run tools/build.py")
    print("flash/ is up to date")
else:
    build(ROOT / "flash")
    for name, data in sorted(tree(ROOT / "flash").items()):
        print("{:>7} bytes  flash/{}".format(len(data), name))
