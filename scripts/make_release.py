#!/usr/bin/env python3
"""Package a release: everything needed to make, flash and test one drone and one band, in one zip.

    python3 scripts/make_release.py v0.1.0

It rebuilds the firmware in Espressif's container (docker, espressif/idf:v5.4) and expects the CAD and PCB outputs to
be current (python3 hardware/cad/build.py; scripts/pcb_release.py). Output: release/hand-drone-<version>.zip
(not committed; attach it to the GitHub release).
"""
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
VERSION = sys.argv[1] if len(sys.argv) > 1 else "v0.1.0"
NAME = f"hand-drone-{VERSION}"
OUT = ROOT / "release" / NAME
IDF = "espressif/idf:v5.4"
PRINTS = ["frame", "canopy", "foot-tpu", "band-base", "band-lid", "band-button"]


def build_firmware(app: str) -> Path:
    fw = ROOT / "firmware"
    subprocess.run(["docker", "run", "--rm", "-v", f"{fw}:/project", "-w", f"/project/{app}", IDF,
                    "sh", "-c", "idf.py build && idf.py merge-bin -o merged.bin"], check=True, capture_output=True)
    return fw / app / "build"


def main() -> None:
    if OUT.exists():
        shutil.rmtree(OUT)
    (OUT / "boards").mkdir(parents=True)
    for b in ("band", "link"):
        src, dst = ROOT / "hardware/pcb" / b, OUT / "boards" / b
        dst.mkdir()
        for f in (src / "fab").iterdir():
            if f.suffix in (".zip", ".csv", ".pdf") and f.name not in ("bom.csv", "placement.csv"):
                shutil.copy2(f, dst / f.name)
        shutil.copy2(src / "export" / f"{b}.step", dst / f"{b}.step")
    (OUT / "print").mkdir()
    for p in PRINTS:
        shutil.copy2(ROOT / "hardware/cad/export" / f"{p}.3mf", OUT / "print" / f"{p}.3mf")
        shutil.copy2(ROOT / "hardware/cad/drawings" / f"{p}.pdf", OUT / "print" / f"{p}-drawing.pdf")
    (OUT / "cad").mkdir()
    for f in (ROOT / "hardware/cad/export").glob("*.step"):
        shutil.copy2(f, OUT / "cad" / f.name)
    (OUT / "firmware").mkdir()
    for app in ("band", "link"):
        b = build_firmware(app)
        d = OUT / "firmware" / app
        d.mkdir()
        shutil.copy2(b / "merged.bin", d / f"{app}-merged.bin")  # flash at 0x0: esptool.py write_flash 0x0 <file>
        shutil.copy2(b / f"hand_drone_{app}.bin", d / f"hand_drone_{app}.bin")
        shutil.copy2(b / "flasher_args.json", d / "flasher_args.json")
    shutil.copytree(ROOT / "firmware/ardupilot", OUT / "firmware/ardupilot")
    shutil.copytree(ROOT / "hardware/bom", OUT / "bom")
    shutil.copytree(ROOT / "docs", OUT / "docs", ignore=shutil.ignore_patterns("images"))
    shutil.copytree(ROOT / "spec", OUT / "spec", ignore=shutil.ignore_patterns("tools", "reference"))
    for f in ("LICENSE", "README.md", "PLAN.md", "RELEASE_NOTES.md"):
        shutil.copy2(ROOT / f, OUT / f)
    z = ROOT / "release" / f"{NAME}.zip"
    with zipfile.ZipFile(z, "w", zipfile.ZIP_DEFLATED) as zf:
        for f in sorted(OUT.rglob("*")):
            if f.is_file():
                zf.write(f, f.relative_to(OUT.parent))
    n = sum(1 for f in OUT.rglob("*") if f.is_file())
    print(f"{z.relative_to(ROOT)}: {n} files, {z.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
