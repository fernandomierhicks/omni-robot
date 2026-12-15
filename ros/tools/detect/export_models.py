"""Export the object detectors (omni_perception objects, design.md 4.16) to ONNX, on Windows in the omni-detect venv.

The robot runs the detectors as ONNX through onnxruntime (its CPU) and the PC's detect_server.py runs the same files on
its GPU (DirectML), so neither needs torch or Ultralytics: only this export does. The class names travel in the ONNX
file's metadata ("names"), and a sidecar <name>.json records where the model came from.

Models (Ultralytics, AGPL-3.0: fine for this robot, not to be distributed; no training here, the classes they ship):
  yolov8{n,s,m,l,x}-oiv7   Open Images V7: 600 classes (Footwear, Boot, Toy, Teddy bear, Ball, Table, Coffee table,
                           Chair, Couch, Bed, Person, Man, Woman, Boy, Girl, ...). The default set (Fernando, Dec 14:
                           "larger no-training sets"; COCO has no shoe)
  yolo11{n,s,m,l,x}        COCO: 80 classes, more accurate on those (person, chair, couch, bed, dining table, tv, ...)

    C:\\Users\\ferna\\.venvs\\omni-detect\\Scripts\\python.exe ros/tools/detect/export_models.py              # the defaults
    ... export_models.py yolov8x-oiv7 yolo11s --imgsz 640
    ... export_models.py --wsl                  # also copy them into WSL's ~/.omni_robot/models (the sim's stack)

Out: %USERPROFILE%\\.omni_robot\\models\\<name>.onnx (+ .json), or $OMNI_MODEL_DIR.
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

DEFAULT = ("yolov8s-oiv7", "yolo11s", "yolov8m-oiv7")  # the node's two (objects_node MODELS) and a bigger one for the GPU
FAMILIES = {"oiv7": "Open Images V7 (600 classes)", "coco": "COCO (80 classes)"}
WSL_DISTRO = "Ubuntu-24.04"


def model_dir() -> Path:
    return Path(os.environ.get("OMNI_MODEL_DIR") or Path.home() / ".omni_robot" / "models")


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def export(name: str, imgsz: int, out: Path, work: Path) -> Path:
    from ultralytics import YOLO
    import onnx
    work.mkdir(parents=True, exist_ok=True)
    cwd = os.getcwd()
    os.chdir(work)                                   # Ultralytics downloads the .pt into the working directory
    try:
        t = time.time()
        m = YOLO(f"{name}.pt")
        f = Path(m.export(format="onnx", imgsz=imgsz, opset=17, simplify=True, dynamic=False, half=False)).resolve()
    finally:
        os.chdir(cwd)
    out.mkdir(parents=True, exist_ok=True)
    dst = out / f"{name}.onnx"
    shutil.copyfile(f, dst)
    mo = onnx.load(str(dst), load_external_data=False)
    meta = {p.key: p.value for p in mo.metadata_props}
    names = ast.literal_eval(meta.get("names", "{}"))
    shape = [d.dim_value for d in mo.graph.output[0].type.tensor_type.shape.dim]
    side = dict(name=name, family="oiv7" if name.endswith("-oiv7") else "coco", format="yolov8", imgsz=imgsz,
                classes=len(names), output=shape, source=f"Ultralytics {name}.pt (ultralytics "
                f"{__import__('ultralytics').__version__}), exported {time.strftime('%Y-%m-%d')}",
                licence="AGPL-3.0 (Ultralytics)", sha256=sha256(dst), bytes=dst.stat().st_size)
    (out / f"{name}.json").write_text(json.dumps(side, indent=1))
    print(f"{name}: {len(names)} classes, output {shape}, {dst.stat().st_size / 1e6:.1f} MB, "
          f"{time.time() - t:.0f} s -> {dst}", flush=True)
    return dst


def copy_to_wsl(files: list) -> None:
    """Into WSL's ~/.omni_robot/models through its /mnt/c (WSL has no DNS, so it can't fetch them itself)."""
    for f in files:
        src = "/mnt/" + str(f.resolve()).replace(":", "").replace("\\", "/")
        src = src[:5] + src[5].lower() + src[6:]
        for p in (src, src[:-5] + ".json"):
            subprocess.run(["wsl.exe", "-d", WSL_DISTRO, "--", "bash", "-c",
                            f'mkdir -p ~/.omni_robot/models && cp "{p}" ~/.omni_robot/models/'], check=True)
        print(f"{f.name}: copied into WSL's ~/.omni_robot/models", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help=f"Ultralytics model names (default: {', '.join(DEFAULT)})")
    ap.add_argument("--imgsz", type=int, default=640, help="the input size, px (640: what they were trained at)")
    ap.add_argument("--wsl", action="store_true", help="also copy them into WSL's ~/.omni_robot/models")
    ap.add_argument("--work", default=str(Path.home() / ".omni_robot" / "ultralytics"), help="where the .pt files go")
    a = ap.parse_args()
    out = model_dir()
    files = [export(n, a.imgsz, out, Path(a.work)) for n in (a.names or DEFAULT)]
    if a.wsl:
        copy_to_wsl(files)


if __name__ == "__main__":
    sys.exit(main())
