"""The objects node's detectors on the main PC's GPU (design.md 4.16; omni_perception detect_link.py is the robot's end).

Runs on Windows in the omni-detect venv (onnxruntime-directml: any DX12 GPU). It dials the robot's objects node (the
node listens; the PC calls out, so Windows needs no firewall rule), says which models it has, then answers frames:
the same omni_perception.objects code as the robot's CPU, on DirectML. If the node goes away it dials again.

    C:\\Users\\ferna\\.venvs\\omni-detect\\Scripts\\python.exe ros/tools/detect/detect_server.py --robot localhost   # the sim
    ... detect_server.py --robot omni-cam.local --port 9886                                                 # the robot

In the sim the objects node starts it itself through WSL's interop (OMNI_WIN_DETECT_PY, from ros/omni.sh). Models:
%USERPROFILE%\\.omni_robot\\models (export_models.py). One server per node (one port per camera).
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "src" / "omni_perception"))

from omni_perception import objects as ob  # noqa: E402
from omni_perception.detect_link import PORT, Reader, dets_to  # noqa: E402

PROVIDERS = ("DmlExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider")


def model_dir() -> Path:
    return Path(os.environ.get("OMNI_MODEL_DIR") or Path.home() / ".omni_robot" / "models")


def device_name() -> str:
    try:
        import subprocess
        out = subprocess.run(["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"], capture_output=True,
                             text=True, timeout=5).stdout.strip()
        return out.splitlines()[0] if out else ""
    except (OSError, ValueError, IndexError, Exception):         # noqa: BLE001 (a name is a nicety)
        return ""


class Models:
    def __init__(self, threads: int):
        self.threads, self.loaded = threads, {}

    def have(self) -> list:
        return sorted(p.stem for p in model_dir().glob("*.onnx"))

    def get(self, name: str) -> ob.Detector:
        if name not in self.loaded:
            path = model_dir() / f"{name}.onnx"
            if not path.exists():
                raise FileNotFoundError(f"no model {name} on the PC ({path}): export_models.py {name}")
            t = time.time()
            det = ob.Detector(path, threads=self.threads, providers=PROVIDERS)
            det.detect(np.zeros((270, 480, 3), np.uint8))           # the GPU's first run builds its kernels
            self.loaded[name] = det
            print(f"{name}: loaded on {det.provider} in {time.time() - t:.1f} s ({len(det.names)} classes)",
                  flush=True)
        return self.loaded[name]


def serve_once(host: str, port: int, models: Models, device: str) -> None:
    import cv2
    s = socket.create_connection((host, port), timeout=3.0)
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    s.settimeout(None)
    import onnxruntime as ort
    prov = next((p for p in PROVIDERS if p in ort.get_available_providers()), "CPUExecutionProvider")
    s.sendall((json.dumps(dict(hello=1, provider=prov.replace("ExecutionProvider", ""), device=device,
                               models=models.have(), loaded=sorted(models.loaded), pid=os.getpid())) + "\n").encode())
    print(f"connected to {host}:{port} ({prov}, {device or 'GPU'})", flush=True)
    rd = Reader(s)
    n, t0 = 0, time.time()
    while True:
        head = rd.line()
        jpeg = rd.exact(int(head["bytes"]))
        rep = dict(seq=head["seq"], ms={}, dets={})
        t = time.perf_counter()
        try:
            bgr = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                raise ValueError("not a JPEG")
            rgb = np.ascontiguousarray(bgr[:, :, ::-1])
            for name in head.get("models", []):
                det = models.get(name)
                det.min_score, det.nms_iou = float(head.get("min_score", 0.25)), float(head.get("nms_iou", 0.5))
                rep["dets"][name] = dets_to(det.detect(rgb))
                rep["ms"][name] = round(det.ms, 2)
        except Exception as e:                                       # noqa: BLE001 (the node falls back to its CPU)
            rep["error"] = f"{type(e).__name__}: {e}"
        rep["total_ms"] = round(1000 * (time.perf_counter() - t), 2)
        s.sendall((json.dumps(rep) + "\n").encode())
        n += 1
        if n % 500 == 0:
            print(f"{n} frames, {n / (time.time() - t0):.1f} a second, last {rep['total_ms']:.1f} ms", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default="localhost", help="the objects node's host")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--threads", type=int, default=2, help="CPU threads (the CPU provider's, and the pre/post work)")
    a = ap.parse_args()
    models = Models(a.threads)
    device = device_name()
    print(f"models in {model_dir()}: {', '.join(models.have()) or 'none (export_models.py)'}", flush=True)
    waiting = False
    while True:
        try:
            serve_once(a.robot, a.port, models, device)
        except (OSError, ConnectionError, ValueError) as e:
            if not waiting:
                print(f"waiting for the objects node on {a.robot}:{a.port} ({e})", flush=True)
            waiting = True
            time.sleep(1.0)
            continue
        waiting = False


if __name__ == "__main__":
    main()
