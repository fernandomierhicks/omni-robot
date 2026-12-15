"""The objects node's link to the PC's GPU (design.md 4.16; ros/tools/detect/detect_server.py is the other end). ROS-free.

The node listens on a port; the PC's server dials in (in the sim, through WSL's localhost; on the robot, from the main
PC over Wi-Fi: the PC calls out, so no firewall rule on Windows). One frame at a time, line-delimited JSON with the
JPEG after its header:

  server -> node   {"hello": 1, "provider", "device", "models": [names it has], "loaded": [names warm], "pid"}
  node -> server   {"seq", "models": [names], "min_score", "nms_iou", "bytes": n}\\n + n bytes of JPEG (rgb)
  server -> node   {"seq", "ms": {model: ms}, "total_ms", "dets": {model: [[x0, y0, x1, y1, score, label, [alts]]]},
                    "error"?}

A model's first frame on a connection may take `load_timeout` (the server loads it and builds its GPU kernels; hello's
"loaded" lists the ones it already has). Any other request that fails or takes longer than `timeout` drops the link (the node runs the frame on its own CPU meanwhile);
the server dials again. Nothing that stops the robot waits on it (design.md 4.10).

In the sim the node can start the server on Windows itself, through WSL's interop: OMNI_WIN_DETECT_PY (the omni-detect
venv's python) and OMNI_WIN_DETECT (detect_server.py's Windows path), which ros/omni.sh exports.
"""

from __future__ import annotations

import json
import os
import socket
import subprocess
import threading
import time

from omni_perception.objects import Det

PORT = int(os.environ.get("OMNI_DETECT_PORT", 9886))


class Reader:
    """buffered line / exact reads on a socket (recv one byte at a time is slow for big replies)"""

    def __init__(self, s):
        self.s, self.buf = s, bytearray()

    def _fill(self):
        chunk = self.s.recv(1 << 16)
        if not chunk:
            raise ConnectionError("detect link closed")
        self.buf += chunk

    def line(self) -> dict:
        while True:
            i = self.buf.find(b"\n")
            if i >= 0:
                out = bytes(self.buf[:i])
                del self.buf[:i + 1]
                return json.loads(out)
            self._fill()

    def exact(self, n: int) -> bytes:
        while len(self.buf) < n:
            self._fill()
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out


def dets_from(rows) -> list:
    return [Det(float(r[0]), float(r[1]), float(r[2]), float(r[3]), float(r[4]), str(r[5]),
                tuple(r[6]) if len(r) > 6 else ()) for r in rows]


def dets_to(dets) -> list:
    return [[round(d.x0, 1), round(d.y0, 1), round(d.x1, 1), round(d.y1, 1), round(d.score, 4), d.label,
             list(d.alts)] for d in dets]


class DetectLink:
    """The node's end. ready: a server is connected. detect(jpeg, models, min_score, nms_iou) -> ({model: [Det]},
    {model: ms}, total ms round trip) or raises OSError (the link is then down until the server dials again)."""

    def __init__(self, port: int = PORT, timeout: float = 1.0, log=None, start_server: bool = True,
                 bind: str = "0.0.0.0", load_timeout: float = 20.0):
        self.port, self.timeout, self.log = port, timeout, log or (lambda m: None)
        self.load_timeout = load_timeout
        self.warm = set()               # models the connected server has already run (a cold one gets load_timeout)
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((bind, port))
        self.srv.listen(1)
        self.conn, self.rd, self.hello = None, None, {}
        self.lock = threading.Lock()
        self.seq = 0
        self.proc = None
        self.n_ok, self.n_fail, self.last_error = 0, 0, ""
        self.t_up = None
        self.closed = False
        py, script = os.environ.get("OMNI_WIN_DETECT_PY"), os.environ.get("OMNI_WIN_DETECT")
        if start_server and py and script and os.path.exists(py):
            out = open(f"/tmp/detect_server_{port}.log", "w")
            self.proc = subprocess.Popen([py, "-u", script, "--robot", "localhost", "--port", str(port)],
                                         stdout=out, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
            self.log(f"detect: the PC's GPU server starting on Windows (port {port}, log /tmp/detect_server_{port}.log)")
        threading.Thread(target=self._accept, daemon=True).start()

    @property
    def ready(self) -> bool:
        return self.conn is not None

    def _accept(self):
        while not self.closed:
            try:
                conn, addr = self.srv.accept()
            except OSError:
                return
            try:
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.settimeout(10.0)
                rd = Reader(conn)
                hello = rd.line()
                if not hello.get("hello"):
                    raise ConnectionError(f"not a detect server: {hello}")
                conn.settimeout(self.timeout)
            except (OSError, ValueError, ConnectionError) as e:
                self.log(f"detect: a connection from {addr[0]} failed ({e})")
                conn.close()
                continue
            with self.lock:
                if self.conn is not None:
                    try:
                        self.conn.close()
                    except OSError:
                        pass
                self.conn, self.rd, self.hello, self.t_up = conn, rd, dict(hello, addr=addr[0]), time.monotonic()
                self.warm = set(hello.get("loaded", []))
            self.log(f"detect: the PC's server is up ({addr[0]}, {hello.get('provider')}, {hello.get('device', '')}; "
                     f"models {', '.join(hello.get('models', []))})")

    def drop(self, why: str):
        with self.lock:
            if self.conn is not None:
                try:
                    self.conn.close()
                except OSError:
                    pass
            self.conn, self.rd = None, None
        self.last_error = why
        self.n_fail += 1
        self.log(f"detect: the PC's server dropped ({why}); detecting here until it dials again")

    def detect(self, jpeg: bytes, models, min_score: float, nms_iou: float):
        with self.lock:
            conn, rd = self.conn, self.rd
        if conn is None:
            raise OSError("no server")
        self.seq += 1
        t = time.perf_counter()
        head = dict(seq=self.seq, models=list(models), min_score=float(min_score), nms_iou=float(nms_iou),
                    bytes=len(jpeg))
        cold = [m for m in models if m not in self.warm]
        try:
            if cold:        # the server loads a model and builds its GPU kernels on its first frame: a second or two
                conn.settimeout(max(self.timeout, self.load_timeout))
            conn.sendall((json.dumps(head) + "\n").encode() + jpeg)
            while True:
                rep = rd.line()
                if rep.get("seq") == self.seq:
                    break
            if cold:
                conn.settimeout(self.timeout)
        except (OSError, ValueError, ConnectionError) as e:
            self.drop(str(e) or type(e).__name__)
            raise OSError(f"detect link: {e}") from e
        self.warm.update(k for k in (rep.get("dets") or {}))
        if rep.get("error"):
            self.last_error = str(rep["error"])
            raise OSError(f"detect server: {rep['error']}")
        self.n_ok += 1
        return ({k: dets_from(v) for k, v in (rep.get("dets") or {}).items()}, rep.get("ms") or {},
                1000.0 * (time.perf_counter() - t))

    def status(self) -> dict:
        h = self.hello if self.ready else {}
        return dict(up=self.ready, provider=h.get("provider"), device=h.get("device"), addr=h.get("addr"),
                    models=h.get("models"), ok=self.n_ok, failed=self.n_fail, error=self.last_error or None,
                    port=self.port)

    def close(self):
        self.closed = True
        for s in (self.conn, self.srv):
            try:
                if s is not None:
                    s.close()
            except OSError:
                pass
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
