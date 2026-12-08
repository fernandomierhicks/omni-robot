"""The D435's frames over a TCP stream (Dec 6): characterization/arm/d435_bridge.py reads the camera on the computer it
is plugged into (the arm bench's Windows side: WSL has no USB passthrough there) and realsense_node (source:=tcp:...)
publishes them in ROS as if the camera were local. No ROS, no numpy: the bridge imports this file on its own.

One message per frame:
    b"D435" | uint32 header length | uint32 depth length | uint32 colour length (0: none)   (little-endian)
    header  JSON: w, h (the depth image's, px), fx, fy, cx, cy (its intrinsics), serial, fps, n (frame count),
            usb (the camera's USB type, "3.2" / "2.1"), aligned (true: the colour is registered to the depth, the same
            w x h and intrinsics)
    depth   h x w uint16, millimetres (the D435's 1 mm depth unit), row-major
    colour  h x w x 3 rgb8 (registered to the depth), or nothing
"""

from __future__ import annotations

import json
import struct

MAGIC = b"D435"
_HEAD = struct.Struct("<4sIII")
MAX_PART = 16 * 1024 * 1024          # bytes: a part bigger than this is a broken stream, not a frame


def pack(meta: dict, depth: bytes, color: bytes | None = None) -> bytes:
    h = json.dumps(meta, separators=(",", ":")).encode()
    c = color or b""
    return _HEAD.pack(MAGIC, len(h), len(depth), len(c)) + h + depth + c


def _exact(read, n: int) -> bytes:
    out = bytearray()
    while len(out) < n:
        b = read(n - len(out))
        if not b:
            raise ConnectionError("the D435 bridge closed the stream")
        out += b
    return bytes(out)


def read_frame(read) -> tuple[dict, bytes, bytes | None]:
    """(meta, depth, colour or None) from a stream; read(n) returns up to n bytes, b"" at its end (a socket's recv, a
    file's read)."""
    magic, nh, nd, nc = _HEAD.unpack(_exact(read, _HEAD.size))
    if magic != MAGIC or max(nh, nd, nc) > MAX_PART:
        raise ValueError(f"not a D435 frame (magic {magic!r}, parts {nh} / {nd} / {nc} bytes)")
    meta = json.loads(_exact(read, nh))
    depth = _exact(read, nd)
    color = _exact(read, nc) if nc else None
    w, h = int(meta["w"]), int(meta["h"])
    if nd != 2 * w * h or (color is not None and nc != 3 * w * h):
        raise ValueError(f"frame {meta.get('n')}: {nd} depth / {nc} colour bytes for {w} x {h}")
    return meta, depth, color
