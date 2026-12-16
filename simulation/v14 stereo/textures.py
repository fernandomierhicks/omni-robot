"""Photographed surfaces for the stereo study (Dec 15): v11's home textured from real photographs, not patterns.

A passive stereo pair lives on surface texture, so the study's answer is only as good as the texture it renders. v11's
home_textures are generated patterns (est) and the home's main floor is v11's plain floor_wood grid. Here the floors,
rug, wood and upholstery take Poly Haven's CC0 photographed diffuse (albedo) maps, each repeating at its own measured size
(the asset's "dimensions"), so a camera pixel integrates the texture a real one would. As in v11, each keeps its material's
mean colour (home.MATERIALS), so only the detail changes.

The diffuse maps are de-lit (no shading of the weave, folds, seams or cushion edges a real sofa has), so the fabrics here
are the hard case. Contrast at the ~2.5 mm a pixel covers at 1 m (high-pass rms, see contrast()): carpet 20 %, wood
furniture 15-20 %, hardwood 6 %, painted plaster 2.7 %, upholstery 0.7-2.3 %, plain cotton 0.1 % (v11's: wall 1.2 %,
wood 5.5 %, fabrics ~2 %, rug 1.9 %, the main floor ~0).

The photographs are downloaded once (fetch(): https://api.polyhaven.com/files/<asset>, CC0) into PHOTO_DIR, outside
Dropbox; the textures made from them go to assets/tex here (small, regenerated when missing).
"""

from __future__ import annotations

import json
import re
import urllib.request
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
PHOTO_DIR = Path.home() / "omni_assets" / "polyhaven"
TEX_DIR = HERE / "assets" / "tex"
VERSION = 1

# material -> (Poly Haven asset, its size m (the asset's dimensions), texture px)
PHOTOS = {
    "floor": ("wood_floor", 1.70, 2048),              # the house's hardwood (v11's floor_wood grid otherwise)
    "hm_den_floor": ("wood_floor", 1.70, 2048),
    "hm_rug": ("dirty_carpet", 0.60, 1024),
    "hm_wall": ("painted_plaster_wall", 2.00, 2048),
    "hm_wood": ("wood_table_001", 1.50, 2048),
    "hm_wood_dark": ("dark_wood", 2.00, 2048),
    "hm_fabric": ("velour_velvet", 0.28, 512),
    "hm_fabric2": ("poly_wool_herringbone", 0.27, 512),
    "hm_fabric3": ("knitted_fleece", 0.27, 512),
    "hm_bedding": ("stretch_poplin", 0.29, 512),
    "hm_blanket": ("rough_linen", 0.27, 512),
}
FLOOR_RGB = (0.55, 0.42, 0.30)                        # the main floor's mean colour: mid oak (est)


def fetch(asset: str) -> Path:
    """The asset's 2k diffuse JPG in PHOTO_DIR (downloaded when missing)."""
    path = PHOTO_DIR / f"{asset}_diff_2k.jpg"
    if not path.exists():
        PHOTO_DIR.mkdir(parents=True, exist_ok=True)
        req = lambda u: urllib.request.Request(u, headers={"User-Agent": "omni-sim-texture-fetch"})  # noqa: E731
        with urllib.request.urlopen(req(f"https://api.polyhaven.com/files/{asset}")) as r:
            url = json.load(r)["Diffuse"]["2k"]["jpg"]["url"]
        with urllib.request.urlopen(req(url)) as r:
            path.write_bytes(r.read())
    return path


def texture(material: str, rgba) -> Path:
    """The PNG for material: the photograph's luminance detail times the material's mean colour, at PHOTOS' px."""
    asset, _, n = PHOTOS[material]
    TEX_DIR.mkdir(parents=True, exist_ok=True)
    path = TEX_DIR / f"{material}_{asset}_v{VERSION}.png"
    if not path.exists():
        im = Image.open(fetch(asset)).convert("L").resize((n, n), Image.LANCZOS)
        t = np.asarray(im, np.float32)
        t /= float(t.mean())
        img = np.clip(t[..., None] * np.asarray(rgba[:3], np.float32)[None, None, :], 0, 1)
        tmp = path.with_suffix(".tmp.png")
        Image.fromarray((img * 255 + 0.5).astype(np.uint8)).save(tmp)
        tmp.replace(path)
    return path


def photo_xml(xml: str, materials: dict | None = None) -> str:
    """xml (v11 build_xml with home_textures on) with PHOTOS' materials drawn from the photographs."""
    if materials is None:
        import home
        materials = home.MATERIALS
    for mat, (asset, size, _) in PHOTOS.items():
        rgba = FLOOR_RGB if mat == "floor" else materials[mat][0]
        tex = "floor_wood" if mat == "floor" else f"tex_{mat}"
        f = texture(mat, rgba).as_posix()
        xml, n = re.subn(rf'<texture name="{tex}" type="2d" file="[^"]*"/>', f'<texture name="{tex}" type="2d" file="{f}"/>',
                         xml)
        if n != 1:
            raise ValueError(f"photo_xml: no texture {tex} in the model")
        rep = 1.0 / size
        xml = re.sub(rf'(<material name="{mat}" texture="{tex}"[^>]*?)texrepeat="[^"]*"', rf'\1texrepeat="{rep:.4g} {rep:.4g}"',
                     xml)
    return xml


def contrast(t: np.ndarray, size_m: float, mm: float = 2.5) -> float:
    """high-pass rms contrast of texture t (size_m across) sampled at mm per px (what a pixel integrates)"""
    import cv2
    n = int(round(size_m * 1000 / mm))
    y = cv2.resize(t.astype(np.float32), (n, n), interpolation=cv2.INTER_AREA)
    y = y / y.mean()
    return float((y - cv2.GaussianBlur(y, (0, 0), 4)).std())


if __name__ == "__main__":
    for mat, (asset, size, _) in PHOTOS.items():
        t = np.asarray(Image.open(fetch(asset)).convert("L"), np.float32)
        print(f"{mat:14s} {asset:24s} {size:4.2f} m  contrast at 2.5 mm/px {100 * contrast(t, size):5.1f} %")
