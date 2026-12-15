"""The home's surfaces as the cameras see them (Dec 10, design.md 4.15): textures for home.MATERIALS when
SimParams.home_textures is on (the bridge's textures:=true, on with the VIO pair by default).

The plain home draws every wall, cabinet and sofa in one flat colour: a feature tracker finds nothing on them, so the
VIO pair would starve where a real house gives it painted-wall mottling, wood grain, fabric weave, tile grout, panel
edges and speckled counters. Each texture keeps its material's mean colour (home.MATERIALS' rgba), so the lidar, the
depth and every colour threshold see the same average surface; only the detail is new. All are generated once into
assets/home_tex (PNG, seeded: the same on every machine) and repeat per metre (texuniform), so 1 px is ~1-2 mm.
How strong each is (contrast) is est: real painted walls are the weakest (a few %), and the walls' blemishes and
switch plates are sparse, so a bare wall stays hard, as it is for a real tracker.
"""

from __future__ import annotations

import numpy as np
from PIL import Image

from assets import ASSET_DIR, _smooth_noise

TEX_DIR = ASSET_DIR / "home_tex"
VERSION = 1                       # bump to regenerate (the files are reused while their name matches)


def _wall(rng, n=1024):
    """Painted drywall: roller stipple, low-frequency shading, a few scuffs and switch plates (est)."""
    t = 1.0 + 0.05 * (_smooth_noise(rng, n, n, 64) - 0.5) + 0.035 * (_smooth_noise(rng, n, n, 4) - 0.5)
    t += 0.02 * (rng.random((n, n)).astype(np.float32) - 0.5)
    for _ in range(10):                                   # scuffs
        y, x = rng.integers(0, n - 40, 2)
        h, w = rng.integers(3, 14), rng.integers(10, 40)
        t[y:y + h, x:x + w] *= rng.uniform(0.82, 0.93)
    for _ in range(2):                                    # a plate (switch or outlet) and its screws
        y, x = rng.integers(0, n - 120, 2)
        t[y:y + 115, x:x + 70] = 1.06
        t[y:y + 115, x:x + 2] = t[y:y + 115, x + 68:x + 70] = 0.8
        t[y:y + 2, x:x + 70] = t[y + 113:y + 115, x:x + 70] = 0.8
        t[y + 40:y + 75, x + 25:x + 45] = 0.85
    return t


def _wood(rng, n=1024):
    """Grain along x with growth rings and knots (est)."""
    yy = np.arange(n, dtype=np.float32)[:, None]
    wav = 6 * (_smooth_noise(rng, n, n, 128) - 0.5)
    rings = 0.5 + 0.5 * np.sin((yy + 40 * wav) * 2 * np.pi / rng.uniform(14, 22))
    t = 0.86 + 0.2 * rings * (0.6 + 0.4 * _smooth_noise(rng, n, n, 16))
    t += 0.06 * (_smooth_noise(rng, n, n, 2)[:, ::1] - 0.5)
    for _ in range(3):                                    # knots
        cy, cx = rng.integers(40, n - 40, 2)
        r = rng.uniform(6, 16)
        y, x = np.ogrid[:n, :n]
        t[((y - cy) / r) ** 2 + ((x - cx) / (3 * r)) ** 2 < 1] *= 0.7
    return t


def _fabric(rng, n=1024, period=6):
    """A woven fabric with a faint large check (upholstery, est)."""
    y, x = np.mgrid[0:n, 0:n].astype(np.float32)
    weave = 0.5 + 0.25 * (np.sin(x * 2 * np.pi / period) * np.sin(y * 2 * np.pi / period))
    check = ((x // 96 + y // 96) % 2).astype(np.float32)
    return 0.85 + 0.18 * weave + 0.06 * check + 0.05 * (_smooth_noise(rng, n, n, 32) - 0.5)


def _tile(rng, n=1024, tiles=3, grout=6):
    """Square tiles 1/3 m with dark grout and a speckled glaze (est)."""
    t = 1.0 + 0.08 * (_smooth_noise(rng, n, n, 8) - 0.5)
    step = n // tiles
    for k in range(tiles):
        t[:, k * step:k * step + grout] = 0.55
        t[k * step:k * step + grout, :] = 0.55
    for k in range(tiles):                                # each tile its own shade
        for j in range(tiles):
            t[k * step + grout:(k + 1) * step, j * step + grout:(j + 1) * step] *= rng.uniform(0.95, 1.05)
    return t


def _speckle(rng, n=1024):
    """Granite / speckled counter (est)."""
    t = 1.0 + 0.25 * (rng.random((n, n)).astype(np.float32) ** 4 - 0.2)
    t += 0.12 * (_smooth_noise(rng, n, n, 6) - 0.5)
    return t


def _panels(rng, n=1024):
    """Cabinet fronts: 0.5 m doors with a recessed panel's shadow lines and a handle each (est)."""
    t = 1.0 + 0.03 * (_smooth_noise(rng, n, n, 32) - 0.5)
    step = n // 2
    for k in range(2):
        a = k * step
        t[:, a:a + 4] = 0.7                               # the gap between doors
        t[a:a + 4, :] = 0.7
        t[a + 60:a + step - 60, :][:, [b for j in range(2) for b in range(j * step + 60, j * step + 64)]] = 0.85
        t[a + 60:a + 64, :] = t[a + step - 64:a + step - 60, :] = 0.85
        t[a + step // 2 - 40:a + step // 2 + 40, step - 30:step - 22] = 0.35        # handles
    return t


def _brick(rng, n=1024, bh=64, bw=192, mortar=8):
    t = np.full((n, n), 0.75, np.float32)
    for row in range(n // bh):
        off = (bw // 2) * (row % 2)
        for col in range(-1, n // bw + 1):
            x0 = col * bw + off + mortar
            y0 = row * bh + mortar
            x1, y1 = min(n, x0 + bw - mortar), min(n, y0 + bh - mortar)
            if x1 > max(0, x0):
                t[y0:y1, max(0, x0):x1] = rng.uniform(0.9, 1.12)
    return t * (1.0 + 0.12 * (_smooth_noise(rng, n, n, 4) - 0.5))


# material -> (pattern, metres a repeat (est), seed)
PATTERNS = {
    "hm_wall": (_wall, 1.0, 1), "hm_trim": (_wood, 0.5, 2), "hm_door": (_wood, 1.0, 3),
    "hm_outer_door": (_wood, 1.0, 4), "hm_tile": (_tile, 1.0, 5), "hm_cabinet": (_panels, 1.0, 6),
    "hm_counter": (_speckle, 0.6, 7), "hm_brick": (_brick, 1.2, 8), "hm_wood": (_wood, 0.8, 9),
    "hm_wood_dark": (_wood, 0.8, 10), "hm_fabric": (_fabric, 0.4, 11), "hm_fabric2": (_fabric, 0.4, 12),
    "hm_fabric3": (_fabric, 0.4, 13), "hm_bedding": (_fabric, 0.6, 14), "hm_blanket": (_fabric, 0.5, 15),
    "hm_den_floor": (_wood, 1.0, 16), "hm_rug": (_fabric, 0.5, 17),
}


def texture(name: str, rgba) -> str:
    """The PNG for material name (made when missing): its pattern times the material's colour, mean kept."""
    TEX_DIR.mkdir(parents=True, exist_ok=True)
    path = TEX_DIR / f"{name}_v{VERSION}.png"
    if not path.exists():
        fn, _, seed = PATTERNS[name]
        t = fn(np.random.default_rng(seed)).astype(np.float32)
        t /= float(t.mean())
        img = np.clip(t[..., None] * np.asarray(rgba[:3], np.float32)[None, None, :], 0, 1)
        tmp = path.with_suffix(".tmp.png")
        Image.fromarray((img * 255 + 0.5).astype(np.uint8)).save(tmp)
        tmp.replace(path)                                 # atomic: a second process never reads half a file
    return path.relative_to(ASSET_DIR).as_posix()


def materials_xml(materials: dict) -> list:
    """<texture>/<material> lines for home.MATERIALS (name: (rgba, specular, emission)), textured where a pattern is."""
    out = []
    for k, (rgba, sp, em) in materials.items():
        if k not in PATTERNS:
            out.append(f'<material name="{k}" rgba="{" ".join(f"{x:.4g}" for x in rgba)}" specular="{sp}" '
                       f'emission="{em}"/>')
            continue
        rep = 1.0 / PATTERNS[k][1]
        out.append(f'<texture name="tex_{k}" type="2d" file="{texture(k, rgba)}"/>')
        out.append(f'<material name="{k}" texture="tex_{k}" texuniform="true" texrepeat="{rep:.4g} {rep:.4g}" '
                   f'rgba="1 1 1 {rgba[3]:.4g}" specular="{sp}" emission="{em}"/>')
    return out
