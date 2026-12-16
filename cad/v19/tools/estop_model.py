"""Dec 4: Fernando's e-stop, IDEC HW1B-V4F11-R (components/ESTOP photos): 22 mm HW series, Ø40 mushroom, push-lock / turn-reset, 1 NO (blue
block) + 1 NC (red block), M3.5 screw terminals, the yellow Ø60 EMERGENCY nameplate and the yellow safety lever lock. No free CAD download
was found (IDEC's CAD is behind a login; TraceParts / GrabCAD refused automated fetches), so it is drawn here from IDEC's selection guide
(Farnell datasheet 2571923, p. 36, "Dimensions"): Ø40 button 32 above the panel, 29.4 x 41.4 x 49.4 behind it (1 or 2 blocks), panel
0.8-6 mm, cutout Ø22.3 (+0.4) with a 3.2 wide anti-rotation notch to 24.1. The split of the heights (nameplate, bezel, stem, cap, locking
ring, body, blocks) and the lever lock's place are read off his photos (ASSUMED, +-2 mm).

Frame: origin at the panel's front face on the hole's axis, z out of the panel (the button up), y along the two contact blocks (the NC
block at -y), the lever lock on -x. Drawn for a 4 mm panel (PANEL_T): the behind-panel parts start at -PANEL_T.
    python estop_model.py   -> ../reference/electronics/estop_hw1b_v4f11r.step"""
from pathlib import Path
import build123d as b
import step_colour as SC

PANEL_T = 4.0
OUT = Path(__file__).resolve().parent.parent / 'reference' / 'electronics' / 'estop_hw1b_v4f11r.step'
BODY = (29.4, 41.4, 49.4)            # behind the panel: x, y, depth (datasheet)
NC_Y = -BODY[1] / 4                  # the NC block's centre (red, -y)
TERM_Z = -PANEL_T - BODY[2] + 7.0    # the M3.5 terminals' screws, on the blocks' +-x faces (photo)
RED, BLACK, YELLOW, BLUE, CRIMSON = (0.80, 0.08, 0.06), (0.08, 0.08, 0.09), (0.95, 0.80, 0.10), (0.15, 0.40, 0.80), (0.60, 0.12, 0.18)


def cyl(r, z0, z1):
    return b.Solid.make_cylinder(r, z1 - z0, b.Plane.XY.offset(z0))


def box(x0, x1, y0, y1, z0, z1):
    return b.Solid.make_box(x1 - x0, y1 - y0, z1 - z0, b.Plane.XY.offset(z0)).moved(b.Location((x0, y0, 0)))


def parts():
    out = []
    out.append((cyl(30.0, 0.0, 1.5), YELLOW))                                   # the nameplate on the panel
    out.append((cyl(14.0, 1.5, 13.0), BLACK))                                   # bezel
    out.append((cyl(12.0, 13.0, 23.5), RED))                                    # the button's stem
    cap = cyl(20.0, 23.5, 32.0)
    cap = b.fillet(cap.edges().sort_by(b.Axis.Z)[-1:], 3.0)
    out.append((cap, RED))                                                      # the Ø40 mushroom, top 32 over the panel
    out.append((cyl(11.0, -PANEL_T, 0.0), BLACK))                               # the threaded barrel in the Ø22.3 hole
    zb = -PANEL_T - BODY[2]
    out.append((cyl(14.5, -PANEL_T - 9.0, -PANEL_T), BLACK))                    # locking ring
    hx, hy = BODY[0] / 2, BODY[1] / 2
    out.append((box(-hx, hx, -hx, hx, -PANEL_T - 18.0, -PANEL_T - 9.0), BLACK))   # the operator's square body
    out.append((box(-hx, hx, -hy, 0.0, zb, -PANEL_T - 16.0), CRIMSON))          # NC block (red)
    out.append((box(-hx, hx, 0.0, hy, zb, -PANEL_T - 16.0), BLUE))              # NO block (blue)
    out.append((box(-hx - 7.0, -hx, -2.0, 14.0, -PANEL_T - 18.0, -PANEL_T - 9.0), YELLOW))   # safety lever lock
    return out


def build():
    ps = parts()
    cols = []
    for s, c in ps:
        cols += [c] * len(s.faces())
    return b.Compound([s for s, _ in ps]), cols


if __name__ == '__main__':
    shape, cols = build()
    SC.write_part(shape, SC.faces_in_order(cols), OUT, 'estop_hw1b_v4f11r')
    bb = shape.bounding_box()
    print('wrote', OUT, 'bbox', [round(v, 1) for v in (*bb.min, *bb.max)])
