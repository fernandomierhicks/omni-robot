"""SolidWorks viewing assembly of the whole v15 robot (the MID DECK: four deck pieces at z 80..100 with the pods hanging under them, the
bumper, lidar pedestal and the generated fins on the deck, the battery under it; the upper robot, the D435 on the arm riser), built from sw_robot_parts.py's STEPs (imported
parts: not native features). Only the suspension has real mates; everything else is fixed where build123d put it.
Every file it reads or writes is inside cad/v17 (cad/solidworks.md section 17): the SolidWorks helpers are this folder's own subasm.py /
mate_api.py / sw_native.py, the lidar is a STEP part (Nov 30: reference/parts/RPLIDAR A2.STEP, Fernando's A2) and so is the D435
(reference/parts/d435_source.step).

    C:/Users/ferna/cadenv/Scripts/python.exe sw_robot.py import
    C:/Users/ferna/cadenv/Scripts/python.exe sw_robot.py roller wheel motor unsprung static plunger
    C:/Users/ferna/cadenv/Scripts/python.exe sw_robot.py pod
    C:/Users/ferna/cadenv/Scripts/python.exe sw_robot.py group_frame group_mounts group_bumper group_battery group_reference
    C:/Users/ferna/cadenv/Scripts/python.exe sw_robot.py group_upper      (then group_electronics, group_arm, group_fasteners, group_harness: one per call)
    C:/Users/ferna/cadenv/Scripts/python.exe sw_robot.py robot test paths
    C:/Users/ferna/cadenv/Scripts/python.exe sw_robot.py interference
    C:/Users/ferna/cadenv/Scripts/python.exe sw_robot.py interference_base interference_harness   (Nov 14: the harness in makes the
        whole run hit SolidWorks' ~2000-row cap; these check the robot without it, then each lead alone against everything)

Files go to cad/v17/solidworks/: the top V17_robot.SLDASM alone (the one to open), assemblies/V17_*.SLDASM, parts/V17_*.SLDPRT. Every pod file
exists in both hands (suffix _m: the FL and RR pods are the mirror image). Nov 15: the parts that carry a pod's number (hangers, beam, towers,
fork halves: manifest pod.labelled) are one file per pod (<part>_<pod>, in its hand), so the pod assemblies are one per pod too (V17_pod_FL,
V17_pod_static_FL, V17_unsprung_FL ...); wheel, motor and roller stay one per hand.

    V17_robot             robot z up = SolidWorks Y, front toward the Front view; everything fixed; the four pods are flexible
    |- V17_frame          the mid deck: four pieces (deck_FL / RL / RR / FR), joined by dovetail half-laps on the midlines
    |- V17_mounts         lidar pedestal (on the deck), 5 second-floor fins (fins.py: generated, standing on the deck)
    |- V17_bumper         4 quarters, hung from the deck's rim
    |- V17_battery        the pack under the deck's centre, its 4 corner clips and 2 straps
    |- V17_reference      the vendor RPLIDAR part and the D435's depth / RGB fields of view from the riser (see-through)
    |- V17_upper          second floor (4 quadrants), arm riser + adapter, D435 cradle, electronics holders, bin deck + posts, face frame
    |- V17_electronics    computer, power board, Teensy carrier, servo adapter, 12 V buck, bin, display, mics, speaker, e-stop, switch, the D435
    |- V17_arm            the SO-101's official parts at the stow pose (fixed)
    |- V17_fasteners      every screw outside the pods: magenta library parts (fst_*)
    +- V17_pod_<FL|RL|RR|FR>   (FL, RR: the mirror hand)
       |                   static fixed; unsprung hinged on the static parts' 7.2 mm spigots in its 627s (concentric + the fork's and the
       |                   inner hanger's Right Planes); each spring plunger slides in its tower's guide with its dome tangent to its arm's pad;
       |                   Suspension_travel: the i1 plunger's lift, droop .. bump
       |- V17_pod_static_<pod>  hangers, beam, its pin and droop lug, the two towers (on the deck), 4 spring stacks (nominal), fasteners
       |- V17_unsprung_<pod>    fork halves, 2 x 627 (in the arms), rings, 6804 retainer, wheel, motor, tie bolts, ring / motor screws
       |  |- V17_wheel    hub, cartridge cup + cap, 6804, 12 x V17_roller (core, sleeve, tread, 2 x 687), 12 axles, 3 cartridge + 3 rotor screws
       |  +- V17_motor    stator, rotor, XT30 plug, pins, leads
       +- 4 V17_spring_plunger_<k>  (rigid; Nov 19: its parts apart: PETG cap, printed sleeve, M3 x 45 screw, seat washer, 2 top
                                     washers, nyloc; the sleeve concentric in the tower's guide, the cap's R8 dome tangent to the pad)
    |- V17_harness        the leads along harness_route.py's routes and their plugs (purchased items, review only; Nov 14)
Every printed part carries a PRINT_BED reference plane at its bed face.
SolidWorks leaks memory over many opens: run a few stages per call.
"""
import json
import os
import shutil
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import subasm as S                                                     # noqa: E402  (this folder's copy of cad/v10's SolidWorks helpers)
from subasm import Asm, M, connect, release, wrap, sld, c, placement  # noqa: E402,F401

RSW = HERE.parent / 'solidworks'
VAL = HERE.parent / 'validation' / 'solidworks'
STEPS, PARTS, ASMS = RSW / 'step_parts', RSW / 'parts', RSW / 'assemblies'
S.KEYS = RSW / '_keys'
MAN = json.loads((RSW / 'manifest.json').read_text(encoding='utf-8'))
X = np.array([1.0, 0, 0])
HANDS = ('', '_m')
STATIC, FORK = tuple(MAN['pod']['static']), tuple(MAN['pod']['fork'])   # v15 (sw_robot_parts.POD_STATIC / POD_FORK)
# vendor SolidWorks parts, copied into parts/ as V17_<key>.SLDPRT and placed in V17_reference at the manifest's pose. Nov 30: none left:
# the lidar is now Fernando's RPLIDAR A2 STEP (reference/parts/RPLIDAR A2.STEP), which sw_robot_parts.py copies to step_parts/rplidar.step,
# so `import` makes V17_rplidar.SLDPRT from it like any other part (it was the A2-size RPLIDAR.SLDPRT from the Roomba project)
VENDOR = {}                                                             # v13: the D435 on the riser is a STEP part (upper.py), not a vendor SLDPRT
VENDOR_POSE = dict(rplidar='lidar')                                     # placed part key -> manifest['vendor'] key
WHEEL, MOTOR = tuple(MAN['pod']['wheel']), tuple(MAN['pod']['motor'])
PLUNGERS = MAN['plungers']['axes']
# robot frame (x forward, z up) -> SolidWorks' Y-up views: robot z -> Y, x -> Z (the front faces the Front view), y -> X. Only the top
# assembly is turned; every sub-assembly stays in its own build123d frame
TO_SW = np.array([[0, 1.0, 0, 0], [0, 0, 1.0, 0], [1.0, 0, 0, 0], [0, 0, 0, 1.0]])
DROOP_MM, BUMP_MM = 3.0, 15.0                                          # axle travel below / above nominal
FOV_COLOUR = dict(env_d435_fov_depth=(0.30, 0.55, 0.95), env_d435_fov_rgb=(0.35, 0.85, 0.40))   # chassis.COLOURS (cadenv has no build123d)
_save = Asm.save


def _save_retry(self, check=True):
    """SaveAs3 returns error 1 (and writing the key map fails with OSError 22) while Dropbox still holds the file it is uploading from the
    previous save (Nov 3): wait and retry"""
    for i in range(8):
        try:
            return _save(self, check)
        except (RuntimeError, OSError) as e:
            if (isinstance(e, RuntimeError) and not str(e).startswith('assembly save')) or i == 7:
                raise
            time.sleep(5)


Asm.save = _save_retry


def finish(a):
    a.save()
    rep = a.report()
    print('  ', json.dumps({k: rep[k] for k in ('components', 'mates', 'mate_errors')}), flush=True)
    a.close()
    return rep


def part(name):
    return PARTS / f'V17_{name}.SLDPRT'


def asm_path(name):
    """the top assembly alone in solidworks/ (the file to open); every sub-assembly in solidworks/assemblies/"""
    if name == 'robot':
        return RSW / 'V17_robot.SLDASM'
    ASMS.mkdir(parents=True, exist_ok=True)
    return ASMS / f'V17_{name}.SLDASM'


def close_robot(sw):
    """close every open document from cad/v17/solidworks (they would block re-imports and rebuilds)"""
    for raw in sw.GetDocuments() or []:
        d = wrap(raw, sld.IModelDoc2)
        try:
            if str(RSW.resolve()).lower() in str(Path(d.GetPathName()).resolve()).lower():
                sw.CloseDoc(d.GetTitle())
        except Exception:                                  # noqa: BLE001  (a document SolidWorks already dropped)
            pass


def stage_import(sw):
    """STEP -> SLDPRT for every part whose SLDPRT is missing or older than its STEP (rerun after a crash: it carries on)"""
    close_robot(sw)
    PARTS.mkdir(parents=True, exist_ok=True)
    for k, src in VENDOR.items():
        if not part(k).exists() or part(k).stat().st_mtime < src.stat().st_mtime:
            shutil.copy2(src, part(k))
            print(f'  {k} <- {src}', flush=True)
    for step in sorted(STEPS.glob('*.step')):
        out = part(step.stem)
        if out.exists() and out.stat().st_mtime > step.stat().st_mtime:
            continue
        S.discard(sw, out.name)
        d, err = sw.LoadFile4(str(step), '', sw.GetImportFileData(str(step)), 0)
        if d is None:
            raise RuntimeError(f'cannot import {step} ({err})')
        m = wrap(d, sld.IModelDoc2)
        if m.GetType() != 1:
            sw.CloseDoc(m.GetTitle())
            raise RuntimeError(f'{step.name} imported as an assembly')
        n = len(S.bodies(m))
        if n == 0:                                         # Dec 4: pod_fork_outer_FR, a valid solid, imported as 0 bodies; the same
            sw.CloseDoc(m.GetTitle())                      # shape read and written again by OCC imports fine: retry with that copy
            m, n = reimport_roundtrip(sw, step)
        if step.stem in FOV_COLOUR:                      # round 15: the D435's FOV envelopes see-through (as v10's REF_D435_FOV_*)
            import pythoncom
            from win32com.client import VARIANT
            m.MaterialPropertyValues = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, list(FOV_COLOUR[step.stem]) + [.5, 1, .1, .1, .85, 0])
        bed = MAN.get('print_bed', {}).get(step.stem)
        if n != 1 and bed:                                 # printed parts are one solid each; bought / vendor models may be several
            sw.CloseDoc(m.GetTitle())                      # (checked before the save, Dec 4: a saved bad part would be skipped on rerun)
            raise RuntimeError(f'{step.stem}: {n} solid bodies')
        if bed and bed[0] is not None:
            add_bed_plane(m, *bed[:3])
        for i in range(8):                                 # Dropbox may still hold the previous version (_save_retry)
            ok, e, w = m.Extension.SaveAs3(str(out), 0, 1, None, None, 0, 0)
            if ok and not e:
                break
            time.sleep(5)
        sw.CloseDoc(m.GetTitle())
        if not ok or e:
            raise RuntimeError(f'save {out} {(e, w)}')
        print(f'  {step.stem}' + (f'  (print bed: {"+-"[bed[1] < 0]}{"xyz"[bed[0]]} up)' if bed and bed[0] is not None else ''), flush=True)


ROUNDTRIP_PY = os.environ.get('OMNI_SIM_PY', str(Path.home() / '.venvs' / 'omni-robot-sim' / 'Scripts' / 'python.exe'))
ROUNDTRIP = r'''
import sys, build123d as b, step_colour as SC
src, dst = sys.argv[1:3]
shape, cols = SC.read_coloured(src)
SC.write_part(shape, SC.faces_in_order(cols), dst, sys.argv[3])
'''


def reimport_roundtrip(sw, step):
    """(model, solid count) of `step` re-read and re-written by build123d (the sim venv: cadenv has no build123d), colours kept"""
    import subprocess
    import tempfile
    tmp = Path(tempfile.gettempdir()) / f'sw_roundtrip_{step.stem}.step'      # outside Dropbox
    subprocess.run([ROUNDTRIP_PY, '-B', '-c', ROUNDTRIP, str(step), str(tmp), step.stem], cwd=Path(__file__).parent, check=True)
    d, err = sw.LoadFile4(str(tmp), '', sw.GetImportFileData(str(tmp)), 0)
    if d is None:
        raise RuntimeError(f'cannot import {tmp} ({err})')
    m = wrap(d, sld.IModelDoc2)
    n = len(S.bodies(m))
    print(f'  {step.stem}: 0 solid bodies, re-imported through build123d: {n}', flush=True)
    return m, n


def add_bed_plane(m, ax, sign, off):
    """reference plane PRINT_BED at the face that goes on the printer's bed (print_beds.py): normal to `ax`, offset `off` mm in the part's
    frame; named with the direction that points up while printing. Right / Top / Front Plane = the x / y / z planes; flip = negative"""
    name = ('Right Plane', 'Top Plane', 'Front Plane')[ax]
    m.ClearSelection2(True)
    if not m.Extension.SelectByID2(name, 'PLANE', 0, 0, 0, False, 0, None, 0):
        raise RuntimeError(f'no {name}')
    m.FeatureManager.InsertRefPlane(8 | (256 if off < 0 else 0), abs(off) / 1000.0, 0, 0, 0, 0)
    f = wrap(m.FeatureByPositionReverse(0), sld.IFeature)
    f.Name = f'PRINT_BED ({"+-"[sign < 0]}{"XYZ"[ax]} up)'
    m.ClearSelection2(True)


def sw_mem_gb():
    """SolidWorks' private memory (it leaks over many opens); 0 when psutil or the process is missing"""
    try:
        import psutil
        return max((p.memory_info().private for p in psutil.process_iter(['name']) if (p.info['name'] or '').upper() == 'SLDWORKS.EXE'),
                   default=0) / 2 ** 30
    except Exception:
        return 0.0


def fixed_asm(sw, name, items):
    """an assembly of components fixed at their poses: items = [(key, file, 4x4)]"""
    a = Asm(sw, asm_path(name))
    def open_titles():
        return {wrap(d, sld.IModelDoc2).GetTitle() for d in sw.GetDocuments() or []}

    for i, (key, path, pose) in enumerate(items):
        print(f'    [{i + 1}/{len(items)}] {key}  (SolidWorks {sw_mem_gb():.1f} GB)', flush=True)   # progress: a stalled insert names its part
        before = open_titles()
        a.add(key, path, pose, fixed=True)
        # Nov 11: every part window left open costs SolidWorks ~0.4 GB; the harness group's 55 distinct files ran it out of memory
        # (error 4194304 / RPC failure) at ~21 GB. Close the part's own window once it is a component (it stays loaded by the assembly)
        title = Path(path).name
        if title not in before and title != a.model.GetTitle():
            sw.CloseDoc(title)
            a.activate()
    return finish(a)


def stage_roller(sw):
    for h in HANDS:
        fixed_asm(sw, 'roller' + h, [(k, part(k + h), np.eye(4)) for k in ('roller_core', 'roller_sleeve', 'roller_tread')]
                  + [(f'bearing_687_{tag}', part('bearing_687' + h), np.array(T)) for tag, T in MAN['roller_bearings'].items()])


def stage_wheel(sw):
    for h in HANDS:
        frames = MAN['rollers' + h]
        fixed_asm(sw, 'wheel' + h, [(k, part(k + h), np.eye(4)) for k in WHEEL]
                  + [('roller_' + rk, asm_path('roller' + h), np.array(T)) for rk, T in frames.items()] + fasteners('wheel' + h))


def fasteners(group):
    """the pod's fastener instances for a sub-assembly (library parts, sw_robot_parts.py)"""
    return [(k, part(stem), np.array(T)) for k, stem, T in MAN['pod_fasteners'][group]]


def stage_motor(sw):
    for h in HANDS:
        fixed_asm(sw, 'motor' + h, [(k, part(k + h), np.eye(4)) for k in MOTOR])


LABELLED = tuple(MAN['pod'].get('labelled', ()))                       # Nov 15: parts carrying their pod's number: one file per pod


def pod_hand(name):
    return '_m' if MAN['pods'][name]['mirrored'] else ''


def pod_file(k, name):
    """the part file of pod part k in pod `name`: its own (<k>_<pod>) if it carries the pod's marks, else its hand's"""
    return part(f'{k}_{name}') if k in LABELLED else part(k + pod_hand(name))


def stage_unsprung(sw):
    for name in MAN['pods']:                                          # Nov 15: one per pod (the fork halves carry its number)
        h = pod_hand(name)
        fixed_asm(sw, 'unsprung_' + name, [(k, pod_file(k, name), np.eye(4)) for k in FORK]
                  + [('wheel', asm_path('wheel' + h), np.eye(4)), ('motor', asm_path('motor' + h), np.eye(4))] + fasteners('unsprung' + h))


def stage_static(sw):
    for name in MAN['pods']:                                          # Nov 15: one per pod (hangers, beam, towers carry its number)
        h = pod_hand(name)
        fixed_asm(sw, 'pod_static_' + name, [(k, pod_file(k, name), np.eye(4)) for k in STATIC]
                  + [('die_spring_' + pk, part('die_spring_' + pk + h), np.eye(4)) for pk in PLUNGERS] + fasteners('static' + h))


def hand(h):
    """pod-frame geometry of a hand: y sign, pivot point, plunger axes"""
    sy = -1.0 if h else 1.0
    piv = np.array([0.0, sy * MAN['pivot'][0], MAN['pivot'][1]])
    axes = {pk: (xy[0], sy * xy[1]) for pk, xy in PLUNGERS.items()}
    return sy, piv, axes


def aliases(a, name):
    a.alias_nested('static', S.keys_of_file('V17_pod_static_' + name))
    a.alias_nested('unsprung', S.keys_of_file('V17_unsprung_' + name))


def stage_plunger(sw):
    """Nov 19 (Fernando: "split it into its actual parts"): each plunger a rigid sub-assembly V17_spring_plunger_<k>[_m] of its parts
    (manifest plungers.pieces: cap, sleeve, M3 x 45 screw, seat washer, two top washers, nyloc), written at the plunger's axis and moved onto it"""
    for h in HANDS:
        _, _, axes = hand(h)
        for pk, xy in axes.items():
            T = np.eye(4)
            T[:2, 3] = xy
            fixed_asm(sw, 'spring_plunger_' + pk + h, [(k, part(k + h), T) for k in MAN['plungers']['pieces']])


def tangent(a, name, plunger_key, fork_key, axis_xy, pad_z):
    """tangent mate between the plunger's dome (its spherical face of radius plungers.dome_r: the cap's R8; the cap's pocket and the screw's head
    are spheres too) and the fork pad's top face under it. The plunger may be a sub-assembly: its leaf parts are searched"""
    from mate_api import placements, compare, mates_of
    sph = []
    m = a.mater
    top = a.name_of(plunger_key)
    m.comp(top)
    kids = [k for k in m._comps if k.startswith(top + '/') and not m._comps[k].IsSuppressed()]
    leaves = [k for k in kids if not any(o.startswith(k + '/') for o in kids)] or [top]
    dome_r = MAN['plungers'].get('dome_r')
    for leaf in leaves:
        r = m.comp(leaf).GetBodies3(c.swSolidBody)
        for bd in (r[0] if isinstance(r, tuple) else r) or []:
            for f in wrap(bd, sld.IBody2).GetFaces() or []:
                f = wrap(f, sld.IFace2)
                s = wrap(f.GetSurface(), sld.ISurface)
                if s.IsSphere() and (dome_r is None or abs(s.SphereParams[3] * 1e3 - dome_r) < 0.01):
                    sph.append(f)
    if len(sph) != 1:
        raise RuntimeError(f'{plunger_key}: {len(sph)} spherical faces of R{dome_r}')
    xy = np.array(axis_xy, float)
    pads = [f for f in a.mater.faces(a.name_of(fork_key)) if f['kind'] == 'plane' and f['n'] @ np.array([0, 0, 1.0]) > 0.9999
            and abs(f['off'] - pad_z) < 0.02 and np.all(f['aabb'][0][:2] <= xy + 0.1) and np.all(f['aabb'][1][:2] >= xy - 0.1)]
    if len(pads) != 1:
        raise RuntimeError(f'{name}: {len(pads)} pad faces under the plunger')
    before = placements(a.model)
    names0 = set(f.Name for f in mates_of(a.model))
    a.model.ClearSelection2(True)
    smgr = wrap(a.model.SelectionManager, sld.ISelectionMgr)
    for i, ent in enumerate((sph[0], pads[0]['face'])):
        sd = wrap(smgr.CreateSelectData(), sld.ISelectData)
        sd.Mark = 1
        wrap(ent, sld.IEntity).Select4(i > 0, sd)
    a.asm.AddMate5(c.swMateTANGENT, c.swMateAlignCLOSEST, False, 0, 0, 0, 0, 0, 0, 0, 0, False, False, 0)
    a.model.ClearSelection2(True)
    a.model.EditRebuild3()
    new = [f for f in mates_of(a.model) if f.Name not in names0]
    if len(new) != 1 or new[0].GetErrorCode2()[0] or compare(before, placements(a.model))[0]:
        raise RuntimeError(f'tangent mate {name} failed or moved something')
    new[0].Name = name
    print(f'    + {name:46s} tangent', flush=True)


def stage_pod(sw):
    pl = MAN['plungers']
    for name in MAN['pods']:                                          # Nov 15: one pod assembly per pod (its marked parts)
        h = pod_hand(name)
        _, piv, axes = hand(h)
        a = Asm(sw, asm_path('pod_' + name))
        a.add('static', asm_path('pod_static_' + name), np.eye(4), fixed=True)
        a.add('unsprung', asm_path('unsprung_' + name), np.eye(4))
        for pk in PLUNGERS:                                            # Nov 19: rigid sub-assemblies of the plunger's parts (stage_plunger)
            a.add('spring_plunger_' + pk, asm_path(f'spring_plunger_{pk}{h}'), np.eye(4))
        a.save(check=False)
        a.refresh()
        aliases(a, name)
        m = a.mater
        # v15: the unsprung mass hinges on the static parts' 7.2 mm spigots in its 627s' bores, located in x by the fork's and the inner hanger's
        # Right Planes (both parts sit in the pod frame)
        fa, ha = MAN['pod']['axial_pair']
        m.mate('Fork_axial_location', 'coincident', a.plane(fa, 'Right Plane'), a.plane(ha, 'Right Plane'))
        a.concentric('Suspension_pivot', 'unsprung', X, piv, MAN['b627_bore_r'], 'static', MAN['spigot_r'])
        a.save(check=False)
        for pk, xy in axes.items():                                     # plungers: slide in their tower's guide, dome on their arm's pad
            k = 'spring_plunger_' + pk
            a.concentric(k + '_guide', k, [0, 0, 1], [xy[0], xy[1], 0], pl['shank_r'], pl['guide_part'][pk], pl['guide_r'])
            tangent(a, k + '_on_pad', k, pl['pad_part'][pk], xy, pl['pad_z'])
        # travel: distance limit between one plunger's Front Plane (its origin rides with it) and its tower's top
        top = m.plane(a.name_of(pl['limit_part']), [0, 0, 1], pl['column_top_z'])
        zt, lift = pl['column_top_z'], {k: v[pl['limit_key']] for k, v in pl['lift'].items()}
        a.limit('Suspension_travel', a.plane('spring_plunger_' + pl['limit_key'], 'Front Plane'), top, 'distance', zt, zt - lift['bump'], zt - lift['droop'])
        finish(a)


def stage_groups(sw, only=None):
    for g, items in MAN['groups'].items():
        if only and g != only:
            continue
        extra = [(k, part(k), np.array(MAN['vendor'][v])) for k, v in VENDOR_POSE.items()] if g == 'reference' else []
        fixed_asm(sw, g, [(k, part(stem), np.array(T)) for k, stem, T in items] + extra)


def stage_robot(sw):
    a = Asm(sw, asm_path('robot'))
    for g in MAN['groups']:
        a.add(g, asm_path(g), TO_SW, fixed=True)
    for name, p in MAN['pods'].items():
        a.add('pod_' + name, asm_path('pod_' + name), TO_SW @ np.array(p['pose']), fixed=True)
    for name in MAN['pods']:
        a.flexible('pod_' + name)
    rep = finish(a)
    if rep['mate_errors']:
        raise RuntimeError(f'robot mate errors {rep["mate_errors"]}')


def test_pod(sw, name):
    """for one pod: 1) with Suspension_travel suppressed, turn the unsprung mass to droop / nominal / bump and
    compare the axle and plunger lifts with build123d's; 2) unsuppressed, drag it past each end (IDragOperator) and check it stops."""
    import pythoncom
    from win32com.client import VARIANT
    p, pl = MAN['poses_deg'], MAN['plungers']
    h = pod_hand(name)
    sy, piv, _ = hand(h)
    fname = f'V17_pod_{name}.SLDASM'
    S.discard(sw, fname)
    a = Asm(sw, asm_path('pod_' + name), fresh=False)
    a.refresh()
    tops = M.comps(a.model, True)
    a.parts = {Path(cp.GetPathName()).stem.replace('V17_', '').removesuffix('_' + name).removesuffix(h): cp for cp in tops.values()}   # files -> keys
    a.parts['static'] = a.parts.pop('pod_static')
    aliases(a, name)
    a.mater = M.Mater(sw, a.model, prefix='')
    fork = a.parts['unsprung']
    mu = wrap(sw.GetMathUtility(), sld.IMathUtility)

    def rot(deg):                                    # the mirror hand turns the other way for the same axle motion
        th = np.radians(sy * deg)
        R = np.array([[1, 0, 0], [0, np.cos(th), -np.sin(th)], [0, np.sin(th), np.cos(th)]])
        pose = np.eye(4)
        pose[:3, :3], pose[:3, 3] = R, piv - R @ piv
        return pose

    def read():
        ax = placement(fork)[:3, 3]
        lift = {pk: round(float(placement(a.parts['spring_plunger_' + pk])[2, 3]), 2) for pk in PLUNGERS}
        return [round(float(ax[1]), 2), round(float(ax[2]), 2)], lift

    def suppress(on):
        f = wrap(a.asm.FeatureByName('Suspension_travel'), sld.IFeature)
        a.model.ClearSelection2(True)
        f.Select2(False, 0)
        (a.model.EditSuppress2 if on else a.model.EditUnsuppress2)()
        a.model.ClearSelection2(True)
        a.model.EditRebuild3()

    rep = dict(geometry={}, limit={})
    suppress(True)
    now = 0.0
    for pose_name in ('droop', 'nominal', 'bump', 'nominal'):
        deg = p[pose_name]
        for step in np.linspace(now, deg, int(abs(deg - now)) + 2)[1:]:      # 1 deg steps: the solver follows a drag, not a jump
            M.set_placement(sw, fork, rot(step)[:3, :])
            a.model.EditRebuild3()
        now = deg
        axle, lift = read()
        rep['geometry'][pose_name] = dict(axle_yz=axle, plunger_lift=lift, expected_lift={k: round(v, 2) for k, v in pl['lift'][pose_name].items()},
                                          mate_errors=M.mate_errors(a.model))
        print(' ', name, pose_name, rep['geometry'][pose_name], flush=True)
    suppress(False)
    for pose_name, deg in (('past bump', p['bump'] - 6.0), ('past droop', p['droop'] + 6.0)):
        dop = wrap(a.asm.GetDragOperator(), sld.IDragOperator)
        dop.AddComponent(fork, False)
        dop.CollisionDetectionEnabled = False
        dop.DynamicClearanceEnabled = False
        dop.TransformType = 2
        dop.BeginDrag()
        for step in np.linspace(0, deg, int(abs(deg)) * 2 + 2)[1:]:
            T = rot(step)
            arr = list(T[:3, :3].T.reshape(-1)) + list(T[:3, 3] / 1000.0) + [1.0, 0, 0, 0]
            dop.Drag(wrap(mu.CreateTransform(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, arr)), sld.IMathTransform))
        dop.EndDrag()
        a.model.EditRebuild3()
        axle, lift = read()
        rep['limit'][pose_name] = dict(axle_yz=axle, plunger_lift=lift, mate_errors=M.mate_errors(a.model))
        print(' ', name, pose_name, rep['limit'][pose_name], flush=True)
    g, lim, k = rep['geometry'], rep['limit'], pl['limit_key']
    ok = abs(g['droop']['axle_yz'][1] + DROOP_MM) < 0.1 and abs(g['bump']['axle_yz'][1] - BUMP_MM) < 0.1 and abs(g['nominal']['axle_yz'][1]) < 0.05
    ok &= all(abs(r['plunger_lift'][pk] - r['expected_lift'][pk]) < 0.05 for r in g.values() for pk in PLUNGERS)
    ok &= not any(r['mate_errors'] for r in g.values())
    lo, hi = pl['lift']['droop'][k] - 0.05, pl['lift']['bump'][k] + 0.05
    ok &= all(lo <= r['plunger_lift'][k] <= hi for r in lim.values()) and lim['past bump']['plunger_lift'][k] > 3.0 \
        and lim['past droop']['plunger_lift'][k] < lim['past bump']['plunger_lift'][k] - 3.0
    rep['pass'] = bool(ok)
    S.discard(sw, fname)
    return rep


def test_robot(sw):
    """the top assembly opens with every pod flexible, at its pose, at nominal and without mate errors"""
    S.discard(sw, 'V17_robot.SLDASM')
    a = Asm(sw, asm_path('robot'), fresh=False)
    a.model.EditRebuild3()
    tops = M.comps(a.model, True)
    pods = sorted((n, cp) for n, cp in tops.items() if Path(cp.GetPathName()).stem.startswith('V17_pod'))
    want = sorted(tuple(np.round((TO_SW @ np.array(p['pose']))[:3, 3], 2)) for p in MAN['pods'].values())
    got = sorted(tuple(np.round(placement(cp)[:3, 3], 2)) for _, cp in pods)
    axles = []
    for n, cp in pods:                                  # each unsprung mass at nominal: its origin (the axle) on the pod origin
        kid = next(k for k, v in M.comps(a.model).items() if k.startswith(n + '/') and Path(v.GetPathName()).stem.startswith('V17_unsprung')
                   and k.count('/') == 1)
        axles.append(float(np.linalg.norm(placement(M.comps(a.model)[kid])[:3, 3] - placement(cp)[:3, 3])))
    rep = dict(components=len(M.comps(a.model)), top=len(tops), pods=len(pods), flexible=[cp.Solving for _, cp in pods],
               pod_origins_match=bool(np.allclose(want, got, atol=0.02)), axle_offset_mm=[round(v, 3) for v in axles],
               mate_errors=M.mate_errors(a.model))
    rep['pass'] = bool(rep['pods'] == 4 and all(s == 1 for s in rep['flexible']) and rep['pod_origins_match']
                       and max(axles) < 0.05 and not rep['mate_errors'])
    S.discard(sw, 'V17_robot.SLDASM')
    return rep


def stage_test(sw):
    rep = {f'pod_{n}': test_pod(sw, n) for n in MAN['pods']}             # Nov 15: every pod (each has its own marked parts)
    rep['robot'] = test_robot(sw)
    rep['pass'] = all(r['pass'] for r in rep.values())
    print(json.dumps(rep['robot']), '\n  pass' if rep['pass'] else '\n  FAIL', flush=True)
    VAL.mkdir(parents=True, exist_ok=True)
    (VAL / 'motion_test.json').write_text(json.dumps(rep, indent=1))


SLEEVE_PRESS_MM3 = 6.0                                                 # v14: a roller sleeve pressed into its two seats in the hub
FST_THREAD_MM3 = 10.0                                                  # + 1 mm3 per mm of length: a thread-formed M3 in its Ø2.8 pilot
                                                                       # interferes ~0.9 mm3 per mm engaged


def stage_interference_base(sw):
    """Nov 14: the same check with the harness group suppressed (in memory, not saved): with the harness in, the leads sharing paths add
    ~1350 lead / lead rows; this run checks the rest of the robot on its own (the harness against the rest: the full run and harness.py)"""
    stage_interference(sw, suppress=('V17_harness',), out='interference_base.json')


def stage_interference_harness(sw):
    """Nov 14: the harness against the rest of the robot, one lead at a time (the other leads suppressed in memory, never saved; every plug
    stays in). SolidWorks lists at most ~2000 interferences and the leads sharing paths make ~1350 lead / lead rows, so the whole-robot run
    is truncated with the harness in. Here every lead and plug is checked against everything but the other leads (sharing a path is one
    bundle, by design). A harness row is fine when it is the lead in its own end plug, a motor bundle on its motor's lead stubs or the
    XT90 pair's own pigtails; anything else is a finding. -> validation/solidworks/interference_harness.json"""
    S.discard(sw, 'V17_robot.SLDASM')
    m = S.open_doc(sw, asm_path('robot'), 2)
    asm = wrap(m, sld.IAssemblyDoc)
    comps = [wrap(raw, sld.IComponent2) for raw in asm.GetComponents(False) or []]
    leads = [cp for cp in comps if 'harness_lead_' in cp.Name2 and not cp.Name2.endswith('.SLDASM')]
    own = MAN.get('harness_own', {})
    ok_with = ('xt30_', 'lead_pos', 'lead_neg', 'harness_plug_xt90', 'harness_lead_pb_xt90', 'harness_lead_battery')
    out, findings, n_rows = {}, [], 0
    t0 = time.time()
    for cur in leads:
        for cp in leads:
            cp.SetSuppression2(2 if cp.Name2 == cur.Name2 else 0)
        m.EditRebuild3()
        mgr = wrap(asm.InterferenceDetectionManager, sld.IInterferenceDetectionMgr)
        mgr.TreatCoincidenceAsInterference = False
        mgr.TreatSubAssembliesAsComponents = False
        mgr.IncludeMultibodyPartInterferences = False
        mgr.IgnoreHiddenBodies = True
        mgr.UseTransform = False
        rows = []
        for raw in mgr.GetInterferences() or []:
            it = wrap(raw, sld.IInterference)
            cps = [wrap(x, sld.IComponent2) for x in (it.Components or [])]
            rows.append(dict(files=[Path(cp.GetPathName()).stem.replace('V17_', '') for cp in cps], mm3=round(it.Volume * 1e9, 3)))
        mgr.Done()
        n_rows = max(n_rows, len(rows))
        name = Path(cur.GetPathName()).stem.replace('V17_', '')
        mine = []
        for r in rows:
            f = [x.removesuffix('_m') for x in r['files']]
            if not any(x.startswith('harness_') for x in f):
                continue
            other = [x for x in f if not x.startswith('harness_')] + [x for x in f if x.startswith('harness_') and x != name]
            if all(x.startswith(ok_with) or x in own.get(name, []) for x in other):
                continue
            if all(x.startswith('harness_plug') or x in own.get(name, []) for x in f) and name not in f:
                continue                                                 # plug / plug rows: reported once, below
            mine.append(r)
        out[name] = dict(rows=len(rows), findings=mine)
        findings += mine
        print(f'  {name}: {len(rows)} rows, {len(mine)} findings ({round(time.time() - t0)} s)', flush=True)
    sw.CloseDoc(m.GetTitle())
    rep = dict(seconds=round(time.time() - t0), leads=len(leads), max_rows_per_run=n_rows, per_lead=out, findings=findings, pass_=not findings,
               note='each lead alone (+ every plug) against the whole robot; a row under the ~2000 cap each run')
    VAL.mkdir(parents=True, exist_ok=True)
    (VAL / 'interference_harness.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps({k: v for k, v in rep.items() if k != 'per_lead'}, indent=1)[:4000], flush=True)


def stage_interference(sw, suppress=(), out='interference.json'):
    """round 13 (Fernando): SolidWorks' own interference detection over the whole robot at nominal, every part a component (the build123d
    checks compare within each script; this sees across groups, and the fasteners against everything). Sorted into part / part (must be
    empty), fastener / part over FST_THREAD_MM3 (a head or shank in the wrong place; a screw thread-formed into its pilot interferes by
    less) and the thread interferences (listed, expected). -> validation/solidworks/interference.json"""
    S.discard(sw, 'V17_robot.SLDASM')
    m = S.open_doc(sw, asm_path('robot'), 2)
    asm = wrap(m, sld.IAssemblyDoc)
    for raw in asm.GetComponents(True) or []:                          # top-level components to leave out (suppressed, never saved)
        cp = wrap(raw, sld.IComponent2)
        if any(cp.Name2.startswith(s_) for s_ in suppress):
            cp.SetSuppression2(0)
            print('  suppressed', cp.Name2, flush=True)
    m.EditRebuild3()
    mgr = wrap(asm.InterferenceDetectionManager, sld.IInterferenceDetectionMgr)
    mgr.TreatCoincidenceAsInterference = False
    mgr.TreatSubAssembliesAsComponents = False
    mgr.IncludeMultibodyPartInterferences = False
    mgr.MakeInterferingPartsTransparent = False
    mgr.CreateFastenersFolder = False
    mgr.IgnoreHiddenBodies = True
    mgr.ShowIgnoredInterferences = False
    mgr.UseTransform = False
    mgr.NonInterferingComponentDisplay = 0
    t0 = time.time()
    rows = []
    for raw in mgr.GetInterferences() or []:
        it = wrap(raw, sld.IInterference)
        cps = [wrap(x, sld.IComponent2) for x in (it.Components or [])]
        rows.append(dict(components=[cp.Name2 for cp in cps], files=[Path(cp.GetPathName()).stem.replace('V17_', '') for cp in cps],
                         mm3=round(it.Volume * 1e9, 3)))
    mgr.Done()
    sw.CloseDoc(m.GetTitle())
    fst = lambda f: f.startswith(('fst_', 'spring_plunger', 'plunger_', 'washer'))      # noqa: E731  (Nov 19: the plunger's parts)
    fov = [r for r in rows if any(f.startswith('env_d435_fov') for f in r['files'])]   # round 15: the FOV envelopes start inside the camera
    rows = [r for r in rows if r not in fov]
    part_part_all = [r for r in rows if not any(fst(f) for f in r['files'])]
    # vendor models overlapping themselves, listed but not counted as findings (v12 shows the same 36): the SO-101's official parts at their
    # joints, and the motor model's pins running into their leads. Anything between a printed / purchased part and anything else is real.
    vendor_internal = [r for r in part_part_all if all(f.startswith('arm_') for f in r['files'])
                       or all(f.startswith(('xt30_', 'lead_')) for f in r['files'])]
    # Nov 11 (harness): leads sharing a path are drawn as separate round tubes through the same space (built, one bundle), and each motor
    # bundle starts inside the motor model's own lead stubs: listed, not findings. A harness item against anything else is a finding
    harness_bundled = [r for r in part_part_all if r not in vendor_internal and all(f.startswith(('harness_lead', 'harness_plug_xt90', 'xt30_', 'lead_pos', 'lead_neg'))
                                                                                  for f in r['files'])]
    own = MAN.get('harness_own', {})                                   # a lead running into the back of its own end plug (its termination)

    def ends_in_own(r):
        lead = [f for f in r['files'] if f in own]
        return len(lead) == 1 and len(r['files']) == 2 and next(f for f in r['files'] if f != lead[0]) in own[lead[0]]
    harness_ends = [r for r in part_part_all if r not in vendor_internal and r not in harness_bundled and ends_in_own(r)]
    # v14: each roller's sleeve is 0.1 too long at each end and presses into its click seats in the hub (by design, ~4.7 mm3 per sleeve)
    press_fit = [r for r in part_part_all if r not in vendor_internal and len(r['files']) == 2 and r['mm3'] <= SLEEVE_PRESS_MM3
                 and sorted(f.removesuffix('_m') for f in r['files']) == ['roller_sleeve', 'wheel_hub']]
    # v15: each 627's bore on a static spigot (7.2 mm in its 7.0 bore, coupon_627's fit): ~6.7 mm3 a spigot, by design
    spigot_fit = [r for r in part_part_all if r not in vendor_internal and len(r['files']) == 2 and r['mm3'] <= 8.0
                  and any(f.startswith('bearing_627') for f in r['files']) and any(f.startswith(('rx_hanger', 'rx_beam', 'rx_pin')) for f in r['files'])]
    # v15: the bearings' press fits by design: each 687 on its roller sleeve (7.15 in the 7.0 bore, coupon_687), each 627 in its fork seat
    # (21.95 seat on the 22.0 race, coupon_627); and plain contacts (under 0.02 mm3: touching faces the detection counts)
    def pair(r, a_, b_):
        f = sorted(x.removesuffix('_m') for x in r['files'])
        return len(f) == 2 and any(x.startswith(a_) for x in f) and any(x.startswith(b_) for x in f)
    bearing_fit = [r for r in part_part_all if r not in vendor_internal and r not in spigot_fit and r['mm3'] <= 14.0
                   and (pair(r, 'bearing_687', 'roller_sleeve') or pair(r, 'bearing_627', 'pod_fork'))]
    contact = [r for r in part_part_all if r not in vendor_internal and r['mm3'] < 0.02]
    vendor_internal += harness_bundled + harness_ends + press_fit + spigot_fit + bearing_fit + [r for r in contact if r not in bearing_fit]
    part_part = [r for r in part_part_all if r not in vendor_internal]
    def allowed(r):                                                    # a thread: ~1 mm3 per mm of screw (Ø2.8 pilot), + FST_THREAD_MM3
        import re
        m_ = [re.match(r'fst_M[\d.p]+x([\d.]+)_', f) for f in r['files']]
        L_ = max([float(x.group(1)) for x in m_ if x] or [0.0])
        return FST_THREAD_MM3 + 1.0 * L_
    fst_big = [r for r in rows if any(fst(f) for f in r['files']) and r['mm3'] > allowed(r)]
    threads = [r for r in rows if any(fst(f) for f in r['files']) and r['mm3'] <= allowed(r)]
    rep = dict(seconds=round(time.time() - t0), interferences=len(rows), part_part=part_part, vendor_internal_count=len(vendor_internal),
               harness_bundled_count=len(harness_bundled), harness_lead_into_own_plug_count=len(harness_ends), sleeve_press_fit_count=len(press_fit), spigot_press_fit_count=len(spigot_fit), bearing_press_fit_count=len(bearing_fit), contact_count=len(contact),
               vendor_internal=vendor_internal, fastener_over_thread=fst_big,
               threads=len(threads), thread_rows=threads, d435_fov_rows=fov, note=f'fastener rows under {FST_THREAD_MM3:g} mm3 are screws thread-formed into their pilots')
    rep['pass'] = not part_part and not fst_big
    VAL.mkdir(parents=True, exist_ok=True)
    rep['suppressed'] = list(suppress)
    (VAL / out).write_text(json.dumps(rep, indent=1))
    print(json.dumps({k: v for k, v in rep.items() if k not in ('thread_rows', 'vendor_internal')}, indent=1)[:6000], flush=True)


def stage_paths(sw):
    """the one-folder rule (cad/solidworks.md, Fernando Nov 9): every component of the whole robot, at every depth, is a file inside cad/v17, and
    every one of this version's files is a saved one. Fails if any component points elsewhere. -> validation/solidworks/paths.json"""
    S.discard(sw, 'V17_robot.SLDASM')
    m = S.open_doc(sw, asm_path('robot'), 2)
    root = str(HERE.parent.resolve()).lower()
    comps = M.comps(m)                                                 # every depth
    by_path = {}
    for cp in comps.values():
        by_path[cp.GetPathName()] = by_path.get(cp.GetPathName(), 0) + 1
    outside = sorted(p for p in by_path if not str(Path(p).resolve()).lower().startswith(root))
    kinds = {}
    for p in by_path:
        kinds[Path(p).suffix.upper()] = kinds.get(Path(p).suffix.upper(), 0) + 1
    rep = dict(components=len(comps), top_level=len(M.comps(m, True)), files=len(by_path), file_kinds=kinds, outside_v17=outside,
               suppressed=sum(1 for cp in comps.values() if cp.GetSuppression2() == 0),      # IsSuppressed() is also True for lightweight parts
               lightweight=sum(1 for cp in comps.values() if cp.GetSuppression2() in (1, 4)), hidden=sum(1 for cp in comps.values() if not cp.Visible),
               pass_=not outside)
    rep['pass'] = rep.pop('pass_')
    sw.CloseDoc(m.GetTitle())
    VAL.mkdir(parents=True, exist_ok=True)
    (VAL / 'paths.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps(rep, indent=1)[:3000], flush=True)
    if outside:
        raise RuntimeError(f'{len(outside)} component files are outside cad/v17')


def stage_views(sw):
    """the robot's isometric and trimetric views -> validation/robot/ (the assembly is closed without saving)"""
    out = HERE.parent / 'validation' / 'robot'
    out.mkdir(parents=True, exist_ok=True)
    m = S.open_doc(sw, asm_path('robot'), 2)
    sw.ActivateDoc3(m.GetTitle(), False, 0, 0)
    v = wrap(m.ActiveView, sld.IModelView)
    v.EnableGraphicsUpdate = True
    m.FeatureManager.EnableFeatureTree = True
    for name, view in (('iso', '*Isometric'), ('trimetric', '*Trimetric')):
        m.ShowNamedView2(view, -1)
        m.ViewZoomtofit2()
        m.GraphicsRedraw2()
        time.sleep(2)
        ok, e, w = m.Extension.SaveAs3(str(out / f'solidworks_robot_{name}.png'), 0, 1, None, None, 0, 0)
        print(f'  {name}: saved {ok} {e} {w}', flush=True)
    sw.CloseDoc(m.GetTitle())


def stage_views_close(sw):
    """close-up views of the robot itself: the D435's 500 mm field envelopes hidden for the picture only (the assembly is closed without
    saving, so nothing changes in the file), zoom to fit -> validation/robot/solidworks_robot_<view>_close.png"""
    out = HERE.parent / 'validation' / 'robot'
    out.mkdir(parents=True, exist_ok=True)
    S.discard(sw, 'V17_robot.SLDASM')
    m = S.open_doc(sw, asm_path('robot'), 2)
    sw.ActivateDoc3(m.GetTitle(), False, 0, 0)
    v = wrap(m.ActiveView, sld.IModelView)
    v.EnableGraphicsUpdate = True
    m.FeatureManager.EnableFeatureTree = True
    hidden = 0
    for n, cp in M.comps(m).items():
        if 'env_d435_fov' in n:
            cp.Visible = 0                                         # swComponentHidden
            hidden += 1
    print(f'  hid {hidden} field envelopes (display only)', flush=True)
    # the robot's box in SolidWorks' frame (m): robot y -> X, z -> Y, x -> Z; Ø465 bumper, 260 mm tall (zoom-to-fit counts the hidden envelopes)
    box = (-0.360, -0.075, -0.360, 0.360, 0.340, 0.360)               # about 1.5x the robot: the saved picture is a wide window, and ViewZoomTo2 fits the box's width
    for name, view in (('iso', '*Isometric'), ('front', '*Front'), ('right', '*Right'), ('top', '*Top')):
        m.ShowNamedView2(view, -1)
        m.ClearSelection2(True)
        m.ViewZoomTo2(*box)
        m.GraphicsRedraw2()
        time.sleep(2)
        ok, e, w = m.Extension.SaveAs3(str(out / f'solidworks_robot_{name}_close.png'), 0, 1, None, None, 0, 0)
        print(f'  {name}: saved {ok} {e} {w}', flush=True)
    sw.CloseDoc(m.GetTitle())


def main():
    sw = connect()
    try:
        for st in sys.argv[1:]:
            print('==', st, flush=True)
            close_robot(sw)                                # parts opened by the previous stage hold memory (internal errors by stage 5)
            if st.startswith('group_'):                    # one group: `group_upper` (SolidWorks dies building several big ones in a row)
                stage_groups(sw, st[6:])
            else:
                globals()['stage_' + st](sw)
    finally:
        release(sw)                                        # the Modify popup preference and CommandInProgress, as found


if __name__ == '__main__':
    main()
