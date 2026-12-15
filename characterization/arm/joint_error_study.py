"""Is anything left to calibrate in the arm? (Dec 8; Fernando: "why can't we get better?")

The cube run's fit leaves ~1 px per view (median) where the tags' corners jitter 0.24 px on a still arm: most of what
is left is the arm doing something the model doesn't describe. This tries richer models of the joints and scores each
on poses it never saw (k-fold within a session, then the session's live check), so a model that only fits noise gains
nothing:

  plain          zeros, links, camera, block, tags (what tagcal.solve installed until Dec 8)
  + sag          + compliance past the encoders times the gravity torque (lift, elbow, wrist flex)
  + enc 1x       + each joint's error as a sin / cos of its angle (an encoder magnet off centre; it takes up the
                 sag's shape too): the winner on held-out poses, installed by tagcal.solve since Dec 8
  + enc 1x 2x    + the second harmonic too (a tilted or elliptical field)
  + sag enc 1x 2x

    python joint_error_study.py ~/omni_data/pen/tagcal_20261208_103516:~/omni_data/pen/cubecheck_20261208_105036 ...

Each argument is a tagcal session, optionally ':' a live-check session taken right after it (same grip, same camera).
Writes joint_error_study.json beside the first session. Run in WSL (the omni-ros venv, omni_ws sourced).
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tagcal as tc  # noqa: E402
from omni_arm.kinematics import ArmConfig, ArmKinematics  # noqa: E402
from omni_calib import arm_calib as ac  # noqa: E402
from omni_calib.geometry import inv  # noqa: E402
from omni_calib.targets import tag_corners  # noqa: E402


MODELS = {
    "plain": dict(sag=False, basis=None),
    "+ sag": dict(sag=True, basis=None),
    "+ enc 1x": dict(sag=False, basis=ac.harmonics(1)),
    "+ enc 1x 2x": dict(sag=False, basis=ac.harmonics(1, 2)),
    "+ sag enc 1x 2x": dict(sag=True, basis=ac.harmonics(1, 2)),
}


def load(d: Path):
    sess = json.loads((d / "session.json").read_text())
    raw = tc.with_factory_colour(json.loads((d / "config.json").read_text()), sess.get("colour"))
    cam = tc.camera_from_info(sess["colour"])
    block0, tags = tc.load_cube(d / "tag_cube_geometry.json" if (d / "tag_cube_geometry.json").exists() else tc.CUBE)
    kin = ArmKinematics(ArmConfig(tc._tmp_cfg(raw)))
    grav = tc.gravity_fn(kin, block0, float(sess.get("cube_kg") or tc.CUBE_KG))
    return dict(raw=raw, cam=cam, block0=block0, tags=tags, grav=grav, obs=tc.detect_session(d, set(tags)))


def fit(S, obs, m):
    return ac.calibrate_arm(obs, S["raw"]["arm"]["chain"], S["cam"], ac.frame_pose(S["raw"], "d435_color_optical_frame"),
                            S["block0"], S["tags"], gravity=S["grav"] if m["sag"] else None, sigma_px=0.5,
                            prior=tc.KEYED_PRIOR, zero_joints=(1, 2, 3, 4), fit=tc.FIT, joint_basis=m["basis"])


def score(res, obs, S):
    """Per view: rms px, and the cube's centre where the model puts it against where its tags put it (mm, 3D: the
    along-the-view part the px hide), both in the colour camera's frame."""
    import tagcal_depth
    mdl = ac.model(res)
    Tc_inv = inv(res["T_base_cam"])
    tags_ = res.get("tags_eff") or S["tags"]
    cam = res.get("cam_eff") or S["cam"]
    px, mm = [], []
    for o in obs:
        M = Tc_inv @ mdl(o["q"], S["grav"](o["q"]) if res["sag_on"] else None) @ res["T_gripper_block"]
        e = []
        for i, uv in o["tags"].items():
            Tt, s = tags_[i]
            P = np.c_[tag_corners(s), np.ones(4)] @ (M @ Tt).T
            e.append(cam.project(P[:, :3]) - np.asarray(uv, float))
        px.append(float(np.sqrt(np.mean(np.concatenate(e) ** 2))))
        T_tag, _ = tagcal_depth.cube_in_colour(cam, o["tags"], tags_)
        mm.append(1000 * float(np.linalg.norm(M[:3, 3] - T_tag[:3, 3])) if T_tag is not None else np.nan)
    return np.array(px), np.array(mm)


def main(args):
    out = {}
    loaded = []
    for a in args:
        d, _, live = a.partition(":")
        d = Path(d).expanduser()
        S = load(d)
        obs = S["obs"]
        # gross outliers out first, as tagcal.solve does (a misdetection, a pose that hadn't settled)
        base = fit(S, obs, MODELS["plain"])
        per, _ = score(base, obs, S)
        obs = [o for o, r in zip(obs, per) if r <= max(3.0, 4 * np.median(per))]
        rng = np.random.default_rng(0)
        folds = np.array_split(rng.permutation(len(obs)), 5)
        L = load(Path(live).expanduser()) if live else None
        rep = {}
        print(f"== {d.name}: {len(obs)} views (5-fold), live check {Path(live).name if live else 'none'}", flush=True)
        for name, m in MODELS.items():
            t0 = time.time()
            held_px, held_mm = [], []
            for f in folds:
                tr = [o for k, o in enumerate(obs) if k not in set(f)]
                r = fit(S, tr, m)
                p, q = score(r, [obs[k] for k in f], S)
                held_px.append(p)
                held_mm.append(q)
            hp, hm = np.concatenate(held_px), np.concatenate(held_mm)
            full = fit(S, obs, m)
            fp, _ = score(full, obs, S)
            row = dict(fit_rms_px=float(np.sqrt(np.mean(fp ** 2))), held_rms_px=float(np.sqrt(np.mean(hp ** 2))),
                       held_median_px=float(np.median(hp)), held_median_mm=float(np.nanmedian(hm)),
                       held_p90_mm=float(np.nanpercentile(hm, 90)), joint_basis_deg=full.get("joint_basis_deg"),
                       sag_deg_per_nm=full.get("sag_deg_per_nm"))
            if L is not None:
                lp, lm = score(full, L["obs"], L)
                row.update(live_rms_px=float(np.sqrt(np.mean(lp ** 2))), live_median_mm=float(np.nanmedian(lm)),
                           live_p90_mm=float(np.nanpercentile(lm, 90)), live_n=len(lp))
            rep[name] = row
            print(f"  {name:16s} fit {row['fit_rms_px']:.3f} px | held out {row['held_rms_px']:.3f} px rms, "
                  f"cube {row['held_median_mm']:.2f} mm (90% {row['held_p90_mm']:.2f})"
                  + (f" | live {row['live_rms_px']:.3f} px, cube {row['live_median_mm']:.2f} mm "
                     f"(90% {row['live_p90_mm']:.2f}, {row['live_n']} poses)" if L is not None else "")
                  + f"  [{time.time() - t0:.0f} s]", flush=True)
            if row["joint_basis_deg"]:
                print("      per joint (deg; sin, cos[, sin 2x, cos 2x]): " + "; ".join(
                    f"{j} " + " ".join(f"{v:+.2f}" for v in c) for j, c in row["joint_basis_deg"].items()), flush=True)
        out[d.name] = rep
        loaded.append((d.name, S, obs, L, {n: fit(S, obs, m) for n, m in MODELS.items()}))
    if len(loaded) > 1:
        print("== across sessions: fitted on one, scored on the other's poses (cube centre vs tags, median mm)")
        tr = {}
        for na, Sa, _, _, fits in loaded:
            for nb, Sb, ob, Lb, _ in loaded:
                if na == nb:
                    continue
                for n, r in fits.items():
                    _, m1 = score(r, ob, Sb)
                    row = dict(median_mm=float(np.nanmedian(m1)), p90_mm=float(np.nanpercentile(m1, 90)))
                    if Lb is not None:
                        _, m2 = score(r, Lb["obs"], Lb)
                        row.update(live_median_mm=float(np.nanmedian(m2)), live_p90_mm=float(np.nanpercentile(m2, 90)))
                    tr[f"{na} -> {nb}: {n}"] = row
                    print(f"  {na} -> {nb}  {n:16s} {row['median_mm']:.2f} mm (90% {row['p90_mm']:.2f})"
                          + (f" | its live check {row['live_median_mm']:.2f} mm (90% {row['live_p90_mm']:.2f})"
                             if Lb is not None else ""), flush=True)
        out["across"] = tr
    first = Path(args[0].partition(":")[0]).expanduser()
    (first / "joint_error_study.json").write_text(json.dumps(out, indent=1))
    print(f"wrote {first / 'joint_error_study.json'}")


if __name__ == "__main__":
    main(sys.argv[1:])
