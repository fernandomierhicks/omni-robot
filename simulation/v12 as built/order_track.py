"""order_track.py DIR [OUTPNG]: order tracking of the black box's vibration against each wheel's own rotation, a Campbell
view (peak frequency vs wheel revolutions per second), and wheel-lift signs.

DIR: the black box's tables (mcu_log.py) or the MCU's SD log's (sd_log.py, Dec 2). With the SD log each wheel's angle is
its motor's own (motor.csv: every 500 Hz status frame, unwrapped), not the speed integrated, the IMU is the
accelerometer's 500 Hz (the windows scale with the rate), and an angle-synchronous average puts each bump at an angle
of its wheel: which roller (and row) kicks, relative to the motor's zero (mark the roller at the floor at angle 0 once
to name them)."""
import os
import sys
import numpy as np
from bbload import load

d = sys.argv[1]
png = sys.argv[2] if len(sys.argv) > 2 else None
s, im = load(f"{d}/state.csv"), load(f"{d}/imu.csv")
T0 = s["t_mcu"][0]
ts, ti = s["t_mcu"] - T0, im["t_mcu"] - T0
FS_IMU = 1.0 / float(np.median(np.diff(ti)))
MOT = load(f"{d}/motor.csv") if os.path.exists(f"{d}/motor.csv") else None    # the SD log: the measured angles
ANG = {}
if MOT is not None:
    for k in range(4):
        sel = MOT["wheel"] == k
        if sel.sum() > 10:
            ANG[k] = (MOT["t"][sel] - T0, MOT["angle"][sel])
print(f"IMU at {FS_IMU:.0f} Hz; wheel angles {'measured (the motors)' if ANG else 'integrated from the speeds'}")
W = np.vstack([s[f"wheel_vel_{k}"] for k in range(4)]).T
Wc = np.vstack([s[f"wheel_cmd_{k}"] for k in range(4)]).T
I = np.vstack([s[f"wheel_cur_{k}"] for k in range(4)]).T
NAMES = ["FL", "RL", "RR", "FR"]
# IMU into base_link (the Pi's in-use mount: yaw 180, pitch -9.5)
x, y, z, w = 0.082808, 0.0, 0.996566, 0.0
Rm = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
               [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
               [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
A = np.vstack([im[f"accel_{k}"] for k in range(3)]).T @ Rm.T
Gy = np.vstack([im[f"gyro_{k}"] for k in range(3)]).T @ Rm.T
J_PINV = np.array([[-0.0247487373, -0.0247487373, 0.0247487373, 0.0247487373],
                   [0.0247487373, -0.0247487373, -0.0247487373, 0.0247487373],
                   [0.119863014, 0.119863014, 0.119863014, 0.119863014]])
sp = np.hypot(*(J_PINV @ W.T)[:2])

PPR = 48                 # samples per revolution after resampling
NREV = 3                 # revolutions per block: order resolution 1/3
MAXO = 24


def segments(t, ok, maxgap):
    """Index ranges of contiguous samples where ok holds and no gap exceeds maxgap."""
    idx = np.where(ok)[0]
    if not len(idx):
        return []
    br = np.where((np.diff(idx) > 1) | (np.diff(t[idx]) > maxgap))[0]
    st = np.r_[idx[0], idx[br + 1]]
    en = np.r_[idx[br], idx[-1]]
    return [(a, b) for a, b in zip(st, en) if b - a > 20]


def order_spectra(tw, wv, sigs, ts_sig, meas=None):
    """Blocks of NREV revolutions of one wheel (speed wv on times tw, one sign, > 3 rad/s): each signal resampled at
    PPR per revolution of that wheel's angle (meas = (t, angle): its motor's measured angle; else the speed
    integrated), detrended per block, FFT -> power per order. Returns (orders, list of mean spectra per signal, n blocks,
    mean rev/s)."""
    out = [np.zeros(NREV * PPR // 2 + 1) for _ in sigs]
    n, revs = 0, []
    for sgn in (1, -1):
        for a, b in segments(tw, (sgn * wv > 2.0), 0.03):
            tt = tw[a:b + 1]
            if meas is not None:
                th = (np.interp(tt, meas[0], meas[1]) - np.interp(tt[0], meas[0], meas[1])) * sgn
                th = np.maximum.accumulate(th)            # (0.1 deg steps: never backwards for the resampling)
            else:
                th = np.r_[0, np.cumsum(0.5 * (wv[a + 1:b + 1] + wv[a:b]) * np.diff(tw[a:b + 1]))] * sgn
            total = th[-1] / (2 * np.pi)
            for k0 in range(int(total // NREV)):
                ang = 2 * np.pi * (k0 * NREV + np.arange(NREV * PPR) / PPR)
                tq = np.interp(ang, th, tt)
                # the signal's own sampling must cover the block (no gaps)
                good = True
                specs = []
                for sig, tsig in zip(sigs, ts_sig):
                    j0, j1 = np.searchsorted(tsig, [tq[0], tq[-1]])
                    if j1 - j0 < 0.8 * (tq[-1] - tq[0]) / np.median(np.diff(tsig)) or np.max(np.diff(tsig[j0:j1 + 1])) > 0.03:
                        good = False
                        break
                    v = np.interp(tq, tsig, sig)
                    v = v - np.polyval(np.polyfit(np.arange(len(v)), v, 2), np.arange(len(v)))
                    specs.append(np.abs(np.fft.rfft(v * np.hanning(len(v)))) ** 2)
                if not good:
                    continue
                for o, sp_ in zip(out, specs):
                    o += sp_
                n += 1
                revs.append(total / (tt[-1] - tt[0]))
    orders = np.fft.rfftfreq(NREV * PPR, 1.0 / PPR)
    return orders, [o / max(n, 1) for o in out], n, (np.mean(revs) if revs else 0)


def peaks(orders, P, k=6):
    m = (orders >= 0.5) & (orders <= MAXO)
    o, p = orders[m], P[m]
    loc = [i for i in range(1, len(p) - 1) if p[i] > p[i - 1] and p[i] >= p[i + 1]]
    loc = sorted(loc, key=lambda i: -p[i])[:k]
    tot = p.sum()
    return [(round(float(o[i]), 2), round(float(p[i] / tot * 100), 1)) for i in sorted(loc, key=lambda i: o[i])]


print("=== ORDER TRACKING (each wheel's own revolutions; peaks as order: % of the signal's power in 0.5-24 orders)")
results = {}
for k in range(4):
    o, (Pw, Pi, Pz, Pr, Pp), n, rv = order_spectra(ts, W[:, k], [W[:, k], I[:, k], A[:, 2], Gy[:, 0], Gy[:, 1]],
                                                    [ts, ts, ti, ti, ti], ANG.get(k))
    results[k] = (o, Pw, Pi, Pz)
    if n == 0:
        print(f" {NAMES[k]}: no steady blocks"); continue
    print(f" {NAMES[k]} ({n} blocks of {NREV} revs, {rv:.2f} rev/s mean):")
    for lab, P in [("wheel speed", Pw), ("wheel current", Pi), ("IMU vertical", Pz), ("roll rate", Pr), ("pitch rate", Pp)]:
        print(f"    {lab:14s} {peaks(o, P)}")

# --- Campbell: frequency windows, the strongest peaks of IMU z and each wheel's speed ripple vs the wheel's rev/s
print("\n=== CAMPBELL (1.28 s windows): strongest peak of the IMU's vertical acceleration and of each wheel's speed "
      "ripple, frequency against rev/s")
camp = []
NW = int(round(1.28 * FS_IMU / 2)) * 2           # 1.28 s windows (128 samples at the black box's 100 Hz)
for a in range(0, len(ti) - NW, NW // 4):
    sl = slice(a, a + NW)
    if np.max(np.diff(ti[sl])) > 0.03:
        continue
    t0, t1 = ti[sl][0], ti[sl][-1]
    js = (ts >= t0) & (ts <= t1)
    if js.sum() < 200 or np.max(np.diff(ts[js])) > 0.02:
        continue
    rev = np.abs(W[js]).mean(0) / (2 * np.pi)
    if rev.max() < 0.4:
        continue
    zz = A[sl, 2] - A[sl, 2].mean()
    f = np.fft.rfftfreq(NW, np.median(np.diff(ti[sl])))
    P = np.abs(np.fft.rfft(zz * np.hanning(NW))) ** 2
    k4 = int(round(4 * NW / 128))                # skip below ~3 Hz, as before
    fz = f[np.argmax(P[k4:]) + k4]
    row = [t0, rev.mean(), fz, float(zz.std())]
    tsw = ts[js]
    for k in range(4):
        v = W[js, k] - np.convolve(W[js, k], np.ones(9) / 9, "same")
        v = v[5:-5]
        fw = np.fft.rfftfreq(len(v), np.median(np.diff(tsw)))
        Pw = np.abs(np.fft.rfft(v * np.hanning(len(v)))) ** 2
        row += [rev[k], fw[np.argmax(Pw[3:]) + 3]]
    camp.append(row)
C = np.array(camp)
if len(C):
    print(f"  {len(C)} windows. IMU vertical peak: median {np.median(C[:,2]):.1f} Hz, as orders of the mean wheel {np.median(C[:,2]/C[:,1]):.1f} "
          f"(spread of Hz {np.percentile(C[:,2],25):.1f}-{np.percentile(C[:,2],75):.1f}; of orders {np.percentile(C[:,2]/C[:,1],25):.1f}-{np.percentile(C[:,2]/C[:,1],75):.1f})")
    for lo, hi in [(0.4, 0.8), (0.8, 1.3), (1.3, 1.8), (1.8, 2.6), (2.6, 4)]:
        b = (C[:, 1] >= lo) & (C[:, 1] < hi)
        if b.sum():
            print(f"   wheels {lo}-{hi} rev/s (n={b.sum():3d}): IMU z peak {np.median(C[b,2]):5.1f} Hz (order {np.median(C[b,2]/C[b,1]):4.1f}), "
                  f"z std {np.median(C[b,3]):.2f}; wheel ripple peaks {[round(float(np.median(C[b,5+2*k])),1) for k in range(4)]} Hz")
    # how well a fixed frequency vs a fixed order explains the IMU peak
    fz, rv = C[:, 2], C[:, 1]
    print(f"  IMU peak frequency vs rev/s: slope {np.polyfit(rv, fz, 1)[0]:.1f} Hz per rev/s, corr {np.corrcoef(rv, fz)[0,1]:.2f} "
          f"(an order line: slope = order, corr high; a resonance: slope ~0)")

# --- the SD log: each bump at an angle of its wheel (angle-synchronous average)
if ANG:
    print("\n=== ANGLE-SYNCHRONOUS AVERAGE (the SD log: each wheel's measured angle, 5 deg bins, steady > 3 rad/s): the "
          "vertical acceleration above ~11 Hz and the motor's current by the wheel's angle, from the motor's zero")
    nb = int(round(0.09 * FS_IMU)) | 1
    zh = A[:, 2] - np.convolve(A[:, 2], np.ones(nb) / nb, "same")
    for k, (ta, aa) in ANG.items():
        wk = np.interp(ti, ts, W[:, k])
        ok = (np.abs(wk) > 3.0) & np.r_[True, np.diff(ti) < 0.03]
        if ok.sum() < 500:
            print(f" {NAMES[k]}: too little steady driving")
            continue
        phase = np.mod(np.interp(ti, ta, aa), 2 * np.pi)
        bins = (phase / (2 * np.pi) * 72).astype(int) % 72
        prof = np.array([np.sqrt(np.mean(zh[ok & (bins == j)] ** 2)) if np.any(ok & (bins == j)) else np.nan
                         for j in range(72)])
        im_ = np.mod(np.interp(ts, ta, aa), 2 * np.pi)
        okc = np.abs(W[:, k]) > 3.0
        bc = (im_ / (2 * np.pi) * 72).astype(int) % 72
        cur = np.array([np.mean(np.abs(I[okc & (bc == j), k])) if np.any(okc & (bc == j)) else np.nan
                        for j in range(72)])
        loc = [j for j in range(72) if prof[j] >= np.nanmax([prof[(j - 1) % 72], prof[(j + 1) % 72]])]
        loc = sorted(loc, key=lambda j: -prof[j])[:12]
        print(f" {NAMES[k]} ({ok.sum()} IMU samples): z rms by angle {np.nanmin(prof):.2f}-{np.nanmax(prof):.2f} m/s^2; "
              f"the 12 strongest bins at {sorted(j * 5 for j in loc)} deg; current {np.nanmin(cur):.2f}-"
              f"{np.nanmax(cur):.2f} A")

# --- lift signs
print("\n=== WHEELS OFF THE FLOOR? (real data)")
az = A[:, 2]
mv = np.interp(ti, ts, sp) > 0.3
okI = np.r_[True, np.diff(ti) < 0.03]
for lo, hi in [(0.3, 0.7), (0.7, 1.1), (1.1, 1.6), (1.6, 2.3)]:
    b = mv & okI & (np.interp(ti, ts, sp) >= lo) & (np.interp(ti, ts, sp) < hi)
    if b.sum() > 20:
        print(f"  {lo}-{hi} m/s: body vertical specific force (g=9.71) min {az[b].min():.1f}, p1 {np.percentile(az[b],1):.1f}, "
              f"share < 0.5 g {np.mean(az[b] < 4.85)*100:.1f}%, < 0.2 g {np.mean(az[b] < 1.94)*100:.1f}%; > 1.5 g {np.mean(az[b] > 14.6)*100:.1f}%")
# a wheel's current dropping out while the others pull: in steady driving windows
print("  current drop-outs (|i| < 0.1 A while the wheel turns > 5 rad/s and the robot drives > 0.5 m/s; vs the same wheel's median |i| then):")
dmv = sp > 0.5
for k in range(4):
    b = dmv & (np.abs(W[:, k]) > 5)
    if b.sum() > 50:
        print(f"    {NAMES[k]}: {np.mean(np.abs(I[b,k]) < 0.1)*100:4.1f}% of samples, median |i| {np.median(np.abs(I[b,k])):.2f} A, "
              f"p5 {np.percentile(np.abs(I[b,k]),5):.2f} A")

if png and len(C):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(16, 5))
    rv = np.linspace(0, C[:, 1].max() * 1.1, 10)
    ax[0].scatter(C[:, 1], C[:, 2], s=10 + 4 * C[:, 3], alpha=0.5, label="IMU vertical peak")
    for kk in range(4):
        ax[0].scatter(C[:, 4 + 2 * kk], C[:, 5 + 2 * kk], s=6, alpha=0.25, marker="x")
    for oo in (1, 2, 6, 12):
        ax[0].plot(rv, oo * rv, "--", lw=0.8, label=f"order {oo}")
    ax[0].axhline(20, color="k", lw=0.6, ls=":", label="20 Hz")
    ax[0].set_xlabel("wheel rev/s"); ax[0].set_ylabel("peak Hz"); ax[0].set_ylim(0, 50); ax[0].legend(fontsize=7)
    ax[0].set_title("Campbell: peaks vs wheel speed (x = wheel speed ripple)")
    o = results[0][0]
    for kk in range(4):
        if results[kk][1].sum() > 0:
            ax[1].semilogy(o, results[kk][3] / results[kk][3][(o > 0.5)].sum(), lw=0.8, label=f"IMU z vs {NAMES[kk]} angle")
    ax[1].set_xlim(0, MAXO); ax[1].set_xlabel("order (per wheel revolution)"); ax[1].legend(fontsize=7)
    ax[1].set_title("IMU vertical in each wheel's angle domain")
    for kk in range(4):
        if results[kk][1].sum() > 0:
            ax[2].semilogy(o, results[kk][2] / results[kk][2][(o > 0.5)].sum(), lw=0.8, label=f"{NAMES[kk]} current")
    ax[2].set_xlim(0, MAXO); ax[2].set_xlabel("order"); ax[2].legend(fontsize=7); ax[2].set_title("each motor's current ripple")
    fig.tight_layout(); fig.savefig(png, dpi=110)
    print("->", png)
