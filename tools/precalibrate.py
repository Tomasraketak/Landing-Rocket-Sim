"""Pre-flight calibration of the TVC attitude gains.

Fits three numbers on the ground, to be stored in flash and looked up before the burn:

    omega_n_base   attitude-loop bandwidth at the reference entry speed  [rad/s]
    zeta           closed-loop damping ratio                            [-]
    wn_slope       d(omega_n)/d|Vz0| -- a bandwidth SCHEDULE on entry speed

The entry state is known before ignition, so scheduling on it is a pre-flight table
lookup, not in-flight adaptation. Everything is fitted under COMMON RANDOM NUMBERS: every
candidate flies the identical scenario list, so the ranking is a real ranking rather than
sampling noise.

The objective is the smooth mean penalty, not the pass/fail rate, so the search has usable
gradient information even where the success rate saturates.

Run: python3 tools/precalibrate.py            (~3 min)
     python3 tools/precalibrate.py --quick
"""
import argparse
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import lander_v2 as L

STAGE = 3
OPTS = L.OPT_ALTIGN
KP, KI, KD = 2.10, 0.45, 1.05


def evaluate(vx_a, vz_a, seeds, profile, wn, zeta, kia, slope, out):
    L.run_mc(STAGE, vx_a, vz_a, seeds, KP, KI, KD, wn, zeta, kia,
             OPTS, 1.0, False, profile, out, slope)
    sc = L.score(out)
    return sc, out


def sweep(vx_a, vz_a, seeds, profile, wns, zetas, kias, slopes, out, tag):
    best = None
    n_eval = 0
    for wn in wns:
        for z in zetas:
            for kia in kias:
                for sl in slopes:
                    sc, _ = evaluate(vx_a, vz_a, seeds, profile, wn, z, kia, sl, out)
                    n_eval += 1
                    if best is None or sc['pen'] < best[0]:
                        best = (sc['pen'], wn, z, kia, sl, sc['strict'])
    print(f"  {tag:<12} {n_eval:3d} candidates -> omega_n {best[1]:5.2f}, zeta {best[2]:4.2f}, "
          f"ki {best[3]:4.2f}, slope {best[4]:+.3f}   penalty {best[0]:.4f}  "
          f"strict {best[5]:.2f} %")
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--profile', type=int, default=1,
                    help='dispersion profile to calibrate against (default 1 = full)')
    args = ap.parse_args()

    n_per = 6 if args.quick else 16
    vx_a, vz_a, seeds, vxs, vzs = L.build_scenarios(n_per)
    out = np.zeros((len(seeds), L.N_OUT))
    prof = args.profile

    print("=" * 78)
    print("TVC ATTITUDE-GAIN PRE-CALIBRATION")
    print("=" * 78)
    print(f"scenarios per candidate : {len(seeds)} (common random numbers)")
    print(f"calibrating against     : profile {prof} — {L.PROFILE_NAMES[prof]}")
    print(f"objective               : mean quadratic penalty (smooth, not pass/fail)")
    print()
    print("compiling...", flush=True)
    evaluate(vx_a[:4], vz_a[:4], seeds[:4], prof, 9.0, 1.0, 0.0, 0.0, np.zeros((4, L.N_OUT)))

    t0 = time.time()
    print("\ncoarse-to-fine search:")
    # -- stage 1: bandwidth and damping, no schedule --
    b = sweep(vx_a, vz_a, seeds, prof,
              (5.0, 8.0, 11.0, 15.0, 20.0, 26.0), (0.6, 0.8, 1.0, 1.3),
              (0.0,), (0.0,), out, "coarse")
    wn, z = b[1], b[2]
    # -- stage 2: refine, and let the integral in --
    b = sweep(vx_a, vz_a, seeds, prof,
              tuple(np.round(np.clip(np.arange(wn - 3, wn + 3.01, 1.5), 4, 34), 2)),
              tuple(np.round(np.clip(np.arange(z - 0.2, z + 0.201, 0.1), 0.4, 2.0), 2)),
              (0.0, 1.0, 2.5), (0.0,), out, "refine")
    wn, z, kia = b[1], b[2], b[3]
    # -- stage 3: fit the bandwidth schedule on entry speed --
    b = sweep(vx_a, vz_a, seeds, prof,
              tuple(np.round(np.clip(np.arange(wn - 1.5, wn + 1.51, 0.75), 4, 34), 2)),
              (z,), (kia,), (-0.4, -0.2, 0.0, 0.2, 0.4, 0.7), out, "schedule")
    wn, z, kia, slope = b[1], b[2], b[3], b[4]
    print(f"\n  search took {time.time()-t0:.1f} s")

    # ---------------- what calibration actually bought ----------------
    print()
    print("=" * 78)
    print("WHAT THE CALIBRATION IS WORTH")
    print("=" * 78)
    ref_sc, _ = evaluate(vx_a, vz_a, seeds, prof, 9.0, 1.0, 0.0, 0.0, out)
    ref = {k: ref_sc[k] for k in ('strict', 'pen', 'p95_th', 'p95_vh', 'p95_vz')}
    ref_tilt = out[:, 13].mean()
    cal_sc, _ = evaluate(vx_a, vz_a, seeds, prof, wn, z, kia, slope, out)
    cal_tilt = out[:, 13].mean()
    rows = [
        ('strict success (%)', ref['strict'], cal_sc['strict'], '{:.2f}'),
        ('mean penalty', ref['pen'], cal_sc['pen'], '{:.4f}'),
        ('p95 tilt (deg)', ref['p95_th'], cal_sc['p95_th'], '{:.2f}'),
        ('p95 |v_h| (m/s)', ref['p95_vh'], cal_sc['p95_vh'], '{:.3f}'),
        ('p95 |vz| (m/s)', ref['p95_vz'], cal_sc['p95_vz'], '{:.2f}'),
        ('tilt dV loss (m/s)', ref_tilt, cal_tilt, '{:.3f}'),
    ]
    print(f"  {'metric':<22} {'uncalibrated':>13} {'calibrated':>12} {'change':>10}")
    for nm, a, bb, f in rows:
        print(f"  {nm:<22} {f.format(a):>13} {f.format(bb):>12} {bb-a:+10.3f}")

    print()
    print("  Honest reading: calibration is an ATTITUDE-QUALITY lever, not a propulsive one.")
    print(f"  Steering costs only {cal_tilt:.2f} m/s of the ~{out[:,11].mean():.0f} m/s the grain")
    print(f"  delivers, so no gain set can recover the impulse deficit at the top of the")
    print(f"  entry envelope. What calibration buys is tighter attitude and horizontal")
    print(f"  velocity control, which is what the |v_h| and tilt gates actually measure.")

    # ---------------- per-band table, the thing that goes in flash ----------------
    print()
    print("=" * 78)
    print("SCHEDULED GAIN TABLE  (what the flight computer looks up before the burn)")
    print("=" * 78)
    print(f"  omega_n(|Vz0|) = {wn:.2f} + {slope:+.3f} * (|Vz0| - {L.WN_REF_VZ:.0f}), "
          f"clamped to [{L.WN_MIN:.0f}, {L.WN_MAX:.0f}]")
    print(f"  zeta = {z:.2f},  ki_att = {kia:.2f}")
    print()
    print(f"  {'|Vz0| (m/s)':>12} {'omega_n':>9} {'strict %':>10} {'p95|theta|':>11}")
    tbl = []
    for vzb in vzs:
        m = vz_a == vzb
        L.run_mc(STAGE, vx_a[m], vz_a[m], seeds[m], KP, KI, KD, wn, z, kia,
                 OPTS, 1.0, False, prof, out[:m.sum()], slope)
        sub = out[:m.sum()]
        ok = ((np.abs(sub[:, 2]) < L.GATE_VZ) & (np.abs(sub[:, 1]) < L.GATE_VH)
              & (np.abs(sub[:, 3]) < L.GATE_TH) & (np.abs(sub[:, 4]) < L.GATE_OMEGA)
              & (sub[:, 10] > 0.5))
        wn_b = min(L.WN_MAX, max(L.WN_MIN, wn + slope * (abs(vzb) - L.WN_REF_VZ)))
        p95th = np.percentile(np.abs(sub[:, 3]), 95)
        print(f"  {abs(vzb):12.0f} {wn_b:9.2f} {ok.mean()*100:10.1f} {p95th:11.2f}")
        tbl.append({'vz': float(abs(vzb)), 'omega_n': float(wn_b),
                    'strict_pct': float(ok.mean() * 100), 'p95_theta_deg': float(p95th)})

    cal = {
        'omega_n_base': float(wn), 'zeta': float(z), 'ki_att': float(kia),
        'wn_slope': float(slope), 'wn_ref_vz': float(L.WN_REF_VZ),
        'wn_min': float(L.WN_MIN), 'wn_max': float(L.WN_MAX),
        'calibrated_against_profile': int(prof),
        'scenarios_per_candidate': int(len(seeds)),
        'table': tbl,
    }
    path = os.path.join(os.path.dirname(__file__), '..', 'tvc_gains.json')
    with open(path, 'w') as f:
        json.dump(cal, f, indent=2)
    print(f"\nwrote {os.path.abspath(path)}")


if __name__ == '__main__':
    main()
