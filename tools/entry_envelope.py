"""How much altitude does the measured motor need?

The static fire changed two numbers that altitude margin is built out of: the peak
thrust halved (230 -> 120.41 N, so peak net deceleration falls from 62 to 28 m/s^2)
and the igniter delay went from 0.10-0.30 s to 1.25-1.80 s. At 40 m/s the vehicle
falls 66 m during the nominal delay alone, which is most of an 85 m envelope.

So "what entry altitude does this vehicle need?" stopped being an assumption and
became a measurement. This sweeps it: for each guidance entry altitude, fly the
whole entry-speed grid and report the landing rate.

Numba bakes module constants in at compile time, so each altitude runs in its own
process with LANDER_H_START set -- AND its own NUMBA_CACHE_DIR. That second part is
not optional: numba's on-disk cache key does not include the values of the globals
a function closed over, so without a private cache directory every altitude after
the first silently re-runs the first one's machine code. The symptom is a sweep
where every row is identical, which is exactly how this was found.

Run: python3 tools/entry_envelope.py                  (default sweep)
     python3 tools/entry_envelope.py --runs 20        (bigger sample)
     python3 tools/entry_envelope.py --alts 85,120,160
"""
import argparse
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')

WORKER = r'''
import os, sys, numpy as np
sys.path.insert(0, %(root)r)
import lander_v2 as L

n_per   = int(sys.argv[1])
profile = int(sys.argv[2])
vx_a, vz_a, seeds, vxs, vzs = L.build_scenarios(n_per)
out = np.zeros((len(seeds), L.N_OUT))
L.run_mc(3, vx_a, vz_a, seeds, 2.10, 0.45, 1.05, 9.0, 1.0, 0.0,
         L.OPT_ALTIGN, 1.0, False, profile, out)
ok = ((np.abs(out[:, 2]) < L.GATE_VZ) & (out[:, 1] < L.GATE_VH)
      & (out[:, 3] < L.GATE_TH) & (out[:, 4] < L.GATE_OMEGA)
      & (out[:, 10] > 0.5))
cells = []
for b in vzs:
    m = vz_a == b
    cells.append("%%.0f:%%.1f" %% (abs(b), ok[m].mean() * 100))
# overall, p95 |vz|, mean commanded ignition altitude, fraction that ran dry
print("RESULT %%.2f %%.2f %%.1f %%.1f %%s" %% (
    ok.mean() * 100, np.percentile(np.abs(out[:, 2]), 95),
    out[:, 7].mean(), (out[:, 9] > 0.5).mean() * 100, ",".join(cells)))
''' % {'root': ROOT}


def run(alt, n_per, profile, cache_root):
    cache = os.path.join(cache_root, f"h{alt:.0f}")
    os.makedirs(cache, exist_ok=True)
    env = dict(os.environ, LANDER_H_START=str(alt), NUMBA_CACHE_DIR=cache)
    p = subprocess.run([sys.executable, '-c', WORKER, str(n_per), str(profile)],
                       capture_output=True, text=True, env=env)
    for line in p.stdout.splitlines():
        if line.startswith('RESULT'):
            f = line.split()
            return float(f[1]), float(f[2]), float(f[3]), float(f[4]), f[5]
    sys.stderr.write(p.stdout + p.stderr)
    raise SystemExit(f"worker failed at H_START={alt}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', type=int, default=8, help='flights per entry state')
    ap.add_argument('--alts', default='85,100,120,140,160,180,200')
    ap.add_argument('--profile', type=int, default=1)
    args = ap.parse_args()
    alts = [float(a) for a in args.alts.split(',')]

    print(f"entry-altitude sweep, profile {args.profile}, {args.runs} flights per "
          f"entry state")
    print("(each altitude is a separate process: numba bakes H_START in at compile "
          "time)\n")
    print(f"{'H_START':>8} {'strict %':>9} {'p95|vz|':>8} {'h_ign cmd':>10} "
          f"{'dry %':>6}   landing rate by entry |Vz|")
    rows = []
    cache_root = tempfile.mkdtemp(prefix='lander_alt_')
    for a in alts:
        pct, p95, hcmd, dry, cells = run(a, args.runs, args.profile, cache_root)
        rows.append((a, pct))
        per = "  ".join(f"{c.split(':')[0]:>2}:{float(c.split(':')[1]):5.1f}"
                        for c in cells.split(','))
        print(f"{a:8.0f} {pct:9.2f} {p95:8.2f} {hcmd:10.1f} {dry:6.1f}   {per}",
              flush=True)

    best = max(rows, key=lambda r: r[1])
    print(f"\nbest of this sweep: H_START = {best[0]:.0f} m at {best[1]:.2f} %")
    print("h_ign cmd is the mean COMMANDED ignition altitude. If it sits at "
          "H_START - 1 the\nguidance is saturated: it wants to fire before entry "
          "and cannot, which is the\nsignature of an entry altitude that is simply "
          "too low for this motor.")


if __name__ == '__main__':
    main()
