"""TIP-04 mini: fit the drive's velocity lag from a firmware BUMP log (COMMISSIONING.md C6).

  python fit_lag.py bump.txt [--plant plant_final.json]

The cart has no position sensor of its own, so the hanging chain is the sensor: the firmware logs the
commanded acceleration (B,t,x,a,q1,q2,q3) and the joint angles; this script simulates the chain for a
range of first-order velocity lags and reports the one that best reproduces the measured angles.
Use the MEASURED plant (after regenerate.py), otherwise the fit absorbs model error.
"""
import argparse, json, sys
import numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
from regenerate import params, rk4


def read_bump(path):
    rows = []
    for line in open(path):
        if line.startswith('B,') and not line.startswith('B,t'):
            try: rows.append([float(v) for v in line.strip().split(',')[1:7]])
            except ValueError: pass
    a = np.array(rows)
    if len(a) < 200: raise SystemExit('no BUMP data found (lines starting "B,")')
    return a


def simulate(P, t, acc, lag, sub=4):
    """chain response to the logged commanded acceleration through a first-order velocity lag"""
    s = np.array([0, 0, np.pi, 0, np.pi, 0, np.pi, 0.0]); vc = 0.0; out = []
    dt = np.diff(t, prepend=t[0]); dt[0] = 0.004
    for k in range(len(t)):
        out.append([s[2], s[4] - s[2], s[6] - s[4]])
        h = dt[k] / sub
        for _ in range(sub):
            vc += acc[k] * h
            a = (vc - s[1]) / lag if lag > 0 else acc[k]
            s = rk4(s, a, P, True, dt=h)[0]
    return np.array(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log'); ap.add_argument('--plant', default=str(Path(__file__).with_name('plant_final.json')))
    a = ap.parse_args()
    p = json.load(open(a.plant)); P = params(p)
    if not p.get('hardware_parameters_measured'): print('WARNING: plant is not measured; the fitted lag absorbs model error', file=sys.stderr)
    d = read_bump(a.log); t = d[:, 0] - d[0, 0]; acc = d[:, 2]; meas = d[:, 3:6]
    meas = meas - np.array([meas[:10, 0].mean() - np.pi, meas[:10, 1].mean(), meas[:10, 2].mean()])   # zero offsets at rest
    win = t < 1.0                                     # fit the first second, before friction dominates
    lags = np.arange(0.0, 0.0201, 0.0005); err = []
    for L in lags:
        sim = simulate(P, t, acc, L)
        err.append(np.sqrt(np.mean(((sim - meas)[win]) ** 2)))
    err = np.array(err); i = int(np.argmin(err))
    if 0 < i < len(lags) - 1:                         # parabolic refinement
        y0, y1, y2 = err[i - 1:i + 2]; den = y0 - 2 * y1 + y2
        best = lags[i] + (0.5 * (y0 - y2) / den * 0.0005 if den > 0 else 0)
    else: best = lags[i]
    print(f'best-fit drive lag: {best * 1000:.1f} ms (rms angle error {err[i] * 1000:.2f} mrad; '
          f'at 0 ms {err[0] * 1000:.2f}, at 10 ms {err[20] * 1000:.2f})')
    flat = (err.max() - err.min()) < 0.3e-3
    if flat: print('WARNING: the fit is flat (poorly identified). Repeat BUMP 3x and use the median.')
    if best > 0.009: print('Lag above 9 ms: outside the range the controller tolerates even with compensation. '
                           'Check driver mode (closed loop, stiffness/gain settings) and belt tension first.')
    print(f'Next: set LAG_COMP_S = {best:.4f}f in hardware_config.h and run\n'
          f'      python regenerate.py <measured plant> --drive-lag {best:.4f} --lead {best:.4f}')


if __name__ == '__main__':
    main()
