"""Usage: python sequence_generate.py [plant_servo.json] --stage swing|t1|t2|all

TIP-04 mini, servo variant: plans the move sequence seen in the reference video,
scaled to this rig:

    DDD --swing--> UUU --t1--> DUU --t2--> DUD
    (all hanging)  (all up)    (link 1 hangs, links 2-3 balanced on its tip)
                                            (link 1 hangs, link 2 up, link 3 hangs)

Trajectories: CasADi + IPOPT multiple shooting on the exact 4 ms RK4 model
(seq_casadi.py). Each stage is saved to seq_<stage>.npz so stages can be run
separately. SIMULATION FIRST: nothing here is in the firmware until the guide's
steps are done.
"""
import argparse, json, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from regenerate import params  # noqa: E402
from seq_casadi import solve   # noqa: E402

PI = math.pi
POSES = {'DDD': (PI, PI, PI), 'UUU': (0.0, 0.0, 0.0), 'DUU': (PI, 0.0, 0.0), 'DUD': (PI, 0.0, PI)}
STAGES = {'swing': ('DDD', 'UUU'), 't1': ('UUU', 'DUU'), 't2': ('DUU', 'DUD')}
# Absolute targets chosen so every joint stays well inside the +/-5.5 rad cable window.
TARGET = {'swing': (0.0, 0.0, 0.0), 't1': (PI, 0.0, 0.0), 't2': (PI, 0.0, PI)}
START = {'swing': (PI, PI, PI), 't1': (0.0, 0.0, 0.0), 't2': (PI, 0.0, 0.0)}
WIND = [(-5.3, 5.3)] * 3


def st(a):
    return np.array([0, 0, a[0], 0, a[1], 0, a[2], 0.])


def run(stage, p, T, guess=None, sub=3, verbose=False):
    P = params(p); lim = p['limits']
    x0 = st(START[stage]); xt = st(TARGET[stage])
    X, U, ok = solve(P, x0, xt, T, lim['travel_m'], lim['speed_mps'], lim['accel_mps2'], guess=guess, wind=WIND, sub=sub, verbose=verbose)
    from regenerate import rk4
    defect = float(np.abs(rk4(X[:-1], U, P, True) - X[1:]).max())
    print(f'{stage} T={T}: ipopt ok={ok} defect={defect:.1e} |x|={np.abs(X[:,0]).max()*1000:.0f} mm |v|={np.abs(X[:,1]).max():.2f} |u|={np.abs(U).max():.1f}', flush=True)
    return X, U, ok and defect < 1e-6


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('plant', nargs='?', default=str(HERE / 'plant_servo.json'))
    ap.add_argument('--stage', required=True)
    ap.add_argument('--T', type=float, nargs='+', required=True, help='durations to try, in order (continuation)')
    ap.add_argument('--guess', help='npz to warm start from')
    ap.add_argument('--travel', type=float, help='override the planned travel limit (m) for this stage')
    ap.add_argument('--alt', action='store_true', help='t1 only: links 2-3 turn the other way (+2 pi) while link 1 drops')
    a = ap.parse_args()
    p = json.load(open(a.plant)); g = None
    if a.travel: p['limits']['travel_m'] = a.travel
    if a.alt: TARGET['t1'] = (PI, 2 * PI, 2 * PI); TARGET['t2'] = (PI, 2 * PI, 3 * PI); START['t2'] = (PI, 2 * PI, 2 * PI)
    if a.guess:
        z = np.load(a.guess); g = (z['X'], z['U'])
    for T in a.T:
        X, U, ok = run(a.stage, p, T, g)
        if ok:
            np.savez(HERE / f'seq_{a.stage}.npz', X=X, U=U, T=T); g = (X, U)
            print('saved', a.stage, T, flush=True)
        else:
            np.savez(HERE / f'seq_{a.stage}_try.npz', X=X, U=U, T=T); g = (X, U)
