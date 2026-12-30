"""TIP-04 mini: turn bench measurements into a measured plant.json (see control/README.md).

  python measure.py link swing_L1.csv --mass 0.0181 --com 0.117          # one link hung alone on joint 1
  python measure.py build measurements.json > plant_measured.json        # then: python regenerate.py plant_measured.json

swing CSV = the firmware LOG stream (t,x,q1,q2,q3); only q1 (joint 1, pi = hanging) is used.
Small-angle compound pendulum: T = 2 pi sqrt(I_pivot / (m g d)),  I_com = I_pivot - m d^2.
Friction from the decay of successive half-swing peaks A_n:  A_n - A_n+1 = 2 tau_c/(m g d) + c1 A_n
(constant part = Coulomb, proportional part = viscous).
"""
import sys, json, math, argparse
import numpy as np
from pathlib import Path
G = 9.80665


def read_log(path):
    rows = []
    for line in open(path):
        parts = line.strip().split(',')
        if len(parts) < 3: continue
        try: rows.append([float(v) for v in parts[:5]])
        except ValueError: continue
    a = np.array(rows)
    if len(a) < 500: raise SystemExit('log too short: record at least 20 s of free swing')
    return a[:, 0], a[:, 2]


def analyse_swing(t, q1, m, d):
    ang = q1 - np.pi
    ang = ang - np.median(ang[-max(50, len(ang) // 10):])          # rest offset
    s = np.sign(ang); zc = np.nonzero(np.diff(s) != 0)[0]
    if len(zc) < 8: raise SystemExit('fewer than 4 full swings found; start at 0.15-0.3 rad and log longer')
    tz = t[zc] - ang[zc] * (t[zc + 1] - t[zc]) / (ang[zc + 1] - ang[zc])      # interpolated crossings
    halfp = np.diff(tz); T = 2 * np.median(halfp)
    peaks = np.array([np.max(np.abs(ang[zc[i]:zc[i + 1] + 1])) for i in range(len(zc) - 1)])
    use = peaks > 0.01                                               # above ~7 encoder counts
    A = peaks[use]
    if len(A) < 4: raise SystemExit('amplitude decays too fast to fit; check for rubbing / wire drag')
    dA = A[:-1] - A[1:]
    X = np.c_[np.ones(len(dA)), A[:-1]]
    (c0, c1), *_ = np.linalg.lstsq(X, dA, rcond=None)
    c0 = max(c0, 0.0); c1 = max(c1, 0.0)
    Ipiv = m * G * d * T ** 2 / (4 * math.pi ** 2)
    A0 = A[0]; Am = float(np.median(peaks)); Ipiv /= (1 + Am ** 2 / 16) ** 2   # large-amplitude period correction at the median amplitude
    Icom = Ipiv - m * d * d
    tau_c = c0 * m * G * d / 2
    omega = 2 * math.pi / T; zeta = c1 / math.pi                     # per half cycle: exp(-zeta*pi) ~ 1 - zeta*pi
    b = 2 * zeta * omega * Ipiv
    return dict(period_s=T, I_pivot=Ipiv, inertia_kgm2=Icom, coulomb_Nm=tau_c, damping_Nms=b,
                swings=int(len(A)), first_amp_rad=float(A0))


def cmd_link(a):
    t, q1 = read_log(a.log); r = analyse_swing(t, q1, a.mass, a.com)
    print(json.dumps({k: (float('%.5g' % v) if isinstance(v, float) else v) for k, v in r.items()}, indent=1))
    if r['inertia_kgm2'] <= 0: print('WARNING: negative I_com - check --com (distance from the TOP axis to the COM)', file=sys.stderr)


def cmd_build(a):
    meas = json.load(open(a.measurements))
    if meas.get('joint_friction',{}).get('measured_on_actual_joints') is not True:
        raise SystemExit('Measure J1, J2 and J3 separately and record measured_on_actual_joints=true')
    base = json.load(open(Path(__file__).with_name('plant_final.json')))
    p = dict(base)
    links = meas['links']
    p['length_m'] = [l['axis_to_axis_m'] for l in links]
    p['mass_kg'] = [l['mass_kg'] for l in links]
    p['com_m'] = [l['com_from_top_axis_m'] for l in links]
    p['inertia_kgm2'] = [l['inertia_kgm2'] for l in links]
    fr = meas['joint_friction']
    p['joint_coulomb_Nm'] = [float(v) for v in fr['coulomb_Nm']]
    p['joint_damping_Nms'] = [max(float(v), 1e-6) for v in fr['damping_Nms']]
    if 'cart_mass_kg' in meas: p['cart_mass_kg'] = meas['cart_mass_kg']
    from regenerate import validate_plant
    validate_plant(p)
    p['hardware_parameters_measured'] = True
    p['description'] = ('TIP-04 mini MEASURED %s: %s. ' % (meas.get('date', '?'), meas.get('note', ''))) + base['description'].split('. Masses ESTIMATED')[0]
    for i, l in enumerate(links):
        if not (0 < l['com_from_top_axis_m'] < l['axis_to_axis_m'] * 1.3): raise SystemExit(f'link {i+1}: COM outside the link?')
        if not (0.5 < l['mass_kg'] / base['mass_kg'][i] < 2): print(f'WARNING link {i+1} mass differs >2x from the estimate', file=sys.stderr)
    fmax = max(p['joint_coulomb_Nm'])
    if fmax > 6e-5:
        print('WARNING: joint Coulomb friction above 0.06 mN m. In simulation the chain falls from ~0.08 mN m. '
              'Fix the bearings (open 623, degreased, light oil) before regenerating.', file=sys.stderr)
    elif fmax > 3e-5:
        print('NOTE: joint Coulomb friction above 0.03 mN m. The chain still balances in simulation, but wobbles more '
              'than the 5 deg acceptance gate; regenerate.py may reject the tables. Target 0.02-0.03 mN m.', file=sys.stderr)
    print(json.dumps(p, indent=1))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest='cmd', required=True)
    l = sp.add_parser('link'); l.add_argument('log'); l.add_argument('--mass', type=float, required=True, help='kg, with all carried hardware')
    l.add_argument('--com', type=float, required=True, help='m, top axis to centre of mass'); l.set_defaults(f=cmd_link)
    b = sp.add_parser('build'); b.add_argument('measurements'); b.set_defaults(f=cmd_build)
    a = ap.parse_args(); a.f(a)


if __name__ == '__main__':
    main()
