"""TIP-04 mini: build plant.json from a parts list (mass, position along each link).

    python mini_plant.py 0.18 0.145 0.11 40 0.11 > plant_mini.json     (the validated rev-6 design)

Links: 1/4 in hardwood dowel, 623ZZ bearing pairs, M3 joint axles, AS5600 per joint.
Every mass below is an ESTIMATE for design only. Measure the built links (MEASURE.md).
"""
import json, math, sys

G = 9.80665
ROD_KG_PER_M = 700 * math.pi * 0.003175 ** 2          # 1/4 in dowel, ~700 kg/m^3 hardwood
TOP = [('printed hub', 1.6), ('M3 x 20 axle bolt', 1.5), ('M3 nut', 0.3), ('magnet cap', 0.4), ('6x2.5 magnet', 0.5)]
BOTTOM = [('printed bearing housing', 2.2), ('2 x 623ZZ', 3.3), ('AS5600 board', 1.6), ('encoder mount', 1.4),
          ('M2.5 screws + wire', 0.8)]
TIP = [('printed tip end', 1.6)]   # plus the tip mass: M8 x 40 hex bolt + 3 M8 nuts ~40 g
SOCKET_MM = 7.0   # dowel starts/ends this far from each joint axis


def link(L, top, bottom, extra_tip_g=0.0):
    pts = [(sum(m for _, m in top) / 1000, 0.0), (sum(m for _, m in bottom) / 1000 + extra_tip_g / 1000, L)]
    a, b = SOCKET_MM / 1000, L - SOCKET_MM / 1000
    mrod = ROD_KG_PER_M * (b - a)
    m = mrod + sum(p[0] for p in pts)
    com = (mrod * (a + b) / 2 + sum(mm * x for mm, x in pts)) / m
    # inertia about the COM: rod + point masses + small disc terms for the housings (r ~ 8 mm)
    I = mrod * (b - a) ** 2 / 12 + mrod * ((a + b) / 2 - com) ** 2
    I += sum(mm * (x - com) ** 2 + 0.5 * mm * 0.008 ** 2 for mm, x in pts)
    return m, com, I


def plant(L=(0.18, 0.145, 0.11), tip_g=40.0, travel=0.11, soft=0.185):
    ms, cs, Is = [], [], []
    for i, l in enumerate(L):
        bottom = BOTTOM if i < 2 else TIP
        m, c, I = link(l, TOP, bottom, tip_g if i == 2 else 0.0)
        ms.append(round(m, 5)); cs.append(round(c, 5)); Is.append(float('%.4g' % I))
    r = 20 * 0.002 / (2 * math.pi)                       # GT2 20T pitch radius
    J_rotor = 8.2e-6                                      # 82 g cm^2 (typical 48 mm NEMA 17)
    kt = 0.52 / 2.0 * 0.74                                # same holding-torque ratio as the rev-3 model
    return {
        'description': 'TIP-04 mini: %d/%d/%d mm links on 1/4 in dowel, 623ZZ joints, M3 axles, %g g tip mass; '
                       'StepperOnline 17HS19-2004D-E1K + CL42T at 24 V, GT2 20T; 600 mm 2020 rail clamped across the desk front. '
                       'Masses ESTIMATED from the parts list in mini_plant.py. Measure before enabling motion.'
                       % (L[0] * 1000, L[1] * 1000, L[2] * 1000, tip_g),
        'hardware_parameters_measured': False,
        'length_m': L, 'mass_kg': ms, 'com_m': cs, 'inertia_kgm2': Is,
        'joint_damping_Nms': [3e-5, 3e-5, 3e-5], 'gravity': G, 'sample_s': 0.004,
        'cart_mass_kg': 0.110,   # printed plate 36 g + 4 POM wheels 24 g + M5 hardware 16 g + mini pivot, bearings, belt clamps ~34 g
        'drive': {'note': 'StepperOnline 17HS19-2004D-E1K closed-loop NEMA 17 (0.52 N m, 2.0 A, 1.1 ohm, ~2.6 mH assumed), CL42T, 24 V, GT2 20T pulley. Rotor inertia assumed 82 g cm^2.',
                  'pulley_pitch_radius_m': r, 'phase_current_A': 2.0, 'supply_V': 24.0, 'phase_R_ohm': 1.1,
                  'phase_L_H': 0.0026, 'kt_Nm_per_A': kt, 'ke_Vs_per_rad': kt, 'microstep_torque_factor': 0.707,
                  'rotor_inertia_kgm2': J_rotor, 'reflected_mass_kg': J_rotor / r ** 2, 'friction_N': 0.8,
                  'torque_use_fraction': 0.4},
        'limits': {'accel_mps2': 8.0, 'speed_mps': 0.6, 'travel_m': travel, 'soft_travel_m': soft,   # set by the 600 mm rail: switches +/-0.205 m, blocks +/-0.215 m; plan inside this with margin
                   'cable_turns_rad': 5.5, 'hard_travel_m': 0.205, 'brake_accel_mps2': 20.0},
        'q_diagonal': [2000, 2, 900, 9, 1100, 9, 1400, 9], 'r_input': 0.02,   # stiff cart position: encoder-offset drift does not shrink with the pendulum
        'joint_coulomb_Nm': [2e-5, 2e-5, 2e-5],   # TARGET; measure with decay.py. Balance limit-cycle amplitude scales with this
        'friction_note': 'Target after bearing prep (623ZZ, shields removed, degreased, one drop of light oil) with 40 AWG wire loops. Target 0.02 mN m per joint (measure with the free-swing test). The mini is friction-limited: above ~0.03 mN m the upright balance settles into a visible wobble.',
        'r_balance': 0.02, 'q_integral': 2000, 'track_scale': [5, 5, 2, 1, 2, 1, 2, 1],
        'kf_accel_noise': 1.0, 'encoder_counts': 4096,
    }


if __name__ == '__main__':
    a = sys.argv[1:]
    L = [float(a[0]), float(a[1]), float(a[2])]
    print(json.dumps(plant(L, float(a[3]) if len(a) > 3 else 40.0, float(a[4]) if len(a) > 4 else 0.11), indent=1))
