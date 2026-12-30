"""Direct multiple-shooting trajectory optimisation for one fold-down segment
(CasADi + IPOPT). Uses the SAME 4 ms RK4 step and plant model as regenerate.py,
so the result needs no resampling. Called by fold_generate.py."""
import casadi as ca, numpy as np, math

DT = 0.004


def plant_sym(P, sub=1):
    J = P['J']; h = P['h']; b = P['b']; cc = P['cc']; g = P['g']
    def f(x, u):
        th = [x[2], x[4], x[6]]; w = [x[3], x[5], x[7]]
        M = ca.SX(3, 3); r = ca.SX(3, 1)
        for i in range(3):
            for j in range(3):
                M[i, j] = J[i, j] * ca.cos(th[i] - th[j])
            r[i] = g * h[i] * ca.sin(th[i]) - h[i] * ca.cos(th[i]) * u - sum(J[i, j] * ca.sin(th[i] - th[j]) * w[j] ** 2 for j in range(3))
        rel = [w[0], w[1] - w[0], w[2] - w[1]]
        tau = [b[i] * rel[i] + cc[i] * ca.tanh(rel[i] / 0.02) for i in range(3)]
        r[0] -= tau[0] - tau[1]; r[1] -= tau[1] - tau[2]; r[2] -= tau[2]
        a = ca.solve(M, r)
        return ca.vertcat(x[1], u, x[3], a[0], x[5], a[1], x[7], a[2])
    xs = ca.SX.sym('x', 8); us = ca.SX.sym('u')
    k1 = f(xs, us); k2 = f(xs + DT / 2 * k1, us); k3 = f(xs + DT / 2 * k2, us); k4 = f(xs + DT * k3, us)
    one = ca.Function('one', [xs, us], [xs + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)])
    y = xs
    for _ in range(sub):
        y = one(y, us)
    return ca.Function('step', [xs, us], [y])


def solve(P, x0, xt, T, travel, speed, accel, guess=None, wind=None, verbose=False, max_iter=3000, sub=3):
    """Controls are held for `sub` 4 ms samples (exact on the 4 ms grid)."""
    N = int(round(T / DT / sub)); step = plant_sym(P, sub)
    opti = ca.Opti()
    X = opti.variable(8, N + 1); U = opti.variable(1, N)
    F = step.map(N, 'serial')
    opti.subject_to(X[:, 1:] == F(X[:, :-1], U))
    opti.subject_to(X[:, 0] == x0); opti.subject_to(X[:, N] == xt)
    opti.subject_to(opti.bounded(-travel, X[0, :], travel))
    opti.subject_to(opti.bounded(-speed, X[1, :], speed))
    opti.subject_to(opti.bounded(-accel, U, accel))
    if wind is not None:   # keep every joint within its cable-winding window
        rel = [X[2, :] - math.pi, X[4, :] - X[2, :], X[6, :] - X[4, :]]
        for i in range(3):
            opti.subject_to(opti.bounded(wind[i][0], rel[i], wind[i][1]))
    dU = U[:, 1:] - U[:, :-1]
    opti.minimize(sub * DT * ca.sumsqr(U) + 0.02 * ca.sumsqr(dU) + 1e-3 * sub * DT * ca.sumsqr(X[[3, 5, 7], :]))
    s = np.linspace(0, 1, N + 1)
    if guess is None:
        sm = s * s * (3 - 2 * s); G = np.outer(1 - sm, x0) + np.outer(sm, xt)
        for j in (2, 4, 6): G[:, j + 1] = 6 * s * (1 - s) / T * (xt[j] - x0[j])
        opti.set_initial(X, G.T); opti.set_initial(U, np.zeros((1, N)))
    else:
        Xg, Ug = guess; sw = np.linspace(0, 1, Xg.shape[0])
        opti.set_initial(X, np.array([np.interp(s, sw, Xg[:, i]) for i in range(8)]))
        opti.set_initial(U, np.interp(s[:-1], sw[:-1], Ug)[None])
    opti.solver('ipopt', {'print_time': False}, {'print_level': 5 if verbose else 0, 'max_iter': max_iter, 'tol': 1e-8, 'acceptable_tol': 1e-6})
    try:
        sol = opti.solve(); ok = True
        Xs = np.array(sol.value(X)).T; Us = np.array(sol.value(U)).ravel()
    except RuntimeError:
        ok = False
        Xs = np.array(opti.debug.value(X)).T; Us = np.array(opti.debug.value(U)).ravel()
    # expand to the 4 ms grid by re-integrating each held control from its node
    U4 = np.repeat(Us, sub); X4 = np.zeros((len(U4) + 1, 8)); one = plant_sym(P, 1)
    for k in range(len(U4)):
        base = Xs[k // sub] if k % sub == 0 else X4[k]
        X4[k] = base; X4[k + 1] = np.array(one(base, U4[k])).ravel()
    return X4, U4, ok
