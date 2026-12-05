#!/usr/bin/env python3
"""Fit a logistic (sigmoid) curve to speed-trap calibration data.

Fits:   smph(step) = L / (1 + e^(-k*(step - x0))) + c

Pure Python - no numpy/scipy dependency, so it can run anywhere (including
the mini PC). Uses Nelder-Mead simplex minimization of squared error, with a
few restarts from different initial guesses to avoid local minima.

Usage:
    python fit_curve.py curve_legacy_hudson.json [more_curves.json ...]

Writes a "fit" object back into each JSON:
    {"type": "logistic", "L": ..., "k": ..., "x0": ..., "c": ...,
     "rmse": ..., "max_err": ..., "points": N}
The bridge uses the fit when present and falls back to piecewise-linear
interpolation when absent or rejected.
"""

import json
import math
import sys


def logistic(x, L, k, x0, c):
    z = -k * (x - x0)
    # clamp exponent to avoid overflow on extreme params during search
    if z > 500:
        ez = math.exp(500)
    elif z < -500:
        ez = math.exp(-500)
    else:
        ez = math.exp(z)
    return L / (1.0 + ez) + c


def sse(params, xs, ys):
    L, k, x0, c = params
    if L <= 0 or k <= 0:
        return 1e18  # keep params in physically meaningful region
    total = 0.0
    for x, y in zip(xs, ys):
        r = logistic(x, L, k, x0, c) - y
        total += r * r
    return total


def nelder_mead(f, x0, args, step=None, tol=1e-8, max_iter=4000):
    """Classic Nelder-Mead simplex. Returns (best_params, best_value)."""
    n = len(x0)
    if step is None:
        step = [max(abs(v) * 0.1, 0.05) for v in x0]
    simplex = [list(x0)]
    for i in range(n):
        pt = list(x0)
        pt[i] += step[i]
        simplex.append(pt)
    vals = [f(p, *args) for p in simplex]

    for _ in range(max_iter):
        order = sorted(range(n + 1), key=lambda i: vals[i])
        simplex = [simplex[i] for i in order]
        vals = [vals[i] for i in order]
        # convergence: spread of simplex values is tiny
        if abs(vals[-1] - vals[0]) < tol * max(1.0, abs(vals[0])):
            break
        centroid = [sum(simplex[i][j] for i in range(n)) / n for j in range(n)]
        worst = simplex[-1]

        # reflection
        refl = [centroid[j] + (centroid[j] - worst[j]) for j in range(n)]
        f_refl = f(refl, *args)
        if vals[0] <= f_refl < vals[-2]:
            simplex[-1], vals[-1] = refl, f_refl
            continue
        # expansion
        if f_refl < vals[0]:
            expd = [centroid[j] + 2.0 * (refl[j] - centroid[j]) for j in range(n)]
            f_expd = f(expd, *args)
            if f_expd < f_refl:
                simplex[-1], vals[-1] = expd, f_expd
            else:
                simplex[-1], vals[-1] = refl, f_refl
            continue
        # contraction
        if f_refl < vals[-1]:
            cont = [centroid[j] + 0.5 * (refl[j] - centroid[j]) for j in range(n)]
        else:
            cont = [centroid[j] + 0.5 * (worst[j] - centroid[j]) for j in range(n)]
        f_cont = f(cont, *args)
        if f_cont < min(f_refl, vals[-1]):
            simplex[-1], vals[-1] = cont, f_cont
            continue
        # shrink toward best
        best = simplex[0]
        for i in range(1, n + 1):
            simplex[i] = [best[j] + 0.5 * (simplex[i][j] - best[j]) for j in range(n)]
            vals[i] = f(simplex[i], *args)

    order = sorted(range(n + 1), key=lambda i: vals[i])
    return simplex[order[0]], vals[order[0]]


def fit_logistic(points):
    """points: list of (step, dcs_smph). Returns dict of fit params + quality."""
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    x_max = max(xs)
    y_max = max(ys)

    # initial guesses: inflection somewhere mid-range, L above the max measured
    guesses = [
        [y_max * 1.3, 0.02, x_max * 0.65, -5.0],
        [y_max * 1.1, 0.03, x_max * 0.5, 0.0],
        [y_max * 1.5, 0.015, x_max * 0.7, -10.0],
        [y_max * 1.2, 0.025, x_max * 0.6, -2.0],
    ]
    best = None
    for g in guesses:
        params, val = nelder_mead(sse, g, (xs, ys))
        if best is None or val < best[1]:
            best = (params, val)
    params, ss = best
    L, k, x0, c = params
    n = len(xs)
    rmse = math.sqrt(ss / n)
    max_err = max(abs(logistic(x, L, k, x0, c) - y) for x, y in zip(xs, ys))
    return {
        'type': 'logistic',
        'L': round(L, 6),
        'k': round(k, 8),
        'x0': round(x0, 4),
        'c': round(c, 6),
        'rmse': round(rmse, 4),
        'max_err': round(max_err, 4),
        'points': n,
    }


def main():
    rc = 0
    for path in sys.argv[1:]:
        try:
            with open(path, 'r', encoding='utf-8') as f:
                data = json.load(f)
        except Exception as e:
            print(f'{path}: failed to load: {e}')
            rc = 1
            continue
        curve = data.get('curve', [])
        if len(curve) < 4:
            print(f'{path}: need at least 4 points, have {len(curve)}')
            rc = 1
            continue
        points = sorted((float(p['step']), float(p['dcs_smpH'])) for p in curve)
        fit = fit_logistic(points)
        data['fit'] = fit
        with open(path, 'w', encoding='utf-8') as f:
            json.dump(data, f, indent=2)
            f.write('\n')
        print(f"{path}: logistic fit  L={fit['L']:.3f} k={fit['k']:.6f} "
              f"x0={fit['x0']:.2f} c={fit['c']:.3f}  "
              f"RMSE={fit['rmse']:.3f}  max_err={fit['max_err']:.3f}  ({fit['points']} pts)")
        # show residuals per point for a quick sanity check
        for x, y in points:
            est = logistic(x, fit['L'], fit['k'], fit['x0'], fit['c'])
            print(f'    step {x:>6.0f}: measured {y:>6.1f}  fit {est:>7.2f}  resid {y - est:+.2f}')
    return rc


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main())
