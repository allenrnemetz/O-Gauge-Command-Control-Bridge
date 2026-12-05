#!/usr/bin/env python3
"""Regression tests for sigmoid-fit speed conversion."""
import json
import math
import os
import shutil
import sys
import tempfile

sys.stdout.reconfigure(encoding='utf-8', errors='replace')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import lionel_mth_bridge as bridge

PASS = 0
FAIL = 0

def check(name, cond, detail=''):
    global PASS, FAIL
    if cond:
        PASS += 1
        print(f'  PASS: {name}')
    else:
        FAIL += 1
        print(f'  FAIL: {name} {detail}')

REPO_CAL = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'calibration')


def make_manager(files):
    """CalibrationCurveManager loading from a temp dir populated with files."""
    tmp = tempfile.mkdtemp()
    for src, dst in files.items():
        shutil.copy(os.path.join(REPO_CAL, src), os.path.join(tmp, dst))
    orig = bridge.CalibrationCurveManager.CALIBRATION_DIR
    bridge.CalibrationCurveManager.CALIBRATION_DIR = tmp
    try:
        mgr = bridge.CalibrationCurveManager()
    finally:
        bridge.CalibrationCurveManager.CALIBRATION_DIR = orig
    return mgr, tmp


print('== 1. Fit loading and validation ==')
mgr, tmp = make_manager({
    'curve_legacy_reference.json': 'curve_legacy_reference.json',
    'curve_tmcc1_reference.json': 'curve_tmcc1_reference.json',
})
check('legacy fit loaded', mgr.legacy_fit is not None)
check('tmcc1 fit loaded', mgr.tmcc1_fit is not None)
check('legacy fit is logistic', mgr.legacy_fit and mgr.legacy_fit.get('type') == 'logistic')

print('== 2. Endpoint behavior ==')
check('legacy step 0 -> 0', mgr.convert_legacy_to_dcs(0) == 0)
check('legacy negative -> 0', mgr.convert_legacy_to_dcs(-5) == 0)
check('legacy step 199 follows curve (~114)', 112 <= mgr.convert_legacy_to_dcs(199) <= 116, f'got {mgr.convert_legacy_to_dcs(199)}')
check('legacy step 250 clamps to 120 max', mgr.convert_legacy_to_dcs(250) <= 120)
tmcc_max = mgr.convert_tmcc1_to_dcs(31)
check('tmcc1 step 31 in 90-105 range', 90 <= tmcc_max <= 105, f'got {tmcc_max}')
check('tmcc1 step 0 -> 0', mgr.convert_tmcc1_to_dcs(0) == 0)

print('== 3. Monotonicity over full range ==')
vals = [mgr.convert_legacy_to_dcs(s) for s in range(0, 200)]
check('legacy monotonic 0-199', all(vals[i + 1] >= vals[i] for i in range(199)))
tvals = [mgr.convert_tmcc1_to_dcs(s) for s in range(0, 32)]
check('tmcc1 monotonic 0-31', all(tvals[i + 1] >= tvals[i] for i in range(31)))

print('== 4. Fit tracks measured points (within 1 DCS step after rounding) ==')
with open(os.path.join(REPO_CAL, 'curve_legacy_reference.json'), encoding='utf-8') as f:
    measured = json.load(f)['curve']
worst = 0
for p in measured:
    got = mgr.convert_legacy_to_dcs(p['step'])
    diff = abs(got - p['dcs_smpH'])
    worst = max(worst, diff)
check('legacy within 1 step of all measured points', worst <= 1, f'worst diff {worst}')

print('== 5. Midrange tracks reference table (core behavior) ==')
# the reference curve is dense measured data; the sigmoid conversion must
# land within 1 DCS step of the table throughout the user-visible midrange
pts = sorted((float(p['step']), float(p['dcs_smpH'])) for p in measured)
bad = []
for s in range(42, 91):
    ref = bridge.CalibrationCurveManager._interpolate(pts, s)
    got = mgr.convert_legacy_to_dcs(s)
    if abs(got - ref) > 1:
        bad.append((s, ref, got))
check('midrange within 1 step of reference table', not bad, f'offenders {bad[:5]}')
# spot values from the reference measurement
check('step 50 -> 14 or 15 smph', mgr.convert_legacy_to_dcs(50) in (14, 15),
      f'got {mgr.convert_legacy_to_dcs(50)}')
check('step 100 -> 39 or 40 smph', mgr.convert_legacy_to_dcs(100) in (39, 40),
      f'got {mgr.convert_legacy_to_dcs(100)}')

print('== 6. Fallback chain ==')
# no fit object -> interpolation
tmp2 = tempfile.mkdtemp()
with open(os.path.join(tmp2, 'curve_legacy_x.json'), 'w') as f:
    json.dump({'curve': [{'step': 1, 'dcs_smpH': 2}, {'step': 199, 'dcs_smpH': 120}]}, f)
orig = bridge.CalibrationCurveManager.CALIBRATION_DIR
bridge.CalibrationCurveManager.CALIBRATION_DIR = tmp2
mgr2 = bridge.CalibrationCurveManager()
bridge.CalibrationCurveManager.CALIBRATION_DIR = orig
check('no-fit falls back to interpolation', mgr2.legacy_fit is None and mgr2.legacy_curve is not None)
check('interpolation midpoint correct', mgr2.convert_legacy_to_dcs(100) == round(2 + (100 - 1) / (199 - 1) * (120 - 2)),
      f'got {mgr2.convert_legacy_to_dcs(100)}')

# invalid fit (non-monotonic / garbage params) -> rejected, interpolation used
tmp3 = tempfile.mkdtemp()
with open(os.path.join(tmp3, 'curve_legacy_x.json'), 'w') as f:
    json.dump({
        'curve': [{'step': 1, 'dcs_smpH': 2}, {'step': 199, 'dcs_smpH': 120}],
        'fit': {'type': 'logistic', 'L': -50, 'k': 0.02, 'x0': 100, 'c': 0},  # negative L = invalid
    }, f)
bridge.CalibrationCurveManager.CALIBRATION_DIR = tmp3
mgr3 = bridge.CalibrationCurveManager()
bridge.CalibrationCurveManager.CALIBRATION_DIR = orig
check('invalid fit (negative L) rejected', mgr3.legacy_fit is None)

# no files at all -> linear fallback
tmp4 = tempfile.mkdtemp()
bridge.CalibrationCurveManager.CALIBRATION_DIR = tmp4
mgr4 = bridge.CalibrationCurveManager()
bridge.CalibrationCurveManager.CALIBRATION_DIR = orig
check('no curve falls back to linear', mgr4.convert_legacy_to_dcs(100) == round(100 * 120.0 / 199.0),
      f'got {mgr4.convert_legacy_to_dcs(100)}')

print('== 7. Logistic evaluation edge cases ==')
fit = {'type': 'logistic', 'L': 155.749, 'k': 0.021955, 'x0': 131.54, 'c': -6.544}
v = bridge.CalibrationCurveManager._eval_logistic(fit, 1000)  # extreme step - no overflow
check('extreme step no overflow', math.isfinite(v) and v < 160)
v0 = bridge.CalibrationCurveManager._eval_logistic(fit, -1000)
check('extreme negative no overflow', math.isfinite(v0))

for d in (tmp, tmp2, tmp3, tmp4):
    shutil.rmtree(d, ignore_errors=True)

print(f'\n{PASS}/{PASS + FAIL} passed')
sys.exit(1 if FAIL else 0)
