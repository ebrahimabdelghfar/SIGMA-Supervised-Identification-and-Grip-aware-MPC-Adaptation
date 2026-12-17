"""Per-run numbers added for the examiners' report, from graphs/ artefacts.

For every run it prints: lap times on both clocks, the measured simulation-to-wall
clock ratio, the realised lateral grip use of each axle and of the vehicle
(ground-truth forces over the plant's effective friction and static loads), and
every identified coefficient set with its stiffness BCD and whether B sat on its
box. Usage: python3 revision_numbers.py > ../data/revision_numbers.json
"""
import csv
import glob
import json
import os
from collections import defaultdict
from pathlib import Path

import numpy as np

R = Path(__file__).resolve().parents[3]
G, M, LF, LR = 9.81, 255.0, 0.738142, 0.795262
L = LF + LR
FZF, FZR = M * G * LR / L, M * G * LF / L
B_BOX = (4.0, 20.0)


def rows(p):
    with open(p) as f:
        return list(csv.DictReader(f))


def long_table(p):
    """signal -> (t_s, ground_truth) arrays from a long-format benchmark CSV."""
    d = defaultdict(lambda: ([], []))
    for r in rows(p):
        t, g = d[r['signal']]
        t.append(float(r['t_s']))
        g.append(float(r['ground_truth']))
    return {k: (np.array(t), np.array(g)) for k, (t, g) in d.items()}


def pct(x):
    x = np.abs(x)
    return dict(p50=float(np.percentile(x, 50)), p95=float(np.percentile(x, 95)),
                p99=float(np.percentile(x, 99)), max=float(x.max()),
                frac_gt_0_9=float((x > 0.9).mean()), n=int(len(x)))


def clock_ratio(ctrl):
    t = np.array([float(r['t_run_s']) for r in ctrl])
    v = np.array([float(r['v_x_mps']) for r in ctrl])
    x = np.array([float(r['pos_x_m']) for r in ctrl])
    y = np.array([float(r['pos_y_m']) for r in ctrl])
    moving = v > 1.0
    path = np.sum(np.hypot(np.diff(x), np.diff(y))[moving[1:]])
    integ = np.sum((v[1:] * np.diff(t))[moving[1:]])
    return float(path / integ) if integ > 0 else None


def grip_use(ident, mu_departure=None):
    tf = os.path.join(ident, 'tire_forces_timeseries.csv')
    fm = os.path.join(ident, 'friction_mu_timeseries.csv')
    if not (os.path.exists(tf) and os.path.exists(fm)):
        return None
    f, mu = long_table(tf), long_table(fm)
    t, fy_f = f['front_sum_fy'] if 'front_sum_fy' in f else f[[k for k in f if k.startswith('front_sum')][0]]
    _, fy_r = f[[k for k in f if k.startswith('rear_sum')][0]]
    tm, mg = mu['front_mu']
    mu_t = np.interp(t, tm, mg)
    if mu_departure and np.ptp(mu_t) > 0.01:
        # Decaying surface: friction falls monotonically, so it dates the departure.
        keep = mu_t > mu_departure + 0.002
        t, fy_f, fy_r, mu_t = t[keep], fy_f[keep], fy_r[keep], mu_t[keep]
    out = dict(front=pct(fy_f / (mu_t * FZF)), rear=pct(fy_r / (mu_t * FZR)),
               vehicle=pct((fy_f + fy_r) / (mu_t * M * G)),
               mu_range=[float(mu_t.min()), float(mu_t.max())])
    return out


def coefficient_sets(ident):
    sets = []
    for p in sorted(glob.glob(os.path.join(ident, 'pacejka_identified_vs_nominal_iter_*.csv'))):
        first = {}
        for r in rows(p):
            first.setdefault(r['axle'], r)
        s = {'iter': int(p[-6:-4])}
        for axle, r in first.items():
            b, c, d, e = (float(r[k]) for k in 'BCDE')
            s[axle] = dict(B=b, C=c, D=d, E=e, BCD=b * c * d, plant_mu=float(r['mu']),
                           B_on_box=bool(min(abs(b - B_BOX[0]), abs(b - B_BOX[1])) < 1e-3))
        sets.append(s)
    return sets


def main():
    out = {}
    nums = json.load(open(Path(__file__).resolve().parents[1] / 'data' / 'numbers.json'))
    for ctrl_dir in sorted(glob.glob(str(R / 'graphs' / 'control' / '*' / 'raw' / 'controller.csv'))):
        arm = Path(ctrl_dir).parents[1].name
        if arm.startswith('cmp_'):
            continue
        ident = str(R / 'graphs' / 'identification' / arm)
        ctrl = rows(ctrl_dir)
        ratio = clock_ratio(ctrl)
        lp = R / 'graphs' / 'control' / arm / 'lap_times.csv'
        laps = [float(r['lap_time_s']) for r in rows(lp)] if lp.exists() else []
        out[arm] = dict(
            clock_ratio=ratio,
            laps_wall_s=laps,
            laps_sim_s=[round(x * ratio, 1) for x in laps] if ratio else None,
            run_end_wall_s=float(ctrl[-1]['t_run_s']),
            grip_use=grip_use(ident, nums.get(arm, {}).get('plant_mu_at_departure')),
            sets=coefficient_sets(ident),
        )
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
