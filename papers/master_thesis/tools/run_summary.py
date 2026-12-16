"""One record per run for Chapter 7, from ../data/numbers.json and revision_numbers.json.

Times are on the plant's clock (2x the logged wall clock). The departure is the first
MPC sample with |e_y| > 1 m; its place is classed as the track bump (around x = -5..100 m,
y = 835..850 m), the marginal corner (within 60 m of (-240, 630)) or by coordinates.
Usage: python3 run_summary.py > ../data/run_summary.json
"""
import csv
import json
from pathlib import Path

import numpy as np

D = Path(__file__).resolve().parents[1] / 'data'
R = Path(__file__).resolve().parents[3]
CLOCK = 2.0

SURFACE = {'ours': 'constant', 'Baseline-NN-MSE': 'constant', 'bl-clip': 'constant', 'oracle': 'constant'}


def place(arm, t_dep):
    with open(R / 'graphs' / 'control' / arm / 'raw' / 'controller.csv') as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r['t_run_s']) for r in rows])
    i = int(np.searchsorted(t, t_dep))
    x, y = float(rows[i]['pos_x_m']), float(rows[i]['pos_y_m'])
    if -40 <= x <= 130 and 820 <= y <= 870:
        name = 'bump'
    elif np.hypot(x + 240, y - 630) < 60:
        name = 'marginal corner'
    else:
        name = f'({x:.0f}, {y:.0f})'
    return name, int(rows[i]['lap_idx']), float(rows[max(0, i - 25)]['v_x_mps'])


def main():
    nums = json.load(open(D / 'numbers.json'))
    rev = json.load(open(D / 'revision_numbers.json'))
    out = {}
    for arm, o in nums.items():
        r = rev.get(arm, {})
        dep = o.get('first_ey_gt_1m_mpc')
        pre = o['pre_departure']
        rec = dict(
            surface=SURFACE.get(arm, 'decaying'),
            laps_sim=[round(CLOCK * x, 1) for x in o['laps']],
            completed=len(o['laps']) >= 3,
            handover_sim=round(CLOCK * next(t for t, s in o['transitions'] if s == 'RUNNING_MPC'), 1)
            if any(s == 'RUNNING_MPC' for _, s in o['transitions']) else None,
            rms_ey=round(pre['rms_ey'], 3), max_rho=round(pre['max_rho'], 3),
            mpc_p95=round(o['RUNNING_MPC']['p95'], 3), mpc_max=round(o['RUNNING_MPC']['max'], 2),
            steer_rate_rms_sim=round(pre['steer_rate_rms'] / CLOCK, 4),
            itae_mpc_sim=round(o['itae_mpc_sim'], 0),
            solve_med=round(o['solve']['med'], 2), solve_p99=round(o['solve']['p99'], 2),
            solve_max=round(o['solve']['max'], 1),
            sets_admitted=o.get('mpc_updated'),
            handover_jump=o['handover']['jump'],
            grip_vehicle_p99=round(r['grip_use']['vehicle']['p99'], 2) if r.get('grip_use') else None,
            grip_rear_p99=round(r['grip_use']['rear']['p99'], 2) if r.get('grip_use') else None,
            grip_vehicle_max=round(r['grip_use']['vehicle']['max'], 2) if r.get('grip_use') else None,
        )
        if dep is not None:
            name, lap, v = place(arm, dep)
            rec.update(departure_sim=round(CLOCK * dep, 1), departure_mu=round(o['plant_mu_at_departure'], 3),
                       departure_place=name, departure_lap=lap, departure_speed=round(v, 1))
        out[arm] = rec
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
