"""Marginal-corner passes and forced fall-backs, from graphs/control/<run>/raw.

For every run and every pass of the marginal corner (apex s = 1769 m, kappa = 0.0246/m)
it reports the achieved speed at the apex and 150 m before it, the speed the lateral
cap allowed at the apex, sqrt(a_lat / kappa), and the plant's friction there. For a
run with stall_events.csv it reports the manager's state sequence around the stall,
the lateral error and steering through it, and the time back to RUNNING_MPC.
Times are on the plant's clock, which the bridge holds at the logged wall clock. Prints JSON.
"""
import csv
import glob
import json
import sys
from pathlib import Path

import numpy as np

R = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(R / 'src' / 'benchmark_runner'))
import grip_budget_log as gbl  # noqa: E402

APEX_S, KAPPA = 1769.4, 0.0246
CLOCK = 1.0


def rows(p):
    with open(p) as f:
        return list(csv.DictReader(f))


def raceline():
    d = np.genfromtxt(R / 'data' / 'traj_race_cl.csv', delimiter=';', comments='#')
    return d[:, 0], d[:, 1], d[:, 2]


def corner_passes(run, s_rl, x_rl, y_rl):
    c = rows(R / 'graphs' / 'control' / run / 'raw' / 'controller.csv')
    t = np.array([float(r['t_run_s']) for r in c])
    x = np.array([float(r['pos_x_m']) for r in c])
    y = np.array([float(r['pos_y_m']) for r in c])
    v = np.array([float(r['v_x_mps']) for r in c])
    ey = np.array([float(r['e_y_m']) for r in c])
    st = np.array([r['state'] for r in c])
    near = np.argmin((x[:, None] - x_rl[None, ::4])**2 + (y[:, None] - y_rl[None, ::4])**2, axis=1)
    s = s_rl[::4][near]
    gb = gbl.read(str(R / 'graphs' / 'control' / run / 'raw' / 'adaptive_stack.log'))
    gt = np.array([r['t_run_s'] for r in gb])
    cap = np.array([r['lateral_cap_mps2'] for r in gb])
    mu_rows = rows(R / 'graphs' / 'identification' / run / 'raw' / 'mu_commanded.csv')
    mt = np.array([float(r['t_s']) for r in mu_rows if r['schedule'] != 'restore'])
    mv = np.array([float(r['commanded_tire_friction']) for r in mu_rows if r['schedule'] != 'restore'])
    out = []
    at_apex = np.where((np.abs(s - APEX_S) < 6) & (np.abs(ey) < 3))[0]
    groups = np.split(at_apex, np.where(np.diff(at_apex) > 50)[0] + 1) if len(at_apex) else []
    for g in groups:
        i = g[np.argmin(np.abs(s[g] - APEX_S))]
        before = np.where((np.abs(s - (APEX_S - 150)) < 6) & (t < t[i]) & (t > t[i] - 30))[0]
        k = np.searchsorted(gt, t[i], side='right') - 1
        a_lat = float(cap[k]) if k >= 0 else None
        out.append(dict(
            t_sim=round(float(t[i] * CLOCK), 1), state=str(st[i]), v_apex=round(float(v[i]), 2),
            v_150m_before=round(float(v[before[-1]]), 2) if len(before) else None,
            v_allowed=round(float(np.sqrt(a_lat / KAPPA)), 2) if a_lat else None,
            mu_eff=round(float(0.70 * np.interp(t[i], mt, mv)), 3),
            max_abs_ey_pass=round(float(np.abs(ey[max(0, i - 100):i + 100]).max()), 3)))
    return out


def fallback(run):
    ev = R / 'graphs' / 'control' / run / 'raw' / 'stall_events.csv'
    if not ev.exists():
        return None
    events = rows(ev)
    c = rows(R / 'graphs' / 'control' / run / 'raw' / 'controller.csv')
    t = np.array([float(r['t_run_s']) for r in c])
    st = np.array([r['state'] for r in c])
    ey = np.array([float(r['e_y_m']) for r in c])
    sd = np.array([float(r['steering_cmd_rad']) for r in c])
    v = np.array([float(r['v_x_mps']) for r in c])
    leave = np.where((st[:-1] == 'RUNNING_MPC') & (st[1:] != 'RUNNING_MPC'))[0]
    if not len(leave):
        return dict(events=events, fell_back=False)
    i0 = leave[0] + 1
    back = np.where((t > t[i0]) & (st == 'RUNNING_MPC'))[0]
    i1 = back[0] if len(back) else len(t) - 1
    seq = [(round(float((t[i] - t[i0]) * CLOCK), 2), str(st[i])) for i in range(i0, i1 + 1)
           if i == i0 or st[i] != st[i - 1]]
    w = slice(max(0, i0 - 50), min(len(t), i1 + 250))
    return dict(events=events, fell_back=True, t_sim_start=round(float(t[i0] * CLOCK), 1),
                states=seq, back_to_mpc_after_s=round(float((t[i1] - t[i0]) * CLOCK), 2) if len(back) else None,
                max_abs_ey=round(float(np.abs(ey[w]).max()), 3),
                steer_jump_at_switch=round(float(abs(sd[i0] - sd[i0 - 1])), 4),
                max_abs_steer_rate=round(float(np.max(np.abs(np.diff(sd[w]) / np.maximum(np.diff(t[w]), 1e-3))) / CLOCK), 3),
                v_at_start=round(float(v[i0]), 2), v_min_during=round(float(v[i0:i1 + 1].min()), 2))


def main():
    s_rl, x_rl, y_rl = raceline()
    runs = sys.argv[1:] or sorted(p.split('/')[-3] for p in glob.glob(str(R / 'graphs/control/*/raw/controller.csv'))
                                  if not p.split('/')[-3].startswith('cmp_'))
    print(json.dumps({r: dict(corner=corner_passes(r, s_rl, x_rl, y_rl), fallback=fallback(r)) for r in runs}, indent=1))


if __name__ == '__main__':
    main()
