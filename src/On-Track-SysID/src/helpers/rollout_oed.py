"""Support-Constrained Bayesian D-Optimal Experiment Design (SC-OED) for rollout
speed (v_roll) and steering sweep (delta_sweep) selection.

Replaces hardcoded vehicle/friction rollout heuristics (e.g. speed_min=15 m/s,
sweep_delta_min=0.05 rad) by choosing (v_roll, delta_sweep) to maximize the
OOD-weighted Bayesian D-optimal Fisher Information over the active Pacejka
parameters ([B, C, E] when D is pinned, or [B, C, D, E] when D is free).
"""
import numpy as np
from scipy.spatial import cKDTree

from helpers.solve_pacejka import PACEJKA_BOUNDS

G = 9.81


class LowExcitation(RuntimeError):
    """Signals a buffer whose excitation carries too little tire information."""


def _mf_norm(params, alpha):
    b, c, d, e = params
    x = b * alpha
    return d * np.sin(c * np.arctan(x - e * (x - np.arctan(x))))


def _peak_slip_and_curve(params, alpha_max=0.35, n_pts=250):
    """Monotone pre-peak branch (alpha, Fy/Fz) and peak slip angle."""
    a = np.linspace(0.0, alpha_max, n_pts)
    y = _mf_norm(params, a)
    idx_peak = max(int(np.argmax(y)), 2)
    return a[:idx_peak + 1], y[:idx_peak + 1], float(a[idx_peak]), float(y[idx_peak])


def steady_state_equilibrium(model, v, deltas):
    """Quasi-steady single-track states along a steering ramp `deltas`.

    Parameterizes the steady equilibrium by normalized lateral acceleration
    u = a_y / g on the monotone pre-peak tire branches (with one fixed-point
    cos(delta) refinement) and interpolates onto `deltas`. Pure NumPy (~0.05 ms).
    """
    l_f, l_r = float(model['l_f']), float(model['l_r'])
    af_grid, mf_grid, af_peak, d_f = _peak_slip_and_curve(model['C_Pf_model'])
    ar_grid, mr_grid, ar_peak, d_r = _peak_slip_and_curve(model['C_Pr_model'])

    u_max = 0.995 * min(d_f, d_r)
    u = np.linspace(0.0, u_max, 80)

    ar_u = np.interp(u, mr_grid, ar_grid)
    af_u = np.interp(u, mf_grid, af_grid)
    v_safe = max(float(v), 0.5)
    r_u = G * u / v_safe
    vy_u = l_r * r_u - v_safe * np.tan(ar_u)
    delta_u = af_u + np.arctan2(vy_u + l_f * r_u, v_safe)

    # Exact front-axle cos(delta) refinement
    u_f = np.minimum(u / np.maximum(np.cos(delta_u), 0.2), 0.999 * d_f)
    af_u = np.interp(u_f, mf_grid, af_grid)
    delta_u = af_u + np.arctan2(vy_u + l_f * r_u, v_safe)

    # Keep monotone increasing delta branch (stops at instability if oversteering)
    keep = np.ones(len(delta_u), dtype=bool)
    running_max = -1.0
    for i, dv in enumerate(delta_u):
        if dv < running_max - 1e-6:
            keep[i:] = False
            break
        running_max = dv
    delta_u = delta_u[keep]
    af_u, ar_u, u, vy_u, r_u = af_u[keep], ar_u[keep], u[keep], vy_u[keep], r_u[keep]

    delta_sat = float(delta_u[-1]) if len(delta_u) else 0.0
    if len(delta_u) < 2 or delta_sat < 1e-5:
        n = len(deltas)
        return {
            'delta_sat': 0.0, 'valid': np.zeros(n, dtype=bool),
            'alpha_f': np.zeros(n), 'alpha_r': np.zeros(n),
            'vy': np.zeros(n), 'omega': np.zeros(n), 'ay': np.zeros(n),
            'af_peak': af_peak, 'ar_peak': ar_peak,
        }

    valid = deltas <= delta_sat * 1.15
    d_clamped = np.minimum(deltas, delta_sat)
    af = np.interp(d_clamped, delta_u, af_u) + np.maximum(0.0, deltas - delta_sat)
    ar = np.interp(d_clamped, delta_u, ar_u)
    vy = np.interp(d_clamped, delta_u, vy_u)
    om = np.interp(d_clamped, delta_u, r_u)
    ay = G * np.interp(d_clamped, delta_u, u)
    return {
        'delta_sat': delta_sat, 'valid': valid,
        'alpha_f': af, 'alpha_r': ar, 'vy': vy, 'omega': om, 'ay': ay,
        'af_peak': af_peak, 'ar_peak': ar_peak,
    }


def _sensitivity_log(params, alpha, active_idx):
    """Scale-free sensitivity d(Fy/Fz) / d(ln theta_j) for active indices."""
    cols = []
    h = 1e-5
    for j in active_idx:
        up = np.array(params, dtype=float)
        dn = np.array(params, dtype=float)
        if abs(params[j]) > 1e-3:
            step = h * abs(params[j])
            scale = abs(params[j]) / (2.0 * step)
        else:
            span = PACEJKA_BOUNDS[1][j] - PACEJKA_BOUNDS[0][j]
            step = h * span
            scale = span / (2.0 * step)
        up[j] += step
        dn[j] -= step
        cols.append((_mf_norm(up, alpha) - _mf_norm(dn, alpha)) * scale)
    return np.stack(cols, axis=1)


def build_support_model(training_data):
    """Build standardized cKDTree over the buffer's (v_x, |delta|, |v_x*omega|) support."""
    vx = np.asarray(training_data[:, 0], dtype=float)
    om = np.asarray(training_data[:, 2], dtype=float)
    de = np.abs(np.asarray(training_data[:, 3], dtype=float))
    ay = np.abs(vx * om)

    feats = np.column_stack([vx, de, ay])
    med = np.median(feats, axis=0)
    iqr = np.percentile(feats, 75, axis=0) - np.percentile(feats, 25, axis=0)
    std = np.std(feats, axis=0)
    scale = np.maximum(np.maximum(iqr / 1.349, std), np.array([1.0, 0.005, 0.5]))

    n = len(feats)
    idx = np.linspace(0, n - 1, 600, dtype=int) if n > 600 else np.arange(n)
    tree = cKDTree((feats[idx] - med) / scale)
    return {
        'tree': tree, 'med': med, 'scale': scale,
        'ay_max': float(np.percentile(ay, 99.5)),
        'vx': vx, 'de': de, 'ay': ay,
    }


def ood_weights(support, vx, delta, ay, tau=0.35, ood_weight=6.0, k=5):
    """In-distribution weight w in (0, 1] from k-NN distance to recorded buffer."""
    q = np.column_stack([vx, np.abs(delta), np.abs(ay)])
    qn = (q - support['med']) / support['scale']
    dists, _ = support['tree'].query(qn, k=min(k, support['tree'].n))
    d = np.mean(dists, axis=1) if dists.ndim == 2 else dists
    excess = np.maximum(0.0, d - float(tau))
    return 1.0 / (1.0 + float(ood_weight) * excess ** 2), d


def select_rollout_oed(training_data, model):
    """Select (v_roll, delta_sweep, a_y_cap, support, diagnostics) by SC-OED.

    Raises LowExcitation when the recorded buffer never left the low-slip region
    relative to the current pinned/nominal peak friction, or no feasible
    in-distribution rollout exists.
    """
    cfg = (model.get('pacejka_rollout', {}) or {})
    hard_max = float(cfg.get('sweep_delta_max', 0.54))
    ood_tau = float(cfg.get('ood_tau', 0.35))
    ood_w = float(cfg.get('ood_weight', 6.0))
    delta_cap = float(cfg.get('delta_extrap_cap', 1.25))
    ay_margin = float(cfg.get('support_ay_margin', 1.15))
    n_speeds = int(cfg.get('oed_n_speeds', 14))
    n_deltas = int(cfg.get('oed_n_deltas', 6))
    n_pts = int(cfg.get('oed_n_sweep_pts', 40))

    support = build_support_model(training_data)
    vx, de, ay = support['vx'], support['de'], support['ay']

    brush = ((model.get('friction_warm_start', {}) or {}).get('brush', {}) or {})
    util_min = float(brush.get('utilisation_min', 0.40))
    d_min = min(float(model['C_Pf_model'][2]), float(model['C_Pr_model'][2]))
    ay_peak_g = support['ay_max'] / G
    if ay_peak_g < util_min * d_min:
        raise LowExcitation(
            f"buffer peak lateral accel {ay_peak_g:.2f} g < {util_min * d_min:.2f} g "
            "(utilisation_min x min D) - Pacejka update skipped this cycle")

    # |a_y|-weighted speed quantiles ensure candidate speeds sit on actual
    # cornering modes rather than in empty gaps between bimodal speeds.
    active = ay >= np.percentile(ay, 50)
    vx_act, ay_act = vx[active], ay[active]
    order = np.argsort(vx_act)
    vx_s, w_s = vx_act[order], ay_act[order]
    cdf = np.cumsum(w_s)
    cdf /= max(float(cdf[-1]), 1e-9)
    cand_vs = np.unique(np.round(np.interp(np.linspace(0.05, 0.95, n_speeds), cdf, vx_s), 2))
    cand_vs = cand_vs[cand_vs >= 1.5]

    d_fixed = model.get('pacejka_d_fixed') or {}
    act_f = [0, 1, 3] if d_fixed.get('f', False) else [0, 1, 2, 3]
    act_r = [0, 1, 3] if d_fixed.get('r', False) else [0, 1, 2, 3]

    lam_p = max(float(model.get('pacejka_prior_weight', 0.05)), 0.01)
    prior_prec_f = (lam_p ** 2 + 1e-3) * np.eye(len(act_f))
    prior_prec_r = (lam_p ** 2 + 1e-3) * np.eye(len(act_r))
    base_score = float(np.linalg.slogdet(prior_prec_f)[1] + np.linalg.slogdet(prior_prec_r)[1])

    best = None
    for v in cand_vs:
        hv = max(0.12 * v, 1.2)
        loc = np.abs(vx - v) <= hv
        if np.count_nonzero(loc) < 15:
            continue
        d_obs_v = float(np.percentile(de[loc], 99))
        if d_obs_v < 1e-3:
            continue

        probe = steady_state_equilibrium(model, v, np.array([0.0, hard_max]))
        d_sat = probe['delta_sat']
        if d_sat < 1e-4:
            continue

        d_hi = min(hard_max, max(d_obs_v, min(d_sat * 1.05, delta_cap * d_obs_v)))
        d_lo = min(d_hi, max(0.65 * d_obs_v, 0.25 * d_sat))
        for d_sw in np.unique(np.linspace(d_lo, d_hi, n_deltas)):
            deltas = np.linspace(0.0, d_sw, n_pts)
            eq = steady_state_equilibrium(model, v, deltas)
            valid = eq['valid']
            if np.count_nonzero(valid) < 8:
                continue
            af, ar, ay_eq = eq['alpha_f'][valid], eq['alpha_r'][valid], eq['ay'][valid]
            w_ood, _ = ood_weights(support, np.full_like(af, v), deltas[valid], ay_eq,
                                   tau=ood_tau, ood_weight=ood_w)
            w_eff = w_ood * (ay_eq <= 1.20 * support['ay_max']).astype(float)
            if float(np.sum(w_eff)) < 4.0:
                continue

            sf = _sensitivity_log(model['C_Pf_model'], af, act_f)
            sr = _sensitivity_log(model['C_Pr_model'], ar, act_r)
            fim_f = (sf.T * w_eff) @ sf / len(deltas)
            fim_r = (sr.T * w_eff) @ sr / len(deltas)
            score = float(np.linalg.slogdet(fim_f + prior_prec_f)[1] +
                          np.linalg.slogdet(fim_r + prior_prec_r)[1])
            if best is None or score > best['score']:
                sv_f = np.linalg.svd(sf * np.sqrt(w_eff)[:, None], compute_uv=False)
                best = {
                    'v': float(v), 'delta': float(d_sw), 'score': score,
                    'info_gain': score - base_score,
                    'cond_f': float((sv_f[0] / max(sv_f[-1], 1e-12)) ** 2),
                    'mean_w': float(np.mean(w_eff)),
                    'ay_max_g': float(np.max(ay_eq) / G),
                    'mu_reach': float(v ** 2 * d_sw / (G * model['l_wb'])),
                }

    if best is None:
        raise LowExcitation("SC-OED found no feasible in-distribution rollout candidate")

    return best['v'], best['delta'], ay_margin * support['ay_max'], support, best
