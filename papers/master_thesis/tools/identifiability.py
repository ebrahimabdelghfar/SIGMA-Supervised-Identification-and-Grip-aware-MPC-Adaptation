"""Local identifiability of the Magic Formula fit on a synthetic steering-sweep rollout.

For each rollout operating point (speed v, sweep amplitude delta_sweep) the plant-
equivalent single-track car is solved for its quasi-steady state along the sweep,
which gives the slip angles the rollout visits. At those slip angles the script
forms the sensitivity matrix S = dF_y/d ln[B, C, D, E] of one axle, and reports its
singular values, the condition number of the Fisher information S^T S (unit noise),
the parameter correlation matrix, and the direction of weakest information. The
angle between that direction and the surface BCD = const tells whether the fit can
separate the peak factor from the cornering stiffness.

Prints JSON; `python3 identifiability.py` is the whole interface.
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import fsolve

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'src' / 'benchmark_runner'))
from oracle_identifier import fit as plant_fit  # noqa: E402

G = 9.81
M, LF, LR = 255.0, 0.738142, 0.795262       # SIM_pacejka.txt
L = LF + LR
FZF, FZR = M * G * LR / L, M * G * LF / L


def mf(p, a):
    b, c, d, e = p
    x = b * a
    return d * np.sin(c * np.arctan(x - e * (x - np.arctan(x))))


def steady_slips(p, v, deltas):
    """Front and rear slip angles of the quasi-steady states along a steering sweep."""
    af, ar, guess = [], [], np.zeros(2)
    for d in deltas:
        def res(z):
            vy, r = z
            a_f = d - np.arctan2(vy + LF * r, v)
            a_r = -np.arctan2(vy - LR * r, v)
            fyf, fyr = FZF * mf(p, a_f), FZR * mf(p, a_r)
            return [fyf * np.cos(d) + fyr - M * v * r, LF * fyf * np.cos(d) - LR * fyr]
        z, info, ok, _ = fsolve(res, guess, full_output=True)
        if ok != 1 or np.max(np.abs(res(z))) > 1e-3:
            break                                  # past the steady limit: rollout spins
        guess = z
        af.append(d - np.arctan2(z[0] + LF * z[1], v))
        ar.append(-np.arctan2(z[0] - LR * z[1], v))
    return np.array(af), np.array(ar)


def sensitivity(p, a):
    """dF/dln(p_j) by central differences, one column per coefficient."""
    cols = []
    for j in range(4):
        h = 1e-6
        up, dn = np.array(p, float), np.array(p, float)
        up[j] *= np.exp(h)
        dn[j] *= np.exp(-h)
        cols.append((mf(up, a) - mf(dn, a)) / (2 * h))
    return np.stack(cols, axis=1)


def analyse(p, v, dsweep, mu):
    deltas = np.linspace(0.0, dsweep, 400)
    af, _ = steady_slips(p, v, deltas)
    s = sensitivity(p, af)
    sv = np.linalg.svd(s, compute_uv=False)
    _, _, vt = np.linalg.svd(s)
    weak = vt[-1] / np.linalg.norm(vt[-1])
    fim = s.T @ s
    cov = np.linalg.pinv(fim)
    sd = np.sqrt(np.clip(np.diag(cov), 1e-300, None))
    corr = cov / np.outer(sd, sd)
    bcd_normal = np.array([1, 1, 1, 0]) / np.sqrt(3)
    # Sub-block B, C, D alone: does the data separate D from the stiffness?
    sub = s[:, :3]
    sv3 = np.linalg.svd(sub, compute_uv=False)
    _, _, vt3 = np.linalg.svd(sub)
    weak3 = vt3[-1]
    return dict(
        v=v, delta_sweep=dsweep, mu_reach=v**2 * dsweep / (G * L), plant_mu=mu,
        n_states=int(len(af)), alpha_f_max_deg=float(np.degrees(af.max())) if len(af) else 0.0,
        peak_use=float(mf(p, af).max() / p[2]) if len(af) else 0.0,
        singular_values=[float(x) for x in sv],
        fim_condition=float(sv[0]**2 / sv[-1]**2),
        bcd_block_condition=float(sv3[0]**2 / sv3[-1]**2),
        weak_direction_lnBCDE=[float(x) for x in weak],
        weak_bcd_block=[float(x) for x in weak3 / np.linalg.norm(weak3)],
        # 0 deg: the weakest combination leaves BCD unchanged (lies in the surface).
        weak_angle_to_bcd_surface_deg=float(np.degrees(np.arcsin(abs(
            (weak3 / np.linalg.norm(weak3)) @ (np.ones(3) / np.sqrt(3)))))),
        corr_BCDE=[[round(float(x), 4) for x in row] for row in corr],
    )


def main():
    out = {}
    for mu in (0.70, 0.35):
        p = plant_fit(mu)
        out[f'mu_{mu}'] = dict(plant_coefficients=p, cases={
            # inherited implementation on the full-scale car: clip(v, 2, 4), fixed ramp
            'inherited_clip_v4': analyse(p, 4.0, 0.40, mu),
            # SIGMA floor with the data-bounded sweep a lap supports (1.5 * P99 of ~0.06 rad)
            'sigma_v15_d0.09': analyse(p, 15.0, 0.09, mu),
            'sigma_v15_d0.40': analyse(p, 15.0, 0.40, mu),
            # baseline as run in Chapter 7: mean lap speed, fixed 0.4 rad ramp
            'baseline_vmean20_d0.40': analyse(p, 20.0, 0.40, mu),
        })
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
