"""Regression tests for the degenerate Pacejka fit (2026-08-22).

Three separate identifications in this repo's history collapsed onto the
coefficient box edges and were only caught downstream, as an oscillating or
unsolvable MPC. The signature is always the same: the data (here, the
synthetic steering sweep that solve_pacejka() actually fits) never reaches
the tire's peak, so only the product B*C*D is identifiable and the solver
parks the individual coefficients wherever the bounds stop it.

These tests reproduce the mechanism in-process, with no ROS and no torch.
"""
import os
import sys

import numpy as np
import pytest
import yaml

_SRC = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'src')
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)

from helpers.pacejka_formula import pacejka_formula          # noqa: E402
from helpers.solve_pacejka import PACEJKA_BOUNDS, solve_pacejka  # noqa: E402

G = 9.81
PARAMS_YAML = os.path.join(os.path.dirname(_SRC), 'params', 'pacejka_params.yaml')
MODEL_TXT = os.path.join(os.path.dirname(_SRC), 'models', 'SIM', 'SIM_pacejka.txt')


def _load(path):
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def _vehicle(cpf, cpr, params=None):
    veh = _load(MODEL_TXT)
    model = {
        'C_Pf_model': list(cpf), 'C_Pr_model': list(cpr),
        'l_f': veh['l_f'], 'l_r': veh['l_r'], 'l_wb': veh['l_wb'],
        'm': veh['m'], 'I_z': veh['I_z'], 'racecar_version': 'SIM',
        'pacejka_method': 'trf', 'pacejka_num_starts': 4, 'pacejka_seed': 0,
        'pacejka_prior_weight': _load(PARAMS_YAML)['pacejka_solver'].get('prior_weight', 0.0),
    }
    model.update(params or {})
    return model


def _rollout(model, vx_const, timesteps=500, dt=0.02, delta_max=0.4):
    """simulated_data_gen()'s integration with the residual NN set to zero."""
    lf, lr, lwb, m, Iz = model['l_f'], model['l_r'], model['l_wb'], model['m'], model['I_z']
    Fzf, Fzr = m * G * lr / lwb, m * G * lf / lwb
    vy, om = np.zeros(timesteps), np.zeros(timesteps)
    vx = np.full(timesteps, vx_const)
    delta = np.linspace(0.0, delta_max, timesteps)
    for t in range(timesteps - 1):
        af = -np.arctan((vy[t] + om[t] * lf) / vx[t]) + delta[t]
        ar = -np.arctan((vy[t] - om[t] * lr) / vx[t])
        Ff = pacejka_formula(model['C_Pf_model'], af, Fzf)
        Fr = pacejka_formula(model['C_Pr_model'], ar, Fzr)
        vy[t + 1] = vy[t] + dt * (Fr + Ff * np.cos(delta[t]) - m * vx[t] * om[t]) / m
        om[t + 1] = om[t] + dt * (Ff * lf * np.cos(delta[t]) - Fr * lr) / Iz
    return vx, vy, om, delta


def _on_bound(coeffs, tol=1e-3):
    lo, hi = PACEJKA_BOUNDS
    return [name for i, name in enumerate('BCDE')
            if abs(coeffs[i] - lo[i]) < tol or abs(coeffs[i] - hi[i]) < tol]


def test_configured_prior_is_inside_the_bounds():
    """A prior on (or outside) a bound makes the solver start on the rail.

    pacejka_params.yaml used to ship D = 0.3882 / 0.3752 against a D lower
    bound of 0.4, so np.clip() in _fit_pacejka_axle put iteration 1 exactly
    on the rail with a single start to escape from.
    """
    prior = _load(PARAMS_YAML)['pacejka_model']
    lo, hi = PACEJKA_BOUNDS
    for key in ('C_Pf_model', 'C_Pr_model'):
        for i, name in enumerate('BCDE'):
            v = prior[key][i]
            assert lo[i] < v < hi[i], (
                f"{key}[{name}] = {v} is on or outside its bound "
                f"({lo[i]}, {hi[i]}) - the fit will start on the rail")


def test_shipped_config_rollout_reaches_the_tire_peak():
    """pacejka_rollout must let the synthetic sweep saturate the tires.

    Reachable mu is v^2 * sweep_delta_max / (g * l_wb); below the prior's own
    D the sweep stays on the linear ramp and D is unidentifiable.
    """
    cfg = _load(PARAMS_YAML)
    roll = cfg.get('pacejka_rollout', {})
    veh = _load(MODEL_TXT)
    v = float(roll.get('speed_min', 2.0))
    delta_max = float(roll.get('sweep_delta_max', 0.4))
    mu_kin = v ** 2 * delta_max / (G * veh['l_wb'])
    d_prior = max(cfg['pacejka_model']['C_Pf_model'][2], cfg['pacejka_model']['C_Pr_model'][2])
    assert mu_kin >= d_prior, (
        f"rollout at speed_min={v} m/s reaches only mu={mu_kin:.2f} but the prior peaks at "
        f"D={d_prior:.2f}")


@pytest.mark.parametrize('cpf,cpr', [
    ([7.076, 1.346, 1.009, -2.0], [7.873, 1.383, 1.002, -1.024]),   # measured SIM prior
    ([6.3, 1.4, 1.5, 0.0], [6.3, 1.4, 1.5, 0.0]),                   # a higher-grip tire
])
def test_fit_recovers_the_prior_at_operating_speed(cpf, cpr):
    """At the speed the car is actually driven, nothing lands on a bound."""
    model = _vehicle(cpf, cpr)
    vx, vy, om, delta = _rollout(model, 13.0)
    got_f, got_r = solve_pacejka(model, vx, vy, om, delta)
    assert not _on_bound(got_f), f"front coefficients on a bound: {got_f}"
    assert not _on_bound(got_r), f"rear coefficients on a bound: {got_r}"
    # D is the coefficient the MPC's grip gate keys off - it has to come back.
    assert got_f[2] == pytest.approx(cpf[2], rel=0.25)
    assert got_r[2] == pytest.approx(cpr[2], rel=0.25)


def test_unregularised_low_speed_rollout_rails_D():
    """Documents the original failure - do not 'fix' this by relaxing a bound.

    At 4 m/s (the old hardcoded np.clip(mean(vx), 2.0, 4)) the sweep can only
    reach mu = 0.43 on this vehicle, so with no prior term a D = 1.5 tire
    comes back as D <= 0.8 with coefficients pinned on the box.
    """
    model = _vehicle([6.3, 1.4, 1.5, 0.0], [6.3, 1.4, 1.5, 0.0],
                     {'pacejka_prior_weight': 0.0})
    vx, vy, om, delta = _rollout(model, 4.0)
    got_f, got_r = solve_pacejka(model, vx, vy, om, delta)
    assert got_f[2] < 1.0 or got_r[2] < 1.0
    assert _on_bound(got_f) or _on_bound(got_r)


def test_regularised_uninformative_rollout_returns_the_prior():
    """When the data cannot see D, the fit must keep the prior, not a rail.

    Same non-informative 4 m/s rollout as above, with the shipped
    prior_weight: the answer is allowed to be uninformative, but it has to be
    uninformative in the direction of the nominal model rather than the box
    edge, because the MPC's grip gate keys off D.
    """
    cpf = cpr = [6.3, 1.4, 1.5, 0.0]
    model = _vehicle(cpf, cpr)
    vx, vy, om, delta = _rollout(model, 4.0)
    got_f, got_r = solve_pacejka(model, vx, vy, om, delta)
    assert not _on_bound(got_f), f"front coefficients on a bound: {got_f}"
    assert not _on_bound(got_r), f"rear coefficients on a bound: {got_r}"
    assert got_f[2] == pytest.approx(cpf[2], rel=0.2)
    assert got_r[2] == pytest.approx(cpr[2], rel=0.2)


def test_grip_ceiling_matches_the_measured_vehicle():
    """The shipped prior must reproduce the grip measured on the real plant.

    Measured on the CARLA asurt_fsai on 2026-08-22 from CARLA's own per-wheel
    telemetry over a limit run: peak axle mu 1.05, steady-state grip ceiling
    (D_f*F_zf + D_r*F_zr)/m ~= 1.0 g.
    """
    cfg = _load(PARAMS_YAML)['pacejka_model']
    veh = _load(MODEL_TXT)
    Fzf = veh['m'] * G * veh['l_r'] / veh['l_wb']
    Fzr = veh['m'] * G * veh['l_f'] / veh['l_wb']
    ceiling = (cfg['C_Pf_model'][2] * Fzf + cfg['C_Pr_model'][2] * Fzr) / veh['m']
    assert 0.9 * G <= ceiling <= 1.15 * G, f"grip ceiling {ceiling:.2f} m/s^2 off the measured 1.0 g"


def test_wheelbase_is_the_sum_of_the_axle_distances():
    """analyse_tires() uses l_wb for F_z and l_f + l_r for the force split."""
    veh = _load(MODEL_TXT)
    assert veh['l_wb'] == pytest.approx(veh['l_f'] + veh['l_r'], abs=1e-6)


def test_pinned_D_survives_a_rollout_that_would_otherwise_move_it():
    """Only B*C*D is identifiable from analyse_tires' reconstruction, so a free
    D slides along that hyperbola to a box edge. When the brush estimator has
    measured D off the recorded trace, solve_pacejka must hold it."""
    cpf = [7.0760, 1.3460, 1.0090, -2.0000]
    cpr = [7.8730, 1.3830, 1.0020, -1.0240]
    model = _vehicle(list(cpf), list(cpr))
    v_x, v_y, omega, delta = _rollout(model, 15.0, delta_max=0.2)

    free_f, free_r = solve_pacejka(model, v_x, v_y, omega, delta)

    model['pacejka_d_fixed'] = {'f': True, 'r': True}
    held_f, held_r = solve_pacejka(model, v_x, v_y, omega, delta)

    assert abs(held_f[2] - cpf[2]) < 1e-3, f'front D moved to {held_f[2]}'
    assert abs(held_r[2] - cpr[2]) < 1e-3, f'rear D moved to {held_r[2]}'
    # B/C/E stay free: the pin must not freeze the whole axle.
    assert abs(held_f[0] - cpf[0]) > 1e-3 or abs(held_f[1] - cpf[1]) > 1e-3


def test_warm_start_is_two_sided_for_an_identified_mu():
    """The per-axle brush value must be able to LOWER D, not only raise it -
    the floor-only rule was what pinned D at the prior on a low-mu road."""
    from helpers.train_model import apply_friction_warm_start

    model = _vehicle([7.0760, 1.3460, 1.0090, -2.0000], [7.8730, 1.3830, 1.0020, -1.0240])
    pinned = apply_friction_warm_start(model, {'f': 0.70, 'r': 0.70, 'floor': 0.31})

    assert pinned == {'f': True, 'r': True}
    assert abs(model['C_Pf_model'][2] - 0.70) < 1e-9
    assert abs(model['C_Pr_model'][2] - 0.70) < 1e-9


def test_pinning_D_keeps_the_cornering_stiffness():
    """Lowering D to a measured mu rescales B, so B*C*D does not fall with it."""
    from helpers.train_model import apply_friction_warm_start

    cpf = [7.0760, 1.3460, 1.0090, -2.0000]
    model = _vehicle(list(cpf), [7.8730, 1.3830, 1.0020, -1.0240])
    apply_friction_warm_start(model, {'f': 0.70, 'r': None, 'floor': 0.31})

    p = model['C_Pf_model']
    assert abs(p[0] * p[1] * p[2] - cpf[0] * cpf[1] * cpf[2]) < 1e-9


def test_utilisation_floor_alone_stays_floor_only():
    """The mu_utilisation fallback is a lower bound by construction, so it may
    only raise D, and it must not pin it."""
    from helpers.train_model import apply_friction_warm_start

    model = _vehicle([7.0760, 1.3460, 1.0090, -2.0000], [7.8730, 1.3830, 1.0020, -1.0240])
    pinned = apply_friction_warm_start(model, {'f': None, 'r': None, 'floor': 0.31})

    assert pinned == {'f': False, 'r': False}
    assert abs(model['C_Pf_model'][2] - 1.0090) < 1e-9


def test_update_relaxation_damps_one_co_identification_step():
    """beta scales how far one iteration moves the nominal model toward the
    fit. The undamped loop reads its own rollout back and amplifies it."""
    from helpers.train_model import relax_update

    prior_f = [7.0760, 1.3460, 1.0090, -2.0000]
    prior_r = [7.8730, 1.3830, 1.0020, -1.0240]
    fit_f = [15.0, 1.2000, 1.0090, -3.0000]
    fit_r = [16.0, 1.2000, 1.0020, -3.0000]

    model = _vehicle(prior_f, prior_r, {'pacejka_update_relaxation': 0.2})
    out_f, out_r = relax_update(model, fit_f, fit_r)
    assert out_f[0] == pytest.approx(0.8 * 7.0760 + 0.2 * 15.0)
    assert out_r[3] == pytest.approx(0.8 * -1.0240 + 0.2 * -3.0000)

    # Plain floats, not numpy scalars: save() yaml.dump()s these into
    # models/<v>/<v>_pacejka.txt and a np.float64 writes a python/object/apply
    # tag the next safe_load() cannot read (bug-relax-update-returned-numpy-scalars).
    assert all(type(v) is float for v in out_f + out_r)

    # beta = 1 must leave the shipped behaviour byte-identical.
    model = _vehicle(prior_f, prior_r, {'pacejka_update_relaxation': 1.0})
    assert relax_update(model, fit_f, fit_r) == (fit_f, fit_r)


def test_shipped_config_damps_the_co_identification_loop():
    """The 'ours' parameter set must ship the damping - at beta = 1 the loop
    amplified its own extrapolation (axle F_y RMSE 70.4/62.3 N against
    28.0/19.4 N at 0.20, five real buffers of the mu 0.70 run)."""
    beta = _load(PARAMS_YAML)['pacejka_solver'].get('update_relaxation', 1.0)
    assert 0.0 < beta < 1.0


def test_physics_loss_terms_are_commensurate_with_the_data_term():
    """The steady term is a force and a moment; unnormalised its square ran
    2.3e5 x the data term and the residual NN never fitted the data."""
    torch = pytest.importorskip('torch')
    from helpers.train_model import compute_physics_informed_loss

    model = _vehicle([7.0760, 1.3460, 1.0090, -2.0000], [7.8730, 1.3830, 1.0020, -1.0240])
    rng = np.random.default_rng(0)
    n = 256
    X = np.column_stack([
        rng.uniform(8.0, 14.0, n), rng.uniform(-0.3, 0.3, n),
        rng.uniform(-0.4, 0.4, n), rng.uniform(-0.05, 0.05, n)])
    X_t = torch.tensor(X, dtype=torch.float32)
    y_t = torch.zeros((n, 2), dtype=torch.float32)

    net = torch.nn.Sequential(torch.nn.Linear(4, 16), torch.nn.Tanh(), torch.nn.Linear(16, 2))
    for p in net.parameters():
        torch.nn.init.zeros_(p)

    _, terms = compute_physics_informed_loss(
        net, X_t, y_t, model, 0.035,
        {'lambda_steady': 0.1, 'lambda_symmetry': 0.05, 'lambda_smoothness': 1e-4})

    # A zero residual against a zero target makes data_loss exactly 0, so the
    # check is on the physics term's own magnitude: state-increment units put
    # it near the 1e-2 m/s the residual is asked to predict, not near 1e3.
    assert terms['steady'] < 1.0


def test_rollout_anchor_pairs_speed_and_steering_from_the_peak_grip_samples():
    """The anchor takes speed and steering from the same samples, not from separate statistics."""
    from helpers.train_model import rollout_anchor
    n_fast, n_corner = 950, 50
    v = np.r_[np.full(n_fast, 20.0), np.full(n_corner, 12.0)]
    delta = np.r_[np.full(n_fast, 0.005), np.full(n_corner, 0.06)]
    omega = v * delta / 1.5334
    data = np.c_[v, np.zeros_like(v), omega, delta]
    v_star, delta_star, _ = rollout_anchor(data, {'pacejka_rollout': {'sweep_delta_extrapolation': 1.5},
                                                  'C_Pf_model': [8, 1.4, 1.0, -2],
                                                  'C_Pr_model': [8, 1.4, 1.0, -1]})
    assert v_star == pytest.approx(12.0)
    assert delta_star == pytest.approx(0.09)


def test_trim_to_support_drops_the_diverged_tail():
    """Samples from the first one past the cap onwards never reach the fit, NaN included."""
    from helpers.train_model import trim_to_support
    v_x = np.full(6, 10.0)
    omega = np.array([0.01, 0.02, 0.05, 0.03, np.nan, 0.01])
    out = trim_to_support(v_x, np.zeros(6), omega, np.zeros(6), a_y_cap=0.4)
    assert len(out[0]) == 2


def test_rollout_anchor_skips_a_buffer_below_the_brush_demand_gate():
    """An out-lap buffer that never left the linear region is not fitted at all."""
    from helpers.train_model import rollout_anchor, LowExcitation
    v = np.full(1000, 11.0)
    delta = np.full(1000, 0.02)
    data = np.c_[v, np.zeros_like(v), v * delta / 1.5334, delta]
    cfg = {'pacejka_rollout': {}, 'friction_warm_start': {'brush': {'utilisation_min': 0.40}}}
    with pytest.raises(LowExcitation):
        rollout_anchor(data, dict(cfg, C_Pf_model=[8, 1.4, 1.0, -2], C_Pr_model=[8, 1.4, 1.0, -1]))
    # The same 0.16 g is enough on a surface whose pinned grip is 0.35
    rollout_anchor(data, dict(cfg, C_Pf_model=[8, 1.4, 0.35, -2], C_Pr_model=[8, 1.4, 0.35, -1]))


def test_rollout_oed_adapts_across_vehicle_scale_and_friction():
    """SC-OED chooses in-distribution (v_roll, delta_sweep) automatically for both
    1:10 F1TENTH and full-scale ADS-DV across low and high friction without magic floors."""
    from helpers.rollout_oed import select_rollout_oed
    rng = np.random.default_rng(7)
    f1 = {'m': 3.5, 'I_z': 0.047, 'l_f': 0.158, 'l_r': 0.172, 'l_wb': 0.330}
    full = _load(MODEL_TXT)

    def make_buf(veh, v_lo, v_hi, d_cap, mu):
        n = 800
        vx = rng.uniform(v_lo, v_hi, n)
        d_env = np.minimum(d_cap, 0.75 * mu * G * veh['l_wb'] / (vx ** 2))
        delta = rng.uniform(-1.0, 1.0, n) * d_env
        omega = vx * delta / veh['l_wb'] * 0.9
        data = np.column_stack([vx, -0.02 * vx * delta, omega, delta])
        model = dict(veh, C_Pf_model=[9.0, 1.5, mu, 0.0], C_Pr_model=[9.0, 1.5, mu, 0.0],
                     pacejka_d_fixed={'f': True, 'r': True}, pacejka_prior_weight=0.05,
                     pacejka_rollout={'mode': 'oed', 'sweep_delta_max': 0.54},
                     friction_warm_start={'brush': {'utilisation_min': 0.40}})
        return data, model

    v_f1, d_f1, _, _, diag_f1 = select_rollout_oed(*make_buf(f1, 2.5, 5.5, 0.22, 0.90))
    assert 2.5 <= v_f1 <= 5.5
    assert diag_f1['mean_w'] > 0.7

    v_hi, d_hi, _, _, _ = select_rollout_oed(*make_buf(full, 12.0, 25.0, 0.065, 1.05))
    v_lo, d_lo, _, _, _ = select_rollout_oed(*make_buf(full, 7.0, 16.0, 0.045, 0.35))
    assert 12.0 <= v_hi <= 25.0
    assert 7.0 <= v_lo <= 16.0
    assert v_lo < v_hi


def test_rollout_oed_avoids_empty_gap_on_bimodal_buffer():
    """On a bimodal buffer (tight slow corner + fast sweeper), SC-OED selects a
    supported corner mode rather than an empty midpoint."""
    from helpers.rollout_oed import select_rollout_oed
    rng = np.random.default_rng(1)
    n = 400
    v1 = rng.normal(10.0, 0.3, n)
    d1 = rng.uniform(0.0, 0.07, n)
    v2 = rng.normal(22.0, 0.3, n)
    d2 = rng.uniform(0.0, 0.015, n)
    vx = np.r_[v1, v2]
    delta = np.r_[d1, d2]
    veh = _load(MODEL_TXT)
    omega = vx * delta / veh['l_wb'] * 0.9
    data = np.column_stack([vx, np.zeros_like(vx), omega, delta])
    model = dict(veh, C_Pf_model=[9.0, 1.5, 0.70, 0.0], C_Pr_model=[9.0, 1.5, 0.70, 0.0],
                 pacejka_d_fixed={'f': True, 'r': True}, pacejka_prior_weight=0.05,
                 pacejka_rollout={'mode': 'oed', 'sweep_delta_max': 0.54},
                 friction_warm_start={'brush': {'utilisation_min': 0.40}})
    v_star, _, _, _, _ = select_rollout_oed(data, model)
    assert abs(v_star - 10.0) < 2.0 or abs(v_star - 22.0) < 2.0


def test_rollout_oed_skips_low_excitation_and_dynamic_solve_matches_truth():
    """SC-OED skips unexcited buffers, and dynamic analyse_tires + sample_weights
    recovers known Pacejka parameters without railing."""
    from helpers.rollout_oed import select_rollout_oed, LowExcitation
    veh = _load(MODEL_TXT)
    v = np.full(1000, 11.0)
    delta = np.full(1000, 0.02)
    low_data = np.c_[v, np.zeros_like(v), v * delta / veh['l_wb'], delta]
    model = _vehicle([8.0, 1.4, 1.0, -1.0], [8.0, 1.4, 1.0, -1.0],
                     {'pacejka_rollout': {'mode': 'oed'},
                      'friction_warm_start': {'brush': {'utilisation_min': 0.40}}})
    with pytest.raises(LowExcitation):
        select_rollout_oed(low_data, model)

    vx, vy, om, de = _rollout(model, 13.0, dt=0.035)
    w = np.ones_like(vx)
    got_f, got_r = solve_pacejka(model, vx, vy, om, de, sample_weights=w, dt=0.035)
    assert not _on_bound(got_f)
    assert not _on_bound(got_r)
    assert got_f[2] == pytest.approx(1.0, rel=0.15)
    assert got_r[2] == pytest.approx(1.0, rel=0.15)
