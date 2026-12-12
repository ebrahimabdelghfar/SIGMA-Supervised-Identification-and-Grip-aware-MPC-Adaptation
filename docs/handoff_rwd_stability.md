# Handoff: ours-decay-mu stability on the rear-wheel-drive car (2026-12-12)

Branch `rwd-stability-fixes`, cut from `new_car_controller`. Read this file before resuming the work. The local session state in .wolf/STATUS.md repeats the summary but is not tracked by git.

## Problem

The "ours" stack (LTV-MPC plus on-track Pacejka identification) on the rear-wheel-drive Imeche car in CARLA spun on lap 2 or 3 of `ours-decay-mu`. It also showed steering oscillation on the same track segments every lap. The friction schedule `decay_2pct_s` lowers the effective mu from about 0.70 to a floor of 0.35.

## Fixes on the branch

### 1. Rear traction budget (mpc_path_tracking)
The rear lateral force is derated by the friction ellipse of the rear longitudinal force, `sqrt(1 - (Fx_r / (Dr * Fz_r))^2)`, where `Fx_r = m * a + drag_coeff * vx^2`. Braking is charged to the rear as well, because CARLA's Ackermann loop slows the car through the drivetrain.
- `VehicleModel::rearGripScale` (vehicle_model.cpp) applies it in `continuousDynamics` and in `steadyStateCornering(vx, kappa, accel)`.
- `MPCController::equilibriumPoint` linearises at the planned acceleration `ref.ax`.
- `ReferenceTrajectoryHandler::driveBudget` subtracts drag from the drive budget in the forward sweep, in the horizon ramp and in the per-stage `u_max`.
- The parameter `vehicle.drag_coeff: 0.5` holds the drag. Offline fits gave 0.31 from coasting and 0.50 from tyre telemetry, and the larger value was kept.

### 2. Fast-mu absolute grip cap (mpc_path_tracking)
- The grip budget is `pacejka_ceiling * min(1, fast_ceiling / pacejka_ceiling)`. The fast mu is the median over a `mu_fast.timeout_s` window of /sysid/friction messages.
- Once the estimate goes stale, the last median is held as the cap rather than dropped.
- `mu_fast.ratio_bounds` was removed.
- The log line format "Pacejka D x fast mu ratio" is unchanged, because benchmark_runner/grip_budget_log.py parses it.
- docs/mpc_friction_adaptation.md documents both fixes.

### 3. Stiffness-preserving D pin (On-Track-SysID)
`_set_peak` in On-Track-SysID/src/helpers/train_model.py rescales B so that B*C*D stays unchanged whenever D is pinned to a measured mu or held from the last cycle.
- Without it, each cycle restarted B and C from the static yaml prior while D followed mu down. The identified stiffness came out 8-18 % soft, and one mu 0.40 fit collapsed (rear stiffness -71 %).
- The test `test_pinning_D_keeps_the_cornering_stiffness` covers it.

### 4. Earlier work carried in the same commit
- Per-stage input bounds, `rearBrakeLimit`, `R_rate` 1000 and `Q[vy]` 10.
- Mass 255 kg and I_z 114.1 kg m^2.
- The drive acceleration passthrough in adaptive_controller_manager.
- The `held_D` argument of `nn_train`.

## Evidence

| Run | Change | Result |
|---|---|---|
| 1 | before fixes 1-2 | Spun at t~297 s (mu 0.43). The grip budget was 103 % of true grip, and the rear ran at 90-96 % of friction on traction alone. |
| 2 | fixes 1-2 | 3/3 laps, 209/188/205 s. Rear usage p99 0.87, max abs(beta) 0.049. |
| 3 | carry-over test (reverted) | Spun after a 1.16 s CARLA freeze; see "Rejected" below. |
| 4 | fixes 1-3, new charger | 3/3 laps, 191.6/171.2/196.3 s. Spun at t~635 s, after the timed laps; unexplained. |
| 5 | fixes 1-3 | 3/3 laps, 193.8/171.3/200.8 s, 0 collisions. Rear usage p99 0.83. Braking while cornering: p99 0.88, max 0.90. Max abs(beta) 0.045. |

The bump-zone steering oscillation is the car's own yaw response to a track bump near (-5, 837) (s ~2480 m).
- Yaw rate rings at about 2.5 Hz while the wheel angle is still zero.
- The MPC counter-steers by about 0.01-0.03 rad, and the wheel follows the command about 0.15 s later.
- The motion settles within about 1 s, with abs(e_y) at or below 0.08 m.

The peak 1 s high-pass steering std (rad) on laps 1/2/3:

| Run | Lap 1 | Lap 2 | Lap 3 |
|---|---|---|---|
| 2 | 0.0058 | 0.0122 | 0.0180 |
| 4 | 0.0088 | 0.0142 | 0.0087 |

The growth at low mu is gone. The oscillation was left as is.

## Rejected

- **Carrying identified B, C and E across SysID cycles.** It drifted the front stiffness from 13.5 to 17 over five live cycles (front/rear ratio 1.21) and railed B at 20 on both axles. The in-cycle relaxation does not damp a cross-cycle feedback loop.
- **Trying to recover the front/rear stiffness balance through the NN rollout.** Four variants all stayed near the prior's split (0.90-1.00 against 1.04-1.11 measured). Fitting `analyse_tires` directly on measured states gives the correct 1.02-1.06, but that would change the identification method in the paper. The user chose to keep the rescale only.

## Open issues

1. **Run-4 spin at t~635 s.** It happened at mu 0.35 while braking into the corner near (-240, 630), after the timed laps, with no bag recorded. Run 5 ended at t~595 s and never reached that corner at mu 0.35. Run 5's lap-3 pass of that corner at mu 0.39 peaked at 0.90 rear usage. Proposed next step is a 4-lap run with a bag. Use a temporary copy of benchmark_runner/scenarios.yaml with `n_laps: 4`, passed as `SCENARIOS=`.
2. **Simulator freezes.** CARLA froze for 1.16 s of wall time (one sim tick) during CUDA training in run 3. MPC and PP then reported stale odometry, and the manager went to EMERGENCY_HALT. The manager ramped the speed down at the fixed `max_decel_mps2: 8.26`, which locked the rear on a mu 0.45 road. The freezes stopped after the laptop charger was replaced. If they return, the offered fixes are: NN training on CPU (`device` in nn_params.yaml), a grip-aware halt deceleration, or `use_sim_time`.
3. **Optimistic held fast mu.** It grows optimistic during long gaps between estimate bursts. In run 4 the value 0.609 was held from t 230 to 456 s while the true mu fell to about 0.38. The ceiling reached about 1.3x true grip, and only the 0.71 utilisation kept the lateral cap at or below 79 % of true grip.
4. **Brush estimator.** It reported "mu NOT identified" on every run-2 cycle, so D came from the hold or floor path. PACEJKA_BOUNDS also keeps D at 0.4 or above, while the effective mu floor is 0.35.
5. **Paper text.** The IJDC paper (international_journal_control_dynamics/submission_control/main.tex, around line 911) still describes r_mu = clamp(mu/mu_a, 0.4, 1.2). The user owns that edit.

## Analysis notes

Record a bag alongside a run:

```bash
ros2 bag record -o bag5 -e '/(odom|drive|mpc/drive_cmd|mpc/status|sim/feedback/(steering_angle|tire_forces)|sysid/friction)'
```

- `/sim/feedback/steering_angle` is the road-wheel angle in degrees.
- Rear tyre usage is `hypot(Fx_RL+Fx_RR, Fy_RL+Fy_RR) / (tire_friction_RL * (Fz_RL+Fz_RR))`, from /sim/feedback/tire_forces.
- To tell a simulator freeze from a controller fault, compare the odom header-stamp gaps with the bag receive-time gaps.
- During braking, `speed_cmd` in controller.csv sits below the actual speed by design (`v + a * (T + tau)`). It is not the reference speed plan, which is not logged.
- Stop a recording with `pkill -INT -f "ros2 bag record"` in its own command. A pattern that also matches the calling shell's command line kills that shell.
