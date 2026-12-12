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

### 4. Steering actuator lag in the MPC (on, decision pending)
The road wheel follows the MPC steering command with about 45 ms of dead time plus a first-order lag of tau = 0.055 s. These were fitted on run-5 /mpc/drive_cmd against /sim/feedback/steering_angle. The 63 ms delay-compensation roll-forward already spans the dead time and was not changed.
- Both QP backends (src/acados_mpc_solver.cpp and src/solver_interface.cpp) carry the wheel angle d_a as an extra state. It obeys d_a(k+1) = alpha*d_a(k) + (1-alpha)*delta(k). Stage k's dynamics use the step average gamma*d_a(k) + (1-gamma)*delta(k), with alpha = exp(-dt/tau) and gamma = tau/dt*(1-alpha). The 6-element `State` used elsewhere is unchanged.
- The node estimates d_a from the commands it has sent (`advanceSteerActual` in mpc_node.cpp) and uses it in the delay-compensation roll-forward. It does not read any simulator topic.
- `limits.steering_tau_s` sets tau. With 0 the MPC is exactly the previous controller. The committed value is 0.055.
- The test `AgreesWithOsqpUnderSteeringLag` checks that both backends agree under lag and that stage 0 uses the step-averaged wheel angle.
- **Result: worse overall (run 7 against run 6).** The bump wobble fell at mu 0.62 and 0.49 but rose at mu 0.35. Steering activity rose by 50 %, and the lap-4 corner at (-240, 630) reached abs(beta) 0.077 and e_y 0.63 m. The recommendation is `steering_tau_s: 0`. The alternative is to keep the lag model and raise the steering `R_rate`, which needs at least two more 4-lap runs. The user has not decided yet.

### 5. Earlier work carried in the same commit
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
| 6 | fixes 1-3, 4 laps | 4/4 laps, 210.1/192.5/229.2/209.3 s, 0 collisions. Rear usage p99 0.85. Steering rate RMS 0.025 rad/s. Max abs(beta) 0.043. Lap 4 at the (-240, 630) corner (mu 0.35): rear usage 0.99, abs(beta) 0.036, e_y 0.20 m. |
| 7 | fixes 1-4, 4 laps | 4/4 laps, 204.3/201.0/184.5/197.6 s, 0 collisions. Rear usage p99 0.92. Steering rate RMS 0.038 rad/s. Max abs(beta) 0.077. Lap 4 at the same corner: rear usage 1.00, abs(beta) 0.077, e_y 0.63 m. |

Lap times vary between runs partly because each run's online identification differs.

The bump-zone steering oscillation is the car's own yaw response to a track bump near (-5, 837) (s ~2480 m).
- Yaw rate rings at about 2.5 Hz while the wheel angle is still zero.
- The MPC counter-steers by about 0.01-0.03 rad, and the wheel follows the command about 0.15 s later.
- The motion settles within about 1 s, with abs(e_y) at or below 0.08 m.

The peak 1 s high-pass steering std (rad) on laps 1/2/3:

| Run | Lap 1 | Lap 2 | Lap 3 |
|---|---|---|---|
| 2 | 0.0058 | 0.0122 | 0.0180 |
| 4 | 0.0088 | 0.0142 | 0.0087 |

The growth at low mu is gone. On the 4-lap runs, the bump passes at mu 0.62 / 0.49 / 0.35 / 0.35 gave:

| Run | Pass 1 | Pass 2 | Pass 3 | Pass 4 |
|---|---|---|---|---|
| 6 (no lag model) | 0.0083 | 0.0122 | 0.0062 | 0.0076 |
| 7 (lag model) | 0.0067 | 0.0066 | 0.0119 | 0.0106 |

At mu 0.35 the bump also drives the rear to 0.98-1.00 of friction under drive, because the bump unloads the rear axle while it carries drive force.

## Rejected

- **Carrying identified B, C and E across SysID cycles.** It drifted the front stiffness from 13.5 to 17 over five live cycles (front/rear ratio 1.21) and railed B at 20 on both axles. The in-cycle relaxation does not damp a cross-cycle feedback loop.
- **Trying to recover the front/rear stiffness balance through the NN rollout.** Four variants all stayed near the prior's split (0.90-1.00 against 1.04-1.11 measured). Fitting `analyse_tires` directly on measured states gives the correct 1.02-1.06, but that would change the identification method in the paper. The user chose to keep the rescale only.

## Open issues

1. **The (-240, 630) corner at mu 0.35 is marginal.** Run 4 spun there after the timed laps. Runs 6 and 7 passed it on lap 4, at 0.99-1.00 rear usage. In run 6 the car reached the apex at 12.7 m/s, against the 9.4 m/s that the 2.16 m/s^2 lateral cap allows for kappa 0.0246, giving a_y of about 4.1 m/s^2. The user stopped the investigation of why it runs above the plan there, because the car completes the laps. For a 4-lap run, use a temporary copy of benchmark_runner/scenarios.yaml with `n_laps: 4`, passed as `SCENARIOS=`.
2. **Steering lag model decision (fix 4).** Set `limits.steering_tau_s: 0` (recommended), or keep it and retune `R_rate`.
3. **Simulator freezes.** CARLA froze for 1.16 s of wall time (one sim tick) during CUDA training in run 3. MPC and PP then reported stale odometry, and the manager went to EMERGENCY_HALT. The manager ramped the speed down at the fixed `max_decel_mps2: 8.26`, which locked the rear on a mu 0.45 road. The freezes stopped after the laptop charger was replaced. If they return, the offered fixes are: NN training on CPU (`device` in nn_params.yaml), a grip-aware halt deceleration, or `use_sim_time`.
4. **Optimistic held fast mu.** It grows optimistic during long gaps between estimate bursts. In run 4 the value 0.609 was held from t 230 to 456 s while the true mu fell to about 0.38. The ceiling reached about 1.3x true grip, and only the 0.71 utilisation kept the lateral cap at or below 79 % of true grip.
5. **Brush estimator.** It reported "mu NOT identified" on every run-2 cycle, so D came from the hold or floor path. PACEJKA_BOUNDS also keeps D at 0.4 or above, while the effective mu floor is 0.35.
6. **Paper text.** The IJDC paper (international_journal_control_dynamics/submission_control/main.tex, around line 911) still describes r_mu = clamp(mu/mu_a, 0.4, 1.2). The user owns that edit.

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
