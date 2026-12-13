<div align="center">

<a href="docs/media/sigma_demo_3laps.mp4"><img src="docs/media/sigma_intro.webp" width="900"
   alt="SIGMA: Supervised Identification and Grip-aware MPC Adaptation. Three laps in CARLA on Silverstone with the tire friction falling from 0.70 to 0.35"></a>

Online tire identification handed safely to a grip-aware model predictive path-tracking controller,
evaluated on a full-scale Formula Student–class vehicle in CARLA.

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)](#architecture)
[![Python 3.10](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)](environment.yml)
[![acados](https://img.shields.io/badge/solver-acados%20%7C%20OSQP-6E40C9)](thirdparty_lib)
[![CARLA](https://img.shields.io/badge/sim-CARLA%20%7C%20F1TENTH-2E7D32)](#running-the-stack)
[![License](https://img.shields.io/badge/license-MIT%20%2F%20BSD-0A7BBB)](#license)

[Overview](#overview) · [Architecture](#architecture) · [Getting started](#getting-started) · [Running the stack](#running-the-stack) · [Benchmarks](#benchmarks) · [Documentation](#documentation) · [License](#license)

<br>

<img src="docs/media/sigma_demo.webp" width="800"
     alt="Chase view of the car in CARLA on Silverstone: pure pursuit hands control to the grip-aware LTV-MPC once the identified tires are acknowledged, while the fast friction estimate tracks the falling plant friction">

<sub>The hand-over from pure pursuit to the LTV-MPC on a surface whose friction decays as the car drives.
[Full run (MP4, 2 min)](docs/media/sigma_demo.mp4). Regenerate with docs/scripts/demo_video_capture.py and
docs/scripts/demo_video_compose.py.</sub>

</div>

---

## Overview

A tire model identified while the vehicle drives helps a path-tracking controller only if it reaches the controller
safely and changes what the reference asks of the tires. This repository holds the full ROS 2 stack that does both:

- **Supervised start-up.** A controller manager starts the car under pure pursuit and hands control to a linear
  time-varying MPC only after the MPC has acknowledged an identified Pacejka set and six arming conditions hold.
- **On-track identification.** On-Track-SysID learns the model error of a nominal vehicle model with a neural
  network, generates steady-state data from it and fits Pacejka `B, C, D, E` per axle. A Fiala brush fit publishes a
  fast 1 Hz friction estimate beside it.
- **Grip-aware reference.** The MPC uses the identified tires in its prediction model and in a grip budget that
  reshapes the reference speed profile from the identified peak friction, a binding-axle ceiling under braking, the
  fast friction estimate with uncertainty tightening, and a friction ellipse.
- **Reproducible benchmarks.** A scenario runner drives identification and control for N laps per scenario under
  scheduled friction changes and writes every figure together with the CSV behind it.

> [!NOTE]
> On a surface whose effective friction fell from 0.70 to 0.35 under the moving vehicle, the integrated stack completed
> three timed laps at 0.142 m RMS lateral error and solved in under 1.8 ms per 50 ms period. The same controller fed by
> a saturated identifier left the track in its third lap.

<div align="center">
  <img src="graphs/cmp_ours_vs_baseline_decay_mu/grip_budget_timeseries_by_scenario.png" width="720"
       alt="MPC reference grip budget against the plant friction for the proposed stack and the baseline identifier">
  <br>
  <sub>The reference lateral-acceleration cap follows the falling plant friction (top). The baseline identifier's cap
  stays above the plant and the car leaves the track (bottom).</sub>
</div>

## Architecture

The adaptive controller manager is the sole writer to `/drive`. Both controllers publish to private topics, and the
manager arbitrates between them and relays the identified tire parameters to the MPC.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/sigma_overview_dark.png">
  <img src="docs/images/sigma_overview_light.png" width="100%"
       alt="SIGMA overview: CARLA simulation feeds on-track tire identification, whose Pacejka parameters pass through the supervisory manager to the grip-aware LTV-MPC">
</picture>

<sub>Regenerate with `python3 docs/scripts/plot_sigma_overview.py`. The tire curves come from the decaying-friction
comparison run.</sub>

### Controller hand-over

The manager runs a bootstrap → identify → hand-over → fallback state machine. Every switch blends the commanded speed
linearly over `delta_t_switch`, and either controller falls back to the other on a failed health check.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> BOOTSTRAP_PP
    BOOTSTRAP_PP --> RUNNING_PP: PP active
    RUNNING_PP --> SWITCHING_TO_MPC: arming gates pass and params acked
    SWITCHING_TO_MPC --> RUNNING_MPC: ramp done and MPC healthy
    SWITCHING_TO_MPC --> RUNNING_PP: MPC unhealthy
    RUNNING_MPC --> SWITCHING_TO_PP: MPC unhealthy, PP healthy
    SWITCHING_TO_PP --> RUNNING_PP: ramp done and PP healthy
    SWITCHING_TO_PP --> RUNNING_MPC: PP unhealthy
    RUNNING_PP --> EMERGENCY_HALT: PP unhealthy
    RUNNING_MPC --> EMERGENCY_HALT: both unhealthy
    SWITCHING_TO_PP --> EMERGENCY_HALT: PP unhealthy at deadline
    EMERGENCY_HALT --> BOOTSTRAP_PP: any controller healthy
```

### Packages

| Package | Language | Role |
|---|---|---|
| [`adaptive_controller_manager`](src/adaptive_controller_manager) | C++ | Supervisory FSM, safety gates, speed-ramp hand-over, tire-parameter relay |
| [`mpc_path_tracking`](src/mpc_path_tracking) | C++ | Dynamic-bicycle LTV-MPC with Pacejka tires, grip budget, steering-lag model; acados or OSQP backend |
| [`pure_pursuit`](src/pure_pursuit) | Python | Bootstrap and fallback path follower |
| [`On-Track-SysID`](src/On-Track-SysID) | Python | Online NN + Pacejka tire identification and the fast friction estimator |
| [`pacejka_identification`](src/pacejka_identification) | Python | Direct Pacejka fit from ground-truth tire forces, used as an identification reference |
| [`adaptive_controller_interfaces`](src/adaptive_controller_interfaces) | IDL | `IdentifiedParam.srv` and `FrictionEstimate.msg` |
| [`track_geometry_utils`](src/track_geometry_utils) | C++ | Shared nearest-point lateral and heading error |
| [`raceline_publisher`](src/raceline_publisher) | Python | Publishes a raceline CSV as waypoints and markers |
| [`tire_force_benchmark`](src/tire_force_benchmark) | Python | Scores identified tire forces against simulator ground truth |
| [`adaptive_controller_benchmark`](src/adaptive_controller_benchmark) | Python | Tracking error, switching transients, solve time and grip-budget plots |
| [`estimation_benchmark`](src/estimation_benchmark) | Python | Multi-step prediction benchmark of identified vehicle models |
| [`benchmark_runner`](src/benchmark_runner) | Python | Scenario sweep, friction schedules and cross-scenario comparison |
| [`f1tenth_simulator`](src/f1tenth_simulator), [`f1tenth_msgs`](src/f1tenth_msgs), [`f1tenth_racetracks`](src/f1tenth_racetracks) | C++ / data | Lightweight F1TENTH simulator, messages and track maps |
| [`joy_to_ackermann`](src/joy_to_ackermann) | C++ | Joystick tele-operation |
| [`thirdparty_lib`](thirdparty_lib) | C / C++ | Vendored acados, CasADi, Ipopt, OSQP and osqp-eigen sources |

<details>
<summary><b>Repository layout</b></summary>

```text
.
├── src/                          ROS 2 packages
│   ├── adaptive_controller_*/    manager, interfaces and benchmark
│   ├── mpc_path_tracking/        LTV-MPC controller
│   ├── pure_pursuit/             bootstrap and fallback controller
│   ├── On-Track-SysID/           online tire identification
│   ├── pacejka_identification/   ground-truth Pacejka fit
│   ├── benchmark_runner/         scenario sweep (scenarios.yaml)
│   ├── *_benchmark/              per-module evaluation nodes
│   └── f1tenth_*/                F1TENTH simulator, messages, tracks
├── papers/                       manuscripts (LaTeX sources and figure scripts)
├── data/                         default raceline (traj_race_cl.csv) and driving logs
├── thirdparty_lib/               vendored solver sources
├── scripts/                      solver and workspace build scripts
├── docker/                       container image and compose file
├── docs/                         design notes, diagrams and figures
├── graphs/                       benchmark outputs (PNG + CSV)
├── environment.yml               conda environment (Python 3.10)
└── makefile                      entry point for every task below
```

</details>

## Getting started

### Prerequisites

- Ubuntu 22.04 with [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html)
- `colcon` and a C++17 compiler
- [Anaconda or Miniconda](https://docs.conda.io/) for the identification environment
- For full-scale runs, a CARLA server and the CARLA ROS bridge workspace that provides `sim_manager_msgs`

> [!IMPORTANT]
> The conda environment pins Python 3.10. ROS 2 Humble ships its `rclpy` C extensions for CPython 3.10 only, so any
> other interpreter fails with `ModuleNotFoundError: No module named 'rclpy._rclpy_pybind11'`.

### Build

```bash
git clone git@github.com:ebrahimabdelghfar/Ebrahim_Master_Thesis_repo.git
cd Ebrahim_Master_Thesis_repo

# 1. Solvers: Ipopt, OSQP, CasADi, osqp-eigen and acados into install/thirdparty_lib/
bash scripts/thirdparty_lib_build/build_all.sh

# 2. Python environment for identification (torch, pyro, ...)
make setup_conda_env

# 3. ROS 2 workspace, with the acados LD_LIBRARY_PATH fix-up applied to install/setup.bash
make setup_ros2_workspace
```

Use `make setup_ros2_workspace` instead of a bare `colcon build`. The script appends the acados library path to
install/setup.bash after every build, and the MPC's acados backend does not load without it.

<details>
<summary><b>Docker</b></summary>

```bash
make build_docker     # image sigma:ros2
make up_container     # host networking for DDS discovery, X11 forwarded
make exec_container   # shell inside the container
make down_container
```

</details>

## Running the stack

Every target sources ROS 2 and the workspace overlay itself. Run each launch in its own terminal.

### Full-scale vehicle in CARLA

Start the CARLA server and bridge yourself, then bring up the stack:

```bash
make launch_raceline_publisher            # /raceline_waypoints from traj_race_cl.csv
make launch_on_track_sys_id_with_graph    # identification + tire_force_benchmark
make launch_adaptive_control_with_graph   # manager + PP + MPC + controller benchmark
```

The bridge overlay is sourced from `CARLA_BRIDGE_SETUP`. Point it at your bridge workspace:

```bash
make launch_on_track_sys_id_with_graph CARLA_BRIDGE_SETUP=/path/to/bridge/install/setup.bash
```

### F1TENTH simulator

```bash
make launch_f1_simulator
make launch_raceline_publisher \
     RACELINE_CSV=$PWD/f1tenth_racetracks/<Track>/<Track>_raceline.csv PSI_OFFSET_RAD=0
make launch_adaptive_control
```

> [!TIP]
> traj_race_cl.csv is raw raceline-optimiser output with heading measured from +y, so its default `PSI_OFFSET_RAD` is
> π/2. The f1tenth_racetracks CSVs already use the ROS convention and need `PSI_OFFSET_RAD=0`.

<details>
<summary><b>Useful make variables</b></summary>

| Variable | Default | Effect |
|---|---|---|
| `RACELINE_CSV` | data/traj_race_cl.csv | Raceline published to the controllers |
| `PSI_OFFSET_RAD` | `1.5707963268` | Heading offset applied to the CSV |
| `WAYPOINT_TOPIC` | `/raceline_waypoints` | Waypoint topic name |
| `ENV_NAME` | `identification_env` | Conda environment used by identification |
| `CARLA_BRIDGE_SETUP` | local bridge overlay | Sourced after this workspace for `sim_manager_msgs` |
| `SCENARIOS` | src/benchmark_runner/scenarios.yaml | Scenario sweep definition |

</details>

## Benchmarks

The scenario runner sweeps every entry in src/benchmark_runner/scenarios.yaml. For each scenario it resets the bridge,
runs identification and control for `n_laps` timed laps under the chosen friction schedule, and writes one output
directory per scenario.

```bash
# CARLA server and bridge must already be running; the runner drives only the bridge lifecycle
make run_benchmark_scenarios                    # all scenarios
make run_benchmark_scenarios ONLY=ours-decay-mu # one scenario

# Cross-scenario figures and comparison_summary.csv
make compare_benchmark_scenarios ONLY="ours-decay-mu Baseline-NN-MSE-decay-mu" OUT=cmp_ours_vs_baseline_decay_mu
```

| Friction schedule | Behaviour |
|---|---|
| `constant` | Holds the nominal friction |
| `decay_2pct_s` | Linear decay of 2 % per second |
| `step40_end_lap1` | 40 % drop when the first timed lap completes |
| `step40_mid_lap1` | 40 % drop halfway through the first timed lap |

```text
graphs/identification/<scenario>/   tire-force figures, CSVs, raw logs
graphs/control/<scenario>/          controller figures, CSVs, raw logs
graphs/<comparison>/                cross-scenario figures + comparison_summary.csv
```

Every PNG has a same-named CSV holding the numbers behind it, and the comparison reads those CSVs instead of
re-deriving metrics.

### Tests

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
colcon test --packages-select mpc_path_tracking adaptive_controller_manager && colcon test-result --verbose
python3 -m pytest src/benchmark_runner/test src/On-Track-SysID/test
```

## Documentation

| Topic | Document |
|---|---|
| Supervisory FSM, safety gates and hand-over | [docs/adaptive_controller_manager.md](docs/adaptive_controller_manager.md) |
| LTV-MPC formulation and solver backends | [docs/mpc_path_tracking.md](docs/mpc_path_tracking.md) |
| Grip budget and friction adaptation | [docs/mpc_friction_adaptation.md](docs/mpc_friction_adaptation.md) |
| Direct Pacejka identification | [docs/pacejka_identification.md](docs/pacejka_identification.md) |
| On-Track-SysID extensions | [docs/on_track_sysid_sota_extensions.md](docs/on_track_sysid_sota_extensions.md) |
| Tire-force benchmark | [docs/tire_force_benchmark.md](docs/tire_force_benchmark.md) |
| Controller benchmark | [docs/adaptive_controller_benchmark.md](docs/adaptive_controller_benchmark.md) |
| Scenario runner | [benchmark_runner/README.md](src/benchmark_runner/README.md) |

## Acknowledgements

On-Track-SysID builds on [Learning-Based On-Track System Identification for Scaled Autonomous Racing in Under a
Minute](https://arxiv.org/abs/2411.17508). The F1TENTH simulator and race tracks come from the F1TENTH community, and
the MPC uses [acados](https://github.com/acados/acados), [OSQP](https://osqp.org) and
[CasADi](https://web.casadi.org).

## License

Each package carries its own license, declared in its package.xml.

| License | Packages |
|---|---|
| MIT | adaptive_controller_benchmark, adaptive_controller_interfaces, estimation_benchmark, f1tenth_msgs, f1tenth_simulator, On-Track-SysID, pacejka_identification, raceline_publisher, tire_force_benchmark, track_geometry_utils |
| BSD | adaptive_controller_manager, joy_to_ackermann, mpc_path_tracking |
| Upstream licenses | f1tenth_racetracks and every library under thirdparty_lib keep the license file shipped in their own directory |

pure_pursuit does not declare a license yet. The repository has no top-level LICENSE file, so code outside these
packages is not licensed for reuse until one is added.

<div align="center">
<sub>Master's thesis research · ROS 2 Humble · Built with acados, OSQP and CasADi</sub>
</div>
