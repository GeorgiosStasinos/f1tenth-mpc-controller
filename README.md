# F1TENTH — Online Racing-Line Learning MPC

Iterative racing-line and velocity-profile optimization for autonomous racing, implemented in Python on ROS 2 Foxy.

![Python 3.8](https://img.shields.io/badge/Python-3.8-blue) ![ROS 2 Foxy](https://img.shields.io/badge/ROS%202-Foxy-22314e) ![OSQP](https://img.shields.io/badge/Optimization-OSQP-497e64)

[![F1TENTH simulation progress video](https://img.youtube.com/vi/PZtI_nIbe9g/maxresdefault.jpg)](https://www.youtube.com/watch?v=PZtI_nIbe9g)

*Original project simulation video (not a new validation of this refactor).*

## Overview

The controller tracks a learned racing line in Frenet coordinates using a discrete kinematic bicycle model, affine time-varying prediction, and sparse quadratic programming. Completed laps provide data for online trust-region iterative line optimization and velocity-profile adaptation. A separate worker process computes learning updates without intentionally blocking the real-time ROS control callback. This is a tracking MPC with lap-based learning, not a terminal convex safe-set LMPC implementation.

The production code includes periodic track geometry, segment projection, candidate repair, velocity carry-over/rollback, stagnation probes, an optional line-freezing policy, Gym actuation compensation and telemetry. The lateral corridor has soft constraints; these and the permissive geometric lap-validity test do **not** constitute a collision-free guarantee. Designed for simulation; the optional 8 m/s diagnostic remains disabled by default.

## Architecture

```mermaid
flowchart TD
    O[ROS odometry] --> F[Frenet projection]
    F --> N[ROS control loop]
    R[Active racing line and velocity profile] --> N
    N --> H[Reference horizon and kinematic prediction]
    H --> Q[Sparse QP / OSQP]
    Q --> A[Gym actuation compensation]
    A --> D[ROS drive command]
    N --> L[Lap detection and telemetry]
    L --> W[Spawned learning worker]
    W --> B[Line optimization and speed adaptation]
    B --> R
```

There is **one ROS node**, not one node per module. Small mixins separate existing methods while retaining the original shared state, ordering, public class and ROS entry point. The line and velocity managers remain independent classes and the worker remains a static, picklable function on a module-level class. All learning is online.

## Repository layout

```text
mpc_controller/                  # ROS package / repository root
├── mpc_controller/              # Python import package
│   ├── mpc_controller.py        # Node initialization and control loop
│   ├── configuration.py         # Parameters and tuning weights
│   ├── track.py                 # Periodic track model
│   ├── track_loader.py          # CSV parsing and geometry derivatives
│   ├── frenet.py                # Segment projection
│   ├── math_utils.py            # Shared math helpers
│   ├── mpc.py                   # Reference, prediction and QP construction
│   ├── solver.py                # OSQP and warm start
│   ├── actuation.py             # Gym speed request and braking guard
│   ├── racing_line.py           # TR-ILC and candidate geometry repair
│   ├── speed_profile.py         # Velocity learning and plateau probes
│   ├── learning.py              # Async worker, rollback and handover
│   ├── lap_manager.py           # Lap validity, memory and telemetry
│   ├── seeding.py               # Optional seed strategy
│   ├── simulation_trial.py      # Opt-in simulation diagnostic
│   └── visualization.py         # RViz paths and markers
├── config/default.yaml          # Original declared numerical defaults
├── launch/mpc.launch.py         # Launch controller only
├── test/                        # Geometry, learning, solver and metadata tests
├── experiments/standalone/      # Original development scripts, not runtime imports
├── results/uploaded_snapshot/   # Original historical CSVs, not a verified benchmark
├── docs/                        # Architecture, migration and verification
├── resource/mpc_controller      # Ament resource marker
├── package.xml
├── setup.py
├── setup.cfg
└── requirements.txt
```

## Requirements

- Existing Ubuntu 20.04 / ROS 2 Foxy (Python 3.8) simulation environment, or a separately validated compatible ROS 2 setup.
- [F1TENTH Gym ROS simulator](https://github.com/f1tenth/f1tenth_gym_ros) and its dependencies.
- NumPy, SciPy, pandas and OSQP installed in the same Python environment as ROS 2.
- A centerline CSV with geometry and, preferably, left/right widths. Maps and simulator modifications are not distributed here.

The simulator is a separate repository. For reproducibility use the exact simulator version, physics parameters, map CSV, and Python dependency versions used for your experiment. The uploaded archive did not contain those versions or simulator changes. ROS 2 Foxy is an end-of-life distribution; this refactor targets the existing environment, not an untested ROS upgrade.

## Installation

For a **new** workspace, install the simulator according to its own instructions and clone both repositories into `src/`:

```bash
mkdir -p ~/sim_ws/src
cd ~/sim_ws/src
git clone https://github.com/f1tenth/f1tenth_gym_ros.git
git clone https://github.com/GeorgiosStasinos/f1tenth-mpc-controller.git mpc_controller
```

For an **existing** workspace, follow [the migration guide](docs/migration.md) instead of cloning on top of your existing package.

```bash
source /opt/ros/foxy/setup.bash
cd ~/sim_ws
python3 -c 'import numpy, scipy, pandas, osqp; print(osqp.__version__)'
colcon build --symlink-install --packages-select mpc_controller
source install/setup.bash
```

If your environment already imports the four packages successfully, keep it unchanged. For a fresh Foxy environment only, `python3 -m pip install -r src/mpc_controller/requirements.txt` provides conservative Python 3.8-compatible version ranges (not a lockfile from the original experiment). Install missing ROS message packages through your normal ROS environment / rosdep workflow.

## Run

Start the simulator using your existing working launch command and track configuration. In a second terminal:

```bash
source /opt/ros/foxy/setup.bash
source ~/sim_ws/install/setup.bash
ros2 run mpc_controller mpc_controller --ros-args -r odom:=/ego_racecar/odom -r drive:=/drive
```

The uploaded source defaults to `~/sim_ws/src/f1tenth_gym_ros/maps/Budapest_centerline.csv`. If your simulator uses another map, specify its matching centerline. Use a new log directory per run to avoid overwriting previous telemetry:

```bash
ros2 run mpc_controller mpc_controller --ros-args -p track_csv:="$HOME/sim_ws/src/f1tenth_gym_ros/maps/Budapest_centerline.csv" -p log_dir:="$HOME/mpc_runs/$(date +%Y%m%d_%H%M%S)" -r odom:=/ego_racecar/odom -r drive:=/drive
```

Equivalent controller-only launch (does not start the simulator):

```bash
ros2 launch mpc_controller mpc.launch.py track_csv:="$HOME/sim_ws/src/f1tenth_gym_ros/maps/Budapest_centerline.csv" log_dir:="$HOME/mpc_runs/$(date +%Y%m%d_%H%M%S)"
```

## Configuration

The launch file loads `config/default.yaml` and overrides its track and log paths through launch arguments. Direct `ros2 run` uses the same original Python defaults; to load a custom YAML explicitly add `--params-file /absolute/path/config.yaml` after `--ros-args`. Do not change tuning while comparing the monolithic and modular controller. The original `dt=0.1` s (10 Hz), `N=10`, `seed_laps=0`, `vx_bounds=[0.8,8.0]`, `ey_margin=0.0` and simulation diagnostic disabled are retained. The active tuning weights and learning parameters are unchanged. Some advanced learning constants are still intentionally defined in their managers, as in the baseline.

## ROS interface

| Direction | Default topic (after standard remaps) | Purpose |
|---|---|---|
| Subscribe | `/ego_racecar/odom` | Vehicle odometry |
| Publish | `/drive` | Ackermann drive command |
| Publish | `/mpc/pred_path` | Predicted horizon |
| Publish | `/mpc/pred_marker` | RViz marker |
| Publish | `/mpc/best_line` | Best learned line |
| Publish | `/mpc/candidate_line` | Candidate line |

## Results and tests

New runs write `lap_summary.csv`, `lap_diagnostics.csv`, `lap_telemetry_*.csv`, `best_line_after_lap_*.csv`, `candidate_line_lap_*.csv`, and `speed_profile_after_lap_*.csv` when their corresponding code paths execute. Historical uploaded CSVs are retained in `results/uploaded_snapshot/` without claiming performance results from them.

```bash
cd ~/sim_ws/src/mpc_controller
python3 -m pytest -q test
```

A geometry test can run without ROS or OSQP. The real solver and worker tests require OSQP, and the node integration test requires a sourced ROS environment. See [verification](docs/verification.md) for the checks performed when creating this archive and their limitations. Full closed-loop simulation validation is still required.

## References and attribution

- [F1TENTH Gym ROS](https://github.com/f1tenth/f1tenth_gym_ros) — simulator integration.
- [OSQP](https://osqp.org/) — quadratic programming solver.
- Author: Georgios Stasinos — Electrical Engineering / F1TENTH autonomous racing research.

The archive does not choose a license on the author's behalf. Set the repository license and valid maintainer email before public redistribution, and retain applicable third-party notices for any redistributed simulator-derived data or code.
