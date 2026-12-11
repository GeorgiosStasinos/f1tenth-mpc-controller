# F1TENTH — Online Racing-Line Learning MPC

Iterative racing-line and velocity-profile optimization for autonomous racing, implemented in Python on ROS 2 Foxy. The controller starts from a centerline-based trajectory and learns from completed laps to improve subsequent racing performance.

![Python 3.8](https://img.shields.io/badge/Python-3.8-blue) ![ROS 2 Foxy](https://img.shields.io/badge/ROS%202-Foxy-22314e) ![OSQP](https://img.shields.io/badge/Optimization-OSQP-497e64) [![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

**Five evaluated circuits · 1,812 completed laps · 21.23% mean per-track lap-time reduction**

[Experimental results](#experimental-results) · [Architecture](#architecture) · [Installation](#installation) · [Run](#run) · [Configuration](#configuration)

[![F1TENTH simulation progress video](https://img.youtube.com/vi/PZtI_nIbe9g/maxresdefault.jpg)](https://www.youtube.com/watch?v=PZtI_nIbe9g)

*Original project simulation video, recorded during development.*

## Overview

The controller tracks a learned racing line in Frenet coordinates using a discrete kinematic bicycle model, affine time-varying prediction, and sparse quadratic programming. Completed laps provide data for online trust-region iterative line optimization and velocity-profile adaptation. A separate worker process computes learning updates without intentionally blocking the real-time ROS control callback. This is a tracking MPC with lap-based learning, not a terminal convex safe-set LMPC implementation.

The production code includes periodic track geometry, segment projection, candidate repair, velocity carry-over and rollback, stagnation probes, an optional line-freezing policy, Gym actuation compensation and telemetry. The lateral corridor has soft constraints; these and the permissive geometric lap-validity test do **not** constitute a collision-free guarantee. Designed for simulation; the optional 8 m/s diagnostic remains disabled by default.

The supplied reference racelines are used for offline evaluation rather than as the target trajectories of the online learning controller.

## Experimental results

Five selected simulation runs demonstrate lap-to-lap improvement across different circuit geometries. An additional Silverstone baseline is included in the detailed evaluation. All figures below are derived from recorded experimental CSVs and terminal logs.

| Circuit | Initial lap (s) | Best valid lap (s) | Reduction | Reference (s)* | Gap* | Valid / total laps |
|---|---:|---:|---:|---:|---:|---:|
| [Austin](results/experimental_evaluation/Austin/README.md) | 79.400 | 64.322 | 18.99% | 59.024 | 8.98% | 175/214 |
| [Brands Hatch](results/experimental_evaluation/BrandsHatch/README.md) | 58.400 | 47.184 | 19.21% | 45.632 | 3.40% | 166/175 |
| [São Paulo](results/experimental_evaluation/SaoPaulo/README.md) | 62.500 | 47.770 | **23.57%** | 47.441 | **0.70%** | 281/371 |
| [Silverstone](results/experimental_evaluation/Silverstone/README.md) | 79.300 | 62.093 | 21.70% | 60.643 | 2.39% | 595/807 |
| [Zandvoort](results/experimental_evaluation/Zandvoort/README.md) | 69.100 | 53.419 | 22.69% | 51.746 | 3.23% | 215/245 |

\* Reference times are calculated from the supplied reference trajectories and their speed profiles, not measured simulator lap times or proven optimality bounds. Gap is relative to that calculated time. Reduction is relative to the first recorded lap of each run.

### Learning performance

![Best lap-time reduction over completed laps](results/experimental_evaluation/comparison_learning.png)

![Learning comparison over the first 175 completed laps](results/experimental_evaluation/comparison_first_175.png)

- **21.23%** arithmetic mean of the five per-track lap-time reductions.
- **1,432 / 1,812** valid laps (79.03%) under the controller's geometric validity criterion.
- **4 / 5** circuits within 3.5% of the calculated reference lap time.
- **690** recorded velocity-profile updates and **242** evaluated sector trials, of which 54 were retained and 188 reverted.
- On all five circuits, the best recorded lap occurred after the line-freezing event.

### Racing lines and velocity profiles

São Paulo is the closest case to the calculated reference benchmark (0.330 s gap). The learned line is reconstructed from the recorded Frenet offsets; the reference comes from the supplied reference CSV. The figures show reconstructed track boundaries rather than occupancy-map images.

![São Paulo learned and reference racing lines](results/experimental_evaluation/SaoPaulo/01_racing_lines.png)

![São Paulo initial, learned, reference and executed speed profiles](results/experimental_evaluation/SaoPaulo/03_speed_profiles.png)

### Detailed evaluation and reproducibility

[**Explore the full experimental evaluation →**](results/experimental_evaluation/README.md)

The evaluation folder includes circuit-specific reports, racing-line geometry and curvature, speed profiles, learning curves, tracking errors, reconstructed off-track locations, processed CSVs and an analysis script. Figures are available in PNG and SVG formats.

- [Five-track numerical summary](results/experimental_evaluation/summary_five_tracks.csv)
- [All six runs, including the Silverstone baseline](results/experimental_evaluation/summary_all_runs.csv)
- [Methodology and limitations](results/experimental_evaluation/METHODOLOGY.md)
- [Uploaded YAML comparison](results/experimental_evaluation/uploaded_yaml_comparison.csv)
- [Source dataset manifest](results/experimental_evaluation/source_manifest.csv)
- [Analysis script](results/experimental_evaluation/analyze.py) and [analysis dependencies](results/experimental_evaluation/requirements-analysis.txt)

The raw input archive is retained separately by the author. See the evaluation README for reproduction instructions and the availability of the raw data.

### Interpretation and limitations

These are selected historical runs with track-specific tuning and unequal evaluation horizons, not repeated controlled trials or evidence of untuned generalization. The exact active parameters and code revision of every historical run have not been independently recovered; the uploaded YAML snapshots should not be treated as verified runtime configurations. Historical best laps may use temporary profiles that are later reverted (notably Brands Hatch and Silverstone). Invalid laps, solver failures and localized curvature/tracking limitations remain. The published results are simulation measurements and do not establish real-world safety or global optimality.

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

There is **one ROS node**, not one node per module. Small mixins separate existing methods while retaining shared state, ordering, public class and ROS entry point. The line and velocity managers remain independent classes and the worker remains a static, picklable function on a module-level class. Learning updates are computed online from the completed laps.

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
├── config/                      # Default and track-specific YAML parameters
├── launch/                      # Controller-only launch files
├── test/                        # Geometry, learning, solver and metadata tests
├── experiments/standalone/      # Original development scripts, not runtime imports
├── results/
│   └── experimental_evaluation/ # Reports, figures, CSVs and analysis script
├── docs/                        # Architecture, migration and verification
├── resource/mpc_controller      # Ament resource marker
├── package.xml
├── setup.py
├── setup.cfg
├── requirements.txt
├── LICENSE
└── README.md
```

## Requirements

- Existing Ubuntu 20.04 / ROS 2 Foxy (Python 3.8) simulation environment, or a separately validated compatible ROS 2 setup.
- [F1TENTH Gym ROS simulator](https://github.com/f1tenth/f1tenth_gym_ros) and its dependencies.
- NumPy, SciPy, pandas and OSQP installed in the same Python environment as ROS 2.
- A centerline CSV with geometry and, preferably, left/right widths. Runtime maps and simulator modifications are not bundled with the controller.

The simulator is a separate repository. For reproducibility, record the exact simulator version, physics parameters, map CSV, controller revision and Python dependency versions used for your experiment. The historical archives do not establish all of these versions. ROS 2 Foxy is an end-of-life distribution; the project targets the existing environment, not an untested ROS upgrade.

## Installation

For a **new** workspace, install the simulator according to its own instructions and clone both repositories into `src/`:

```bash
mkdir -p ~/sim_ws/src
cd ~/sim_ws/src
git clone https://github.com/f1tenth/f1tenth_gym_ros.git
git clone https://github.com/GeorgiosStasinos/f1tenth-mpc-controller.git mpc_controller
```

For an **existing** workspace, follow [the migration guide](docs/migration.md) if migrating from the original monolithic controller. Do not clone on top of an existing package.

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

The controller defaults to `~/sim_ws/src/f1tenth_gym_ros/maps/Budapest_centerline.csv`. If the simulator uses another map, specify its matching centerline. Use a new log directory per run to avoid overwriting previous telemetry:

```bash
ros2 run mpc_controller mpc_controller --ros-args -p track_csv:="$HOME/sim_ws/src/f1tenth_gym_ros/maps/Budapest_centerline.csv" -p log_dir:="$HOME/mpc_runs/$(date +%Y%m%d_%H%M%S)" -r odom:=/ego_racecar/odom -r drive:=/drive
```

Equivalent generic controller-only launch (does not start the simulator):

```bash
ros2 launch mpc_controller mpc.launch.py track_csv:="$HOME/sim_ws/src/f1tenth_gym_ros/maps/Budapest_centerline.csv" log_dir:="$HOME/mpc_runs/$(date +%Y%m%d_%H%M%S)"
```

### Track-specific launches

Select the matching track in the simulator configuration before launching the controller. Use only one controller at a time.

| Circuit | Controller launch command |
|---|---|
| Austin | `ros2 launch mpc_controller austin.launch.py` |
| Brands Hatch | `ros2 launch mpc_controller brands_hatch.launch.py` |
| São Paulo | `ros2 launch mpc_controller sao_paulo.launch.py` |
| Silverstone | `ros2 launch mpc_controller silverstone.launch.py` |
| Zandvoort | `ros2 launch mpc_controller zandvoort.launch.py` |
| Budapest | `ros2 launch mpc_controller budapest.launch.py` |
| Spielberg | `ros2 launch mpc_controller spielberg.launch.py` |
| Yas Marina | `ros2 launch mpc_controller yas_marina.launch.py` |

The last three circuits have launch support but are not part of the five-track results reported above. Track-specific launch files select the matching YAML and centerline CSV and provide a separate timestamped log directory under `~/mpc_runs/` by default. Check that the corresponding maps are present in your simulator installation.

## Configuration

The generic launch loads `config/default.yaml` and overrides its track and log paths through launch arguments. Direct `ros2 run` uses the Python defaults; to load a custom YAML explicitly add `--params-file /absolute/path/config.yaml` after `--ros-args`. Track-specific launches load their corresponding YAML files in `config/`.

The baseline defaults include `dt=0.1` s (10 Hz), `N=10`, `seed_laps=0`, `vx_bounds=[0.8,8.0]`, `ey_margin=0.0` and the disabled simulation diagnostic. Track-specific tuning can differ, including prediction horizon, tracking weights, slack penalty and learning parameters. Some advanced learning constants are defined directly in the managers. The current configurations are not necessarily identical to those used in every historical experiment.

For a custom track-specific experiment, for example:

```bash
ros2 launch mpc_controller austin.launch.py config:="$HOME/sim_ws/src/mpc_controller/config/austin.yaml"
```

Record the actual parameters of a running controller in a separate terminal:

```bash
ros2 param dump /mpc_controller
```

Keep the code revision, simulator configuration, map and parameter snapshot with each run. Do not change tuning during a controlled comparison.

## ROS interface

| Direction | Default topic (after standard remaps) | Purpose |
|---|---|---|
| Subscribe | `/ego_racecar/odom` | Vehicle odometry |
| Publish | `/drive` | Ackermann drive command |
| Publish | `/mpc/pred_path` | Predicted horizon |
| Publish | `/mpc/pred_marker` | RViz marker |
| Publish | `/mpc/best_line` | Best learned line |
| Publish | `/mpc/candidate_line` | Candidate line |

## Telemetry and tests

New runs write `lap_summary.csv`, `lap_diagnostics.csv`, `lap_telemetry_*.csv`, `best_line_after_lap_*.csv`, `candidate_line_lap_*.csv`, and `speed_profile_after_lap_*.csv` when their corresponding code paths execute. The published processed results are in [results/experimental_evaluation/](results/experimental_evaluation/README.md).

```bash
cd ~/sim_ws/src/mpc_controller
python3 -m pytest -q test
```

A geometry test can run without ROS or OSQP. The real solver and worker tests require OSQP, and the node integration test requires a sourced ROS environment. See [verification](docs/verification.md) for the original modularization checks and their limitations. The historical closed-loop simulation runs reported here do not replace validation of a specific current checkout or physical vehicle.

## References and attribution

- [F1TENTH Gym ROS](https://github.com/f1tenth/f1tenth_gym_ros) — simulator integration.
- [F1TENTH racetracks](https://github.com/f1tenth/f1tenth_racetracks) — track dataset reference.
- [OSQP](https://osqp.org/) — quadratic programming solver.
- Author: Georgios Stasinos — Electrical Engineering / F1TENTH autonomous racing research.

## License

The author's controller code is distributed under the [MIT License](LICENSE). Third-party code, maps, reference racelines and derived datasets remain subject to their applicable original licenses and attribution requirements. The repository license does not grant additional rights over third-party materials.
