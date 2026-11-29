# Architecture and responsibility boundaries

The modular release is a behavior-preserving extraction of the uploaded integrated controller. A single ROS node inherits stateless method-only mixins; all runtime state is still owned by that node. This is intentionally less invasive than rewriting the controller around newly designed component interfaces. There are no new ROS topics, timers, processes or online-learning phases.

- `configuration.py` contains the original parameter declarations, parameter reads, Q/R weight refresh and live parameter callback. The YAML reproduces the literal defaults; it does not promote every hard-coded internal learning constant into a ROS parameter.
- `track.py`, `track_loader.py`, `frenet.py` and `math_utils.py` define geometry and coordinate operations.
- `mpc.py` creates the reference, reachable nominal rollout, affine matrices and QP. `solver.py` preserves the original OSQP setup and warm start; `actuation.py` preserves the simulator speed-command compensation and braking guard.
- `racing_line.py` and `speed_profile.py` contain the full production manager classes. They are not replaced by the historical standalone experiments.
- `lap_manager.py` gathers telemetry and detects completed laps; `learning.py` owns the static worker and asynchronous reference handover. The worker receives deep copies of both managers and preserves their shared line-manager identity through serialization. `simulation_trial.py` and `seeding.py` retain the original optional control modes.
- `visualization.py` publishes existing ROS paths/markers. The central node retains initialization order, odometry, the control callback and shutdown.

## Deliberately unchanged behavior / research limitations

- A busy learning worker can cause a completed lap to be skipped for training; a completed worker result can be applied mid-lap. Both behaviors existed in the source and are not revised in this release.
- Lap validity is based on the existing whole-footprint departure rule; partial overhang and solver failures do not independently reject a lap. This is not a contact/collision sensor or a safety certificate.
- Soft lateral constraints are not a guarantee of QP feasibility. Other constraints remain as implemented in the source.
- Runtime timestamps, simulator dynamics, map-specific feasibility, convergence and lap-time gains require testing with the author's simulator. No new speed cap, line tuning, terminal safe set, or learning algorithm has been introduced.
