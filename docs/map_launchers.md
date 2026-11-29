# Map-specific controller launchers

All seven YAML files are exact copies of `config/default.yaml` at the time of this update. No Python controller algorithm, numeric parameter, generic launch file, or package metadata was changed. The map-specific launchers delegate to `mpc.launch.py`, which retains the existing ROS topic remappings.

Install the additive ZIP into `~/sim_ws/src/mpc_controller` (the directory with `setup.py`). Then rebuild and source from `~/sim_ws`:

```bash
colcon build --symlink-install --packages-select mpc_controller
source install/setup.bash
```

Start the simulator separately with the matching map. Run one of:

```bash
ros2 launch mpc_controller budapest.launch.py
ros2 launch mpc_controller brands_hatch.launch.py
ros2 launch mpc_controller sao_paulo.launch.py
ros2 launch mpc_controller spielberg.launch.py
ros2 launch mpc_controller zandvoort.launch.py
ros2 launch mpc_controller columbia_small.launch.py
ros2 launch mpc_controller columbia_small_smooth.launch.py
```

The CSV paths are based on filenames in the original project and earlier Columbia configuration. Actual map files are not included in the controller archives. Verify the files exist locally; map names are case-sensitive. Override `track_csv:=/path/to/centerline.csv` when needed. The smoothed Columbia variant is optional.

Each launcher has an independent `config/<map>.yaml`, so future tuning can be isolated. To force the same shared baseline after tuning a map, use `config:=$HOME/sim_ws/src/mpc_controller/config/default.yaml`. By default, logs are written to `~/mpc_runs/<map>/<timestamp>/` to avoid overwriting runs. The `log_dir` argument can override this.

Verification: Python 3.8 syntax, mocked launch argument forwarding, byte-for-byte YAML equality and ZIP integrity. Actual ROS 2 Foxy launch and simulation are not verified here.
