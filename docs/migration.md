# Migration from the working monolithic package

Stop the simulator/controller before rebuilding. Keep the original package intact outside the ROS workspace (two packages with the same name inside `src/` cause discovery problems). The archive contains one top-level `mpc_controller/` directory and excludes `.git`.

Assuming the downloaded ZIP is `~/f1tenth_mpc_modular.zip` in Ubuntu:

```bash
cd ~/sim_ws/src
unzip -t "$HOME/f1tenth_mpc_modular.zip"
backup="$HOME/mpc_controller_backup_$(date +%Y%m%d_%H%M%S)"
mv mpc_controller "$backup"
unzip "$HOME/f1tenth_mpc_modular.zip"
# Restore local Git history if the original directory was a normal Git clone.
if [ -d "$backup/.git" ]; then cp -a "$backup/.git" mpc_controller/.git; fi
```

Do not put the backup in `src/`. The original logs, old scripts and Git metadata remain in the backup. If the old package used a special Git worktree with a `.git` file rather than a directory, keep that backup and migrate Git separately. No Git push is performed by this archive.

```bash
source /opt/ros/foxy/setup.bash
cd ~/sim_ws
colcon build --symlink-install --packages-select mpc_controller
source install/setup.bash
ros2 pkg prefix mpc_controller
```

If switching from a previous non-symlink install causes stale files or a build conflict, stop the controller and remove only `~/sim_ws/build/mpc_controller` and `~/sim_ws/install/mpc_controller` **after confirming the existing install is isolated** (not a merged install); rebuild. Do not remove the simulator or the source backup.

Run the same simulator map and same controller parameters as before. Compare lap times, stored/accepted flags, candidate evolution, velocity profile and diagnostic logs over multiple laps before changing any tuning. Use distinct log directories for the two runs.

To roll back, move the new package outside `src/`, move the original backup into `~/sim_ws/src/mpc_controller`, rebuild and source the workspace. The backup location is printed by `echo "$backup"` in the shell where migration was performed.
