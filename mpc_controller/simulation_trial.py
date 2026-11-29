"""Explicit opt-in simulator-only diagnostic trial."""

import csv
import math
import os
import numpy as np


class SimulationTrialMixin:
    """Explicit opt-in simulator-only diagnostic trial."""

    def _sim8_maybe_start_at_boundary(self):
        """Do not start mid-lap or while worker may replace vel_mgr."""
        if (not self._sim8_requested or self._sim8_completed or
                self._sim8_lap_idx is not None or
                not self.line_mgr.line_frozen or
                self.learning_future is not None or
                self.current_lap_idx < self.seed_laps):
            return False
        self._sim8_lap_idx = int(self.current_lap_idx)
        self._sim8_abort_reason = None
        self.vel_mgr.sim_one_lap_8ms_active = True
        self.get_logger().warn(
            f'[SIM-8-START] lap={self.current_lap_idx} target={self.vx_max:.2f}m/s '
            'ALL TRACK; simulator only; learning isolated; auto-revert at finish')
        return True


    def _sim8_abort(self, reason: str):
        """Restore normal reference immediately; retain lap tag for exclusion."""
        if self._sim8_lap_idx is None or self._sim8_completed:
            return
        if self._sim8_abort_reason is None:
            self._sim8_abort_reason = str(reason)
        self.vel_mgr.sim_one_lap_8ms_active = False
        self.get_logger().warn(f'[SIM-8-ABORT] {self._sim8_abort_reason}; '
                               'normal reference restored, diagnostic lap excluded')
        # A crash may prevent another start/finish crossing. Save the PARTIAL
        # measured-speed record immediately, not only at the next lap wrap.
        partial_X = (np.vstack(self.curr_traj_x) if self.curr_traj_x
                     else np.empty((0, 6), dtype=float))
        elapsed = len(self.curr_traj_u) * self.dt
        out_ratio = self.out_of_track_in_lap / max(1, len(self.curr_traj_u))
        self._sim8_finish(self.current_lap_idx, elapsed, partial_X, out_ratio)


    def _sim8_watchdog(self, x0: np.ndarray):
        if (self._sim8_lap_idx != self.current_lap_idx or
                not self.vel_mgr.sim_one_lap_8ms_active):
            return
        if self.actual_out_of_track(x0):
            self._sim8_abort('out-of-track')
        elif len(self.curr_traj_u) >= int(math.ceil(75.0 / max(self.dt, 1e-3))):
            self._sim8_abort('75s simulation-time watchdog')
        elif not np.all(np.isfinite(x0)):
            self._sim8_abort('non-finite vehicle state')


    def _sim8_finish(self, lap_idx: int, lap_time: float,
                     X: np.ndarray, out_ratio: float, extra_reason: str = ''):
        """Finish exactly once; never train, accept or overwrite saved best."""
        if self._sim8_lap_idx != lap_idx or self._sim8_completed:
            return False
        self.vel_mgr.sim_one_lap_8ms_active = False
        self._sim8_completed = True
        reason = self._sim8_abort_reason or extra_reason or (
            'completed' if out_ratio == 0.0 else 'out-of-track')
        real_vx = (np.asarray(X[:, 0], dtype=float)
                   if X is not None and len(X) else np.array([], dtype=float))
        finite = real_vx[np.isfinite(real_vx)]
        max_vx = float(np.max(finite)) if finite.size else float('nan')
        mean_vx = float(np.mean(finite)) if finite.size else float('nan')
        pct_near_eight = (100.0 * float(np.mean(finite >= 7.9))
                          if finite.size else float('nan'))
        summary_file = os.path.join(self.log_dir, 'SIM_ONE_LAP_8MS_RESULTS.csv')
        with open(summary_file, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['lap_idx', 'lap_time_sec', 'result',
                         'max_actual_vx_mps', 'mean_actual_vx_mps',
                         'pct_samples_at_least_7p9mps', 'out_of_track_ratio',
                         'best_lap_preserved_sec'])
            wr.writerow([lap_idx, lap_time, reason, max_vx, mean_vx,
                         pct_near_eight, out_ratio,
                         self.line_mgr.best_lap_time])
        telemetry_file = os.path.join(self.log_dir, 'SIM_ONE_LAP_8MS_TELEMETRY.csv')
        with open(telemetry_file, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['sample', 's_m', 'actual_vx_mps', 'actual_ey_m',
                         'actual_wz_radps', 'actual_ay_mps2'])
            if X is not None:
                for i, row in enumerate(X):
                    wr.writerow([i, float(row[4]), float(row[0]), float(row[5]),
                                 float(row[2]), float(row[0]*row[2])])
        self._sim8_requested = False
        self.get_logger().warn(
            f'[SIM-8-END] lap={lap_idx} result={reason} time={lap_time:.3f}s '
            f'max_actual_vx={max_vx:.3f}m/s near_8={pct_near_eight:.1f}% '
            'NORMAL PROFILE RESTORED, no learning/record update')
        return True
