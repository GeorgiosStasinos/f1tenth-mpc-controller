"""Lap detection, telemetry, diagnostics and acceptance."""

import copy
import time
import csv
import math
import os
import numpy as np
from .math_utils import sat
from .math_utils import wrap_pi


class LapManagerMixin:
    """Lap detection, telemetry, diagnostics and acceptance."""

    def actual_out_of_track(self, x: np.ndarray) -> bool:
        """
        The car is out only when its ENTIRE rectangular footprint
        lies beyond one of the track boundaries.
        """
        if self.track.w_left is None or self.track.w_right is None:
            return False

        s_val = float(x[4])
        epsi = float(x[3])
        ey = float(x[5])

        wl, wr = self.track.widths_at(s_val, margin=0.0)

        half_length = 0.5 * self.vehicle_length
        half_width = 0.5 * self.vehicle_width

        # Projection of the rectangular vehicle footprint
        # onto the local Frenet lateral direction.
        lateral_extent = (half_width * abs(math.cos(epsi))+ half_length * abs(math.sin(epsi)))

        # Entire vehicle beyond LEFT track boundary:
        # even the innermost side of the car is outside.
        fully_out_left = (ey - lateral_extent > wl + self.out_of_track_tol)

        # Entire vehicle beyond RIGHT track boundary:
        # even the innermost side of the car is outside.
        fully_out_right = (ey + lateral_extent < -wr - self.out_of_track_tol)

        return bool(fully_out_left or fully_out_right)


    def _reset_lap_diagnostics(self):
        self.diag_samples = 0

        self.diag_ey_sq = 0.0
        self.diag_ey_max = 0.0

        self.diag_epsi_sq = 0.0
        self.diag_epsi_max = 0.0

        self.diag_vx_sq = 0.0
        self.diag_vx_max = 0.0

        self.diag_min_wall_clearance = float('inf')

        self.diag_max_abs_delta = 0.0
        self.diag_max_delta_rate = 0.0

        self.diag_max_abs_a = 0.0
        self.diag_max_a_rate = 0.0

        self.diag_max_lat_accel = 0.0

        self.diag_max_qp_slack = 0.0
        self.diag_max_pred_ey_error = 0.0
        self.diag_max_pred_epsi_error = 0.0

        self.diag_max_pred_s_error = 0.0
        self.diag_max_pred_xy_error = 0.0
        self.diag_max_delta_ref_error = 0.0
        self.diag_min_body_clearance = float('inf')
        self.diag_max_beta_deg = 0.0
        self.diag_max_vx_overspeed = 0.0
        self.diag_line_or_speed_swapped = False
        self.diag_max_control_gap = 0.0
        self.diag_max_publish_gap = 0.0


    def append_traj(self, x: np.ndarray, u: np.ndarray):
        self.curr_traj_x.append(x.copy())
        self.curr_traj_u.append(u.copy())

        s_now = float(x[4])
        ey_ref = float(self.line_mgr.line_at(s_now))
        ey_err = float(x[5] - ey_ref)
        ds_diff = 0.2
        ey_fw = self.line_mgr.line_at(s_now + ds_diff)
        ey_bw = self.line_mgr.line_at(s_now - ds_diff)
        deyds = (ey_fw - ey_bw) / (2.0 * ds_diff)
        kappa_c = self.track.kappa_at(s_now)
        denom = max(0.1,1.0 - kappa_c * ey_ref)
        epsi_ref = math.atan2(deyds,denom)
        epsi_err = wrap_pi(float(x[3]) - epsi_ref)
        vx_ref = float(self.vel_mgr.speed_at(s_now))
        self.curr_traj_ref_vx.append(vx_ref)
        self.curr_traj_ref_ey.append(ey_ref)
        self.curr_traj_ref_version.append(int(self.reference_version))
        vx_err = float(x[0] - vx_ref)
        self.diag_max_vx_overspeed = max(self.diag_max_vx_overspeed,
                                         vx_err)

        kappa_line = abs(
            self.line_mgr.dynamic_kappa_at(s_now)
        )

        beta_deg = math.degrees(
            math.atan2(float(x[1]), max(abs(float(x[0])), 0.2))
        )
        self.diag_max_beta_deg = max(self.diag_max_beta_deg,
                                     abs(beta_deg))

        now = time.perf_counter()

        if (
            kappa_line > 0.12
            or vx_err > 0.4
            or abs(beta_deg) > 4.0
            or abs(ey_err) > 0.35
        ):
            if now - getattr(self, '_last_speed_debug', -1e9) >= 0.5:

                # self.get_logger().info(
                #     f"[CORNER] s={s_now:.1f} | "
                #     f"vx={x[0]:.2f} | "
                #     f"vref={vx_ref:.2f} | "
                #     f"error={vx_err:+.2f} | "
                #     f"a_cmd={u[1]:+.2f} | "
                #     f"kappa={kappa_line:.3f} | "
                #     f"beta={beta_deg:+.1f}deg | "
                #     f"ey_error={ey_err:+.2f}"
                # )

                self._last_speed_debug = now


        self.diag_samples += 1
        self.diag_ey_sq += ey_err ** 2
        self.diag_ey_max = max(self.diag_ey_max,abs(ey_err))
        self.diag_epsi_sq += epsi_err ** 2
        self.diag_epsi_max = max(self.diag_epsi_max,abs(epsi_err))
        self.diag_vx_sq += vx_err ** 2
        self.diag_vx_max = max(self.diag_vx_max,abs(vx_err))

        if (self.track.w_left is not None and self.track.w_right is not None):
            wl, wr = self.track.widths_at(s_now,margin=0.0)
            clearance_left = (wl - float(x[5]))
            clearance_right = (wr + float(x[5]))
            clearance = min(clearance_left,clearance_right)
            self.diag_min_wall_clearance = min(self.diag_min_wall_clearance,clearance)
            # Separate full-body clearance diagnostic. The map boundary/curb
            # convention MUST be verified before enforcing it for lap validity.
            lateral_extent = (0.5 * self.vehicle_width * abs(math.cos(float(x[3])))
                              + 0.5 * self.vehicle_length * abs(math.sin(float(x[3]))))
            self.diag_min_body_clearance = min(
                self.diag_min_body_clearance, clearance - lateral_extent
            )

        self.diag_max_abs_delta = max(self.diag_max_abs_delta,abs(float(u[0])))
        self.diag_max_abs_a = max(self.diag_max_abs_a,abs(float(u[1])))

        if len(self.curr_traj_u) >= 2:
            prev_u = self.curr_traj_u[-2]
            delta_rate = (abs(float(u[0] - prev_u[0]))/ self.dt)
            a_rate = (abs(float(u[1] - prev_u[1]))/ self.dt)
            self.diag_max_delta_rate = max(self.diag_max_delta_rate,delta_rate)
            self.diag_max_a_rate = max(self.diag_max_a_rate,a_rate)

        a_lat = abs(float(x[0]) * float(x[2]))

        self.diag_max_lat_accel = max(self.diag_max_lat_accel,a_lat)

        if abs(x[5]) > 0.8 * self.ey_abs_max:
            self.near_wall_in_lap += 1

        if self.actual_out_of_track(x):
            self.out_of_track_in_lap += 1


    def finalize_lap_if_needed(self, x0: np.ndarray):
        """Evaluates lap validity upon wrap-around and triggers learning managers if the data is safe."""
        if self.prev_s is None:
            self.prev_s = float(x0[4])
            return

        wrap_drop = (self.prev_s - x0[4]) > self.wrap_thresh

        kappa_here = self.track.kappa_at(x0[4])
        denom = max(1e-3, 1.0 - kappa_here * x0[5])
        fs = (x0[0] * math.cos(x0[3]) - x0[1] * math.sin(x0[3])) / denom
        wrap_window = (
            (self.prev_s > (self.track.L - self.wrap_window))
            and (x0[4] < self.wrap_window)
            and (fs > 0.05)
        )

        if not (wrap_drop or wrap_window):
            return

        s_prev = float(self.prev_s)
        s_now = float(x0[4])

        dist_before_crossing = self.track.L - s_prev
        dist_after_crossing = s_now

        total_wrap_distance = (
            dist_before_crossing + dist_after_crossing
        )

        if total_wrap_distance > 1e-9:
            crossing_fraction = sat(dist_before_crossing / total_wrap_distance,0.0,1.0,)
        else:
            crossing_fraction = 0.5

        steps = len(self.curr_traj_u)
        if steps < self.min_lap_steps:
            if self._sim8_lap_idx == self.current_lap_idx:
                partial_X = (np.vstack(self.curr_traj_x) if self.curr_traj_x
                             else np.empty((0, 6), dtype=float))
                self._sim8_finish(self.current_lap_idx, steps*self.dt,
                                  partial_X, 0.0, 'short-lap / reset')
            self.get_logger().warn(f"Discarding lap with only {steps} steps.")
            self.curr_traj_x = []
            self.curr_traj_u = []
            self.curr_traj_ref_vx = []
            self.curr_traj_ref_ey = []
            self.curr_traj_ref_version = []
            self.qp_fail_in_lap = 0
            self.near_wall_in_lap = 0
            self.out_of_track_in_lap = 0
            self._reset_lap_diagnostics()
            self.current_lap_idx += 1
            self._sim8_maybe_start_at_boundary()

            if self.do_seed and self.current_lap_idx < self.seed_laps:
                self.get_logger().info(f"Next seed lap {self.current_lap_idx}: {self.seed_lap_label(self.current_lap_idx)}")

            self.last_crossing_fraction = crossing_fraction
            return

        X = np.vstack(self.curr_traj_x) if self.curr_traj_x else np.empty((0, 6))
        U = np.vstack(self.curr_traj_u) if self.curr_traj_u else np.empty((0, 2))

        Ulen = U.shape[0]
        Xlen = X.shape[0]
        Tn = min(Ulen, max(0, Xlen - 1))
        U = U[:Tn, :]
        X = X[:Tn + 1, :]

        # Unlike saved speed_profile_after_lap_*.csv, this records the actual
        # vehicle velocity, actual commanded acceleration and the vref active
        # at each controller sample.  No reconstructed/predicted speed here.
        telemetry_path = os.path.join(
            self.log_dir, f'lap_telemetry_{self.current_lap_idx:03d}.csv')
        with open(telemetry_path, 'w', newline='') as ff:
            w = csv.writer(ff)
            w.writerow(['t_sec', 'vx', 'vy', 'wz', 'epsi', 's', 'ey',
                        'vx_ref_live', 'ey_ref_live', 'ref_version',
                        'steer_cmd', 'accel_cmd'])
            for kk in range(Tn):
                row = X[kk]
                w.writerow([kk * self.dt, *map(float, row[:6]),
                            self.curr_traj_ref_vx[kk]
                            if kk < len(self.curr_traj_ref_vx) else float('nan'),
                            self.curr_traj_ref_ey[kk]
                            if kk < len(self.curr_traj_ref_ey) else float('nan'),
                            self.curr_traj_ref_version[kk]
                            if kk < len(self.curr_traj_ref_version) else -1,
                            float(U[kk, 0]), float(U[kk, 1])])

        if self.last_crossing_fraction is not None:
            lap_time = (
                steps
                + crossing_fraction
                - self.last_crossing_fraction
            ) * self.dt
        else:
            # First recorded lap has no previous measured crossing
            # available for interpolation.
            lap_time = steps * self.dt

        # This crossing becomes the reference for the next lap.
        self.last_crossing_fraction = crossing_fraction
        fail_ratio = self.qp_fail_in_lap / max(1, Tn)
        near_wall_ratio = self.near_wall_in_lap / max(1, Tn)
        out_ratio = self.out_of_track_in_lap / max(1, Tn)

        stored_in_memory = False
        # Physical track departure is the only lap-validity rejection.
        # Solver failures remain in fail_ratio diagnostics, and the lap
        # timer/valid-lap comparison decides candidate acceptance.
        valid_lap = (out_ratio == 0.0)

        sim8_test_lap = (self._sim8_lap_idx == self.current_lap_idx)
        if sim8_test_lap:
            self._sim8_finish(self.current_lap_idx, lap_time, X, out_ratio)
            # Keep the ordinary CSV structure, but do not label the diagnostic
            # as an accepted lap or send it to the learning worker.
            with open(self.summary_csv, 'a', newline='') as f:
                csv.writer(f).writerow([
                    self.current_lap_idx, lap_time, 0, 0, 0,
                    self.line_mgr.best_lap_time if
                    np.isfinite(self.line_mgr.best_lap_time) else -1.0,
                    fail_ratio, near_wall_ratio, out_ratio,
                ])

        learning_slot_free = self.learning_future is None

        if sim8_test_lap:
            pass  # Isolated diagnostic: no memory, TR-ILC, or velocity learning.
        elif learning_slot_free:
            if valid_lap:
                J = np.array([Tn - t for t in range(Tn + 1)], dtype=float)
                self.laps.append({
                    'x': X, 'u': U, 'J': J, 'lap_time': lap_time,
                    'fail_ratio': fail_ratio, 'near_wall_ratio': near_wall_ratio,
                    'out_ratio': out_ratio,
                })
                stored_in_memory = True

            # Both VALID and INVALID completed laps must go through
            # finish_lap in the worker to update the candidate state.
            copied_line, copied_vel = copy.deepcopy((self.line_mgr,
                                                      self.vel_mgr))
            copied_backup = copy.deepcopy(self.velocity_candidate_backup)
            lap_idx = self.current_lap_idx
            self.learning_job = (lap_idx, lap_time, stored_in_memory,
                                 fail_ratio, near_wall_ratio, out_ratio)
            self.learning_future = self.learning_executor.submit(
                self._learn_completed_lap,
                copied_line, copied_vel, copied_backup,
                lap_idx, len(self.laps), self.seed_laps,
                lap_time, valid_lap, X
            )
        else:
            reason = 'previous worker still running'
            self.get_logger().warn(
                f'[ASYNC] Lap {self.current_lap_idx}: {reason}; '
                'skipping training, retaining active candidate.'
            )
            with open(self.summary_csv, 'a', newline='') as f:
                csv.writer(f).writerow([
                    self.current_lap_idx, lap_time, 0, 0, 0,
                    self.line_mgr.best_lap_time
                    if np.isfinite(self.line_mgr.best_lap_time) else -1.0,
                    fail_ratio, near_wall_ratio, out_ratio
                ])

        n_diag = max(1,self.diag_samples)
        ey_rms = math.sqrt(self.diag_ey_sq/ n_diag)
        epsi_rms = math.sqrt(self.diag_epsi_sq/ n_diag)
        vx_rms = math.sqrt(self.diag_vx_sq/ n_diag)

        if np.isfinite(self.diag_min_wall_clearance):
            wall_clearance = (self.diag_min_wall_clearance)
        else:
            wall_clearance = float('nan')


        with open(self.diag_csv,'a', newline='') as f:
            wr = csv.writer(f)
            wr.writerow([
                self.current_lap_idx,

                ey_rms,
                self.diag_ey_max,

                epsi_rms,
                self.diag_epsi_max,

                vx_rms,
                self.diag_vx_max,

                wall_clearance,

                self.diag_max_abs_delta,
                self.diag_max_delta_rate,

                self.diag_max_abs_a,
                self.diag_max_a_rate,

                self.diag_max_lat_accel,

                self.diag_max_qp_slack,

                self.diag_max_pred_ey_error,
                self.diag_max_pred_epsi_error,
                self.diag_min_body_clearance,
                self.diag_max_beta_deg,
                self.diag_max_vx_overspeed,
                int(self.diag_line_or_speed_swapped),
                self.diag_max_control_gap,
                self.diag_max_publish_gap,
            ])


        self.curr_traj_x = []
        self.curr_traj_u = []
        self.curr_traj_ref_vx = []
        self.curr_traj_ref_ey = []
        self.curr_traj_ref_version = []
        self.qp_fail_in_lap = 0
        self.near_wall_in_lap = 0
        self.out_of_track_in_lap = 0
        self._reset_lap_diagnostics()
        self.current_lap_idx += 1
        self._sim8_maybe_start_at_boundary()

        if self.do_seed and self.current_lap_idx < self.seed_laps:
            self.get_logger().info(f"Next seed lap {self.current_lap_idx}: {self.seed_lap_label(self.current_lap_idx)}")
