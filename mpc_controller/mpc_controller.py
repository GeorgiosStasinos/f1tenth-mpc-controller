"""ROS 2 entry point and real-time control orchestration."""

import time
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor
import csv
import math
import os
from typing import List
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker
from .math_utils import sat
from .math_utils import wrap_pi
from .frenet import FrenetProjector
from .racing_line import RacingLineManager
from .speed_profile import VelocityProfileManager
from .configuration import ConfigurationMixin
from .track_loader import TrackLoaderMixin
from .mpc import MPCMixin
from .solver import SolverMixin
from .actuation import ActuationMixin
from .lap_manager import LapManagerMixin
from .learning import LearningMixin
from .simulation_trial import SimulationTrialMixin
from .seeding import SeedingMixin
from .visualization import VisualizationMixin
from .track import Track
from .math_utils import circ_moving_average


class IterativeRacingLineMPC(
    ConfigurationMixin,
    TrackLoaderMixin,
    MPCMixin,
    SolverMixin,
    ActuationMixin,
    LapManagerMixin,
    LearningMixin,
    SimulationTrialMixin,
    SeedingMixin,
    VisualizationMixin,
    Node,
):
    """Single ROS node coordinating the online controller components."""

    def __init__(self):
        super().__init__('mpc_controller')
        qos = QoSProfile(depth=10)

        self._declare_parameters()
        self._read_parameters()

        track_csv = str(self.get_parameter('track_csv').value)
        self.track = self._load_track(track_csv)
        self.frenet = FrenetProjector(self.track)

        self.theoretical_lap_time = self._calculate_theoretical_lap_time()
        self.get_logger().info(
            f"Periodic seam check: "
            f"theta_first={self.track.theta[0]:.6f} rad | "
            f"theta_last={self.track.theta[-1]:.6f} rad | "
            f"dtheta_seam={wrap_pi(self.track.theta[0] - self.track.theta[-1]):.6f} rad | "
            f"kappa_first={self.track.kappa[0]:.6f} | "
            f"kappa_last={self.track.kappa[-1]:.6f}"
        )
        self.get_logger().info(f"Track loaded: L={self.track.L:.2f} m | kappa[min,max]=({float(np.min(self.track.kappa)):.3f}, {float(np.max(self.track.kappa)):.3f})")
        self.get_logger().info(f"Theoretical fastest centerline lap: {self.theoretical_lap_time:.3f} seconds")
        if self.track.w_left is not None and self.track.w_right is not None:
            w_min = float(np.nanmin([np.nanmin(self.track.w_left), np.nanmin(self.track.w_right)]))
            bound = max(0.2, w_min - self.ey_margin)
            self.ey_abs_max = min(self.ey_abs_max, bound)
            self.get_logger().info(f"Track widths detected -> global |e_y| <= {self.ey_abs_max:.2f} m")

        # Initialize Managers
        self.line_mgr = RacingLineManager(
            track=self.track,
            frenet=self.frenet,
            ey_margin=self.ey_margin,
            log_dir=self.log_dir,
            seed_laps=self.seed_laps,
            exploration_amp=self.exploration_amp,
            accept_margin_sec=self.accept_margin_sec,
            line_blend=self.line_blend,
            smooth_window=self.line_smooth_window,
            vehicle_width=self.vehicle_width,
            vehicle_length=self.vehicle_length,
            mincurv_enable=self.mincurv_enable,
            wheelbase=self.L_wb,
            max_steer_rad=max(abs(self.delta_min), abs(self.delta_max)),
        )

        self.vel_mgr = VelocityProfileManager(
            track=self.track, line_mgr=self.line_mgr, log_dir=self.log_dir, vx_min=self.vx_min, vx_max=self.vx_max,
            a_lat_ref_max=self.a_lat_ref_max, curv_speed_floor=self.curv_speed_floor, speed_ref_scale=self.speed_ref_scale,
            enable=self.velocity_learning_enable, blend=self.velocity_blend, smooth_window=self.velocity_smooth_window,
            accept_margin_sec=self.velocity_accept_margin_sec, data_margin=self.velocity_data_margin, max_speed_step=self.velocity_max_step,
        )

        self.velocity_candidate_backup = None
        self.learning_executor = ProcessPoolExecutor(
            max_workers=1,
            mp_context=mp.get_context("spawn")
        )

        self.learning_future = None
        self.learning_job = None
        self.last_control_clock = None
        self.last_publish_clock = None
        # Internal State
        self.x_meas = np.zeros(6)
        self.have_pose = False
        self.speed_cmd = 0.0
        self.u_prev = np.zeros(2)
        self.prev_s = None
        self.last_crossing_fraction = None
        self.wrap_thresh = max(0.5, self.lap_wrap_frac * self.track.L)
        self.prev_osqp_x = None
        self.prev_osqp_y = None

        self.laps: List[dict] = []
        self.curr_traj_x: List[np.ndarray] = []
        self.curr_traj_u: List[np.ndarray] = []
        # Preserve the reference as it existed at EVERY sample. Critical
        # for diagnosing asynchronous reference swaps during an A/B lap.
        self.curr_traj_ref_vx: List[float] = []
        self.curr_traj_ref_ey: List[float] = []
        self.curr_traj_ref_version: List[int] = []
        self.reference_version = 0

        self.qp_fail_in_lap = 0
        self.near_wall_in_lap = 0  
        self.out_of_track_in_lap = 0
        self.current_lap_idx = 0

        # Simulator-only 8 m/s diagnostic. Armed at a FULL LAP boundary once
        # the line is frozen and asynchronous learning has finished. It never
        # changes the learned speed profile, best lap or training set.
        self._sim8_requested = bool(self.get_parameter('sim_only_one_lap_8ms_trial').value)
        self._sim8_lap_idx = None
        self._sim8_completed = False
        self._sim8_abort_reason = None

        self.summary_csv = os.path.join(self.log_dir, 'lap_summary.csv')
        with open(self.summary_csv, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['lap_idx', 'lap_time_sec', 'stored_in_memory', 'accepted_new_best', 'velocity_profile_updated', 'best_lap_time_sec', 'fail_ratio', 'near_wall_ratio', 'out_of_track_ratio'])

        self.diag_csv = os.path.join(
            self.log_dir,
            'lap_diagnostics.csv'
        )

        with open(self.diag_csv, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow([
                'lap_idx',
                'ey_rms',
                'ey_max',
                'epsi_rms',
                'epsi_max',
                'vx_error_rms',
                'vx_error_max',
                'min_wall_clearance',
                'max_abs_steering',
                'max_steering_rate',
                'max_abs_acceleration',
                'max_acceleration_rate',
                'max_lateral_accel',
                'max_qp_slack',
                'max_pred_ey_error',
                'max_pred_epsi_error',
                'min_body_clearance_diagnostic',
                'max_abs_beta_deg_diagnostic',
                'max_positive_speed_error',
                'reference_changed_midlap',
                'max_control_callback_gap_sec',
                'max_drive_publish_gap_sec',
            ])

        self._reset_lap_diagnostics()

        # ROS Setup
        topic_cmd = f'{self.ns}/drive' if self.ns else 'drive'
        topic_odom = f'{self.ns}/odom' if self.ns else 'odom'

        self.pub_cmd = self.create_publisher(AckermannDriveStamped, topic_cmd, qos)
        self.sub_odom = self.create_subscription(Odometry, topic_odom, self.odom_cb, qos)
        self.pub_path = self.create_publisher(Path, f'{self.viz_ns}/pred_path', qos)
        self.pub_mark = self.create_publisher(Marker, f'{self.viz_ns}/pred_marker', qos)
        self.pub_best_line = self.create_publisher(Path, f'{self.viz_ns}/best_line', qos)
        self.pub_cand_line = self.create_publisher(Path, f'{self.viz_ns}/candidate_line', qos)

        self.add_on_set_parameters_callback(self._on_param_change)
        self.timer = self.create_timer(self.dt, self.control_loop)

        self.get_logger().info("Iterative Racing-Line MPC node initialized.")


    def _calculate_theoretical_lap_time(self) -> float:
        """Estimate the centerline lap time from the same curvature-speed rule used for safe references."""
        if len(self.track.s) < 2:
            return float('inf')

        total_time = 0.0
        s_vals = self.track.s
        for i in range(len(s_vals)):
            s0 = float(s_vals[i])
            if i + 1 < len(s_vals):
                ds = float(s_vals[i + 1] - s_vals[i])
            else:
                ds = float(self.track.L - s_vals[-1] + s_vals[0])
            if ds <= 0.0:
                continue

            kappa = abs(float(self.track.kappa_at(s0)))
            kappa = max(kappa, self.curv_speed_floor)
            v = self.speed_ref_scale * math.sqrt(max(0.1, self.a_lat_ref_max / kappa))
            v = sat(v, self.vx_min, self.vx_max)
            total_time += ds / max(v, 1e-3)

        return float(total_time)


    def odom_cb(self, msg: Odometry):
        px = float(msg.pose.pose.position.x)
        py = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        s_cur, e_y, e_psi = self.frenet.project(px, py, yaw)

        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        wz = float(msg.twist.twist.angular.z)

        self.x_meas = np.array([vx, vy, wz, e_psi, s_cur, e_y], dtype=float)
        self.have_pose = True


    def control_loop(self):
        if not self.have_pose:
            return

        now = time.perf_counter()

        if self.last_control_clock is not None:
            gap = now - self.last_control_clock

            if gap > max(0.2, 2.0 * self.dt):
                self.get_logger().warn(
                    f"[TIMING] Control gap {gap:.3f}s"
                )

        if self.last_control_clock is not None:
            self.diag_max_control_gap = max(self.diag_max_control_gap,
                                            now - self.last_control_clock)
        self.last_control_clock = now

        # Non-blocking check for finished learning work.
        self._collect_learning_result()

        x0 = self.x_meas.copy()
        self.finalize_lap_if_needed(x0)
        self._sim8_watchdog(x0)

        if self.do_seed and self.current_lap_idx < self.seed_laps:
            s_now = float(x0[4])
            ey_ref_now = self.seed_line_offset(self.current_lap_idx, s_now)
            seed_v = self.current_seed_speed()

            kappa = self.track.kappa_at(s_now)
            delta_ff = self.ff_gain * math.atan(self.L_wb * kappa)

            ey_err = x0[5] - ey_ref_now
            delta = (delta_ff - self.ky_seed * ey_err - self.kpsi_seed * x0[3]) * self.steer_sign
            delta = sat(delta, self.delta_min, self.delta_max)

            a = (seed_v - self.speed_cmd) / self.dt
            a = sat(a, self.a_min, self.a_max)

            self.apply_control(x0[0], delta, a)
            self.append_traj(x0, np.array([delta, a], dtype=float))

            xbar = np.tile(x0, (self.N + 1, 1))
            s_preview = s_now
            for k in range(self.N + 1):
                if k > 0:
                    s_preview = s_preview + max(seed_v, self.vx_min) * self.dt
                xbar[k, 4] = s_preview
                xbar[k, 5] = self.seed_line_offset(self.current_lap_idx, s_preview)
                xbar[k, 3] = 0.0
                xbar[k, 0] = seed_v

            self.publish_preview(xbar)
            self.prev_s = float(x0[4])
            return

        xref, uref = self.build_reference_horizon(x0)

        xbar, ubar = self._rollout_nominal(x0, uref)

        A_list, B_list, C_list = self.atv_matrices(xbar, ubar)

        if len(A_list) != self.N or len(B_list) != self.N or len(C_list) != self.N:
            self.get_logger().error("ATV length mismatch.")
            return

        P, q, Aqp, lvec, uvec = self.osqp_mats(A_list, B_list, C_list, x0, xref, uref)
        sol = self.solve_qp(P, q, Aqp, lvec, uvec)

        if sol is None:
            ey_ref0 = float(xref[0, 5])
            delta_ff0 = float(uref[0, 0])
            delta = sat(delta_ff0 - 0.9 * (x0[5] - ey_ref0) - 0.8 * x0[3], self.delta_min, self.delta_max)      
            vx_target = float(self.vel_mgr.speed_at(float(x0[4])))
            a_raw = (vx_target - float(x0[0])) / max(self.dt, 1e-3)

            if self.a_rate_max > 0.0:
                da = self.a_rate_max * self.dt
                a_lo = max(self.a_min, self.u_prev[1] - da)
                a_hi = min(self.a_max, self.u_prev[1] + da)
                a = sat(a_raw, a_lo, a_hi)
            else:
                a = sat(a_raw, self.a_min, self.a_max)
            use_x_seq = xref
        else:
            n_x = 6
            Xn = (self.N + 1) * n_x
            Un = self.N * 2

            Xopt = sol[:Xn].reshape(self.N + 1,n_x)
            Uopt = sol[Xn:Xn + Un].reshape(self.N,2)

            pred_ey_error = np.abs(Xopt[1:, 5] - xref[1:, 5])

            pred_epsi_error = np.array([abs(wrap_pi(float( Xopt[k, 3]- xref[k, 3])))for k in range(1, self.N + 1)])


            pred_s_error = np.abs(Xopt[1:, 4] - xref[1:, 4])
            self.diag_max_pred_s_error = max(
                self.diag_max_pred_s_error,
                float(np.max(pred_s_error))
            )

            # True geometric distance between RED prediction and YELLOW reference
            xy_errors = []

            for k in range(1, self.N + 1):
                x_pred, y_pred = self.frenet.frenet_to_global(
                    float(Xopt[k, 4]),
                    float(Xopt[k, 5])
                )

                x_ref_g, y_ref_g = self.frenet.frenet_to_global(
                    float(xref[k, 4]),
                    float(xref[k, 5])
                )

                xy_errors.append(math.hypot(x_pred - x_ref_g, y_pred - y_ref_g))

            if xy_errors:
                self.diag_max_pred_xy_error = max(self.diag_max_pred_xy_error,max(xy_errors))

            # How far optimal steering moves away from feedforward/reference steering
            delta_ref_error = np.abs(Uopt[:, 0] - uref[:, 0])
            self.diag_max_delta_ref_error = max(self.diag_max_delta_ref_error,float(np.max(delta_ref_error)))
            self.diag_max_pred_ey_error = max(self.diag_max_pred_ey_error,float(np.max(pred_ey_error)))
            self.diag_max_pred_epsi_error = max(self.diag_max_pred_epsi_error,float(np.max(pred_epsi_error)))

            slack = sol[Xn + Un:]

            if len(slack) > 0:
                self.diag_max_qp_slack = max(self.diag_max_qp_slack,float(np.max(slack)))

            delta = float(sat(Uopt[0, 0],self.delta_min,self.delta_max))
            a = float(sat(Uopt[0, 1],self.a_min,self.a_max))

            use_x_seq = Xopt

        # Longitudinal-only intervention when the requested braking would
        # otherwise begin later than the a_rate-limited car can accomplish.
        a = self._braking_guard(float(x0[0]), float(x0[4]), a)
        self.apply_control(x0[0], delta, a)
        self.append_traj(x0, np.array([delta, a], dtype=float))
        self.publish_preview(use_x_seq)

        self.prev_s = float(x0[4])


def main(args=None):
    rclpy.init(args=args)
    node = IterativeRacingLineMPC()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            stop = AckermannDriveStamped()
            stop.drive.steering_angle = 0.0
            stop.drive.speed = 0.0
            node.pub_cmd.publish(stop)
        except Exception:
            pass
        # ROS 2 installations on Python 3.8 do not support
        # ProcessPoolExecutor.shutdown(cancel_futures=...).
        try:
            node.learning_executor.shutdown(wait=False, cancel_futures=True)
        except TypeError:
            node.learning_executor.shutdown(wait=False)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
