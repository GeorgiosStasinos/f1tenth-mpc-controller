"""ROS parameters and MPC tuning weights."""

import os
import numpy as np
from rcl_interfaces.msg import SetParametersResult
from rclpy.parameter import Parameter


class ConfigurationMixin:
    """ROS parameters and MPC tuning weights."""

    def _declare_parameters(self):
        # Base Parameters
        self.declare_parameter('track_csv', os.path.expanduser('~/sim_ws/src/f1tenth_gym_ros/maps/Budapest_centerline.csv'))
        self.declare_parameter('namespace', '')
        self.declare_parameter('dt', 0.1)
        self.declare_parameter('N', 10)  # Recommended: 2.0 s preview at dt=0.1

        # Vehicle Limits & Dynamics
        self.declare_parameter('vx_bounds', [0.8, 8.0])
        self.declare_parameter('vy_abs_max', 4.0)
        self.declare_parameter('wz_abs_max', 10.0) # 10  # Allow sharp turns physically
        self.declare_parameter('e_psi_abs_max', 1.5)
        self.declare_parameter('e_y_abs_max', 1.5)
        self.declare_parameter('delta_bounds', [-0.35, 0.35])
        self.declare_parameter('a_bounds', [-5.5, 3.5])
        self.declare_parameter('delta_rate_max', 3.2) # 5
        self.declare_parameter('a_rate_max', 3.5)
        self.declare_parameter('rho_du', 2.5) # 0.35
        self.declare_parameter('wheelbase', 0.33)
        self.declare_parameter('vehicle_length', 0.58)
        self.declare_parameter('vehicle_width', 0.31)
        self.declare_parameter('steer_sign', 1.0)
        self.declare_parameter('ff_gain', 1.0)

        # Seeding Settings
        self.declare_parameter('do_seed_laps', True)
        self.declare_parameter('seed_laps', 0)
        self.declare_parameter('seed_speed', 3.0)
        self.declare_parameter('seed_hug_speed', 1.8)
        self.declare_parameter('seed_wall_margin', 0.35)
        self.declare_parameter('seed_wall_alpha', 0.45)
        self.declare_parameter('ky_seed', 0.8)
        self.declare_parameter('kpsi_seed', 0.6)

        # Safety & Lap Tracking Boundaries
        self.declare_parameter('ey_margin', 0.0)
        self.declare_parameter('lap_wrap_frac', 0.5)
        self.declare_parameter('wrap_window_m', 3.0)
        self.declare_parameter('min_lap_steps', 15)
        self.declare_parameter('fail_frac_thresh', 0.20)
        self.declare_parameter('out_of_track_tol', 0.1)

        # Learning & Exploration Rates
        self.declare_parameter('exploration_amp', 0.5)
        self.declare_parameter('accept_margin_sec', 0.0) # 2.5
        self.declare_parameter('line_blend', 0.2)
        self.declare_parameter('line_smooth_window', 11)

        # QP & MPC Weights
        self.declare_parameter('mincurv_enable', True)

        self.declare_parameter('q_vx', 2.5)
        self.declare_parameter('q_vy', 0.1)
        self.declare_parameter('q_wz', 0.05)
        self.declare_parameter('q_epsi', 2.0) # 12 # 18
        self.declare_parameter('q_s', 0.0)
        self.declare_parameter('q_ey', 40.0) # 10 # 15
        self.declare_parameter('qf_vx', 4.0)
        self.declare_parameter('qf_vy', 0.5)
        self.declare_parameter('qf_wz', 0.5)
        self.declare_parameter('qf_epsi', 2.0) # 18 # 25
        self.declare_parameter('qf_s', 0.0)
        self.declare_parameter('qf_ey', 40.0)
        self.declare_parameter('r_delta', 0.5) # 1.0
        self.declare_parameter('r_a', 0.1)

        # How violently MPC dislikes leaving preferred track region
        self.declare_parameter('w_slack', 50000.0) # 10000.0
        
        # Velocity Profiling Constants
        # How hard/fast you ask it to corner
        self.declare_parameter('a_lat_ref_max', 10.0) # fixed physical allowance; initial speed is still seeded at 2.75
        self.declare_parameter('curv_speed_floor', 0.03)
        self.declare_parameter('speed_ref_scale', 0.99) 

        # Standard F1TENTH Gym actuator model
        self.declare_parameter('gym_physics_dt', 0.01)
        self.declare_parameter('gym_a_max', 9.51)
        self.declare_parameter('gym_v_switch', 7.319)
        self.declare_parameter('gym_v_min', -5.0)
        self.declare_parameter('gym_v_max', 20.0)

        # MPC MASTER TUNING KNOBS (dimensionality reduction / ratio locker)
        # These drive Q, Qf, R and rho_du without deleting the older parameters below.
        # How strongly car wants to sit on yellow line 35 → 32 → 30
        self.declare_parameter('tune_q_ey', 35.0)

        # How strongly car wants correct heading relative to yellow 14 → 16
        self.declare_parameter('tune_q_epsi', 14.0)

        # How expensive a large steering correction is 1.2 → 1.4 → 1.6
        self.declare_parameter('tune_r_delta', 1.6)

        # Nothing
        self.declare_parameter('tune_rho_du', 12.0) # 8

        # How expensive rapid steering changes are 12 → 14 → 16
        self.declare_parameter('tune_rho_delta', 12.0)

        self.declare_parameter('tune_rho_a', 8.0)
        self.declare_parameter('velocity_learning_enable', True)
        self.declare_parameter('velocity_blend', 0.8)
        self.declare_parameter('velocity_smooth_window', 21)
        self.declare_parameter('velocity_accept_margin_sec', 100.0)
        self.declare_parameter('velocity_data_margin', 0.0)
        self.declare_parameter('velocity_max_step', 1.5) # 1.0
        # OFF by default; explicit opt-in ONLY for F1TENTH Gym simulation.
        self.declare_parameter('sim_only_one_lap_8ms_trial', False)

        # Logging & Vis
        self.declare_parameter('log_dir', os.path.expanduser('~/sim_ws/src/mpc_controller/logs'))
        self.declare_parameter('viz_frame', 'map')
        self.declare_parameter('viz_ns', 'mpc')

    def _read_parameters(self):
        # Read specific logic params
        self.ns = str(self.get_parameter('namespace').value)
        self.dt = float(self.get_parameter('dt').value)
        self.N = int(self.get_parameter('N').value)
        self.vx_min, self.vx_max = self.get_parameter('vx_bounds').value
        self.vy_abs_max = float(self.get_parameter('vy_abs_max').value)
        self.wz_abs_max = float(self.get_parameter('wz_abs_max').value)
        self.epsi_abs_max = float(self.get_parameter('e_psi_abs_max').value)
        self.ey_abs_max = float(self.get_parameter('e_y_abs_max').value)
        self.delta_min, self.delta_max = self.get_parameter('delta_bounds').value
        self.a_min, self.a_max = self.get_parameter('a_bounds').value
        self.delta_rate_max = float(self.get_parameter('delta_rate_max').value)
        self.a_rate_max = float(self.get_parameter('a_rate_max').value)
        self.rho_du = float(self.get_parameter('rho_du').value)
        self.L_wb = float(self.get_parameter('wheelbase').value)
        self.vehicle_length = float(self.get_parameter('vehicle_length').value)
        self.vehicle_width = float(self.get_parameter('vehicle_width').value)
        self.steer_sign = float(self.get_parameter('steer_sign').value)
        self.ff_gain = float(self.get_parameter('ff_gain').value)

        self.do_seed = bool(self.get_parameter('do_seed_laps').value)
        self.seed_laps = int(self.get_parameter('seed_laps').value)
        self.seed_speed = float(self.get_parameter('seed_speed').value)
        self.seed_hug_speed = float(self.get_parameter('seed_hug_speed').value)
        self.seed_wall_margin = float(self.get_parameter('seed_wall_margin').value)
        self.seed_wall_alpha = float(self.get_parameter('seed_wall_alpha').value)
        self.ky_seed = float(self.get_parameter('ky_seed').value)
        self.kpsi_seed = float(self.get_parameter('kpsi_seed').value)

        self.ey_margin = float(self.get_parameter('ey_margin').value)
        self.lap_wrap_frac = float(self.get_parameter('lap_wrap_frac').value)
        self.wrap_window = float(self.get_parameter('wrap_window_m').value)
        self.min_lap_steps = int(self.get_parameter('min_lap_steps').value)
        self.fail_frac_thresh = float(self.get_parameter('fail_frac_thresh').value)
        self.out_of_track_tol = float(self.get_parameter('out_of_track_tol').value)

        self.exploration_amp = float(self.get_parameter('exploration_amp').value)
        self.accept_margin_sec = float(self.get_parameter('accept_margin_sec').value)
        self.line_blend = float(self.get_parameter('line_blend').value)
        self.line_smooth_window = int(self.get_parameter('line_smooth_window').value)

        self.mincurv_enable = bool(self.get_parameter('mincurv_enable').value)

        self.a_lat_ref_max = float(self.get_parameter('a_lat_ref_max').value)
        self.curv_speed_floor = float(self.get_parameter('curv_speed_floor').value)
        self.speed_ref_scale = float(self.get_parameter('speed_ref_scale').value)
        self.tune_q_ey = float(self.get_parameter('tune_q_ey').value)
        self.tune_q_epsi = float(self.get_parameter('tune_q_epsi').value)
        self.tune_r_delta = float(self.get_parameter('tune_r_delta').value)
        self.tune_rho_du = float(self.get_parameter('tune_rho_du').value)
        self.tune_rho_delta = float(self.get_parameter('tune_rho_delta').value)
        self.tune_rho_a = float(self.get_parameter('tune_rho_a').value)
        self.gym_physics_dt = float(self.get_parameter('gym_physics_dt').value)
        self.gym_a_max = float(self.get_parameter('gym_a_max').value)
        self.gym_v_switch = float(self.get_parameter('gym_v_switch').value)
        self.gym_v_min = float(self.get_parameter('gym_v_min').value)
        self.gym_v_max = float(self.get_parameter('gym_v_max').value)

        safe_q_vx = float(self.get_parameter('q_vx').value)
        safe_q_vy = float(self.get_parameter('q_vy').value)
        safe_q_wz = float(self.get_parameter('q_wz').value)
        safe_r_a = float(self.get_parameter('r_a').value)

        self.rho_du = self.tune_rho_du

        self.Q = np.diag([
            safe_q_vx,
            safe_q_vy,
            safe_q_wz,
            self.tune_q_epsi,
            0.0,
            self.tune_q_ey,
        ])
        self.Qf = np.diag([
            safe_q_vx * 1.5,
            safe_q_vy * 1.5,
            safe_q_wz * 1.5,
            self.tune_q_epsi * 2.0,
            0.0,
            self.tune_q_ey * 1.3,
        ])
        self.R = np.diag([self.tune_r_delta, safe_r_a])
        self.w_slack = float(self.get_parameter('w_slack').value)

        self.velocity_learning_enable = bool(self.get_parameter('velocity_learning_enable').value)
        self.velocity_blend = float(self.get_parameter('velocity_blend').value)
        self.velocity_smooth_window = int(self.get_parameter('velocity_smooth_window').value)
        self.velocity_accept_margin_sec = float(self.get_parameter('velocity_accept_margin_sec').value)
        self.velocity_data_margin = float(self.get_parameter('velocity_data_margin').value)
        self.velocity_max_step = float(self.get_parameter('velocity_max_step').value)

        self.log_dir = str(self.get_parameter('log_dir').value)
        self.viz_frame = str(self.get_parameter('viz_frame').value)
        self.viz_ns = str(self.get_parameter('viz_ns').value)
        os.makedirs(self.log_dir, exist_ok=True)


    def _refresh_ratio_locked_weights(self):
        """Rebuild Q, Qf and R from the master tuning knobs."""
        # safe_q_vx, safe_q_vy, safe_q_wz = 1.0, 0.1, 0.05
        # safe_r_a = 0.1
        safe_q_vx = float(self.get_parameter('q_vx').value)
        safe_q_vy = float(self.get_parameter('q_vy').value)
        safe_q_wz = float(self.get_parameter('q_wz').value)
        safe_r_a = float(self.get_parameter('r_a').value)

        self.Q = np.diag([
            safe_q_vx,
            safe_q_vy,
            safe_q_wz,
            self.tune_q_epsi,
            0.0,  # Match constructor; changing steering weights must not alter progress cost.
            self.tune_q_ey,
        ])
        self.Qf = np.diag([
            safe_q_vx * 1.5,
            safe_q_vy * 1.5,
            safe_q_wz * 1.5,
            self.tune_q_epsi * 2.0,
            0.0,
            self.tune_q_ey * 1.3,
        ])
        self.R = np.diag([self.tune_r_delta, safe_r_a])


    def _on_param_change(self, params):
        try:
            for p in params:
                if p.name in ('rho_du', 'tune_rho_du') and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    self.tune_rho_du = float(p.value)
                    self.rho_du = self.tune_rho_du
                elif p.name == 'tune_q_ey' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    self.tune_q_ey = float(p.value)
                    self._refresh_ratio_locked_weights()
                elif p.name == 'tune_q_epsi' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    self.tune_q_epsi = float(p.value)
                    self._refresh_ratio_locked_weights()
                elif p.name == 'tune_r_delta' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    self.tune_r_delta = float(p.value)
                    self._refresh_ratio_locked_weights()
                elif p.name == 'ey_margin' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    self.ey_margin = float(p.value)
                    if hasattr(self, 'line_mgr'):
                        self.line_mgr.ey_margin = self.ey_margin
                elif p.name == 'delta_bounds' and p.type_ == Parameter.Type.DOUBLE_ARRAY:
                    self.delta_min, self.delta_max = float(p.value[0]), float(p.value[1])
                elif p.name == 'delta_rate_max' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    self.delta_rate_max = float(p.value)
                elif p.name == 'a_rate_max' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    self.a_rate_max = float(p.value)
                elif p.name == 'seed_speed' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    self.seed_speed = float(p.value)
                elif p.name == 'seed_hug_speed' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    self.seed_hug_speed = float(p.value)
                elif p.name == 'N' and p.type_ == Parameter.Type.INTEGER:
                    self.N = int(p.value)
                elif p.name == 'sim_only_one_lap_8ms_trial':
                    if p.type_ != Parameter.Type.BOOL:
                        return SetParametersResult(successful=False, reason='requires bool')
                    if bool(p.value) and self._sim8_completed:
                        return SetParametersResult(successful=False,
                                                   reason='8m/s diagnostic is one-shot per process')
                    self._sim8_requested = bool(p.value)
                    if not self._sim8_requested and self._sim8_lap_idx is not None:
                        self._sim8_abort('manual cancellation')
                elif p.name == 'velocity_learning_enable':
                    self.velocity_learning_enable = bool(p.value)
                    if hasattr(self, 'vel_mgr'):
                        self.vel_mgr.enable = self.velocity_learning_enable
                elif p.name == 'speed_ref_scale' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    self.speed_ref_scale = float(p.value)
                    if hasattr(self, 'vel_mgr'):
                        self.vel_mgr.speed_ref_scale = self.speed_ref_scale
                elif p.name == 'mincurv_enable':
                    self.mincurv_enable = bool(p.value)
                    if hasattr(self, 'line_mgr'):
                        self.line_mgr.mincurv_enable = self.mincurv_enable
                elif p.name == 'a_lat_ref_max' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                    requested = float(p.value)
                    if requested <= 0.0:
                        return SetParametersResult(successful=False, reason='a_lat_ref_max must be positive')
                    if hasattr(self, 'vel_mgr') and requested > self.a_lat_ref_max:
                        return SetParametersResult(
                            successful=False,
                            reason='Increasing a_lat_ref_max requires a fresh node restart and full-speed replan'
                        )
                    self.a_lat_ref_max = requested
                    if hasattr(self, 'vel_mgr'):
                        self.vel_mgr.a_lat_ref_max = requested
                        self.vel_mgr._rebuild_speed_profile()
            return SetParametersResult(successful=True)
        except Exception as e:
            self.get_logger().warn(f"Param update failed: {e}")
            return SetParametersResult(successful=False)
