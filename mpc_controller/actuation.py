"""Gym speed request model, braking guard and drive publishing."""

import time
import numpy as np
from ackermann_msgs.msg import AckermannDriveStamped
from .math_utils import sat


class ActuationMixin:
    """Gym speed request model, braking guard and drive publishing."""

    def _predict_gym_speed(self, current_vx: float, requested_speed: float) -> float:
        """
        Predict the longitudinal speed after one MPC interval when the
        standard F1TENTH Gym internal speed PID receives requested_speed.
        """
        v = float(current_vx)

        h = self.gym_physics_dt
        n_steps = max(1, int(round(self.dt / h)))

        for _ in range(n_steps):
            vel_diff = requested_speed - v

            # Exact PID logic used by the standard F1TENTH Gym.
            if v > 0.0:
                if vel_diff > 0.0:
                    kp = 10.0 * self.gym_a_max / self.gym_v_max
                else:
                    kp = 10.0 * self.gym_a_max / (-self.gym_v_min)
            else:
                if vel_diff > 0.0:
                    kp = 2.0 * self.gym_a_max / self.gym_v_max
                else:
                    kp = 2.0 * self.gym_a_max / (-self.gym_v_min)

            accl = kp * vel_diff

            # Exact longitudinal acceleration constraints used by Gym.
            if v > self.gym_v_switch:
                pos_limit = (
                    self.gym_a_max
                    * self.gym_v_switch
                    / max(v, 1e-6)
                )
            else:
                pos_limit = self.gym_a_max

            if (
                (v <= self.gym_v_min and accl <= 0.0)
                or
                (v >= self.gym_v_max and accl >= 0.0)
            ):
                accl = 0.0
            elif accl <= -self.gym_a_max:
                accl = -self.gym_a_max
            elif accl >= pos_limit:
                accl = pos_limit

            v += h * accl

        return float(v)


    def _gym_speed_request_for_target(
        self,
        current_vx: float,
        target_vx: float
    ) -> float:
        """
        Find the Gym requested speed that makes the simulated vehicle reach
        target_vx after approximately one MPC interval.
        """
        target_vx = sat(
            float(target_vx),
            self.vx_min,
            self.vx_max
        )

        lo = self.gym_v_min
        hi = self.gym_v_max

        # Monotonic mapping: larger requested speed -> larger final speed.
        for _ in range(30):
            mid = 0.5 * (lo + hi)

            predicted_vx = self._predict_gym_speed(
                current_vx,
                mid
            )

            if predicted_vx < target_vx:
                lo = mid
            else:
                hi = mid

        return float(0.5 * (lo + hi))


    def _brake_distance_with_slew(self, current_vx: float,
                                   initial_accel: float,
                                   target_vx: float) -> float:
        """Shortest approx. braking distance with the EXISTING a/a_rate bounds."""
        v = max(0.0, float(current_vx))
        if v <= target_vx:
            return 0.0
        a = sat(float(initial_accel), self.a_min, self.a_max)
        distance = 0.0
        da = self.a_rate_max * self.dt if self.a_rate_max > 0 else np.inf
        for _ in range(100):
            a = max(self.a_min, a - da)
            v_next = max(0.0, v + a * self.dt)
            distance += 0.5 * (v + v_next) * self.dt
            v = v_next
            if v <= target_vx:
                return distance
        return float('inf')


    def _braking_guard(self, current_vx: float, s_now: float,
                       mpc_accel: float) -> float:
        """Only intervene if the current speed cannot reach an upcoming
        corner limit with our acceleration slew and maximum braking.
        Steering, QP costs, learning, and racing-line selection are unchanged.
        """
        if not self.vel_mgr.braking_guard_enabled or current_vx < 2.0:
            return mpc_accel
        lookahead = min(30.0, max(12.0, current_vx * self.N * self.dt + 6.0))
        buffer_m = self.vel_mgr.brake_margin_m + current_vx * self.dt
        for distance in np.arange(1.0, lookahead + 0.01, 1.0):
            limit = float(self.vel_mgr.speed_at(s_now + distance))
            if limit >= current_vx - 0.45:
                continue
            needed = self._brake_distance_with_slew(
                current_vx, self.u_prev[1], limit
            )
            if needed + buffer_m >= distance:
                da = (self.a_rate_max * self.dt
                      if self.a_rate_max > 0 else np.inf)
                strongest_allowed = max(self.a_min, self.u_prev[1] - da)
                guarded = min(mpc_accel, strongest_allowed)
                if guarded < mpc_accel - 1e-6:
                    now = time.perf_counter()
                    if now - getattr(self, '_last_brake_guard_log', -1e9) >= 0.7:
                        self.get_logger().info(
                            f'[BRAKE] s={s_now:.1f} vx={current_vx:.2f} '
                            f'a_mpc={mpc_accel:+.2f} a_final={guarded:+.2f} '
                            f'corner_in={distance:.1f}m target={limit:.2f}'
                        )
                        self._last_brake_guard_log = now
                return guarded
        return mpc_accel


    def apply_control(self, current_vx: float, delta: float, a: float):

        # This is the physical velocity that the MPC predicts should exist
        # at the next control step.
        target_vx = current_vx + (a * self.dt)
        target_vx = sat(target_vx, self.vx_min, self.vx_max)

        # Preserve speed_cmd as the intended physical target.
        self.speed_cmd = target_vx

        # Compensate for the standard F1TENTH Gym speed PID.
        gym_speed_request = self._gym_speed_request_for_target(
            current_vx,
            target_vx
        )

        msg = AckermannDriveStamped()
        msg.drive.steering_angle = float(delta)
        msg.drive.speed = float(gym_speed_request)

        self.pub_cmd.publish(msg)
        published_now = time.perf_counter()
        if self.last_publish_clock is not None:
            self.diag_max_publish_gap = max(self.diag_max_publish_gap,
                                            published_now - self.last_publish_clock)
        self.last_publish_clock = published_now

        self.u_prev = np.array([delta, a], dtype=float)
