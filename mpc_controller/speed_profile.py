"""Online velocity learning, longitudinal limits and stagnation trials."""

import csv
import math
import os
from typing import Tuple
import numpy as np
from .math_utils import sat
from .math_utils import wrap_pi
from .math_utils import circ_moving_average
from .track import Track
from .racing_line import RacingLineManager


class VelocityProfileManager:
    """Velocity learning based on the Dynamic Curvature of the learned path.
       Uses an upward-biased update, NOT a validated adaptive tire-grip model."""

    def __init__(
        self, track: Track, line_mgr: RacingLineManager, log_dir: str, vx_min: float, vx_max: float,
        a_lat_ref_max: float, curv_speed_floor: float, speed_ref_scale: float, enable: bool = True,
        blend: float = 0.80, smooth_window: int = 21, accept_margin_sec: float = 2.5,
        data_margin: float = 0.5, max_speed_step: float = 1.0,
    ):
        self.track = track
        self.line_mgr = line_mgr
        self.log_dir = log_dir
        self.vx_min = vx_min
        self.vx_max = vx_max
        # Fixed upper lateral-acceleration allowance. It must NEVER be used
        # to initialize an untested 8 m/s reference on the first lap.
        self.a_lat_ref_max = float(a_lat_ref_max)
        self.seed_a_lat_ref = min(2.75, self.a_lat_ref_max)
        self.curv_speed_floor = curv_speed_floor
        self.speed_ref_scale = speed_ref_scale
        self.enable = enable
        self.blend = blend
        self.smooth_window = smooth_window
        self.accept_margin_sec = accept_margin_sec
        self.data_margin = data_margin
        self.max_speed_step = max_speed_step

        # Independent plateau-triggered velocity trial. The TR-ILC candidate
        # counter, MPC and normal velocity-learning rules are untouched.
        self.stagnation_valid_laps = 0
        self.stagnation_trigger_laps = 3
        # Local exploratory speed step. Adaptive increase is ONLY enabled
        # after additional consecutive valid laps without a new record.
        # It is capped and is always an unvalidated trial until a full-lap best.
        self.stagnation_sector_gain = 0.42  # m/s initial plateau trial
        self.stagnation_sector_gain_cap = 0.66  # m/s, not a speed target
        self.stagnation_sector_halfwidth_m = 8.0  # 16 m trial; shorter segments can reach other corners
        self.stagnation_probe_pending = False
        self.stagnation_probe_baseline = None
        self.stagnation_probe_updates = None
        self.stagnation_probe_center = None
        self.stagnation_probe_sector_time = None
        self.stagnation_probe_lap_time = None
        self.stagnation_probe_line = None
        self.stagnation_probe_tracking = None
        self.stagnation_probe_body_clearance = None
        self.stagnation_min_body_clearance_m = 0.02
        self.stagnation_tried_centers = []
        # Real sector improvement must exceed measurement / control noise.
        self.stagnation_sector_min_gain_s = 0.04 # 0.04
        self.stagnation_max_lap_regression_s = 0.45
        # Keep local improvements without accumulating unlimited whole-lap
        # losses: the experiment must also remain near the verified best.
        self.stagnation_best_lap_guard_s = 0.35  # cap accumulated whole-lap regression

        # Adapt the existing curvature-speed parameter from clean corner laps.
        # These are conservative PROBING bounds, not measured tire friction.
        self.grip_start_a_lat = float(a_lat_ref_max)
        self.grip_a_lat_ceiling = 10.0
        self.grip_good_laps = 0
        self.brake_margin_m = 0.50  # learned extra lead distance, capped below
        # Easy A/B switches; no ROS parameters, QP tuning or line changes.
        self.grip_learning_enabled = False  # Do not change a_lat during this recovery run
        self.braking_guard_enabled = False  # Disable the demonstrated overshooting brake intervention

        # Preserve the previously tested conservative starting reference,
        # EVEN THOUGH the fixed physical allowance is now 10.0 m/s^2.
        # The learner—not the new lateral limit—must earn faster references.
        self._initial_curve_speed = self._apply_longitudinal_limits(
            np.array([self._speed_at_lateral_limit(float(s), self.seed_a_lat_ref)
                      for s in self.track.s], dtype=float)
        )
        # Keep the original learned_speed field and candidate backup interface:
        # learned_speed - _initial_curve_speed is the locally earned uplift.
        self.learned_speed = self._initial_curve_speed.copy()
        self.speed_profile = self.learned_speed.copy()
        self._rebuild_speed_profile()
        # Explicit simulator-only diagnostic; never stored in learned_speed.
        self.sim_one_lap_8ms_active = False
        self.best_lap_time = np.inf
        self.num_updates = 0

        os.makedirs(self.log_dir, exist_ok=True)
        self._save_speed_csv(os.path.join(self.log_dir, "speed_profile_init.csv"), self.speed_profile)

    def _speed_at_lateral_limit(self, s_val: float, a_lat_limit: float) -> float:
        # Use the ORIGINAL curvature source for both the seed and upper bound.
        # No change to the racing-line curvature estimation.
        kappa = max(abs(self.line_mgr.speed_kappa_at(s_val)),
                    self.curv_speed_floor)
        vref = self.speed_ref_scale * math.sqrt(max(0.1, a_lat_limit / kappa))
        return sat(vref, self.vx_min, self.vx_max)

    def curvature_speed_at(self, s_val: float) -> float:
        # A FIXED PHYSICAL CEILING, not the initial speed demand.
        return self._speed_at_lateral_limit(s_val, self.a_lat_ref_max)

    def speed_at(self, s_query: float) -> float:
        # Opt-in SIMULATOR diagnostic: request 8 m/s everywhere on ONE lap.
        # This deliberately bypasses the curvature-derived reference ONLY
        # during the trial. The normal speed_profile is never overwritten.
        if self.sim_one_lap_8ms_active:
            return float(self.vx_max)
        # Only ONE final, spatially interpolated, braking-feasible reference.
        # Never impose a new pointwise curvature dip after the backward pass.
        return sat(float(self.track._interp_pair(self.speed_profile, s_query)),
                   self.vx_min, self.vx_max)

    def _rebuild_speed_profile(self):
        # Rebase the CONSERVATIVE seed onto the current racing-line geometry.
        # a_lat_ref_max=10 sets a fixed upper bound; it NEVER sets our demand.
        current_seed = self._apply_longitudinal_limits(np.array(
            [self._speed_at_lateral_limit(float(s), self.seed_a_lat_ref)
             for s in self.track.s], dtype=float
        ))
        physical_ceiling = np.array(
            [self.curvature_speed_at(float(s)) for s in self.track.s],
            dtype=float
        )
        earned = np.maximum(0.0, self.learned_speed - self._initial_curve_speed)
        # Two safeguards when the racing line changes:
        #  (1) Never award a free speed increase just because curvature fell.
        #  (2) Reconsider speed downwards if the new geometry is sharper.
        requested = np.minimum(self.learned_speed, current_seed + earned)
        requested = np.minimum(requested, physical_ceiling)
        requested = np.clip(requested, self.vx_min, self.vx_max)
        self.speed_profile = self._apply_longitudinal_limits(requested)

    def _apply_longitudinal_limits(self, profile: np.ndarray) -> np.ndarray:
        """Make the closed-loop speed profile feasible in acceleration and braking."""
        v = np.asarray(profile, dtype=float).copy()
        n = len(self.track.s)

        if n < 2:
            return v

        safe_accel = 3.5
        safe_decel = 5.5

        ds = np.empty(n, dtype=float)
        ds[:-1] = np.diff(self.track.s)
        ds[-1] = self.track.L - self.track.s[-1] + self.track.s[0]
        ds = np.maximum(ds, 1e-6)

        # Closed track: repeat until the start/finish dependency also converges.
        for _ in range(10):
            previous = v.copy()

            # Forward pass: acceleration feasibility.
            for i in range(n):
                j = (i + 1) % n
                max_exit_v = math.sqrt(max(0.0, v[i]**2 + 2.0 * safe_accel * ds[i]))
                v[j] = min(v[j], max_exit_v)

            # Backward pass: braking feasibility.
            for i in range(n - 1, -1, -1):
                j = (i + 1) % n
                max_entry_v = math.sqrt(max(0.0, v[j]**2 + 2.0 * safe_decel * ds[i]))
                v[i] = min(v[i], max_entry_v)

            if np.max(np.abs(v - previous)) < 1e-6:
                break

        return np.clip(v, self.vx_min, self.vx_max)

    # --- Lap Processing & I/O Utilities ---
    def _profile_from_lap(self, X: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        # Unobserved bins are neutral: no invented velocity-learning error.
        profile = self.speed_profile.copy()
        counts = np.zeros_like(self.track.s, dtype=float)
        sums = np.zeros_like(self.track.s, dtype=float)

        if X.shape[0] < 10:
            return profile, counts

        for row in X:
            s_val = float(row[4] % self.track.L)
            vx_val = sat(float(row[0]), self.vx_min, self.vx_max)
            idx = int(np.argmin(np.abs(self.track.s - s_val)))
            sums[idx] += vx_val
            counts[idx] += 1.0

        mask = counts > 0.0
        if np.any(mask):
            profile[mask] = sums[mask] / counts[mask]

        return profile, counts

    def _stagnation_sector_trial(self, eligible: np.ndarray,
                                 target_fraction: np.ndarray):
        """Select an untested safe spatial sector using achievable time headroom.

        IMPORTANT: do not gate every candidate by near-target tracking.
        That old gate selected the same section around 130 m repeatedly.
        Near-target fraction is instead a soft ranking factor; an unobserved,
        wall-adjacent, or physically capped sector is still never tested.
        Never re-cycle failed locations without a new best lap.
        """
        n = len(self.track.s)
        s = np.asarray(self.track.s, dtype=float)
        if n < 3:
            return None, None
        ds = max(0.01, float(np.median(np.diff(s))))
        half_m = float(self.stagnation_sector_halfwidth_m)
        window = max(3, int(round(2.0 * half_m / ds)) | 1)
        coverage = circ_moving_average(eligible.astype(float), window)
        target_support = circ_moving_average(
            eligible.astype(float) * np.clip(target_fraction, 0.0, 1.0),
            window,
        )

        # Check *actual output* headroom, not just whether vref < vx_max.
        # This distinguishes curvature ceiling from a useful speed trial.
        ceiling = np.array([self.curvature_speed_at(float(z)) for z in s])
        headroom = np.maximum(
            0.0, np.minimum(ceiling, self.vx_max) - self.speed_profile)

        possible = (eligible & (coverage >= 0.60) &
                    (target_support >= 0.15) & (headroom >= 0.10))
        # All of the 16 m test sector must be driven after the normal
        # asynchronous learning handover; don't accidentally imply 10 m
        # by writing max(10, 1.5 * half_m) (previously this meant 15 m).
        possible &= (s >= max(10.0, half_m + 2.0))
        possible &= (s <= self.track.L - max(5.0, half_m + 2.0))
        if not np.any(possible):
            return None, None

        # Approximate first-order time saving dT/dv ~ ds/v^2, multiplied
        # by effective headroom and confidence in achievable speed.
        # Scores are for ranking; lap time is NEVER predicted/accepted here.
        rate = (np.minimum(headroom, self.stagnation_sector_gain_cap) /
                np.maximum(self.speed_profile, 1.0)**2)
        sensitivity = circ_moving_average(
            np.where(eligible, rate, 0.0), window)
        sensitivity *= np.clip(target_support / 0.50, 0.15, 1.0)
        sensitivity[~possible] = -np.inf
        for prior_s in self.stagnation_tried_centers:
            distance = np.abs((s - prior_s + 0.5 * self.track.L) %
                              self.track.L - 0.5 * self.track.L)
            sensitivity[distance < 2.0 * half_m] = -np.inf
        if not np.any(np.isfinite(sensitivity)):
            # Do not repeatedly test the same sector after failure.
            # Waiting for new evidence is better than an endless plateau loop.
            return None, None

        centre_idx = int(np.argmax(sensitivity))
        centre_s = float(s[centre_idx])
        distance = np.abs((s - centre_s + 0.5 * self.track.L) %
                          self.track.L - 0.5 * self.track.L)
        stale_groups = max(0, (self.stagnation_valid_laps -
                               self.stagnation_trigger_laps) // 3)
        trial_gain = min(self.stagnation_sector_gain_cap,
                         self.stagnation_sector_gain + 0.08 * stale_groups,
                         self.max_speed_step)
        shape = np.clip((half_m - distance) / max(1e-6, 0.55 * half_m),
                        0.0, 1.0)
        step = np.where(eligible, shape * np.minimum(trial_gain, headroom), 0.0)
        if float(np.max(step)) < 0.05:
            return None, None
        print(f'[VEL-SEARCH] sector_s={centre_s:.1f}m '
              f'safe_bins={int(np.count_nonzero(eligible))}/{n} '
              f'coverage={coverage[centre_idx]:.2f} '
              f'target_support={target_support[centre_idx]:.2f} '
              f'headroom={headroom[centre_idx]:.3f}m/s '
              f'planned_step={np.max(step):.3f}m/s', flush=True)
        return step, centre_s

    def _sector_elapsed_time(self, X_lap: np.ndarray, lap_time: float,
                             centre_s: float) -> float:
        """Measure wall-clock-equivalent sector time from lap's sampled s(t).

        Rows of X_lap are recorded every controller dt; lap_time includes the
        fractional seam correction. Interpolate first-forward crossings of
        the two sector boundaries. Return NaN if either crossing is absent.
        No invented sector speeds or time estimates from vref are used.
        """
        if X_lap is None or X_lap.shape[0] < 10 or lap_time <= 0.0:
            return float('nan')
        s = np.asarray(X_lap[:, 4], dtype=float)
        if not np.all(np.isfinite(s)):
            return float('nan')
        L = float(self.track.L)
        phase = np.unwrap(2.0 * math.pi * (s % L) / L)
        progress = np.maximum.accumulate(phase * L / (2.0 * math.pi))
        # First passage through each progress value; stalled/reversed samples
        # do not manufacture a faster sector traversal.
        unique_progress, first_idx = np.unique(progress, return_index=True)
        if unique_progress.size < 2:
            return float('nan')
        timestamps = np.arange(X_lap.shape[0], dtype=float) * (
            lap_time / max(1, X_lap.shape[0] - 1))
        half = float(self.stagnation_sector_halfwidth_m)
        for shift in (-L, 0.0, L, 2.0 * L):
            lo = centre_s - half + shift
            hi = centre_s + half + shift
            if lo >= unique_progress[0] and hi <= unique_progress[-1]:
                elapsed = (np.interp(hi, unique_progress, timestamps[first_idx]) -
                           np.interp(lo, unique_progress, timestamps[first_idx]))
                return float(elapsed) if elapsed > 0.0 else float('nan')
        return float('nan')

    def _sector_min_body_clearance(self, X_lap: np.ndarray,
                                   centre_s: float) -> float:
        """Smallest car-footprint clearance in this test sector (metres).

        This safety test is independent of `actual_out_of_track()`, which
        marks only an ENTIRELY escaped vehicle as outside the track.
        """
        if X_lap is None or X_lap.shape[0] < 10:
            return float('-inf')
        s = np.asarray(X_lap[:, 4], dtype=float) % self.track.L
        distance = np.abs((s - centre_s + 0.5 * self.track.L) %
                          self.track.L - 0.5 * self.track.L)
        rows = X_lap[distance <= self.stagnation_sector_halfwidth_m]
        if len(rows) < 5:
            return float('-inf')
        worst = float('inf')
        for row in rows:
            ss, ey, epsi = map(float, (row[4], row[5], row[3]))
            wl, wr = self.track.widths_at(ss)
            if wl is None or wr is None:
                return float('-inf')
            extent = (self.line_mgr.vehicle_half_width * abs(math.cos(epsi))
                      + self.line_mgr.vehicle_half_length * abs(math.sin(epsi)))
            clearance = min(float(wl) - ey, float(wr) + ey) - extent
            worst = min(worst, clearance)
        return float(worst)

    def _sector_tracking_error(self, X_lap: np.ndarray,
                               centre_s: float) -> float:
        """Mean line error for exactly the tested sector, not the full lap."""
        if X_lap is None or X_lap.shape[0] < 10:
            return float('inf')
        s = np.asarray(X_lap[:, 4], dtype=float) % self.track.L
        distance = np.abs((s - centre_s + 0.5*self.track.L) % self.track.L -
                          0.5*self.track.L)
        mask = distance <= self.stagnation_sector_halfwidth_m
        if np.count_nonzero(mask) < 5:
            return float('inf')
        ref = np.array([self.line_mgr.line_at(float(v)) for v in s[mask]])
        return float(np.mean(np.abs(X_lap[mask, 5] - ref)))

    def _resolve_stagnation_probe(self, lap_idx: int, lap_time: float,
                                  valid_lap: bool, improved: bool,
                                  X_lap: np.ndarray) -> bool:
        """Retain a sector speed trial ONLY after a faster valid full lap.

        Sector elapsed time is logged as a diagnostic and never independently
        accepts a velocity trial. The original racing-line rules run as before.
        """
        if not self.stagnation_probe_pending:
            return False
        centre = float(self.stagnation_probe_center)
        now_sector = self._sector_elapsed_time(X_lap, lap_time, centre)
        now_tracking = self._sector_tracking_error(X_lap, centre)
        now_body_clearance = self._sector_min_body_clearance(X_lap, centre)
        # Diagnostic only: negative footprint clearance can be a deliberate
        # curb/apex cut, not a simulated collision. Never use it to accept or
        # reject a velocity experiment.
        line_unchanged = False
        if self.stagnation_probe_line is not None:
            reference = self.stagnation_probe_line
            active = self.line_mgr.active_line()
            s = np.asarray(self.track.s)
            d = np.abs((s - centre + 0.5*self.track.L) % self.track.L
                       - 0.5*self.track.L)
            window = d <= self.stagnation_sector_halfwidth_m
            line_unchanged = (reference.shape == active.shape and
                              np.any(window) and
                              np.max(np.abs(reference[window] - active[window])) <= 0.03)
        measured_gain = (float(self.stagnation_probe_sector_time) - now_sector
                         if self.stagnation_probe_sector_time is not None and
                         np.isfinite(now_sector) else float('nan'))
        tracking_ok = (np.isfinite(now_tracking) and now_tracking <= 0.35 and
                       self.stagnation_probe_tracking is not None and
                       now_tracking <= float(self.stagnation_probe_tracking) + 0.10)
        lap_ok = (self.stagnation_probe_lap_time is not None and
                  lap_time <= float(self.stagnation_probe_lap_time) +
                              self.stagnation_max_lap_regression_s and
                  (not np.isfinite(self.line_mgr.best_lap_time) or
                   lap_time <= self.line_mgr.best_lap_time +
                               self.stagnation_best_lap_guard_s))
        sector_better = (np.isfinite(measured_gain) and
                         measured_gain >= self.stagnation_sector_min_gain_s)
        # A/B decision: local sector must genuinely improve, full-lap must
        # stay within the allowed regression, and the same geometry must be
        # followed safely. Previously sector_better and lap_ok were computed
        # but IGNORED, and a full-lap record was always required. That made
        # cumulative sector learning stall even after a locally faster trial.
        keep = (valid_lap and line_unchanged and tracking_ok and
                lap_ok and sector_better)
        if keep:
            print(f'[VEL-SECTOR-KEEP] lap={lap_idx} sector_s={centre:.1f}m '
                  f'sector_gain={measured_gain:.3f}s reason=sector-and-lap-validated '
                  f'lap_time={lap_time:.3f}s tracking={now_tracking:.3f}m '
                  f'curb_overlap_diagnostic={now_body_clearance:.3f}m '
                  f'best_improved={improved}', flush=True)
        else:
            if self.stagnation_probe_baseline is not None:
                self.learned_speed = self.stagnation_probe_baseline.copy()
                if self.stagnation_probe_updates is not None:
                    self.num_updates = self.stagnation_probe_updates
                self._rebuild_speed_profile()
            reason = ('off-track' if not valid_lap else
                      'reference-changed' if not line_unchanged else
                      'sector-gain/lap-guard/tracking-rejected')
            print(f'[VEL-SECTOR-REVERT] lap={lap_idx} '
                  f'sector_s={centre:.1f}m sector_gain={measured_gain:.3f}s '
                  f'lap_time={lap_time:.3f}s reason={reason} '
                  f'flags=sector:{sector_better},lap:{lap_ok},'
                  f'line:{line_unchanged},tracking:{tracking_ok} '
                  f'curb_overlap_diagnostic={now_body_clearance:.3f}m',
                  flush=True)
            if valid_lap:
                self._save_speed_csv(
                    os.path.join(self.log_dir,
                                 f'speed_profile_after_lap_{lap_idx:03d}.csv'),
                    self.speed_profile)
        self.stagnation_probe_pending = False
        self.stagnation_probe_baseline = None
        self.stagnation_probe_updates = None
        self.stagnation_probe_center = None
        self.stagnation_probe_sector_time = None
        self.stagnation_probe_lap_time = None
        self.stagnation_probe_line = None
        self.stagnation_probe_tracking = None
        self.stagnation_probe_body_clearance = None
        return bool(keep)

    def _cancel_stagnation_probe_after_line_rollback(self):
        """Line-candidate rollback already restored speed; discard stale trial."""
        if self.stagnation_probe_pending:
            print('[VEL-SECTOR-CANCEL] line-candidate rollback superseded '
                  'the untested velocity trial', flush=True)
        self.stagnation_probe_pending = False
        self.stagnation_probe_baseline = None
        self.stagnation_probe_updates = None
        self.stagnation_probe_center = None
        self.stagnation_probe_sector_time = None
        self.stagnation_probe_lap_time = None
        self.stagnation_probe_line = None
        self.stagnation_probe_tracking = None
        self.stagnation_probe_body_clearance = None

    def update_from_lap(self, lap_idx: int, lap_time: float, valid_lap: bool, X_lap: np.ndarray) -> bool:
        """Learn local speed gains, with a three-lap greedy candidate trial.

        RacingLineManager owns the existing three-lap patience and all lap
        acceptance/rejection decisions. This method ONLY adjusts the speed
        profile for the NEXT lap, never the recorded lap or its validity.

        A new best lap rewards measured overspeed in well-tracked, on-track
        sections. For a slower valid candidate, try one small greedy increase
        in well-tracked sections where the car can already follow the current
        target. There are at most two such increases during the three trials:
        the third unsuccessful trial is handled by the original line manager,
        which restores the pre-candidate speed profile from its existing backup.
        """
        if not self.enable or X_lap.shape[0] < 10:
            return False
        if not valid_lap:
            # Invalid tests must never teach speed; reject the pending A/B test.
            if self.stagnation_probe_pending:
                self._resolve_stagnation_probe(lap_idx, lap_time, False, False, X_lap)
            return False

        previous_best = float(self.line_mgr.best_lap_time)
        improved = (not np.isfinite(previous_best) or
                    lap_time < previous_best - 1e-4)
        # Resolve pending experiments before updating the exploration state.
        # No new speed changes are proposed on the evaluation lap.  This
        # also prevents resetting a failed sector's history merely because
        # some unrelated part of the lap happened to achieve a new record.
        if self.stagnation_probe_pending:
            kept = self._resolve_stagnation_probe(
                lap_idx, lap_time, True, improved, X_lap)
            if improved:
                self.best_lap_time = min(self.best_lap_time, lap_time)
                self.stagnation_valid_laps = 0
                # Keep the tested-sector history even when the overall record
                # improves: otherwise the next plateau retests this same site.
            else:
                self.stagnation_valid_laps += 1
            return kept

        if improved:
            self.best_lap_time = min(self.best_lap_time, lap_time)
            self.stagnation_valid_laps = 0
            self.stagnation_tried_centers = []
        else:
            self.stagnation_valid_laps += 1

        greedy = (not improved and np.isfinite(previous_best) and
                  lap_time > previous_best + self.line_mgr.accept_margin_sec and
                  self.line_mgr.candidate_active and
                  self.line_mgr.patience_counter < self.line_mgr.max_patience - 1)
        # Never launch a new trial on the third slower line-candidate lap:
        # the existing TR-ILC worker is about to discard that candidate.
        line_about_to_reject = (
            not improved and self.line_mgr.candidate_active and
            lap_time > previous_best + self.line_mgr.accept_margin_sec and
            self.line_mgr.patience_counter + 1 >= self.line_mgr.max_patience
        )
        # Do not start a velocity A/B trial just before candidate generation.
        # Otherwise the next lap may run on a DIFFERENT racing line and the
        # trial will be discarded as incomparable before speed can improve.
        # Trial starts only when the same current candidate will remain active
        # for the next lap. Racing-line acceptance/generation is NOT changed.
        stable_next_reference = (
            getattr(self.line_mgr, 'line_frozen', False) or
            (self.line_mgr.candidate_active and not line_about_to_reject)
        )
        sector_trial_due = (not improved and
                            self.stagnation_valid_laps >= self.stagnation_trigger_laps and
                            stable_next_reference)
        if not improved and not greedy and not sector_trial_due:
            # Diagnostic only: no risk of changing line or velocity policy.
            if (self.stagnation_valid_laps >= self.stagnation_trigger_laps
                    and not stable_next_reference):
                print(f'[VEL-SECTOR-DEFER] lap={lap_idx} '
                      'candidate line will change/reject; waiting for '
                      'comparable velocity trial', flush=True)
            return False

        n = len(self.track.s)
        observed = np.zeros(n, dtype=float)
        safe = np.zeros(n, dtype=float)
        near_target = np.zeros(n, dtype=float)
        excess = np.zeros(n, dtype=float)

        # Every observation is tied to its physical track position. Apex/curb
        # boundaries are NOT physical walls in this simulator. Eligibility is
        # based on valid laps and tracking of the active racing line, NOT on
        # how close the complete car footprint is to a painted track edge.
        for row in X_lap:
            vx, _, _, _, s_raw, ey = map(float, row[:6])
            if not np.isfinite(vx + s_raw + ey):
                continue
            s_val = s_raw % self.track.L
            k = int(np.searchsorted(self.track.s, s_val))
            if k == n:
                # Include the periodic seam: the last and first samples are
                # both possible nearest neighbors for s just below L.
                k = (n - 1 if s_val - self.track.s[-1] <
                     (self.track.L - s_val) + self.track.s[0] else 0)
            elif k > 0 and abs(s_val - self.track.s[k-1]) < abs(self.track.s[k] - s_val):
                k -= 1
            observed[k] += 1.0

            # Tracking quality is used to choose *where* to explore; it does
            # not change whether the completed lap is accepted as valid.
            if abs(ey - self.line_mgr.line_at(s_val)) > 0.35:
                continue
            safe[k] += 1.0
            v_target = self.speed_at(s_val)
            if vx >= v_target - 0.20:
                near_target[k] += 1.0
            excess[k] += max(0.0, vx - v_target)

        # Grid spacing is ~0.2 m on Sao Paulo. Smooth a short spatial window,
        # while normalizing by the actual observation density to avoid gaps
        # and invented data at unobserved positions.
        w = max(3, int(self.smooth_window) | 1)
        total_smooth = circ_moving_average(observed, w)
        safe_smooth = circ_moving_average(safe, w)
        target_smooth = circ_moving_average(near_target, w)
        excess_smooth = circ_moving_average(excess, w)
        sufficient_data = total_smooth > 0.05
        safe_fraction = safe_smooth / np.maximum(total_smooth, 1e-9)
        target_fraction = target_smooth / np.maximum(safe_smooth, 1e-9)

        # Require well-observed, closely tracked samples. Do NOT penalize
        # driving on the apex solely because the CSV labels it a track edge.
        eligible = sufficient_data & (safe_fraction >= 0.85)
        chosen_sector = None
        sector_step = None
        if sector_trial_due:
            # Standalone plateau trigger (three VALID laps without a new best).
            # This uses the SAME eligibility checks as the existing GREED
            # branch; it simply explores ONE connected safe sector instead
            # of adding speed all around the circuit.
            # Near-target evidence now influences ranking, not a hard gate.
            sector_step, chosen_sector = self._stagnation_sector_trial(
                eligible, target_fraction
            )
            if chosen_sector is None and not greedy:
                print(f'[VEL-SECTOR-SKIP] lap={lap_idx} '
                      'no untried safe sector with achievable speed headroom',
                      flush=True)
                return False
        baseline_sector_time = None
        baseline_sector_tracking = None
        if chosen_sector is not None:
            baseline_sector_time = self._sector_elapsed_time(
                X_lap, lap_time, chosen_sector)
            baseline_sector_tracking = self._sector_tracking_error(
                X_lap, chosen_sector)
            if not (np.isfinite(baseline_sector_time) and
                    np.isfinite(baseline_sector_tracking) and
                    baseline_sector_tracking <= 0.35):
                print(f'[VEL-SECTOR-SKIP] lap={lap_idx} sector_s={chosen_sector:.1f}m '
                      'baseline sector time/tracking unavailable', flush=True)
                self.stagnation_tried_centers.append(chosen_sector)
                return False
            step = sector_step
            reason = 'SECTOR-TRIAL'
        elif greedy:
            eligible &= (target_fraction >= 0.70)
            # Slightly stronger exploration: at most two updates during
            # the original three-lap candidate evaluation, NOT global scaling.
            step = np.where(eligible, min(0.18, self.max_speed_step), 0.0)
            # step = np.where(eligible, min(0.3, self.max_speed_step), 0.0)
            reason = 'GREED'
        else:
            # A faster valid lap is evidence to reward *observed* overspeed,
            # not to raise every corner blindly. Limit each local update.
            local_excess = excess_smooth / np.maximum(safe_smooth, 1e-9)
            step = np.where(eligible,
                            np.clip(0.25 * self.blend * local_excess,
                                    0.0, min(0.25, self.max_speed_step)),
                                    # 0.0, min(0.45, self.max_speed_step)),
                            0.0)
            reason = 'LEARN'

        old_profile = self.speed_profile.copy()
        old_learned = self.learned_speed.copy()
        self.learned_speed = np.clip(self.learned_speed + step,
                                     self._initial_curve_speed, self.vx_max)
        self._rebuild_speed_profile()
        effective_delta = float(np.max(self.speed_profile - old_profile))
        if effective_delta < 1e-5:
            # No effective update: don't consume a profile version or log a
            # false success. Keep the original candidate state untouched.
            self.learned_speed = old_learned
            self.speed_profile = old_profile
            if chosen_sector is not None:
                self.stagnation_tried_centers.append(chosen_sector)
                print(f'[VEL-SECTOR-SKIP] lap={lap_idx} sector_s={chosen_sector:.1f}m '
                      'longitudinal/curvature limits blocked the proposed gain',
                      flush=True)
            return False

        if chosen_sector is not None:
            self.stagnation_probe_pending = True
            self.stagnation_probe_baseline = old_learned
            self.stagnation_probe_updates = self.num_updates
            self.stagnation_probe_center = chosen_sector
            self.stagnation_probe_sector_time = float(baseline_sector_time)
            self.stagnation_probe_lap_time = float(lap_time)
            self.stagnation_probe_line = self.line_mgr.active_line().copy()
            self.stagnation_probe_tracking = float(baseline_sector_tracking)
            self.stagnation_tried_centers.append(chosen_sector)

        self.num_updates += 1
        self._save_speed_csv(
            os.path.join(self.log_dir,
                         f"speed_profile_after_lap_{lap_idx:03d}.csv"),
            self.speed_profile
        )
        if chosen_sector is not None:
            print(f"[VEL-SECTOR-TRIAL] lap={lap_idx} time={lap_time:.3f}s "
                  f"sector_s={chosen_sector:.1f}m "
                  f"eligible={int(np.count_nonzero(eligible))}/{n} "
                  f"max_vref_gain={effective_delta:.3f}m/s "
                  f"plateau_valid_laps={self.stagnation_valid_laps} "
                  f"max_vref={float(np.max(self.speed_profile)):.3f}m/s "
                  f"a_lat_fixed={self.a_lat_ref_max:.2f}", flush=True)
        else:
            print(f"[VEL-{reason}] lap={lap_idx} time={lap_time:.3f}s "
                  f"eligible={int(np.count_nonzero(eligible))}/{n} "
                  f"max_vref_gain={effective_delta:.3f}m/s "
                  f"max_vref={float(np.max(self.speed_profile)):.3f}m/s "
                  f"a_lat_fixed={self.a_lat_ref_max:.2f}", flush=True)
        return True

    def adapt_grip_from_lap(self, lap_idx: int, valid_lap: bool,
                            X_lap: np.ndarray) -> bool:
        """Small global a_lat_ref_max probe, gated by CORNER tracking quality.

        A clean lap is evidence that a slightly higher reference is worth a
        trial, NOT proof of the tire-friction limit. Poor corner tracking can
        reduce the demand. The racing-line/candidate lifecycle is untouched.
        """
        if not self.enable or X_lap.shape[0] < 20:
            return False
        if not self.grip_learning_enabled and not self.braking_guard_enabled:
            return False
        # Sample ONLY actual corners. Do not infer grip from a 0-degree
        # odometry sideslip value (the simulator may publish vy=0).
        idx = [i for i, row in enumerate(X_lap)
               if abs(self.line_mgr.dynamic_kappa_at(float(row[4]))) >= 0.10
               and float(row[0]) >= 2.0]
        if len(idx) < 12:
            return False
        lateral_error, heading_error, overspeed = [], [], []
        center_inside_track = True
        for i in idx:
            vx, _, _, epsi, s, ey = map(float, X_lap[i])
            ey_ref = float(self.line_mgr.line_at(s))
            ey_prime = (self.line_mgr.line_at(s + 0.2)
                        - self.line_mgr.line_at(s - 0.2)) / 0.4
            den = max(0.1, 1.0 - self.track.kappa_at(s) * ey_ref)
            epsi_ref = math.atan2(ey_prime, den)
            lateral_error.append(abs(ey - ey_ref))
            heading_error.append(abs(wrap_pi(epsi - epsi_ref)))
            overspeed.append(max(0.0, vx - self.speed_at(s)))
            if self.track.w_left is not None and self.track.w_right is not None:
                wl, wr = self.track.widths_at(s)
                if ey > wl or ey < -wr:
                    center_inside_track = False
        ey90 = float(np.percentile(lateral_error, 90))
        epsi90 = float(np.percentile(heading_error, 90))
        over90 = float(np.percentile(overspeed, 90))

        # Learn to begin braking earlier when measured corner entry is too fast.
        # The physical slew-limited guard uses this small spatial lead margin.
        old_margin = self.brake_margin_m
        if self.braking_guard_enabled:
            if over90 > 0.45:
                self.brake_margin_m = min(4.0, old_margin + 0.25)
            elif valid_lap and over90 < 0.12 and ey90 < 0.25:
                self.brake_margin_m = max(0.50, old_margin - 0.10)
        margin_changed = abs(self.brake_margin_m - old_margin) > 1e-9
        if margin_changed:
            print(f"[BRAKE-LEARN] lap={lap_idx} lead-margin "
                  f"{old_margin:.2f} -> {self.brake_margin_m:.2f} m "
                  f"(corner overspeed90={over90:.2f}m/s)", flush=True)

        # Prevent racing-line errors and late braking from being mistaken for
        # spare grip. All numbers are conservative *trial thresholds*.
        clean = (valid_lap and center_inside_track
                 and ey90 < 0.30 and epsi90 < 0.18 and over90 < 0.35)
        unstable = (ey90 > 0.50 or epsi90 > 0.30)
        previous = self.a_lat_ref_max
        if self.grip_learning_enabled:
            if clean:
                self.grip_good_laps += 1
                if self.grip_good_laps >= 2:
                    self.a_lat_ref_max = min(self.grip_a_lat_ceiling,
                                             previous + 0.10)
                    self.grip_good_laps = 0
            else:
                self.grip_good_laps = 0
                if unstable:
                    self.a_lat_ref_max = max(self.grip_start_a_lat,
                                             previous - 0.20)

        if abs(self.a_lat_ref_max - previous) < 1e-9:
            return margin_changed

        # Let the already-existing learned ceiling follow an INCREASE in
        # permissible curvature speed. Otherwise min(learned, curve) would
        # permanently trap every probe at the original 2.75 value.
        new_curve = np.array([self.curvature_speed_at(float(sp))
                              for sp in self.track.s], dtype=float)
        old_a_lat = self.a_lat_ref_max
        self.a_lat_ref_max = previous
        old_curve = np.array([self.curvature_speed_at(float(sp))
                              for sp in self.track.s], dtype=float)
        self.a_lat_ref_max = old_a_lat
        if old_a_lat > previous:
            self.learned_speed = np.minimum(
                self.vx_max,
                self.learned_speed + np.maximum(0.0, new_curve - old_curve)
            )
        self._rebuild_speed_profile()
        self.num_updates += 1
        self._save_speed_csv(
            os.path.join(self.log_dir,
                         f"speed_profile_after_lap_{lap_idx:03d}.csv"),
            self.speed_profile
        )
        print(f"[GRIP] lap={lap_idx} a_lat_ref_max: "
              f"{previous:.2f} -> {self.a_lat_ref_max:.2f} m/s^2 "
              f"(corner ey90={ey90:.3f}m, epsi90={epsi90:.3f}rad, "
              f"overspeed90={over90:.3f}m/s, valid={valid_lap})", flush=True)
        return True

    def _save_speed_csv(self, path: str, speed: np.ndarray):
        with open(path, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['s', 'vx_ref'])
            for s, v in zip(self.track.s, speed):
                wr.writerow([float(s), float(v)])
