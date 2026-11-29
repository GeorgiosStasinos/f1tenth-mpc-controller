"""Asynchronous online learning worker and result handover."""

import csv
import numpy as np


class LearningMixin:
    """Asynchronous online learning worker and result handover."""

    @staticmethod
    def _learn_completed_lap(
        line_mgr, vel_mgr, backup, lap_idx,
        stored_laps, seed_laps, lap_time, valid_lap, X
    ):
        # These managers are private copies.
        # The live MPC never uses them during optimization.

        velocity_updated = False
        # The line that actually generated this lap, before candidate review.
        # It is used ONLY to prevent transferring speed earned on a very
        # different candidate onto the restored accepted racing line.
        driven_line = line_mgr.active_line().copy()
        # Save the reference that just completed the lap BEFORE proposing any
        # speed increase. If the next trial is invalid, restore a tested profile.
        just_driven_speed = vel_mgr.learned_speed.copy()
        just_driven_updates = int(vel_mgr.num_updates)

        if lap_idx >= seed_laps and (valid_lap or vel_mgr.stagnation_probe_pending):
            velocity_updated = vel_mgr.update_from_lap(
                lap_idx, lap_time, valid_lap, X
            )

        # Learn whether the existing global lateral-acceleration reference
        # should be probed upwards or rolled back. Do not change line logic.
        if lap_idx >= seed_laps:
            grip_updated = vel_mgr.adapt_grip_from_lap(lap_idx, valid_lap, X)
            velocity_updated = velocity_updated or grip_updated

        accepted, best_after = line_mgr.finish_lap(
            lap_idx, stored_laps, lap_time, valid_lap, X
        )

        restored = False

        # Frozen-line laps have no active racing-line candidate.  They must
        # NOT be processed as a rejected candidate every lap: doing so would
        # erase standalone velocity experiments before they can be evaluated.
        if not line_mgr.candidate_active and not line_mgr.line_frozen:

            if not accepted and backup is not None:
                saved_speed, saved_time, saved_updates = backup

                # The OLD behavior restored the pre-candidate speed on EVERY
                # rejected line, including five completely valid laps. That
                # erased up to four tested +0.12 m/s increments repeatedly.
                # For physically invalid laps, preserve the EXACT old rollback.
                # For a VALID rejection, carry only speeds already executed on
                # track, and only in geometry that resembles the restored line.
                if valid_lap:
                    # update_from_lap() may have rolled back a failed sector
                    # trial or proposed a new UNTESTED one. The pointwise
                    # minimum excludes either kind of unvalidated uplift.
                    tested_speed = np.minimum(just_driven_speed,
                                              vel_mgr.learned_speed)
                    positive_gain = np.maximum(0.0, tested_speed - saved_speed)
                    # Full transfer where lines differ by <=5 cm; smoothly
                    # fade to zero at 12 cm. Do not pass learned speed from a
                    # different geometric corner onto our accepted line.
                    line_shift = np.abs(driven_line - line_mgr.active_line())
                    transfer_weight = np.clip((0.12 - line_shift) / 0.07,
                                              0.0, 1.0)
                    transfer_gain = transfer_weight * positive_gain
                    vel_mgr.learned_speed = np.clip(saved_speed + transfer_gain,
                                                    vel_mgr.vx_min, vel_mgr.vx_max)
                    vel_mgr.num_updates = (max(saved_updates,
                                               just_driven_updates)
                                           if np.any(transfer_gain > 1e-5)
                                           else saved_updates)
                else:
                    vel_mgr.learned_speed = saved_speed.copy()
                    vel_mgr.num_updates = saved_updates
                vel_mgr.best_lap_time = saved_time
                vel_mgr._rebuild_speed_profile()
                # This is still the ORIGINAL racing-line rejection and
                # candidate backup workflow. Only the separate velocity
                # backup can retain small, successfully driven increases.
                vel_mgr._cancel_stagnation_probe_after_line_rollback()
                if valid_lap and np.any(transfer_gain > 1e-5):
                    print('[VEL-CARRY] lap={} valid candidate rejected; '
                          'preserved tested speed in {} near-matching bins; '
                          'max_uplift={:.3f}m/s; cap={:.1f}m/s'.format(
                              lap_idx,
                              int(np.count_nonzero(transfer_gain > 1e-5)),
                              float(np.max(transfer_gain)),
                              vel_mgr.vx_max), flush=True)
                restored = True

            backup = (
                vel_mgr.learned_speed.copy() if restored else just_driven_speed,
                float(vel_mgr.best_lap_time),
                int(vel_mgr.num_updates) if restored else just_driven_updates,
            )

        # Freeze only AFTER the current TR-ILC candidate has completed its
        # original 3-lap accept/reject cycle and its speed backup was handled.
        # Discard the candidate-only backup once velocity-only mode begins.
        if (valid_lap and not accepted and not line_mgr.line_frozen and
                line_mgr.maybe_freeze_on_plateau()):
            if vel_mgr.stagnation_probe_pending:
                # Never carry an untested profile into a frozen-line trial.
                if vel_mgr.stagnation_probe_baseline is not None:
                    vel_mgr.learned_speed = vel_mgr.stagnation_probe_baseline.copy()
                    if vel_mgr.stagnation_probe_updates is not None:
                        vel_mgr.num_updates = vel_mgr.stagnation_probe_updates
                vel_mgr._cancel_stagnation_probe_after_line_rollback()
            backup = None

        # The ORIGINAL candidate-generation algorithm; frozen mode is a no-op.
        line_mgr.prepare_next_candidate(stored_laps)

        # Candidate line has changed its curvature. Recompute the unified
        # reference with braking limits BEFORE returning both manager copies.
        vel_mgr._rebuild_speed_profile()


        return (
            line_mgr, vel_mgr, backup,
            velocity_updated, accepted, best_after, restored
        )


    def _collect_learning_result(self):

        future = self.learning_future

        if future is None or not future.done():
            return

        self.learning_future = None

        lap_idx, lap_time, stored, fail, near, out = (
            self.learning_job
        )
        self.learning_job = None

        try:
            (
                line_mgr, vel_mgr, backup,
                velocity_updated, accepted,
                best_after, restored
            ) = future.result()

        except Exception as exc:

            self.get_logger().error(
                f"[ASYNC] Lap {lap_idx} learning failed: {exc}"
            )

            # Preserve the previous best line on worker failure.
            self.line_mgr.candidate_active = False
            self.line_mgr.candidate_line = (
                self.line_mgr.best_line.copy()
            )
            self.line_mgr._update_dynamic_curvature()
            self.vel_mgr._rebuild_speed_profile()
            self.velocity_candidate_backup = None

            with open(self.summary_csv, 'a', newline='') as f:
                csv.writer(f).writerow([
                    lap_idx, lap_time, int(stored), 0, 0,
                    self.line_mgr.best_lap_time
                    if np.isfinite(self.line_mgr.best_lap_time)
                    else -1.0,
                    fail, near, out
                ])

            return

        # Keep the original immediate asynchronous handover.  A mid-lap
        # reference change is diagnostic, not a reason to discard the lap.
        # The user-specified acceptance policy uses track exit and lap time.
        line_changed = (np.max(np.abs(self.line_mgr.active_line()
                                      - line_mgr.active_line())) > 1e-6)
        profile_changed = (np.max(np.abs(self.vel_mgr.speed_profile
                                         - vel_mgr.speed_profile)) > 1e-6)
        if line_changed or profile_changed:
            self.reference_version += 1
        if len(self.curr_traj_u) > 0 and (line_changed or profile_changed):
            self.diag_line_or_speed_swapped = True
            self.get_logger().info(
                f'[ASYNC] Lap {self.current_lap_idx} reference changed mid-lap; '
                'lap remains eligible for track/time evaluation.'
            )
        self.line_mgr = line_mgr
        self.vel_mgr = vel_mgr
        self.velocity_candidate_backup = backup

        if restored:
            self.get_logger().info(
                "Candidate rejected -> restored "
                "pre-candidate velocity profile."
            )

        with open(self.summary_csv, 'a', newline='') as f:
            csv.writer(f).writerow([
                lap_idx,
                lap_time,
                int(stored),
                int(accepted),
                int(velocity_updated),
                best_after if np.isfinite(best_after) else -1.0,
                fail, near, out
            ])

        if stored:
            self.get_logger().info(
                f"Lap {lap_idx} stored | "
                f"time={lap_time:.3f}s | "
                f"accepted={accepted} | "
                f"vel_update={velocity_updated} | "
                f"a_lat={self.vel_mgr.a_lat_ref_max:.2f} | "
                f"best={best_after:.3f}s"
            )
        else:
            self.get_logger().warn(
                f"Lap {lap_idx} not stored | "
                f"time={lap_time:.3f}s"
            )

        self.publish_learned_line()
